# Phase 4.5.5 Implementation Plan: Streaming Memory AMAT Optimization (`L1D_Cache_64` & `L2_Cache`)

> **Status:** **COMPLETE** (Phase 4.5.5A `1bf0d0e`, Phase 4.5.5B `929fa97`, Phase 4.5.5C `d24b852`, Holistic Closeout verified & merge-ready on `ipc_opt`)
> **Branch & Baseline:** `ipc_opt` (`176dabc` → `d24b852`)
> **Primary Objective:** Substantially reduce streaming memory AMAT on `K5` (8 KB L2-hit stream), `K6` (24 KB DRAM-miss stream), and `10_l2_cache_amat.S` (`fast` & `rand_bp`), while preserving `K4` L1D pointer-chase latency (`4.99 cyc/ld`) and keeping `L1D_Cache_64` and `L2_Cache` cleanly `>= 100 MHz` on Sky130.

---

## 1. Problem Statement & Measured Baseline

Side-by-side baseline of `13_perf_kernels.S` (`fast` AXI) and `10_l2_cache_amat.S` on `ipc_opt` (`c3033d1` / `176dabc`) vs. Phase 4C `OutOfOrderCore` (`59547f4`):

| Benchmark / Kernel | `OutOfOrderCore` (`59547f4`) | `ipc_opt` Baseline (`fast`, `dram-lat=0`) | `ipc_opt` Baseline (`dram-lat=16`) | Speedup vs. 4C (`fast`) |
| :--- | :---: | :---: | :---: | :---: |
| `K4: L1D Ptr-Chase (512)` | `2,556c` (`4.99 cyc/ld`) | `2,556c` (`4.99 cyc/ld`) | `2,556c` (`4.99 cyc/ld`) | `1.00×` |
| `K5: L2 Stream 8KB (512)` | `6,060c` (`11.84 cyc/ld`) | `6,074c` (`11.86 cyc/ld`) | `6,235c` (`12.18 cyc/ld`) | `1.00×` |
| `K6: DRAM Stream 24KB (512)` | `9,467c` (`18.49 cyc/ld`) | `9,372c` (`18.30 cyc/ld`) | **`17,692c` (`34.55 cyc/ld`)** | `1.01×` |
| `10_l2_cache_amat.S` (`fast`) | `25,810c` | `24,976c` | — | `1.03×` |
| `10_l2_cache_amat.S` (`rand_bp`) | `27,240c` | `26,702c` | — | `1.02×` |

> **Locked Phase 4.5.5 Decisions:**
> 1. **Scope:** **Phase A + B + C** (`L1D_Cache_64.sv` + `L2_Cache.sv` + 0-bubble `AXI_Interconnect.sv` AR; includes local `./flow.py sby AXI_Interconnect`).
> 2. **L1D Prefetcher:** Stride-gated `+2` lookahead (4 KB clamped, stays low-priority so saturated streams are never penalized).
> 3. **L2 Blocking OBL Fix:** Lightweight 2-cycle idle cooldown (`pf_idle_cnt_q`) to eliminate `K6` prefetch thrashing.
> 4. **Primary Latency Target:** Realistic non-zero DRAM latency (`--dram-latency 12..20`, e.g. `16`), while keeping `--axi-mode fast` (`0`) and `rand_bp` strong. Because `L2_Cache` currently pays the full 16-cycle DRAM first-beat latency serially every 16 B (`K6 = 17,692c` at `--dram-latency 16`), Phase B includes **Opt B4: Stride-Gated Dual-Line (`32 B` / 8-beat) DRAM Burst Refill + 1-Entry 128-bit L2 Next-Line Stream Buffer (`sb`)** to halve DRAM first-beat latency across sequential streams with zero penalty on random misses.

While Phase 4.5B–D delivered `1.6×–2.6×` speedups on compute and branch kernels, streaming memory AMAT (`K5`, `K6`, `10_l2_cache_amat.S`) remained essentially flat (`1.00×–1.03×`).

---

## 2. Silicon Constraint Reference: Why Sky130 OpenRAM SRAM Macros Cannot Be `posedge`-Only

All cache optimizations must respect the physical clocking of our compiled Sky130 OpenRAM `1rw` SRAM macros (`sky130_sram_704b_1rw_88x64`, `sky130_sram_1kbyte_1rw_64x128`, `sky130_sram_2kbyte_1rw_64x256`, `sky130_sram_2816b_1rw_88x256`):

1. **Hardwired Two-Phase Physical SRAM Architecture** (verified in `OpenRAM/sky130_sram_704b_1rw_88x64/test_run/sky130_sram_704b_1rw_88x64.v` and `sky130_sram_704b_1rw_88x64_TT_1p8V_25C.lib`):
   - **Clock High (`posedge clk0` → `negedge clk0`):** Input flip-flops latch `csb0`, `web0`, `addr0`, `wmask0`, and `din0` (`setup_rising` / `hold_rising`). While `clk0 == 1`, bitline precharge PMOS transistors pull `BL`/`BLB` high to `VDD` and the row decoder decodes `addr0_reg` with wordlines gated off.
   - **Clock Low (`negedge clk0` → next `posedge clk0`):** On the falling edge, precharge turns off, the decoded wordline asserts, and either write drivers overwrite the bitcells or sense amplifiers fire and launch `dout0` (`timing_type : falling_edge`, `related_pin : "clk0"`).
   - In `L1D_Cache_64` `p45_tier1` Mid-PnR STA (`nom_tt_025C_1v80`), the top critical path is directly this half-cycle path:
     - `u_tag_sram.u_sram_macro` (`fall edge` @ `5.000 ns`) → `dout0[53]` → 4-way tag compare → `posedge` flop (`10.363 ns` arrival vs. `10.785 ns` required = **`+0.422 ns` slack**).
2. **Why Naive Workarounds Fail:**
   - **Editing `.v`/`.lib`:** `rtl/Memory/sram_macros_behav.sv` already uses `posedge clk` for cycle-accurate Verilator simulation, but modifying the physical `.lib` would falsify STA and break silicon.
   - **Regenerating OpenRAM as `posedge`-only:** OpenRAM's Sky130 compiler has no `posedge`-only `dout0` mode. Removing `negedge` launch requires either redesigning OpenRAM's transistor-level self-timed replica-bitline control + 9-corner SPICE re-characterization, or adding an internal output flop (+1 cycle latency — functionally identical to our RTL capture flops `data_dout_q` / `S_TAG_CHECK -> S_TAG_RESP`).
   - **Inverting `clk` (`~clk`) into the SRAM:** Shifts the 5 ns half-cycle crunch onto the *input* side (`addr`, `cs_n`, `we_n`, `wmask`, `din` launched from `posedge` FSM/LSQ logic into `negedge`-clocked inputs) and adds inverted-clock CTS skew.

**Design Rule:** Keep `negedge`-launched `u_tag_sram.dout` / `u_data_sram.dout` fanout minimal (direct capture or shallow 4-way tag compare only), and execute all decode, MSHR CAM, PLRU, and writeback logic on full 10 ns `posedge`-to-`posedge` cycles.

---

## 3. Verified Step-1 VCD Diagnosis (`K4`, `K5`, `K6`, `10_l2_cache_amat.S`)

Cycle-accurate VCD profiling of `k5_loop` (`512` loads over 8 KB, warm L2, 100% L1D miss) and `k6_loop` (`512` loads over 24 KB, 100% L1D miss + cold L2) on `HEAD` (`176dabc`) established the exact cycle budgets:

### 3.1 `K5` Breakdown — 8 KB Warm-L2 Stream (`6,014c` standalone / `6,074c` suite, `11.75–11.86 cyc/line`)

| Unit / State Bucket | Measured Cycles | Share of `K5` | Per-Line (`÷512`) | Root Cause |
| :--- | ---: | ---: | ---: | :--- |
| **`L1D` Lookup (`IDLE` + `TAG_CHECK` + `MISS_ALLOC`)** | `1,554c` | `25.8%` | `3.04c` | 3-cycle miss lookup (`IDLE -> TAG_CHECK -> MISS_ALLOC`) |
| **`L1D` Clean Install (`IDLE` + `INST_DRAIN` + `INST_TAG_RD` + `INST_DECIDE` + `INST_WRITE_0/1`)** | `3,108c` | `51.7%` | `6.07c` | **6-cycle install** even for clean victims; `INST_TAG_RD` + `INST_DECIDE` waste 2 cycles when `valid`/`dirty`/`plru` are already FFs |
| **`L1D` Dirty Victim Capture (`VB_CAP_0/1` + `VB_COMMIT`)** | `789c` | `13.1%` | `1.54c` | First 256 lines evict dirty `k5_init` lines (`263 × 3c`) |
| **`L1D` `VB_CAP_0` Stall (`vb_busy == 1`)** | **`534c`** | **`8.9%`** | **`1.04c`** | `L2_Cache` strictly prioritizes `AR` over `AW` (`!s_axi_arvalid`), starving L1D's 1-entry VB until L1D wedges in `VB_CAP_0` |
| **Misc (`IDLE` wait + 3 PF probes)** | `29c` | `0.5%` | `0.06c` | — |
| **Total `K5` (`L1D` Main FSM = 100% Bottleneck)** | **`6,014c`** | **`100.0%`** | **`11.75c`** | **`L2_Cache` is idle `37.9%` (`2,282c`) of `K5`** |

- **`L1D` Prefetcher Telemetry in `K5`:** `idle_pf_fire = 3`, `l1d_pf_allocated = 2`, `l1d_tag_hit = 1` (**0.2% hit rate**). Even though `mshr_free_cnt >= 2` for `56.8%` of `K5`, `req_translated_valid` is always asserted when `L1D` enters `IDLE`, starving Priority 6.

### 3.2 `K6` Breakdown — 24 KB DRAM-Miss Stream (`9,373c` standalone / `9,372c` suite, `18.31 cyc/line`)

| `L2_Cache` Transaction Class | Count | Cycles / Tx | Measured L2 Cycles | Root Cause |
| :--- | ---: | ---: | ---: | :--- |
| **L2 Demand Miss (`S_IDLE`→`S_R_RESP`)** | `~260` | `13c` | `~3,380c` | `S_MISS_PREP` takes **2c** on dirty eviction; `S_ALLOCATE` + `S_R_RESP` serialized (`3c`); 4-beat 32b DRAM refill (`4c`) |
| **L2 Blocking OBL Prefetch (`S_IDLE`→`S_ALLOCATE`)** | `256` | `11c` | `~2,816c` | **Prefetch Thrash Bug:** `AXI_Interconnect` 1-cycle `AR_IDLE` bubble drops `s_axi_arvalid`, letting `L2` hijack the bus for an 11c blocking prefetch of `line + 1` right before L1D's queued MSHR asks for `line + 1`! |
| **L2 Demand Hit on Prefetched Line** | `256` | `5c` | `~1,280c` | Combined cost = **`11c + 5c = 16c/line`** vs. **`13c/line`** direct miss (**`-3c/line` = `~768c` net slowdown!**) |
| **L1D Dirty Victim Writebacks to L2** | `263` | `7c` | `~1,841c` | `S_IDLE`(1) + `S_W_RECV`(2) + `S_TAG_CHECK`(1) + `S_TAG_RESP`(1) + `S_WRITE_HIT`(1) + `S_B_RESP`(1) |
| **Total `K6` (`L2_Cache` = 100.0% Saturated)** | **`1,040`** | — | **`~9,317c` (`9,373c` meas.)** | **`S_IDLE = 1,040c` for `1,040` transactions → `0` truly idle cycles!** |

- **`L1D` Telemetry in `K6`:** `mshr_free_cnt == 0` for `81.2%` (`7,610c`); `506` requests park and retry while waiting on `L2`; `idle_pf_fire = 6` (`l1d_tag_hit = 1`).

### 3.3 Key Architectural Insights
1. **Naive L1D Prefetching Alone Cannot Speed Up `K5` or `K6`:** Because `L1D_Cache_64` has one single-ported Tag SRAM and one FSM, a prefetched line on a saturated stream consumes `3c (PF probe/alloc) + 6c (install) + 3c (demand hit) = 12c` of `L1D` FSM time — *worse* than a demand miss (`3c + 6c = 9c`). Compressing the `L1D` install FSM and `L2` refill/arbitration paths delivers far higher ROI.
2. **`K4` (`4.99 cyc/ld`) Is at the Physical Floor:** `1c` (LSQ AGU→LQ) + `3c` (`L1D` `IDLE -> TAG_CHECK -> TAG_RESP`) + `1c` (IQ wakeup/RR) = `5.0c`. Preserve with zero regression.
3. **Balanced `L1D` ↔ `L2` Optimization Is Required:** Optimizing `L1D` alone improves `K5` and `10_l2_cache_amat.S` but leaves `K6` completely capped by `L2_Cache` (`100%` saturated). Optimizing both `L1D_Cache_64` and `L2_Cache` unlocks `~1.40×–1.50×` speedups across *all three* streaming benchmarks simultaneously.

---

## 4. Hard Sky130 Timing & Architectural Guardrails

Every RTL edit in Phase 4.5.5 **MUST** satisfy all of the following invariants:

1. **Half-Cycle SRAM Cone (`L1D_Cache_64`):** Zero new combinational logic on `negedge`-launched `u_tag_sram.dout` (`TAG_CHECK`, `SNOOP_CHECK`, `PF_TAG_CHECK`, `INST_DECIDE`). Keep `MISS_ALLOC`, `PF_ALLOC`, and `SNOOP_INVAL` on full 10 ns `posedge` cycles.
2. **Registered `cpu_req_ready`:** Zero combinational loop from `cpu_req_*` to `cpu_req_ready` (strictly registered-state dependent).
3. **Zero-Synonym VIPT 4 KB Page Clamp:** Never prefetch across a 4 KB page boundary (`{tag[1:0], index}` clamped so `PA[31:12]` stays invariant without D-TLB translation).
4. **Synchronous Active-High Resets:** Every sequential `always_ff` block uses `always_ff @(posedge clk)` with `if (reset)`.
5. **Protocol & Coherency Invariants:**
   - Preserve AMBA AXI4 Section A3.2.1 stability (`ar_busy_q` in `L1D_Cache_64`; stable AR/AW/W channels in `L2_Cache` and `AXI_Interconnect`).
   - Preserve dirty Victim Buffer coherency (`mshr_vb_conflict_vec` in `L1D`; `vb_addr_conflict` in `L2`).
   - Preserve silent drop on unmerged prefetch bus errors and Hit-Under-Miss when all 4 MSHRs are full.
   - Preserve 32-bit external SoC DRAM bus width (`M_DATA_WIDTH = 32`).

---

## 5. Implementation Plan

```mermaid
flowchart LR
    PA["Phase A: L1D_Cache_64<br/>Skip INST_TAG_RD/DECIDE/VB_CAP_0<br/>+ MISS_ALLOC->INST_DRAIN<br/>+ Stride-Gated +2 PF"] --> PB["Phase B: L2_Cache<br/>2c PF Idle Cooldown<br/>+ Fair AR/AW Arb<br/>+ Compress MISS_PREP/ALLOC/WR"]
    PB --> PC["Phase C (Optional):<br/>AXI_Interconnect<br/>0-Bubble AR Grant on rlast"]
    PC --> PD["Phase D: Verification,<br/>sv-doc-gen, Clean-Room DV<br/>& Local Sky130 Tier 1 STA"]
```

### Phase A — `L1D_Cache_64` Refill-Install Compression & Prefetcher Polish (`rtl/Memory/L1D_Cache_64.sv`)

1. **Opt A1 — Eliminate `INST_TAG_RD` (all fills), `INST_DECIDE` (clean fills), and `VB_CAP_0` (when `!vb_busy`):**
   - On `IDLE -> INST_DRAIN` (and direct `MISS_ALLOC -> INST_DRAIN`), pre-latch `inst_valid_q[w]`, `inst_dirty_q[w]`, `inst_plru_q` from the flip-flop metadata arrays using `mshr_index[mshr_fill_done_id]` (full 10 ns `posedge` path).
   - During `INST_DRAIN` (where all 5 SRAMs are currently idle), launch the `u_tag_sram` read at registered `inst_index_q`.
   - On the final sub-entry of `INST_DRAIN` (when `!mshr_err`):
     - Compute `inst_victim_way` purely from registered `inst_valid_q`/`inst_plru_q` and latch `inst_victim_way_q <= inst_victim_way`.
     - **Clean victim (`!(inst_valid_q[w] && inst_dirty_q[w])`):** jump directly `INST_DRAIN -> INST_WRITE_0` (**`-2` cycles/clean fill**, skipping both `INST_TAG_RD` and `INST_DECIDE`; any store merge on that cycle lands in `mshr_data` on the same posedge and is ready in `INST_WRITE_0`).
     - **Dirty victim:** jump directly `INST_DRAIN -> INST_DECIDE` (skipping `INST_TAG_RD`, since `u_tag_sram` was already read during `INST_DRAIN`).
   - In `INST_DECIDE`:
     - Latch `inst_evict_tag_q <= way_tag[inst_victim_way_q]` using the **registered** 2-bit `inst_victim_way_q` (shorter `negedge` half-cycle path than today's combinational `way_tag[inst_victim_way]`).
     - If `!vb_busy`, launch `u_data_sram[inst_victim_way_q]` beat-0 read immediately in `INST_DECIDE` and jump directly `INST_DECIDE -> VB_CAP_1` (**`-2` cycles/dirty fill**). If `vb_busy`, fall back to `VB_CAP_0`.
   - For unmerged prefetch fills (`mshr_sub_cnt == 0 && !mshr_err`), keep clean/dirty handling via `INST_TAG_RD` (or pre-latch in `IDLE` and jump to `INST_WRITE_0` / `INST_TAG_RD`).
2. **Opt A2 — Direct `MISS_ALLOC -> INST_DRAIN` Chaining:**
   - In `MISS_ALLOC` (full 10 ns `posedge` cycle, all SRAMs idle), when an MSHR allocates or merges without parking and `mshr_fill_done_valid` is already asserted (with `sub_cnt > 0`), transition directly `MISS_ALLOC -> INST_DRAIN` instead of returning to `IDLE` (**`-1` cycle/line** in steady-state streaming, zero impact on `cpu_req_ready`).
3. **Opt A3 — Stride-Gated, Distance-Aware L1D Prefetcher (`ENABLE_PREFETCH`):**
   - Track `last_miss_valid_q` + `last_miss_tag_q`/`last_miss_index_q` (within the 4 KB page) to detect confirmed sequential `+1` demand misses and queue `+2` (clamped so `{tag[1:0], index} <= 8'hFD`), avoiding useless prefetches on random misses and staying ahead of in-flight MSHRs when the core has compute bubbles.
   - Keep `idle_pf_fire` gated on `!req_translated_valid && (mshr_free_cnt >= 3'd2)` so saturated streaming loops never lose FSM cycles to redundant prefetch probes.

### Phase B — `L2_Cache` Blocking Prefetch, Arbitration & Miss/WB Compression (`rtl/Memory/L2_Cache.sv`)

*(Target headroom: `L2_Cache` currently closes at `+3.16 ns` / `146.1 MHz` r2r and `+2.63 ns` / `135.6 MHz` overall.)*

1. **Opt B1 — 2-Cycle Idle Cooldown on Blocking L2 OBL Prefetch (`pf_idle_cnt_q`):**
   - Count consecutive idle cycles in `S_IDLE` with `!snoop_inval_valid && !s_axi_arvalid && !s_axi_awvalid`; only launch an `L2` blocking OBL prefetch once `pf_idle_cnt_q >= 2'd2` (or `>= 2'd1` if Phase C removes the AXI bubble). Eliminates the `16c` vs. `13c` prefetch-thrash penalty in `K6` while preserving OBL prefetching during genuine idle windows.
2. **Opt B2 — Fair `AR` ↔ `AW` Alternation (`last_was_ar_q`):**
   - In `S_IDLE`, when both `s_axi_arvalid` and `s_axi_awvalid` are asserted, alternate grants using a 1-bit `last_was_ar_q` flop (`!snoop_inval_valid` remains top priority). Eliminates `L1D` `VB_CAP_0` starvation (`534c` stall in `K5`).
3. **Opt B3 — Compress `S_MISS_PREP`, `S_ALLOCATE`, and `S_WRITE_HIT` (100% `posedge`-to-`posedge`):**
   - **Merge `S_MISS_PREP` into `S_TAG_RESP` fast path:** On a demand/prefetch miss in `S_TAG_RESP`, when `!vb_valid` (and `!vb_addr_conflict`), push any dirty victim directly from `data_dout_q[victim_way]` into `vb_data`/`vb_addr` (launching `VB_AW`) and jump directly to `S_REFILL_AR` (or `S_ALLOCATE` on full-line write miss). Fall back to `S_MISS_PREP` only when `vb_valid` or `vb_addr_conflict` blocks immediate launch (**`-2c` on dirty L2 misses, `-1c` on clean L2 misses**). Note: when `victim_dirty_q` is pushed on a tag miss, `victim_tag != req_tag`, so it cannot conflict with `req_line_addr`.
   - **Overlap `S_ALLOCATE` with `S_R_RESP` Beat 0:** For read misses (`!req_is_write && !req_is_prefetch`), `refill_buf` is already registered; assert `s_axi_rvalid = 1` with beat 0 during `S_ALLOCATE` and advance directly to beat 1 (`S_R_RESP`, `r_beat_cnt <= 1'b1`) or `S_IDLE` (1-beat read) on `s_axi_rready` (**`-1c` on every L2 read miss**, 100% registered flop-to-pin output).
   - **Overlap `S_WRITE_HIT` with `S_B_RESP`:** Assert `s_axi_bvalid = 1` (`2'b00`) in `S_WRITE_HIT` alongside the Data SRAM write; transition straight to `S_IDLE` if `s_axi_bready` (else `S_B_RESP`) (**`-1c` on every L2 write hit**, freeing L1D's Victim Buffer 1 cycle earlier).
4. **Opt B4 — Stride-Gated Dual-Line (`32 B`, 8-Beat) DRAM Burst Refill + 1-Entry 128-Bit Next-Line Stream Buffer (`sb`):**
   - *Motivation (Realistic DRAM Latency `--dram-latency 12..20`):* Every 1-line (`4`-beat, 16 B) DRAM refill pays the full DRAM first-beat latency (`16c`) serially (`K6 = 17,692c` / `34.55 cyc/line` at `--dram-latency 16`). Fetching 2 contiguous 16 B lines (`8` beats = 32 B, `m_axi_arlen = 7`) in a single AXI4 INCR burst pays first-beat latency **once per 32 B**, cutting DRAM latency per line in half!
   - *Storage (~185 FFs, zero SRAM changes):* `sb_valid_q`, `sb_tag_q[19:0]`, `sb_set_q[7:0]`, `sb_data_q[127:0]`, plus `last_miss_valid_q`, `last_miss_tag_q[19:0]`, `last_miss_set_q[7:0]`.
   - *Trigger & Page-Boundary Safety:* When `ENABLE_OBL_PREFETCH == 1`, on a demand read miss (`!req_is_write && !req_is_prefetch`) whose line `{req_tag, req_set}` sequentially follows `last_miss + 1` (within the same 4 KB page), with `req_set != 8'hFF` (guaranteeing `req_set + 1` never crosses a 4 KB AXI4 boundary) and `!vb_next_conflict` (next line not currently draining in L2's Victim Buffer):
     - Issue `m_axi_arlen = 8'd7` (`8 × 32b = 32 B`) for `{req_tag, req_set, 4'b0000}`.
     - Beats `0..3` populate `refill_buf[127:0]` (demand line `N`); beats `4..7` populate `sb_data_q[127:0]` (next line `N+1`).
     - If beats `4..7` encounter an AXI4 read fault (`m_axi_rresp != 2'b00`), silently drop `sb_valid_q <= 1'b0` without tainting demand line `N`.
   - *Coherency Invariants (Zero Stale Data):*
     - `sb` is consulted **only after `L2` Tag SRAM misses** (`!tag_hit && sb_hit`) — so if line `N+1` was already resident (clean or dirty) in `L2`, the authoritative `L2` copy always wins and invalidates `sb`.
     - Any write (`req_is_write`) or `snoop_inval` matching `{sb_tag_q, sb_set_q}` immediately clears `sb_valid_q <= 1'b0`.
     - On an `sb_hit` in `S_TAG_RESP`, `L2` copies `sb_data_q` into `refill_buf`, clears `sb_valid_q <= 1'b0`, updates `last_miss <= {req_tag, req_set}` (keeping the stream hot for `N+2`), pushes any dirty victim to VB if `!vb_valid`, and jumps directly to `S_ALLOCATE` (+ beat 0!) with **zero DRAM read** (`4–5` cycles total!).
     - Random / pointer-chase misses never trigger `arlen = 7` (**zero penalty on non-sequential misses**).

### Phase C — Eliminate 1-Cycle `AR_IDLE` Bubble (`rtl/Top_Level/AXI_Interconnect.sv`)

- In `AXI_Interconnect_core`, allow `AR_IDLE` to transition directly to `SERVE_L1D_AR` / `SERVE_PTW_AR` / `SERVE_L1I_AR` on the exact `rlast` handshake cycle that clears `read_in_flight <= 1'b0`.
- Preserves the formal invariant `assert(!(read_in_flight && (ar_state != AR_IDLE)))` and eliminates **`-1c` per L2 read** (~`518c` on `K6` and `K5`). Requires re-running `./flow.py sby AXI_Interconnect` locally.

---

## 6. Projected Performance Impact

| Benchmark / Profile | Current (`HEAD`) | Projected (Phase A + B + C, incl. Opt B4) | Expected Speedup vs. `HEAD` |
| :--- | :---: | :---: | :---: |
| `K4: L1D Ptr-Chase (512)` (`fast` & `dram-lat=16`) | `2,556c` (`4.99 cyc/ld`) | `2,556c` (`4.99 cyc/ld`) | `1.00×` *(preserved)* |
| `K5: L2 Stream 8KB (512)` (`fast`) | `6,074c` (`11.86 cyc/ld`) | `~4,000–4,200c` (`~8.0 cyc/ld`) | **`1.45×–1.52×`** |
| `K6: DRAM Stream 24KB (512)` (`fast`, `dram-lat=0`) | `9,372c` (`18.30 cyc/ld`) | `~5,700–6,100c` (`~11.5 cyc/ld`) | **`1.54×–1.64×`** |
| **`K6: DRAM Stream 24KB (512)` (`dram-lat=16`)** | **`17,692c` (`34.55 cyc/ld`)** | **`~9,800–10,400c` (`~19.7 cyc/ld`)** | **`1.70×–1.80×`** |
| `10_l2_cache_amat.S` (`fast`) | `24,976c` | `~16,000–17,000c` | **`1.47×–1.56×`** |

---

## 7. Verification, Documentation & Sky130 Signoff Checklist

1. **RTL Lint:** `./flow.py verilator lint` (0 errors, synthesis port list verified without `-DSIMULATION`).
2. **Full System Co-Simulation:**
   - `./flow.py sys-sim --cosim --all-modes` (39/39 ISA PASS across `fast`, `slow_wr`, `rand_bp`, 0 divergences).
   - `./flow.py sys-sim --cosim --random 5 --max-cycles 200000` (5/5 PASS, 0 divergences).
3. **Side-by-Side Benchmark Proof:**
   - `python3 scripts/compare_perf.py HEAD WORKTREE --axi-mode fast --no-cosim` (verify `K4`, `K5`, `K6`, `13_perf_kernels.S`, and `10_l2_cache_amat.S` `fast`/`rand_bp`).
   - Run `13_perf_kernels.S` and `10_l2_cache_amat.S` at `--dram-latency 16` (`--max-cycles 250000`) before vs. after to verify the realistic DRAM latency speedup (`K6` `17,692c` → `~10,000c`).
   - Re-run `diag_k5_k6.py` VCD profiler to confirm zero remaining `VB_CAP_0` starvation and zero `L2` prefetch thrashing.
4. **Documentation (`sv-doc-gen`):**
   - `python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync L1D_Cache_64 L2_Cache` (plus `AXI_Interconnect` if modified), update architectural semantics in `docs/rtl_docs_db/`, and run `check <Module> --stamp`.
5. **Clean-Room Black-Box C++ DV (`verilator-dv`):**
   - `run_workflow(ScriptPath=".agents/skills/verilator-dv/scripts/clean_dv_workflow.py", Args={"module": "L1D_Cache_64", "mode": "update", "num_seeds": 10})`
   - `run_workflow(ScriptPath=".agents/skills/verilator-dv/scripts/clean_dv_workflow.py", Args={"module": "L2_Cache", "mode": "update", "num_seeds": 10})`
6. **Local Formal & Sky130 Tier 1 Signoff (Run Locally Outside Sandbox):**
   - `./flow.py sby AXI_Interconnect` — **PASS** (`bmc`, `prove`, `cover` 3/3)
   - `./flow.py librelane L1D_Cache_64 --tier1 --sky130-sram --tag p45_cache_opts` — **PASS** (`+0.040 ns` / `100.4 MHz`, `0` setup/hold viols @ `nom_tt` & `min_ff`; 2nd path `+0.593 ns`)
   - `./flow.py librelane L2_Cache --tier1 --sky130-sram --tag p45_cache_opts` — **PASS** (`+2.770 ns` / `138.3 MHz` r2r, `+2.522 ns` / `133.7 MHz` overall, `0` setup/hold viols @ `nom_tt` & `min_ff`)

---

## 8. Final Verified Closeout Results (`176dabc` → `d24b852` & `main` `6445ac8` → `d24b852`)

| Benchmark / Kernel | `main` (`6445ac8`) | Pre-4.5.5 (`176dabc`) | Final (`d24b852`) | Speedup vs. `176dabc` | Speedup vs. `main` |
| :--- | ---: | ---: | ---: | :---: | :---: |
| `K4: L1D Ptr-Chase (512)` (`fast` & `dram-lat=16`) | `2,332c` | `2,556c` | **`2,556c`** (`4.99 cyc/ld`) | `1.00×` *(preserved)* | `0.91×` |
| `K5: L2 Stream 8KB (512)` (`fast`) | `12,562c` | `6,074c` | **`5,036c`** (`9.84 cyc/ld`) | **`1.21×`** | **`2.49×`** |
| `K5: L2 Stream 8KB (512)` (`dram-lat=16`) | — | `6,235c` | **`5,149c`** (`10.06 cyc/ld`) | **`1.21×`** | — |
| `K6: DRAM Stream 24KB (512)` (`fast`) | `11,056c` | `9,372c` | **`6,788c`** (`13.26 cyc/ld`) | **`1.38×`** | **`1.63×`** |
| **`K6: DRAM Stream 24KB (512)` (`dram-lat=16`)** | — | `17,692c` | **`12,091c`** (`23.62 cyc/ld`) | **`1.46×`** | — |
| `13_perf_kernels.S` total (`fast`) | `97,867c` | `68,240c` | **`58,252c`** | **`1.17×`** | **`1.68×`** |
| `13_perf_kernels.S` total (`dram-lat=16`) | — | — | **`98,856c`** | — | — |
| `10_l2_cache_amat.S` (`fast`) | `45,443c` | `24,976c` | **`19,407c`** | **`1.29×`** | **`2.34×`** |
| `10_l2_cache_amat.S` (`rand_bp`) | `45,270c` | `26,702c` | **`21,775c`** | **`1.23×`** | **`2.08×`** |
| `10_l2_cache_amat.S` (`dram-lat=16`) | — | — | **`27,546c`** | — | — |

- **Verification:** Verilator lint `0` errors; 39/39 ISA lockstep co-sim PASS; 10/10 random `RV32IMFD` co-sim PASS (`51,515` retired insns, `0` divergences); 11/11 `cocotb` PASS (`UART_AXI` 6/6, `SPI_AXI` 5/5); Clean-Room Black-Box DV 10/10 PASS on `L1D_Cache_64` & `L2_Cache`; `AXI_Interconnect` SBY 3/3 PASS; 55/55 `sv-doc-gen` units stamped & `docs/RTL_Documentation.pdf` rebuilt.
- **Note on Optional L1D FIFO MSHR-AR Experiment:** Tested a 6-bit allocation-order age matrix in `L1D_Cache_64` (`0` lint errors, 10/10 Clean-Room DV PASS); measurement confirmed `0c` delta on `K5`/`10_l2_cache_amat.S` (`-2c` on `K6`), because `+2` lookahead prefetches rather than MSHR AR round-robin caused the non-sequential ordering in `10_l2_cache_amat.S`. Reverted cleanly to `d24b852` to preserve the verified `p45_cache_opts` silicon runs without redundant LibreLane churn.
