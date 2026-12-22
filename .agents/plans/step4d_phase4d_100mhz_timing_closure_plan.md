# Phase 4D Implementation Plan: OoO Leaf-Module `100 MHz` Sky130 Timing Closure & Area Triage

> **Baseline Run:** `batch_p4d_tier1` (`LibreLane/test_run/batch_p4d_tier1_summary.md`, Mid-PnR pre-resizer @ `nom_tt_025C_1v80`, `10.0 ns` clock, default `2.0 ns` input / `2.0 ns` output external delays).
> **Goal:** Systematically close all real RTL `reg2reg` and I/O timing bottlenecks across the Phase 4 OoO leaf modules to **`>= 100 MHz` (`WNS >= 0.0 ns` @ `nom_tt`)**, while keeping every modification 100% verified across the 4-Tier Verification Stack (`lint`, `sby`, `dv_manager`, `sys-sim --cosim`).

---

## 1. Baseline `batch_p4d_tier1` PPA Triage

| # | Module | Status | Stdcells | Area (kµm²) | Overall TT WNS | R2R WNS | Est. Fmax | Triage Bucket |
| :-: | :--- | :---: | ---: | ---: | ---: | ---: | ---: | :--- |
| 1 | **`IssueQueue`** | **TIMING** | 35,898 | 378.1 | **-27.872 ns** | **-8.941 ns** | 52.8 MHz | **P0 — Severe RTL Bottleneck** |
| 2 | **`LSQ`** | **TIMING** | 25,285 | 274.7 | **-6.788 ns** | **-1.793 ns** | 84.8 MHz | **P1 — Real RTL Bottleneck** |
| 3 | **`BranchPredictor`** | **TIMING** | 12,245 | 160.2 | **-4.822 ns** | **-1.201 ns** | 89.3 MHz | **P1 — Half-Cycle SRAM Bottleneck** |
| 4 | **`L1D_Cache_64`** | **TIMING** | 16,096 | 193.6 | **-0.969 ns** | **-0.969 ns** | 91.2 MHz | **P1 — Half-Cycle SRAM Bottleneck** |
| 5 | **`FP_ExecCluster`** | **TIMING** | 103,527 | 1,070.9 | -1.024 ns | -1.024 ns | 90.7 MHz | **P2 — Flat Macro/High-Fanout (Harden Leaf Subcores)** |
| 6 | **`ROB`** | **TIMING** | 58,452 | 646.0 | -2.189 ns | **+0.894 ns** | 109.8 MHz | **P3 — Internally Clean (I/O-Only Pre-Resizer)** |
| 7 | **`RenameUnit`** | **TIMING** | 30,773 | 355.6 | -1.937 ns | — (`+1.145` in2reg) | 83.8 MHz | **P3 — Internally Clean (I/O-Only Pre-Resizer)** |
| 8 | **`L1I_Cache`** | **TIMING** | 21,503 | 265.0 | -0.836 ns | **+6.371 ns** | 275.6 MHz | **P3 — Internally Clean (I/O-Only Pre-Resizer)** |
| 9 | **`PRF_INT`** | **TIMING** | 80,395 | **997.2** | -0.821 ns | **+8.743 ns** | 795.4 MHz | **P3 — Internally Clean (Area Target for 4.5B)** |
| 10 | **`FetchBuffer`** | **PASS** | 13,757 | 161.5 | +2.568 ns | +6.453 ns | 281.9 MHz | **PASS** |
| 11 | **`PRF_FP`** | **PASS** | 32,739 | 425.2 | +1.563 ns | — | 118.5 MHz | **PASS** |
| 12 | **`INT_ExecCluster`** | **PASS** | 47,219 | 473.8 | +0.000 ns | +0.000 ns | 100.0 MHz | **PASS** |

*Note on Tier 1 SDC Defaults:* Standalone Mid-PnR runs apply `2.0 ns` input delay + `2.0 ns` output delay + `0.25 ns` clock uncertainty, leaving `7.75 ns` required time on `reg2out` paths and only `5.75 ns` of combinational budget on `in2out` paths (before post-CTS resizer).

---

## 2. Detailed Root-Cause Analysis & Module-by-Module Optimization Plan

We will tackle the modules **one by one** in priority order, verifying each with `./flow.py verilator lint`, unit formal/DV (`./flow.py sby` / `dv_manager.py`), system co-sim (`./flow.py sys-sim --cosim`), and standalone LibreLane Tier 1 (`./flow.py librelane ... --tier1`).

---

### Module 1 (P0): `IssueQueue` (`rtl/Issue/IssueQueue.sv`)
- **Baseline:** `R2R WNS = -8.941 ns` (`19.82 ns` arrival, **180 logic stages**), `in2out = -27.872 ns` (`35.62 ns` arrival, **227 logic stages**), `in2reg = -24.144 ns`, `35,898` cells (`378.1k µm²`).
- **Root Cause (`rtl/Issue/IssueQueue.sv` L156–L251):**
  1. **Combinational Wakeup-to-Select:** 10-port `wakeup_tag` CAM match computes `src*_rdy_eff[0..19]` combinationally and feeds directly into `elig[i]` in the same cycle.
  2. **5-Deep Serial Age-Matrix Cascade:** `for (int p = 0; p < ISSUE_W; p++)` runs a 20-entry age-matrix oldest-first reduction (`elig[i] && ((elig & older_than[i]) == '0)`), priority-encodes `sel_i`, updates `picked[sel_i]`, and decrements `rem_avail[sel_cls]` **serially** across all `5` issue ports (`p=0 -> p=1 -> p=2 -> p=3 -> p=4`).
  3. **Feedback to State Registers:** `iss_picked_mask` feeds back into `valid_q` / `age_q` updates, creating the 180-stage `reg2reg` violation.
- **Optimization Options (Combine A + B; C optional):**
  - **Opt 1A — Registered Wakeup (Break `wakeup_tag -> iss_*` combinational path):**
    - Use registered `src1_rdy_q[i] && src2_rdy_q[i] && src3_rdy_q[i]` for `elig[i]` in issue selection.
    - Keep the 10-port wakeup CAM strictly feeding `src*_rdy_q` D-inputs (`in2reg` = ~3–4 ns, zero `in2out` path).
    - *Microarchitectural note:* Check whether `RISCV_Core.sv` currently relies on same-cycle wakeup-to-issue (if `wb_*` broadcasts on cycle `T`, registered wakeup issues on `T+1`, which is standard and already how Phase 4.5C will cleanly stage early wakeup from `EX`!).
  - **Opt 1B — Parallel Banked / Partitioned Issue Selection (Eliminate 5-deep serial cascade):**
    - Instead of 5 serial 20-entry age-matrix passes, partition the `DEPTH` entries into **`ISSUE_W` interleaved/strided banks** (e.g., for `DEPTH=20, ISSUE_W=5`: 5 banks of 4 entries each, or for `ISSUE_W=4`: 4 banks of 5 entries each), OR use a **parallel 2-tier bank select** where each port independently picks the oldest ready entry within its own small bank (`4–5` entries!) in parallel!
    - **Result:** Critical path drops from **5 × 20-entry serial age-matrix (227 stages)** to **1 × 4-entry parallel select (~15–20 stages, ~3–4 ns)**!
    - *Resource-count handling (`fu_avail_cnt` for shared RV32M/FP subcores):* For `u_iq_int`, only `ALU4` (`port 4`) launches `RV32M` (and `port_mask_q` already restricts `RV32M` to port 4 or specific ports) — check `RISCV_Core.sv` `fu_avail_cnt` usage so `rem_avail` serialization is only needed across ports that actually share a constrained FU class (at most 2 ports for `u_iq_fp`, 1 port for `u_iq_mem`, 0–1 shared port for `u_iq_int`).
  - **Opt 1C — Width Right-Sizing Synergy (Phase 4.5B preview):**
    - If `INT_ExecCluster` trims from `5× ALU -> 4× ALU` (`ISSUE_W=4`, `NUM_WAKEUP=7` or `8`), `IssueQueue` area and routing drop another ~25–30%. (Can be done cleanly via existing parameters `ISSUE_W` / `NUM_WAKEUP`.)
- **Verification:** `./flow.py sby IssueQueue` (update formal properties if wakeup latency or banking changes), `./flow.py sys-sim --cosim --all-modes`, LibreLane Tier 1 `IssueQueue`.

---

### Module 2 (P1): `LSQ` (`rtl/Memory/LSQ.sv`)
- **Baseline:** `R2R WNS = -1.793 ns` (`12.69 ns` arrival), `reg2out = -6.788 ns` (`14.54 ns` arrival, **92 logic stages** on `_48109_ -> ld_wb_data[41]`), `in2out = -2.219 ns` (`agu_imm[1] -> dtlb_req_va[31]`), `25,285` cells (`274.7k µm²`).
- **Root Cause (`rtl/Memory/LSQ.sv` L333–L429):**
  1. **8×8 Full 64-Bit Data Mux inside CAM:** Section 7 runs an `8 × 8` nested loop (`for l=0..7 { for a=0..7 { ... } }`) that muxes **64-bit `hit_data`** for every LQ entry (`lq_sq_fwd_data[0..7]` = 512 bits of priority-muxed store data).
  2. **Combinational CAM → Priority Scan → 64-Bit Barrel Shift → Output Port:** Section 8A runs an 8-deep serial priority scan over `lq_sq_fwd_full` (`fwd_sel_idx`), muxes `lq_sq_fwd_data[fwd_sel_idx]`, runs `extract_load_data()` (64-bit right-shift + sign/zero/NaN-box), and drives `ld_wb_data[63:0]` directly out of the module.
  3. **AGU `in2out`:** `agu_va = agu_base + agu_imm` drives `dtlb_req_va` directly (`9.97 ns` arrival with `2.0 ns` in + `2.0 ns` out = `5.97 ns` actual comb delay; check if `RISCV_Core` registers AGU inputs or if `LSQ` needs nothing here once `reg2out`/`reg2reg` are fixed).
- **Optimization Options:**
  - **Opt 2A — Replace 64-Bit Data Mux in 8×8 CAM with 3-Bit Slot Index (`lq_sq_fwd_slot[l]`):**
    - Inside the `8×8` CAM, only store the winning 3-bit SQ slot index `lq_sq_fwd_slot[l] = s_slot`.
    - After picking `fwd_sel_idx`, do **one single 8:1 64-bit mux** (`sq_data_q[lq_sq_fwd_slot[fwd_sel_idx]]`). Cuts area and ~30–40 logic stages immediately.
  - **Opt 2B — Register `ld_wb_*` / 1-Stage Pipeline for SQ-Forward Writeback:**
    - Capture the selected SQ-forward (`fwd_sel_valid`, `fwd_sel_idx`, `fwd_sel_sq_slot`) into a 1-entry pipeline register (or register `ld_wb_valid_q` / `ld_wb_data_q` directly at the output of `LSQ`, handling `dcache_resp_valid` vs `fwd_sel_valid` cleanly).
    - **Result:** Splits the 92-stage `reg2out` (`14.54 ns`) into two balanced `< 5.5 ns` stages → `> 125 MHz` R2R and `reg2out >= 0 ns`!
  - **Opt 2C — Simplify Age Comparison in CAM:**
    - Pre-compute or parallelize `sq_age_valid[l][s]` (fixed-index `s = 0..7` instead of rotating `sq_head_q + a` inside the inner loop!) to shave another ~1.5–2.0 ns off `reg2reg`.
- **Verification:** `./flow.py sby LSQ`, `./flow.py sys-sim --cosim --all-modes` (including `12_ooo_hazards.S` aliasing/forwarding tests), LibreLane Tier 1 `LSQ`.

---

### Module 3 (P1): `BranchPredictor` (`rtl/Fetch/BranchPredictor.sv`)
- **Baseline:** `R2R WNS = -1.201 ns` (`12.04 ns` arrival), `reg2out = -4.822 ns` (`12.57 ns` arrival, **54 logic stages**), `12,245` cells (`160.2k µm²`).
- **Root Cause (`rtl/Fetch/BranchPredictor.sv` L188–L300):**
  1. `gen_btb_sram.u_btb_sram` (`sram_sp_112x64_wm2`) launches on **`negedge clk`** (`t = 5.0 ns`, `dout0` arrives at `6.46 ns`), leaving only `3.54 ns` (for R2R) and `1.29 ns` (for `reg2out` with `2.25 ns` output+uncertainty budget!) for downstream logic.
  2. Downstream of `sram_dout` in that half-cycle:
     - **Fetch path (`reg2out` `-4.822 ns`):** 2× 22-bit tag compare (`f_w0_tag == f_btb_tag`) + offset compare → `hit_way1` → `hit_tgt`/`hit_off`/`hit_type` → RAS/target mux → `pred_target[31:0]`.
     - **Update path (`reg2reg` `-1.201 ns`):** `u_hit_w0`/`u_hit_w1` compares `sram_dout` against `u_btb_tag` to compute `u_alloc_way`, feeding `btb_valid` and `btb_plru` FFs.
- **Optimization Options:**
  - **Opt 3A — Zero-Bubble `posedge` Capture of `u_btb_sram` Output (Best Fix!):**
    - Verify the exact clock edge of `sram_sp_112x64_wm2` in `OpenRAM/wrappers/sram_macros_sky130.sv` (`clk0 = !clk` → latches address on `negedge clk` of cycle `N`, outputs `dout0` before `posedge clk` of cycle `N+1`).
    - Because `sram_addr` already uses `fetch_next_pc[9:4]` (1-cycle lookahead!), capturing `sram_dout` into a `112`-bit register `btb_dout_q` on `posedge clk` gives:
      - `negedge -> posedge` half-cycle (`5.0 ns`): **pure SRAM `clk->Q` (`~1.5 ns`) + `0` logic → `+3.2 ns` slack!**
      - `posedge -> posedge` full cycle (`10.0 ns`): tag compare + Gshare + `pred_target` mux (`~4.5 ns`) → **`+3.0 ns` `reg2out` slack and `> 150 MHz` R2R with ZERO extra fetch bubbles!**
    - *(Verify timing alignment with `btb_rd_valid_q` / `btb_rd_idx_q` and `sram_wr_en` priority so write-to-read hazards remain exact.)*
  - **Opt 3B — Decouple Update Way Allocation from `sram_dout`:**
    - If `btb_dout_q` is registered on `posedge`, `u_hit_w0`/`u_hit_w1` also starts from `posedge` (`10.0 ns` budget instead of `5.0 ns`), automatically closing the `-1.201 ns` R2R violation too!
- **Verification:** `./flow.py sby BranchPredictor`, `./flow.py sys-sim --cosim --all-modes` + `12_ooo_hazards.S`, LibreLane Tier 1 `BranchPredictor`.

---

### Module 4 (P1): `L1D_Cache_64` (`rtl/Memory/L1D_Cache_64.sv`)
- **Baseline:** `R2R WNS = -0.969 ns` (`12.02 ns` arrival, **62 logic stages**), `16,096` cells (`193.6k µm²`).
- **Root Cause (`rtl/Memory/L1D_Cache_64.sv` L372–L423):**
  - `u_tag_sram` (`sram_sp_88x64_wm4`, `negedge`-launched at `t = 5.0 ns`, `dout0` at `6.50 ns`) feeds **combinational** 4-way 22-bit tag compare (`hit_ways`, `hit`, `hit_way_idx`, `snoop_hit_ways`), which then feeds `TAG_CHECK` FSM / MSHR / victim-selection FFs in the same `5.0 ns` half-cycle.
  - Phase 3 had `+0.23 ns` R2R; Phase 4C's MSHR hit/miss/allocation logic added ~`1.2 ns` to that half-cycle path.
- **Optimization Options:**
  - **Opt 4A — Register `tag_dout` (and `sram_dout`) at `TAG_CHECK` `posedge` (Proven Phase 3 `L2_Cache` Pattern):**
    - Capture `tag_dout` into `way_tag_q[0..3]` (88 FFs) with zero combinational logic in the `negedge -> posedge` half-cycle (just like `L2_Cache` `p3_l2_tier1_v2/v3`, which jumped from `-5.02 ns` to **`+3.16 ns` / `146 MHz` R2R**).
    - Evaluate `hit_ways` / `hit_way_idx` / MSHR alloc cleanly from `way_tag_q` in the full `10.0 ns` cycle.
  - **Opt 4B — Alternative (Zero-Latency-Change Half-Cycle Trim):**
    - If we want to keep `TAG_CHECK -> TAG_RESP` latency unchanged, isolate what Phase 4C added onto `hit` / `hit_ways` in `TAG_CHECK` (e.g., move MSHR allocation / `mshr_hit` / `pend_req` decisions out of the `hit` cone into `TAG_RESP`, leaving only `hit_q <= hit; hit_way_idx_q <= hit_way_idx;`). Since `-0.969 ns` is small and pre-resizer, moving MSHR decision logic off `u_tag_sram/dout0` alone may recover `> 1.5 ns` with **0 cycle penalty**!
    - *Check `TAG_CHECK` vs `TAG_RESP` in `L1D_Cache_64.sv` first — prefer Opt 4B if it cleanly gives `> +0.5 ns` R2R without adding a cycle to L1D hit latency!*
- **Verification:** `dv_manager.py run L1D_Cache_64 --num-seeds 10` (or `regress`), `./flow.py sys-sim --cosim --all-modes`, LibreLane Tier 1 `L1D_Cache_64`.

---

### Module 5 (P2): `FP_ExecCluster` (`rtl/Execute/FP_ExecCluster.sv`)
- **Baseline:** `R2R WNS = -1.024 ns` (`90.7 MHz`), `103,527` cells (`1,070.9k µm²` flat).
- **Root Cause:** Synthesized completely flat; worst path is dominated by `~2.5 ns` of unbuffered `FO=23–24` pre-resizer nets across a `1.07 mm²` flat block.
- **Optimization Plan:**
  - Do **not** waste effort tweaking flat `FP_ExecCluster` RTL unless a specific subcore fails standalone.
  - Follow the Phase 4D hierarchical hardening strategy: run LibreLane on the 3 leaf macros (**`ACU_Core`**, **`FMA_Core`**, **`DIV_SQRT_Core`**) and verify each closes `>= 100 MHz` independently (historically monolithic `FPU` closed 9-corner GDSII at `105.8 MHz`).

---

### Modules 6–9 (P3): Internally-Clean Modules (`ROB`, `PRF_INT`, `L1I_Cache`, `RenameUnit`)
- **`ROB` (`+0.894 ns` R2R, `646.0k µm²`), `PRF_INT` (`+8.743 ns` R2R, `997.2k µm²`), `L1I_Cache` (`+6.371 ns` R2R, `265.0k µm²`), `RenameUnit` (`+1.145 ns` in2reg, `355.6k µm²`):**
  - All 4 have **zero `reg2reg` violations** in Mid-PnR.
  - Their only Tier 1 flags are standalone `reg2out` / `in2out` paths under the pessimistic `2.0 ns` in + `2.0 ns` out default SDC.
  - **Actions:**
    1. **`PRF_INT` & `IssueQueue` (Phase 4.5B Synergy):** Trimming `INT_ExecCluster` from `5× ALU -> 4× ALU` (`PRF_INT` `16R/10W -> 12R/7W` or `10R/6W`) will shrink `PRF_INT` from `~997k µm²` down to `~600–650k µm²` and cut its `raddr -> rdata` mux depth.
    2. **`ROB` (`reg2out` `-2.19 ns` on `comm_prd_old[11]`):** Check if `comm_*` outputs can be registered or simplified if needed during top-level core timing closure.
    3. **`RenameUnit` (`in2out` `-1.94 ns` on `rn_rd_arch -> rn_prd_new`):** Normal combinational RAT lookup + 4-wide bypass (`~5.7 ns` actual comb delay); naturally bounded by `ID -> RN` and `RN -> DISP` pipeline registers inside `RISCV_Core`.
    4. **Module-Specific SDCs (Optional for Standalone Macro Hardening):** Add realistic I/O delay SDCs in `LibreLane/constraints/<Module>.sdc` for any block hardened as a standalone macro.

---

## 3. Execution Order & Progress Checklist

1. [x] **Step 1 — `IssueQueue`** (`-27.87 ns` / `-8.941 ns` R2R → **`+0.131 ns` R2R (`101.3 MHz`) Mid-PnR**, `+1.358 ns` (`115.7 MHz`) Pre-PnR, `-41.3k µm²`, plus `flush_all` `in2out` fix; Formal PASS)
2. [x] **Step 2 — `LSQ`** (`-6.79 ns` / `-1.793 ns` R2R → **`+0.166 ns` R2R (`101.7 MHz`) Mid-PnR**, `+1.060 ns` (`111.9 MHz`) Pre-PnR, `-60.3k µm²` / `-23.2%` cells)
3. [x] **Step 3 — `BranchPredictor`** (`-4.822 ns` / `-1.201 ns` R2R → **0 R2R violations (`> 100 MHz` R2R)**, **`+0.278 ns` (`102.9 MHz`) Pre-PnR**, `-0.961 ns` overall Mid-PnR pre-resizer)
4. [x] **Step 4 — `L1D_Cache_64`** (`-0.969 ns` R2R → **`+0.962 ns` (`110.6 MHz`) Overall & R2R Mid-PnR PASS**, `+1.237 ns` (`114.1 MHz`) Pre-PnR; 10/10 C++ DV PASS)
5. [ ] **Step 5 — Leaf Compute Macro Check (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`) & Re-Run Full Formal + Batch PPA**
6. [ ] **Step 6 — Sync RTL Docs (`sv-doc-gen`) & Update `.agents/CONTEXT.md` Phase 4D Baseline**
