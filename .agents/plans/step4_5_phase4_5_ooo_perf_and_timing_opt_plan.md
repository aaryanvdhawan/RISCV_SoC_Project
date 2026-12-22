# Phase 4.5 Implementation Plan: Out-of-Order IPC, AMAT & Sky130 `IPC × Fmax` Microarchitectural Optimization

> **Scheduling & Precondition:** Execute **after** Phase 4D Physical Design (PD) baseline analysis, macro hardening, and core floorplanning complete, so every microarchitectural trade-off (execution width, CDB/PRF fanout, bypass depth) is guided by real Sky130 post-CTS timing, congestion, and area numbers.

---

## 1. Goal Description & Verified Baseline

Phase 4A–4C delivered a verified 4-wide, 10-stage Out-of-Order `RV32IMFD`+`Sv32` core (`OutOfOrderCore` @ `368d289`, 36/36 ISA + 10/10 random RV32IMFD lockstep co-sim PASS). Side-by-side benchmarking against the Phase 3 in-order baseline (`main` @ `6445ac8`) on identical assembled `.hex` workloads established our starting point:

### Verified In-Order (`main`) vs. OoO (`OutOfOrderCore`) Baseline
| Benchmark | AXI Profile | In-Order Cycles | In-Order IPC | OoO Cycles | OoO IPC | Speedup |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: |
| `10_l2_cache_amat.S` (8 KB streaming, 2,048 ops) | `fast` | 45,443 | 0.216 | 24,883 | 0.398 | **1.83×** |
| `10_l2_cache_amat.S` | `slow_wr` | 45,457 | 0.216 | 24,911 | 0.398 | **1.82×** |
| `10_l2_cache_amat.S` | `rand_bp` | 45,270 | 0.217 | 26,604 | 0.373 | **1.70×** |
| `rand_rv32imfd` 5-seed avg (~5.1k insns, heavy DIV/FP/CSR/mem) | `fast` | 24,708 | 0.205 | 7,647 | 0.672 | **3.23×** |
| `12_ooo_hazards.S` inner 64-iter ALU ILP kernel | `fast` | *(fails `IPC > 1`)* | ≤ 1.00 | — | **1.71** | — |

### Diagnosed Architectural Bottlenecks
1. **3-Cycle Dependent ALU Wakeup Latency (Biggest IPC Cap):**
   In `rtl/Top_Level/RISCV_Core.sv` + `rtl/Execute/INT_ExecCluster.sv`, `wb_alu_valid` is registered at the end of `EX`, so a dependent ALU chain takes **3 cycles** issue-to-issue (`ISS/PRF read → RR_q → EX ALU → WB_q → CDB wakeup + PRF write → next ISS`) instead of 1 cycle. Dependent L1D-hit loads take ~6–7 cycles.
2. **Over-Provisioned Execution/CDB Width vs. 4-Wide Front-End (Timing & Area Tax):**
   `INT_ExecCluster` has **5× ALU** + **4× RV32M**, driving a `16R/10W` FF-based `PRF_INT` and a **10-port CDB wakeup CAM** across `u_iq_int` (20e), `u_iq_fp` (16e), and `u_iq_mem` (12e). Because fetch/decode/rename/commit are 4-wide, the 5th ALU lane is rarely saturated while inflating PRF mux depth, CDB routing congestion, and IQ wakeup area on Sky130.
3. **No L1D Hardware Prefetcher (AMAT Cap):**
   Only `L2_Cache` has an OBL prefetcher. Streaming workloads larger than 4 KB L1D (like `10_l2_cache_amat.S`) still pay a full L1D-miss → L2-hit round-trip (`~12.1 cyc/op` effective) on every 16 B line.
4. **1-Wide Memory Issue & Conservative Aliasing Replay:**
   `u_iq_mem` is 1-wide (`12e / 2D / 1I`) feeding an `8 LQ / 8 SQ` `LSQ`, and address-aliasing loads against in-flight stores trigger full ROB-head replays (`ld_inflight_replay_q`).
5. **Stage-9 (`WB`) Branch Mispredict Redirect:**
   Branch mispredicts currently redirect from `WB` (Stage 9) instead of `EX` (Stage 8), adding +1 cycle to every mispredict penalty.

**Phase 4.5 Objective:** Maximize **`BIPS = IPC × Fmax`** on Sky130 by measuring clean per-kernel IPC/AMAT first, then applying targeted PD-informed width right-sizing + wakeup/bypass + L1D prefetching + LSU/branch optimizations.

---

## 2. Sub-Phase Execution Order

```mermaid
flowchart LR
    P45A["4.5A: Pure-Kernel<br/>IPC + AMAT Microbenchmark<br/>& Branch Compare CLI"] --> P45B["4.5B: PD-Guided Width<br/>Right-Sizing<br/>(PRF/CDB/ALU Trim)"]
    P45B --> P45C["4.5C: Early Wakeup<br/>& EX/WB Bypass<br/>(3c -> 2c -> 1c ALU)"]
    P45C --> P45D["4.5D: L1D Stride/OBL<br/>Prefetcher + LSQ/Branch<br/>Latency Polish"]
    P45D --> P45E["4.5E: Regression,<br/>Formal, Co-Sim &<br/>Sky130 Tier 1/2 Signoff"]
```

---

## 3. Proposed Changes

### Sub-Phase 4.5A: Pure-Kernel Microbenchmark & Automated Branch Comparison Tool

#### [NEW] `tests/isa/13_perf_kernels.S`
Self-checking `RV32IMFD` microbenchmark suite that brackets each kernel with `rdcycle` (`mcycle`) and `rdinstret` (`minstret`) CSRs — completely isolating steady-state kernel behavior from BootROM and cold-start noise — and writes summary telemetry to a reserved scratch RAM table before asserting `tohost = 1`:
1. **Kernel 1 — Dependent ALU Chain (`ADD` serial dependency, 512 ops):** Directly measures effective ALU issue-to-issue latency (`cycles / ops`: baseline `~3.0`, target `~1.0` after 4.5C).
2. **Kernel 2 — Wide Independent ALU ILP (4-way unrolled independent chains, 1,024 ops):** Measures peak superscalar integer IPC (target `≥ 2.5–3.2 IPC`).
3. **Kernel 3 — Mixed ALU + FP FMA/ACU Throughput:** Measures concurrent INT + FP cluster utilization without `div`/`fsqrt` domination.
4. **Kernel 4 — L1D Hit AMAT Ladder (2 KB working set, pointer-chase & stride-16B):** Isolates true L1D load-to-use latency (pointer chase) and L1D hit bandwidth.
5. **Kernel 5 — L2 Hit Streaming AMAT (8 KB working set, 512 × 16 B lines, warm L2):** Isolates L1D-miss → L2-hit AMAT with and without L1D prefetching.
6. **Kernel 6 — DRAM Miss Streaming AMAT (32 KB working set, exceeds 16 KB L2):** Isolates full L1D → L2 → AXI4 DRAM miss latency under `fast` and `rand_bp`.
7. **Kernel 7 — Predictable vs. Unpredictable Branch Loop:** Quantifies branch predictor accuracy and per-mispredict recovery penalty (cycles).

#### [NEW] `scripts/compare_perf.py`
Lightweight CLI helper (using `git archive <ref> | tar -x -C /tmp/...` so the working tree is never dirtied) to benchmark any two git refs (default: `main` vs `HEAD`) on identical `.hex` binaries and print a formatted Markdown table of `Cycles`, `Retired`, `IPC`, `AMAT (cyc/op)`, and `Speedup`.

---

### Sub-Phase 4.5B: PD-Guided Width Right-Sizing (Timing & Area Recovery)

*Exact parameter choices locked using Phase 4D Tier 1 STA/area reports:*
- **Evaluate trimming `INT_ExecCluster` from `5× ALU` → `3×` or `4× ALU`** (`rtl/Execute/INT_ExecCluster.sv`, `rtl/Top_Level/RISCV_Core.sv`).
  - Keep `4× RV32M` (or trim to `2× RV32M` if Phase 4D shows `4× RV32M` dominates core die area with minimal utilization).
- **Shrink `PRF_INT` ports accordingly** (`16R/10W` → `10R/6W` or `12R/7W` in `rtl/Execute/PRF_INT.sv` & `RISCV_Core.sv`) and reduce CDB broadcast ports (`10` → `6–7`) across `u_iq_int`, `u_iq_fp`, and `u_iq_mem`.
- **Expected Impact:** ~30–40% reduction in PRF read-mux and IQ wakeup CAM area/routing congestion; higher Sky130 Fmax; `< 2%` IPC impact on 4-wide front-end workloads; frees timing budget for 4.5C.

---

### Sub-Phase 4.5C: Early Wakeup & Operand Bypass (3-Cycle → 1–2-Cycle ALU Latency)

Implement in two gated stages, verifying Sky130 Tier 1 STA after each:
1. **Stage 1 (Timing-Safe 2-Cycle Latency):**
   - Broadcast single-cycle ALU wakeup tags one cycle earlier (from `RR`/`EX` `rr_int_prd_q` instead of `WB` `wb_alu_prd`) into `u_iq_int` / `u_iq_mem`.
   - Add a `WB → RR` bypass mux at `PRF_INT` read outputs so woken consumers grab the result directly from `wb_alu_data` during `RR` without waiting an extra cycle for PRF write-then-read.
2. **Stage 2 (1-Cycle Back-to-Back ALU, if Sky130 Tier 1 STA retains ≥ 100 MHz):**
   - Speculatively broadcast `iq_int_iss_prd` for single-cycle ALU ops at `ISS` (non-muldiv, non-branch-squashed).
   - Add an `EX → EX` operand bypass mux ahead of the 3–4 ALU inputs in `INT_ExecCluster.sv`.
   - Keep `RV32M`, `FP_ExecCluster`, and `L1D` on standard non-speculative CDB wakeup so variable-latency units never cause speculative replay storms.

---

### Sub-Phase 4.5D: L1D Hardware Prefetcher, LSQ Throughput & Early Branch Redirect

1. **L1D Next-Line / Stride Prefetcher (`rtl/Memory/L1D_Cache_64.sv`):**
   - Add a small **2–4 entry PC- or address-indexed stride/next-line prefetcher** that triggers a background prefetch allocation into `L1D_Cache_64`'s existing 4-entry MSHR table *only when* at least 1 MSHR is free and no demand miss is pending.
   - Clamp prefetches to the 4 KB page boundary (`addr[11:4] != 8'hFF`) to preserve Zero-Synonym VIPT and avoid speculative page faults / D-TLB walks.
   - **Zero critical-path impact** (fully registered background FSM); target **1.5–2×** additional speedup on `10_l2_cache_amat.S` and Kernel 5/6.
2. **LSQ & Memory Issue Tuning (`rtl/Memory/LSQ.sv`, `rtl/Top_Level/RISCV_Core.sv`):**
   - Evaluate expanding `LSQ` from `8 LQ / 8 SQ` → `12` or `16` entries if PD area permits, and splitting Load AGU / Store AGU issue (or non-blocking store-to-load forwarding for matching in-flight stores to minimize `ld_inflight_replay_q` ROB-head flushes).
3. **EX-Stage Branch Mispredict Redirect:**
   - Move `br_mispred_fire` / `rob_br_flush_valid` redirect launch from `WB` (Stage 9) to `EX` (Stage 8) when timing permits, saving 1 cycle on every branch mispredict.

---

## 4. Verification & Signoff Plan (Sub-Phase 4.5E)

Every sub-phase must pass the full 4-Tier Verification Stack before merging:
1. **Lint:** `./flow.py verilator lint` (0 errors, synthesis port list verified without `-DSIMULATION`).
2. **SymbiYosys Formal:** `./flow.py sby` (all 13 suites PASS, updating `IssueQueue` / `LSQ` / `ROB` / `RenameUnit` formal properties for any port/depth changes).
3. **Black-Box C++ Unit DV:** `python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10` (via `clean_dv_workflow.py` after updating `docs/rtl_docs_db/` with `sv-doc-gen`).
4. **System Co-Sim & Perf Regression:**
   - `./flow.py sys-sim --cosim --all-modes` (all ISA tests + `13_perf_kernels.S` PASS).
   - `./flow.py sys-sim --cosim --random 10 --max-cycles 200000` (0 ISS divergences).
   - `python3 scripts/compare_perf.py main HEAD` (document exact IPC, AMAT, and `IPC × Fmax` gains in `.agents/CONTEXT.md`).
5. **Sky130 Tier 1 / Tier 2 PPA Check:** Re-run LibreLane Tier 1 on modified leaf macros (`INT_ExecCluster`, `PRF_INT`, `IssueQueue`, `L1D_Cache_64`, `LSQ`) and core tile to confirm **`IPC × Fmax`** strictly improves over the Phase 4D baseline.
