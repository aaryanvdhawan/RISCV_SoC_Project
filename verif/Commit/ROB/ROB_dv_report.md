# Black-Box Design Verification Report: `ROB` (Commit)

## 1. Verification Summary

| Metric | Result |
| :--- | :--- |
| **Target Module** | `ROB` (`Commit`) |
| **Verification Mode** | Clean-Room Black-Box C++ Verilator DV |
| **Specification Sources** | `docs/rtl_docs_db/Commit/ROB.json`, `docs/RTL_Documentation.pdf` |
| **Testbench** | `verif/Commit/ROB/ROB_tb.cpp` |
| **Representative Trace** | `verif/Commit/ROB/ROB.trace` (Seed `0x0067D56E`) |
| **Regression Summary JSON** | `verif/Commit/ROB/build/regress/summary.json` |
| **Seeds Run / Passed / Failed** | **10 / 10 / 0** (`PASS`) |
| **Total Sequences Verified** | **18,500** (18,500 passed, 0 failed) |
| **Black-Box Coverage Bins** | **59 / 59** goal-met (`100%`, recorded in `verif/coverage_db.json`) |
| **Black-Box DV Findings** | None (0 mismatches against specification) |

---

## 2. Layered Testbench Architecture

`verif/Commit/ROB/ROB_tb.cpp` implements a strictly black-box 4-component verification environment derived solely from `docs/rtl_docs_db/Commit/ROB.json`:

1. **Generator (`ROB_Generator`)**: Combines 11 directed & corner-case verification suites (`T1`–`T11`) with a seeded constrained-random and adversarial stress phase (`T12`, 1,200–1,800 cycles per seed via `dv::DvRng` and `dv::WeightedPicker`). Uses its own internal stimulus-planning tracker to generate valid in-flight WB targets, branch mispredicts, serialized completions, and negative/GIGO injections without sharing state with the Checker.
2. **Driver (`ROB_Driver`)**: Pops cycle stimulus transactions, assigns monotonic `seq_id`, and drives all 39 DUT input ports (`alloc_*`, 9 per-cluster `wb_*` ports, `head_serial_*`, `irq_*`, and synchronous `reset`).
3. **Passive Pin-Level Monitors (`ROB_InMonitor`, `ROB_OutMonitor`)**: Strictly decoupled observers holding only `const VROB_dv* dut`. Sample all input and output pins prior to each rising clock edge and feed cycle-collapsed activity into `dv::CycleTraceLogger`.
4. **Checker / Scoreboard (`ROB_Checker`)**: Maintains an independent spec-derived 64-entry circular ROB golden reference model (`RobGoldenState`) checking every combinational and registered output port on every cycle (`rob_count`, `rob_empty`, `rob_full`, `alloc_ready`, `alloc_rob_idx`, `rob_head_*`, `comm_*`, `comm_fflags`, `trap_*`, `replay_*`, `serial_flush_valid`, `br_flush_*`), advancing state on each posedge, and recording 59 functional coverage bins via `dv::CoverageCollector`.

---

## 3. Test Plan & Coverage Matrix

| Suite | Scope & Verified Behaviors | Status |
| :--- | :--- | :---: |
| **T1: Reset & Empty Idle** | Synchronous active-high reset clears `head_q`/`tail_q`/`count_q`/`mem_valid`/`mem_ready`; `irq_pending=1` while ROB is empty does not assert `trap_flush_valid`. | PASS |
| **T2: 4-Wide Masked Allocation** | All 16 `alloc_valid[3:0]` masks (`0x0`–`0xF`, contiguous and sparse) prefix-popcount compaction onto `alloc_rob_idx` and full metadata round-trip at commit (`pc`, `rd_we`, `rd_is_fp`, `rd_arch`, `prd_new`, `prd_old`, `is_store`, `is_branch`). | PASS |
| **T3: Capacity, Registered Backpressure & Wrap-Around** | Exact `alloc_ready = (count_q <= 60)` threshold across occupancies `60, 61, 62, 63, 64`; allocation rejection when `count_q > 60` even during simultaneous 4-wide commit; circular wrap-around across `63 -> 0`. | PASS |
| **T4: 9 Concurrent WB Ports & OoO Completion** | All 9 writeback ports (`5x INT ALU`, `1x RV32M`, `2x FP`, `1x LSU`) firing simultaneously out-of-order; commit stalls behind unready head, then retires contiguously 1..4 lanes/cycle. | PASS |
| **T5: FP `comm_fflags` Accumulation** | Bitwise-OR accumulation across 1..4 retiring FP lanes (`mem_rd_is_fp == 1`); exclusion of INT-destination ops (`mem_rd_is_fp == 0`) with non-zero FP port `fflags`; no leakage from stalled younger FP entries. | PASS |
| **T6: Frontend/Decode Exceptions** | `alloc_exc_valid` immediately sets `mem_ready=1` at allocation; older ready lanes retire and stop before the faulting lane; precise `trap_flush_valid` (`trap_is_irq=0`, stored cause/tval) clears ROB next cycle. | PASS |
| **T7: Execution Exceptions & LSU Replay** | ALU3 misaligned branch target exception (`wb_br_exc_valid=1`, `cause=0`, suppressing `br_flush_valid` even when `wb_br_mispred=1`); LSU memory fault (`wb_lsu_exc_valid`); LSU memory-order replay (`wb_lsu_replay`, `replay_flush_valid`, `replay_pc`); Sync Exception beats Replay when both set. | PASS |
| **T8: Serialized Head Ops** | Blocking younger ready lanes behind serialized op; stalling while `head_serial_done=0` even if `head_serial_flush`/`head_serial_exc_valid` asserted; lone Lane-0 commit (`head_serial_flush=0`); Lane-0 commit + full ROB clear (`head_serial_flush=1`, suppressing concurrent alloc and `br_flush_valid`); serialized exception beats flush; stored `alloc_exc_valid` beats `head_serial_exc_*`. | PASS |
| **T9: Head Priority Matrix** | Strict priority `Async IRQ > Sync Exception > Memory-Order Replay > Commit`; `irq_pending` preempts unready head, sync exception, replay, and suppresses concurrent `br_flush_valid` and `do_alloc`; `trap_tval == 0` on IRQ. | PASS |
| **T10: 1-Cycle Branch Tail Rollback** | Rollback at `head_q` (`count_q -> 1`), middle, full ROB (`count_q == 64`), and wrap-around `63 -> 0`; simultaneous 1..4-wide older commits (`head_next == wb_br_idx` and `head_next < wb_br_idx`), older WB retained, younger WB squashed, concurrent alloc suppressed, all 4 `br_flush_ckpt_id` values (`0..3`), sparse wrap-around alloc (`0b1011` at `tail_q=62`). | PASS |
| **T11: Negative / GIGO Robustness** | Stale WB targeting invalid/retired/squashed slots ignored across all ports; duplicate WB targeting already-ready slots ignored without overwriting `fflags`, `exc_*`, `replay`, or triggering `br_flush_valid`; mid-flight synchronous reset recovers cleanly. | PASS |
| **T12: Seeded Constrained-Random Stress** | 10 independent 32-bit seeds exercising 1,200–1,800 randomized cycles each (total 18,500 verified sequences) across all occupancy levels, wrap-arounds, concurrent WB/commit/alloc/flush collisions, GIGO injections, and mid-flight resets. | PASS |

---

## 4. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run ROB --num-seeds 10 --vcd-on-fail --io-trace
```

| # | Seed | Sequences Verified | Passed | Failed | Cycles | Status |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `0x0067D56E` | 2,210 | 2,210 | 0 | 2,220 | PASS |
| 2 | `0x389DBE89` | 1,630 | 1,630 | 0 | 1,649 | PASS |
| 3 | `0xC3DCA87F` | 1,718 | 1,718 | 0 | 1,734 | PASS |
| 4 | `0x6F6E8E9A` | 2,098 | 2,098 | 0 | 2,115 | PASS |
| 5 | `0x4FEE1710` | 1,746 | 1,746 | 0 | 1,773 | PASS |
| 6 | `0xFAAAABB8` | 2,025 | 2,025 | 0 | 2,050 | PASS |
| 7 | `0xF67D96B9` | 1,678 | 1,678 | 0 | 1,699 | PASS |
| 8 | `0xD4BA1A0C` | 1,604 | 1,604 | 0 | 1,620 | PASS |
| 9 | `0x8642C795` | 1,628 | 1,628 | 0 | 1,644 | PASS |
| 10 | `0x1863069C` | 2,163 | 2,163 | 0 | 2,185 | PASS |
| **Total** | **10 seeds** | **18,500** | **18,500** | **0** | **18,689** | **PASS** |

---

## 5. Black-Box DV Findings

No discrepancies or specification violations were observed across all 10 seeds (18,500 verified sequences, 59/59 functional coverage bins met).
