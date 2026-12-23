# Black-Box Design Verification Report: `INT_ExecCluster`

- **Module**: `INT_ExecCluster` (Stage: `Execute`)
- **Verification Mode**: Clean-Room Black-Box Verilator C++ DV (`update` run — strict RTL isolation; no `.sv`/`.v` source inspection)
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/INT_ExecCluster.json`
  - `docs/RTL_Documentation.pdf` (`ALU`, `RV32M`, and `SRT_Radix4_Divider` submodule specs)
- **Verification Artifacts**:
  - Testbench: `verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp`
  - Representative Cycle-Collapsed Trace: `verif/Execute/INT_ExecCluster/INT_ExecCluster.trace` (seed `0xA38EF6CD`)
  - Regression Summary JSON: `verif/Execute/INT_ExecCluster/build/regress/summary.json`
  - Coverage Database: `verif/coverage_db.json`

---

## 1. Testbench Architecture

`verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp` implements the mandatory 4-layer black-box verification architecture using `verif/common/` utilities (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`), updated to match the 4-ALU / 2-RV32M 2-way SMT hart-isolated specification:

1. **Generator (`INT_ExecCluster_Generator`)**: Combines deterministic directed/corner phases (Phases 1–6, including dedicated per-hart SMT isolation sequences) with a seeded constrained-random and negative/GIGO stress phase (Phase 7, variable length via `dv::DvRng::pick_test_length(450, 850)`).
2. **Driver (`INT_ExecCluster_Driver`)**: Drives all 25 non-clock DUT input ports on `clk = 0` before each rising clock edge (`reset`, 2-bit `flush_hart`, `br_resolve_valid`/`br_resolve_hart`/`br_resolve_mispred`/`br_resolve_ckpt_id`, 4-lane packed `alu_*` vectors with owning hart encoded in `rob_idx[5]`, Port 3 `br_*`, and Port 2 `muldiv_*`) and assigns monotonically increasing `seq_id` values to active cycles.
3. **Passive Pin-Level Monitors (`INT_ExecCluster_InMonitor`, `INT_ExecCluster_OutMonitor`)**: Strictly decoupled observers holding only `const VINT_ExecCluster_dv* dut`. They passively sample settled pre-posedge input and output pins without referencing Generator or Driver state, and feed `dv::CycleTraceLogger` to produce cycle-collapsed, column-aligned traces.
4. **Checker / Scoreboard (`INT_ExecCluster_Checker`)**: Independent cycle-accurate golden reference model derived solely from the documented specification, modeling:
   - All 4 registered EX→WB ALU lanes (`ALU0..ALU3`), per-hart owning tag (`alu_rob_idx[p*6 + 5]`), per-hart `flush_hart[hart]`, matching-hart `br_resolve_mispred` squash (`br_resolve_hart == hart`), and synchronous `reset` clearing.
   - Port 3 conditional branch (`BEQ`..`BGEU` + undocumented `funct3` fallback) and unconditional jump (`JAL`/`JALR`) resolution, link address (`br_pc + 4`), misaligned taken target exception (`wb_br_exc_valid`, `wb_br_exc_tval`, `wb_br_mispred` suppression), and prediction checking.
   - Port 2 sharing (`muldiv_launch` suppressing `wb_alu_valid[2]`), lowest-indexed free-unit allocation (`muldiv_free[1:0]`, `muldiv_free_cnt` in `0..2`), both independent `md_state_t` OoO shims (`MD_IDLE -> MD_LAUNCH -> MD_BUSY -> MD_SKID`), RV32M arithmetic and exact cycle latencies (3 cycles for `MUL*` and div-by-0 bypass; 20 cycles for `DIV/REM*` with `rs2 != 0`), per-hart kill-on-completion / safe drain (`md_rob_idx_q[u][5]`), matching-hart `br_clear_fire` bit clearing across all shim states without disturbing sibling hart `bmask` bits, and 2→1 fixed-priority CDB arbitration (`0 > 1`).

---

## 2. Verification Plan & Functional Coverage Summary

| Phase | Verification Focus | Key Scenarios Verified |
| :--- | :--- | :--- |
| **Phase 1** | Reset & Quiescence | Synchronous active-high `reset` clearing `wb_alu_valid`, `wb_alu_rd_we`, `wb_br_*`, `wb_muldiv_valid`, and setting `muldiv_free = 2'b11`, `muldiv_free_cnt = 2`. |
| **Phase 2** | 4× General ALU Lanes | All 10 valid `alu_op` encodings (`AND`, `OR`, `ADD`, `SLT`, `SLTU`, `SLL`, `XOR`, `SRA`, `SRL`, `SUB`) across all 4 lanes simultaneously, `INT32_CORNERS`, shift-amount `b[4:0]` masking, `rd_we`/`prd`/`rob_idx` propagation, lane isolation (`0..3`), and undocumented `alu_op` encodings returning `0`. |
| **Phase 3** | Port 3 Branch & Jump Unit | All 6 conditional branches (taken/not-taken, signed/unsigned boundaries, comparator independence from `alu_op[3]`), undocumented `br_funct3` (`010`/`011` → not taken), `JAL`/`JALR` (including `JALR` bit-0 masking and `pc+4` link writeback with `0xFFFFFFFC` wraparound), direction/target misprediction matrix (including ignored `pred_target` when predicted & resolved not-taken), misaligned taken exceptions (`exc_valid=1`, `mispred=0`, `tval=raw_target`), and misaligned not-taken branches (`exc_valid=0`). |
| **Phase 4** | Per-Hart ALU/Branch Squash & `flush_hart` | `flush_hart = 2'b11` suppressing both harts; `flush_hart = 2'b01` (Hart 0 only) and `flush_hart = 2'b10` (Hart 1 only) isolating sibling-hart ALU lanes and Port 3 branches; selective per-lane & per-hart `br_resolve_mispred` across all 4 `ckpt_id` slots and both harts (verifying sibling hart ops with identical `bmask` bits survive); non-squashing `br_resolve_mispred=0` and `br_resolve_valid=0` guards. |
| **Phase 5** | 2× RV32M Allocation & CDB Arbiter | All 8 RV32M ops (`MUL*`, `DIV/REM*`) including div-by-0 2-cycle bypass and `INT_MIN / -1` signed overflow launched via Port 2 concurrently with `ALU0/1/3`; Port 2 `alu_valid[2]=0 && muldiv_launch=1` no-op; 2-unit fill (`0→1`) + 3rd overflow-launch drop; 2-way `MD_SKID` contention and reverse-arrival arbitration proving strict `0 > 1` priority. |
| **Phase 6** | RV32M Shim FSM Kill, Clear & 2-Way SMT Isolation | Launch-cycle squash/flush/clear; `MD_LAUNCH` squash returning immediately to `MD_IDLE`; matching-hart `br_clear_fire` in `MD_IDLE`/`MD_LAUNCH`/`MD_BUSY`/`MD_SKID`; `MD_BUSY` squash draining safely without CDB writeback; exact `rv32m_valid`-cycle flush; `MD_SKID` selective squash bypassing to unit 1; dedicated cross-hart SMT isolation tests across launch, `MD_LAUNCH`, `MD_BUSY`, and `MD_SKID` (flush/mispred on Hart `h` leaving Hart `1-h` undisturbed, `MD_SKID` cross-hart CDB bypass, and cross-hart `br_clear_fire` non-interference). |
| **Phase 7** | Constrained-Random & GIGO Stress | 450–850 randomized cycles per seed mixing Hart 0 and Hart 1 ops (`rob_idx[5]`) across all 4 ALU lanes, Port 2 RV32M ops, Port 3 branches/jumps, invalid encodings, overflow launches, randomized `flush_hart` (`00`/`01`/`10`/`11`), randomized `br_resolve_hart` + `br_resolve_*`, and mid-flight synchronous `reset` pulses, followed by a 30-cycle drain. |

- **Functional Coverage Result**: **75 / 75 bins goal-met (100%)** across all ALU ops/lanes (`0..3`), branch types/outcomes/exceptions, RV32M ops/units (`0..1`)/corners, shim FSM kill/clear/bypass transitions, control/reset paths, and 2-way SMT per-hart isolation bins.

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run INT_ExecCluster --num-seeds 10 --vcd-on-fail --io-trace
```

- **Overall Status**: **PASS** (`10 / 10` seeds passed, `0` failures)
- **Total Sequences Verified**: **6,850** (`6,850` passed, `0` failed)
- **Total Wall Time**: `12.29s` (10 parallel workers)

| Seed | Status | Cycles | Sequences Verified | Passed | Failed | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0xA38EF6CD` | PASS | 1,318 | 654 | 654 | 0 | 0.05s |
| `0x47B2B770` | PASS | 1,376 | 726 | 726 | 0 | 0.05s |
| `0x6CEB3294` | PASS | 1,239 | 599 | 599 | 0 | 0.04s |
| `0x2ED4DE2C` | PASS | 1,335 | 685 | 685 | 0 | 0.04s |
| `0xDB3028F1` | PASS | 1,286 | 637 | 637 | 0 | 0.05s |
| `0x9B52EB76` | PASS | 1,482 | 819 | 819 | 0 | 0.03s |
| `0x30D7CA72` | PASS | 1,233 | 587 | 587 | 0 | 0.03s |
| `0x7DB6F125` | PASS | 1,585 | 924 | 924 | 0 | 0.04s |
| `0x7DBD4433` | PASS | 1,250 | 609 | 609 | 0 | 0.03s |
| `0x78B810F7` | PASS | 1,250 | 610 | 610 | 0 | 0.04s |
| **Total** | **10/10 PASS** | **13,354** | **6,850** | **6,850** | **0** | **12.29s** |

---

## 4. Black-Box DV Findings

**None.** No functional, timing, handshake, arbitration, or 2-way SMT hart-isolation discrepancies were observed across all 10 randomized seeds (6,850 verified sequences, 13,354 total simulation cycles).
