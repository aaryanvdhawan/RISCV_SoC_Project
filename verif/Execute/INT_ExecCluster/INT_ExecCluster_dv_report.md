# Black-Box Design Verification Report: `INT_ExecCluster`

- **Module**: `INT_ExecCluster` (Stage: `Execute`)
- **Verification Mode**: Clean-Room Black-Box Verilator C++ DV (`update` run — strict RTL isolation; no `.sv`/`.v` source inspection)
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/INT_ExecCluster.json`
  - `docs/RTL_Documentation.pdf` (`ALU`, `RV32M`, and `SRT_Radix4_Divider` submodule specs)
- **Verification Artifacts**:
  - Testbench: `verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp`
  - Representative Cycle-Collapsed Trace: `verif/Execute/INT_ExecCluster/INT_ExecCluster.trace` (seed `0xE2BF9465`)
  - Regression Summary JSON: `verif/Execute/INT_ExecCluster/build/regress/summary.json`
  - Coverage Database: `verif/coverage_db.json`

---

## 1. Testbench Architecture

`verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp` implements the mandatory 4-layer black-box verification architecture using `verif/common/` utilities (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`), updated to match the 4-ALU / 2-RV32M specification:

1. **Generator (`INT_ExecCluster_Generator`)**: Combines deterministic directed/corner phases (Phases 1–6) with a seeded constrained-random and negative/GIGO stress phase (Phase 7, variable length via `dv::DvRng::pick_test_length(450, 850)`).
2. **Driver (`INT_ExecCluster_Driver`)**: Drives all 23 DUT input ports on `clk = 0` before each rising clock edge (4-lane packed `alu_*` vectors, Port 3 `br_*`, Port 2 `muldiv_*`, and control/squash/flush pins) and assigns monotonically increasing `seq_id` values to active cycles.
3. **Passive Pin-Level Monitors (`INT_ExecCluster_InMonitor`, `INT_ExecCluster_OutMonitor`)**: Strictly decoupled observers holding only `const VINT_ExecCluster_dv* dut`. They passively sample settled pre-posedge input and output pins without referencing Generator or Driver state, and feed `dv::CycleTraceLogger` to produce cycle-collapsed, column-aligned traces.
4. **Checker / Scoreboard (`INT_ExecCluster_Checker`)**: Independent cycle-accurate golden reference model derived solely from the documented specification, modeling:
   - All 4 registered EX→WB ALU lanes (`ALU0..ALU3`), per-lane `alu_bmask` branch squash, and `flush_all` / synchronous `reset` clearing.
   - Port 3 conditional branch (`BEQ`..`BGEU` + undocumented `funct3` fallback) and unconditional jump (`JAL`/`JALR`) resolution, link address (`br_pc + 4`), misaligned taken target exception (`wb_br_exc_valid`, `wb_br_exc_tval`, `wb_br_mispred` suppression), and prediction checking.
   - Port 2 sharing (`muldiv_launch` suppressing `wb_alu_valid[2]`), lowest-indexed free-unit allocation (`muldiv_free[1:0]`, `muldiv_free_cnt` in `0..2`), both independent `md_state_t` OoO shims (`MD_IDLE -> MD_LAUNCH -> MD_BUSY -> MD_SKID`), RV32M arithmetic and exact cycle latencies (3 cycles for `MUL*` and div-by-0 bypass; 20 cycles for `DIV/REM*` with `rs2 != 0`), kill-on-completion / safe drain, `br_clear_fire` bit clearing across all shim states, and 2→1 fixed-priority CDB arbitration (`0 > 1`).

---

## 2. Verification Plan & Functional Coverage Summary

| Phase | Verification Focus | Key Scenarios Verified |
| :--- | :--- | :--- |
| **Phase 1** | Reset & Quiescence | Synchronous active-high `reset` clearing `wb_alu_valid`, `wb_alu_rd_we`, `wb_br_*`, `wb_muldiv_valid`, and setting `muldiv_free = 2'b11`, `muldiv_free_cnt = 2`. |
| **Phase 2** | 4× General ALU Lanes | All 10 valid `alu_op` encodings (`AND`, `OR`, `ADD`, `SLT`, `SLTU`, `SLL`, `XOR`, `SRA`, `SRL`, `SUB`) across all 4 lanes simultaneously, `INT32_CORNERS`, shift-amount `b[4:0]` masking, `rd_we`/`prd`/`rob_idx` propagation, lane isolation (`0..3`), and undocumented `alu_op` encodings returning `0`. |
| **Phase 3** | Port 3 Branch & Jump Unit | All 6 conditional branches (taken/not-taken, signed/unsigned boundaries, comparator independence from `alu_op[3]`), undocumented `br_funct3` (`010`/`011` → not taken), `JAL`/`JALR` (including `JALR` bit-0 masking and `pc+4` link writeback with `0xFFFFFFFC` wraparound), direction/target misprediction matrix (including ignored `pred_target` when predicted & resolved not-taken), misaligned taken exceptions (`exc_valid=1`, `mispred=0`, `tval=raw_target`), and misaligned not-taken branches (`exc_valid=0`). |
| **Phase 4** | ALU/Branch Squash & Flush | `flush_all` suppressing all 4 lanes and Port 3 branch; selective per-lane `br_resolve_mispred` across all 4 `ckpt_id` slots (alternating masks so all 4 lanes both squash and survive); non-squashing `br_resolve_mispred=0` and `br_resolve_valid=0` guards. |
| **Phase 5** | 2× RV32M Allocation & CDB Arbiter | All 8 RV32M ops (`MUL*`, `DIV/REM*`) including div-by-0 2-cycle bypass and `INT_MIN / -1` signed overflow launched via Port 2 concurrently with `ALU0/1/3`; Port 2 `alu_valid[2]=0 && muldiv_launch=1` no-op; 2-unit fill (`0→1`) + 3rd overflow-launch drop; 2-way `MD_SKID` contention and reverse-arrival arbitration proving strict `0 > 1` priority. |
| **Phase 6** | RV32M Shim FSM Kill & Clear Corners | Launch-cycle squash/flush/clear; `MD_LAUNCH` squash returning immediately to `MD_IDLE` on the next cycle; `MD_LAUNCH`, `MD_BUSY`, and `MD_SKID` `br_clear_fire` preventing subsequent mispredicts on reused `ckpt_id`; `MD_BUSY` squash draining safely through `rv32m_valid` without CDB writeback; exact `rv32m_valid`-cycle flush; `MD_SKID` selective squash bypassing to unit 1 on the same cycle; `MD_SKID` combinational `flush_all` suppression. |
| **Phase 7** | Constrained-Random & GIGO Stress | 450–850 randomized cycles per seed mixing all 4 ALU lanes, Port 2 RV32M ops, Port 3 branches/jumps, invalid encodings, overflow launches, random `br_resolve_*`, `flush_all`, and mid-flight synchronous `reset` pulses, followed by a 30-cycle drain. |

- **Functional Coverage Result**: **63 / 63 bins goal-met (100%)** across all ALU ops/lanes (`0..3`), branch types/outcomes/exceptions, RV32M ops/units (`0..1`)/corners, shim FSM kill/clear/bypass transitions, and control/reset paths.

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run INT_ExecCluster --num-seeds 10 --vcd-on-fail --io-trace
```

- **Overall Status**: **PASS** (`10 / 10` seeds passed, `0` failures)
- **Total Sequences Verified**: **7,651** (`7,651` passed, `0` failed)
- **Total Wall Time**: `9.16s` (10 parallel workers)

| Seed | Status | Cycles | Sequences Verified | Passed | Failed | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0xE2BF9465` | PASS | 1,325 | 850 | 850 | 0 | 0.03s |
| `0x37D28BFB` | PASS | 1,280 | 807 | 807 | 0 | 0.03s |
| `0xF6FA1EAB` | PASS | 1,261 | 787 | 787 | 0 | 0.03s |
| `0x252C2424` | PASS | 1,332 | 853 | 853 | 0 | 0.03s |
| `0x212FDAF7` | PASS | 1,051 | 591 | 591 | 0 | 0.03s |
| `0x6BEFDD9E` | PASS | 1,177 | 711 | 711 | 0 | 0.03s |
| `0x1EC90F3A` | PASS | 1,252 | 790 | 790 | 0 | 0.03s |
| `0x10BB0ABE` | PASS | 1,067 | 609 | 609 | 0 | 0.04s |
| `0x25DB2418` | PASS | 1,375 | 892 | 892 | 0 | 0.03s |
| `0x8733B079` | PASS | 1,225 | 761 | 761 | 0 | 0.03s |
| **Total** | **10/10 PASS** | **12,345** | **7,651** | **7,651** | **0** | **9.16s** |

---

## 4. Black-Box DV Findings

**None.** No functional, timing, handshake, arbitration, or specification discrepancies were observed across all 10 randomized seeds (7,651 verified sequences, 12,345 total simulation cycles).
