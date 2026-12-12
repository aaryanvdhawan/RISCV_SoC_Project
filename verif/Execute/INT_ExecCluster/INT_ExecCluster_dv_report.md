# Black-Box Design Verification Report: `INT_ExecCluster`

- **Module**: `INT_ExecCluster` (Stage: `Execute`)
- **Verification Mode**: Clean-Room Black-Box Verilator C++ DV (strict RTL isolation; no `.sv`/`.v` source inspection)
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/INT_ExecCluster.json`
  - `docs/RTL_Documentation.pdf` (`ALU`, `RV32M`, and `SRT_Radix4_Divider` submodule specs)
- **Verification Artifacts**:
  - Testbench: `verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp`
  - Representative Cycle-Collapsed Trace: `verif/Execute/INT_ExecCluster/INT_ExecCluster.trace` (seed `0xEDCB41F9`)
  - Regression Summary JSON: `verif/Execute/INT_ExecCluster/build/regress/summary.json`
  - Coverage Database: `verif/coverage_db.json`

---

## 1. Testbench Architecture

`verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp` implements the mandatory 4-layer black-box verification architecture using `verif/common/` utilities (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`):

1. **Generator (`INT_ExecCluster_Generator`)**: Combines deterministic directed/corner phases (Phases 1–6) with a seeded constrained-random and negative/GIGO stress phase (Phase 7, variable length via `dv::DvRng::pick_test_length(450, 850)`).
2. **Driver (`INT_ExecCluster_Driver`)**: Drives all 23 DUT input ports on `clk = 0` before each rising clock edge and assigns monotonically increasing `seq_id` values to active cycles.
3. **Passive Pin-Level Monitors (`INT_ExecCluster_InMonitor`, `INT_ExecCluster_OutMonitor`)**: Strictly decoupled observers holding only `const VINT_ExecCluster_dv* dut`. They passively sample settled pre-posedge input and output pins without referencing Generator or Driver state, and feed `dv::CycleTraceLogger` to produce cycle-collapsed, column-aligned traces.
4. **Checker / Scoreboard (`INT_ExecCluster_Checker`)**: Independent cycle-accurate golden reference model derived solely from the documented specification, modeling:
   - All 5 registered EX→WB ALU lanes (`ALU0..ALU4`), per-lane `alu_bmask` branch squash, and `flush_all` / synchronous `reset` clearing.
   - Port 3 conditional branch (`BEQ`..`BGEU` + undocumented `funct3` fallback) and unconditional jump (`JAL`/`JALR`) resolution, link address (`br_pc + 4`), misaligned taken target exception (`wb_br_exc_valid`, `wb_br_exc_tval`, `wb_br_mispred` suppression), and prediction checking.
   - Port 4 sharing (`muldiv_launch` suppressing `wb_alu_valid[4]`), lowest-indexed free-unit allocation (`muldiv_free[3:0]`, `muldiv_free_cnt`), all 4 independent `md_state_t` OoO shims (`MD_IDLE -> MD_LAUNCH -> MD_BUSY -> MD_SKID`), RV32M arithmetic and exact cycle latencies (3 cycles for `MUL*` and div-by-0 bypass; 20 cycles for `DIV/REM*` with `rs2 != 0`), kill-on-completion / safe drain, `br_clear_fire` bit clearing across all shim states, and 4→1 fixed-priority CDB arbitration (`0 > 1 > 2 > 3`).

---

## 2. Verification Plan & Functional Coverage Summary

| Phase | Verification Focus | Key Scenarios Verified |
| :--- | :--- | :--- |
| **Phase 1** | Reset & Quiescence | Synchronous active-high `reset` clearing `wb_alu_valid`, `wb_alu_rd_we`, `wb_br_*`, `wb_muldiv_valid`, and setting `muldiv_free = 4'b1111`, `muldiv_free_cnt = 4`. |
| **Phase 2** | 5× General ALU Lanes | All 10 valid `alu_op` encodings (`AND`, `OR`, `ADD`, `SLT`, `SLTU`, `SLL`, `XOR`, `SRA`, `SRL`, `SUB`) across all 5 lanes simultaneously, `INT32_CORNERS`, shift-amount `b[4:0]` masking, `rd_we`/`prd`/`rob_idx` propagation, and undocumented `alu_op` encodings returning `0`. |
| **Phase 3** | Port 3 Branch & Jump Unit | All 6 conditional branches (taken/not-taken, signed/unsigned boundaries, comparator independence from `alu_op[3]`), undocumented `br_funct3` (`010`/`011` → not taken), `JAL`/`JALR` (including `JALR` bit-0 masking and `pc+4` link writeback with `0xFFFFFFFC` wraparound), direction/target misprediction matrix (including ignored `pred_target` when predicted & resolved not-taken), misaligned taken exceptions (`exc_valid=1`, `mispred=0`, `tval=raw_target`), and misaligned not-taken branches (`exc_valid=0`). |
| **Phase 4** | ALU/Branch Squash & Flush | `flush_all` suppressing all 5 lanes and Port 3 branch; selective per-lane `br_resolve_mispred` across all 4 `ckpt_id` slots; non-squashing `br_resolve_mispred=0` and `br_resolve_valid=0` guards. |
| **Phase 5** | 4× RV32M Allocation & CDB Arbiter | All 8 RV32M ops (`MUL*`, `DIV/REM*`) including div-by-0 2-cycle bypass and `INT_MIN / -1` signed overflow; Port 4 `alu_valid[4]=0 && muldiv_launch=1` no-op; 4-unit fill (`0→1→2→3`) + 5th overflow-launch drop; multi-way `MD_SKID` contention and reverse-arrival arbitration proving strict `0 > 1 > 2 > 3` priority. |
| **Phase 6** | RV32M Shim FSM Kill & Clear Corners | Launch-cycle squash/flush/clear; `MD_LAUNCH` squash returning immediately to `MD_IDLE` on the next cycle; `MD_LAUNCH`, `MD_BUSY`, and `MD_SKID` `br_clear_fire` preventing subsequent mispredicts on reused `ckpt_id`; `MD_BUSY` squash draining safely through `rv32m_valid` without CDB writeback; exact `rv32m_valid`-cycle flush; `MD_SKID` selective squash bypassing to lower-priority unit on the same cycle; `MD_SKID` combinational `flush_all` suppression. |
| **Phase 7** | Constrained-Random & GIGO Stress | 450–850 randomized cycles per seed mixing all 5 ALU lanes, Port 3 branches/jumps, Port 4 RV32M ops, invalid encodings, overflow launches, random `br_resolve_*`, `flush_all`, and mid-flight synchronous `reset` pulses, followed by a 30-cycle drain. |

- **Functional Coverage Result**: **69 / 69 bins goal-met (100%)** across all ALU ops/lanes, branch types/outcomes/exceptions, RV32M ops/units/corners, shim FSM kill/clear/bypass transitions, and control/reset paths.

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run INT_ExecCluster --num-seeds 10 --vcd-on-fail --io-trace
```

- **Overall Status**: **PASS** (`10 / 10` seeds passed, `0` failures)
- **Total Sequences Verified**: **7,186** (`7,186` passed, `0` failed)
- **Total Wall Time**: `4.65s` (10 parallel workers)

| Seed | Status | Cycles | Sequences Verified | Passed | Failed | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0xEDCB41F9` | PASS | 1,155 | 749 | 749 | 0 | 0.03s |
| `0x9F7D3C8A` | PASS | 1,248 | 843 | 843 | 0 | 0.03s |
| `0xDDFCA89D` | PASS | 1,259 | 847 | 847 | 0 | 0.02s |
| `0xD7F632A9` | PASS | 1,201 | 788 | 788 | 0 | 0.03s |
| `0x64116B0D` | PASS | 1,215 | 801 | 801 | 0 | 0.03s |
| `0x017F94C0` | PASS | 982 | 576 | 576 | 0 | 0.03s |
| `0x58A4ED28` | PASS | 1,112 | 704 | 704 | 0 | 0.03s |
| `0xE41A469C` | PASS | 1,030 | 629 | 629 | 0 | 0.02s |
| `0x5A5D1E57` | PASS | 987 | 593 | 593 | 0 | 0.02s |
| `0xC0290879` | PASS | 1,053 | 656 | 656 | 0 | 0.02s |
| **Total** | **10/10 PASS** | **11,242** | **7,186** | **7,186** | **0** | **4.65s** |

---

## 4. Black-Box DV Findings

**None.** No functional, timing, handshake, arbitration, or specification discrepancies were observed across all 10 randomized seeds (7,186 verified sequences, 11,242 total simulation cycles).
