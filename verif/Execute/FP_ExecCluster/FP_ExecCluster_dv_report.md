# Black-Box Design Verification Report: `FP_ExecCluster`

- **Module Under Test**: `FP_ExecCluster` (Stage: `Execute`)
- **Specification Source**: `docs/rtl_docs_db/Execute/FP_ExecCluster.json` & `docs/RTL_Documentation.pdf`
- **Testbench**: `verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp`
- **Representative Trace**: `verif/Execute/FP_ExecCluster/FP_ExecCluster.trace` (Seed `0xEC0F4191`)
- **Regression Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FP_ExecCluster --num-seeds 10 --vcd-on-fail --io-trace`
- **Overall Status**: **PASS** (`10 / 10` seeds passed, `7,040` sequences verified, `0` failures, `118 / 118` functional coverage bins goal-met)

---

## 1. Layered Black-Box Verification Architecture

The testbench at `verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp` was updated strictly from `docs/rtl_docs_db/Execute/FP_ExecCluster.json` without inspecting any RTL source files:

1. **Generator (`FP_ExecCluster_Generator`)**: Combines 6 directed verification phases (single-op IEEE-754 coverage, 2-wide/7-subcore concurrency, 7->2 CDB fixed-priority collision stress, dedicated Port-1 FP-destination-only CDB arbitration & INT-skipping/blocking scenarios, speculative branch resolution/`flush_all`/mid-flight reset, and negative/`DOC_ERROR`/`PURE_GIGO` tests) followed by a variable-length seeded constrained-random OoO stress phase (`dv::DvRng::pick_test_length(450, 850)`) with boosted INT-destination traffic.
2. **Driver (`FP_ExecCluster_Driver`)**: Drives DUT inputs on the falling clock edge, assigns monotonic sequence IDs, and manages a 64-entry ROB index pool that tracks only accepted launches and reclaims entries on CDB completions and speculative squashes/flushes (preventing ROB index exhaustion/aliasing across long ignored-launch streaks).
3. **Passive Pin Monitors (`FP_ExecCluster_InMonitor`, `FP_ExecCluster_OutMonitor`)**: Strictly read-only `const VFP_ExecCluster_dv*` pin observers decoupled from Generator and Driver state, sampling all input/output ports prior to every rising clock edge and logging cycle-collapsed activity (including per-lane destination domain `I`/`F`) to `verif/Execute/FP_ExecCluster/FP_ExecCluster.trace`.
4. **Independent Checker / Scoreboard (`FP_ExecCluster_Checker`)**: Models all 7 unified subcore slots (`S0..S1: DIV`, `S2..S3: FMA`, `S4..S6: ACU`), verifies per-cycle `subcore_free` and `*_free_cnt` consistency, slot allocation order, CDB validity and strict fixed-priority arbitration (`DIV0 > DIV1 > FMA0 > FMA1 > ACU0 > ACU1 > ACU2`), **Port 1 FP-destination-only gating (`wb_fp_rd_is_int[1] == 0` whenever `wb_fp_valid[1] == 1`, capping FP->INT retirements at 1/cycle on Port 0, skipping intermediate INT-dest slots to grant lower-priority FP-dest slots on Port 1, and holding ungranted INT-dest slots in `FP_SKID`)**, speculative `bmask` clear/squash and `flush_all` kill-on-completion invariants, sideband metadata preservation (`prd`, `rd_we`, `rd_is_int`, `rob_idx`), and bit-exact IEEE-754 results/flags via `verif/common/fp_golden.hpp`.

---

## 2. Verification Test Plan & Functional Coverage (`118 / 118` Bins)

| Phase | Scope & Verified Scenarios | Status |
| :--- | :--- | :---: |
| **Phase 1: Directed Operations & Rounding** | All 17 documented `FPU_*` opcodes across SP (`fmt=0`) and DP (`fmt=1`) on Port 0 & Port 1 (`FADD`, `FSUB`, `FSGNJ/N/X`, `FMIN/MAX`, `FCVT.S.D/D.S`, `FLE/FLT/FEQ`, `FCVT.W/WU.S/D`, `FCVT.S/D.W/WU`, `FMV.X.W` including non-NaN-boxed upper 32b, `FMV.W.X`, `FCLASS` all 10 classes, `FMUL`, `FMADD/FMSUB/FNMSUB/FNMADD`, `FDIV`, `FSQRT`); static and dynamic (`funct3=3'b111 -> frm_in`) rounding modes `RNE/RTZ/RDN/RUP/RMM`; all 5 IEEE-754 exception flags (`NV`, `DZ`, `OF`, `UF`, `NX`); `rd_we={0,1}` and `rd_is_int={0,1}`. | PASS |
| **Phase 2: Asymmetric 2-Wide Issue & 7-Subcore Concurrency** | Same-cycle dual-ACU (`ACU0+ACU1`), dual-DIV (`DIV0+DIV1`), and cross-class (`FMA+ACU`, `FMA+DIV`, `DIV+ACU`, `ACU+DIV`) launches; full 7/7 simultaneous subcore saturation (`subcore_free == 7'h00`, counts `0/0/0`); lowest-indexed free slot reallocation when `ACU0` finishes ahead of `ACU1/ACU2`. | PASS |
| **Phase 3A: 7->2 Fixed-Priority FP CDB Arbitration** | 3-way ACU collision (`ACU0/1` retire, `ACU2` held in `FP_SKID`), mixed FMA+ACU+DIV collision, and full 7-slot simultaneous `FP_SKID` collision draining strictly as `(DIV0,DIV1) -> (FMA0,FMA1) -> (ACU0,ACU1) -> (ACU2)` over 4 consecutive cycles with zero dropped results and exact 1-cycle post-grant `sub_free` release. | PASS |
| **Phase 3B: Port 1 FP-Destination-Only CDB Arbitration** | Dual INT-dest collisions (`FMV.X.W+FCLASS.S`, `FEQ.S+FLT.D`, `FCVT.W.S+FCVT.WUD`, and `rd_we=0` INT-dest pairs) serialized 1/cycle on `CDB0` with `CDB1` idle; concurrent `CDB0[INT] + CDB1[FP]` retirement (`FMV.X.W+FSGNJ.S`, `FCVT.W.S+FCVT.S.W`); Port 1 skipping intermediate INT-dest slot (`ACU0[INT]`, `ACU1[INT]`, `ACU2[FP]` -> `(ACU0,ACU2)` then `ACU1`; `DIV0[FP] + ACU0[INT] + ACU1[FP]` -> `(DIV0,ACU1)` then `ACU0`; `FMA0[FP] + ACU0[INT] + ACU1[FP]` -> `(FMA0,ACU1)` then `ACU0`); higher-priority FP-dest blocking lower-priority INT-dest on `CDB1` (`ACU0[FP]+ACU1[INT]`, `FMA0[FP]+ACU0[INT]`, `DIV0[FP]+ACU0[INT]`); 3-way ALL-INT serialization over 3 consecutive `CDB0` cycles; 7-slot mixed FP + 3x INT drain over 5 cycles `(DIV0,DIV1)->(FMA0,FMA1)->(ACU0,-)->(ACU1,-)->(ACU2,-)`; speculative `br_resolve_mispred` and `flush_all` squashing an INT-dest op held in `FP_SKID` by the Port 1 restriction. | PASS |
| **Phase 4: Speculation, `bmask`, `flush_all`, & Reset** | Launch-cycle `flush_all` and `br_resolve_mispred` gating; `FP_LAUNCH` immediate 1-cycle reclaim (suppressing `start` on `FDIV.D`/`FMADD.D`/`FSQRT.D`); `FP_BUSY` selective mispredict kill-on-completion while non-matching ops survive; kill offset sweep (`T+2..T+9`) covering simultaneous `sub_done` + kill; `FP_SKID` suppression on `br_resolve_mispred` (promoting lower-priority unsquashed op to `CDB0`) and `flush_all`; `br_clear_fire` at launch (`FP_IDLE->FP_LAUNCH`), in `FP_LAUNCH`, and in `FP_BUSY` followed by checkpoint reuse mispredict; simultaneous `flush_all + br_resolve_valid`; full 7-busy `flush_all` drain & recovery; mid-flight synchronous `reset` & recovery. | PASS |
| **Phase 5: Negative (`DOC_ERROR`) & `PURE_GIGO`** | `DOC_ERROR`: Port 1 FMA-class ops ignored while Port 0 launches cleanly; `CTRL_INVALID (5'b11111)` ignored; full-class exhaustion and dual-issue with 1 free slot handled cleanly; non-NaN-boxed SP operands unpacked as canonical `qNaN`. `PURE_GIGO`: reserved rounding modes (`rm=5,6` static/dynamic) and invalid `funct3` sub-encodings on `FSGNJ`/`FMINMAX`/`FCMP`/`FMV_CLASS` complete without deadlock, preserve sideband metadata, and release slots cleanly. | PASS |
| **Phase 6: Seeded Constrained-Random OoO Stress** | 450–850 cycles per seed of dual-port randomized FP/INT-dest traffic mixed with random `frm_in`, `br_resolve_valid` (clear & mispredict), `flush_all`, corner pools, `DOC_ERROR`, and `PURE_GIGO` stimuli followed by full drain verification. | PASS |

### Coverage Highlights (Aggregated across 10 Seeds)
- **Total Functional Coverage**: `118 / 118` bins goal-met (`100%`) recorded in `verif/coverage_db.json`.
- **Operations**: All `48 / 48` SP/DP instruction mnemonics covered.
- **Subcore Slots, Concurrency & Port-1 FP-Only CDB Arbiter**: All `7 / 7` slots (`S0_DIV0`..`S6_ACU2`), `all_7_busy`, all 6 dual-issue class pairings, all 6 CDB priority cross-orderings (`DIV>DIV`, `DIV>FMA`, `DIV>ACU`, `FMA>FMA`, `FMA>ACU`, `ACU>ACU`), `cdb/dual_fp0_fp1`, `cdb/dual_int0_fp1`, `cdb/int_port1_blocked`, `cdb/fp0_blocks_int1`, `cdb/p1_skip_int_for_fp`, `cdb/int_3way_serialized`, and `cdb/skid_backpressure_hold` covered.
- **Speculation & Negative/GIGO**: Every FSM state kill path (`launch_gate`, `FP_LAUNCH`, `FP_BUSY`/`FP_SKID`), `spec/br_mispred_int_held_in_skid`, `br_clear` at launch and in-flight, `mid_flight_reset`, all 4 `DOC_ERROR` categories, and both `PURE_GIGO` categories covered.

---

## 3. Multi-Seed Regression Results

| # | Seed | Result | Sequences Verified | Runtime |
| :-: | :--- | :---: | :---: | :---: |
| 1 | `0xEC0F4191` (trace saved) | PASS | 698 | 0.03s |
| 2 | `0xC3921905` | PASS | 867 | 0.03s |
| 3 | `0xBF90754A` | PASS | 620 | 0.03s |
| 4 | `0xB79F9395` | PASS | 757 | 0.04s |
| 5 | `0xEC7E8D73` | PASS | 687 | 0.04s |
| 6 | `0x5581AC35` | PASS | 717 | 0.03s |
| 7 | `0x70246808` | PASS | 728 | 0.03s |
| 8 | `0xBEF1E8A9` | PASS | 646 | 0.03s |
| 9 | `0x19B963B7` | PASS | 664 | 0.02s |
| 10 | `0x6AE93297` | PASS | 656 | 0.03s |
| **Total** | **10 / 10 Passed** | **PASS** | **7,040** | **0.32s wall** |

Representative seed `0xEC0F4191` metrics (`1,536` cycles):
- **Sequences Verified**: `698` (`698` passed, `0` failed)
- **Killed Ops Cleanly Reclaimed**: `130`
- **Ignored Ops Verified (`DOC_ERROR` / Backpressure / Gated)**: `380`
- **GIGO Ops Safely Completed**: `22`
- **Dual-Issue Cycles**: `154` | **Dual-CDB Retire Cycles**: `60`
- **Port 1 INT-Dest Blocks**: `76` | **Port 1 INT-Dest Skips (for lower-priority FP-dest)**: `5`
- **Max Concurrent Busy**: `7 / 7`

---

## 4. Black-Box DV Findings

**None.** All 7,040 verified transactions across 10 randomized seeds matched the specification in `docs/rtl_docs_db/Execute/FP_ExecCluster.json` — including the updated Port 1 FP-destination-only CDB arbitration policy (`sub_rd_is_int_q[s] == 0`), INT-dest serialization on Port 0, Port 1 skipping over intermediate INT-dest slots to retire lower-priority FP-dest slots, and speculative squashing of INT-dest ops held in `FP_SKID` — with zero functional, timing, arbitration, speculation, or protocol discrepancies.
