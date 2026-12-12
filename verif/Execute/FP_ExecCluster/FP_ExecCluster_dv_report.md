# Black-Box Design Verification Report: `FP_ExecCluster`

- **Module Under Test**: `FP_ExecCluster` (Stage: `Execute`)
- **Specification Source**: `docs/rtl_docs_db/Execute/FP_ExecCluster.json` & `docs/RTL_Documentation.pdf`
- **Testbench**: `verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp`
- **Representative Trace**: `verif/Execute/FP_ExecCluster/FP_ExecCluster.trace` (Seed `0x80C12945`)
- **Regression Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FP_ExecCluster --num-seeds 10 --vcd-on-fail --io-trace`
- **Overall Status**: **PASS** (`10 / 10` seeds passed, `6,107` sequences verified, `0` failures, `111 / 111` functional coverage bins goal-met)

---

## 1. Layered Black-Box Verification Architecture

The testbench at `verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp` was derived strictly from `docs/rtl_docs_db/Execute/FP_ExecCluster.json` without inspecting any RTL source files:

1. **Generator (`FP_ExecCluster_Generator`)**: Combines 5 directed verification phases (single-op IEEE-754 coverage, 2-wide/7-subcore concurrency, 7->2 CDB fixed-priority collision stress, speculative branch resolution/`flush_all`/mid-flight reset, and negative/`DOC_ERROR`/`PURE_GIGO` tests) followed by a variable-length seeded constrained-random OoO stress phase (`dv::DvRng::pick_test_length(450, 850)`).
2. **Driver (`FP_ExecCluster_Driver`)**: Drives DUT inputs on the falling clock edge, assigns monotonic sequence IDs, and manages a 64-entry ROB index pool reclaimed on CDB completions and speculative squashes/flushes.
3. **Passive Pin Monitors (`FP_ExecCluster_InMonitor`, `FP_ExecCluster_OutMonitor`)**: Strictly read-only `const VFP_ExecCluster_dv*` pin observers decoupled from Generator and Driver state, sampling all input/output ports prior to every rising clock edge and logging cycle-collapsed activity to `verif/Execute/FP_ExecCluster/FP_ExecCluster.trace`.
4. **Independent Checker / Scoreboard (`FP_ExecCluster_Checker`)**: Models all 7 unified subcore slots (`S0..S1: DIV`, `S2..S3: FMA`, `S4..S6: ACU`), verifies per-cycle `subcore_free` and `*_free_cnt` consistency, slot allocation order, CDB validity and strict priority (`DIV0 > DIV1 > FMA0 > FMA1 > ACU0 > ACU1 > ACU2`), speculative `bmask` clear/squash and `flush_all` kill-on-completion invariants, sideband metadata preservation (`prd`, `rd_we`, `rd_is_int`, `rob_idx`), and bit-exact IEEE-754 results/flags via `verif/common/fp_golden.hpp`.

---

## 2. Verification Test Plan & Functional Coverage (`111 / 111` Bins)

| Phase | Scope & Verified Scenarios | Status |
| :--- | :--- | :---: |
| **Phase 1: Directed Operations & Rounding** | All 17 documented `FPU_*` opcodes across SP (`fmt=0`) and DP (`fmt=1`) on Port 0 & Port 1 (`FADD`, `FSUB`, `FSGNJ/N/X`, `FMIN/MAX`, `FCVT.S.D/D.S`, `FLE/FLT/FEQ`, `FCVT.W/WU.S/D`, `FCVT.S/D.W/WU`, `FMV.X.W` including non-NaN-boxed upper 32b, `FMV.W.X`, `FCLASS` all 10 classes, `FMUL`, `FMADD/FMSUB/FNMSUB/FNMADD`, `FDIV`, `FSQRT`); static and dynamic (`funct3=3'b111 -> frm_in`) rounding modes `RNE/RTZ/RDN/RUP/RMM`; all 5 IEEE-754 exception flags (`NV`, `DZ`, `OF`, `UF`, `NX`); `rd_we={0,1}` and `rd_is_int={0,1}`. | PASS |
| **Phase 2: Asymmetric 2-Wide Issue & 7-Subcore Concurrency** | Same-cycle dual-ACU (`ACU0+ACU1`), dual-DIV (`DIV0+DIV1`), and cross-class (`FMA+ACU`, `FMA+DIV`, `DIV+ACU`, `ACU+DIV`) launches; full 7/7 simultaneous subcore saturation (`subcore_free == 7'h00`, counts `0/0/0`); lowest-indexed free slot reallocation when `ACU0` finishes ahead of `ACU1/ACU2`. | PASS |
| **Phase 3: 7->2 Fixed-Priority FP CDB Arbitration** | 3-way ACU collision (`ACU0/1` retire, `ACU2` held in `FP_SKID`), mixed FMA+ACU+DIV collision, and full 7-slot simultaneous `FP_SKID` collision draining strictly as `(DIV0,DIV1) -> (FMA0,FMA1) -> (ACU0,ACU1) -> (ACU2)` over 4 consecutive cycles with zero dropped results and exact 1-cycle post-grant `sub_free` release. | PASS |
| **Phase 4: Speculation, `bmask`, `flush_all`, & Reset** | Launch-cycle `flush_all` and `br_resolve_mispred` gating; `FP_LAUNCH` immediate 1-cycle reclaim (suppressing `start` on `FDIV.D`/`FMADD.D`/`FSQRT.D`); `FP_BUSY` selective mispredict kill-on-completion while non-matching ops survive; kill offset sweep (`T+2..T+9`) covering simultaneous `sub_done` + kill; `FP_SKID` suppression on `br_resolve_mispred` (promoting lower-priority unsquashed op to `CDB0`) and `flush_all`; `br_clear_fire` at launch (`FP_IDLE->FP_LAUNCH`), in `FP_LAUNCH`, and in `FP_BUSY` followed by checkpoint reuse mispredict; simultaneous `flush_all + br_resolve_valid`; full 7-busy `flush_all` drain & recovery; mid-flight synchronous `reset` & recovery. | PASS |
| **Phase 5: Negative (`DOC_ERROR`) & `PURE_GIGO`** | `DOC_ERROR`: Port 1 FMA-class ops ignored while Port 0 launches cleanly; `CTRL_INVALID (5'b11111)` ignored; full-class exhaustion and dual-issue with 1 free slot handled cleanly; non-NaN-boxed SP operands unpacked as canonical `qNaN`. `PURE_GIGO`: reserved rounding modes (`rm=5,6` static/dynamic) and invalid `funct3` sub-encodings on `FSGNJ`/`FMINMAX`/`FCMP`/`FMV_CLASS` complete without deadlock, preserve sideband metadata, and release slots cleanly. | PASS |
| **Phase 6: Seeded Constrained-Random OoO Stress** | 450–850 cycles per seed of dual-port randomized FP traffic mixed with random `frm_in`, `br_resolve_valid` (clear & mispredict), `flush_all`, corner pools, `DOC_ERROR`, and `PURE_GIGO` stimuli followed by full drain verification. | PASS |

### Coverage Highlights (Aggregated across 10 Seeds)
- **Total Functional Coverage**: `111 / 111` bins goal-met (`100%`) recorded in `verif/coverage_db.json`.
- **Operations**: All `48 / 48` SP/DP instruction mnemonics covered.
- **Subcore Slots & Concurrency**: All `7 / 7` slots (`S0_DIV0`..`S6_ACU2`), `all_7_busy`, all 6 dual-issue class pairings, and all 6 CDB priority cross-orderings (`DIV>DIV`, `DIV>FMA`, `DIV>ACU`, `FMA>FMA`, `FMA>ACU`, `ACU>ACU`) + `FP_SKID` backpressure hold covered.
- **Speculation & Negative/GIGO**: Every FSM state kill path (`launch_gate`, `FP_LAUNCH`, `FP_BUSY`/`FP_SKID`), `br_clear` at launch and in-flight, `mid_flight_reset`, all 4 `DOC_ERROR` categories, and both `PURE_GIGO` categories covered.

---

## 3. Multi-Seed Regression Results

| # | Seed | Result | Sequences Verified | Runtime |
| :-: | :--- | :---: | :---: | :---: |
| 1 | `0x80C12945` (trace saved) | PASS | 615 | 0.03s |
| 2 | `0x77A5FFBC` | PASS | 638 | 0.02s |
| 3 | `0xA1B1F29B` | PASS | 589 | 0.03s |
| 4 | `0x39495F62` | PASS | 578 | 0.03s |
| 5 | `0x24A1F851` | PASS | 578 | 0.04s |
| 6 | `0x56C502C4` | PASS | 650 | 0.03s |
| 7 | `0x8CD80D77` | PASS | 678 | 0.03s |
| 8 | `0xE5E01560` | PASS | 633 | 0.02s |
| 9 | `0x4FF547BE` | PASS | 586 | 0.03s |
| 10 | `0x126C9CF3` | PASS | 562 | 0.03s |
| **Total** | **10 / 10 Passed** | **PASS** | **6,107** | **4.79s wall** |

Representative seed `0x80C12945` metrics (`1,361` cycles):
- **Sequences Verified**: `615` (`615` passed, `0` failed)
- **Killed Ops Cleanly Reclaimed**: `78`
- **Ignored Ops Verified (`DOC_ERROR` / Backpressure / Gated)**: `309`
- **GIGO Ops Safely Completed**: `13`
- **Dual-Issue Cycles**: `128` | **Dual-CDB Retire Cycles**: `97` | **Max Concurrent Busy**: `7 / 7`

---

## 4. Black-Box DV Findings

**None.** All 6,107 verified transactions across 10 randomized seeds matched the specification in `docs/rtl_docs_db/Execute/FP_ExecCluster.json` with zero functional, timing, arbitration, speculation, or protocol discrepancies.
