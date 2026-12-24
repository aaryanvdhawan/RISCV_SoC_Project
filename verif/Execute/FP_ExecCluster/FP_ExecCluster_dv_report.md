# Black-Box Design Verification Report: `FP_ExecCluster`

- **Module Under Test**: `FP_ExecCluster` (Stage: `Execute`)
- **Specification Source**: `docs/rtl_docs_db/Execute/FP_ExecCluster.json` & `docs/RTL_Documentation.pdf`
- **Testbench**: `verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp`
- **Representative Trace**: `verif/Execute/FP_ExecCluster/FP_ExecCluster.trace` (Seed `0x664496B3`)
- **Regression Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FP_ExecCluster --num-seeds 10 --vcd-on-fail --io-trace`
- **Overall Status**: **PASS** (`10 / 10` seeds passed, `8,854` sequences verified, `0` failures, `129 / 129` functional coverage bins goal-met)

---

## 1. Layered Black-Box Verification Architecture

The testbench at `verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp` was updated strictly from `docs/rtl_docs_db/Execute/FP_ExecCluster.json` (covering the 2-way SMT hart-isolation specification: `flush_hart[1:0]`, `frm_in_h[5:0]`, `br_resolve_hart`, and owning hart `rob_idx[5]`) without inspecting any RTL source files:

1. **Generator (`FP_ExecCluster_Generator`)**: Combines 7 directed verification phases (single-op IEEE-754 coverage, 2-wide/7-subcore concurrency, 7->2 CDB fixed-priority collision stress, dedicated Port-1 FP-destination-only CDB arbitration & INT-skipping/blocking scenarios, speculative branch resolution/`flush_hart`/mid-flight reset, dedicated 2-way SMT hart-isolation verification across `frm_in_h`/`flush_hart`/`br_resolve_hart`, and negative/`DOC_ERROR`/`PURE_GIGO` tests) followed by a variable-length seeded constrained-random 2-hart OoO stress phase (`dv::DvRng::pick_test_length(450, 850)`).
2. **Driver (`FP_ExecCluster_Driver`)**: Drives DUT inputs on the falling clock edge, assigns monotonic sequence IDs, and manages independent per-hart 32-entry ROB index pools (`rob_idx[5] == 0` for Hart 0 `[0..31]`, `rob_idx[5] == 1` for Hart 1 `[32..63]`) that track accepted launches and reclaim entries per hart on CDB completions, `flush_hart[h]`, and matching-hart `br_resolve_mispred`.
3. **Passive Pin Monitors (`FP_ExecCluster_InMonitor`, `FP_ExecCluster_OutMonitor`)**: Strictly read-only `const VFP_ExecCluster_dv*` pin observers decoupled from Generator and Driver state, sampling all input/output ports prior to every rising clock edge and logging cycle-collapsed activity (including per-lane destination domain `I`/`F` and owning hart `h0`/`h1`) to `verif/Execute/FP_ExecCluster/FP_ExecCluster.trace`.
4. **Independent Checker / Scoreboard (`FP_ExecCluster_Checker`)**: Models all 7 unified subcore slots (`S0..S1: DIV`, `S2..S3: FMA`, `S4..S6: ACU`), verifies per-cycle `subcore_free` and `*_free_cnt` consistency, slot allocation order, per-hart dynamic rounding mode resolution (`frm_in_h[2:0]` vs. `frm_in_h[5:3]`), CDB validity and strict fixed-priority arbitration (`DIV0 > DIV1 > FMA0 > FMA1 > ACU0 > ACU1 > ACU2`), Port 1 FP-destination-only gating (`wb_fp_rd_is_int[1] == 0` whenever `wb_fp_valid[1] == 1`), per-hart `flush_hart[h]` and matching-hart `br_resolve_hart` clear/squash invariants without disturbing the sibling hart, sideband metadata preservation (`prd`, `rd_we`, `rd_is_int`, `rob_idx`), and bit-exact IEEE-754 results/flags via `verif/common/fp_golden.hpp`.

---

## 2. Verification Test Plan & Functional Coverage (`129 / 129` Bins)

| Phase | Scope & Verified Scenarios | Status |
| :--- | :--- | :---: |
| **Phase 1: Directed Operations & Rounding** | All 17 documented `FPU_*` opcodes across SP (`fmt=0`) and DP (`fmt=1`) on Port 0 & Port 1 (`FADD`, `FSUB`, `FSGNJ/N/X`, `FMIN/MAX`, `FCVT.S.D/D.S`, `FLE/FLT/FEQ`, `FCVT.W/WU.S/D`, `FCVT.S/D.W/WU`, `FMV.X.W` including non-NaN-boxed upper 32b, `FMV.W.X`, `FCLASS` all 10 classes, `FMUL`, `FMADD/FMSUB/FNMSUB/FNMADD`, `FDIV`, `FSQRT`); static and dynamic (`funct3=3'b111 -> frm_in_h`) rounding modes `RNE/RTZ/RDN/RUP/RMM`; all 5 IEEE-754 exception flags (`NV`, `DZ`, `OF`, `UF`, `NX`); `rd_we={0,1}` and `rd_is_int={0,1}`. | PASS |
| **Phase 2: Asymmetric 2-Wide Issue & 7-Subcore Concurrency** | Same-cycle dual-ACU (`ACU0+ACU1`), dual-DIV (`DIV0+DIV1`), and cross-class (`FMA+ACU`, `FMA+DIV`, `DIV+ACU`, `ACU+DIV`) launches; full 7/7 simultaneous subcore saturation (`subcore_free == 7'h00`, counts `0/0/0`); lowest-indexed free slot reallocation when `ACU0` finishes ahead of `ACU1/ACU2`. | PASS |
| **Phase 3A: 7->2 Fixed-Priority FP CDB Arbitration** | 3-way ACU collision (`ACU0/1` retire, `ACU2` held in `FP_SKID`), mixed FMA+ACU+DIV collision, and full 7-slot simultaneous `FP_SKID` collision draining strictly as `(DIV0,DIV1) -> (FMA0,FMA1) -> (ACU0,ACU1) -> (ACU2)` over 4 consecutive cycles with zero dropped results and exact 1-cycle post-grant `sub_free` release. | PASS |
| **Phase 3B: Port 1 FP-Destination-Only CDB Arbitration** | Dual INT-dest collisions serialized 1/cycle on `CDB0` with `CDB1` idle; concurrent `CDB0[INT] + CDB1[FP]` retirement; Port 1 skipping intermediate INT-dest slots (`ACU0[INT]/ACU1[INT]/ACU2[FP]`, `DIV0[FP]/ACU0[INT]/ACU1[FP]`, `FMA0[FP]/ACU0[INT]/ACU1[FP]`); higher-priority FP-dest blocking lower-priority INT-dest on `CDB1`; 3-way ALL-INT serialization; 7-slot mixed FP + 3x INT drain over 5 cycles; speculative `br_resolve_mispred` and `flush_hart` squashing an INT-dest op held in `FP_SKID`. | PASS |
| **Phase 4A: Speculation, `bmask`, `flush_hart`, & Reset** | Launch-cycle `flush_hart` and `br_resolve_mispred` gating; `FP_LAUNCH` immediate 1-cycle reclaim; `FP_BUSY` selective mispredict kill-on-completion while non-matching ops survive; kill offset sweep (`T+2..T+9`) covering simultaneous `sub_done` + kill; `FP_SKID` suppression on `br_resolve_mispred` and `flush_hart`; `br_clear_fire` at launch, in `FP_LAUNCH`, and in `FP_BUSY` followed by checkpoint reuse mispredict; simultaneous `flush_hart=2'b11 + br_resolve_valid`; full 7-busy flush drain & recovery; mid-flight synchronous `reset` & recovery across both harts. | PASS |
| **Phase 4B: 2-Way SMT Hart Isolation** | **Per-hart dynamic RM (`frm_in_h`)**: same-cycle dual-hart `RM_DYN` ops with distinct `{frm_h1, frm_h0}` on identical inexact operands producing distinct hart-specific rounded results, 5-RM sweep on Hart 1, and valid/GIGO RM cross-hart isolation. **Per-hart `flush_hart[1:0]`**: launch-gate gating (verifying un-flushed Port 1 claims lowest free slot `ACU0` when Port 0 is flushed), `FP_LAUNCH` immediate reclaim without disturbing sibling hart, 7-busy interleaved `FP_BUSY` per-hart flush isolation (both `H0` and `H1`), and `FP_SKID` combinational suppression promoting sibling-hart slots to `CDB0`/`CDB1`. **Per-hart `br_resolve_hart`**: identical `bmask` bits across Hart 0 and Hart 1 with `br_resolve_mispred` at launch/`FP_LAUNCH`/`FP_BUSY`/`FP_SKID` and `br_clear` at launch & in-flight (verifying Hart A's clear never clears Hart B's `bmask` bit). **Simultaneous cross-hart events**: `flush_hart[0]` + `br_resolve_mispred` on Hart 1 and `flush_hart[1]` + `br_clear` on Hart 0 on the same cycle. | PASS |
| **Phase 5: Negative (`DOC_ERROR`) & `PURE_GIGO`** | `DOC_ERROR`: Port 1 FMA-class ops ignored while Port 0 launches cleanly; `CTRL_INVALID (5'b11111)` ignored; full-class exhaustion and dual-issue with 1 free slot handled cleanly; non-NaN-boxed SP operands unpacked as canonical `qNaN`. `PURE_GIGO`: reserved rounding modes (`rm=5,6` static/dynamic) and invalid `funct3` sub-encodings on `FSGNJ`/`FMINMAX`/`FCMP`/`FMV_CLASS` complete without deadlock, preserve sideband metadata, and release slots cleanly. | PASS |
| **Phase 6: Seeded Constrained-Random 2-Hart OoO Stress** | 450–850 cycles per seed of randomized dual-port, dual-hart (`rob_idx[5] in {0,1}`) FP/INT-dest traffic mixed with independent `{frm_h1, frm_h0}`, per-hart `flush_hart[1:0]`, `br_resolve_hart` clear/mispredict (including simultaneous flush + branch resolution), corner pools, `DOC_ERROR`, and `PURE_GIGO` stimuli followed by full drain verification. | PASS |

### Coverage Highlights (Aggregated across 10 Seeds)
- **Total Functional Coverage**: `129 / 129` bins goal-met (`100%`) recorded in `verif/coverage_db.json`.
- **Operations**: All `48 / 48` SP/DP instruction mnemonics covered.
- **2-Way SMT Hart Isolation (11 New Bins)**: `smt/hart0_retire`, `smt/hart1_retire`, `smt/dual_hart_dual_issue`, `smt/dual_hart_dual_cdb`, `smt/dyn_frm_h0_h1_diff`, `smt/flush_h0_isolates_h1`, `smt/flush_h1_isolates_h0`, `smt/flush_skid_promotes_sibling`, `smt/br_mispred_isolates_sibling`, `smt/br_clear_isolates_sibling`, and `smt/simul_flush_and_sibling_br` all hit `100%`.
- **Subcore Slots, Concurrency & Port-1 FP-Only CDB Arbiter**: All `7 / 7` slots (`S0_DIV0`..`S6_ACU2`), `all_7_busy`, all 6 dual-issue class pairings, all 6 CDB priority cross-orderings, `cdb/dual_fp0_fp1`, `cdb/dual_int0_fp1`, `cdb/int_port1_blocked`, `cdb/fp0_blocks_int1`, `cdb/p1_skip_int_for_fp`, `cdb/int_3way_serialized`, and `cdb/skid_backpressure_hold` covered.
- **Speculation & Negative/GIGO**: Every FSM state kill path, `spec/br_mispred_int_held_in_skid`, `br_clear` at launch and in-flight, `mid_flight_reset`, all 4 `DOC_ERROR` categories, and both `PURE_GIGO` categories covered.

---

## 3. Multi-Seed Regression Results

| # | Seed | Result | Sequences Verified | Cycles | Runtime |
| :-: | :--- | :---: | :---: | :---: | :---: |
| 1 | `0x664496B3` (trace saved) | PASS | 920 | 2,112 | 0.04s |
| 2 | `0x2FAE1523` | PASS | 862 | 2,069 | 0.04s |
| 3 | `0x06A3121B` | PASS | 901 | 2,123 | 0.04s |
| 4 | `0x72B8FD09` | PASS | 920 | 2,159 | 0.04s |
| 5 | `0x37FC2197` | PASS | 804 | 2,039 | 0.04s |
| 6 | `0xB80DA629` | PASS | 871 | 2,118 | 0.04s |
| 7 | `0x86D54B46` | PASS | 868 | 2,085 | 0.04s |
| 8 | `0xF7CBDAEC` | PASS | 838 | 2,042 | 0.04s |
| 9 | `0x5ABE9E1F` | PASS | 922 | 2,160 | 0.04s |
| 10 | `0x0AB3B3E3` | PASS | 948 | 2,193 | 0.04s |
| **Total** | **10 / 10 Passed** | **PASS** | **8,854** | **21,100** | **14.44s wall (incl. build)** |

Representative seed `0x664496B3` metrics (`2,112` cycles):
- **Sequences Verified**: `920` (`920` passed, `0` failed)
- **Killed Ops Cleanly Reclaimed**: `145`
- **Ignored Ops Verified (`DOC_ERROR` / Backpressure / Gated)**: `463`
- **GIGO Ops Safely Completed**: `11`
- **Dual-Issue Cycles**: `208` | **Dual-CDB Retire Cycles**: `85`
- **Port 1 INT-Dest Blocks**: `109` | **Port 1 INT-Dest Skips (for lower-priority FP-dest)**: `11`
- **Max Concurrent Busy**: `7 / 7`
- **Functional Coverage**: `129 / 129` bins

---

## 4. Black-Box DV Findings

**None.** All 8,854 verified sequences across 10 randomized seeds matched the specification in `docs/rtl_docs_db/Execute/FP_ExecCluster.json` — including 2-way SMT per-hart dynamic rounding modes (`frm_in_h[5:0]`), per-hart flush isolation (`flush_hart[1:0]`), per-hart branch checkpoint resolution (`br_resolve_hart`), Port 1 FP-destination-only CDB arbitration (`sub_rd_is_int_q[s] == 0`), and all IEEE-754 RV32F/D arithmetic/flag rules — with zero functional, timing, arbitration, speculation, or hart-isolation discrepancies.
