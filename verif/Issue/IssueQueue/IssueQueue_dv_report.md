# Black-Box Design Verification Report: `IssueQueue`

## 1. Summary & Verification Metadata

| Field | Value |
| :--- | :--- |
| **Module / Stage** | `IssueQueue` (`Issue`) |
| **Verification Mode** | Independent Black-Box DV (Clean-Room, zero RTL inspection) |
| **Specification Sources** | `docs/rtl_docs_db/Issue/IssueQueue.json`, `docs/RTL_Documentation.pdf` |
| **Testbench** | `verif/Issue/IssueQueue/IssueQueue_tb.cpp` |
| **Representative Trace** | `verif/Issue/IssueQueue/IssueQueue.trace` (Seed `0x12ECDE10`) |
| **Regression Summary JSON** | `verif/Issue/IssueQueue/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` |
| **Parameters Verified** | `DEPTH=20`, `DISPATCH_W=4`, `ISSUE_W=5`, `NUM_WAKEUP=9`, `TAG_W=7`, `PAYLOAD_W=32` |
| **Overall Status** | **PASS** (10/10 seeds passed, 8,221 sequences verified, 0 failures, 66/66 coverage bins goal-met) |

---

## 2. Layered Black-Box Testbench Architecture

`verif/Issue/IssueQueue/IssueQueue_tb.cpp` implements the mandatory decoupled 4-component architecture strictly from the documented port map and datapath rules:

1. **`IssueQueue_Generator`**: Combines seven directed verification suites with a seeded weighted constrained-random and negative/GIGO stress generator (`dv::DvRng`, `dv::WeightedPicker`, `dv::INT32_CORNERS`).
2. **`IssueQueue_Driver`**: Assigns monotonically increasing `seq_id` values (`0` during reset, `1, 2, ...` on active cycles) and drives all packed input buses (`fu_avail_cnt`, `wakeup_*`, `disp_*`, `flush_all`, `br_resolve_*`, `reset`).
3. **Passive Monitors (`IssueQueue_InMonitor`, `IssueQueue_OutMonitor`)**: Connected strictly to `const VIssueQueue_dv* dut` with zero coupling to the Generator or Driver; passively reconstruct input/output cycle transactions and log cycle-collapsed activity via `dv::CycleTraceLogger`.
4. **`IssueQueue_Checker`**: Implements an independent golden reference model of the 20-entry non-compacting queue, `20 x 20` strict age matrix `age_q`, domain-qualified 3-source wakeup across 9 CDB ports, sequential 5-port oldest-first selection with 3-bit per-class `rem_avail[0..3]` tracking, registered-only `disp_ready`, `flush_all`, and 4-bit `bmask` branch squash/clear. Every output pin (`disp_ready`, `iq_count`, `iq_empty`, `iq_full`, and all 5 ports' `iss_valid`, `iss_rob_idx`, `iss_prd`, `iss_rd_we`, `iss_rd_is_fp`, `iss_src1_tag`, `iss_src1_is_fp`, `iss_src2_tag`, `iss_src2_is_fp`, `iss_src3_tag`, `iss_fu_class`, `iss_bmask`, `iss_payload` — including zero-driving on unselected ports) is checked bit-for-bit on every cycle.

---

## 3. Test Plan & Functional Coverage Summary

All **66 / 66** pre-defined black-box functional coverage bins met their target goals across the 10-seed regression:

| Category | Verified Behaviors & Corner Cases | Coverage Bins Met |
| :--- | :--- | :--- |
| **Reset & Recovery** | Initial synchronous active-high reset (`3c`) and mid-flight reset while IQ is populated; post-reset `iq_count=0`, `iq_empty=1`, `iq_full=0`, `disp_ready=1`, `iss_valid=0`. | `reset/initial`, `reset/mid_flight` (2/2) |
| **Dispatch & Payload Integrity** | 1/2/3/4-lane dispatch; all sparse `disp_valid` masks (e.g. `0xA`, `0x5`, `0x8`, `0x9`, `0xC`, `0x0` with non-zero unused lane data); extreme bit patterns on `rob_idx`, `prd`, `rd_we`, `rd_is_fp`, `src1/2/3`, `fu_class`, `bmask`, and 32-bit `payload`; zero-driving of all fields on unselected issue ports. | `dispatch/lanes_1..4`, `dispatch/sparse_mask`, `dispatch/same_cycle_with_issue`, `dispatch/backpressure_blocked`, `dispatch/suppressed_by_mispred`, `dispatch/suppressed_by_flush` (9/9) |
| **Capacity & Registered Backpressure** | Occupancy walk `0..20`; exact `disp_ready` threshold (`iq_count=16 -> 1`, `iq_count=17..20 -> 0`); registered-only `disp_ready` verified under simultaneous 5-wide issue at `iq_count=17, 18, 20`; same-cycle 5-wide issue + 4-wide dispatch at `iq_count=16` without reusing freed slots. | `capacity/empty`, `capacity/ready_threshold_16`, `capacity/blocked_17_to_19`, `capacity/full_20` (4/4) |
| **3-Source Domain-Qualified Wakeup** | All 9 CDB ports (`w=0..8`); INT/FP domain matching and cross-domain rejection on `src1`, `src2`, and always-FP `src3`; `wakeup_valid=0` gating; boundary tags `0x00` and `0x7F`; same-cycle wakeup-to-issue; persistent ready-bit latching across idle cycles; dispatch-cycle wakeup snooping; duplicate-port tag broadcast. | `wakeup/src1_{int,fp}`, `wakeup/src2_{int,fp}`, `wakeup/src3_fp`, `wakeup/domain_mismatch_rejected`, `wakeup/invalid_port_rejected`, `wakeup/same_cycle_issue`, `wakeup/dispatch_snoop`, `wakeup/latched_persist`, `wakeup/port_0..8` (19/19) |
| **Age Matrix & Multi-Port Issue** | 5-wide simultaneous issue (`ports 0..4`); same-cycle lane age ordering (`lane 0` oldest .. `lane 3` youngest); non-compacting slot-index inversion (younger ops in slots `0..3` vs older ops in slots `4..7`); port-mask filtering; unissuable `port_mask=0` entry isolation & cleanup. | `issue/port_0..4`, `issue/multi_5_wide`, `issue/oldest_first_slot_inverted`, `issue/same_cycle_lane_order`, `issue/port_mask_filtered`, `issue/port_mask_zero_unissuable` (10/10) |
| **FU Class Resource Tracking** | All 4 FU classes (`0..3`) across `fu_avail_cnt` values `0..7`; zero-count blocking; partial throttling; sequential port-order contention (`p=0` decrementing `rem_avail` before `p=1`). | `fu_class/class_0..3`, `fu_avail/zero_blocked`, `fu_avail/partial_throttled`, `fu_avail/port_order_contention` (7/7) |
| **Branch Checkpoint Squash / Clear & Flush** | Correct resolution (`br_resolve_mispred=0`) across all 4 `ckpt_id`s (`0..3`) clearing bit on same-cycle issued `iss_bmask`, surviving resident entries, and newly dispatched entries; mispredict (`br_resolve_mispred=1`) across `ckpt_id`s `0..3` immediately masking matching ops (even on same-cycle wakeup), allowing non-matching survivors to issue, and suppressing dispatch; negative case `br_resolve_valid=0 && br_resolve_mispred=1`; full `flush_all` dominating issue, dispatch, and branch resolution. | `branch/resolve_clear_ckpt_0..3`, `branch/mispred_squash_ckpt_0..3`, `branch/resolve_clear_on_{issue,dispatch,resident}`, `branch/mispred_partial_with_survivor_issue`, `branch/mispred_ignored_when_invalid`, `flush/flush_all_nonempty`, `flush/flush_all_blocks_issue_and_disp` (15/15) |

---

## 4. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run IssueQueue --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Status | Sequences Verified | Passed | Failed | Runtime |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `0x12ECDE10` | PASS | 689 | 689 | 0 | 0.04s |
| `0x17D1645B` | PASS | 815 | 815 | 0 | 0.05s |
| `0xCF09DF1F` | PASS | 849 | 849 | 0 | 0.05s |
| `0x9169AEE7` | PASS | 650 | 650 | 0 | 0.04s |
| `0xC415AAC7` | PASS | 820 | 820 | 0 | 0.04s |
| `0x474A74E7` | PASS | 723 | 723 | 0 | 0.03s |
| `0x1A4DA84E` | PASS | 934 | 934 | 0 | 0.05s |
| `0xC8AD0762` | PASS | 874 | 874 | 0 | 0.04s |
| `0x2A249D25` | PASS | 963 | 963 | 0 | 0.05s |
| `0x74ACC451` | PASS | 904 | 904 | 0 | 0.04s |
| **Total (10/10)** | **PASS** | **8,221** | **8,221** | **0** | **3.86s wall** |

---

## 5. Black-Box DV Findings

**None.** Zero functional, timing, or protocol discrepancies were observed between `IssueQueue` DUT outputs and `docs/rtl_docs_db/Issue/IssueQueue.json` across all 10 randomized seeds (8,221 verified cycle sequences) and all 66 functional coverage bins.

---

## 6. Reproduction Commands

```bash
# Re-run representative seed with VCD and cycle-collapsed I/O trace:
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run IssueQueue --seed 0x12ECDE10 --trace --io-trace

# Re-run 10-seed parallel regression with automatic VCD capture on failure:
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run IssueQueue --num-seeds 10 --vcd-on-fail
```
