# Black-Box Design Verification Report: `FetchBuffer`

- **Module**: `FetchBuffer` (Stage: `Fetch`)
- **Verification Mode**: Clean-Room Black-Box DV (RTL source files never inspected)
- **Specification Source**: `docs/rtl_docs_db/Fetch/FetchBuffer.json`
- **Testbench**: `verif/Fetch/FetchBuffer/FetchBuffer_tb.cpp`
- **Representative Trace**: `verif/Fetch/FetchBuffer/FetchBuffer.trace` (Seed `0xD4C71E0C`)
- **Overall Verdict**: **PASS** (`10 / 10` seeds passed, `14,246 / 14,246` sequences passed, `0` failures, `67 / 67` functional coverage bins met)

---

## 1. Layered Black-Box Testbench Architecture

`verif/Fetch/FetchBuffer/FetchBuffer_tb.cpp` implements a decoupled 4-component verification environment derived strictly from `docs/rtl_docs_db/Fetch/FetchBuffer.json`:

1. **`FetchBuffer_Generator`**: Produces deterministic directed, boundary, negative/GIGO, and seeded weighted constrained-random stimulus (`dv::DvRng` + `dv::WeightedPicker`) across variable per-seed sequence lengths followed by a full FIFO drain.
2. **`FetchBuffer_Driver`**: Drives all DUT input pins (`reset`, `flush`, `enq_*`, `deq_ready_cnt`) and assigns monotonically increasing `seq_id` values to active transactions.
3. **Passive Pin Monitors (`FetchBuffer_InMonitor`, `FetchBuffer_OutMonitor`)**: Strictly decoupled observers connected only to `const VFetchBuffer_dv* dut`. They capture pre-edge input/output pin state (verifying zero combinational leak from inputs such as `flush`, `reset`, or `deq_ready_cnt` to `enq_ready` or `deq_*`) and post-edge output pin state on every cycle, emitting a cycle-collapsed aligned table to `verif/Fetch/FetchBuffer/FetchBuffer.trace` via `dv::CycleTraceLogger`.
4. **`FetchBuffer_Checker`**: Independent 16-entry circular FIFO golden reference model implementing registered-only backpressure (`count_q <= 12`), ascending masked compaction, per-slot PC/branch/GHR/RAS/exception metadata attachment, clamped dequeue consumption (`min(deq_ready_cnt, 4, count_q)`), zeroing of invalid dequeue lanes (`k >= count_q`), and 1-cycle synchronous `reset`/`flush`.

---

## 2. Verification Plan & Functional Coverage Summary

All `67 / 67` pre-defined black-box functional coverage bins reached their goals on every seed (recorded in `verif/coverage_db.json`):

| Verification Area | Directed & Randomized Coverage | Bins Met | Status |
| :--- | :--- | :---: | :---: |
| **Power-On & Mid-Flight Reset** | 3-cycle power-on reset with noisy inputs + mid-flight `reset=1` (and `reset=1 && flush=1`) while non-empty with concurrent `enq_valid` & `deq_ready_cnt` | `mid_reset_nonempty` | PASS |
| **4-Wide Masked Compaction** | All 16 `enq_mask` encodings (`0x0`..`0xF`, including empty `0x0`, sparse non-contiguous `0x5/0x6/0x9/0xA/0xB/0xD`, and full `0xF`), ascending slot compaction, unaligned `enq_pc_base[3:0]` ignored | `enq_mask/0x00`..`0x0F`, `pc_base_unaligned_ignored` | PASS |
| **Branch Prediction Metadata** | `enq_pred_taken=1` across all 4 slot offsets (`0..3`) x all 4 branch types (`COND`, `JAL`, `CALL`, `RET`); non-taken suppression with non-zero `br_type`/`target`; predicted branch on masked-out slot; 32-bit fall-through PC wrap (`0xFFFFFFFC + 4 -> 0x00000000`) | `pred_taken_slot/0..3`, `pred_br_type/*`, `pred_not_taken`, `pred_taken_masked_out`, `pc_fallthrough_wrap32` | PASS |
| **GHR / RAS & Exception Propagation** | Full-width bit-slice isolation across `deq_ghr[39:0]`, `deq_ras_tos[11:0]`, `deq_ras_cnt[15:0]`; Access Fault (`cause=1`), Page Fault (`cause=12`), boundary causes (`0`, `15`), and `enq_exc_valid=0` forcing `exc_cause=0` | `exc_access_fault`, `exc_page_fault`, `exc_cause_suppressed` | PASS |
| **Occupancy & Loop-Free Backpressure** | All 17 occupancy levels (`0..16`), `fb_empty`/`fb_full` flags, `enq_ready` threshold (`<=12` high, `13..16` low), enqueue rejection at `count=13..16`, and simultaneous `deq_ready_cnt=4` while `enq_ready=0` proving registered-only (combinational loop-free) `enq_ready` | `occupancy/0..16`, `enq_backpressure_reject`, `enq_backpressure_with_deq` | PASS |
| **4-Wide Dequeue, Clamping & GIGO** | All actual dequeue counts (`0..4`), zeroing of all payload slices on invalid lanes (`k >= count_q`), clamping `deq_ready_cnt > count_q`, and negative/GIGO out-of-range 3-bit `deq_ready_cnt in {5,6,7}` clamped to `min(4, count_q)` | `deq_cnt/0..4`, `deq_clamp_over_count`, `deq_clamp_over_4_gigo` | PASS |
| **Simultaneous Enq+Deq & Wrap-Around** | Simultaneous enqueue+dequeue when empty (`count=0`, verifying zero combinational bypass), steady-state `+4/-4` at threshold `count=12` over multiple full buffer wraps, and unaligned `+3/-2` pointer wrap-around across slots `15 -> 0` | `simul_enq_deq`, `simul_enq_deq_at_empty`, `simul_enq_deq_at_thresh`, `ptr_wrap_enq`, `ptr_wrap_deq` | PASS |
| **Synchronous Flush & Idle Retention** | `flush=1` at `fb_full=1`, partial occupancy with concurrent `enq_valid` & `deq_ready_cnt`, and empty with concurrent `enq_valid` (verifying pre-edge outputs remain synchronous and post-edge clears to empty); multi-cycle idle bubbles with randomized ignored payload pins | `flush_full`, `flush_nonempty_with_enq_deq`, `flush_empty_with_enq`, `idle_retention` | PASS |

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FetchBuffer --num-seeds 10 --vcd-on-fail
```

| Seed | Status | Cycles | Sequences Verified | Passed | Failed | Runtime |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: |
| `0x81201B6E` | PASS | 1,079 | 1,076 | 1,076 | 0 | 0.03s |
| `0xEFD0C2F3` | PASS | 1,674 | 1,671 | 1,671 | 0 | 0.03s |
| `0xEA1247CB` | PASS | 1,659 | 1,656 | 1,656 | 0 | 0.03s |
| `0x48D9AE49` | PASS | 1,248 | 1,245 | 1,245 | 0 | 0.03s |
| `0xD4C71E0C` | PASS | 1,401 | 1,398 | 1,398 | 0 | 0.02s |
| `0x5A513D08` | PASS | 1,535 | 1,532 | 1,532 | 0 | 0.02s |
| `0x9FB829D8` | PASS | 1,636 | 1,633 | 1,633 | 0 | 0.02s |
| `0x9A82EDE6` | PASS | 1,428 | 1,425 | 1,425 | 0 | 0.02s |
| `0x5086D943` | PASS | 1,394 | 1,391 | 1,391 | 0 | 0.03s |
| `0x7DAA1905` | PASS | 1,222 | 1,219 | 1,219 | 0 | 0.02s |
| **Total (10 seeds)** | **PASS** | **14,276** | **14,246** | **14,246** | **0** | **10.93s** |

*(Representative single-seed I/O trace reproduced cleanly with `--seed 0xD4C71E0C --no-build --io-trace` -> `verif/Fetch/FetchBuffer/FetchBuffer.trace`.)*

---

## 4. Black-Box DV Findings

**None.** All `14,246` verified sequences across `10` randomized seeds passed both pre-edge combinational-independence checks and post-edge full-payload golden comparisons with zero protocol or functional discrepancies against `docs/rtl_docs_db/Fetch/FetchBuffer.json`.
