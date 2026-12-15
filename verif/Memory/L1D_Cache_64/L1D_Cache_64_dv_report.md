# L1D_Cache_64 Black-Box Design Verification Report

## 1. Overview & Verification Artifacts

| Field | Value |
| :--- | :--- |
| **Target Module** | `L1D_Cache_64` |
| **Subsystem / Stage** | `Memory` |
| **Verification Mode** | Clean-Room Black-Box DV (strict RTL isolation; derived solely from documentation) |
| **Specification Sources** | `docs/rtl_docs_db/Memory/L1D_Cache_64.json`, `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp` |
| **Representative Trace** | `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace` (seed `0xB12EC068`) |
| **Regression Summary JSON** | `verif/Memory/L1D_Cache_64/build/regress/summary.json` |
| **Overall Verdict** | **PASS (10 / 10 seeds passed, 5,620 sequences verified, 0 failures, 35 / 35 coverage bins met)** |

---

## 2. Layered Black-Box Testbench Architecture

`verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp` implements a decoupled 4-component Verilator C++17 testbench reusing shared utilities from `verif/common/` (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`, `axi4_dv.hpp`):

1. **Generator (`L1D_Cache_64_Generator`)**: Combines 10 directed/corner-case phases with a seeded constrained-random stress phase (`dv::DvRng` + `dv::WeightedPicker` + `dv::FP64_CORNERS`, random length `250..420` per seed) and explicit `DOC_ERROR` negative/fault injection.
2. **Driver & Multi-ID AXI4 Slave BFM (`L1D_Cache_64_Driver` + `Axi4OooSlave64`)**:
   - Assigns monotonically increasing `seq_id` and manages a unique in-flight 3-bit `cpu_req_tag` pool (`0..7`).
   - Provides a 4-ID out-of-order and beat-interleaving 64-bit AXI4 slave supporting `IN_ORDER`, `REVERSE_OOO`, `BEAT_INTERLEAVED`, `RAND_OOO_BP`, and `AXI_SLOW_WR` wait profiles plus per-beat `RRESP` (`EXOKAY`/`SLVERR`/`DECERR`) and `BRESP` fault injection.
3. **Passive Pin-Level Monitor (`L1D_Cache_64_PassiveMonitor`)**:
   - Connected strictly to `const VL1D_Cache_64_dv* dut` with zero coupling to the Generator or Driver.
   - Reconstructs accepted CPU requests, `cpu_resp_*` completions, `snoop_inval_*` handshakes, `perf_miss_pulse`, `mshr_busy`, and all AXI4 `AR`/`R`/`AW`/`W`/`B` beats directly from DUT pins.
   - Enforces AMBA AXI4 Section A3.2.1 channel stability (including `m_axi_arid` and `m_axi_awlen`/`awsize`/`awburst`), 16B/8B alignment, burst length/size/type invariants, per-MSHR Victim Buffer coherency guard, MMIO quiescence serialization, and post-reset quiescence.
   - Logs cycle-collapsed activity via `dv::CycleTraceLogger` to `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`.
4. **Independent Golden Checker / Scoreboard (`L1D_Cache_64_Checker`)**:
   - Maintains independent `golden_dram`, `axi_backed_dram` (for synchronous mid-flight reset recovery), `golden_mmio`, dirty-line tracking, per-ARID active read tracking, and per-line fault-drain tracking derived solely from `docs/rtl_docs_db/Memory/L1D_Cache_64.json`.
   - Verifies exact 64-bit load data, zeroed store/fault `cpu_resp_data`, echoed `cpu_resp_tag` and `cpu_resp_is_store`, exact `cpu_resp_bus_fault`, byte-exact dirty victim writebacks (`awlen=1, wstrb=0xFF`), 3-cycle hit latency (`IDLE -> TAG_CHECK -> TAG_RESP`), `perf_miss_pulse` counts, `mshr_busy` liveness, and 35 functional coverage bins (`verif/coverage_db.json`).

---

## 3. Verified Test Plan & Functional Coverage

All **35 / 35** black-box functional coverage bins reached their goal across the 10-seed regression:

| Phase | Verified Features & Corner Cases | Status |
| :--- | :--- | :---: |
| **Phase 1** | Cold load miss, 3-cycle hit pipeline (`IDLE -> TAG_CHECK -> TAG_RESP`), word 0/1 & unaligned byte offsets `addr[2:0]`, all 16 byte-lane write strobes (single-byte, halfword, word, sparse, full `0xFF`, zero `0x00`), write-allocate store miss, `cpu_req_ready` combinational-loop-freedom check | PASS |
| **Phase 2** | Zero-Synonym VIPT aliasing (different upper VA `[31:12]`, same `cpu_pa_ppn` -> 3-cycle hit), same VA with different `cpu_pa_ppn` (distinct physical lines), low physical tag bits `addr[11:10]`, boundary sets `0` and `63` | PASS |
| **Phase 3** | 4-way associativity & invalid-way priority (0 evictions while `< 4` ways valid), 3-bit tree PLRU dirty victim eviction via decoupled 128-bit Victim Buffer (`awlen=1, wstrb=0xFF`), clean victim eviction (0 writebacks) | PASS |
| **Phase 4** | 4 concurrent outstanding MSHRs (`m_axi_arid` `0..3`), **hit-under-4-misses** (3-cycle out-of-order hits while all 4 MSHRs held in flight), **reverse out-of-order** AXI `RID` return, **beat-interleaved** AXI `RID` return across 4 active refills | PASS |
| **Phase 5** | Secondary-miss merging (`MSHR_SUB_DEPTH = 4`, single AXI AR), strict FIFO `INST_DRAIN` with in-place store-to-load byte forwarding, sub-entry queue full parking (5th request to same line -> automatic retry), all-4-MSHRs-full parking (5th distinct line -> deadlock-free retry with single `perf_miss_pulse`) | PASS |
| **Phase 6** | Victim Buffer coherency hazard (`mshr_vb_conflict_vec` blocking conflicting MSHR AR until VB `BVALID`), concurrent non-conflicting MSHR AR bypass while VB busy, back-to-back dirty victim evictions (`VB_CAP_0` stall waiting for `!vb_busy`) | PASS |
| **Phase 7** | Uncacheable MMIO (`cpu_uncacheable=1`) single-beat (`arlen=0, arid=0` / `awlen=0`) reads & partial/zero/full stores, serialization behind active MSHRs and slow Victim Buffer (`!mshr_any_active && !vb_busy`), MMIO read `RRESP` and write `BRESP` faults (`SLVERR`, `DECERR`, `EXOKAY`) | PASS |
| **Phase 8** | AXI4 refill bus faults (`SLVERR` beat 0, `DECERR` beat 1, `EXOKAY` beat 0) on full dirty set -> deferred eviction preserves all 4 dirty ways (0 writebacks, 0 SRAM corruption); fault on 4-sub-entry merged MSHR + clean 5th parked retry | PASS |
| **Phase 9** | Phase 6A `snoop_inval_*` hook: snoop miss, clean hit invalidation (0 WB, next load misses), dirty hit invalidation + VB writeback, `snoop_inval_ready` gating while `mshr_busy == 1`, simultaneous snoop-over-CPU priority in `IDLE`, back-to-back dirty snoops under slow VB | PASS |
| **Phase 10** | Negative / `DOC_ERROR` suppression for `cpu_tlb_hit == 0` and `cpu_page_fault == 1` (cacheable & uncacheable loads/stores -> zero responses, zero AXI traffic, zero `perf_miss_pulse`); mid-flight synchronous `reset` recovery while MSHRs active (all lines invalidated, clean post-reset operation) | PASS |
| **Phase 11** | Seeded constrained-random heavy stress (`RAND_OOO_BP` + periodic `AXI_SLOW_WR` bursts) mixing cacheable loads/stores, VIPT upper-VA randomization, MMIO R/W, snoops, TLB/page-fault suppression, and refill/MMIO faults, followed by full 24-line readback sweep | PASS |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Status | Sequences Verified | Passed | Failed | Cycles | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0xB12EC068` | **PASS** | 515 | 515 | 0 | 3,437 | 0.04s |
| `0x2EFC884B` | **PASS** | 481 | 481 | 0 | 3,185 | 0.03s |
| `0xCD4A150E` | **PASS** | 651 | 651 | 0 | 4,475 | 0.03s |
| `0x9135EEDF` | **PASS** | 642 | 642 | 0 | 4,484 | 0.03s |
| `0x81BE25AF` | **PASS** | 626 | 626 | 0 | 4,386 | 0.03s |
| `0x7415FAEC` | **PASS** | 544 | 544 | 0 | 3,812 | 0.02s |
| `0x642CD7FD` | **PASS** | 509 | 509 | 0 | 3,449 | 0.02s |
| `0xB1C1737C` | **PASS** | 524 | 524 | 0 | 3,508 | 0.02s |
| `0x03C91863` | **PASS** | 552 | 552 | 0 | 3,733 | 0.03s |
| `0x40BA1CB7` | **PASS** | 576 | 576 | 0 | 3,830 | 0.02s |
| **Total (10 Seeds)** | **10 / 10 PASS** | **5,620** | **5,620** | **0** | **38,299** | **6.37s** |

Representative seed (`0xB12EC068`) highlights:
- **3-Cycle Cache Hits**: 259
- **Perf Miss Pulses**: 222
- **AXI Line Refills (AR)**: 175 (Peak Concurrent ARs: 4)
- **Dirty Victim Writebacks (AW)**: 71
- **Uncacheable MMIO (R/W)**: 23 / 13
- **Out-of-Order Responses**: 93
- **VB Non-Conflict Bypass ARs**: 16
- **Snoops Accepted**: 23
- **Functional Coverage Bins Met**: 35 / 35 (100%)

---

## 5. Black-Box DV Findings

**None.** All 10 randomized seeds (5,620 verified sequences across 38,299 total simulation cycles) passed with zero data mismatches, zero protocol violations, and 35 / 35 functional coverage bins satisfied against `docs/rtl_docs_db/Memory/L1D_Cache_64.json`.
