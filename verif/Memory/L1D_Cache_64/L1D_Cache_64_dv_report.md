# L1D_Cache_64 Black-Box Design Verification Report

## 1. Overview & Verification Artifacts

| Field | Value |
| :--- | :--- |
| **Target Module** | `L1D_Cache_64` |
| **Subsystem / Stage** | `Memory` |
| **Verification Mode** | Clean-Room Black-Box DV — Update Run (strict RTL isolation; derived solely from documentation) |
| **Specification Sources** | `docs/rtl_docs_db/Memory/L1D_Cache_64.json`, `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp` |
| **Representative Trace** | `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace` (seed `0x251A40EC`) |
| **Regression Summary JSON** | `verif/Memory/L1D_Cache_64/build/regress/summary.json` |
| **Overall Verdict** | **PASS (10 / 10 seeds passed, 8,356 sequences verified, 0 failures, 53 / 53 coverage bins met)** |

---

## 2. Layered Black-Box Testbench Architecture

`verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp` implements a decoupled 4-component Verilator C++17 testbench reusing shared utilities from `verif/common/` (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`, `axi4_dv.hpp`):

1. **Generator (`L1D_Cache_64_Generator`)**: Combines 11 directed/corner-case phases — updated for the **4 KB page-clamped stride-gated +2 hardware prefetcher (`ENABLE_PREFETCH = 1`)**, compressed MSHR refill installation, and `MISS_ALLOC -> INST_DRAIN` direct chaining (Sub-Phase 4C and expanded Phase 11 Sub-Phases 11A–11I) — with a seeded constrained-random stress phase (`dv::DvRng` + `dv::WeightedPicker` + `dv::FP64_CORNERS`, random length `250..420` per seed, including 4–7-line sequential stride streams and randomized unmerged `+2` prefetch fault injection) and explicit `DOC_ERROR` negative/fault injection.
2. **Driver & Multi-ID AXI4 Slave BFM (`L1D_Cache_64_Driver` + `Axi4OooSlave64`)**:
   - Assigns monotonically increasing `seq_id` and manages a unique in-flight 3-bit `cpu_req_tag` pool (`0..7`).
   - Provides a 4-ID out-of-order and beat-interleaving 64-bit AXI4 slave supporting `IN_ORDER`, `REVERSE_OOO`, `BEAT_INTERLEAVED`, `RAND_OOO_BP`, and `AXI_SLOW_WR` wait profiles plus per-beat `RRESP` (`EXOKAY`/`SLVERR`/`DECERR`) and `BRESP` fault injection.
   - Uses a 3-cycle quiescence streak in `WAIT_QUIESCENT` so queued `IDLE` Priority-6 background prefetches (`IDLE -> PF_TAG_CHECK -> PF_ALLOC`) cleanly launch and drain between phases.
3. **Passive Pin-Level Monitor (`L1D_Cache_64_PassiveMonitor`)**:
   - Connected strictly to `const VL1D_Cache_64_dv* dut` with zero coupling to the Generator or Driver.
   - Reconstructs accepted CPU requests, `cpu_resp_*` completions, `snoop_inval_*` handshakes, `perf_miss_pulse`, `mshr_busy`, and all AXI4 `AR`/`R`/`AW`/`W`/`B` beats directly from DUT pins.
   - Enforces AMBA AXI4 Section A3.2.1 channel stability (including `m_axi_arid` and `m_axi_awlen`/`awsize`/`awburst`), 16B/8B alignment, burst length/size/type invariants, per-MSHR Victim Buffer coherency guard, MMIO quiescence serialization, and post-reset quiescence.
   - Logs cycle-collapsed activity via `dv::CycleTraceLogger` to `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`.
4. **Independent Golden Checker / Scoreboard (`L1D_Cache_64_Checker`)**:
   - Maintains independent `golden_dram`, `axi_backed_dram` (for synchronous mid-flight reset recovery), `golden_mmio`, dirty-line tracking, per-ARID active read tracking, passive demand-vs-background-prefetch AR classification, per-phase AR address audit (required & forbidden AR assertions), passive `MISS_ALLOC -> INST_DRAIN` direct-chaining observation (`prev_perf_miss_pulse && cpu_resp_valid`), and demand-vs-unmerged-prefetch fault classification derived solely from `docs/rtl_docs_db/Memory/L1D_Cache_64.json`.
   - Verifies exact 64-bit load data, zeroed store/fault `cpu_resp_data`, echoed `cpu_resp_tag` and `cpu_resp_is_store`, exact `cpu_resp_bus_fault`, silent dropping of unmerged prefetch faults (zero spurious `cpu_resp_valid` and zero victim evictions), byte-exact dirty victim writebacks (`awlen=1, wstrb=0xFF`), 3-cycle hit latency (`IDLE -> TAG_CHECK -> TAG_RESP`), `perf_miss_pulse` counts, `mshr_busy` liveness, and 53 functional coverage bins (`verif/coverage_db.json`).

---

## 3. Verified Test Plan & Functional Coverage

All **53 / 53** black-box functional coverage bins (35 baseline + `mshr/miss_alloc_direct_drain` + 17 stride-gated `+2` prefetcher bins) reached their goal across the 10-seed regression:

| Phase | Verified Features & Corner Cases | Status |
| :--- | :--- | :---: |
| **Phase 1** | Isolated cold load miss (verifying 0 spurious prefetch without `+1` stride), 3-cycle hit pipeline (`IDLE -> TAG_CHECK -> TAG_RESP`), word 0/1 & unaligned byte offsets `addr[2:0]`, all 16 byte-lane write strobes (single-byte, halfword, word, sparse, full `0xFF`, zero `0x00`), non-sequential write-allocate store miss (0 prefetch), `cpu_req_ready` combinational-loop-freedom check | PASS |
| **Phase 2** | Zero-Synonym VIPT aliasing (different upper VA `[31:12]`, same `cpu_pa_ppn` -> 3-cycle hit), same VA with different `cpu_pa_ppn` (distinct physical lines), low physical tag bits `addr[11:10]`, boundary sets `0` and `63` (including 4 KB page-end `0x0FF0`) | PASS |
| **Phase 3** | 4-way associativity & invalid-way priority (0 evictions while `< 4` ways valid), 3-bit tree PLRU dirty victim eviction via decoupled 128-bit Victim Buffer (`awlen=1, wstrb=0xFF`), clean victim eviction (0 writebacks) | PASS |
| **Phase 4** | 4 concurrent outstanding MSHRs (`m_axi_arid` `0..3`), **hit-under-4-misses** (3-cycle out-of-order hits while all 4 MSHRs held in flight), **reverse out-of-order** AXI `RID` return, **beat-interleaved** AXI `RID` return across 4 active refills, and **Sub-Phase 4C `MISS_ALLOC -> INST_DRAIN` direct chaining** | PASS |
| **Phase 5** | Secondary-miss merging (`MSHR_SUB_DEPTH = 4`, single demand AXI AR), strict FIFO `INST_DRAIN` with in-place store-to-load byte forwarding, sub-entry queue full parking (5th request to same line -> automatic retry), all-4-MSHRs-full parking (5th distinct line -> deadlock-free retry with single `perf_miss_pulse`) | PASS |
| **Phase 6** | Victim Buffer coherency hazard (`mshr_vb_conflict_vec` blocking conflicting MSHR AR until VB `BVALID`), concurrent non-conflicting MSHR AR bypass while VB busy, back-to-back dirty victim evictions (`VB_CAP_0` stall waiting for `!vb_busy`) | PASS |
| **Phase 7** | Uncacheable MMIO (`cpu_uncacheable=1`) single-beat (`arlen=0, arid=0` / `awlen=0`) reads & partial/zero/full stores, serialization behind active MSHRs and slow Victim Buffer (`!mshr_any_active && !vb_busy`), MMIO read `RRESP` and write `BRESP` faults (`SLVERR`, `DECERR`, `EXOKAY`) | PASS |
| **Phase 8** | AXI4 refill bus faults (`SLVERR` beat 0, `DECERR` beat 1, `EXOKAY` beat 0) on full dirty set -> deferred eviction preserves all 4 dirty ways (0 writebacks, 0 SRAM corruption); fault on 4-sub-entry merged MSHR + clean 5th parked retry | PASS |
| **Phase 9** | Phase 6A `snoop_inval_*` hook: snoop miss, clean hit invalidation (`SNOOP_CHECK -> SNOOP_INVAL`, 0 WB, next load misses), dirty hit invalidation + VB writeback, `snoop_inval_ready` gating while `mshr_busy == 1`, simultaneous snoop-over-CPU priority in `IDLE`, back-to-back dirty snoops under slow VB | PASS |
| **Phase 10** | Negative / `DOC_ERROR` suppression for `cpu_tlb_hit == 0` and `cpu_page_fault == 1` (cacheable & uncacheable loads/stores -> zero responses, zero AXI traffic, zero `perf_miss_pulse`); mid-flight synchronous `reset` recovery while MSHRs active (all lines invalidated, stride tracker reset, clean post-reset operation) | PASS |
| **Phase 11** | **4 KB Page-Clamped Stride-Gated +2 Hardware Prefetcher (`ENABLE_PREFETCH = 1`)**: (11A.1) non-sequential suppression (isolated, `+2`, `-1`, and cross-4 KB-page misses emit 0 prefetch); (11A.2) confirmed `+1` demand miss stride triggers `+2` prefetch (`0x000, 0x010 -> pf 0x030`, forbidding `0x020`); (11A.3–11A.4) tagged load/store hit `+2` chain (`0x030 -> 0x050 -> 0x070`, `prefetched` 1→0) & no re-trigger on 2nd hit; (11B.1–11B.6) cross-1 KB intra-page `+2` prefetch (`0x03D0, 0x03E0 -> 0x0400 -> 0x0420`), `0xFE -> 0xFF` clamping on both stride miss and prefetched hit, and `0xFF` 4 KB boundary clamping (`-/-> 0x1000`) on miss, hit, and merge; (11C) demand merge & promotion (`mshr_is_pf` 1→0, `+2` queueing, `prefetched == 0`, and `last_miss_*_q` update verified by subsequent `+1` stride); (11D) redundant prefetch drops in `PF_TAG_CHECK` (already cached) & `PF_ALLOC` (`pf_mshr_match_hit` with `mshr_free_cnt >= 2`, `pf_vb_conflict`); (11E) MSHR reservation (`mshr_free_cnt >= 2` reserves ≥1 MSHR for demand misses); (11F) prefetch cancellation on uncacheable MMIO & snoop + clean snoop invalidation of prefetched line; (11G) unmerged prefetch AXI `SLVERR`/`DECERR` silent drop (0 spurious responses, 0 dirty evictions) + promoted prefetch fault propagation; (11H) clean unmerged prefetch evicting a dirty victim via VB; (11I) parked demand retry (`req_was_retry_q == 1`) does not re-queue prefetch even on a `+1` stride | PASS |
| **Phase 12** | Seeded constrained-random heavy stress (`RAND_OOO_BP` + periodic `AXI_SLOW_WR` bursts) mixing cacheable loads/stores, 4–7-line sequential stride streams (including 4 KB page-straddling streams), VIPT upper-VA randomization, MMIO R/W, snoops, TLB/page-fault suppression, demand refill faults, and unmerged `+2` prefetch faults, followed by full 24-line readback sweep | PASS |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Status | Sequences Verified | Passed | Failed | Cycles | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0x251A40EC` | **PASS** | 903 | 903 | 0 | 7,030 | 0.05s |
| `0x6D57E377` | **PASS** | 801 | 801 | 0 | 6,310 | 0.05s |
| `0x060B86D8` | **PASS** | 929 | 929 | 0 | 7,565 | 0.05s |
| `0xE5D22318` | **PASS** | 892 | 892 | 0 | 7,066 | 0.05s |
| `0x7B778C9D` | **PASS** | 767 | 767 | 0 | 6,356 | 0.04s |
| `0xDD7110F6` | **PASS** | 920 | 920 | 0 | 7,599 | 0.04s |
| `0x5EA80431` | **PASS** | 704 | 704 | 0 | 5,447 | 0.04s |
| `0xCF315508` | **PASS** | 858 | 858 | 0 | 6,650 | 0.04s |
| `0x363BF86C` | **PASS** | 825 | 825 | 0 | 6,478 | 0.04s |
| `0xAEDDF9E6` | **PASS** | 757 | 757 | 0 | 6,138 | 0.04s |
| **Total (10 Seeds)** | **10 / 10 PASS** | **8,356** | **8,356** | **0** | **66,639** | **0.44s** |

Representative seed (`0x251A40EC`) highlights:
- **3-Cycle Cache Hits**: 318
- **Perf Miss Pulses**: 538
- **AXI Line Refills (AR)**: 524 (Peak Concurrent ARs: 4)
- **Background Prefetch ARs**: 33
- **Dirty Victim WBs (AW)**: 123
- **Uncacheable MMIO (R/W)**: 28 / 21
- **Out-of-Order Responses**: 131
- **VB Non-Conflict Bypass ARs**: 25
- **Snoops Accepted**: 54
- **Functional Coverage Bins Met**: 53 / 53 (100%)

---

## 5. Black-Box DV Findings

**None.** All 10 randomized seeds (8,356 verified sequences across 66,639 total simulation cycles) passed with zero data mismatches, zero protocol violations, and 53 / 53 functional coverage bins satisfied against `docs/rtl_docs_db/Memory/L1D_Cache_64.json`.
