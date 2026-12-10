# L2_Cache Black-Box Design Verification Report

## 1. Verification Metadata & Artifacts

| Field | Value |
| :--- | :--- |
| **Target Module** | `L2_Cache` (`Memory`) |
| **Specification Sources** | `docs/rtl_docs_db/Memory/L2_Cache.json`, `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Memory/L2_Cache/L2_Cache_tb.cpp` |
| **Cycle-Collapsed I/O Trace** | `verif/Memory/L2_Cache/L2_Cache.trace` |
| **Multi-Seed Regression Summary** | `verif/Memory/L2_Cache/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` |
| **Overall Status** | **PASS (10/10 seeds, 2,989/2,989 sequences, 0 failures, 24/24 coverage bins)** |

---

## 2. Layered Black-Box Verification Architecture

The testbench (`verif/Memory/L2_Cache/L2_Cache_tb.cpp`) is derived strictly from the documented specification in `docs/rtl_docs_db/Memory/L2_Cache.json` without inspecting any RTL source files:

1. **Generator (`L2_Cache_Generator`)**: Produces 9 directed verification phases covering every documented FSM state, datapath feature, boundary condition, negative error injection (`DOC_ERROR`), and malformed/corner input (`PURE_GIGO`), followed by a seeded constrained-random stress phase (`140–260` transactions per seed) plus a final hot-set integrity readback sweep.
2. **Driver (`L2_Cache_Driver` + `L2DramSlave32`)**: Drives the 64-bit core-side AXI4 slave port (`s_axi_*`), Phase 5 snoop invalidation port (`snoop_inval_*`), synchronous `reset`, and an independent 32-bit DRAM-side AXI4 slave responder (`m_axi_*`) supporting `AXI_FAST`, `AXI_SLOW_WR`, and `AXI_RAND_BP` wait-state profiles plus one-shot per-beat DRAM refill fault injection (`SLVERR`/`DECERR`).
3. **Passive Pin Monitors (`L2_Cache_InMonitor`, `L2_Cache_OutMonitor`)**: Strictly decoupled observers taking only `const VL2_Cache_dv* dut`. They reconstruct `InTx`/`OutTx` transactions from physical pin handshakes, enforce AXI4 channel stability on both `m_axi_*` (`AR`, `AW`, `W`) and `s_axi_*` (`R`, `B`), verify 16-byte alignment and burst attributes (`arlen=3`, `arsize=2`, `arburst=1`, `wstrb=4'hF`), check `S_IDLE` arbitration priority, and emit a cycle-collapsed aligned trace to `verif/Memory/L2_Cache/L2_Cache.trace`.
4. **Checker / Scoreboard (`L2_Cache_Checker`)**: Maintains an independent byte-addressed architectural golden memory (`gold_mem`, decoupled from the DRAM slave's backing `dram_mem`) and verifies:
   - Exact 64-bit read data on every beat (both normal and bank-1 wrap order `(req_word_off ^ r_beat_cnt)`).
   - Exact 128-bit dirty Victim Buffer writeback data against `gold_mem` on every `m_axi_aw/w/b` eviction.
   - Mutually exclusive 1-cycle `perf_l2_hit_pulse` / `perf_l2_miss_pulse` accounting per demand transaction and `perf_l2_prefetch_pulse` on OBL prefetch allocation.
   - Directed microarchitectural assertions (full-line write-miss DRAM read bypass, 4 KB page-boundary OBL prefetch clamp, Victim Buffer coherency guard under `AXI_SLOW_WR`, snoop clean/dirty behavior, `S_IDLE` arbitration priority, and DRAM fault propagation + allocation suppression).

---

## 3. Test Plan & Functional Coverage Summary

All **24/24** black-box functional coverage bins met their goals across the 10-seed regression:

| Phase / Category | Verified Behaviors & Coverage Bins | Status |
| :--- | :--- | :---: |
| **Phase 1: Demand Reads** | 1-beat (`arlen=0`) bank 0 & bank 1, 2-beat (`arlen=1`) normal (`B0->B1`) & wrap (`B1->B0`), hits, misses, `s_axi_rready` backpressure | PASS |
| **Phase 2: Demand Writes & GIGO** | 1-beat & 2-beat partial write misses/hits, alternating strobes (`0x0F`, `0x55`, `0xAA`, `0xF0`), `wstrb=0x00` (`PURE_GIGO`), unaligned low bits `addr[2:0] != 0` (`PURE_GIGO`) | PASS |
| **Phase 3: Full-Line Write-Miss Opt** | 2-beat full-strobe (`wr_buf_strb == 16'hFFFF`) write misses starting at Bank 0 and Bank 1 verified to bypass `m_axi_ar` refill (`dram_ar_count == 0`) | PASS |
| **Phase 4: 4-Way Set Assoc & Tree-PLRU** | Fill all 4 ways of a set, verify all 4 hit, force 5th/6th tag evictions of both clean and dirty victims, verify dirty data persists via DRAM writeback | PASS |
| **Phase 5: Victim Buffer & Coherency Guard** | Under `AXI_SLOW_WR`, evict dirty victim into VB, concurrently refill new line, immediately re-read evicted line (stalling in `S_MISS_PREP` on `vb_addr_conflict`), and issue back-to-back dirty evictions (`!vb_valid` wait) | PASS |
| **Phase 6: OBL Tagged Prefetcher** | Demand miss triggers `{tag, set+1}` prefetch (`perf_l2_prefetch_pulse`), demand hit on prefetched line clears tag and chains `{tag, set+2}`, `set=0xFF` clamps at 4 KB boundary (no cross-page prefetch to `{tag+1, 0x00}`), prefetch DRAM fault silently drops | PASS |
| **Phase 7: Snoop Invalidation & Arbitration** | Snoop clean hit (invalidates, no VB writeback), snoop dirty hit (invalidates & flushes via VB + immediate read coherency check under `AXI_SLOW_WR`), snoop miss (no-op), `S_IDLE` strict priority (`snoop > AR > AW`) | PASS |
| **Phase 8: DRAM Refill Faults (`DOC_ERROR`)** | `SLVERR` (`2'b10`) and `DECERR` (`2'b11`) injected across beats `0..3` on demand reads and partial write misses; verified error propagation on `s_axi_rresp`/`s_axi_bresp`, cache allocation suppression, and clean state preservation on retry | PASS |
| **Phase 9: Mid-Flight Reset Recovery** | Synchronous active-high `reset` clears valid/dirty/PLRU/VB metadata; post-reset demand read to previously cached line misses cleanly | PASS |
| **Phase 10: Constrained-Random Stress** | 10 independent 32-bit seeds mixing hot-set thrashing, sequential streams, page-boundary crossings, snoops, DRAM faults, zero-strobe GIGO, `AXI_FAST`/`AXI_SLOW_WR`/`AXI_RAND_BP`, and core backpressure, followed by full hot-set verification sweep | PASS |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L2_Cache --num-seeds 10 --vcd-on-fail
```

| Seed | Sequences Verified | Passed | Failed | Runtime | Status |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `0x452C51A6` | 236 | 236 | 0 | 0.01s | **PASS** |
| `0x28802646` | 292 | 292 | 0 | 0.02s | **PASS** |
| `0x2730B812` | 297 | 297 | 0 | 0.02s | **PASS** |
| `0x38E4D9DB` | 260 | 260 | 0 | 0.02s | **PASS** |
| `0x3E9391E6` | 318 | 318 | 0 | 0.02s | **PASS** |
| `0x7295EBC0` | 327 | 327 | 0 | 0.02s | **PASS** |
| `0x74F73A25` | 336 | 336 | 0 | 0.02s | **PASS** |
| `0x2900C3B3` | 333 | 333 | 0 | 0.02s | **PASS** |
| `0xC581E6CC` | 289 | 289 | 0 | 0.02s | **PASS** |
| `0x47BE672B` | 301 | 301 | 0 | 0.02s | **PASS** |
| **Total (10/10 Seeds)** | **2,989** | **2,989** | **0** | **5.06s wall** | **PASS** |

Representative single-seed trace (`0x452C51A6`, `verif/Memory/L2_Cache/L2_Cache.trace`):
- Total Simulation Cycles: `2,658`
- Sequences Verified: `236` (`236` Passed, `0` Failed)
- Victim Buffer Dirty Writebacks Verified: `37`
- OBL Prefetch Allocations Verified: `20`
- AXI4 Protocol Errors: `0`
- Functional Coverage: `24/24` bins goal-met

---

## 5. Black-Box DV Findings

No black-box functional, timing, or AXI4 protocol discrepancies were found. `L2_Cache` conforms to `docs/rtl_docs_db/Memory/L2_Cache.json` across all 10 randomized seeds and 2,989 verified sequences.
