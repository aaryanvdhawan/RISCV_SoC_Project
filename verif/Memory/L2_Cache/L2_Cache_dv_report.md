# L2_Cache Black-Box Design Verification Report

## 1. Verification Metadata & Artifacts

| Field | Value |
| :--- | :--- |
| **Target Module** | `L2_Cache` (`Memory`) |
| **Specification Sources** | `docs/rtl_docs_db/Memory/L2_Cache.json`, `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Memory/L2_Cache/L2_Cache_tb.cpp` (refactored on `verif/common/` v3, 1,461 lines) |
| **Cycle-Collapsed I/O Trace** | `verif/Memory/L2_Cache/L2_Cache.trace` |
| **Multi-Seed Regression Summary** | `verif/Memory/L2_Cache/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` |
| **Overall Status** | **PASS (10/10 seeds, 4,758/4,758 sequences, 0 failures, 41/41 coverage bins)** |

---

## 2. Layered Black-Box Verification Architecture

The testbench (`verif/Memory/L2_Cache/L2_Cache_tb.cpp`) is derived strictly from the documented specification in `docs/rtl_docs_db/Memory/L2_Cache.json` without inspecting any RTL source files:

1. **Generator (`L2_Cache_Generator`)**: Produces 9 directed verification phases covering every documented FSM state, datapath feature, microarchitectural optimization, boundary clamp, negative error path (`DOC_ERROR`), and malformed/corner input (`PURE_GIGO`), followed by a seeded constrained-random stress phase (`160–260` transactions per seed mixing sequential streams, hot-set thrashing, simultaneous `AR + AW` contention, snoops, idle OBL windows, faults across beats `0..7`, and zero-strobe GIGO) plus a final hot-set integrity readback sweep.
2. **Driver (`L2_Cache_Driver`)**: Composes `verif/common/` v3 `dv::axi4::Axi4Master64` (native `s_axi_arid` driving and deterministic `s_axi_rready`/`s_axi_bready` hold-off stalls), Phase 5 snoop invalidation (`snoop_inval_*`), synchronous active-high `reset`, and a 32-bit DRAM responder (`dv::axi4::Axi4Slave32`) supporting `AXI_FAST`, `AXI_SLOW_WR`, and `AXI_RAND_BP` wait-state profiles plus line-scoped per-beat DRAM refill fault injection (`SLVERR`/`DECERR` on beats `0..7`).
3. **Passive Pin Monitors (`L2_Cache_InMonitor`, `L2_Cache_OutMonitor`)**: Strictly decoupled observers taking only `const VL2_Cache_dv* dut`. They reconstruct `L2_InTx`/`L2_OutTx` transactions with monotonic `seq_id` from physical pin handshakes, enforce AMBA AXI4 Section A3.2.1 channel stability natively via `Axi4StabilityMonitor` v3 across `m_axi_*` (`AR`, `AW` including `awlen`/`awsize`/`awburst`, `W`) and `s_axi_*` (`R` including `s_axi_rid`, `B`), verify 16-byte alignment and burst attributes (`m_axi_arlen` in `{3, 7}` with 4 KB page-boundary check on dual bursts, `m_axi_awlen == 3`, `m_axi_arsize/awsize == 2`, `m_axi_arburst/awburst == 1`, `m_axi_wstrb == 4'hF`), enforce `S_IDLE` priority and fair `AR <-> AW` alternation (`last_was_ar_q`), and emit a cycle-collapsed aligned trace to `verif/Memory/L2_Cache/L2_Cache.trace`.
4. **Checker / Scoreboard (`L2_Cache_Checker`)**: Maintains an independent byte-addressed architectural golden memory (`gold_mem`, decoupled from the DRAM slave's backing `dram.mem`) and verifies:
   - Exact 64-bit read data on every beat (1-beat Bank 0/1, 2-beat normal & wrap `(req_word_off ^ r_beat_cnt)`) and exact 2-bit `s_axi_rid == s_axi_arid` echo on every `R` beat.
   - Exact 128-bit dirty Victim Buffer writeback data against `gold_mem` on every `m_axi_aw/w/b` eviction.
   - Mutually exclusive 1-cycle `perf_l2_hit_pulse` / `perf_l2_miss_pulse` accounting per demand transaction (including `perf_l2_hit_pulse == 1` on Stream Buffer hits and `0` pulses on snoops) and `perf_l2_prefetch_pulse` on OBL prefetch allocation.
   - Directed assertions for overlapped `S_ALLOCATE`/`S_WRITE_HIT` AXI responses under backpressure, full-line write-miss DRAM read bypass, stride-gated dual-line (`arlen=7`) bursts, Next-Line Stream Buffer (`sb`) hits and coherency invalidations, second-line fault isolation, 2-cycle `S_IDLE` OBL cooldown + 4 KB page-boundary clamping, fair `AR <-> AW` alternation, and Victim Buffer coherency guards.

---

## 3. Test Plan & Functional Coverage Summary

All **41/41** black-box functional coverage bins met their goals across the 10-seed regression (and 41/41 on the representative single seed `0xA288B503`):

| Phase / Category | Verified Behaviors & Coverage Bins | Status |
| :--- | :--- | :---: |
| **Phase 1: Demand Reads, ARID Echo & Overlapped R** | 1-beat (`arlen=0`) Bank 0/1, 2-beat (`arlen=1`) normal (`B0->B1`) & wrap (`B1->B0`), all 4 `s_axi_arid`/`s_axi_rid` encodings (`0..3`), overlapped `S_ALLOCATE` beat-0 delivery with `rready=1` and forced `rready=0` hold-off stability (`S_ALLOCATE -> S_R_RESP`) | PASS |
| **Phase 2: Partial Writes, Overlapped B & GIGO** | 1-beat & 2-beat partial write misses/hits (`0x55`, `0x0F`, `0xF0`, `0xAA`), overlapped `S_WRITE_HIT`/`S_ALLOCATE` `bvalid` with `bready=1` and forced `bready=0` hold-off stability (`-> S_B_RESP`), `wstrb=0x00` & unaligned low-bit `PURE_GIGO` safety | PASS |
| **Phase 3: Full-Line Write-Miss Optimization** | 2-beat full-strobe (`wr_buf_strb == 16'hFFFF`) write misses starting at Bank 0 and Bank 1 verified to bypass DRAM refill (`dram_ar_count == 0`) with fast & stalled `bready` | PASS |
| **Phase 4: 4-Way Tree-PLRU & Victim Buffer** | Fill all 4 ways of a set with dirty writes, verify all 4 hit, force dirty evictions under `AXI_FAST` (`S_TAG_RESP` fast-path VB push) and `AXI_SLOW_WR` (`vb_valid == 1 -> S_MISS_PREP` stall), and immediately re-read evicted lines (`vb_addr_conflict` coherency guard) | PASS |
| **Phase 5: Dual-Line (32 B) Burst & Stream Buffer** | Back-to-back sequential demand read misses launch `m_axi_arlen == 7` (32 B) bursts; subsequent lines hit Stream Buffer (`dram_ar_count == 0`, `perf_l2_hit_pulse == 1`, normal & wrap); 4 KB page boundary (`set == 0xFF`) clamps to `arlen=3`; second-line `SLVERR`/`DECERR` (beats `4..7`) silently drops SB without faulting demand line; demand-line fault (beats `0..3`) suppresses both demand & SB; SB coherency verified for write invalidation, snoop invalidation, L2 dirty tag priority over stale SB, `!vb_next_conflict` dual-burst suppression, and SB hit with dirty victim while VB is busy (`S_MISS_PREP`) | PASS |
| **Phase 6: OBL Tagged Prefetcher (2-Cycle Cooldown)** | Demand miss + idle window triggers `{tag, set+1}` prefetch (`perf_l2_prefetch_pulse`); demand hit on prefetched line chains `{tag, set+2}`; `set == 0xFF` clamps at 4 KB page boundary (0 prefetch pulses, next page misses); prefetch DRAM `SLVERR` silently drops allocation; immediate snoop cancels `pf_pending` before cooldown | PASS |
| **Phase 7: Snoop & Fair `AR <-> AW` Arbitration** | Snoop clean hit (invalidates, no VB flush), snoop miss (no-op), snoop dirty hit (invalidates & flushes via VB under `AXI_SLOW_WR` with coherent readback); `S_IDLE` strict `snoop > AR/AW` priority and fair `AR <-> AW` alternation verified in both directions (`last_was_ar=0 -> AR wins`, `last_was_ar=1 -> AW wins`) plus 4-round sustained contention | PASS |
| **Phase 8: DRAM Refill Faults (`DOC_ERROR`)** | `SLVERR` (`2'b10`) and `DECERR` (`2'b11`) injected across every beat `0..3` on demand reads and partial write misses; verified error propagation (`s_axi_rresp`/`s_axi_bresp`), cache allocation suppression, and clean retry recovery | PASS |
| **Phase 9: Mid-Flight Sync Reset Recovery** | Synchronous active-high `reset` clears valid/dirty/prefetched/PLRU/SB/VB state; post-reset demand read to previously cached line misses cleanly | PASS |
| **Phase 10: Constrained-Random Stress** | 10 independent 32-bit seeds mixing sequential streams, random reads/writes (all 4 `arid`s), simultaneous `AR+AW` contention, idle OBL windows, snoops, DRAM faults across beats `0..7`, zero-strobe GIGO, `AXI_FAST`/`AXI_SLOW_WR`/`AXI_RAND_BP`, and core backpressure, followed by a full hot-set coherency sweep | PASS |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail
```

| Seed | Sequences Verified | Passed | Failed | Cycles | Runtime | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0x15271E9F` | 451 | 451 | 0 | 4,538 | 0.03s | **PASS** |
| `0x57DF2DB3` | 522 | 522 | 0 | 5,062 | 0.03s | **PASS** |
| `0x89969188` | 475 | 475 | 0 | 4,705 | 0.03s | **PASS** |
| `0x61BC886D` | 478 | 478 | 0 | 4,801 | 0.02s | **PASS** |
| `0x1B5905B4` | 514 | 514 | 0 | 5,208 | 0.02s | **PASS** |
| `0x34E83BD7` | 486 | 486 | 0 | 4,786 | 0.03s | **PASS** |
| `0x2B7DBCBD` | 458 | 458 | 0 | 4,619 | 0.03s | **PASS** |
| `0x58AC8E0D` | 419 | 419 | 0 | 4,276 | 0.03s | **PASS** |
| `0xBDB14198` | 465 | 465 | 0 | 4,726 | 0.03s | **PASS** |
| `0x8B0369DD` | 490 | 490 | 0 | 5,016 | 0.03s | **PASS** |
| **Total (10/10 Seeds)** | **4,758** | **4,758** | **0** | **47,737** | **0.34s wall** | **PASS** |

Representative seed (`0x15271E9F`):
- Total Simulation Cycles: `4,538`
- Sequences Verified: `451` (`451` Passed, `0` Failed)
- Victim Buffer Writebacks Verified: `64`
- Dual-Line DRAM Bursts (`m_axi_arlen == 7`): `71`
- OBL Prefetch Allocations Verified: `3`
- AXI4 Protocol Errors: `0`
- Functional Coverage: `41/41` bins goal-met

---

## 5. Black-Box DV Findings

No black-box functional, timing, coherency, or AXI4 protocol discrepancies were found. `L2_Cache` conforms to `docs/rtl_docs_db/Memory/L2_Cache.json` across all 10 randomized seeds (4,758 verified sequences, 41/41 coverage bins goal-met).
