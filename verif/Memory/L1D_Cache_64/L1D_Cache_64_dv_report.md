# Black-Box Design Verification Report: `L1D_Cache_64`

- **Target Module**: `L1D_Cache_64` (4KB 4-Way Set-Associative 64-Bit Write-Back / Write-Allocate Synchronous Tag+Data SRAM L1 Data Cache with 3-Cycle Registered Hit Pipeline, Zero-Synonym VIPT Physical Tagging, D-TLB/Page-Fault Gating, Decoupled 1-Entry Writeback Victim Buffer, Uncacheable MMIO Bypass, and AXI4 Bus Fault Propagation)
- **Stage / Category**: `Memory`
- **Verification Verdict**: **PASS** (`10 / 10` seeds passed, `4,814` sequences verified, `0` failures)
- **Specification Sources**:
  - `docs/rtl_docs_db/Memory/L1D_Cache_64.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp`
- **Representative Trace File**: `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`

---

## 1. Layered Testbench Architecture

1. **`L1D_Cache_64_Generator`**: Generates directed + boundary + seeded constrained-random CPU+D-TLB memory sequences (`410`–`542` sequences per seed) covering:
   - **A–H (Cacheable Core & Victim Buffer)**: 3-cycle registered load/store hits (`IDLE -> TAG_CHECK -> TAG_RESP`), byte-lane `cpu_write_strb` masks (including `0x00`), cold read/write misses (`9c` clean miss), 4-way PLRU dirty evictions (`12c` with idle VB), decoupled background VB draining with concurrent `3c` CPU hits, VB-full stalls in `VB_CAP_0`, same-address `vb_addr_conflict` coherency hazards (load & store), and `Set 63` boundary.
   - **I (Uncacheable MMIO Bypass & VB Serialization)**: Single-beat (`arlen=0`/`awlen=0`) 8-byte-aligned uncacheable reads (`4c`) and writes (`5c`) with arbitrary byte offsets and strobes (`0xFF`, `0x0F`, `0xF0`, `0x01`, `0x00`, `0x5A`), non-allocation proof (cacheable load after UC store/load must miss in `9c`), UC read/write serialization while the Victim Buffer is draining (`AXI_SLOW_WR`), and deterministic `UC_AW_START` overlap with a stalled `VB_AW_START` (`AXI_FIXED` AW backpressure >= 10 cycles).
   - **J (AXI4 Bus Fault Propagation & Allocation Suppression)**: `SLVERR (2'b10)` and `DECERR (2'b11)` injection on UC reads (`4c`, `cpu_bus_fault=1`, `cpu_read_data=0`), UC writes (`5c`, `cpu_bus_fault=1`), cacheable clean load/store refill faults on beat 0 / beat 1 / both beats (`6c`, allocation suppressed), cacheable dirty miss refill faults (`9c`, dirty victim preserved), and **J6** clean valid victim + refill fault (`Set 13`, verifying overwritten clean victim invalidation so subsequent reads refetch coherent memory).
   - **L (Zero-Synonym VIPT Physical Tagging & D-TLB/Page-Fault Gating)**:
     - **L1 (Non-Identity Translation & Dirty Writeback to PA)**: 4-way dirty fill and 5th-PPN eviction using non-identity `cpu_pa_ppn` mappings, verifying dirty victims write back to physical address `{cpu_pa_ppn, va[11:4], 4'b0000}` rather than virtual address.
     - **L2 (Zero-Synonym VIPT Aliasing & `va[11:10]` Tag Bits)**: Different virtual pages mapped to the same `cpu_pa_ppn` hit the same cache line in `3c`; all four `va[11:10]` quadrants sharing the same set and `cpu_pa_ppn` resolve as 4 distinct physical tags without false aliasing.
     - **L3 (Same VA, Different PPN)**: Identical `cpu_req_addr` with different `cpu_pa_ppn` values never falsely hit each other.
     - **L4 (Translated Uncacheable MMIO)**: Non-identity `cpu_pa_ppn` uncacheable reads/writes verify AXI4 `AR`/`AW` use `{cpu_pa_ppn, va[11:3], 3'b000}`.
     - **L5 (TLB Miss Stalling)**: Multi-cycle `!cpu_tlb_hit && !cpu_page_fault` stalls (with stale `cpu_pa_ppn` during wait cycles) across cold/warm loads, warm stores, uncacheable MMIO, and concurrent Victim Buffer draining; verifies `dcache_stall = 1`, zero AXI/lookup launch during wait, and exact post-resolution latencies.
     - **L6 (Page Fault Suppression)**: Immediate (`tlb_hit=0, pf=1`), permission-fault (`tlb_hit=1, pf=1`), and delayed post-PTW page faults on cacheable loads/stores and uncacheable MMIO; verifies `dcache_stall = 0` in `IDLE` (`1c` post-resolution), zero AXI/VB activity, `cpu_bus_fault = 0`, `cpu_read_data = 0`, and suppressed allocation/store/MMIO.
   - **K (Weighted Constrained-Random Stress)**: Mixed cacheable + uncacheable reads/writes with VIPT non-identity VA remapping, randomized TLB miss wait cycles (`1..4c`), randomized immediate/permission/delayed page faults, and randomized AXI4 error injection across `AXI_FAST`, `AXI_SLOW_WR`, and `AXI_RAND_BP`.
2. **`L1D_Cache_64_Driver` & `L1D_AxiSlave64`**:
   - Drives CPU pins (`cpu_req_addr`, `cpu_req_valid`, `cpu_uncacheable`, `cpu_write_en`, `cpu_write_strb`, `cpu_write_data`) and D-TLB pins (`cpu_pa_ppn`, `cpu_tlb_hit`, `cpu_page_fault`, including multi-cycle TLB miss waits with stale `cpu_pa_ppn`), holding request pins stable while `dcache_stall == 1`.
   - Independent dual-channel 64-bit AXI4 slave supporting `AXI_FAST`, `AXI_SLOW_WR`, `AXI_FIXED`, `AXI_RAND_BP`, and per-transaction `SLVERR`/`DECERR` injection on `m_axi_rresp` (beat 0, beat 1, both) and `m_axi_bresp` (single-beat UC writes).
3. **Passive `InMonitor` & `OutMonitor` (`const VL1D_Cache_64_dv* dut`)**:
   - Strictly decoupled from Driver/Generator; observes CPU pins, D-TLB pins (`cpu_pa_ppn`, `cpu_tlb_hit`, `cpu_page_fault`), `cpu_bus_fault`, `perf_miss_pulse`, and all 5 AXI4 channels passively every cycle, verifies CPU pin stability during stalls and D-TLB pin stability after translation resolution, and logs cycle-collapsed activity when `--io-trace` is enabled.
4. **`L1D_Cache_64_Checker`**:
   - Physical-address-indexed byte-accurate golden memory model (`Axi4SparseMemory`), AXI4 `AW`/`AR`/`W` stability and physical-address checks (`Axi4StabilityMonitor`), TLB-miss idle-stall invariants, page-fault suppression checks, `vb_addr_conflict` and `!vb_busy` UC serialization checks, registered `perf_miss_pulse` timing & exact-count checks (`0` on hits, UC & page faults; `1` on cacheable misses at `resolve_cycle + 2`), `cpu_bus_fault` and `cpu_read_data == 0` checks, allocation-suppression checks, and exact zero-wait-state post-resolution latency checks (`1c` page fault, `3c` hit, `4c` UC read, `5c` UC write, `6c`/`9c` faulting refill, `9c`/`12c` clean/dirty miss).

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail`
- **Seeds Run**: `10 / 10` (`0xD07F02B0`, `0x924B9C60`, `0x92A6E1B7`, `0x35CC14C9`, `0x89DDE7A6`, `0x92A49AFA`, `0x13F4787B`, `0xAA1800F4`, `0x1CEC2F18`, `0x4A344219`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `4,814`
- **Functional Coverage**: `25 / 25` bins goal-met (`verif/coverage_db.json`)

| Test Category | Status | Notes |
| :--- | :---: | :--- |
| **A–H. Cacheable Hits/Misses, PLRU, VB Drain, Coherency Guard** | **PASS** | All `3c` registered hits (`IDLE -> TAG_CHECK -> TAG_RESP`), `9c`/`12c` clean/dirty misses, registered `perf_miss_pulse` at `resolve_cycle + 2`, concurrent hits during VB, VB-full stalls, and `vb_addr_conflict` pass. |
| **I. Uncacheable MMIO Bypass & VB Serialization** | **PASS** | `4c` UC read, `5c` UC write, 8-byte alignment, byte strobes, non-allocation, `perf_miss_pulse = 0`, and deterministic `UC_AW_START`/`VB_AW_START` overlap pass. |
| **J1–J6. UC Faults, Refill Faults & Clean Victim Invalidation** | **PASS** | `cpu_bus_fault = 1`, `cpu_read_data = 0`, `4c`/`5c`/`6c`/`9c` latencies, allocation suppression, and clean-victim invalidation in `ALLOCATE` pass. |
| **L1–L6. Zero-Synonym VIPT Tagging, TLB Miss & Page Fault Gating** | **PASS** | Non-identity physical tagging & dirty writeback to PA, VA aliasing hits, `va[11:10]` tag disambiguation, translated MMIO, multi-cycle TLB-miss stalling, and immediate/permission/delayed page-fault suppression all pass. |
| **K. Weighted Constrained-Random Stress** | **PASS** | All 10 seeds pass with zero AXI4 protocol violations, zero TLB/VIPT mismatches, zero data mismatches, and zero deadlocks. |

---

## 3. Black-Box DV Findings

- **None.** All 10 randomized seeds (`4,814` sequences) and all `25 / 25` functional coverage bins passed cleanly against the updated Zero-Synonym VIPT & TLB/Fault Gating specification in `docs/rtl_docs_db/Memory/L1D_Cache_64.json`.
