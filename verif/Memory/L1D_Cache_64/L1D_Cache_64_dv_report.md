# Black-Box Design Verification Report: `L1D_Cache_64`

- **Target Module**: `L1D_Cache_64` (4KB 4-Way Set-Associative 64-Bit Write-Back / Write-Allocate Synchronous Tag+Data SRAM L1 Data Cache with 3-Cycle Registered Hit Pipeline, Decoupled 1-Entry Writeback Victim Buffer, Uncacheable MMIO Bypass, and AXI4 Bus Fault Propagation)
- **Stage / Category**: `Memory`
- **Verification Verdict**: **PASS** (`10 / 10` seeds passed, `3,820` sequences verified, `0` failures)
- **Specification Sources**:
  - `docs/rtl_docs_db/Memory/L1D_Cache_64.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp`

---

## 1. Layered Testbench Architecture

1. **`L1D_Cache_64_Generator`**: Generates directed + boundary + seeded constrained-random CPU memory sequences (variable length per seed, `338`–`449` sequences) covering:
   - **A–H (Cacheable Core & Victim Buffer)**: 3-cycle registered load/store hits (`IDLE -> TAG_CHECK -> TAG_RESP`), byte-lane `cpu_write_strb` masks (including `0x00`), cold read/write misses (`9c` clean miss), 4-way PLRU dirty evictions (`12c` with idle VB), decoupled background VB draining with concurrent `3c` CPU hits, VB-full stalls in `VB_CAP_0`, same-address `vb_addr_conflict` coherency hazards (load & store), and `Set 63` boundary.
   - **I (Uncacheable MMIO Bypass & VB Serialization)**: Single-beat (`arlen=0`/`awlen=0`) 8-byte-aligned uncacheable reads (`4c`) and writes (`5c`) with arbitrary byte offsets and strobes (`0xFF`, `0x0F`, `0xF0`, `0x01`, `0x00`, `0x5A`), non-allocation proof (cacheable load after UC store/load must miss in `9c`), UC read/write serialization while the Victim Buffer is draining (`AXI_SLOW_WR`), and deterministic `UC_AW_START` overlap with a stalled `VB_AW_START` (`AXI_FIXED` AW backpressure >= 10 cycles).
   - **J (AXI4 Bus Fault Propagation & Allocation Suppression)**: `SLVERR (2'b10)` and `DECERR (2'b11)` injection on UC reads (`4c`, `cpu_bus_fault=1`, `cpu_read_data=0`), UC writes (`5c`, `cpu_bus_fault=1`), cacheable clean load/store refill faults on beat 0 / beat 1 / both beats (`6c`, allocation suppressed), cacheable dirty miss refill faults (`9c`, dirty victim preserved), and **J6** clean valid victim + refill fault (`Set 13`, verifying overwritten clean victim invalidation so subsequent reads refetch coherent memory).
   - **K (Weighted Constrained-Random Stress)**: Mixed cacheable + uncacheable reads/writes with randomized AXI4 error injection across `AXI_FAST`, `AXI_SLOW_WR`, and `AXI_RAND_BP`.
2. **`L1D_Cache_64_Driver` & `L1D_AxiSlave64`**:
   - Drives CPU pins (`cpu_req_addr`, `cpu_req_valid`, `cpu_uncacheable`, `cpu_write_en`, `cpu_write_strb`, `cpu_write_data`) and holds them stable while `dcache_stall == 1`.
   - Independent dual-channel 64-bit AXI4 slave supporting `AXI_FAST`, `AXI_SLOW_WR`, `AXI_FIXED`, `AXI_RAND_BP`, and per-transaction `SLVERR`/`DECERR` injection on `m_axi_rresp` (beat 0, beat 1, both) and `m_axi_bresp` (single-beat UC writes).
3. **Passive `InMonitor` & `OutMonitor` (`const VL1D_Cache_64_dv* dut`)**:
   - Strictly decoupled from Driver/Generator; observes CPU pins, `cpu_bus_fault`, `perf_miss_pulse`, and all 5 AXI4 channels passively every cycle, verifies CPU pin stability during stalls, and logs cycle-collapsed activity when `--io-trace` is enabled.
4. **`L1D_Cache_64_Checker`**:
   - Byte-accurate golden memory model (`Axi4SparseMemory`), AXI4 `AW`/`AR`/`W` stability checks (`Axi4StabilityMonitor`), `vb_addr_conflict` and `!vb_busy` UC serialization checks, registered `perf_miss_pulse` timing & exact-count checks (`0` on hits & UC; `1` on cacheable misses, firing on the cycle immediately following `TAG_CHECK` at `start_cycle + 2`), `cpu_bus_fault` and `cpu_read_data == 0` checks, allocation-suppression checks, and exact zero-wait-state latency checks (`3c` hit, `4c` UC read, `5c` UC write, `6c`/`9c` faulting refill, `9c`/`12c` clean/dirty miss).

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail`
- **Seeds Run**: `10 / 10` (`0x178B8C8B`, `0xA127C655`, `0x9DAA2F48`, `0xE9B611FB`, `0xAC527854`, `0x44461616`, `0x8C979436`, `0xD86BB6CF`, `0x878F8D0F`, `0x798338FA`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `3,820`
- **Functional Coverage**: `18 / 18` bins goal-met (`verif/coverage_db.json`)

| Test Category | Status | Notes |
| :--- | :---: | :--- |
| **A–H. Cacheable Hits/Misses, PLRU, VB Drain, Coherency Guard** | **PASS** | All `3c` registered hits (`IDLE -> TAG_CHECK -> TAG_RESP`), `9c`/`12c` clean/dirty misses, registered `perf_miss_pulse` at `start_cycle + 2`, concurrent hits during VB, VB-full stalls, and `vb_addr_conflict` pass. |
| **I. Uncacheable MMIO Bypass & VB Serialization** | **PASS** | `4c` UC read, `5c` UC write, 8-byte alignment, byte strobes, non-allocation, `perf_miss_pulse = 0`, and deterministic `UC_AW_START`/`VB_AW_START` overlap pass. |
| **J1–J6. UC Faults, Refill Faults & Clean Victim Invalidation** | **PASS** | `cpu_bus_fault = 1`, `cpu_read_data = 0`, `4c`/`5c`/`6c`/`9c` latencies, allocation suppression, and clean-victim invalidation in `ALLOCATE` pass. |
| **K. Weighted Constrained-Random Stress** | **PASS** | All 10 seeds pass with zero AXI4 protocol violations, zero data mismatches, and zero deadlocks. |

---

## 3. Black-Box DV Findings

- **None.** All 10 randomized seeds (`3,820` sequences) and all `18 / 18` functional coverage bins passed cleanly against the updated synchronous Tag+Data SRAM `IDLE -> TAG_CHECK -> TAG_RESP` specification.
