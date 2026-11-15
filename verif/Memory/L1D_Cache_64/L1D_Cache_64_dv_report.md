# Black-Box Design Verification Report: `L1D_Cache_64`

- **Target Module**: `L1D_Cache_64` (4KB 4-Way Set-Associative 64-Bit Write-Back / Write-Allocate L1 Data Cache)
- **Stage / Category**: `Memory`
- **Specification Sources**:
  - `docs/rtl_docs_db/Memory/L1D_Cache_64.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`

---

## 1. Layered Testbench Architecture

1. **`L1D_Cache_64_Generator`**: Generates 162 CPU memory sequences (`SEQ#0001`–`SEQ#0162`) parameterized by a reproducible 32-bit `--seed` (`0x404F4449`), plus reset and inter-request idle bubbles.
2. **`L1D_Cache_64_Driver`**:
   - **CPU Driver**: Drives the physical DUT request pins (`cpu_req_addr`, `cpu_req_valid`, `cpu_write_en`, `cpu_write_strb`, `cpu_write_data`) and holds them stable while `dcache_stall == 1`.
   - **AXI4 Backing RAM Responder**: Services 2-beat 64-bit AXI4 Read Refill bursts (`AR`/`R`) and 2-beat 64-bit AXI4 Dirty Victim Eviction bursts (`AW`/`W`/`B`).
3. **Passive `L1D_Cache_64_InMonitor` & `L1D_Cache_64_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VL1D_Cache_64_dv* dut`** (zero direct coupling to the Driver). `InMonitor` observes the DUT's CPU request pins, reconstructs transactions (`seq_id`, launch cycle), checks pin stability during stalls, and calls `checker.write_input()`. `OutMonitor` observes the DUT's CPU output and AXI4 pins, calls `checker.write_output()`, and logs every cycle to `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`.
4. **`L1D_Cache_64_Checker`**: Maintains an independent byte-accurate golden memory model (`std::map<uint32_t, uint8_t>`) and verifies every load output, hit/miss/eviction latency, and AXI4 burst parameter invariant (`16B` alignment, `len=1`, `size=3`, `burst=INCR`).

---

## 2. Verification Coverage Summary

| Test Category | Scenarios Verified | Sequences | Observed Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **A. Cold Read Miss & Warm Read Hits** | 2-beat AXI4 line refill (`0x80000000`) followed by Word 0 & Word 1 (`0x80000008`) hits | 3 | `6c` (clean miss) / `1c` (hit) | **PASS** |
| **B. Byte-Granular Store Hits (`SB`/`SH`/`SW`/`SD`)** | `cpu_write_strb` masks `0x01`, `0x80`, `0x0C`, `0x0F`, `0xF0`, `0xFF` across Word 0 & Word 1 | 10 | `1c` | **PASS** |
| **C. Cold Write Miss (Write-Allocate)** | Partial-strobe store (`0x0F`) on uncached line (`0x80000100`) + Word 0 & Word 1 readback | 3 | `6c` (refill + write) / `1c` (hit) | **PASS** |
| **D. 4-Way PLRU Fill, Dirty Eviction & Re-Fetch** | Fill & dirty all 4 ways in Set 5 (`0x50 + k*0x400`), access 5th & 6th conflicting tags forcing `AW`/`W`/`B` write-back, then re-read all 6 tags | 22 | `6c` (clean miss) / `10c` (dirty evict + refill) / `1c` (hit) | **PASS** |
| **E. Set Boundary Verification** | Max set index (`Set 63` = `0x800003F0` / `0x800003F8`) store and readback | 4 | `6c` / `1c` | **PASS** |
| **F. Seeded Constrained-Random Stress** | 120 random Loads/Stores across 4 sets x 6 competing tags with random byte strobes (`seed = 0x404F4449`) | 120 | `1c` / `6c` / `10c` | **PASS** |
| **Total** | **86 Loads + 76 Stores (63 AXI AR Refills, 29 AXI AW Dirty Evictions)** | **162** | **604 Total Cycles** | **162 / 162 PASS (0 FAIL)** |

---

## 3. Black-Box DV Findings

- **No RTL bugs or documentation discrepancies found.** All 162 CPU load/store sequences, 63 AXI4 line refills, and 29 AXI4 dirty victim write-backs matched the byte-accurate golden memory model and documented 7-state FSM behavior (`IDLE`, `AXI_AW_START`, `AXI_W_WAIT`, `AXI_B_WAIT`, `AXI_AR_START`, `AXI_R_WAIT`, `ALLOCATE`).
