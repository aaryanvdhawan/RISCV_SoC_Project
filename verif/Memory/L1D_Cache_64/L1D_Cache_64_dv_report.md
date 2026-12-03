# Black-Box Design Verification Report: `L1D_Cache_64`

- **Target Module**: `L1D_Cache_64` (4KB 4-Way Set-Associative 64-Bit Write-Back / Write-Allocate Synchronous-SRAM L1 Data Cache with Decoupled 1-Entry Writeback Victim Buffer & Coherency Guard)
- **Stage / Category**: `Memory`
- **Specification Sources**:
  - `docs/rtl_docs_db/Memory/L1D_Cache_64.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`

---

## 1. Layered Testbench Architecture

1. **`L1D_Cache_64_Generator`**: Generates 270 CPU memory sequences (`SEQ#0001`–`SEQ#0270`) parameterized by a reproducible 32-bit `--seed`, covering:
   - Directed synchronous load hits (`2c` via `IDLE -> READ_RESP`), single-cycle store hits (`1c`), load/store turnarounds, and all byte-lane `cpu_write_strb` masks (including zero-strobe `0x00`).
   - Cold clean read misses (`7c`) and write-allocate store misses (`6c`).
   - 4-way PLRU dirty evictions with local 3-cycle SRAM victim capture (`VB_CAP_0 -> VB_CAP_1 -> VB_COMMIT`) and overlapped AXI4 `AR`/`R` refill + `AW`/`W`/`B` drain (`9c` store / `10c` load at zero AXI read wait states).
   - Decoupled background victim writeback draining during concurrent CPU store hits (`1c`) and load hits (`2c`) with `dcache_stall = 0`.
   - Back-to-back dirty misses forcing victim-buffer-full stalls in `VB_CAP_0` until prior `m_axi_bvalid` completes.
   - Same-address victim buffer coherency hazards (`vb_addr_conflict`) for both Load re-fetch and partial-strobe Store write-allocate re-fetch of the exact line currently draining in `vb_state_t`.
   - Set boundary verification (`Set 63`) and 160 seeded constrained-random accesses across 4 sets x 6 competing tags under fast, slow-writeback, and fully randomized 5-channel AXI4 backpressure.
2. **`L1D_Cache_64_Driver`**:
   - **CPU Driver**: Assigns monotonically increasing `seq_id`, drives physical DUT request pins (`cpu_req_addr`, `cpu_req_valid`, `cpu_write_en`, `cpu_write_strb`, `cpu_write_data`), and holds them stable while `dcache_stall == 1`.
   - **Independent Dual-Channel AXI4 Backing RAM Responder**: Services 2-beat 64-bit AXI4 Read Refill bursts (`AR`/`R`) and 2-beat 64-bit AXI4 Dirty Victim Eviction bursts (`AW`/`W`/`B`) independently and concurrently, supporting `AXI_FAST` (0 wait states), `AXI_SLOW_WR` (0-wait `AR`/`R` with ~15-cycle `AW`/`W`/`B` backpressure), and `AXI_RAND_BP` (randomized wait states on all 5 channels).
3. **Passive `L1D_Cache_64_InMonitor` & `L1D_Cache_64_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VL1D_Cache_64_dv* dut`** with zero coupling to the Driver. `InMonitor` reconstructs launched transactions (`seq_id`, `start_cycle`), verifies CPU pin stability during stalls, and forwards `InTx` to the Checker. `OutMonitor` observes DUT CPU and independent AXI4 Write (`VB`) / Read (`Refill`) outputs, checks per-cycle protocol and coherency invariants, logs side-by-side AXI4 Write & Read activity to `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`, and forwards `OutTx` to the Checker.
4. **`L1D_Cache_64_Checker`**: Maintains an independent byte-accurate golden memory model (`std::map<uint32_t, uint8_t>`) and verifies:
   - Exact 64-bit load data (`cpu_read_data`) against golden memory, plus `cpu_read_data == 0` outside `READ_RESP`.
   - Exact documented latencies: `1c` store hit, `2c` load hit (including concurrently during background victim drain), `6c`/`7c` clean miss (0 read wait states, idle VB), and `9c`/`10c` dirty miss (0 read wait states, idle VB — even when `AW`/`W`/`B` is stalled).
   - `dcache_stall == 1` whenever AXI4 demand read refill (`AR`/`R`) is active, while permitting `dcache_stall == 0` during background victim writeback (`AW`/`W`/`B`).
   - Same-address coherency guard (`vb_addr_conflict`): asserts `m_axi_arvalid == 0` for `vb_addr` throughout `VB_AW_START`, `VB_W_WAIT`, and `VB_B_WAIT` until `m_axi_bvalid && m_axi_bready` completes.
   - AXI4 burst & stability invariants: 16-byte line alignment, `len = 1` (2 beats), `size = 3` (8 bytes), `burst = INCR (1)`, `wstrb = 0xFF`, exact `wlast` on beat 1, `VALID`/payload stability while waiting for `READY`, 1-entry VB exclusivity (`AW` never re-asserted before `B`), and matched `AW`/`B` counts.

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail`
- **Seeds Run**: `10 / 10` (`0x834D85C9`, `0xB1E214F8`, `0xFEEBDDAF`, `0x35AE3580`, `0xB12E0512`, `0x7CFD9D60`, `0x923FBD91`, `0xD6623CD0`, `0xBAD52C9A`, `0x0B41D491`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `2,700` (`270` per seed)
- **Representative Trace Seed**: `0x834D85C9` (`1,453` cycles, `140` Loads, `130` Stores, `80` Load Hits, `68` Store Hits, `122` AXI4 `AR` Refills, `61` AXI4 `AW`/`B` Dirty Evictions, `243` Overlapped `AR`+`AW` Cycles, `31` CPU Hits During Background VB Drain, `22` `VB_CAP_0` Full-Buffer Stalls, `2` `vb_addr_conflict` Coherency Stalls Resolved, `270 / 270 PASS`)

---

## 3. Verification Coverage Summary (Representative Seed `0x834D85C9`)

| Test Category | Scenarios Verified | Sequences | Observed Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **A. Cold Read Miss & Back-to-Back Sync Load Hits** | 2-beat AXI4 line refill (`0x80000000`) followed by Word 0, Word 1 (`0x80000008`), and back-to-back `READ_RESP -> IDLE -> READ_RESP` hits | 4 | `7c` (clean load miss) / `2c` (sync load hit) | **PASS** |
| **B. Byte-Granular Store Hits & Turnaround** | `cpu_write_strb` masks `0xFF`, `0x01`, `0x80`, `0x0C`, `0xF0`, `0x00`, `0x0F` across Word 0 & Word 1 plus Store->Load and Load->Store hit turnarounds | 11 | `1c` (store hit) / `2c` (load hit) | **PASS** |
| **C. Cold Write Miss (Write-Allocate)** | Partial-strobe store (`0x0F`) on uncached line (`0x80000100`) + Word 0 & Word 1 readback | 3 | `6c` (clean store miss) / `2c` (load hit) | **PASS** |
| **D. 4-Way PLRU Fill & Overlapped Dirty Eviction** | Fill & dirty all 4 ways in Set 5 (`0x50 + k*0x400`), force overlapped `VB_CAP` + `AR`/`R` + `AW`/`W`/`B` dirty evictions on 5th-tag Store and 6th-tag Load, then verify all 6 tags | 22 | `6c`/`7c` (clean miss), `9c`/`10c` (dirty VB + overlapped refill), `1c`/`2c` (hit) | **PASS** |
| **E. Decoupled VB Drain + Concurrent CPU Hits** | Set 6 dirty eviction under `AXI_SLOW_WR` completing in `10c` while `AW`/`W`/`B` drains; 5 concurrent Store (`1c`) & Load (`2c`) hits with `dcache_stall = 0` during `W`/`B` beats + full 5-tag readback | 24 | `10c` (decoupled dirty miss), `1c`/`2c` (concurrent hits during VB drain) | **PASS** |
| **F. Victim Buffer Full Stall (`VB_CAP_0`)** | Set 7 back-to-back dirty misses (`Tag #4`, `#5`, `#6`) under `AXI_SLOW_WR`, stalling in `VB_CAP_0` until prior `B` handshake completes, then verifying all 7 tags | 25 | `9c` (first dirty miss), `17c`–`19c` (VB-full stalled dirty misses) | **PASS** |
| **G. Same-Address Coherency Guard (`vb_addr_conflict`)** | Set 8 (Load re-fetch) & Set 9 (partial-strobe Store write-allocate re-fetch) targeting exact `vb_addr` currently draining in `vb_state_t`; verifies `m_axi_arvalid == 0` until `B[OKAY]` and coherent post-`B` readback/merge | 17 | `15c` (conflict load), `14c` (conflict write-alloc store) | **PASS** |
| **H. Set Boundary Verification** | Max set index (`Set 63` = `0x800003F0` / `0x800003F8`) store and readback | 4 | `6c` / `1c` / `2c` | **PASS** |
| **I. Seeded Constrained-Random Stress** | 160 random Loads/Stores across 4 sets x 6 competing tags with random byte strobes: 40 `AXI_FAST`, 40 `AXI_SLOW_WR`, 80 `AXI_RAND_BP` across all 5 AXI4 channels | 160 | `1c` / `2c` / `6c+` / `9c+` | **PASS** |
| **Total (Per Seed)** | **140 Loads + 130 Stores (122 AR Refills, 61 AW/B Dirty Evictions, 243 Overlap Cyc, 31 Hits During VB, 22 VB Full Stalls, 2 VB Coherency Conflicts)** | **270** | **1,453 Total Cycles** | **270 / 270 PASS (0 FAIL)** |

---

## 4. Black-Box DV Findings

- **No RTL bugs or documentation discrepancies found.** Across all 10 randomized seeds (`2,700` total CPU sequences), `L1D_Cache_64` matched the byte-accurate golden memory model, both documented FSMs (`state_t`: `IDLE`, `READ_RESP`, `VB_CAP_0`, `VB_CAP_1`, `VB_COMMIT`, `AXI_AR_START`, `AXI_R_WAIT`, `ALLOCATE`; `vb_state_t`: `VB_IDLE`, `VB_AW_START`, `VB_W_WAIT`, `VB_B_WAIT`), exact documented latencies (`1c` store hit, `2c` load hit, `6c`/`7c` clean miss, `9c`/`10c` decoupled dirty miss at zero read wait states), concurrent CPU hits during background victim writeback drain, `VB_CAP_0` full-buffer backpressure, same-address `vb_addr_conflict` coherency protection, `cpu_read_data == 0` outside `READ_RESP`, and all AXI4 burst/stability protocol invariants.
