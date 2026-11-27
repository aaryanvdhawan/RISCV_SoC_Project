# Black-Box Design Verification Report: `L1D_Cache_64`

- **Target Module**: `L1D_Cache_64` (4KB 4-Way Set-Associative 64-Bit Write-Back / Write-Allocate Synchronous-SRAM L1 Data Cache)
- **Stage / Category**: `Memory`
- **Specification Sources**:
  - `docs/rtl_docs_db/Memory/L1D_Cache_64.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Memory/L1D_Cache_64/L1D_Cache_64.trace`

---

## 1. Layered Testbench Architecture

1. **`L1D_Cache_64_Generator`**: Generates 164 CPU memory sequences (`SEQ#0001`–`SEQ#0164`) parameterized by a reproducible 32-bit `--seed`, covering directed synchronous load/store hits, turnaround hazards, byte-lane strobes (including zero-strobe), write-allocate misses, 4-way PLRU dirty evictions (triggered by both stores and loads), set boundaries, and seeded constrained-random stress with AXI4 wait-state backpressure.
2. **`L1D_Cache_64_Driver`**:
   - **CPU Driver**: Assigns monotonically increasing `seq_id`, drives physical DUT request pins (`cpu_req_addr`, `cpu_req_valid`, `cpu_write_en`, `cpu_write_strb`, `cpu_write_data`), and holds them stable while `dcache_stall == 1`.
   - **AXI4 Backing RAM Responder**: Services 2-beat 64-bit AXI4 Read Refill bursts (`AR`/`R`) and 2-beat 64-bit AXI4 Dirty Victim Eviction bursts (`AW`/`W`/`B`), supporting both zero-wait-state directed phases and randomized AXI4 backpressure across `AWREADY`, `WREADY`, `BVALID`, `ARREADY`, and `RVALID`.
3. **Passive `L1D_Cache_64_InMonitor` & `L1D_Cache_64_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VL1D_Cache_64_dv* dut`** with zero coupling to the Driver. `InMonitor` reconstructs launched transactions (`seq_id`, `start_cycle`), verifies CPU pin stability during stalls, and forwards `InTx` to the Checker. `OutMonitor` observes DUT CPU and AXI4 outputs, tracks `AR`/`AW` burst counts, checks per-cycle protocol invariants, and forwards `OutTx` to the Checker.
4. **`L1D_Cache_64_Checker`**: Maintains an independent byte-accurate golden memory model (`std::map<uint32_t, uint8_t>`) and verifies:
   - Exact 64-bit load data (`cpu_read_data`) against golden memory.
   - `cpu_read_data == 0` outside `READ_RESP` (whenever `dcache_stall == 1`, `!cpu_req_valid`, or `cpu_write_en == 1`).
   - Exact hit latencies per the 8-state synchronous-SRAM FSM (`1c` for store hits in `IDLE`, `2c` for load hits via `IDLE` -> `READ_RESP`).
   - `dcache_stall == 1` whenever any AXI4 channel (`AW`, `W`, `B`, `AR`, `R`) is active.
   - AXI4 burst invariants: 16-byte line alignment, `len = 1` (2 beats), `size = 3` (8 bytes), `burst = INCR (1)`, `wstrb = 0xFF`, and exact `wlast` assertion on beat 1.

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail`
- **Seeds Run**: `10 / 10` (`0xC7A49AB9`, `0x88773289`, `0xE7F004D5`, `0x2CF1CFCA`, `0x8873D903`, `0x2B3F6DE0`, `0xDF70360B`, `0x78205F12`, `0xA96BFDD3`, `0x76FA2CA9`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `1,640` (`164` per seed)
- **Representative Trace Seed**: `0xC7A49AB9` (`811` cycles, `83` Loads, `81` Stores, `47` Load Hits, `49` Store Hits, `68` AXI4 `AR` Refills, `27` AXI4 `AW` Dirty Evictions, `164 / 164 PASS`)

---

## 3. Verification Coverage Summary (Representative Seed `0xC7A49AB9`)

| Test Category | Scenarios Verified | Sequences | Observed Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **A. Cold Read Miss & Back-to-Back Sync Load Hits** | 2-beat AXI4 line refill (`0x80000000`) followed by Word 0, Word 1 (`0x80000008`), and back-to-back `READ_RESP -> IDLE -> READ_RESP` hits | 4 | `7c` (clean load miss) / `2c` (sync load hit) | **PASS** |
| **B. Byte-Granular Store Hits & Turnaround** | `cpu_write_strb` masks `0xFF`, `0x01`, `0x80`, `0x0C`, `0xF0`, `0x00`, `0x0F` across Word 0 & Word 1 plus Store->Load and Load->Store hit turnarounds | 11 | `1c` (store hit) / `2c` (load hit) | **PASS** |
| **C. Cold Write Miss (Write-Allocate)** | Partial-strobe store (`0x0F`) on uncached line (`0x80000100`) + Word 0 & Word 1 readback | 3 | `6c` (clean store miss) / `2c` (load hit) | **PASS** |
| **D. 4-Way PLRU Fill, Dirty Eviction & Re-Fetch** | Fill & dirty all 4 ways in Set 5 (`0x50 + k*0x400`), force dirty `AW`/`W`/`B` evictions via both a 5th-tag Store Miss and a 6th-tag Load Miss, then re-read all 6 tags | 22 | `6c`/`7c` (clean miss), `10c`/`11c` (dirty evict + refill), `1c`/`2c` (hit) | **PASS** |
| **E. Set Boundary Verification** | Max set index (`Set 63` = `0x800003F0` / `0x800003F8`) store and readback | 4 | `6c` / `1c` / `2c` | **PASS** |
| **F. Seeded Constrained-Random Stress + AXI Backpressure** | 120 random Loads/Stores across 4 sets x 6 competing tags with random byte strobes; first 40 zero-wait-state, next 80 with randomized AXI4 `AW`/`W`/`B`/`AR`/`R` wait states | 120 | `1c` / `2c` / `6c+` / `10c+` | **PASS** |
| **Total (Per Seed)** | **83 Loads + 81 Stores (68 AXI AR Refills, 27 AXI AW Dirty Evictions)** | **164** | **811 Total Cycles** | **164 / 164 PASS (0 FAIL)** |

---

## 4. Black-Box DV Findings

- **No RTL bugs or documentation discrepancies found.** Across all 10 randomized seeds (1,640 total CPU sequences), `L1D_Cache_64` matched the byte-accurate golden memory model, the documented 8-state synchronous-SRAM FSM (`IDLE`, `READ_RESP`, `AXI_AW_START`, `AXI_W_WAIT`, `AXI_B_WAIT`, `AXI_AR_START`, `AXI_R_WAIT`, `ALLOCATE`), single-cycle store hits (`1c`), synchronous load hits (`2c` via `READ_RESP`), `cpu_read_data == 0` outside `READ_RESP`, and AXI4 burst/backpressure protocol invariants.
