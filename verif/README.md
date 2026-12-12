# RISC-V SoC Black-Box Design Verification (DV) Suite (`verif/`)

This directory contains the **Black-Box C++ Verilator Design Verification (DV)** suite for the RISC-V SoC (`RV32IMFD`). Every unit testbench and golden reference model is derived strictly from the structured hardware documentation (`docs/rtl_docs_db/<Stage>/<Module>.json` and `docs/RTL_Documentation.pdf`) without inspecting SystemVerilog RTL source files.

---

## 1. Architecture & Guardrails

### Layered C++ Testbench Architecture
Every unit testbench (`verif/<Stage>/<Module>/<Module>_tb.cpp`) follows a decoupled 4-component architecture:
1. **Generator** — Combines directed opcode/corner tables with a seeded, random-length, weighted constrained-random transaction bank (`--seed`, optional `--len`).
2. **Driver** — Assigns monotonic Sequence IDs (`seq_id`) and drives DUT input pins per the documented handshake/timing protocol.
3. **Passive Pin-Level Monitors (`const V<Module>_dv*` only)** — Observe only DUT physical pins (zero coupling to Driver/Generator), verify input stability during stalls, log cycle-collapsed activity to `<Module>.trace`, and forward `InTx`/`OutTx` to the Checker.
4. **Checker / Scoreboard & Coverage Collector** — Evaluates an independent spec-derived C++ golden reference model, verifies timing/protocol invariants, and records functional coverage event counters (`dv::CoverageCollector`).

### Negative / "Garbage-In, Garbage-Out" (GIGO) Policy
- **Documented Error / Fallback (`DOC_ERROR`)**: For spec-defined illegal inputs (e.g., non-NaN-boxed SP floats -> canonical `qNaN`, illegal CSR access -> `csr_illegal=1`), the checker asserts the documented error/fallback output and state-preservation invariants.
- **Undocumented / Pure GIGO (`PURE_GIGO`)**: For reserved encodings with undefined outputs, the checker asserts safety invariants only (no deadlock/FSM hang, clean recovery) and logs `GIGO-SAFE -> PASS`.

---

## 2. Shared C++17 DV Library (`verif/common/`)

`dv_manager.py` compiles all testbenches with `-std=c++17 -O2 -I verif/common`:

| Header | Purpose |
| :--- | :--- |
| `dv_harness.hpp` | `parse_dv_cli` (`--seed`, `--len`, `--trace`/`--vcd`, `--trace-file`, `--cov-out`), RAII `SimContext<VDut>`, `print_dv_summary`, hex/SeqID formatters |
| `trace_logger.hpp` | `CycleTraceLogger` — aligned, cycle-collapsed `.trace` writer (`RESET`/`IDLE`/`STALL` collapsing, zero I/O when disabled) |
| `dv_monitor.hpp` | Passive `const VDut*` monitors: `GenericHandshakeMonitor` (multi-cycle/stalling) & `SingleCycleMonitor` (1-cycle non-stalling) |
| `dv_rand.hpp` | `DvRng` (`pick_test_length`), `WeightedPicker<T>`, `NegPolicy`, and `INT32_CORNERS` / `FP32_CORNERS` / `FP64_CORNERS` pools |
| `dv_coverage.hpp` | `CoverageCollector` — black-box functional coverage & event counter bins with goal thresholds and per-seed JSON export |
| `fp_types.hpp` & `fp_golden.hpp` | Unified RV32FD types, 70-bit `fp_data_t` (`VlWide<3>`) packing, `UInt256`, `golden_round_unit`, `golden_acu_op`, `golden_fma_op`, `golden_div_op`, `golden_fpu_top` |
| `axi4_dv.hpp` | `Axi4WaitProfile`, `Axi4SparseMemory` (32b/64b + `.hex`/`.bin` loader), `Axi4ReadSlave32`, `Axi4Slave32`, `Axi4Slave64`, and `Axi4StabilityMonitor` |

---

## 2.5 Unit DV vs. Formal vs. System-Simulation Boundary

- **Unit DV (`verif/<Stage>/<Module>/`)**: Reserved for datapath, stateful memory, and register-rich peripheral/privilege blocks (**13** verified units: `FPU`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `CSR_File`, `CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `Timer_AXI`, `SPI_AXI`; future Step 3 targets: `L2_Cache`, `PTW`).
- **Formal Verification (`verif/formal/<Module>/`)**: Approved substitute for exhaustive C++ DV on control-, arbiter-, and protocol-centric modules (`AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI`) via `./flow.py sby` (SymbiYosys `sby` + `z3`, run locally outside sandbox).
- **System Simulation (`verif/System/RISCV_SoC_sim.cpp` + `tests/isa/*.S`)**: Primary verification vehicle for control & pipeline glue (`ControlUnit`, `HazardUnit`, `SignExtend`, `RegFile`, `FP_RegFile`, forwarding/stall/branch-flush/trap-flush integration, and SoC-level IRQ/MMIO routing) via `./flow.py sys-sim --all-modes` (**27/27 PASS** across `01`–`09_mmio_peripherals.S`), alongside legacy `Testbenches/RISCV_Core_InOrder_tb.sv`.

---

## 3. Running Tests & Inspecting Coverage

All commands are run from the repository root.

### Unit DV & Coverage (`dv_manager.py`)

```bash
# List all documented modules and their DV status
python3 .agents/skills/verilator-dv/scripts/dv_manager.py list

# Run a single module (single seed with VCD + cycle trace)
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run RV32M --seed 0x20261114 --trace --io-trace

# Run 10-seed parallel regression across all verified modules (auto-updates coverage_db.json & this README)
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail

# Inspect live project-wide coverage summary or per-module event counters
python3 .agents/skills/verilator-dv/scripts/dv_manager.py coverage
python3 .agents/skills/verilator-dv/scripts/dv_manager.py coverage --module L1D_Cache_64
python3 .agents/skills/verilator-dv/scripts/dv_manager.py coverage --holes
```

### System Simulation (`RISCV_SoC_sim` & Legacy SV BIST)

```bash
# Run all modular RV32IMFD assembly tests (tests/isa/*.S) in fast AXI4 mode
./flow.py sys-sim

# Run all system tests across all 3 AXI4 wait-state profiles (fast, slow_wr, rand_bp)
./flow.py sys-sim --all-modes

# Run a specific .S, .hex, or .bin test with VCD waveform dump
./flow.py sys-sim tests/isa/04_l1d_cache.S --axi-mode rand_bp --vcd

# Run the legacy SystemVerilog BootROM BIST testbench
CCACHE_DISABLE=1 ./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv --no-vcd
```

### Full CI Verification Suite

```bash
# 1. RTL lint (zero errors)
./flow.py verilator lint

# 2. 10-seed black-box unit DV regression across all verified modules
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail

# 3. Scalable system simulation across all AXI4 wait-state profiles
./flow.py sys-sim --all-modes

# 4. Legacy SystemVerilog BootROM BIST
CCACHE_DISABLE=1 ./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv --no-vcd
```

---

## 4. Live & Persistent Coverage Dashboard

Every `dv_manager.py run` and `regress` merges per-seed event counters into **`verif/coverage_db.json`** and automatically refreshes the tables below. Both **Latest Run** (for immediate coverage-hole detection) and **Lifetime Cumulative** counts (persistent across the project) are tracked.

<!-- COVERAGE:START -->
*Last Updated:* `2026-12-12 03:09:48 UTC` *(auto-updated by `dv_manager.py` from `verif/coverage_db.json`)*

### Project-Wide Lifetime Totals

| Metric | Cumulative Lifetime Count |
| :--- | ---: |
| **Total Regression Runs** | `88` |
| **Total Seeds Executed** | `798` |
| **Total Sequences Verified** | `366,199` |
| **Total Simulation Cycles** | `6,264,091` |

### Per-Module Coverage & Event Counters

| Stage | Module | Latest Seeds | Latest Bins (Goal Met / Total) | Latest Seqs | Lifetime Seeds | Lifetime Seqs | Lifetime Cycles | Holes |
| :--- | :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: |
| `Execute` | **`ACU_Core`** | `10/10` | `20/20` (100%) | `14,378` | `30` | `43,480` | `113,842` | ✅ `0` |
| `Execute` | **`DIV_SQRT_Core`** | `10/10` | `17/17` (100%) | `5,615` | `30` | `16,858` | `256,510` | ✅ `0` |
| `Execute` | **`FMA_Core`** | `10/10` | `19/19` (100%) | `7,513` | `30` | `23,536` | `119,284` | ✅ `0` |
| `Execute` | **`FPU`** | `10/10` | `12/12` (100%) | `3,134` | `30` | `9,134` | `78,527` | ✅ `0` |
| `Execute` | **`RV32M`** | `10/10` | `11/11` (100%) | `5,980` | `31` | `18,249` | `122,620` | ✅ `0` |
| `Fetch` | **`L1I_Cache`** | `10/10` | `15/16` (94%) | `2,751` | `153` | `44,881` | `314,628` | ⚠️ `1` |
| `Memory` | **`L1D_Cache_64`** | `10/10` | `25/25` (100%) | `3,202` | `174` | `69,128` | `473,501` | ✅ `0` |
| `Memory` | **`L2_Cache`** | `10/10` | `24/24` (100%) | `2,321` | `51` | `13,491` | `157,128` | ✅ `0` |
| `Memory` | **`Sv32_PTW`** | `10/10` | `19/19` (100%) | `1,819` | `41` | `8,468` | `89,731` | ✅ `0` |
| `Memory` | **`TLB`** | `10/10` | `29/29` (100%) | `9,539` | `31` | `31,462` | `32,528` | ✅ `0` |
| `Top_Level` | **`CLINT_AXI`** | `10/10` | `6/6` (100%) | `3,160` | `31` | `13,445` | `24,795` | ✅ `0` |
| `Top_Level` | **`CSR_File`** | `10/10` | `30/30` (100%) | `8,956` | `21` | `18,968` | `19,635` | ✅ `0` |
| `Top_Level` | **`PLIC_AXI`** | `10/10` | `15/16` (94%) | `2,097` | `21` | `4,440` | `15,138` | ⚠️ `1` |
| `Top_Level` | **`SPI_AXI`** | `10/10` | `39/39` (100%) | `4,556` | `40` | `18,141` | `4,276,429` | ✅ `0` |
| `Top_Level` | **`Timer_AXI`** | `10/10` | `36/36` (100%) | `4,736` | `32` | `15,411` | `51,083` | ✅ `0` |
| `Top_Level` | **`UART_AXI`** | `10/10` | `36/36` (100%) | `3,261` | `52` | `17,107` | `118,712` | ✅ `0` |

#### Active Coverage Holes (Latest Run Below Goal)

| Module | Event Bin | Hits / Goal |
| :--- | :--- | :---: |
| `L1I_Cache` | `cache/inv_on_allocate` | `0 / 1` |
| `PLIC_AXI` | `reset/mid_flight` | `0 / 1` |
<!-- COVERAGE:END -->
