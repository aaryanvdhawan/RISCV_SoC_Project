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

## 2.5 Unit DV vs. System-Simulation Boundary

- **Unit DV (`verif/<Stage>/<Module>/`)**: Reserved for complex datapath, stateful memory, and architectural privilege/bus blocks (`FPU`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `CSR_File`, future `CLINT_AXI`/`PLIC_AXI`/`L2_Cache`/`TLB`/`PTW`).
- **System Simulation (`verif/System/RISCV_SoC_sim.cpp` + `tests/isa/*.S`)**: Primary verification vehicle for control & pipeline glue (`ControlUnit`, `HazardUnit`, `SignExtend`, `RegFile`, `FP_RegFile`, forwarding/stall/branch-flush/trap-flush integration) via `./flow.py sys-sim --all-modes`, alongside legacy `Testbenches/RISCV_Core_InOrder_tb.sv`.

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
*Last Updated:* `2026-12-05 00:19:57 UTC` *(auto-updated by `dv_manager.py` from `verif/coverage_db.json`)*

### Project-Wide Lifetime Totals

| Metric | Cumulative Lifetime Count |
| :--- | ---: |
| **Total Regression Runs** | `29` |
| **Total Seeds Executed** | `298` |
| **Total Sequences Verified** | `132,216` |
| **Total Simulation Cycles** | `758,992` |

### Per-Module Coverage & Event Counters

| Stage | Module | Latest Seeds | Latest Bins (Goal Met / Total) | Latest Seqs | Lifetime Seeds | Lifetime Seqs | Lifetime Cycles | Holes |
| :--- | :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: |
| `Execute` | **`ACU_Core`** | `10/10` | `20/20` (100%) | `14,899` | `10` | `14,899` | `39,239` | ✅ `0` |
| `Execute` | **`DIV_SQRT_Core`** | `10/10` | `17/17` (100%) | `5,703` | `10` | `5,703` | `87,330` | ✅ `0` |
| `Execute` | **`FMA_Core`** | `10/10` | `19/19` (100%) | `7,642` | `10` | `7,642` | `38,541` | ✅ `0` |
| `Execute` | **`FPU`** | `10/10` | `12/12` (100%) | `2,812` | `10` | `2,812` | `24,513` | ✅ `0` |
| `Execute` | **`RV32M`** | `10/10` | `11/11` (100%) | `5,794` | `10` | `5,794` | `38,690` | ✅ `0` |
| `Fetch` | **`L1I_Cache`** | `50/50` | `11/11` (100%) | `15,512` | `92` | `28,295` | `182,676` | ✅ `0` |
| `Memory` | **`L1D_Cache_64`** | `50/50` | `18/18` (100%) | `20,051` | `113` | `44,431` | `312,316` | ✅ `0` |
| `Top_Level` | **`CLINT_AXI`** | `10/10` | `6/6` (100%) | `3,612` | `21` | `10,285` | `17,427` | ✅ `0` |
| `Top_Level` | **`CSR_File`** | `1/1` | `30/30` (100%) | `787` | `11` | `10,012` | `10,384` | ✅ `0` |
| `Top_Level` | **`PLIC_AXI`** | `1/1` | `15/16` (94%) | `221` | `11` | `2,343` | `7,876` | ⚠️ `1` |

#### Active Coverage Holes (Latest Run Below Goal)

| Module | Event Bin | Hits / Goal |
| :--- | :--- | :---: |
| `PLIC_AXI` | `reset/mid_flight` | `0 / 1` |
<!-- COVERAGE:END -->
