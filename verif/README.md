# RISC-V SoC 4-Tier Verification (DV) Suite (`verif/`)

This directory houses the **4-Tier Hardware Verification Stack** for the RISC-V SoC (`RV32IMFD` + `Sv32`), structured to scale cleanly from the single-core in-order SoC through 2-wide Out-of-Order, 2-way SMT, Coherent Multi-Core + I/O, and Hybrid GPU without C++ testbench bloat:

1. **Tier 1 — Formal Verification (`verif/formal/`):** SymbiYosys (`sby` + `z3`) proofs (`bmc`, `prove`, `cover`) for control-, arbiter-, CSR-, timer-, and CAM-centric modules.
2. **Tier 2 — System Simulation & In-Repo ISS Differential Co-Simulation (`verif/System/`):** Full-SoC Verilator simulation (`RISCV_SoC_sim.cpp`) with a self-contained, multi-hart-ready `RV32IMFD`+`Sv32` Instruction Set Simulator (`rv32_iss.hpp`) checking `RISCV_Core`'s `` `ifdef SIMULATION `` RVFI commit port in lockstep, paired with modular assembly tests (`tests/isa/*.S`) and a seeded random `RV32IMFD` program generator (`tests/gen_random_rv32.py`).
3. **Tier 3 — Lean Black-Box C++ Unit DV (`verif/common/` & `verif/<Stage>/<Module>/`):** Spec-derived C++17 Verilator testbenches for bit-exact numeric datapaths (`FPU`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`) and high-cycle memory/PTW stress (`L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `Sv32_PTW`). Every unit testbench is derived strictly from `docs/rtl_docs_db/<Stage>/<Module>.json` without inspecting SystemVerilog RTL source files.
4. **Tier 4 — Python `cocotb` + Verilator (`verif/cocotb/`):** Coroutine-based Python suites using `cocotbext-axi` + a continuous per-cycle AMBA AXI4 Section A3.2.1 protocol-stability monitor (`verif/cocotb/common/axi4_helpers.py`) for serial/packet I/O peripherals (`UART_AXI`, `SPI_AXI`, and future Phase 7–8 I/O & GPU blocks).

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

## 2. Shared C++17 DV Library (`verif/common/` v3)

`dv_manager.py` compiles all testbenches with `-std=c++17 -O2 -I verif/common`:

| Header | Purpose |
| :--- | :--- |
| `dv_harness.hpp` | `parse_dv_cli` (`--seed`, `--len`, `--trace`/`--vcd`, `--trace-file`, `--cov-out`), RAII `SimContext<VDut>`, `TagPool<N>` (round-robin OOO tag/ID allocator), `print_dv_summary`, hex/SeqID formatters |
| `trace_logger.hpp` | `CycleTraceLogger` — aligned, cycle-collapsed `.trace` writer (`RESET`/`IDLE`/`STALL` collapsing, zero I/O when disabled) |
| `dv_monitor.hpp` | Passive `const VDut*` monitors: `GenericHandshakeMonitor` (multi-cycle/stalling) & `SingleCycleMonitor` (1-cycle non-stalling) |
| `dv_rand.hpp` | `DvRng` (`pick_test_length`), `WeightedPicker<T>`, `NegPolicy`, and `INT32_CORNERS` / `FP32_CORNERS` / `FP64_CORNERS` pools |
| `dv_coverage.hpp` | `CoverageCollector` — black-box functional coverage & event counter bins with goal thresholds and per-seed JSON export |
| `fp_types.hpp` & `fp_golden.hpp` | Unified RV32FD types, 70-bit `fp_data_t` (`VlWide<3>`) packing, `UInt256`, `golden_round_unit`, `golden_acu_op`, `golden_fma_op`, `golden_div_op`, `golden_fpu_top` |
| `axi4_dv.hpp` (v3) | `Axi4WaitProfile`, `RdSchedMode`, `FaultRule`, `Axi4SparseMemory` (32b/64b + `.hex`/`.bin` loader), shared `Axi4WriteChannel`, multi-ID pipelined `Axi4Master32`/`Axi4Master64` BFMs (`id`, `queue_read()`, deterministic `rready`/`bready` stalls), fault-injecting `Axi4ReadSlave32`/`Axi4Slave32`/`Axi4Slave64` + multi-ID out-of-order/beat-interleaving `Axi4OooSlave64`, `apply_wstrb32`/`apply_wstrb64`, and `Axi4StabilityMonitor` (`AR`+`arid`, `AW`+`len`/`size`/`burst`/`awid`, `W`, `R`+`rid`, `B`+`bid`) |

---

## 2.5 Four-Tier Verification Allocation

| Tier | Runner / Location | Verified Modules & Capabilities |
| :--- | :--- | :--- |
| **Tier 1: Formal (`sby` + `z3`/`bitwuzla`)** | `./flow.py sby` (`verif/formal/<Module>/`) | **14 suites:** `AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI`, `CLINT_AXI`, `Timer_AXI`, `CSR_File`, `TLB`, `SMT_FetchArbiter`, `FetchBuffer`, `BranchPredictor`, `RenameUnit`, `ROB`, `IssueQueue`, `LSQ` (exhaustive `bmc` + `prove` + `cover`; runs locally outside sandbox) |
| **Tier 2: System Sim + ISS Co-Sim** | `./flow.py sys-sim --cosim` (`verif/System/`) | Full `RISCV_SoC_Top` 2-hart 4-wide RVFI (`RVFI_NRET = 4`) lockstep verification against `rv32_iss.hpp` (`RV32IMFD` + `Sv32` PTW + volatile MMIO/CSR & async IRQ sync): **42/42 PASS** on `tests/isa/01`–`14_smt_dual_hart.S` (`fast`/`slow_wr`/`rand_bp`) + **10/10 PASS** (`>= 51,000` retired insns) via `tests/gen_random_rv32.py` |
| **Tier 3: Lean Unit C++ DV** | `dv_manager.py` (`verif/<Stage>/<Module>/`) | **13 active units** (10-seed PASS, built on `verif/common/` v3): `ACU_Core`, `DIV_SQRT_Core`, `FMA_Core`, `FPU`, `RV32M`, `INT_ExecCluster`, `FP_ExecCluster`, `PRF_INT`, `PRF_FP`, `L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `Sv32_PTW` |
| **Tier 4: Python `cocotb`** | `./flow.py cocotb` (`verif/cocotb/`) | **2 suites:** `UART_AXI` (6/6) and `SPI_AXI` (5/5) via Verilator + `cocotbext-axi` + per-cycle `Axi4ProtocolMonitor` (auto-uses git-ignored `.venv-cocotb/`) |

---

## 3. Running Simulations & Inspecting Coverage

All commands are run from the repository root (`./flow.py` automatically sources `env.sh` at startup). All four verification runners (`sby`, `sys-sim`, `verilator`/`dv_manager.py`, and `cocotb`) share [`scripts/batch_ui.py`](../scripts/batch_ui.py): `-j 2` default concurrency, fail-fast enabled by default (`--no-fail-fast` / `--keep-going` to run the full batch), live elapsed time + `/proc` PGID RAM dashboard (with a 1–2 line detail tail strip on single-job runs), and `-v`/`--verbose` to stream raw tool output.

### Tier 1 — Formal Verification (`./flow.py sby`, run locally outside sandbox)

```bash
# Run all 13 SymbiYosys formal suites in parallel (-j 2, fail-fast on mid-run failure)
./flow.py sby

# Run specific formal suite(s) or continue past failures
./flow.py sby CSR_File TLB IssueQueue LSQ -j 2 --no-fail-fast
```

### Tier 2 — System Simulation & Differential ISS Co-Simulation (`./flow.py sys-sim`)

```bash
# Run all 14 modular RV32IMFD+Sv32+SMT assembly tests (tests/isa/*.S) in fast AXI4 mode
./flow.py sys-sim

# Run all 14 tests across all 3 AXI4 wait-state profiles (42 runs: fast, slow_wr, rand_bp)
./flow.py sys-sim --all-modes

# Run all 42 runs with lockstep 2-hart RVFI <-> RV32IMFD+Sv32 ISS differential co-simulation
./flow.py sys-sim --cosim --all-modes

# Generate and run 10 seeded random RV32IMFD programs (>= 50,000 retired instructions) under ISS co-sim
./flow.py sys-sim --cosim --random 10 --max-cycles 200000

# Run a specific .S, .hex, or .bin test with co-simulation and VCD waveform dump
./flow.py sys-sim tests/isa/11_sv32_vm.S --cosim --axi-mode rand_bp --vcd

# Run the legacy SystemVerilog BootROM BIST testbench
CCACHE_DISABLE=1 ./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv --no-vcd
```

### Tier 3 — Lean Unit C++ DV & Coverage (`./flow.py verilator` / `dv_manager.py`)

```bash
# List all documented modules and their C++ DV status
./flow.py verilator list

# Run a single module (1-row live dashboard + tail strip; VCD enabled by default)
./flow.py verilator L2_Cache --seed 0x20261114 --io-trace

# Run 10-seed parallel regression across all 13 active units (-j 2 default, auto-updates coverage_db.json & this README)
./flow.py verilator regress --all --num-seeds 10 --vcd-on-fail -j 2
# (Equivalent direct invocation: python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail)

# Inspect live project-wide coverage summary, per-module counters, or coverage holes
./flow.py verilator coverage
./flow.py verilator coverage --module L1D_Cache_64
./flow.py verilator coverage --holes
./flow.py verilator coverage --include-retired
```

### Tier 4 — Python `cocotb` Peripheral Suites (`./flow.py cocotb`)

```bash
# List registered cocotb suites
./flow.py cocotb --list

# Run all cocotb peripheral suites (UART_AXI + SPI_AXI) under Verilator
./flow.py cocotb

# Run a specific module with custom seed, FST waveform dump, or test regex filter
./flow.py cocotb UART_AXI --seed 0x12345678 --waves -k loopback
./flow.py cocotb SPI_AXI --seed 0xCAFEBABE
```

### Full CI Verification Suite

```bash
# 1. RTL lint (zero errors; verifies synthesis port list without -DSIMULATION)
./flow.py verilator lint

# 2. Tier 2: Lockstep ISS co-sim on all 13 ISA tests (39 runs) + 10 random RV32IMFD programs
./flow.py sys-sim --cosim --all-modes
./flow.py sys-sim --cosim --random 10 --max-cycles 200000

# 3. Tier 3: 10-seed black-box unit C++ DV regression across all 13 datapath/PRF/cache/PTW units
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail

# 4. Tier 4: Python cocotb peripheral verification (UART_AXI + SPI_AXI)
./flow.py cocotb

# 5. Tier 1 (locally outside sandbox): SymbiYosys formal verification (all 13 suites)
./flow.py sby
```

---

## 4. Live & Persistent Coverage Dashboard

Every `dv_manager.py run` and `regress` merges per-seed event counters into **`verif/coverage_db.json`** and automatically refreshes the tables below. Both **Latest Run** (for immediate coverage-hole detection) and **Lifetime Cumulative** counts (persistent across the project) are tracked.

<!-- COVERAGE:START -->
*Last Updated:* `2026-12-23 03:48:25 UTC` *(auto-updated by `dv_manager.py` from `verif/coverage_db.json`)*

### Project-Wide Lifetime Totals

| Metric | Cumulative Lifetime Count |
| :--- | ---: |
| **Total Regression Runs** | `220` |
| **Total Seeds Executed** | `1,974` |
| **Total Sequences Verified** | `1,191,115` |
| **Total Simulation Cycles** | `9,796,122` |

### Active C++ Unit DV Coverage & Event Counters (13 Units)

| Stage | Module | Latest Seeds | Latest Bins (Goal Met / Total) | Latest Seqs | Lifetime Seeds | Lifetime Seqs | Lifetime Cycles | Holes |
| :--- | :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: |
| `Execute` | **`ACU_Core`** | `10/10` | `20/20` (100%) | `14,443` | `100` | `144,038` | `377,473` | ✅ `0` |
| `Execute` | **`DIV_SQRT_Core`** | `10/10` | `17/17` (100%) | `5,534` | `90` | `51,230` | `788,912` | ✅ `0` |
| `Execute` | **`FMA_Core`** | `10/10` | `19/19` (100%) | `8,204` | `90` | `71,871` | `364,902` | ✅ `0` |
| `Execute` | **`FPU`** | `10/10` | `12/12` (100%) | `2,767` | `90` | `27,792` | `241,103` | ✅ `0` |
| `Execute` | **`FP_ExecCluster`** | `10/10` | `129/129` (100%) | `7,466` | `114` | `82,777` | `184,017` | ✅ `0` |
| `Execute` | **`INT_ExecCluster`** | `10/10` | `75/75` (100%) | `7,335` | `100` | `72,109` | `120,650` | ✅ `0` |
| `Execute` | **`PRF_FP`** | `10/10` | `57/57` (100%) | `11,564` | `80` | `69,737` | `71,542` | ✅ `0` |
| `Execute` | **`PRF_INT`** | `10/10` | `154/154` (100%) | `7,393` | `110` | `79,944` | `82,760` | ✅ `0` |
| `Execute` | **`RV32M`** | `10/10` | `11/11` (100%) | `5,939` | `91` | `53,431` | `360,167` | ✅ `0` |
| `Fetch` | **`L1I_Cache`** | `10/10` | `19/19` (100%) | `3,310` | `224` | `68,967` | `481,465` | ✅ `0` |
| `Memory` | **`L1D_Cache_64`** | `10/10` | `53/53` (100%) | `8,498` | `311` | `167,904` | `1,275,137` | ✅ `0` |
| `Memory` | **`L2_Cache`** | `10/10` | `41/41` (100%) | `4,725` | `144` | `52,920` | `566,088` | ✅ `0` |
| `Memory` | **`Sv32_PTW`** | `10/10` | `31/31` (100%) | `2,973` | `111` | `25,088` | `237,521` | ✅ `0` |

> All defined event bins across all active C++ unit DV modules meet their target goals (`0` coverage holes).

<details>
<summary>Retired / Migrated C++ Unit Suites (12 modules — historical lifetime totals preserved above)</summary>

| Stage | Module | Superseded By | Lifetime Seeds | Lifetime Seqs | Lifetime Cycles |
| :--- | :--- | :--- | ---: | ---: | ---: |
| `Commit` | `ROB` | Tier 1 Formal (`sby`) | `20` | `36,185` | `36,552` |
| `Fetch` | `BranchPredictor` | Tier 1 Formal (`sby`) | `20` | `24,961` | `25,990` |
| `Fetch` | `FetchBuffer` | Tier 1 Formal (`sby`) | `11` | `15,644` | `15,677` |
| `Issue` | `IssueQueue` | Tier 1 Formal (`sby`) | `20` | `16,429` | `16,652` |
| `Memory` | `TLB` | Tier 1 Formal (`sby`) | `31` | `31,462` | `32,528` |
| `Rename` | `RenameUnit` | Tier 1 Formal (`sby`) | `20` | `11,114` | `11,194` |
| `Top_Level` | `CLINT_AXI` | Tier 1 Formal (`sby`) | `31` | `13,445` | `24,795` |
| `Top_Level` | `CSR_File` | Tier 1 Formal (`sby`) | `21` | `18,968` | `19,635` |
| `Top_Level` | `PLIC_AXI` | Tier 1 Formal (`sby`) | `21` | `4,440` | `15,138` |
| `Top_Level` | `SPI_AXI` | Tier 4 `cocotb` | `40` | `18,141` | `4,276,429` |
| `Top_Level` | `Timer_AXI` | Tier 1 Formal (`sby`) | `32` | `15,411` | `51,083` |
| `Top_Level` | `UART_AXI` | Tier 4 `cocotb` | `52` | `17,107` | `118,712` |

</details>
<!-- COVERAGE:END -->
