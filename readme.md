# RISC-V SoC Project

This repository contains the design and implementation of a RISC-V System on Chip (SoC) with the following specifications:

- **Dual Core CPU** with a shared L2 Cache (`RV32IMFD` 5-stage pipelined architecture)
- **USB Controller** for USB interface
- **System Memory** for storage and data transfer (L1I Cache, 64-bit Write-Back L1D Cache, AXI4 Interconnect, BootROM)
- **Small GPU** for graphical operations (details to be specified)

## DISCLAIMER

This project is/was being developed using Google Gemini IE Generative AI. I am using it to develop my skills and understanding of proper practices, and quite frankly, using this as a living documentary on how AI is getting better at low-level digital logic design and verification. ***IT IS EXTREMELY IMPORTANT*** that anyone who uses generative AI for anything understands that AI is not a replacement, but a tool. I am using it to automate certain processes and manage the codebase as it continues to grow. This tool is here to stay so I've elected to get better at using it.

***I DO NOT CONDONE THE USE OF AI*** for things like creative work (art, graphics, music, video). AI has serious impacts on society as it has shown to raise energy prices, water bills, and air quality. In my usage of local AI models, I've found that they run out of context extremely quickly, hence I'm using a cloud-based one. I'd prefer local, but just don't have the capabilities yet.

---

## Project Progress Status

*Checkpoint Date: December 5, 2026*

### 1. RTL Implementation (`rtl/`)

- **Single-Core Privileged `RV32IMFD` 5-Stage Pipelined SoC (`RISCV_SoC_Top` / `RISCV_Core`) — Implemented**:
  - **Top-Level, Privilege & Bus**: `RISCV_SoC_Top`, `RISCV_Core` (`M`/`S`/`U` privilege modes, single-commit-point precise traps, `FENCE.I`, uncacheable MMIO bypass), `CSR_File`, `HazardUnit`, `AXI_Interconnect` (2-master × 8-slave crossbar with `DECERR` unmapped responder), `axi4_if`, `BootROM_AXI` (with built-in RV32IMFD, forwarding/hazard, and IEEE-754 special-value self-test), `CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI`, and `Dummy_AXI_RAM` / `Dummy_AXI_RAM_Top`.
  - **Fetch & Memory**: `L1I_Cache` (2-way set-associative instruction cache with `FENCE.I` invalidation and bus-fault propagation) and `L1D_Cache_64` (4-way 64-bit write-back data cache with victim buffer, uncacheable MMIO bypass, and bus-fault propagation).
  - **Decode**: `ControlUnit` (with `SYSTEM`/`MISC-MEM` and full `illegal_instr` decode), `ALUControl`, `RegFile`, `FP_RegFile`, and `SignExtend`.
  - **Execute**: `ALU`, `RV32M` (with `SRT_Radix4_Divider`), and IEEE-754 single/double-precision `FPU` (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `FPU_Rounding_Unit`, `LZC_64`).
- **Remaining SoC Subsystems — Planned / Not Started**:
  - `L2_Cache` & `Sv32` Virtual Memory (Phase 3).
  - Out-of-Order Execution & Superscalar scaling (Phase 4).
  - Dual-core CPU integration, USB Controller, and Small GPU (Phase 5).

### 2. Documentation (`docs/`)

- **RTL Documentation Database & PDF**: **37 / 37** RTL units (modules, formal `*_core` wrappers, and `axi4_if`) are documented and up-to-date in `docs/rtl_docs_db/` and compiled into [`docs/RTL_Documentation.pdf`](docs/RTL_Documentation.pdf).

### 3. Verification (`verif/` & `Testbenches/`)

- **Black-Box Verilator C++ DV (`verif/`, 10-seed PASS)**: **13** units (`ACU_Core`, `DIV_SQRT_Core`, `FMA_Core`, `FPU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `CSR_File`, `CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `Timer_AXI`, `SPI_AXI`).
- **Formal Verification (`verif/formal/<Module>/`, SymbiYosys `sby` + `z3`)**: **3** units proven (`AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI` — `bmc`, `prove`, `cover` **PASS**). Formal verification is an approved substitute for exhaustive C++ DV on control-, CSR-, arbiter-, and protocol-centric modules (see `.agents/CONTEXT.md` for the Formal vs. C++ DV vs. Hybrid cost/benefit guide).
- **System-Level Simulation (`verif/System/` & `Testbenches/`)**:
  - Scalable C++ System-Sim (`./flow.py sys-sim --all-modes`): **27/27 PASS** (`01`–`09_mmio_peripherals.S` across `fast`, `slow_wr`, and `rand_bp` AXI4 profiles).
  - Standalone SystemVerilog BIST [`Testbenches/RISCV_Core_InOrder_tb.sv`](Testbenches/RISCV_Core_InOrder_tb.sv) exercising the `BootROM_AXI` suite.

### 4. ASIC & SRAM Flow (`LibreLane/`, `OpenRAM/`)

- **Sky130 OpenRAM Macros**: Compiled and integrated `sram_sp_32x128` (`L1I_Cache`), `sram_sp_64x128_wm` (`L1D_Cache_64` data), and `sram_sp_88x64_wm4` (`L1D_Cache_64` tags) via `OpenRAM/wrappers/sram_macros_sky130.sv` (`scripts/run_librelane.py --sky130-sram`).
- **Verified Sky130 Silicon Baseline (`100 MHz` Target @ `nom_tt_025C_1v80`)**:
  - `FPU`: Full GDSII (`+0.55 ns` / `105.8 MHz`, `582.8k µm²` stdcell).
  - `ALU`: Pre-PnR STA (`+1.33 ns` / `115.4 MHz`).
  - `RV32M`, `L1I_Cache`, `L1D_Cache_64`, and `RISCV_SoC_Top` (`1.118 mm²` stdcell, `0.997 mm²` / 7 SRAM macros, `4.20 mm²` die): Mid-PnR + CTS characterized.

---

## Architecture & Development Roadmap

The project follows a staged progression: solidify and physically characterize the **single-core `RV32IMFD` processor** first, scale its microarchitecture and privileged/system capabilities, and then expand into **dual-core / multithreading** and full **SoC integration**.

### Phase 0 (Step 1): Baseline Single-Core Stabilization, OpenRAM SRAMs & Silicon Characterization *(Complete)*

- [x] 5-stage in-order `RV32IMFD` core (`RISCV_Core` / `RISCV_SoC_Top`) with full integer/FP forwarding, load-use & multi-cycle hazard stalls, `L1I_Cache`, `L1D_Cache_64`, `AXI_Interconnect`, and `BootROM_AXI` BIST
- [x] Complete RTL documentation database (`27/27` modules) compiled to [`docs/RTL_Documentation.pdf`](docs/RTL_Documentation.pdf)
- [x] Reusable-block PPA optimizations (`RV32M` 2-cycle pipelined 33×33 multiplier, `L1I_Cache` lookahead SRAM, `L1D_Cache_64` `88x64` Tag-SRAM + decoupled 1-entry 128-bit writeback victim buffer)
- [x] Sky130 **OpenRAM SRAM macros** (`sram_sp_32x128`, `sram_sp_64x128_wm`, `sram_sp_88x64_wm4`) and `OpenRAM/wrappers/sram_macros_sky130.sv` integrated into LibreLane (`--sky130-sram`)
- [x] Obtain **LibreLane area & timing baseline** (`100 MHz @ nom_tt` target) for `FPU`, `ALU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, and `RISCV_SoC_Top`
- [x] Expand black-box Verilator C++ DV coverage (`7/27` units passing 10-seed regression)

### Phase 2 (Step 2): Privileged Architecture, Interrupts, Error Handling & System I/O *(Complete)*

- [x] Full **`CSR_File`** (`fcsr`/`frm`/`fflags`, `mcycle`/`minstret`, M/S trap CSRs, `satp`) and `SYSTEM` instructions (`CSRRW`/`CSRRS`/`CSRRC`, `ECALL`, `EBREAK`, `MRET`/`SRET`)
- [x] **Privilege modes** (`M-mode` → `S-mode` → `U-mode`)
- [x] **Single-commit-point precise exception & error handling** across the pipeline (illegal instruction, misaligned address, AXI bus access faults via `rresp`/`bresp`, `DECERR` unmapped responder)
- [x] **Interrupt controllers**: `CLINT_AXI` (`msip`, `mtime`, `mtimecmp`) and `PLIC_AXI` (priorities, enables, thresholds, claim/complete) wired into `RISCV_SoC_Top`
- [x] **Baseline MMIO peripherals** (`UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI`) & Phase 2 closeout (`docs/RTL_Documentation.pdf` rebuild)

### Phase 3 (Step 3): Single-Core Memory Hierarchy & Virtual Memory (`Sv32`) *(Planned)*

- [ ] **Step 3A — Unified PIPT `L2_Cache`**: write-back, PLRU, OpenRAM-backed, coherence-ready inclusive/NINE policy, optional hardware OBL tagged prefetcher
- [ ] **Step 3B — `Sv32` Virtual Memory**: split **I-TLB** and **D-TLB** (ASID-tagged, `R/W/X/U` permission checks, `SFENCE.VMA` invalidation) and hardware **Sv32** 2-level Page Table Walker (**PTW**) with precise page-fault reporting
- [ ] **VIPT L1 Integration**: integrate `Sv32` translation with `L1I_Cache` and `L1D_Cache_64` (both already satisfy zero-synonym VIPT geometry: way size ≤ 4 KB page size)

### Phase 4: Single-Core Out-of-Order Execution, Enhanced Branching & Superscalar Scaling

- [ ] **Enhanced Branch Prediction** *(deferred from earlier in-order stages)*: Branch Target Buffer (**BTB**), two-level adaptive direction predictor (**Gshare** / Tournament), Return Address Stack (**RAS**) with speculative TOS checkpoint/rollback, and indirect jump target prediction
- [ ] **Register Renaming**: Register Alias Table (**RAT**) with branch checkpointing, Physical Register File (**PRF**), and Free List
- [ ] **Reorder Buffer (ROB)** supporting out-of-order execution/completion with strictly in-order architectural commit and precise exception/misprediction rollback
- [ ] Distributed Reservation Stations / Issue Queues (`INT`, `FP`, `MEM`) with tag-broadcast wakeup and select arbitration
- [ ] Split **Load-Store Queue (LSQ)** with ROB-gated store commits, store-to-load forwarding, dynamic memory disambiguation, and **non-blocking cache MSHRs**
- [ ] **Superscalar pipeline** scaling (e.g., 2-wide fetch/decode/rename/issue/commit with multi-instruction aligned fetch buffer)

### Phase 5: Dual-Core, Multithreading & Full SoC Integration

- [ ] **Dual-Core CPU** connected to the shared L2 cache with hardware **cache coherency** (bus-snooping `MSI`/`MESI` + inclusive L2 back-invalidation)
- [ ] RISC-V `RV32A` atomic instructions (`LR`/`SC`, `AMO*`) and `FENCE` memory consistency support
- [ ] **Hardware multithreading** (Fine/Coarse-Grained MT or 2-way SMT with `ICOUNT` fetch policy and context-tagged TLB/RAT)
- [ ] Full SoC subsystem integration: **USB Controller** and **Small GPU** on the AXI4 fabric
- [ ] Full-SoC physical implementation in LibreLane (floorplan, SRAM macro placement, CTS, routing, DRC/LVS signoff)

---

## Tools Used

- **Verilator**: For linting, C++ cycle-accurate simulation, VCD waveform tracing, and black-box design verification of the RTL design.
- **SymbiYosys (`sby` + `z3`/`bitwuzla`)**: For formal verification (`bmc`, `prove`, `cover`) of arbiters, interrupt controllers, and control/protocol invariants (`verif/formal/`).
- **LibreLane (OpenLane 2 / Yosys / OpenROAD)**: For synthesis, floorplanning, placement, routing, DRC, and LVS targeting the Sky130 PDK.
- **OpenRAM**: For compiling custom SRAM macros to be integrated into the SoC caches and register files.
- **Google Gemini / Antigravity**: For assisting in RTL documentation, black-box C++ testbench generation, and toolchain automation via workspace skills.

### VS Code RTL & Debug Extensions (`.vscode/extensions.json`)

For Remote/WSL VS Code development, install these three extensions on the **Remote (WSL)** extension host:

- **`sv-pathfinder` (`heyfey.sv-pathfinder`)**: SystemVerilog design navigation, elaborated hierarchy and **Modules** view, driver/load RTL tracing, Yosys-backed interactive schematic viewer (`sv-pathfinder.schematicRuntimePath` pointed at Nix **Yosys** with `read_slang`), and inline waveform annotations.
- **`slang-server` (`Hudson-River-Trading.vscode-slang`)**: SystemVerilog Language Server Protocol (LSP) engine powered by `slang`. Provides live syntax/elaboration diagnostics, go-to-definition, and serves as `sv-pathfinder`'s default `.f` filelist backend via `.slang/server.json`.
- **`VaporView` (`lramseyer.vaporview`)**: Native VS Code VCD/FST waveform viewer. Connects with `sv-pathfinder` to show signal values at the active marker inline in source files and schematics, and lets you push signals or entire scopes directly into waveforms.

---

## Toolchain Setup (Linux / WSL2)

Run `./setup.sh` from the repository root on Debian/Ubuntu Linux or WSL2 to perform a clean install (or upgrade via `--skip-uninstall`) of the full open-source RTL, ASIC, and SRAM toolchain:

1. **Pre-flight & Disk Estimate**: Detects Linux/WSL2, sets a RAM-safe build job limit, reports an itemized calibrated disk-space estimate (~17.1 GiB persistent + ~2.0 GiB temporary `/tmp` scratch) alongside live `df` free space, and asks for confirmation before uninstalling any previous copies.
2. **Clean Uninstall & System Prerequisites**: Optionally removes prior Verilator, Nix/LibreLane, pip EDA/OpenRAM packages, `~/.openram`, `$PDK_ROOT`, and previous smoke-test outputs, then installs `apt` build dependencies.
3. **Verilator (Source Build)**: Clones upstream `verilator/verilator`, builds the latest release tag into `/usr/local`, and clears stale DV build caches.
4. **Nix, LibreLane & EDA Tools**: Bootstraps Nix, configures the FOSSi binary cache, and installs LibreLane plus standalone `yosys`, `magic`, and `netgen`.
5. **OpenRAM & Sky130 PDK**: Shallow-clones `VLSIDA/OpenRAM` into `~/.openram`, installs `pyyaml` for repo scripts (keeping PyPI `argparse` out of `~/.local`), and pulls Sky130 SRAM collateral into `$PDK_ROOT` (`~/pdk`).
6. **Environment & Smoke Tests**: Generates `env.sh` in the repo root and runs end-to-end checks for Python stdlib `argparse`, `RV32M` Verilator DV, `ALU` LibreLane RTL-to-GDSII (`LibreLane/test_run/smoke_alu`), and a 1KB Sky130 OpenRAM macro (`OpenRAM/test_run/smoke_sram_1kb`). Full output is saved to `setup.log` (git-ignored).

Common options:

```bash
./setup.sh                  # Full clean install + smoke tests (prompts before uninstalling)
./setup.sh --skip-uninstall # Upgrade/repair without wiping existing installations
./setup.sh --keep-nix       # Refresh EDA tools without removing Nix
./setup.sh -h               # Show all flags (--yes, --skip-verilator, --skip-smoke, --jobs, etc.)
source ./env.sh             # Load PATH, PDK_ROOT, OPENRAM_HOME, and PYTHONPATH in a new shell
```

---

## Unified Automation CLI (`flow.py`)

[`flow.py`](flow.py) is the top-level CLI dispatcher for the repository's EDA and IDE tooling. On every invocation, it automatically calls `setup_environment()` ([`scripts/flow_utils.py`](scripts/flow_utils.py)) to source `env.sh` and enforce `PATH`, `PDK_ROOT`, `OPENRAM_HOME`, `OPENRAM_TECH`, and `PYTHONPATH` before routing to the target backend:

| Subcommand | Backend Script | What It Automates |
| --- | --- | --- |
| `librelane <files...>` *(or `./flow.py <file.sv>` shorthand)* | `scripts/run_librelane.py` | Generates `config.yaml` and run directories (`LibreLane/<module>/test_run/` for `--test` or `LibreLane/<module>/run/` for `--prod`), configures clocks (`--clock`, `--no-clock`, `--clock-period`) and floorplan density/utilization (`--core-util`, `--density`), supports multi-file tops (`-m`) and `--dry-run`, and runs Yosys synthesis (`--synth`) or full RTL-to-GDSII (`--full`). |
| `pathfinder` *(alias: `ide`)* | `scripts/setup_sv_pathfinder.py` | Scans `rtl/**/*.sv`, topologically sorts dependencies, writes `.vscode/rtl.f` (leaving `--top` unset so every independent RTL root elaborates together), configures `.slang/server.json`, `.vscode/extensions.json`, and `.vscode/settings.json`, and auto-detects `Yosys` (`read_slang`) for `sv-pathfinder.schematicRuntimePath` (with optional `--install-oss-cad`, `--include-tb`, `--top`, and `--compiler`). |
| `verilator` | `scripts/run_verilator.py` | Runs documented C++ DV testbenches (via `dv_manager.py`), standalone `.sv` testbenches (`verilator --binary --trace`), or RTL lint (`lint`) with **VCD waveform generation enabled by default** (`verif/<Stage>/<Module>/build/<Module>_waveform.vcd` or `obj_dir/<tb>/<name>.vcd`; disable with `--no-vcd` or copy via `--vcd-out`). |
| `sys-sim` | `scripts/run_sys_sim.py` | Runs scalable C++ system simulation (`RISCV_SoC_sim`) on `tests/isa/*.S` (`.hex`/`.bin`) across `fast`, `slow_wr`, and `rand_bp` AXI4 profiles (`--all-modes`). |
| `sby` *(alias: `formal`)* | `scripts/run_sby.py` | Runs SymbiYosys (`sby` + `z3`) formal verification suites (`verif/formal/<Module>/`) with compact live progress & mid-run failure alerts. |
| `openram` | `scripts/run_openram.py` | Compiles Sky130 SRAM macros via OpenRAM. |

```bash
# LibreLane: interactive prompt, synthesis-only test run, or full production RTL-to-GDSII
./flow.py rtl/Execute/ALU.sv
./flow.py rtl/Execute/ALU.sv --test --synth --no-clock
./flow.py rtl/Execute/RV32M.sv rtl/Execute/SRT_Radix4_Divider.sv -m RV32M --prod --full --clock clk

# Verilator: run simulation with VCD waveform generation (for VaporView) or lint
./flow.py verilator RV32M --seed 0xCAFE1234
./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv
./flow.py verilator lint

# VS Code / sv-pathfinder: regenerate .vscode/rtl.f, .slang/server.json, and settings after RTL changes
./flow.py pathfinder
./flow.py pathfinder --include-tb        # Also include Testbenches/*.sv
./flow.py pathfinder --install-oss-cad   # Optional: download OSS CAD Suite into ~/oss-cad-suite
```

---

## Repository Directory Structure

```text
RISCV_SoC_Project/
├── .slang/                     # slang-server configuration (server.json pointing to .vscode/rtl.f)
├── .vscode/                    # Auto-generated IDE config (rtl.f, settings.json, extensions.json)
├── rtl/                        # SystemVerilog (.sv) RTL source modules grouped by pipeline stage
│   ├── Top_Level/              # RISCV_SoC_Top, RISCV_Core, CSR_File, AXI_Interconnect, CLINT_AXI, PLIC_AXI, UART_AXI, GPIO_AXI, Timer_AXI, SPI_AXI, HazardUnit, BootROM_AXI, axi4_if
│   ├── Fetch/                  # L1I_Cache (2-way set-associative instruction cache)
│   ├── Decode/                 # ControlUnit, ALUControl, RegFile, FP_RegFile, SignExtend
│   ├── Execute/                # ALU, RV32M, SRT_Radix4_Divider, FPU, ACU_Core, LZC_64, FPU_Rounding_Unit
│   ├── Memory/                 # L1D_Cache_64 (4-way 64-bit write-back data cache)
│   └── Other/                  # Dummy_AXI_RAM behavioral AXI4 slave memory model
├── verif/                      # Hybrid Stage -> Module Black-Box Verilator C++ Verification & Formal Suite
│   ├── common/                 # Shared C++ DV utility headers
│   ├── formal/                 # SymbiYosys (sby + z3) formal verification suites (AXI_Interconnect, PLIC_AXI, GPIO_AXI)
│   ├── System/                 # Scalable C++ SoC system simulator (RISCV_SoC_sim.cpp)
│   └── <Stage>/                # Fetch | Decode | Execute | Memory | Top_Level | Other
│       └── <ModuleName>/       # Per-module isolated verification environment
│           ├── <ModuleName>_tb.cpp         # [Tracked] Layered C++ Verilator testbench
│           ├── <ModuleName>.trace          # [Tracked] Cycle-by-cycle I/O & Sequence ID trace log
│           ├── <ModuleName>_dv_report.md   # [Tracked] Black-box DV test plan & coverage report
│           └── build/                      # [Git-Ignored] Compiled Verilator binary, sim.log, .vcd
├── tests/                      # Modular RV32IMFD assembly system tests (tests/isa/*.S, tests/asm_rv32.py)
├── docs/                       # Project specifications, reference manuals, and generated RTL docs
│   ├── RTL_Documentation.pdf   # Unified, bookmarked hardware documentation PDF (auto-generated)
│   └── rtl_docs_db/            # Per-module structured JSON documentation database (<Stage>/<Module>.json)
├── .agents/skills/             # Custom Antigravity workspace skills for documentation & DV
│   ├── sv-doc-gen/             # Incremental SystemVerilog-to-JSON/PDF documentation skill
│   └── verilator-dv/           # Strict black-box Verilator C++ Design Verification skill
├── LibreLane/                  # Per-module ASIC implementation runs (config.yaml, synthesis, PnR)
├── OpenRAM/                    # OpenRAM macro configurations and generated SRAM outputs
├── scripts/                    # Python automation backends (run_librelane.py, setup_sv_pathfinder.py, flow_utils.py)
├── Testbenches/                # Legacy standalone SystemVerilog testbenches (.sv)
├── TestCode/                   # RISC-V assembly and machine-code test programs
├── flow.py                     # Unified top-level CLI dispatcher for LibreLane, sv-pathfinder, Verilator, & OpenRAM
├── sram_config.py              # Central SRAM macro configuration registry
├── setup.sh                    # Clean WSL2/Linux toolchain installer & smoke-test runner (logs to setup.log)
└── env.sh                      # Shell environment setup for Sky130 PDK, Yosys, LibreLane, & OpenRAM
```

---

## Agent Skills (`.agents/skills/`)

This repository defines two specialized Antigravity skills that separate **RTL Documentation** from **Independent Black-Box Design Verification**:

### 1. SystemVerilog Documentation Generator (`sv-doc-gen`)

- **Location**: `.agents/skills/sv-doc-gen/`
- **Helper CLI**: `.agents/skills/sv-doc-gen/scripts/sv_doc_manager.py`
- **Purpose**: Tracks SHA-256 hashes of every `.sv` file and module block in `rtl/`. Extracts structural metadata (ports, parameters, `localparam`s, `typedef struct`/`enum` definitions, FSM state skeletons, and parent/submodule hierarchy) into `docs/rtl_docs_db/<Stage>/<ModuleName>.json`, and compiles all documented modules into a single bookmarked PDF at `docs/RTL_Documentation.pdf`.
- **Key Commands**:

  ```bash
  python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py status
  python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --all
  python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render
  ```

### 2. Black-Box Verilator Design Verification Engineer (`verilator-dv`)

- **Location**: `.agents/skills/verilator-dv/`
- **Helper CLI**: `.agents/skills/verilator-dv/scripts/dv_manager.py`
- **Hard Guardrail (Strict Black-Box Isolation)**:
  - When operating under `verilator-dv`, the agent is **strictly forbidden** from reading, grepping, or inspecting any `.sv` or `.v` RTL source file in `rtl/` or Verilator's internal translated C++ logic files (`V*___024root*.cpp`).
  - All testbenches and golden reference models must be derived **exclusively** from the hardware documentation (`docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `docs/RTL_Documentation.pdf`).
  - `dv_manager.py` resolves RTL source dependencies from the documentation database, automatically wraps modules that use SystemVerilog `axi4_if` interfaces, compiles and runs the Verilator binary, and redacts any raw `.sv` source snippets from compiler diagnostics.
- **Key Commands**:

  ```bash
  # List all documented modules and their C++ testbench status:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py list

  # Inspect the black-box specification and Verilator C++ port map for a module:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py spec <ModuleName>

  # Scaffold a new layered C++ testbench in verif/<Stage>/<ModuleName>/:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py scaffold <ModuleName>

  # Compile & run with an auto-generated or explicit reproducible seed:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --trace
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --seed 0xCAFE1234 --trace
  ```

---

## Design Verification (DV) Methodology & Layered Testbench Architecture

To prevent implementation bias (writing tests that merely mirror bugs in the RTL), unit verification in `verif/<Stage>/<ModuleName>/` follows a **Black-Box Transaction-Based Layered C++ Testbench Architecture**:

```mermaid
flowchart LR
    Gen["1. Generator<br/>(Directed + Seeded Random)"] -->|"Stimulus Queue"| Drv["2. Driver<br/>(Drives Input Pins)"]
    Drv --> InPins(("DUT Input<br/>Pins"))
    InPins --> DUT["Verilator DUT<br/>(V&lt;Module&gt;_dv)"]
    InPins -->|"Observes Driven Inputs<br/>Cycle-by-Cycle"| InMon["3a. Input Monitor<br/>(Passive Pin Observer)"]
    DUT --> OutPins(("DUT Output<br/>Pins"))
    OutPins -->|"Observes DUT Outputs<br/>Cycle-by-Cycle"| OutMon["3b. Output Monitor<br/>(Passive Pin Observer)"]
    InMon -->|"Cycle Input Log"| Trace["&lt;ModuleName&gt;.trace<br/>(Aligned Cycle-by-Cycle Trace)"]
    OutMon -->|"Cycle Output Log"| Trace
    InMon -->|"write_input(InTx)"| Chk["4. Checker / Scoreboard<br/>(Golden Reference Model)"]
    OutMon -->|"write_output(OutTx)"| Chk
```

### Layered Testbench Components

1. **Generator (`<Module>_Generator`)**:
   - Produces a queue of stimulus transactions combining directed functional tests (every documented opcode/control encoding), boundary/corner cases (`0`, `-1`, `INT32_MIN`, divide-by-zero, overflow, NaN-boxing, cache conflict evictions), and constrained-random vectors.
   - **Deterministic Seed Reproducibility**: Every test run uses a 32-bit seed (`--seed 0xXXXXXXXX`). If no seed is supplied, a random seed is generated and recorded in both the console output and `<ModuleName>.trace`; passing that `--seed` reproduces the exact same instruction sequence cycle-for-cycle.
2. **Driver (`<Module>_Driver`)**:
   - Pulls transactions from the Generator and drives the physical DUT input pins (`dut-><port>`) in accordance with the documented handshake protocol (e.g., holding inputs stable while `busy` or `stall` is asserted).
3. **Passive Input Monitor (`<Module>_InMonitor`)**:
   - Attaches **only to the DUT pin interface (`const V<Module>_dv* dut`)** with zero direct reference to the Driver or Generator.
   - Observes the DUT's input and handshake pins on every cycle, detects when a new instruction is accepted at the DUT boundary, assigns a monotonically increasing **Sequence ID (`SEQ#0001`, `SEQ#0002`, ...)**, verifies input pin stability across multi-cycle stalls, and forwards the reconstructed input transaction (`write_input(InTx)`) to the Checker/Scoreboard.
4. **Passive Output Monitor (`<Module>_OutMonitor`)**:
   - Attaches **only to the DUT pin interface (`const V<Module>_dv* dut`)**, sampling output signals and bus handshakes on every cycle and forwarding completed output transactions (`write_output(OutTx)`) to the Checker/Scoreboard.
5. **Checker / Scoreboard (`<Module>_Checker`) & `.trace` Logger**:
   - Evaluates an independent C++ golden reference model (built solely from the documentation) against the monitored input/output transactions for each `seq_id`.
   - Generates a column-aligned, cycle-by-cycle trace table (`verif/<Stage>/<ModuleName>/<ModuleName>.trace`) and a summary report (`verif/<Stage>/<ModuleName>/<ModuleName>_dv_report.md`) using repository-relative paths.
