# RISC-V SoC Project

This repository contains the design and implementation of a RISC-V System on Chip (SoC) with the following specifications:

- **Dual Core CPU** with a shared L2 Cache (`RV32IMFD` 5-stage pipelined architecture)
- **USB Controller** for USB interface
- **System Memory** for storage and data transfer (L1I Cache, 64-bit Write-Back L1D Cache, AXI4 Interconnect, BootROM)
- **Small GPU** for graphical operations (details to be specified)

## DISCLAIMER

This project is/was being developed using Google Gemini IE Generative AI. I am using/used this because I felt that the plans for the project were extremely ambitious (For a single person) and I wanted to test how much AI can actually assist in Hardware Design. For reference, I have accredited degrees in computer architecture and VLSI circuit design, as such I can understand the output and discern right from wrong in this context. ***IT IS EXTREMELY IMPORTANT*** that anyone who uses generative AI for anything understands that AI is not a replacement, but a tool.

***I DO NOT CONDONE THE USE OF AI*** for things like creative work (art, graphics, music, video) and the expansive, infititely scaling nature of the AI industry and the expansion of data centers as they have legitmate impacts on the environment and society. While I'd very much prefer to use a local LLM for this project, my testing with my current configuration has not yielded good results. When I have the resources to do so, I will look to switch to a local LLM for this project.

---

## Tools Used

- **Verilator**: For linting, C++ cycle-accurate simulation, VCD waveform tracing, and black-box design verification of the RTL design.
- **LibreLane (OpenLane 2 / Yosys / OpenROAD)**: For synthesis, floorplanning, placement, routing, DRC, and LVS targeting the Sky130 PDK.
- **OpenRAM**: For compiling custom SRAM macros to be integrated into the SoC caches and register files.
- **Google Gemini / Antigravity**: For assisting in RTL documentation, black-box C++ testbench generation, and toolchain automation via workspace skills.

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

## Repository Directory Structure

```text
RISCV_SoC_Project/
├── rtl/                        # SystemVerilog (.sv) RTL source modules grouped by pipeline stage
│   ├── Top_Level/              # RISCV_Core, AXI_Interconnect, HazardUnit, BootROM_AXI, axi4_if
│   ├── Fetch/                  # L1I_Cache (2-way set-associative instruction cache)
│   ├── Decode/                 # ControlUnit, ALUControl, RegFile, FP_RegFile, SignExtend
│   ├── Execute/                # ALU, RV32M, SRT_Radix4_Divider, FPU, ACU_Core, LZC_64, FPU_Rounding_Unit
│   ├── Memory/                 # L1D_Cache_64 (4-way 64-bit write-back data cache)
│   └── Other/                  # Dummy_AXI_RAM behavioral AXI4 slave memory model
├── verif/                      # Hybrid Stage -> Module Black-Box Verilator C++ Verification Suite
│   ├── common/                 # Shared C++ DV utility headers
│   └── <Stage>/                # Fetch | Decode | Execute | Memory | Top_Level | Other
│       └── <ModuleName>/       # Per-module isolated verification environment
│           ├── <ModuleName>_tb.cpp         # [Tracked] Layered C++ Verilator testbench
│           ├── <ModuleName>.trace          # [Tracked] Cycle-by-cycle I/O & Sequence ID trace log
│           ├── <ModuleName>_dv_report.md   # [Tracked] Black-box DV test plan & coverage report
│           └── build/                      # [Git-Ignored] Compiled Verilator binary, sim.log, .vcd
├── docs/                       # Project specifications, reference manuals, and generated RTL docs
│   ├── RTL_Documentation.pdf   # Unified, bookmarked hardware documentation PDF (auto-generated)
│   └── rtl_docs_db/            # Per-module structured JSON documentation database (<Stage>/<Module>.json)
├── .agents/skills/             # Custom Antigravity workspace skills for documentation & DV
│   ├── sv-doc-gen/             # Incremental SystemVerilog-to-JSON/PDF documentation skill
│   └── verilator-dv/           # Strict black-box Verilator C++ Design Verification skill
├── LibreLane/                  # Per-module ASIC implementation runs (config.yaml, synthesis, PnR)
├── OpenRAM/                    # OpenRAM macro configurations and generated SRAM outputs
├── scripts/                    # Python automation backends (run_librelane.py, flow_utils.py)
├── Testbenches/                # Legacy standalone SystemVerilog testbenches (.sv)
├── TestCode/                   # RISC-V assembly and machine-code test programs
├── flow.py                     # Unified top-level CLI dispatcher for LibreLane, Verilator, & OpenRAM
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
