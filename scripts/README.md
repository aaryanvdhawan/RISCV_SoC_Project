# Automation Scripts, Toolchain & CLI (`scripts/`)

Python backends behind the top-level [`flow.py`](../flow.py) dispatcher, plus toolchain installation notes (`setup.sh` / `env.sh` live in the repo root). Return to the [main README](../readme.md).

## Contents

| File | Purpose |
| --- | --- |
| [`flow_utils.py`](flow_utils.py) | Shared helpers; `setup_environment()` sources `env.sh` |
| [`run_librelane.py`](run_librelane.py) | LibreLane Tier 1 / Tier 2 RTL-to-GDSII / synthesis runs |
| [`run_librelane_batch.py`](run_librelane_batch.py) | Parallel LibreLane batch dispatcher with live RAM/step dashboard & Markdown PPA summary (`./flow.py batch`) |
| [`run_openram.py`](run_openram.py) | OpenRAM SRAM macro compilation |
| [`run_verilator.py`](run_verilator.py) | Verilator DV, standalone testbenches, lint |
| [`run_sys_sim.py`](run_sys_sim.py) | C++ system simulation & lockstep RVFI ↔ ISS co-simulation on `tests/isa` + random programs |
| [`run_sby.py`](run_sby.py) | SymbiYosys formal runs (`z3` / `bitwuzla`) |
| [`run_cocotb.py`](run_cocotb.py) | Python `cocotb` + Verilator peripheral suites (`UART_AXI`, `SPI_AXI`) |
| [`setup_sv_pathfinder.py`](setup_sv_pathfinder.py) | VS Code / slang / sv-pathfinder configuration |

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

---

## Unified Automation CLI (`flow.py`)

[`flow.py`](../flow.py) is the top-level CLI dispatcher for the repository's EDA and IDE tooling. On every invocation, it automatically calls `setup_environment()` ([`scripts/flow_utils.py`](flow_utils.py)) to source `env.sh` and enforce `PATH`, `PDK_ROOT`, `OPENRAM_HOME`, `OPENRAM_TECH`, and `PYTHONPATH` before routing to the target backend:

| Subcommand | Backend Script | What It Automates |
| --- | --- | --- |
| `librelane <files...>` *(or `./flow.py <file.sv>` shorthand)* | `scripts/run_librelane.py` | Generates `config.yaml` and run directories (`LibreLane/<module>/test_run/` for `--test` or `LibreLane/<module>/run/` for `--prod`), supports `--tier1` (fast Mid-PnR + CTS) and `--tier2` (9-corner full RTL-to-GDSII), `--sky130-sram`, `--dry-run`, and custom SDC/pin-order files. |
| `batch [modules...]` | `scripts/run_librelane_batch.py` | Runs parallel LibreLane jobs (`-j N`, `--preset phase4|phase4-stdcell|phase4-leaf`) with live per-job step/RAM monitoring and writes a Markdown PPA summary table. |
| `pathfinder` *(alias: `ide`)* | `scripts/setup_sv_pathfinder.py` | Scans `rtl/**/*.sv`, topologically sorts dependencies, writes `.vscode/rtl.f` (leaving `--top` unset so every independent RTL root elaborates together), configures `.slang/server.json`, `.vscode/extensions.json`, and `.vscode/settings.json`, and auto-detects `Yosys` (`read_slang`) for `sv-pathfinder.schematicRuntimePath` (with optional `--install-oss-cad`, `--include-tb`, `--top`, and `--compiler`). |
| `verilator` | `scripts/run_verilator.py` | Runs documented C++ DV testbenches (via `dv_manager.py`), standalone `.sv` testbenches (`verilator --binary --trace`), or RTL lint (`lint`) with **VCD waveform generation enabled by default** (`verif/<Stage>/<Module>/build/<Module>_waveform.vcd` or `obj_dir/<tb>/<name>.vcd`; disable with `--no-vcd` or copy via `--vcd-out`). |
| `sys-sim` | `scripts/run_sys_sim.py` | Runs scalable C++ system simulation & lockstep RVFI ↔ `RV32IMFD`+`Sv32` ISS co-simulation (`--cosim`) on `tests/isa/*.S` (`--all-modes`) and seeded random programs (`--random N`). |
| `sby` *(alias: `formal`)* | `scripts/run_sby.py` | Runs all 13 SymbiYosys (`sby` + `z3`/`bitwuzla`) formal verification suites (`verif/formal/<Module>/`) with compact live progress & mid-run failure alerts. |
| `cocotb` | `scripts/run_cocotb.py` | Runs Python `cocotb` + Verilator peripheral suites (`verif/cocotb/`) with continuous AXI4 protocol monitoring using `.venv-cocotb/`. |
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

---

## Tools Used

- **Verilator**: For linting, C++ cycle-accurate simulation, VCD waveform tracing, and black-box design verification of the RTL design.
- **SymbiYosys (`sby` + `z3`/`bitwuzla`)**: For formal verification (`bmc`, `prove`, `cover`) of arbiters, interrupt controllers, and control/protocol invariants (`verif/formal/`).
- **LibreLane (OpenLane 2 / Yosys / OpenROAD)**: For synthesis, floorplanning, placement, routing, DRC, and LVS targeting the Sky130 PDK.
- **OpenRAM**: For compiling custom SRAM macros to be integrated into the SoC caches and register files.
- **Google Gemini / Antigravity**: Developing RTL from architecture plans, using skills to generate documentation, black-box design verification suites, and automation scripts.

### VS Code RTL & Debug Extensions (`.vscode/extensions.json`)

For Remote/WSL VS Code development, install these three extensions on the **Remote (WSL)** extension host:

- **`sv-pathfinder` (`heyfey.sv-pathfinder`)**: SystemVerilog design navigation, elaborated hierarchy and **Modules** view, driver/load RTL tracing, Yosys-backed interactive schematic viewer (`sv-pathfinder.schematicRuntimePath` pointed at Nix **Yosys** with `read_slang`), and inline waveform annotations.
- **`slang-server` (`Hudson-River-Trading.vscode-slang`)**: SystemVerilog Language Server Protocol (LSP) engine powered by `slang`. Provides live syntax/elaboration diagnostics, go-to-definition, and serves as `sv-pathfinder`'s default `.f` filelist backend via `.slang/server.json`.
- **`VaporView` (`lramseyer.vaporview`)**: Native VS Code VCD/FST waveform viewer. Connects with `sv-pathfinder` to show signal values at the active marker inline in source files and schematics, and lets you push signals or entire scopes directly into waveforms.

---
