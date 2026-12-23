# Automation Scripts, Toolchain & CLI (`scripts/`)

Python backends behind the top-level [`flow.py`](../flow.py) dispatcher, plus toolchain installation notes (`setup.sh` / `env.sh` live in the repo root). Return to the [main README](../readme.md).

## Contents

| File | Purpose |
| --- | --- |
| [`batch_ui.py`](batch_ui.py) | Shared parallel batch execution engine, `/proc` PGID RAM sampler, fail-fast lifecycle manager, and live ANSI terminal dashboard (`-j 2` default) |
| [`flow_utils.py`](flow_utils.py) | Shared helpers; `setup_environment()` sources `env.sh` |
| [`run_librelane.py`](run_librelane.py) | LibreLane Tier 1 / Tier 2 RTL-to-GDSII / synthesis runs (1-row live dashboard with detail strip, or `-v` raw stream) |
| [`run_librelane_batch.py`](run_librelane_batch.py) | Parallel LibreLane batch dispatcher on `batch_ui.py` with live RAM/step dashboard & Markdown PPA summary (`./flow.py batch`) |
| [`run_openram.py`](run_openram.py) | Single or parallel multi-config (`--all`) OpenRAM Sky130 SRAM macro compilation with view & LEF area table |
| [`run_verilator.py`](run_verilator.py) | Verilator C++ DV (`run`, `regress`, multi-target, `coverage`), standalone SV testbenches, and RTL lint |
| [`run_sys_sim.py`](run_sys_sim.py) | Parallel C++ system simulation & lockstep RVFI ↔ ISS co-simulation on `tests/isa` + random programs |
| [`run_sby.py`](run_sby.py) | Parallel SymbiYosys formal verification (`z3` / `bitwuzla`) with live per-task progress, solver RAM, and mid-run failure alerts |
| [`run_cocotb.py`](run_cocotb.py) | Parallel Python `cocotb` + Verilator peripheral suites (`UART_AXI`, `SPI_AXI`) with isolated workers & `results.xml` summary |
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
| `librelane <files...>` *(or `./flow.py <file.sv>` shorthand)* | `scripts/run_librelane.py` | Generates `config.yaml` and run directories (`LibreLane/<module>/test_run/` for `--test` or `LibreLane/<module>/run/` for `--prod`), supports `--tier1` (fast Mid-PnR + CTS) and `--tier2` (9-corner full RTL-to-GDSII), `--sky130-sram`, `--dry-run`, custom SDC/pin-order files, and the 1-row live dashboard with detail strip (`-v` for raw stream). |
| `batch [modules...]` | `scripts/run_librelane_batch.py` | Runs parallel LibreLane jobs (`-j 2` default, `--preset phase4|phase4-stdcell|phase4-leaf`, `--fail-on-timing`) with live per-job step/RAM monitoring and writes a Markdown PPA summary table. |
| `pathfinder` *(alias: `ide`)* | `scripts/setup_sv_pathfinder.py` | Scans `rtl/**/*.sv`, topologically sorts dependencies, writes `.vscode/rtl.f` (leaving `--top` unset so every independent RTL root elaborates together), configures `.slang/server.json`, `.vscode/extensions.json`, and `.vscode/settings.json`, and auto-detects `Yosys` (`read_slang`) for `sv-pathfinder.schematicRuntimePath` (with optional `--install-oss-cad`, `--include-tb`, `--top`, and `--compiler`). |
| `verilator` | `scripts/run_verilator.py` | Runs documented C++ DV testbenches (`dv_manager.py run` / `regress` / multi-target), standalone `.sv` testbenches (`verilator --binary --trace`), or RTL lint (`lint`) via the unified `batch_ui.py` dashboard (`-j 2`, fail-fast default) with **VCD waveform generation enabled by default** for single runs (disable with `--no-vcd` or copy via `--vcd-out`). |
| `sys-sim` | `scripts/run_sys_sim.py` | Compiles `VRISCV_SoC_Top` once, assembles `.S` tests, and runs scalable parallel C++ system simulation & lockstep RVFI ↔ `RV32IMFD`+`Sv32` ISS co-simulation (`--cosim`) across `tests/isa/*.S` (`--all-modes`) and seeded random programs (`--random N`) via `batch_ui.py`. |
| `sby` *(alias: `formal`)* | `scripts/run_sby.py` | Runs SymbiYosys (`sby` + `z3`/`bitwuzla`) formal verification suites (`verif/formal/<Module>/`) in parallel (`-j 2` default) with suite-level live per-task progress (`bmc:✓ prove:step 12`), live/peak solver RAM, and immediate mid-run failure alerts + fail-fast teardown. |
| `cocotb` | `scripts/run_cocotb.py` | Runs Python `cocotb` + Verilator peripheral suites (`verif/cocotb/`) as isolated parallel workers under `batch_ui.py` (`-j 2` default) with live build/test polling and `results.xml` aggregation using `.venv-cocotb/`. |
| `openram` | `scripts/run_openram.py` | Compiles single or multiple (`--all`) Sky130 SRAM macros in parallel via OpenRAM (`-j 2` default) with live phase/RAM polling and a consolidated table of generated views (`.v`/`.lef`/`.gds`/`.lib`) and LEF area (`µm²`/`mm²`). |

### Unified Live Dashboard & Concurrency Defaults (`scripts/batch_ui.py`)

All EDA and verification runners (`batch`, `librelane`, `openram`, `sby`, `sys-sim`, `cocotb`, `verilator`, and `dv_manager.py`) share [`scripts/batch_ui.py`](batch_ui.py):

- **Safe Concurrency Default (`-j 2`)**: Every parallel runner defaults to `-j 2` to stay safe against WSL OOMs; override with `-j N` / `--jobs N`.
- **Fail-Fast Default**: On the first `FAIL` (non-zero exit / assertion failure / test failure), queued jobs are marked `SKIPPED`, active worker process groups are cleanly terminated (`os.killpg(..., SIGTERM)` → `SIGKILL`), and the failing job's error excerpt, log path, and trace/waveform path are printed. Pass `--no-fail-fast` / `--keep-going` to run the full batch regardless of failures. *(LibreLane `TIMING` warnings with `rc == 0` do not abort the batch unless `--fail-on-timing` is passed.)*
- **Single-Job 1-Row UI + Detail Strip**: Single-target runs use the exact same live 1-row table (elapsed time, live/peak PGID RAM, current step) with a compact 1–2 line live log tail strip underneath. Pass `-v` / `--verbose` on any runner to stream raw tool output directly.
- **Non-TTY Fallback**: When stdout is redirected or run in CI, ANSI cursor rewrites are automatically disabled in favor of clean `[START]` / `[PASS]` / `[FAIL]` status lines.

```bash
# LibreLane: single module (1-row live dashboard), batch preset, or raw verbose stream
./flow.py rtl/Execute/ALU.sv --test --synth --no-clock
./flow.py batch --preset phase4-leaf --test --tier1 --clock clk --tag leaf_t1 -j 2
./flow.py rtl/Execute/RV32M.sv --test --synth --clock clk -v

# Parallel Verification (default -j 2, fail-fast on; pass --no-fail-fast to keep going)
./flow.py sby ROB LSQ AXI_Interconnect -j 2
./flow.py sys-sim tests/isa/01_alu_forwarding.S tests/isa/03_rv32m.S --cosim -j 2
./flow.py cocotb -j 2
./flow.py verilator regress RV32M PRF_INT --num-seeds 5 -j 2
./flow.py verilator RV32M --seed 0xCAFE1234
./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv
./flow.py verilator lint

# OpenRAM: list, dry-run all, or compile multiple macros in parallel
./flow.py openram --list
./flow.py openram --all --test --dry-run
./flow.py openram l1i l1d --test -j 2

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
