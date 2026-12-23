#!/usr/bin/env python3
"""
flow.py - Unified RISC-V SoC Toolchain Automation CLI
Top-level dispatcher that routes commands to LibreLane, Verilator, and OpenRAM scripts.

================================================================================
SUBCOMMANDS & ARGUMENTS
================================================================================
Subcommands:
  librelane <files...> [opts]  Invoke the LibreLane ASIC implementation flow
                               (forwards all arguments to scripts/run_librelane.py).
  batch [mods...] [opts]       Run multiple LibreLane module flows in parallel with the
                               unified live dashboard & PPA table (scripts/run_librelane_batch.py).
  <verilog_file> [opts]        Shorthand: passing a .sv/.v file directly routes
                               to the 'librelane' subcommand automatically.
  verilator [opts]             Run Verilator simulation (VCD enabled by default),
                               parallel DV regressions (`regress`), or RTL lint (scripts/run_verilator.py).
  sys-sim [opts]               Run parallel C++ system simulation suite on RISCV_SoC_Top
                               (scripts/run_sys_sim.py).
  sby | formal [suites...]     Run SymbiYosys (sby) formal verification suites in parallel with
                               live per-task progress & mid-run failure alerts (scripts/run_sby.py).
  cocotb [modules...] [opts]   Run Python cocotb + Verilator peripheral verification suites
                               in parallel (scripts/run_cocotb.py).
  openram [configs...|--all]   Compile one or more Sky130 SRAM macros via OpenRAM
                               in parallel (scripts/run_openram.py).
  pathfinder [opts]            Generate .vscode/rtl.f, .slang/server.json, and
                               sv-pathfinder VS Code settings (alias: ide).
  -h, --help                   Display help message and usage examples.

Common LibreLane Options (forwarded to scripts/run_librelane.py):
  -f, --file <PATH>            Primary Verilog/SystemVerilog file path.
  -m, --module, --top <NAME>   Explicit top-level module name (defaults to file stem).
  --test, --test-run           Mark as test run -> LibreLane/<module>/test_run/ (git-ignored).
  --no-test, --prod            Mark as production run -> LibreLane/<module>/run/ (git-tracked).
  --synth, --synthesis         Run synthesis only (stops after Yosys.Synthesis).
  --full, --entire             Run full RTL-to-GDSII flow (Synthesis, PnR, DRC, LVS).
  --clock, --clock-port <PORT> Specify clock port name (e.g., --clock clk).
  --no-clock                   Specify purely combinational module (CLOCK_PORT: null).
  --clock-period <FLOAT>       Clock period in nanoseconds (default: 10.0).
  --core-util <INT>            Core utilization percentage, FP_CORE_UTIL (default: 40).
  --density <FLOAT>            Target placement density, PL_TARGET_DENSITY (default: 0.50).
  --run-dir <PATH>             Override output run directory path.
  --tag <TAG_NAME>             Custom LibreLane run tag (--run-tag).
  --dry-run                    Generate config.yaml and run folder without executing LibreLane.

================================================================================
EXAMPLE CLI USAGE
================================================================================
1. Interactive Run (shorthand syntax, prompts for Test/Prod, Clock, and Flow Mode):
   ./flow.py rtl/Execute/ALU.sv

2. Explicit Subcommand Syntax:
   ./flow.py librelane rtl/Execute/ALU.sv --test --synth --no-clock

3. Combinational Module - Test Run & Synthesis Only (git-ignored):
   ./flow.py rtl/Decode/ControlUnit.sv --test --synth --no-clock

4. Sequential Module - Production Run & Full RTL-to-GDSII Flow (git-tracked):
   ./flow.py rtl/Decode/RegFile.sv --prod --full --clock clk --clock-period 10.0

5. Multi-File Module with Explicit Top Module Name:
   ./flow.py rtl/Execute/RV32M.sv rtl/Execute/SRT_Radix4_Divider.sv \
       -m RV32M --test --synth --clock clk

6. Dry Run to Verify Generated LibreLane Configuration:
   ./flow.py rtl/Execute/ALU.sv --test --synth --no-clock --dry-run
================================================================================
"""

import shutil
import sys
import subprocess
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent
SCRIPTS_DIR = PROJECT_ROOT / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from flow_utils import setup_environment  # noqa: E402


def print_help():
    print(
        """
RISC-V SoC ASIC Flow Manager
============================
Usage:
  ./flow.py librelane <verilog_file(s)> [options]
  ./flow.py batch [modules...] [--preset phase4] [-j 2] [options]  (parallel LibreLane dispatcher)
  ./flow.py <verilog_file> [options]                               (shorthand for librelane)
  ./flow.py verilator <module|regress|lint|tb.sv> [options]        (DV run/regress, SV tb, or lint)
  ./flow.py sys-sim [tests...] [--cosim] [-j 2] [options]          (parallel .S/.hex system simulation)
  ./flow.py sby [suites...] [-t task] [-j 2] [options]             (parallel SymbiYosys formal; alias: formal)
  ./flow.py cocotb [modules...] [-j 2] [options]                   (parallel cocotb + Verilator suites)
  ./flow.py openram [configs...|--all] [-j 2] [options]            (parallel OpenRAM Sky130 SRAM builds)
  ./flow.py pathfinder [options]                                   (generate .vscode/rtl.f & sv-pathfinder)

Unified Batch & Dashboard Options (shared across all runners via scripts/batch_ui.py):
  -j, --jobs <N>       Max concurrent worker process groups (default: 2; safe against WSL OOMs)
  --fail-fast          Stop queued jobs & cleanly terminate active workers on first failure (default)
  --no-fail-fast       Continue running remaining jobs after a failure (alias: --keep-going)
  -v, --verbose        Stream raw tool output directly instead of the live ANSI dashboard

Run Types (LibreLane & OpenRAM):
  --test, --test-run   Mark as test run -> outputs to {LibreLane,OpenRAM}/<name>/test_run/ (git-ignored)
  --no-test, --prod    Mark as production run -> outputs to {LibreLane,OpenRAM}/<name>/run/ (tracked)

Flow Modes & Clock Options (LibreLane):
  --synth, --synthesis Run synthesis only (stops at Yosys.Synthesis)
  --full, --entire     Run complete RTL-to-GDSII flow
  --clock <PORT>       Clock port name for sequential designs (e.g., --clock clk)
  --no-clock           Combinational design (no clock port)
  --clock-period <NS>  Target clock period in ns (default: 10.0)
  -m, --module <NAME>  Explicit top-level module name
  --dry-run            Create directory and config.yaml without running LibreLane

Examples:
  # Parallel LibreLane batch (default -j 2, fail-fast on crashes):
  ./flow.py batch --preset phase4-leaf --test --tier1 --clock clk --tag leaf_t1

  # Parallel SymbiYosys formal, System Sim, cocotb, OpenRAM, and C++ DV:
  ./flow.py sby ROB LSQ AXI_Interconnect -j 2
  ./flow.py sys-sim tests/isa/01_alu_forwarding.S tests/isa/03_rv32m.S --cosim -j 2
  ./flow.py cocotb -j 2 --no-fail-fast
  ./flow.py openram --all --test -j 2
  ./flow.py verilator regress RV32M PRF_INT --num-seeds 5 -j 2
"""
    )


def main():
    env = setup_environment(PROJECT_ROOT)

    # If the user's shell auto-activated .venv-cocotb, don't forward its python3
    # (which lacks system/Nix packages like pyyaml) to subcommands.
    cocotb_venv = Path(env.get("COCOTB_VENV", str(PROJECT_ROOT / ".venv-cocotb"))).resolve()
    py_exe = sys.executable
    if Path(sys.prefix).resolve() == cocotb_venv:
        py_exe = shutil.which("python3", path=env.get("PATH", "")) or "/usr/bin/python3"

    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print_help()
        sys.exit(0)

    cmd = sys.argv[1]
    args = sys.argv[2:]

    librelane_script = SCRIPTS_DIR / "run_librelane.py"
    batch_script = SCRIPTS_DIR / "run_librelane_batch.py"
    pathfinder_script = SCRIPTS_DIR / "setup_sv_pathfinder.py"
    verilator_script = SCRIPTS_DIR / "run_verilator.py"
    sys_sim_script = SCRIPTS_DIR / "run_sys_sim.py"
    sby_script = SCRIPTS_DIR / "run_sby.py"
    cocotb_script = SCRIPTS_DIR / "run_cocotb.py"
    openram_script = SCRIPTS_DIR / "run_openram.py"

    if cmd == "librelane":
        proc = subprocess.run([py_exe, str(librelane_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd in ("batch", "parallel"):
        proc = subprocess.run([py_exe, str(batch_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd in ("pathfinder", "ide"):
        proc = subprocess.run([py_exe, str(pathfinder_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd == "verilator":
        proc = subprocess.run([py_exe, str(verilator_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd == "sys-sim":
        proc = subprocess.run([py_exe, str(sys_sim_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd in ("sby", "formal"):
        proc = subprocess.run([py_exe, str(sby_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd == "cocotb":
        proc = subprocess.run([py_exe, str(cocotb_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd == "openram":
        proc = subprocess.run([py_exe, str(openram_script)] + args, env=env)
        sys.exit(proc.returncode)
    elif cmd.endswith(".sv") or cmd.endswith(".v") or "/" in cmd or "\\" in cmd:
        # Shorthand: ./flow.py rtl/Execute/ALU.sv -> forwards directly to librelane
        proc = subprocess.run([py_exe, str(librelane_script), cmd] + args, env=env)
        sys.exit(proc.returncode)
    else:
        print(f"Unknown subcommand or file: '{cmd}'")
        print_help()
        sys.exit(1)


if __name__ == "__main__":
    main()
