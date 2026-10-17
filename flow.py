#!/usr/bin/env python3
"""
flow.py - Unified RISC-V SoC Toolchain Automation CLI
Automates LibreLane, Verilator, and OpenRAM workflows.
"""

import sys
import subprocess
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent
SCRIPTS_DIR = PROJECT_ROOT / "scripts"


def print_help():
    print(
        """
RISC-V SoC ASIC Flow Manager
============================
Usage:
  ./flow.py librelane <verilog_file(s)> [options]
  ./flow.py <verilog_file> [options]                (shorthand for librelane)
  ./flow.py verilator [options]                     (planned next step)
  ./flow.py openram [options]                       (planned next step)

Run Types:
  --test, --test-run   Mark as test run -> outputs to LibreLane/<module>/test_run/ (ignored by git)
  --no-test, --prod    Mark as production run -> outputs to LibreLane/<module>/run/ (tracked by git)

LibreLane Examples:
  # Interactively choose test run vs production, clock, and synthesis vs full flow:
  ./flow.py "Verilog Modules/ALU.sv"

  # Explicit test run (git-ignored), synthesis only:
  ./flow.py "Verilog Modules/ALU.sv" --test --synth --no-clock

  # Explicit production run (tracked by git), full flow:
  ./flow.py "Verilog Modules/RegFile.sv" --prod --clock clk --full

  # Multiple modules with explicit top:
  ./flow.py "Verilog Modules/RV32M.sv" "Verilog Modules/SRT_Radix4_Divider.sv" -m RV32M --test --clock clk
"""
    )


def main():
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print_help()
        sys.exit(0)

    cmd = sys.argv[1]
    args = sys.argv[2:]

    librelane_script = SCRIPTS_DIR / "run_librelane.py"

    if cmd == "librelane":
        proc = subprocess.run([sys.executable, str(librelane_script)] + args)
        sys.exit(proc.returncode)
    elif cmd == "verilator":
        print("\n[Verilator Automation] Ready for implementation in the next step.\n")
        sys.exit(0)
    elif cmd == "openram":
        print("\n[OpenRAM Automation] Ready for implementation in the next step.\n")
        sys.exit(0)
    elif cmd.endswith(".sv") or cmd.endswith(".v") or "/" in cmd or "\\" in cmd:
        # Shorthand: ./flow.py "Verilog Modules/ALU.sv" -> forwards directly to librelane
        proc = subprocess.run([sys.executable, str(librelane_script), cmd] + args)
        sys.exit(proc.returncode)
    else:
        print(f"Unknown subcommand or file: '{cmd}'")
        print_help()
        sys.exit(1)


if __name__ == "__main__":
    main()
