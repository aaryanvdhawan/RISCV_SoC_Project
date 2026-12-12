#!/usr/bin/env python3
"""
scripts/run_sys_sim.py - Scalable RISC-V SoC System-Simulation Runner

Builds `verif/System/RISCV_SoC_sim.cpp` against `RISCV_SoC_Top` (with -DBOOT_TO_RAM),
assembles `.S` tests in `tests/isa/` via `tests/asm_rv32.py`, and executes them
against `Axi4Slave32` with `tohost` PASS/FAIL checking.
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from flow_utils import print_banner, print_error, print_info, print_success  # noqa: E402


def build_sim(project_root: Path, enable_vcd: bool, rebuild: bool) -> Path:
    build_dir = project_root / "verif" / "System" / "build"
    sim_bin = build_dir / "VRISCV_SoC_Top"
    cpp_src = project_root / "verif" / "System" / "RISCV_SoC_sim.cpp"
    rtl_f = project_root / ".vscode" / "rtl.f"
    common_inc = project_root / "verif" / "common"

    if sim_bin.is_file() and not rebuild:
        newest_src = max(
            cpp_src.stat().st_mtime,
            (project_root / "verif" / "System" / "rv32_iss.hpp").stat().st_mtime,
            (common_inc / "axi4_dv.hpp").stat().st_mtime,
            (common_inc / "dv_harness.hpp").stat().st_mtime,
            (common_inc / "fp_golden.hpp").stat().st_mtime,
            (project_root / "rtl" / "Top_Level" / "BootROM.sv").stat().st_mtime,
            (project_root / "rtl" / "Top_Level" / "RISCV_Core.sv").stat().st_mtime,
            (project_root / "rtl" / "Top_Level" / "RISCV_SoC_Top.sv").stat().st_mtime,
            (project_root / "rtl" / "Top_Level" / "CSR_File.sv").stat().st_mtime,
        )
        if sim_bin.stat().st_mtime >= newest_src:
            return sim_bin

    build_dir.mkdir(parents=True, exist_ok=True)
    cmd = [
        "verilator",
        "--cc",
        "--exe",
        "--build",
        "-j",
        "0",
        "-DBOOT_TO_RAM",
        "-DSIMULATION",
        "--trace",
        "-Wno-fatal",
        "-Wno-TIMESCALEMOD",
        "--top-module",
        "RISCV_SoC_Top",
        "-F",
        str(rtl_f),
        "-CFLAGS",
        f"-std=c++17 -O2 -I{common_inc}",
        str(cpp_src),
        "--Mdir",
        str(build_dir),
    ]
    if enable_vcd:
        cmd.append("--trace")

    print_info("Build", "Compiling RISCV_SoC_sim Verilator binary...")
    env = os.environ.copy()
    env.setdefault("CCACHE_DISABLE", "1")
    proc = subprocess.run(cmd, cwd=str(project_root), env=env)
    if proc.returncode != 0 or not sim_bin.is_file():
        raise RuntimeError("Failed to build RISCV_SoC_sim")
    return sim_bin


def assemble_tests(project_root: Path, targets: List[Path]) -> List[Tuple[str, Path]]:
    asm_script = project_root / "tests" / "asm_rv32.py"
    out_dir = project_root / "tests" / "build"
    out_dir.mkdir(parents=True, exist_ok=True)
    hex_files: List[Tuple[str, Path]] = []

    for src in targets:
        if src.suffix in (".hex", ".bin"):
            hex_files.append((src.stem, src))
            continue
        hex_out = out_dir / f"{src.stem}.hex"
        proc = subprocess.run(
            [sys.executable, str(asm_script), str(src), "-o", str(hex_out)],
            cwd=str(project_root),
            capture_output=True,
            text=True,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"Assembly failed for {src}:\n{proc.stderr}\n{proc.stdout}")
        hex_files.append((src.stem, hex_out))
    return hex_files


def main() -> int:
    ap = argparse.ArgumentParser(description="Run RISC-V SoC System Simulation Suite")
    ap.add_argument("tests", nargs="*", help="Specific .S/.hex/.bin files (default: all tests/isa/*.S)")
    ap.add_argument("--axi-mode", default="fast", choices=["fast", "slow_wr", "rand_bp"],
                    help="AXI4 main-memory wait-state profile (default: fast)")
    ap.add_argument("--all-modes", action="store_true",
                    help="Run every test across all 3 AXI4 wait-state profiles (fast, slow_wr, rand_bp)")
    ap.add_argument("--max-cycles", type=int, default=100000, help="Watchdog cycle limit")
    ap.add_argument("--seed", default="0x20261203", help="PRNG seed for AXI backpressure")
    ap.add_argument("--cosim", action="store_true",
                    help="Enable lockstep RV32IMFD+Sv32 ISS differential co-simulation")
    ap.add_argument("--random", type=int, default=0, metavar="N",
                    help="Generate and run N seeded random RV32IMFD programs (via tests/gen_random_rv32.py)")
    ap.add_argument("--random-insns", type=int, default=5200,
                    help="Approximate instructions per generated random program (default: 5200)")
    ap.add_argument("--vcd", action="store_true", help="Enable VCD waveform dumping")
    ap.add_argument("--rebuild", action="store_true", help="Force rebuild of Verilator binary")
    args = ap.parse_args()

    print_banner("RISC-V SoC System Simulation Suite (RISCV_SoC_sim)")

    if args.tests:
        targets = [Path(t) if Path(t).is_absolute() else (PROJECT_ROOT / t) for t in args.tests]
    elif args.random > 0:
        targets = []
    else:
        targets = sorted((PROJECT_ROOT / "tests" / "isa").glob("*.S"))

    if args.random > 0:
        gen_script = PROJECT_ROOT / "tests" / "gen_random_rv32.py"
        rand_dir = PROJECT_ROOT / "tests" / "build" / "random"
        rand_dir.mkdir(parents=True, exist_ok=True)
        base_seed = int(str(args.seed), 0)
        for idx in range(args.random):
            rseed = (base_seed + idx * 0x10001) & 0xFFFFFFFF
            out_s = rand_dir / f"rand_rv32imfd_{idx:02d}_0x{rseed:08x}.S"
            proc = subprocess.run(
                [
                    sys.executable,
                    str(gen_script),
                    "--seed",
                    hex(rseed),
                    "--insns",
                    str(args.random_insns),
                    "-o",
                    str(out_s),
                ],
                cwd=str(PROJECT_ROOT),
                capture_output=True,
                text=True,
            )
            if proc.returncode != 0:
                print_error(f"Random program generation failed:\n{proc.stderr}\n{proc.stdout}")
                return 1
            targets.append(out_s)

    if not targets:
        print_error("No test files found.")
        return 1

    try:
        sim_bin = build_sim(PROJECT_ROOT, args.vcd, args.rebuild or args.vcd)
        programs = assemble_tests(PROJECT_ROOT, targets)
    except Exception as exc:
        print_error(str(exc))
        return 1

    modes = ["fast", "slow_wr", "rand_bp"] if args.all_modes else [args.axi_mode]
    passed = 0
    failed = 0

    for name, prog_path in programs:
        flag = "--bin" if prog_path.suffix == ".bin" else "--hex"
        for mode in modes:
            cmd = [
                str(sim_bin),
                flag,
                str(prog_path),
                "--axi-mode",
                mode,
                "--max-cycles",
                str(args.max_cycles),
                "--seed",
                str(args.seed),
            ]
            if args.cosim:
                cmd.append("--cosim")
            if args.vcd:
                vcd_out = PROJECT_ROOT / "verif" / "System" / f"{name}_{mode}.vcd"
                cmd.extend(["--vcd", "--vcd-file", str(vcd_out)])

            proc = subprocess.run(cmd, cwd=str(PROJECT_ROOT), capture_output=True, text=True)
            tag = f"{name} [{mode}]"
            if proc.returncode == 0:
                passed += 1
                print(f"  [PASS] {tag:<32} {proc.stdout.strip()}")
            else:
                failed += 1
                print(f"  [FAIL] {tag:<32} {proc.stderr.strip()} {proc.stdout.strip()}")

    print("-" * 70)
    if failed == 0:
        print_success(f"System Simulation: {passed}/{passed + failed} runs PASSED.")
        return 0
    print_error(f"System Simulation: {passed} PASSED, {failed} FAILED.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
