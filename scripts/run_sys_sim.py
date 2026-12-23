#!/usr/bin/env python3
"""
scripts/run_sys_sim.py - Scalable RISC-V SoC System-Simulation Runner

Builds `verif/System/RISCV_SoC_sim.cpp` against `RISCV_SoC_Top` (with -DBOOT_TO_RAM),
assembles `.S` tests in `tests/isa/` via `tests/asm_rv32.py`, and executes all
`(test, axi_mode)` and `--random N` runs in parallel via `scripts/batch_ui.py`
(`-j 2` default, fail-fast default, live ANSI dashboard + consolidated table).
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from batch_ui import (  # noqa: E402
    BatchConfig,
    BatchJob,
    BatchRunner,
    DEFAULT_JOBS,
    add_batch_args,
    fmt_duration,
    fmt_mem,
    print_failure_report,
    rel_path_str,
)
from flow_utils import (  # noqa: E402
    BOLD,
    CYAN,
    DIM,
    GREEN,
    RED,
    RESET,
    YELLOW,
    print_banner,
    print_error,
    print_info,
    print_success,
    setup_environment,
)

RE_CYCLES = re.compile(r"\bcycles=(\d+)")
RE_RETIRED = re.compile(r"\bretired=(\d+)")
RE_FAIL_LINE = re.compile(r"^(FAIL\b.*)$", re.MULTILINE)


def build_sim(project_root: Path, enable_vcd: bool, rebuild: bool, env: Dict[str, str], verbose: bool = False) -> Path:
    build_dir = project_root / "verif" / "System" / "build"
    sim_bin = build_dir / "VRISCV_SoC_Top"
    cpp_src = project_root / "verif" / "System" / "RISCV_SoC_sim.cpp"
    rtl_f = project_root / ".vscode" / "rtl.f"
    common_inc = project_root / "verif" / "common"

    if sim_bin.is_file() and not rebuild:
        newest_src = max(
            [
                cpp_src.stat().st_mtime,
                (project_root / "verif" / "System" / "rv32_iss.hpp").stat().st_mtime,
                (common_inc / "axi4_dv.hpp").stat().st_mtime,
                (common_inc / "dv_harness.hpp").stat().st_mtime,
                (common_inc / "fp_golden.hpp").stat().st_mtime,
            ]
            + [p.stat().st_mtime for p in (project_root / "rtl").rglob("*.sv")]
        )
        if sim_bin.stat().st_mtime >= newest_src:
            print_info("Simulator Binary", f"up-to-date ({rel_path_str(sim_bin, project_root)})")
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

    build_env = env.copy()
    build_env.setdefault("CCACHE_DISABLE", "1")
    build_log = build_dir / "build.log"

    build_job = BatchJob(
        name="VRISCV_SoC_Top",
        cwd=project_root,
        env=build_env,
        cmd=cmd,
        log_path=build_log,
        step="compiling Verilator C++",
    )
    build_res = BatchRunner(
        [build_job],
        BatchConfig(
            title="RISCV_SoC_sim Build",
            item_header="Target",
            max_jobs=1,
            fail_fast=True,
            poll_interval=0.5,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=verbose,
            verbose_passthrough=True,
            project_root=project_root,
        ),
    ).run()

    if build_res.interrupted:
        raise KeyboardInterrupt()
    if build_job.rc != 0 or not sim_bin.is_file():
        if not verbose:
            print_failure_report(build_res, project_root=project_root)
        raise RuntimeError(f"Failed to build RISCV_SoC_sim (log: {rel_path_str(build_log, project_root)})")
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


def _parse_sys_sim_result(job: BatchJob) -> None:
    text = ""
    if job.log_path and job.log_path.is_file():
        text = job.log_path.read_text(encoding="utf-8", errors="replace")

    m_cyc = RE_CYCLES.search(text)
    m_ret = RE_RETIRED.search(text)
    cycles = int(m_cyc.group(1)) if m_cyc else None
    retired = int(m_ret.group(1)) if m_ret else None
    job.meta["cycles"] = cycles
    job.meta["retired"] = retired

    if job.rc == 0:
        job.status = "PASS"
        parts: List[str] = []
        if cycles is not None:
            parts.append(f"{cycles:,} cyc")
        if retired is not None:
            parts.append(f"{retired:,} insns")
        job.result_summary = " | ".join(parts) if parts else "PASS"
    else:
        job.status = "FAIL"
        m_fail = RE_FAIL_LINE.search(text)
        lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
        if m_fail:
            job.error_hint = m_fail.group(1).strip()
        elif lines:
            job.error_hint = lines[-1]
        else:
            job.error_hint = f"rc={job.rc}"
        job.error_lines = lines[-8:]
        job.result_summary = job.error_hint


def print_sys_sim_summary(jobs: List[BatchJob], wall_sec: float) -> None:
    print(f"\n{BOLD}{CYAN}{'=' * 96}{RESET}")
    print(f"{BOLD}{CYAN}  System Simulation Summary (Total Walltime: {fmt_duration(wall_sec)}){RESET}")
    print(f"{BOLD}{CYAN}{'=' * 96}{RESET}")
    print(
        f"{BOLD}  {'Test':<34} {'Mode':<8} {'Status':<8} {'Time':>7} {'PeakRAM':>8} {'Cycles':>10} {'Retired':>10}{RESET}"
    )
    print(f"{DIM}  {'-' * 92}{RESET}")
    for j in jobs:
        tname = str(j.meta.get("test_name", j.name))
        mode = str(j.meta.get("axi_mode", "-"))
        cyc = j.meta.get("cycles")
        ret = j.meta.get("retired")
        cyc_s = f"{cyc:,}" if cyc is not None else "—"
        ret_s = f"{ret:,}" if ret is not None else "—"
        ram_s = fmt_mem(j.peak_rss_mb) if j.peak_rss_mb > 0.0 else "—"
        if j.status == "PASS":
            sc = GREEN
        elif j.status == "ABORTED":
            sc = YELLOW
        elif j.status == "SKIPPED":
            sc = DIM
        else:
            sc = RED
        print(
            f"  {tname:<34} {mode:<8} {sc}{j.status:<8}{RESET} {fmt_duration(j.elapsed()):>7} "
            f"{ram_s:>8} {cyc_s:>10} {ret_s:>10}"
        )
    print(f"{BOLD}{CYAN}{'=' * 96}{RESET}")


def main() -> int:
    env = setup_environment(PROJECT_ROOT)

    ap = argparse.ArgumentParser(description="Run RISC-V SoC System Simulation Suite")
    ap.add_argument("tests", nargs="*", help="Specific .S/.hex/.bin files (default: all tests/isa/*.S)")
    ap.add_argument(
        "--axi-mode",
        default="fast",
        choices=["fast", "slow_wr", "rand_bp"],
        help="AXI4 main-memory wait-state profile (default: fast)",
    )
    ap.add_argument(
        "--all-modes",
        action="store_true",
        help="Run every test across all 3 AXI4 wait-state profiles (fast, slow_wr, rand_bp)",
    )
    ap.add_argument("--max-cycles", type=int, default=100000, help="Watchdog cycle limit")
    ap.add_argument("--seed", default="0x20261203", help="PRNG seed for AXI backpressure")
    ap.add_argument(
        "--cosim",
        action="store_true",
        help="Enable lockstep RV32IMFD+Sv32 ISS differential co-simulation",
    )
    ap.add_argument(
        "--random",
        type=int,
        default=0,
        metavar="N",
        help="Generate and run N seeded random RV32IMFD programs (via tests/gen_random_rv32.py)",
    )
    ap.add_argument(
        "--random-insns",
        type=int,
        default=5200,
        help="Approximate instructions per generated random program (default: 5200)",
    )
    ap.add_argument("--vcd", action="store_true", help="Enable VCD waveform dumping")
    ap.add_argument("--rebuild", action="store_true", help="Force rebuild of Verilator binary")
    add_batch_args(
        ap,
        default_jobs=DEFAULT_JOBS,
        include_verbose=True,
        jobs_help=f"Maximum concurrent system-sim processes (default: {DEFAULT_JOBS}).",
    )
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
        sim_bin = build_sim(PROJECT_ROOT, args.vcd, args.rebuild or args.vcd, env=env, verbose=args.verbose)
        programs = assemble_tests(PROJECT_ROOT, targets)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print_error(str(exc))
        return 1

    modes = ["fast", "slow_wr", "rand_bp"] if args.all_modes else [args.axi_mode]
    log_dir = PROJECT_ROOT / "verif" / "System" / "build" / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)

    print_info("Assembled Tests", f"{len(programs)} program(s) × {len(modes)} mode(s) = {len(programs) * len(modes)} run(s)")
    print_info("Options", f"-j {args.jobs} | fail-fast={'on' if args.fail_fast else 'off'} | cosim={'on' if args.cosim else 'off'}")
    print()

    jobs: List[BatchJob] = []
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
            trace_str = ""
            if args.cosim:
                cmd.append("--cosim")
            if args.vcd:
                vcd_out = PROJECT_ROOT / "verif" / "System" / f"{name}_{mode}.vcd"
                cmd.extend(["--vcd", "--vcd-file", str(vcd_out)])
                trace_str = rel_path_str(vcd_out, PROJECT_ROOT)

            tag = f"{name} [{mode}]"
            safe_stem = re.sub(r"[^A-Za-z0-9_.-]+", "_", f"{name}_{mode}")
            jobs.append(
                BatchJob(
                    name=tag,
                    cwd=PROJECT_ROOT,
                    env=env,
                    cmd=cmd,
                    log_path=log_dir / f"{safe_stem}.log",
                    step="simulating",
                    trace_path=trace_str,
                    meta={"test_name": name, "axi_mode": mode},
                )
            )

    result = BatchRunner(
        jobs,
        BatchConfig(
            title="System Simulation Batch",
            item_header="Test [Mode]",
            max_jobs=args.jobs,
            fail_fast=args.fail_fast,
            poll_interval=0.25,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=args.verbose,
            verbose_passthrough=False,
            project_root=PROJECT_ROOT,
            result_parser=_parse_sys_sim_result,
        ),
    ).run()

    if result.interrupted:
        return 130

    print_sys_sim_summary(result.jobs, result.wall_sec)
    print_failure_report(result, project_root=PROJECT_ROOT)

    if result.failed_count == 0 and result.aborted_count == 0:
        print_success(f"System Simulation: {result.passed_count}/{len(jobs)} runs PASSED in {fmt_duration(result.wall_sec)}.")
        return 0
    print_error(
        f"System Simulation: {result.passed_count} PASSED, {result.failed_count} FAILED"
        + (f", {result.aborted_count} ABORTED" if result.aborted_count else "")
        + (f", {result.skipped_count} SKIPPED" if result.skipped_count else "")
        + "."
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())
