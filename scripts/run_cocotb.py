#!/usr/bin/env python3
"""
run_cocotb.py - Python cocotb + Verilator Verification Suite Runner
================================================================================
Invoked via `./flow.py cocotb [modules...] [options]`.

Runs each peripheral suite as an isolated subprocess worker under `scripts/batch_ui.py`
(`-j 2` default, fail-fast default, live ANSI dashboard, PGID RAM tracking, and
`results.xml` parsing). Automatically re-execs under `$COCOTB_VENV/bin/python3`
(`.venv-cocotb`) when launched from a Python interpreter without `cocotb` installed.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
import xml.etree.ElementTree as ET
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
    tail_log_lines,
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
    print_success,
    setup_environment,
)

RE_COCOTB_PHASE = re.compile(r"\[COCOTB-PHASE\]\s+(.*)")
RE_COCOTB_RUNNING_TEST = re.compile(r"running\s+([A-Za-z0-9_]+)\s+\((\d+/\d+)\)")
RE_COCOTB_PASS_FAIL = re.compile(r"\b([A-Za-z0-9_.]+)\s+(passed|failed)\b", re.IGNORECASE)


def _ensure_cocotb_python() -> None:
    """Re-exec with .venv-cocotb/bin/python3 if cocotb is not importable here."""
    try:
        import cocotb  # noqa: F401
        import cocotbext.axi  # noqa: F401
        return
    except ImportError:
        pass

    venv_dir = Path(os.environ.get("COCOTB_VENV", str(PROJECT_ROOT / ".venv-cocotb")))
    venv_python = venv_dir / "bin" / "python3"
    if venv_python.is_file() and Path(sys.prefix).resolve() != venv_dir.resolve():
        os.execv(str(venv_python), [str(venv_python), __file__] + sys.argv[1:])

    print_error(
        "cocotb / cocotbext-axi not found.\n"
        f"Expected virtual environment at: {venv_dir}\n"
        "Install with:\n"
        "  python3 -m venv .venv-cocotb\n"
        "  PIP_USER=0 PIP_CONFIG_FILE=/dev/null .venv-cocotb/bin/python3 -m pip install cocotb cocotbext-axi pytest"
    )
    sys.exit(1)


# Registry of cocotb peripheral / I/O verification suites (repo-relative paths)
SUITES: Dict[str, Dict[str, object]] = {
    "UART_AXI": {
        "hdl_toplevel": "UART_AXI_cocotb_top",
        "test_module": "test_UART_AXI",
        "sources": [
            "rtl/Top_Level/axi4_if.sv",
            "rtl/Top_Level/UART_AXI.sv",
            "verif/cocotb/wrappers/UART_AXI_cocotb_top.sv",
        ],
        "description": "8N1 UART AXI4 peripheral (TX/RX FIFOs, baud dividers, glitches, loopback, IRQs, AXI4 bursts)",
    },
    "SPI_AXI": {
        "hdl_toplevel": "SPI_AXI_cocotb_top",
        "test_module": "test_SPI_AXI",
        "sources": [
            "rtl/Top_Level/axi4_if.sv",
            "rtl/Top_Level/SPI_AXI.sv",
            "verif/cocotb/wrappers/SPI_AXI_cocotb_top.sv",
        ],
        "description": "Full-duplex SPI master AXI4 peripheral (Modes 0-3, CLKDIV, CS, loopback, IRQs, AXI4 bursts)",
    },
}


def _configure_ccache_safe(env: Dict[str, str]) -> None:
    """Disable ccache if ~/.cache/ccache is not writable (e.g., sandboxed runs)."""
    cache_dir = Path.home() / ".cache" / "ccache"
    try:
        cache_dir.mkdir(parents=True, exist_ok=True)
        probe = cache_dir / ".cocotb_write_probe"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink(missing_ok=True)
    except OSError:
        env["CCACHE_DISABLE"] = "1"
        os.environ["CCACHE_DISABLE"] = "1"


def _parse_results_xml(xml_path: Path) -> Tuple[int, int, List[str]]:
    """Return (total_tests, failed_tests, failure_names) from cocotb results.xml."""
    if not xml_path.is_file():
        return 0, 1, ["missing results.xml"]
    try:
        tree = ET.parse(xml_path)
    except ET.ParseError as exc:
        return 0, 1, [f"malformed results.xml: {exc}"]
    root = tree.getroot()
    total = 0
    failed = 0
    fail_names: List[str] = []
    for tc in root.iter("testcase"):
        total += 1
        if tc.find("failure") is not None or tc.find("error") is not None:
            failed += 1
            fail_names.append(tc.attrib.get("name", "unknown"))
    return total, failed, fail_names


def run_suite_worker(
    name: str,
    cfg: Dict[str, object],
    waves: bool,
    seed: Optional[int],
    clean: bool,
    verbose: bool,
    test_filter: Optional[str],
) -> int:
    """Execute one cocotb suite inside an isolated worker subprocess."""
    from cocotb_tools.runner import get_runner

    cocotb_dir = PROJECT_ROOT / "verif" / "cocotb"
    build_dir = cocotb_dir / "sim_build" / name
    results_xml = build_dir / "results.xml"
    if results_xml.is_file():
        try:
            results_xml.unlink()
        except OSError:
            pass

    sources = [PROJECT_ROOT / s for s in cfg["sources"]]  # type: ignore[index]
    hdl_toplevel = str(cfg["hdl_toplevel"])
    test_module = str(cfg["test_module"])

    py_parts = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
    if str(cocotb_dir) not in py_parts:
        py_parts.insert(0, str(cocotb_dir))
    py_path_str = ":".join(py_parts)
    os.environ["PYTHONPATH"] = py_path_str
    extra_env = {"PYTHONPATH": py_path_str}
    if os.environ.get("CCACHE_DISABLE"):
        extra_env["CCACHE_DISABLE"] = os.environ["CCACHE_DISABLE"]

    build_args = [
        "--timing",
        "-Wno-WIDTHEXPAND",
        "-Wno-WIDTHTRUNC",
        "-Wno-UNUSEDSIGNAL",
        "-Wno-UNUSEDPARAM",
    ]
    if waves:
        build_args.append("--trace-fst")

    runner = get_runner("verilator")
    print("[COCOTB-PHASE] building Verilator model", flush=True)
    runner.build(
        sources=sources,
        hdl_toplevel=hdl_toplevel,
        build_dir=build_dir,
        build_args=build_args,
        clean=clean,
        always=clean,
        waves=waves,
        verbose=verbose,
        timescale=("1ns", "1ps"),
    )

    test_kwargs: Dict[str, object] = {
        "hdl_toplevel": hdl_toplevel,
        "test_module": test_module,
        "build_dir": build_dir,
        "test_dir": cocotb_dir,
        "results_xml": str(results_xml),
        "extra_env": extra_env,
        "waves": waves,
        "verbose": verbose,
    }
    if seed is not None:
        test_kwargs["seed"] = seed
    if test_filter:
        test_kwargs["test_filter"] = test_filter

    print("[COCOTB-PHASE] running tests", flush=True)
    try:
        runner.test(**test_kwargs)
    except SystemExit:
        pass
    except Exception as exc:
        print(f"[COCOTB-ERROR] {exc}", file=sys.stderr, flush=True)
        return 1

    total, failed, fail_names = _parse_results_xml(results_xml)
    passed = total - failed
    print(f"[COCOTB-DONE] passed={passed}/{total}", flush=True)
    if fail_names:
        print(f"[COCOTB-FAIL] {', '.join(fail_names)}", file=sys.stderr, flush=True)
    return 0 if (total > 0 and failed == 0) else 1


def _poll_cocotb_step(job: BatchJob) -> str:
    lines = tail_log_lines(job.log_path, max_lines=25, max_bytes=8192)
    phase = job.step or "starting"
    for ln in lines:
        m_ph = RE_COCOTB_PHASE.search(ln)
        if m_ph:
            phase = m_ph.group(1).strip()
        m_rt = RE_COCOTB_RUNNING_TEST.search(ln)
        if m_rt:
            phase = f"running {m_rt.group(1)} ({m_rt.group(2)})"
        elif "Verilating" in ln or "verilator" in ln.lower():
            if "running" not in phase:
                phase = "building (verilator)"
        elif "make" in ln.lower() and ".o" in ln:
            if "running" not in phase:
                phase = "compiling C++"
    return phase


def _parse_cocotb_result(job: BatchJob) -> None:
    results_xml: Path = job.meta["results_xml"]
    build_dir: Path = job.meta["build_dir"]
    waves: bool = bool(job.meta.get("waves", False))

    total, failed, fail_names = _parse_results_xml(results_xml)
    passed = max(0, total - failed)
    job.meta["total"] = total
    job.meta["failed"] = failed
    job.meta["fail_names"] = fail_names

    if waves:
        fsts = sorted(build_dir.glob("*.fst"))
        if fsts:
            job.trace_path = rel_path_str(fsts[0], PROJECT_ROOT)

    ok = job.rc == 0 and total > 0 and failed == 0
    if ok:
        job.status = "PASS"
        job.result_summary = f"{passed}/{total} tests"
    else:
        job.status = "FAIL"
        if fail_names:
            job.error_hint = f"failed: {', '.join(fail_names[:3])}"
            job.result_summary = f"{passed}/{total} tests ({job.error_hint})"
        else:
            job.error_hint = f"rc={job.rc}"
            job.result_summary = f"{passed}/{total} tests (rc={job.rc})"


def main() -> None:
    setup_environment(PROJECT_ROOT)
    _ensure_cocotb_python()
    _configure_ccache_safe(os.environ)

    parser = argparse.ArgumentParser(
        prog="./flow.py cocotb",
        description="Run Python cocotb + Verilator peripheral verification suites in parallel.",
    )
    parser.add_argument(
        "modules",
        nargs="*",
        help=f"Modules to run (default: all). Available: {', '.join(SUITES.keys())}",
    )
    parser.add_argument("--waves", action="store_true", help="Enable FST waveform dumps in sim_build/<Module>/")
    parser.add_argument("--seed", type=lambda s: int(s, 0), default=None, help="Random seed (e.g., 0x1234 or 42)")
    parser.add_argument("--clean", action="store_true", help="Force clean Verilator rebuild")
    parser.add_argument("-k", "--filter", dest="test_filter", default=None, help="Regex filter for cocotb test names")
    parser.add_argument("--list", action="store_true", help="List registered cocotb suites and exit")
    add_batch_args(
        parser,
        default_jobs=DEFAULT_JOBS,
        include_verbose=True,
        jobs_help=f"Maximum concurrent cocotb suites (default: {DEFAULT_JOBS}).",
    )
    parser.add_argument("--_worker", dest="worker_suite", default=None, help=argparse.SUPPRESS)
    args = parser.parse_args()

    # Isolated subprocess worker mode
    if args.worker_suite is not None:
        if args.worker_suite not in SUITES:
            print(f"Unknown cocotb suite: {args.worker_suite}", file=sys.stderr)
            sys.exit(1)
        rc = run_suite_worker(
            name=args.worker_suite,
            cfg=SUITES[args.worker_suite],
            waves=args.waves,
            seed=args.seed,
            clean=args.clean,
            verbose=args.verbose,
            test_filter=args.test_filter,
        )
        sys.exit(rc)

    if args.list:
        print(f"\n{BOLD}{CYAN}Registered cocotb Suites:{RESET}")
        for name, cfg in SUITES.items():
            print(f"  {BOLD}{name:<14}{RESET} {cfg['description']}")
        print()
        sys.exit(0)

    selected = args.modules if args.modules else list(SUITES.keys())
    unknown = [m for m in selected if m not in SUITES]
    if unknown:
        print_error(f"Unknown cocotb module(s): {', '.join(unknown)}. Available: {', '.join(SUITES.keys())}")
        sys.exit(1)

    import cocotb

    subtitle = f"cocotb {cocotb.__version__} + Verilator | Suites: {', '.join(selected)} | -j {args.jobs}"
    if args.seed is not None:
        subtitle += f" | Seed: {args.seed}"
    print_banner("RISC-V SoC cocotb Verification", subtitle)

    cocotb_dir = PROJECT_ROOT / "verif" / "cocotb"
    jobs: List[BatchJob] = []
    for name in selected:
        build_dir = cocotb_dir / "sim_build" / name
        build_dir.mkdir(parents=True, exist_ok=True)
        cmd = [sys.executable, str(Path(__file__).resolve()), "--_worker", name]
        if args.waves:
            cmd.append("--waves")
        if args.seed is not None:
            cmd.extend(["--seed", str(args.seed)])
        if args.clean:
            cmd.append("--clean")
        if args.verbose:
            cmd.append("--verbose")
        if args.test_filter:
            cmd.extend(["-k", args.test_filter])

        jobs.append(
            BatchJob(
                name=name,
                cwd=PROJECT_ROOT,
                env=os.environ.copy(),
                cmd=cmd,
                log_path=build_dir / "cocotb_run.log",
                meta={
                    "build_dir": build_dir,
                    "results_xml": build_dir / "results.xml",
                    "waves": args.waves,
                },
            )
        )

    result = BatchRunner(
        jobs,
        BatchConfig(
            title="cocotb Peripheral Verification",
            item_header="Suite",
            max_jobs=args.jobs,
            fail_fast=args.fail_fast,
            poll_interval=0.35,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=args.verbose,
            verbose_passthrough=True,
            project_root=PROJECT_ROOT,
            step_poller=_poll_cocotb_step,
            result_parser=_parse_cocotb_result,
        ),
    ).run()

    if result.interrupted:
        sys.exit(130)

    print(f"\n{BOLD}{CYAN}=== cocotb Regression Summary (Walltime: {fmt_duration(result.wall_sec)}) ==={RESET}")
    for j in result.jobs:
        total = int(j.meta.get("total", 0))
        failed = int(j.meta.get("failed", 0))
        fail_names = j.meta.get("fail_names", [])
        ram_s = fmt_mem(j.peak_rss_mb) if j.peak_rss_mb > 0.0 else "-"
        if j.status == "PASS":
            sc = GREEN
        elif j.status == "ABORTED":
            sc = YELLOW
        elif j.status == "SKIPPED":
            sc = DIM
        else:
            sc = RED
        tests_s = f"{max(0, total - failed)}/{total} tests" if total > 0 else "—"
        print(f"  {j.display_name:<14} [{sc}{j.status:<7}{RESET}]  {tests_s:<14} {fmt_duration(j.elapsed()):>6}  peak={ram_s}")
        if fail_names:
            print(f"    {YELLOW}Failed: {', '.join(fail_names)}{RESET}")

    print_failure_report(result, project_root=PROJECT_ROOT)

    if result.failed_count == 0 and result.aborted_count == 0:
        print_success(f"All {result.passed_count}/{len(jobs)} cocotb verification suites PASSED.")
        sys.exit(0)
    else:
        print_error(
            f"cocotb: {result.passed_count} PASSED, {result.failed_count} FAILED"
            + (f", {result.aborted_count} ABORTED" if result.aborted_count else "")
            + (f", {result.skipped_count} SKIPPED" if result.skipped_count else "")
            + "."
        )
        sys.exit(1)


if __name__ == "__main__":
    main()
