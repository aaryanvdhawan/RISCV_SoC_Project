#!/usr/bin/env python3
"""
run_cocotb.py - Python cocotb + Verilator Verification Suite Runner
================================================================================
Invoked via `./flow.py cocotb [modules...] [options]`.

Automatically re-execs under `$COCOTB_VENV/bin/python3` (.venv-cocotb) when
launched from a Python interpreter without `cocotb` installed.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from flow_utils import (  # noqa: E402
    BOLD,
    CYAN,
    GREEN,
    RED,
    RESET,
    YELLOW,
    print_banner,
    print_error,
    print_success,
    setup_environment,
)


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
    tree = ET.parse(xml_path)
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


def run_suite(
    name: str,
    cfg: Dict[str, object],
    waves: bool,
    seed: int | None,
    clean: bool,
    verbose: bool,
    test_filter: str | None,
) -> Tuple[bool, int, int, float, List[str]]:
    from cocotb_tools.runner import get_runner

    cocotb_dir = PROJECT_ROOT / "verif" / "cocotb"
    build_dir = cocotb_dir / "sim_build" / name
    results_xml = build_dir / "results.xml"
    sources = [PROJECT_ROOT / s for s in cfg["sources"]]  # type: ignore[index]
    hdl_toplevel = str(cfg["hdl_toplevel"])
    test_module = str(cfg["test_module"])

    # Ensure verif/cocotb is on PYTHONPATH so test modules and common/ import cleanly
    py_parts = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
    if str(cocotb_dir) not in py_parts:
        py_parts.insert(0, str(cocotb_dir))
    py_path_str = ":".join(py_parts)
    os.environ["PYTHONPATH"] = py_path_str
    extra_env = {
        "PYTHONPATH": py_path_str,
    }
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
    t0 = time.monotonic()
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

    test_kwargs = {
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

    try:
        runner.test(**test_kwargs)
    except SystemExit:
        pass
    except Exception as exc:
        elapsed = time.monotonic() - t0
        return False, 0, 1, elapsed, [str(exc)]

    elapsed = time.monotonic() - t0
    total, failed, fail_names = _parse_results_xml(results_xml)
    ok = total > 0 and failed == 0
    return ok, total, failed, elapsed, fail_names


def main() -> None:
    setup_environment(PROJECT_ROOT)
    _ensure_cocotb_python()

    parser = argparse.ArgumentParser(
        prog="./flow.py cocotb",
        description="Run Python cocotb + Verilator peripheral verification suites.",
    )
    parser.add_argument(
        "modules",
        nargs="*",
        help=f"Modules to run (default: all). Available: {', '.join(SUITES.keys())}",
    )
    parser.add_argument("--waves", action="store_true", help="Enable FST waveform dumps in sim_build/<Module>/")
    parser.add_argument("--seed", type=lambda s: int(s, 0), default=None, help="Random seed (e.g., 0x1234 or 42)")
    parser.add_argument("--clean", action="store_true", help="Force clean Verilator rebuild")
    parser.add_argument("--verbose", action="store_true", help="Show full Verilator and cocotb output")
    parser.add_argument("-k", "--filter", dest="test_filter", default=None, help="Regex filter for cocotb test names")
    parser.add_argument("--list", action="store_true", help="List registered cocotb suites and exit")
    args = parser.parse_args()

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

    _configure_ccache_safe(os.environ)

    import cocotb

    subtitle = f"cocotb {cocotb.__version__} + Verilator | Suites: {', '.join(selected)}"
    if args.seed is not None:
        subtitle += f" | Seed: {args.seed}"
    print_banner("RISC-V SoC cocotb Verification", subtitle)

    overall_ok = True
    summary_rows: List[Tuple[str, bool, int, int, float, List[str]]] = []

    for name in selected:
        print(f"{BOLD}{CYAN}>>> Running {name}...{RESET}")
        ok, total, failed, elapsed, fail_names = run_suite(
            name=name,
            cfg=SUITES[name],
            waves=args.waves,
            seed=args.seed,
            clean=args.clean,
            verbose=args.verbose,
            test_filter=args.test_filter,
        )
        summary_rows.append((name, ok, total, failed, elapsed, fail_names))
        if not ok:
            overall_ok = False

    print(f"\n{BOLD}{CYAN}=== cocotb Regression Summary ==={RESET}")
    for name, ok, total, failed, elapsed, fail_names in summary_rows:
        status = f"{GREEN}PASS{RESET}" if ok else f"{RED}FAIL{RESET}"
        print(f"  {name:<14} [{status}]  {total - failed}/{total} tests  ({elapsed:.2f}s)")
        if fail_names:
            print(f"    {YELLOW}Failed: {', '.join(fail_names)}{RESET}")

    if overall_ok:
        print_success("All cocotb verification suites PASSED.")
        sys.exit(0)
    else:
        print_error("One or more cocotb verification suites FAILED.")
        sys.exit(1)


if __name__ == "__main__":
    main()
