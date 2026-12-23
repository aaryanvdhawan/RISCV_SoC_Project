#!/usr/bin/env python3
"""
run_openram.py - Automated OpenRAM Sky130 SRAM Macro Compiler Runner
Compiles one or more custom Sky130 SRAM macros from OpenRAM/configs/*.py inside
OpenRAM's Nix devShell using the unified `scripts/batch_ui.py` live dashboard,
routing outputs to git-ignored test_run/ or tracked run/ directories.

================================================================================
EXAMPLE CLI USAGE
================================================================================
  # List available macro configs in OpenRAM/configs/:
  ./flow.py openram --list

  # Compile a single macro (1-line live dashboard + detail strip):
  ./flow.py openram OpenRAM/configs/l1i_sram_32x128.py --test

  # Compile all macros in parallel (-j 2 default, fail-fast default):
  ./flow.py openram --all --test -j 2

  # Dry-run all macros to inspect resolved output directories & Nix commands:
  ./flow.py openram --all --test --dry-run
================================================================================
"""

from __future__ import annotations

import argparse
import ast
import re
import shutil
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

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
    ensure_gitignore,
    find_project_root,
    print_banner,
    print_error,
    print_info,
    print_success,
    print_warning,
    setup_environment,
)

# OpenRAM log phase extractors (checked against latest lines of OpenRAM output)
OPENRAM_PHASE_PATTERNS: List[Tuple[re.Pattern, str]] = [
    (re.compile(r"Characterization|Characterizing|analytical|ngspice|xyce", re.I), "characterizing"),
    (re.compile(r"\bLVS\b|netgen", re.I), "LVS check"),
    (re.compile(r"\bDRC\b|magic.*drc", re.I), "DRC check"),
    (re.compile(r"Writing\s+Liberty|\.lib\b", re.I), "writing .lib"),
    (re.compile(r"Writing\s+GDS|\.gds\b|gds_write", re.I), "writing .gds"),
    (re.compile(r"Writing\s+LEF|\.lef\b|lef_write", re.I), "writing .lef"),
    (re.compile(r"Writing\s+Verilog|\.v\b|verilog_write", re.I), "writing .v"),
    (re.compile(r"Writing\s+Spice|\.sp\b|sp_write", re.I), "writing .sp"),
    (re.compile(r"Rout(ing|e)\s+", re.I), "routing"),
    (re.compile(r"Plac(ing|e)\s+", re.I), "placing"),
    (re.compile(r"Creat(ing|e)\s+.*(bank|bitcell|decoder|array|sram)", re.I), "building array"),
    (re.compile(r"Start:\s*|Output will be|Technology:", re.I), "initializing"),
]


def parse_config_metadata(config_path: Path) -> Dict[str, Any]:
    """Safely parses top-level literal assignments from an OpenRAM Python config file."""
    tree = ast.parse(config_path.read_text(encoding="utf-8"), filename=str(config_path))
    meta: Dict[str, Any] = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            try:
                meta[node.targets[0].id] = ast.literal_eval(node.value)
            except Exception:
                pass
    return meta


def parse_lef_size(lef_path: Path) -> Optional[Tuple[float, float]]:
    """Extracts (width_um, height_um) from a generated OpenRAM LEF file."""
    if not lef_path.is_file():
        return None
    text = lef_path.read_text(encoding="utf-8", errors="replace")
    m = re.search(r"^\s*SIZE\s+([0-9.]+)\s+BY\s+([0-9.]+)\s*;", text, re.MULTILINE)
    if m:
        return float(m.group(1)), float(m.group(2))
    return None


def resolve_config(cfg_arg: str, project_root: Path) -> Path:
    """Resolves a config path or shorthand name inside OpenRAM/configs/."""
    p = Path(cfg_arg)
    if p.is_file():
        return p.resolve()
    p_proj = project_root / cfg_arg
    if p_proj.is_file():
        return p_proj.resolve()
    configs_dir = project_root / "OpenRAM" / "configs"
    if configs_dir.is_dir():
        for cand in sorted(configs_dir.glob("*.py")):
            if cand.stem == cfg_arg or cand.name == cfg_arg or cand.stem.startswith(f"{cfg_arg}_"):
                return cand.resolve()
    raise FileNotFoundError(f"OpenRAM config file not found: '{cfg_arg}'")


def discover_all_configs(project_root: Path) -> List[Path]:
    configs_dir = project_root / "OpenRAM" / "configs"
    if not configs_dir.is_dir():
        return []
    return sorted(p.resolve() for p in configs_dir.glob("*.py"))


def prompt_test_run() -> bool:
    print(f"\n{BOLD}{CYAN}Select Run Type:{RESET}")
    print(f"  [{BOLD}Y{RESET}] {BOLD}Test Run{RESET}       (Outputs to 'OpenRAM/<macro>/test_run/', {GREEN}ignored by git{RESET})")
    print(f"  [{BOLD}n{RESET}] {BOLD}Production Run{RESET} (Outputs to 'OpenRAM/<macro>/run/', {YELLOW}tracked by git{RESET})")
    while True:
        try:
            choice = input(f"\nIs this a test run? [{BOLD}Y{RESET}/n] (default: Y): ").strip().lower()
            if choice in ("", "y", "yes", "true", "1"):
                return True
            elif choice in ("n", "no", "false", "0", "prod"):
                return False
            print(f"{YELLOW}Please enter 'y' for test run or 'n' for production run.{RESET}")
        except (KeyboardInterrupt, EOFError):
            print("\nAborted by user.")
            sys.exit(1)


def list_configs(project_root: Path) -> int:
    configs_dir = project_root / "OpenRAM" / "configs"
    print_banner("Available OpenRAM Macro Configs", f"Directory: {rel_path_str(configs_dir, project_root)}")
    files = discover_all_configs(project_root)
    if not files:
        print_warning("No .py config files found in OpenRAM/configs/.")
        return 0
    for f in files:
        meta = parse_config_metadata(f)
        name = meta.get("output_name", f.stem)
        ws = meta.get("word_size", "?")
        nw = meta.get("num_words", "?")
        wsize = meta.get("write_size")
        mask_str = f", write_size={wsize}" if wsize else ""
        rel = rel_path_str(f, project_root)
        print(f"  {BOLD}{rel}{RESET}  ->  {CYAN}{name}{RESET} ({ws}b x {nw}{mask_str})")
    print()
    return 0


def _detect_openram_phase(job: BatchJob) -> str:
    """Poll OpenRAM's batch log (and native <macro>.log) for live compilation phase."""
    out_dir: Path = job.meta["out_dir"]
    macro_name: str = job.meta["macro_name"]
    candidate_logs = [p for p in (out_dir / f"{macro_name}.log", job.log_path) if p and p.is_file()]
    lines: List[str] = []
    for lp in candidate_logs:
        lines.extend(tail_log_lines(lp, max_lines=15, max_bytes=8192))
    for ln in reversed(lines):
        for pat, label in OPENRAM_PHASE_PATTERNS:
            if pat.search(ln):
                return label
    if lines:
        return lines[-1][:48]
    return job.step or "starting"


def _parse_openram_result(job: BatchJob) -> None:
    out_dir: Path = job.meta["out_dir"]
    macro_name: str = job.meta["macro_name"]

    v_file = out_dir / f"{macro_name}.v"
    lef_file = out_dir / f"{macro_name}.lef"
    gds_file = out_dir / f"{macro_name}.gds"
    lib_files = sorted(out_dir.glob(f"{macro_name}*.lib"))

    views = {
        "v": v_file if v_file.is_file() else None,
        "lef": lef_file if lef_file.is_file() else None,
        "gds": gds_file if gds_file.is_file() else None,
        "lib": lib_files[0] if lib_files else None,
    }
    job.meta["views"] = views
    dims = parse_lef_size(lef_file)
    job.meta["dims"] = dims

    if job.rc != 0:
        job.status = "FAIL"
        job.error_hint = _detect_openram_phase(job)
        return

    present = [k.upper() for k in ("v", "lef", "gds", "lib") if views[k] is not None]
    view_str = "/".join(present) if present else "no views"
    parts: List[str] = []
    if dims:
        w, h = dims
        area_um2 = w * h
        parts.append(f"{w:.1f}x{h:.1f}µm")
        parts.append(f"{area_um2 / 1e6:.4f}mm²")
    parts.append(view_str)
    job.result_summary = " | ".join(parts)
    job.status = "PASS" if len(present) >= 3 else "WARN"


def print_openram_summary(jobs: List[BatchJob], wall_sec: float, project_root: Path) -> None:
    print(f"\n{BOLD}{CYAN}{'=' * 114}{RESET}")
    print(f"{BOLD}{CYAN}  OpenRAM Macro Compilation Summary (Total Walltime: {fmt_duration(wall_sec)}){RESET}")
    print(f"{BOLD}{CYAN}{'=' * 114}{RESET}")
    print(
        f"{BOLD}{'Macro':<30} {'Status':<7} {'Time':>7} {'PeakRAM':>8} "
        f"{'Views':<14} {'Size (µm)':>16} {'Area (µm²)':>13} {'Area (mm²)':>11}{RESET}"
    )
    print("-" * 114)
    for j in jobs:
        views = j.meta.get("views", {})
        dims = j.meta.get("dims")
        view_tags = "/".join(k.upper() for k in ("v", "lef", "gds", "lib") if views.get(k) is not None) or "—"
        if dims:
            w, h = dims
            area_um2 = w * h
            size_s = f"{w:.1f} x {h:.1f}"
            area_u_s = f"{area_um2:,.1f}"
            area_m_s = f"{area_um2 / 1e6:.4f}"
        else:
            size_s = "—"
            area_u_s = "—"
            area_m_s = "—"
        ram_s = fmt_mem(j.peak_rss_mb, is_peak=False) if j.peak_rss_mb > 0.0 else "—"
        if j.status == "PASS":
            st_c = GREEN
        elif j.status in ("WARN", "ABORTED"):
            st_c = YELLOW
        elif j.status == "SKIPPED":
            st_c = DIM
        else:
            st_c = RED
        print(
            f"{j.display_name:<30} {st_c}{j.status:<7}{RESET} {fmt_duration(j.elapsed()):>7} {ram_s:>8} "
            f"{view_tags:<14} {size_s:>16} {area_u_s:>13} {area_m_s:>11}"
        )
    print("-" * 114)

    # For single-macro runs, also print paths to generated views clearly
    if len(jobs) == 1 and jobs[0].status in ("PASS", "WARN"):
        views = jobs[0].meta.get("views", {})
        print(f"{BOLD}{CYAN}--- Generated Macro Views ---{RESET}")
        for label, key in (("Verilog Model", "v"), ("LEF Abstract", "lef"), ("GDSII Layout", "gds"), ("Liberty Timing", "lib")):
            fp = views.get(key)
            if fp is not None:
                print_info(label, rel_path_str(fp, project_root))
        print()


def run_openram_batch(
    config_paths: List[Path],
    is_test: Optional[bool] = None,
    out_dir_override: Optional[str] = None,
    dry_run: bool = False,
    max_jobs: int = DEFAULT_JOBS,
    fail_fast: bool = True,
    verbose: bool = False,
    extra_args: Optional[List[str]] = None,
) -> int:
    project_root = find_project_root()
    env = setup_environment(project_root, include_openram_pythonpath=True)

    if is_test is None:
        is_test = prompt_test_run() if (len(config_paths) == 1 and sys.stdin.isatty()) else True

    if out_dir_override and len(config_paths) > 1:
        print_error("-p/--out-dir can only be used when compiling a single OpenRAM config.")
        return 1

    ensure_gitignore(project_root)

    openram_home = Path(env.get("OPENRAM_HOME", str(Path.home() / ".openram/compiler"))).resolve()
    openram_root = openram_home.parent
    sram_compiler = openram_root / "sram_compiler.py"
    nix_bin = shutil.which("nix", path=env.get("PATH"))

    ff_label = "fail-fast" if fail_fast else "keep-going"
    run_cls = "TEST" if is_test else "PROD"
    print_banner(
        "OpenRAM Sky130 SRAM Macro Runner",
        f"{len(config_paths)} macro(s) | -j {max_jobs} | {run_cls} | {ff_label}",
    )

    jobs: List[BatchJob] = []
    for cfg_path in config_paths:
        meta = parse_config_metadata(cfg_path)
        macro_name = str(meta.get("output_name", cfg_path.stem))
        word_size = meta.get("word_size", "?")
        num_words = meta.get("num_words", "?")
        write_size = meta.get("write_size")

        if out_dir_override:
            out_dir = Path(out_dir_override).resolve()
        else:
            folder = "test_run" if is_test else "run"
            out_dir = (project_root / "OpenRAM" / macro_name / folder).resolve()

        if nix_bin:
            cmd = [
                nix_bin,
                "--extra-experimental-features",
                "nix-command flakes",
                "develop",
                str(openram_root),
                "--command",
                "python3",
                str(sram_compiler),
                "-p",
                str(out_dir),
            ]
        else:
            cmd = [sys.executable, str(sram_compiler), "-p", str(out_dir)]

        if extra_args:
            cmd.extend(extra_args)
        cmd.append(str(cfg_path))

        geom_str = f"{word_size}b x {num_words}" + (f" (wm={write_size})" if write_size else "")
        rel_cfg = rel_path_str(cfg_path, project_root)
        rel_out = rel_path_str(out_dir, project_root)

        if dry_run:
            print(f"  {BOLD}{CYAN}{macro_name}{RESET} ({geom_str})")
            print(f"    config : {rel_cfg}")
            print(f"    output : {rel_out}")
            print(f"    cmd    : {DIM}{' '.join(cmd)}{RESET}")
        else:
            out_dir.mkdir(parents=True, exist_ok=True)
            log_path = out_dir / "batch_openram.log"
            jobs.append(
                BatchJob(
                    name=macro_name,
                    cwd=openram_root,
                    env=env,
                    cmd=cmd,
                    log_path=log_path,
                    meta={
                        "macro_name": macro_name,
                        "config_path": cfg_path,
                        "out_dir": out_dir,
                        "geom": geom_str,
                    },
                )
            )

    if dry_run:
        print()
        print_success(f"Dry run complete: {len(config_paths)} OpenRAM macro(s) resolved. No compilation executed.")
        return 0

    if not sram_compiler.is_file():
        print_error(f"OpenRAM compiler not found at '{sram_compiler}'. Verify ./env.sh / OPENRAM_HOME.")
        return 1

    print()
    result = BatchRunner(
        jobs,
        BatchConfig(
            title="OpenRAM Macro Build",
            item_header="Macro",
            max_jobs=max_jobs,
            fail_fast=fail_fast,
            poll_interval=0.5,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=verbose,
            verbose_passthrough=True,
            project_root=project_root,
            step_poller=_detect_openram_phase,
            result_parser=_parse_openram_result,
        ),
    ).run()

    if result.interrupted:
        return 130

    print_openram_summary(result.jobs, result.wall_sec, project_root)
    print_failure_report(result, project_root=project_root)

    if result.failed_count == 0 and result.aborted_count == 0:
        print_success(f"OpenRAM: {result.passed_count}/{len(jobs)} macro(s) compiled in {fmt_duration(result.wall_sec)}!")
        return 0
    print_error(
        f"OpenRAM: {result.passed_count} PASSED, {result.failed_count} FAILED"
        + (f", {result.aborted_count} ABORTED" if result.aborted_count else "")
        + (f", {result.skipped_count} SKIPPED" if result.skipped_count else "")
        + "."
    )
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Automated OpenRAM Sky130 SRAM Macro Compiler Runner (single or parallel multi-config).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "configs",
        nargs="*",
        help="One or more OpenRAM .py config paths (or shorthands like 'l1i', 'l1d', 'btb').",
    )
    parser.add_argument("--all", action="store_true", help="Compile all configs in OpenRAM/configs/*.py.")
    parser.add_argument("--list", action="store_true", help="List available configs in OpenRAM/configs/.")

    test_group = parser.add_mutually_exclusive_group()
    test_group.add_argument(
        "--test",
        "--test-run",
        dest="is_test",
        action="store_true",
        default=None,
        help="Output to OpenRAM/<macro>/test_run/ (ignored by git).",
    )
    test_group.add_argument(
        "--no-test",
        "--prod",
        "--production",
        dest="is_prod",
        action="store_true",
        default=None,
        help="Output to OpenRAM/<macro>/run/ (tracked by git).",
    )

    add_batch_args(
        parser,
        default_jobs=DEFAULT_JOBS,
        include_verbose=True,
        jobs_help=f"Maximum concurrent OpenRAM builds (default: {DEFAULT_JOBS}).",
    )
    parser.add_argument("-p", "--out-dir", dest="out_dir", help="Override output directory path (single config only).")
    parser.add_argument("--dry-run", action="store_true", help="Print resolved paths & commands without running OpenRAM.")

    args, unknown = parser.parse_known_args()
    project_root = find_project_root()

    if args.list:
        return list_configs(project_root)

    config_paths: List[Path] = []
    seen = set()
    if args.all:
        for p in discover_all_configs(project_root):
            if p not in seen:
                seen.add(p)
                config_paths.append(p)
    for c_arg in args.configs:
        try:
            p = resolve_config(c_arg, project_root)
        except FileNotFoundError as exc:
            print_error(str(exc))
            return 1
        if p not in seen:
            seen.add(p)
            config_paths.append(p)

    if not config_paths:
        parser.print_help()
        print_error("Specify one or more OpenRAM config files, use --all, or pass --list.")
        return 1

    is_test = True if args.is_test else (False if args.is_prod else None)
    extra_args = [a for a in unknown if a != "--"]

    return run_openram_batch(
        config_paths=config_paths,
        is_test=is_test,
        out_dir_override=args.out_dir,
        dry_run=args.dry_run,
        max_jobs=args.jobs,
        fail_fast=args.fail_fast,
        verbose=args.verbose,
        extra_args=extra_args,
    )


if __name__ == "__main__":
    sys.exit(main())
