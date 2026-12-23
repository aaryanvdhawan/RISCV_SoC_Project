#!/usr/bin/env python3
"""
run_verilator.py - Unified Verilator Simulation, Regression, Lint & VCD Waveform Runner

Dispatches Verilator workflows from `./flow.py verilator`:
  - Documented C++ DV testbenches (`dv_manager.py run` / `regress` / `coverage`),
    with unified `scripts/batch_ui.py` live dashboard, `-j 2` default, and fail-fast default
  - Multi-target runs (`./flow.py verilator RV32M PRF_INT ...` or `regress ...`)
  - Standalone SystemVerilog testbenches (`Testbenches/*.sv`) via `verilator --binary --trace`
  - RTL linting (`lint`) against `.vscode/rtl.f` or explicit `.sv` files
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from batch_ui import (  # noqa: E402
    BatchConfig,
    BatchJob,
    BatchRunner,
    DEFAULT_JOBS,
    add_batch_args,
    print_failure_report,
    rel_path_str,
)
from flow_utils import (  # noqa: E402
    find_project_root,
    print_banner,
    print_error,
    print_info,
    print_success,
    print_warning,
    setup_environment,
)

TB_TOP_RE = re.compile(r"\bmodule\s+([A-Za-z_][A-Za-z0-9_$]*)\b")


def load_doc_index(project_root: Path) -> Tuple[Dict[str, dict], Dict[str, str]]:
    """Return `(by_module, by_source_rel)` mappings from `docs/rtl_docs_db/`."""
    by_module: Dict[str, dict] = {}
    by_source: Dict[str, str] = {}
    db_root = project_root / "docs" / "rtl_docs_db"
    if not db_root.is_dir():
        return by_module, by_source

    for json_path in sorted(db_root.rglob("*.json")):
        try:
            doc = json.loads(json_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        mod = doc.get("module_name")
        src = doc.get("source_file")
        if mod:
            by_module[mod] = doc
            if src and src not in by_source:
                by_source[src] = mod
    return by_module, by_source


def resolve_sv_path(project_root: Path, raw_target: str) -> Optional[Path]:
    """Resolve an existing `.sv`/`.v` path relative to cwd or project_root."""
    cand = Path(raw_target)
    if cand.is_file():
        return cand.resolve()
    cand_root = project_root / raw_target
    if cand_root.is_file():
        return cand_root.resolve()
    return None


def run_dv_manager(project_root: Path, dv_args: List[str]) -> int:
    """Invoke `.agents/skills/verilator-dv/scripts/dv_manager.py` with given args."""
    dv_script = project_root / ".agents" / "skills" / "verilator-dv" / "scripts" / "dv_manager.py"
    if not dv_script.is_file():
        print_error(f"DV manager script not found at {dv_script}")
        return 1
    proc = subprocess.run([sys.executable, str(dv_script)] + dv_args, cwd=str(project_root))
    return proc.returncode


def run_sv_testbench(
    project_root: Path,
    tb_path: Path,
    top_override: Optional[str],
    enable_vcd: bool,
    vcd_out: Optional[str],
    timeout: int,
    verbose: bool = False,
) -> int:
    """Compile and run a standalone `.sv` testbench with `verilator --binary` and optional VCD."""
    tb_text = tb_path.read_text(encoding="utf-8", errors="ignore")
    match = TB_TOP_RE.search(tb_text)
    top_module = top_override or (match.group(1) if match else tb_path.stem)

    build_dir = project_root / "obj_dir" / tb_path.stem
    build_dir.mkdir(parents=True, exist_ok=True)

    rtl_root = project_root / "rtl"
    rtl_filelist = project_root / ".vscode" / "rtl.f"
    cmd = [
        "verilator",
        "--binary",
        "-j",
        "0",
        "-Wno-fatal",
        "-Wno-TIMESCALEMOD",
        "--top-module",
        top_module,
        "--Mdir",
        str(build_dir),
    ]
    if enable_vcd:
        cmd.append("--trace")

    if rtl_filelist.is_file():
        cmd.extend(["-F", str(rtl_filelist)])
        listed = {
            (rtl_filelist.parent / line.strip()).resolve()
            for line in rtl_filelist.read_text(encoding="utf-8", errors="ignore").splitlines()
            if line.strip() and not line.strip().startswith(("//", "#", "-"))
        }
        if tb_path.resolve() not in listed:
            cmd.append(str(tb_path))
    else:
        y_dirs = [rtl_root] + sorted(p for p in rtl_root.rglob("*") if p.is_dir())
        for y_dir in y_dirs:
            cmd.extend(["-y", str(y_dir)])
        for pkg_file in sorted(rtl_root.rglob("*_pkg.sv")):
            cmd.append(str(pkg_file))
        axi_if = rtl_root / "Top_Level" / "axi4_if.sv"
        if axi_if.is_file():
            cmd.append(str(axi_if))
        cmd.append(str(tb_path))

    rel_tb = rel_path_str(tb_path, project_root)
    print_banner("Verilator SV Testbench", f"{rel_tb} (top: {top_module})")

    build_env = os.environ.copy()
    build_env.setdefault("CCACHE_DISABLE", "1")
    build_job = BatchJob(
        name=f"{top_module} (build)",
        cwd=project_root,
        env=build_env,
        cmd=cmd,
        log_path=build_dir / "build.log",
        step="compiling Verilator",
    )
    build_res = BatchRunner(
        [build_job],
        BatchConfig(
            title="Verilator Build",
            item_header="Target",
            max_jobs=1,
            fail_fast=True,
            poll_interval=0.4,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=verbose,
            verbose_passthrough=True,
            project_root=project_root,
        ),
    ).run()

    if build_res.interrupted:
        return 130
    if build_job.rc != 0:
        print_error("Verilator compilation failed.")
        if not verbose:
            print_failure_report(build_res, project_root=project_root)
        return build_job.rc

    exe_path = build_dir / f"V{top_module}"
    if not exe_path.is_file():
        print_error(f"Expected Verilator binary not found: {exe_path}")
        return 1

    print_info("Simulation Binary", rel_path_str(exe_path, project_root))
    print_info("VCD Tracing", "enabled" if enable_vcd else "disabled")

    sim_job = BatchJob(
        name=top_module,
        cwd=build_dir,
        env=build_env,
        cmd=[str(exe_path)],
        log_path=build_dir / "sim.log",
        step="simulating",
    )
    sim_res = BatchRunner(
        [sim_job],
        BatchConfig(
            title="Verilator SV Simulation",
            item_header="Testbench",
            max_jobs=1,
            fail_fast=True,
            poll_interval=0.25,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=verbose,
            verbose_passthrough=True,
            project_root=project_root,
        ),
    ).run()

    if sim_res.interrupted:
        return 130

    vcds = sorted(build_dir.glob("*.vcd"))
    if enable_vcd:
        if vcds:
            vcd_src = vcds[0]
            print_info("Waveform VCD", rel_path_str(vcd_src, project_root))
            if vcd_out:
                dest = Path(vcd_out).expanduser().resolve()
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(vcd_src, dest)
                print_info("Copied VCD", rel_path_str(dest, project_root))
        else:
            print_warning(
                f"Compiled with --trace, but no .vcd file was emitted in {rel_path_str(build_dir, project_root)} "
                "(check that the testbench calls $dumpfile and $dumpvars on a valid scope)."
            )

    if sim_job.rc != 0 and not verbose:
        print_failure_report(sim_res, project_root=project_root)
    return sim_job.rc


def run_lint(project_root: Path, files: List[str]) -> int:
    """Run `verilator --lint-only` on `.vscode/rtl.f` or explicit `.sv` files."""
    cmd = ["verilator", "--lint-only", "-Wno-MULTITOP", "-Wno-TIMESCALEMOD"]
    if files:
        cmd.extend(files)
    elif (project_root / ".vscode" / "rtl.f").is_file():
        cmd.extend(["-F", ".vscode/rtl.f"])
    else:
        cmd.extend(str(p.relative_to(project_root)) for p in sorted((project_root / "rtl").rglob("*.sv")))

    print_banner("Verilator RTL Lint", f"Workspace: {project_root.name}")
    res = subprocess.run(cmd, cwd=str(project_root))
    if res.returncode == 0:
        print_success("Verilator lint passed with zero errors.")
    return res.returncode


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="./flow.py verilator",
        description="Run Verilator simulation (with VCD waveform generation by default), parallel DV regressions, or lint.",
    )
    parser.add_argument(
        "target",
        nargs="?",
        default="list",
        help="Subcommand (`list`, `spec`, `scaffold`, `run`, `regress`, `coverage`, `lint`), module name (`RV32M`), or `.sv` file.",
    )
    parser.add_argument(
        "extra",
        nargs="*",
        help="Target module(s)/file(s) for `run`, `regress`, `spec`, `scaffold`, or `lint`.",
    )
    parser.add_argument("--tb", default=None, help="Explicit C++ testbench path for DV `run`.")
    parser.add_argument("-m", "--module", "--top", dest="top", default=None, help="Override top module name.")
    parser.add_argument("--seed", default=None, help="32-bit random seed (or master seed for multi-seed runs).")
    parser.add_argument("-n", "--num-seeds", type=int, default=None, help="Number of randomized seeds per module.")
    parser.add_argument("--all", action="store_true", help="Sweep all modules with testbenches (for `regress`).")
    parser.add_argument("--stage", default=None, help="Filter modules by pipeline stage (for `regress`).")
    parser.add_argument("--timeout", type=int, default=30, help="Simulation timeout in seconds (default: 30).")
    parser.add_argument("--vcd-out", default=None, help="Copy generated .vcd waveform to this path.")
    parser.add_argument("--vcd-on-fail", action="store_true", help="Re-run failing seeds with --trace to capture VCD.")
    parser.add_argument("--io-trace", action="store_true", help="Enable cycle-by-cycle I/O .trace file generation.")
    parser.add_argument("--keep-all-traces", action="store_true", help="Keep passing seeds' .trace files under build/regress/.")
    parser.add_argument("--no-build", action="store_true", help="Skip Verilator build if binary already exists.")
    vcd_group = parser.add_mutually_exclusive_group()
    vcd_group.add_argument(
        "--trace",
        "--vcd",
        dest="vcd",
        action="store_true",
        default=None,
        help="Enable VCD waveform generation (default: enabled for single run/SV tb; off for `regress`).",
    )
    vcd_group.add_argument(
        "--no-trace",
        "--no-vcd",
        dest="vcd",
        action="store_false",
        help="Disable VCD waveform generation.",
    )
    add_batch_args(
        parser,
        default_jobs=DEFAULT_JOBS,
        include_verbose=True,
        jobs_help=f"Maximum concurrent DV workers (default: {DEFAULT_JOBS}).",
    )
    parser.add_argument("-o", "--output", default=None, help="Output path forwarded to `scaffold`.")
    parser.add_argument("-f", "--force", action="store_true", help="Overwrite existing file in `scaffold`.")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    project_root = find_project_root()
    setup_environment(project_root)

    raw_argv = list(sys.argv[1:] if argv is None else argv)

    # Direct passthrough for `coverage` subcommand so all its flags work verbatim
    if raw_argv and raw_argv[0] == "coverage":
        return run_dv_manager(project_root, raw_argv)

    args = build_parser().parse_args(raw_argv)
    target = args.target
    extra = args.extra

    if target == "list":
        return run_dv_manager(project_root, ["list"])

    if target == "lint":
        return run_lint(project_root, extra)

    if target in ("spec", "scaffold"):
        if not extra:
            print_error(f"`./flow.py verilator {target}` requires a module name.")
            return 1
        dv_cmd = [target, extra[0]]
        if target == "scaffold":
            if args.output:
                dv_cmd.extend(["-o", args.output])
            if args.force:
                dv_cmd.append("-f")
        return run_dv_manager(project_root, dv_cmd)

    # Direct `regress` subcommand passthrough to dv_manager.py regress
    if target == "regress":
        dv_cmd = ["regress"] + list(extra)
        if args.all:
            dv_cmd.append("--all")
        if args.stage:
            dv_cmd.extend(["--stage", args.stage])
        if args.num_seeds is not None:
            dv_cmd.extend(["--num-seeds", str(args.num_seeds)])
        if args.seed is not None:
            dv_cmd.extend(["--seed", str(args.seed)])
        dv_cmd.extend(["-j", str(args.jobs), "--timeout", str(args.timeout)])
        if args.fail_fast:
            dv_cmd.append("--fail-fast")
        else:
            dv_cmd.append("--no-fail-fast")
        if args.verbose:
            dv_cmd.append("--verbose")
        if args.vcd is True:
            dv_cmd.append("--trace")
        if args.vcd_on_fail:
            dv_cmd.append("--vcd-on-fail")
        if args.io_trace:
            dv_cmd.append("--io-trace")
        if args.keep_all_traces:
            dv_cmd.append("--keep-all-traces")
        if args.no_build:
            dv_cmd.append("--no-build")
        return run_dv_manager(project_root, dv_cmd)

    # Resolve single or multi-target run (`run <Mods...>`, `<Mod1> <Mod2>`, or `<File.sv>`)
    raw_targets = list(extra) if target == "run" else [target] + list(extra)
    if not raw_targets:
        print_error("`./flow.py verilator run` requires at least one module name or `.sv` testbench path.")
        return 1

    by_module, by_source = load_doc_index(project_root)

    # Multi-target documented module run -> dispatch via dv_manager.py regress
    if len(raw_targets) > 1:
        resolved_mods: List[str] = []
        for rt in raw_targets:
            sv_path = resolve_sv_path(project_root, rt)
            if sv_path is not None:
                rel_sv = rel_path_str(sv_path, project_root)
                mname = by_source.get(rel_sv) or sv_path.stem
            else:
                mname = rt
            if mname not in by_module:
                print_error(
                    f"'{rt}' is not a documented RTL module in docs/rtl_docs_db/.\n"
                    "  Run `./flow.py verilator list` to see available modules."
                )
                return 1
            if mname not in resolved_mods:
                resolved_mods.append(mname)

        dv_cmd = ["regress"] + resolved_mods
        dv_cmd.extend(["--num-seeds", str(args.num_seeds if args.num_seeds is not None else 1)])
        if args.seed is not None:
            dv_cmd.extend(["--seed", str(args.seed)])
        dv_cmd.extend(["-j", str(args.jobs), "--timeout", str(args.timeout)])
        dv_cmd.append("--fail-fast" if args.fail_fast else "--no-fail-fast")
        if args.verbose:
            dv_cmd.append("--verbose")
        if args.vcd is True:
            dv_cmd.append("--trace")
        if args.vcd_on_fail:
            dv_cmd.append("--vcd-on-fail")
        if args.io_trace:
            dv_cmd.append("--io-trace")
        if args.keep_all_traces:
            dv_cmd.append("--keep-all-traces")
        if args.no_build:
            dv_cmd.append("--no-build")
        return run_dv_manager(project_root, dv_cmd)

    # Single target
    raw_target = raw_targets[0]
    enable_vcd = True if args.vcd is None else bool(args.vcd)

    sv_path = resolve_sv_path(project_root, raw_target)
    if sv_path is not None:
        rel_sv = rel_path_str(sv_path, project_root)
        is_tb = sv_path.stem.endswith("_tb") or "Testbenches/" in rel_sv
        if is_tb:
            return run_sv_testbench(
                project_root=project_root,
                tb_path=sv_path,
                top_override=args.top,
                enable_vcd=enable_vcd,
                vcd_out=args.vcd_out,
                timeout=args.timeout,
                verbose=args.verbose,
            )
        mod_name = args.top or by_source.get(rel_sv) or sv_path.stem
    else:
        mod_name = raw_target

    if mod_name not in by_module:
        print_error(
            f"'{raw_target}' is neither a documented RTL module in docs/rtl_docs_db/ nor an existing .sv file.\n"
            "  Run `./flow.py verilator list` to see available modules."
        )
        return 1

    dv_cmd = ["run", mod_name, "--timeout", str(args.timeout), "-j", str(args.jobs)]
    if args.num_seeds is not None:
        dv_cmd.extend(["--num-seeds", str(args.num_seeds)])
    if args.tb:
        dv_cmd.extend(["--tb", args.tb])
    if args.seed is not None:
        dv_cmd.extend(["--seed", str(args.seed)])
    if enable_vcd:
        dv_cmd.append("--trace")
    if args.vcd_on_fail:
        dv_cmd.append("--vcd-on-fail")
    if args.vcd_out:
        dv_cmd.extend(["--vcd-out", args.vcd_out])
    if args.io_trace:
        dv_cmd.append("--io-trace")
    if args.keep_all_traces:
        dv_cmd.append("--keep-all-traces")
    if args.no_build:
        dv_cmd.append("--no-build")
    dv_cmd.append("--fail-fast" if args.fail_fast else "--no-fail-fast")
    if args.verbose:
        dv_cmd.append("--verbose")
    return run_dv_manager(project_root, dv_cmd)


if __name__ == "__main__":
    sys.exit(main())
