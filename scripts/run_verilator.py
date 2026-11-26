#!/usr/bin/env python3
"""
run_verilator.py - Unified Verilator Simulation, Lint & VCD Waveform Runner

Dispatches Verilator workflows from `./flow.py verilator`:
  - Documented C++ DV testbenches (`dv_manager.py`), with VCD generation enabled by default
  - Standalone SystemVerilog testbenches (`Testbenches/*.sv`) via `verilator --binary --trace`
  - RTL linting (`lint`) against `.vscode/rtl.f` or explicit `.sv` files
"""

import argparse
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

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

    rel_tb = tb_path.relative_to(project_root) if tb_path.is_relative_to(project_root) else tb_path
    print_banner("Verilator SV Testbench", f"{rel_tb} (top: {top_module})")

    build_res = subprocess.run(cmd, cwd=str(project_root))
    if build_res.returncode != 0:
        print_error("Verilator compilation failed.")
        return build_res.returncode

    exe_path = build_dir / f"V{top_module}"
    if not exe_path.is_file():
        print_error(f"Expected Verilator binary not found: {exe_path}")
        return 1

    print_info("Simulation Binary", exe_path.relative_to(project_root))
    print_info("VCD Tracing", "enabled" if enable_vcd else "disabled")

    try:
        sim_res = subprocess.run([str(exe_path)], cwd=str(build_dir), timeout=timeout)
    except subprocess.TimeoutExpired:
        print_error(f"Simulation timed out after {timeout}s.")
        return 124

    vcds = sorted(build_dir.glob("*.vcd"))
    if enable_vcd:
        if vcds:
            vcd_src = vcds[0]
            print_info("Waveform VCD", vcd_src.relative_to(project_root))
            if vcd_out:
                dest = Path(vcd_out).expanduser().resolve()
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(vcd_src, dest)
                rel_dest = dest.relative_to(project_root) if dest.is_relative_to(project_root) else dest
                print_info("Copied VCD", rel_dest)
        else:
            print_warning(
                f"Compiled with --trace, but no .vcd file was emitted in {build_dir.relative_to(project_root)} "
                "(check that the testbench calls $dumpfile and $dumpvars on a valid scope)."
            )

    return sim_res.returncode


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
        description="Run Verilator simulation (with VCD waveform generation by default), DV flows, or lint.",
    )
    parser.add_argument(
        "target",
        nargs="?",
        default="list",
        help="Subcommand (`list`, `spec`, `scaffold`, `run`, `lint`), module name (`RV32M`), or `.sv` file.",
    )
    parser.add_argument(
        "extra",
        nargs="*",
        help="Target module/file when using `run`, `spec`, `scaffold`, or `lint`.",
    )
    parser.add_argument("--tb", default=None, help="Explicit C++ testbench path for DV `run`.")
    parser.add_argument("-m", "--module", "--top", dest="top", default=None, help="Override top module name.")
    parser.add_argument("--seed", default=None, help="32-bit random seed for C++ DV simulation.")
    parser.add_argument("--timeout", type=int, default=30, help="Simulation timeout in seconds (default: 30).")
    parser.add_argument("--vcd-out", default=None, help="Copy generated .vcd waveform to this path.")
    vcd_group = parser.add_mutually_exclusive_group()
    vcd_group.add_argument(
        "--trace",
        "--vcd",
        dest="vcd",
        action="store_true",
        default=True,
        help="Enable VCD waveform generation (default: enabled).",
    )
    vcd_group.add_argument(
        "--no-trace",
        "--no-vcd",
        dest="vcd",
        action="store_false",
        help="Disable VCD waveform generation.",
    )
    parser.add_argument("-o", "--output", default=None, help="Output path forwarded to `scaffold`.")
    parser.add_argument("-f", "--force", action="store_true", help="Overwrite existing file in `scaffold`.")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    project_root = find_project_root()
    setup_environment(project_root)

    args = build_parser().parse_args(argv)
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

    # Resolve run target (`run <ModOrFile>`, `<Mod>`, or `<File.sv>`)
    raw_target = extra[0] if target == "run" else target
    if target == "run" and not extra:
        print_error("`./flow.py verilator run` requires a module name or `.sv` testbench path.")
        return 1

    by_module, by_source = load_doc_index(project_root)

    # Check if raw_target is a `.sv`/`.v` file
    sv_path = resolve_sv_path(project_root, raw_target)
    if sv_path is not None:
        rel_sv = sv_path.relative_to(project_root).as_posix() if sv_path.is_relative_to(project_root) else ""
        is_tb = sv_path.stem.endswith("_tb") or "Testbenches/" in rel_sv
        if is_tb:
            return run_sv_testbench(
                project_root=project_root,
                tb_path=sv_path,
                top_override=args.top,
                enable_vcd=args.vcd,
                vcd_out=args.vcd_out,
                timeout=args.timeout,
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

    dv_cmd = ["run", mod_name, "--timeout", str(args.timeout)]
    if args.tb:
        dv_cmd.extend(["--tb", args.tb])
    if args.seed is not None:
        dv_cmd.extend(["--seed", str(args.seed)])
    if args.vcd:
        dv_cmd.append("--trace")
    if args.vcd_out:
        dv_cmd.extend(["--vcd-out", args.vcd_out])
    return run_dv_manager(project_root, dv_cmd)


if __name__ == "__main__":
    sys.exit(main())
