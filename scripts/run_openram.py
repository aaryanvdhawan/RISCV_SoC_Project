#!/usr/bin/env python3
"""
run_openram.py - Automated OpenRAM Sky130 SRAM Macro Compiler Runner
Compiles custom Sky130 SRAM macros from OpenRAM/configs/*.py inside OpenRAM's
Nix devShell, routing outputs to git-ignored test_run/ or tracked run/ directories.

================================================================================
EXAMPLE CLI USAGE
================================================================================
  # List available macro configs in OpenRAM/configs/:
  ./flow.py openram --list

  # Compile L1I (32x128) macro as a git-ignored test run:
  ./flow.py openram OpenRAM/configs/l1i_sram_32x128.py --test

  # Compile L1D (64x128 with 8-bit byte write mask) macro as a test run:
  ./flow.py openram OpenRAM/configs/l1d_sram_64x128.py --test

  # Dry-run to inspect the resolved output directory & Nix command:
  ./flow.py openram OpenRAM/configs/l1i_sram_32x128.py --test --dry-run
================================================================================
"""

import re
import sys
import ast
import shutil
import argparse
import subprocess
from pathlib import Path
from typing import Dict, Any, List, Optional

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from flow_utils import (
    find_project_root,
    setup_environment,
    ensure_gitignore,
    print_banner,
    print_info,
    print_success,
    print_warning,
    print_error,
    BOLD,
    CYAN,
    GREEN,
    YELLOW,
    RED,
    DIM,
    RESET,
)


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


def parse_lef_size(lef_path: Path) -> Optional[tuple]:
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
    print_banner("Available OpenRAM Macro Configs", f"Directory: {configs_dir}")
    if not configs_dir.is_dir():
        print_warning("No OpenRAM/configs/ directory found yet.")
        return 0
    files = sorted(configs_dir.glob("*.py"))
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
        rel = f.relative_to(project_root)
        print(f"  {BOLD}{rel}{RESET}  ->  {CYAN}{name}{RESET} ({ws}b x {nw}{mask_str})")
    print()
    return 0


def run_openram(
    config_arg: str,
    is_test: Optional[bool] = None,
    out_dir_override: Optional[str] = None,
    dry_run: bool = False,
    extra_args: Optional[List[str]] = None,
) -> int:
    project_root = find_project_root()
    env = setup_environment(project_root, include_openram_pythonpath=True)

    print_banner("OpenRAM Sky130 SRAM Macro Runner", f"Project Root: {project_root}")

    try:
        config_path = resolve_config(config_arg, project_root)
    except FileNotFoundError as e:
        print_error(str(e))
        return 1

    meta = parse_config_metadata(config_path)
    macro_name = str(meta.get("output_name", config_path.stem))
    word_size = meta.get("word_size", "?")
    num_words = meta.get("num_words", "?")
    write_size = meta.get("write_size")

    if is_test is None:
        is_test = prompt_test_run() if sys.stdin.isatty() else True

    if out_dir_override:
        out_dir = Path(out_dir_override).resolve()
    else:
        folder = "test_run" if is_test else "run"
        out_dir = (project_root / "OpenRAM" / macro_name / folder).resolve()

    out_dir.mkdir(parents=True, exist_ok=True)
    ensure_gitignore(project_root)

    openram_home = Path(env.get("OPENRAM_HOME", str(Path.home() / ".openram/compiler"))).resolve()
    openram_root = openram_home.parent
    sram_compiler = openram_root / "sram_compiler.py"

    nix_bin = shutil.which("nix", path=env.get("PATH"))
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
    cmd.append(str(config_path))

    rel_cfg = config_path.relative_to(project_root) if config_path.is_relative_to(project_root) else config_path
    rel_out = out_dir.relative_to(project_root) if out_dir.is_relative_to(project_root) else out_dir

    print_info("Macro Cell Name", f"{BOLD}{macro_name}{RESET}")
    print_info("Geometry", f"{word_size}-bit x {num_words} words" + (f" (byte mask: write_size={write_size})" if write_size else ""))
    print_info(
        "Run Classification",
        f"{BOLD}{GREEN}TEST RUN (Ignored by git: OpenRAM/**/test_run/){RESET}"
        if is_test
        else f"{BOLD}{YELLOW}PRODUCTION RUN (Tracked by git){RESET}",
    )
    print_info("Config File", f"{rel_cfg}")
    print_info("Output Directory", f"{rel_out}")
    print_info("OpenRAM Compiler", f"{sram_compiler}")
    print()

    if dry_run:
        print(f"{DIM}Command: {' '.join(cmd)}{RESET}\n")
        print_success("Dry run complete. No OpenRAM compilation executed.")
        return 0

    if not sram_compiler.is_file():
        print_error(f"OpenRAM compiler not found at '{sram_compiler}'. Verify ./env.sh / OPENRAM_HOME.")
        return 1

    print(f"{DIM}Executing: {' '.join(cmd)} (cwd={openram_root}){RESET}\n")
    try:
        proc = subprocess.run(cmd, cwd=str(openram_root), env=env)
        ret = proc.returncode
    except KeyboardInterrupt:
        print("\nOpenRAM compilation interrupted by user.")
        return 130
    except Exception as e:
        print_error(f"Failed to execute OpenRAM: {e}")
        return 1

    if ret != 0:
        print_error(f"OpenRAM failed with return code {ret}.")
        log_file = out_dir / f"{macro_name}.log"
        if log_file.is_file():
            print_info("OpenRAM Log", f"{log_file}")
        return ret

    print_success(f"OpenRAM macro '{macro_name}' compiled successfully!")

    lef_file = out_dir / f"{macro_name}.lef"
    gds_file = out_dir / f"{macro_name}.gds"
    v_file = out_dir / f"{macro_name}.v"
    lib_files = sorted(out_dir.glob(f"{macro_name}*.lib"))

    print(f"{BOLD}{CYAN}--- Generated Macro Views & Dimensions ---{RESET}")
    for label, fpath in (("Verilog Model", v_file), ("LEF Abstract", lef_file), ("GDSII Layout", gds_file)):
        if fpath.is_file():
            print_info(label, f"{fpath.relative_to(project_root) if fpath.is_relative_to(project_root) else fpath}")
    if lib_files:
        lf = lib_files[0]
        print_info("Liberty Timing", f"{lf.relative_to(project_root) if lf.is_relative_to(project_root) else lf}")

    dims = parse_lef_size(lef_file)
    if dims:
        w, h = dims
        area = w * h
        print_info("Physical Size", f"{BOLD}{w:.2f} µm x {h:.2f} µm{RESET}")
        print_info("Macro Area", f"{BOLD}{area:,.2f} µm² ({area/1e6:.4f} mm²){RESET}")
    print()
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Automated OpenRAM Sky130 SRAM Macro Compiler Runner.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("config", nargs="?", help="Path to OpenRAM .py config (or shorthand like 'l1i', 'l1d').")
    parser.add_argument("--list", action="store_true", help="List available configs in OpenRAM/configs/.")

    test_group = parser.add_mutually_exclusive_group()
    test_group.add_argument("--test", "--test-run", dest="is_test", action="store_true", default=None,
                            help="Output to OpenRAM/<macro>/test_run/ (ignored by git).")
    test_group.add_argument("--no-test", "--prod", "--production", dest="is_prod", action="store_true", default=None,
                            help="Output to OpenRAM/<macro>/run/ (tracked by git).")

    parser.add_argument("-p", "--out-dir", dest="out_dir", help="Override output directory path.")
    parser.add_argument("--dry-run", action="store_true", help="Print resolved paths & command without running OpenRAM.")

    args, unknown = parser.parse_known_args()
    project_root = find_project_root()

    if args.list:
        sys.exit(list_configs(project_root))

    if not args.config:
        parser.print_help()
        print_error("Specify an OpenRAM config file (or use --list).")
        sys.exit(1)

    is_test = True if args.is_test else (False if args.is_prod else None)
    extra_args = [a for a in unknown if a != "--"]

    ret = run_openram(
        config_arg=args.config,
        is_test=is_test,
        out_dir_override=args.out_dir,
        dry_run=args.dry_run,
        extra_args=extra_args,
    )
    sys.exit(ret)


if __name__ == "__main__":
    main()
