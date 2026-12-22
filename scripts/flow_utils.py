#!/usr/bin/env python3
"""
flow_utils.py - Shared Utilities for RISC-V SoC ASIC Automation Tools
Handles project root detection, environment variable configuration, .gitignore
validation, terminal formatting, and Yosys synthesis metric parsing.

================================================================================
USAGE & MODULE FUNCTIONS
================================================================================
This module is imported by automation scripts in `scripts/` (such as `run_librelane.py`):

  from flow_utils import (
      find_project_root,
      setup_environment,
      ensure_gitignore,
      parse_synthesis_stats,
  )

Key Functions & Arguments:
  - find_project_root(start_dir: Optional[Path] = None) -> Path
      Locates the root directory of `RISCV_SoC_Project` starting from `start_dir`
      (or current working directory if omitted).

  - setup_environment(project_root: Optional[Path] = None) -> Dict[str, str]
      Configures PATH, PDK_ROOT, OPENRAM_HOME, OPENRAM_TECH, and PYTHONPATH
      required by LibreLane, Yosys, and OpenRAM, returning the env dictionary.

  - ensure_gitignore(project_root: Path) -> bool
      Ensures `LibreLane/**/test_run/` and `OpenRAM/**/test_run/` are present
      in `<project_root>/.gitignore` so test runs are never committed to git.

  - parse_synthesis_stats(stat_json_path: Path) -> Optional[Dict[str, Any]]
      Reads Yosys `stat.json` report and extracts cell count, chip area (µm²),
      wire count, port count, and cell breakdown.
================================================================================
"""

import os
import sys
import json
import shutil
import subprocess
from pathlib import Path
from typing import Dict, Optional, Any

# ANSI Color Codes for pretty terminal output
BOLD = "\033[1m"
GREEN = "\033[32m"
CYAN = "\033[36m"
YELLOW = "\033[33m"
RED = "\033[31m"
DIM = "\033[2m"
RESET = "\033[0m"


def print_banner(title: str, subtitle: Optional[str] = None):
    width = 70
    print(f"\n{CYAN}{'=' * width}{RESET}")
    print(f"{BOLD}{CYAN} {title.center(width - 2)} {RESET}")
    if subtitle:
        print(f"{DIM} {subtitle.center(width - 2)} {RESET}")
    print(f"{CYAN}{'=' * width}{RESET}\n")


def print_info(label: str, value: Any):
    print(f"  {BOLD}{label:<22}:{RESET} {value}")


def print_success(msg: str):
    print(f"\n{BOLD}{GREEN}✔ {msg}{RESET}\n")


def print_warning(msg: str):
    print(f"\n{BOLD}{YELLOW}⚠ {msg}{RESET}\n")


def print_error(msg: str):
    print(f"\n{BOLD}{RED}✖ {msg}{RESET}\n")


def find_project_root(start_dir: Optional[Path] = None) -> Path:
    """Finds the repository root directory containing `rtl/`."""
    if start_dir is None:
        start_dir = Path.cwd()

    curr = start_dir.resolve()

    # Search upward from start_dir for the repository root
    for parent in [curr] + list(curr.parents):
        if (parent / "rtl").is_dir() and (
            (parent / "flow.py").is_file()
            or (parent / ".git").exists()
            or (parent / "env.sh").is_file()
        ):
            return parent

    # Fall back to the directory containing scripts/ (the repository root)
    repo_root = Path(__file__).resolve().parent.parent
    if (repo_root / "rtl").is_dir():
        return repo_root

    return curr


def _source_env_sh(env_sh: Path, base_env: Dict[str, str]) -> Dict[str, str]:
    """Source repo env.sh in a quiet subshell and return merged environment variables."""
    if not env_sh.is_file():
        return base_env

    bash_bin = shutil.which("bash") or "/bin/bash"
    if not Path(bash_bin).exists():
        return base_env

    try:
        res = subprocess.run(
            [bash_bin, "-c", 'source "$1" >/dev/null 2>&1 || true; env -0', "_", str(env_sh)],
            cwd=str(env_sh.parent),
            env=base_env,
            capture_output=True,
            check=False,
        )
    except OSError:
        return base_env

    if res.returncode != 0 or not res.stdout:
        return base_env

    merged = base_env.copy()
    for entry in res.stdout.split(b"\x00"):
        if not entry or b"=" not in entry:
            continue
        key_b, val_b = entry.split(b"=", 1)
        key = key_b.decode("utf-8", errors="surrogateescape")
        if key in ("PWD", "OLDPWD", "SHLVL", "_"):
            continue
        merged[key] = val_b.decode("utf-8", errors="surrogateescape")
    return merged


def setup_environment(
    project_root: Optional[Path] = None,
    include_openram_pythonpath: bool = False,
) -> Dict[str, str]:
    """Loads repo env.sh (if present) and enforces tool PATH/PYTHONPATH order."""
    if project_root is None:
        project_root = find_project_root()

    env = _source_env_sh(project_root / "env.sh", os.environ.copy())
    home = Path.home()

    # Sync any variables loaded from env.sh (Nix, PDK_ROOT, OPENRAM_*, etc.) into os.environ
    for key, val in env.items():
        os.environ[key] = val

    # cocotb Virtual Environment (used exclusively by run_cocotb.py; scrub if auto-activated in shell)
    cocotb_venv = env.get("COCOTB_VENV", str(project_root / ".venv-cocotb"))
    env["COCOTB_VENV"] = cocotb_venv
    os.environ["COCOTB_VENV"] = cocotb_venv

    cocotb_venv_resolved = str(Path(cocotb_venv).resolve())
    cocotb_bin_resolved = str((Path(cocotb_venv) / "bin").resolve())
    active_venv = env.get("VIRTUAL_ENV", "")
    if active_venv and str(Path(active_venv).resolve()) == cocotb_venv_resolved:
        env.pop("VIRTUAL_ENV", None)
        os.environ.pop("VIRTUAL_ENV", None)
        env.pop("VIRTUAL_ENV_PROMPT", None)
        os.environ.pop("VIRTUAL_ENV_PROMPT", None)

    # Prepend required binary paths to PATH (Nix EDA profile & /usr/local ahead of ~/.local and /usr)
    # and strip .venv-cocotb/bin so it never shadows system/Nix python3 or EDA tools.
    bin_paths = [
        str(home / ".nix-profile/bin"),
        "/nix/var/nix/profiles/default/bin",
        str(home / ".local/bin"),
        "/usr/local/bin",
        "/usr/bin",
    ]
    current_path = env.get("PATH", "")
    path_parts = [
        p for p in current_path.split(":")
        if p and p not in bin_paths and str(Path(p).resolve()) != cocotb_bin_resolved
    ]
    path_parts = bin_paths + path_parts
    current_path = ":".join(path_parts)
    env["PATH"] = current_path
    os.environ["PATH"] = current_path

    # PDK Root
    pdk_root = env.get("PDK_ROOT", str(home / "pdk"))
    env["PDK_ROOT"] = pdk_root
    os.environ["PDK_ROOT"] = pdk_root

    # OpenRAM Paths
    openram_home = env.get("OPENRAM_HOME", str(home / ".openram/compiler"))
    openram_tech = env.get("OPENRAM_TECH", str(home / ".openram/technology"))
    env["OPENRAM_HOME"] = openram_home
    env["OPENRAM_TECH"] = openram_tech
    os.environ["OPENRAM_HOME"] = openram_home
    os.environ["OPENRAM_TECH"] = openram_tech

    # Python Path (keep user site-packages out of PYTHONPATH so stdlib is never shadowed)
    python_paths = [str(project_root)]
    if include_openram_pythonpath:
        python_paths = [
            openram_home,
            str(project_root),
        ]
    curr_pythonpath = env.get("PYTHONPATH", "")
    py_parts = [p for p in curr_pythonpath.split(":") if p]
    for p in reversed(python_paths):
        if p not in py_parts:
            py_parts.insert(0, p)
        if p not in sys.path:
            sys.path.insert(0, p)
    curr_pythonpath = ":".join(py_parts)
    env["PYTHONPATH"] = curr_pythonpath
    os.environ["PYTHONPATH"] = curr_pythonpath

    return env


def ensure_gitignore(project_root: Path) -> bool:
    """Ensures test_run entries for LibreLane and OpenRAM are present in .gitignore."""
    gitignore_file = project_root / ".gitignore"
    required_entries = [
        "LibreLane/**/test_run/",
        "OpenRAM/**/test_run/",
    ]

    if gitignore_file.exists():
        content = gitignore_file.read_text(encoding="utf-8")
        lines = [line.strip() for line in content.splitlines()]
    else:
        content = ""
        lines = []

    missing = [entry for entry in required_entries if entry not in lines]
    if not missing:
        return False

    with open(gitignore_file, "a", encoding="utf-8") as f:
        if content and not content.endswith("\n"):
            f.write("\n")
        f.write("\n# EDA automated test run artifacts (ignored by git)\n")
        for entry in missing:
            f.write(f"{entry}\n")
    return True


def parse_synthesis_stats(stat_json_path: Path) -> Optional[Dict[str, Any]]:
    """Parses Yosys stat.json for synthesis metrics."""
    if not stat_json_path.is_file():
        return None

    try:
        data = json.loads(stat_json_path.read_text(encoding="utf-8"))
        design = data.get("design", {})
        if not design and "modules" in data:
            first_key = next(iter(data["modules"]))
            design = data["modules"][first_key]

        return {
            "num_cells": design.get("num_cells", 0),
            "area_um2": design.get("area", 0.0),
            "num_wires": design.get("num_wires", 0),
            "num_ports": design.get("num_ports", 0),
            "cells_by_type": design.get("num_cells_by_type", {}),
        }
    except Exception:
        return None
