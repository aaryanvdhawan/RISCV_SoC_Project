#!/usr/bin/env python3
"""
run_librelane.py - Automated LibreLane ASIC Flow Runner for RISC-V SoC Project
Requires explicitly specifying the Verilog module file(s), automatically sets up an isolated
run directory (categorized as a git-ignored test_run or a tracked production run matching .gitignore),
prompts for synthesis vs full flow (if not flagged), and executes LibreLane without guessing.

================================================================================
CLI ARGUMENTS & DESCRIPTIONS
================================================================================
Positional / File Arguments:
  files                        Path(s) to one or more Verilog/SystemVerilog (.sv/.v) files.
  -f, --file <PATH>            Primary Verilog file path (alternative to positional arg).
  -m, --module, --top <NAME>   Explicit top-level design/module name (defaults to primary
                               file stem, e.g., ALU.sv -> ALU).

Run Classification (Mutually Exclusive):
  --test, --test-run           Test run: outputs to LibreLane/<module>/test_run/
                               (ignored by git via .gitignore).
  --no-test, --prod,           Production run: outputs to LibreLane/<module>/run/
  --production                 (tracked by git for committing final signoff views).
                               *If omitted, prompts interactively in terminal.*

Flow Mode Selection (Mutually Exclusive):
  --synth, --synthesis         Run synthesis only (stops after Yosys.Synthesis).
  --full, --entire             Run the full RTL-to-GDSII ASIC implementation flow
                               (Synthesis, Floorplan, Placement, CTS, Routing, DRC/LVS).
                               *If omitted, prompts interactively in terminal.*

Clock Configuration (Mutually Exclusive):
  --clock, --clock-port <PORT> Specify the clock port name (e.g., --clock clk).
  --no-clock                   Specify that the design is purely combinational (CLOCK_PORT: null).
                               *If omitted, prompts interactively in terminal.*
  --clock-period <FLOAT>       Target clock period in nanoseconds (default: 10.0 ns / 100 MHz).

Physical Implementation Tuning:
  --core-util <INT>            Floorplan core utilization percentage, FP_CORE_UTIL (default: 40).
  --density <FLOAT>            Placement target density, PL_TARGET_DENSITY (default: 0.50).

Directory, Tagging & Execution Control:
  --run-dir <PATH>             Override the target working directory path completely.
  --tag <TAG_NAME>             Custom run tag passed to LibreLane (--run-tag <TAG_NAME>).
  --dry-run                    Generate the run directory and config.yaml without running LibreLane.
  -- <EXTRA_ARGS...>           Any arguments after '--' are forwarded verbatim to librelane.

================================================================================
EXAMPLE CLI USAGE
================================================================================
1. Interactive Mode (prompts for Test/Prod, Clock port, and Synthesis/Full flow):
   ./scripts/run_librelane.py rtl/Execute/ALU.sv

2. Combinational Module - Test Run & Synthesis Only (git-ignored):
   ./scripts/run_librelane.py rtl/Execute/ALU.sv --test --synth --no-clock

3. Sequential Module - Test Run & Synthesis Only with 10ns Clock:
   ./scripts/run_librelane.py rtl/Decode/RegFile.sv --test --synth --clock clk

4. Sequential Module - Production Run & Full RTL-to-GDSII Flow (tracked by git):
   ./scripts/run_librelane.py rtl/Decode/RegFile.sv --prod --full --clock clk --clock-period 8.0

5. Multi-File Module (Explicit Top Module + Submodule Dependencies):
   ./scripts/run_librelane.py rtl/Execute/RV32M.sv rtl/Execute/SRT_Radix4_Divider.sv \
       -m RV32M --test --synth --clock clk

6. Custom Floorplan Utilization & Density with Run Tag:
   ./scripts/run_librelane.py rtl/Execute/FPU.sv --test --full --clock clk \
       --core-util 50 --density 0.60 --tag fpu_opt_v1

7. Dry Run (inspect generated config.yaml without launching LibreLane):
   ./scripts/run_librelane.py rtl/Decode/ControlUnit.sv --test --synth --no-clock --dry-run
================================================================================
"""

import os
import re
import sys
import json
import yaml
import shutil
import argparse
import subprocess
from pathlib import Path
from typing import List, Optional, Dict, Any, Set, Tuple

# Add scripts directory to path to import flow_utils
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from flow_utils import (
    find_project_root,
    setup_environment,
    ensure_gitignore,
    parse_synthesis_stats,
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
from batch_ui import (
    BatchConfig,
    BatchJob,
    BatchRunner,
    print_failure_report,
    rel_path_str,
    tail_log_lines,
)

RE_STEP_DIR = re.compile(r"^(\d+)-(.+)$")


def detect_librelane_step(work_dir: Optional[Path], run_tag: Optional[str] = None) -> str:
    """Inspect runs/<tag>/ step folders (fast, non-intrusive) to find current LibreLane stage."""
    if not work_dir:
        return "starting"
    runs_dir = work_dir / "runs"
    if not runs_dir.is_dir():
        return "starting"

    run_dir: Optional[Path] = None
    if run_tag and (runs_dir / run_tag).is_dir():
        run_dir = runs_dir / run_tag
    else:
        cands = [d for d in runs_dir.iterdir() if d.is_dir()]
        if cands:
            run_dir = max(cands, key=lambda d: d.stat().st_mtime)

    if not run_dir:
        return "starting"

    best_num = -1
    best_name = "init"
    for child in run_dir.iterdir():
        if not child.is_dir():
            continue
        m = RE_STEP_DIR.match(child.name)
        if m:
            num = int(m.group(1))
            if num > best_num:
                best_num = num
                best_name = child.name
    return best_name


def prompt_test_run() -> bool:
    """Interactively prompts whether this is a test run (git-ignored) or production run."""
    print(f"\n{BOLD}{CYAN}Select Run Type:{RESET}")
    print(f"  [{BOLD}Y{RESET}] {BOLD}Test Run{RESET}       (Outputs to 'LibreLane/<module>/test_run/', {GREEN}ignored by git{RESET})")
    print(f"  [{BOLD}n{RESET}] {BOLD}Production Run{RESET} (Outputs to 'LibreLane/<module>/run/', {YELLOW}tracked by git{RESET})")

    while True:
        try:
            choice = input(f"\nIs this a test run? [{BOLD}Y{RESET}/n] (default: Y): ").strip().lower()
            if choice in ("", "y", "yes", "true", "1"):
                return True
            elif choice in ("n", "no", "false", "0", "prod"):
                return False
            else:
                print(f"{YELLOW}Please enter 'y' for test run or 'n' for production run.{RESET}")
        except (KeyboardInterrupt, EOFError):
            print("\nAborted by user.")
            sys.exit(1)


def prompt_flow_mode() -> str:
    """Interactively prompts the user to select between synthesis, synth+STA, mid-PnR, or entire flow."""
    print(f"\n{BOLD}{CYAN}Select LibreLane Flow:{RESET}")
    print(f"  [{BOLD}1{RESET}] {BOLD}Synthesis only{RESET}      (Fast RTL -> Gate-level Netlist via Yosys)")
    print(f"  [{BOLD}2{RESET}] {BOLD}Synth + Pre-PnR STA{RESET} (Synthesis + OpenSTA timing / Fmax estimate)")
    print(f"  [{BOLD}3{RESET}] {BOLD}Mid-PnR Buffered{RESET}    (Stops at OpenROAD.STAMidPNR-1 post-RepairDesign + CTS)")
    print(f"  [{BOLD}4{RESET}] {BOLD}Entire flow{RESET}         (Full RTL -> Floorplan -> Placement -> CTS -> Route -> GDSII)")

    while True:
        try:
            choice = input(f"\nEnter choice [{BOLD}1{RESET}/2/3/4] (default: 1): ").strip().lower()
            if choice in ("", "1", "s", "synth", "synthesis"):
                return "synthesis"
            elif choice in ("2", "sta", "timing"):
                return "sta"
            elif choice in ("3", "mid", "mid-pnr", "mid_pnr", "midpnr"):
                return "mid_pnr"
            elif choice in ("4", "f", "full", "entire"):
                return "entire"
            else:
                print(f"{YELLOW}Invalid selection. Please enter 1 (synth), 2 (STA), 3 (mid-PnR), or 4 (entire flow).{RESET}")
        except (KeyboardInterrupt, EOFError):
            print("\nAborted by user.")
            sys.exit(1)


def strip_sv_comments(text: str) -> str:
    """Removes SystemVerilog // line comments and /* ... */ block comments."""
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = re.sub(r"//[^\n]*", " ", text)
    return text


def index_rtl_units(project_root: Path) -> Tuple[Dict[str, Path], Dict[str, str]]:
    """
    Scans rtl/**/*.{sv,v} and returns:
      - unit_to_file: maps module/interface/package name -> resolved Path
      - unit_to_kind: maps unit name -> 'module' | 'interface' | 'package'
    """
    rtl_root = project_root / "rtl"
    unit_to_file: Dict[str, Path] = {}
    unit_to_kind: Dict[str, str] = {}
    if not rtl_root.is_dir():
        return unit_to_file, unit_to_kind

    decl_re = re.compile(
        r"\b(module|interface|package)\s+(?:automatic\s+|static\s+)?([A-Za-z_]\w*)\b"
    )
    for ext in ("*.sv", "*.v"):
        for path in sorted(rtl_root.rglob(ext)):
            try:
                src = strip_sv_comments(path.read_text(encoding="utf-8", errors="ignore"))
            except OSError:
                continue
            for kind, name in decl_re.findall(src):
                if name not in unit_to_file:
                    unit_to_file[name] = path.resolve()
                    unit_to_kind[name] = kind
    return unit_to_file, unit_to_kind


def resolve_rtl_hierarchy(
    seed_files: List[Path],
    project_root: Path,
    excludes: Optional[List[str]] = None,
    blackbox_modules: Optional[Set[str]] = None,
) -> List[Path]:
    """
    Recursively discovers all packages, interfaces, and submodules referenced by seed_files
    under rtl/ and returns a deduplicated, dependency-ordered list (packages first, leaf
    dependencies before parents, top module last).
    Any module listed in `blackbox_modules` is excluded along with its exclusive subtree
    (its hardened `final/vh/<Mod>.vh` blackbox header is injected separately).
    """
    unit_to_file, unit_to_kind = index_rtl_units(project_root)
    exclude_patterns = excludes or []
    bb_mods = set(blackbox_modules or ())
    bb_files = {unit_to_file[m] for m in bb_mods if m in unit_to_file}

    def is_excluded(p: Path) -> bool:
        if p in bb_files:
            return True
        return any(pat in str(p) or pat in p.name for pat in exclude_patterns)

    # Pre-compile instantiation/reference patterns against known RTL unit names
    all_units = set(unit_to_file.keys())
    pkg_units = {u for u, k in unit_to_kind.items() if k == "package"}
    non_pkg_units = all_units - pkg_units

    import_re = re.compile(r"\bimport\s+([A-Za-z_]\w*)::")
    scope_re = re.compile(r"\b([A-Za-z_]\w*)::")
    # Matches module/interface instantiations (with optional #(...) params) or interface port types (axi4_if.master)
    ident_re = re.compile(r"\b([A-Za-z_]\w*)\b")

    file_deps_cache: Dict[Path, Tuple[List[Path], List[Path]]] = {}

    def get_file_deps(f_path: Path) -> Tuple[List[Path], List[Path]]:
        if f_path in file_deps_cache:
            return file_deps_cache[f_path]
        try:
            src = strip_sv_comments(f_path.read_text(encoding="utf-8", errors="ignore"))
        except OSError:
            file_deps_cache[f_path] = ([], [])
            return ([], [])

        pkg_deps: List[Path] = []
        mod_deps: List[Path] = []

        # 1. Packages via `import pkg::` or `pkg::sym`
        for pkg_name in import_re.findall(src) + scope_re.findall(src):
            if pkg_name in pkg_units:
                dep_p = unit_to_file[pkg_name]
                if dep_p != f_path and not is_excluded(dep_p) and dep_p not in pkg_deps:
                    pkg_deps.append(dep_p)

        # 2. Submodules and interfaces referenced in this file
        # Find units declared inside this same file so we don't self-match
        local_decl = set(
            re.findall(
                r"\b(?:module|interface|package)\s+(?:automatic\s+|static\s+)?([A-Za-z_]\w*)\b",
                src,
            )
        )
        candidate_names = (set(ident_re.findall(src)) & non_pkg_units) - local_decl
        for uname in sorted(candidate_names):
            if uname in bb_mods:
                continue
            # Confirm actual instantiation `uname #(...) inst (` or `uname inst (` or interface port `uname.modport`
            inst_pat = re.compile(
                rf"\b{re.escape(uname)}\s*(?:#\s*\(|[A-Za-z_]\w*\s*(?:\[[^\]]*\]\s*)?\(|\.\s*[A-Za-z_]\w*\b)"
            )
            if inst_pat.search(src):
                dep_p = unit_to_file[uname]
                if dep_p != f_path and not is_excluded(dep_p) and dep_p not in mod_deps:
                    mod_deps.append(dep_p)

        file_deps_cache[f_path] = (pkg_deps, mod_deps)
        return (pkg_deps, mod_deps)

    ordered_pkgs: List[Path] = []
    ordered_mods: List[Path] = []
    visited: Set[Path] = set()

    def dfs(f_path: Path) -> None:
        if f_path in visited:
            return
        visited.add(f_path)
        pkg_deps, mod_deps = get_file_deps(f_path)
        for p in pkg_deps:
            dfs(p)
        for m in mod_deps:
            dfs(m)
        # Check whether this file defines a package
        is_pkg_file = any(unit_to_file.get(pk) == f_path for pk in pkg_units)
        if is_pkg_file:
            if f_path not in ordered_pkgs:
                ordered_pkgs.append(f_path)
        else:
            if f_path not in ordered_mods:
                ordered_mods.append(f_path)

    for sf in seed_files:
        dfs(sf.resolve())

    return ordered_pkgs + ordered_mods


def prompt_clock_port() -> Optional[str]:
    """Interactively prompts the user for the clock port name."""
    try:
        clk = input(f"Enter clock port name (press Enter for combinational / no clock): ").strip()
        return clk if clk else None
    except (KeyboardInterrupt, EOFError):
        print("\nAborted by user.")
        sys.exit(1)


def resolve_file_or_module(
    spec_str: str,
    project_root: Path,
    unit_to_file: Optional[Dict[str, Path]] = None,
) -> Tuple[Path, Optional[str]]:
    """
    Resolves either a Verilog/SystemVerilog file path OR a bare module name (e.g. 'FPU').
    Returns (resolved_path, inferred_module_name_or_None).
    """
    p = Path(spec_str)
    if p.is_file():
        return p.resolve(), None

    p_proj = project_root / spec_str
    if p_proj.is_file():
        return p_proj.resolve(), None

    p_rtl = project_root / "rtl" / spec_str
    if p_rtl.is_file():
        return p_rtl.resolve(), None

    # Try resolving as a bare module/unit name in rtl/
    if unit_to_file is None:
        unit_to_file, _ = index_rtl_units(project_root)
    if spec_str in unit_to_file:
        return unit_to_file[spec_str], spec_str

    raise FileNotFoundError(
        f"Verilog file or RTL module not found: '{spec_str}'"
    )


def parse_filelist(filelist_path: Path, excludes: Optional[List[str]] = None) -> List[Path]:
    """Reads a .f RTL filelist (relative to the filelist's directory), skipping comments and excluded patterns."""
    if not filelist_path.is_file():
        raise FileNotFoundError(f"Filelist not found: '{filelist_path}'")

    base_dir = filelist_path.resolve().parent
    exclude_patterns = excludes or []
    result: List[Path] = []
    for raw_line in filelist_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("//") or line.startswith("#") or line.startswith("-"):
            continue
        candidate = Path(line)
        if not candidate.is_absolute():
            candidate = (base_dir / candidate).resolve()
        else:
            candidate = candidate.resolve()
        if any(pat in str(candidate) or pat in candidate.name for pat in exclude_patterns):
            continue
        if not candidate.is_file():
            raise FileNotFoundError(f"File from filelist '{filelist_path}' not found: '{candidate}'")
        if candidate not in result:
            result.append(candidate)
    return result


def parse_sta_metrics(state_json_path: Path, clock_period: float) -> Optional[Dict[str, Any]]:
    """Extracts TT and SS setup timing metrics from LibreLane's OpenROAD.STAPrePNR state_out.json."""
    if not state_json_path.is_file():
        return None
    try:
        data = json.loads(state_json_path.read_text(encoding="utf-8"))
        metrics = data.get("metrics", {})
        out: Dict[str, Any] = {}
        for tag, corner in (("tt", "nom_tt_025C_1v80"), ("ss", "nom_ss_100C_1v60")):
            ws = metrics.get(f"timing__setup__ws__corner:{corner}")
            r2r = metrics.get(f"timing__setup_r2r__ws__corner:{corner}")
            tns = metrics.get(f"timing__setup__tns__corner:{corner}")
            vios = metrics.get(f"timing__setup_vio__count__corner:{corner}")
            if ws is not None:
                entry: Dict[str, Any] = {"ws": ws, "tns": tns, "vios": vios}
                eff_slack = r2r if (isinstance(r2r, (int, float)) and abs(r2r) < 1e9) else ws
                entry["r2r_ws"] = r2r if (isinstance(r2r, (int, float)) and abs(r2r) < 1e9) else None
                min_period = clock_period - eff_slack
                entry["fmax_mhz"] = (1000.0 / min_period) if min_period > 0 else None
                out[tag] = entry
        return out if out else None
    except Exception:
        return None


def _lef_has_power_pin_shapes(lef_path: Path) -> bool:
    """Returns True if the macro LEF defines physical RECT/POLYGON shapes inside PIN vccd1."""
    try:
        text = lef_path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return False
    m = re.search(r"\bPIN\s+vccd1\b(.*?)\bEND\s+vccd1\b", text, flags=re.S)
    if not m:
        return False
    return bool(re.search(r"\b(RECT|POLYGON)\b", m.group(1)))


def _default_sram_floorplan(
    design_name: str,
) -> Tuple[Optional[List[float]], Dict[str, Dict[str, Dict[str, Any]]]]:
    """Returns default (DIE_AREA, {macro_name: {inst_name: {location, orientation}}}) for known SRAM designs.

    Macro LEF sizes:
      - sky130_sram_512b_1rw_32x128   : 312.885 x 204.835 um
      - sky130_sram_1kbyte_1rw_64x128 : 541.880 x 324.815 um
      - sky130_sram_704b_1rw_88x64    : 675.420 x 244.675 um
    """
    if design_name in ("BranchPredictor", "BranchPredictor_PD"):
        # Phase 5.5 SMT SRAM-backed BTB + perimeter ring_met5: 1050 x 850 um
        return (
            [0.0, 0.0, 1050.0, 850.0],
            {
                "sky130_sram_896b_1rw_112x64": {
                    "gen_btb_sram.u_btb_sram.u_sram_macro": {"location": [100.0, 70.0], "orientation": "N"},
                }
            },
        )
    if design_name in ("L1I_Cache", "L1I_Cache_PD"):
        # Phase 4A 4 KB 128-bit VIPT L1I: 4x 1KB (64x128) data macros (541.88 x 324.82 um each)
        return (
            [0.0, 0.0, 1260.0, 1020.0],
            {
                "sky130_sram_1kbyte_1rw_64x128": {
                    "gen_way[0].u_data_sram_lo.u_sram_macro": {"location": [40.0, 40.0], "orientation": "N"},
                    "gen_way[0].u_data_sram_hi.u_sram_macro": {"location": [670.0, 40.0], "orientation": "N"},
                    "gen_way[1].u_data_sram_lo.u_sram_macro": {"location": [40.0, 640.0], "orientation": "N"},
                    "gen_way[1].u_data_sram_hi.u_sram_macro": {"location": [670.0, 640.0], "orientation": "N"},
                }
            },
        )
    if design_name in ("L1D_Cache_64", "L1D_Cache_64_PD"):
        return (
            [0.0, 0.0, 1260.0, 1180.0],
            {
                "sky130_sram_1kbyte_1rw_64x128": {
                    "gen_way[0].u_data_sram.u_sram_macro": {"location": [40.0, 40.0], "orientation": "N"},
                    "gen_way[1].u_data_sram.u_sram_macro": {"location": [670.0, 40.0], "orientation": "N"},
                    "gen_way[2].u_data_sram.u_sram_macro": {"location": [40.0, 800.0], "orientation": "N"},
                    "gen_way[3].u_data_sram.u_sram_macro": {"location": [670.0, 800.0], "orientation": "N"},
                },
                "sky130_sram_704b_1rw_88x64": {
                    "u_tag_sram.u_sram_macro": {"location": [290.0, 450.0], "orientation": "N"},
                },
            },
        )
    if design_name in ("L2_Cache", "L2_Cache_PD"):
        # 16 KB 4-way L2: 8x 2KB (64x256) data macros (~542 x 580 um est.) + 1x 88x256 tag macro
        return (
            [0.0, 0.0, 2600.0, 2100.0],
            {
                "sky130_sram_2kbyte_1rw_64x256": {
                    "gen_way[0].gen_bank[0].u_data_sram.u_sram_macro": {"location": [40.0, 40.0], "orientation": "N"},
                    "gen_way[0].gen_bank[1].u_data_sram.u_sram_macro": {"location": [680.0, 40.0], "orientation": "N"},
                    "gen_way[1].gen_bank[0].u_data_sram.u_sram_macro": {"location": [1320.0, 40.0], "orientation": "N"},
                    "gen_way[1].gen_bank[1].u_data_sram.u_sram_macro": {"location": [1960.0, 40.0], "orientation": "N"},
                    "gen_way[2].gen_bank[0].u_data_sram.u_sram_macro": {"location": [40.0, 1420.0], "orientation": "N"},
                    "gen_way[2].gen_bank[1].u_data_sram.u_sram_macro": {"location": [680.0, 1420.0], "orientation": "N"},
                    "gen_way[3].gen_bank[0].u_data_sram.u_sram_macro": {"location": [1320.0, 1420.0], "orientation": "N"},
                    "gen_way[3].gen_bank[1].u_data_sram.u_sram_macro": {"location": [1960.0, 1420.0], "orientation": "N"},
                },
                "sky130_sram_2816b_1rw_88x256": {
                    "u_tag_sram.u_sram_macro": {"location": [900.0, 760.0], "orientation": "N"},
                },
            },
        )
    if design_name in ("RISCV_SoC_Top", "RISCV_SoC_Top_PD"):
        prefix = "u_riscv_core."
        # Grouped, inward-facing 16-macro SoC floorplan on 3500 x 3200 um (11.20 mm^2) die:
        #   - South bay (Y=40..822): 5 L1D_Cache_64 macros
        #   - Lower-center (Y=920..1125): 2 L1I_Cache macros (leaving Y=1150..2000 open for core stdcells)
        #   - North bay (Y=2020..3160): 8 L2_Cache data macros (4 left, 4 right) + centered L2 tag SRAM
        return (
            [0.0, 0.0, 3500.0, 3200.0],
            {
                "sky130_sram_512b_1rw_32x128": {
                    f"{prefix}l1_icache_inst.gen_way[0].u_data_sram.u_sram_macro": {
                        "location": [1380.0, 920.0],
                        "orientation": "N",
                    },
                    f"{prefix}l1_icache_inst.gen_way[1].u_data_sram.u_sram_macro": {
                        "location": [1800.0, 920.0],
                        "orientation": "N",
                    },
                },
                "sky130_sram_1kbyte_1rw_64x128": {
                    f"{prefix}l1_dcache_inst.gen_way[0].u_data_sram.u_sram_macro": {
                        "location": [50.0, 40.0],
                        "orientation": "FS",
                    },
                    f"{prefix}l1_dcache_inst.gen_way[1].u_data_sram.u_sram_macro": {
                        "location": [2900.0, 40.0],
                        "orientation": "FS",
                    },
                    f"{prefix}l1_dcache_inst.gen_way[2].u_data_sram.u_sram_macro": {
                        "location": [50.0, 490.0],
                        "orientation": "N",
                    },
                    f"{prefix}l1_dcache_inst.gen_way[3].u_data_sram.u_sram_macro": {
                        "location": [2900.0, 490.0],
                        "orientation": "N",
                    },
                },
                "sky130_sram_704b_1rw_88x64": {
                    f"{prefix}l1_dcache_inst.u_tag_sram.u_sram_macro": {
                        "location": [1408.0, 40.0],
                        "orientation": "FS",
                    },
                },
                "sky130_sram_2kbyte_1rw_64x256": {
                    "u_l2_cache.gen_way[0].gen_bank[0].u_data_sram.u_sram_macro": {
                        "location": [50.0, 2020.0],
                        "orientation": "FS",
                    },
                    "u_l2_cache.gen_way[0].gen_bank[1].u_data_sram.u_sram_macro": {
                        "location": [680.0, 2020.0],
                        "orientation": "FS",
                    },
                    "u_l2_cache.gen_way[1].gen_bank[0].u_data_sram.u_sram_macro": {
                        "location": [2270.0, 2020.0],
                        "orientation": "FS",
                    },
                    "u_l2_cache.gen_way[1].gen_bank[1].u_data_sram.u_sram_macro": {
                        "location": [2900.0, 2020.0],
                        "orientation": "FS",
                    },
                    "u_l2_cache.gen_way[2].gen_bank[0].u_data_sram.u_sram_macro": {
                        "location": [50.0, 2625.0],
                        "orientation": "N",
                    },
                    "u_l2_cache.gen_way[2].gen_bank[1].u_data_sram.u_sram_macro": {
                        "location": [680.0, 2625.0],
                        "orientation": "N",
                    },
                    "u_l2_cache.gen_way[3].gen_bank[0].u_data_sram.u_sram_macro": {
                        "location": [2270.0, 2625.0],
                        "orientation": "N",
                    },
                    "u_l2_cache.gen_way[3].gen_bank[1].u_data_sram.u_sram_macro": {
                        "location": [2900.0, 2625.0],
                        "orientation": "N",
                    },
                },
                "sky130_sram_2816b_1rw_88x256": {
                    "u_l2_cache.u_tag_sram.u_sram_macro": {
                        "location": [1407.0, 2310.0],
                        "orientation": "N",
                    },
                },
            },
        )
    if design_name in ("RISCV_Core", "RISCV_Core_PD"):
        prefix = ""
        # Grouped, inward-facing SRAM floorplan on 2500 x 2400 um (6.00 mm^2) die:
        #   - Sweet-spot die size: ~30% current stdcell util (0 GRT overflow) with ample headroom
        #     for Phase 3 Sv32 TLB/PTW + Phase 4 OoO (RAT/ROB/RS/LSQ) while keeping wirelength tight.
        #   - South bay: All 5 L1D_Cache_64 macros with generous horizontal/vertical routing channels
        #     (Bottom row uses FS so South signal pins face North into core; second row uses N
        #     so South signal pins face South directly toward L1D Tag SRAM & Ways 0/1)
        #   - North edge: Both L1I_Cache macros centered in N (South signal pins face South into core)
        return (
            [0.0, 0.0, 2500.0, 2400.0],
            {
                "sky130_sram_512b_1rw_32x128": {
                    f"{prefix}l1_icache_inst.gen_way[0].u_data_sram.u_sram_macro": {
                        "location": [880.0, 2150.0],
                        "orientation": "N",
                    },
                    f"{prefix}l1_icache_inst.gen_way[1].u_data_sram.u_sram_macro": {
                        "location": [1300.0, 2150.0],
                        "orientation": "N",
                    },
                },
                "sky130_sram_1kbyte_1rw_64x128": {
                    f"{prefix}l1_dcache_inst.gen_way[0].u_data_sram.u_sram_macro": {
                        "location": [50.0, 40.0],
                        "orientation": "FS",
                    },
                    f"{prefix}l1_dcache_inst.gen_way[1].u_data_sram.u_sram_macro": {
                        "location": [1908.0, 40.0],
                        "orientation": "FS",
                    },
                    f"{prefix}l1_dcache_inst.gen_way[2].u_data_sram.u_sram_macro": {
                        "location": [50.0, 490.0],
                        "orientation": "N",
                    },
                    f"{prefix}l1_dcache_inst.gen_way[3].u_data_sram.u_sram_macro": {
                        "location": [1908.0, 490.0],
                        "orientation": "N",
                    },
                },
                "sky130_sram_704b_1rw_88x64": {
                    f"{prefix}l1_dcache_inst.u_tag_sram.u_sram_macro": {
                        "location": [912.0, 40.0],
                        "orientation": "FS",
                    },
                },
            },
        )
    return None, {}


def resolve_sky130_sram_macros(
    design_name: str,
    rtl_files: List[Path],
    project_root: Path,
    run_dir: Path,
) -> Tuple[List[Path], Dict[str, Any], Optional[List[float]], bool]:
    """Swaps sram_macros_behav.sv for OpenRAM/wrappers/sram_macros_sky130.sv and builds MACROS/floorplan config."""
    behav_path = (project_root / "rtl" / "Memory" / "sram_macros_behav.sv").resolve()
    sky130_wrapper = (project_root / "OpenRAM" / "wrappers" / "sram_macros_sky130.sv").resolve()

    if not sky130_wrapper.is_file():
        raise FileNotFoundError(f"Sky130 SRAM wrapper not found: {sky130_wrapper}")

    # Detect which behavioral SRAM wrapper modules are instantiated across the design
    used_32x128 = False
    used_64x128 = False
    used_88x64 = False
    used_64x256 = False
    used_88x256 = False
    used_112x64 = False
    updated_files: List[Path] = []
    for p in rtl_files:
        rp = p.resolve()
        if rp == behav_path:
            updated_files.append(sky130_wrapper)
            continue
        updated_files.append(rp)
        try:
            text = strip_sv_comments(rp.read_text(encoding="utf-8", errors="ignore"))
            if re.search(r"\bsram_sp_32x128\b", text):
                used_32x128 = True
            if re.search(r"\bsram_sp_64x128_wm\b", text):
                used_64x128 = True
            if re.search(r"\bsram_sp_88x64_wm4\b", text):
                used_88x64 = True
            if re.search(r"\bsram_sp_64x256_wm\b", text):
                used_64x256 = True
            if re.search(r"\bsram_sp_88x256_wm4\b", text):
                used_88x256 = True
            if re.search(r"\bsram_sp_112x64_wm2\b", text):
                used_112x64 = True
        except OSError:
            pass

    macro_specs = []
    if used_32x128:
        macro_specs.append("sky130_sram_512b_1rw_32x128")
    if used_64x128:
        macro_specs.append("sky130_sram_1kbyte_1rw_64x128")
    if used_88x64:
        macro_specs.append("sky130_sram_704b_1rw_88x64")
    if used_64x256:
        macro_specs.append("sky130_sram_2kbyte_1rw_64x256")
    if used_88x256:
        macro_specs.append("sky130_sram_2816b_1rw_88x256")
    if used_112x64:
        macro_specs.append("sky130_sram_896b_1rw_112x64")

    die_area, default_instances = _default_sram_floorplan(design_name)
    all_have_pg_shapes = True
    macros_cfg: Dict[str, Any] = {}
    for mname in macro_specs:
        # Prefer production run/ over test_run/
        base = project_root / "OpenRAM" / mname
        mdir = base / "run" if (base / "run" / f"{mname}.lef").is_file() else base / "test_run"
        lef_file = mdir / f"{mname}.lef"
        if not lef_file.is_file():
            raise FileNotFoundError(
                f"OpenRAM macro '{mname}' not found under {base}/{{run,test_run}}. "
                f"Run './flow.py openram' first."
            )

        if not _lef_has_power_pin_shapes(lef_file):
            all_have_pg_shapes = False

        def _rel(fp: Path) -> str:
            return Path(os.path.relpath(fp.resolve(), start=run_dir.resolve())).as_posix()

        lib_files = sorted(mdir.glob(f"{mname}*.lib"))
        if not lib_files:
            raise FileNotFoundError(f"No .lib timing file found for macro '{mname}' in {mdir}")

        # Map per-corner Liberty files (*TT*, *FF*, *SS*) when available, else fallback to '*'
        tt_libs = [_rel(f) for f in lib_files if "_TT_" in f.name or "_tt_" in f.name]
        ff_libs = [_rel(f) for f in lib_files if "_FF_" in f.name or "_ff_" in f.name]
        ss_libs = [_rel(f) for f in lib_files if "_SS_" in f.name or "_ss_" in f.name]
        if tt_libs and ff_libs and ss_libs:
            lib_map: Dict[str, List[str]] = {
                "*tt*": [tt_libs[0]],
                "*ff*": [ff_libs[0]],
                "*ss*": [ss_libs[0]],
            }
        else:
            lib_map = {"*": [_rel(lib_files[0])]}

        entry: Dict[str, Any] = {
            "gds": [_rel(mdir / f"{mname}.gds")],
            "lef": [_rel(lef_file)],
            "nl": [_rel(mdir / f"{mname}.v")],
            "pnl": [_rel(mdir / f"{mname}.v")],
            "lib": lib_map,
        }
        if mname in default_instances:
            entry["instances"] = default_instances[mname]
        macros_cfg[mname] = entry

    return updated_files, macros_cfg, die_area, all_have_pg_shapes


# =============================================================================
# Phase 5.5 Hierarchical Sky130 PDN, Fixed Die Areas & User-Macro Floorplans
# =============================================================================
PHASE55_PDN_DEFAULTS: Dict[str, str] = {
    # Tier 0: Leaf compute & PRF bank macros (met4_only vertical rails, no met5)
    "ACU_Core": "met4_only",
    "FMA_Core": "met4_only",
    "DIV_SQRT_Core": "met4_only",
    "RV32M": "met4_only",
    "PRF_INT_Bank": "met4_only",
    "PRF_FP_Bank": "met4_only",
    # Tier 1A: Pure-stdcell core/uncore macros (met4_only vertical rails)
    "ROB": "met4_only",
    "INT_ExecCluster": "met4_only",
    "Core_Ctrl_MMU": "met4_only",
    "SoC_Peripherals": "met4_only",
    # Tier 1B: Nested-macro subsystems (internal met4/met5 mesh + perimeter ring)
    "BranchPredictor": "ring_met5",
    "L1I_Cache": "ring_met5",
    "L1D_Cache_64": "ring_met5",
    "L2_Cache": "ring_met5",
    "FP_ExecCluster": "ring_met5",
    "PRF_INT": "ring_met5",
    "PRF_FP": "ring_met5",
    # Tier 2: Tile & full-chip top (outer core ring + custom macro-ring tap PDN)
    "RISCV_Core_Tile": "top_ring",
    "RISCV_SoC_Top": "top_ring",
}

PHASE55_LEAF_MACROS: Set[str] = {"ACU_Core", "FMA_Core", "DIV_SQRT_Core", "RV32M"}

PHASE55_DIE_AREAS: Dict[str, List[float]] = {
    "ROB": [0.0, 0.0, 1450.0, 1350.0],
    "BranchPredictor": [0.0, 0.0, 1050.0, 850.0],
    "Core_Ctrl_MMU": [0.0, 0.0, 1350.0, 750.0],
    "L1I_Cache": [0.0, 0.0, 1260.0, 1020.0],
    "L1D_Cache_64": [0.0, 0.0, 1260.0, 1180.0],
    "L2_Cache": [0.0, 0.0, 2600.0, 2100.0],
    "INT_ExecCluster": [0.0, 0.0, 1300.0, 700.0],
    "FP_ExecCluster": [0.0, 0.0, 1560.0, 2540.0],
    "PRF_INT_Bank": [0.0, 0.0, 1550.0, 550.0],
    "PRF_FP_Bank": [0.0, 0.0, 950.0, 520.0],
    "PRF_INT": [0.0, 0.0, 1800.0, 1850.0],
    "PRF_FP": [0.0, 0.0, 1200.0, 1850.0],
    "SoC_Peripherals": [0.0, 0.0, 1800.0, 580.0],
    "RISCV_Core_Tile": [0.0, 0.0, 5900.0, 6000.0],
    "RISCV_SoC_Top": [0.0, 0.0, 6100.0, 6900.0],
}

PHASE55_SYNTH_PARAMETERS: Dict[str, List[str]] = {
    "L1D_Cache_64": ["REQ_TAG_W=4"],
}

HIERARCHICAL_FLOORPLANS: Dict[str, Dict[str, Any]] = {
    "FP_ExecCluster": {
        "die_area": [0.0, 0.0, 1560.0, 2540.0],
        "macros": ["FMA_Core", "ACU_Core", "DIV_SQRT_Core"],
        "instances": {
            "FMA_Core": {
                "gen_fma[0].u_fma_core": {"location": [60.0, 60.0], "orientation": "N"},
                "gen_fma[1].u_fma_core": {"location": [60.0, 1055.0], "orientation": "N"},
            },
            "ACU_Core": {
                "gen_acu[0].u_acu_core": {"location": [1040.0, 60.0], "orientation": "N"},
                "gen_acu[1].u_acu_core": {"location": [1040.0, 1055.0], "orientation": "N"},
                "gen_acu[2].u_acu_core": {"location": [550.0, 2015.0], "orientation": "N"},
            },
            "DIV_SQRT_Core": {
                "gen_div[0].u_div_core": {"location": [1060.0, 565.0], "orientation": "N"},
                "gen_div[1].u_div_core": {"location": [1060.0, 1560.0], "orientation": "N"},
            },
        },
    },
    "PRF_INT": {
        "die_area": [0.0, 0.0, 1800.0, 1850.0],
        "macros": ["PRF_INT_Bank"],
        "instances": {
            "PRF_INT_Bank": {
                "gen_bank[0].u_bank": {"location": [160.0, 50.0], "orientation": "N"},
                "gen_bank[1].u_bank": {"location": [160.0, 650.0], "orientation": "N"},
                "gen_bank[2].u_bank": {"location": [160.0, 1250.0], "orientation": "N"},
            },
        },
    },
    "PRF_FP": {
        "die_area": [0.0, 0.0, 1200.0, 1850.0],
        "macros": ["PRF_FP_Bank"],
        "instances": {
            "PRF_FP_Bank": {
                "gen_bank[0].u_bank": {"location": [150.0, 50.0], "orientation": "N"},
                "gen_bank[1].u_bank": {"location": [150.0, 620.0], "orientation": "N"},
                "gen_bank[2].u_bank": {"location": [150.0, 1190.0], "orientation": "N"},
            },
        },
    },
    "RISCV_Core_Tile": {
        "die_area": [0.0, 0.0, 5900.0, 6000.0],
        "macros": [
            "FP_ExecCluster",
            "INT_ExecCluster",
            "ROB",
            "BranchPredictor",
            "PRF_INT",
            "PRF_FP",
            "L2_Cache",
            "L1D_Cache_64",
            "L1I_Cache",
            "Core_Ctrl_MMU",
        ],
        "instances": {
            "FP_ExecCluster": {
                "u_riscv_core.u_fp_exec": {"location": [100.0, 100.0], "orientation": "N"},
            },
            "INT_ExecCluster": {
                "u_riscv_core.u_int_exec": {"location": [100.0, 2900.0], "orientation": "N"},
            },
            "ROB": {
                "u_riscv_core.u_rob": {"location": [100.0, 4550.0], "orientation": "N"},
            },
            "BranchPredictor": {
                "u_riscv_core.u_branch_predictor": {"location": [1850.0, 5050.0], "orientation": "N"},
            },
            "PRF_INT": {
                "u_riscv_core.u_prf_int": {"location": [1800.0, 3050.0], "orientation": "N"},
            },
            "PRF_FP": {
                "u_riscv_core.u_prf_fp": {"location": [1820.0, 1000.0], "orientation": "N"},
            },
            "L2_Cache": {
                "u_l2_cache": {"location": [3200.0, 100.0], "orientation": "N"},
            },
            "L1D_Cache_64": {
                "u_riscv_core.l1_dcache_inst": {"location": [4540.0, 2400.0], "orientation": "N"},
            },
            "L1I_Cache": {
                "u_riscv_core.l1_icache_inst": {"location": [4540.0, 3880.0], "orientation": "N"},
            },
            "Core_Ctrl_MMU": {
                "u_riscv_core.u_core_ctrl_mmu": {"location": [4450.0, 5150.0], "orientation": "N"},
            },
        },
    },
    "RISCV_SoC_Top": {
        "die_area": [0.0, 0.0, 6100.0, 6900.0],
        "macros": ["RISCV_Core_Tile", "SoC_Peripherals"],
        "instances": {
            "PRF_INT": {
        "die_area": [0.0, 0.0, 1800.0, 1850.0],
        "macros": ["PRF_INT_Bank"],
        "instances": {
            "PRF_INT_Bank": {
                "gen_bank[0].u_bank": {"location": [160.0, 50.0], "orientation": "N"},
                "gen_bank[1].u_bank": {"location": [160.0, 650.0], "orientation": "N"},
                "gen_bank[2].u_bank": {"location": [160.0, 1250.0], "orientation": "N"},
            },
        },
    },
    "PRF_FP": {
        "die_area": [0.0, 0.0, 1200.0, 1850.0],
        "macros": ["PRF_FP_Bank"],
        "instances": {
            "PRF_FP_Bank": {
                "gen_bank[0].u_bank": {"location": [150.0, 50.0], "orientation": "N"},
                "gen_bank[1].u_bank": {"location": [150.0, 620.0], "orientation": "N"},
                "gen_bank[2].u_bank": {"location": [150.0, 1190.0], "orientation": "N"},
            },
        },
    },
    "RISCV_Core_Tile": {
                "u_core_tile": {"location": [100.0, 100.0], "orientation": "N"},
            },
            "SoC_Peripherals": {
                "u_peripherals": {"location": [4200.0, 6220.0], "orientation": "N"},
            },
        },
    },
}


def resolve_user_macros(
    design_name: str,
    macro_specs: List[str],
    project_root: Path,
    run_dir: Path,
    default_tag: Optional[str] = None,
    prefer_prod: bool = False,
    dry_run: bool = False,
) -> Tuple[List[Path], Dict[str, Any], List[str], Optional[List[float]]]:
    """Resolves hardened LibreLane user macros into (vh_headers, MACROS dict, PDN_MACRO_CONNECTIONS, die_area)."""
    hier_fp = HIERARCHICAL_FLOORPLANS.get(design_name, {})
    hier_instances = hier_fp.get("instances", {})
    hier_die = hier_fp.get("die_area")

    vh_headers: List[Path] = []
    macros_cfg: Dict[str, Any] = {}
    pdn_conns: List[str] = []

    def _rel(fp: Path) -> str:
        return Path(os.path.relpath(fp.resolve(), start=run_dir.resolve())).as_posix()

    for spec in macro_specs:
        if ":" in spec:
            mname, mtag = spec.split(":", 1)
        else:
            mname, mtag = spec, default_tag

        base = project_root / "LibreLane" / mname
        search_roots = [base / "run", base / "test_run"] if prefer_prod else [base / "test_run", base / "run"]
        # Always check both; if explicit mtag matches in either, pick that first
        final_dir: Optional[Path] = None
        if mtag:
            for sr in search_roots:
                cand = sr / "runs" / mtag / "final"
                if (cand / "lef" / f"{mname}.lef").is_file():
                    final_dir = cand
                    break
        if final_dir is None and not mtag:
            for sr in search_roots:
                runs_dir = sr / "runs"
                if runs_dir.is_dir():
                    cands = [d / "final" for d in runs_dir.iterdir() if (d / "final" / "lef" / f"{mname}.lef").is_file()]
                    if cands:
                        final_dir = max(cands, key=lambda d: d.stat().st_mtime)
                        break

        if final_dir is None:
            tag_label = mtag or "p55_p1"
            subdir = "run" if prefer_prod else "test_run"
            placeholder = base / subdir / "runs" / tag_label / "final"
            if not dry_run:
                raise FileNotFoundError(
                    f"Hardened LibreLane macro '{mname}' not found under {base}/{{run,test_run}}/runs/"
                    f"{mtag or '*'}/final/lef/{mname}.lef. Harden '{mname}' first."
                )
            print_warning(
                f"[dry-run] Macro '{mname}' not yet hardened; using planned path "
                f"{Path(os.path.relpath(placeholder, start=project_root)).as_posix()}"
            )
            final_dir = placeholder

        vh_path = final_dir / "vh" / f"{mname}.vh"
        vh_headers.append(vh_path)

        # Collect per-corner Liberty (.lib) and SPEF files
        lib_map: Dict[str, List[str]] = {}
        lib_root = final_dir / "lib"
        if lib_root.is_dir():
            for corner_dir in sorted(lib_root.iterdir()):
                if corner_dir.is_dir():
                    libs = sorted(corner_dir.glob("*.lib"))
                    if libs:
                        lib_map[corner_dir.name] = [_rel(libs[0])]
        if not lib_map:
            lib_map = {
                "nom_tt_025C_1v80": [_rel(final_dir / "lib" / "nom_tt_025C_1v80" / f"{mname}__nom_tt_025C_1v80.lib")],
                "min_ff_n40C_1v95": [_rel(final_dir / "lib" / "min_ff_n40C_1v95" / f"{mname}__min_ff_n40C_1v95.lib")],
            }

        spef_map: Dict[str, List[str]] = {}
        spef_root = final_dir / "spef"
        if spef_root.is_dir():
            for corner_dir in sorted(spef_root.iterdir()):
                if corner_dir.is_dir():
                    spefs = sorted(corner_dir.glob("*.spef"))
                    if spefs:
                        spef_map[f"{corner_dir.name}_*"] = [_rel(spefs[0])]

        entry: Dict[str, Any] = {
            "gds": [_rel(final_dir / "gds" / f"{mname}.gds")],
            "lef": [_rel(final_dir / "lef" / f"{mname}.lef")],
            "nl": [_rel(final_dir / "nl" / f"{mname}.nl.v")],
            "pnl": [_rel(final_dir / "pnl" / f"{mname}.pnl.v")],
            "lib": lib_map,
        }
        if spef_map:
            entry["spef"] = spef_map

        inst_map = hier_instances.get(mname)
        if inst_map:
            entry["instances"] = inst_map
            for inst_name in inst_map.keys():
                esc = re.escape(inst_name)
                pdn_conns.append(f"^{esc}$ VPWR VGND VPWR VGND")
        else:
            pdn_conns.append(f".* VPWR VGND VPWR VGND")

        macros_cfg[mname] = entry

    return vh_headers, macros_cfg, pdn_conns, hier_die


def _detect_system_resources() -> Tuple[int, float]:
    """Returns (cpu_count, total_ram_gb) for thread/memory-aware LibreLane configuration."""
    n_cpus = os.cpu_count() or 8
    ram_gb = 16.0
    try:
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    kb = int(line.split()[1])
                    ram_gb = kb / (1024.0 * 1024.0)
                    break
    except OSError:
        pass
    return n_cpus, ram_gb


def generate_config_yaml(
    design_name: str,
    rtl_files: List[Path],
    clock_port: Optional[str],
    clock_period: float,
    core_util: int,
    density: float,
    pdk: str,
    scl: str,
    use_slang: bool = False,
    hierarchy_mode: str = "keep",
    synth_strategy: Optional[str] = None,
    synth_mul_booth: bool = False,
    synth_abc_buffering: bool = False,
    synth_sizing: bool = False,
    pl_timing_driven: bool = False,
    post_cts_resizer: Optional[bool] = None,
    post_grt_design_repair: Optional[bool] = None,
    post_grt_resizer: bool = False,
    max_fanout: Optional[int] = 16,
    exclude_delay_fanout: bool = True,
    tt_only: bool = False,
    tier: Optional[str] = None,
    is_test: bool = True,
    macros: Optional[Dict[str, Any]] = None,
    die_area: Optional[List[float]] = None,
    pdn_connect_macros: Optional[bool] = None,
    pdn_macro_connections: Optional[List[str]] = None,
    pdn_mode: Optional[str] = None,
    pdn_cfg: Optional[Path] = None,
    verilog_defines: Optional[List[str]] = None,
    synth_parameters: Optional[List[str]] = None,
    sdc_file: Optional[Path] = None,
    pin_order_cfg: Optional[Path] = None,
    run_dir: Optional[Path] = None,
    project_root: Optional[Path] = None,
) -> dict:
    """Creates the dictionary configuration for LibreLane."""
    verilog_entries: List[str] = []
    for p in rtl_files:
        resolved = p.resolve()
        if run_dir is not None and (project_root is None or resolved.is_relative_to(project_root.resolve())):
            try:
                verilog_entries.append(Path(os.path.relpath(resolved, start=run_dir.resolve())).as_posix())
                continue
            except ValueError:
                pass
        verilog_entries.append(str(resolved))

    density_pct = int(round(density * 100)) if float(density) <= 1.0 else int(round(density))
    n_cpus, ram_gb = _detect_system_resources()

    config: Dict[str, Any] = {
        "DESIGN_NAME": design_name,
        "VERILOG_FILES": verilog_entries,
        "CLOCK_PERIOD": float(clock_period),
        "CLOCK_PORT": clock_port if clock_port else None,
        "FP_CORE_UTIL": int(core_util),
        "PL_TARGET_DENSITY_PCT": density_pct,
        "SYNTH_HIERARCHY_MODE": hierarchy_mode,
    }
    if use_slang:
        config["USE_SLANG"] = True
    if synth_strategy:
        config["SYNTH_STRATEGY"] = synth_strategy
    if synth_mul_booth:
        config["SYNTH_MUL_BOOTH"] = True
    if synth_abc_buffering:
        config["SYNTH_ABC_BUFFERING"] = True
    if synth_sizing:
        config["SYNTH_SIZING"] = True
    if pl_timing_driven:
        config["PL_TIMING_DRIVEN"] = True
    if post_cts_resizer is not None:
        config["RUN_POST_CTS_RESIZER_TIMING"] = bool(post_cts_resizer)
    if post_grt_design_repair is not None:
        config["RUN_POST_GRT_DESIGN_REPAIR"] = bool(post_grt_design_repair)
    if post_grt_resizer:
        config["RUN_POST_GRT_RESIZER_TIMING"] = True
    if max_fanout is not None:
        config["MAX_FANOUT_CONSTRAINT"] = int(max_fanout)
    if exclude_delay_fanout and scl == "sky130_fd_sc_hd":
        config["EXTRA_EXCLUDED_CELLS"] = [
            "sky130_fd_sc_hd__clkdlybuf*",
            "sky130_fd_sc_hd__dlymetal6s4s_1",
        ]
    if clock_port and scl == "sky130_fd_sc_hd":
        # Avoid base.sdc falling back to weak SYNTH_DRIVING_CELL (inv_2/Y) on the clock port,
        # which inflates macro clk-pin slew/delay by ~0.9 ns in max_ss and causes false in2reg hold fails.
        config["SYNTH_CLK_DRIVING_CELL"] = "sky130_fd_sc_hd__clkbuf_16/X"

    # Tier / threading presets
    if tier == "tier1":
        # Battery / Best Efficiency preset: fast 2-corner estimate, capped thread burst
        t_cap = min(6, n_cpus)
        config["STA_CORNERS"] = ["nom_tt_025C_1v80", "min_ff_n40C_1v95"]
        config["RSZ_CORNERS"] = ["nom_tt_025C_1v80"]
        config["PL_RESIZER_SETUP_REPAIR_TNS_PCT"] = 50
        config["GRT_RESIZER_SETUP_REPAIR_TNS_PCT"] = 50
        config["DRT_THREADS"] = t_cap
        config["KLAYOUT_DRC_THREADS"] = t_cap
        config["KLAYOUT_XOR_THREADS"] = t_cap
        config["STA_THREADS"] = 2
        config["DRT_OPT_ITERS"] = 20
    elif tier == "pass1":
        # Phase 5.5 Pass 1: fast 2-corner full RTL-to-GDSII (validates floorplan, PDN/PSM, DRC, LVS, timing)
        drc_cap = min(8, n_cpus)
        config["STA_CORNERS"] = ["nom_tt_025C_1v80", "min_ff_n40C_1v95"]
        config["RSZ_CORNERS"] = ["nom_tt_025C_1v80"]
        config["PL_RESIZER_SETUP_REPAIR_TNS_PCT"] = 50
        config["GRT_RESIZER_SETUP_REPAIR_TNS_PCT"] = 50
        config["PL_RESIZER_HOLD_SLACK_MARGIN"] = 0.20
        config["GRT_RESIZER_HOLD_SLACK_MARGIN"] = 0.20
        config["DRT_THREADS"] = n_cpus
        config["KLAYOUT_DRC_THREADS"] = drc_cap
        config["KLAYOUT_XOR_THREADS"] = drc_cap
        config["STA_THREADS"] = max(2, min(n_cpus // 2, int(ram_gb // 5)))
        config["DRT_OPT_ITERS"] = 24
    elif tier == "tier2":
        # Plugged-in 80W Full-Bore preset: all 9 PDK corners across all stages,
        # full 16-core DRT/KLayout utilization, RAM-safe parallel multi-corner STA
        ram_safe_sta = max(2, min(n_cpus, int(ram_gb // 5)))
        drc_cap = min(8, n_cpus) if design_name in ("RISCV_Core_Tile", "RISCV_SoC_Top") else n_cpus
        config["PL_RESIZER_SETUP_REPAIR_TNS_PCT"] = 100
        config["GRT_RESIZER_SETUP_REPAIR_TNS_PCT"] = 100
        config["PL_RESIZER_HOLD_SLACK_MARGIN"] = 0.25
        config["GRT_RESIZER_HOLD_SLACK_MARGIN"] = 0.25
        config["GRT_ANTENNA_REPAIR_ITERS"] = 6
        config["DRT_ANTENNA_REPAIR_ITERS"] = 6
        config["GRT_ANTENNA_REPAIR_MARGIN"] = 15
        config["DRT_ANTENNA_REPAIR_MARGIN"] = 15
        config["DRT_THREADS"] = n_cpus
        config["KLAYOUT_DRC_THREADS"] = drc_cap
        config["KLAYOUT_XOR_THREADS"] = drc_cap
        config["STA_THREADS"] = ram_safe_sta
        config["DRT_OPT_ITERS"] = 64
    elif tt_only:
        config["STA_CORNERS"] = ["nom_tt_025C_1v80", "min_ff_n40C_1v95"]
        config["RSZ_CORNERS"] = ["nom_tt_025C_1v80"]
        config["PL_RESIZER_SETUP_REPAIR_TNS_PCT"] = 50
        config["GRT_RESIZER_SETUP_REPAIR_TNS_PCT"] = 50
        config["DRT_THREADS"] = n_cpus
        config["KLAYOUT_DRC_THREADS"] = n_cpus
        config["KLAYOUT_XOR_THREADS"] = n_cpus
        config["STA_THREADS"] = max(2, min(n_cpus // 2, int(ram_gb // 5)))
        if is_test:
            config["DRT_OPT_ITERS"] = 20
    else:
        # Always enable multi-threaded DRT/KLayout and RAM-safe STA
        config["DRT_THREADS"] = n_cpus
        config["KLAYOUT_DRC_THREADS"] = n_cpus
        config["KLAYOUT_XOR_THREADS"] = n_cpus
        config["STA_THREADS"] = max(2, min(n_cpus // 2, int(ram_gb // 5)))

    if sdc_file is not None and sdc_file.is_file():
        sdc_resolved = sdc_file.resolve()
        if run_dir is not None and (project_root is None or sdc_resolved.is_relative_to(project_root.resolve())):
            sdc_rel = Path(os.path.relpath(sdc_resolved, start=run_dir.resolve())).as_posix()
        else:
            sdc_rel = str(sdc_resolved)
        config["PNR_SDC_FILE"] = sdc_rel
        config["SIGNOFF_SDC_FILE"] = sdc_rel

    if pin_order_cfg is not None and pin_order_cfg.is_file():
        pin_resolved = pin_order_cfg.resolve()
        if run_dir is not None and (project_root is None or pin_resolved.is_relative_to(project_root.resolve())):
            pin_rel = Path(os.path.relpath(pin_resolved, start=run_dir.resolve())).as_posix()
        else:
            pin_rel = str(pin_resolved)
        config["FP_PIN_ORDER_CFG"] = pin_rel

    if verilog_defines:
        config["VERILOG_DEFINES"] = list(verilog_defines)
    if synth_parameters:
        config["SYNTH_PARAMETERS"] = list(synth_parameters)

    # 3-Tier Sky130 Hierarchical PDN rules (Phase 5.5)
    if pdn_mode == "met4_only":
        config["FP_PDN_MULTILAYER"] = False
        config["FP_PDN_CORE_RING"] = False
        config["RT_MAX_LAYER"] = "met4"
        config["FP_PDN_VWIDTH"] = 1.6
        config["FP_PDN_VSPACING"] = 1.7
        if design_name in PHASE55_LEAF_MACROS:
            config["FP_PDN_VPITCH"] = 60.0
        elif design_name in ("PRF_INT_Bank", "PRF_FP_Bank"):
            config["FP_PDN_VPITCH"] = 100.0
        elif design_name == "ROB":
            config["FP_PDN_VPITCH"] = 100.0
        else:
            config["FP_PDN_VPITCH"] = 80.0
    elif pdn_mode == "ring_met5":
        config["FP_PDN_MULTILAYER"] = True
        config["FP_PDN_CORE_RING"] = True
        config["FP_PDN_CORE_RING_VWIDTH"] = 3.1
        config["FP_PDN_CORE_RING_HWIDTH"] = 3.1
        config["FP_PDN_CORE_RING_VSPACING"] = 1.7
        config["FP_PDN_CORE_RING_HSPACING"] = 1.7
        config["FP_PDN_CORE_RING_VOFFSET"] = 10.0
        config["FP_PDN_CORE_RING_HOFFSET"] = 10.0
        config["RT_MAX_LAYER"] = "met4"
    elif pdn_mode == "top_ring":
        config["FP_PDN_MULTILAYER"] = True
        config["FP_PDN_CORE_RING"] = True
        config["FP_PDN_CORE_RING_VWIDTH"] = 4.0
        config["FP_PDN_CORE_RING_HWIDTH"] = 4.0
        config["FP_PDN_CORE_RING_VSPACING"] = 2.0
        config["FP_PDN_CORE_RING_HSPACING"] = 2.0
        config["FP_PDN_CORE_RING_VOFFSET"] = 16.0
        config["FP_PDN_CORE_RING_HOFFSET"] = 16.0

    if pdn_cfg is not None and pdn_cfg.is_file():
        pdn_resolved = pdn_cfg.resolve()
        if run_dir is not None and (project_root is None or pdn_resolved.is_relative_to(project_root.resolve())):
            pdn_rel = Path(os.path.relpath(pdn_resolved, start=run_dir.resolve())).as_posix()
        else:
            pdn_rel = str(pdn_resolved)
        config["PDN_CFG"] = pdn_rel

    if die_area:
        config["FP_SIZING"] = "absolute"
        config["DIE_AREA"] = [float(v) for v in die_area]

    if macros:
        config["MACROS"] = macros
        if pdn_connect_macros is True:
            config["PDN_CONNECT_MACROS_TO_GRID"] = True
            conns = list(pdn_macro_connections or [])
            if not conns:
                conns = [".*u_sram_macro VPWR VGND vccd1 vssd1"]
            config["PDN_MACRO_CONNECTIONS"] = conns
        elif pdn_connect_macros is False:
            config["PDN_CONNECT_MACROS_TO_GRID"] = False

    config[f"pdk::{pdk}*"] = {
        f"scl::{scl}": {
            "FP_CORE_UTIL": int(core_util),
        }
    }
    return config


def run_librelane(
    files: List[str],
    filelist: Optional[str] = None,
    excludes: Optional[List[str]] = None,
    module_name: Optional[str] = None,
    auto_deps: bool = True,
    is_test: Optional[bool] = None,
    mode: Optional[str] = None,
    clock_port: Optional[str] = None,
    no_clock: bool = False,
    clock_period: float = 10.0,
    core_util: int = 40,
    density: float = 0.50,
    use_slang: Optional[bool] = None,
    hierarchy_mode: str = "keep",
    synth_strategy: Optional[str] = None,
    synth_mul_booth: bool = False,
    synth_abc_buffering: bool = False,
    synth_sizing: bool = False,
    pl_timing_driven: bool = False,
    post_cts_resizer: Optional[bool] = None,
    post_grt_design_repair: Optional[bool] = None,
    post_grt_resizer: bool = False,
    max_fanout: Optional[int] = 16,
    exclude_delay_fanout: bool = True,
    tt_only: bool = False,
    tier: Optional[str] = None,
    sdc_path: Optional[str] = None,
    use_custom_sdc: bool = True,
    pin_order_path: Optional[str] = None,
    use_custom_pin_order: bool = True,
    sky130_sram: Optional[bool] = None,
    user_macros: Optional[List[str]] = None,
    hierarchical: bool = False,
    macro_tag: Optional[str] = None,
    pdn_mode: Optional[str] = "auto",
    pdn_cfg_path: Optional[str] = None,
    use_fixed_die: bool = True,
    pdk: str = "sky130A",
    scl: str = "sky130_fd_sc_hd",
    run_dir: Optional[str] = None,
    run_tag: Optional[str] = None,
    dry_run: bool = False,
    verbose: bool = False,
    extra_args: Optional[List[str]] = None,
) -> int:
    """Executes the LibreLane flow for specified Verilog module(s) with optional automatic hierarchy discovery."""
    project_root = find_project_root()
    env = setup_environment(project_root)

    print_banner(
        "LibreLane ASIC Implementation Runner",
        f"Project Root: {project_root}"
    )

    # 1. Resolve specified Verilog files / bare module names (and optional -F filelist)
    unit_to_file, _ = index_rtl_units(project_root)
    seed_files: List[Path] = []
    inferred_module: Optional[str] = None

    if filelist:
        fl_path = Path(filelist)
        if not fl_path.is_file():
            fl_path = project_root / filelist
        try:
            seed_files.extend(parse_filelist(fl_path, excludes=excludes))
        except FileNotFoundError as e:
            print_error(str(e))
            return 1

    # Allow `-m <ModuleName>` with no positional files
    target_specs = list(files)
    if not target_specs and not seed_files and module_name:
        target_specs = [module_name]

    for spec in target_specs:
        try:
            p, mod = resolve_file_or_module(spec, project_root, unit_to_file=unit_to_file)
            if mod and inferred_module is None:
                inferred_module = mod
            if p not in seed_files:
                seed_files.append(p)
        except FileNotFoundError as e:
            print_error(str(e))
            return 1

    if not seed_files:
        print_error("No Verilog/SystemVerilog files or RTL module names resolved.")
        return 1

    primary_file = seed_files[0]
    design_name = module_name or inferred_module or primary_file.stem

    # Resolve hierarchical user macros (explicit --macro or --hierarchical preset)
    effective_macro_specs: List[str] = list(user_macros or [])
    if hierarchical and design_name in HIERARCHICAL_FLOORPLANS:
        preset_mods = HIERARCHICAL_FLOORPLANS[design_name]["macros"]
        existing_names = {s.split(":", 1)[0] for s in effective_macro_specs}
        for pm in preset_mods:
            if pm not in existing_names:
                effective_macro_specs.append(pm)
    blackbox_mod_names: Set[str] = {s.split(":", 1)[0] for s in effective_macro_specs}

    # Automatically inherit packages & submodule hierarchy unless disabled or using explicit -F filelist
    if auto_deps and not filelist:
        resolved_files = resolve_rtl_hierarchy(
            seed_files,
            project_root,
            excludes=excludes,
            blackbox_modules=blackbox_mod_names if blackbox_mod_names else None,
        )
    else:
        resolved_files = seed_files

    # Auto-enable Slang whenever SystemVerilog (.sv) files are present unless explicitly forced off
    if use_slang is None:
        effective_slang = any(p.suffix.lower() == ".sv" for p in resolved_files)
    else:
        effective_slang = bool(use_slang)

    # 2. Test Run vs Production Run selection
    if is_test is None:
        if sys.stdin.isatty():
            is_test = prompt_test_run()
        else:
            is_test = True  # Safe default for non-interactive / automated scripts

    # 3. Clock configuration
    if no_clock:
        effective_clk = None
    elif clock_port is not None:
        effective_clk = clock_port if clock_port.lower() != "null" else None
    else:
        if sys.stdin.isatty():
            effective_clk = prompt_clock_port()
        else:
            effective_clk = None

    # 4. Flow mode selection (Synthesis only vs Synth+STA vs Mid-PnR vs Entire Flow)
    if mode is None:
        if sys.stdin.isatty():
            mode = prompt_flow_mode()
        else:
            print_warning("Non-interactive terminal; defaulting to 'synthesis' mode.")
            mode = "synthesis"
    else:
        mode = mode.lower()
        if mode in ("synth", "synthesis", "1"):
            mode = "synthesis"
        elif mode in ("sta", "timing"):
            mode = "sta"
        elif mode in ("mid", "mid-pnr", "mid_pnr", "midpnr"):
            mode = "mid_pnr"
        elif mode in ("full", "entire", "2", "3", "4"):
            mode = "entire"
        else:
            print_error(f"Unknown mode '{mode}'. Please specify 'synthesis', 'sta', 'mid_pnr', or 'entire'.")
            return 1

    # 5. Setup Run Directory adhering to .gitignore rules
    if run_dir:
        module_run_dir = Path(run_dir).resolve()
    else:
        tool_module_dir = project_root / "LibreLane" / design_name
        folder_name = "test_run" if is_test else "run"
        module_run_dir = tool_module_dir / folder_name

    module_run_dir.mkdir(parents=True, exist_ok=True)
    ensure_gitignore(project_root)

    # 5b. Swap behavioral SRAMs for Sky130 OpenRAM macros when enabled or auto-detected
    behav_sram_path = (project_root / "rtl" / "Memory" / "sram_macros_behav.sv").resolve()
    has_behav_sram = any(p.resolve() == behav_sram_path for p in resolved_files)
    use_sky130_sram = (sky130_sram is True) or (sky130_sram is None and has_behav_sram)
    macros_cfg: Dict[str, Any] = {}
    macro_die_area: Optional[List[float]] = None
    pdn_connect_macros: Optional[bool] = None
    pdn_macro_conns: List[str] = []
    verilog_defines: List[str] = []
    if use_sky130_sram and has_behav_sram:
        try:
            resolved_files, macros_cfg, macro_die_area, macros_have_pg = resolve_sky130_sram_macros(
                design_name=design_name,
                rtl_files=resolved_files,
                project_root=project_root,
                run_dir=module_run_dir,
            )
            if macros_cfg:
                pdn_connect_macros = macros_have_pg
                if macros_have_pg:
                    pdn_macro_conns.append(".*u_sram_macro VPWR VGND vccd1 vssd1")
                else:
                    print_warning(
                        "OpenRAM macro LEF has empty vccd1/vssd1 PORT shapes (route_supplies=False); "
                        "setting PDN_CONNECT_MACROS_TO_GRID=false for timing/PnR."
                    )
        except FileNotFoundError as exc:
            print_error(str(exc))
            return 1

    # 5b-2. Resolve hardened LibreLane user macros (--macro / --hierarchical)
    if effective_macro_specs:
        try:
            vh_headers, user_macros_cfg, user_pdn_conns, hier_die = resolve_user_macros(
                design_name=design_name,
                macro_specs=effective_macro_specs,
                project_root=project_root,
                run_dir=module_run_dir,
                default_tag=macro_tag or run_tag,
                prefer_prod=not bool(is_test),
                dry_run=dry_run,
            )
            # Prepend blackbox .vh headers before parent RTL so read_slang sees macro ports
            resolved_files = vh_headers + resolved_files
            macros_cfg.update(user_macros_cfg)
            pdn_macro_conns.extend(user_pdn_conns)
            pdn_connect_macros = True
            if hier_die is not None:
                macro_die_area = hier_die
            if "LIBRELANE_BLACKBOX" not in verilog_defines:
                verilog_defines.append("LIBRELANE_BLACKBOX")
        except FileNotFoundError as exc:
            print_error(str(exc))
            return 1

    # 5b-3. Resolve 3-tier Sky130 PDN mode, custom PDN_CFG, fixed Phase 5.5 die area & SYNTH_PARAMETERS
    effective_pdn_mode: Optional[str] = None
    if pdn_mode == "auto":
        effective_pdn_mode = PHASE55_PDN_DEFAULTS.get(design_name)
    elif pdn_mode in ("met4_only", "ring_met5", "top_ring"):
        effective_pdn_mode = pdn_mode

    if macro_die_area is None and use_fixed_die and design_name in PHASE55_DIE_AREAS:
        macro_die_area = PHASE55_DIE_AREAS[design_name]

    synth_parameters = PHASE55_SYNTH_PARAMETERS.get(design_name)

    resolved_pdn_cfg: Optional[Path] = None
    if pdn_cfg_path:
        pc = Path(pdn_cfg_path)
        if not pc.is_file():
            pc = project_root / pdn_cfg_path
        if not pc.is_file():
            print_error(f"Custom PDN_CFG file not found: {pdn_cfg_path}")
            return 1
        resolved_pdn_cfg = pc.resolve()
    elif effective_pdn_mode == "top_ring":
        default_pdn = project_root / "LibreLane" / "constraints" / f"{design_name}_pdn.tcl"
        if default_pdn.is_file():
            resolved_pdn_cfg = default_pdn.resolve()

    # 5c. Resolve custom SDC file (explicit --sdc or auto LibreLane/constraints/<design_name>.sdc)
    resolved_sdc: Optional[Path] = None
    if sdc_path:
        sp = Path(sdc_path)
        if not sp.is_file():
            sp = project_root / sdc_path
        if not sp.is_file():
            print_error(f"Custom SDC file not found: {sdc_path}")
            return 1
        resolved_sdc = sp.resolve()
    elif use_custom_sdc:
        default_sdc = project_root / "LibreLane" / "constraints" / f"{design_name}.sdc"
        if default_sdc.is_file():
            resolved_sdc = default_sdc.resolve()

    # 5d. Resolve custom pin order config (explicit --pin-order or auto LibreLane/constraints/<design_name>_pins.cfg)
    resolved_pin_cfg: Optional[Path] = None
    if pin_order_path:
        pp = Path(pin_order_path)
        if not pp.is_file():
            pp = project_root / pin_order_path
        if not pp.is_file():
            print_error(f"Custom pin order file not found: {pin_order_path}")
            return 1
        resolved_pin_cfg = pp.resolve()
    elif use_custom_pin_order:
        default_pin = project_root / "LibreLane" / "constraints" / f"{design_name}_pins.cfg"
        if default_pin.is_file():
            resolved_pin_cfg = default_pin.resolve()

    # 6. Write config.yaml
    config_dict = generate_config_yaml(
        design_name=design_name,
        rtl_files=resolved_files,
        clock_port=effective_clk,
        clock_period=clock_period,
        core_util=core_util,
        density=density,
        pdk=pdk,
        scl=scl,
        use_slang=effective_slang,
        hierarchy_mode=hierarchy_mode,
        synth_strategy=synth_strategy,
        synth_mul_booth=synth_mul_booth,
        synth_abc_buffering=synth_abc_buffering,
        synth_sizing=synth_sizing,
        pl_timing_driven=pl_timing_driven,
        post_cts_resizer=post_cts_resizer,
        post_grt_design_repair=post_grt_design_repair,
        post_grt_resizer=post_grt_resizer,
        max_fanout=max_fanout,
        exclude_delay_fanout=exclude_delay_fanout,
        tt_only=tt_only,
        tier=tier,
        is_test=bool(is_test),
        macros=macros_cfg if macros_cfg else None,
        die_area=macro_die_area,
        pdn_connect_macros=pdn_connect_macros,
        pdn_macro_connections=pdn_macro_conns if pdn_macro_conns else None,
        pdn_mode=effective_pdn_mode,
        pdn_cfg=resolved_pdn_cfg,
        verilog_defines=verilog_defines if verilog_defines else None,
        synth_parameters=synth_parameters,
        sdc_file=resolved_sdc,
        pin_order_cfg=resolved_pin_cfg,
        run_dir=module_run_dir,
        project_root=project_root,
    )

    config_path = module_run_dir / "config.yaml"
    with open(config_path, "w", encoding="utf-8") as f:
        yaml.dump(config_dict, f, default_flow_style=False, sort_keys=False)

    # 7. Display Configuration
    print_info("Design Module Name", f"{BOLD}{design_name}{RESET}")
    print_info(
        "Run Classification",
        f"{BOLD}{GREEN}TEST RUN (Ignored by git: LibreLane/**/test_run/){RESET}"
        if is_test
        else f"{BOLD}{YELLOW}PRODUCTION RUN (Tracked by git){RESET}"
    )
    print_info("Flow Mode", f"{BOLD}{GREEN if mode in ('synthesis', 'sta', 'mid_pnr') else CYAN}{mode.upper()}{RESET}")
    if tier == "tier1":
        print_info("Workflow Preset", f"{BOLD}{GREEN}TIER 1 (Battery / Fast Estimate — 2 corners, capped threads){RESET}")
    elif tier == "pass1":
        print_info("Workflow Preset", f"{BOLD}{CYAN}PASS 1 (Phase 5.5 Fast 2-Corner Full RTL-to-GDSII — TT+FF, DRC/LVS/PSM){RESET}")
    elif tier == "tier2":
        print_info("Workflow Preset", f"{BOLD}{CYAN}TIER 2 (Plugged-In 80W Full Bore — all 9 corners, full optimization){RESET}")
    if effective_pdn_mode:
        pdn_extra = f" | PDN_CFG={resolved_pdn_cfg.name}" if resolved_pdn_cfg else ""
        print_info("Sky130 PDN Tier", f"{BOLD}{CYAN}{effective_pdn_mode}{RESET}{pdn_extra}")
    if effective_macro_specs:
        print_info("Hardened Macros", f"{BOLD}{len(effective_macro_specs)}{RESET} ({', '.join(sorted(blackbox_mod_names))})")
    print_info("SystemVerilog Slang", f"{BOLD}{GREEN if effective_slang else DIM}{'ENABLED (USE_SLANG: true)' if effective_slang else 'disabled'}{RESET}")
    print_info("Hierarchy Mode", f"{hierarchy_mode}")
    if synth_strategy or synth_mul_booth or synth_abc_buffering or synth_sizing or pl_timing_driven or post_grt_resizer:
        perf_bits = []
        if synth_strategy:
            perf_bits.append(f"SYNTH_STRATEGY={synth_strategy}")
        if synth_mul_booth:
            perf_bits.append("BOOTH=on")
        if synth_abc_buffering:
            perf_bits.append("ABC_BUF=on")
        if synth_sizing:
            perf_bits.append("SIZING=on")
        if pl_timing_driven:
            perf_bits.append("PL_TIMING_DRIVEN=on")
        if post_grt_resizer:
            perf_bits.append("POST_GRT_RESIZER=on")
        print_info("Timing Optimization", f"{BOLD}{CYAN}{', '.join(perf_bits)}{RESET}")
    print_info(
        "Parallelism",
        f"DRT={config_dict.get('DRT_THREADS')} | KLayout={config_dict.get('KLAYOUT_DRC_THREADS')} | STA={config_dict.get('STA_THREADS')} | Corners={'2 (TT+FF)' if 'STA_CORNERS' in config_dict else 'All 9 PDK corners'}",
    )
    if resolved_sdc:
        print_info("Custom SDC", f"{resolved_sdc.relative_to(project_root) if resolved_sdc.is_relative_to(project_root) else resolved_sdc}")
    if resolved_pin_cfg:
        print_info("Pin Order Config", f"{resolved_pin_cfg.relative_to(project_root) if resolved_pin_cfg.is_relative_to(project_root) else resolved_pin_cfg}")
    print_info("Fanout / Delay-Cell Guard", f"MAX_FANOUT={max_fanout} | exclude_dly_buf={'ON' if exclude_delay_fanout else 'off'}")
    print_info("RTL File Count", f"{len(resolved_files)} file(s)" + (" (auto-inherited hierarchy)" if auto_deps and not filelist and len(resolved_files) > len(seed_files) else ""))
    rel_list = [str(p.relative_to(project_root) if p.is_relative_to(project_root) else p) for p in resolved_files]
    print_info("Resolved RTL Files", ", ".join(rel_list[:6]) + (f", ... (+{len(rel_list) - 6} more)" if len(rel_list) > 6 else ""))
    print_info("Clock Configuration", f"{effective_clk or 'None (Combinational)'} @ {clock_period} ns")
    print_info("Target PDK / SCL", f"{pdk} / {scl}")
    print_info("Run Working Dir", f"{module_run_dir}")
    print_info("Config File", f"{config_path}")
    print()

    if dry_run:
        print_success("Dry run complete. Configuration written to config.yaml.")
        return 0

    # 8. Check for librelane binary
    librelane_bin = shutil.which("librelane", path=env.get("PATH"))
    if not librelane_bin:
        print_error("LibreLane executable 'librelane' not found in PATH.")
        print("Please verify ./env.sh is sourced or exists.")
        return 1

    # 9. Construct LibreLane command
    cmd = [librelane_bin]
    if mode == "synthesis":
        cmd.extend(["--to", "Yosys.Synthesis"])
    elif mode == "sta":
        cmd.extend(["--to", "OpenROAD.STAPrePNR"])
    elif mode == "mid_pnr":
        cmd.extend(["--to", "OpenROAD.STAMidPNR-1"])
    if run_tag:
        cmd.extend(["--run-tag", run_tag])
    if extra_args:
        cmd.extend(extra_args)
    cmd.append("config.yaml")

    print(f"{DIM}Executing: {' '.join(cmd)} (in {module_run_dir}){RESET}\n")

    # 10. Execute LibreLane (1-row live dashboard by default, raw stream with -v/--verbose)
    log_tag = re.sub(r"[^A-Za-z0-9_.-]+", "_", run_tag) if run_tag else "latest"
    run_log_path = module_run_dir / f"run_{log_tag}.log"

    def _single_step_poller(job: BatchJob) -> str:
        return detect_librelane_step(module_run_dir, run_tag)

    def _single_result_parser(job: BatchJob) -> None:
        if job.rc != 0:
            job.status = "FAIL"
            job.error_hint = detect_librelane_step(module_run_dir, run_tag)
            return
        runs_dir_local = module_run_dir / "runs"
        latest_local = None
        if runs_dir_local.is_dir():
            if run_tag and (runs_dir_local / run_tag).is_dir():
                latest_local = runs_dir_local / run_tag
            else:
                rf = [d for d in runs_dir_local.iterdir() if d.is_dir()]
                if rf:
                    latest_local = max(rf, key=lambda p: p.stat().st_mtime)
        parts: List[str] = []
        tt_ws = None
        if latest_local:
            s_dirs = sorted(latest_local.glob("*-yosys-synthesis"))
            if s_dirs:
                st = parse_synthesis_stats(s_dirs[-1] / "reports" / "stat.json")
                if st:
                    nc = st.get("num_cells")
                    ar = st.get("area_um2")
                    if nc is not None:
                        parts.append(f"{nc/1e3:.1f}k cells" if nc >= 1000 else f"{nc} cells")
                    if ar is not None:
                        parts.append(f"{ar/1e3:.1f}k µm²")
            for sta_glob in ("*-openroad-stapostpnr", "*-openroad-stamidpnr-1", "*-openroad-staprepnr"):
                sta_dirs = sorted(latest_local.glob(sta_glob))
                if sta_dirs:
                    sta = parse_sta_metrics(sta_dirs[-1] / "state_out.json", clock_period)
                    if sta and "tt" in sta:
                        tt_ws = sta["tt"].get("ws")
                        fmax = sta["tt"].get("fmax_mhz")
                        if tt_ws is not None:
                            parts.append(f"WNS {tt_ws:+.2f}ns")
                        if fmax is not None:
                            parts.append(f"Fmax {fmax:.1f} MHz")
                        break
        job.result_summary = " | ".join(parts) if parts else "completed"
        job.status = "TIMING" if (tt_ws is not None and tt_ws < 0.0) else "PASS"

    def _single_tailer(job: BatchJob, n: int) -> List[str]:
        return tail_log_lines(
            job.log_path,
            max_lines=n,
            filter_fn=lambda ln: not ln.startswith(("───", "═══", "---")),
        )

    single_job = BatchJob(
        name=design_name,
        cwd=module_run_dir,
        env=env,
        cmd=cmd,
        log_path=run_log_path,
    )
    batch_res = BatchRunner(
        [single_job],
        BatchConfig(
            title=f"LibreLane Flow ({mode})",
            item_header="Module",
            max_jobs=1,
            fail_fast=True,
            poll_interval=0.5,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=verbose,
            verbose_passthrough=True,
            project_root=project_root,
            step_poller=_single_step_poller,
            result_parser=_single_result_parser,
            output_tailer=_single_tailer,
        ),
    ).run()

    if batch_res.interrupted:
        return 130
    ret_code = single_job.rc

    # 11. Post-Run Summary
    runs_dir = module_run_dir / "runs"
    latest_run = None
    if runs_dir.is_dir():
        if run_tag and (runs_dir / run_tag).is_dir():
            latest_run = runs_dir / run_tag
        else:
            run_folders = [d for d in runs_dir.iterdir() if d.is_dir()]
            if run_folders:
                latest_run = max(run_folders, key=lambda p: p.stat().st_mtime)

    if ret_code != 0:
        print_error(f"LibreLane execution failed with return code {ret_code}.")
        if not verbose:
            print_failure_report(batch_res, project_root=project_root)
        if latest_run:
            err_log = latest_run / "error.log"
            flow_log = latest_run / "flow.log"
            if err_log.is_file() and err_log.stat().st_size > 0:
                print(f"Error Log Preview:\n{RED}{err_log.read_text()[:1000]}{RESET}")
            print(f"Full flow log: {rel_path_str(flow_log, project_root)}")
        return ret_code

    print_success(f"LibreLane {mode} flow completed successfully!")

    if latest_run:
        final_dir = latest_run / "final"
        flow_log = latest_run / "flow.log"
        print(f"{BOLD}Artifacts & Results:{RESET}")
        print_info("Run Output Directory", f"{latest_run}")
        print_info("Flow Log", f"{flow_log}")

        synth_dirs = sorted(latest_run.glob("*-yosys-synthesis"))
        synth_dir = synth_dirs[-1] if synth_dirs else (latest_run / "01-yosys-synthesis")
        stat_json = synth_dir / "reports" / "stat.json"
        netlist = synth_dir / f"{design_name}.nl.v"
        stats = parse_synthesis_stats(stat_json)

        if stats:
            print(f"\n{BOLD}{CYAN}--- Synthesis Metrics Summary ---{RESET}")
            print_info("Total Standard Cells", f"{BOLD}{stats['num_cells']}{RESET}")
            print_info("Total Area", f"{BOLD}{stats['area_um2']:.2f} µm²{RESET}")
            print_info("Total Wires", f"{stats['num_wires']}")
            print_info("Total Ports", f"{stats['num_ports']}")
            if netlist.is_file():
                print_info("Synthesized Netlist", f"{netlist}")

        for sta_glob, sta_title in (
            ("*-openroad-staprepnr", "Pre-PnR Static Timing Summary"),
            ("*-openroad-stamidpnr-1", "Mid-PnR Buffered + CTS Timing Summary"),
            ("*-openroad-stapostpnr", "Post-PnR Routed Signoff Timing Summary"),
        ):
            sta_dirs = sorted(latest_run.glob(sta_glob))
            if sta_dirs:
                sta_dir = sta_dirs[-1]
                sta_metrics = parse_sta_metrics(sta_dir / "state_out.json", clock_period)
                if sta_metrics:
                    print(f"\n{BOLD}{CYAN}--- {sta_title} (Target: {clock_period:.2f} ns / {1000.0/clock_period:.1f} MHz) ---{RESET}")
                    for tag, label in (("tt", "TT (25C, 1.80V)"), ("ss", "SS (100C, 1.60V)")):
                        if tag in sta_metrics:
                            m = sta_metrics[tag]
                            r2r_str = f" | R2R Slack: {m['r2r_ws']:+.3f} ns" if m["r2r_ws"] is not None else ""
                            fmax_str = f" | Est. Fmax: {BOLD}{m['fmax_mhz']:.1f} MHz{RESET}" if m["fmax_mhz"] else ""
                            print_info(label, f"Setup WS: {m['ws']:+.3f} ns{r2r_str}{fmax_str}")
                    summary_rpt = sta_dir / "summary.rpt"
                    if summary_rpt.is_file():
                        print_info("STA Summary Report", f"{summary_rpt}")

        if mode == "entire" and final_dir.is_dir():
            print(f"\n{BOLD}{CYAN}--- Signoff Artifacts ---{RESET}")
            gds_files = list(final_dir.glob("**/*.gds"))
            lef_files = list(final_dir.glob("**/*.lef"))
            if gds_files:
                print_info("GDSII Layout", f"{gds_files[0]}")
            if lef_files:
                print_info("LEF View", f"{lef_files[0]}")
            print_info("Final Views Folder", f"{final_dir}")

    print()
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Automated LibreLane Runner for explicitly specified Verilog module(s).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Interactively choose Test Run vs Production, Clock, and Flow Mode:
  %(prog)s rtl/Execute/ALU.sv

  # Explicit test run (git-ignored, output to LibreLane/ALU/test_run/):
  %(prog)s rtl/Execute/ALU.sv --test --synth --no-clock

  # Explicit production run (tracked by git, output to LibreLane/ALU/run/):
  %(prog)s rtl/Execute/ALU.sv --prod --synth --no-clock

  # Sequential module test run with clock:
  %(prog)s rtl/Decode/RegFile.sv --test --clock clk --synth

  # Multiple files with explicit top-level module:
  %(prog)s rtl/Execute/RV32M.sv rtl/Execute/SRT_Radix4_Divider.sv -m RV32M --test --clock clk
        """,
    )

    parser.add_argument(
        "files",
        nargs="*",
        help="Target RTL module name (e.g. 'FPU') or Verilog/SystemVerilog file path(s).",
    )
    parser.add_argument(
        "-f",
        "--file",
        dest="flag_file",
        help="Primary Verilog file or RTL module name (alternative to positional argument).",
    )
    parser.add_argument(
        "-F",
        "--filelist",
        dest="filelist",
        help="Path to an RTL filelist (.f, e.g. .vscode/rtl.f).",
    )
    parser.add_argument(
        "--exclude",
        action="append",
        default=[],
        help="Exclude file(s) matching substring from --filelist or auto-hierarchy (repeatable).",
    )
    parser.add_argument(
        "-m",
        "--module",
        "--top",
        dest="module_name",
        help="Explicit design / module name (can be passed alone to auto-resolve hierarchy).",
    )
    parser.add_argument(
        "--no-auto-deps",
        dest="no_auto_deps",
        action="store_true",
        help="Disable automatic package/submodule hierarchy inheritance (use only explicitly passed files).",
    )

    slang_group = parser.add_mutually_exclusive_group()
    slang_group.add_argument(
        "--slang",
        "--use-slang",
        dest="use_slang",
        action="store_true",
        default=None,
        help="Force-enable LibreLane's SystemVerilog slang frontend (auto-enabled for .sv files).",
    )
    slang_group.add_argument(
        "--no-slang",
        dest="no_slang",
        action="store_true",
        help="Disable LibreLane's SystemVerilog slang frontend even for .sv files.",
    )

    # Test run vs Production run
    test_group = parser.add_mutually_exclusive_group()
    test_group.add_argument(
        "--test",
        "--test-run",
        dest="is_test",
        action="store_true",
        default=None,
        help="Mark as test run: outputs to LibreLane/<module>/test_run/ (ignored by git).",
    )
    test_group.add_argument(
        "--no-test",
        "--prod",
        "--production",
        dest="is_prod",
        action="store_true",
        default=None,
        help="Mark as production run: outputs to LibreLane/<module>/run/ (tracked by git).",
    )

    flow_group = parser.add_mutually_exclusive_group()
    flow_group.add_argument(
        "--synth",
        "--synthesis",
        dest="synth_only",
        action="store_true",
        help="Run synthesis only (stops at Yosys.Synthesis).",
    )
    flow_group.add_argument(
        "--sta",
        "--synth-sta",
        dest="sta_mode",
        action="store_true",
        help="Run synthesis + pre-PnR static timing analysis (stops at OpenROAD.STAPrePNR).",
    )
    flow_group.add_argument(
        "--mid-pnr",
        "--mid_pnr",
        dest="mid_pnr_mode",
        action="store_true",
        help="Run through post-RepairDesign + CTS buffered STA (stops at OpenROAD.STAMidPNR-1).",
    )
    flow_group.add_argument(
        "--full",
        "--entire",
        dest="entire_flow",
        action="store_true",
        help="Run the entire RTL-to-GDSII LibreLane flow.",
    )

    clock_group = parser.add_mutually_exclusive_group()
    clock_group.add_argument(
        "--clock",
        "--clock-port",
        dest="clock_port",
        help="Clock port name (e.g. 'clk').",
    )
    clock_group.add_argument(
        "--no-clock",
        action="store_true",
        help="Specify that the module is combinational (no clock).",
    )

    parser.add_argument(
        "--clock-period",
        type=float,
        default=10.0,
        help="Clock period in nanoseconds (default: 10.0 ns / 100MHz).",
    )
    parser.add_argument(
        "--core-util",
        type=int,
        default=40,
        help="FP_CORE_UTIL core utilization percentage (default: 40).",
    )
    parser.add_argument(
        "--density",
        type=float,
        default=0.50,
        help="PL_TARGET_DENSITY_PCT target placement density (fraction 0.0-1.0 or percentage 1-100, default: 0.50 -> 50%%).",
    )
    tier_group = parser.add_mutually_exclusive_group()
    tier_group.add_argument(
        "--tier1",
        "--fast",
        "--battery",
        dest="tier1",
        action="store_true",
        help="Tier 1 (Battery / Best Efficiency): fast mid-PnR estimate, 2 corners (TT+FF), capped threads (DRT/KLayout=6, STA=2), DELAY 4 + Booth.",
    )
    tier_group.add_argument(
        "--pass1",
        dest="pass1",
        action="store_true",
        help="Phase 5.5 Pass 1: fast 2-corner (TT+FF) full RTL-to-GDSII through DRT, DRC, LVS, and PSM.",
    )
    tier_group.add_argument(
        "--tier2",
        "--full-opt",
        "--signoff",
        dest="tier2",
        action="store_true",
        help="Tier 2 (Plugged-In 80W Full Bore): full RTL-to-GDSII, all 9 PDK corners across all stages, ABC buffering/sizing, timing-driven GPL, 100%% TNS post-CTS & post-GRT resizer, full 16-core DRT/KLayout, RAM-safe STA.",
    )
    parser.add_argument(
        "--macro",
        dest="user_macros",
        action="append",
        default=[],
        help="Hardened LibreLane child macro to blackbox & place, as <ModName> or <ModName>:<run_tag> (repeatable).",
    )
    parser.add_argument(
        "--hierarchical",
        action="store_true",
        help="Auto-expand known Phase 5.5 hierarchical macro lists & floorplans (FP_ExecCluster, RISCV_Core_Tile, RISCV_SoC_Top).",
    )
    parser.add_argument(
        "--macro-tag",
        dest="macro_tag",
        default=None,
        help="Default run tag when resolving hardened child macro artifacts under LibreLane/<Mod>/{run,test_run}/runs/<tag>/final/.",
    )
    parser.add_argument(
        "--pdn-mode",
        dest="pdn_mode",
        choices=("auto", "met4_only", "ring_met5", "top_ring", "default"),
        default="auto",
        help="3-tier Sky130 hierarchical PDN mode (default: auto-select per Phase 5.5 block tier).",
    )
    parser.add_argument(
        "--pdn-cfg",
        dest="pdn_cfg_path",
        default=None,
        help="Explicit custom OpenROAD PDN_CFG Tcl script (default: auto-loads LibreLane/constraints/<DesignName>_pdn.tcl for top_ring).",
    )
    parser.add_argument(
        "--no-fixed-die",
        dest="no_fixed_die",
        action="store_true",
        help="Use relative FP_CORE_UTIL sizing instead of Phase 5.5 fixed DIE_AREA dimensions.",
    )
    parser.add_argument(
        "--perf",
        "--timing-opt",
        dest="perf_preset",
        action="store_true",
        help="Legacy high-Fmax preset: SYNTH_STRATEGY='DELAY 4', SYNTH_MUL_BOOTH=true, PL_TIMING_DRIVEN=true, RUN_POST_GRT_RESIZER_TIMING=true.",
    )
    parser.add_argument(
        "--abc-buffering",
        dest="synth_abc_buffering",
        action="store_true",
        help="Enable Yosys/ABC buffering during synthesis (SYNTH_ABC_BUFFERING: true).",
    )
    parser.add_argument(
        "--synth-sizing",
        dest="synth_sizing",
        action="store_true",
        help="Enable Yosys/ABC gate sizing during synthesis (SYNTH_SIZING: true).",
    )
    parser.add_argument(
        "--sdc",
        dest="sdc_path",
        default=None,
        help="Explicit custom SDC file for PNR_SDC_FILE & SIGNOFF_SDC_FILE (default: auto-loads LibreLane/constraints/<DesignName>.sdc if present).",
    )
    parser.add_argument(
        "--no-custom-sdc",
        dest="no_custom_sdc",
        action="store_true",
        help="Ignore LibreLane/constraints/<DesignName>.sdc and fall back to LibreLane base.sdc.",
    )
    parser.add_argument(
        "--pin-order",
        dest="pin_order_path",
        default=None,
        help="Explicit FP_PIN_ORDER_CFG file (default: auto-loads LibreLane/constraints/<DesignName>_pins.cfg if present).",
    )
    parser.add_argument(
        "--no-pin-order",
        dest="no_pin_order",
        action="store_true",
        help="Ignore LibreLane/constraints/<DesignName>_pins.cfg and use automatic I/O placement.",
    )
    parser.add_argument(
        "--hierarchy-mode",
        dest="hierarchy_mode",
        choices=("keep", "flatten", "deferred_flatten"),
        default="keep",
        help="Yosys SYNTH_HIERARCHY_MODE (default: keep, for readable timing nets and per-submodule stats).",
    )
    parser.add_argument(
        "--synth-strategy",
        dest="synth_strategy",
        default=None,
        help="Override Yosys SYNTH_STRATEGY (e.g. 'DELAY 4', 'AREA 0').",
    )
    parser.add_argument(
        "--booth",
        dest="synth_mul_booth",
        action="store_true",
        help="Enable Yosys Booth multiplier synthesis (SYNTH_MUL_BOOTH: true).",
    )
    parser.add_argument(
        "--timing-driven",
        dest="pl_timing_driven",
        action="store_true",
        help="Enable timing-driven global placement (PL_TIMING_DRIVEN: true).",
    )
    parser.add_argument(
        "--post-grt-resizer",
        dest="post_grt_resizer",
        action="store_true",
        help="Enable post-global-route timing resizer (RUN_POST_GRT_RESIZER_TIMING: true).",
    )
    parser.add_argument(
        "--max-fanout",
        dest="max_fanout",
        type=int,
        default=24,
        help="MAX_FANOUT_CONSTRAINT (default: 24).",
    )
    parser.add_argument(
        "--allow-delay-fanout",
        dest="allow_delay_fanout",
        action="store_true",
        help="Do not add Sky130 clkdlybuf*/dlymetal6s4s_1 to EXTRA_EXCLUDED_CELLS.",
    )
    parser.add_argument(
        "--tt-only",
        "--fast-tt",
        dest="tt_only",
        action="store_true",
        help="Fast nom_tt preset: restrict STA_CORNERS to [nom_tt, min_ff], RSZ_CORNERS to [nom_tt], cap resizer TNS at 50%%, and enable multi-threaded DRT/STA.",
    )
    sram_group = parser.add_mutually_exclusive_group()
    sram_group.add_argument(
        "--sky130-sram",
        dest="sky130_sram",
        action="store_true",
        default=None,
        help="Bind sram_sp_* wrappers to compiled Sky130 OpenRAM macros (auto-enabled when sram_macros_behav.sv is used).",
    )
    sram_group.add_argument(
        "--behav-sram",
        dest="sky130_sram",
        action="store_false",
        help="Force behavioral flip-flop SRAM synthesis instead of Sky130 OpenRAM macros.",
    )
    parser.add_argument(
        "--run-dir",
        help="Override run directory path.",
    )
    parser.add_argument(
        "--tag",
        dest="run_tag",
        help="Custom run tag/name for LibreLane.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Create run directory and config.yaml without executing LibreLane.",
    )
    parser.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Stream raw LibreLane output directly instead of the 1-line live dashboard.",
    )

    args, unknown = parser.parse_known_args()

    input_files = list(args.files)
    if args.flag_file:
        input_files.insert(0, args.flag_file)

    if not input_files and not args.filelist and not args.module_name:
        parser.print_help()
        print_error("Specify an RTL module name (e.g. 'FPU'), Verilog file path(s), -m <Module>, or -F <filelist>.")
        sys.exit(1)

    extra_args = [arg for arg in unknown if arg != "--"]

    # Determine test run status
    is_test = None
    if args.is_test:
        is_test = True
    elif args.is_prod:
        is_test = False

    # Determine flow mode
    mode = None
    if args.synth_only:
        mode = "synthesis"
    elif args.sta_mode:
        mode = "sta"
    elif args.mid_pnr_mode:
        mode = "mid_pnr"
    elif args.entire_flow:
        mode = "entire"

    # Determine slang override (None = auto-detect from .sv files)
    use_slang_opt: Optional[bool] = None
    if args.use_slang:
        use_slang_opt = True
    elif args.no_slang:
        use_slang_opt = False

    # Resolve tier presets + explicit per-flag overrides
    tier: Optional[str] = None
    if args.tier1:
        tier = "tier1"
        if mode is None:
            mode = "mid_pnr"
    elif args.pass1:
        tier = "pass1"
        if mode is None:
            mode = "entire"
    elif args.tier2:
        tier = "tier2"
        if mode is None:
            mode = "entire"

    synth_strategy = args.synth_strategy or ("DELAY 4" if (args.perf_preset or tier in ("tier1", "pass1", "tier2")) else None)
    synth_mul_booth = args.synth_mul_booth or args.perf_preset or (tier in ("tier1", "pass1", "tier2"))
    synth_abc_buffering = args.synth_abc_buffering or (tier == "tier2")
    synth_sizing = args.synth_sizing or (tier == "tier2")
    pl_timing_driven = args.pl_timing_driven or args.perf_preset or (tier in ("pass1", "tier2"))
    post_cts_resizer: Optional[bool] = None
    post_grt_design_repair: Optional[bool] = None
    if tier == "tier1":
        post_cts_resizer = False
        post_grt_design_repair = False
    elif tier in ("pass1", "tier2"):
        post_cts_resizer = True
        post_grt_design_repair = True
    post_grt_resizer = args.post_grt_resizer or args.perf_preset or (tier in ("pass1", "tier2"))

    ret = run_librelane(
        files=input_files,
        filelist=args.filelist,
        excludes=args.exclude,
        module_name=args.module_name,
        auto_deps=not args.no_auto_deps,
        is_test=is_test,
        mode=mode,
        clock_port=args.clock_port,
        no_clock=args.no_clock,
        clock_period=args.clock_period,
        core_util=args.core_util,
        density=args.density,
        use_slang=use_slang_opt,
        hierarchy_mode=args.hierarchy_mode,
        synth_strategy=synth_strategy,
        synth_mul_booth=synth_mul_booth,
        synth_abc_buffering=synth_abc_buffering,
        synth_sizing=synth_sizing,
        pl_timing_driven=pl_timing_driven,
        post_cts_resizer=post_cts_resizer,
        post_grt_design_repair=post_grt_design_repair,
        post_grt_resizer=post_grt_resizer,
        max_fanout=args.max_fanout,
        exclude_delay_fanout=not args.allow_delay_fanout,
        tt_only=args.tt_only,
        tier=tier,
        sdc_path=args.sdc_path,
        use_custom_sdc=not args.no_custom_sdc,
        pin_order_path=args.pin_order_path,
        use_custom_pin_order=not args.no_pin_order,
        sky130_sram=args.sky130_sram,
        user_macros=args.user_macros,
        hierarchical=args.hierarchical,
        macro_tag=args.macro_tag,
        pdn_mode=args.pdn_mode,
        pdn_cfg_path=args.pdn_cfg_path,
        use_fixed_die=not args.no_fixed_die,
        run_dir=args.run_dir,
        run_tag=args.run_tag,
        dry_run=args.dry_run,
        verbose=args.verbose,
        extra_args=extra_args,
    )
    sys.exit(ret)


if __name__ == "__main__":
    main()
