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
import sys
import json
import yaml
import shutil
import argparse
import subprocess
from pathlib import Path
from typing import List, Optional, Dict, Any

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
    """Interactively prompts the user to select between synthesis, synth+STA, or entire flow."""
    print(f"\n{BOLD}{CYAN}Select LibreLane Flow:{RESET}")
    print(f"  [{BOLD}1{RESET}] {BOLD}Synthesis only{RESET}   (Fast RTL -> Gate-level Netlist via Yosys)")
    print(f"  [{BOLD}2{RESET}] {BOLD}Synth + Pre-PnR STA{RESET} (Synthesis + OpenSTA timing / Fmax estimate)")
    print(f"  [{BOLD}3{RESET}] {BOLD}Entire flow{RESET}      (Full RTL -> Floorplan -> Placement -> CTS -> Route -> GDSII)")

    while True:
        try:
            choice = input(f"\nEnter choice [{BOLD}1{RESET}/2/3] (default: 1): ").strip().lower()
            if choice in ("", "1", "s", "synth", "synthesis"):
                return "synthesis"
            elif choice in ("2", "sta", "timing"):
                return "sta"
            elif choice in ("3", "f", "full", "entire"):
                return "entire"
            else:
                print(f"{YELLOW}Invalid selection. Please enter 1 (synth), 2 (synth+STA), or 3 (entire flow).{RESET}")
        except (KeyboardInterrupt, EOFError):
            print("\nAborted by user.")
            sys.exit(1)


def prompt_clock_port() -> Optional[str]:
    """Interactively prompts the user for the clock port name."""
    try:
        clk = input(f"Enter clock port name (press Enter for combinational / no clock): ").strip()
        return clk if clk else None
    except (KeyboardInterrupt, EOFError):
        print("\nAborted by user.")
        sys.exit(1)


def resolve_file(path_str: str, project_root: Path) -> Path:
    """Resolves an explicitly provided file path without guessing."""
    p = Path(path_str)
    # Check exact path as provided
    if p.is_file():
        return p.resolve()

    # Check relative to project root
    p_proj = project_root / path_str
    if p_proj.is_file():
        return p_proj.resolve()

    # Check inside 'rtl'
    p_rtl = project_root / "rtl" / path_str
    if p_rtl.is_file():
        return p_rtl.resolve()

    raise FileNotFoundError(f"Verilog file not found: '{path_str}'")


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

    config: Dict[str, Any] = {
        "DESIGN_NAME": design_name,
        "VERILOG_FILES": verilog_entries,
        "CLOCK_PERIOD": float(clock_period),
        "CLOCK_PORT": clock_port if clock_port else None,
        "FP_CORE_UTIL": int(core_util),
        "PL_TARGET_DENSITY_PCT": density_pct,
    }
    if use_slang:
        config["USE_SLANG"] = True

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
    is_test: Optional[bool] = None,
    mode: Optional[str] = None,
    clock_port: Optional[str] = None,
    no_clock: bool = False,
    clock_period: float = 10.0,
    core_util: int = 40,
    density: float = 0.50,
    use_slang: bool = False,
    pdk: str = "sky130A",
    scl: str = "sky130_fd_sc_hd",
    run_dir: Optional[str] = None,
    run_tag: Optional[str] = None,
    dry_run: bool = False,
    extra_args: Optional[List[str]] = None,
) -> int:
    """Executes the LibreLane flow for explicitly specified Verilog module(s)."""
    project_root = find_project_root()
    env = setup_environment(project_root)

    print_banner(
        "LibreLane ASIC Implementation Runner",
        f"Project Root: {project_root}"
    )

    # 1. Resolve specified Verilog files (and optional -F filelist) explicitly
    resolved_files: List[Path] = []
    if filelist:
        fl_path = Path(filelist)
        if not fl_path.is_file():
            fl_path = project_root / filelist
        try:
            resolved_files.extend(parse_filelist(fl_path, excludes=excludes))
        except FileNotFoundError as e:
            print_error(str(e))
            return 1

    for f_str in files:
        try:
            p = resolve_file(f_str, project_root)
            if p not in resolved_files:
                resolved_files.append(p)
        except FileNotFoundError as e:
            print_error(str(e))
            return 1

    if not resolved_files:
        print_error("No Verilog/SystemVerilog files resolved.")
        return 1

    primary_file = resolved_files[0]
    design_name = module_name or primary_file.stem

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
        # If not specified via flag, prompt user if in interactive terminal
        if sys.stdin.isatty():
            effective_clk = prompt_clock_port()
        else:
            effective_clk = None

    # 4. Flow mode selection (Synthesis only vs Synth+STA vs Entire Flow)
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
        elif mode in ("full", "entire", "2", "3"):
            mode = "entire"
        else:
            print_error(f"Unknown mode '{mode}'. Please specify 'synthesis', 'sta', or 'entire'.")
            return 1

    # 5. Setup Run Directory adhering to .gitignore rules
    if run_dir:
        module_run_dir = Path(run_dir).resolve()
    else:
        # LibreLane/<module_name>/test_run/ (ignored by git) or LibreLane/<module_name>/run/ (tracked)
        tool_module_dir = project_root / "LibreLane" / design_name
        folder_name = "test_run" if is_test else "run"
        module_run_dir = tool_module_dir / folder_name

    module_run_dir.mkdir(parents=True, exist_ok=True)
    ensure_gitignore(project_root)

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
        use_slang=use_slang,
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
    print_info("Flow Mode", f"{BOLD}{GREEN if mode in ('synthesis', 'sta') else CYAN}{mode.upper()}{RESET}")
    print_info("SystemVerilog Slang", f"{BOLD}{GREEN if use_slang else DIM}{'ENABLED (USE_SLANG: true)' if use_slang else 'disabled'}{RESET}")
    print_info("RTL File Count", f"{len(resolved_files)} file(s)")
    print_info("Primary Verilog File", f"{primary_file.relative_to(project_root) if primary_file.is_relative_to(project_root) else primary_file}")
    if len(resolved_files) > 1:
        extra_rtl = [str(p.relative_to(project_root) if p.is_relative_to(project_root) else p) for p in resolved_files[1:]]
        preview = ", ".join(extra_rtl[:5]) + (f", ... (+{len(extra_rtl) - 5} more)" if len(extra_rtl) > 5 else "")
        print_info("Additional RTL Files", preview)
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
    if run_tag:
        cmd.extend(["--run-tag", run_tag])
    if extra_args:
        cmd.extend(extra_args)
    cmd.append("config.yaml")

    print(f"{DIM}Executing: {' '.join(cmd)} (in {module_run_dir}){RESET}\n")

    # 10. Execute LibreLane
    try:
        proc = subprocess.run(cmd, cwd=str(module_run_dir), env=env)
        ret_code = proc.returncode
    except KeyboardInterrupt:
        print("\nFlow interrupted by user.")
        return 130
    except Exception as e:
        print_error(f"Failed to execute LibreLane: {e}")
        return 1

    # 11. Post-Run Summary
    runs_dir = module_run_dir / "runs"
    latest_run = None
    if runs_dir.is_dir():
        run_folders = [d for d in runs_dir.iterdir() if d.is_dir()]
        if run_folders:
            latest_run = max(run_folders, key=lambda p: p.stat().st_mtime)

    if ret_code != 0:
        print_error(f"LibreLane execution failed with return code {ret_code}.")
        if latest_run:
            err_log = latest_run / "error.log"
            flow_log = latest_run / "flow.log"
            if err_log.is_file() and err_log.stat().st_size > 0:
                print(f"Error Log Preview:\n{RED}{err_log.read_text()[:1000]}{RESET}")
            print(f"Full log available at: {flow_log}")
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

        sta_dirs = sorted(latest_run.glob("*-openroad-staprepnr"))
        if sta_dirs:
            sta_dir = sta_dirs[-1]
            sta_metrics = parse_sta_metrics(sta_dir / "state_out.json", clock_period)
            if sta_metrics:
                print(f"\n{BOLD}{CYAN}--- Pre-PnR Static Timing Summary (Target: {clock_period:.2f} ns / {1000.0/clock_period:.1f} MHz) ---{RESET}")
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
        help="Path(s) to the Verilog / SystemVerilog file(s).",
    )
    parser.add_argument(
        "-f",
        "--file",
        dest="flag_file",
        help="Primary Verilog file (alternative to positional argument).",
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
        help="Exclude file(s) matching substring from --filelist (repeatable).",
    )
    parser.add_argument(
        "-m",
        "--module",
        "--top",
        dest="module_name",
        help="Explicit design / module name (defaults to file stem, e.g. ALU.sv -> ALU).",
    )
    parser.add_argument(
        "--slang",
        "--use-slang",
        dest="use_slang",
        action="store_true",
        help="Enable LibreLane's SystemVerilog slang frontend (USE_SLANG: true).",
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

    args, unknown = parser.parse_known_args()

    input_files = list(args.files)
    if args.flag_file:
        input_files.insert(0, args.flag_file)

    if not input_files and not args.filelist:
        parser.print_help()
        print_error("You must explicitly specify Verilog file path(s) or --filelist (-F).")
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
    elif args.entire_flow:
        mode = "entire"

    ret = run_librelane(
        files=input_files,
        filelist=args.filelist,
        excludes=args.exclude,
        module_name=args.module_name,
        is_test=is_test,
        mode=mode,
        clock_port=args.clock_port,
        no_clock=args.no_clock,
        clock_period=args.clock_period,
        core_util=args.core_util,
        density=args.density,
        use_slang=args.use_slang,
        run_dir=args.run_dir,
        run_tag=args.run_tag,
        dry_run=args.dry_run,
        extra_args=extra_args,
    )
    sys.exit(ret)


if __name__ == "__main__":
    main()
