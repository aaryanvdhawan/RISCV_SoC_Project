#!/usr/bin/env python3
"""
scripts/run_librelane_batch.py - Parallel LibreLane Batch Dispatcher & Live Progress Tracker

Runs multiple independent LibreLane module flows concurrently with:
  - Bounded worker pool (`-j N`, default: 4) so CPU/RAM stay controlled
  - Live multi-row ANSI progress dashboard (current LibreLane step + elapsed time per module)
  - Per-module isolated log files (`LibreLane/<Mod>/{test_run|run}/batch_<tag>.log`)
  - Clean Ctrl+C process-group teardown (no orphan Yosys/OpenROAD processes)
  - Consolidated post-run PPA summary table (Cells, Area, TT WNS, R2R WNS, Est. Fmax)

Examples:
  ./flow.py batch --preset phase4 -j 4 --test --tier1 --clock clk --tag p4d_tier1
  ./flow.py batch --preset phase4-leaf -j 3 --test --tier1 --clock clk --tag p4d_leaf
  ./flow.py batch BranchPredictor FetchBuffer ROB LSQ -j 4 --test --tier1 --clock clk --tag p4d_tier1
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from flow_utils import (  # noqa: E402
    BOLD,
    CYAN,
    DIM,
    GREEN,
    RED,
    RESET,
    YELLOW,
    parse_synthesis_stats,
    print_banner,
    print_error,
    print_info,
    print_success,
    print_warning,
    setup_environment,
)
from run_librelane import parse_sta_metrics  # noqa: E402

PRESETS: Dict[str, List[str]] = {
    "phase4": [
        "BranchPredictor",
        "FetchBuffer",
        "RenameUnit",
        "IssueQueue",
        "ROB",
        "PRF_INT",
        "PRF_FP",
        "LSQ",
        "INT_ExecCluster",
        "FP_ExecCluster",
        "L1I_Cache",
        "L1D_Cache_64",
    ],
    "phase4-stdcell": [
        "BranchPredictor",
        "FetchBuffer",
        "RenameUnit",
        "IssueQueue",
        "ROB",
        "PRF_INT",
        "PRF_FP",
        "LSQ",
        "INT_ExecCluster",
        "FP_ExecCluster",
    ],
    "phase4-leaf": [
        "ACU_Core",
        "FMA_Core",
        "DIV_SQRT_Core",
        "RV32M",
        "L1I_Cache",
        "L1D_Cache_64",
        "L2_Cache",
    ],
}

RE_STEP_DIR = re.compile(r"^(\d+)-(.+)$")
RE_STEP_LOG = re.compile(r"Running\s+([A-Za-z0-9_.\-]+)")


@dataclass
class BatchJob:
    target: str
    design_name: str = ""
    work_dir: Optional[Path] = None
    log_path: Optional[Path] = None
    run_tag: str = ""
    status: str = "QUEUED"  # QUEUED, PREP, RUNNING, PASS, TIMING, FAIL
    step: str = "-"
    rc: int = -1
    start_time: float = 0.0
    end_time: float = 0.0
    proc: Optional[subprocess.Popen] = None
    log_fh: Optional[object] = None
    error_hint: str = ""
    # Live / peak process-group memory usage (MB)
    rss_mb: float = 0.0
    peak_rss_mb: float = 0.0
    # Parsed PPA metrics
    num_cells: Optional[int] = None
    area_um2: Optional[float] = None
    tt_ws: Optional[float] = None
    tt_r2r_ws: Optional[float] = None
    tt_fmax: Optional[float] = None
    sta_stage: str = ""

    def elapsed(self) -> float:
        if self.start_time <= 0:
            return 0.0
        end = self.end_time if self.end_time > 0 else time.monotonic()
        return max(0.0, end - self.start_time)


def fmt_duration(sec: float) -> str:
    s = int(sec)
    m, s = divmod(s, 60)
    h, m = divmod(m, 60)
    if h > 0:
        return f"{h:d}:{m:02d}:{s:02d}"
    return f"{m:02d}:{s:02d}"


def fmt_mem(mb: float, is_peak: bool = False) -> str:
    if mb <= 0.0:
        return "-"
    prefix = "pk " if is_peak else ""
    if mb >= 1024.0:
        return f"{prefix}{mb / 1024.0:.2f}G"
    return f"{prefix}{mb:.0f}M"


def sample_pgid_rss_mb(target_pgids: set) -> Dict[int, float]:
    """Sum VmRSS (MB) across all Linux processes belonging to each target process group."""
    totals: Dict[int, float] = {pg: 0.0 for pg in target_pgids}
    if not target_pgids:
        return totals
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return totals
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat_txt = (entry / "stat").read_text(encoding="utf-8", errors="ignore")
            rparen = stat_txt.rfind(")")
            if rparen < 0:
                continue
            fields = stat_txt[rparen + 2:].split()
            if len(fields) < 3:
                continue
            pgid = int(fields[2])
            if pgid not in totals:
                continue
            status_txt = (entry / "status").read_text(encoding="utf-8", errors="ignore")
            for line in status_txt.splitlines():
                if line.startswith("VmRSS:"):
                    parts = line.split()
                    if len(parts) >= 2:
                        totals[pgid] += int(parts[1]) / 1024.0
                    break
        except (OSError, ValueError):
            continue
    return totals


def resolve_design_name(target: str) -> str:
    p = Path(target)
    if p.suffix in (".sv", ".v"):
        stem = p.stem
        if stem == "L1_Instr_cache":
            return "L1I_Cache"
        return stem
    return target


def detect_latest_step(job: BatchJob) -> str:
    """Inspect runs/<tag>/ step folders (fast, non-intrusive) to find current LibreLane stage."""
    if not job.work_dir:
        return job.step
    runs_dir = job.work_dir / "runs"
    if not runs_dir.is_dir():
        return "starting"

    run_dir: Optional[Path] = None
    if job.run_tag and (runs_dir / job.run_tag).is_dir():
        run_dir = runs_dir / job.run_tag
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


def parse_job_metrics(job: BatchJob, clock_period: float) -> None:
    if not job.work_dir:
        return
    runs_dir = job.work_dir / "runs"
    if not runs_dir.is_dir():
        return

    run_dir: Optional[Path] = None
    if job.run_tag and (runs_dir / job.run_tag).is_dir():
        run_dir = runs_dir / job.run_tag
    else:
        cands = [d for d in runs_dir.iterdir() if d.is_dir()]
        if cands:
            run_dir = max(cands, key=lambda d: d.stat().st_mtime)
    if not run_dir:
        return

    synth_dirs = sorted(run_dir.glob("*-yosys-synthesis"))
    if synth_dirs:
        stats = parse_synthesis_stats(synth_dirs[-1] / "reports" / "stat.json")
        if stats:
            job.num_cells = stats.get("num_cells")
            job.area_um2 = stats.get("area_um2")

    # Prefer the latest available STA stage (post-PnR > mid-PnR > pre-PnR)
    for sta_glob, label in (
        ("*-openroad-stapostpnr", "Post-PnR"),
        ("*-openroad-stamidpnr-1", "Mid-PnR"),
        ("*-openroad-staprepnr", "Pre-PnR"),
    ):
        sta_dirs = sorted(run_dir.glob(sta_glob))
        if sta_dirs:
            sta = parse_sta_metrics(sta_dirs[-1] / "state_out.json", clock_period)
            if sta and "tt" in sta:
                tt = sta["tt"]
                job.tt_ws = tt.get("ws")
                job.tt_r2r_ws = tt.get("r2r_ws")
                job.tt_fmax = tt.get("fmax_mhz")
                job.sta_stage = label
                break


def build_librelane_cmd(librelane_bin: str, mode: str, run_tag: str, extra_args: List[str]) -> List[str]:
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
    return cmd


def status_badge(status: str) -> str:
    if status == "PASS":
        return f"{BOLD}{GREEN}PASS   {RESET}"
    if status == "TIMING":
        return f"{BOLD}{YELLOW}TIMING {RESET}"
    if status == "FAIL":
        return f"{BOLD}{RED}FAIL   {RESET}"
    if status == "RUNNING":
        return f"{BOLD}{CYAN}RUNNING{RESET}"
    if status == "PREP":
        return f"{YELLOW}PREP   {RESET}"
    return f"{DIM}QUEUED {RESET}"


def render_dashboard(jobs: List[BatchJob], max_jobs: int, wall_start: float, is_tty: bool, prev_lines: int) -> int:
    done_cnt = sum(1 for j in jobs if j.status in ("PASS", "TIMING", "FAIL"))
    pass_cnt = sum(1 for j in jobs if j.status == "PASS")
    timing_cnt = sum(1 for j in jobs if j.status == "TIMING")
    fail_cnt = sum(1 for j in jobs if j.status == "FAIL")
    run_cnt = sum(1 for j in jobs if j.status == "RUNNING")
    active_mem_mb = sum(j.rss_mb for j in jobs if j.status == "RUNNING")

    term_cols = shutil.get_terminal_size((120, 40)).columns
    prefix_w = 18 + 1 + 7 + 1 + 6 + 1 + 8 + 2  # Module + Status + Time + RAM + spacing = 44
    avail_w = max(24, term_cols - prefix_w - 1)
    rule_w = min(max(78, term_cols - 1), 118)

    header = (
        f"{BOLD}{CYAN}LibreLane Parallel Batch{RESET} "
        f"[workers={run_cnt}/{max_jobs} | done={done_cnt}/{len(jobs)} | "
        f"{GREEN}pass={pass_cnt}{RESET} | "
        f"{YELLOW if timing_cnt else DIM}timing={timing_cnt}{RESET} | "
        f"{RED if fail_cnt else DIM}fail={fail_cnt}{RESET} | "
        f"ram={fmt_mem(active_mem_mb)} | wall={fmt_duration(time.monotonic() - wall_start)}]"
    )

    lines = [
        header,
        f"{DIM}{'Module':<18} {'Status':<7} {'Time':>6} {'RAM':>8}  {'Current Step / Result'}{RESET}",
        f"{DIM}{'-' * rule_w}{RESET}",
    ]
    for j in jobs:
        if j.status == "RUNNING":
            ram_s = fmt_mem(j.rss_mb, is_peak=False)
        elif j.peak_rss_mb > 0.0:
            ram_s = fmt_mem(j.peak_rss_mb, is_peak=True)
        else:
            ram_s = "-"

        step_txt = j.step
        if j.status in ("PASS", "TIMING"):
            full_parts = []
            med_parts = []
            tiny_parts = []
            if j.num_cells is not None:
                full_parts.append(f"{j.num_cells/1e3:.1f}k cells" if j.num_cells >= 1000 else f"{j.num_cells} cells")
                med_parts.append(f"{j.num_cells/1e3:.1f}k" if j.num_cells >= 1000 else f"{j.num_cells}")
            if j.area_um2 is not None:
                full_parts.append(f"{j.area_um2/1e3:.1f}k µm²")
                med_parts.append(f"{j.area_um2/1e3:.0f}kµm²")
                tiny_parts.append(f"{j.area_um2/1e3:.0f}kµm²")
            if j.tt_ws is not None:
                full_parts.append(f"WNS {j.tt_ws:+.2f}ns")
                med_parts.append(f"{j.tt_ws:+.2f}ns")
                tiny_parts.append(f"{j.tt_ws:+.2f}ns")
            if j.tt_fmax is not None:
                full_parts.append(f"Fmax {j.tt_fmax:.1f} MHz")
                med_parts.append(f"{j.tt_fmax:.1f}MHz")
                tiny_parts.append(f"{j.tt_fmax:.1f}MHz")

            step_txt = " | ".join(full_parts) if full_parts else "completed"
            if len(step_txt) > avail_w and med_parts:
                step_txt = " | ".join(med_parts)
            if len(step_txt) > avail_w and tiny_parts:
                step_txt = " | ".join(tiny_parts)
        elif j.status == "FAIL":
            step_txt = f"rc={j.rc} ({j.error_hint or 'see log'})"

        if len(step_txt) > avail_w:
            step_txt = step_txt[: max(4, avail_w - 3)] + "..."
        lines.append(
            f"{j.design_name:<18} {status_badge(j.status)} {fmt_duration(j.elapsed()):>6} {ram_s:>8}  {step_txt}"
        )

    if is_tty:
        if prev_lines > 0:
            sys.stdout.write(f"\033[{prev_lines}F")
        for line in lines:
            sys.stdout.write(f"\033[2K{line}\n")
        sys.stdout.flush()
    return len(lines)


def print_final_summary(jobs: List[BatchJob], wall_sec: float, summary_path: Optional[Path]) -> None:
    print(f"\n{BOLD}{CYAN}{'=' * 106}{RESET}")
    print(f"{BOLD}{CYAN}  LibreLane Parallel Batch PPA Summary (Total Walltime: {fmt_duration(wall_sec)}){RESET}")
    print(f"{BOLD}{CYAN}{'=' * 106}{RESET}")
    print(
        f"{BOLD}{'Module':<18} {'Status':<6} {'Time':>7} {'PeakRAM':>8} {'Stage':<8} "
        f"{'Cells':>9} {'Area (kµm²)':>12} {'TT WNS':>9} {'R2R WNS':>9} {'Fmax (MHz)':>11}{RESET}"
    )
    print("-" * 106)

    md_lines = [
        f"# LibreLane Batch PPA Summary (`walltime = {fmt_duration(wall_sec)}`)",
        "",
        "| Module | Status | Runtime | Peak RAM | STA Stage | Stdcells | Area (kµm²) | TT WNS (ns) | R2R WNS (ns) | Est. Fmax (MHz) |",
        "| :--- | :---: | ---: | ---: | :---: | ---: | ---: | ---: | ---: | ---: |",
    ]

    for j in jobs:
        cells_s = f"{j.num_cells:,}" if j.num_cells is not None else "—"
        area_s = f"{j.area_um2 / 1e3:,.1f}" if j.area_um2 is not None else "—"
        ws_s = f"{j.tt_ws:+.3f}" if j.tt_ws is not None else "—"
        r2r_s = f"{j.tt_r2r_ws:+.3f}" if j.tt_r2r_ws is not None else "—"
        fmax_s = f"{j.tt_fmax:.1f}" if j.tt_fmax is not None else "—"
        ram_s = fmt_mem(j.peak_rss_mb, is_peak=False) if j.peak_rss_mb > 0.0 else "—"
        stage_s = j.sta_stage or "—"
        st_color = GREEN if j.status == "PASS" else (YELLOW if j.status == "TIMING" else RED)
        print(
            f"{j.design_name:<18} {st_color}{j.status:<6}{RESET} {fmt_duration(j.elapsed()):>7} {ram_s:>8} "
            f"{stage_s:<8} {cells_s:>9} {area_s:>12} {ws_s:>9} {r2r_s:>9} {fmax_s:>11}"
        )
        md_lines.append(
            f"| `{j.design_name}` | **{j.status}** | {fmt_duration(j.elapsed())} | {ram_s} | {stage_s} | "
            f"{cells_s} | {area_s} | {ws_s} | {r2r_s} | {fmax_s} |"
        )

    print("-" * 106)
    timing_miss = [j for j in jobs if j.status == "TIMING"]
    failed = [j for j in jobs if j.status == "FAIL"]
    if timing_miss:
        print(f"\n{BOLD}{YELLOW}Timing Violations (rc=0, TT WNS < 0 ns):{RESET}")
        for j in timing_miss:
            fmax_note = f", Fmax={j.tt_fmax:.1f} MHz" if j.tt_fmax is not None else ""
            print(f"  - {j.design_name}: TT WNS={j.tt_ws:+.3f} ns{fmax_note} | log: {j.log_path}")
    if failed:
        print(f"\n{BOLD}{RED}Failed Runs (non-zero exit):{RESET}")
        for j in failed:
            print(f"  - {j.design_name}: rc={j.rc} | log: {j.log_path}")

    if summary_path:
        summary_path.parent.mkdir(parents=True, exist_ok=True)
        summary_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
        print_info("Saved PPA Table", str(summary_path))


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Run multiple LibreLane module flows in parallel with a live progress dashboard."
    )
    ap.add_argument(
        "targets",
        nargs="*",
        help="Module names or .sv file paths (e.g. BranchPredictor FetchBuffer ROB LSQ)",
    )
    ap.add_argument(
        "--preset",
        choices=sorted(PRESETS.keys()),
        help=f"Built-in module batch preset ({', '.join(sorted(PRESETS.keys()))})",
    )
    ap.add_argument(
        "-j",
        "--jobs",
        type=int,
        default=4,
        help="Maximum concurrent LibreLane runs (default: 4; recommended 3-4 for Tier 1 on 16-thread host)",
    )
    ap.add_argument("--test", "--test-run", dest="is_test", action="store_true", default=True,
                    help="Test run -> LibreLane/<mod>/test_run/ (default)")
    ap.add_argument("--prod", "--production", dest="is_prod", action="store_true",
                    help="Production run -> LibreLane/<mod>/run/")
    ap.add_argument("--tier1", "--fast", dest="tier1", action="store_true",
                    help="Tier 1 fast mid-PnR preset (2 corners, capped threads)")
    ap.add_argument("--tier2", "--full-opt", dest="tier2", action="store_true",
                    help="Tier 2 full signoff preset (all 9 corners)")
    ap.add_argument("--synth", dest="synth_only", action="store_true", help="Synthesis only")
    ap.add_argument("--sta", dest="sta_mode", action="store_true", help="Synthesis + Pre-PnR STA")
    ap.add_argument("--mid-pnr", dest="mid_pnr_mode", action="store_true", help="Mid-PnR + CTS STA")
    ap.add_argument("--full", dest="entire_flow", action="store_true", help="Full RTL-to-GDSII")
    ap.add_argument("--clock", "--clock-port", dest="clock_port", default="clk",
                    help="Clock port name (default: clk)")
    ap.add_argument("--no-clock", action="store_true", help="Combinational modules (no clock)")
    ap.add_argument("--clock-period", type=float, default=10.0, help="Target clock period in ns (default: 10.0)")
    ap.add_argument("--core-util", type=int, default=40, help="FP_CORE_UTIL (default: 40)")
    ap.add_argument("--density", type=float, default=0.50, help="PL_TARGET_DENSITY (default: 0.50)")
    ap.add_argument("--tag", dest="run_tag", default="batch_run", help="LibreLane --run-tag (default: batch_run)")
    ap.add_argument("--dry-run", action="store_true",
                    help="Generate all config.yaml files and print the batch queue without running librelane")

    args, unknown = ap.parse_known_args()
    extra_args = [a for a in unknown if a != "--"]

    raw_targets: List[str] = []
    if args.preset:
        raw_targets.extend(PRESETS[args.preset])
    raw_targets.extend(args.targets)

    # Deduplicate while preserving order
    seen = set()
    targets: List[str] = []
    for t in raw_targets:
        if t not in seen:
            seen.add(t)
            targets.append(t)

    if not targets:
        ap.print_help()
        print_error("Specify one or more modules/files or --preset phase4|phase4-stdcell|phase4-leaf.")
        return 1

    env = setup_environment(PROJECT_ROOT)
    is_test = not args.is_prod
    run_subdir = "test_run" if is_test else "run"

    # Determine flow mode (matching run_librelane.py defaults)
    mode = "mid_pnr"
    if args.synth_only:
        mode = "synthesis"
    elif args.sta_mode:
        mode = "sta"
    elif args.mid_pnr_mode:
        mode = "mid_pnr"
    elif args.entire_flow or (args.tier2 and not args.tier1):
        mode = "entire"
    elif args.tier1:
        mode = "mid_pnr"

    print_banner("LibreLane Parallel Batch Dispatcher", f"{len(targets)} module(s) | -j {args.jobs} | mode={mode} | tag={args.run_tag}")

    # Phase 1: Generate config.yaml for every target via run_librelane.py --dry-run
    run_ll_script = SCRIPT_DIR / "run_librelane.py"
    py_exe = shutil.which("python3", path=env.get("PATH", "")) or sys.executable
    jobs: List[BatchJob] = []

    print(f"{BOLD}Preparing config.yaml for {len(targets)} module(s)...{RESET}")
    for target in targets:
        design = resolve_design_name(target)
        prep_cmd = [
            py_exe,
            str(run_ll_script),
            target,
            "--test" if is_test else "--prod",
            "--clock-period",
            str(args.clock_period),
            "--core-util",
            str(args.core_util),
            "--density",
            str(args.density),
            "--tag",
            args.run_tag,
            "--dry-run",
        ]
        if args.no_clock:
            prep_cmd.append("--no-clock")
        else:
            prep_cmd.extend(["--clock", args.clock_port])
        if args.tier1:
            prep_cmd.append("--tier1")
        elif args.tier2:
            prep_cmd.append("--tier2")
        if args.synth_only:
            prep_cmd.append("--synth")
        elif args.sta_mode:
            prep_cmd.append("--sta")
        elif args.mid_pnr_mode:
            prep_cmd.append("--mid-pnr")
        elif args.entire_flow:
            prep_cmd.append("--full")

        proc = subprocess.run(prep_cmd, cwd=str(PROJECT_ROOT), env=env, capture_output=True, text=True)
        work_dir = PROJECT_ROOT / "LibreLane" / design / run_subdir
        log_path = work_dir / f"batch_{args.run_tag}.log"
        job = BatchJob(
            target=target,
            design_name=design,
            work_dir=work_dir,
            log_path=log_path,
            run_tag=args.run_tag,
        )
        if proc.returncode != 0 or not (work_dir / "config.yaml").is_file():
            job.status = "FAIL"
            job.rc = proc.returncode or 1
            job.error_hint = "config.yaml prep failed"
            print(f"  {RED}[PREP FAIL]{RESET} {design}: {proc.stderr.strip() or proc.stdout.strip()[:200]}")
        else:
            print(f"  {GREEN}[READY]{RESET}     {design:<20} -> {work_dir.relative_to(PROJECT_ROOT)}/config.yaml")
        jobs.append(job)

    if args.dry_run:
        ok_cnt = sum(1 for j in jobs if j.status == "QUEUED")
        print_success(f"Dry run complete: {ok_cnt}/{len(jobs)} module configs generated.")
        return 0 if ok_cnt == len(jobs) else 1

    librelane_bin = shutil.which("librelane", path=env.get("PATH", ""))
    if not librelane_bin:
        print_error("LibreLane executable 'librelane' not found in PATH (verify ./env.sh / Nix).")
        return 1

    # Phase 2: Dispatch up to -j N librelane processes concurrently & track progress
    max_workers = max(1, min(args.jobs, len(jobs)))
    wall_start = time.monotonic()
    is_tty = sys.stdout.isatty()
    prev_lines = 0
    print()

    def terminate_active():
        for j in jobs:
            if j.proc and j.proc.poll() is None:
                try:
                    os.killpg(os.getpgid(j.proc.pid), signal.SIGTERM)
                except OSError:
                    try:
                        j.proc.terminate()
                    except OSError:
                        pass
            if j.log_fh:
                try:
                    j.log_fh.close()
                except Exception:
                    pass

    try:
        while True:
            # 1. Sample live RSS for all active worker process groups
            active_pgids = {j.proc.pid for j in jobs if j.status == "RUNNING" and j.proc is not None}
            rss_by_pgid = sample_pgid_rss_mb(active_pgids)

            # 2. Reap finished jobs & update running metrics
            for j in jobs:
                if j.status == "RUNNING" and j.proc is not None:
                    cur_rss = rss_by_pgid.get(j.proc.pid, 0.0)
                    if cur_rss > 0.0:
                        j.rss_mb = cur_rss
                        if cur_rss > j.peak_rss_mb:
                            j.peak_rss_mb = cur_rss
                    rc = j.proc.poll()
                    if rc is not None:
                        j.end_time = time.monotonic()
                        j.rc = rc
                        j.rss_mb = 0.0
                        if j.log_fh:
                            j.log_fh.close()
                            j.log_fh = None
                        if rc == 0:
                            parse_job_metrics(j, args.clock_period)
                            if j.tt_ws is not None and j.tt_ws < 0.0:
                                j.status = "TIMING"
                            else:
                                j.status = "PASS"
                        else:
                            j.status = "FAIL"
                            j.error_hint = detect_latest_step(j)
                        if not is_tty:
                            wns_s = f" WNS={j.tt_ws:+.2f}ns" if j.tt_ws is not None else ""
                            fmax_s = f" Fmax={j.tt_fmax:.1f}MHz" if j.tt_fmax is not None else ""
                            print(
                                f"  [{j.status:<6}] {j.design_name:<18} ({fmt_duration(j.elapsed())}, "
                                f"peak={fmt_mem(j.peak_rss_mb)}){wns_s}{fmax_s}"
                            )
                    else:
                        j.step = detect_latest_step(j)

            # 2. Launch queued jobs up to max_workers
            active_cnt = sum(1 for j in jobs if j.status == "RUNNING")
            for j in jobs:
                if active_cnt >= max_workers:
                    break
                if j.status == "QUEUED" and j.work_dir and j.log_path:
                    cmd = build_librelane_cmd(librelane_bin, mode, args.run_tag, extra_args)
                    j.log_path.parent.mkdir(parents=True, exist_ok=True)
                    j.log_fh = open(j.log_path, "w", encoding="utf-8")
                    j.start_time = time.monotonic()
                    j.status = "RUNNING"
                    j.step = "starting"
                    j.proc = subprocess.Popen(
                        cmd,
                        cwd=str(j.work_dir),
                        env=env,
                        stdout=j.log_fh,
                        stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                    active_cnt += 1
                    if not is_tty:
                        print(f"  [START] {j.design_name:<20} -> {j.log_path.relative_to(PROJECT_ROOT)}")

            # 3. Redraw live dashboard
            if is_tty:
                prev_lines = render_dashboard(jobs, max_workers, wall_start, is_tty, prev_lines)

            # 4. Exit loop when no queued or running jobs remain
            if not any(j.status in ("QUEUED", "RUNNING") for j in jobs):
                break
            time.sleep(1.0)
    except KeyboardInterrupt:
        print_warning("Batch interrupted by user — terminating active LibreLane workers...")
        terminate_active()
        return 130

    wall_sec = time.monotonic() - wall_start
    summary_path = PROJECT_ROOT / "LibreLane" / "test_run" / f"batch_{args.run_tag}_summary.md"
    print_final_summary(jobs, wall_sec, summary_path)

    pass_cnt = sum(1 for j in jobs if j.status == "PASS")
    timing_cnt = sum(1 for j in jobs if j.status == "TIMING")
    failed_cnt = sum(1 for j in jobs if j.status == "FAIL")
    if failed_cnt == 0 and timing_cnt == 0:
        print_success(f"All {len(jobs)}/{len(jobs)} LibreLane batch runs PASSED timing in {fmt_duration(wall_sec)}!")
        return 0
    if failed_cnt == 0:
        print_warning(
            f"{pass_cnt}/{len(jobs)} PASSED timing, {timing_cnt} TIMING violation(s) (0 flow crashes) in {fmt_duration(wall_sec)}."
        )
        return 0
    print_error(f"{pass_cnt} PASSED, {timing_cnt} TIMING, {failed_cnt} FAILED.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
