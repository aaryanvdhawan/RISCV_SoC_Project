#!/usr/bin/env python3
"""
scripts/run_librelane_batch.py - Parallel LibreLane Batch Dispatcher & Live Progress Tracker

Runs multiple independent LibreLane module flows concurrently on top of `scripts/batch_ui.py`:
  - Bounded worker pool (`-j 2` default for WSL RAM safety, overridable via `-j N`)
  - Fail-fast enabled by default on hard crashes (`--no-fail-fast` to run all;
    `--fail-on-timing` to also fail-fast on `TIMING` violations)
  - Live multi-row ANSI progress dashboard (current LibreLane step, elapsed time, live/peak RAM)
  - Per-module isolated log files (`LibreLane/<Mod>/{test_run|run}/batch_<tag>.log`)
  - Clean Ctrl+C process-group teardown (no orphan Yosys/OpenROAD processes)
  - Consolidated post-run PPA summary table + Markdown export

Examples:
  ./flow.py batch --preset phase4 -j 2 --test --tier1 --clock clk --tag p4d_tier1
  ./flow.py batch --preset phase4-leaf -j 2 --test --tier1 --clock clk --tag p4d_leaf
  ./flow.py batch BranchPredictor FetchBuffer ROB LSQ -j 2 --test --tier1 --clock clk --tag p4d_tier1
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional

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
    parse_synthesis_stats,
    print_banner,
    print_error,
    print_info,
    print_success,
    print_warning,
    setup_environment,
)
from run_librelane import detect_librelane_step, parse_sta_metrics  # noqa: E402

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
    "p55-wave1": [
        "ACU_Core",
        "FMA_Core",
        "DIV_SQRT_Core",
        "PRF_INT_Bank",
        "PRF_FP_Bank",
    ],
    "p55-wave2": [
        "ROB",
        "INT_ExecCluster",
        "Core_Ctrl_MMU",
        "SoC_Peripherals",
    ],
    "p55-wave3": [
        "BranchPredictor",
        "L1I_Cache",
        "L1D_Cache_64",
        "L2_Cache",
        "FP_ExecCluster",
        "PRF_INT",
        "PRF_FP",
    ],
}


def resolve_design_name(target: str) -> str:
    p = Path(target)
    if p.suffix in (".sv", ".v"):
        stem = p.stem
        if stem == "L1_Instr_cache":
            return "L1I_Cache"
        return stem
    return target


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


def parse_job_metrics(job: BatchJob, clock_period: float) -> None:
    work_dir: Optional[Path] = job.cwd
    run_tag: str = str(job.meta.get("run_tag", ""))
    if not work_dir:
        return
    runs_dir = work_dir / "runs"
    if not runs_dir.is_dir():
        return

    run_dir: Optional[Path] = None
    if run_tag and (runs_dir / run_tag).is_dir():
        run_dir = runs_dir / run_tag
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
            job.meta["num_cells"] = stats.get("num_cells")
            job.meta["area_um2"] = stats.get("area_um2")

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
                job.meta["tt_ws"] = tt.get("ws")
                job.meta["tt_r2r_ws"] = tt.get("r2r_ws")
                job.meta["tt_fmax"] = tt.get("fmax_mhz")
                job.meta["sta_stage"] = label
                break


def format_ppa_summary(job: BatchJob) -> str:
    num_cells = job.meta.get("num_cells")
    area_um2 = job.meta.get("area_um2")
    tt_ws = job.meta.get("tt_ws")
    tt_fmax = job.meta.get("tt_fmax")

    parts: List[str] = []
    if num_cells is not None:
        parts.append(f"{num_cells/1e3:.1f}k cells" if num_cells >= 1000 else f"{num_cells} cells")
    if area_um2 is not None:
        parts.append(f"{area_um2/1e3:.1f}k µm²")
    if tt_ws is not None:
        parts.append(f"WNS {tt_ws:+.2f}ns")
    if tt_fmax is not None:
        parts.append(f"Fmax {tt_fmax:.1f} MHz")
    return " | ".join(parts) if parts else "completed"


def print_final_summary(jobs: List[BatchJob], wall_sec: float, summary_path: Optional[Path]) -> None:
    print(f"\n{BOLD}{CYAN}{'=' * 108}{RESET}")
    print(f"{BOLD}{CYAN}  LibreLane Parallel Batch PPA Summary (Total Walltime: {fmt_duration(wall_sec)}){RESET}")
    print(f"{BOLD}{CYAN}{'=' * 108}{RESET}")
    print(
        f"{BOLD}{'Module':<18} {'Status':<7} {'Time':>7} {'PeakRAM':>8} {'Stage':<8} "
        f"{'Cells':>9} {'Area (kµm²)':>12} {'TT WNS':>9} {'R2R WNS':>9} {'Fmax (MHz)':>11}{RESET}"
    )
    print("-" * 108)

    md_lines = [
        f"# LibreLane Batch PPA Summary (`walltime = {fmt_duration(wall_sec)}`)",
        "",
        "| Module | Status | Runtime | Peak RAM | STA Stage | Stdcells | Area (kµm²) | TT WNS (ns) | R2R WNS (ns) | Est. Fmax (MHz) |",
        "| :--- | :---: | ---: | ---: | :---: | ---: | ---: | ---: | ---: | ---: |",
    ]

    for j in jobs:
        num_cells = j.meta.get("num_cells")
        area_um2 = j.meta.get("area_um2")
        tt_ws = j.meta.get("tt_ws")
        tt_r2r_ws = j.meta.get("tt_r2r_ws")
        tt_fmax = j.meta.get("tt_fmax")
        stage_s = j.meta.get("sta_stage") or "—"

        cells_s = f"{num_cells:,}" if num_cells is not None else "—"
        area_s = f"{area_um2 / 1e3:,.1f}" if area_um2 is not None else "—"
        ws_s = f"{tt_ws:+.3f}" if tt_ws is not None else "—"
        r2r_s = f"{tt_r2r_ws:+.3f}" if tt_r2r_ws is not None else "—"
        fmax_s = f"{tt_fmax:.1f}" if tt_fmax is not None else "—"
        ram_s = fmt_mem(j.peak_rss_mb, is_peak=False) if j.peak_rss_mb > 0.0 else "—"
        if j.status == "PASS":
            st_color = GREEN
        elif j.status in ("TIMING", "WARN", "ABORTED"):
            st_color = YELLOW
        elif j.status == "SKIPPED":
            st_color = DIM
        else:
            st_color = RED
        print(
            f"{j.display_name:<18} {st_color}{j.status:<7}{RESET} {fmt_duration(j.elapsed()):>7} {ram_s:>8} "
            f"{stage_s:<8} {cells_s:>9} {area_s:>12} {ws_s:>9} {r2r_s:>9} {fmax_s:>11}"
        )
        md_lines.append(
            f"| `{j.display_name}` | **{j.status}** | {fmt_duration(j.elapsed())} | {ram_s} | {stage_s} | "
            f"{cells_s} | {area_s} | {ws_s} | {r2r_s} | {fmax_s} |"
        )

    print("-" * 108)
    timing_miss = [j for j in jobs if j.status == "TIMING"]
    if timing_miss:
        print(f"\n{BOLD}{YELLOW}Timing Violations (rc=0, TT WNS < 0 ns):{RESET}")
        for j in timing_miss:
            tt_ws = j.meta.get("tt_ws")
            tt_fmax = j.meta.get("tt_fmax")
            fmax_note = f", Fmax={tt_fmax:.1f} MHz" if tt_fmax is not None else ""
            print(
                f"  - {j.display_name}: TT WNS={tt_ws:+.3f} ns{fmax_note} | "
                f"log: {rel_path_str(j.log_path, PROJECT_ROOT)}"
            )

    if summary_path:
        summary_path.parent.mkdir(parents=True, exist_ok=True)
        summary_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
        print_info("Saved PPA Table", rel_path_str(summary_path, PROJECT_ROOT))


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
    add_batch_args(
        ap,
        default_jobs=DEFAULT_JOBS,
        include_verbose=True,
        jobs_help=f"Maximum concurrent LibreLane runs (default: {DEFAULT_JOBS}; safe against WSL OOMs).",
    )
    ap.add_argument(
        "--fail-on-timing",
        action="store_true",
        help="Treat TIMING violations (rc=0, WNS < 0 ns) as hard failures that trigger fail-fast and non-zero exit.",
    )
    ap.add_argument(
        "--test",
        "--test-run",
        dest="is_test",
        action="store_true",
        default=True,
        help="Test run -> LibreLane/<mod>/test_run/ (default)",
    )
    ap.add_argument("--prod", "--production", dest="is_prod", action="store_true", help="Production run -> LibreLane/<mod>/run/")
    ap.add_argument("--tier1", "--fast", dest="tier1", action="store_true", help="Tier 1 fast mid-PnR preset (2 corners, capped threads)")
    ap.add_argument("--pass1", dest="pass1", action="store_true", help="Phase 5.5 Pass 1 fast 2-corner full RTL-to-GDSII preset")
    ap.add_argument("--tier2", "--full-opt", dest="tier2", action="store_true", help="Tier 2 full signoff preset (all 9 corners)")
    ap.add_argument("--pdn-mode", choices=("auto", "met4_only", "ring_met5", "top_ring", "default"), default="auto", help="3-tier Sky130 PDN mode (default: auto)")
    ap.add_argument("--hierarchical", action="store_true", help="Enable hierarchical user-macro blackboxing where applicable (e.g. FP_ExecCluster)")
    ap.add_argument("--macro-tag", dest="macro_tag", default=None, help="Run tag to resolve child macros from (e.g. p55_p1)")
    ap.add_argument("--synth", dest="synth_only", action="store_true", help="Synthesis only")
    ap.add_argument("--sta", dest="sta_mode", action="store_true", help="Synthesis + Pre-PnR STA")
    ap.add_argument("--mid-pnr", dest="mid_pnr_mode", action="store_true", help="Mid-PnR + CTS STA")
    ap.add_argument("--full", dest="entire_flow", action="store_true", help="Full RTL-to-GDSII")
    ap.add_argument("--clock", "--clock-port", dest="clock_port", default="clk", help="Clock port name (default: clk)")
    ap.add_argument("--no-clock", action="store_true", help="Combinational modules (no clock)")
    ap.add_argument("--clock-period", type=float, default=10.0, help="Target clock period in ns (default: 10.0)")
    ap.add_argument("--core-util", type=int, default=40, help="FP_CORE_UTIL (default: 40)")
    ap.add_argument("--density", type=float, default=0.50, help="PL_TARGET_DENSITY (default: 0.50)")
    ap.add_argument("--tag", dest="run_tag", default="batch_run", help="LibreLane --run-tag (default: batch_run)")
    ap.add_argument(
        "--dry-run",
        action="store_true",
        help="Generate all config.yaml files and print the batch queue without running librelane",
    )

    args, unknown = ap.parse_known_args()
    extra_args = [a for a in unknown if a != "--"]

    raw_targets: List[str] = []
    if args.preset:
        raw_targets.extend(PRESETS[args.preset])
    raw_targets.extend(args.targets)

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

    mode = "mid_pnr"
    if args.synth_only:
        mode = "synthesis"
    elif args.sta_mode:
        mode = "sta"
    elif args.mid_pnr_mode:
        mode = "mid_pnr"
    elif args.entire_flow or args.pass1 or (args.tier2 and not args.tier1):
        mode = "entire"
    elif args.tier1:
        mode = "mid_pnr"

    ff_label = "fail-fast" if args.fail_fast else "keep-going"
    print_banner(
        "LibreLane Parallel Batch Dispatcher",
        f"{len(targets)} module(s) | -j {args.jobs} | mode={mode} | tag={args.run_tag} | {ff_label}",
    )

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
        elif args.pass1:
            prep_cmd.append("--pass1")
        elif args.tier2:
            prep_cmd.append("--tier2")
        if args.pdn_mode and args.pdn_mode != "default":
            prep_cmd.extend(["--pdn-mode", args.pdn_mode])
        if args.hierarchical:
            prep_cmd.append("--hierarchical")
        if args.macro_tag:
            prep_cmd.extend(["--macro-tag", args.macro_tag])
        if mode == "synthesis":
            prep_cmd.append("--synth")
        elif mode == "sta":
            prep_cmd.append("--sta")
        elif mode == "mid_pnr":
            prep_cmd.append("--mid-pnr")
        elif mode == "entire":
            prep_cmd.append("--full")

        proc = subprocess.run(
            prep_cmd,
            cwd=str(PROJECT_ROOT),
            env=env,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
        )
        work_dir = PROJECT_ROOT / "LibreLane" / design / run_subdir
        log_path = work_dir / f"batch_{args.run_tag}.log"
        job = BatchJob(
            name=design,
            cwd=work_dir,
            env=env,
            log_path=log_path,
            meta={"target": target, "run_tag": args.run_tag},
        )
        if proc.returncode != 0 or not (work_dir / "config.yaml").is_file():
            job.status = "FAIL"
            job.rc = proc.returncode or 1
            job.error_hint = "config.yaml prep failed"
            err_txt = (proc.stderr.strip() or proc.stdout.strip()).splitlines()
            job.error_lines = err_txt[-6:] if err_txt else ["config.yaml prep failed"]
            print(f"  {RED}[PREP FAIL]{RESET} {design}: {job.error_lines[-1][:160]}")
        else:
            print(f"  {GREEN}[READY]{RESET}     {design:<20} -> {rel_path_str(work_dir / 'config.yaml', PROJECT_ROOT)}")
        jobs.append(job)

    if args.dry_run:
        ok_cnt = sum(1 for j in jobs if j.status == "QUEUED")
        print_success(f"Dry run complete: {ok_cnt}/{len(jobs)} module configs generated.")
        return 0 if ok_cnt == len(jobs) else 1

    librelane_bin = shutil.which("librelane", path=env.get("PATH", ""))
    if not librelane_bin:
        print_error("LibreLane executable 'librelane' not found in PATH (verify ./env.sh / Nix).")
        return 1

    # Phase 2: Dispatch via shared BatchRunner
    def _cmd_builder(job: BatchJob) -> List[str]:
        return build_librelane_cmd(librelane_bin, mode, args.run_tag, extra_args)

    def _step_poller(job: BatchJob) -> str:
        return detect_librelane_step(job.cwd, args.run_tag)

    def _result_parser(job: BatchJob) -> None:
        if job.rc == 0:
            parse_job_metrics(job, args.clock_period)
            job.result_summary = format_ppa_summary(job)
            tt_ws = job.meta.get("tt_ws")
            if tt_ws is not None and tt_ws < 0.0:
                job.status = "TIMING"
                job.error_hint = f"TT WNS {tt_ws:+.3f} ns"
            else:
                job.status = "PASS"
        else:
            job.status = "FAIL"
            job.error_hint = detect_librelane_step(job.cwd, args.run_tag)
            if job.cwd:
                err_log = job.cwd / "runs" / args.run_tag / "error.log"
                if err_log.is_file() and err_log.stat().st_size > 0:
                    job.error_lines = [
                        ln.strip() for ln in err_log.read_text(encoding="utf-8", errors="replace").splitlines()
                        if ln.strip()
                    ][-8:]

    def _tailer(job: BatchJob, n: int) -> List[str]:
        return tail_log_lines(
            job.log_path,
            max_lines=n,
            filter_fn=lambda ln: not ln.startswith(("───", "═══", "---")),
        )

    fail_statuses = ("FAIL", "TIMING") if args.fail_on_timing else ("FAIL",)
    print()
    result = BatchRunner(
        jobs,
        BatchConfig(
            title="LibreLane Parallel Batch",
            item_header="Module",
            max_jobs=args.jobs,
            fail_fast=args.fail_fast,
            fail_statuses=fail_statuses,
            poll_interval=1.0,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=args.verbose,
            project_root=PROJECT_ROOT,
            cmd_builder=_cmd_builder,
            step_poller=_step_poller,
            result_parser=_result_parser,
            output_tailer=_tailer,
        ),
    ).run()

    if result.interrupted:
        return 130

    summary_path = PROJECT_ROOT / "LibreLane" / "test_run" / f"batch_{args.run_tag}_summary.md"
    print_final_summary(result.jobs, result.wall_sec, summary_path)
    print_failure_report(result, project_root=PROJECT_ROOT, fail_statuses=fail_statuses)

    pass_cnt = result.passed_count
    timing_cnt = result.timing_count
    failed_cnt = result.failed_count
    aborted_cnt = result.aborted_count
    skipped_cnt = result.skipped_count

    if failed_cnt == 0 and aborted_cnt == 0 and timing_cnt == 0:
        print_success(f"All {len(jobs)}/{len(jobs)} LibreLane batch runs PASSED timing in {fmt_duration(result.wall_sec)}!")
        return 0
    if failed_cnt == 0 and aborted_cnt == 0 and not args.fail_on_timing:
        print_warning(
            f"{pass_cnt}/{len(jobs)} PASSED timing, {timing_cnt} TIMING violation(s) "
            f"(0 flow crashes) in {fmt_duration(result.wall_sec)}."
        )
        return 0

    print_error(
        f"{pass_cnt} PASSED, {timing_cnt} TIMING, {failed_cnt} FAILED"
        + (f", {aborted_cnt} ABORTED" if aborted_cnt else "")
        + (f", {skipped_cnt} SKIPPED" if skipped_cnt else "")
        + "."
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())
