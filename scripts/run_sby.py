#!/usr/bin/env python3
"""
scripts/run_sby.py - Parallel SymbiYosys (sby) Formal Verification Runner

Discovers and runs `.sby` formal verification suites under `verif/formal/` on top
of `scripts/batch_ui.py`:
  - Suite-level 1-line dashboard rows (1 row per `.sby` suite, `-j 2` default)
  - Live compact per-task progress (`bmc:✓ prove:step 12 cover:…`) + live/peak solver RAM
  - Immediate mid-run failure surfacing (`Assert failed`, `BMC failed!`,
    `Temporal induction failed!`, `ERROR:`) and fail-fast teardown by default
    (`--no-fail-fast` / `--keep-going` to run all suites)
  - Per-task post-run summary table with failure lines, counterexample trace, and `logfile.txt`
"""

from __future__ import annotations

import argparse
import re
import shutil
import sys
import time
from dataclasses import dataclass, field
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
    print_banner,
    print_error,
    print_info,
    print_success,
    setup_environment,
)

# Regex patterns for parsing SBY output lines
RE_TASK_TAG = re.compile(r"SBY\s+\d+:\d+:\d+\s+\[([^\]]+)\]\s+(.*)")
RE_STEP_ASSERT = re.compile(r"Checking assertions in step (\d+)")
RE_STEP_ASSUMP = re.compile(r"Checking assumptions in step (\d+)")
RE_STEP_INDUCT = re.compile(r"Trying induction in step (\d+)")
RE_DONE = re.compile(r"DONE\s+\((\w+),\s+rc=(\d+)\)")
RE_MID_FAIL = re.compile(
    r"(Assert failed|ERROR:|syntax error|BMC failed!|Temporal induction failed!|"
    r"Unreached cover statement|failed assertion|counterexample trace)",
    re.IGNORECASE,
)


@dataclass
class TaskResult:
    suite: str
    task: str
    status: str = "UNKNOWN"
    rc: int = -1
    elapsed: float = 0.0
    failures: List[str] = field(default_factory=list)
    trace_path: str = ""
    log_path: str = ""


def discover_suites(project_root: Path, targets: List[str]) -> List[Path]:
    formal_root = project_root / "verif" / "formal"
    if not targets:
        if not formal_root.is_dir():
            return []
        return sorted(formal_root.glob("*/*.sby"))

    resolved: List[Path] = []
    for t in targets:
        p = Path(t)
        if p.is_file() and p.suffix == ".sby":
            resolved.append(p.resolve())
            continue
        rel = project_root / t
        if rel.is_file() and rel.suffix == ".sby":
            resolved.append(rel.resolve())
            continue
        cand = formal_root / t / f"{t}.sby"
        if cand.is_file():
            resolved.append(cand.resolve())
            continue
        matches = [
            f
            for f in formal_root.glob("*/*.sby")
            if f.stem.lower() == t.lower() or f.parent.name.lower() == t.lower()
        ]
        if matches:
            resolved.append(matches[0].resolve())
        else:
            raise FileNotFoundError(
                f"Formal suite '{t}' not found (expected verif/formal/{t}/{t}.sby or a .sby file path)."
            )
    return resolved


def parse_sby_defined_tasks(sby_file: Path) -> List[str]:
    """Extract task names from the `[tasks]` section of a `.sby` file."""
    tasks: List[str] = []
    in_tasks = False
    try:
        for raw in sby_file.read_text(encoding="utf-8", errors="ignore").splitlines():
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("[") and line.endswith("]"):
                in_tasks = line.lower() == "[tasks]"
                continue
            if in_tasks:
                tok = line.split()[0]
                if tok and tok not in tasks:
                    tasks.append(tok)
    except OSError:
        pass
    return tasks


def _format_task_progress(job: BatchJob) -> str:
    expected: List[str] = job.meta.get("expected_tasks", [])
    task_order: List[str] = job.meta.get("task_order", [])
    task_states: Dict[str, str] = job.meta.get("task_states", {})

    ordered: List[str] = []
    for t in expected + task_order:
        if t not in ordered:
            ordered.append(t)

    if not ordered:
        return job.error_hint or "starting"

    parts = [f"{t}:{task_states.get(t, '…')}" for t in ordered]
    summary = " ".join(parts)
    if job.error_hint:
        summary = f"{summary} ({job.error_hint})"
    return summary


def _poll_sby_log(job: BatchJob, final: bool = False) -> str:
    """Incrementally parse SBY suite log for per-task progress & mid-run failures."""
    log_path = job.log_path
    if log_path is None or not log_path.is_file():
        return _format_task_progress(job)

    pos = int(job.meta.get("log_pos", 0))
    try:
        with open(log_path, "rb") as fh:
            fh.seek(pos)
            chunk = fh.read()
    except OSError:
        return _format_task_progress(job)

    if not chunk:
        return _format_task_progress(job)

    if not final:
        last_nl = chunk.rfind(b"\n")
        if last_nl < 0:
            return _format_task_progress(job)
        chunk = chunk[: last_nl + 1]
    job.meta["log_pos"] = pos + len(chunk)

    suite_name: str = job.name
    task_map: Dict[str, TaskResult] = job.meta.setdefault("task_map", {})
    task_order: List[str] = job.meta.setdefault("task_order", [])
    task_start: Dict[str, float] = job.meta.setdefault("task_start", {})
    task_states: Dict[str, str] = job.meta.setdefault("task_states", {})
    now = time.monotonic()

    text = chunk.decode("utf-8", errors="replace")
    for raw_line in text.splitlines():
        line = raw_line.rstrip("\r\n")
        if not line:
            continue

        m = RE_TASK_TAG.search(line)
        task_label = suite_name
        body = line
        if m:
            tag_path = m.group(1)
            body = m.group(2)
            tag_stem = Path(tag_path).name
            if tag_stem.startswith(suite_name + "_"):
                task_label = tag_stem[len(suite_name) + 1 :]
            else:
                task_label = tag_stem

            if task_label not in task_map:
                task_map[task_label] = TaskResult(
                    suite=suite_name,
                    task=task_label,
                    log_path=f"{tag_path}/logfile.txt",
                )
                task_order.append(task_label)
                task_start[task_label] = now
                task_states.setdefault(task_label, "init")

        done_m = RE_DONE.search(body)
        if done_m and task_label in task_map:
            res = task_map[task_label]
            res.status = done_m.group(1).upper()
            res.rc = int(done_m.group(2))
            res.elapsed = max(0.0, now - task_start.get(task_label, job.start_time or now))
            if res.status == "PASS":
                task_states[task_label] = "✓"
            else:
                task_states[task_label] = "✗"
                if not job.error_hint:
                    job.error_hint = f"{task_label} {res.status} (rc={res.rc})"
                job.meta["early_fail"] = True
            continue

        if RE_MID_FAIL.search(body):
            clean_msg = re.sub(r"^engine_\d+(\.\w+)?:\s+##\s+\d+:\d+:\d+\s+", "", body).strip()
            clean_msg = re.sub(r"^summary:\s+", "", clean_msg).strip()
            if task_label in task_map:
                res = task_map[task_label]
                if "counterexample trace" in clean_msg.lower():
                    tr = clean_msg.split(":", 1)[-1].strip()
                    res.trace_path = tr
                    if not job.trace_path:
                        job.trace_path = tr
                if clean_msg not in res.failures:
                    res.failures.append(clean_msg)
                task_states[task_label] = "✗"
            if clean_msg and clean_msg not in job.error_lines:
                job.error_lines.append(clean_msg)
            if not job.error_hint and "counterexample trace" not in clean_msg.lower():
                job.error_hint = clean_msg[:64]
            continue

        # Live solver step / phase parsing
        m_as = RE_STEP_ASSERT.search(body)
        if m_as:
            task_states[task_label] = f"step {m_as.group(1)}"
            continue
        m_am = RE_STEP_ASSUMP.search(body)
        if m_am:
            task_states[task_label] = f"asmp {m_am.group(1)}"
            continue
        m_in = RE_STEP_INDUCT.search(body)
        if m_in:
            task_states[task_label] = f"ind {m_in.group(1)}"
            continue
        if "prep: starting" in body:
            task_states[task_label] = "prep"
        elif "smt2: starting" in body:
            task_states[task_label] = "smt2"
        elif "base: starting" in body:
            task_states[task_label] = "base"

    return _format_task_progress(job)


def _parse_sby_result(job: BatchJob) -> None:
    summary_str = _poll_sby_log(job, final=True)
    task_map: Dict[str, TaskResult] = job.meta.get("task_map", {})
    task_order: List[str] = job.meta.get("task_order", [])

    if not task_order:
        res = TaskResult(
            suite=job.name,
            task="all",
            status="PASS" if job.rc == 0 else "ERROR",
            rc=job.rc,
            elapsed=job.elapsed(),
            failures=list(job.error_lines),
            trace_path=job.trace_path,
            log_path=rel_path_str(job.log_path, PROJECT_ROOT),
        )
        task_order = ["all"]
        task_map = {"all": res}
        job.meta["task_order"] = task_order
        job.meta["task_map"] = task_map

    results = [task_map[t] for t in task_order]
    job.meta["task_results"] = results

    # Any task still UNKNOWN if aborted early
    for r in results:
        if r.status == "UNKNOWN":
            r.status = "FAIL" if (r.failures or job.rc != 0) else "PASS"
            if r.elapsed <= 0.0:
                r.elapsed = job.elapsed()

    all_pass = job.rc == 0 and all(r.status == "PASS" for r in results)
    job.status = "PASS" if all_pass else "FAIL"
    job.result_summary = summary_str


def _sby_tailer(job: BatchJob, n: int) -> List[str]:
    return tail_log_lines(
        job.log_path,
        max_lines=n,
        filter_fn=lambda ln: "SBY " in ln or "ERROR" in ln or "Assert" in ln or "DONE" in ln,
    )


def main() -> int:
    env = setup_environment(PROJECT_ROOT)

    ap = argparse.ArgumentParser(
        description="Run SymbiYosys (sby) formal verification suites in parallel with live progress & fail-fast."
    )
    ap.add_argument(
        "suites",
        nargs="*",
        help="Suite name(s) (e.g. AXI_Interconnect ROB LSQ) or .sby file path(s). Defaults to all suites in verif/formal/.",
    )
    ap.add_argument(
        "--task",
        "-t",
        action="append",
        default=[],
        help="Run only specific sby task(s) (e.g. -t bmc -t prove). Repeatable.",
    )
    ap.add_argument(
        "--list",
        action="store_true",
        help="List discovered formal suites and exit.",
    )
    add_batch_args(
        ap,
        default_jobs=DEFAULT_JOBS,
        include_verbose=True,
        jobs_help=f"Maximum concurrent sby suites (default: {DEFAULT_JOBS}; RAM-safe for bitwuzla/z3).",
    )
    args = ap.parse_args()

    print_banner("SymbiYosys Formal Verification Suite", f"Workspace: {PROJECT_ROOT.name}")

    try:
        suite_files = discover_suites(PROJECT_ROOT, args.suites)
    except FileNotFoundError as exc:
        print_error(str(exc))
        return 1

    if not suite_files:
        print_error("No .sby formal suites found under verif/formal/.")
        return 1

    if args.list:
        print_info("Discovered Suites", len(suite_files))
        for sf in suite_files:
            defined = parse_sby_defined_tasks(sf)
            tasks_note = f" [{', '.join(defined)}]" if defined else ""
            print(f"  - {BOLD}{sf.stem}{RESET} ({rel_path_str(sf, PROJECT_ROOT)}){DIM}{tasks_note}{RESET}")
        return 0

    sby_bin = shutil.which("sby", path=env.get("PATH"))
    if not sby_bin:
        print_error(
            "`sby` not found on PATH. Run `source env.sh` first (or install SymbiYosys via ./setup.sh)."
        )
        return 1

    ff_label = "on" if args.fail_fast else "off"
    print_info("SymbiYosys", sby_bin)
    print_info("Suites", f"{len(suite_files)} ({', '.join(sf.stem for sf in suite_files)})")
    print_info("Concurrency", f"-j {args.jobs} | fail-fast={ff_label}")
    if args.task:
        print_info("Tasks", ", ".join(args.task))
    print()

    jobs: List[BatchJob] = []
    for sf in suite_files:
        suite_name = sf.stem
        rel_sby = rel_path_str(sf, PROJECT_ROOT)
        expected_tasks = list(args.task) if args.task else parse_sby_defined_tasks(sf)
        log_path = sf.parent / f"{suite_name}_run.log"
        jobs.append(
            BatchJob(
                name=suite_name,
                cwd=PROJECT_ROOT,
                env=env,
                cmd=[sby_bin, "-f", rel_sby] + list(args.task),
                log_path=log_path,
                meta={
                    "sby_file": sf,
                    "expected_tasks": expected_tasks,
                },
            )
        )

    result = BatchRunner(
        jobs,
        BatchConfig(
            title="SymbiYosys Formal Batch",
            item_header="Suite",
            max_jobs=args.jobs,
            fail_fast=args.fail_fast,
            poll_interval=0.4,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=args.verbose,
            verbose_passthrough=False,
            project_root=PROJECT_ROOT,
            step_poller=_poll_sby_log,
            result_parser=_parse_sby_result,
            output_tailer=_sby_tailer,
        ),
    ).run()

    if result.interrupted:
        return 130

    # Consolidated Per-Task Summary Table
    all_task_results: List[TaskResult] = []
    for j in result.jobs:
        trs: List[TaskResult] = j.meta.get("task_results", [])
        if trs:
            all_task_results.extend(trs)
        elif j.status in ("ABORTED", "SKIPPED"):
            all_task_results.append(
                TaskResult(
                    suite=j.name,
                    task="-",
                    status=j.status,
                    elapsed=j.elapsed(),
                    log_path=rel_path_str(j.log_path, PROJECT_ROOT),
                )
            )

    print(f"\n{CYAN}{'=' * 82}{RESET}")
    print(f"{BOLD}  {'Suite':<22} {'Task':<12} {'Status':<10} {'Time':>7}  {'PeakRAM':>8}{RESET}")
    print(f"{DIM}  {'-' * 78}{RESET}")
    peak_by_suite = {j.name: j.peak_rss_mb for j in result.jobs}
    passed = 0
    failed = 0
    for r in all_task_results:
        if r.status == "PASS":
            passed += 1
        elif r.status not in ("ABORTED", "SKIPPED"):
            failed += 1
        st_pad = f"{r.status:<10}"
        if r.status == "PASS":
            st_colored = f"{BOLD}{GREEN}{st_pad}{RESET}"
        elif r.status in ("FAIL", "ERROR"):
            st_colored = f"{BOLD}{RED}{st_pad}{RESET}"
        elif r.status == "ABORTED":
            st_colored = f"{YELLOW}{st_pad}{RESET}"
        elif r.status == "SKIPPED":
            st_colored = f"{DIM}{st_pad}{RESET}"
        else:
            st_colored = f"{BOLD}{YELLOW}{st_pad}{RESET}"
        pk = fmt_mem(peak_by_suite.get(r.suite, 0.0))
        print(f"  {r.suite:<22} {r.task:<12} {st_colored} {r.elapsed:>6.1f}s  {pk:>8}")
    print(f"{CYAN}{'=' * 82}{RESET}")

    if failed == 0 and result.aborted_count == 0 and result.skipped_count == 0:
        print_success(
            f"Formal Verification: {passed}/{len(all_task_results)} tasks PASSED in {fmt_duration(result.wall_sec)}."
        )
        return 0

    print_error(
        f"Formal Verification: {passed} PASSED, {failed} FAILED/UNKNOWN"
        + (f", {result.aborted_count} ABORTED" if result.aborted_count else "")
        + (f", {result.skipped_count} SKIPPED" if result.skipped_count else "")
        + f" in {fmt_duration(result.wall_sec)}."
    )
    print(f"{BOLD}Task Failure Details:{RESET}")
    printed_any = False
    for r in all_task_results:
        if r.status not in ("PASS", "ABORTED", "SKIPPED"):
            printed_any = True
            print(f"  {RED}• {r.suite}:{r.task} ({r.status}){RESET} — logfile: {r.log_path}")
            for msg in r.failures[:6]:
                print(f"      {msg}")
            if r.trace_path:
                print(f"      trace: {r.trace_path}")
    if not printed_any:
        print_failure_report(result, project_root=PROJECT_ROOT)
    elif result.fail_fast_triggered and (result.aborted_count or result.skipped_count):
        print(
            f"\n  {YELLOW}Fail-fast stopped batch after first failure "
            f"(aborted={result.aborted_count}, skipped={result.skipped_count}; "
            f"re-run with --no-fail-fast to run all suites).{RESET}"
        )
    print()
    return 1


if __name__ == "__main__":
    sys.exit(main())
