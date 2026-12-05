#!/usr/bin/env python3
"""
scripts/run_sby.py - SymbiYosys (sby) Formal Verification Runner

Discovers and runs `.sby` formal verification suites under `verif/formal/`
with live single-line progress monitoring (no console spam), immediate
mid-run failure/assertion reporting, and a final pass/fail summary table.
"""

import argparse
import re
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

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
    print_banner,
    print_error,
    print_info,
    print_success,
    setup_environment,
)

# Regex patterns for parsing SBY output lines
RE_TASK_TAG = re.compile(r"SBY\s+\d+:\d+:\d+\s+\[([^\]]+)\]\s+(.*)")
RE_STEP = re.compile(r"(Checking (?:assertions|assumptions) in step \d+|Trying induction in step \d+)")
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
        # Match by module/suite name under verif/formal/<Name>/<Name>.sby
        cand = formal_root / t / f"{t}.sby"
        if cand.is_file():
            resolved.append(cand.resolve())
            continue
        # Case-insensitive fallback
        matches = [
            f for f in formal_root.glob("*/*.sby")
            if f.stem.lower() == t.lower() or f.parent.name.lower() == t.lower()
        ]
        if matches:
            resolved.append(matches[0].resolve())
        else:
            raise FileNotFoundError(
                f"Formal suite '{t}' not found (expected verif/formal/{t}/{t}.sby or a .sby file path)."
            )
    return resolved


def clear_progress_line(is_tty: bool):
    if is_tty:
        sys.stdout.write("\r\033[2K")
        sys.stdout.flush()


def write_progress_line(is_tty: bool, text: str):
    if is_tty:
        # Truncate to avoid wrapping on narrow terminals
        max_len = 100
        if len(text) > max_len:
            text = text[: max_len - 3] + "..."
        sys.stdout.write(f"\r\033[2K{DIM}{text}{RESET}")
        sys.stdout.flush()


def format_status(status: str) -> str:
    st = status.upper()
    if st == "PASS":
        return f"{BOLD}{GREEN}PASS{RESET}"
    if st in ("FAIL", "ERROR"):
        return f"{BOLD}{RED}{st}{RESET}"
    return f"{BOLD}{YELLOW}{st}{RESET}"


def run_suite(
    sby_bin: str,
    sby_file: Path,
    project_root: Path,
    tasks: List[str],
    verbose: bool,
) -> List[TaskResult]:
    suite_name = sby_file.stem
    rel_sby = sby_file.relative_to(project_root) if sby_file.is_relative_to(project_root) else sby_file
    cmd = [sby_bin, "-f", str(rel_sby)] + tasks
    is_tty = sys.stdout.isatty() and not verbose

    print(f"{BOLD}{CYAN}▶ {suite_name}{RESET} {DIM}({rel_sby}){RESET}")

    task_map: Dict[str, TaskResult] = {}
    task_order: List[str] = []
    task_start: Dict[str, float] = {}
    suite_t0 = time.monotonic()

    proc = subprocess.Popen(
        cmd,
        cwd=str(project_root),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    assert proc.stdout is not None

    for raw_line in proc.stdout:
        line = raw_line.rstrip("\r\n")
        if verbose:
            print(line)

        m = RE_TASK_TAG.search(line)
        task_label = suite_name
        body = line
        if m:
            tag_path = m.group(1)
            body = m.group(2)
            # Extract short task name (e.g. AXI_Interconnect_prove -> prove)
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
                task_start[task_label] = time.monotonic()

        # Check for DONE line
        done_m = RE_DONE.search(body)
        if done_m and task_label in task_map:
            res = task_map[task_label]
            res.status = done_m.group(1).upper()
            res.rc = int(done_m.group(2))
            res.elapsed = time.monotonic() - task_start.get(task_label, suite_t0)
            clear_progress_line(is_tty)
            status_str = format_status(res.status)
            print(f"  [{status_str}] {suite_name}:{task_label:<8} ({res.elapsed:.1f}s)")
            continue

        # Check for mid-run failures / assertions / errors
        if RE_MID_FAIL.search(body):
            clean_msg = re.sub(r"^engine_\d+(\.\w+)?:\s+##\s+\d+:\d+:\d+\s+", "", body).strip()
            clean_msg = re.sub(r"^summary:\s+", "", clean_msg).strip()
            if task_label in task_map:
                res = task_map[task_label]
                if "counterexample trace" in clean_msg.lower():
                    res.trace_path = clean_msg.split(":", 1)[-1].strip()
                if clean_msg not in res.failures:
                    res.failures.append(clean_msg)
            if not verbose:
                clear_progress_line(is_tty)
                print(f"  {RED}✗ [{suite_name}:{task_label}] {clean_msg}{RESET}")
            continue

        # Update single-line progress indicator
        if is_tty:
            elapsed = time.monotonic() - task_start.get(task_label, suite_t0)
            step_m = RE_STEP.search(body)
            if step_m:
                write_progress_line(
                    is_tty,
                    f"  ⏳ [{suite_name}:{task_label}] {step_m.group(1)}... ({elapsed:.1f}s)",
                )
            elif "base: starting" in body or "prep: starting" in body or "smt2: starting" in body:
                phase = body.split(":", 1)[0].strip()
                write_progress_line(
                    is_tty,
                    f"  ⏳ [{suite_name}:{task_label}] {phase}... ({elapsed:.1f}s)",
                )

    proc.wait()
    clear_progress_line(is_tty)

    # Handle case where sby exited before emitting any task tags
    if not task_order:
        res = TaskResult(
            suite=suite_name,
            task="all",
            status="PASS" if proc.returncode == 0 else "ERROR",
            rc=proc.returncode,
            elapsed=time.monotonic() - suite_t0,
        )
        task_order.append("all")
        task_map["all"] = res

    return [task_map[t] for t in task_order]


def main() -> int:
    setup_environment(PROJECT_ROOT)

    ap = argparse.ArgumentParser(
        description="Run SymbiYosys (sby) formal verification suites with concise progress & failure reporting."
    )
    ap.add_argument(
        "suites",
        nargs="*",
        help="Suite name(s) (e.g. AXI_Interconnect GPIO_AXI) or .sby file path(s). Defaults to all suites in verif/formal/.",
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
    ap.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Stream full raw sby output instead of compact progress.",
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
            print(f"  - {BOLD}{sf.stem}{RESET} ({sf.relative_to(PROJECT_ROOT)})")
        return 0

    sby_bin = shutil.which("sby")
    if not sby_bin:
        print_error(
            "`sby` not found on PATH. Run `source env.sh` first (or install SymbiYosys via ./setup.sh)."
        )
        return 1

    print_info("SymbiYosys", sby_bin)
    print_info("Suites", ", ".join(sf.stem for sf in suite_files))
    if args.task:
        print_info("Tasks", ", ".join(args.task))
    print()

    all_results: List[TaskResult] = []
    t_start = time.monotonic()
    for sf in suite_files:
        results = run_suite(sby_bin, sf, PROJECT_ROOT, args.task, args.verbose)
        all_results.extend(results)

    total_time = time.monotonic() - t_start

    # Final Summary Table
    print(f"\n{CYAN}{'=' * 70}{RESET}")
    print(f"{BOLD}  {'Suite':<22} {'Task':<10} {'Status':<10} {'Time':>7}{RESET}")
    print(f"{DIM}  {'-' * 66}{RESET}")
    passed = 0
    failed = 0
    for r in all_results:
        if r.status == "PASS":
            passed += 1
        else:
            failed += 1
        # Pad raw status before colorizing so columns align
        st_pad = f"{r.status:<10}"
        if r.status == "PASS":
            st_colored = f"{BOLD}{GREEN}{st_pad}{RESET}"
        elif r.status in ("FAIL", "ERROR"):
            st_colored = f"{BOLD}{RED}{st_pad}{RESET}"
        else:
            st_colored = f"{BOLD}{YELLOW}{st_pad}{RESET}"
        print(f"  {r.suite:<22} {r.task:<10} {st_colored} {r.elapsed:>6.1f}s")
    print(f"{CYAN}{'=' * 70}{RESET}")

    if failed == 0:
        print_success(f"Formal Verification: {passed}/{len(all_results)} tasks PASSED in {total_time:.1f}s.")
        return 0

    print_error(f"Formal Verification: {passed} PASSED, {failed} FAILED/UNKNOWN in {total_time:.1f}s.")
    print(f"{BOLD}Failure Details:{RESET}")
    for r in all_results:
        if r.status != "PASS":
            print(f"  {RED}• {r.suite}:{r.task} ({r.status}){RESET} — log: {r.log_path}")
            for msg in r.failures[:4]:
                print(f"      {msg}")
            if r.trace_path:
                print(f"      trace: {r.trace_path}")
    print()
    return 1


if __name__ == "__main__":
    sys.exit(main())
