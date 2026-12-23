#!/usr/bin/env python3
"""
scripts/batch_ui.py - Unified Parallel Batch Execution Engine & Live ANSI Dashboard

Shared infrastructure for all RISC-V SoC EDA & verification runners (`flow.py`
subcommands and `dv_manager.py`):
  - Bounded process pool (`-j 2` default for WSL RAM safety)
  - Linux `/proc` PGID RSS sampler (`sample_pgid_rss_mb`) for live & peak RAM
  - In-place multi-row ANSI dashboard (`\033[{n}F` + `\033[2K`) with single-job
    1-line UI + optional compact 1-2 line live log detail strip
  - Clean non-TTY fallback logging for CI/pipes
  - Fail-fast enabled by default (`--no-fail-fast` / `--keep-going` to disable)
    with clean `os.killpg(..., SIGTERM)` -> `SIGKILL` teardown and Ctrl+C handling
  - Pluggable per-tool hooks (`cmd_builder`, `step_poller`, `result_parser`,
    `output_tailer`)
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
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Set, TextIO, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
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
)

DEFAULT_JOBS = 2
TERMINAL_STATUSES = frozenset({"PASS", "WARN", "TIMING", "FAIL", "ABORTED", "SKIPPED"})
ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
ERROR_LINE_RE = re.compile(
    r"(error|fail|assert|fatal|exception|traceback|violation|timeout|killed|segmentation|abort)",
    re.IGNORECASE,
)


def strip_ansi(text: str) -> str:
    """Remove ANSI escape sequences from a string."""
    return ANSI_ESCAPE_RE.sub("", text)


def visible_len(text: str) -> int:
    """Return printable character length excluding ANSI color escapes."""
    return len(strip_ansi(text))


def sanitize_single_line(text: str) -> str:
    """Collapse newlines/tabs/control chars into clean single-line text."""
    clean = strip_ansi(text).replace("\r", " ").replace("\n", " ").replace("\t", " ")
    return " ".join(clean.split())


def truncate_text(text: str, max_len: int) -> str:
    """Truncate plain text to at most `max_len` characters."""
    if max_len <= 0:
        return ""
    if len(text) <= max_len:
        return text
    if max_len <= 3:
        return text[:max_len]
    return text[: max_len - 3] + "..."


def rel_path_str(path: Optional[Path], project_root: Optional[Path] = None) -> str:
    """Return a repository-relative POSIX path when inside `project_root`."""
    if path is None:
        return ""
    try:
        p = Path(path)
        if project_root is not None:
            pr = project_root.resolve()
            rp = p.resolve() if p.is_absolute() else (pr / p).resolve()
            if rp.is_relative_to(pr):
                return rp.relative_to(pr).as_posix()
        return p.as_posix()
    except Exception:
        return str(path)


def fmt_duration(sec: float) -> str:
    """Format elapsed seconds as MM:SS or H:MM:SS."""
    s = max(0, int(sec))
    m, s = divmod(s, 60)
    h, m = divmod(m, 60)
    if h > 0:
        return f"{h:d}:{m:02d}:{s:02d}"
    return f"{m:02d}:{s:02d}"


def fmt_mem(mb: float, is_peak: bool = False) -> str:
    """Format megabytes compactly (e.g. `245M`, `1.42G`, `pk 512M`)."""
    if mb <= 0.0:
        return "-"
    prefix = "pk " if is_peak else ""
    if mb >= 1024.0:
        return f"{prefix}{mb / 1024.0:.2f}G"
    return f"{prefix}{mb:.0f}M"


def sample_pgid_rss_mb(target_pgids: Set[int]) -> Dict[int, float]:
    """Sum VmRSS (MB) across all Linux processes belonging to each target PGID."""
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
            fields = stat_txt[rparen + 2 :].split()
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


def status_badge(status: str) -> str:
    """Return a fixed 7-column ANSI-colored status badge."""
    st = status.upper()
    if st == "PASS":
        return f"{BOLD}{GREEN}PASS   {RESET}"
    if st == "WARN":
        return f"{BOLD}{YELLOW}WARN   {RESET}"
    if st == "TIMING":
        return f"{BOLD}{YELLOW}TIMING {RESET}"
    if st == "FAIL":
        return f"{BOLD}{RED}FAIL   {RESET}"
    if st == "RUNNING":
        return f"{BOLD}{CYAN}RUNNING{RESET}"
    if st == "PREP":
        return f"{YELLOW}PREP   {RESET}"
    if st == "ABORTED":
        return f"{YELLOW}ABORTED{RESET}"
    if st == "SKIPPED":
        return f"{DIM}SKIPPED{RESET}"
    if st == "QUEUED":
        return f"{DIM}QUEUED {RESET}"
    return f"{DIM}{st[:7]:<7}{RESET}"


def tail_log_lines(
    log_path: Optional[Path],
    max_lines: int = 2,
    max_bytes: int = 8192,
    filter_fn: Optional[Callable[[str], bool]] = None,
) -> List[str]:
    """Read the last `max_lines` meaningful non-empty lines from `log_path`."""
    if log_path is None or max_lines <= 0 or not log_path.is_file():
        return []
    try:
        size = log_path.stat().st_size
        if size <= 0:
            return []
        with open(log_path, "rb") as fh:
            if size > max_bytes:
                fh.seek(size - max_bytes)
            raw = fh.read()
        text = raw.decode("utf-8", errors="replace")
        # Drop partial leading line when we seeked into the middle of the file
        if size > max_bytes and "\n" in text:
            text = text.split("\n", 1)[1]
    except OSError:
        return []

    kept: List[str] = []
    for raw_line in text.splitlines():
        line = sanitize_single_line(raw_line)
        if not line:
            continue
        if filter_fn is not None and not filter_fn(line):
            continue
        kept.append(line)
    return kept[-max_lines:]


def read_error_excerpt(
    log_path: Optional[Path],
    max_lines: int = 10,
    max_bytes: int = 32768,
) -> List[str]:
    """Extract informative error lines (or tail lines) from a failing job log."""
    if log_path is None or not log_path.is_file():
        return []
    lines = tail_log_lines(log_path, max_lines=120, max_bytes=max_bytes)
    if not lines:
        return []
    matched = [ln for ln in lines if ERROR_LINE_RE.search(ln)]
    if matched:
        # Deduplicate preserving order while keeping the most recent lines
        dedup: List[str] = []
        for ln in matched:
            if ln not in dedup:
                dedup.append(ln)
        return dedup[-max_lines:]
    return lines[-max_lines:]


def add_batch_args(
    parser: argparse.ArgumentParser,
    default_jobs: int = DEFAULT_JOBS,
    include_verbose: bool = True,
    jobs_help: Optional[str] = None,
) -> None:
    """Register unified batch concurrency, fail-fast, and verbosity flags."""
    parser.add_argument(
        "-j",
        "--jobs",
        type=int,
        default=default_jobs,
        help=jobs_help or f"Maximum concurrent worker processes (default: {default_jobs}).",
    )
    ff_group = parser.add_mutually_exclusive_group()
    ff_group.add_argument(
        "--fail-fast",
        dest="fail_fast",
        action="store_true",
        default=True,
        help="Stop launching queued jobs and terminate active workers on first failure (default).",
    )
    ff_group.add_argument(
        "--no-fail-fast",
        "--keep-going",
        dest="fail_fast",
        action="store_false",
        help="Continue running all remaining jobs even if one fails.",
    )
    if include_verbose:
        parser.add_argument(
            "-v",
            "--verbose",
            action="store_true",
            help="Stream raw tool output directly instead of the compact live dashboard.",
        )


def _send_pgid_signal(proc: subprocess.Popen, sig: int) -> None:
    """Send signal to a child's process group, falling back to the direct PID."""
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, sig)
    except OSError:
        try:
            proc.send_signal(sig)
        except OSError:
            pass


def _pgid_has_live_procs(pgid: int) -> bool:
    """Return True if any non-zombie process in `pgid` is still alive."""
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        try:
            os.killpg(pgid, 0)
            return True
        except OSError:
            return False
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat_txt = (entry / "stat").read_text(encoding="utf-8", errors="ignore")
            rparen = stat_txt.rfind(")")
            if rparen < 0:
                continue
            fields = stat_txt[rparen + 2 :].split()
            if len(fields) < 3:
                continue
            state = fields[0]
            if state == "Z":
                continue
            if int(fields[2]) == pgid:
                return True
        except (OSError, ValueError):
            continue
    return False


def terminate_procs(procs: Sequence[subprocess.Popen], grace_sec: float = 1.5) -> None:
    """Cleanly SIGTERM active process groups and escalate surviving members to SIGKILL."""
    targets: List[Tuple[subprocess.Popen, int]] = []
    for p in procs:
        if p is None:
            continue
        try:
            pgid = os.getpgid(p.pid)
        except OSError:
            pgid = p.pid
        if p.poll() is None or _pgid_has_live_procs(pgid):
            targets.append((p, pgid))

    if not targets:
        return
    for p, pgid in targets:
        try:
            os.killpg(pgid, signal.SIGTERM)
        except OSError:
            _send_pgid_signal(p, signal.SIGTERM)

    deadline = time.monotonic() + max(0.0, grace_sec)
    while time.monotonic() < deadline:
        still_alive = [
            (p, pgid) for p, pgid in targets if p.poll() is None or _pgid_has_live_procs(pgid)
        ]
        if not still_alive:
            break
        time.sleep(0.05)

    for p, pgid in targets:
        if p.poll() is None or _pgid_has_live_procs(pgid):
            try:
                os.killpg(pgid, signal.SIGKILL)
            except OSError:
                _send_pgid_signal(p, signal.SIGKILL)
    for p, _ in targets:
        try:
            p.wait(timeout=0.5)
        except Exception:
            pass


@dataclass
class BatchJob:
    """State container for a single job managed by `BatchRunner`."""

    name: str
    display_name: str = ""
    cwd: Optional[Path] = None
    env: Optional[Dict[str, str]] = None
    cmd: Optional[List[str]] = None
    log_path: Optional[Path] = None
    status: str = "QUEUED"
    step: str = "-"
    result_summary: str = ""
    rc: int = -1
    start_time: float = 0.0
    end_time: float = 0.0
    proc: Optional[subprocess.Popen] = None
    log_fh: Optional[Any] = None
    error_hint: str = ""
    error_lines: List[str] = field(default_factory=list)
    trace_path: str = ""
    rss_mb: float = 0.0
    peak_rss_mb: float = 0.0
    meta: Dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not self.display_name:
            self.display_name = self.name

    def elapsed(self) -> float:
        if self.start_time <= 0.0:
            return 0.0
        end = self.end_time if self.end_time > 0.0 else time.monotonic()
        return max(0.0, end - self.start_time)

    def is_terminal(self) -> bool:
        return self.status in TERMINAL_STATUSES


@dataclass
class BatchConfig:
    """Configuration and pluggable per-tool hooks for `BatchRunner`."""

    title: str
    item_header: str = "Target"
    max_jobs: int = DEFAULT_JOBS
    fail_fast: bool = True
    fail_statuses: Tuple[str, ...] = ("FAIL",)
    poll_interval: float = 0.5
    show_single_detail: bool = True
    single_detail_lines: int = 2
    verbose: bool = False
    verbose_passthrough: bool = False
    project_root: Optional[Path] = None
    name_width: int = 0
    force_tty: Optional[bool] = None
    stream: Optional[TextIO] = None
    cmd_builder: Optional[Callable[[BatchJob], List[str]]] = None
    step_poller: Optional[Callable[[BatchJob], Optional[str]]] = None
    result_parser: Optional[Callable[[BatchJob], None]] = None
    output_tailer: Optional[Callable[[BatchJob, int], List[str]]] = None
    on_job_start: Optional[Callable[[BatchJob], None]] = None
    on_job_finish: Optional[Callable[[BatchJob], None]] = None


@dataclass
class BatchResult:
    """Summary object returned by `BatchRunner.run()`."""

    jobs: List[BatchJob]
    wall_sec: float
    interrupted: bool = False
    fail_fast_triggered: bool = False
    first_failed_job: Optional[BatchJob] = None

    @property
    def passed_count(self) -> int:
        return sum(1 for j in self.jobs if j.status == "PASS")

    @property
    def warn_count(self) -> int:
        return sum(1 for j in self.jobs if j.status == "WARN")

    @property
    def timing_count(self) -> int:
        return sum(1 for j in self.jobs if j.status == "TIMING")

    @property
    def failed_count(self) -> int:
        return sum(1 for j in self.jobs if j.status == "FAIL")

    @property
    def aborted_count(self) -> int:
        return sum(1 for j in self.jobs if j.status == "ABORTED")

    @property
    def skipped_count(self) -> int:
        return sum(1 for j in self.jobs if j.status == "SKIPPED")

    def has_failures(self, fail_statuses: Sequence[str] = ("FAIL",)) -> bool:
        fs = set(fail_statuses)
        return any(j.status in fs or j.status == "ABORTED" for j in self.jobs)

    def exit_code(self, fail_statuses: Sequence[str] = ("FAIL",)) -> int:
        if self.interrupted:
            return 130
        if self.has_failures(fail_statuses):
            return 1
        return 0


class BatchRunner:
    """Bounded parallel process-group runner with live ANSI dashboard & fail-fast."""

    def __init__(self, jobs: List[BatchJob], config: BatchConfig):
        self.jobs = jobs
        self.config = config
        self.stream: TextIO = config.stream if config.stream is not None else sys.stdout
        self.is_tty: bool = (
            config.force_tty
            if config.force_tty is not None
            else bool(getattr(self.stream, "isatty", lambda: False)())
        )
        self.max_workers: int = max(1, min(int(config.max_jobs), max(1, len(jobs))))
        self.fail_statuses: Set[str] = set(config.fail_statuses)
        self.prev_lines: int = 0
        self.wall_start: float = 0.0

    def _compute_name_width(self, term_cols: int) -> int:
        if self.config.name_width > 0:
            return self.config.name_width
        longest = max(
            [len(self.config.item_header)] + [len(j.display_name) for j in self.jobs],
            default=16,
        )
        # Leave ample room for Status (7) + Time (6) + RAM (8) + step/result column
        max_allowed = max(14, min(28, term_cols - 52))
        return max(14, min(longest, max_allowed))

    def _job_detail_text(self, job: BatchJob, avail_w: int) -> str:
        if job.status in ("PASS", "WARN", "TIMING"):
            txt = job.result_summary or job.step or "completed"
        elif job.status == "FAIL":
            if job.result_summary:
                txt = job.result_summary
            else:
                hint = job.error_hint or (job.error_lines[0] if job.error_lines else "see log")
                rc_note = f"rc={job.rc}" if job.rc >= 0 else "failed"
                txt = f"{rc_note} ({hint})"
        elif job.status in ("ABORTED", "SKIPPED"):
            txt = job.step or job.status.lower()
        else:
            txt = job.step or "-"
        return truncate_text(sanitize_single_line(txt), avail_w)

    def _render_dashboard(self) -> None:
        if not self.is_tty:
            return

        term_cols = shutil.get_terminal_size((120, 40)).columns
        name_w = self._compute_name_width(term_cols)
        # "<name> <status7> <time6> <ram8>  <detail>"
        prefix_w = name_w + 1 + 7 + 1 + 6 + 1 + 8 + 2
        avail_w = max(16, term_cols - prefix_w - 1)
        rule_w = max(40, min(term_cols - 1, 118))

        done_cnt = sum(1 for j in self.jobs if j.is_terminal())
        pass_cnt = sum(1 for j in self.jobs if j.status == "PASS")
        warn_cnt = sum(1 for j in self.jobs if j.status == "WARN")
        timing_cnt = sum(1 for j in self.jobs if j.status == "TIMING")
        fail_cnt = sum(1 for j in self.jobs if j.status == "FAIL")
        abort_cnt = sum(1 for j in self.jobs if j.status == "ABORTED")
        skip_cnt = sum(1 for j in self.jobs if j.status == "SKIPPED")
        run_cnt = sum(1 for j in self.jobs if j.status == "RUNNING")
        active_mem_mb = sum(j.rss_mb for j in self.jobs if j.status == "RUNNING")
        wall_s = fmt_duration(time.monotonic() - self.wall_start)

        stat_parts = [
            f"workers={run_cnt}/{self.max_workers}",
            f"done={done_cnt}/{len(self.jobs)}",
            f"{GREEN}pass={pass_cnt}{RESET}",
        ]
        if timing_cnt:
            stat_parts.append(f"{YELLOW}timing={timing_cnt}{RESET}")
        if warn_cnt:
            stat_parts.append(f"{YELLOW}warn={warn_cnt}{RESET}")
        stat_parts.append(f"{RED if fail_cnt else DIM}fail={fail_cnt}{RESET}")
        if abort_cnt:
            stat_parts.append(f"{YELLOW}abort={abort_cnt}{RESET}")
        if skip_cnt:
            stat_parts.append(f"{DIM}skip={skip_cnt}{RESET}")
        stat_parts.append(f"ram={fmt_mem(active_mem_mb)}")
        stat_parts.append(f"wall={wall_s}")

        header = f"{BOLD}{CYAN}{self.config.title}{RESET} [{' | '.join(stat_parts)}]"
        if visible_len(header) >= term_cols:
            compact = (
                f"{BOLD}{CYAN}{truncate_text(self.config.title, 26)}{RESET} "
                f"[w={run_cnt}/{self.max_workers} {done_cnt}/{len(self.jobs)} "
                f"{GREEN}ok={pass_cnt}{RESET} {RED if fail_cnt else DIM}err={fail_cnt}{RESET} "
                f"{fmt_mem(active_mem_mb)} {wall_s}]"
            )
            header = compact
            if visible_len(header) >= term_cols:
                header = truncate_text(strip_ansi(header), max(20, term_cols - 1))

        lines: List[str] = [
            header,
            f"{DIM}{self.config.item_header:<{name_w}} {'Status':<7} {'Time':>6} {'RAM':>8}  {'Current Step / Result'}{RESET}",
            f"{DIM}{'-' * rule_w}{RESET}",
        ]

        for j in self.jobs:
            if j.status == "RUNNING":
                ram_s = fmt_mem(j.rss_mb, is_peak=False)
            elif j.peak_rss_mb > 0.0:
                ram_s = fmt_mem(j.peak_rss_mb, is_peak=True)
            else:
                ram_s = "-"
            dname = truncate_text(j.display_name, name_w)
            detail = self._job_detail_text(j, avail_w)
            lines.append(
                f"{dname:<{name_w}} {status_badge(j.status)} {fmt_duration(j.elapsed()):>6} {ram_s:>8}  {detail}"
            )

        # Single-job compact 1-2 line live detail/tail strip beneath the 1-row table
        if len(self.jobs) == 1 and self.config.show_single_detail:
            only = self.jobs[0]
            if only.log_path is not None:
                rel_log = rel_path_str(only.log_path, self.config.project_root)
                log_line = truncate_text(f"  log: {rel_log}", max(20, term_cols - 1))
                lines.append(f"{DIM}{log_line}{RESET}")
            tail_n = max(0, int(self.config.single_detail_lines))
            if tail_n > 0:
                if self.config.output_tailer is not None:
                    tail = self.config.output_tailer(only, tail_n) or []
                else:
                    tail = tail_log_lines(only.log_path, max_lines=tail_n)
                for tl in tail[-tail_n:]:
                    clean_tl = truncate_text(f"  > {sanitize_single_line(tl)}", max(20, term_cols - 1))
                    lines.append(f"{DIM}{clean_tl}{RESET}")

        buf: List[str] = []
        if self.prev_lines > 0:
            buf.append(f"\033[{self.prev_lines}F")
        for line in lines:
            buf.append(f"\033[2K{line}\n")
        # Clear any leftover lines if the single-job detail strip shrank
        if self.prev_lines > len(lines):
            extra = self.prev_lines - len(lines)
            for _ in range(extra):
                buf.append("\033[2K\n")
            buf.append(f"\033[{extra}F")

        self.stream.write("".join(buf))
        self.stream.flush()
        self.prev_lines = len(lines)

    def _emit_non_tty_start(self, job: BatchJob) -> None:
        if self.is_tty:
            return
        log_note = f" -> {rel_path_str(job.log_path, self.config.project_root)}" if job.log_path else ""
        self.stream.write(f"  [START  ] {job.display_name:<22}{log_note}\n")
        self.stream.flush()

    def _emit_non_tty_finish(self, job: BatchJob) -> None:
        if self.is_tty:
            return
        peak_s = f", peak={fmt_mem(job.peak_rss_mb)}" if job.peak_rss_mb > 0.0 else ""
        detail = self._job_detail_text(job, 120)
        detail_s = f" | {detail}" if detail and detail != "-" else ""
        self.stream.write(
            f"  [{job.status:<7}] {job.display_name:<22} ({fmt_duration(job.elapsed())}{peak_s}){detail_s}\n"
        )
        self.stream.flush()

    def _close_log(self, job: BatchJob) -> None:
        if job.log_fh is not None:
            try:
                job.log_fh.flush()
                job.log_fh.close()
            except Exception:
                pass
            job.log_fh = None

    def _build_cmd(self, job: BatchJob) -> List[str]:
        if self.config.cmd_builder is not None:
            return list(self.config.cmd_builder(job))
        if job.cmd is not None:
            return list(job.cmd)
        raise ValueError(f"BatchJob '{job.name}' has no cmd and no cmd_builder configured.")

    def _finalize_job(self, job: BatchJob) -> None:
        job.end_time = time.monotonic()
        job.rss_mb = 0.0
        self._close_log(job)
        if self.config.result_parser is not None:
            self.config.result_parser(job)
        else:
            job.status = "PASS" if job.rc == 0 else "FAIL"
        if job.status in self.fail_statuses and not job.error_lines:
            job.error_lines = read_error_excerpt(job.log_path, max_lines=8)
        if self.config.on_job_finish is not None:
            self.config.on_job_finish(job)

    def _abort_active_and_skip_queued(self, reason: str, exclude_job: Optional[BatchJob] = None) -> None:
        active_jobs = [
            j for j in self.jobs
            if j is not exclude_job and j.status == "RUNNING" and j.proc is not None
        ]
        if active_jobs:
            terminate_procs([j.proc for j in active_jobs if j.proc is not None], grace_sec=1.5)
            now = time.monotonic()
            for j in active_jobs:
                j.end_time = now
                j.rss_mb = 0.0
                if j.proc is not None and j.proc.returncode is not None:
                    j.rc = j.proc.returncode
                self._close_log(j)
                j.status = "ABORTED"
                j.step = f"aborted ({reason})"
                self._emit_non_tty_finish(j)

        for j in self.jobs:
            if j.status in ("QUEUED", "PREP"):
                j.status = "SKIPPED"
                j.step = f"skipped ({reason})"

    def _run_verbose(self) -> BatchResult:
        """Sequential raw-streaming execution when `-v/--verbose` is requested."""
        self.wall_start = time.monotonic()
        fail_fast_triggered = False
        first_failed_job: Optional[BatchJob] = None
        interrupted = False

        # Check pre-failed jobs (e.g., prep stage failures)
        for j in self.jobs:
            if j.status in self.fail_statuses:
                first_failed_job = j
                if self.config.fail_fast:
                    fail_fast_triggered = True
                    self._abort_active_and_skip_queued("fail-fast")
                    return BatchResult(
                        jobs=self.jobs,
                        wall_sec=time.monotonic() - self.wall_start,
                        fail_fast_triggered=True,
                        first_failed_job=first_failed_job,
                    )

        try:
            for job in self.jobs:
                if job.status != "QUEUED":
                    continue
                cmd = self._build_cmd(job)
                rel_log = rel_path_str(job.log_path, self.config.project_root) if job.log_path else ""
                log_suffix = f" {DIM}(log: {rel_log}){RESET}" if rel_log else ""
                self.stream.write(f"\n{BOLD}{CYAN}▶ {job.display_name}{RESET}{log_suffix}\n")
                self.stream.flush()

                job.start_time = time.monotonic()
                job.status = "RUNNING"
                job.step = "running"
                if self.config.on_job_start is not None:
                    self.config.on_job_start(job)

                cwd_str = str(job.cwd) if job.cwd is not None else None
                if self.config.verbose_passthrough:
                    job.proc = subprocess.Popen(
                        cmd,
                        cwd=cwd_str,
                        env=job.env,
                        start_new_session=True,
                    )
                    job.rc = job.proc.wait()
                else:
                    if job.log_path is not None:
                        job.log_path.parent.mkdir(parents=True, exist_ok=True)
                        job.log_fh = open(job.log_path, "w", encoding="utf-8", errors="replace")
                    job.proc = subprocess.Popen(
                        cmd,
                        cwd=cwd_str,
                        env=job.env,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=True,
                        errors="replace",
                        bufsize=1,
                        start_new_session=True,
                    )
                    assert job.proc.stdout is not None
                    for raw_line in job.proc.stdout:
                        self.stream.write(raw_line)
                        self.stream.flush()
                        if job.log_fh is not None:
                            job.log_fh.write(raw_line)
                            job.log_fh.flush()
                    job.rc = job.proc.wait()

                self._finalize_job(job)

                if job.status in self.fail_statuses:
                    if first_failed_job is None:
                        first_failed_job = job
                    if self.config.fail_fast:
                        fail_fast_triggered = True
                        self._abort_active_and_skip_queued("fail-fast", exclude_job=job)
                        break
        except KeyboardInterrupt:
            interrupted = True
            self.stream.write(f"\n{BOLD}{YELLOW}⚠ Interrupted by user — terminating active workers...{RESET}\n")
            self.stream.flush()
            self._abort_active_and_skip_queued("Ctrl+C")

        return BatchResult(
            jobs=self.jobs,
            wall_sec=time.monotonic() - self.wall_start,
            interrupted=interrupted,
            fail_fast_triggered=fail_fast_triggered,
            first_failed_job=first_failed_job,
        )

    def run(self) -> BatchResult:
        """Execute all jobs using either the live dashboard or verbose streaming mode."""
        if not self.jobs:
            return BatchResult(jobs=[], wall_sec=0.0)
        if self.config.verbose:
            return self._run_verbose()

        self.wall_start = time.monotonic()
        fail_fast_triggered = False
        first_failed_job: Optional[BatchJob] = None
        interrupted = False

        if not self.is_tty:
            ff_s = "on" if self.config.fail_fast else "off"
            self.stream.write(
                f"{self.config.title} ({len(self.jobs)} job(s), -j {self.max_workers}, fail-fast={ff_s})\n"
            )
            self.stream.flush()

        # Check for pre-failed jobs (e.g., config/prep failure before dispatch)
        for j in self.jobs:
            if j.status in self.fail_statuses:
                first_failed_job = j
                if self.config.fail_fast:
                    fail_fast_triggered = True
                    self._abort_active_and_skip_queued("fail-fast")
                    self._render_dashboard()
                    return BatchResult(
                        jobs=self.jobs,
                        wall_sec=time.monotonic() - self.wall_start,
                        fail_fast_triggered=True,
                        first_failed_job=first_failed_job,
                    )

        try:
            while True:
                # 1. Sample live RSS for active process groups
                active_pgids = {
                    j.proc.pid
                    for j in self.jobs
                    if j.status == "RUNNING" and j.proc is not None
                }
                rss_by_pgid = sample_pgid_rss_mb(active_pgids)

                # 2. Reap finished jobs and poll running jobs
                for j in self.jobs:
                    if j.status != "RUNNING" or j.proc is None:
                        continue
                    cur_rss = rss_by_pgid.get(j.proc.pid, 0.0)
                    if cur_rss > 0.0:
                        j.rss_mb = cur_rss
                        if cur_rss > j.peak_rss_mb:
                            j.peak_rss_mb = cur_rss

                    rc = j.proc.poll()
                    if rc is not None:
                        j.rc = rc
                        self._finalize_job(j)
                        self._emit_non_tty_finish(j)
                        if j.status in self.fail_statuses and first_failed_job is None:
                            first_failed_job = j
                        if self.config.fail_fast and j.status in self.fail_statuses and not fail_fast_triggered:
                            fail_fast_triggered = True
                    elif self.config.step_poller is not None:
                        step_val = self.config.step_poller(j)
                        if step_val:
                            j.step = step_val
                        # Support mid-run early failure detection (e.g., SBY task FAIL/ERROR)
                        if j.meta.get("early_fail") and self.config.fail_fast and not fail_fast_triggered:
                            fail_fast_triggered = True
                            first_failed_job = j
                            terminate_procs([j.proc], grace_sec=1.0)
                            j.rc = j.proc.returncode if j.proc.returncode is not None else 1
                            j.status = "FAIL"
                            self._finalize_job(j)
                            j.status = "FAIL"
                            self._emit_non_tty_finish(j)

                # 3. Fail-fast teardown or dispatch next queued jobs
                if fail_fast_triggered:
                    self._abort_active_and_skip_queued("fail-fast", exclude_job=first_failed_job)
                else:
                    active_cnt = sum(1 for j in self.jobs if j.status == "RUNNING")
                    for j in self.jobs:
                        if active_cnt >= self.max_workers:
                            break
                        if j.status != "QUEUED":
                            continue
                        cmd = self._build_cmd(j)
                        if j.log_path is not None:
                            j.log_path.parent.mkdir(parents=True, exist_ok=True)
                            j.log_fh = open(j.log_path, "w", encoding="utf-8", errors="replace")
                            stdout_target: Any = j.log_fh
                        else:
                            stdout_target = subprocess.DEVNULL
                        j.start_time = time.monotonic()
                        j.status = "RUNNING"
                        if j.step in ("", "-"):
                            j.step = "starting"
                        cwd_str = str(j.cwd) if j.cwd is not None else None
                        j.proc = subprocess.Popen(
                            cmd,
                            cwd=cwd_str,
                            env=j.env,
                            stdout=stdout_target,
                            stderr=subprocess.STDOUT,
                            start_new_session=True,
                        )
                        active_cnt += 1
                        if self.config.on_job_start is not None:
                            self.config.on_job_start(j)
                        self._emit_non_tty_start(j)

                # 4. Redraw live ANSI dashboard
                self._render_dashboard()

                # 5. Exit when no jobs remain queued or running
                if not any(j.status in ("QUEUED", "RUNNING") for j in self.jobs):
                    break
                time.sleep(self.config.poll_interval)

        except KeyboardInterrupt:
            interrupted = True
            self._abort_active_and_skip_queued("Ctrl+C")
            self._render_dashboard()
            self.stream.write(
                f"\n{BOLD}{YELLOW}⚠ {self.config.title} interrupted by user — active workers terminated.{RESET}\n"
            )
            self.stream.flush()

        return BatchResult(
            jobs=self.jobs,
            wall_sec=time.monotonic() - self.wall_start,
            interrupted=interrupted,
            fail_fast_triggered=fail_fast_triggered,
            first_failed_job=first_failed_job,
        )


def print_failure_report(
    result: BatchResult,
    project_root: Optional[Path] = None,
    fail_statuses: Sequence[str] = ("FAIL",),
    stream: Optional[TextIO] = None,
) -> None:
    """Print concise failure excerpts, log paths, and trace/waveform paths for failing jobs."""
    out = stream if stream is not None else sys.stdout
    fs = set(fail_statuses)
    failed_jobs = [j for j in result.jobs if j.status in fs]
    if not failed_jobs:
        return

    out.write(f"\n{BOLD}{RED}Failure Details:{RESET}\n")
    for j in failed_jobs:
        rc_s = f"rc={j.rc}" if j.rc >= 0 else j.status
        hint_s = f" — {j.error_hint}" if j.error_hint else ""
        out.write(f"  {BOLD}{RED}• {j.display_name}{RESET} ({rc_s}{hint_s})\n")
        if j.log_path is not None:
            out.write(f"    {DIM}log   :{RESET} {rel_path_str(j.log_path, project_root)}\n")
        if j.trace_path:
            out.write(f"    {DIM}trace :{RESET} {j.trace_path}\n")
        excerpt = j.error_lines or read_error_excerpt(j.log_path, max_lines=8)
        for ln in excerpt[:8]:
            out.write(f"    {RED}│{RESET} {ln}\n")

    if result.fail_fast_triggered and (result.aborted_count > 0 or result.skipped_count > 0):
        out.write(
            f"\n  {YELLOW}Fail-fast stopped batch after first failure "
            f"(aborted={result.aborted_count}, skipped={result.skipped_count}; "
            f"re-run with --no-fail-fast to run all jobs).{RESET}\n"
        )
    out.flush()
