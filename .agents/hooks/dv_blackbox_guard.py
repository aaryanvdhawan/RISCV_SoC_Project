#!/usr/bin/env python3
"""
dv_blackbox_guard.py - Hard PreToolUse Black-Box Isolation Hook for Clean-Room DV Sessions.

Active ONLY when the current conversation is tagged with `[CLEAN-ROOM-DV-SESSION]`
(either in `lastUserInput` or in the beginning of `transcriptPath`). Normal designer
conversations pass through untouched with `{"decision": "allow"}`.

When active, enforces:
1. No reading/searching/listing `rtl/`, `Testbenches/`, `.git/`, `*.sv`, `*.v`,
   `V*___024root*`, or `*_dv_top.sv`.
2. Searches (`grep_search`, `find_by_name`) must be scoped inside `docs/` or `verif/`.
3. File writes/edits allowed ONLY under `verif/` (and never `.sv`/`.v` or `V*___024root*`).
4. Shell commands (`run_command`) restricted strictly to single invocations of
   `python3 .agents/skills/verilator-dv/scripts/dv_manager.py ...` (no chaining, pipes,
   redirections, subshells, `git`, or arbitrary shell commands).
5. Blocks spawning unguarded subagents or sending messages back to the designer mid-run.
"""

import json
import os
import re
import sys
from pathlib import Path
from typing import Any, Dict, Optional

MARKER = "[CLEAN-ROOM-DV-SESSION]"

FORBIDDEN_PATH_PATTERNS = [
    re.compile(r"(^|/|\\)rtl(/|\\|$)", re.IGNORECASE),
    re.compile(r"(^|/|\\)testbenches(/|\\|$)", re.IGNORECASE),
    re.compile(r"(^|/|\\)\.git(/|\\|$)", re.IGNORECASE),
    re.compile(r"\.sv$", re.IGNORECASE),
    re.compile(r"\.v$", re.IGNORECASE),
    re.compile(r"V[A-Za-z0-9_]*___024root", re.IGNORECASE),
    re.compile(r"_dv_top\.sv", re.IGNORECASE),
]

SHELL_META_RE = re.compile(r"[;&|`$><\n\r]")

ALLOWED_DV_CMD_RE = re.compile(
    r"^python3\s+(\./)?\.agents/skills/verilator-dv/scripts/dv_manager\.py(\s+.*)?$"
)


def allow() -> None:
    print(json.dumps({"decision": "allow"}))
    sys.exit(0)


def deny(reason: str) -> None:
    print(json.dumps({"decision": "deny", "reason": f"[Clean-Room DV Guard] {reason}"}))
    sys.exit(0)


def is_clean_room_dv_session(payload: Dict[str, Any]) -> bool:
    last_input = str(payload.get("lastUserInput") or "")
    if MARKER in last_input:
        return True
    transcript_path = payload.get("transcriptPath")
    if transcript_path:
        try:
            with Path(transcript_path).open("r", encoding="utf-8", errors="ignore") as f:
                for _ in range(10):
                    line = f.readline()
                    if not line:
                        break
                    entry = json.loads(line)
                    if entry.get("role") == "user" and MARKER in str(entry.get("content", "")):
                        return True
        except Exception:
            pass
    return False


def has_forbidden_path(value: str) -> Optional[str]:
    norm = value.replace("\\", "/").strip()
    for pat in FORBIDDEN_PATH_PATTERNS:
        if pat.search(norm):
            return f"Access to forbidden RTL/build/git path is blocked: '{value}'"
    return None


def extract_path_args(args: Dict[str, Any]) -> list[str]:
    keys = (
        "Path",
        "path",
        "AbsolutePath",
        "TargetFile",
        "SearchPath",
        "SearchDirectory",
        "DirectoryPath",
    )
    found = []
    for k in keys:
        v = args.get(k)
        if isinstance(v, str) and v.strip():
            found.append(v.strip())
    return found


def is_under_dir(path_str: str, workspace_roots: list[str], allowed_subdirs: tuple[str, ...]) -> bool:
    p = Path(path_str)
    if not p.is_absolute() and workspace_roots:
        p = Path(workspace_roots[0]) / p
    try:
        resolved = p.resolve()
    except OSError:
        resolved = p
    for root in workspace_roots:
        root_p = Path(root).resolve()
        for sub in allowed_subdirs:
            target = (root_p / sub).resolve()
            if resolved == target or target in resolved.parents:
                return True
    return False


def main() -> None:
    try:
        raw = sys.stdin.read()
        payload = json.loads(raw) if raw.strip() else {}
    except Exception:
        allow()

    if not is_clean_room_dv_session(payload):
        allow()

    tool_call = payload.get("toolCall") or {}
    tool_name = str(tool_call.get("name") or "").lower()
    args = tool_call.get("args") or {}
    workspaces = payload.get("workspacePaths") or []
    if not workspaces and payload.get("cwd"):
        workspaces = [payload["cwd"]]

    # 1. Block subagent spawning / peer messaging inside clean-room DV
    if tool_name in ("invoke_subagent", "send_message", "run_workflow", "swarm"):
        deny(f"Tool '{tool_name}' is disabled inside a clean-room DV session.")

    # 2. Check all path-bearing arguments for forbidden RTL/build/git targets
    paths = extract_path_args(args)
    for p_str in paths:
        err = has_forbidden_path(p_str)
        if err:
            deny(err)

    # 3. Scope directory/search tools to docs/, verif/, or .agents/skills/verilator-dv/
    if tool_name in ("grep_search", "find_by_name", "list_dir"):
        allowed_read_dirs = ("docs", "verif", ".agents/skills/verilator-dv")
        if not paths:
            deny(f"'{tool_name}' must specify a path under docs/ or verif/.")
        for p_str in paths:
            if not is_under_dir(p_str, workspaces, allowed_read_dirs):
                deny(
                    f"'{tool_name}' path '{p_str}' must be scoped inside docs/, verif/, "
                    "or .agents/skills/verilator-dv/."
                )

    # 4. Scope file writes/edits strictly to verif/
    if tool_name in ("write_file", "edit_file", "replace_file_content", "multi_replace_file_content"):
        for p_str in paths:
            if not is_under_dir(p_str, workspaces, ("verif",)):
                deny(f"Write/edit tool '{tool_name}' is restricted to verif/ (blocked: '{p_str}').")

    # 5. Restrict run_command strictly to dv_manager.py without shell chaining
    if tool_name == "run_command":
        cmd = str(args.get("CommandLine") or "").strip()
        if SHELL_META_RE.search(cmd):
            deny(
                "Shell chaining, pipes, redirections, and subshells are blocked in clean-room DV. "
                "Run `python3 .agents/skills/verilator-dv/scripts/dv_manager.py ...` directly."
            )
        if not ALLOWED_DV_CMD_RE.match(cmd):
            deny(
                "Only `python3 .agents/skills/verilator-dv/scripts/dv_manager.py ...` commands "
                f"are permitted in clean-room DV (blocked: '{cmd}')."
            )
        err = has_forbidden_path(cmd)
        if err:
            deny(err)

    allow()


if __name__ == "__main__":
    main()
