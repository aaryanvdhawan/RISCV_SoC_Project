#!/usr/bin/env python3
"""
context_save_guard.py - Soft-Enforced 90% Context Window Save & Handoff Hook.

Monitors live token usage from Antigravity's `transcript.jsonl` against a
model-aware context window table (`context_save_config.json`, overridable via
config or env vars).

Lifecycle behavior:
1. PreInvocation:
   - Reads the latest PLANNER_RESPONSE from the tail of `transcriptPath` in O(1).
   - If usage drops below `reset_threshold` (e.g. after `/compact`), clears saved
     trigger state so future threshold crossings fire cleanly.
   - Once usage reaches `warn_threshold` (default 90%, and again at
     `critical_threshold` 95% if the user keeps going after a completed handoff),
     injects a one-time `systemMessage` (plus `metadata.user_markdown` banner)
     instructing the agent to:
       a) Update required documentation (.agents/CONTEXT.md, active plan under
          .agents/plans/, sv-doc-gen if rtl/ changed, docs/ROADMAP.md / README.md
          as applicable).
       b) Emit a compact, token-efficient inline copy-paste prompt under
          `## Next-Session Handoff Prompt` in a fenced code block.
   - Automatically adapts instructions for `[CLEAN-ROOM-DV-SESSION]` subagents so
     this hook never conflicts with `dv_blackbox_guard.py`.
2. Stop:
   - When `terminationReason == "NO_TOOL_CALL"` and context usage >= threshold,
     verifies that:
       a) Required documentation was updated (when non-doc repo files are dirty)
          or explicitly noted as N/A, AND
       b) An inline `## Next-Session Handoff Prompt` fenced code block was emitted
          in the visible response (ignoring `thinking`).
   - If either is missing (up to `max_stop_continuations`), returns
     `{"decision": "continue", "reason": "..."}` to enforce completion before the
     turn ends. Never blocks user cancellations, errors, or budget terminations.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
CONFIG_PATH = SCRIPT_DIR / "context_save_config.json"

CLEAN_ROOM_MARKER = "[CLEAN-ROOM-DV-SESSION]"

DEFAULT_CONFIG: Dict[str, Any] = {
    "warn_threshold": 0.90,
    "critical_threshold": 0.95,
    "reset_threshold": 0.85,
    "enforce_on_stop": True,
    "max_stop_continuations": 2,
    "default_context_window": 200000,
    "override_context_window": None,
    "handoff_header_marker": "## Next-Session Handoff Prompt",
    "model_context_windows": {
        "gemini-4-neon": 512000,
        "gemini-4-carbon": 512000,
        "gemini-4-hydrogen": 512000,
        "gemini-4-helium": 512000,
        "gemini-": 512000,
        "claude-": 200000,
        "gpt-5": 400000,
        "gpt-4.1": 1000000,
        "gpt-4o": 128000,
    },
    "required_doc_paths": [
        ".agents/CONTEXT.md",
        ".agents/plans/",
        "docs/",
        "AGENTS.md",
        "README.md",
    ],
    "rtl_source_paths": ["rtl/"],
}

DOC_NA_RE = re.compile(
    r"(?:doc(?:umentation)?\s+updates?\s*[:\-]?\s*(?:n/?a|none|not\s+needed|not\s+required|no\s+changes|already\s+up[- ]to[- ]date)"
    r"|no\s+doc(?:umentation)?\s+updates?\s+(?:needed|required))",
    re.IGNORECASE,
)

FENCED_BLOCK_RE = re.compile(r"```[a-zA-Z0-9_-]*\s*\n(.*?)\n```", re.DOTALL)

WRITE_TOOL_NAMES = {
    "write_file",
    "edit_file",
    "replace_file_content",
    "multi_replace_file_content",
}

METADATA_KEYS = {
    "step_index",
    "source",
    "type",
    "status",
    "created_at",
    "model",
    "input_tokens",
    "cache_read_tokens",
    "cache_creation_tokens",
    "cache_write_tokens",
    "output_tokens",
    "thinking",
    "tool_calls",
    "truncated_fields",
    "exit_code",
}


def emit(obj: Dict[str, Any]) -> None:
    print(json.dumps(obj))
    sys.exit(0)


def load_config() -> Dict[str, Any]:
    cfg = dict(DEFAULT_CONFIG)
    if CONFIG_PATH.is_file():
        try:
            loaded = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                cfg.update(loaded)
        except Exception:
            pass

    env_override = os.environ.get("AGY_CONTEXT_WINDOW_OVERRIDE", "").strip()
    if env_override:
        try:
            val = int(env_override)
            if val > 0:
                cfg["override_context_window"] = val
        except ValueError:
            pass

    env_thresh = os.environ.get("AGY_CONTEXT_SAVE_THRESHOLD", "").strip()
    if env_thresh:
        try:
            val = float(env_thresh)
            if 0.0 < val < 1.0:
                cfg["warn_threshold"] = val
                cfg["reset_threshold"] = max(0.0, val - 0.05)
                cfg["critical_threshold"] = min(0.99, val + 0.05)
        except ValueError:
            pass

    return cfg


def resolve_context_window(model_name: str, cfg: Dict[str, Any]) -> int:
    override = cfg.get("override_context_window")
    if isinstance(override, int) and override > 0:
        return override

    norm = (model_name or "").strip().lower()
    if not norm or norm == "auto":
        return int(cfg.get("default_context_window", 200000))

    table = cfg.get("model_context_windows") or {}
    best_len = -1
    best_limit: Optional[int] = None
    for key, limit in table.items():
        k = str(key).strip().lower()
        if not k or not isinstance(limit, int) or limit <= 0:
            continue
        if norm.startswith(k) or k in norm:
            if len(k) > best_len:
                best_len = len(k)
                best_limit = limit

    if best_limit is not None:
        return best_limit

    # Fallback for unlisted explicit 1M suffix/tag (e.g., model-foo[1m])
    if re.search(r"(\[1m\]|[:_-]1m\b)", norm):
        return 1000000

    return int(cfg.get("default_context_window", 200000))


def is_clean_room_dv_session(payload: Dict[str, Any]) -> bool:
    if CLEAN_ROOM_MARKER in str(payload.get("lastUserInput") or ""):
        return True
    transcript_path = payload.get("transcriptPath")
    if transcript_path:
        try:
            with Path(transcript_path).open("r", encoding="utf-8", errors="ignore") as f:
                for _ in range(12):
                    line = f.readline()
                    if not line:
                        break
                    entry = json.loads(line)
                    content = str(entry.get("content", ""))
                    if CLEAN_ROOM_MARKER in content:
                        return True
        except Exception:
            pass
    return False


def read_tail_lines(path: Path, max_bytes: int = 262144) -> List[str]:
    """Read lines near the end of a JSONL file without scanning the entire file."""
    size = path.stat().st_size
    if size == 0:
        return []
    start = max(0, size - max_bytes)
    with path.open("rb") as f:
        f.seek(start)
        data = f.read()
    text = data.decode("utf-8", errors="ignore")
    lines = text.splitlines()
    if start > 0 and lines:
        # First line may be partial because we seeked into the middle of the file.
        lines = lines[1:]
    return lines


def get_latest_usage(transcript_path: Path) -> Optional[Dict[str, Any]]:
    """Return token usage & metadata from the latest PLANNER_RESPONSE entry."""
    if not transcript_path.is_file():
        return None

    for window in (65536, 262144, 1048576, 4194304):
        lines = read_tail_lines(transcript_path, max_bytes=window)
        for line in reversed(lines):
            if '"PLANNER_RESPONSE"' not in line:
                continue
            try:
                obj = json.loads(line)
            except Exception:
                continue
            if obj.get("type") != "PLANNER_RESPONSE":
                continue
            in_tok = int(obj.get("input_tokens") or 0)
            cache_read = int(obj.get("cache_read_tokens") or 0)
            cache_create = int(
                obj.get("cache_creation_tokens")
                or obj.get("cache_write_tokens")
                or 0
            )
            out_tok = int(obj.get("output_tokens") or 0)
            prompt_tok = in_tok + cache_read + cache_create
            total_tok = prompt_tok + out_tok
            if total_tok <= 0:
                continue
            return {
                "step_index": int(obj.get("step_index") or 0),
                "model": str(obj.get("model") or ""),
                "input_tokens": in_tok,
                "cache_read_tokens": cache_read,
                "cache_creation_tokens": cache_create,
                "output_tokens": out_tok,
                "prompt_tokens": prompt_tok,
                "total_tokens": total_tok,
            }
        if transcript_path.stat().st_size <= window:
            break
    return None


def get_state_path(payload: Dict[str, Any]) -> Path:
    art_dir = payload.get("artifactDirectoryPath")
    if art_dir:
        scratch = Path(art_dir) / "scratch"
        try:
            scratch.mkdir(parents=True, exist_ok=True)
            return scratch / ".context_save_state.json"
        except OSError:
            pass
    conv_id = re.sub(r"[^A-Za-z0-9_-]", "_", str(payload.get("conversationId") or "default"))
    return Path("/tmp") / f"agy_context_save_{conv_id}.json"


def load_state(state_path: Path, conv_id: str) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    all_state: Dict[str, Any] = {}
    if state_path.is_file():
        try:
            raw = json.loads(state_path.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                all_state = raw
        except Exception:
            all_state = {}
    conv_state = all_state.get(conv_id)
    if not isinstance(conv_state, dict):
        conv_state = {
            "active_bucket": None,
            "notified_buckets": [],
            "completed_buckets": [],
            "triggered_at_step": 0,
            "stop_continuations": 0,
        }
    return all_state, conv_state


def save_state(state_path: Path, all_state: Dict[str, Any], conv_id: str, conv_state: Dict[str, Any]) -> None:
    all_state[conv_id] = conv_state
    # Keep state file compact if shared across conversations.
    if len(all_state) > 50:
        for old_key in list(all_state.keys())[:-50]:
            if old_key != conv_id:
                all_state.pop(old_key, None)
    try:
        state_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = state_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(all_state, indent=2), encoding="utf-8")
        tmp.replace(state_path)
    except OSError:
        pass


def normalize_rel_path(raw_path: str, workspaces: List[str]) -> str:
    cleaned = raw_path.strip().strip('"').strip("'").replace("\\", "/")
    if not cleaned:
        return ""
    p = Path(cleaned)
    if p.is_absolute():
        for root in workspaces:
            try:
                rel = p.resolve().relative_to(Path(root).resolve())
                return rel.as_posix()
            except Exception:
                pass
        return cleaned.lstrip("/")
    return cleaned.lstrip("./")


def path_matches_prefixes(rel_path: str, prefixes: List[str]) -> bool:
    norm = rel_path.replace("\\", "/").lstrip("./")
    if not norm:
        return False
    norm_lower = norm.lower()
    for pref in prefixes:
        p = pref.replace("\\", "/").lstrip("./").lower()
        if p.endswith("/"):
            if norm_lower.startswith(p):
                return True
        else:
            if norm_lower == p or norm_lower.endswith("/" + p):
                return True
    return False


def inspect_git_status(workspace: Optional[str], cfg: Dict[str, Any]) -> Dict[str, List[str]]:
    """Fast check of dirty files in the workspace (only called when >= threshold)."""
    result: Dict[str, List[str]] = {"dirty_rtl": [], "dirty_docs": [], "dirty_code": []}
    if not workspace:
        return result
    try:
        proc = subprocess.run(
            ["git", "-C", workspace, "status", "--porcelain"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        if proc.returncode != 0:
            return result
    except Exception:
        return result

    doc_prefixes = list(cfg.get("required_doc_paths") or [])
    rtl_prefixes = list(cfg.get("rtl_source_paths") or [])

    for line in proc.stdout.splitlines():
        if len(line) < 4:
            continue
        path_part = line[3:].strip()
        if " -> " in path_part:
            path_part = path_part.split(" -> ", 1)[1].strip()
        rel = path_part.strip('"').replace("\\", "/").lstrip("./")
        if not rel:
            continue
        if path_matches_prefixes(rel, doc_prefixes):
            result["dirty_docs"].append(rel)
        elif path_matches_prefixes(rel, rtl_prefixes):
            result["dirty_rtl"].append(rel)
        else:
            result["dirty_code"].append(rel)
    return result


def extract_visible_text(entry: Dict[str, Any]) -> str:
    """Extract user-visible text from a PLANNER_RESPONSE (excluding thinking/tool_calls)."""
    chunks: List[str] = []

    def _collect(val: Any) -> None:
        if isinstance(val, str):
            chunks.append(val)
        elif isinstance(val, list):
            for item in val:
                _collect(item)
        elif isinstance(val, dict):
            for k, v in val.items():
                if k in ("text", "content", "response", "message", "output"):
                    _collect(v)

    for k, v in entry.items():
        if k in METADATA_KEYS:
            continue
        _collect(v)
    return "\n".join(chunks)


def read_full_entry_for_step(transcript_path: Path, step_index: int) -> Optional[Dict[str, Any]]:
    full_path = transcript_path.with_name("transcript_full.jsonl")
    if not full_path.is_file():
        return None
    for window in (262144, 1048576, 4194304):
        lines = read_tail_lines(full_path, max_bytes=window)
        for line in reversed(lines):
            try:
                obj = json.loads(line)
            except Exception:
                continue
            if obj.get("step_index") == step_index:
                return obj
        if full_path.stat().st_size <= window:
            break
    return None


def inspect_transcript_completion(
    transcript_path: Path,
    since_step: int,
    workspaces: List[str],
    cfg: Dict[str, Any],
) -> Dict[str, Any]:
    """Check recent transcript entries for handoff prompt + doc update activity."""
    info = {
        "has_handoff_prompt": False,
        "has_doc_update_call": False,
        "has_sv_doc_sync_call": False,
        "has_doc_na_note": False,
    }
    if not transcript_path.is_file():
        return info

    marker = str(cfg.get("handoff_header_marker") or "## Next-Session Handoff Prompt").lower()
    doc_prefixes = list(cfg.get("required_doc_paths") or [])

    lines = read_tail_lines(transcript_path, max_bytes=1048576)
    entries: List[Dict[str, Any]] = []
    for line in lines:
        try:
            obj = json.loads(line)
        except Exception:
            continue
        if isinstance(obj, dict):
            entries.append(obj)

    for obj in entries:
        step_idx = int(obj.get("step_index") or 0)
        entry_type = obj.get("type")

        # Check tool calls across the recent transcript window for doc updates
        if entry_type == "PLANNER_RESPONSE":
            tool_calls = obj.get("tool_calls")
            if isinstance(tool_calls, list):
                for tc in tool_calls:
                    if not isinstance(tc, dict):
                        continue
                    tname = str(tc.get("name") or "").lower()
                    args = tc.get("args") or {}
                    if not isinstance(args, dict):
                        continue
                    if tname in WRITE_TOOL_NAMES:
                        for pk in ("Path", "path", "TargetFile", "AbsolutePath"):
                            raw_p = args.get(pk)
                            if isinstance(raw_p, str):
                                rel = normalize_rel_path(raw_p, workspaces)
                                if path_matches_prefixes(rel, doc_prefixes):
                                    info["has_doc_update_call"] = True
                    elif tname == "run_command":
                        cmd = str(args.get("CommandLine") or args.get("command") or "")
                        if "sv_doc_manager.py" in cmd:
                            info["has_doc_update_call"] = True
                            info["has_sv_doc_sync_call"] = True

        # Check visible output at or after trigger step for handoff prompt & N/A note
        if step_idx >= since_step and entry_type in ("PLANNER_RESPONSE", "NOTIFY_USER"):
            candidate = obj
            if obj.get("truncated_fields"):
                full_obj = read_full_entry_for_step(transcript_path, step_idx)
                if full_obj is not None:
                    candidate = full_obj
            visible = extract_visible_text(candidate)
            if not visible:
                continue
            if DOC_NA_RE.search(visible):
                info["has_doc_na_note"] = True
            visible_lower = visible.lower()
            idx = visible_lower.find(marker)
            if idx != -1:
                after_marker = visible[idx:]
                m = FENCED_BLOCK_RE.search(after_marker)
                if m and len(m.group(1).strip()) >= 30:
                    info["has_handoff_prompt"] = True

    return info


def fmt_tokens(n: int) -> str:
    if n >= 1_000_000:
        return f"{n / 1_000_000:.2f}M"
    return f"{n / 1_000:.1f}k"


def build_directive_message(
    ratio: float,
    used_tokens: int,
    limit_tokens: int,
    model_name: str,
    bucket: str,
    clean_room_dv: bool,
    git_info: Dict[str, List[str]],
    cfg: Dict[str, Any],
) -> Tuple[str, str]:
    pct = ratio * 100.0
    marker = str(cfg.get("handoff_header_marker") or "## Next-Session Handoff Prompt")
    urgency = "CRITICAL (95%+)" if bucket == "95" else "WARNING (90%+)"

    user_banner = (
        f"> ⚠️ **Context Save Guard — {urgency}:** Context window reached "
        f"**{pct:.1f}%** (`{fmt_tokens(used_tokens)}` / `{fmt_tokens(limit_tokens)}` tokens, "
        f"model `{model_name or 'unknown'}`). Directing agent to update documentation and "
        f"generate a compact handoff prompt for a fresh session."
    )

    if clean_room_dv:
        sys_msg = (
            f"[Context Save Guard — {urgency}] Context window usage is at {pct:.1f}% "
            f"({used_tokens:,} / {limit_tokens:,} tokens for `{model_name}`).\n"
            "Do NOT start new verification tasks. Finish only your current atomic step, then:\n"
            "1. Save/update any in-progress DV notes or report strictly under `verif/` "
            "(staying fully compliant with Clean-Room DV rules; do NOT touch `.agents/CONTEXT.md`, "
            "`.agents/plans/`, or `rtl/`).\n"
            f"2. End your reply with `{marker}` followed by a single compact fenced code block "
            "(<= 350 tokens) ready to paste into a new Clean-Room DV session, listing: "
            "target module, verified seeds/passing tests, remaining coverage holes/failures, "
            "and exact next `dv_manager.py` command."
        )
        return sys_msg, user_banner

    rtl_note = ""
    if git_info.get("dirty_rtl"):
        rtl_list = ", ".join(f"`{p}`" for p in git_info["dirty_rtl"][:8])
        more = f" (+{len(git_info['dirty_rtl']) - 8} more)" if len(git_info["dirty_rtl"]) > 8 else ""
        rtl_note = (
            f"   - Modified RTL detected ({rtl_list}{more}): run "
            "`python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py status` / "
            "`sync --modified` (or note explicitly if deferred).\n"
        )

    sys_msg = (
        f"[Context Save Guard — {urgency}] Context window usage is at {pct:.1f}% "
        f"({used_tokens:,} / {limit_tokens:,} tokens for `{model_name}`).\n"
        "STOP starting new work or phases. Finish only your current atomic edit/check, then "
        "immediately perform the Save & Handoff Protocol:\n"
        "1. **Update Required Documentation** with what has been completed and what remains:\n"
        "   - Update `.agents/CONTEXT.md` if architecture, baselines, roadmap status, or gotchas changed.\n"
        "   - Update the active workplan under `.agents/plans/` (check off completed items, record verified results & remaining steps).\n"
        f"{rtl_note}"
        "   - Update `docs/ROADMAP.md` or relevant `README.md` if milestone/tooling status changed.\n"
        "   - *(If no repository progress/changes occurred this session, explicitly write `Doc update: N/A` in your reply.)*\n"
        f"2. **Generate a Token-Efficient Handoff Prompt (Inline Only)**:\n"
        f"   - End your final response with the exact heading `{marker}` followed by ONE compact "
        "fenced code block (target <= 350 tokens) ready to paste verbatim into a brand-new conversation.\n"
        "   - Structure inside the fenced block:\n"
        "     - **Branch & Objective**: git branch + active plan file path + goal.\n"
        "     - **Completed**: concise bullets with file paths, commits, and verified test/STA metrics (no raw logs).\n"
        "     - **Remaining**: ordered concrete next steps.\n"
        "     - **Key Decisions / Blockers**: only non-obvious constraints not already in `.agents/CONTEXT.md`.\n"
        "     - **First Action**: exact file to read or command to run first.\n"
        "Note: Turn completion will be verified by the Stop hook until docs and the handoff prompt block are present."
    )
    return sys_msg, user_banner


def detect_event(payload: Dict[str, Any], cli_event: Optional[str]) -> str:
    ev = str(payload.get("hookEventName") or "").strip()
    if ev in ("PreInvocation", "Stop"):
        return ev
    if cli_event in ("PreInvocation", "Stop"):
        return cli_event
    if "terminationReason" in payload or "executionNum" in payload:
        return "Stop"
    return "PreInvocation"


def determine_bucket(ratio: float, cfg: Dict[str, Any]) -> Optional[str]:
    warn = float(cfg.get("warn_threshold", 0.90))
    crit = float(cfg.get("critical_threshold", 0.95))
    if ratio >= crit:
        return "95"
    if ratio >= warn:
        return "90"
    return None


def main() -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--event", choices=("PreInvocation", "Stop"), default=None)
    known, _ = parser.parse_known_args()

    try:
        raw = sys.stdin.read()
        payload = json.loads(raw) if raw.strip() else {}
    except Exception:
        emit({"decision": "allow"} if known.event == "Stop" else {})

    event = detect_event(payload, known.event)

    if os.environ.get("AGY_CONTEXT_SAVE_DISABLED", "").strip().lower() in ("1", "true", "yes"):
        emit({"decision": "allow"} if event == "Stop" else {})

    cfg = load_config()
    transcript_str = payload.get("transcriptPath")
    if not transcript_str:
        emit({"decision": "allow"} if event == "Stop" else {})

    transcript_path = Path(transcript_str)
    usage = get_latest_usage(transcript_path)
    if not usage:
        emit({"decision": "allow"} if event == "Stop" else {})

    model_name = usage["model"] or str(payload.get("modelName") or "")
    limit_tokens = resolve_context_window(model_name, cfg)
    used_tokens = usage["total_tokens"]
    ratio = used_tokens / float(limit_tokens) if limit_tokens > 0 else 0.0

    conv_id = str(payload.get("conversationId") or "default")
    state_path = get_state_path(payload)
    all_state, conv_state = load_state(state_path, conv_id)

    reset_threshold = float(cfg.get("reset_threshold", 0.85))
    if ratio < reset_threshold:
        if conv_state.get("active_bucket") or conv_state.get("notified_buckets") or conv_state.get("completed_buckets"):
            conv_state = {
                "active_bucket": None,
                "notified_buckets": [],
                "completed_buckets": [],
                "triggered_at_step": 0,
                "stop_continuations": 0,
            }
            save_state(state_path, all_state, conv_id, conv_state)
        emit({"decision": "allow"} if event == "Stop" else {})

    bucket = determine_bucket(ratio, cfg)
    if bucket is None:
        emit({"decision": "allow"} if event == "Stop" else {})

    workspaces = list(payload.get("workspacePaths") or [])
    if not workspaces and payload.get("cwd"):
        workspaces = [str(payload["cwd"])]
    primary_ws = workspaces[0] if workspaces else None
    clean_room_dv = is_clean_room_dv_session(payload)

    notified = list(conv_state.get("notified_buckets") or [])
    completed = list(conv_state.get("completed_buckets") or [])

    # ------------------------------------------------------------------
    # PreInvocation: Debounced save-state & handoff injection
    # ------------------------------------------------------------------
    if event == "PreInvocation":
        if bucket in completed or bucket in notified:
            emit({})

        git_info = {} if clean_room_dv else inspect_git_status(primary_ws, cfg)
        sys_msg, user_banner = build_directive_message(
            ratio=ratio,
            used_tokens=used_tokens,
            limit_tokens=limit_tokens,
            model_name=model_name,
            bucket=bucket,
            clean_room_dv=clean_room_dv,
            git_info=git_info,
            cfg=cfg,
        )

        notified.append(bucket)
        conv_state["active_bucket"] = bucket
        conv_state["notified_buckets"] = notified
        # Require the handoff response to appear strictly AFTER the step that triggered the warning.
        conv_state["triggered_at_step"] = usage["step_index"] + 1
        conv_state["stop_continuations"] = 0
        save_state(state_path, all_state, conv_id, conv_state)

        emit(
            {
                "injectSteps": [
                    {
                        "systemMessage": {
                            "systemMessage": sys_msg,
                            "metadata": {"user_markdown": user_banner},
                        }
                    }
                ]
            }
        )

    # ------------------------------------------------------------------
    # Stop: Soft-enforcement gate verifying doc updates + handoff prompt
    # ------------------------------------------------------------------
    if not cfg.get("enforce_on_stop", True):
        emit({"decision": "allow"})

    # Never trap errors, user cancellations, or budget/invocation ceilings.
    term_reason = str(payload.get("terminationReason") or "NO_TOOL_CALL")
    if term_reason != "NO_TOOL_CALL":
        emit({"decision": "allow"})

    if bucket in completed:
        emit({"decision": "allow"})

    max_cont = int(cfg.get("max_stop_continuations", 2))
    used_cont = int(conv_state.get("stop_continuations") or 0)
    if used_cont >= max_cont:
        emit({"decision": "allow"})

    # If threshold was crossed on the final model call (before a new PreInvocation),
    # anchor checks to the current step.
    since_step = int(conv_state.get("triggered_at_step") or 0)
    if bucket not in notified:
        since_step = usage["step_index"]

    check = inspect_transcript_completion(transcript_path, since_step, workspaces, cfg)
    git_info = {} if clean_room_dv else inspect_git_status(primary_ws, cfg)

    has_non_doc_changes = bool(git_info.get("dirty_rtl") or git_info.get("dirty_code"))
    docs_ok = True
    missing_items: List[str] = []

    if not clean_room_dv and has_non_doc_changes:
        docs_touched = bool(check["has_doc_update_call"] or git_info.get("dirty_docs"))
        if not docs_touched and not check["has_doc_na_note"]:
            docs_ok = False
            dirty_sample = (git_info.get("dirty_rtl", []) + git_info.get("dirty_code", []))[:5]
            sample_str = ", ".join(f"`{p}`" for p in dirty_sample)
            missing_items.append(
                f"Update required documentation (`.agents/CONTEXT.md`, active `.agents/plans/` file, "
                f"and/or `sv_doc_manager.py` for RTL) to reflect modified files ({sample_str}), "
                "or explicitly write `Doc update: N/A` if no documentation change applies."
            )

    handoff_ok = bool(check["has_handoff_prompt"])
    if not handoff_ok:
        marker = str(cfg.get("handoff_header_marker") or "## Next-Session Handoff Prompt")
        missing_items.append(
            f"Include `{marker}` followed by a compact fenced code block (<= 350 tokens) "
            "containing a token-efficient handoff prompt for a fresh conversation."
        )

    if docs_ok and handoff_ok:
        if bucket not in completed:
            completed.append(bucket)
        conv_state["completed_buckets"] = completed
        conv_state["active_bucket"] = bucket
        save_state(state_path, all_state, conv_id, conv_state)
        emit({"decision": "allow"})

    # Force continuation to complete save-state & handoff before ending the turn.
    if bucket not in notified:
        notified.append(bucket)
        conv_state["notified_buckets"] = notified
        conv_state["triggered_at_step"] = usage["step_index"]
    conv_state["active_bucket"] = bucket
    conv_state["stop_continuations"] = used_cont + 1
    save_state(state_path, all_state, conv_id, conv_state)

    pct = ratio * 100.0
    bullet_list = "\n".join(f"- {item}" for item in missing_items)
    reason = (
        f"[Context Save Guard] Context window is at {pct:.1f}% "
        f"({used_tokens:,} / {limit_tokens:,} tokens for `{model_name}`). "
        f"Before ending this turn, complete the missing save-state step(s):\n{bullet_list}"
    )
    emit({"decision": "continue", "reason": reason})


if __name__ == "__main__":
    main()
