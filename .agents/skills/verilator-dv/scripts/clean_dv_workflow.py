"""
clean_dv_workflow.py - Clean-Room Black-Box DV Workflow Wrapper

Invoke via `run_workflow(ScriptPath=".../.agents/skills/verilator-dv/scripts/clean_dv_workflow.py", Args={...})`.

Accepted Args (strictly data-only — zero designer prose is ever forwarded to DV):
  - module (str)          : Single target module name (e.g. "BootROM_AXI")
  - modules (list[str])   : Optional list of module names for parallel clean-room DV
  - mode (str)            : "clean" (default) | "update" | "regress"
                              * clean   : archives/clears verif/<Stage>/<Module>/ and runs fresh DV from spec
                              * update  : preserves existing DV-owned testbench and updates it from spec
                              * regress : fast multi-seed dv_manager.py run with zero LLM agent spawned
  - num_seeds (int)       : Number of randomized seeds (default: 10)
  - seed (str | None)     : Optional deterministic master seed (e.g. "0x20260001")
  - skip_doc_check (bool) : Skip `sv_doc_manager.py check` pre-flight gate (default: False)
  - model (str)           : Optional model tier for DV agent ("inherit", "pro", "flash")
"""

import datetime
import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path(WORKSPACES[0]).resolve() if WORKSPACES else Path.cwd().resolve()
DOC_MGR = ROOT / ".agents" / "skills" / "sv-doc-gen" / "scripts" / "sv_doc_manager.py"
DV_MGR = ROOT / ".agents" / "skills" / "verilator-dv" / "scripts" / "dv_manager.py"
DOCS_DB = ROOT / "docs" / "rtl_docs_db"
VERIF_ROOT = ROOT / "verif"

# Validate & normalize data-only arguments (any freeform prose keys are ignored)
raw_modules = args.get("modules")
single_module = args.get("module")
if raw_modules and isinstance(raw_modules, list):
    target_modules = [str(m).strip() for m in raw_modules if str(m).strip()]
elif single_module:
    target_modules = [str(single_module).strip()]
else:
    raise ValueError("Provide `Args={'module': '<ModuleName>'}` or `Args={'modules': [...]}`.")

mode = str(args.get("mode") or "clean").strip().lower()
if mode not in ("clean", "update", "regress"):
    raise ValueError(f"Invalid mode '{mode}'. Must be 'clean', 'update', or 'regress'.")

num_seeds = int(args.get("num_seeds") or 10)
seed = args.get("seed")
seed_str = str(seed).strip() if seed is not None else None
skip_doc_check = bool(args.get("skip_doc_check", False))
model_tier = str(args.get("model") or "inherit").strip()

DV_RESULT_SCHEMA = {
    "type": "object",
    "properties": {
        "module": {"type": "string"},
        "status": {"type": "string", "enum": ["PASS", "FAIL", "BLOCKED"]},
        "seeds_run": {"type": "integer"},
        "seeds_passed": {"type": "integer"},
        "report_path": {"type": "string"},
        "trace_path": {"type": "string"},
        "findings": {
            "type": "array",
            "items": {"type": "string"},
        },
    },
    "required": ["module", "status", "seeds_run", "seeds_passed", "report_path", "findings"],
}


def find_module_stage(mod_name: str) -> str:
    for jpath in DOCS_DB.rglob(f"{mod_name}.json"):
        data = json.loads(jpath.read_text(encoding="utf-8"))
        return str(data.get("category") or jpath.parent.name)
    return "Other"


def archive_verif_dir(mod_name: str, stage: str) -> str:
    vdir = VERIF_ROOT / stage / mod_name
    if not vdir.exists():
        return "none (fresh)"
    ts = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%S")
    archive_dir = vdir / ".archive" / ts
    moved = []
    for fname in (f"{mod_name}_tb.cpp", f"{mod_name}.trace", f"{mod_name}_dv_report.md"):
        src = vdir / fname
        if src.exists():
            archive_dir.mkdir(parents=True, exist_ok=True)
            shutil.move(str(src), str(archive_dir / fname))
            moved.append(fname)
    build_dir = vdir / "build"
    if build_dir.exists():
        shutil.rmtree(build_dir, ignore_errors=True)
        moved.append("build/(deleted)")
    return f"archived {moved} -> {archive_dir.relative_to(ROOT)}" if moved else "none (empty)"


def build_static_dv_prompt(mod_name: str, stage: str) -> str:
    seed_flag = f" --seed {seed_str}" if seed_str else ""
    mode_note = (
        "This is a CLEAN-ROOM run: scaffold a brand-new testbench from scratch using `dv_manager.py scaffold`."
        if mode == "clean"
        else "This is an UPDATE run: update the existing testbench in `verif/` strictly to match the current spec."
    )
    return (
        f"[CLEAN-ROOM-DV-SESSION]\n"
        f"You are an independent Black-Box Design Verification (DV) Engineer.\n"
        f"Target Module: {mod_name}\n"
        f"Stage: {stage}\n"
        f"Mode: {mode} ({mode_note})\n\n"
        f"Mandatory Instructions:\n"
        f"1. Read `.agents/skills/verilator-dv/SKILL.md` and `.agents/skills/verilator-dv/references/verilator_cpp_guide.md`.\n"
        f"2. Run `python3 .agents/skills/verilator-dv/scripts/dv_manager.py spec {mod_name}` and inspect ONLY "
        f"`docs/rtl_docs_db/{stage}/{mod_name}.json` (and `docs/RTL_Documentation.pdf` if needed).\n"
        f"3. NEVER read, search, or inspect any `.sv`/`.v` file, `rtl/`, `Testbenches/`, `build/V*___024root*`, or git diffs.\n"
        f"4. Implement the layered C++ testbench (Generator, Driver with `seq_id`, passive `const V{mod_name}_dv*` InMonitor & OutMonitor, "
        f"and spec-derived Checker/Scoreboard) at `verif/{stage}/{mod_name}/{mod_name}_tb.cpp`.\n"
        f"5. Execute `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run {mod_name} --num-seeds {num_seeds}{seed_flag} --vcd-on-fail`.\n"
        f"6. Write `verif/{stage}/{mod_name}/{mod_name}_dv_report.md` using repository-relative paths only. "
        f"If any test fails or contradicts the spec, report it as a Black-Box DV Finding with exact seed, seq_id, stimulus, "
        f"spec-expected output, and DUT-observed output.\n"
        f"7. Return your final structured JSON result via `finish`."
    )


# ---------------------------------------------------------------------------
# Phase 1: Pre-Flight Spec Readiness Gate
# ---------------------------------------------------------------------------
phase("Pre-Flight Spec Gate")
if not skip_doc_check:
    cmd = ["python3", str(DOC_MGR), "check", *target_modules, "--json"]
    proc = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True)
    if proc.returncode != 0:
        log("Spec check FAILED — refusing to launch clean-room DV on stale/incomplete docs:")
        log(proc.stdout or proc.stderr)
        raise RuntimeError(
            f"Pre-flight spec gate failed for {target_modules}. "
            "Sync and complete docs via `sv-doc-gen`, then run `sv_doc_manager.py check <Module> --stamp`."
        )
    log(f"Spec check PASSED for {target_modules}.")
else:
    log("Spec check skipped (skip_doc_check=True).")


# ---------------------------------------------------------------------------
# Phase 2: Fast Regression Mode (Zero LLM Tokens)
# ---------------------------------------------------------------------------
if mode == "regress":
    phase("Fast Multi-Seed Regression")
    summary = []
    for mod in target_modules:
        cmd = [
            "python3",
            str(DV_MGR),
            "run",
            mod,
            "--num-seeds",
            str(num_seeds),
            "--vcd-on-fail",
        ]
        if seed_str:
            cmd.extend(["--seed", seed_str])
        proc = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True)
        status = "PASS" if proc.returncode == 0 else "FAIL"
        log(f"[{status}] {mod} (exit={proc.returncode})")
        summary.append({
            "module": mod,
            "status": status,
            "exit_code": proc.returncode,
            "stdout_tail": "\n".join((proc.stdout or "").splitlines()[-25:]),
            "stderr_tail": "\n".join((proc.stderr or "").splitlines()[-10:]),
        })
    print(json.dumps({"mode": "regress", "results": summary}, indent=2))
else:
    # -----------------------------------------------------------------------
    # Phase 2: Clean-Room / Update Isolated DV Agent(s)
    # -----------------------------------------------------------------------
    phase(f"Clean-Room DV ({mode})")
    staged = []
    for mod in target_modules:
        stage = find_module_stage(mod)
        if mode == "clean":
            arch_note = archive_verif_dir(mod, stage)
            log(f"Prepared clean-room workspace for {mod} ({stage}): {arch_note}")
        staged.append((mod, stage))

    def _spawn_dv(item):
        mod, stage = item
        return agent(
            build_static_dv_prompt(mod, stage),
            schema=DV_RESULT_SCHEMA,
            role=f"Clean-Room DV: {mod}",
            type_name="self",
            model=model_tier,
        )

    if len(staged) == 1:
        results = [await _spawn_dv(staged[0])]
    else:
        results = await parallel(staged, _spawn_dv)

    # -----------------------------------------------------------------------
    # Phase 3: Post-Run Artifact Verification
    # -----------------------------------------------------------------------
    phase("Post-Run Verification")
    for res in results:
        mod = res["module"]
        rpt = ROOT / res["report_path"]
        exists = rpt.is_file()
        log(
            f"[{res['status']}] {mod}: {res['seeds_passed']}/{res['seeds_run']} seeds passed | "
            f"report={res['report_path']} ({'ok' if exists else 'MISSING'}) | "
            f"findings={len(res.get('findings', []))}"
        )

    print(json.dumps({"mode": mode, "results": results}, indent=2))
