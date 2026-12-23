# Agent Skills & Context (`.agents/`)

- [`CONTEXT.md`](CONTEXT.md): live engineering context (active phase, Sky130 PPA baseline, memory/macro invariants, EDA gotchas). Designer sessions read it first; clean-room DV sessions must ignore it.
- `plans/`: tracked architectural implementation workplans for Phases 0–9 (ignored by clean-room DV sessions).
- `hooks.json` / `hooks/`:
  - `dv-blackbox-guard` (`hooks/dv_blackbox_guard.py`): hard `PreToolUse` isolation hook enforcing black-box DV rules for `[CLEAN-ROOM-DV-SESSION]` runs.
  - `context-save-guard` (`hooks/context_save_guard.py` + `hooks/context_save_config.json`): soft-enforced `PreInvocation` + `Stop` hook that monitors live token usage against model-aware context limits (default 90% trigger, 95% critical re-trigger, auto-reset below 85% after `/compact`), directs the agent to update required project docs, and enforces an inline `## Next-Session Handoff Prompt` fenced block before turn completion.
- `skills/`: workspace skills described below.

Return to the [main README](../readme.md).

## Agent Skills (`skills/`)

This repository defines two specialized Antigravity skills that separate **RTL Documentation** from **Independent Black-Box Design Verification**:

### 1. SystemVerilog Documentation Generator (`sv-doc-gen`)

- **Location**: `.agents/skills/sv-doc-gen/`
- **Helper CLI**: `.agents/skills/sv-doc-gen/scripts/sv_doc_manager.py`
- **Purpose**: Tracks SHA-256 hashes of every `.sv` file and module block in `rtl/`. Extracts structural metadata (ports, parameters, `localparam`s, `typedef struct`/`enum` definitions, FSM state skeletons, and parent/submodule hierarchy) into `docs/rtl_docs_db/<Stage>/<ModuleName>.json`, and compiles all documented modules into a single bookmarked PDF at `docs/RTL_Documentation.pdf`.
- **Key Commands**:

  ```bash
  python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py status
  python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --all
  python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render
  ```

### 2. Black-Box Verilator Design Verification Engineer (`verilator-dv`)

- **Location**: `.agents/skills/verilator-dv/`
- **Helper CLI**: `.agents/skills/verilator-dv/scripts/dv_manager.py`
- **Hard Guardrail (Strict Black-Box Isolation)**:
  - When operating under `verilator-dv`, the agent is **strictly forbidden** from reading, grepping, or inspecting any `.sv` or `.v` RTL source file in `rtl/` or Verilator's internal translated C++ logic files (`V*___024root*.cpp`).
  - All testbenches and golden reference models must be derived **exclusively** from the hardware documentation (`docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `docs/RTL_Documentation.pdf`).
  - `dv_manager.py` resolves RTL source dependencies from the documentation database, automatically wraps modules that use SystemVerilog `axi4_if` interfaces, compiles and runs the Verilator binary, and redacts any raw `.sv` source snippets from compiler diagnostics.
- **Key Commands**:

  ```bash
  # List all documented modules and their C++ testbench status:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py list

  # Inspect the black-box specification and Verilator C++ port map for a module:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py spec <ModuleName>

  # Scaffold a new layered C++ testbench in verif/<Stage>/<ModuleName>/:
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py scaffold <ModuleName>

  # Compile & run with an auto-generated or explicit reproducible seed (1-row live dashboard via scripts/batch_ui.py):
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --trace
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --seed 0xCAFE1234 --trace

  # Parallel multi-module regression (-j 2 default, fail-fast default; --no-fail-fast to keep going):
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail -j 2
  ```

---
