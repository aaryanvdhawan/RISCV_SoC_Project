---
name: sv-doc-gen
description: >-
  Generate and incrementally update hardware documentation from SystemVerilog (.sv)
  source files into a single bookmarked PDF (docs/RTL_Documentation.pdf) grouped by
  RTL subsystem directory. Activate this skill when the user asks to document
  SystemVerilog modules, update RTL documentation for specific modified or newly
  added module(s), or rebuild the project's RTL documentation PDF.
---

# SystemVerilog Incremental Documentation & Single-PDF Generator (`sv-doc-gen`)

This skill maintains structured hardware documentation for SystemVerilog (`.sv`) modules and interfaces and compiles them into a single, bookmarked, clickable PDF (`docs/RTL_Documentation.pdf`) organized by RTL directory (`Top_Level`, `Fetch`, `Decode`, `Execute`, `Memory`, `Other`).

Reusing this skill incrementally updates **only the targeted or modified module(s)** in `docs/rtl_docs_db/<Category>/<ModuleName>.json` while preserving all previously documented modules, and then recompiles the unified PDF.

## Architecture Overview

- **Helper CLI**: [sv_doc_manager.py](./scripts/sv_doc_manager.py)
- **Per-Module Database**: `docs/rtl_docs_db/<Category>/<ModuleName>.json`
- **Schema & Writing Guide**: [module_schema.md](./references/module_schema.md)
- **Single PDF Output**: `docs/RTL_Documentation.pdf`

---

## Step-by-Step Workflow

### Step 1: Sync Structural Metadata & Inspect Deltas

You can jump straight to `sync` (skipping a separate `status` call when you already know the target module or want all stale modules):

```bash
# Sync specific module(s) or .sv file(s) (prints structural delta + missing fields):
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync <ModuleOrFile> [MoreModules...]

# Or automatically sync all MODIFIED / STALE_DOCS / SKELETON / UNDOCUMENTED modules:
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --modified

# Optional full status overview (also reports whether RTL_Documentation.pdf is stale):
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py status
```

- `sync` preserves existing semantic descriptions and captures inline `//` comments for ports, parameters, `localparam`s, `typedef`s, and FSM enum states automatically.
- `sync` does **not** prematurely stamp `documented_sha256` when a `.sv` file changes—the module stays `STALE_DOCS` until you review/update semantic descriptions and run `check --stamp`.
- When a `.sv` file contains multiple modules (for example, `rtl/Execute/ACU_Core.sv` defines `ACU_Core`, `LZC_64`, and `FPU_Rounding_Unit`), passing the file path syncs all modules in that file, whereas passing a module name syncs only that module.

### Step 2: Populate or Update Semantic Documentation for Target Module(s)

1. For incremental updates to an already-documented module, inspect `git diff <source_file>` alongside the `sync` delta summary so you only patch affected JSON fields; for new modules, read the `.sv` source file.
2. Read [module_schema.md](./references/module_schema.md) if you need the exact JSON structure and quality guidelines.
3. Edit `docs/rtl_docs_db/<Category>/<ModuleName>.json` to populate or update any missing/affected fields (`overview`, `hierarchy.submodules[*].description`, `parameters[*].description`, `custom_types[*].description`, `ports[*].description`, `detailed_operation`, `state_machines[*]`, `datapath_and_logic`).

### Step 3: Validate DV-Readiness & Stamp

Verify 100% semantic completeness and stamp `documented_sha256` so the module is ready for clean-room DV:

```bash
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check <ModuleName> --stamp
```

### Step 4: Compile the Single PDF (Milestone / On-Demand)

During iterative RTL ↔ DV loops, you can **skip `render`** (`verilator-dv` reads `docs/rtl_docs_db/*.json` directly via `dv_manager.py spec`). Run `render` when the user asks to rebuild the PDF, at milestones, or before committing (`status` flags when the PDF is stale):

```bash
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render
```
