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

This skill maintains structured hardware documentation for SystemVerilog (`.sv`) modules and interfaces and compiles them into a single, bookmarked, clickable PDF (`RISCV_SoC_Project/docs/RTL_Documentation.pdf`) organized by RTL directory (`Top_Level`, `Fetch`, `Decode`, `Execute`, `Memory`, `Other`).

Reusing this skill incrementally updates **only the targeted or modified module(s)** in `RISCV_SoC_Project/docs/rtl_docs_db/<Category>/<ModuleName>.json` while preserving all previously documented modules, and then recompiles the unified PDF.

## Architecture Overview

- **Helper CLI**: [sv_doc_manager.py](./scripts/sv_doc_manager.py)
- **Per-Module Database**: `RISCV_SoC_Project/docs/rtl_docs_db/<Category>/<ModuleName>.json`
- **Schema & Writing Guide**: [module_schema.md](./references/module_schema.md)
- **Single PDF Output**: `RISCV_SoC_Project/docs/RTL_Documentation.pdf`

---

## Step-by-Step Workflow

### Step 1: Check Module Documentation Status

Run the `status` command to inspect all `.sv` modules across `rtl/` and see which modules are `UNDOCUMENTED`, `SKELETON`, `MODIFIED` (meaning the `.sv` file's SHA-256 changed since its documentation was last updated), or `UP_TO_DATE`:

```bash
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/sv-doc-gen/scripts/sv_doc_manager.py status
```

- If the user asked to document or update **specific module(s) or `.sv` file(s)**, target only those modules.
- If the user asked to "update documentation" without naming a module, target all modules marked `MODIFIED`, `SKELETON`, or `UNDOCUMENTED`.

### Step 2: Sync Structural Metadata from SystemVerilog Source

Extract or refresh the ports, parameters, `localparam`s, `typedef struct`/`enum` definitions, FSM state skeletons, and cross-module hierarchy (`instantiated_by` and `submodules`) for the target module(s):

```bash
# Sync specific module(s) or .sv file(s) (preserves existing descriptions):
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync <ModuleOrFile> [MoreModules...]

# Or sync all modules across rtl/:
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --all
```

> **Note**: When a `.sv` file contains multiple modules (for example, `rtl/Execute/ACU_Core.sv` defines `ACU_Core`, `LZC_64`, and `FPU_Rounding_Unit`), passing the file path `rtl/Execute/ACU_Core.sv` syncs all modules in that file, whereas passing a module name like `ACU_Core` syncs only that specific module.

### Step 3: Populate or Update Semantic Documentation for Target Module(s)

1. Read the `.sv` source file(s) of the target module(s) to understand their functional behavior, control encodings, state transitions, and datapath logic.
2. Read [module_schema.md](./references/module_schema.md) if you need the exact JSON structure and quality guidelines.
3. Edit the corresponding JSON file(s) at `RISCV_SoC_Project/docs/rtl_docs_db/<Category>/<ModuleName>.json` to populate or update:
   - `overview`: Concise architectural overview and operational behavior.
   - `hierarchy.submodules[*].description`: Role of each child instance.
   - `parameters[*].description` & `custom_types[*].description`: Meaning of each parameter and struct/enum type.
   - `ports[*].description`: Clear description of each port, bit width/encoding, and handshake behavior.
   - `state_machines[*]`: `summary`, plus `behavior` and `transitions` for each FSM state.
   - `datapath_and_logic`: Key combinational/sequential logic blocks, pipeline behavior, or corner cases.

### Step 4: Compile the Single PDF & Verify

Render all documented modules in `docs/rtl_docs_db/` into the single PDF:

```bash
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render
```

Verify the update by running `status` again to confirm the target module(s) report `UP_TO_DATE` and that `RISCV_SoC_Project/docs/RTL_Documentation.pdf` was generated cleanly.
