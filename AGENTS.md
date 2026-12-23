# AGENTS.md — RISC-V SoC Hardware Design, Documentation & Verification Guide

> **Claude Code Compatibility Notice**: If your version of Claude Code does not natively load `AGENTS.md` or `.agents/skills/`, you are required to create the following symlinks from the repository root before starting:
> ```bash
> ln -s AGENTS.md CLAUDE.md
> mkdir -p .claude && ln -s ../.agents/skills .claude/skills
> ```

---

## 1. Repository Layout

- `rtl/` — SystemVerilog (`.sv`) RTL source modules organized by subsystem:
  - `Top_Level/`, `Fetch/`, `Decode/`, `Execute/`, `Memory/`, `Other/`
- `docs/` — Hardware specification & documentation database:
  - `docs/rtl_docs_db/<Stage>/<ModuleName>.json` — Per-module structured specification JSON
  - `docs/RTL_Documentation.pdf` — Compiled, bookmarked single-PDF hardware reference
- `verif/` — 4-Tier Hardware Verification Stack:
  - `verif/formal/<ModuleName>/` — **Tier 1:** SymbiYosys formal verification suites (`./flow.py sby`)
  - `verif/System/` — **Tier 2:** System simulation & custom in-repo `RV32IMFD`/`Sv32` ISS differential co-simulation (`rv32_iss.hpp`, `RISCV_SoC_sim.cpp`, `./flow.py sys-sim --cosim`)
  - `verif/common/` & `verif/<Stage>/<ModuleName>/` — **Tier 3:** Lean C++ Verilator Black-Box DV testbenches for numeric datapaths & caches/PTW
  - `verif/cocotb/` — **Tier 4:** Python `cocotb` + Verilator peripheral & I/O suites (`./flow.py cocotb`)
- `scripts/` — Unified `flow.py` automation backends built on `scripts/batch_ui.py` (shared live ANSI dashboard, `/proc` PGID RAM sampling, `-j 2` default concurrency, fail-fast default with `--no-fail-fast`/`--keep-going`, and `-v`/`--verbose` raw streaming)
- `.agents/skills/` — Specialized agent skills and Python CLI automation scripts
- `.agents/CONTEXT.md` — **Live Engineering Context & Routing Table** (active phase, verified Sky130 PPA baseline, memory/macro invariants, and EDA gotchas; designer sessions should read this first on workspace entry; Clean-Room DV sessions must ignore it)

---

## 2. Available Agent Skills (Read Before Acting)

Whenever a task matches one of the workflows below, **you MUST read the corresponding `SKILL.md` file first** and follow its exact workflow and CLI commands:

### A. SystemVerilog Documentation Generator (`sv-doc-gen`)

- **Skill Definition**: `.agents/skills/sv-doc-gen/SKILL.md`
- **Schema Reference**: `.agents/skills/sv-doc-gen/references/module_schema.md`
- **Helper CLI**: `python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py {status|sync|check|show|render}`
- **When to Use**: Activate whenever the user asks to document SystemVerilog modules, sync or update RTL documentation after modifying `.sv` files (`sync --modified` + `check <Mod> --stamp`), or rebuild `docs/RTL_Documentation.pdf` (`render` can be deferred during iterative RTL↔DV loops).

### B. Black-Box Verilator Design Verification Engineer (`verilator-dv`)

- **Skill Definition**: `.agents/skills/verilator-dv/SKILL.md`
- **C++ DV Guide**: `.agents/skills/verilator-dv/references/verilator_cpp_guide.md`
- **Helper CLI**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py {list|spec|scaffold|run|regress}`
- **Clean-Room DV Wrapper**: `run_workflow(ScriptPath=".agents/skills/verilator-dv/scripts/clean_dv_workflow.py", Args={"module": "<ModuleName>", "mode": "clean|update|regress", "num_seeds": 10})`
- **Hard Isolation Hook**: `.agents/hooks.json` → `.agents/hooks/dv_blackbox_guard.py` (automatically enforces RTL/git path and command blocks for `[CLEAN-ROOM-DV-SESSION]` agents without affecting designer sessions)
- **When to Use**: Activate whenever the user asks to verify a hardware module via simulation, create or run a C++ Verilator testbench in `verif/<Stage>/<ModuleName>/`, or perform black-box design verification. When invoking DV from a designer session, prefer the Clean-Room DV Wrapper so no designer prose leaks into the DV prompt.
  - **Formal-First Exemption**: For control-, CSR-, arbiter-, or protocol-centric modules (such as `CSR_File`, `PLIC_AXI`, `AXI_Interconnect`, `ControlUnit`), **SymbiYosys formal verification (`verif/formal/<ModuleName>/`) is an approved substitute for `verilator-dv`** — an exhaustive C++ DV testbench is not required when formal proofs cover the module's specification (see `.agents/CONTEXT.md` for the Formal vs. DV vs. Hybrid cost/benefit guide).

---

## 3. Global Guardrails & Conventions

1. **Strict Black-Box DV Isolation (When Operating in Verification / `verilator-dv` Mode)**:
   - NEVER read, grep, search, or inspect any `.sv` or `.v` file in `rtl/`, `Testbenches/`, or `verif/**/build/` (`V*___024root*.cpp`, `*_dv_top.sv`).
   - Derive all C++ testbenches and golden reference models strictly from `dv_manager.py spec <ModuleName>`, `docs/rtl_docs_db/<Stage>/<ModuleName>.json`, and `docs/RTL_Documentation.pdf`.
   - If a test fails or disagrees with the documentation, report it as a **Black-Box DV Finding** without inspecting the RTL source.
2. **Layered C++ Testbench Architecture**:
   - Every Verilator testbench (`<ModuleName>_tb.cpp`) must implement a decoupled **Generator** (reproducible `--seed`), **Driver** (assigning `seq_id`), **Passive Pin-Level Input & Output Monitors** (`const V<Module>_dv* dut` only), and **Checker/Scoreboard**, logging cycle-collapsed activity to `<ModuleName>.trace`.
3. **Repository-Relative Paths Only**:
   - In all generated documentation, `.trace` headers, and `*_dv_report.md` files, use only paths relative to the git repository root (e.g., `verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`, `docs/rtl_docs_db/<Stage>/<ModuleName>.json`). Never write machine-specific absolute paths (`/home/...`).
4. **Synchronous Resets Across Entire SoC (Mandatory RTL Rule)**:
   - Every sequential `always_ff` block in `rtl/` MUST use a **synchronous active-high reset** (`always_ff @(posedge clk)` with `if (reset) ...`). Never introduce asynchronous reset edges (`or posedge reset` / `or negedge rst_n`).
5. **90% Context Window Save & Handoff Guard (`.agents/hooks/context_save_guard.py`)**:
   - Triggered automatically via `PreInvocation` + `Stop` when live context reaches 90% of the active model's window (configurable in `.agents/hooks/context_save_config.json`). When triggered, finish only the current atomic step, update required docs (`.agents/CONTEXT.md`, active `.agents/plans/` file, and `sv-doc-gen` if `rtl/` changed), and end with `## Next-Session Handoff Prompt` containing a compact inline fenced prompt for a fresh session.
