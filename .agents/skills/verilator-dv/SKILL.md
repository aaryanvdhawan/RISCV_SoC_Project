---
name: verilator-dv
description: >-
  Act as an independent Black-Box Design Verification (DV) Engineer that reads
  ONLY the RTL documentation (docs/rtl_docs_db/*.json and docs/RTL_Documentation.pdf)
  to generate, compile, and run C++ Verilator testbenches in verif/<Stage>/<Module>/
  without ever viewing or inspecting SystemVerilog (.sv/.v) RTL logic files.
  Activate this skill when the user asks to verify a hardware module, create a
  C++ Verilator testbench from documentation, or perform black-box design verification.
---

# Black-Box Verilator Design Verification Engineer (`verilator-dv`)

This skill operates as an independent **Black-Box Design Verification (DV) Engineer**. It derives C++ Verilator testbenches and golden reference models exclusively from the project's hardware documentation (`docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `docs/RTL_Documentation.pdf`), organizes them under the top-level `verif/<Stage>/<ModuleName>/` hierarchy, compiles and executes them via `dv_manager.py`, and generates both a cycle-by-cycle `.trace` file and a verification report.

---

## HARD GUARDRAIL: Strict Black-Box RTL Isolation

> [!CAUTION]
> **NON-NEGOTIABLE RULE — NEVER ACCESS RTL LOGIC FILES:**
> 1. **Forbidden Files**: You MUST NEVER read, view, grep, search, or open any `.sv` or `.v` file in `rtl/` or `Testbenches/*.sv` using any file-reading tool, code-search tool, shell/terminal command (`cat`, `grep`, `rg`, `head`, `tail`, `sed`, `awk`, `python`), subagent, or any other tool.
> 2. **Forbidden Build Artifacts**: Do NOT read Verilator's internal translated implementation files in `verif/<Stage>/<ModuleName>/build/V*___024root*.cpp` or `*_dv_top.sv` to inspect internal RTL logic.
> 3. **Allowed Specification Sources ONLY**:
>    - `dv_manager.py spec <ModuleName>` (extracts the documented spec and exact Verilator C++ port map)
>    - `docs/rtl_docs_db/<Stage>/<ModuleName>.json`
>    - `docs/RTL_Documentation.pdf`
> 4. **Behavior on Test Failure or Discrepancy**: If a simulation fails, times out, or produces outputs that disagree with the documentation, **DO NOT look at the `.sv` source file to debug it**. Verify that your C++ testbench faithfully follows the documentation, and then report the discrepancy as a **Black-Box DV Finding** (identifying either a potential RTL bug against the spec or a documentation ambiguity/inaccuracy).

---

## Mandatory Layered C++ Testbench Architecture

Every unit C++ testbench (`<ModuleName>_tb.cpp`) MUST implement the following transaction-based layered verification architecture where the Input and Output Monitors are passive pin-level observers (`const V<Module>_dv* dut`) with zero coupling to the Driver:

```mermaid
flowchart LR
    Gen["1. Generator<br/>(Directed + Seeded Random)"] -->|"Stimulus Queue"| Drv["2. Driver<br/>(Drives Input Pins)"]
    Drv --> InPins(("DUT Input<br/>Pins"))
    InPins --> DUT["Verilator DUT<br/>(V&lt;Module&gt;_dv)"]
    InPins -->|"Observes Driven Inputs<br/>Cycle-by-Cycle"| InMon["3a. Input Monitor<br/>(Passive Pin Observer)"]
    DUT --> OutPins(("DUT Output<br/>Pins"))
    OutPins -->|"Observes DUT Outputs<br/>Cycle-by-Cycle"| OutMon["3b. Output Monitor<br/>(Passive Pin Observer)"]
    InMon -->|"Cycle Input Log"| Trace["&lt;ModuleName&gt;.trace<br/>(Aligned Cycle-by-Cycle Trace)"]
    OutMon -->|"Cycle Output Log"| Trace
    InMon -->|"write_input(InTx)"| Chk["4. Checker / Scoreboard<br/>(Golden Reference Model)"]
    OutMon -->|"write_output(OutTx)"| Chk
```

1. **Generator (`<Module>_Generator`)**:
   - Generates a sequence of stimulus commands/inputs combining directed test vectors (every documented operation/encoding), boundary/corner cases, and seeded constrained-random sequences (`std::mt19937(seed)`).
   - **Reproducible Seed Handling**: Every test run uses a 32-bit `seed`. If `--seed <val>` is not provided, a new random seed is generated and printed/logged to the `.trace` file; if `--seed <val>` is provided, the Generator reproduces the exact same sequence of instructions.
2. **Driver (`<Module>_Driver`)**:
   - Pulls stimulus items from the Generator, assigns a monotonically increasing **Sequence ID (`seq_id = 1, 2, 3, ...`)** to each driven instruction/operation, and drives the DUT's physical input pins (`dut-><port>`) according to the documented handshake/timing protocol (e.g., holding inputs while `busy`/`stall` is asserted).
3. **Passive Input & Output Monitors (`<Module>_InMonitor`, `<Module>_OutMonitor`) + `.trace` File**:
   - **Passive Pin-Level Observation**: Both `InMonitor` and `OutMonitor` take **only a `const V<Module>_dv* dut` pointer** (they must NEVER read internal state from the `Driver` or `Generator`).
   - `InMonitor` samples the DUT's input pins (`dut-><in_port>`) on every cycle, detects transaction launches and stalls from the DUT handshake pins, reconstructs the input transaction (`InTx` with `seq_id` and `start_cycle`), verifies input pin stability during stalls, and calls `checker.write_input(in_tx)`.
   - `OutMonitor` samples the DUT's output pins (`dut-><out_port>`) on every cycle, detects transaction completion on the DUT handshake pins, constructs `OutTx`, and calls `checker.write_output(out_tx)`.
   - Together, they record events, inputs, outputs, `SeqID`, and verdict into `verif/<Stage>/<ModuleName>/<ModuleName>.trace` using **Cycle-Collapsed Trace** formatting: preserve every active event cycle (`LAUNCH`, `COMPLETE`, bus handshakes, and failures), collapse consecutive identical `RESET`/`IDLE`/`STALL` cycles into a single range row (e.g., `11..27 | ... | STALLED (17c)`), omit redundant `exp=` fields on `PASS` (always print full mismatch details on `FAIL`), use `-` for unused operands, and maintain **strict column alignment** (header and `---+---` divider padded to the exact character width of each data column).
4. **Checker / Scoreboard (`<Module>_Checker`)**:
   - Receives `write_input(InTx)` from `InMonitor` and `write_output(OutTx)` from `OutMonitor`.
   - Evaluates an independent C++ golden reference model (derived strictly from the documentation) on each monitored input transaction and compares it against the monitored DUT outputs and cycle latency.

---

## Hybrid Folder Structure (`verif/`)

All verification assets live in `verif/`, organized first by **Pipeline Stage / Subsystem** (`Fetch`, `Decode`, `Execute`, `Memory`, `Top_Level`, `Other`) and then by **Module Name**:

```text
verif/
├── common/                                     # Shared C++17 DV headers (dv_harness, trace_logger, dv_monitor, dv_rand, fp_types, fp_golden, axi4_dv)
└── <Stage>/                                    # Fetch | Decode | Execute | Memory | Top_Level | Other
    └── <ModuleName>/
        ├── <ModuleName>_tb.cpp                 # [Tracked] Layered C++ Verilator testbench (Gen/Drv/Mon/Chk)
        ├── <ModuleName>.trace                  # [Optional, --io-trace] Cycle-by-cycle I/O & Sequence ID trace file
        ├── <ModuleName>_dv_report.md           # [Tracked] Black-box DV test plan, coverage & pass/fail report
        └── build/                              # [Git-Ignored] Verilator build & runtime outputs
            ├── V<ModuleName>_dv                # Compiled Verilator C++ simulation executable
            ├── V<ModuleName>_dv.h              # Generated Verilator top-level C++ header
            ├── <ModuleName>_dv_top.sv          # Auto-generated wrapper (only for modules with axi4_if ports)
            ├── sim.log                         # Captured stdout/stderr (or multi-seed regression summary)
            ├── <ModuleName>_waveform.vcd       # VCD waveform dump (generated when run with --trace)
            └── regress/                        # Multi-seed regression logs, failing traces/VCDs, and summary.json
```

- **DV Helper CLI**: [dv_manager.py](./scripts/dv_manager.py)
- **Clean-Room DV Workflow**: [clean_dv_workflow.py](./scripts/clean_dv_workflow.py) — invokes DV with a data-only `Args` payload (`module`/`modules`, `mode: "clean"|"update"|"regress"`, `num_seeds`, `seed`), enforces the `sv_doc_manager.py check` pre-flight gate, and tags the DV agent with `[CLEAN-ROOM-DV-SESSION]` so `.agents/hooks/dv_blackbox_guard.py` hard-blocks `rtl/`, `.sv`/`.v`, `V*___024root*`, and `git` commands.
- **C++ Verilator Guide**: [verilator_cpp_guide.md](./references/verilator_cpp_guide.md)

---

## Step-by-Step DV Workflow

### Step 1: Inspect Available Documented Modules

List all documented modules across the SoC and check their verification status under `verif/<Stage>/<ModuleName>/`:

```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py list
```

### Step 2: Read the Module Specification & C++ Port Map from Documentation

Run the `spec` command for the target module(s) to view the documented overview, parameters, custom types, FSM state table, datapath behavior, target `verif/<Stage>/<ModuleName>/` folder, and exact Verilator C++ port names/types (`dut-><port>`):

```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py spec <ModuleName>
```

- Read [verilator_cpp_guide.md](./references/verilator_cpp_guide.md) for the layered Generator/Driver/Monitor/Checker template, packing `VlWide<3>` (`fp_data_t`), and driving flattened `axi4_if` wrapper channels.

### Step 3: Scaffold & Implement the Layered C++ Verilator Testbench

1. Generate the starter layered C++ testbench skeleton at `verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`:

```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py scaffold <ModuleName>
```

2. Edit `verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp` to implement the module's **Generator**, **Driver** (with `seq_id`), **Input/Output Monitors** (writing `<ModuleName>.trace` cycle-by-cycle), and **Checker** (golden reference model).

### Step 4: Compile & Execute Single-Seed or Multi-Seed Regressions via `dv_manager.py`

Use `dv_manager.py run` for single- or multi-seed runs on one module, or `dv_manager.py regress` to sweep randomized multi-seed regressions across one, several, or all verified modules. In multi-seed mode, `dv_manager.py` compiles the Verilator model **once**, fans out `N` isolated seeds in parallel, saves a representative `<ModuleName>.trace` (preferring the first failing seed if any fails), prunes passing seeds' scratch `.trace` files by default (keeping all failing seeds' traces and logs in `build/regress/seed_<hex>/`), and prints exact single-seed reproduction commands for any failure:

```bash
# Single-seed run with an auto-generated random seed (printed & logged for reproducibility):
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --trace

# Reproduce an exact instruction sequence with a specific seed:
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --seed 0x20261114 --trace

# Multi-seed parallel run on a single module (compile once, run 20 random seeds in parallel):
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --num-seeds 20 --vcd-on-fail

# Multi-seed regression across all verified modules (or filtered by --stage):
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 20 --jobs 8 --vcd-on-fail
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --stage Execute --num-seeds 25 --seed 0x20260001
```

Key regression flags:
- `-n, --num-seeds N`: Number of distinct 32-bit seeds to run per module (`run` defaults to `1`; `regress` defaults to `10`).
- `--seed <val>`: Reproduces a single seed when `N=1`, or acts as a deterministic master seed to reproduce the exact same `N`-seed sweep when `N>1`.
- `-j, --jobs J`: Max parallel simulation workers (defaults to host CPU count).
- `--vcd-on-fail`: Runs seeds at full speed without VCDs, and automatically re-runs any failing seed with `--trace` to capture its `.vcd` waveform.
- `--io-trace`: Enables cycle-by-cycle I/O `.trace` file generation (off by default; `.trace` files are gitignored).
- `--keep-all-traces`: Retains every passing seed's scratch `.trace` under `build/regress/seed_<hex>/` when `--io-trace` is enabled (failing seeds' traces are always preserved).
- `--fail-fast` / `--no-build`: Stop launching pending seeds on first failure / reuse existing compiled binary.

### Step 5: Write `<ModuleName>_dv_report.md` & Report Results

Create or update `verif/<Stage>/<ModuleName>/<ModuleName>_dv_report.md` using **only relative paths from the top-level git repository directory** (e.g., `docs/rtl_docs_db/<Stage>/<ModuleName>.json`, `verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`, `verif/<Stage>/<ModuleName>/<ModuleName>.trace` — never include full `/home/...` system paths inside the report file) and summarize for the user:
1. **Links**: Links to `<ModuleName>_tb.cpp`, `<ModuleName>.trace`, and `<ModuleName>_dv_report.md`.
2. **Test Plan & Coverage Summary**: List of verified operations, FSM transitions, corner cases, and randomized sequence/seed counts.
3. **Simulation / Regression Result**: Total seeds run (pass/fail), total sequences verified, assertions passed vs. failed.
4. **Black-Box DV Findings (if any failures occurred)**: Exact failing `seed`, `seq_id`, input stimulus, expected output (quoting the documentation), and observed DUT output (without inspecting RTL source).
