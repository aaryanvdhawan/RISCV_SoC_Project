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

This skill operates as an independent **Black-Box Design Verification (DV) Engineer**. It derives C++ Verilator testbenches and golden reference models exclusively from the project's hardware documentation (`RISCV_SoC_Project/docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `RISCV_SoC_Project/docs/RTL_Documentation.pdf`), organizes them under the top-level `RISCV_SoC_Project/verif/<Stage>/<ModuleName>/` hierarchy, compiles and executes them via `dv_manager.py`, and generates both a cycle-by-cycle `.trace` file and a verification report.

---

## HARD GUARDRAIL: Strict Black-Box RTL Isolation

> [!CAUTION]
> **NON-NEGOTIABLE RULE — NEVER ACCESS RTL LOGIC FILES:**
> 1. **Forbidden Files**: You MUST NEVER read, view, grep, search, or open any `.sv` or `.v` file in `RISCV_SoC_Project/rtl/` or `RISCV_SoC_Project/Testbenches/*.sv` using `read_file`, `run_command` (`cat`, `grep`, `rg`, `head`, `tail`, `sed`, `awk`, `python`), subagents, or any other tool.
> 2. **Forbidden Build Artifacts**: Do NOT read Verilator's internal translated implementation files in `verif/<Stage>/<ModuleName>/build/V*___024root*.cpp` or `*_dv_top.sv` to inspect internal RTL logic.
> 3. **Allowed Specification Sources ONLY**:
>    - `dv_manager.py spec <ModuleName>` (extracts the documented spec and exact Verilator C++ port map)
>    - `RISCV_SoC_Project/docs/rtl_docs_db/<Stage>/<ModuleName>.json`
>    - `RISCV_SoC_Project/docs/RTL_Documentation.pdf`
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
   - Together, they record every cycle's inputs, outputs, `SeqID`, and verdict into `verif/<Stage>/<ModuleName>/<ModuleName>.trace` with **strict column alignment** (header and `---+---` divider padded to the exact character width of each data column).
4. **Checker / Scoreboard (`<Module>_Checker`)**:
   - Receives `write_input(InTx)` from `InMonitor` and `write_output(OutTx)` from `OutMonitor`.
   - Evaluates an independent C++ golden reference model (derived strictly from the documentation) on each monitored input transaction and compares it against the monitored DUT outputs and cycle latency.

---

## Hybrid Folder Structure (`RISCV_SoC_Project/verif/`)

All verification assets live in `RISCV_SoC_Project/verif/`, organized first by **Pipeline Stage / Subsystem** (`Fetch`, `Decode`, `Execute`, `Memory`, `Top_Level`, `Other`) and then by **Module Name**:

```text
RISCV_SoC_Project/verif/
├── common/                                     # Shared C++ DV headers (e.g., AXI4 responder, IEEE-754 helpers)
└── <Stage>/                                    # Fetch | Decode | Execute | Memory | Top_Level | Other
    └── <ModuleName>/
        ├── <ModuleName>_tb.cpp                 # [Tracked] Layered C++ Verilator testbench (Gen/Drv/Mon/Chk)
        ├── <ModuleName>.trace                  # [Tracked] Cycle-by-cycle I/O & Sequence ID trace file
        ├── <ModuleName>_dv_report.md           # [Tracked] Black-box DV test plan, coverage & pass/fail report
        └── build/                              # [Git-Ignored] Verilator build & runtime outputs
            ├── V<ModuleName>_dv                # Compiled Verilator C++ simulation executable
            ├── V<ModuleName>_dv.h              # Generated Verilator top-level C++ header
            ├── <ModuleName>_dv_top.sv          # Auto-generated wrapper (only for modules with axi4_if ports)
            ├── sim.log                         # Captured stdout/stderr log from latest simulation run
            └── <ModuleName>_waveform.vcd       # VCD waveform dump (generated when run with --trace)
```

- **DV Helper CLI**: [dv_manager.py](./scripts/dv_manager.py)
- **C++ Verilator Guide**: [verilator_cpp_guide.md](./references/verilator_cpp_guide.md)

---

## Step-by-Step DV Workflow

### Step 1: Inspect Available Documented Modules

List all documented modules across the SoC and check their verification status under `verif/<Stage>/<ModuleName>/`:

```bash
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/verilator-dv/scripts/dv_manager.py list
```

### Step 2: Read the Module Specification & C++ Port Map from Documentation

Run the `spec` command for the target module(s) to view the documented overview, parameters, custom types, FSM state table, datapath behavior, target `verif/<Stage>/<ModuleName>/` folder, and exact Verilator C++ port names/types (`dut-><port>`):

```bash
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/verilator-dv/scripts/dv_manager.py spec <ModuleName>
```

- Read [verilator_cpp_guide.md](./references/verilator_cpp_guide.md) for the layered Generator/Driver/Monitor/Checker template, packing `VlWide<3>` (`fp_data_t`), and driving flattened `axi4_if` wrapper channels.

### Step 3: Scaffold & Implement the Layered C++ Verilator Testbench

1. Generate the starter layered C++ testbench skeleton at `RISCV_SoC_Project/verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`:

```bash
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/verilator-dv/scripts/dv_manager.py scaffold <ModuleName>
```

2. Edit `RISCV_SoC_Project/verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp` to implement the module's **Generator**, **Driver** (with `seq_id`), **Input/Output Monitors** (writing `<ModuleName>.trace` cycle-by-cycle), and **Checker** (golden reference model).

### Step 4: Compile & Execute Simulation via `dv_manager.py`

Use `dv_manager.py run` to build and execute the simulation. The simulation automatically writes `<ModuleName>.trace` into `verif/<Stage>/<ModuleName>/<ModuleName>.trace` and `sim.log` into `build/sim.log`:

```bash
# Run with an auto-generated random seed (printed & logged for reproducibility):
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --trace

# Or reproduce an exact instruction sequence with a specific seed:
python3 /home/actualgem/RISCV_Project/RISCV_SoC_Project/.agents/skills/verilator-dv/scripts/dv_manager.py run <ModuleName> --seed 0x20261114 --trace
```

### Step 5: Write `<ModuleName>_dv_report.md` & Report Results

Create or update `verif/<Stage>/<ModuleName>/<ModuleName>_dv_report.md` using **only relative paths from the top-level git repository directory** (e.g., `docs/rtl_docs_db/<Stage>/<ModuleName>.json`, `verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`, `verif/<Stage>/<ModuleName>/<ModuleName>.trace` — never include full `/home/...` system paths inside the report file) and summarize for the user:
1. **Links**: Links to `<ModuleName>_tb.cpp`, `<ModuleName>.trace`, and `<ModuleName>_dv_report.md`.
2. **Test Plan & Coverage Summary**: List of verified operations, FSM transitions, corner cases, and randomized sequence counts.
3. **Simulation Result**: Total sequences verified, assertions passed vs. failed.
4. **Black-Box DV Findings (if any failures occurred)**: Exact `seq_id`, input stimulus, expected output (quoting the documentation), and observed DUT output (without inspecting RTL source).
