# Per-Module Documentation JSON Schema & Quality Guide

Each SystemVerilog `module` or `interface` in `rtl/` is persisted as an individual JSON file at:
`RISCV_SoC_Project/docs/rtl_docs_db/<Category>/<ModuleName>.json`

When `sv_doc_manager.py sync <ModuleOrFile>` runs, it automatically populates and updates the structural fields (`module_name`, `unit_kind`, `category`, `source_file`, `file_sha256`, `module_sha256`, `hierarchy.instantiated_by`, `hierarchy.submodules`, `parameters`, `custom_types`, `ports`, and `state_machines` enum skeletons) while preserving all existing semantic descriptions.

## JSON Schema Reference

```json
{
  "module_name": "ACU_Core",
  "unit_kind": "module",
  "category": "Execute",
  "source_file": "rtl/Execute/ACU_Core.sv",
  "file_sha256": "<sha256-of-sv-file>",
  "module_sha256": "<sha256-of-module-block>",
  "last_updated": "2026-11-14 20:15 UTC",
  "overview": "2-4 sentences explaining the module's architectural role, supported operations, latency/pipeline behavior, and how it interacts with surrounding stages.",
  "hierarchy": {
    "instantiated_by": [
      {
        "parent_module": "FPU",
        "instance_name": "acu_inst"
      }
    ],
    "submodules": [
      {
        "module_type": "LZC_64",
        "instance_name": "lzc_inst",
        "description": "Counts leading zeros in the 64-bit mantissa during post-addition normalization and integer-to-FP conversion."
      }
    ]
  },
  "parameters": [
    {
      "name": "SETS",
      "kind": "localparam",
      "type": "implicit",
      "default": "32",
      "description": "Number of cache sets per way."
    }
  ],
  "custom_types": [
    {
      "name": "fp_data_t",
      "kind": "struct",
      "definition": "struct packed { logic sign; logic [10:0] exp; logic [52:0] frac; }",
      "description": "Internal unpacked IEEE-754 double-precision representation with explicit 53-bit significand (including hidden bit)."
    }
  ],
  "ports": [
    {
      "name": "FPUCtrl",
      "direction": "input",
      "type": "logic",
      "width": "[4:0]",
      "description": "5-bit FPU operation selector (00000=FADD, 00001=FSUB, 00100=FSGNJ, 00101=FMIN/FMAX, 10100=FCMP, 11000=FCVT.F2I, 11010=FCVT.I2F)."
    }
  ],
  "state_machines": [
    {
      "name": "state_t",
      "state_enum": "enum logic [2:0] { IDLE, ALIGN, EXEC, ROUND, PACK }",
      "summary": "Multi-cycle IEEE-754 execution FSM handling alignment, mantissa arithmetic/conversion, normalization, and IEEE-754 rounding.",
      "states": [
        {
          "name": "IDLE",
          "encoding": "0",
          "behavior": "Waits for `start` assertion. Single-cycle fast-path operations (FSGNJ, FMIN/FMAX) complete combinatorially without leaving IDLE.",
          "transitions": "If `start && !fast_path_active`: transitions to `EXEC` for `is_compare`, or `ALIGN` for add/sub/conversions; otherwise remains in `IDLE`."
        }
      ]
    }
  ],
  "datapath_and_logic": [
    {
      "section": "Fast-Path Combinational Unit",
      "description": "Executes sign-injection (`FSGNJ`, `FSGNJN`, `FSGNJX`) and `FMIN`/`FMAX` operations in a single cycle while asserting `done` immediately."
    },
    {
      "section": "Shared Floating-Point Comparator",
      "description": "Detects NaN/Infinity special cases and performs signed magnitude comparison (`a_eq_b`, `a_lt_b`) shared between `FMIN`/`FMAX` and `FEQ`/`FLT`/`FLE`."
    }
  ]
}
```

## Guidelines for Writing Module Documentation

1. **Overview**: State whether the module is purely combinational, single-cycle synchronous, pipelined, or multi-cycle FSM-driven. Summarize its role in the RISC-V SoC.
2. **Ports**: Document active polarity (e.g., active-high `reset`), control encodings (such as `FPUCtrl`, `ALUCtrl`, `Funct3`), and handshake semantics (`start`/`done`, `valid`/`ready`, `stall`/`flush`).
3. **State Machines**: For every FSM state, clearly specify both what datapath registers/outputs are driven (`behavior`) and the exact boolean condition for every outgoing transition (`transitions`).
4. **Datapath & Logic**: Add 2-5 concise entries in `datapath_and_logic` covering key internal functional blocks, forwarding/hazard rules, memory organization, or corner-case handling (NaN boxing, subnormals, AXI burst beats).
