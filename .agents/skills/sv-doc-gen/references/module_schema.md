# Per-Module Documentation JSON Schema & Quality Guide

Each SystemVerilog `module` or `interface` in `rtl/` is persisted as an individual JSON file at:
`docs/rtl_docs_db/<Category>/<ModuleName>.json`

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
  "overview": "2-4 sentences giving a high-level description accessible to a non-technical reader while still capturing key architectural aspects (role in the SoC, bus/interface, and core capability).",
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
      "description": "5-bit operation selector choosing the floating-point operation to execute."
    }
  ],
  "detailed_operation": "1-2 paragraphs placed after the Port Interface table explaining how the module operates internally: handshake/bus protocol, latency/pipeline stages, register-map or control encodings, edge/corner-case handling, and interaction with neighboring blocks.",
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

1. **Overview**: Keep it simple enough for a non-technical reader to understand what the block does, while still capturing the key technical aspects (combinational vs. pipelined/FSM, bus window, or standard).
2. **Ports**: Keep port descriptions concise and easy to scan (signal role, direction/polarity, or bus type). Save deep encoding lists and multi-cycle protocol rules for `detailed_operation`.
3. **Detailed Operation**: Write a clear technical paragraph rendered right after the Port Interface table covering bus/handshake protocol, register map or control encodings, latency, synchronization/forwarding, and corner cases.
4. **State Machines**: For every FSM state, clearly specify both what datapath registers/outputs are driven (`behavior`) and the exact boolean condition for every outgoing transition (`transitions`).
5. **Datapath & Logic**: Add 2-5 concise entries in `datapath_and_logic` covering key internal functional blocks, forwarding/hazard rules, memory organization, or corner-case handling (NaN boxing, subnormals, AXI burst beats).
