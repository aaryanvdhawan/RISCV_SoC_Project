# Step 0_A Side-Step Plan (Optional / Nice-to-Do): C++ DV Consolidation, Generic Monitors, Constrained-Random Bank & Scalable System-Sim BIST

> [!NOTE]
> **Status & Scope — Pre-Phase-2 Side-Step (Branch: `main`):**
> This plan is an **optional engineering-hygiene side-step ("nice to do")**, **NOT an architectural RTL milestone**. It is being executed on **`main`** before continuing Phase 2 (`Step 2` Stages 2.2–2.6) so that both unit DV and system-level verification are dramatically leaner, more reusable, and ready for privileged/MMIO/peripheral bring-up.
>
> **Fresh-Context Entry Point:** This document is self-contained. Start by reading `.agents/CONTEXT.md`, `.agents/skills/verilator-dv/SKILL.md`, and `.agents/skills/verilator-dv/references/verilator_cpp_guide.md`, then execute **Part A** and **Part B** below in staged commits on `main`.

---

## Executive Summary & Goals

1. **Part A — `verif/common/` C++ Consolidation, Module-Agnostic Monitors & Constrained-Random Policy:**
   - Currently the repo tracks **12,962 lines of C++** across 8 Verilator testbenches (`ACU_Core`, `DIV_SQRT_Core`, `FMA_Core`, `FPU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `CSR_File`) while `verif/common/` is empty—even though `.agents/skills/verilator-dv/scripts/dv_manager.py` already compiles with `-I verif/common`.
   - Consolidate shared boilerplate into header-only C++17 utilities (`dv_harness.hpp`, `trace_logger.hpp`, `dv_monitor.hpp`, `dv_rand.hpp`, `fp_types.hpp`, `fp_golden.hpp`, `axi4_dv.hpp`), cutting **~4,500–6,000 lines** across existing testbenches and preventing bloat on future units.
   - Standardize **module-agnostic templated monitors** (`GenericHandshakeMonitor`, `SingleCycleMonitor`) that keep strict passive `const VDut*` isolation.
   - Standardize **seeded, random-length, weighted constrained-random generation** with a clear **Negative / Garbage-In (GIGO) Verification Policy**.
2. **Part B — System-Simulation Harness for Control Logic & Scalable BIST:**
   - Formalize the **Unit DV vs. System-Sim Split**: keep unit DV for complex datapath and stateful memory/privilege blocks (`FPU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `CSR_File`, future `CLINT_AXI`/`PLIC_AXI`/`L2_Cache`/`TLB`/`PTW`), while verifying control/pipeline glue (`ControlUnit`, `HazardUnit`, `SignExtend`, `RegFile`, `FP_RegFile`, forwarding/stall/flush interactions) through **System Simulation** rather than throwaway unit TBs.
   - Replace the 512-byte hardcoded `BootROM_AXI` BIST bottleneck with a scalable **RAM `.hex`/program loader + `tohost` PASS/FAIL harness** (with an optional commit-trace ISS hook for long randomized full-core CI runs), immediately accelerating Step 2 privileged/trap/MMIO testing and future `riscv-tests` compliance.

---

## Current C++ Footprint Baseline (`main`)

| File | Current Lines | `TraceLogger` | `main()` | Primary Duplication |
| :--- | ---: | ---: | ---: | :--- |
| `verif/Execute/FPU/FPU_tb.cpp` | 2,330 | 108 | 175 | Re-implements `ACU`, `FMA`, `DIV_SQRT`, `UInt256`, `FpUnpacked`, `TraceLogger`, `main()` |
| `verif/Execute/ACU_Core/ACU_Core_tb.cpp` | 2,123 | 181 | 227 | `FpUnpacked`, `fp_data_t` pack/unpack, `golden_round_unit`, `TraceLogger`, `main()` |
| `verif/Execute/FMA_Core/FMA_Core_tb.cpp` | 1,671 | 121 | 146 | `FpUnpacked`, `fp_data_t` pack/unpack, `UInt256`, `TraceLogger`, `main()` |
| `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp` | 1,642 | 156 | 146 | `FpUnpacked`, `fp_data_t` pack/unpack, `TraceLogger`, `main()` |
| `verif/Top_Level/CSR_File/CSR_File_tb.cpp` | 1,634 | 183 | 108 | `TraceLogger`, `main()`, long hand-written `push_*` blocks |
| `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp` | 1,465 | 221 | 153 | Custom AXI4 slave/monitor, `TraceLogger`, `main()` |
| `verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp` | 1,198 | 167 | 121 | Custom AXI4 read slave/monitor, `TraceLogger`, `main()` |
| `verif/Execute/RV32M/RV32M_tb.cpp` | 899 | 148 | 152 | `TraceLogger`, `main()`, repetitive `push_op` blocks |
| **Total** | **12,962** | **1,285** | **1,228** | **~4,500–6,000 lines extractable/reducible** |

---

## Guardrails & Architectural Policies

1. **Strict Black-Box DV Isolation (Non-Negotiable):**
   - All headers under `verif/common/` must be strictly specification-derived and depend only on C++17 standard headers + Verilator headers (`<verilated.h>`, `<verilated_vcd_c.h>`). Never include or inspect `rtl/*.sv` or `build/V*___024root*`.
   - Monitors in `verif/common/dv_monitor.hpp` must take **only `const VDut*`**—zero access to `Driver` or `Generator`.
   - Ensure `.agents/hooks/dv_blackbox_guard.py` continues to permit `[CLEAN-ROOM-DV-SESSION]` agents to read `verif/common/*.hpp`.
2. **CLI & Regression Compatibility (`dv_manager.py`):**
   - Every unit testbench must retain `--seed <val>`, `--trace`/`--vcd`, `--trace-file <path>`, and add optional `--len <N>` (defaulting to a seed-derived random length in `[min_len, max_len]`).
   - Print `Sequences Verified`, `Passed`, and `Failed` to stdout and return `0` iff `Failed == 0 && Sequences Verified > 0`.
3. **Negative / "Garbage-In, Garbage-Out" (GIGO) Verification Policy:**
   - Generators **should** inject malformed/illegal/out-of-spec inputs from a weighted transaction bank to verify robustness and error handling.
   - Checkers handle negative inputs in two explicit categories (never silently swallowing real bugs, and never falsely failing when a DUT handles garbage cleanly):
     1. **Documented Error / Fallback Response** (e.g., `CSR_File` illegal CSR access → `csr_illegal=1`, `FPU` non-NaN-boxed single → canonical `qNaN`, `AXI_Interconnect` unmapped address → `DECERR`): **assert** the documented error signal/fallback and **state-preservation invariants** (no phantom register/cache mutation), while masking any spec-defined don't-care data outputs so the transaction **passes** when handled properly.
     2. **Undocumented / Pure GIGO Inputs** (invalid/reserved control encodings where the spec defines no error pin and output data is don't-care): **assert safety invariants only** (no FSM hang/deadlock, valid handshake completion/recovery, no state corruption on subsequent valid transactions) and treat the undefined data output as a **don't-care pass** (logged clearly in `.trace` as `GIGO-SAFE -> PASS`).

---

## Part A: `verif/common/` Shared C++ DV Library & Refactor

### Stage 0_A.1 — Simulation Harness & CLI (`verif/common/dv_harness.hpp`)
- **`DvCliOptions` & `parse_dv_cli(argc, argv, default_trace_path)`**: Parses `--seed`, `--len` (optional override; `0` = seed-derived random length), `--trace`/`--vcd`, `--trace-file`, and handles `std::random_device` non-zero 32-bit seed fallback.
- **`SimContext<VDut>`**: RAII wrapper owning `VDut`, optional `VerilatedVcdC`, `sim_time`, `cycle`, `eval()`, and `tick()` (falling/rising edge + VCD dump).
- **`print_dv_summary(...)`**: Exact formatted summary banner parsed by `dv_manager.py:parse_sim_metrics`.
- **Formatting utilities**: `fmt_hex32`, `fmt_hex64`, `fmt_seq_id`.

### Stage 0_A.2 — Cycle-Collapsed Trace Logger (`verif/common/trace_logger.hpp`)
- **`CycleTraceLogger`**: Extracts the 108–221 line `TraceLogger` duplicated in all 8 files into one header:
  - Manages `std::ofstream`, `PendingRun` collapsing (`active`, `start_cycle`, `end_cycle`, `key`, `cols`, `base_event`), `fmt_cycle`, `flush_pending`, `open(...)`, `log_row(...)`, and `log_footer(...)`.
  - Per-module testbenches only define their column header, separator bar, and a ~15–25 line row formatter.

### Stage 0_A.3 — Module-Agnostic Passive Monitors (`verif/common/dv_monitor.hpp`)
- **`GenericHandshakeMonitor<VDut, InTx, OutTx, PinAdapter>`**:
  - Takes only `const VDut* dut`.
  - Each module supplies a tiny ~20–30 line `PinAdapter` struct (`is_reset(dut)`, `is_req_active(dut)`, `is_complete(dut)`, `sample_in(dut)`, `sample_out(dut)`).
  - Automatically tracks `mon_seq_id`, `in_flight`, `start_cycle`, `latency_cycles`, **verifies input pin stability across stalled cycles** (`sampled == latched_tx`), and dispatches `checker.write_input(in_tx)` / `checker.write_output(out_tx)`.
- **`SingleCycleMonitor<VDut, InTx, OutTx, PinAdapter>`**: Lightweight variant for 1-cycle non-stalling blocks (e.g., `CSR_File`).
- Complex multi-channel blocks (e.g., `L1D_Cache_64` with decoupled victim-buffer AXI drains) compose `GenericHandshakeMonitor` (CPU side) + `Axi4ProtocolMonitor` (AXI side).

### Stage 0_A.4 — Seeded Constrained-Random & Weighted Bank (`verif/common/dv_rand.hpp`)
- **`DvRng`**: Thin wrapper over `std::mt19937(seed)` providing:
  - `pick_test_length(min_len, max_len, cli_override)` — seed-driven random test length unless `--len` is specified.
  - `WeightedPicker<T>` — draws from weighted transaction categories (e.g., legal normal ops, corner-value pool, negative/GIGO ops, idle bubbles, mid-flight reset).
  - Reusable corner pools: `INT32_CORNERS`, `FP32_CORNERS`, `FP64_CORNERS` (zeros, `±Inf`, `qNaN`, `sNaN`, subnormals, max/min finite, powers of two, non-NaN-boxed 64-bit patterns).

### Stage 0_A.5 — Unified IEEE-754 Types & Golden Models (`verif/common/fp_types.hpp`, `verif/common/fp_golden.hpp`)
- **`verif/common/fp_types.hpp`**: `FPU_Ctrl`, `FPU_RM`, `FLAG_NV/DZ/OF/UF/NX`, `CANONICAL_QNAN32/64`, `FpUnpacked`, `pack_fp_data_t`/`unpack_fp_data_t` (`VlWide<3>`), `fp_from_ieee32`/`64`, `pack_inf`/`zero`/`max_finite`/`fp_result`, `fflags_str`, `rm_name_3`, `op_mnemonic_8`, and `UInt256`.
- **`verif/common/fp_golden.hpp`**: `GoldenResult`, `RoundOut`, `golden_round_unit`, `golden_acu_op`, `golden_fma_op`, `golden_div_op` — single source of truth shared by `ACU_Core_tb.cpp`, `FMA_Core_tb.cpp`, `DIV_SQRT_Core_tb.cpp`, `FPU_tb.cpp`, and future `FPU_Rounding_Unit_tb.cpp`.

### Stage 0_A.6 — Shared AXI4 Slave Responder & Passive Protocol Monitor (`verif/common/axi4_dv.hpp`)
- **`Axi4WaitProfile`**: Configurable fast / slow-write / randomized wait-state profiles.
- **`Axi4SparseMemory`**: Sparse byte-addressed `std::map<uint32_t, uint8_t>` backing store with deterministic default fill and 32b/64b beat accessors (also reusable for Part B's system-sim RAM loader!).
- **`Axi4SlaveResponder`** & **`Axi4ProtocolMonitor`**: Independent AR/R and AW/W/B channel responder + passive burst/stability checker, refactored into `L1I_Cache_tb.cpp` and `L1D_Cache_64_tb.cpp` and ready for Step 2/3 AXI4 modules.

### Stage 0_A.7 — Refactor Existing 8 Testbenches + Update `dv_manager.py` Scaffold
- Refactor all 8 `verif/**/_tb.cpp` files to use `verif/common/*.hpp`, replace repetitive directed `push_*` chains with compact corner tables + `dv_rand.hpp` weighted random-length generators, and apply the negative/GIGO policy where applicable.
- Update `cmd_scaffold` in `.agents/skills/verilator-dv/scripts/dv_manager.py` and `.agents/skills/verilator-dv/references/verilator_cpp_guide.md` so all future testbenches scaffold onto `verif/common/` by default.

---

## Part B: Scalable System-Simulation Harness for Control Logic & BIST

### Stage 0_A.8 — Formalize Unit DV vs. System-Sim Verification Boundary
- **Unit DV (`verif/<Stage>/<Module>/`)**: Retained for complex datapath, stateful memory, and architectural privilege/bus blocks (`FPU`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `CSR_File`, future `CLINT_AXI`, `PLIC_AXI`, `L2_Cache`, `TLB`/`PTW`).
- **System Simulation (`verif/System/` or `Testbenches/`)**: Primary verification vehicle for control & pipeline glue (`ControlUnit`, `HazardUnit`, `SignExtend`, `RegFile`, `FP_RegFile`, forwarding/stall/branch-flush/trap-flush integration), avoiding throwaway unit testbenches for Phase-4-replaced blocks.

### Stage 0_A.9 — Scalable RAM `.hex` Loader + `tohost` System-Sim Runner
Replace the 512-byte hardcoded `BootROM_AXI` BIST limitation without breaking existing `RISCV_Core_InOrder_tb.sv`:
1. **BootROM / Boot Vector Strategy:**
   - Keep `BootROM_AXI` minimal or parameterize/select a tiny jump stub (`0x0000_0000` → jump to `0x8000_0000` in main RAM) for external program runs while preserving legacy smoke-BIST compatibility (or migrating the existing BIST program itself into an external `.hex`/`.S` test under `tests/`).
2. **Program Loading into Main Memory (`0x8000_0000`):**
   - Support loading arbitrary compiled RV32IMFD `.hex` / `.bin` images into `Axi4SparseMemory` (in a C++ Verilator system runner at `verif/System/RISCV_SoC_sim.cpp`) and/or `$readmemh` in `Dummy_AXI_RAM`.
3. **`tohost` PASS/FAIL & Timeout Exit Protocol:**
   - Define a dedicated simulation `tohost` address (e.g., a reserved word at the top of RAM or MMIO signature address, compatible with `riscv-tests` convention: `tohost == 1` → `PASS`, `(tohost & 1) && tohost != 1` → `FAIL` with test case ID `(tohost >> 1)`).
   - Monitor cycle count, watchdog timeout, and `tohost` writes cleanly in C++ (`verif/System/RISCV_SoC_sim.cpp`), returning exit code `0`/`1` for CI.
4. **Test Program Suite & CI Integration:**
   - Port the existing `BootROM.sv` RV32IMFD BIST into a modular test program (or suite of focused `.S`/`.hex` tests: integer ALU/forwarding, RV32M, branches/hazards, L1D eviction, RV32FD FPU) runnable via `./flow.py` or a dedicated `scripts/run_sys_sim.py` runner.
   - *(Optional follow-on / Phase 2+ enhancement)*: Add a lightweight RV32IMFD commit-trace checker (or Spike log comparison) so randomized full-core instruction streams can verify arbitrary random programs without hand-coded expected values.

---

## Suggested Staged Commit Order (on `main`)

1. **Commit 1 (Part A Core Infra):** Add `verif/common/{dv_harness,trace_logger,dv_monitor,dv_rand}.hpp` + refactor `RV32M_tb.cpp` & `CSR_File_tb.cpp` as pilot validations (`dv_manager.py regress`).
2. **Commit 2 (Part A FP Consolidation):** Add `verif/common/{fp_types,fp_golden}.hpp` + refactor `ACU_Core_tb.cpp`, `FMA_Core_tb.cpp`, `DIV_SQRT_Core_tb.cpp`, `FPU_tb.cpp`.
3. **Commit 3 (Part A AXI4 + Scaffold):** Add `verif/common/axi4_dv.hpp` + refactor `L1I_Cache_tb.cpp`, `L1D_Cache_64_tb.cpp` + update `dv_manager.py` scaffold & `verilator_cpp_guide.md`.
4. **Commit 4 (Part B System-Sim Harness):** Add scalable RAM `.hex` loader + `tohost` C++ Verilator system runner + migrated/expanded BIST test suite, verified alongside `Testbenches/RISCV_Core_InOrder_tb.sv`.

---

## Verification Plan

After each commit:
```bash
# 1. RTL lint (ensure zero RTL regressions)
./flow.py verilator lint

# 2. Full multi-seed unit DV regression across all 8 verified modules
python3 .agents/skills/verilator-dv/scripts/dv_manager.py regress --all --num-seeds 10 --vcd-on-fail

# 3. Existing SV system BIST + new scalable RAM .hex/tohost system runner
CCACHE_DISABLE=1 ./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv --no-vcd
```

Acceptance criteria:
- All 8 unit testbenches compile cleanly with `-std=c++17 -O2 -I verif/common` and pass `10/10` randomized seeds (including random test lengths and negative/GIGO stimulus cases).
- Total handwritten C++ across `verif/` drops by **≥35%** (target: `< 8,500` lines including `verif/common/`).
- `.trace` files maintain strict column alignment and cycle-collapsing rules.
- System-sim runner executes external `.hex` programs from `0x8000_0000` with deterministic `tohost` PASS/FAIL reporting and zero regressions on existing RV32IMFD BIST checks.
