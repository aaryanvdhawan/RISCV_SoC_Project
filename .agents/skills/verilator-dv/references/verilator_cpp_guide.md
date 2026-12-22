# Black-Box Verilator C++ Testbench Reference Guide

This guide covers the mandatory **Generator / Driver / Monitor / Checker** C++ testbench architecture, Sequence IDs (`seq_id`), cycle-by-cycle `.trace` file formatting, Verilator signal data types, and black-box failure reporting rules for the `verilator-dv` skill.

---

## 1. Mandatory 4-Component Testbench Architecture

Every C++ Verilator testbench (`verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`) must be structured into four decoupled components plus a cycle-by-cycle `.trace` logger:

### A. Transaction & Sequence ID (`<Module>_Tx`)
Each instruction/stimulus item is represented by a transaction struct carrying:
- `uint64_t seq_id`: Assigned by the **Driver** when the instruction is issued (`1, 2, 3, ...`; `0` indicates idle/reset).
- Driven input fields (corresponding to documented DUT input ports).
- Sampled output fields and `uint64_t start_cycle` / `uint64_t complete_cycle` recorded by the monitors.

### B. Generator (`<Module>_Generator`) & Reproducible Seed
- Builds a queue of stimulus transactions (`std::queue<Tx>`) parameterized by a 32-bit `seed` and optional `--len <N>`.
- **Seed, Random Length & Multi-Seed Regression Rules**:
  - Use `dv::parse_dv_cli(argc, argv, default_trace_path)` from `verif/common/dv_harness.hpp` to parse `--seed <val>`, `--len <N>` (`0` = seed-derived random length via `dv::DvRng::pick_test_length(min_len, max_len, opt.len)`), `--trace`/`--vcd`, `--trace-file <path>`, and `--no-trace-file`.
  - Write VCD waveforms to a **working-directory-relative filename** (e.g., `<Module>_waveform.vcd`) via `dv::SimContext<V<Module>_dv>` so `dv_manager.py` can run many seeds concurrently in isolated `build/regress/seed_<hex>/` directories without collisions.
  - Use `dv::print_dv_summary(...)` to print `Sequences Verified : <N>`, `Passed : <N>`, and `Failed : <N>` and return `0` iff `fail_count == 0 && total_checked > 0`.
- Combines:
  1. **Directed tests** covering every documented opcode/control encoding (compact vector tables).
  2. **Boundary & corner cases** using reusable corner pools in `verif/common/dv_rand.hpp` (`dv::INT32_CORNERS`, `dv::FP32_CORNERS`, `dv::FP64_CORNERS`).
  3. **Weighted Constrained-Random & Negative/GIGO Bank** using `dv::DvRng(seed)` and `dv::WeightedPicker<T>`.

### Negative / "Garbage-In, Garbage-Out" (GIGO) Verification Policy
Generators should inject malformed, illegal, or out-of-spec inputs from a weighted transaction bank to verify robustness. Tag transactions with `dv::NegPolicy` (`NORMAL`, `DOC_ERROR`, `PURE_GIGO`) and check them in two explicit categories:
1. **Documented Error / Fallback Response (`DOC_ERROR`)** (e.g., illegal CSR access -> `csr_illegal=1`, non-NaN-boxed SP float -> canonical `qNaN`, unmapped AXI address -> `DECERR`): **assert** the documented error/fallback signal and state-preservation invariants (no phantom register/cache mutation), masking any spec-defined don't-care data outputs so properly handled errors **pass**.
2. **Undocumented / Pure GIGO Inputs (`PURE_GIGO`)** (reserved/invalid control encodings where the spec defines no error pin and output data is don't-care): **assert safety invariants only** (no FSM deadlock/hang, valid handshake completion/recovery, no state corruption on subsequent valid transactions) and treat undefined data output as a **don't-care pass** (logged as `GIGO-SAFE -> PASS` in `.trace`).

### Shared `verif/common/` Header Library (Reuse-First — Prioritize Completeness Over Boilerplate)
`dv_manager.py` compiles every testbench with `-std=c++17 -O2 -I verif/common`. Always compose these header-only utilities instead of hand-rolling per-module AXI4 FSMs, random generators, or trace formatting — there is no rigid line-count cap, so prioritize thorough, complete verification of every documented feature and corner case while avoiding duplicated infrastructure:
- `dv_harness.hpp` — `DvCliOptions`, `parse_dv_cli`, `SimContext<VDut>`, `TagPool<N>` (round-robin OOO tag/ID allocator), `print_dv_summary`, `fmt_hex32`/`64`/`seq_id`.
- `trace_logger.hpp` — `CycleTraceLogger` (cycle-collapsed `.trace` writer; zero I/O when disabled or `/dev/null`).
- `dv_monitor.hpp` — Passive `const VDut*` monitors: `GenericHandshakeMonitor<VDut, InTx, OutTx, PinAdapter>` and `SingleCycleMonitor<VDut, InTx, OutTx, PinAdapter>`.
- `dv_rand.hpp` — `DvRng`, `WeightedPicker<T>`, `NegPolicy`, `INT32_CORNERS`, `FP32_CORNERS`, `FP64_CORNERS`.
- `dv_coverage.hpp` — `CoverageCollector` (black-box functional coverage event bins + `--cov-out` JSON export).
- `fp_types.hpp` & `fp_golden.hpp` — RV32FD `FPU_Ctrl`/`FPU_RM`, `pack_fp_data_t`/`unpack_fp_data_t`, `golden_round_unit`, `golden_acu_op`, `golden_fma_op`, `golden_div_op`, `golden_fpu_top`.
- `axi4_dv.hpp` (v3) — `apply_wstrb32`/`64`, `Axi4WaitProfile`, `RdSchedMode`, `FaultRule`, `Axi4SparseMemory`, shared `Axi4WriteChannel`, fault-injecting `Axi4ReadSlave32`/`Axi4Slave32`/`Axi4Slave64`, multi-ID out-of-order & beat-interleaving `Axi4OooSlave64` (`IN_ORDER`, `REVERSE_OOO`, `BEAT_INTERLEAVED`, `RAND_OOO_BP`, `hold_r_beats`), multi-ID pipelined `Axi4Master32`/`Axi4Master64` BFMs (`id`, `queue_read()`, `pop_completed_read()`, `force_rready_stall`/`force_bready_stall`), and `Axi4StabilityMonitor` (`AR`+`arid`, `AW`+`len`/`size`/`burst`/`awid`, `W`, `R`+`rid`, `B`+`bid`).

### C. Driver (`<Module>_Driver`)
- Pops the next transaction from the Generator when the DUT is ready to accept a new command (e.g., not in reset and not stalling/busy).
- Assigns a unique **`seq_id = next_seq_id++`** to the transaction.
- Drives the DUT input ports (`dut-><port>`) and holds them stable across cycles whenever the documented protocol requires it (e.g., holding `rs1`, `rs2`, `funct3`, `start` while `busy == 1` in multi-cycle units).

### D. Passive Input & Output Monitors (`<Module>_InMonitor`, `<Module>_OutMonitor`) & `.trace` File
- **Strict Decoupling from Driver**: `InMonitor` and `OutMonitor` are passive pin-level observers connected **only to the DUT interface (`const V<Module>_dv* dut`)**. They must NOT access the `Driver` or `Generator` objects directly.
- **`InMonitor` (Pin-Level Input Reconstruction)**:
  - Observes `dut-><input_port>` and handshake signals on every cycle.
  - Detects when a new instruction/request is accepted on the DUT pins, assigns the sequence ID (`mon_seq_id++`), captures all input pin values (`InTx`), checks that input pins remain stable while the DUT asserts `busy`/`stall`, and forwards the transaction to the scoreboard via `checker.write_input(in_tx)`.
- **`OutMonitor` (Pin-Level Output Observation)**:
  - Observes `dut-><output_port>` and handshake completion signals on every cycle.
  - When a transaction completes on the DUT pins, captures all output pin values and cycle latency (`OutTx`) and forwards them to the scoreboard via `checker.write_output(out_tx)`.
- **Cycle-Collapsed `.trace` Logging & Strict Column Header Alignment**:
  - Record a formatted table into `verif/<Stage>/<ModuleName>/<ModuleName>.trace` showing `Cycle` (single cycle or collapsed range `start..end`), `SeqID` (`SEQ#0001`, `   IDLE `, or `  RESET `), active `InMonitor` inputs, `OutMonitor` outputs, bus activity (when applicable), and `Event & Verdict`.
  - **Cycle-Collapsed Rules (Keep Traces Concise & Scannable)**:
    1. **Collapse consecutive identical non-event cycles**: Buffer consecutive identical `RESET`, `IDLE`, or `STALL` cycles (with no new bus handshake or error) and emit them as a single range row (e.g., `0..2 | RESET | ... | DUT Reset asserted (3c)` or `11..27 | SEQ#0007 | ... | STALLED 17c (busy=1)`). Always flush any pending run before printing a new event or the footer.
    2. **Preserve all event cycles individually**: Never merge `LAUNCH`, `COMPLETE`, AXI4/bus handshake beats (`AR`, `R`, `AW`, `W`, `B`), or `FAIL`/protocol-error cycles.
    3. **No redundant `exp=...` on `PASS`**: On passing transactions, print concise status (e.g., `PASS (1c)` or `COMPLETE (19c) -> PASS`) without duplicating expected values that already match the output columns. On `FAIL`, always print full mismatch details (`FAIL [exp=0x... got=0x... lat=...c]`).
    4. **Omit noisy boilerplate columns & use `-` for unused fields**: Skip always-obvious `Rst`/`Start`/`Done`/`Valid` columns when already implied by `SeqID` and `Event & Verdict`, and display `-` for unused operands (e.g., `opB` on unary ops, `CPU WData` on `LOAD`, `CPU RData` while stalled).
  - **Strict Column Alignment**: Every column header (`   Cycle   |  SeqID   | ...`) and its separator bar (`-----------+----------+...`) MUST have the **exact same character width** as the data printed in that column:
    - Example: A 9-char `Cycle` range field `"    11..27 "` is `1 + 9 + 1 = 11` characters between `|` bars, so its header must be 11 characters (`"   Cycle   "`) and its divider 11 dashes (`"-----------"`).
    - Example: A 32-bit hex value `" 0x00000000 "` is `1 + 10 + 1 = 12` characters between `|` bars, so its header must be 12 characters (`"  rs1 (Hex) "`) and its divider 12 dashes (`"------------"`).
    - Example: A 64-bit hex value `" 0x0000000000000000 "` is `1 + 18 + 1 = 20` characters between `|` bars, so its header must be 20 characters (`"     CPU WData      "`) and its divider 20 dashes (`"--------------------"`).

### E. Checker / Scoreboard (`<Module>_Checker`)
- Implements an independent **Golden Reference Model** in C++ derived strictly from `docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `docs/RTL_Documentation.pdf`.
- Matches the `InMonitor` transaction and `OutMonitor` transaction by `seq_id`.
- Checks both the functional result and documented timing/handshake rules (e.g., expected cycle latency, `busy` deassertion on `valid`).

---

## 2. Verilator C++ Port Data Types

Run `dv_manager.py spec <ModuleName>` to see the exact C++ member names and types for every port:

| SV Port Width | Verilator Type | Standard C++ Type | Notes |
| :--- | :--- | :--- | :--- |
| `1` to `8` bits | `CData` | `uint8_t` | Mask unused upper bits when comparing outputs |
| `9` to `16` bits | `SData` | `uint16_t` | Mask with `& ((1U << width) - 1)` |
| `17` to `32` bits | `IData` | `uint32_t` | Standard 32-bit word (`uint32_t` / `int32_t`) |
| `33` to `64` bits | `QData` | `uint64_t` | Standard 64-bit doubleword (`uint64_t`) |
| `> 64` bits (e.g. `65`-bit `fp_data_t`) | `VlWide<N>` | `uint32_t[N]` | Little-endian array of 32-bit words (`[0]` = bits `31:0`, `[1]` = bits `63:32`, `[2]` = bits `64+`) |

### Packing 65-bit `fp_data_t` (`VlWide<3>`) for `ACU_Core`

In `FPU` and `ACU_Core`, `fp_data_t` is documented as:
`struct packed { logic sign; logic [10:0] exp; logic [52:0] frac; }` (65 bits total: `frac[52:0]` at bits `[52:0]`, `exp[10:0]` at bits `[63:53]`, `sign` at bit `[64]`).

```cpp
static void pack_fp_data(VlWide<3>& port, uint8_t sign, uint16_t exp, uint64_t frac) {
    uint64_t low64 = ((uint64_t)(exp & 0x7FFULL) << 53) | (frac & 0x001FFFFFFFFFFFFFULL);
    port[0] = (uint32_t)(low64 & 0xFFFFFFFFULL);
    port[1] = (uint32_t)(low64 >> 32);
    port[2] = (uint32_t)(sign & 1U);
}
```

---

## 3. Modules with SystemVerilog `axi4_if` Interfaces

Whenever a documented module (`BootROM_AXI`, `Dummy_AXI_RAM`, `AXI_Interconnect`, or `RISCV_Core`) has `axi4_if` ports, `dv_manager.py` automatically generates an internal wrapper (`<ModuleName>_dv_top.sv`) during compilation that flattens each interface port `<port>` into `<port>_<channel>` logic ports (`<port>_araddr`, `<port>_arvalid`, `<port>_rdata`, etc.). Run `dv_manager.py spec <ModuleName>` to see the full flattened list.

---

## 4. Handling Verification Failures & Report Path Formatting

### Repo-Relative File Reference Rule
In all generated files — including `<ModuleName>_dv_report.md`, `<ModuleName>.trace`, and C++ simulation summary output — **ONLY use relative paths from the top-level directory of the git repository**:
- Good: `docs/rtl_docs_db/<Stage>/<ModuleName>.json`, `docs/RTL_Documentation.pdf`, `verif/<Stage>/<ModuleName>/<ModuleName>_tb.cpp`, `verif/<Stage>/<ModuleName>/<ModuleName>.trace`
- Forbidden: Full filesystem paths (`/home/<user>/...`) or outer workspace prefixes.

### Handling Verification Failures (Strict Black-Box Rule)
If the Checker detects a mismatch on `seq_id`:
- **DO NOT** inspect `rtl/*.sv` to see how the RTL is implemented.
- Double-check your C++ reference model against `docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `docs/RTL_Documentation.pdf`.
- Log the mismatch in `<ModuleName>.trace` and `<ModuleName>_dv_report.md` with:
  1. **Sequence ID (`seq_id`) & Cycle Number**.
  2. **Input Stimulus**: Driven opcode and operand values recorded by `InMonitor`.
  3. **Expected Output (per Documentation)**: Golden model output and the documentation section that specifies it.
  4. **Actual Output (from `OutMonitor`)**: Observed DUT output and cycle latency.
