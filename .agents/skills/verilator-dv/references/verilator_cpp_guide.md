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
- Builds a queue of stimulus transactions (`std::queue<Tx>`) parameterized by a 32-bit `seed`.
- **Seed Rules**:
  - Parse `--seed <val>` in `main()` via `std::stoul(argv[++i], nullptr, 0)`.
  - If no `--seed` is supplied on the CLI, generate a fresh 32-bit non-zero seed using `std::random_device` (and `dv_manager.py run` also generates and passes `--seed 0x...` automatically when `--seed` is omitted).
  - Log the active `seed` (`0xXXXXXXXX`) in the `.trace` file header and stdout summary so any run can be reproduced identically with `dv_manager.py run <Module> --seed 0xXXXXXXXX`.
- Combines:
  1. **Directed tests** covering every documented opcode/control encoding.
  2. **Boundary & corner cases** (`0`, `-1`, `INT32_MIN`, `INT32_MAX`, divide-by-zero, overflow, NaN-boxing, etc.).
  3. **Constrained-random sequences** using `std::mt19937 rng(seed)` for deterministic reproducibility.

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
- **Cycle-by-Cycle `.trace` Logging & Strict Column Header Alignment**:
  - Record a formatted line per cycle into `verif/<Stage>/<ModuleName>/<ModuleName>.trace` showing `Cycle`, `SeqID` (`SEQ#0001`, `   IDLE `, or `  RESET `), `InMonitor` pin values, `OutMonitor` pin values, and `Cycle Event & Verdict`.
  - Every column header (` Cycle |  SeqID   | ...`) and its separator bar (`-------+----------+...`) MUST have the **exact same character width** as the data printed in that column:
    - Example: A 32-bit hex value `" 0x00000000 "` is `1 + 10 + 1 = 12` characters between `|` bars, so its header must be 12 characters (`"  rs1 (Hex) "`) and its divider must be 12 dashes (`"------------"`).
    - Example: A 64-bit hex value `" 0x0000000000000000 "` is `1 + 18 + 1 = 20` characters between `|` bars, so its header must be 20 characters (`"     CPU WData      "`) and its divider must be 20 dashes (`"--------------------"`).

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
- Forbidden: Full filesystem paths (`/home/actualgem/...`) or outer workspace prefixes (`RISCV_SoC_Project/...`).

### Handling Verification Failures (Strict Black-Box Rule)
If the Checker detects a mismatch on `seq_id`:
- **DO NOT** inspect `rtl/*.sv` to see how the RTL is implemented.
- Double-check your C++ reference model against `docs/rtl_docs_db/<Stage>/<ModuleName>.json` and `docs/RTL_Documentation.pdf`.
- Log the mismatch in `<ModuleName>.trace` and `<ModuleName>_dv_report.md` with:
  1. **Sequence ID (`seq_id`) & Cycle Number**.
  2. **Input Stimulus**: Driven opcode and operand values recorded by `InMonitor`.
  3. **Expected Output (per Documentation)**: Golden model output and the documentation section that specifies it.
  4. **Actual Output (from `OutMonitor`)**: Observed DUT output and cycle latency.
