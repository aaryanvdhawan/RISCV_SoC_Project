# Black-Box Design Verification Report: `ACU_Core`

- **Target Module**: `ACU_Core` (with instantiated submodules `LZC_64` and `FPU_Rounding_Unit`, and package `fp_pkg`)
- **Stage / Category**: `Execute`
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/ACU_Core.json`
  - `docs/rtl_docs_db/Execute/LZC_64.json`
  - `docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json`
  - `docs/rtl_docs_db/Execute/FPU.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Execute/ACU_Core/ACU_Core_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Execute/ACU_Core/ACU_Core.trace`
- **Reproducible Seed**: `0x20261126` (`539365670`)

---

## 1. Layered Black-Box Testbench Architecture

The testbench (`verif/Execute/ACU_Core/ACU_Core_tb.cpp`) follows strict black-box RTL isolation (updated exclusively from the documentation JSONs and PDF) and implements the four-component architecture with passive pin-level monitors:

1. **`ACU_Core_Generator`**: Generates 457 sequenced operations (`SEQ#0001`–`SEQ#0457`, of which `SEQ#0455` is intentionally aborted in `EXEC` by a mid-flight asynchronous reset test, yielding 456 completed & verified sequences) combining directed coverage of every `FPUCtrl`/`Funct3` encoding, IEEE-754 boundary/special-value corner cases (including both `exp=0` and `fp_pkg` `exp=1` subnormal encodings), 220 seeded constrained-random operations (`std::mt19937(seed)`), inter-instruction idle bubbles, and mid-flight async reset recovery.
2. **`ACU_Core_Driver`**: Assigns monotonically increasing `seq_id` values and drives all documented DUT input pins (`start`, `fmt`, 70-bit packed `fp_data_t` `opA`/`opB` via `VlWide<3>`, `raw_a_lo`, `rs1_int`, `FPUCtrl`, `Funct3`, `rm`, `rs2_subop`). For multi-cycle operations, pulses `start = 1` for 1 cycle on launch and holds all operand/control pins stable until `done == 1` (matching the `FPU` `LAUNCH -> BUSY` protocol).
3. **Passive `ACU_Core_InMonitor` & `ACU_Core_OutMonitor`**: Connected **only to `const VACU_Core_dv* dut`** with zero coupling to the Driver or Generator.
   - `ACU_Core_InMonitor` detects transaction launches on `dut->start`, verifies operand/control pin stability across all in-flight cycles, handles asynchronous `dut->reset`, and publishes reconstructed `ACU_Core_InTx` transactions to the Checker.
   - `ACU_Core_OutMonitor` samples `dut->result`, `dut->fflags`, and `dut->done`, detects completion, flags spurious `done` while idle or non-zero outputs during reset, and logs every cycle in aligned tabular format to `verif/Execute/ACU_Core/ACU_Core.trace`.
4. **`ACU_Core_Checker`**: Implements an independent C++ golden reference model strictly matching the updated `docs/rtl_docs_db/Execute/ACU_Core.json`, `LZC_64.json`, and `FPU_Rounding_Unit.json`, verifying 64-bit `result`, 5-bit `fflags` (`{NV, DZ, OF, UF, NX}`), and exact optimized cycle latencies (`1c` combinational fast path, `2c` / 1 clock edge registered `IDLE` path for `FCVT.*`, and `4c` / 3 clock edges for normal `FADD`/`FSUB` through `IDLE -> EXEC -> ROUND -> IDLE`).

---

## 2. Reproducible Simulation Results (Optimized + IEEE-754 Revision)

| Run | Seed | Total Cycles | Sequences Verified | Spec Model PASS | Spec Model FAIL | Protocol Fails | Latency Reduction vs. Prior Baseline |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| Canonical Regression (`--trace`) | `0x20261126` | **831** | **456** | **456** | **0** | **0** | **−33.1% cycles** (831c for 456 ops vs. 1,242c for 416 ops) |

Reproduce the canonical trace and waveform with:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run ACU_Core --seed 0x20261126 --trace
```

---

## 3. Verification Coverage Summary (Seed `0x20261126`)

| Operation (`FPUCtrl` / `Funct3`) | Execution Path | Verified Latency (Prev → New) | Directed + Random Count | Spec Status |
| :--- | :--- | :---: | :---: | :---: |
| `FSGNJ` (`0x04` / `0`) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 17 | **17 / 17 PASS** |
| `FSGNJN` (`0x04` / `1`) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 18 | **18 / 18 PASS** |
| `FSGNJX` (`0x04` / `2`) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 11 | **11 / 11 PASS** |
| `FMIN` (`0x05` / `0`) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 32 | **32 / 32 PASS** |
| `FMAX` (`0x05` / `1`) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 37 | **37 / 37 PASS** |
| `FMV.X.W` (`0x1C` / `0`, `fmt=0/1`) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 24 | **24 / 24 PASS** |
| `FCLASS` (`0x1C` / `1`, all 10 bits) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 24 | **24 / 24 PASS** |
| `FMV.W.X` (`0x1E` / `*`, NaN-boxing) | Combinational Fast Path | `1c` → **`1c`** (0 edges) | 24 | **24 / 24 PASS** |
| `FLE` (`0x14` / `0`) | Combinational Fast Path | `4c` → **`1c`** (0 edges) | 25 | **25 / 25 PASS** |
| `FLT` (`0x14` / `1`) | Combinational Fast Path | `4c` → **`1c`** (0 edges) | 24 | **24 / 24 PASS** |
| `FEQ` (`0x14` / `2`) | Combinational Fast Path | `4c` → **`1c`** (0 edges) | 27 | **27 / 27 PASS** |
| `FCVT.F2I` (`0x18` / `*`) | Registered `IDLE` Path | `4c` → **`2c`** (1 edge) | 48 | **48 / 48 PASS** |
| `FCVT.I2F` (`0x1A` / `*`) | Registered `IDLE` Path (Shared `LZC_64`) | `4c` → **`2c`** (1 edge) | 36 | **36 / 36 PASS** |
| `FADD` (`0x00` / `*`, special & normal) | Fast Path (NaN/Inf) & 3-State FSM (`IDLE->EXEC->ROUND->IDLE`) | `4c`/`5c` → **`1c`** (0e) / **`4c`** (3e) | 65 | **65 / 65 PASS** |
| `FSUB` (`0x01` / `*`, special & normal) | Fast Path (NaN/Inf) & 3-State FSM (`IDLE->EXEC->ROUND->IDLE`) | `4c`/`5c` → **`1c`** (0e) / **`4c`** (3e) | 44 | **44 / 44 PASS** |
| **Mid-Flight Async Reset Recovery** | `SEQ#0455` (`FADD`) aborted after launch into `EXEC` (`Cycle 823` → `RESET` `824–825`) → `SEQ#0456` (`FADD`, `4c`) & `SEQ#0457` (`FCLASS`, `1c`) | Clean reset & recovery | Included above | **PASS** |
| **Total Verified** | **All 9 `FPUCtrl` Groups (15 Sub-Ops)** | **`1c` / `2c` / `4c`** | **456** | **456 / 456 PASS (0 FAIL)** |

### Key Corner Cases Explicitly Verified in `ACU_Core.trace`
- **Sign, Move & Classify (`1c`)**: All sign pairs for `FSGNJ*`, all 10 one-hot `FCLASS` bits (`0x001`–`0x200`) including both raw `exp=0` (`SEQ#0070`) and `fp_pkg`-style `exp=1` (`SEQ#0071`) subnormals, `FMV.X.W` double (`fmt=1`) vs. sign-extended single (`fmt=0`), and `FMV.W.X` `0xFFFFFFFF_xxxxxxxx` NaN-boxing.
- **Min/Max & Comparisons (`1c`)**: `FMIN(±0.0, ∓0.0) = -0.0` (`SEQ#0029`, `SEQ#0030`), `FMAX(±0.0, ∓0.0) = +0.0` (`SEQ#0048`, `SEQ#0049`), `FMIN`/`FMAX` `NV=1` on `sNaN` (`SEQ#0037`, `SEQ#0038`, `SEQ#0056`, `SEQ#0057`), `FEQ` `NV=0` on `qNaN` (`SEQ#0129`, `SEQ#0130`) vs. `NV=1` on `sNaN` (`SEQ#0131`, `SEQ#0132`), and `FLT`/`FLE` `NV=1` on any NaN.
- **Conversions (`2c`)**: `FCVT.I2F` (`0`, `±1`, `INT32_MAX`, `INT32_MIN`) using shared `LZC_64`; `FCVT.F2I` exact `INT32_MIN` `-2^31` without `NV` (`SEQ#0165`: `0xC1E0000000000000` → `0xFFFFFFFF80000000`, `fflags=00000`), fractional zero-truncation, and saturation with `NV=1` on overflow/Inf/NaN (`SEQ#0174`).
- **Arithmetic (`1c` special / `4c` normal)**:
  - **Special cases (`1c`)**: `qNaN` returns canonical `qNaN` with `NV=0` (`SEQ#0175`, `SEQ#0176`), `sNaN` raises `NV=1` (`SEQ#0177`, `SEQ#0178`), `Inf - Inf` raises `NV=1`, and finite ± `Inf` returns signed `Inf` with `fflags=00000`.
  - **Cancellation & signed zeros (`4c`)**: Exact cancellation `+1.5 - +1.5 = +0.0` (`SEQ#0198`), `+0.0 + -0.0 = +0.0` (`SEQ#0204`), `-0.0 + +0.0 = +0.0` (`SEQ#0205`), and `-0.0 + -0.0 = -0.0`.
  - **RNE rounding & alignment sticky bit (`4c`)**: Tie-to-even (`LSB=0` down at `SEQ#0212`, `LSB=1` up at `SEQ#0213`), sticky-after-shift tie break `1.0 + (2^-53 + 2^-60)` → `0x3FF0000000000001` with `NX=1` (`SEQ#0215`), large-shift sticky `1.0 + 2^-60` → `NX=1` (`SEQ#0216`), and effective-subtraction sticky tie break (`SEQ#0220` → `0x3FEFFFFFFFFFFFFF`, `NX=1`).
  - **Overflow & gradual underflow (`4c`)**: `DBL_MAX + DBL_MAX` (`SEQ#0223`) and rounding-induced overflow (`SEQ#0225`) setting `OF|NX` (`00101`); exact gradual underflow `0x0018000000000000 - 0x0010000000000000 = 0x0008000000000000` with `fflags=00000` (`SEQ#0226`); and max subnormal carry-to-min-normal `0x000FFFFFFFFFFFFF + 0x0000000000000001 = 0x0010000000000000` with `fflags=00000` (`SEQ#0232`).

---

## 4. Black-Box DV Findings & Compliance Status

### A. Specification Conformance (`docs/rtl_docs_db/Execute/ACU_Core.json`)
- **Zero RTL bugs or specification discrepancies found.** All 456 completed sequences across seed `0x20261126` matched the updated 64-bit `result`, 5-bit `fflags`, optimized FSM cycle latencies (`1c`/`2c`/`4c`), and asynchronous reset recovery behavior with `0` failures and `0` protocol errors.

### B. IEEE-754 / RISC-V RV32FD Double-Precision Compliance Resolution
All double-precision RNE architectural divergences logged in the previous baseline (41 prior diffs) have been resolved and verified in `ACU_Core.trace`:

| Category | Verified `SeqID` (Seed `0x20261126`) | Verified Behavior | Status |
| :--- | :--- | :--- | :---: |
| **Alignment Sticky-Bit Preservation** | `SEQ#0215`, `SEQ#0216`, `SEQ#0220` | 56-bit `{frac, 3'b000}` alignment preserves sticky bits for all shift amounts (including `>= 56`), breaking RNE ties and raising `NX=1`. | **RESOLVED** |
| **`FCVT.F2I` on `-2^31` (`INT32_MIN`)** | `SEQ#0165` | Returns `0xFFFFFFFF80000000` with `fflags = 00000` (`NV=0`). | **RESOLVED** |
| **`FMIN`/`FMAX` Signed Zeros & `sNaN`** | `SEQ#0029`, `SEQ#0030`, `SEQ#0037`, `SEQ#0048`, `SEQ#0056` | Enforces `FMIN(-0.0, +0.0) = -0.0`, `FMAX(-0.0, +0.0) = +0.0`, and raises `NV=1` on `sNaN` in `1c`. | **RESOLVED** |
| **`FEQ` with `sNaN` vs. `qNaN`** | `SEQ#0129`–`SEQ#0132` | Returns `0` with `NV=1` on `sNaN` and `NV=0` on `qNaN` in `1c`. | **RESOLVED** |
| **`FADD`/`FSUB` with `qNaN` vs. `sNaN`** | `SEQ#0175`–`SEQ#0178` | Returns canonical `qNaN` with `NV=0` on `qNaN` and `NV=1` on `sNaN` in `1c`. | **RESOLVED** |
| **Exact Cancellation & Signed Zero** | `SEQ#0198`, `SEQ#0204`, `SEQ#0205` | Returns `+0.0` on exact cancellation and opposite-sign zero addition, `-0.0` only when both effective operands are `-0.0`. | **RESOLVED** |
| **Gradual Underflow & `FCLASS` Subnormals** | `SEQ#0070`, `SEQ#0071`, `SEQ#0226`, `SEQ#0232` | Preserves subnormal outputs (no flush-to-zero), handles subnormal-to-normal carry with tininess-after-rounding, and classifies both `exp=0` and `exp=1` subnormals via `opA.is_sub`. | **RESOLVED** |

### C. Remaining Reserved Ports (Future Full RV32FD Expansion)
- `rm`, `rs2_subop`, and `raw_a_lo` remain tied to documented unused sinks in this revision (fixed RNE rounding, signed-only `FCVT`, `opA`-packed `FMV.X.W`, and double-precision arithmetic).
