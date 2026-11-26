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
- **Reproducible Seed**: `0x20261126` (also regression-verified with `--seed 0xCAFEBEEF`)

---

## 1. Layered Black-Box Testbench Architecture

The testbench (`verif/Execute/ACU_Core/ACU_Core_tb.cpp`) follows strict black-box RTL isolation (derived exclusively from the documentation JSONs and PDF) and implements the mandatory four-component architecture with passive pin-level monitors:

1. **`ACU_Core_Generator`**: Generates 417 sequenced operations (`SEQ#0001`–`SEQ#0417`, of which `SEQ#0415` is intentionally aborted by a mid-flight asynchronous reset test, yielding 416 completed & checked sequences) combining directed coverage of every `FPUCtrl`/`Funct3` encoding, boundary/special-value corner cases, 220 seeded constrained-random operations (`std::mt19937(seed)`), inter-instruction idle bubbles, and mid-flight async reset recovery.
2. **`ACU_Core_Driver`**: Assigns monotonically increasing `seq_id` values and drives all documented DUT input pins (`start`, `fmt`, 70-bit packed `fp_data_t` `opA`/`opB` via `VlWide<3>`, `raw_a_lo`, `rs1_int`, `FPUCtrl`, `Funct3`, `rm`, `rs2_subop`). For multi-cycle operations, pulses `start = 1` for 1 cycle on launch and holds all operand/control pins stable until `done == 1` (matching `FPU` `LAUNCH -> BUSY` protocol).
3. **Passive `ACU_Core_InMonitor` & `ACU_Core_OutMonitor`**: Connected **only to `const VACU_Core_dv* dut`** with zero coupling to the Driver or Generator.
   - `ACU_Core_InMonitor` detects transaction launches on `dut->start`, verifies operand/control pin stability across all in-flight cycles, handles asynchronous `dut->reset`, and publishes reconstructed `ACU_Core_InTx` transactions to the Checker.
   - `ACU_Core_OutMonitor` samples `dut->result`, `dut->fflags`, and `dut->done`, detects completion, flags spurious `done` while idle or non-zero outputs during reset, and logs every cycle in aligned tabular format to `verif/Execute/ACU_Core/ACU_Core.trace`.
4. **`ACU_Core_Checker`**: Implements an independent C++ golden reference model strictly matching `docs/rtl_docs_db/Execute/ACU_Core.json`, `LZC_64.json`, and `FPU_Rounding_Unit.json`, checking 64-bit `result`, 5-bit `fflags` (`{NV, DZ, OF, UF, NX}`), and exact cycle latency (`1c` combinational fast path, `4c` / 3 clock edges for `FCMP`/`FCVT.*`/special `FADD`/`FSUB`, and `5c` / 4 clock edges for normal `FADD`/`FSUB`). Also runs an informational IEEE-754 / RV32FD architectural compliance cross-check.

---

## 2. Reproducible Simulation Results

| Run | Seed | Total Cycles | Sequences Verified | Spec Model PASS | Spec Model FAIL | Protocol Fails | Trace Determinism |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| Canonical Regression (`--trace`) | `0x20261126` | 1,242 | 416 | **416** | **0** | **0** | Verified identical SHA-256 across back-to-back runs |
| Alternate Seed Stress | `0xCAFEBEEF` | 1,253 | 416 | **416** | **0** | **0** | Clean exit code `0` |

Reproduce the canonical trace and waveform with:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run ACU_Core --seed 0x20261126 --trace
```

---

## 3. Verification Coverage Summary (Seed `0x20261126`)

| Operation (`FPUCtrl` / `Funct3`) | Execution Path | Verified Latency | Directed + Random Count | Spec Status |
| :--- | :--- | :---: | :---: | :---: |
| `FSGNJ` (`0x04` / `0`) | Combinational Fast Path | `1c` (0 edges) | 16 | **16 / 16 PASS** |
| `FSGNJN` (`0x04` / `1`) | Combinational Fast Path | `1c` (0 edges) | 17 | **17 / 17 PASS** |
| `FSGNJX` (`0x04` / `2`) | Combinational Fast Path | `1c` (0 edges) | 10 | **10 / 10 PASS** |
| `FMIN` (`0x05` / `0`) | Combinational Fast Path | `1c` (0 edges) | 28 | **28 / 28 PASS** |
| `FMAX` (`0x05` / `1`) | Combinational Fast Path | `1c` (0 edges) | 33 | **33 / 33 PASS** |
| `FMV.X.W` (`0x1C` / `0`, `fmt=0/1`) | Combinational Fast Path | `1c` (0 edges) | 23 | **23 / 23 PASS** |
| `FCLASS` (`0x1C` / `1`, all 10 bits) | Combinational Fast Path | `1c` (0 edges) | 23 | **23 / 23 PASS** |
| `FMV.W.X` (`0x1E` / `*`, NaN-boxing) | Combinational Fast Path | `1c` (0 edges) | 24 | **24 / 24 PASS** |
| `FLE` (`0x14` / `0`) | Multi-Cycle FSM (`IDLE->ALIGN->EXEC->IDLE`) | `4c` (3 edges) | 22 | **22 / 22 PASS** |
| `FLT` (`0x14` / `1`) | Multi-Cycle FSM (`IDLE->ALIGN->EXEC->IDLE`) | `4c` (3 edges) | 21 | **21 / 21 PASS** |
| `FEQ` (`0x14` / `2`) | Multi-Cycle FSM (`IDLE->ALIGN->EXEC->IDLE`) | `4c` (3 edges) | 24 | **24 / 24 PASS** |
| `FCVT.F2I` (`0x18` / `*`) | Multi-Cycle FSM (`IDLE->ALIGN->EXEC->IDLE`) | `4c` (3 edges) | 45 | **45 / 45 PASS** |
| `FCVT.I2F` (`0x1A` / `*`) | Multi-Cycle FSM (`IDLE->ALIGN->EXEC->IDLE`) | `4c` (3 edges) | 36 | **36 / 36 PASS** |
| `FADD` (`0x00` / `*`, special & normal) | Multi-Cycle FSM (early-done & `ROUND->PACK`) | `4c` (3e) / `5c` (4e) | 57 | **57 / 57 PASS** |
| `FSUB` (`0x01` / `*`, special & normal) | Multi-Cycle FSM (early-done & `ROUND->PACK`) | `4c` (3e) / `5c` (4e) | 37 | **37 / 37 PASS** |
| **Mid-Flight Async Reset Recovery** | `SEQ#0415` aborted in `ALIGN` -> `reset=1` -> `SEQ#0416` (`FADD`) & `SEQ#0417` (`FCLASS`) | Clean reset & recovery | Included above | **PASS** |
| **Total Verified** | **All 9 `FPUCtrl` Groups (15 Sub-Ops)** | **`1c` / `4c` / `5c`** | **416** | **416 / 416 PASS (0 FAIL)** |

### Key Corner Cases Explicitly Verified
- **Sign & Special Encodings**: All 4 sign combinations for `FSGNJ*`, all 10 one-hot `FCLASS` classes (`0x001` through `0x200`, including positive/negative sNaN and qNaN), `FMV.X.W` double (`fmt=1`) vs. sign-extended single (`fmt=0`), `FMV.W.X` `0xFFFFFFFF_xxxxxxxx` NaN-boxing.
- **Comparisons (`FEQ`/`FLT`/`FLE`)**: `+0.0 == -0.0`, negative ordering, `±Inf`, single/double `qNaN`/`sNaN` returning `0` with `NV` asserted on `FLT`/`FLE`.
- **Conversions (`FCVT.I2F`/`FCVT.F2I`)**: `0`, `±1`, `INT32_MAX` (`0x7FFFFFFF`), `INT32_MIN` (`0x80000000`), fractional magnitudes (`exp_unbias < 0`), exact boundary (`2147483647.0`, `-2147483648.0`), saturation on overflow (`+2^31`, `±1e20`, `±Inf`, `qNaN`, `sNaN`) with `NV`.
- **Arithmetic (`FADD`/`FSUB`)**: Special cases (`NaN`, `Inf ± Inf`, `Inf - Inf` -> canonical `qNaN` + `NV` in `4c`), exact cancellation (`!lzc_valid`), RNE tie-to-even (`LSB=0` down at `SEQ#0179`, `LSB=1` up at `SEQ#0180`), rounding carry-out renormalization (`2 - ulp + half-ulp`), large LZC shifts (`LZC=50`), large exponent deltas (`exp_diff = 55, 60`), overflow (`DBL_MAX + DBL_MAX` at `SEQ#0187` and rounding-induced overflow `exp 2046 -> 2047` at `SEQ#0189` setting `OF|NX`), underflow (`SEQ#0190` setting `UF|NX`), and unused sink inputs (`rm`, `rs2_subop`, `raw_a_lo`).

---

## 4. Black-Box DV Findings & Observations

### A. Specification Conformance (`docs/rtl_docs_db/Execute/ACU_Core.json`)
- **No RTL bugs or specification discrepancies found against `ACU_Core.json`, `LZC_64.json`, or `FPU_Rounding_Unit.json`.** All 416 sequences across seed `0x20261126` (and all 416 across seed `0xCAFEBEEF`) matched the documented 64-bit `result`, 5-bit `fflags`, FSM state latencies, and asynchronous reset behavior with zero failures.

### B. DV Harness Issues Resolved in `.agents/skills/verilator-dv/scripts/dv_manager.py`
Two harness issues were identified and resolved in `.agents/skills/verilator-dv/scripts/dv_manager.py` (without inspecting any `.sv` files):
1. **SystemVerilog Package Resolution (`fp_pkg`)**: `resolve_sv_sources()` previously passed only module/interface source files listed in `docs/rtl_docs_db/`, causing Verilator to fail with `Import package not found: 'fp_pkg'`. Updated `resolve_sv_sources()` to prepend `rtl/**/*_pkg.sv` package files before module sources.
2. **Stale Hardcoded `fp_data_t` Width**: `eval_width_bits()` previously hardcoded `65` bits for `fp_data_t`, contradicting the updated 70-bit struct definition in `docs/rtl_docs_db/Execute/ACU_Core.json`. Removed the hardcoded override so `dv_manager.py spec` and `scaffold` compute the exact 70-bit width dynamically from `custom_types`.

### C. Informational IEEE-754 / RISC-V RV32FD Architectural Compliance Notes
While `ACU_Core` conforms 100% to its documented RTL behavior in `docs/rtl_docs_db/Execute/ACU_Core.json`, the parallel IEEE-754 / RV32FD cross-check logged 41 expected architectural simplifications in the current `ACU_Core` revision (recorded here for future full RV32FD compliance work):

| Category | Example `SeqID` (Seed `0x20261126`) | Documented & Observed `ACU_Core` Behavior | Full IEEE-754 / RISC-V RV32FD Behavior |
| :--- | :--- | :--- | :--- |
| **Alignment Sticky-Bit Truncation** | `SEQ#0182` (`1.0 + (2^-53 + 2^-60)`) | 55-bit right shift `{frac, 2'b00} >> shift_amt` drops bits shifted past bit 0 (`result = 0x3FF0000000000000`, `NX=1`). | Sticky bit preserved from shifted-out bits breaks tie upward (`0x3FF0000000000001`, `NX=1`); also raises `NX` for shifts `>= 55`. |
| **`FCVT.F2I` on `-2^31` (`INT32_MIN`)** | `SEQ#0141` (`opA = 0xC1E0000000000000`) | Saturates with `NV=1` (`0xFFFFFFFF80000000`, `fflags=10000`) due to `exp_unbias > 30` check. | `-2147483648.0` is exactly representable in signed 32-bit int (`fflags=00000`). |
| **`FMIN`/`FMAX` Signed Zeros & `sNaN`** | `SEQ#0026`, `SEQ#0041`, `SEQ#0031`, `SEQ#0046` | Selects via `a_lt_b` (`FMIN(-0.0, +0.0) = +0.0`, `FMAX(-0.0, +0.0) = -0.0`) and fast-path `fflags = 00000` on `sNaN`. | RISC-V mandates `FMIN(-0.0, +0.0) = -0.0`, `FMAX(-0.0, +0.0) = +0.0`, and `NV=1` on `sNaN`. |
| **`FEQ` with `sNaN`** | `SEQ#0110` (`FEQ(sNaN, 1.5)`) | Returns `0` with `fflags = 00000` (`NV` only set on `FLT`/`FLE`). | IEEE-754 / RISC-V raises `NV=1` for `FEQ` on signaling NaN. |
| **`FADD`/`FSUB` with `qNaN`** | `SEQ#0150` (`FADD(qNaN, 1.0)`) | Returns canonical `qNaN` with `NV=1`. | IEEE-754 raises `NV=1` only on `sNaN` or `Inf - Inf`, not quiet NaN. |
| **Exact Cancellation Sign** | `SEQ#0171` (`+1.5 + -1.5`) | Returns `{algn_sign, 63'd0} = -0.0` (`0x8000000000000000`) when `a_mag_gt_b == 0`. | IEEE-754 RNE returns `+0.0` for exact cancellation of opposite-sign operands. |
| **Subnormal Flush-to-Zero** | `SEQ#0190` (`0x0018000000000000 - 0x0010000000000000`) | Flushes `round_exp_out <= 0` to `±0.0` with `UF|NX` (`00011`); `exp=0` inputs are not rebiased as subnormals. | IEEE-754 gradual underflow produces subnormal significands when representable. |
| **Static `rm` / `rs2_subop` / `raw_a_lo`** | Documented port sinks | Currently tied to internal unused sinks (fixed RNE rounding, signed-only `FCVT`, `opA`-packed `FMV.X.W`). | Future RV32FD support for dynamic rounding modes (`rm`), unsigned `FCVT.WU`/`FCVT.D.WU`, and unboxed `raw_a_lo` `FMV.X.W`. |
