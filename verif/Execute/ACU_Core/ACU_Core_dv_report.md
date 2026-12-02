# Black-Box Design Verification Report: `ACU_Core`

- **Target Module**: `ACU_Core` (with instantiated submodules `LZC_64` and `FPU_Rounding_Unit`, and package `fp_pkg`)
- **Stage / Category**: `Execute`
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/ACU_Core.json`
  - `docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json`
  - `docs/rtl_docs_db/Execute/FPU.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Execute/ACU_Core/ACU_Core_tb.cpp`
- **Cycle-Collapsed Trace Log**: `verif/Execute/ACU_Core/ACU_Core.trace`
- **Representative Trace Seed**: `0x90B4EB97` (`2427775895`)

---

## 1. Layered Black-Box Testbench Architecture

The testbench (`verif/Execute/ACU_Core/ACU_Core_tb.cpp`) enforces strict black-box RTL isolation (derived exclusively from `docs/rtl_docs_db/Execute/ACU_Core.json`, `docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json`, `docs/rtl_docs_db/Execute/FPU.json`, and `docs/RTL_Documentation.pdf`) and implements the mandatory four-component architecture with passive pin-level monitoring:

1. **`ACU_Core_Generator`**: Generates 1,780 sequenced operations per seed (`SEQ#0001`–`SEQ#1780`, of which 1 `FADD.D` is intentionally aborted in-flight by the asynchronous reset recovery test, yielding **1,779 verified sequences** per seed), combining full directed + corner-case coverage of both Single (`fmt=0`, NaN-boxed) and Double (`fmt=1`) precision across all 5 IEEE-754 rounding modes (`RNE`, `RTZ`, `RDN`, `RUP`, `RMM`), 420 seeded constrained-random operations (`std::mt19937(seed)`), inter-op idle bubbles, and mid-flight async reset recovery.
2. **`ACU_Core_Driver`**: Assigns monotonically increasing `seq_id` values and drives all documented DUT input pins (`start`, `fmt`, 70-bit packed `fp_data_t` `opA`/`opB` via `VlWide<3>`, `raw_a_lo`, `rs1_int`, `FPUCtrl`, `Funct3`, `rm`, `rs2_subop`), pulsing `start=1` for 1 cycle on launch and holding operands/controls stable until `done=1`.
3. **Passive `ACU_Core_InMonitor` & `ACU_Core_OutMonitor`**: Connected **only to `const VACU_Core_dv* dut`** with zero coupling to the Driver or Generator. Verifies input pin stability while in flight, checks clean reset/idle behavior, and logs cycle-collapsed aligned activity to `verif/Execute/ACU_Core/ACU_Core.trace`.
4. **`ACU_Core_Checker`**: Implements an independent C++ golden reference model (including a dual-precision 5-mode `FPU_Rounding_Unit` model, `rm`-aware overflow saturation, gradual underflow with tininess after rounding, and round-before-range-check integer conversion) checking 64-bit `result`, 5-bit `fflags` (`{NV, DZ, OF, UF, NX}`), and exact cycle latencies for the 6-state (`IDLE`, `ALIGN`, `EXEC`, `LZC`, `SHIFT`, `ROUND`) FSM:
   - `1c` (0 clock edges): combinational fast-path ops (`FSGNJ*`, `FMV.X.W`/`FCLASS`, `FMV.W.X`, and `FADD`/`FSUB` NaN/Inf special cases)
   - `2c` (1 clock edge in `IDLE`): `FMIN`/`FMAX`, `FEQ`/`FLT`/`FLE`, non-subnormal `FCVT.D.S`, and `FCVT.S.D` NaN/Inf/Zero special cases
   - `3c` (2 clock edges): subnormal `FCVT.D.S` (`IDLE -> SHIFT -> IDLE`) and finite `FCVT.S.D` (`IDLE -> ROUND -> IDLE`)
   - `4c` (3 clock edges): `FCVT.S/D.W(U)` (`IDLE -> SHIFT -> ROUND -> IDLE`) and `FCVT.W(U).S/D` (`IDLE -> ALIGN -> ROUND -> IDLE`)
   - `7c` (6 clock edges: `IDLE -> ALIGN -> EXEC -> LZC -> SHIFT -> ROUND -> IDLE`): normal finite `FADD.S/D` and `FSUB.S/D`

---

## 2. Reproducible Multi-Seed Regression Results

| Run | Seeds | Seeds Passed | Total Cycles (Rep. Seed) | Sequences Verified | Passed | Failed | Protocol Fails |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 10-Seed Parallel Regression (`--num-seeds 10 --vcd-on-fail`) | `0x90B4EB97`, `0x5011D794`, `0x308EC30A`, `0xC6217589`, `0x54F0B866`, `0x46D6A4B6`, `0xAB811935`, `0xC4ABD301`, `0x85C56562`, `0xBF1AA6E0` | **10 / 10** | **6,483** (`0x90B4EB97`) | **17,790** (1,779 / seed) | **17,790** | **0** | **0** |

Reproduce the representative trace or run a 10-seed regression with:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run ACU_Core --seed 0x90B4EB97 --trace
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run ACU_Core --num-seeds 10 --vcd-on-fail
```

---

## 3. Verification Coverage Summary

| Operation Family (`FPUCtrl`) | Sub-Operations Verified (`Single` / `Double`) | Execution Path & Latency | Status |
| :--- | :--- | :---: | :---: |
| `FSGNJ*` (`0x04`) | `FSGNJ.S/D`, `FSGNJN.S/D`, `FSGNJX.S/D` | Combinational Fast Path (`1c`) | **PASS** |
| `FMIN`/`FMAX` (`0x05`) | `FMIN.S/D`, `FMAX.S/D` | Registered `IDLE` (`2c`) | **PASS** |
| `FCMP` (`0x14`) | `FLE.S/D`, `FLT.S/D`, `FEQ.S/D` | Registered `IDLE` (`2c`) | **PASS** |
| `FMV.X.W` & `FCLASS` (`0x1C`) | `FMV.X.W`, `FCLASS.S/D` | Combinational Fast Path (`1c`) | **PASS** |
| `FMV.W.X` (`0x1E`) | `FMV.W.X` (NaN-boxing `0xFFFFFFFF_xxxxxxxx`) | Combinational Fast Path (`1c`) | **PASS** |
| `FCVT.S.D` / `FCVT.D.S` (`0x08`) | `FCVT.D.S` (non-subnormal `2c`, subnormal `3c`), `FCVT.S.D` (special `2c`, finite `3c`) | `IDLE` (`2c`) / `IDLE -> SHIFT/ROUND -> IDLE` (`3c`) | **PASS** |
| `FCVT.S/D.W(U)` (`0x1A`) | `FCVT.S.W`, `FCVT.S.WU`, `FCVT.D.W`, `FCVT.D.WU` | `IDLE -> SHIFT -> ROUND -> IDLE` (`4c`) | **PASS** |
| `FCVT.W(U).S/D` (`0x18`) | `FCVT.W.S`, `FCVT.WU.S`, `FCVT.W.D`, `FCVT.WU.D` | `IDLE -> ALIGN -> ROUND -> IDLE` (`4c`) | **PASS** |
| `FADD.S/D` (`0x00`) | `FADD.S`, `FADD.D` — special (`1c`) & normal (`7c`) | Fast Path (`1c`) / 6-State FSM (`7c`) | **PASS** |
| `FSUB.S/D` (`0x01`) | `FSUB.S`, `FSUB.D` — special (`1c`) & normal (`7c`) | Fast Path (`1c`) / 6-State FSM (`7c`) | **PASS** |
| **Mid-Flight Async Reset** | Aborted `FADD.D` in `ALIGN` → 2c `RESET` → `FADD.S` (`7c`) & `FCLASS.D` (`1c`) | Clean reset & recovery | **PASS** |
| **Total Verified (10 Seeds)** | **All 10 `FPUCtrl` Groups (34 RV32F/RV32D Operations)** | **`1c` / `2c` / `3c` / `4c` / `7c`** | **17,790 / 17,790 PASS** |

### Key Corner Cases Verified Across Single (`fmt=0`) & Double (`fmt=1`) and All 5 Rounding Modes (`RNE`, `RTZ`, `RDN`, `RUP`, `RMM`)
- **Single Precision NaN-Boxing**: All Single (`fmt=0`) floating-point outputs verified to carry `0xFFFFFFFF` in bits `[63:32]`, including canonical Single qNaN (`0xFFFFFFFF7FC00000`), `+/-Inf`, `+/-0.0`, subnormals, and `FMV.W.X`.
- **`FMV.X.W` Raw Bypass**: Verified `FMV.X.W` sign-extends `raw_a_lo` (`{{32{raw_a_lo[31]}}, raw_a_lo}`) for both MSB=0 and MSB=1 even when `opA` holds a distinct canonical qNaN (bypassing NaN-boxing validation).
- **Registered `FMIN`/`FMAX` & `FCMP` (`2c` `IDLE` registered)**: Verified `-0.0 < +0.0` ordering, NaN propagation and `sNaN` `NV` signaling, `FLE`/`FLT` `NV` on any NaN vs. `FEQ` `NV` on `sNaN` only, and exact 2-cycle completion latency.
- **5-Mode `FADD.S/D` & `FSUB.S/D` (`7c` 6-State FSM `IDLE -> ALIGN -> EXEC -> LZC -> SHIFT -> ROUND -> IDLE`)**:
  - Tie-to-even (`RNE`), tie-away (`RMM`), and directed (`RTZ`, `RDN`, `RUP`) rounding on both positive and negative results, alignment sticky-bit preservation (shifts `>= 56` for Double and `>= 30` for Single), and mantissa carry-out renormalization.
  - Signed-zero & exact cancellation rules: `x - x` and `+0.0 + -0.0` yield `-0.0` under `RDN` and `+0.0` under `RNE`/`RTZ`/`RUP`/`RMM`, while `-0.0 + -0.0` yields `-0.0` in all 5 modes.
  - `rm`-aware overflow saturation: `+/-Inf` under `RNE`/`RMM`, `+/-MAX_FINITE` under `RTZ`, `+MAX_FINITE`/`-Inf` under `RDN`, and `+Inf`/`-MAX_FINITE` under `RUP`, always raising `OF|NX` (`00101`).
  - Gradual underflow, subnormal arithmetic (both `exp=0` and `fp_pkg` `exp=1`/`897` encodings), and subnormal-to-minimum-normal carry with tininess detected after rounding (`UF=0`).
- **`FCVT.S.D` & `FCVT.D.S`**:
  - `FCVT.D.S` (`2c` non-subnormal, `3c` subnormal `IDLE -> SHIFT -> IDLE`): Exact promotion of Single subnormals (`exp=0` and `exp=897`) to Double normals via `norm_lzc` and `SHIFT`, plus `±0`, `±Inf`, `qNaN`, and `sNaN` (`NV=1`).
  - `FCVT.S.D` (`2c` special NaN/Inf/Zero, `3c` finite `IDLE -> ROUND -> IDLE`): All 5 rounding modes on tie boundaries, `rm`-aware overflow (`> FLT_MAX` and rounding-induced overflow), Double-to-Single subnormal right-shift with sticky preservation, tininess-after-rounding boundary (`0x380FFFFFF0000000` promoting to `2^-126` with `UF=0, NX=1` in `RNE`/`RUP`/`RMM` vs. staying max Single subnormal with `UF=1, NX=1` in `RTZ`/`RDN`), and deep underflow (`2^-255`).
- **`FCVT.S/D.W` & `FCVT.S/D.WU` (`4c` `IDLE -> SHIFT -> ROUND -> IDLE`)**: Signed and unsigned 32-bit integer conversions for both Double (exact, `NX=0`) and Single (5-mode rounded with `NX=1` for values exceeding 24-bit precision such as `2^24+1`, `2^24+3`, `INT32_MAX`, `UINT32_MAX`).
- **`FCVT.W(U).S/D` (`4c` `IDLE -> ALIGN -> ROUND -> IDLE`, Round Before Range Check)**: Verified all 5 rounding modes across signed (`[-2^31, 2^31-1]`) and unsigned (`[0, 2^32-1]`) boundaries (e.g., `+2147483647.25`, `-2147483648.5`, `-0.25`, `-0.5`, `+4294967295.25`), verifying `NV=1, NX=0` on saturation/NaN/Inf and `NV=0, NX=1` on in-range inexact conversions.

---

## 4. Black-Box DV Findings

- **Zero RTL bugs or functional discrepancies found.** All 10 randomized seeds (`17,790` total verified sequences, `1,779` per seed) passed with `0` functional failures and `0` protocol errors against the updated 6-state FSM `ACU_Core` specification (`1c` fast path, `2c` `FMIN`/`FMAX` / `FEQ`/`FLT`/`FLE` / non-subnormal `FCVT.D.S` / special `FCVT.S.D`, `3c` subnormal `FCVT.D.S` / finite `FCVT.S.D`, `4c` `IDLE -> SHIFT -> ROUND -> IDLE` `FCVT.S/D.W(U)` and `IDLE -> ALIGN -> ROUND -> IDLE` `FCVT.W(U).S/D`, and `7c` `IDLE -> ALIGN -> EXEC -> LZC -> SHIFT -> ROUND -> IDLE` finite `FADD`/`FSUB`).
- **Minor Documentation Consistency Note**: In `docs/rtl_docs_db/Execute/ACU_Core.json`, the `clk` and `start` port descriptions, `hierarchy.submodules[0]` (`norm_lzc`), and `datapath_and_logic` sections (`"Single-Cycle Combinational Fast Path"` and `"Format & Integer Conversions"`) still contain residual wording from prior pipeline versions (`NORM` state, `1c` `FMIN`/`FMAX`/`FCMP`, `3c` `FCVT.I2F`/`FCVT.F2I`, `5c` `FADD`/`FSUB`), whereas `overview`, `custom_types` (`state_t`), and `state_machines` consistently specify the updated 6-state FSM (`IDLE`, `ALIGN`, `EXEC`, `LZC`, `SHIFT`, `ROUND`) and exact `1c`/`2c`/`3c`/`4c`/`7c` latencies verified here.
