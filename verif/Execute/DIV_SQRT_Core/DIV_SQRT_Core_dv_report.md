# Black-Box Design Verification Report: `DIV_SQRT_Core`

- **Module Under Test**: `DIV_SQRT_Core` (Subsystem: `Execute`)
- **Specification Sources**: `docs/rtl_docs_db/Execute/DIV_SQRT_Core.json`, `docs/RTL_Documentation.pdf`
- **Testbench**: `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp`
- **Representative Trace**: `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace`
- **Verification Isolation**: Strict Black-Box DV (no `.sv`/`.v` RTL source or Verilator internal implementation files were inspected)

---

## 1. Testbench Architecture

`verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp` implements the full 4-component decoupled verification architecture:

1. **Generator (`DIV_SQRT_Core_Generator`)**: Produces 913 stimulus items per seed (907 completed + 6 intentionally aborted mid-FSM via asynchronous reset across `PRE_ALIGN`, `ITER`, `CPA`, `NORM`, and `ROUND`), combining directed corner cases across both precisions (`fmt=0` Single NaN-boxed, `fmt=1` Double) and all 5 RISC-V IEEE-754 rounding modes (`RNE`, `RTZ`, `RDN`, `RUP`, `RMM`), targeted Carry-Save SRT Radix-4 QDS / 5-entry initial-root / negative-remainder `CPA` restoration vectors, and 400 seeded constrained-random transactions (`std::mt19937(seed)`).
2. **Driver (`DIV_SQRT_Core_Driver`)**: Assigns monotonically increasing `seq_id` values, drives 1-cycle `start` strobes and 70-bit packed `fp_data_t` operands (`VlWide<3>`), holds operands stable during multi-cycle execution, and injects mid-FSM asynchronous resets across all 5 active non-`IDLE` FSM states (`PRE_ALIGN`, `ITER`, `CPA`, `NORM`, `ROUND`) to verify clean recovery.
3. **Passive Pin-Level Monitors (`DIV_SQRT_Core_InMonitor`, `DIV_SQRT_Core_OutMonitor`)**: Strictly decoupled observers taking only `const VDIV_SQRT_Core_dv* dut`. They reconstruct `InTx` and `OutTx` purely from DUT pins (`reset`, `start`, `fmt`, `FPUCtrl`, `rm`, `opA`, `opB`, `result`, `fflags`, `done`), measure exact inclusive cycle latency, and log strictly aligned cycle-collapsed output to `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace`.
4. **Checker / Scoreboard (`DIV_SQRT_Core_Checker`)**: Independent exact IEEE-754 golden reference model implemented using exact `__uint128_t` integer division and exact 128-bit integer square root (`isqrt128` with mathematical floor-root assertions), verifying bit-exact 64-bit `result` (including `32'hFFFF_FFFF` Single NaN-boxing), all 5 `fflags` (`{NV, DZ, OF, UF, NX}`), and exact 6-state Carry-Save SRT Radix-4 cycle latencies (`1c` fast path, `19c` `FDIV.S`, `17c` `FSQRT.S`, `34c` `FDIV.D`, `32c` `FSQRT.D`).

---

## 2. Test Plan & Functional Coverage

| Coverage Category | Precision & Modes | Details Verified | Status |
| :--- | :--- | :--- | :--- |
| **Combinational Fast Path (`1c`)** | `FDIV.S/D`, `FSQRT.S/D` | `qNaN`, `sNaN` (`NV=1`), `0/0` (`NV=1`), `Inf/Inf` (`NV=1`), `Inf/finite`, `Inf/0` (`DZ=0`), `finite/0` (`DZ=1`), `0/finite`, `0/Inf`, `finite/Inf`, `FSQRT(+0/-0)` (sign preserved, `NV=0`), `FSQRT(+Inf)`, `FSQRT(-Inf/-finite/-subnormal)` (`NV=1`) | **PASS** |
| **`FSQRT` `opB` Isolation** | `FSQRT.S`, `FSQRT.D` | `opB` driven with `sNaN`, `qNaN`, `+0`, `-0`, `+Inf`, `-Inf` during finite, zero, and `qNaN` `FSQRT` operations; verified zero leakage into `result`, `fflags`, or latency | **PASS** |
| **Exact & Inexact Normal Ops** | `FDIV.S` (`19c`), `FSQRT.S` (`17c`), `FDIV.D` (`34c`), `FSQRT.D` (`32c`), all 5 RMs | Exact divisions (`NX=0`), repeating fractions (`1/3`, `2/3`, signed), exact `FSQRT` (`1.0`, `4.0`, `0.25`), inexact `FSQRT` (`2.0`, `3.0`, `0.5`, `max_finite`, `min_norm`) covering both even and odd unbiased exponent parity | **PASS** |
| **SRT-4 QDS, Initial Root & `CPA` Restoration** | `FDIV.S/D`, `FSQRT.S/D` | Boundary ratios (`1.0/(2-ulp)`, `(2-ulp)/(1+ulp)`, `1.5/(1.5+ulp)`) and all 5 `FSQRT` initial-root regions (`S_1 in {1.00, 1.25, 1.50, 1.75, 2.00}`, including `sqrt(1+ulp)` and `sqrt(4-ulp)`) exercising negative partial remainders and `qm1_fp_q` sign restoration in `CPA` | **PASS** |
| **Halfway Tie Rounding (`RNE` vs `RMM`)** | Single & Double, all 5 RMs | Exact halfway quotients with `LSB=0` and `LSB=1` (positive & negative) distinguishing `RNE` (ties to even) from `RMM` (ties to max magnitude), plus `RTZ`, `RDN`, `RUP` | **PASS** |
| **Subnormal Inputs (Standard & Raw `exp==0`)** | Single & Double | `min_sub/min_sub == 1.0`, `max_sub/min_sub`, `min_sub/max_sub`, `sqrt(min_sub)`, `sqrt(2*min_sub)`, `sqrt(max_sub)` tested with both `fp_pkg::unpack_fp` (`exp=1`/`897`) and raw `exp=0` encodings | **PASS** |
| **Gradual Underflow & Tininess After Rounding** | Single & Double, all 5 RMs | Exact subnormal (`NX=0, UF=0`), inexact subnormal (`UF=1, NX=1`), deep underflow to signed zero / `+/-min_sub`, and exact tininess-after-rounding boundary (`max_sub + 0.5*ulp -> min_norm` under `RNE`/`RUP`/`RMM` with `UF=0, NX=1`, vs `max_sub` under `RTZ`/`RDN` with `UF=1, NX=1`) | **PASS** |
| **Overflow Saturation** | Single & Double, all 5 RMs | `+/-max_finite / 0.5`, `+/-1.0 / min_sub` verifying `OF=1, NX=1` and rounding-mode-aware saturation (`+/-Inf` vs `+/-MAX_FINITE`) | **PASS** |
| **Async Reset Mid-FSM Recovery** | `FDIV.S/D`, `FSQRT.S` | Asynchronous `reset=1` asserted in `PRE_ALIGN`, mid-`ITER`, `CPA`, `NORM`, and `ROUND` aborts in-flight op cleanly (`done=0`) with full recovery on subsequent operations | **PASS** |
| **Constrained-Random Stress** | 10 seeds x 400 random ops | Biased mix of normals, subnormals (standard & raw `exp==0`), near-overflow/underflow exponents, specials, all 5 RMs, and random `opB` noise on `FSQRT` | **PASS** |

---

## 3. Simulation & Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run DIV_SQRT_Core --num-seeds 10 --vcd-on-fail
```

| Metric | Value |
| :--- | :--- |
| **Seeds Run** | `10 / 10` |
| **Seeds Passed / Failed** | `10 PASSED` / `0 FAILED` |
| **Sequences per Seed** | `907` (`207` Fast `1c`, `220` `FDIV.S` `19c`, `122` `FSQRT.S` `17c`, `206` `FDIV.D` `34c`, `152` `FSQRT.D` `32c` on representative seed `0x787536DE`) |
| **Total Sequences Verified** | `9,070` |
| **Total Failures** | `0` |
| **Representative Cycle Count** | `18,402` cycles (`verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace`) |
| **Regression Wall Time** | `10.78s` (including compilation + 10 parallel workers) |

---

## 4. Black-Box DV Findings

**None.** All 9,070 verified transactions across 10 randomized seeds matched the documented `DIV_SQRT_Core` specification (`docs/rtl_docs_db/Execute/DIV_SQRT_Core.json` and `docs/RTL_Documentation.pdf`) — including the updated 6-state Carry-Save SRT Radix-4 FSM latencies (`1c` fast path, `19c` `FDIV.S`, `17c` `FSQRT.S`, `34c` `FDIV.D`, `32c` `FSQRT.D`) — with zero functional, exception-flag, NaN-boxing, `opB`-isolation, reset-recovery, or cycle-latency discrepancies.
