# Black-Box Design Verification Report: `DIV_SQRT_Core`

- **Module Under Test**: `DIV_SQRT_Core` (Subsystem: `Execute`)
- **Specification Sources**: `docs/rtl_docs_db/Execute/DIV_SQRT_Core.json`, `docs/RTL_Documentation.pdf`
- **Testbench**: `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp`
- **Representative Trace**: `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace`
- **Verification Isolation**: Strict Black-Box DV (no `.sv`/`.v` RTL source or Verilator internal implementation files were inspected)

---

## 1. Testbench Architecture

`verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp` implements the full 4-component decoupled verification architecture:

1. **Generator (`DIV_SQRT_Core_Generator`)**: Produces 895 stimulus items per seed (890 completed + 5 intentionally aborted mid-FSM via asynchronous reset across `PRE_ALIGN`, `ITER`, `NORM`, and `ROUND`), combining directed corner cases across both precisions (`fmt=0` Single NaN-boxed, `fmt=1` Double) and all 5 RISC-V IEEE-754 rounding modes (`RNE`, `RTZ`, `RDN`, `RUP`, `RMM`) with 400 seeded constrained-random transactions (`std::mt19937(seed)`).
2. **Driver (`DIV_SQRT_Core_Driver`)**: Assigns monotonically increasing `seq_id` values, drives 1-cycle `start` strobes and 70-bit packed `fp_data_t` operands (`VlWide<3>`), holds operands stable during multi-cycle execution, and injects mid-FSM asynchronous resets across all active FSM states to verify clean recovery.
3. **Passive Pin-Level Monitors (`DIV_SQRT_Core_InMonitor`, `DIV_SQRT_Core_OutMonitor`)**: Strictly decoupled observers taking only `const VDIV_SQRT_Core_dv* dut`. They reconstruct `InTx` and `OutTx` purely from DUT pins (`reset`, `start`, `fmt`, `FPUCtrl`, `rm`, `opA`, `opB`, `result`, `fflags`, `done`), measure exact inclusive cycle latency, and log strictly aligned cycle-collapsed output to `verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace`.
4. **Checker / Scoreboard (`DIV_SQRT_Core_Checker`)**: Independent exact IEEE-754 golden reference model implemented using exact `__uint128_t` integer division and exact 128-bit integer square root (`isqrt128` with mathematical floor-root assertions), verifying bit-exact 64-bit `result` (including `32'hFFFF_FFFF` Single NaN-boxing), all 5 `fflags` (`{NV, DZ, OF, UF, NX}`), and exact cycle latency (`1c` fast path, `17c` Single 5-state FSM, `32c` Double 5-state FSM).

---

## 2. Test Plan & Functional Coverage

| Coverage Category | Precision & Modes | Details Verified | Status |
| :--- | :--- | :--- | :--- |
| **Combinational Fast Path (`1c`)** | `FDIV.S/D`, `FSQRT.S/D` | `qNaN`, `sNaN` (`NV=1`), `0/0` (`NV=1`), `Inf/Inf` (`NV=1`), `Inf/finite`, `Inf/0` (`DZ=0`), `finite/0` (`DZ=1`), `0/finite`, `0/Inf`, `finite/Inf`, `FSQRT(+0/-0)` (sign preserved, `NV=0`), `FSQRT(+Inf)`, `FSQRT(-Inf/-finite/-subnormal)` (`NV=1`) | **PASS** |
| **`FSQRT` `opB` Isolation** | `FSQRT.S`, `FSQRT.D` | `opB` driven with `sNaN`, `qNaN`, `+0`, `-0`, `+Inf`, `-Inf` during finite, zero, and `qNaN` `FSQRT` operations; verified zero leakage into `result`, `fflags`, or latency | **PASS** |
| **Exact & Inexact Normal Ops** | Single (`17c`) & Double (`32c`), all 5 RMs | Exact divisions (`NX=0`), repeating fractions (`1/3`, `2/3`, signed), exact `FSQRT` (`1.0`, `4.0`, `0.25`), inexact `FSQRT` (`2.0`, `3.0`, `0.5`, `max_finite`, `min_norm`) covering both even and odd unbiased exponent parity | **PASS** |
| **Halfway Tie Rounding (`RNE` vs `RMM`)** | Single & Double, all 5 RMs | Exact halfway quotients with `LSB=0` and `LSB=1` (positive & negative) distinguishing `RNE` (ties to even) from `RMM` (ties to max magnitude), plus `RTZ`, `RDN`, `RUP` | **PASS** |
| **Subnormal Inputs (Standard & Raw `exp==0`)** | Single & Double | `min_sub/min_sub == 1.0`, `max_sub/min_sub`, `min_sub/max_sub`, `sqrt(min_sub)`, `sqrt(2*min_sub)`, `sqrt(max_sub)` tested with both `fp_pkg::unpack_fp` (`exp=1`/`897`) and raw `exp=0` encodings | **PASS** |
| **Gradual Underflow & Tininess After Rounding** | Single & Double, all 5 RMs | Exact subnormal (`NX=0, UF=0`), inexact subnormal (`UF=1, NX=1`), deep underflow to signed zero / `+/-min_sub`, and exact tininess-after-rounding boundary (`max_sub + 0.5*ulp -> min_norm` under `RNE`/`RUP`/`RMM` with `UF=0, NX=1`, vs `max_sub` under `RTZ`/`RDN` with `UF=1, NX=1`) | **PASS** |
| **Overflow Saturation** | Single & Double, all 5 RMs | `+/-max_finite / 0.5`, `+/-1.0 / min_sub` verifying `OF=1, NX=1` and rounding-mode-aware saturation (`+/-Inf` vs `+/-MAX_FINITE`) | **PASS** |
| **Async Reset Mid-FSM Recovery** | `FDIV.S/D`, `FSQRT.S` | Asynchronous `reset=1` asserted in `PRE_ALIGN`, mid-`ITER`, `NORM`, and `ROUND` aborts in-flight op cleanly (`done=0`) with full recovery on subsequent operations | **PASS** |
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
| **Sequences per Seed** | `890` (`216` Fast `1c`, `333` Single `17c`, `341` Double `32c` on representative seed `0x4285233F`) |
| **Total Sequences Verified** | `8,900` |
| **Total Failures** | `0` |
| **Representative Cycle Count** | `16,843` cycles (`verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace`) |
| **Regression Wall Time** | `12.37s` (including compilation + 10 parallel workers) |

---

## 4. Black-Box DV Findings

**None.** All 8,900 verified transactions across 10 randomized seeds matched the documented `DIV_SQRT_Core` specification (`docs/rtl_docs_db/Execute/DIV_SQRT_Core.json` and `docs/RTL_Documentation.pdf`) — including the updated 5-state pipelined FSM latencies (`1c` fast path, `17c` Single, `32c` Double) — with zero functional, exception-flag, NaN-boxing, `opB`-isolation, reset-recovery, or cycle-latency discrepancies.
