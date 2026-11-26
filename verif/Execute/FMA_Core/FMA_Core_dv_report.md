# Black-Box Design Verification Report: `FMA_Core` (Execute)

## 1. Verification Metadata & Assets

| Field | Value |
| :--- | :--- |
| **Module Under Test** | `FMA_Core` (Stage: `Execute`) |
| **Specification Sources** | `docs/rtl_docs_db/Execute/FMA_Core.json`, `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Execute/FMA_Core/FMA_Core_tb.cpp` |
| **Representative Trace** | `verif/Execute/FMA_Core/FMA_Core.trace` (Seed `0x20261126`) |
| **Regression Summary JSON** | `verif/Execute/FMA_Core/build/regress/summary.json` |
| **Black-Box Isolation** | Strict — derived exclusively from documentation; zero RTL (`.sv`/`.v`) or build-internal files inspected |
| **Overall Verdict** | **PASS** (25 / 25 seeds passed; 56,200 / 56,200 sequences verified; 0 failures) |

---

## 2. Layered Testbench Architecture

`verif/Execute/FMA_Core/FMA_Core_tb.cpp` implements the mandatory decoupled 4-component verification architecture:

1. **Generator (`FMA_Core_Generator`)**: Produces 748 directed/corner-case transactions + 1 mid-FSM asynchronous reset injection + 1,500 seeded constrained-random transactions (`std::mt19937(seed)`) per seed (2,248 verified completions + 1 reset-aborted sequence per seed).
2. **Driver (`FMA_Core_Driver`)**: Assigns monotonically increasing `seq_id` values and drives `start`, `fmt`, `FPUCtrl`, `rm`, `opA`, `opB`, `opC`, and `reset` according to the documented 1-cycle `start` strobe protocol.
3. **Passive Pin-Level Monitors (`FMA_Core_InMonitor`, `FMA_Core_OutMonitor`)**: Strictly decoupled observers taking only `const VFMA_Core_dv* dut`. They reconstruct 70-bit `fp_data_t` operands directly from `dut->opA/opB/opC`, measure inclusive cycle latency (`1c` fast path vs. `6c` finite path), detect spurious `done` strobes, and emit cycle-collapsed aligned entries into `verif/Execute/FMA_Core/FMA_Core.trace`.
4. **Checker / Scoreboard (`FMA_Core_Checker`)**: Implements an independent exact 256-bit unsigned-integer IEEE-754 FMA golden reference model (`golden_fma`) computing exact single-rounding results, 5-bit `fflags` (`{NV, DZ, OF, UF, NX}`), NaN-boxing (`32'hFFFF_FFFF` upper word for Single `fmt=0`), and exact cycle latency (`1c` vs. `6c`).

---

## 3. Test Plan & Functional Coverage Summary

| Coverage Category | Scope Verified | Status |
| :--- | :--- | :---: |
| **All 5 Operations** | `FMUL` (`00010`), `FMADD` (`10000`), `FMSUB` (`10001`), `FNMSUB` (`10010`), `FNMADD` (`10011`) | PASS |
| **Precision Formats** | Single-precision (`fmt=0`, binary32, NaN-boxed `0xFFFF_FFFF_xxxx_xxxx`) and Double-precision (`fmt=1`, binary64) | PASS |
| **IEEE-754 Rounding Modes** | All 5 modes: `RNE` (`000`), `RTZ` (`001`), `RDN` (`010`), `RUP` (`011`), `RMM` (`100`) | PASS |
| **NaN & Invalid Operations (`1c`)** | qNaN/sNaN in `opA`/`opB`/`opC` -> canonical qNaN (`NV=1` iff sNaN); `0 * Inf` and `Inf * 0` (including `0 * Inf + qNaN -> NV=1`); `(+Inf) + (-Inf) -> NV=1` | PASS |
| **Infinity & `FMUL` Gating (`1c`/`6c`)** | Same-sign and single-operand Infinities (`fflags=0`); `FMUL` completely ignoring `opC` even when `opC` is `sNaN`, `qNaN`, or `+/-Inf` | PASS |
| **Signed Zeros & Zero Product (`1c`)** | All `(+0/-0)` combinations for `FMUL` and `0 * b +/- 0` across all 5 rounding modes (verifying `RDN` `-0` rule); exact `0 * b +/- finite C` (normal, standard subnormal, and raw `exp == 0` subnormal) with `fflags=0` | PASS |
| **Exact Cancellation & Single-Rounding (`6c`)** | `a*b - a*b = 0` across all 5 rounding modes (`-0` under `RDN`, `+0` otherwise, `fflags=0`); catastrophic cancellation of 106-bit exact product (`(1 + 2^-52)^2 - (1 + 2^-51) = 2^-104` in Double, `(1 + 2^-23)^2 - (1 + 2^-22) = 2^-46` in Single) | PASS |
| **Subnormals & Gradual Underflow (`6c`)** | Standard unpacked (`exp=1`/`897`) and raw `exp == 0` subnormal inputs in `opA`/`opB`/`opC`; exact and inexact gradual underflow outputs (`UF=1, NX=1` vs. `UF=0, NX=0`) | PASS |
| **Tininess-After-Rounding (`6c`)** | `max_subnormal + 0.5*ulp_sub` and `max_subnormal + 0.75*ulp_sub` rounding up to `min_normal` with `UF=0, NX=1` in both Single and Double | PASS |
| **Intermediate Overflow / Underflow (`6c`)** | Product overflow cancelled by `opC` (`2^512 * 2^512 - 2^1023 = 2^1023` in Double; `2^64 * 2^64 - 2^127 = 2^127` in Single); deep product underflow (`2^-1200 + 1.0`, `2^-160 + 1.0`) preserving exact sticky rounding | PASS |
| **Alignment Boundary Sweep (`6c`)** | Exponent differences spanning `-80..+200` including `-58, -57, -56, -55, 0, +55, +56, +105, +106, +160, +161, +162` | PASS |
| **Overflow Saturation (`6c`)** | Positive and negative overflow across all 5 rounding modes verifying `+/-Inf` vs. `+/-MAX_FINITE` with `OF=1, NX=1` | PASS |
| **Handshake, Latency & Async Reset** | Exact `1c` combinational fast-path latency and `6c` (5-clock-edge) finite-path latency on every sequence; mid-FSM asynchronous `reset` assertion verifying immediate `done=0` and clean recovery to `IDLE` | PASS |
| **Seeded Randomized Stress** | 1,500 constrained-random transactions per seed across 25 parallel seeds (37,500 random + 18,700 directed = 56,200 total verified sequences) | PASS |

---

## 4. Simulation & Multi-Seed Regression Results

### Single-Seed Run (with VCD & Trace)
Command:
```bash
CCACHE_DISABLE=1 python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FMA_Core --seed 0x20261126 --trace
```
- **Seed**: `0x20261126` (`539365670`)
- **Total Cycles**: `9,532`
- **Sequences Verified**: `2,248` (`2,248` Passed, `0` Failed, `1` intentional mid-FSM reset abort)
- **Artifacts**: `verif/Execute/FMA_Core/FMA_Core.trace`, `verif/Execute/FMA_Core/build/FMA_Core_waveform.vcd`

### 25-Seed Parallel Stress Regression
Command:
```bash
CCACHE_DISABLE=1 python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FMA_Core --num-seeds 25 --seed 0x20261126 --no-build --vcd-on-fail
```
- **Master Seed**: `0x20261126`
- **Seeds Run / Passed / Failed**: `25 / 25 / 0`
- **Total Sequences Verified**: `56,200`
- **Wall Time**: `0.14s` (16 parallel workers)
- **Spurious `done` Strobes / Dangling Transactions**: `0`

---

## 5. Black-Box DV Findings

None. All 56,200 sequences across 25 randomized seeds matched the documented `FMA_Core` specification (`docs/rtl_docs_db/Execute/FMA_Core.json`) with exact bit-for-bit IEEE-754 results, exact 5-bit `fflags`, exact Single-precision NaN-boxing, exact `1c` / `6c` cycle latencies, and clean asynchronous reset recovery.
