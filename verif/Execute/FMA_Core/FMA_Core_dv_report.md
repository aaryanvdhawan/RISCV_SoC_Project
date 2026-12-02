# Black-Box Design Verification Report: `FMA_Core` (Execute)

## 1. Verification Metadata & Assets

| Field | Value |
| :--- | :--- |
| **Module Under Test** | `FMA_Core` (Stage: `Execute`) |
| **Specification Sources** | `docs/rtl_docs_db/Execute/FMA_Core.json`, `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Execute/FMA_Core/FMA_Core_tb.cpp` |
| **Representative Trace** | `verif/Execute/FMA_Core/FMA_Core.trace` (Seed `0x89BEB53B`) |
| **Regression Summary JSON** | `verif/Execute/FMA_Core/build/regress/summary.json` |
| **Black-Box Isolation** | Strict — derived exclusively from documentation; zero RTL (`.sv`/`.v`) or build-internal files inspected |
| **Overall Verdict** | **PASS** (10 / 10 seeds passed; 22,480 / 22,480 sequences verified; 0 failures) |

---

## 2. Layered Testbench Architecture

`verif/Execute/FMA_Core/FMA_Core_tb.cpp` implements the mandatory decoupled 4-component verification architecture:

1. **Generator (`FMA_Core_Generator`)**: Produces 748 directed/corner-case transactions + 1 mid-FSM asynchronous reset injection (asserted after 4 cycles in `ADD_HI`) + 1,500 seeded constrained-random transactions (`std::mt19937(seed)`) per seed (2,248 verified completions + 1 reset-aborted sequence per seed).
2. **Driver (`FMA_Core_Driver`)**: Assigns monotonically increasing `seq_id` values and drives `start`, `fmt`, `FPUCtrl`, `rm`, `opA`, `opB`, `opC`, and `reset` according to the documented 1-cycle `start` strobe protocol.
3. **Passive Pin-Level Monitors (`FMA_Core_InMonitor`, `FMA_Core_OutMonitor`)**: Strictly decoupled observers taking only `const VFMA_Core_dv* dut`. They reconstruct 70-bit `fp_data_t` operands directly from `dut->opA/opB/opC`, measure inclusive cycle latency (`1c` combinational fast path vs. `10c` 9-state pipelined FSM path), detect spurious `done` strobes, and emit cycle-collapsed aligned entries into `verif/Execute/FMA_Core/FMA_Core.trace`.
4. **Checker / Scoreboard (`FMA_Core_Checker`)**: Implements an independent exact 256-bit unsigned-integer IEEE-754 FMA golden reference model (`golden_fma`) computing exact single-rounding results, 5-bit `fflags` (`{NV, DZ, OF, UF, NX}`), NaN-boxing (`32'hFFFF_FFFF` upper word for Single `fmt=0`), and exact cycle latency (`1c` fast path vs. `10c` finite non-zero path).

---

## 3. Test Plan & Functional Coverage Summary

| Coverage Category | Scope Verified | Status |
| :--- | :--- | :---: |
| **All 5 Operations** | `FMUL` (`00010`), `FMADD` (`10000`), `FMSUB` (`10001`), `FNMSUB` (`10010`), `FNMADD` (`10011`) | PASS |
| **Precision Formats** | Single-precision (`fmt=0`, binary32, NaN-boxed `0xFFFF_FFFF_xxxx_xxxx`) and Double-precision (`fmt=1`, binary64) | PASS |
| **IEEE-754 Rounding Modes** | All 5 modes: `RNE` (`000`), `RTZ` (`001`), `RDN` (`010`), `RUP` (`011`), `RMM` (`100`) | PASS |
| **NaN & Invalid Operations (`1c`)** | qNaN/sNaN in `opA`/`opB`/`opC` -> canonical qNaN (`NV=1` iff sNaN); `0 * Inf` and `Inf * 0` (including `0 * Inf + qNaN -> NV=1`); `(+Inf) + (-Inf) -> NV=1` | PASS |
| **Infinity & `FMUL` Gating (`1c`/`10c`)** | Same-sign and single-operand Infinities (`fflags=0`); `FMUL` completely ignoring `opC` even when `opC` is `sNaN`, `qNaN`, or `+/-Inf` | PASS |
| **Signed Zeros & Zero Product (`1c`)** | All `(+0/-0)` combinations for `FMUL` and `0 * b +/- 0` across all 5 rounding modes (verifying `RDN` `-0` rule); exact `0 * b +/- finite C` (normal, standard subnormal, and raw `exp == 0` subnormal) with `fflags=0` | PASS |
| **Exact Cancellation & Single-Rounding (`10c`)** | `a*b - a*b = 0` across all 5 rounding modes (`-0` under `RDN`, `+0` otherwise, `fflags=0`); catastrophic cancellation of 106-bit exact product (`(1 + 2^-52)^2 - (1 + 2^-51) = 2^-104` in Double, `(1 + 2^-23)^2 - (1 + 2^-22) = 2^-46` in Single) | PASS |
| **Subnormals & Gradual Underflow (`10c`)** | Standard unpacked (`exp=1`/`897`) and raw `exp == 0` subnormal inputs in `opA`/`opB`/`opC`; exact and inexact gradual underflow outputs (`UF=1, NX=1` vs. `UF=0, NX=0`) | PASS |
| **Tininess-After-Rounding (`10c`)** | `max_subnormal + 0.5*ulp_sub` and `max_subnormal + 0.75*ulp_sub` rounding up to `min_normal` with `UF=0, NX=1` in both Single and Double | PASS |
| **Intermediate Overflow / Underflow (`10c`)** | Product overflow cancelled by `opC` (`2^512 * 2^512 - 2^1023 = 2^1023` in Double; `2^64 * 2^64 - 2^127 = 2^127` in Single); deep product underflow (`2^-1200 + 1.0`, `2^-160 + 1.0`) preserving exact sticky rounding | PASS |
| **Alignment Boundary Sweep (`10c`)** | Exponent differences spanning `-80..+200` including `-58, -57, -56, -55, 0, +55, +56, +105, +106, +160, +161, +162` | PASS |
| **Overflow Saturation (`10c`)** | Positive and negative overflow across all 5 rounding modes verifying `+/-Inf` vs. `+/-MAX_FINITE` with `OF=1, NX=1` | PASS |
| **Handshake, Latency & Async Reset** | Exact `1c` combinational fast-path latency and `10c` (9-clock-edge: `IDLE -> MUL_PP -> MUL_SUM -> ADD_LO -> ADD_HI -> LZC -> SHIFT -> SUBNORM -> ROUND -> IDLE`) finite-path latency on every sequence; mid-FSM asynchronous `reset` assertion verifying immediate `done=0` and clean recovery to `IDLE` | PASS |
| **Seeded Randomized Stress** | 1,500 constrained-random transactions per seed across 10 parallel seeds (15,000 random + 7,480 directed = 22,480 total verified sequences) | PASS |

---

## 4. Multi-Seed Regression Results

Command:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FMA_Core --num-seeds 10 --vcd-on-fail
```

- **Seeds Run / Passed / Failed**: `10 / 10 / 0`
- **Total Sequences Verified**: `22,480` (`2,248` verified completions + `1` intentional mid-FSM reset abort per seed)
- **Wall Time**: `12.62s` (compile + 10 parallel workers)
- **Representative Trace Seed**: `0x89BEB53B` (`verif/Execute/FMA_Core/FMA_Core.trace`)
- **Spurious `done` Strobes / Dangling Transactions**: `0`

| Seed | Verdict | Sequences Verified | Runtime |
| :--- | :---: | :---: | :---: |
| `0x89BEB53B` | PASS | 2,248 | 0.04s |
| `0x2092B4C5` | PASS | 2,248 | 0.03s |
| `0xE8B4E963` | PASS | 2,248 | 0.03s |
| `0xA8343F74` | PASS | 2,248 | 0.03s |
| `0x9373AF10` | PASS | 2,248 | 0.04s |
| `0x4216D130` | PASS | 2,248 | 0.04s |
| `0x10DA8CB2` | PASS | 2,248 | 0.03s |
| `0x55F1C3CA` | PASS | 2,248 | 0.04s |
| `0xC83E4899` | PASS | 2,248 | 0.04s |
| `0xD5781B0D` | PASS | 2,248 | 0.04s |

---

## 5. Black-Box DV Findings

None. All 22,480 sequences across 10 randomized seeds matched the documented `FMA_Core` specification (`docs/rtl_docs_db/Execute/FMA_Core.json`) with exact bit-for-bit IEEE-754 results, exact 5-bit `fflags`, exact Single-precision NaN-boxing, exact `1c` fast-path / `10c` 9-state FSM latencies, and clean asynchronous reset recovery.
