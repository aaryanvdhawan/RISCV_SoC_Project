# Black-Box Design Verification Report: `FPU` (Execute)

## 1. Verification Overview & Asset Links

- **Module Under Test**: `FPU` (Top-level RV32FD IEEE-754 Floating-Point Unit with `ACU_Core`, `FMA_Core`, and `DIV_SQRT_Core` instantiated)
- **Specification Sources (Black-Box Only)**:
  - `docs/rtl_docs_db/Execute/FPU.json`
  - `docs/rtl_docs_db/Execute/ACU_Core.json`
  - `docs/rtl_docs_db/Execute/FMA_Core.json`
  - `docs/rtl_docs_db/Execute/DIV_SQRT_Core.json`
  - `docs/rtl_docs_db/Decode/ALUControl.json`
  - `docs/RTL_Documentation.pdf`
- **Verification Assets**:
  - Layered C++ Testbench: `verif/Execute/FPU/FPU_tb.cpp`
  - Representative Cycle-Collapsed Trace (seed `0xF2FF1A76`): `verif/Execute/FPU/FPU.trace`
  - Multi-Seed Regression Summary JSON: `verif/Execute/FPU/build/regress/summary.json`

---

## 2. Layered Testbench Architecture

`verif/Execute/FPU/FPU_tb.cpp` implements a decoupled 4-component black-box verification environment with passive pin-level monitoring:

1. **`FPU_Generator`**: Generates 307 completed directed/integration transactions (+ 3 mid-execution async reset transactions) and 400 constrained-random mixed-core transactions per seed (`707` verified sequences per seed), parameterized by a 32-bit reproducible `--seed`.
2. **`FPU_Driver`**: Assigns monotonically increasing `seq_id` values, drives top-level `FPU` input ports (`SR_A_fp_EX`, `SR_B_fp_EX`, `SR_C_fp_EX`, `rs1_int_EX`, `FPUCtrl`, `Funct3_EX`, `fmt_EX`, `rs2_subop_EX`, `frm_in`, `stall_mem`, `reset`), injects boundary-perturbation tests while `fpu_stall == 1`, and applies multi-cycle `stall_mem` holds in `WRITE_BACK`.
3. **`FPU_InMonitor` & `FPU_OutMonitor`**: Strictly passive observers taking only `const VFPU_dv* dut`. They sample accepted transactions on the `IDLE -> LAUNCH` boundary, check combinational `fpu_stall` assertion/deassertion, verify `fpu_result_EX` and `fpu_flags_EX` stability across `stall_mem` holds in `WRITE_BACK`, and write a strictly column-aligned, cycle-collapsed trace to `verif/Execute/FPU/FPU.trace`.
4. **`FPU_Checker`**: Unified independent IEEE-754 golden reference model covering `fp_pkg::unpack_fp` (including Single-precision NaN-boxing validation), dynamic rounding mode resolution (`Funct3_EX == 3'b111 -> frm_in`), all `ACU_Core` operations, exact 256-bit `FMA_Core` operations, exact 128-bit `DIV_SQRT_Core` operations, all 5 IEEE-754 rounding modes (`RNE`, `RTZ`, `RDN`, `RUP`, `RMM`), 5-bit `fpu_flags_EX` (`{NV, DZ, OF, UF, NX}`), and exact FPU inclusive cycle latencies (`sub_core_latency + 2`).

---

## 3. Test Plan & Coverage Matrix

| Verification Suite | Scope & Covered Scenarios | Verified FPU Latencies |
| :--- | :--- | :--- |
| **1. `ACU_Core` via `FPU`** | `FSGNJ`/`FSGNJN`/`FSGNJX`, `FMIN`/`FMAX`, `FLE`/`FLT`/`FEQ`, `FCLASS.S/D`, `FMV.X.W`, `FMV.W.X`, `FCVT.S/D.W(U)`, `FCVT.W(U).S/D`, `FCVT.S.D`, `FCVT.D.S`, `FADD.S/D`, `FSUB.S/D`; special cases, exact cancellation, tininess-after-rounding, overflow saturation across all 5 RMs | `3c` (fast path: `FSGNJ*`, `FMV*`, `FCLASS`, special `FADD`/`FSUB`), `4c` (`FMIN`/`FMAX`, `FEQ`/`FLT`/`FLE`, non-subnormal `FCVT.D.S`, special `FCVT.S.D`), `5c` (subnormal `FCVT.D.S`, finite `FCVT.S.D`), `6c` (`FCVT.S/D.W(U)`, `FCVT.W(U).S/D`), `9c` (finite `FADD`/`FSUB`) |
| **2. `FMA_Core` via `FPU`** | `FMUL`, `FMADD`, `FMSUB`, `FNMSUB`, `FNMADD` (Single & Double); `0*Inf+qNaN -> NV`, `(+Inf)+(-Inf) -> NV`, `FMUL` ignoring `SR_C_fp_EX` (even `sNaN`), intermediate product overflow rescued by `opC`, subnormal inputs, overflow saturation across all 5 RMs | `3c` (fast path), `12c` (finite non-zero) |
| **3. `DIV_SQRT_Core` via `FPU`** | `FDIV.S/D` & `FSQRT.S/D`; `0/0`, `Inf/Inf`, `finite/0` (`DZ=1`), `Inf/0` (`DZ=0`), `sqrt(-0)=-0`, `sqrt(-x)=qNaN` (`NV=1`), `FSQRT` ignoring `SR_B_fp_EX` (`sNaN`), subnormals, gradual underflow, overflow saturation across all 5 RMs | `3c` (fast path), `19c` (`FSQRT.S`), `21c` (`FDIV.S`), `34c` (`FSQRT.D`), `36c` (`FDIV.D`) |
| **4. Top-Level `FPU` Integration** | Single-precision NaN-boxing validation (`upper32 != 32'hFFFF_FFFF -> qNaN`) across all 3 sub-cores + `FMV.X.W` NaN-box bypass; dynamic rounding mode (`Funct3_EX == 3'b111 -> frm_in`) & static override; back-to-back cross-core dispatch (`ACU <-> FMA <-> DIV`); multi-cycle `stall_mem` hold in `WRITE_BACK`; boundary operand latch isolation (EX inputs mutated during `fpu_stall`); asynchronous reset mid-execution recovery across all 3 sub-cores | All latencies (`3c`, `4c`, `5c`, `6c`, `9c`, `12c`, `19c`, `21c`, `34c`, `36c`) + `stall_mem` holds |
| **5. Seeded Constrained-Random Stress** | 400 random instructions per seed mixing all 17 `FPUCtrl` opcodes across all 3 sub-cores, Single & Double, static & dynamic RMs, occasional unboxed Singles, random `stall_mem` holds (`1..3c`), random boundary-input mutation, and random idle bubbles | All latencies |

---

## 4. Regression Results

### Multi-Seed Parallel Regression (`dv_manager.py run FPU --num-seeds 10 --vcd-on-fail`)

| Metric | Result |
| :--- | :--- |
| **Seeds Run** | `10 / 10` (10 parallel workers, `11.00s` wall time including build) |
| **Seeds Passed** | **`10 / 10` (100%)** |
| **Seeds Failed** | **`0`** |
| **Sequences Verified per Seed** | `707` |
| **Total Sequences Verified** | **`7,070`** |
| **Functional / Latency / Flag Failures** | **`0`** |
| **Protocol / `stall_mem` Stability Errors** | **`0`** |

### Reproduction Command

```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FPU --seed 0xF2FF1A76 --trace
```

---

## 5. Black-Box DV Findings

**None.** All 7,070 verified sequences across 10 randomized seeds matched the documented `FPU`, `ACU_Core`, `FMA_Core`, and `DIV_SQRT_Core` specifications (including updated 6-state pipelined `ACU_Core` latencies: `1c`/`2c`/`3c`/`4c`/`7c`, `FMA_Core` `1c`/`10c`, and Carry-Save SRT Radix-4 `DIV_SQRT_Core` latencies: `1c`/`17c` `FSQRT.S`/`19c` `FDIV.S`/`32c` `FSQRT.D`/`34c` `FDIV.D`, plus the 2-cycle `FPU` wrapper overhead) with zero functional, exception-flag, cycle-latency, or handshake protocol discrepancies.
