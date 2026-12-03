# Black-Box Design Verification Report: `RV32M`

- **Target Module**: `RV32M` (and child `SRT_Radix4_Divider`)
- **Stage / Category**: `Execute`
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/RV32M.json`
  - `docs/rtl_docs_db/Execute/SRT_Radix4_Divider.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Execute/RV32M/RV32M_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Execute/RV32M/RV32M.trace`
- **Regression Summary JSON**: `verif/Execute/RV32M/build/regress/summary.json`

---

## 1. Layered Testbench Architecture

1. **`RV32M_Generator`**: Generates 506 verified RV32M instruction sequences per seed (plus inter-instruction idle bubbles and 2 mid-operation synchronous reset aborts with 4 post-reset recovery sequences) parameterized by a reproducible 32-bit `--seed`.
2. **`RV32M_Driver`**: Assigns monotonically increasing `seq_id` values, drives physical DUT input pins (`dut->reset`, `dut->start`, `dut->funct3`, `dut->rs1`, `dut->rs2`), and holds inputs stable across multi-cycle stalls (`busy == 1 && valid == 0`) for both the 2-cycle pipelined multiplier and the multi-cycle radix-4 divider until `valid == 1 && busy == 0`.
3. **Passive `RV32M_InMonitor` & `RV32M_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VRV32M_dv* dut`** with zero direct coupling to the Driver or Generator. `RV32M_InMonitor` reconstructs input transactions (`seq_id`, operands, launch cycle) strictly from DUT pins, checks input pin stability during stalls, handles synchronous reset aborts, and publishes to `RV32M_Checker::write_input`. `RV32M_OutMonitor` samples `result`, `busy`, and `valid`, enforces `busy`/`valid` handshake invariants on idle and stall cycles, publishes completions to `RV32M_Checker::write_output`, and logs cycle-collapsed activity to `verif/Execute/RV32M/RV32M.trace`.
4. **`RV32M_Checker`**: Independent C++ golden reference model derived strictly from `docs/rtl_docs_db/Execute/RV32M.json` and `docs/rtl_docs_db/Execute/SRT_Radix4_Divider.json`, checking functional 32-bit results, `busy == 0` on `valid == 1`, `busy == 1` while stalled, `busy == 0 && valid == 0` when idle, and exact cycle latencies (`2c` for all `MUL*` variants, `2c` for divide-by-zero bypass, `19c` for normal `DIV*`/`REM*`).

---

## 2. Verification Coverage Summary (Per Seed)

| Test Category | Operations Covered | Sequences / Seed | Expected Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **Directed Basic Sanity** | `MUL`, `MULH`, `MULHSU`, `MULHU`, `DIV`, `DIVU`, `REM`, `REMU` | 16 | `2c` (`MUL*`) / `19c` (`DIV*`/`REM*`) | **PASS** |
| **Back-to-Back Pipeline & Unit Switching** | Zero-bubble `MUL* -> MUL*`, `MUL* <-> DIV*/REM*`, `MUL* <-> DIV-by-0` | 10 | `2c` / `19c` | **PASS** |
| **Divide-by-Zero Bypass** | `DIV`, `DIVU`, `REM`, `REMU` with `rs2 = 0` (`+`, `-`, unsigned dividends) | 6 | `2c` (`IDLE` launch + 1-edge hardware bypass) | **PASS** |
| **Signed Division Overflow** | `DIV` & `REM` with `rs1 = 0x80000000` (`INT32_MIN`), `rs2 = 0xFFFFFFFF` (`-1`) | 2 | `19c` (`quotient = 0x80000000`, `rem = 0`) | **PASS** |
| **17x17 Partial-Product Half-Word Boundaries** | `MUL`, `MULH`, `MULHSU`, `MULHU` across `{0x0000FFFF, 0x00008000, 0x00010000, 0xFFFF0000, 0x80008000, 0x7FFF8000, 0x80007FFF, 0xFFFF8000, 0x0001FFFF}` | 180 | `2c` (`busy=1, valid=0` on Cycle 0; `busy=0, valid=1` on Cycle 1) | **PASS** |
| **32-bit Extreme Boundary Cross-Product** | All 8 ops across `{0, 1, -1, INT32_MAX, INT32_MIN}` | 160 | `2c` (`MUL*`) / `19c` (`DIV*`/`REM*`) | **PASS** |
| **Constrained-Random Stress** | 128 seeded pseudo-random vectors (with boundary & divide-by-zero bias) + idle bubbles | 128 | `2c` / `19c` | **PASS** |
| **Mid-Operation Synchronous Reset Recovery** | Sync reset after Cycle 0 of `MULH` (clears `mul_active`, `mul_hi_sel_q`) & mid-`DIVIDING` of `DIV` + post-reset idle checks + 4 recovery ops (`MUL`, `MULH`, `DIV`, `MULHU`) | 4 | `2c` (`MUL*`) / `19c` (`DIV`) | **PASS** |
| **Per-Seed Total** | **All 8 RV32M Instructions + Sync Reset Recovery** | **506** | **~3,671 Cycles / Seed** | **506 / 506 PASS (0 FAIL)** |

---

## 3. Multi-Seed Regression Results

Executed via `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run RV32M --num-seeds 10 --vcd-on-fail`:

- **Seeds Run**: `10 / 10`
- **Seeds Passed**: `10`
- **Seeds Failed**: `0`
- **Total Sequences Verified**: `5,060` (`506` sequences x `10` seeds)
- **Representative Trace Seed**: `0x792D88BB` (`verif/Execute/RV32M/RV32M.trace`, `3,671` total cycles)

| Seed | Status | Sequences Verified | Passed | Failed |
| :--- | :---: | :---: | :---: | :---: |
| `0x792D88BB` | **PASS** | 506 | 506 | 0 |
| `0xC080240F` | **PASS** | 506 | 506 | 0 |
| `0xEB26AF48` | **PASS** | 506 | 506 | 0 |
| `0xC2D96441` | **PASS** | 506 | 506 | 0 |
| `0x177C8A75` | **PASS** | 506 | 506 | 0 |
| `0x6D7DE7EF` | **PASS** | 506 | 506 | 0 |
| `0x1558FFE0` | **PASS** | 506 | 506 | 0 |
| `0x9F299C4A` | **PASS** | 506 | 506 | 0 |
| `0x2540DA87` | **PASS** | 506 | 506 | 0 |
| `0xF8226F11` | **PASS** | 506 | 506 | 0 |

---

## 4. Black-Box DV Findings

- **No RTL bugs or documentation discrepancies found.** Across all 10 randomized seeds (`5,060` total verified sequences), `RV32M` faithfully matched the documented specification in `docs/rtl_docs_db/Execute/RV32M.json` and `docs/rtl_docs_db/Execute/SRT_Radix4_Divider.json`, including:
  - 2-cycle pipelined 33x33 signed/unsigned multiplication (`MUL`, `MULH`, `MULHSU`, `MULHU`) with `busy = 1, valid = 0` on Cycle 0 (launch) and `busy = 0, valid = 1` on Cycle 1, across 16-bit half-word partial-product boundaries and back-to-back launches.
  - 2-cycle divide-by-zero hardware bypass and 19-cycle (`IDLE` -> 16x `DIVIDING` -> `FINISH`) radix-4 division/remainder operations (`DIV`, `DIVU`, `REM`, `REMU`), including signed overflow (`INT32_MIN / -1` and `INT32_MIN % -1`).
  - Clean synchronous reset clearing of `mul_active`, `mul_hi_sel_q`, and `SRT_Radix4_Divider` mid-operation with immediate post-reset idle and functional recovery.
