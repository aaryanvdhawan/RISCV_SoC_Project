# Black-Box Design Verification Report: `RV32M`

- **Target Module**: `RV32M` (and child `SRT_Radix4_Divider`)
- **Stage / Category**: `Execute`
- **Specification Sources**:
  - `docs/rtl_docs_db/Execute/RV32M.json`
  - `docs/rtl_docs_db/Execute/SRT_Radix4_Divider.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Execute/RV32M/RV32M_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Execute/RV32M/RV32M.trace`

---

## 1. Layered Testbench Architecture

1. **`RV32M_Generator`**: Generates 248 sequenced RV32M instructions (`SEQ#0001`–`SEQ#0248`) parameterized by a reproducible 32-bit `--seed` (`0xCAFE1234`), plus reset and inter-instruction idle bubbles (`start = 0`).
2. **`RV32M_Driver`**: Assigns a monotonically increasing `seq_id` to each issued operation and holds `start`, `funct3`, `rs1`, and `rs2` stable across multi-cycle division stall cycles (`busy == 1 && valid == 0`) until `valid == 1`.
3. **`RV32M_InMonitor` & `RV32M_OutMonitor`**: Sample all input and output ports on every simulation cycle (`0..2441`), logging each cycle's `SeqID`, inputs, outputs, stall state, and completion verdict to `verif/Execute/RV32M/RV32M.trace`.
4. **`RV32M_Checker`**: Independent C++ golden reference model computing expected 32-bit results and cycle latencies strictly from the documented specification.

---

## 2. Verification Coverage Summary

| Test Category | Operations Covered | Sequences | Expected Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **Directed Basic Sanity** | `MUL`, `MULH`, `MULHSU`, `MULHU`, `DIV`, `DIVU`, `REM`, `REMU` | 16 | `1c` (`MUL*`) / `19c` (`DIV*`/`REM*`) | **PASS** |
| **Divide-by-Zero Bypass** | `DIV`, `DIVU`, `REM`, `REMU` with `rs2 = 0` (`+`, `-`, unsigned dividends) | 6 | `2c` (`IDLE` launch + 1-edge hardware bypass) | **PASS** |
| **Signed Division Overflow** | `DIV` & `REM` with `rs1 = 0x80000000` (`INT32_MIN`), `rs2 = 0xFFFFFFFF` (`-1`) | 2 | `19c` (`quotient = 0x80000000`, `rem = 0`) | **PASS** |
| **Boundary Cross-Product** | All 8 ops across `{0, 1, -1, INT32_MAX, INT32_MIN}` | 160 | `1c` / `19c` | **PASS** |
| **Constrained-Random Stress** | 64 seeded pseudo-random vectors (`seed = 0xCAFE1234`) + idle bubbles | 64 | `1c` / `19c` | **PASS** |
| **Total** | **All 8 RV32M Instructions** | **248** | **2,442 Total Cycles** | **248 / 248 PASS (0 FAIL)** |

---

## 3. Black-Box DV Findings

- **No RTL bugs or documentation discrepancies found.** All 248 sequences matched the documented functional outputs, `busy`/`valid` handshake rules, single-cycle multiplication timing, 2-cycle divide-by-zero bypass, and 19-cycle (`IDLE` -> 16x `DIVIDING` -> `FINISH`) radix-4 division latency.
