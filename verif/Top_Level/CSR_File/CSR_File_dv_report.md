# Black-Box Design Verification Report: `CSR_File` (`Top_Level`)

- **Specification Source**: `docs/rtl_docs_db/Top_Level/CSR_File.json` (and `docs/RTL_Documentation.pdf`)
- **Testbench**: `verif/Top_Level/CSR_File/CSR_File_tb.cpp`
- **Representative Trace**: `verif/Top_Level/CSR_File/CSR_File.trace`
- **Regression Summary**: `verif/Top_Level/CSR_File/build/regress/summary.json`
- **Overall Verdict**: **PASS** (`10 / 10` seeds passed, `9,225` total sequences verified, `0` failures)

---

## 1. Testbench Architecture

`verif/Top_Level/CSR_File/CSR_File_tb.cpp` implements the decoupled 4-layer black-box Verilator DV architecture derived strictly from `docs/rtl_docs_db/Top_Level/CSR_File.json`:

1. **`CSR_File_Generator`**: Produces a deterministic, seed-reproducible stimulus queue combining directed architectural tests, corner values (`dv::INT32_CORNERS`), negative/illegal tests (`DOC_ERROR`), undocumented/conflicting strobe stress (`PURE_GIGO`), and a weighted constrained-random bank (`450..750` random transactions per seed).
2. **`CSR_File_Driver`**: Pulls transactions from the Generator, tracks monotonic `seq_id`, and drives all 23 non-clock input pins of `VCSR_File_dv`.
3. **`CSR_File_Monitor` (`dv::SingleCycleMonitor`)**: Passive pin-level observer connected strictly to `const VCSR_File_dv* dut` (zero coupling to Generator/Driver). Reconstructs `CSR_File_InTx` and `CSR_File_OutTx` every cycle and logs cycle-collapsed aligned activity to `verif/Top_Level/CSR_File/CSR_File.trace`.
4. **`CSR_File_Checker`**: Independent RISC-V Privileged Specification v1.12 RV32IMFD golden reference model checking all 19 DUT output ports every cycle (`csr_rdata`, `csr_illegal`, `trap_target_pc`, `trap_to_smode`, `mepc_out`, `sepc_out`, `irq_pending`, `irq_cause`, `irq_to_smode`, `frm_out`, `priv_mode_out`, `satp_out`, and all 7 `mstatus_*_out` fields) and advancing synchronous architectural state on each clock edge.

---

## 2. Test Plan & Functional Coverage Summary

All **30 / 30** black-box functional coverage bins met their goals (`verif/coverage_db.json`):

| Verification Area | Scenarios Verified |
| :--- | :--- |
| **Reset & Post-Reset Sweep** | Synchronous active-high reset (`priv_mode=M`, `mstatus=0x8000_6000`, `sstatus=0x8000_6000`, `misa=0x4014_1128`, `mimpid=1`, `mhartid=0`, all others `0`), plus mid-simulation reset recovery. Read sweep of all 48 implemented CSRs. |
| **WARL & Aliasing Semantics** | `mstatus` (`MPP=2'b10 -> PRIV_U`, `SD == (FS==2'b11)`), `sstatus` masked read/write (`0x800C_6122` / `0x000C_6122`), `mtvec`/`stvec` mode coercion (`!= 2'b01 -> 2'b00`), `mepc`/`sepc` 4-byte alignment, `medeleg` (`0xB3FF`), `mideleg` (`0x0222`), `mie` (`0x0AAA`), `sie` (`mie & mideleg`), `mip`/`sip` HW+SW ORing (`seip_irq \| mip_seip_sw`) and `mideleg[1]` gating, `mcounteren`/`scounteren` (`0x1F`), `misa`/`mstatush` write-ignore, and `RW`/`RS`/`RC`/`NONE` CSR ALU commands. |
| **Illegal CSR Checks (All 5 Rules)** | (1) Unimplemented CSR addresses (`12` probed), (2) insufficient privilege (`S` accessing `M`, `U` accessing `S`/`M`), (3) RO write violation (`csr_we=1` traps, `csr_we=0` legal on `0xC00..0xC84`, `0xF11..0xF14`), (4) `satp` in S-mode with `mstatus.TVM=1`, (5) unprivileged counter shadows gated by `mcounteren` (S/U) and `scounteren` (U). Verified `csr_req=0` suppresses `csr_illegal`. |
| **Traps, Delegation, Vectoring & RETs** | M/S/U exceptions and interrupts, `medeleg`/`mideleg` delegation (never delegated from M-mode), Direct vs. Vectored (`BASE + 4*cause` for IRQs only) on `mtvec` and `stvec`, `MRET` (`MPRV` cleared iff `MPP != M`), `SRET` (`MPRV` always cleared), and simultaneous strobe priority (`trap_valid > mret_valid > sret_valid > csr_commit`). |
| **Interrupt Priority Arbitration** | Full Priv v1.12 §3.1.9 arbitration across M/S/U modes, `mstatus.MIE`/`SIE`, `mie`, and `mideleg`: M-mode preemption (`MEI(11) > MSI(3) > MTI(7) > SEI(9) > SSI(1) > STI(5)`) over S-mode (`SEI(9) > SSI(1) > STI(5)`). |
| **64-Bit Counters & FPU Flags** | `mcycle`, `minstret`, `mhpmcounter3`, `mhpmcounter4` 32-bit rollover carry into high halves, simultaneous CSR write to low/high half during rollover, live combinational `mtime_in` via `time`/`timeh`, and `fpu_fflags_we` OR-accumulation vs. simultaneous `fflags`/`fcsr`/`frm` CSR writes. |
| **Constrained-Random & GIGO** | 10 independent randomized seeds mixing valid CSR ops, corner writes, traps, MRET/SRET, IRQ sweeps, counter/FPU stress, `DOC_ERROR` illegal accesses, idle cycles, and `PURE_GIGO` (`csr_cmd=2'b00` and simultaneous strobes). |

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run CSR_File --num-seeds 10 --vcd-on-fail
```

| Seed | Status | Sequences Verified | Passed | Failed | Runtime |
| :--- | :--- | ---: | ---: | ---: | ---: |
| `0xCE90E1E9` | PASS | 787 | 787 | 0 | 0.02s |
| `0xE8AB8C98` | PASS | 986 | 986 | 0 | 0.02s |
| `0x9AD3C07C` | PASS | 1050 | 1050 | 0 | 0.02s |
| `0x2A9266D0` | PASS | 1014 | 1014 | 0 | 0.03s |
| `0xD99DFBD2` | PASS | 1024 | 1024 | 0 | 0.02s |
| `0xF8414942` | PASS | 781 | 781 | 0 | 0.02s |
| `0xBD136B0E` | PASS | 1001 | 1001 | 0 | 0.03s |
| `0x5EDF8506` | PASS | 806 | 806 | 0 | 0.02s |
| `0xC9AB58FE` | PASS | 832 | 832 | 0 | 0.02s |
| `0xCF6AC86E` | PASS | 944 | 944 | 0 | 0.03s |
| **Total (10 Seeds)** | **PASS** | **9,225** | **9,225** | **0** | **10.77s (incl. build)** |

---

## 4. Black-Box DV Findings

None. All 9,225 verified sequences across 10 randomized seeds matched the `CSR_File` specification in `docs/rtl_docs_db/Top_Level/CSR_File.json` with zero discrepancies.
