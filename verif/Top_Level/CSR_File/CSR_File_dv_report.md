# Black-Box Design Verification Report: `CSR_File`

## 1. Metadata & Verification Assets

| Field | Value |
| :--- | :--- |
| **Target Module** | `CSR_File` |
| **Stage / Subsystem** | `Top_Level` |
| **Specification Source** | `docs/rtl_docs_db/Top_Level/CSR_File.json` |
| **Testbench Source** | `verif/Top_Level/CSR_File/CSR_File_tb.cpp` |
| **Representative Trace** | `verif/Top_Level/CSR_File/CSR_File.trace` (seed `0xD0E4DBC8`) |
| **Regression Summary JSON** | `verif/Top_Level/CSR_File/build/regress/summary.json` |
| **Verification Mode** | Clean-Room Black-Box DV (no RTL `.sv` inspection) |
| **Overall Status** | **PASS (10 / 10 seeds, 8,604 sequences verified, 0 failures)** |

---

## 2. Layered Testbench Architecture

`verif/Top_Level/CSR_File/CSR_File_tb.cpp` implements the decoupled 4-component verification architecture:

1. **Generator (`CSR_File_Generator`)**: Produces deterministic directed tests, corner/boundary tests, and 600 cycles of constrained-random stimulus per 32-bit `seed` (`std::mt19937`).
2. **Driver (`CSR_File_Driver`)**: Assigns monotonically increasing `seq_id` values on non-reset cycles and drives all documented input pins of `VCSR_File_dv`.
3. **Passive Monitors (`CSR_File_InMonitor`, `CSR_File_OutMonitor`)**: Connected strictly to `const VCSR_File_dv* dut` with zero coupling to the Driver or Generator. Samples settled inputs and pre-edge combinational outputs (`csr_rdata`, `csr_illegal`, `trap_target_pc`, `trap_to_smode`, `irq_pending`, `irq_cause`, `irq_to_smode`) before `posedge clk`, and registered state outputs (`priv_mode_out`, `mepc_out`, `sepc_out`, `frm_out`, `satp_out`, `mstatus_*_out`) after `posedge clk`. Logs cycle-collapsed activity to `verif/Top_Level/CSR_File/CSR_File.trace`.
4. **Checker / Scoreboard (`CSR_File_Checker`)**: Independent C++ golden reference model derived exclusively from `docs/rtl_docs_db/Top_Level/CSR_File.json`, checking all 19 output ports on every cycle across reset, combinational evaluation, and synchronous state updates.

---

## 3. Test Plan & Functional Coverage Summary

| Category | Scenarios Verified | Result |
| :--- | :--- | :--- |
| **Reset & Read-All-CSRs** | Synchronous active-high reset (`priv_mode_out=2'b11`, `mstatus=0x80006000`, `sstatus=0x80006000`, `misa=0x40141128`, `mimpid=0x1`, all other CSRs/counters 0); full readback of all 48 implemented CSRs; mid-run synchronous reset recovery. | PASS |
| **Zicsr ALU & WARL Masking** | `CSR_CMD_RW` (`2'b01`), `CSR_CMD_RS` (`2'b10`), `CSR_CMD_RC` (`2'b11`), and `2'b00` (no-op); `mstatus.MPP` coercion (`2'b10 -> 2'b00`), `mstatus.SD = (FS == 2'b11)` read-only derivation, `sstatus` masked view/write (`0x000C6122`), `misa`/`mstatush` write-ignore, `medeleg`/`mideleg`/`mie`/`mcounteren`/`scounteren` WARL masks, `sie`/`sip` delegation masking, `mtvec`/`stvec` mode coercion (`10`/`11 -> 00`), `mepc`/`sepc` `[1:0]` alignment, `mip` HW/SW OR semantics (`seip_irq \| mip_seip_sw`). | PASS |
| **FPU CSRs & Flag Accumulation** | `fflags` (`0x001`), `frm` (`0x002`), `fcsr` (`0x003`), `frm_out` tracking, `fpu_fflags_we` OR-accumulation, same-cycle CSR write priority over `fpu_fflags_we` on `fflags`/`fcsr`, and concurrent `frm` write + `fpu_fflags_we`. | PASS |
| **64-Bit Performance Counters** | `mcycle`, `minstret` (`instret_inc`), `mhpmcounter3` (`l1i_miss_inc`), `mhpmcounter4` (`l1d_miss_inc`), live `mtime_in` pass-through on `time`/`timeh`, 32-bit low-to-high carry rollover, and simultaneous rollover + CSR write to low or high half. | PASS |
| **Illegal Access Checking** | All 5 documented conditions across M/S/U modes: unimplemented CSRs (`0x000`, `0xB01`, `0xC05`, `0xF10`, etc.), insufficient privilege, RO CSR write attempt (`csr_we=1` vs legal read `csr_we=0`), `satp` access in S-mode with `mstatus.TVM=1` (vs legal with `TVM=0` or in M-mode), `mcounteren`/`scounteren` counter-shadow gating, and `csr_req=0` suppression. | PASS |
| **Trap, Delegation, Vectoring & MRET/SRET** | M-mode non-delegation, S/U-mode delegation via `medeleg`/`mideleg`, Direct (`2'b00`) vs Vectored (`2'b01`, `BASE + 4*cause` for IRQs, `BASE` for exceptions) `trap_target_pc`, `MRET` (`MPRV` cleared iff `prev_MPP != M`), `SRET` (`MPRV` always cleared), and synchronous priority `trap_valid > mret_valid > sret_valid > csr_commit`. | PASS |
| **Interrupt Priority Resolution** | M-mode and S-mode global interrupt enables across M/S/U modes, descending M-mode priority (`MEI(11) > MSI(3) > MTI(7) > SEI(9) > SSI(1) > STI(5)`), descending S-mode priority (`SEI(9) > SSI(1) > STI(5)`), and strict M-mode priority over delegated S-mode interrupts. | PASS |
| **Constrained-Random Stress** | 600 randomized cycles per seed across 10 independent seeds covering mixed CSR accesses, privilege transitions, overlapping control strobes, IRQ pins, counter pulses, FPU flags, and mid-run resets. | PASS |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run CSR_File --num-seeds 10 --vcd-on-fail
```

| Seed | Status | Sequences Verified | Passed | Failed | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `0xD0E4DBC8` | PASS | 855 | 855 | 0 | 0.01s |
| `0xD259F888` | PASS | 860 | 860 | 0 | 0.02s |
| `0x3E6EB896` | PASS | 865 | 865 | 0 | 0.02s |
| `0x73CC7118` | PASS | 861 | 861 | 0 | 0.01s |
| `0x6ECB47C2` | PASS | 862 | 862 | 0 | 0.03s |
| `0x850073A5` | PASS | 864 | 864 | 0 | 0.03s |
| `0x61C57A03` | PASS | 856 | 856 | 0 | 0.02s |
| `0x934FDC51` | PASS | 862 | 862 | 0 | 0.03s |
| `0xED4955DC` | PASS | 862 | 862 | 0 | 0.02s |
| `0x1B7015A8` | PASS | 857 | 857 | 0 | 0.01s |
| **Total** | **10 / 10 PASS** | **8,604** | **8,604** | **0** | **11.28s (incl. build)** |

---

## 5. Black-Box DV Findings

None. All 10 randomized seeds (8,604 total sequences) matched the specification in `docs/rtl_docs_db/Top_Level/CSR_File.json` with zero discrepancies.
