# Black-Box Design Verification Report: `Sv32_PTW`

## 1. Verification Metadata & Artifacts

| Item | Path / Value |
| :--- | :--- |
| **Target Module** | `Sv32_PTW` (Subsystem: `Memory`) |
| **Specification Sources** | `docs/rtl_docs_db/Memory/Sv32_PTW.json`, `docs/RTL_Documentation.pdf` |
| **Layered C++ Testbench** | `verif/Memory/Sv32_PTW/Sv32_PTW_tb.cpp` |
| **Representative I/O Trace** | `verif/Memory/Sv32_PTW/Sv32_PTW.trace` (Seed `0x37FF4AF4`) |
| **Regression Summary JSON** | `verif/Memory/Sv32_PTW/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` (19/19 functional coverage bins goal-met) |
| **Overall Verdict** | **PASS** (10/10 seeds passed, 2,256 sequences verified, 0 failures) |

---

## 2. Layered Testbench Architecture

The testbench (`verif/Memory/Sv32_PTW/Sv32_PTW_tb.cpp`) was derived strictly from `docs/rtl_docs_db/Memory/Sv32_PTW.json` under clean-room black-box isolation:

1. **Generator (`Sv32_PTW_Generator`)**: Combines a 48-vector directed architectural suite with a seeded constrained-random generator (`dv::DvRng`, 120–220 walks per seed) across valid 4 KB / 4 MB translations, Svade permission & A/D faults, PTE encoding/structural faults, 32-bit PA subset & AXI error access faults, D-TLB/I-TLB arbitration contention, AXI4-compliant aborts, mid-flight input mutation, and mid-flight synchronous reset.
2. **Driver (`Sv32_PTW_Driver`) & AXI4 PTE Slave (`PtwAxiResponder`)**: Drives TLB miss, CSR, and phase-targeted abort pins, plus a 32-bit read-only AXI4 slave responder supporting per-level AR/R wait states (0–4 cycles) and configurable `rresp` (`OKAY`, `EXOKAY`, `SLVERR`, `DECERR`).
3. **Passive Monitors (`Sv32_PTW_InMonitor`, `Sv32_PTW_OutMonitor`)**: Strictly decoupled pin-level observers taking only `const VSv32_PTW_dv* dut`. They reconstruct walk launches (`seq_id`), AXI AR/R handshakes, abort assertions, and response pulses, enforce AXI4 AR channel stability (`dv::axi4::Axi4StabilityMonitor`), verify fixed AXI4 attributes (`arlen=0`, `arsize=2`, `arburst=1`), check response pulse mutual exclusion, and write cycle-collapsed traces to `verif/Memory/Sv32_PTW/Sv32_PTW.trace`.
4. **Checker / Scoreboard (`Sv32_PTW_Checker`)**: Independent C++ Sv32 (RISC-V Priv Spec v1.12 Svade + 32-bit PA subset) golden reference model checking exact L1/L2 PTE fetch count and physical addresses, refill payload (`vpn`, `asid`, `ppn`, `superpage`, `G/R/W/X/U/A/D`), Page Fault vs. Access Fault classification, and clean abort suppression.

---

## 3. Test Plan & Functional Coverage Summary

All **19/19** functional coverage bins met their goals across the 10-seed regression:

- **2-Level 4 KB & 1-Level 4 MB Superpage Walks**:
  - I-TLB fetch, D-TLB load, and D-TLB store refills in S-mode and U-mode (`walk/itlb_4kb_refill`, `walk/dtlb_ld_4kb_refill`, `walk/dtlb_st_4kb_refill`, `walk/superpage_4mb_refill`).
  - Verified L1 address `{satp[19:0], vpn[19:10], 2'b00}` and L2 address `{l2_pte[29:10], vpn[9:0], 2'b00}`, and verified that 4 MB superpages do not issue an L2 fetch.
- **Privilege & `mstatus` Modifiers**:
  - `mstatus_sum`: allows S-mode data access to `U=1` pages when `SUM=1`, faults when `SUM=0`, and always faults S-mode instruction fetch on `U=1` regardless of `SUM` (`priv/sum_enabled`).
  - `mstatus_mxr`: allows D-TLB loads (not stores) on execute-only (`R=0, W=0, X=1`) pages when `MXR=1` (`priv/mxr_enabled`).
  - `mstatus_mprv` & `mstatus_mpp`: applies effective privilege `MPP` to D-TLB walks when `priv_mode==M && mstatus_mprv==1` (`priv/mprv_active`).
- **Svade A/D & Structural Page Faults**:
  - `A==0` on fetch/load/store, `D==0` on store (both 4 KB and 4 MB), `V==0` at L1/L2, reserved `W && !R` at L1/L2, misaligned 4 MB superpage (`PPN[0]!=0`), non-leaf L1 pointer with reserved `D/A/U!=0`, and non-leaf PTE at L2 (`fault/itlb_page_fault`, `fault/dtlb_page_fault`).
- **32-Bit PA Subset & AXI Access Faults**:
  - Immediate Access Fault with 0 AXI fetches when `satp[21:20]!=0` (`fault/satp_hi_immediate_af`).
  - Access Fault on L1 pointer `pte[31:30]!=0`, L1 superpage `pte[31:30]!=0`, L2 leaf `pte[31:30]!=0`, and non-`OKAY` AXI `rresp` at L1 or L2 (`fault/itlb_access_fault`, `fault/dtlb_access_fault`).
- **Arbitration, Aborts, Context Latching & Reset**:
  - Strict D-TLB priority over simultaneous I-TLB miss (`arb/dtlb_over_itlb`).
  - Idle miss ignore when `itlb_abort=1` (for I-TLB) or `sfence_abort=1` (for both) (`abort/idle_ignored`).
  - AXI4-compliant aborts (`itlb_abort` on I-TLB walks, `sfence_abort` on I-TLB and D-TLB walks) across `PTW_L1_AR`, `PTW_L1_R`, `PTW_CHECK_L1`, `PTW_L2_AR`, `PTW_L2_R`, and `PTW_CHECK_L2` under AXI backpressure, plus verification that `itlb_abort` does not abort in-flight D-TLB walks (`abort/itlb_aborted`, `abort/sfence_aborted`).
  - Mid-flight input mutation verifying context latching in `PTW_IDLE`, and mid-flight synchronous reset recovery (`reset/mid_flight_reset`).

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run Sv32_PTW --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Verdict | Sequences Verified | Elapsed |
| :--- | :--- | ---: | ---: |
| `0x37FF4AF4` | PASS | 195 | 0.03s |
| `0x48A72131` | PASS | 222 | 0.03s |
| `0x62D13692` | PASS | 250 | 0.03s |
| `0x009FC944` | PASS | 222 | 0.03s |
| `0xC5D058A7` | PASS | 201 | 0.04s |
| `0x433A1721` | PASS | 213 | 0.03s |
| `0xAB9C69A0` | PASS | 196 | 0.03s |
| `0xE6D75C95` | PASS | 230 | 0.03s |
| `0x67B495BA` | PASS | 257 | 0.03s |
| `0xE2350DE5` | PASS | 270 | 0.03s |
| **Total (10/10)** | **PASS** | **2,256** | **4.20s wall** |

---

## 5. Black-Box DV Findings

No failures, protocol violations, or specification discrepancies were observed across all 10 seeds (2,256 verified walk sequences).
