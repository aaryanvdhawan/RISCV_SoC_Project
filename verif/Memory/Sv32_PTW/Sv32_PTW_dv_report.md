# Black-Box Design Verification Report: `Sv32_PTW`

## 1. Verification Metadata & Artifacts

| Item | Path / Value |
| :--- | :--- |
| **Target Module** | `Sv32_PTW` (Subsystem: `Memory`, 2-Way SMT Hart-Tagged) |
| **Specification Sources** | `docs/rtl_docs_db/Memory/Sv32_PTW.json`, `docs/RTL_Documentation.pdf` |
| **Layered C++ Testbench** | `verif/Memory/Sv32_PTW/Sv32_PTW_tb.cpp` |
| **Representative I/O Trace** | `verif/Memory/Sv32_PTW/Sv32_PTW.trace` (Seed `0x0DD8A60B`) |
| **Regression Summary JSON** | `verif/Memory/Sv32_PTW/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` (31/31 functional coverage bins goal-met) |
| **Overall Verdict** | **PASS** (10/10 seeds passed, 2,965 sequences verified, 0 failures) |

---

## 2. Layered Testbench Architecture

The testbench (`verif/Memory/Sv32_PTW/Sv32_PTW_tb.cpp`) was updated strictly from `docs/rtl_docs_db/Memory/Sv32_PTW.json` under clean-room black-box isolation to verify the 2-way SMT hart-tagged `Sv32_PTW` specification:

1. **Generator (`Sv32_PTW_Generator`)**: Combines a comprehensive directed 2-way SMT & Sv32 architectural suite with a seeded constrained-random generator (`dv::DvRng`, 140–220 walks per seed) across both harts (`0` and `1`), valid 4 KB / 4 MB translations, Svade permission & A/D faults, PTE structural faults, 32-bit PA subset & AXI error access faults, D-TLB/I-TLB arbitration (including abort-gated fallback), per-hart AXI4-compliant aborts (`itlb_abort[1:0]`, `dtlb_abort[1:0]`, `sfence_abort[1:0]`), sibling-hart & cross-TLB abort isolation, mid-flight dual-hart context mutation, back-to-back hart switching, and mid-flight synchronous reset.
2. **Driver (`Sv32_PTW_Driver`) & AXI4 PTE Slave (`dv::axi4::Axi4ReadSlave32`)**: Drives per-hart request tags (`itlb_hart`, `dtlb_hart`), packed dual-hart CSR context slices (`satp_h`, `priv_mode_h`, `mstatus_sum_h`, `mstatus_mxr_h`, `mstatus_mprv_h`, `mstatus_mpp_h`), and per-hart abort vectors (`itlb_abort[1:0]`, `dtlb_abort[1:0]`, `sfence_abort[1:0]`), backed by `Axi4ReadSlave32` with configurable wait profiles (`AXI_FAST`, `AXI_FIXED`, `AXI_RAND_BP`), idle `rresp` noise, and per-level `FaultRule` injection (`EXOKAY`, `SLVERR`, `DECERR`).
3. **Passive Pin Monitors (`Sv32_PTW_InMonitor`, `Sv32_PTW_OutMonitor`)**: Strictly decoupled pin-level observers connected only to `const VSv32_PTW_dv* dut`. They independently reconstruct walk launches (`seq_id`), selected hart context, observed AXI4 AR/R beats, `ptw_active_hart` invariant checking on every busy cycle, `resp_hart` tagging, response pulse mutual exclusion, AXI4 AR channel stability (`dv::axi4::Axi4StabilityMonitor`) and fixed attributes (`arlen=0`, `arsize=2`, `arburst=1`), and AXI4-compliant abort drain (`ar_cnt == r_cnt`).
4. **Checker / Scoreboard (`Sv32_PTW_Checker`)**: Independent C++ Sv32 (RISC-V Privileged Spec v1.12 Svade + 32-bit PA subset) golden reference model driven purely by passively observed launch pins and AXI4 R-channel beats. Verifies exact L1/L2 fetch count and physical addresses, `resp_hart`, refill payload (`vpn`, `asid`, `ppn`, `superpage`, `G/R/W/X/U/A/D`), Page Fault vs. Access Fault classification, and clean abort suppression, while writing cycle-collapsed traces to `verif/Memory/Sv32_PTW/Sv32_PTW.trace`.

---

## 3. Test Plan & Functional Coverage Summary

All **31/31** functional coverage bins met their goals across the 10-seed regression:

- **2-Way SMT Hart Tagging & Context Isolation**:
  - Full 4 KB & 4 MB walks on both Hart 0 and Hart 1 with adversarial contrasting sibling context (`satp_h`, `priv_mode_h`, `mstatus_*_h`), verifying `ptw_active_hart == walk_hart` on every busy cycle and `resp_hart == walk_hart` on every refill/fault pulse (`walk/hart0_walk`, `walk/hart1_walk`, `smt/hart0_to_hart1_switch`, `smt/hart1_to_hart0_switch`, `smt/back_to_back_launch`).
  - Verified independent per-hart `SUM`, `MXR`, `MPRV`/`MPP`, and `satp[21:20]` behavior when the sibling hart holds opposite settings (`priv/mode_s`, `priv/mode_u`, `priv/mprv_active`, `priv/sum_enabled`, `priv/mxr_enabled`).
- **2-Level 4 KB & 1-Level 4 MB Superpage Walks**:
  - I-TLB fetch, D-TLB load, and D-TLB store refills in S-mode and U-mode (`walk/itlb_4kb_refill`, `walk/dtlb_ld_4kb_refill`, `walk/dtlb_st_4kb_refill`, `walk/superpage_4mb_refill`), verifying L1 `{satp[19:0], vpn[19:10], 2'b00}` and L2 `{l2_pte[29:10], vpn[9:0], 2'b00}` fetch addresses and `axi/r_backpressure_completed`.
- **Svade A/D & Structural Page Faults**:
  - `A==0` on fetch/load/store, `D==0` on store (4 KB & 4 MB), `D==0, A==1` allowed on load/fetch, `V==0` at L1/L2, reserved `W && !R` at L1/L2, misaligned 4 MB superpage (`PPN[0]!=0`), non-leaf L1 pointer reserved `D/A/U!=0` individually (and `G==1` with `D/A/U==0` accepted as valid pointer), and non-leaf PTE at L2 (`fault/itlb_page_fault`, `fault/dtlb_page_fault`).
- **32-Bit PA Subset & AXI Access Faults**:
  - Immediate Access Fault (0 AXI fetches) on `sel_satp[21:20]!=0` for both harts (`fault/satp_hi_immediate_af`), Access Fault on L1 pointer/superpage and L2 leaf `pte[31:30]!=0`, Access Fault on AXI `rresp!=OKAY` (`EXOKAY`/`SLVERR`/`DECERR`) at L1/L2, and immunity to idle `rresp` noise (`fault/itlb_access_fault`, `fault/dtlb_access_fault`).
- **2-Way SMT Arbitration, Per-Hart Aborts, Isolation & Reset**:
  - Strict D-TLB priority over simultaneous I-TLB miss across same and different harts (`arb/dtlb_over_itlb`), plus abort-gated fallback where an aborted D-TLB miss allows a simultaneous valid I-TLB miss to launch (`arb/dtlb_aborted_itlb_wins`).
  - Idle-ignored aborts (`dtlb_abort[h]`, `itlb_abort[h]`, `sfence_abort[h]`) and non-blocking sibling/cross-TLB aborts at launch (`abort/idle_ignored`, `abort/idle_sib_nonblocking`).
  - AXI4-compliant per-hart aborts (`itlb_abort[h]`, `dtlb_abort[h]`, `sfence_abort[h]`) across all 7 active FSM states (`PTW_L1_AR`, `PTW_L1_R`, `PTW_CHECK_L1`, `PTW_L2_AR`, `PTW_L2_R`, `PTW_CHECK_L2`, and same-cycle `PTW_RESP` suppression including immediate `satp[21:20]!=0` AF) (`abort/itlb_aborted`, `abort/dtlb_aborted`, `abort/sfence_aborted`, `abort/resp_cycle_suppressed`).
  - Verified sibling-hart abort isolation (`sfence_abort[~h]`, `itlb_abort[~h]`, `dtlb_abort[~h]`) and same-hart cross-TLB abort isolation (`itlb_abort[h]` during D-TLB walk, `dtlb_abort[h]` during I-TLB walk) never cancel or suppress the active walk (`smt/sib_abort_isolated`, `smt/cross_tlb_abort_isolated`).
  - Mid-flight dual-hart context input mutation and mid-flight synchronous reset recovery on both harts (`reset/mid_flight_reset`).

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run Sv32_PTW --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Verdict | Sequences Verified | Elapsed |
| :--- | :--- | ---: | ---: |
| `0x0DD8A60B` | PASS | 289 | 0.04s |
| `0x49D4C39E` | PASS | 301 | 0.02s |
| `0x3B50F18A` | PASS | 308 | 0.02s |
| `0x7ED3DE26` | PASS | 301 | 0.04s |
| `0xE1ECC371` | PASS | 263 | 0.03s |
| `0x8E0BD5AB` | PASS | 324 | 0.04s |
| `0x599A8717` | PASS | 288 | 0.03s |
| `0x8CBCEE7E` | PASS | 334 | 0.02s |
| `0x07E35A0C` | PASS | 275 | 0.04s |
| `0x579C2437` | PASS | 282 | 0.03s |
| **Total (10/10)** | **PASS** | **2,965** | **4.91s wall** |

---

## 5. Black-Box DV Findings

No failures, AXI4 protocol violations, SMT hart-isolation bugs, or specification discrepancies were observed across all 10 seeds (2,965 verified walk sequences).
