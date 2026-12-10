# Black-Box Design Verification Report: `TLB`

## 1. Overview & Verification Artifacts

- **Module Under Test**: `TLB` (Stage/Category: `Memory`, default parameterization: `ENTRIES = 16`, `IS_ITLB = 1'b0` Data TLB)
- **Specification Sources**:
  - `docs/rtl_docs_db/Memory/TLB.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench**: `verif/Memory/TLB/TLB_tb.cpp`
- **Representative Cycle-Collapsed Trace**: `verif/Memory/TLB/TLB.trace` (seed `0xC9CF3591`)
- **Regression Summary JSON**: `verif/Memory/TLB/build/regress/summary.json`
- **Coverage Database**: `verif/coverage_db.json`

## 2. Layered Black-Box Testbench Architecture

`verif/Memory/TLB/TLB_tb.cpp` implements a decoupled 4-component black-box verification environment derived strictly from `docs/rtl_docs_db/Memory/TLB.json`:

1. **Generator (`TLB_Generator`)**: Produces directed vectors, exhaustive permission/Svade matrices, Tree-PLRU eviction sequences, all 4 RISC-V `SFENCE.VMA` modes, priority/reset corner cases, and seeded constrained-random stress sequences (`dv::DvRng`, `dv::WeightedPicker`).
2. **Driver (`TLB_Driver`)**: Drives physical DUT input pins (`reset`, `req_*`, `satp`, `priv_mode`, `mstatus_*`, `refill_*`, `sfence_*`) cycle-by-cycle.
3. **Passive Monitors (`TLB_InMonitor`, `TLB_OutMonitor`)**: Strictly passive `const VTLB_dv*` pin-level observers with zero coupling to the Driver or Generator. `TLB_InMonitor` assigns monotonically increasing `seq_id` values on active cycles and reconstructs `TLB_InTx`; `TLB_OutMonitor` samples `tlb_hit`, `tlb_miss`, `pa_ppn`, and `page_fault` into `TLB_OutTx`.
4. **Checker / Scoreboard (`TLB_Checker`)**: Independent C++17 Sv32 D-TLB golden reference model implementing effective privilege (`MPRV`/`MPP`), 0-cycle Bare-mode bypass, 16-entry parallel CAM matching (4 KB pages + 4 MB superpages + 9-bit ASID + Global `G`), Sv32 + Svade permission and A/D checking (`R`/`W`/`X`/`U`/`A`/`D`, `SUM`, `MXR`), duplicate-overwrite / invalid-first / 15-bit binary Tree-PLRU replacement, and 4-mode `SFENCE.VMA` invalidation with priority over `refill_valid`.

## 3. Test Plan & Functional Coverage

All **29 / 29** black-box functional coverage bins met their target goals across the 10-seed regression:

| Verification Category | Covered Scenarios |
| :--- | :--- |
| **Reset & Idle** | Post-reset empty TLB misses, `req_valid=0` idle invariants (`tlb_hit=0`, `tlb_miss=0`, `page_fault=0`), mid-stream synchronous reset clearing all entries and PLRU state |
| **0-Cycle Bare-Mode Bypass** | `satp.MODE=0` across M/S/U modes; `satp.MODE=1` in M-mode with `MPRV=0`; M-mode with `MPRV=1, MPP=M`; 0-cycle `pa_ppn = req_va[31:12]` |
| **Effective Privilege (`MPRV`/`MPP`)** | M-mode with `MPRV=1` redirecting to `MPP=S` and `MPP=U` translated lookups; `MPRV=1` ignored when `priv_mode` is S or U |
| **4 KB & 4 MB CAM Translation** | 4 KB exact VPN[1:0] + ASID match/mismatch, Global (`G=1`) cross-ASID match, 4 MB superpage (`superpage=1`) VPN[0] wildcard matching and `{ppn[19:10], req_va[21:12]}` PPN synthesis |
| **Sv32 + Svade Permissions (D-TLB)** | Exhaustive sweep across Load/Store, S/U/`MPRV(S)`/`MPRV(U)`, `R/W/X/U/A/D`, `SUM=0/1`, and `MXR=0/1` (including `MXR` enabling XO loads while keeping XO stores faulting, `A=0` faulting both loads and stores, `D=0` faulting stores only, and `tlb_hit=1, tlb_miss=0, page_fault=1` on all permission/A/D faults) |
| **Allocation & Tree-PLRU** | Duplicate entry in-place overwrite (updating PPN and A/D bits without extra slot allocation), invalid-first slot reuse after selective `SFENCE.VMA`, and 15-bit binary Tree-PLRU eviction with interleaved CAM-hit MRU updates |
| **4-Mode `SFENCE.VMA` & Priority** | Mode 1 (`rs1=0, rs2=0`: flush all), Mode 2 (`rs1=0, rs2!=0`: flush non-global ASID, preserve global), Mode 3 (`rs1!=0, rs2=0`: flush all matching VA including global & superpages), Mode 4 (`rs1!=0, rs2!=0`: flush non-global matching VA+ASID), and simultaneous `sfence_valid=1` + `refill_valid=1` verifying refill suppression |
| **Constrained-Random Stress** | 10 independent randomized seeds mixing hot/cold lookups, bare-mode transitions, 4 KB/4 MB refills, negative PTE encodings (`R=0, W=1`), all 4 `SFENCE.VMA` modes, simultaneous `sfence+refill`, idle bubbles, and mid-stream resets |

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run TLB --num-seeds 10 --vcd-on-fail --io-trace
```

- **Status**: **PASS**
- **Seeds Run**: `10 / 10`
- **Seeds Passed**: `10`
- **Seeds Failed**: `0`
- **Total Sequences Verified**: `10,264`
- **Functional Coverage**: `29 / 29` bins goal-met

| Seed | Verdict | Sequences Verified | Runtime |
| :--- | :---: | ---: | ---: |
| `0xC9CF3591` | PASS | 993 | 0.02s |
| `0x3518BE2D` | PASS | 1,018 | 0.02s |
| `0xE86066FA` | PASS | 878 | 0.03s |
| `0x48CC812A` | PASS | 1,094 | 0.03s |
| `0x3CA15832` | PASS | 1,067 | 0.03s |
| `0x5EE72EB0` | PASS | 956 | 0.02s |
| `0x60959B84` | PASS | 1,067 | 0.02s |
| `0x9D04D54A` | PASS | 1,108 | 0.02s |
| `0x8F2E9BA7` | PASS | 937 | 0.03s |
| `0xB43A1520` | PASS | 1,146 | 0.02s |

## 5. Black-Box DV Findings

None. All 10,264 verified sequences across 10 randomized seeds matched the documented `TLB` specification with zero discrepancies.
