# Black-Box Design Verification Report: `PRF_INT`

- **Module**: `PRF_INT` (`Execute` Stage — 80x32-bit, 12R/7W Integer Physical Register File)
- **Specification Source**: `docs/rtl_docs_db/Execute/PRF_INT.json`
- **Testbench Source**: `verif/Execute/PRF_INT/PRF_INT_tb.cpp`
- **Representative Trace**: `verif/Execute/PRF_INT/PRF_INT.trace` (Seed `0x19A6E337`)
- **Regression Summary JSON**: `verif/Execute/PRF_INT/build/regress/summary.json`
- **Verification Status**: **PASS** (`10 / 10` seeds passed, `7,333` sequences / `87,996` read-port checks, `0` failures, `134 / 134` functional coverage bins met)

---

## 1. Layered Black-Box Testbench Architecture

`verif/Execute/PRF_INT/PRF_INT_tb.cpp` implements a strictly isolated, specification-derived 4-layer Verilator C++ testbench (zero RTL inspection):

1. **Generator (`PRF_INT_Generator`)**: Combines deterministic directed sweeps, architectural corner values (`dv::INT32_CORNERS`), exhaustive `7W x 12R` bypass matrices, exhaustive 21-pair + 7-way write-collision priority suites, `DOC_ERROR` boundary/out-of-range suites, 1-cycle mid-run synchronous reset with active writes, and a seeded weighted constrained-random stress sequence (`dv::DvRng`, `dv::WeightedPicker`).
2. **Driver (`PRF_INT_Driver`)**: Assigns monotonically increasing `seq_id` values to non-reset cycles and packs/drives `reset`, `raddr` (`VlWide<3>`, 12x 7-bit), `we` (7-bit), `waddr` (`QData`, 7x 7-bit), and `wdata` (`VlWide<7>`, 7x 32-bit).
3. **Passive Pin-Level Monitor (`PRF_INT_Monitor` = `dv::SingleCycleMonitor<VPRF_INT_dv, ...>`)**: Observes **only `const VPRF_INT_dv* dut`** during the pre-posedge combinational phase (`clk = 0`) so same-cycle write-to-read bypass is genuinely checked before flip-flop commitment, with zero coupling to the Generator or Driver.
4. **Checker / Scoreboard (`PRF_INT_Checker`)**: Maintains an independent 80x32-bit golden register file (`p0` hardwired to `0`), computes combinational read + highest-index 7-port bypass expectations across all 12 read ports, verifies dual-bank (`bank_a` ports `0..5` vs `bank_b` ports `6..11`) consistency, applies synchronous reset / rising-edge write updates in ascending port order (`w = 0..6`), and exports black-box functional coverage via `dv::CoverageCollector`.

---

## 2. Test Plan & Functional Coverage Summary

All `134 / 134` defined functional coverage bins met their goals on every seed (aggregated into `verif/coverage_db.json`):

| Verification Category | Scenarios Verified | Coverage Bins | Status |
| :--- | :--- | :---: | :---: |
| **Synchronous Reset** | Initial 3-cycle reset + full `p0..p79` zero sweep; mid-run 1-cycle synchronous reset with simultaneous `we=0x7F` writes (verifying reset clears both banks and suppresses writes) | 3 / 3 | PASS |
| **Dual-Bank Storage & Isolation** | All 79 writable registers `p1..p79` written via all 7 write ports (`w0..w6`) and verified identically across `bank_a` (`r0..r5`) and `bank_b` (`r6..r11`); all 16 `INT32_CORNERS` patterns tested | 15 / 15 | PASS |
| **Hardwired Zero `p0` & Out-of-Range (`DOC_ERROR`)** | Simultaneous 7-port writes to `p0` and `80..127` with same-cycle reads on all 12 ports; boundary juxtaposition `p79` vs `p80` vs `p127`; full `p1..p79` post-OOR sweep confirming zero wrap-around/corruption | 8 / 8 | PASS |
| **Same-Cycle Write-to-Read Bypass (`7W x 12R`)** | Exhaustive cross-matrix of every write port `w0..w6` bypassing combinationally (before rising clock edge) to every read port `r0..r11`, plus `we[w]=0` suppression with matching `waddr==raddr` | 85 / 85 | PASS |
| **Write-Port Collision Priority** | All 21 `(w_lo, w_hi)` pairs confirming highest active `w` wins both same-cycle bypass and committed storage; disabled higher port (`we[hi]=0`) not masking enabled lower port; all-7-port collision on `p79`; multi-group collisions; 4-cycle back-to-back overwrite chain | 23 / 23 | PASS |
| **Weighted Constrained-Random Stress** | Seed-derived 350–650 cycle weighted mix of full traffic, bypass-heavy, collision-heavy, `DOC_ERROR` (`p0`/OOR), idle bank-sync reads, and random mid-run resets, followed by final full-bank sweep | Included above | PASS |

---

## 3. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run PRF_INT --num-seeds 10 --vcd-on-fail --io-trace --no-build
```

| Seed | Status | Sequences Verified | Cycles | Passed | Failed | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0x19A6E337` | PASS | 818 | 845 | 818 | 0 | 0.03s |
| `0xD0C1081C` | PASS | 611 | 627 | 611 | 0 | 0.03s |
| `0x990B1598` | PASS | 804 | 828 | 804 | 0 | 0.03s |
| `0x5C8A508A` | PASS | 803 | 828 | 803 | 0 | 0.04s |
| `0x61C684BB` | PASS | 713 | 740 | 713 | 0 | 0.03s |
| `0xBFCD33B0` | PASS | 747 | 780 | 747 | 0 | 0.03s |
| `0x71CA3995` | PASS | 597 | 617 | 597 | 0 | 0.03s |
| `0xE957796B` | PASS | 835 | 868 | 835 | 0 | 0.03s |
| `0x0F9BECB6` | PASS | 665 | 685 | 665 | 0 | 0.03s |
| `0xC35C9AF8` | PASS | 740 | 756 | 740 | 0 | 0.02s |
| **Total (10 Seeds)** | **PASS** | **7,333** | **7,574** | **7,333** | **0** | **0.09s** |

*(Initial build + first 10-seed regression also passed 10/10 seeds across 6,737 sequences with 0 failures.)*

---

## 4. Black-Box DV Findings

**None.** All `7,333` sequences (`87,996` individual 32-bit read-port comparisons) across all 10 randomized seeds matched the documented specification in `docs/rtl_docs_db/Execute/PRF_INT.json` with zero functional, bypass, priority, bank-consistency, reset, or out-of-range discrepancies.
