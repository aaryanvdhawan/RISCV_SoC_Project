# Black-Box Design Verification Report: `PRF_INT`

- **Module**: `PRF_INT` (`Execute` Stage — 96x32-bit, 12R/8W Integer Physical Register File for 2-way SMT)
- **Specification Source**: `docs/rtl_docs_db/Execute/PRF_INT.json`
- **Testbench Source**: `verif/Execute/PRF_INT/PRF_INT_tb.cpp`
- **Representative Trace**: `verif/Execute/PRF_INT/PRF_INT.trace` (Seed `0x1595B705`)
- **Regression Summary JSON**: `verif/Execute/PRF_INT/build/regress/summary.json`
- **Verification Status**: **PASS** (`10 / 10` seeds passed, `7,078` sequences / `84,936` read-port checks, `0` failures, `154 / 154` functional coverage bins met)

---

## 1. Layered Black-Box Testbench Architecture

`verif/Execute/PRF_INT/PRF_INT_tb.cpp` implements a strictly isolated, specification-derived 4-layer Verilator C++ testbench (zero RTL inspection), updated to match the `96`-entry (`ENTRIES = 96`, `p0..p95`), `12R / 8W` specification:

1. **Generator (`PRF_INT_Generator`)**: Combines deterministic full-register sweeps across `p0..p95`, architectural corner values (`dv::INT32_CORNERS`, explicitly targeting `p1`, `p80`, and `p95`), exhaustive `8W x 12R` bypass matrices across lower and upper SMT registers (`p1, p20, p40, p60, p79, p80, p90, p95`), exhaustive 28-pair + 8-way write-collision priority suites (including `p95` all-8 collision and `p85` multi-group / back-to-back overwrite chains), `DOC_ERROR` boundary/out-of-range suites (`p0` and `96..127`), 1-cycle mid-run synchronous reset with active writes across all 8 write ports (`we = 0xFF`, covering `p1..p95`), and a seeded weighted constrained-random stress sequence (`dv::DvRng`, `dv::WeightedPicker`).
2. **Driver (`PRF_INT_Driver`)**: Assigns monotonically increasing `seq_id` values to non-reset cycles and packs/drives `reset`, `raddr` (`VlWide<3>`, 12x 7-bit), `we` (8-bit), `waddr` (`QData`, 56-bit, 8x 7-bit), and `wdata` (`VlWide<8>`, 256-bit, 8x 32-bit).
3. **Passive Pin-Level Monitor (`PRF_INT_Monitor` = `dv::SingleCycleMonitor<VPRF_INT_dv, ...>`)**: Observes **only `const VPRF_INT_dv* dut`** during the pre-posedge combinational phase (`clk = 0`) so same-cycle write-to-read bypass is genuinely checked before flip-flop commitment, with zero coupling to the Generator or Driver.
4. **Checker / Scoreboard (`PRF_INT_Checker`)**: Maintains an independent `96x32`-bit golden register file (`p0` hardwired to `0`, `p1..p95` writable, `>= 96` out-of-range), computes combinational read + highest-index 8-port bypass expectations across all 12 read ports, verifies dual-bank (`bank_a` ports `0..5` vs `bank_b` ports `6..11`) consistency, applies synchronous reset / rising-edge write updates in ascending port order (`w = 0..7`), and exports black-box functional coverage via `dv::CoverageCollector`.

---

## 2. Test Plan & Functional Coverage Summary

All `154 / 154` defined functional coverage bins met their goals on every seed (aggregated into `verif/coverage_db.json`):

| Verification Category | Scenarios Verified | Coverage Bins | Status |
| :--- | :--- | :---: | :---: |
| **Synchronous Reset** | Initial 3-cycle reset + full `p0..p95` zero sweep; mid-run 1-cycle synchronous reset with simultaneous `we=0xFF` writes across all 8 ports (`p1, p2, p20, p40, p60, p80, p94, p95`), verifying reset clears both banks and suppresses writes | 3 / 3 | PASS |
| **Dual-Bank Storage & Isolation** | All 95 writable registers `p1..p95` written via all 8 write ports (`w0..w7`) and verified identically across `bank_a` (`r0..r5`) and `bank_b` (`r6..r11`); all 16 `INT32_CORNERS` patterns tested | 16 / 16 | PASS |
| **Hardwired Zero `p0` & Out-of-Range (`DOC_ERROR`)** | Simultaneous 8-port writes to `p0` and `96..127` with same-cycle reads on all 12 ports; boundary juxtaposition `p80` & `p95` (valid) vs `p96`, `p97`, `p127`, `p0` across low and high write ports (`w0..w3`, `w6..w7`); full `p1..p95` post-OOR sweep confirming zero wrap-around/corruption | 8 / 8 | PASS |
| **Same-Cycle Write-to-Read Bypass (`8W x 12R`)** | Exhaustive cross-matrix of every write port `w0..w7` bypassing combinationally (before rising clock edge) to every read port `r0..r11` across `{p1, p20, p40, p60, p79, p80, p90, p95}`, plus `we[w]=0` suppression with matching `waddr==raddr` | 97 / 97 | PASS |
| **Write-Port Collision Priority** | All 28 `(w_lo, w_hi)` pairs confirming highest active `w` wins both same-cycle bypass and committed storage; disabled higher port (`we[hi]=0`) not masking enabled lower port; all-8-port collision on `p95` (`w7` wins); multi-group collisions (`w0/w2/w4/w6 -> p20`, `w1/w3/w5/w7 -> p85`); 8-cycle back-to-back overwrite chain on `p85` across `w0..w7` | 30 / 30 | PASS |
| **Weighted Constrained-Random Stress** | Seed-derived 350–650 cycle weighted mix of full traffic (`we` in `0x00..0xFF`), bypass-heavy, collision-heavy, `DOC_ERROR` (`p0` / `96..127` OOR), idle bank-sync reads, and random mid-run resets, followed by final full `p0..p95` bank sweep | Included above | PASS |

---

## 3. Multi-Seed Regression Results

Commands executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run PRF_INT --num-seeds 10 --vcd-on-fail
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run PRF_INT --num-seeds 10 --vcd-on-fail --io-trace --no-build
```

Results from the `--io-trace` 10-seed regression (saved to `verif/Execute/PRF_INT/build/regress/summary.json`):

| Seed | Status | Sequences Verified | Cycles | Passed | Failed | Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0x1595B705` | PASS | 702 | 728 | 702 | 0 | 0.04s |
| `0x8C22E6FB` | PASS | 651 | 690 | 651 | 0 | 0.03s |
| `0x3A1DE823` | PASS | 833 | 859 | 833 | 0 | 0.04s |
| `0x2810D30D` | PASS | 659 | 691 | 659 | 0 | 0.03s |
| `0xFBEC991A` | PASS | 826 | 860 | 826 | 0 | 0.04s |
| `0xCE847151` | PASS | 683 | 717 | 683 | 0 | 0.03s |
| `0xA9505343` | PASS | 767 | 801 | 767 | 0 | 0.03s |
| `0x79F14812` | PASS | 645 | 667 | 645 | 0 | 0.03s |
| `0x920C052A` | PASS | 686 | 714 | 686 | 0 | 0.04s |
| `0x96DB8033` | PASS | 626 | 643 | 626 | 0 | 0.04s |
| **Total (10 Seeds)** | **PASS** | **7,078** | **7,370** | **7,078** | **0** | **0.09s** |

*(Initial clean-compile 10-seed regression via `dv_manager.py run PRF_INT --num-seeds 10 --vcd-on-fail` also passed `10 / 10` seeds across `7,676` sequences / `92,112` read-port checks with `0` failures and `154 / 154` coverage bins met.)*

---

## 4. Black-Box DV Findings

**None.** All `7,078` sequences (`84,936` individual 32-bit read-port comparisons) in the traced regression — plus `7,676` sequences (`92,112` read-port comparisons) in the initial build regression — matched the documented `96x32-bit`, `12R / 8W` specification in `docs/rtl_docs_db/Execute/PRF_INT.json` with zero functional, bypass, priority, bank-consistency, reset, or out-of-range discrepancies.
