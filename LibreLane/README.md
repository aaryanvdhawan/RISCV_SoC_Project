# ASIC Implementation Runs (`LibreLane/`)

Per-module RTL-to-GDSII runs (Yosys / OpenROAD via LibreLane) targeting the **Sky130** PDK. Return to the [main README](../readme.md).

## Layout

`LibreLane/<Module>/{test_run,run}/` holds the generated `config.yaml`, synthesis, PnR, and signoff outputs (`test_run/` is git-ignored; `run/` holds promoted production signoff runs). Custom SDC and pin-order constraints live in `LibreLane/constraints/`.

## Running

Both single-module `./flow.py librelane` (1-row dashboard + live log tail strip) and `./flow.py batch` run on top of [`scripts/batch_ui.py`](../scripts/batch_ui.py) (`-j 2` default, fail-fast on hard crashes, `-v`/`--verbose` for raw output):

```bash
# Single module: Tier 1 (fast Mid-PnR + CTS estimate) or Tier 2 (full 9-corner RTL-to-GDSII)
./flow.py librelane L1D_Cache_64 --tier1 --sky130-sram --tag p4d_l1d
./flow.py librelane RV32M --tier2 --prod --tag p4d_rv32m -v

# Parallel batch PPA across Phase 4 modules or leaf macros (-j 2 default; TIMING is a warning unless --fail-on-timing)
./flow.py batch --preset phase4 --tier1 -j 2 --tag p4d_tier1 --no-fail-fast
./flow.py batch ACU_Core FMA_Core DIV_SQRT_Core RV32M --tier2 --test -j 2 --tag p4d_leaf_t2
```

`--test` writes to `test_run/`, `--prod` to `run/`. Full option list: [`scripts/README.md`](../scripts/README.md).

## Verified Sky130 Phase 4D Baseline (`100 MHz` Target @ `nom_tt_025C_1v80`)

| Block | Flow Stage | Stdcells | Stdcell Area | `r2r` Slack (Fmax) | Overall WNS (Fmax) |
| :--- | :--- | ---: | ---: | :---: | :---: |
| **`RV32M`** | **Tier 2 Full GDSII** | 9,723 | 98.0k µm² | **+2.34 ns (130.5 MHz)** | **+0.50 ns (105.2 MHz)** *(9-corner PASS)* |
| **`ACU_Core`** | Tier 2 Full GDSII | 11,227 | 94.2k µm² | **+4.27 ns (174.4 MHz)** | **0.00 ns (100+ MHz)** *(DRC/LVS PASS)* |
| **`FMA_Core`** | Tier 2 Full GDSII | 50,316 | 386.9k µm² | **+0.61 ns (106.5 MHz)** | **0.00 ns (100+ MHz)** *(DRC/LVS/Ant PASS)* |
| **`DIV_SQRT_Core`** | Tier 2 Full GDSII | 9,554 | 79.5k µm² | **+3.44 ns (152.3 MHz)** | **0.00 ns (100+ MHz)** *(DRC/LVS/Ant PASS)* |
| **`L1D_Cache_64`** *(4-MSHR)* | Mid-PnR + CTS | 16,215 | 197.9k µm² | **+0.96 ns (110.6 MHz)** | **+0.96 ns (110.6 MHz)** *(PASS)* |
| **`L1I_Cache`** *(4 KB 128b)* | Mid-PnR + CTS | 21,503 | 265.0k µm² | **+6.37 ns (275.6 MHz)** | −0.84 ns (`reg2out` only) |
| **`L2_Cache`** *(16 KB PIPT)* | Mid-PnR + CTS | — | 378.5k µm² | **+3.16 ns (146.1 MHz)** | **+2.63 ns (135.6 MHz)** *(9 OpenRAMs)* |
| **`FetchBuffer`** | Mid-PnR + CTS | 13,757 | 161.5k µm² | **+6.45 ns (281.9 MHz)** | **+2.57 ns (134.6 MHz)** *(PASS)* |
| **`BranchPredictor`** | Mid-PnR + CTS | 26,267 | 313.7k µm² | **0 R2R viol (>100 MHz)** | −0.96 ns (`+0.28 ns` Pre-PnR) |
| **`IssueQueue`** *(20e/5I)* | Mid-PnR + CTS | 32,923 | 336.8k µm² | **+0.13 ns (101.3 MHz)** | `in2out` `flush_all` fixed |
| **`ROB`** *(64e/9-WB)* | Mid-PnR + CTS | 58,452 | 646.0k µm² | **+0.89 ns (109.8 MHz)** | −2.19 ns (`reg2out` only) |
| **`PRF_INT`** *(80×32, 16R/10W)* | Mid-PnR + CTS | 80,395 | 997.2k µm² | **+8.74 ns (795.4 MHz)** | −0.82 ns (`in2out` only; trim on `ipc_opt`) |
| **`PRF_FP`** *(64×64, 6R/3W)* | Mid-PnR + CTS | 32,739 | 425.2k µm² | — | **+1.56 ns (118.5 MHz)** *(PASS)* |
| **`LSQ`** *(8 LQ + 8 SQ)* | Mid-PnR + CTS | 19,414 | 214.4k µm² | **+0.17 ns (101.7 MHz)** | −5.47 ns (`reg2out`) |
| **`INT_ExecCluster`** | Mid-PnR + CTS | 47,219 | 473.8k µm² | **+0.00 ns (100.0 MHz)** | **+0.00 ns (100.0 MHz)** *(PASS)* |

For full historical baselines and the Phase 4D/4.5 hardening plan, see [`.agents/CONTEXT.md`](../.agents/CONTEXT.md) and [`.agents/plans/step4d_phase4d_100mhz_timing_closure_plan.md`](../.agents/plans/step4d_phase4d_100mhz_timing_closure_plan.md).
