# Black-Box Design Verification Report: `BranchPredictor`

- **Module**: `BranchPredictor` (Stage: `Fetch`)
- **Verification Mode**: Strict Clean-Room Black-Box DV (no RTL source files inspected)
- **Specification Source**: `docs/rtl_docs_db/Fetch/BranchPredictor.json`
- **Testbench**: `verif/Fetch/BranchPredictor/BranchPredictor_tb.cpp`
- **Representative Trace**: `verif/Fetch/BranchPredictor/BranchPredictor.trace`
- **Regression Summary JSON**: `verif/Fetch/BranchPredictor/build/regress/summary.json`
- **Coverage Database**: `verif/coverage_db.json`
- **Overall Status**: **PASS** (`10 / 10` seeds passed, `12,395` active sequences verified, `0` failures, `58 / 58` functional coverage bins goal-met)

---

## 1. Layered Testbench Architecture

`verif/Fetch/BranchPredictor/BranchPredictor_tb.cpp` implements the 4-component decoupled black-box DV architecture using shared `verif/common/` infrastructure:

1. **Generator (`BranchPredictor_Generator`)**: Combines a deterministic directed & corner verification suite (sections D1–D10) with a seeded weighted constrained-random stress bank (`dv::DvRng`, `dv::WeightedPicker`, seed-derived test length in `[600, 1400]` cycles plus periodic mid-flight resets).
2. **Driver (`BranchPredictor_Driver`)**: Drives all 28 non-clock DUT input pins (`reset`, `fetch_*`, `ckpt_save_*`, `upd_*`, `comm_*`, `trap_flush_*`) on `clk = 0` before each rising edge and assigns monotonic `seq_id` values to active cycles.
3. **Passive Pin-Level Monitor (`BranchPredictor_Monitor`)**: Instantiates `dv::SingleCycleMonitor<VBranchPredictor_dv, BranchPredictor_InTx, BranchPredictor_OutTx, BranchPredictor_PinAdapter>` connected strictly to `const VBranchPredictor_dv* dut` with zero coupling to the Generator or Driver. Samples inputs and combinational outputs prior to the rising clock edge and logs cycle-collapsed activity to `verif/Fetch/BranchPredictor/BranchPredictor.trace` via `dv::CycleTraceLogger`.
4. **Checker / Scoreboard (`BranchPredictor_Checker`)**: Implements an independent C++ golden reference model derived exclusively from `docs/rtl_docs_db/Fetch/BranchPredictor.json`, modeling the 2-way 64-set BTB with 1-bit PLRU, 256×4 Gshare PHT (initialized to `2'b01`), 8-entry circular RAS, 4-slot checkpoint table, committed GHR/RAS state, and strict 3-level recovery priority. Verifies all 9 combinational outputs (`pred_btb_hit`, `pred_taken`, `pred_br_offset`, `pred_br_type`, `pred_target`, `pred_valid_mask`, `pred_ghr_out`, `pred_ras_tos_out`, `pred_ras_cnt_out`) on every active and idle cycle, and tracks 58 black-box functional coverage bins via `dv::CoverageCollector`.

---

## 2. Test Plan & Verified Coverage

All **58 / 58** registered black-box functional coverage bins met their goals across the 10-seed regression:

| Verification Area | Documented Behaviors & Corner Cases Verified | Coverage Bins |
| :--- | :--- | :--- |
| **Reset & Idle Behavior** | Initial synchronous active-high reset; mid-flight reset with all enables high; `fetch_valid=0` idle outputs (`pred_btb_hit=0`, `pred_taken=0`, `pred_br_offset=3`, `pred_br_type=COND`, `pred_valid_mask=0`, next-16B `pred_target`, live `pred_ghr/ras_*_out`) | `reset/initial`, `reset/midflight`, `fetch/idle_valid0` |
| **4-Wide Fetch-Block Lookup & Masking** | Starting offsets `pc[3:2] = 0..3`; BTB eligibility filter `btb_offset >= fetch_pc[3:2]`; earliest-branch selection across both way orders (`Way 0 < Way 1` and `Way 1 < Way 0`, including NT-COND beating later JAL); `pred_valid_mask` truncation after predicted-taken branch; 32-bit PC fall-through wraparound (`0xFFFFFFF0..FC -> 0x00000000`); misaligned `pc[1:0]` low-bit immunity; stalled fetch (`fetch_advance=0`) | `fetch/start_off_0..3`, `fetch/btb_miss`, `fetch/btb_hit_way0..1`, `fetch/dual_way_w0_wins`, `fetch/dual_way_w1_wins`, `fetch/pc_wrap_fallthrough`, `fetch/misaligned_low_bits`, `fetch/no_advance_stall` |
| **BTB Allocation, In-Place Update & PLRU** | Never-taken `BR_COND` miss non-allocation; Way 0 then Way 1 allocation; 1-bit PLRU victim selection (`evict_way0_plru`, `evict_way1_plru`); in-place update on exact `(tag, offset)` match on Way 0 & Way 1; `!upd_valid` gating of `fetch_advance` PLRU touch; tag MSB & set 0/63 boundaries | `btb/alloc_way0..1`, `btb/evict_way0_plru`, `btb/evict_way1_plru`, `btb/inplace_update_way0..1`, `btb/nt_cond_miss_no_alloc`, `btb/fetch_plru_touch` |
| **1024-Entry Gshare PHT** | Reset initialization to `2'b01` (weakly NT); 2-bit saturating increment/decrement (`00` floor, `11` ceiling); `BR_COND` taken/NT predictions; unconditional `BR_JAL`/`BR_CALL`/`BR_RET` always taken and non-updating of PHT; full 10-bit GHR shift & XOR indexing (`pc[11:4] ^ ghr[9:2]`, `hit_off ^ ghr[1:0]`) across all 10 GHR bits | `pred/cond_taken`, `pred/cond_not_taken`, `pred/jal_taken`, `pred/call_taken`, `gshare/sat_up_3`, `gshare/sat_down_0`, `gshare/non_cond_no_pht_upd` |
| **8-Entry Circular RAS** | Empty-RAS `BR_RET` fallback to `{hit_target, 2'b00}` without underflow; nested `BR_CALL` push `{pc[31:4], hit_off, 2'b00} + 4` including 32-bit wrap (`0xFFFFFFFC + 4 = 0x00000000`); saturation at `RAS_DEPTH=8` and circular wrap (>8 calls); LIFO unwind; preservation of entries below `comm_ras_tos` across `trap_flush_valid` | `pred/ret_ras_hit`, `pred/ret_ras_empty_fallback`, `ras/push_wrap_sat8`, `ras/pop_normal`, `ras/pop_empty_no_underflow` |
| **4-Slot Checkpoints & Mispredict Recovery** | Saving and rolling back all 4 checkpoint slots (`ckpt_save_id = 0..3`); direct rollback (`upd_use_ckpt = 0`) for `BR_COND`, `BR_JAL`, `BR_CALL`, `BR_RET` (empty and non-empty RAS); same-cycle `ckpt_save_en` + `upd_mispred` targeting the same `ckpt_id` (reads pre-edge checkpoint while updating slot) | `ckpt/save_slot_0..3`, `ckpt/rollback_slot_0..3`, `mispred/direct_cond`, `mispred/direct_jal`, `mispred/direct_call`, `mispred/direct_ret`, `mispred/same_cycle_ckpt_rw` |
| **Commit, Precise Trap & 3-Level Priority** | In-order `comm_valid` updates (`BR_COND`, `BR_JAL`, `BR_CALL` sat at 8, `BR_RET` empty floor); `trap_flush_valid` alone and with same-cycle `comm_valid`; strict 3-level collision (`trap_flush > upd_mispred > fetch_advance`); BTB/Gshare training continuing during `trap_flush_valid`; non-mispredict `upd_valid` allowing same-cycle `fetch_advance`; `NUM_HARTS=1` hart-ID clamping (`*_hart=1`) | `comm/cond`, `comm/jal`, `comm/call_sat8`, `comm/ret_empty`, `priority/trap_only`, `priority/trap_plus_comm`, `priority/trap_over_mispred_and_fetch`, `priority/mispred_over_fetch`, `priority/nomispred_fetch_advances`, `corner/hart1_clamped` |

---

## 3. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run BranchPredictor --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Status | Active Sequences | Total Cycles | Wall Time |
| :--- | :--- | ---: | ---: | ---: |
| `0x36A6A4B2` | PASS | 1,247 | 1,298 | 0.041s |
| `0xD2E70962` | PASS | 1,046 | 1,081 | 0.024s |
| `0x4DF7169F` | PASS | 1,214 | 1,264 | 0.032s |
| `0x67AF8DEF` | PASS | 1,144 | 1,188 | 0.026s |
| `0xC4B5C8A4` | PASS | 1,308 | 1,370 | 0.032s |
| `0x0469B3A6` | PASS | 1,221 | 1,262 | 0.017s |
| `0x95B1AFFB` | PASS | 1,195 | 1,246 | 0.028s |
| `0x386B483B` | PASS | 1,129 | 1,174 | 0.029s |
| `0x76B90190` | PASS | 1,186 | 1,232 | 0.020s |
| `0xCBF0E950` | PASS | 1,705 | 1,773 | 0.028s |
| **Total (10 seeds)** | **10/10 PASS** | **12,395** | **12,888** | **4.34s** |

---

## 4. Black-Box DV Findings

**None.** All 10 randomized seeds (`12,395` active sequences plus idle/reset checks) matched the specification in `docs/rtl_docs_db/Fetch/BranchPredictor.json` with `0` mismatches and `58 / 58` coverage bins satisfied.
