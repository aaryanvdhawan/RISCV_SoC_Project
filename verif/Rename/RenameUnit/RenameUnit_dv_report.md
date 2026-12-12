# Black-Box Design Verification Report: `RenameUnit`

## 1. Metadata & Verification Artifacts

| Field | Value |
| :--- | :--- |
| **Module** | `RenameUnit` |
| **Stage / Category** | `Rename` |
| **Verification Mode** | Strict Clean-Room Black-Box DV (no RTL inspection) |
| **Specification Source** | `docs/rtl_docs_db/Rename/RenameUnit.json` |
| **Testbench** | `verif/Rename/RenameUnit/RenameUnit_tb.cpp` |
| **Representative Trace** | `verif/Rename/RenameUnit/RenameUnit.trace` |
| **Regression Summary** | `verif/Rename/RenameUnit/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` |
| **Overall Verdict** | **PASS (10/10 seeds, 5,962 sequences, 0 failures, 36/36 coverage bins goal-met)** |

---

## 2. Testbench Architecture

`verif/Rename/RenameUnit/RenameUnit_tb.cpp` implements the mandatory decoupled 4-component layered C++ Verilator DV architecture derived strictly from `docs/rtl_docs_db/Rename/RenameUnit.json`:

1. **Generator (`RenameUnit_Generator`)**: Builds deterministic, seed-parameterized stimulus queues (`dv::DvRng`, `dv::WeightedPicker`) combining 8 directed/corner/negative phases with a weighted constrained-random OoO ROB stress phase (300–500 random cycles per seed).
2. **Driver (`RenameUnit_Driver`)**: Pops transactions from the generator, assigns monotonically increasing `seq_id` (`0` on synchronous reset cycles), and drives all documented input ports (`reset`, `rn_*`, `br_resolve_*`, `comm_*`, `trap_flush_valid`).
3. **Passive Pin-Level Monitors (`RenameUnit_InMonitor`, `RenameUnit_OutMonitor`)**: Strictly bound to `const VRenameUnit_dv* dut` with zero coupling to the Generator or Driver. Samples inputs and combinational outputs before each rising clock edge and logs cycle-collapsed activity to `verif/Rename/RenameUnit/RenameUnit.trace` via `dv::CycleTraceLogger`.
4. **Checker / Scoreboard (`RenameUnit_Checker`)**: Independent spec-derived golden model (`RenameSpecModel`) tracking Speculative and Architected INT/FP RATs, 64-entry circular INT/FP Free Lists (`spec_head`, `arch_head`, `tail`), and 4-slot branch checkpoints (`ckpt_busy`, `ckpt_older_mask`, saved RATs & FL heads). Verifies every output port bit-for-bit, enforces physical register conservation invariants (zero leaks, zero duplicates) on trap recovery, and records 36 black-box functional coverage bins via `dv::CoverageCollector`.

---

## 3. Test Plan & Functional Coverage Summary

All **36/36** functional coverage bins met their hit goals across the 10-seed regression:

| Verification Category | Directed & Random Scenarios Covered | Result |
| :--- | :--- | :--- |
| **Reset & Identity RAT** | Initial synchronous `reset` (3c) and mid-flight `reset` with all control pins active; verified `int_fl_free_cnt=48`, `fp_fl_free_cnt=32`, `ckpt_busy_out=0`, and 1:1 `r -> r` mapping across all `x0..x31` and `f0..f31`. | **PASS** |
| **`x0` Hardwiring vs `f0` Writability** | 4-lane INT `x0` writes suppressed (`rn_alloc_rd=0, rn_prd_new=0, rn_prd_old=0`, no FL pop); 4-lane FP `f0` writes allocate normally with RAW/WAW chaining and zero-extended bit 6 on 7-bit ports. | **PASS** |
| **6-Pair Intra-Bundle RAW/WAW & Isolation** | All 6 pairs `(0->1)..(2->3)` exercised for INT (`rs1`/`rs2`/`prd_old`) and FP FMA (`rs1`/`rs2`/`rs3`/`prd_old`), `rn_rs3_valid=0 -> rn_prs3=0` masking, INT/FP cross-file isolation on identical indices, and sparse `rn_valid` masks with garbage `rn_rd_we`/`rn_is_branch` on invalid lanes. | **PASS** |
| **Backpressure & Stall Conditions** | `rn_disp_ready=0` backpressure holding state invariant; INT FL partial shortage & 0-free stall (`stall_fl_empty=1`); FP FL partial shortage & 0-free stall; cross-file progress when opposite FL is empty; 4-slot checkpoint exhaustion & partial shortage (`stall_ckpt_full=1`); simultaneous `stall_fl_empty && stall_ckpt_full`; non-bypassed same-cycle commit at 0 free followed by next-cycle reclaim. | **PASS** |
| **4-Slot Branch Checkpointing & Recovery** | 4 branches in a single bundle with `JAL`/`JALR` destination writes (`post-lane` RAT/FL save); ascending lowest-index slot allocation; out-of-order correct branch resolution; same-cycle correct resolve + multi-branch allocation followed by mispredict of newly allocated branches (proving `ckpt_older_mask` clears the same-cycle resolved bit with no zombie-slot resurrection); nested mispredict preserving older checkpoints while squashing younger ones. | **PASS** |
| **Commit, Wrap-Around & Recovery Priority** | Circular Free List pointer wrap-around past `FL_DEPTH=64` for both INT and FP; 4-lane WAW commits on `x4` and `f0`; strict recovery priority **Trap > Mispredict > Rename** tested with simultaneous `trap_flush_valid + br_resolve_mispred + comm_valid + rn_valid`; same-cycle commit + trap and commit + mispredict. | **PASS** |
| **Negative / GIGO & Conservation Invariant** | Idle (`rn_valid=0`) garbage inputs on `rn_rd_we`/`rn_is_branch`/register indices (`stall_*=0`, `rn_alloc_rd=0`); `comm_rd_we=1` targeting INT `x0` suppressed; end-to-end physical register conservation sweep after random stress confirming exact bijection of `p0..p79` (INT) and `p0..p63` (FP) with zero leaks or duplicates. | **PASS** |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run RenameUnit --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Cycles | Sequences Verified | Passed | Failed | Runtime | Verdict |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| `0x98F258E9` | 523 | 519 | 519 | 0 | 0.02s | **PASS** |
| `0xA8BFDD57` | 494 | 490 | 490 | 0 | 0.03s | **PASS** |
| `0x65BAE557` | 644 | 640 | 640 | 0 | 0.02s | **PASS** |
| `0xC1AC097C` | 598 | 594 | 594 | 0 | 0.02s | **PASS** |
| `0x3F3D211B` | 574 | 570 | 570 | 0 | 0.03s | **PASS** |
| `0x934A74ED` | 672 | 668 | 668 | 0 | 0.02s | **PASS** |
| `0x31392461` | 665 | 661 | 661 | 0 | 0.02s | **PASS** |
| `0xA9DDDDF3` | 636 | 632 | 632 | 0 | 0.02s | **PASS** |
| `0xE72D1A64` | 559 | 555 | 555 | 0 | 0.02s | **PASS** |
| `0xE377C1EE` | 637 | 633 | 633 | 0 | 0.02s | **PASS** |
| **Total** | **6,002** | **5,962** | **5,962** | **0** | **4.42s** | **10/10 PASS** |

---

## 5. Black-Box DV Findings

No specification discrepancies, protocol violations, or functional mismatches were observed across all 10 seeds (5,962 sequences verified, 0 failures, 36/36 functional coverage bins goal-met).
