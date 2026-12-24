# Formal Verification (`verif/formal/`)

SymbiYosys (`sby` + `z3`/`bitwuzla`) formal verification suites organized in per-unit folders (`verif/formal/<Module>/`).

We choose formal verification whenever it delivers the highest coverage and efficiency for a unit's structure — specifically control-, arbiter-, CSR-, timer-, CAM-, queue-, renaming-, commit-, and ordering-centric modules where exhaustive SMT proofs (`bmc`, `prove`, `cover`) outperform directed/random C++ simulation.

## Suites (14 Active — Phase 5 2-Way SMT)

| Suite | Target | Solver | Tasks | Status | Key Properties |
| :--- | :--- | :---: | :--- | :---: | :--- |
| `AXI_Interconnect` | `rtl/Top_Level/AXI_Interconnect.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | No double-grant (AR/R/AW/W/B), `DECERR` (`2'b11`) on all unmapped & BootROM-write accesses across 8 slaves, address decode soundness, read-only protection |
| `PLIC_AXI` | `rtl/Top_Level/PLIC_AXI.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | 2-hart (4-context) gateway mutual exclusion (`!(pending && in_flight)`), claim ID bounds, enable/threshold masking across H0/H1 M/S contexts, AXI4 `rdata`/`bresp` stability under stall |
| `GPIO_AXI` | `rtl/Top_Level/GPIO_AXI.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | Reset clears outputs/IRQs, AXI4 channel mutual exclusion & `OKAY` response, zero-strobe write filtering, 2-FF input sync & W1C vs. edge race, RO `DATA_IN` |
| `CLINT_AXI` | `rtl/Top_Level/CLINT_AXI.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | 2-hart `msip[1:0]`/`mtimecmp[0..1]` cross-hart isolation, shared 64-bit `mtime` monotonicity, `mtip_irq[h] == (mtime >= mtimecmp[h])`, AXI4 strobe & alignment safety |
| `Timer_AXI` | `rtl/Top_Level/Timer_AXI.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | Counter/compare match, prescaler & auto-reload invariants, W1C IRQ clearing, AXI4 protocol safety |
| `CSR_File` | `rtl/Top_Level/CSR_File.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | Privilege-level access checks (`M`/`S`/`U`), `mstatus`/`sstatus` shadowing, `fcsr`/`frm`/`fflags` sync, trap/MRET/SRET state transitions |
| `TLB` | `rtl/Memory/TLB.sv` | `z3` | `itlb_*`, `dtlb_*` (`bmc`/`prove`/`cover`) | **PASS** | 2-hart `e_hart` tagging & cross-hart `SFENCE.VMA` isolation (sibling PTW refills survive concurrent `SFENCE`), Bare-mode bypass, 4 KB / 4 MB superpage match, ASID/Global (`G`), `Svade` permission/`A`/`D` |
| `SMT_FetchArbiter` | `rtl/Fetch/SMT_FetchArbiter.sv` | `z3` | `bmc`, `prove`, `cover` | **PASS** | `if_hold_hart` lock, work conservation on IF & RN, strict ICOUNT thread priority (`icount_h0 != icount_h1`), 2-cycle starvation-free round-robin ping-pong on equal-ICOUNT ties |
| `FetchBuffer` | `rtl/Fetch/FetchBuffer.sv` | `bitwuzla` | `bmc`, `prove`, `cover` | **PASS** | Registered `enq_ready`, contiguous `deq_valid` & zeroed invalid lanes, exact count conservation across 4-wide masked enq/deq, flush clear, end-to-end arbitrary tracked-item data integrity |
| `BranchPredictor` | `rtl/Fetch/BranchPredictor.sv` | `bitwuzla` | `bmc`, `prove`, `cover` | **PASS** | 2-hart GHR/RAS/checkpoint isolation, 4-wide `pred_valid_mask` clipping, earliest-slot 2-way BTB priority, immediate post-update hit/target, 1-cycle per-hart mispredict & trap committed GHR/RAS recovery |
| `RenameUnit` | `rtl/Rename/RenameUnit.sv` | `bitwuzla` | `bmc`, `cover` | **PASS** | 2-hart shared 96 INT / 96 FP physical register conservation (`33` INT / `32` FP free + dual-hart shadow ROB = exact, zero leaks), `x0 == p0` on both harts, 6-pair RAW/WAW bypass, per-hart isolated trap & nested checkpoint recovery |
| `ROB` | `rtl/Commit/ROB.sv` | `bitwuzla` | `bmc`, `prove`, `cover` | **PASS** | 2×32-entry split per-hart circular bitmap invariant, cross-hart full-flush isolation, head priority (`IRQ > Sync Exc > Replay > Commit`), flush mutual exclusion, head-only serialization, 1-cycle per-hart branch tail rollback |
| `IssueQueue` | `rtl/Issue/IssueQueue.sv` | `bitwuzla` | `bmc`, `prove`, `cover` | **PASS** | `hart_q == rob_idx_q[5]` invariant, `iq_count_h0 + iq_count_h1 == iq_count`, `age_q` strict total order, per-class FU resource gating, cross-hart flush & branch-squash isolation |
| `LSQ` | `rtl/Memory/LSQ.sv` | `bitwuzla` | `bmc`, `cover` | **PASS** | 2×6e LQ + 2×6e SQ circular bitmap invariants, committed-store survival & cross-hart flush isolation, cross-hart RVWMO committed-SQ coherence stall, same-hart forwarding vs. partial-overlap stall, replay, per-hart ROB-head MMIO serialization |

## Authoring Tips (Multi-Port Arrays & k-Induction)

- **Flatten small multi-port arrays:** For queues, CAMs, RATs, and multi-port tables, add `memory_map` and `opt -fast` after `prep -top <Top>` and use `smtbmc bitwuzla`. This avoids exponential SMT `Array` `store`/`select` splitting in `z3` and prevents false Yosys `write_smt2` `$mem_v2` cell-level logic loops.
- **k-Induction (`prove`) pre-state sync:** Any `` `ifdef FORMAL `` block inside a DUT that tracks `f_past_valid` must include `if (!f_past_valid) assume(reset == 1'b1);` and gate pure state invariants on `if (!reset)` directly (reserving `f_past_valid` for 1-cycle `f_prev_*` transition assertions).

## Running Locally (Outside Sandbox with Nix `sby` + `z3`/`bitwuzla`)

`./flow.py sby` runs suite-level parallel workers on [`scripts/batch_ui.py`](../../scripts/batch_ui.py) (`-j 2` default, fail-fast enabled by default) with live per-task progress (`bmc:✓ prove:step 12 cover:…`), live/peak solver RAM, and immediate mid-run failure surfacing + counterexample trace reporting:

```bash
./flow.py sby                                         # Run all 13 formal suites (-j 2, fail-fast)
./flow.py sby --no-fail-fast -j 2                     # Run all suites even if one fails
./flow.py sby FetchBuffer IssueQueue ROB -j 2         # Run specific suite(s)
./flow.py sby ROB BranchPredictor -t prove            # Run specific task(s)
./flow.py sby ROB -t bmc -v                           # Stream raw sby output directly
./flow.py sby --list                                  # List suites and defined [tasks]

# Or invoke SymbiYosys directly:
source env.sh
sby -f verif/formal/ROB/ROB.sby
```
