# Phase 4 Implementation Plan: 2-Wide Out-of-Order Superscalar Core, Branch Prediction & Non-Blocking Caches

## Goal Description

Phase 4 transforms the single-core 5-stage in-order `RV32IMFD` processor (`rtl/Top_Level/RISCV_Core.sv`) into a **2-wide superscalar Out-of-Order (OoO) core** while preserving full Phase 2/3 privileged ISA compliance (`M`/`S`/`U` modes, `Sv32` VIPT virtual memory, `CSR_File`, precise exceptions) and establishing the **hardened compute/cache macro methodology** required to scale through Phase 5 (2-way SMT) and Phase 6 (Dual/Quad-Core).

Core sizing targets (locked for Sky130 area/IPC balance):
- **Width:** 2-wide Fetch / Decode / Rename / Dispatch / Commit, **Merged-PRF** Issue feeding a decomposed Execute Stage:
  - **Integer Execute Pool:** **4× `ALU`** (reusing `rtl/Execute/ALU.sv`: `ALU0` + `ALU1` general INT, `ALU2` Branch/Jump + INT, `ALU3` LSU AGU / INT) + **1× `RV32M`** (pipelined MUL + SRT divider).
  - **Floating-Point Execute Pool (Decomposed — Replaces Serial `FPU.sv` Wrapper):** **3× `ACU_Core`**, **2× `FMA_Core`**, and **1× `DIV_SQRT_Core`** behind a 1-wide (expandable to 2-wide) FP Issue Port (`3R / 2W` on `PRF_FP`). Because these subcores are multi-cycle, issuing 1 FP op/cycle into the next free subcore achieves **near-1.0 IPC sustained FP throughput** with all 6 FP subcores concurrently in flight *without* exploding `PRF_FP` port area on Sky130.
- **OoO Structures:** **32-entry ROB**, **64-entry Integer PRF** (32b), **64-entry FP PRF** (64b), **32-entry Speculative/Committed RAT** with 4-slot branch checkpointing, **16-entry Split LSQ** (8-entry Load Queue + 8-entry Store Queue with store-to-load forwarding), **4-entry Non-Blocking L1D MSHRs**.
- **Branch Prediction:** 128-entry 2-way **BTB**, 1024-entry **Gshare** (10-bit GHR), and 8-entry **RAS** with speculative TOS checkpoint/rollback.
- **Physical Design Prerequisite (Stage 2 Hardening):** Harden the independent leaf compute & cache macros — **`FMA_Core`**, **`ACU_Core`**, **`DIV_SQRT_Core`**, **`RV32M`**, and **`L2_Cache`** (`5.46 mm²`, `135.6 MHz`) — before flat-placing the OoO core, eliminating the `-5.161 ns` flat-wirelength penalty seen on the Phase 3 `11.20 mm²` `RISCV_SoC_Top` run.

---

## User Review Required

> [!IMPORTANT]
> **Sub-Phase Execution Order (Incremental Risk Reduction):**
> Implementing Branch Prediction + 2-wide Fetch + OoO + MSHRs in one shot makes debugging pipeline hangs difficult. This plan splits Phase 4 into **4A (Frontend Branch Prediction + 2-Wide Fetch Buffer)** → **4B (Core OoO Engine: Rename/ROB/IQ/PRF)** → **4C (Split LSQ + Non-Blocking L1D MSHRs)** → **4D (Sky130 Hierarchical Macro Hardening & Core-Tile Timing Closure)**.

> [!WARNING]
> **Sky130 Area & Clock Reality Check for 64-Entry 64-bit FP PRF:**
> A 64-entry × 64-bit flip-flop array with 3 read ports + 2 write ports (`4,096` FFs + large read muxes) consumes roughly `350–450k µm²` in `sky130_fd_sc_hd`. Keeping `FP_PRF` banked (2× 32-entry banks or dedicated macro) and registering wakeup→read-select stages is mandatory to hold the `100 MHz` (`10.0 ns`) clock target.

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph Frontend["4A: 2-Wide Speculative Frontend"]
        PC["PC Gen + Branch Redirect"]
        BP["Branch Predictor<br/>128e BTB • 1024e Gshare • 8e RAS"]
        ITLB["u_itlb (Sv32)"]
        L1I["L1I_Cache (64b Fetch / 2x32b)<br/>1KB 2-Way VIPT"]
        FB["8-Entry Fetch Buffer<br/>+ 2-Wide Decoder"]
        PC --> BP --> PC
        PC --> ITLB --> L1I --> FB
    end

    subgraph Rename["4B: 2-Wide Rename & Dispatch"]
        RAT["Speculative RAT + 4x Checkpoints<br/>+ Arch RAT (Precise Recovery)"]
        FL["Free Lists (INT 64 / FP 64)"]
        ROB["32-Entry Reorder Buffer (ROB)<br/>In-Order 2-Wide Commit & Traps"]
        FB --> RAT --> ROB
        FL --> RAT
    end

    subgraph Exec["4B/4C: Merged-PRF Distributed Issue & Decomposed Execute Pool"]
        IQ_INT["INT Issue Queue (12e)<br/>Wakeup + Age-Ordered Select"]
        IQ_FP["FP Issue Queue (12e)<br/>Subcore-Free Mask Arbitration"]
        IQ_MEM["MEM Issue Queue (8e)"]
        PRF_I["INT PRF (64x32b)<br/>6R / 3W"]
        PRF_F["FP PRF (64x64b)<br/>3R / 2W"]
        ALUS["4x ALU Pool (ALU0..3)<br/>+ 1x RV32M (Hardened Macro)"]
        FP_POOL["Decomposed FP Pool (Replaces FPU.sv)<br/>3x ACU_Core • 2x FMA_Core • 1x DIV_SQRT_Core<br/>+ Per-Subcore Skid & FP CDB Arbiter"]
        LSQ["16e Split LSQ (8 LQ / 8 SQ)<br/>Store-to-Load Forwarding"]
        RAT --> IQ_INT & IQ_FP & IQ_MEM
        IQ_INT --> PRF_I --> ALUS
        IQ_FP --> PRF_F --> FP_POOL
        IQ_MEM --> PRF_I & PRF_F --> LSQ
    end

    subgraph Mem["4C: Non-Blocking Memory"]
        DTLB["u_dtlb (Sv32)"]
        L1D["L1D_Cache_64 (4KB VIPT)<br/>+ 4-Entry MSHR Table"]
        PTW["Sv32_PTW"]
        LSQ --> DTLB --> L1D
        L1D <--> L2["L2_Cache (16KB Hardened Macro)"]
    end

    ALUS & FP_POOL & L1D -->|"CDB Tag/Data/fflags Broadcast"| IQ_INT & IQ_FP & IQ_MEM & ROB & PRF_I & PRF_F
```

---

## Proposed Changes

### Sub-Phase 4A: Enhanced Branch Prediction & 2-Wide Fetch Frontend

#### [NEW] `rtl/Fetch/BranchPredictor.sv`
- **BTB (`128` entries, 2-way set-associative, PC-indexed):** Stores `{valid, tag, target[31:2], br_type[1:0]}` (`COND`, `JAL`, `JALR/CALL`, `RET`).
- **Gshare (`1024 × 2-bit` saturating counters):** Indexed by `pc[11:2] ^ ghr_q[9:0]`; maintains both **speculative GHR** (updated on fetch) and **committed GHR** (restored on mispredict/trap), plus a 4-slot checkpoint stack matching ROB branch tags.
- **RAS (`8`-entry circular stack):** Pushes `pc + 4` on `JAL`/`JALR` with `rd ∈ {x1, x5}`, pops on `JALR` with `rs1 ∈ {x1, x5}, rd == x0`, with checkpointed `tos_ptr` for mispredict recovery.
- **SMT Readiness Hook:** Parameterize `NUM_HARTS = 1` (Phase 4) → `2` (Phase 5) on `ghr_q` and `ras_stack` so Phase 5 adds minimal plumbing.

#### [MODIFY] `rtl/Fetch/L1_Instr_cache.sv`
- Widen fetch output from 32-bit (`instr_IF`) to **64-bit aligned fetch packet (`2 × 32-bit` instructions)** per cycle when `pc[3:2] != 2'b11` (single 32-bit packet at cache-line boundary, zero cross-line penalty).
- Keep 1 KB 2-way VIPT geometry (`512 B/way ≤ 4 KB`) so Zero-Synonym VIPT holds unchanged.

#### [NEW] `rtl/Fetch/FetchBuffer.sv`
- 8-entry decoupled circular queue absorbing L1I misses and supplying up to **2 decoded instructions/cycle** to Rename, preserving per-instruction `{pc, instr, pred_taken, pred_target, ghr_ckpt, exc_valid, exc_cause}`.

---

### Sub-Phase 4B: Register Renaming, ROB, Distributed Issue Queues & PRF

#### [NEW] `rtl/Rename/RenameUnit.sv`
- **Speculative RAT (`32` INT + `32` FP entries):** Maps architectural `rs1`/`rs2`/`rs3`/`rd` to 6-bit physical register tags (`p0–p63`, with `x0` hardwired to `p0`), supporting **intra-bundle RAW/WAW dependency checks** between Slot 0 and Slot 1 in the same cycle.
- **Branch Checkpoint Array (`4` snapshots):** Saves Speculative RAT + Free-List head pointer on branch/jump dispatch for **1-cycle branch mispredict recovery** without waiting for ROB drain.
- **Architected RAT (`32` INT + `32` FP):** Updated strictly at ROB commit; copied to Speculative RAT on precise exceptions/traps (`ECALL`, page fault, `MRET`/`SRET`, `SFENCE.VMA`).
- **Free Lists:** 64-entry circular bitvector/FIFO for INT (`32` initially free) and FP (`32` initially free); reclaims `old_prd` only upon ROB commit.

#### [NEW] `rtl/Commit/ROB.sv`
- **32-entry circular Reorder Buffer** (2-wide allocate, 4-wide CDB completion mark, 2-wide in-order commit).
- Per-entry fields: `{valid, ready, pc, rd_arch, prd_new, prd_old, is_fp, is_store, is_branch, is_csr, is_sys, exc_valid, exc_cause, exc_tval, fflags[4:0]}`.
- **Precise Single-Commit-Point Trap & CSR Serialization:** `CSR*`, `MRET`/`SRET`, `SFENCE.VMA`, `FENCE.I`, `WFI`, and uncacheable MMIO loads/stores only execute/commit at **ROB head** (`rob_head_idx`), preserving Phase 2/3 exact trap semantics (`mepc`/`sepc`, `mtval`/`stval`, `fflags` accumulation, `minstret` +0/+1/+2 per cycle).

#### [NEW] `rtl/Issue/IssueQueue.sv`, `rtl/Execute/PRF.sv` & `rtl/Execute/FP_ExecCluster.sv` *(Replaces Serial `FPU.sv` Wrapper)*
- **Why Merged-PRF beats Classic Tomasulo on Sky130:** Rather than storing `3 × 64-bit` FP operands inside every Reservation Station entry (classic Tomasulo), each `IssueQueue` stores only 6-bit physical register tags + ready bits (`~25 b/entry`), reading `PRF_INT`/`PRF_FP` once on issue select.
- **Parameterized `IssueQueue`** instantiated 3×:
  - `u_iq_int` (12 entries): issues up to 3 INT ops/cycle across **`4× ALU`** (`ALU0`/`ALU1` general INT, `ALU2` Branch/Jump + INT, `ALU3` dedicated AGU/INT) and **`1× RV32M`**.
  - `u_iq_fp` (12 entries): tracks a 6-bit **`subcore_free` mask** (`{div_free, fma_free[1:0], acu_free[2:0]}`) and issues 1 FP op/cycle (`3R` from `PRF_FP`) to the first free matching subcore — keeping all **6 multi-cycle FP subcores concurrently active** without needing a `14R/6W` PRF!
  - `u_iq_mem` (8 entries): issues loads/stores to `LSQ`.
- **`FP_ExecCluster.sv` (Replaces Serial `IDLE -> LAUNCH -> BUSY -> WRITE_BACK` in `FPU.sv`):**
  - Instantiates **`3× ACU_Core`**, **`2× FMA_Core`**, and **`1× DIV_SQRT_Core`** with independent per-subcore OoO shims (`unpack_fp`, `{valid, prd, rob_idx, hart_id, rm}` sideband, and 1-entry output skid buffer).
  - Feeds a **2-wide FP CDB Writeback Arbiter** (`DIV_SQRT > FMA[1:0] > ACU[2:0]`) writing up to 2 completed FP results/cycle to `PRF_FP` + `ROB` (`fflags[4:0]` accumulated strictly in-order at ROB commit).
- **`PRF_INT` (`64 × 32b`, `6R/3W`)** & **`PRF_FP` (`64 × 64b`, `3R/2W`)**: Replaces in-order `RegFile.sv` and `FP_RegFile.sv` (and retires `HazardUnit.sv`). Pipelined **Issue-Select → PRF-Read → Execute** (1-cycle reg-read stage) to protect the `100 MHz` critical path.

---

### Sub-Phase 4C: Split Load-Store Queue & Non-Blocking L1D MSHRs

#### [NEW] `rtl/Memory/LSQ.sv`
- **8-entry Load Queue (LQ) + 8-entry Store Queue (SQ)** allocated in program order at Dispatch:
  - **Address Calculation & `u_dtlb` Translation:** Issued out-of-order once base address operand is ready; `Sv32` page faults are recorded in ROB and raised precisely at commit.
  - **Store-to-Load Forwarding:** Younger loads CAM-search older SQ entries on physical address (`PA[31:3]`) + byte mask; full-match forwards in 1 cycle, partial overlap stalls until older store drains.
  - **Memory Disambiguation & Replay:** Speculative loads issued ahead of unresolved older stores check LQ upon store address resolution; matching younger load triggers a lightweight ROB replay.
  - **ROB-Gated Store Commit & Uncacheable MMIO:** Stores only drain from SQ head to `L1D_Cache_64` once committed by ROB; uncacheable MMIO (`!dtlb_pa_ppn[19]`) waits for ROB head to preserve strictly-once side effects.

#### [MODIFY] `rtl/Memory/L1D_Cache_64.sv`
- Add a **4-entry MSHR (Miss Status Holding Register) table** for hit-under-miss and miss-under-miss (up to 4 outstanding cache-line fills, secondary-miss merging on matching `PA[31:4]`, AXI4 `ARID`/`RID` 2-bit transaction tagging).
- Preserve the Phase 2.5 registered `TAG_CHECK -> TAG_RESP` SRAM capture pipeline (`+0.23 ns` r2r slack @ `100 MHz`).
- Reserve `snoop_inval_*` hook ports (tied off in Phase 4, activated in Phase 6A).

#### [MODIFY] `rtl/Top_Level/RISCV_Core.sv` & `rtl/Top_Level/AXI_Interconnect.sv`
- Replace the 5-stage in-order pipeline inside `RISCV_Core.sv` with the 2-wide OoO datapath while keeping `RISCV_Core` top-level AXI4/IRQ ports backward-compatible with `RISCV_SoC_Top.sv`.
- Upgrade `AXI_Interconnect.sv` `m_l1d` path to propagate 2-bit `arid`/`rid` for outstanding MSHR fills into `L2_Cache`.

---

## Sky130 Physical Design & Hierarchical Layout Plan

Grounded in the verified Phase 3 Sky130 baseline (`.agents/CONTEXT.md` & `scripts/run_librelane.py`):
- **Phase 3 Baseline:** Flat `RISCV_SoC_Top` reached `11.20 mm²` (`3500 × 3200 µm`, `1.906 mm²` stdcells + `3.752 mm²` across 16 OpenRAM macros) and degraded to **`-5.161 ns` (`65.9 MHz` pre-resizer)** purely from cross-die flat wirelength, whereas standalone `L2_Cache` closed at **`+2.63 ns` (`135.6 MHz`)** and `FPU` closed full 9-corner GDSII at **`+0.55 ns` (`105.8 MHz`)**.

### Stage 4D Hierarchical Hardening Strategy (Mandatory Before Phase 4 Top PnR)
1. **Harden Independent Leaf Compute & Cache Macros First** (parallelizable in LibreLane `--tier2 --full`, reusing existing 10-seed-verified RTL blocks):
   - **`ACU_Core` Leaf Macro (stamped 3×):** `~150–170k µm²` stdcells each (`~0.25 mm²` macro × 3 = `0.75 mm²`).
   - **`FMA_Core` Leaf Macro (stamped 2×):** `~280–320k µm²` stdcells each (`~0.48 mm²` macro × 2 = `0.96 mm²`).
   - **`DIV_SQRT_Core` Leaf Macro (1×):** `~100k µm²` stdcells (`~0.18 mm²`).
   - **`RV32M` Hard Macro (1×):** `~0.45 × 0.45 mm` (`0.20 mm²`, `106.5k µm²` stdcells, `99.2+ MHz` proven).
   - **`L2_Cache` Hard Macro (1×):** `2600 × 2100 µm` (`5.46 mm²`, 9 OpenRAM macros + `378.5k µm²` stdcells, `135.6 MHz` proven).
   - *(Note: **`4× ALU`** is only `4 × 8.4k = 33.6k µm²` total and stays flat inside the central stdcell sea.)*
2. **Estimated Phase 4 OoO Core Stdcell Delta:**
   - Removed in-order `RegFile`/`FP_RegFile`/`HazardUnit` (`~180k µm²`) and monolithic `FPU.sv` serial wrapper.
   - Added `BranchPredictor` (`~140k µm²`), `RenameUnit` + `ROB` (`~260k µm²`), `IssueQueue` ×3 (`~260k µm²`), `PRF_INT` (`6R/3W`) + `PRF_FP` (`3R/2W`) (`~540k µm²`), `4× ALU` (`~34k µm²`), `FP_ExecCluster` skid/arbiter (`~45k µm²`), `LSQ` + 4-entry MSHR (`~210k µm²`).
   - **Net Phase 4 `RISCV_Core` flat stdcells** (with `3× ACU_Core`, `2× FMA_Core`, `1× DIV_SQRT_Core`, `1× RV32M` hardened as leaf macros): `~1.95–2.20 mm²` — keeping the flat stdcell sea compact for `100 MHz` timing closure!
3. **Target Phase 4 `RISCV_SoC_Top` Floorplan (`4400 × 3800 µm` = `16.72 mm²`):**
   - **North Bay:** Hardened `L2_Cache` macro (`2600 × 2100 µm`) + `AXI_Interconnect` & peripherals in Northeast channel.
   - **South Bay:** Grouped inward-facing `L1D_Cache_64` (5 SRAM macros) + `L1I_Cache` (2 SRAM macros), keeping the exact Phase 2.5/3 pin-facing orientation (`FS`/`N`).
   - **West / East Compute Flanks:** Place the `2× FMA_Core` + `1× DIV_SQRT_Core` hardened leaf macros along the West flank and `3× ACU_Core` + `1× RV32M` along the East flank (`>= 120 µm` routing channels), leaving the central sea open for `ROB`/`IQ`/`PRF`/`4× ALU`/`LSQ` stdcells (`~35–40%` target density, `MAX_FANOUT=24`).
   - **OpenRAM Power Pin Action:** Re-run OpenRAM with `route_supplies = True` on any remaining L1 macros so `PDN_CONNECT_MACROS_TO_GRID: true` works cleanly across all macros in Tier 2 signoff.

---

## Verification Plan

### Automated Tests
1. **Clean-Room Black-Box C++ DV (`verilator-dv` via `clean_dv_workflow.py`, 10 seeds each):**
   - New standalone suites: `BranchPredictor`, `FetchBuffer`, `RenameUnit`, `ROB`, `IssueQueue`, `FP_ExecCluster` (concurrent `3× ACU + 2× FMA + 1× DIV_SQRT` dispatch, same-cycle completion arbitration, skid backpressure, and `fflags` tagging), `LSQ`, and updated non-blocking `L1D_Cache_64` (MSHR hit/miss-under-miss, secondary-miss merge, AXI out-of-order `RID` return).
2. **Formal Verification (`verif/formal/`, `sby` + `z3` locally via `./flow.py sby`):**
   - `RenameUnit` + `ROB`: prove no physical register leaks or double-allocation across arbitrary 2-wide alloc/commit/branch-checkpoint-rollback/trap-flush sequences.
   - `LSQ`: prove store-to-load forwarding equivalence and memory-order replay safety.
3. **System Simulation (`./flow.py sys-sim --all-modes`):**
   - All existing 33/33 `tests/isa/01`–`11_sv32_vm` tests must pass identically across `fast`/`slow_wr`/`rand_bp` AXI modes.
   - Add `tests/isa/12_ooo_hazards.S` (deep RAW/WAR/WAW chains, branch mispredict recovery, speculative load-store aliasing, precise exception mid-window, IPC & AMAT benchmark comparing against Phase 3's `62,812` cycle baseline).

### Manual Verification (Outside Sandbox)
- Run LibreLane Tier 1 (`--tier1`) on hardened `FPU`, `RV32M`, `L2_Cache` macros and updated `RISCV_SoC_Top` floorplan; verify `0` hold violations, `GRT` overflow `= 0`, and `r2r` slack targeting `>= 0.0 ns` (`100 MHz`) post-resizer.
