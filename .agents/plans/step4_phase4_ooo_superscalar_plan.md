# Phase 4 Implementation Plan: 4-Wide 10-Stage Out-of-Order Superscalar Core, Branch Prediction & Non-Blocking Caches

## Goal Description

Phase 4 transforms the single-core 5-stage in-order `RV32IMFD` processor (`rtl/Top_Level/RISCV_Core.sv`) into a **4-wide, 10-stage superscalar Out-of-Order (OoO) core** while preserving full Phase 2/3 privileged ISA compliance (`M`/`S`/`U` modes, `Sv32` VIPT virtual memory, `CSR_File`, precise exceptions) and establishing the **hardened compute/cache macro methodology** required to scale through Phase 5 (2-way SMT) and Phase 6 (Dual/Quad-Core).

Core sizing targets (locked for 4-wide throughput & `100 MHz` Sky130 timing closure):
- **Pipeline Depth (10 Stages on Single-Cycle INT Path):**
  `IF1` (PC Gen / BTB+Gshare / I-TLB / L1I SRAM Launch) → `IF2` (L1I Tag Check / 128b Align / RAS / FetchBuffer Enqueue) → `ID` (4-Wide Decode) → `RN` (4-Wide Speculative RAT / 6-Pair Intra-Bundle RAW-WAW / Free List / Branch Checkpoints) → `DISP` (4-Wide ROB / IQ / LSQ Allocation + Busy Table) → `ISS` (IQ Wakeup & Age-Ordered Select) → `RR` (PRF Read + CDB Bypass) → `EX` (Execute / AGU; Loads branch to `MEM1` → `MEM2`) → `WB` (CDB Broadcast / PRF Write / ROB Mark Ready) → `CM` (4-Wide In-Order ROB Commit).
- **Width:** Full **4-wide** Fetch / Decode / Rename / Dispatch / Commit (`4F / 4D / 4R / 4C`), **Merged-PRF** Issue feeding an upgraded decomposed Execute Stage:
  - **Integer Execute Pool (`INT_ExecCluster`):**
    - **5× general `ALU`** (`ALU0`..`ALU4`, reusing `rtl/Execute/ALU.sv`: all 5 support general integer ALU ops; `ALU3` also resolves branches/jumps, `ALU4` also supports MUL/DIV launch or general INT).
    - **4× `RV32M`** (each a 2-cycle pipelined 33×33 MUL + 19-cycle SRT divider, hardened as a leaf macro stamped 4×) behind a 4-bit `muldiv_free[3:0]` mask + output skid/arbiter so all 4 `RV32M` units execute concurrently without exploding `PRF_INT` read ports.
    - **Floating-Point Execute Pool (`FP_ExecCluster` — Replaces Serial `FPU.sv` Wrapper):**
    - **3× `ACU_Core`**, **2× `FMA_Core`**, and **2× `DIV_SQRT_Core`** (7 concurrent multi-cycle FP subcores) behind an asymmetric **2-wide FP Issue Port** + dedicated LSU FP store read (`6R / 3W` on `PRF_FP`: Port 0 = `3R` for FMA/ACU/DIV; Port 1 = `2R` for ACU/DIV; Port 2 = `1R` for LSU FP store; `3W`: `2× FP_ExecCluster` + `1× L1D` FP load) and a 7-bit `subcore_free[6:0]` mask (`{div_free[1:0], fma_free[1:0], acu_free[2:0]}`).
- **OoO Structures:**
  - **64-entry ROB** (4-wide allocate, 9 specialized per-cluster completion ports [zero CDB stalls], 4-wide in-order commit, 4-wide RVFI co-sim port).
  - **80-entry Integer PRF** (`PRF_INT.sv`: `80 × 32b`, 7-bit `phys_reg_t`, 48 free regs, 2-copy replicated `6R/7W` banks delivering `12R / 7W` peak bandwidth for `5× ALU` + `4× RV32M` + `LSU`).
  - **64-entry FP PRF** (`PRF_FP.sv`: `64 × 64b`, 6-bit `fp_phys_reg_t`, 32 free regs, `6R / 3W` with dedicated LSU FP load/store ports, parameterizable to 96 in Phase 5).
  - **32-entry Speculative/Committed RAT** (INT & FP, `12R/4W` per file) with **4-slot branch checkpointing** (stalls Rename if all 4 checkpoints are busy, guaranteeing 1-cycle mispredict recovery on every branch) and 64-slot circular-FIFO Free Lists with `arch_fl_head` for 1-cycle trap recovery.
  - **Distributed Issue Queues:** `IQ_INT` (20 entries, up to 4-wide dispatch, up to 5-wide issue to `5× ALU` + `4× RV32M`), `IQ_FP` (16 entries, up to 2-wide dispatch, 2-wide issue to `FP_ExecCluster`), `IQ_MEM` (12 entries, up to 2-wide dispatch, 1-wide issue to `LSQ`).
  - **16-entry Split LSQ** (8-entry Load Queue + 8-entry Store Queue with store-to-load forwarding and memory-order replay).
  - **4-entry Non-Blocking L1D MSHRs**.
- **Branch Prediction & 4-Wide Fetch:**
  - **4 KB 128-bit `L1I_Cache`** (`4× sram_sp_64x128_wm`, 2-way × 128 sets × 16 B = 2 KB/way ≤ 4 KB Zero-Synonym VIPT, **0 new OpenRAM macros**), returning a full 4-instruction aligned fetch line per cycle.
  - **Fetch-Block `BranchPredictor`:** 128-entry 2-way **BTB** (indexed by 16B fetch block, returning first taken branch slot `br_offset[1:0]`, target, and branch type), 1024-entry **Gshare** (10-bit GHR, 4-slot checkpoint stack), and 8-entry **RAS** with speculative TOS checkpoint/rollback.
  - **16-entry `FetchBuffer`** (4-wide enqueue, 4-wide dequeue).
- **Physical Design Prerequisite (Stage 4D Hardening):** Harden the independent leaf compute & cache macros — **`FMA_Core`** (×2), **`ACU_Core`** (×3), **`DIV_SQRT_Core`** (×2), **`RV32M`** (×4), and **`L2_Cache`** (`5.46 mm²`, `135.6 MHz`) — before flat-placing the OoO core, eliminating the `-5.161 ns` flat-wirelength penalty seen on the Phase 3 `11.20 mm²` `RISCV_SoC_Top` run.

---

## User Review Required

> [!IMPORTANT]
> **Sub-Phase Execution Order (Incremental Risk Reduction):**
> Implementing Branch Prediction + 4-wide Fetch + OoO + MSHRs in one shot makes debugging pipeline hangs difficult. This plan splits Phase 4 into **4A (Frontend Branch Prediction + 4-Wide 4 KB L1I + 16-Entry Fetch Buffer)** → **4B (Core 4-Wide 10-Stage OoO Engine: Rename/ROB/IQ/PRF/`5× ALU`/`4× RV32M`/`FP_ExecCluster`)** → **4C (Split LSQ + Non-Blocking L1D MSHRs)** → **4D (Sky130 Hierarchical Macro Hardening & Core-Tile Timing Closure)**.

> [!WARNING]
> **Sky130 Area & Clock Reality Check for 4-Wide PRF & Rename:**
> - Replicating `PRF_INT` (`96 × 32b`) into 2 synchronized write copies halves read-mux fanout for the `5× ALU` + `LSU` read ports, protecting `100 MHz` (`10.0 ns`).
> - Keeping `PRF_FP` (`64 × 64b`, `5R / 2W` asymmetric 2-wide issue) banked/registered behind the dedicated `RR` stage holds `100 MHz` without needing a `6R` or `14R` FP register file.
> - Separating `RN` (Stage 4) and `DISP` (Stage 5) keeps the 4-wide `12R/4W` RAT + 6-pair intra-bundle RAW/WAW check + circular-FIFO Free List off the ROB/IQ/LSQ allocation critical path.

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph Frontend["4A: 4-Wide Speculative Frontend (IF1 → IF2 → ID)"]
        PC["IF1: PC Gen + Branch Redirect"]
        BP["IF1/IF2: BranchPredictor<br/>128e Fetch-Block BTB • 1024e Gshare • 8e RAS"]
        ITLB["IF1: u_itlb (Sv32)"]
        L1I["IF1/IF2: L1I_Cache (128b / 4x32b)<br/>4KB 2-Way VIPT (4x sram_sp_64x128_wm)"]
        FB["IF2/ID: 16-Entry FetchBuffer<br/>+ 4-Wide RV32IMFD Decoder"]
        PC --> BP --> PC
        PC --> ITLB --> L1I --> FB
    end

    subgraph Rename["4B: 4-Wide Rename & Dispatch (RN → DISP)"]
        RAT["RN: Speculative RAT (12R/4W) + 4x Checkpoints<br/>+ Arch RAT (Precise Recovery)"]
        FL["RN: Circular-FIFO Free Lists (INT 96 / FP 64)"]
        ROB["DISP/CM: 64-Entry Reorder Buffer (ROB)<br/>4-Wide Alloc & In-Order 4-Wide Commit"]
        FB --> RAT --> ROB
        FL --> RAT
    end

    subgraph Exec["4B/4C: Merged-PRF Distributed Issue & Upgraded Execute Pool (ISS → RR → EX → WB)"]
        IQ_INT["INT Issue Queue (20e)<br/>5-Wide Issue + muldiv_free[3:0]"]
        IQ_FP["FP Issue Queue (16e)<br/>Asym 2-Wide Issue + subcore_free[6:0]"]
        IQ_MEM["MEM Issue Queue (12e)<br/>1-Wide Issue to LSQ"]
        PRF_I["INT PRF (96x32b, 2-Copy Replicated)<br/>5x ALU + RV32M + LSU Reads"]
        PRF_F["FP PRF (64x64b)<br/>Asymmetric 5R / 2W"]
        ALUS["INT Exec Pool<br/>5x General ALU (ALU0..4) + 4x RV32M (Hardened Macros)"]
        FP_POOL["Decomposed FP_ExecCluster (Replaces FPU.sv)<br/>3x ACU_Core • 2x FMA_Core • 2x DIV_SQRT_Core<br/>+ Per-Subcore Skid & 2-Wide FP CDB Arbiter"]
        LSQ["16e Split LSQ (8 LQ / 8 SQ)<br/>Store-to-Load Forwarding"]
        RAT --> IQ_INT & IQ_FP & IQ_MEM
        IQ_INT --> PRF_I --> ALUS
        IQ_FP --> PRF_F --> FP_POOL
        IQ_MEM --> PRF_I & PRF_F --> LSQ
    end

    subgraph Mem["4C: Non-Blocking Memory (MEM1 → MEM2)"]
        DTLB["MEM1: u_dtlb (Sv32)"]
        L1D["MEM1/MEM2: L1D_Cache_64 (4KB VIPT)<br/>+ 4-Entry MSHR Table"]
        PTW["Sv32_PTW"]
        LSQ --> DTLB --> L1D
        L1D <--> L2["L2_Cache (16KB Hardened Macro)"]
    end

    ALUS & FP_POOL & L1D -->|"CDB Tag/Data/fflags Broadcast (WB)"| IQ_INT & IQ_FP & IQ_MEM & ROB & PRF_I & PRF_F
```

---

## Proposed Changes

### Sub-Phase 4A: Enhanced Branch Prediction, 4-Wide 4 KB L1I & 16-Entry Fetch Buffer

#### [NEW] `rtl/Fetch/BranchPredictor.sv`
- **Fetch-Block BTB (`128` entries, 2-way set-associative, indexed by 16B fetch block `pc[9:4]`):**
  - Stores `{valid, tag[21:0], br_offset[1:0], target[31:2], br_type[1:0]}` (`COND`, `JAL`, `JALR/CALL`, `RET`) + 1-bit PLRU per set.
  - Because a 4-wide fetch reads an aligned 16B block (`pc[3:2]` = starting word `0..3`), a BTB hit only fires when `entry.br_offset >= pc[3:2]` (suppressing branches earlier in the line than the entry PC!).
  - Outputs `pred_taken`, `pred_br_offset[1:0]` (last valid instruction slot in the fetch packet), `pred_target[31:0]`, `pred_br_type[1:0]`, and `pred_valid_mask[3:0]` (exact 4-bit instruction validity mask for `FetchBuffer` enqueue!).
- **Gshare (`1024 × 2-bit` saturating counters):** Indexed by `{pc[11:4], br_offset} ^ ghr_q[9:0]`; maintains speculative GHR (updated on predicted conditional branches), committed GHR (updated on branch retirement), and a 4-slot checkpoint array indexed by `br_ckpt_id[1:0]` for 1-cycle mispredict rollback.
- **RAS (`8`-entry circular stack):** Pushes `{pc[31:4], br_offset, 2'b00} + 4` on `CALL` (`JAL`/`JALR` with `rd ∈ {x1, x5}`), pops on `RET` (`JALR` with `rs1 ∈ {x1, x5}, rd == x0`), with 4-slot checkpointed `tos_ptr` & `count` for mispredict recovery and committed `tos_ptr` for trap recovery.
- **SMT Readiness Hook:** Parameterized `NUM_HARTS = 1` (Phase 4) → `2` (Phase 5) on `ghr_q` and `ras_stack` so Phase 5 adds minimal plumbing.

#### [MODIFY] `rtl/Fetch/L1_Instr_cache.sv`
- Upgrade data array from `2× sram_sp_32x128` (1 KB, 32-bit) to **`4× sram_sp_64x128_wm`** (2 ways × 2 banks = **4 KB, 128-bit full cache line** per cycle, 128 sets × 16 B, **0 new OpenRAM macros**).
- Keep Zero-Synonym VIPT intact: virtual index `pc[10:4]` (`2 KB/way ≤ 4 KB` page size), physical tag `{cpu_pa_ppn[19:0], cpu_pc[11]}` (21 bits).
- Use `sram_sp_64x128_wm`'s byte write mask (`wmask[7:0]`) to write each 32-bit AXI refill beat directly into Bank 0 (beats 0–1) or Bank 1 (beats 2–3).
- Output full 128-bit `cpu_fetch_line` (`{word3, word2, word1, word0}`) AND retain backward-compatible 32-bit `cpu_instr_out` (`cpu_fetch_line[cpu_pc[3:2]*32 +: 32]`) so the existing in-order `RISCV_Core` stays 100% green while Sub-Phase 4A is verified!

#### [NEW] `rtl/Fetch/FetchBuffer.sv`
- **16-entry decoupled circular queue** (power-of-2 pointers `head[3:0]`, `tail[3:0]`, `count[4:0]`) absorbing L1I misses and branch-alignment bubbles.
- **4-wide enqueue (`enq_mask[3:0]`):** Compacts up to 4 valid instructions from the 128-bit L1I fetch line (`pc[3:2]` through `pred_br_offset` or end-of-line) into contiguous buffer slots in 1 cycle; enforces backpressure (`enq_ready`) when fewer than `popcount(enq_mask)` slots are free (or `< 4` slots free for simple `100 MHz` timing).
- **4-wide dequeue (`deq_valid[3:0]`, `deq_ready_cnt[2:0]`):** Supplies up to **4 instructions/cycle** to the 4-wide `ID` stage, preserving per-instruction `{pc[31:0], instr[31:0], pred_taken, pred_target[31:0], ghr_snapshot[9:0], ras_tos[2:0], exc_valid, exc_cause[3:0]}`.
- **1-cycle synchronous `flush`:** Clears `head`/`tail`/`count` immediately on branch mispredict or trap redirect.

---

### Sub-Phase 4B: 4-Wide Register Renaming, 64-Entry ROB, Distributed Issue Queues, PRF & Upgraded Execute Pools

#### [NEW] `rtl/Rename/RenameUnit.sv` (Stage 4: `RN`)
- **Speculative RAT (`32` INT + `32` FP entries, `12R/4W`):** Maps 4× architectural `{rs1, rs2, rs3, rd}` to 7-bit INT (`p0–p79`, `x0` hardwired to `p0`) and 6-bit FP (`f0–f63`) physical register tags, with full **6-pair intra-bundle RAW/WAW bypass** (`0→1..3`, `1→2..3`, `2→3`).
- **Branch Checkpoint Array (`4` snapshots):** Saves Speculative RAT + Free-List head pointers on branch/jump rename for **1-cycle branch mispredict recovery** without waiting for ROB drain; stalls Rename cleanly if all 4 checkpoints are occupied.
- **Architected RAT (`32` INT + `32` FP):** Updated strictly at 4-wide ROB commit; copied to Speculative RAT on precise traps (`ECALL`, page fault, `MRET`/`SRET`, `SFENCE.VMA`).
- **Circular-FIFO Free Lists (64-slot power-of-2 FIFOs):** 80-entry INT (`48` initially free `p32..p79`) and 64-entry FP (`32` initially free `p32..p63`); 4-wide pop at `RN`, 4-wide reclaim + `arch_fl_head` advance at `CM` for leak-proof 1-cycle checkpoint and trap recovery.

#### [NEW] `rtl/Commit/ROB.sv` (Stages 5 `DISP` & 10 `CM`)
- **64-entry circular Reorder Buffer** (4-wide allocate, 9 specialized per-cluster completion ports [`5× INT ALU`, `1× RV32M`, `2× FP`, `1× LSU`] with zero CDB stalls, 4-wide in-order commit).
- Per-entry fields: `{valid, ready, pc, rd_arch, prd_new, prd_old, is_fp, is_store, is_branch, is_csr, is_sys, exc_valid, exc_cause, exc_tval, fflags[4:0], br_mispred, br_target, ckpt_id}`.
- **Precise Single-Commit-Point Trap & CSR Serialization:** `CSR*`, `MRET`/`SRET`, `SFENCE.VMA`, `FENCE.I`, `WFI`, and uncacheable MMIO loads/stores only execute/commit at **ROB head** (`rob_head_idx`), preserving Phase 2/3 exact trap semantics (`mepc`/`sepc`, `mtval`/`stval`, `fflags` accumulation, `minstret` +0..+4 per cycle) and driving the 4-wide RVFI co-sim commit interface.

#### [NEW] `rtl/Issue/IssueQueue.sv`, `rtl/Execute/PRF_INT.sv`, `rtl/Execute/PRF_FP.sv`, `rtl/Execute/INT_ExecCluster.sv` & `rtl/Execute/FP_ExecCluster.sv`
- **Why Merged-PRF beats Classic Tomasulo on Sky130:** Each `IssueQueue` stores only physical register tags + ready bits (`~28 b/entry`), reading `PRF_INT`/`PRF_FP` once in the dedicated `RR` stage after issue select.
- **Parameterized `IssueQueue`** instantiated 3×:
  - `u_iq_int` (20 entries, up to 4-wide dispatch): issues up to **5 INT ops/cycle** across **`5× general ALU`** (`ALU0`..`ALU2` general INT, `ALU3` general INT + Branch/Jump, `ALU4` general INT + `4× RV32M` launch port gated by 4-bit `muldiv_free[3:0]`).
  - `u_iq_fp` (16 entries, up to 2-wide dispatch): tracks a 7-bit **`subcore_free[6:0]`** mask (`{div_free[1:0], fma_free[1:0], acu_free[2:0]}`) and issues up to **2 FP ops/cycle** (`Port 0`: 3R for FMA/ACU/DIV; `Port 1`: 2R for ACU/DIV) — keeping all **7 multi-cycle FP subcores concurrently active** with only `5R/2W` on `PRF_FP`!
  - `u_iq_mem` (12 entries, up to 2-wide dispatch): issues 1 load/store AGU op/cycle to `LSQ`.
- **`INT_ExecCluster.sv`:**
  - Instantiates **`5× ALU`** (`ALU0..ALU4`) + **`4× RV32M`** (each wrapped with `{valid, prd, rob_idx}` sideband and 1-entry output skid buffer feeding a dedicated RV32M CDB writeback port).
- **`FP_ExecCluster.sv` (Replaces Serial `FPU.sv` Wrapper):**
  - Instantiates **`3× ACU_Core`**, **`2× FMA_Core`**, and **`2× DIV_SQRT_Core`** with independent per-subcore OoO shims (`unpack_fp`, `{valid, prd, rob_idx, hart_id, rm}` sideband, and 1-entry output skid buffer).
  - Feeds a **2-wide FP CDB Writeback Arbiter** (`DIV_SQRT[1:0] > FMA[1:0] > ACU[2:0]`) writing up to 2 completed FP results/cycle to `PRF_FP` + `ROB`.
- **`PRF_INT` (`96 × 32b`, 2-copy replicated banks)** & **`PRF_FP` (`64 × 64b`, `5R/2W`)**: Replaces `RegFile.sv`, `FP_RegFile.sv`, and `HazardUnit.sv`. Dedicated `RR` stage (`ISS → RR → EX`) protects `100 MHz`.

---

### Sub-Phase 4C: Split Load-Store Queue & Non-Blocking L1D MSHRs

#### [NEW] `rtl/Memory/LSQ.sv`
- **8-entry Load Queue (LQ) + 8-entry Store Queue (SQ)** allocated in program order at `DISP` (up to 2 mem ops/cycle):
  - **Address Calculation & `u_dtlb` Translation (`MEM1`):** Issued out-of-order once base address operand is ready; `Sv32` page faults are recorded in ROB and raised precisely at commit.
  - **Store-to-Load Forwarding (`MEM1`):** Younger loads CAM-search older SQ entries on physical address (`PA[31:3]`) + byte mask; full-match forwards in 1 cycle, partial overlap stalls until older store drains.
  - **Memory Disambiguation & Replay:** Speculative loads issued ahead of unresolved older stores check LQ upon store address resolution; matching younger load triggers a lightweight ROB replay.
  - **ROB-Gated Store Commit & Uncacheable MMIO:** Stores only drain from SQ head to `L1D_Cache_64` once committed by ROB; uncacheable MMIO (`!dtlb_pa_ppn[19]`) waits for ROB head to preserve strictly-once side effects.

#### [MODIFY] `rtl/Memory/L1D_Cache_64.sv`
- Add a **4-entry MSHR table** for hit-under-miss and miss-under-miss (up to 4 outstanding cache-line fills, secondary-miss merging on matching `PA[31:4]`, AXI4 `ARID`/`RID` 2-bit transaction tagging).
- Preserve the Phase 2.5 registered `TAG_CHECK -> TAG_RESP` SRAM capture pipeline (`+0.23 ns` r2r slack @ `100 MHz`).
- Reserve `snoop_inval_*` hook ports (tied off in Phase 4, activated in Phase 6A).

#### [MODIFY] `rtl/Top_Level/RISCV_Core.sv` & `rtl/Top_Level/AXI_Interconnect.sv`
- Replace the 5-stage in-order pipeline inside `RISCV_Core.sv` with the 4-wide, 10-stage OoO datapath while keeping `RISCV_Core` top-level AXI4/IRQ ports backward-compatible with `RISCV_SoC_Top.sv` (and expanding the `` `ifdef SIMULATION `` RVFI commit port to 4 lanes).
- Upgrade `AXI_Interconnect.sv` `m_l1d` path to propagate 2-bit `arid`/`rid` for outstanding MSHR fills into `L2_Cache`.

---

## Sky130 Physical Design & Hierarchical Layout Plan

Grounded in the verified Phase 3 Sky130 baseline (`.agents/CONTEXT.md` & `scripts/run_librelane.py`):
- **Phase 3 Baseline:** Flat `RISCV_SoC_Top` reached `11.20 mm²` (`3500 × 3200 µm`, `1.906 mm²` stdcells + `3.752 mm²` across 16 OpenRAM macros) and degraded to **`-5.161 ns` (`65.9 MHz` pre-resizer)** from flat cross-die wirelength, whereas standalone `L2_Cache` closed at **`+2.63 ns` (`135.6 MHz`)** and `FPU` closed full 9-corner GDSII at **`+0.55 ns` (`105.8 MHz`)**.

### Stage 4D Hierarchical Hardening Strategy (Mandatory Before Phase 4 Top PnR)
1. **Harden Independent Leaf Compute & Cache Macros First** (parallelizable in LibreLane `--tier2 --full`, reusing existing 10-seed-verified RTL blocks):
   - **`ACU_Core` Leaf Macro (stamped 3×):** `~150–170k µm²` stdcells each (`~0.25 mm²` macro × 3 = `0.75 mm²`).
   - **`FMA_Core` Leaf Macro (stamped 2×):** `~280–320k µm²` stdcells each (`~0.48 mm²` macro × 2 = `0.96 mm²`).
   - **`DIV_SQRT_Core` Leaf Macro (stamped 2×):** `~100k µm²` stdcells each (`~0.18 mm²` macro × 2 = `0.36 mm²`).
   - **`RV32M` Hard Macro (stamped 4×):** `~0.45 × 0.45 mm` (`0.20 mm²` macro × 4 = `0.80 mm²`, `106.5k µm²` stdcells each, `99.2+ MHz` proven).
   - **`L2_Cache` Hard Macro (1×):** `2600 × 2100 µm` (`5.46 mm²`, 9 OpenRAM macros + `378.5k µm²` stdcells, `135.6 MHz` proven).
   - *(Note: **`5× ALU`** is only `5 × 8.4k = 42.0k µm²` total and stays flat inside the central stdcell sea.)*
2. **Estimated Phase 4 4-Wide OoO Core Stdcell Delta:**
   - Removed in-order `RegFile`/`FP_RegFile`/`HazardUnit` (`~180k µm²`) and monolithic `FPU.sv` serial wrapper.
   - Added `BranchPredictor` (`~165k µm²`), 16-entry `FetchBuffer` + 4× Decoder (`~95k µm²`), 4-wide `RenameUnit` + 64e `ROB` (`~490k µm²`), `IssueQueue` ×3 (`20e/16e/12e`, `~390k µm²`), replicated `PRF_INT` (`96×32b`) + `PRF_FP` (`64×64b`, `5R/2W`) (`~780k µm²`), `5× ALU` (`~42k µm²`), `INT_ExecCluster` + `FP_ExecCluster` skid/arbiters (`~85k µm²`), `LSQ` + 4-entry MSHR (`~220k µm²`).
   - **Net Phase 4 `RISCV_Core` flat stdcells** (with `3× ACU`, `2× FMA`, `2× DIV_SQRT`, `4× RV32M` hardened as 11 leaf macros): `~2.45–2.75 mm²`, while total hardened compute macro area is `2.87 mm²` + L1I/L1D OpenRAM macros (`1.57 mm²`: 4× `64x128` L1I + 5× L1D).
3. **Target Phase 4 `RISCV_SoC_Top` Floorplan (`4800 × 4200 µm` = `20.16 mm²`):**
   - **North Bay:** Hardened `L2_Cache` macro (`2600 × 2100 µm`) + `AXI_Interconnect` & peripherals in Northeast channel.
   - **South Bay:** Grouped inward-facing `L1D_Cache_64` (5 SRAM macros) + upgraded 4 KB `L1I_Cache` (4× `sram_sp_64x128_wm` SRAM macros), keeping inward-facing pin orientation (`FS`/`N`).
   - **West / East Compute Flanks:** Place `2× FMA_Core` + `2× DIV_SQRT_Core` hardened leaf macros along the West flank and `3× ACU_Core` + `4× RV32M` along the East flank (`>= 120 µm` routing channels), leaving the central sea open for `ROB`/`IQ`/`PRF`/`5× ALU`/`LSQ` stdcells (`~35–40%` target density, `MAX_FANOUT=24`).
   - **OpenRAM Power Pin Action:** Re-run OpenRAM with `route_supplies = True` on L1 macros so `PDN_CONNECT_MACROS_TO_GRID: true` works cleanly across all macros in Tier 2 signoff.

---

## Verification Plan

### Automated Tests
1. **Clean-Room Black-Box C++ DV (`verilator-dv` via `clean_dv_workflow.py`, 10 seeds each):**
   - New/updated standalone suites: `BranchPredictor`, `L1I_Cache` (4 KB 128-bit VIPT), `FetchBuffer`, `RenameUnit`, `ROB`, `IssueQueue`, `INT_ExecCluster` (`5× ALU + 4× RV32M`), `FP_ExecCluster` (`3× ACU + 2× FMA + 2× DIV_SQRT`, 2-wide asymmetric issue, skid backpressure, `fflags` tagging), `LSQ`, and non-blocking `L1D_Cache_64` (4-entry MSHR hit/miss-under-miss, secondary-miss merge, AXI out-of-order `RID` return).
2. **Formal Verification (`verif/formal/`, `sby` + `z3` locally via `./flow.py sby`):**
   - `RenameUnit` + `ROB`: prove no physical register leaks or double-allocation across arbitrary 4-wide alloc/commit/branch-checkpoint-rollback/trap-flush sequences.
   - `LSQ`: prove store-to-load forwarding equivalence and memory-order replay safety.
3. **System Simulation & Differential ISS Co-Simulation (`./flow.py sys-sim --cosim --all-modes`):**
   - All existing 33/33 `tests/isa/01`–`11_sv32_vm` tests + 10 seeded random `RV32IMFD` programs must pass with 0 divergences against `rv32_iss.hpp` (extended to 4-wide RVFI commit retirement per cycle).
   - Add `tests/isa/12_ooo_hazards.S` (deep RAW/WAR/WAW chains, branch mispredict recovery, speculative load-store aliasing, precise exception mid-window, IPC & AMAT benchmark comparing against Phase 3's `62,812` cycle baseline).

### Manual Verification (Outside Sandbox)
- Run LibreLane Tier 1 (`--tier1`) on hardened `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`, `L2_Cache` macros and updated `RISCV_SoC_Top` floorplan; verify `0` hold violations, `GRT` overflow `= 0`, and `r2r` slack targeting `>= 0.0 ns` (`100 MHz`) post-resizer.
