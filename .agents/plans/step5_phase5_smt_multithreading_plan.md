# Phase 5 Implementation Plan: 2-Way Simultaneous Multithreading (SMT) on the OoO Core

## Goal Description

Phase 5 upgrades the Phase 4 2-wide Out-of-Order `RV32IMFD` core into a **2-way Simultaneous Multithreading (SMT)** core (`NUM_HARTS = 2`, Hart 0 and Hart 1) capable of executing instructions from both hardware threads in the same cycle across the shared decomposed execution pool (`4× ALU`, `1× RV32M`, `3× ACU_Core`, `2× FMA_Core`, `1× DIV_SQRT_Core`, `LSU`) and caches (`L1I`, `L1D`, `L2`).

By layering SMT directly onto the Phase 4 OoO substrate, the core hides long `FPU`, `SRT_Radix4_Divider`, `L1D/L2` miss, and `Sv32_PTW` latencies with minimal Sky130 area growth (~`12–18%` core stdcell overhead, `0` extra SRAM macros) — turning a single hardened physical core tile into **2 logical CPUs** before Phase 6 builds `SoC_Uncore` + Shared L3 and Phase 7 stamps the tile 2× (4 harts) or 4× (8 harts).

---

## User Review Required

> [!IMPORTANT]
> **Resource Sharing Policy (Static Partitioning vs. Dynamic Sharing with Watermarks):**
> - **Duplicated per Hart (`2×`):** PC, `GHR`/`RAS` pointers, Speculative & Architected RAT (`32` INT + `32` FP per hart), `CSR_File` (`mhartid = {core_id, hart_id}`), Trap/Interrupt ports (`msip`/`mtip`/`meip`/`seip`), and ROB (split as **2× 16-entry statically partitioned ROBs** — or 32-entry dynamic with a 24-entry per-hart cap).
> - **Dynamically Shared (Hart-Tagged):** `PRF_INT` (expanded `64 → 96` entries), `PRF_FP` (`64 → 96` entries), `IssueQueue` (`INT`/`FP`/`MEM`), `LSQ` (hard watermark of max 6/8 entries per hart to prevent one stalled hart from starving the other), `TLB` (extended with 1-bit `hart_id` alongside 9-bit `ASID`), `L1I_Cache`, and `L1D_Cache_64`.

> [!NOTE]
> **Static 2× 16-Entry ROB vs. Dynamic 32-Entry ROB:**
> Partitioning the 32-entry ROB into **2× 16-entry per-hart ROBs** simplifies per-hart in-order commit, eliminates cross-hart flush/squash muxing on branch mispredicts or exceptions, and still gives 16 in-flight instructions per hart (32 total). When one hart is in `WFI` or halted, optional single-thread dynamic ROB fusion can be evaluated if IPC benchmarks justify the extra mux depth.

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph Fetch["ICOUNT 2-Hart Fetch Engine"]
        PC0["Hart 0 PC + GHR/RAS"]
        PC1["Hart 1 PC + GHR/RAS"]
        ICOUNT["ICOUNT Arbiter<br/>(Pick Hart w/ Fewer In-Flight<br/>in FetchBuf + IQ)"]
        L1I["Shared L1I_Cache (VIPT)<br/>+ Shared I-TLB (hart_id + ASID)"]
        FB0["FetchBuf H0 (4e)"]
        FB1["FetchBuf H1 (4e)"]
        PC0 & PC1 --> ICOUNT --> L1I
        L1I --> FB0 & FB1
    end

    subgraph RenameCommit["Per-Hart Architectural State"]
        RAT0["RAT H0 + 2x Ckpt"]
        RAT1["RAT H1 + 2x Ckpt"]
        ROB0["ROB H0 (16e)"]
        ROB1["ROB H1 (16e)"]
        CSR0["CSR_File H0<br/>(mhartid=0, satp0)"]
        CSR1["CSR_File H1<br/>(mhartid=1, satp1)"]
        FB0 --> RAT0 --> ROB0
        FB1 --> RAT1 --> ROB1
        ROB0 <--> CSR0
        ROB1 <--> CSR1
    end

    subgraph SharedOO["Dynamically Shared Execution & Memory (Hart-Tagged)"]
        FL["Shared Free Lists<br/>(96 INT / 96 FP PRF)"]
        IQ["Shared Issue Queues<br/>INT (16e) • FP (8e) • MEM (8e)<br/>{hart_id, rob_idx, prd}"]
        PRF["Shared PRF<br/>INT (96x32b) • FP (96x64b)"]
        FUs["4x ALU • 1x RV32M (Macro)<br/>3x ACU • 2x FMA • 1x DIV_SQRT (Macros)"]
        LSQ["Shared LSQ (8 LQ / 8 SQ)<br/>Hart-Tagged Store Forwarding<br/>& Per-Hart Watermarks"]
        L1D["Shared L1D_Cache_64 + 4e MSHR"]
        FL --> RAT0 & RAT1
        RAT0 & RAT1 --> IQ --> PRF --> FUs & LSQ
        LSQ --> L1D
    end
```

---

## Proposed Changes

### Frontend: `ICOUNT` Fetch Policy & Per-Hart Branch State

#### [MODIFY] `rtl/Fetch/BranchPredictor.sv`
- Duplicate `ghr_q[NUM_HARTS]`, `ras_stack[NUM_HARTS]`, and `ras_tos[NUM_HARTS]`; share the `128`-entry BTB and `1024`-entry Gshare PHT with `hart_id` XORed into the PHT index to minimize cross-thread aliasing.

#### [NEW] `rtl/Fetch/SMT_FetchArbiter.sv`
- Implements **ICOUNT** thread selection (Tullsen et al.): selects the runnable hart (not in `WFI`, not stalled on I-TLB/L1I miss, and with FetchBuffer space) that currently has **fewer instructions in Decode + Rename + Issue Queues**, falling back to round-robin on ties.
- Ensures a thread stalled on an `L1D`/`L2` miss naturally yields 100% of fetch/issue bandwidth to the sibling hart.

#### [MODIFY] `rtl/Fetch/FetchBuffer.sv`
- Split into **2× 4-entry per-hart FetchBuffers** (`FB0`, `FB1`) feeding the 2-wide Rename stage (either 2 instructions from one hart or 1+1 mixed dispatch).

---

### Rename, ROB & Per-Hart Privileged Context

#### [MODIFY] `rtl/Rename/RenameUnit.sv` & `rtl/Commit/ROB.sv`
- Instantiate **2 Speculative/Architected RAT banks** (`RAT0`, `RAT1`, each with 2 branch checkpoints) sharing the unified **96-entry INT** and **96-entry FP** Free Lists (leaving `96 - 2×32 = 32` free rename registers across both harts — enough to keep all 32 ROB entries fed without free-list starvation).
- Instantiate **2× 16-entry ROBs (`ROB0`, `ROB1`)** with independent per-hart flush/squash: a branch mispredict or page fault on Hart 0 flushes **only entries tagged `hart_id == 0`** in `IssueQueue`, `LSQ`, and `ROB0`, leaving Hart 1's in-flight instructions completely untouched!

#### [MODIFY] `rtl/Top_Level/CSR_File.sv`
- Parameterize `HART_ID_RESET` so `mhartid` returns `{core_id, hart_id}` cleanly.
- Instantiate `u_csr_h0` and `u_csr_h1` inside `RISCV_Core`, each with its own `satp`, `mstatus`/`sstatus`, privilege mode, `mepc`/`sepc`, `mcycle`/`minstret`, and dedicated `{msip, mtip, meip, seip}` IRQ inputs.

---

### Shared Execution, LSQ, TLB & Interrupt Expansion

#### [MODIFY] `rtl/Issue/IssueQueue.sv` & `rtl/Execute/PRF.sv`
- Tag every IQ entry with `hart_id` (1 bit) + `rob_idx` (4 bits) so single-hart squashes mask out only the faulting hart's entries in 1 cycle.
- Scale `PRF_INT` (`96 × 32b`) and `PRF_FP` (`96 × 64b`, banked 2× 48-entry for Sky130 mux timing).

#### [MODIFY] `rtl/Memory/LSQ.sv` & `rtl/Memory/TLB.sv` & `rtl/Memory/Sv32_PTW.sv`
- **LSQ Hart Isolation:** Store-to-load forwarding checks **`(sq.hart_id == ld.hart_id)`** (or physical address match for inter-hart visibility on committed stores!) and enforces a per-hart occupancy cap (`<= 6` LQ / `<= 6` SQ entries per hart) to eliminate head-of-line starvation.
- **TLB Hart-Tagging:** Extend `tlb_entry_t` with `logic hart_id` (or match on `{hart_id, asid, vpn}` since each hart has its own `satp` and `priv_mode`). `SFENCE.VMA` on Hart `h` invalidates only entries belonging to Hart `h`.
- **`Sv32_PTW`:** Add `hart_id` arbitration across 4 requestors (`H0/H1 D-TLB > H0/H1 I-TLB`), selecting the corresponding `satp_csr[hart_id]`.

#### [MODIFY] `rtl/Top_Level/CLINT_AXI.sv` & `rtl/Top_Level/PLIC_AXI.sv`
- Parameterize `NUM_HARTS = 2` (and ready for `4`/`8` inside Phase 6 `SoC_Uncore` and Phase 7 Multi-Core):
  - `CLINT_AXI`: per-hart `msip[h]` (`0x0000 + 4*h`) and `mtimecmp[h]` (`0x4000 + 8*h`) sharing the single global 64-bit `mtime`.
  - `PLIC_AXI`: per-hart M-mode & S-mode interrupt contexts (`2 × NUM_HARTS` contexts) so external IRQs can target Hart 0 or Hart 1 independently.

---

## Sky130 Physical Design & Layout Plan

Grounded in the Phase 3 baseline (`1.906 mm²` stdcells flat SoC, `L2_Cache` `5.46 mm²` @ `135.6 MHz`, `FPU` `0.90 mm²` @ `105.8 MHz`) and Phase 4 hardened-macro flow:

1. **Incremental Area Delta over Phase 4 (Zero New SRAM Macros!):**
   - Second `CSR_File`: `+35k µm²` (per-module LibreLane directory `LibreLane/CSR_File` already exists for characterization).
   - Second RAT + split ROB control + ICOUNT + hart-tag squash logic: `+110k µm²`.
   - PRF expansion (`64 → 96` entries INT + FP): `+240k µm²` (mitigated by 2-bank `FP_PRF` or optional OpenRAM-backed multi-bank PRF if needed).
   - `CLINT_AXI` / `PLIC_AXI` 2-hart context expansion: `+25k µm²`.
   - **Total Core Stdcell Increase:** `~+410k µm²` (~`+18%` over Phase 4 core stdcells).
2. **Core-Tile Hardening Checkpoint (Pre-Phase 6/7 Dry Run):**
   - Phase 5 is the ideal checkpoint to harden **`RISCV_Core_Tile` (`RISCV_Core` + `L1I` + `L1D` + hardened `3× ACU` / `2× FMA` / `2× DIV_SQRT` / `2× RV32M` leaf macros)** as a standalone Sky130 macro on a **`3000 × 2800 µm` (`8.40 mm²`)** die (`7` L1 SRAM macros + compute leaf macros + `~2.4–2.6 mm²` core stdcells @ `~38%` util).
   - Closing **`100 MHz` (`10.0 ns`)** on this reusable 2-hart `RISCV_Core_Tile` macro means Phase 6 can plug it into `SoC_Uncore` (Stage A Hybrid Multi-Core) and Phase 7 Dual-Core only needs to stamp `2× RISCV_Core_Tile` alongside private `L2` and `L3_Bank` without re-closing core internal paths!
3. **Timing Risk Hotspots to Guard in RTL:**
   - **Per-hart squash fanout** from `ROB0`/`ROB1` mispredict into `IQ`/`LSQ` → register the flush broadcast (`flush_h0_q`/`flush_h1_q`) cleanly or pipeline squash into the next issue cycle.
   - **96-entry `PRF_FP` read muxes** → keep the dedicated 1-cycle PRF-read stage introduced in Phase 4 and cap `MAX_FANOUT=24`.

---

## Verification Plan

### Automated Tests
1. **Clean-Room Black-Box C++ DV (`clean_dv_workflow.py`, 10 seeds):**
   - `SMT_FetchArbiter` (ICOUNT fairness & starvation-freedom under asymmetric stalls).
   - Updated `TLB` (`hart_id` isolation + per-hart `SFENCE.VMA`), `CLINT_AXI` (2-hart `msip`/`mtimecmp`), and `PLIC_AXI` (4-context routing, plus formal `sby` re-proof!).
2. **Formal Verification (`./flow.py sby` locally):**
   - Prove `ROB0`/`ROB1` + `RenameUnit` cross-hart isolation: flushing Hart 0 never corrupts Hart 1's RAT, ROB, or free-list count.
   - Re-verify `PLIC_AXI` multi-context claim/complete mutual exclusion.
3. **System Simulation (`./flow.py sys-sim --all-modes`):**
   - Regression: All single-hart Phase 1–4 ISA tests (`01`–`12`) running on Hart 0 while Hart 1 executes a background stress loop (and vice-versa).
   - New `tests/isa/13_smt_dual_hart.S`: both harts boot with distinct `mhartid` (`0` vs `1`), run independent `Sv32` page tables (`satp0 != satp1`), exchange software interrupts via `CLINT.msip`, trigger concurrent traps/page-faults on Hart 0 without disturbing Hart 1, and measure aggregate 2-hart IPC speedup over single-hart execution.

### Manual Verification (Outside Sandbox)
- Characterize `RISCV_Core_Tile` in LibreLane (`--tier1 --sky130-sram`) on the `2800 × 2600 µm` tile floorplan; confirm `0` hold violations, `< 5%` GPL overflow, and `100 MHz` closure post-resizer.
