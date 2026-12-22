# Phase 6 Implementation Plan: `SoC_Uncore`, Scalable Shared L3 Directory (`MSI` → `MESI`), & Hybrid Multi-Core Verification

## Goal Description

Phase 6 introduces the shared **Uncore fabric (`SoC_Uncore.sv`)** and **Scalable Shared Directory-Coherent L3 Cache (`L3_Cache.sv` / `L3_Bank.sv`)** as a dedicated architectural milestone *before* stamping multiple physical RTL core clusters, `RV32A`/HTM, high-speed I/O, or the Hybrid GPU in Phases 7–8.

By establishing a clean, parameterized `SoC_Uncore` boundary first — and pairing it with a **Stage A Hybrid Multi-Core Verification Harness (`1×` Real RTL `Core_Cluster` + `(N-1)×` In-Process `rv32_iss.hpp` + Behavioral MESI-L2 Proxies wired directly into real RTL `SoC_Uncore` + `L3_Cache`)** — we formally prove directory coherence, validate cross-core IPIs/IRQs and adversarial snoop races at near single-core simulation speed, and harden the reusable `L3_Bank` Sky130 macro before Phase 7 brings up multi-core RTL:

- **Sub-Phase 6A — `SoC_Uncore` Boundary, `Coherent_Interconnect`, `AXI_to_APB_Bridge`, & Expanded Multi-Hart `CLINT`/`PLIC`:**
  - Define a clean, uniform **`SoC_Uncore.sv`** top-level module exposing `NUM_CORES` (`2..4`) homogeneous coherent core ports (`core_coh_if` + per-core `{msip, mtip, meip, seip}` IRQ bundles), **ACE-Lite I/O-coherent DMA ports** (reserved for Phase 7C Ethernet/USB and Phase 8 Hybrid GPU), and a **64-bit external memory master port** (`ext_mem_axi`, targeting `Axi4OooSlave64` in simulation and Phase 7C `HyperRAM_AXI` on silicon).
  - Move slow MMIO peripherals (`BootROM`, `UART`, `GPIO`, `Timer`, `SPI`, plus optional `I2C`/`WDT`) behind **`AXI_to_APB_Bridge.sv`** to keep `Coherent_Interconnect` narrow and fast.
  - Scale `CLINT_AXI` (`NUM_HARTS = 2 * NUM_CORES`) and `PLIC_AXI` (`NUM_SOURCES = 32`, `2 * NUM_HARTS` contexts + MSI write target `0x0C2F_F000`) inside `SoC_Uncore`.
- **Sub-Phase 6B — Scalable 4-Bank Shared L3 Directory (`MSI` Bring-Up → `MESI` Activation, Far-AMO ALU, Non-Allocating DMA):**
  - Build a **64 KB Shared L3 (`L3_BANKS = 4 × 16 KB`, 4-way, 16 B lines)** parameterized cleanly across `L3_BANKS`, `L3_SETS`, `L3_WAYS`, and `LINE_BYTES` so scaling to **128 KB+ (`4 × 32 KB`, 64 B lines)** for Quad-Core + GPU requires only parameter/macro swaps.
  - Implement directory coherence in two disciplined steps: **bring up and formally prove 3-state `MSI` (`I`/`S`/`M`) first**, then activate the **`E` (Exclusive) state for full 4-state `MESI`** (explicitly **skipping `MOESI` `O` state** to keep Sky130 area, timing, and formal proofs lean; Phase 7B Best-Effort HTM rides directly on top of these MESI snoops).
  - Include a per-bank **Far-Atomic (`AMO*`) ALU** and **`non_alloc` (`ARCACHE`/`AWCACHE`) bypass** for I/O-coherent DMA and Phase 8 GPU display scanout.
- **Sub-Phase 6C — `verif/common/` v3.1 & Stage A Hybrid Multi-Core Verification Harness:**
  - Extend `verif/common/` to **v3.1**: multi-outstanding pipelined writes (`queue_write()` + OOO `BID`), SFINAE `ARCACHE`/`AWCACHE` + snoop-channel BFM, and a reusable **`CoherentRefModel` (SWMR scoreboard)**.
  - Build **`Hybrid_SMP_tb_top.sv` + C++ Behavioral MESI-L2 / `rv32_iss.hpp` Core Proxy** connecting `1×` real RTL `Core_Cluster` (Port 0) and `(N-1)×` ISS+Behavioral-L2 peer cores (Ports `1..N-1`) to the **real RTL `SoC_Uncore` + `L3_Cache`**, enabling fast multi-hart bring-up and cycle-exact adversarial snoop/coherence stress before Phase 7 stamps full multi-core RTL.

---

## User Review Required

> [!IMPORTANT]
> **Pre-Phase 6 Uncore Interface Alignment (Finalize Before Coding Starts):**
> Before implementing Sub-Phase 6A RTL, we will explicitly finalize the `SoC_Uncore.sv` contract:
> 1. **Core Coherence Port (`core_coh_if`):** 64-bit multi-ID AXI4 request/response channels (`ARID`/`AWID`/`RID`/`BID`) + dedicated back-snoop request/response channel (`SNOOP_RD_SHARED`, `SNOOP_RD_UNIQUE`, `SNOOP_INVAL`, `SNOOP_DATA_WB`) + `AMO` sideband attributes.
> 2. **I/O-Coherent Master Ports (ACE-Lite style):** `ReadOnce` / `WriteUnique` + `non_alloc` hint for Phase 7C Ethernet/USB and Phase 8 GPU Blitter/Scanout.
> 3. **Hybrid Verification Export:** Clean top-level pin exposure for `port[1..N-1]` + `irqs[1..N-1]` so `Hybrid_SMP_tb_top.sv` requires **zero RTL changes** between Stage A (1 RTL + N-1 ISS) and Stage B (N× RTL in Phase 7).

> [!NOTE]
> **Coherence Protocol Decision (`MSI` → `MESI`, Skipping `MOESI` and Pure Transactional Coherence):**
> - Pure transactional coherence (TCC-style) is **rejected** because standard RISC-V OSes (`xv6`/Linux/`RV32A`), irrevocable DMA (`Ethernet`/`USB`), real-time `DPI` scanout, and `200 MB/s` HyperRAM require non-transactional write-back coherence without global commit serialization.
> - **`MOESI` (`O` state) is skipped** because on-die 100+ MHz L3 makes dirty-sharing complexity unnecessary at 2–4 cores.
> - **`MSI` is brought up and formally proved (`sby` SWMR + deadlock freedom) first**, then **`E` (Exclusive) is enabled for full `MESI`** using the exact same 2-bit `coh_state[1:0]` tag field — cutting private read-then-write upgrade traffic with zero SRAM macro changes.

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph StageA["Port 0..N-1: Uniform Core Interface (Stage A Hybrid -> Stage B Full RTL)"]
        C0["Port 0: Real RTL Core_Cluster 0<br/>(Phase 5 RISCV_Core_Tile + L2_Cache)"]
        C1["Ports 1..N-1:<br/>Phase 6 Stage A: C++ rv32_iss + Behavioral MESI-L2 Proxy<br/>Phase 7 Stage B: Real RTL Core_Cluster 1..N-1"]
    end

    subgraph Uncore["SoC_Uncore.sv (NEW Phase 6 Boundary)"]
        COH["Coherent_Interconnect.sv<br/>(NUM_CORES = 2..4 + I/O Coherent Ports + Snoop Router)"]

        subgraph L3["L3_Cache.sv (64 KB Baseline -> 128 KB+ Param)"]
            B0["L3_Bank 0<br/>16 KB 4-Way<br/>Directory + Far-AMO"]
            B1["L3_Bank 1<br/>16 KB 4-Way<br/>Directory + Far-AMO"]
            B2["L3_Bank 2<br/>16 KB 4-Way<br/>Directory + Far-AMO"]
            B3["L3_Bank 3<br/>16 KB 4-Way<br/>Directory + Far-AMO"]
        end

        SYS["CLINT_AXI (2*N Harts)<br/>PLIC_AXI (32-Src + MSI)"]
        APB["AXI_to_APB_Bridge<br/>BootROM • UART • GPIO • Timer • SPI"]
        RES["Reserved Ports:<br/>Phase 7C: HyperRAM / Eth RMII / USB ULPI<br/>Phase 8: Hybrid GPU (Coherent + non_alloc)"]

        COH <--> B0 & B1 & B2 & B3
        COH --> SYS & APB
        COH <--> RES
    end

    C0 <-->|"core_coh_if[0] + IRQs[0]"| COH
    C1 <-->|"core_coh_if[1..N-1] + IRQs[1..N-1]"| COH
    L3 -->|"64b Multi-ID AXI4"| EXT["ext_mem_axi<br/>(Phase 6: Axi4OooSlave64 | Phase 7C: HyperRAM_AXI)"]
```

---

## Proposed Changes

### Sub-Phase 6A: `SoC_Uncore`, `Coherent_Interconnect`, `AXI_to_APB_Bridge` & Multi-Hart Interrupts

#### [NEW] `rtl/Uncore/SoC_Uncore.sv` & `rtl/Uncore/Coherent_Interconnect.sv`
- Encapsulate all shared SoC infrastructure behind a clean parameterized wrapper (`NUM_CORES = 2` default, scalable to `4`; `NUM_IO_MASTERS = 3` for Ethernet, USB, GPU).
- Route cacheable requests (`PA[31] == 1`, `0x8000_0000 – 0xFFFF_FFFF`) by bank-interleaved address (`pa[5:4]` for 16 B lines, `pa[7:6]` for 64 B lines) to the 4 `L3_Bank` instances.
- Route uncacheable MMIO (`PA[31] == 0`) to `CLINT_AXI`, `PLIC_AXI`, `AXI_to_APB_Bridge`, and reserved Phase 7C/8 high-speed MMIO windows (`0x2000_xxxx` Eth/USB, `0x3000_xxxx` GPU), returning `DECERR` on unmapped regions.
- Implement deadlock-free snoop routing (separate virtual/physical snoop request & response channels so snoops never block behind memory requests).

#### [NEW] `rtl/Uncore/AXI_to_APB_Bridge.sv`
- Lightweight AXI4-to-APB bridge grouping slow MMIO peripherals (`BootROM`, `UART`, `GPIO`, `Timer`, `SPI`, future `I2C`/`WDT`) onto a single slave port of `Coherent_Interconnect`.

#### [MODIFY] `rtl/Top_Level/CLINT_AXI.sv` & `rtl/Top_Level/PLIC_AXI.sv`
- Scale `CLINT_AXI` cleanly for `NUM_HARTS = 2 * NUM_CORES` (`msip[h]` at `0x0000 + 4*h`, `mtimecmp[h]` at `0x4000 + 8*h`, single shared 64-bit `mtime`).
- Expand `PLIC_AXI` to `NUM_SOURCES = 32`, `2 * NUM_HARTS` contexts (M/S per hart), and an **MSI write-register (`0x0C2F_F000`)** for Phase 7C/8 DMA interrupts.

---

### Sub-Phase 6B: Scalable 4-Bank `L3_Cache` / `L3_Bank` Directory (`MSI` → `MESI`)

#### [NEW] `rtl/Memory/L3_Cache.sv` & `rtl/Memory/L3_Bank.sv`
- **Parameterized Geometry:**
  - Baseline: `L3_BANKS = 4`, `BANK_KB = 16` (**64 KB total**), `WAYS = 4`, `LINE_BYTES = 16` (128-bit lines).
  - Expansion (`128 KB+` / `64 B` lines): set `BANK_KB = 32`, `LINE_BYTES = 64` and swap OpenRAM macros — zero directory FSM rewrite.
- **Directory Tag Format:** `{valid, dirty, coh_state[1:0], owner_id[1:0], sharer_mask[NUM_CORES-1:0], tag}` stored in `sram_sp_96x256_wm4` (widened from proven `sram_sp_88x256_wm4`), reusing `8× sram_sp_64x256_wm` per bank with the proven `L2_Cache` `138 MHz` registered `S_TAG_CHECK -> S_TAG_RESP` SRAM capture pipeline.
- **Staged Coherence Bring-Up:**
  1. **Step 6B.1 (`MSI`):** Implement `Invalid`, `Shared`, `Modified`, unicast/multicast snoop invalidation from `sharer_mask`, dirty snoop writeback capture, and inclusive back-invalidation on L3 capacity eviction. Prove SWMR + deadlock freedom in SymbiYosys.
  2. **Step 6B.2 (`MESI`):** Activate `Exclusive` (`E`) allocation on clean unshared `ReadShared` misses (`sharer_mask == 1 << req_core` and no other sharers), allowing silent `E -> M` upgrades in private L2s; re-prove in SymbiYosys.
- **Far-Atomic (`AMO*`) ALU & I/O-Coherent DMA Support:**
  - Per-bank 32-bit `AMO` ALU (`SWAP`/`ADD`/`XOR`/`AND`/`OR`/`MIN`/`MAX`/`MINU`/`MAXU`) executes contended atomics directly at the Point of Coherence.
  - Honors `non_alloc` (`ARCACHE`/`AWCACHE`) hints from ACE-Lite I/O/GPU ports: snoops CPU sharers for coherency without allocating streaming DMA lines into L3 ways.

---

### Sub-Phase 6C: `verif/common/` v3.1 & Stage A Hybrid Multi-Core Verification Harness

#### [MODIFY] `verif/common/axi4_dv.hpp` & [NEW] `verif/common/coherent_dv.hpp` (`verif/common/` v3.1)
1. **Multi-Outstanding Pipelined Writes (`queue_write()` + OOO `BID`):** Mirror v3's multi-ID pipelined read support on `Axi4MasterBFM` and `Axi4WriteChannel` for posted L3 writebacks and DMA write bursts.
2. **SFINAE `ARCACHE`/`AWCACHE` & Snoop-Channel BFM:** Automatically drive/check `non_alloc` attributes and `SNOOP_RD_SHARED`/`SNOOP_RD_UNIQUE`/`SNOOP_INVAL`/`SNOOP_DATA_WB` handshakes when present on DUT wrappers.
3. **Shared `CoherentRefModel` (SWMR Scoreboard):** Passive multi-port checker verifying Single-Writer / Multiple-Reader invariants, expected `sharer_mask`, and Point-of-Coherence data freshness across `N` master ports (reused by `L3_Bank_tb.cpp`, `L3_Cache_tb.cpp`, and `Hybrid_SMP_sim`).

#### [NEW] `verif/System/Hybrid_SMP_tb_top.sv`, `verif/System/behavioral_mesi_l2.hpp`, & [MODIFY] `verif/System/RISCV_SoC_sim.cpp`
- **Stage A Hybrid Multi-Core Harness (`1×` RTL `Core_Cluster` + `(N-1)×` ISS + Behavioral MESI-L2 Proxies):**
  - `Hybrid_SMP_tb_top.sv` connects real RTL `Core_Cluster[0]` to `SoC_Uncore.port[0]` and exports `port[1..N-1]` + `irqs[1..N-1]` to Verilator C++.
  - `behavioral_mesi_l2.hpp` (~150–200 lines) sits between Core `1..N-1`'s `rv32_iss.hpp` instance and `SoC_Uncore` so the ISS peers hold real `I`/`S`/`E`/`M` lines, answer RTL L3 snoops with dirty data, and invalidate their own `lr_valid` reservations on incoming snoops.
  - All ISS peer memory accesses traverse the **real RTL `SoC_Uncore` + `L3_Cache`** backed by a single `Axi4OooSlave64` (`Axi4SparseMemory`), while Core 0's RVFI stream is verified via `rv32_iss.hpp` (using RVFI load-value sync on shared addresses) + the passive `CoherentRefModel` PoC monitor.
  - Supports deterministic **adversarial race injection** (firing snoop invalidations or `ReadUnique` from Core 1 on exact Core 0 cycles).

---

## Sky130 Physical Design & Layout Plan

1. **OpenRAM Macro Strategy:**
   - **64 KB Baseline (`4 × 16 KB`):** Reuse proven `8× sky130_sram_2kbyte_1rw_64x256` per bank + compile `1×` widened directory tag macro `OpenRAM/configs/l3_tag_sram_96x256.py` (`route_supplies = True`).
   - **128 KB+ Expansion Path:** Compile `OpenRAM/configs/l3_sram_64x512.py` (4 KB macro) so the same 4-bank floorplan doubles capacity with minimal macro-count growth.
2. **Hardened `L3_Bank` Macro (`16 KB`):**
   - Mirror `L2_Cache`'s verified `138.3 MHz` r2r / `133.7 MHz` overall pipeline (`S_TAG_CHECK -> S_TAG_RESP` SRAM capture + pre-muxed FF arrays) on a **`~2600 × 2200 µm` (`5.72 mm²`)** die targeting `>= 100 MHz` (`nom_tt`) and clean 9-corner Tier 2 signoff, then stamp **4×** around the central `Coherent_Interconnect` spine in Phase 7.

---

## Verification Plan

### Automated Tests
1. **SymbiYosys Formal Verification (`./flow.py sby` locally — Mandatory for Coherence!):**
   - `L3_Bank` + `Coherent_Interconnect` + abstract 2-core L2 model: formally prove **SWMR (Single-Writer / Multiple-Reader)**, data freshness, snoop deadlock freedom, and inclusive back-invalidation — first in `MSI` mode (6B.1), then in `MESI` mode (6B.2).
   - Re-verify expanded `CLINT_AXI` (`2*N` harts), `PLIC_AXI` (32 sources, multi-hart contexts + MSI), and `AXI_to_APB_Bridge`.
2. **Clean-Room Black-Box C++ DV (`clean_dv_workflow.py`, 10 seeds, using `verif/common/` v3.1):**
   - `L3_Bank` & `L3_Cache`: multi-ID concurrent `queue_read()`/`queue_write()` across 4 banks, `MSI`→`MESI` directory transitions, `non_alloc` DMA snooping without cache thrash, far-AMO correctness, backpressure (`RAND_OOO_BP`), and DRAM fault propagation.
3. **Stage A Hybrid Multi-Core Simulation (`./flow.py sys-sim --hybrid-smp`):**
   - `1×` RTL `Core_Cluster` (Harts 0–1) + `1..3×` ISS/Behavioral-MESI-L2 proxies (Harts 2–7) wired to real RTL `SoC_Uncore` + `L3_Cache`:
     - Cross-core `CLINT` IPI ping-pong (`msip` wakeups in both directions) & `PLIC` external/MSI IRQ routing.
     - Shared-memory producer-consumer queues, directory thrashing across all 4 L3 banks, and adversarial snoop-vs-dirty-eviction race tests.

### Manual Verification (Outside Sandbox)
- Characterize and harden standalone `L3_Bank` (`16 KB`) in LibreLane (`--tier1 --sky130-sram` → `--tier2`), confirming `>= 100 MHz` timing closure and `0` DRC/LVS/hold violations before Phase 7 multi-core floorplanning.
