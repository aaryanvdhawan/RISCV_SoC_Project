# Phase 5.5 Implementation Plan: Hierarchical Full-Core GDSII Physical Layout (`RISCV_Core_Tile` & Release 2)

> **Position in Roadmap:** Immediately follows **Phase 5 (2-Way SMT)** and precedes **Phase 6 (`SoC_Uncore` + Shared L3)** & **Phase 7 (Quad-Core Stamping)**.
> **Target Deliverable (GitHub Release 2):** Complete, DRC/LVS/PSM-clean Sky130 GDSII physical layout of the **4-wide Out-of-Order + 2-way SMT `RISCV_Core_Tile`** (`RISCV_Core[X]`) matching the target multi-core floorplan spreadsheet (`Impromptu Core layout`), plus the single-core **`RISCV_SoC_Top`** release wrapper (`1× RISCV_Core_Tile` + North `SoC_Peripherals` strip).
> **Signoff Strategy:** Two-pass LibreLane flow — **Pass 1** fast 2-corner (`nom_tt_025C_1v80`, `min_ff_n40C_1v95`) full RTL-to-GDSII to validate floorplan, PDN connectivity, routing, and timing → **Pass 2** full Tier 2 (all 9 Sky130 corners, full resizer, DRC/LVS/Antenna) signoff promotion.

---

## 1. Architectural Boundary & Module Naming (Single-Core Release 2 → Quad-Core Phase 7)

### Core vs. Uncore Ownership Rule (Why Peripherals Must NOT Repeat Per Core)

In a multi-core RISC-V SoC (`NUM_CORES = 2..4`, `2× NUM_HARTS` SMT threads), **`CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI`, and `BootROM_AXI` must NOT be duplicated inside each core tile**:

1. **RISC-V SMP Semantics (`xv6`, OpenSBI, Linux):**
   - `CLINT` maintains a **single global synchronized 64-bit `mtime`** shared across all cores/harts, with per-hart `msip[h]` and `mtimecmp[h]` registers inside one shared `CLINT_AXI` (`0x0200_0000`).
   - `PLIC` is a **single global interrupt router** (`0x0C00_0000`) dispatching shared external IRQs (`UART`, `GPIO`, `Timer`, `SPI`, Ethernet, USB, GPU) to per-hart M/S contexts.
   - `UART`, `GPIO`, `Timer`, `SPI`, and `BootROM` are chip-wide shared MMIO devices tied to a single set of top-level chip pads.
2. **Alignment with Target Chip Floorplan (`Impromptu Core layout`):**
   - **North Gray Bar (`SoC_Uncore` + DRAM Controller):** Holds all chip-wide shared infrastructure (`CLINT`, `PLIC`, `UART`, `GPIO`, `Timer`, `SPI`, `BootROM` behind `AXI_to_APB_Bridge`, `Coherent_Interconnect`, and DRAM/HyperRAM controller).
   - **Center Orange Spine (`L3_Cache`):** Shared directory-coherent L3 (`Phase 6`).
   - **4× Mirrored Core Tiles (`RISCV_Core_Tile`, instantiated as `gen_core[0..3].u_core_tile` — i.e., `RISCV_Core[X]`):** Two normal (`N`) on the West and two horizontally mirrored (`MY`) on the East so every tile's **East/West `AXI` interface (`>>>>>` / `<<<<<`)** plugs directly into the central `L3_Cache` spine.

### Clean Module Naming & Hierarchy Split

| Module Name | File | Scope & Responsibility | Phase 7 Multi-Core Reuse |
| :--- | :--- | :--- | :--- |
| **`RISCV_Core`** | `rtl/Top_Level/RISCV_Core.sv` | 4-wide, 10-stage, **2-way SMT** OoO core (`ROB`, `BranchPredictor`, `PRF_INT`, `PRF_FP`, `INT_ExecCluster`, `FP_ExecCluster`, `L1I_Cache`, `L1D_Cache_64`, `RenameUnit`, `3× IssueQueue`, `LSQ`, `FetchBuffer`, `2× CSR_File` [`h0`/`h1`], `I/D-TLB`, `Sv32_PTW`, + local `Core_AXI_Arbiter`). **Zero chip-wide peripherals inside.** | Unchanged inside `RISCV_Core_Tile` |
| **`Core_AXI_Arbiter`** *(split from `AXI_Interconnect`)* | `rtl/Memory/Core_AXI_Arbiter.sv` | Lightweight local 3-master arbiter (`L1D` 64b > `PTW` 32b > `L1I` 32b): routes cacheable `PA[31]==1` (`0x8000_xxxx`) to private `L2_Cache` and uncacheable MMIO `PA[31]==0` to `m_mmio_axi`. Eliminates the 7 separate peripheral `axi4_if` ports from `RISCV_Core`. | Unchanged inside `RISCV_Core_Tile` |
| **`RISCV_Core_Tile`** *(NEW — hardened `RISCV_Core[X]` macro)* | `rtl/Top_Level/RISCV_Core_Tile.sv` | **The reusable hardened core+L2 GDSII macro** matching one core quadrant of the spreadsheet: `1× RISCV_Core` + private `1× L2_Cache` (16 KB PIPT, future Phase 7 MESI upgrade). Exposes only flat, mirror-clean East-edge pins (`m_mem_axi_*` 64b, `m_mmio_axi_*` 32b, `snoop_inval_*`) and North/East control pins (`irq_msip/mtip/meip/seip[1:0]`, `mtime_in[63:0]`, `core_id[1:0]`). | Stamped `2×` or `4×` (`N` / `MY`) around `L3_Cache` |
| **`SoC_Peripherals`** *(NEW — North Uncore strip for Release 2)* | `rtl/Top_Level/SoC_Peripherals.sv` | Groups chip-wide shared peripherals (`CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI`, `BootROM_AXI` + MMIO decoder/`DECERR`) behind one flat 32-bit AXI4 slave port. Sits in the **North Gray Uncore strip** above `RISCV_Core_Tile`. | Replaced cleanly by `SoC_Uncore` + `AXI_to_APB_Bridge` in Phase 6 |
| **`RISCV_SoC_Top`** | `rtl/Top_Level/RISCV_SoC_Top.sv` | Single-core Release 2 full-chip top-level: instantiates **`1× RISCV_Core_Tile`** + **`1× SoC_Peripherals`**. Preserves 100% compatibility with `./flow.py sys-sim --cosim`, `verif/System/RISCV_SoC_sim.cpp`, and `cocotb`. | Scaled to multi-core `RISCV_SoC_Top` in Phase 7 |

```mermaid
flowchart TB
    subgraph SoCTop["RISCV_SoC_Top (Release 2 Single-Core Chip Layout)"]
        subgraph NorthUncore["North Gray Strip: SoC_Peripherals (Phase 6 -> SoC_Uncore)"]
            MMIO["MMIO Decoder + BootROM_AXI"]
            INTC["CLINT_AXI (2-Hart) + PLIC_AXI (4-Ctx)"]
            IO["UART_AXI • GPIO_AXI • Timer_AXI • SPI_AXI"]
            MMIO --> INTC & IO
        end

        subgraph Tile["RISCV_Core_Tile (Hardened Reusable Macro = RISCV_Core[X])"]
            CORE["RISCV_Core (4-Wide OoO + 2-Way SMT)<br/>ROB • BP • PRF_INT/FP • INT/FP Exec • L1I • L1D • 2x CSR • TLB/PTW • Core_AXI_Arbiter"]
            L2["Private L2_Cache (16 KB, 9 OpenRAMs)"]
            CORE -->|"64b Cacheable (PA[31]=1)"| L2
        end

        CORE -->|"32b m_mmio_axi (PA[31]=0)"| MMIO
        INTC -->|"irq_{msip,mtip,meip,seip}[1:0] + mtime_in"| CORE
        L2 -->|"East Edge m_mem_axi (64b -> Future L3 Spine)"| EXT["External AXI4 Main Memory"]
    end
```

---

## 2. Sky130 Power Delivery Network (PDN) Architecture (Full Rails + Perimeter Power Rings)

### OpenRAM Power Status (Verified Ground Truth)
All 6 compiled OpenRAM macros under `OpenRAM/sky130_sram_*/test_run/` **already have `route_supplies = True`** and expose physical `vccd1` / `vssd1` abutment rings on **`met3` (H, `1.74 µm`) + `met4` (V, `1.74 µm`)** with obstructions restricted to `met1..met4` (**zero `met5`**). OpenROAD `PSM-0040` already verified 100% `VPWR`/`VGND` connectivity on `L1D_Cache_64` and `L2_Cache`. **No OpenRAM recompilation is required.**

### Sky130 5-Metal (`met1..met5`) Hierarchical PDN Rules
Inspecting the Phase 4D compute leaf LEFs (`RV32M`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`) showed they were hardened with default `FP_PDN_MULTILAYER: true` + `RT_MAX_LAYER: met5`, placing `met5` power straps and `met5` obstructions inside leaf macros. To prevent `met5`-on-`met5` collisions across a 3-tier hierarchy while maintaining low IR drop and 100% LVS/PSM connectivity, Phase 5.5 enforces a strict **3-Tier PDN Stack**:

| PDN Tier | Blocks | PDN Topology | LibreLane Settings | Parent Connection Mechanism |
| :--- | :--- | :--- | :--- | :--- |
| **Tier 0: Leaf Macros** | • 6× OpenRAM SRAMs *(ready)*<br>• `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core` *(re-hardened)* | **OpenRAM:** `met3`/`met4` abutment ring<br>**FP Leaves:** **Vertical `met4` full rails only** (no ring, no `met5`) | `--pdn-mode met4_only`<br>`FP_PDN_MULTILAYER: false`<br>`FP_PDN_CORE_RING: false`<br>`RT_MAX_LAYER: met4`<br>`FP_PDN_VWIDTH: 1.6`, `FP_PDN_VPITCH: 60–80` | Parent (`L1I`/`L1D`/`L2`/`BP`/`FP_ExecCluster`) flies horizontal **`met5` full rails** across every Tier-0 macro and drops `via4` arrays at every `met5 × met4` crossing. |
| **Tier 1A: Pure-Stdcell Core Macros** | • `ROB` (2×32e)<br>• `PRF_INT` (96×32)<br>• `PRF_FP` (96×64)<br>• `INT_ExecCluster` (flat 4 ALU + 2 RV32M)<br>• `Core_Ctrl_MMU` (`2× CSR_File` + `2× TLB` + `Sv32_PTW` + `Core_AXI_Arbiter`)<br>• `SoC_Peripherals` *(in `RISCV_SoC_Top`)* | **Vertical `met4` full rails only** (no ring, no `met5`) | `--pdn-mode met4_only`<br>`FP_PDN_MULTILAYER: false`<br>`FP_PDN_CORE_RING: false`<br>`RT_MAX_LAYER: met4`<br>`FP_PDN_VWIDTH: 1.6`, `FP_PDN_VPITCH: 80–100` | `RISCV_Core_Tile` top-level horizontal **`met5` full rails** fly directly over all Tier-1A macros and stitch via `via4` across the entire interior (lowest IR drop, zero `met5` conflicts, unobstructed `met5` over-the-block routing). |
| **Tier 1B: Nested-Macro Subsystems** | • `L2_Cache` (9 OpenRAMs)<br>• `L1D_Cache_64` (5 OpenRAMs)<br>• `L1I_Cache` (4 OpenRAMs)<br>• `BranchPredictor` (1 OpenRAM)<br>• `FP_ExecCluster` (`3× ACU`, `2× FMA`, `2× DIV_SQRT`) | **Internal `met4` V + `met5` H full mesh + Perimeter `met4`/`met5` Power Ring** | `--pdn-mode ring_met5`<br>`FP_PDN_MULTILAYER: true`<br>`FP_PDN_CORE_RING: true`<br>`FP_PDN_CORE_RING_VWIDTH: 3.1`<br>`FP_PDN_CORE_RING_HWIDTH: 3.1`<br>`RT_MAX_LAYER: met4` *(signals never use `met5`)* | Internal `met5` straps feed all nested SRAMs/FP leaves cleanly. Perimeter **Power Ring** exposes wide `met4` (E/W) and `met5` (N/S) `VPWR`/`VGND` docking rails around all 4 edges. |
| **Tier 2: Tile & Chip Top** | • **`RISCV_Core_Tile`** (`RISCV_Core[X]`)<br>• **`RISCV_SoC_Top`** *(Release 2 wrapper)* | **Thick Outer Core Power Ring (`met4`/`met5`, `3.1–5.0 µm`) + Full `met4`/`met5` Stdcell Mesh + Custom Macro-Ring Tap PDN** | `--pdn-mode top_ring`<br>`FP_PDN_CORE_RING: true`<br>`FP_PDN_MULTILAYER: true`<br>Custom `PDN_CFG` (`LibreLane/constraints/RISCV_Core_Tile_pdn.tcl`) | • Overhead `met5` mesh stitches directly onto Tier-1A (`met4_only`) macros.<br>• For Tier-1B (`ring_met5`) macros, top-level `met5` straps are blocked over the interior and **tap onto the macro's outer `met4` vertical ring (`via4`)** (and top-level `met4` straps tap its `met5` horizontal ring).<br>• Outer tile ring exposes clean `VPWR`/`VGND` on all 4 edges for Phase 7 4-core abutment. |

---

## 3. Post-SMT Scaled Macro & Floorplan Sizing (`RISCV_Core_Tile`)

### Phase 4.5.5 → Phase 5 (2-Way SMT) Area Scaling Budget

All macro bounding boxes are sized directly for **post-Phase-5 2-Way SMT** so the floorplan does not need to be redone after SMT lands:

| Block | Phase 4.5.5 Baseline (1-Hart) | Phase 5 SMT Scaling Delta | Post-SMT Stdcell Est. | Hardened Macro Size (`W × H` µm) | Macro Area (`mm²`) | PDN Tier |
| :--- | :--- | :--- | ---: | :---: | ---: | :---: |
| **`ROB`** | `64e` (`0.646 mm²`) | Split `2× 32e` per-hart commit/flush (`+12%`) | `~0.72 mm²` | **`1350 × 1200`** | `1.62` | `1A (met4_only)` |
| **`BranchPredictor`** | `112×64` SRAM + `0.314 mm²` | `2×` GHR/RAS + `hart_id` XOR PHT (`+12%`) | `~0.35 mm²` + SRAM | **`1000 × 800`** | `0.80` | `1B (ring_met5)` |
| **`Core_Ctrl_MMU`** *(NE Purple)* | `1× CSR` + `2× TLB` + `PTW` | `2× CSR_File` (`h0`/`h1`) + hart-tagged `TLB`/`PTW` + `Core_AXI_Arbiter` | `~0.44 mm²` | **`1260 × 620`** | `0.78` | `1A (met4_only)` |
| **`L1I_Cache`** | `4× 64x128` SRAM + `0.265 mm²` | Shared (`0` new SRAMs) | `~0.27 mm²` + SRAM | **`1260 × 1020`** | `1.29` | `1B (ring_met5)` |
| **`L1D_Cache_64`** | `5` SRAMs + `0.262 mm²` | Shared (`0` new SRAMs) | `~0.26 mm²` + SRAM | **`1260 × 1180`** | `1.49` | `1B (ring_met5)` |
| **`L2_Cache`** | `9` SRAMs + `0.405 mm²` | Shared private L2 (`0` new SRAMs) | `~0.41 mm²` + SRAM | **`2600 × 2100`** | `5.46` | `1B (ring_met5)` |
| **`INT_ExecCluster`** | `4× ALU + 2× RV32M` (`0.293 mm²`) | `hart_id` pass-through (`+5%`), hardened flat | `~0.31 mm²` | **`1300 × 650`** | `0.85` | `1A (met4_only)` |
| **`FP_ExecCluster`** | `3× ACU + 2× FMA + 2× DIV_SQRT` | `hart_id` pass-through, 7 `met4_only` leaf macros (`2.63 mm²`) | `~0.06 mm²` + leaves | **`1560 × 2540`** | `3.96` | `1B (ring_met5)` |
| **`PRF_INT`** | `80×32`, `12R/8W` (`0.970 mm²`) | Expanded **`96×32`** (`+20%`) | `~1.17 mm²` | **`1500 × 1400`** | `2.10` | `1A (met4_only)` |
| **`PRF_FP`** | `64×64`, `6R/3W` (`0.425 mm²`) | Expanded **`96×64`** banked (`+50%`) | `~0.64 mm²` | **`950 × 1300`** | `1.24` | `1A (met4_only)` |
| **Top-Level Soft Core Hub** *(Black)* | `Rename` + `FetchBuf` + `3× IQ` + `LSQ` + glue | `2×` RAT (`RenameUnit`), `2×` FetchBuf + `ICOUNT`, hart-tagged `IQ`/`LSQ` | `~1.93 mm²` | Open area `12.05 mm²` (**`~16.0%` soft util**) | — | Top `met4`/`met5` |

*Optional Contingency:* If post-SMT `RenameUnit` (`~0.52 mm²`) + `u_iq_int` (`~0.34 mm²`) push top-level soft cell count above `~180k` cells or lengthen PnR runtime, either can be cleanly promoted to a Tier-1A (`met4_only`) macro inside the central Black hub with zero change to the outer tile geometry.

### Verified `RISCV_Core_Tile` Coordinate Table (`5600 × 5650 µm` = `31.64 mm²`)

All macro placements enforce `>= 100 µm` outer power-ring clearance on all 4 sides and `>= 120 µm` inter-macro routing channels (zero overlaps):

| Instance Path (inside `RISCV_Core_Tile`) | Origin `[X, Y]` (µm) | Size `[W × H]` (µm) | Orientation | Spreadsheet Quadrant | Key Pin-Order Faces (`*_pins.cfg`) |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `u_riscv_core.u_fp_exec` | `[100, 100]` | `1560 × 2540` | `N` | West-Lower (Magenta) | **E:** `PRF_FP` / `u_iq_fp` / CDB |
| `u_riscv_core.u_int_exec` | `[100, 2780]` | `1300 × 650` | `N` | West-Upper (Magenta) | **E:** `PRF_INT` / `u_iq_int` / CDB; **N:** `ROB` |
| `u_riscv_core.u_rob` | `[100, 4350]` | `1350 × 1200` | `N` | North-West (Cyan) | **E:** `BP` / `Rename`; **S:** Hub / CDB |
| `u_riscv_core.u_branch_predictor` | `[1720, 4750]` | `1000 × 800` | `N` | North-Center (Blue-Grey) | **E:** `L1I` / `FetchBuf`; **W:** `ROB`; **S:** Hub |
| `u_riscv_core.u_prf_int` | `[1720, 3100]` | `1500 × 1400` | `N` | Center-West (Black Hub) | **W:** `INT_Exec`; **E/N/S:** `IQ` / `LSQ` / `ROB` |
| `u_riscv_core.u_prf_fp` | `[1780, 1100]` | `950 × 1300` | `N` | Center-SW (Black Hub) | **W:** `FP_Exec`; **N:** `u_iq_fp` / `LSQ` |
| `u_l2_cache` | `[2860, 100]` | `2600 × 2100` | `N` | South-East (Green) | **N:** `s_axi_*` from `Core_AXI_Arbiter`; **NE/E:** `m_axi_*` → East edge |
| `u_riscv_core.l1_dcache_inst` | `[4200, 2340]` | `1260 × 1180` | `N` | East-Lower (Blue) | **W:** `LSQ` / `D-TLB`; **N/S:** `Core_AXI_Arbiter` / `L2` |
| *AXI Outward Egress Channel* | `X=4200..5600, Y=3520..3780` | `1400 × 260` | — | East-Mid (Red `>>>>>`) | **Top `#E` pins:** `m_mem_axi_*`, `m_mmio_axi_*`, `snoop_inval_*` |
| `u_riscv_core.l1_icache_inst` | `[4200, 3780]` | `1260 × 1020` | `N` | East-Upper (Orange) | **W:** `FetchBuf` / `BP`; **N:** `I-TLB`; **S:** AXI |
| `u_riscv_core.u_core_ctrl_mmu` | `[4200, 4930]` | `1260 × 620` | `N` | North-East (Purple) | **N/E:** `irq_*` / `mtime_in` / `core_id`; **W/S:** `ROB` / `L1I` / `L1D` |

### `FP_ExecCluster` Internal Floorplan (`1560 × 2540 µm`, Tier 1B `ring_met5`)

- `FMA_Core[0]` (`904 × 915`) at `[60, 60]`, `FMA_Core[1]` (`904 × 915`) at `[60, 1055]`
- `ACU_Core[0]` (`452 × 462`) at `[1040, 60]`, `DIV_SQRT_Core[0]` (`414 × 425`) at `[1060, 565]`
- `ACU_Core[1]` (`452 × 462`) at `[1040, 1055]`, `DIV_SQRT_Core[1]` (`414 × 425`) at `[1060, 1560]`
- `ACU_Core[2]` (`452 × 462`) at `[550, 2015]` (leaving `[60..500, 2015..2480]` and `[1050..1500, 2015..2480]` open for FP issue shims & 7→2 CDB arbiter)

### Single-Core Release 2 Full-Chip Layout (`RISCV_SoC_Top`, `5800 × 6500 µm` = `37.70 mm²`)

- **South (`Y = 100..5750`):** `1× RISCV_Core_Tile` macro (`5600 × 5650 µm`) at `[100, 100]`
- **North Gray Strip (`Y = 5870..6400`):** `1× SoC_Peripherals` macro (`1800 × 530 µm`, Tier 1A `met4_only`, housing `CLINT`, `PLIC`, `UART`, `GPIO`, `Timer`, `SPI`, `BootROM`) aligned to the North-East above `Core_Ctrl_MMU`, with external peripheral pads (`uart_*`, `gpio_*`, `pwm_out`, `spi_*`) on `#N` and external `m_axi_*` memory bus on `#E`!

---

## 4. Concrete Execution Phases & Checkpoints

### Sub-Phase 5.5A — RTL Boundary Refactoring (Zero Functional Change, Post-Phase-5 SMT)
1. **Extract `Core_AXI_Arbiter.sv` & `Core_Ctrl_MMU.sv` (optional physical grouping):**
   - Split `AXI_Interconnect` into local `Core_AXI_Arbiter` (inside `RISCV_Core`, 3 local masters → `m_mem_axi` 64b to `L2_Cache` + `m_mmio_axi` 32b to `SoC_Peripherals`) and `SoC_MMIO_Crossbar` (inside `SoC_Peripherals`).
   - Optionally wrap `u_csr_h0`, `u_csr_h1`, `u_itlb`, `u_dtlb`, `u_ptw`, and `Core_AXI_Arbiter` into `Core_Ctrl_MMU` (flat ports) if hardening the NE Purple block as a single Tier-1A macro.
2. **Create `RISCV_Core_Tile.sv` & `SoC_Peripherals.sv`, Update `RISCV_SoC_Top.sv`:**
   - Wire `RISCV_Core_Tile` = `RISCV_Core` + `L2_Cache` with flat 1D ports (`m_mem_axi_*`, `m_mmio_axi_*`, `snoop_inval_*`, `irq_*[1:0]`, `mtime_in`, `core_id`).
   - Ensure every hardened macro's default parameter values match its instantiation inside `RISCV_Core` / `RISCV_Core_Tile` so LibreLane's `final/vh/<Mod>.vh` blackbox headers elaborate cleanly under Yosys `read_slang`.
3. **Verification Gate 5.5A:**
   - `./flow.py verilator lint` (0 errors/warnings)
   - `./flow.py sby` (all formal suites PASS)
   - `./flow.py sys-sim --cosim --all-modes` + SMT dual-hart regression (100% PASS)
   - `./flow.py cocotb` (11/11 PASS)

### Sub-Phase 5.5B — Hierarchical LibreLane & 3-Tier PDN Tooling (`scripts/run_librelane.py`)
1. **Generic User-Macro Support in `scripts/run_librelane.py`:**
   - Add `--macro <ModName>[:<run_tag>]` (repeatable) and `--hierarchical` preset for `FP_ExecCluster`, `RISCV_Core_Tile`, and `RISCV_SoC_Top`.
   - Automatically exclude hardened macro RTL files from `VERILOG_FILES`, inject `final/vh/<Mod>.vh` blackbox headers, populate LibreLane `MACROS.<Mod>` (`gds`, `lef`, `nl`, `pnl`, 9-corner `lib`, `spef`), and generate `PDN_MACRO_CONNECTIONS` entries (`<inst_regex> VPWR VGND VPWR VGND`).
2. **3-Tier PDN Modes & Pass 1 Preset:**
   - Add `--pdn-mode {met4_only|ring_met5|top_ring}` implementing the exact metal-stack rules in Section 2.
   - Add `--pass1` preset: fast 2-corner (`nom_tt_025C_1v80`, `min_ff_n40C_1v95`) **full RTL-to-GDSII** flow (runs through DRT + GDS + Magic/KLayout DRC + Netgen LVS + PSM power verification without 9-corner STA overhead).
3. **Constraints, Pin Orders & Custom Top PDN TCL (`LibreLane/constraints/`):**
   - Per-macro pin-order configs (`ROB_pins.cfg`, `BranchPredictor_pins.cfg`, `L1I_Cache_pins.cfg`, `L1D_Cache_64_pins.cfg`, `L2_Cache_pins.cfg`, `INT_ExecCluster_pins.cfg`, `FP_ExecCluster_pins.cfg`, `PRF_INT_pins.cfg`, `PRF_FP_pins.cfg`, `Core_Ctrl_MMU_pins.cfg`, `RISCV_Core_Tile_pins.cfg`, `RISCV_SoC_Top_pins.cfg`) aligning every bus face toward its physical neighbor.
   - Realistic macro SDC budgets (`LibreLane/constraints/<Mod>.sdc`) so standalone macro `reg2out`/`in2reg` budgets reflect actual inter-macro timing budgets rather than pessimistic `2.0 + 2.0 ns` defaults.
   - Custom `LibreLane/constraints/RISCV_Core_Tile_pdn.tcl` & `RISCV_SoC_Top_pdn.tcl` separating Tier-1A (`met4_only` overhead `met5` mesh) from Tier-1B (`ring_met5` perimeter ring taps with interior `met5` obstruction).
4. **Dry-Run Gate 5.5B:** Verify every generated `config.yaml` across all waves with `--dry-run` before launching host LibreLane runs.

### Sub-Phase 5.5C — Pass 1 Bottom-Up Hardening (Fast 2-Corner Full GDSII)
Execute bottom-up locally via `./flow.py batch` / `./flow.py librelane --pass1`:
1. **Wave 1 (Tier 0 — FP Leaves, `met4_only`, parallel):** `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`.
2. **Wave 2 (Tier 1A — Pure-Stdcell Core Macros, `met4_only`, parallel):** `ROB`, `PRF_INT`, `PRF_FP`, `INT_ExecCluster`, `Core_Ctrl_MMU`, `SoC_Peripherals`.
3. **Wave 3 (Tier 1B — Nested-Macro Subsystems, `ring_met5`, parallel):** `BranchPredictor`, `L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `FP_ExecCluster`.
- **Per-Wave Gate:** Verify `[INFO PSM-0040]` 100% power connectivity, `0` routing shorts, `0` DRC/LVS errors, and `>= 100 MHz` @ `nom_tt` before advancing to the next wave.

### Sub-Phase 5.5D — Pass 1 Tile & Chip Assembly (`RISCV_Core_Tile` → `RISCV_SoC_Top`)
1. **Assemble `RISCV_Core_Tile` (`5600 × 5650 µm`):** Run `--pass1 --hierarchical --pdn-mode top_ring`.
2. **Visual & Physical Inspection:** Render GDS in KLayout, confirm 1-to-1 visual match with the spreadsheet (`ROB` NW, `BP` N-center, `Core_Ctrl_MMU` NE, `L1I`/`AXI`/`L1D` East, `L2` SE, `INT`/`FP Exec` West, `PRF_INT`/`PRF_FP`/Hub Center), verify `PSM-0040`, DRC/LVS, routing overflow, and top-level STA (`>= 100 MHz` target; iterate pin faces, channel widths, or SDC budgets if needed).
3. **Assemble `RISCV_SoC_Top` (`5800 × 6500 µm`):** Drop hardened `RISCV_Core_Tile` + North `SoC_Peripherals` strip → verify full single-core chip GDSII.

### Sub-Phase 5.5E — Pass 2 Tier-2 Signoff Promotion (9-Corner Full GDSII)
Once Pass 1 passes all visual, PDN, DRC/LVS, and timing checks:
- Promote Waves 1 → 2 → 3 → `RISCV_Core_Tile` → `RISCV_SoC_Top` to **`--tier2 --prod`** (all 9 Sky130 corners, full post-CTS & post-GRT resizer, Magic/KLayout DRC, Netgen LVS, Antenna signoff).
- Note: Keep macro `run/` artifacts selective in git (avoid committing gigabytes of intermediate ODBs; track final signoff reports, renders, and release-artifact packaging cleanly).

### Sub-Phase 5.5F — Release 2 Closeout & Handoff to Phase 6
- Sync RTL documentation (`sv-doc-gen sync --modified` + `render` `docs/RTL_Documentation.pdf`).
- Update `.agents/CONTEXT.md` and `docs/ROADMAP.md` with verified `RISCV_Core_Tile` & `RISCV_SoC_Top` Tier-2 PPA, die dimensions, and Fmax (and retire the stale Phase 0 OpenRAM `route_supplies = False` note).
- Generate high-resolution KLayout GDSII renders of `RISCV_Core_Tile` and `RISCV_SoC_Top` for **GitHub Release 2** notes.
- **LibreLane Tag Collision Handling (`scripts/run_librelane.py` & `scripts/run_librelane_batch.py`):** Update the LibreLane runners so that re-running a module with an already-existing `--tag` either cleanly overwrites the prior run directory (`--overwrite-tag` / clean replace) or auto-creates a new timestamp-sorted folder (e.g., `runs/<tag>_YYYYMMDD_HHMMSS/`), rather than appending higher step numbers onto an old run directory.

---

## 5. Key Risks & Mitigations

| Risk | Mitigation |
| :--- | :--- |
| **Post-SMT `PRF_INT` (`96×32`) or `PRF_FP` (`96×64`) timing or congestion** | Phase 5 already specifies 2-bank `PRF_FP` (`2× 48×64`); keeping `PRF_INT`/`PRF_FP` as dedicated Tier-1A macros with realistic SDC budgets isolates their mux trees from top-level routing. |
| **Top-level `met5` PDN collision over Tier-1B macros (`L2`, `L1D`, `L1I`, `BP`, `FP_ExecCluster`)** | Enforced via custom `RISCV_Core_Tile_pdn.tcl`: `PDN_OBSTRUCTIONS` / macro-ring grid stops top-level `met5` straps at the Tier-1B perimeter ring and connects via `via4` on the `3.1 µm` ring edges (`PSM-0040` verified in Pass 1 before Tier 2). |
| **Macro-to-macro boundary setup violations (`ROB` ↔ `Rename`, `PRF` ↔ `Exec`, `LSQ` ↔ `L1D`)** | Per-macro `*_pins.cfg` places every bus directly facing its consumer macro (`~120–300 µm` wirelength instead of cross-die routing) + matched inter-macro SDC input/output delay splits. |
| **KLayout DRC RAM / runtime on `~31.6 mm²` die** | Hierarchical GDS streaming + capped `KLAYOUT_DRC_THREADS` (tuned from Phase 2.5's `4.72 GB` observation) + Pass 1 validation before 9-corner Tier 2. |

---

## 6. Live Progress Checkpoint (2026-12-23, `SMT` Branch)

- **5.5A (RTL Refactoring): COMPLETE** — Added `Core_AXI_Arbiter.sv`, `Core_Ctrl_MMU.sv`, `SoC_Peripherals.sv`, `RISCV_Core_Tile.sv`; updated `CSR_File.sv` (`core_id`), `RISCV_Core.sv`, `RISCV_SoC_Top.sv`; `verilator lint` 0 err, `42/42` RVFI co-sim PASS, `11/11` cocotb PASS.
- **5.5B (Tooling & Constraints): COMPLETE** — Added `--pass1`, `--pdn-mode`, `--macro`, `--hierarchical`, `--macro-tag`, `p55-wave1..3` presets, custom `RISCV_Core_Tile_pdn.tcl` / `RISCV_SoC_Top_pdn.tcl`, 13 audited `*_pins.cfg`, and inter-macro SDCs; scaled `RISCV_Core_Tile` to `5900×6000 µm` and `RISCV_SoC_Top` to `6100×6900 µm` with `0` overlaps.
- **5.5C (Pass 1 Hardening, `--tag p55_p1`):**
  - **Wave 1 (3/3 physically clean):** `ACU_Core` (`451.7×462.4 µm`, `+1.47 ns`, `137.9 MHz`), `DIV_SQRT_Core` (`413.9×424.6 µm`, `+2.29 ns`, `131.1 MHz`), `FMA_Core` (`903.9×914.7 µm`, `-0.81 ns` Pass 1 setup only) — all `0` Magic/KLayout DRC, `0` LVS, `PSM-0040` PASS.
  - **Wave 2 (in progress):** `ROB` (`1450×1350 µm`, `83.6k` cells) `0` Magic/KLayout DRC, `0` LVS, `PSM-0040` PASS (deferred Pass 1 setup/hold only); `INT_ExecCluster` stopped/active in `46-openroad-detailedrouting` (`no final/metrics.json`); `Core_Ctrl_MMU` & `SoC_Peripherals` not yet started.
  - **Banked `PRF_INT` & `PRF_FP` Refactor: COMPLETE & VERIFIED** — Flat 96-entry PRFs passed `100 MHz` post-CTS STA (`+0.45 ns` @ `nom_tt`) but choked in `met4_only` GRT (`12.66 m` / `8.77 m` wirelength). Refactored into `3×` identical 32-entry leaf macros (`PRF_INT_Bank.sv` `32×32` `12R/8W`, `1550×550 µm`, `met4_only`; `PRF_FP_Bank.sv` `32×64` `6R/3W`, `950×520 µm`, `met4_only`) + 0-cycle 3:1 output mux & `p0==0` bank-0 gating in `PRF_INT.sv` (`1800×1850 µm`, `ring_met5`) / `PRF_FP.sv` (`1200×1850 µm`, `ring_met5`). Verified with `setup_sv_pathfinder.py`, `./flow.py verilator lint` (0 err), `./flow.py verilator PRF_INT PRF_FP` (2/2 PASS), and `./flow.py sys-sim --cosim` (14/14 PASS, 0 cycle/IPC delta). Updated `run_librelane.py`, `run_librelane_batch.py`, `RISCV_Core_Tile_pdn.tcl` (moved `PRF_INT`/`PRF_FP` to `macro_ring_met5`), `PRF_*_Bank_{pins.cfg,.sdc}`, and dry-run validated all 5 configs (`0` overlaps). **Next:** run local Pass 1 hardening for `PRF_INT_Bank`/`PRF_FP_Bank` + remaining Wave 2 (`INT_ExecCluster`, `Core_Ctrl_MMU`, `SoC_Peripherals`) → Wave 3 (`BranchPredictor`, `L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `FP_ExecCluster`, `PRF_INT`, `PRF_FP`) → Wave 4 (`RISCV_Core_Tile`) → Wave 5 (`RISCV_SoC_Top`).
