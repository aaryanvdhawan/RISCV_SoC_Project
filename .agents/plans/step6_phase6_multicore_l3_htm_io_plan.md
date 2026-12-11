# Phase 6 Implementation Plan: Multi-Core (`NUM_CORES = 2..4`), Private L2 + Scalable Shared L3, `RV32A` → Best-Effort HTM, HyperRAM & Network/USB I/O

## Goal Description

Phase 6 scales the Phase 5 2-way SMT OoO core tile into a **coherent multi-core SoC** (`NUM_CORES = 2` baseline = **4 logical harts**, parameterized cleanly for `NUM_CORES = 4` = **8 logical harts**), restructures the memory hierarchy to **Core-Private L2 + Shared Directory-Coherent L3**, adds **`RV32A` atomics (6A)** followed by **Best-Effort Hardware Transactional Memory (6B)**, and integrates **Sky130-synthesizable main memory and high-speed I/O (6C)**:

- **Sub-Phase 6A — Multi-Core Tile + Private L2 + Scalable Shared L3 + MESI + `RV32A` (with Reserved HTM Hooks):**
  - Move `L2_Cache` (16 KB, already `135.6 MHz` in Sky130) inside each `Core_Cluster` (private per core).
  - Add a **64 KB Shared L3 Cache (`L3_Cache`)** structured as **4 banks × 16 KB (4-way)** with fully parameterized `L3_BANKS`, `L3_SETS`, `L3_WAYS`, and `LINE_BYTES` so scaling to **128 KB+ (4 × 32 KB, 64 B lines)** for Quad-Core + Phase 7 GPU DMA requires only parameter/macro swaps.
  - Implement **MESI directory coherence** at L3 (Point of Coherence), L2↔L1 back-invalidation, and full **`RV32A`** (`LR.W`/`SC.W`, `AMO*`, `FENCE`) required by `xv6` and Linux SMP.
  - Reserve per-hart `tx_r`/`tx_w` metadata slots and `snoop_conflict` signals in L1D/L2 so Sub-Phase 6B drops in cleanly.
- **Sub-Phase 6B — Best-Effort Hardware Transactional Memory (HTM):**
  - Add custom RISC-V `custom-0` HTM instructions (`TSTART`, `TCOMMIT`, `TABORT`, `TTEST`) leveraging Phase 4/5 RAT/ROB checkpoints + speculative dirty buffering in L1D/L2 + L3 snoop-driven conflict aborts, with software `RV32A` spinlock fallback.
- **Sub-Phase 6C — Sky130-Synthesizable DRAM Controller, Networking & USB HIDs:**
  - **HyperRAM / Octal PSRAM Controller** (`12` pins, `100 MHz` DDR, `200 MB/s`) behind L3 `m_axi_*`.
  - **10/100 Ethernet MAC (RMII, `50 MHz`, ~9 pins)** with L3 I/O-coherent scatter-gather DMA.
  - **USB 2.0 Host Controller (ULPI, `60 MHz`, `12` pins)** with L3 I/O-coherent DMA for keyboard/mouse HIDs (and hubs) in Phase 8.
  - **AXI4-to-APB Peripheral Bridge** grouping slow MMIO (`UART`, `GPIO`, `Timer`, `SPI`, `I2C`, `WDT`) and expanded **`PLIC_AXI`** (`32` sources × `2*NUM_HARTS` contexts + MSI target).

---

## User Review Required

> [!IMPORTANT]
> **Option 2 Confirmed (`RV32A` in 6A → Best-Effort HTM in 6B):**
> Base MESI coherence + `RV32A` + `L3_Cache` will be formally verified (`sby`) and proven with SMP workloads *before* activating Best-Effort HTM in Sub-Phase 6B, preventing mixed MESI/HTM debugging ambiguity while reserving HTM hooks from day one.

> [!WARNING]
> **Sky130 Die Budget: Dual-Core (Baseline) vs. Quad-Core (Expansion):**
> Using verified Phase 3/5 Sky130 macro areas (`L2_Cache` = `5.46 mm²`, `RISCV_Core_Tile` ≈ `7.28 mm²`), a **Dual-Core + Private L2 + 64 KB L3 + I/O** SoC targets roughly **`40–48 mm²`** (feasible with hierarchical tile hardening on a multi-reticle/research Sky130 floorplan). Scaling to **Quad-Core + 128 KB L3** doubles tile area to `~80–95 mm²` — keeping `NUM_CORES` and `L3_BANKS` parameterized lets you run Quad-Core in Verilator (Phase 8) and evaluate Dual-Core vs. Quad-Core Sky130 PnR cleanly.

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph C0["Core Cluster 0 (Harts 0 & 1)"]
        T0["RISCV_Core_Tile 0<br/>2-Wide OoO • 2-Way SMT<br/>L1I/L1D (Back-Inval + TX Bits)"]
        L2_0["Private L2_Cache 0 (16 KB)<br/>MESI + Snoop + TX Buffer"]
        T0 <--> L2_0
    end

    subgraph C1["Core Cluster 1 (Harts 2 & 3)"]
        T1["RISCV_Core_Tile 1<br/>2-Wide OoO • 2-Way SMT<br/>L1I/L1D (Back-Inval + TX Bits)"]
        L2_1["Private L2_Cache 1 (16 KB)<br/>MESI + Snoop + TX Buffer"]
        T1 <--> L2_1
    end

    subgraph Fabric["Coherent System Interconnect & Shared L3 (PoC)"]
        COH["Coherence Crossbar / Snoop Bus<br/>(Scalable NUM_CORES = 2..4 + I/O Coherent Ports)"]
        L3["Shared L3_Cache (64 KB -> 128 KB+ Param)<br/>4 Banks x 16 KB • Directory Sharer Mask<br/>Far-AMO ALU • Non-Allocating DMA Bypass"]
        COH <--> L3
    end

    L2_0 <--> COH
    L2_1 <--> COH

    subgraph IO["6C: Memory & High-Speed I/O (L3 I/O-Coherent DMA)"]
        HYP["HyperRAM / Octal PSRAM Ctrl<br/>(12 pins • 100 MHz DDR • 200 MB/s)"]
        ETH["10/100 Ethernet MAC (RMII 50 MHz)<br/>SG-DMA -> L3"]
        USB["USB 2.0 Host (ULPI 60 MHz)<br/>xHCI-Lite DMA -> L3 (HIDs)"]
        APB["AXI4-to-APB Bridge<br/>BootROM • CLINT • PLIC(32) • UART/GPIO/SPI/Timer/I2C"]
    end

    L3 -->|"64b AXI4"| HYP
    ETH <-->|"I/O-Coherent DMA"| COH
    USB <-->|"I/O-Coherent DMA"| COH
    COH -->|"MMIO (< 0x8000_0000)"| APB
    COH -->|"MMIO Regs"| ETH & USB
    COH -.->|"Phase 7 Reserved Port"| GPU["Phase 7 Hybrid GPU"]
```

---

## Proposed Changes

### Sub-Phase 6A: Private L2, Scalable Shared L3 Directory, MESI & `RV32A`

#### [MODIFY] `rtl/Memory/L1D_Cache_64.sv` & `rtl/Fetch/L1_Instr_cache.sv`
- Activate **L2→L1 back-invalidation port** (`snoop_inval_valid`, `snoop_inval_addr`, `snoop_inval_dirty_wb`, `snoop_inval_ready`): when a remote core or coherent I/O write invalidates a line, L1D flushes dirty data back to L2 (or invalidates cleanly) and clears any matching `LR.W` reservation register.
- Reserve **per-hart HTM metadata slots** (`tx_read_set[NUM_HARTS][WAYS][SETS]`, `tx_write_set[NUM_HARTS][WAYS][SETS]`, parameterized `ENABLE_HTM = 0` in 6A → `1` in 6B) so L1D geometry and timing are validated early.
- Add **`LR.W` / `SC.W` reservation tracker** per hart (cleared on remote snoop invalidation, context switch/exception, or local `SC.W`).

#### [MODIFY] `rtl/Memory/L2_Cache.sv` & [NEW] `rtl/Top_Level/Core_Cluster.sv`
- Move `L2_Cache` inside a reusable **`Core_Cluster.sv`** wrapper (1 `RISCV_Core_Tile` + 1 private `AXI_Interconnect` + 1 private `L2_Cache`).
- Promote `L2_Cache`'s reserved `coh_state[1:0]` (`sram_sp_88x256_wm4`) to live **MESI states** (`2'b00 = I`, `2'b01 = S`, `2'b10 = E`, `2'b11 = M`), and extend `snoop_inval_*` into a full **snoop request/response channel** (`SNOOP_RD_SHARED`, `SNOOP_RD_UNIQUE`, `SNOOP_INVAL`, `SNOOP_DATA_WB`) with inclusive back-invalidation to L1D/L1I.

#### [NEW] `rtl/Memory/L3_Cache.sv` & `rtl/Memory/L3_Bank.sv` & `rtl/Top_Level/Coherent_Interconnect.sv`
- **Parameterized Scalable Architecture:**
  - Defaults for Phase 6 baseline: `L3_BANKS = 4`, `BANK_KB = 16` (**64 KB total**), `WAYS = 4`, `LINE_BYTES = 16` (expanding to **128 KB+ / 64 B lines** simply changes `BANK_KB = 32`, `LINE_BYTES = 64` and swaps OpenRAM macros).
  - **Address interleaving:** `bank_sel = pa[5:4]` (for 16 B lines) or `pa[7:6]` (for 64 B lines) spreads core and DMA traffic across all 4 banks concurrently.
  - **Directory / Snoop Filter:** Each L3 tag stores `{state[1:0], owner_id, sharer_mask[NUM_CORES-1:0], tag}`. On `ReadUnique` / `Upgrade` / coherent DMA write, L3 unicasts/multicasts snoops only to cores present in `sharer_mask`.
  - **I/O-Coherent Master Ports (ACE-Lite style):** Accepts `ReadOnce` / `WriteUnique` from Ethernet, USB, and (Phase 7) GPU, snooping core L2s automatically and honoring a **`non_alloc` (`ARCACHE`/`AWCACHE`) hint** so bulk streaming DMA does not thrash CPU lines in L3.
  - **Far-Atomic (`AMO*`) Support:** Executes `AMOSWAP/ADD/XOR/AND/OR/MIN/MAX` either in L2 (when line is `E`/`M`) or directly at the L3 bank ALU when contended across cores.

#### [MODIFY] `rtl/Decode/ControlUnit.sv`, `rtl/Memory/LSQ.sv`, `rtl/Top_Level/RISCV_Core.sv`
- Implement full **`RV32A`** (`opcode = 7'b0101111`: `LR.W`, `SC.W`, `AMO*`) and strict `FENCE` (`rw, rw` / `iorw, iorw`) draining the Store Queue to PoC before proceeding.

---

### Sub-Phase 6B: Best-Effort Hardware Transactional Memory (HTM)

#### [NEW] `rtl/Memory/HTM_Controller.sv` & [MODIFY] `rtl/Commit/ROB.sv`, `rtl/Rename/RenameUnit.sv`
- **Custom-0 ISA Extension (`opcode = 7'b0001011`):**
  - `TSTART rd`: Saves a ROB/RAT/PC fallback checkpoint (reusing Phase 4/5 branch checkpoint hardware), sets `in_tx[hart] = 1`, returns `0` on start or non-zero **abort status code** (`CONFLICT`, `CAPACITY`, `EXPLICIT`, `IRQ/EXC`, `MMIO`) upon rollback.
  - `TCOMMIT`: Atomically flash-clears `tx_read_set`/`tx_write_set` bits in L1D/L2 (converting speculative dirty lines into normal architectural `M` lines in 1 cycle) and releases the checkpoint.
  - `TABORT imm` / `TTEST rd`: Explicit user abort and nesting-depth query.
- **Conflict & Capacity Handling:**
  - Any incoming L2/L3 snoop hitting a line with `tx_read_set[h] == 1` or `tx_write_set[h] == 1` triggers an immediate **HTM abort + rollback** to `TSTART` with `rd = ABORT_CONFLICT`.
  - Evicting a speculative `tx_write_set` line from L1D/L2, taking an interrupt/exception, or hitting uncacheable MMIO triggers `ABORT_CAPACITY` / `ABORT_EXC`; software falls back cleanly to a standard `RV32A` lock.

---

### Sub-Phase 6C: Sky130 DRAM Controller, Networking, USB HIDs & SoC Bus Map

#### [NEW] `rtl/Memory/HyperRAM_AXI.sv`
- **AXI4-to-HyperRAM / Octal PSRAM Controller:** 12-pin external interface (`ck_p`, `ck_n`, `cs_n`, `rwds`, `dq[7:0]`), 100 MHz DDR (`200 MB/s`), handles CA 48-bit command/address header, variable initial latency (`RWDS` refresh collision stall), linear burst reads/writes (16 B / 64 B lines), and `tCSM` max chip-select time splitting.

#### [NEW] `rtl/IO/Ethernet_RMII_AXI.sv`
- **10/100 Mbps Ethernet MAC:**
  - TX/RX ring-buffer **Scatter-Gather DMA** master connected to `Coherent_Interconnect` (L3 I/O-coherent), MMIO control/MDIO registers (`0x2000_0000`), IEEE 802.3 CRC32 gen/check, async gray-coded FIFO crossing `clk` (`100 MHz`) ↔ `rmii_ref_clk` (`50 MHz`, 9 pins: `rmii_ref_clk`, `txd[1:0]`, `tx_en`, `rxd[1:0]`, `crs_dv`, `mdc`, `mdio`).

#### [NEW] `rtl/IO/USB_ULPI_Host_AXI.sv`
- **USB 2.0 Host Controller (OHCI/xHCI-Lite Register Model + ULPI PHY Interface):**
  - 12-pin `60 MHz` synchronous **ULPI** port (`ulpi_clk`, `ulpi_dir`, `ulpi_nxt`, `ulpi_stp`, `ulpi_data[7:0]`) with async FIFO crossing to `100 MHz` SoC clock.
  - Supports Control + Interrupt + Bulk transfers and L3-coherent Transfer Descriptor (TD) ring DMA — specifically covering **USB HID Boot Protocol (Keyboard + Mouse)** and basic hub enumeration for Phase 8.

#### [NEW] `rtl/Top_Level/AXI_to_APB_Bridge.sv` & [MODIFY] `rtl/Top_Level/PLIC_AXI.sv`, `rtl/Top_Level/RISCV_SoC_Top.sv`
- Move slow MMIO peripherals (`UART`, `GPIO`, `Timer`, `SPI`, plus optional `I2C`/`WDT`) behind `AXI_to_APB_Bridge` to keep `Coherent_Interconnect` narrow and fast.
- Expand `PLIC_AXI` to `NUM_SOURCES = 32`, `NUM_HARTS = 2 * NUM_CORES`, plus an **MSI write-register (`0x0C2F_F000`)** so DMA devices can also trigger message-signaled interrupts.
- **Updated Phase 6 Physical Address Map (32-bit PA subset, `PA[31]=1` cacheable):**
  - `0x0000_0000 – 0x1FFF_FFFF`: BootROM, CLINT, PLIC, APB Peripherals (UART, GPIO, Timer, SPI, I2C, WDT)
  - `0x2000_0000 – 0x2000_FFFF`: `Ethernet_RMII_AXI` MMIO
  - `0x2001_0000 – 0x2001_FFFF`: `USB_ULPI_Host_AXI` MMIO
  - `0x3000_0000 – 0x3FFF_FFFF`: Reserved for Phase 7 GPU MMIO / Tile / Display Registers
  - `0x8000_0000 – 0xFFFF_FFFF`: Cacheable Main Memory via Shared L3 → `HyperRAM_AXI` (up to 2 GB PA window; 16–64 MB physical HyperRAM)

---

## Sky130 Physical Design & Hierarchical Layout Plan

Grounded directly in your Phase 3 Sky130 measurements (`L2_Cache`: `5.46 mm²` @ `135.6 MHz`; `RISCV_Core_Tile` target from Phase 5: `2800 × 2600 µm` = `7.28 mm²`):

1. **New OpenRAM Macros for Scalable L3:**
   - **64 KB Baseline:** Reuse your proven `sky130_sram_2kbyte_1rw_64x256` (`8` macros/bank) and `sky130_sram_2816b_1rw_88x256` (`1` tag+directory macro/bank, or widen tag to `96x256` to hold `sharer_mask[3:0]`), hardening a single **`L3_Bank` (`16 KB`)** macro (`~2600 × 2200 µm` = `5.72 mm²`, mirroring `L2_Cache`'s `135.6 MHz` `S_TAG_CHECK -> S_TAG_RESP` pipeline!) and stamping it **4×**.
   - **128 KB+ Expansion Path:** Compile `OpenRAM/configs/l3_sram_64x512.py` (4 KB macro, `route_supplies = True`) so the exact same 4-bank floorplan doubles capacity to 128 KB with minimal macro-count growth.
2. **Multi-Clock SDC Constraints (`LibreLane/constraints/RISCV_SoC_Top.sdc`):**
   - Add `create_clock` domains for `clk` (`10.0 ns` / `100 MHz`), `rmii_ref_clk` (`20.0 ns` / `50 MHz`), `ulpi_clk` (`16.67 ns` / `60 MHz`), and `hyper_rwds` (`10.0 ns` DDR), with `set_clock_groups -asynchronous` across the gray-coded CDC FIFOs so OpenSTA optimizes each domain cleanly.
3. **Hierarchical SoC Floorplan (`Dual-Core` Baseline — All Heavy Blocks Hardened):**
   - **North Row:** `4×` Hardened `L3_Bank` macros (`L3_Bank[0..3]`) flanking a central `Coherent_Interconnect` + `HyperRAM_AXI` spine (East edge pins for `hyper_*` to keep HyperRAM trace lengths minimal).
   - **South Row:** `2×` Hardened `Core_Cluster` macros (`Core_Cluster[0]` Southwest, `Core_Cluster[1]` Southeast, each containing `RISCV_Core_Tile` + private `L2_Cache`), with `CLINT`/`PLIC`/APB/`Ethernet`/`USB` placed in the South-Center I/O bay facing North/South chip edges.
   - **Quad-Core Scalability:** Mirrors the South `Core_Cluster` row onto the East/West flanks around the central 4-bank `L3_Cache` spine.

---

## Verification Plan

### Automated Tests
1. **Formal Verification (`./flow.py sby` locally — Mandatory for Coherence!):**
   - `Coherent_Interconnect` + `L3_Bank` + 2× `L2_Cache` abstract model: formally prove **Single-Writer / Multiple-Reader (SWMR)** invariant, data-value freshness, deadlock freedom, `LR`/`SC` reservation invalidation, and (in 6B) HTM conflict-abort soundness.
   - Re-verify expanded `PLIC_AXI` (32 sources, multi-hart contexts + MSI).
2. **Clean-Room Black-Box C++ DV (`clean_dv_workflow.py`, 10 seeds):**
   - `L3_Cache` (multi-bank coherence, non-allocating I/O-coherent DMA, far-atomics), `HyperRAM_AXI` (variable latency `RWDS` collision, `tCSM` split bursts), `Ethernet_RMII_AXI` (loopback frame TX/RX, CRC error injection, SG-DMA), `USB_ULPI_Host_AXI` (ULPI register read/write, HID interrupt IN packet DMA).
3. **System Simulation (`./flow.py sys-sim --all-modes`):**
   - `tests/isa/14_smp_rv32a.S` (4-hart Petersen/ticket/AMO spinlocks, producer-consumer rings across Core 0 ↔ Core 1, `FENCE` litmus tests: MP, SB, LB).
   - `tests/isa/15_htm_transactions.S` (Sub-Phase 6B: conflict-free parallel `TSTART`/`TCOMMIT`, forced cross-core snoop `ABORT_CONFLICT`, capacity overflow `ABORT_CAPACITY`, automatic `RV32A` fallback).
   - `tests/isa/16_io_hyper_eth_usb.S` (Sub-Phase 6C: loopback Ethernet packet DMA, simulated ULPI HID keystroke packet DMA, HyperRAM burst integrity).

### Manual Verification (Outside Sandbox)
- Run LibreLane `--tier1` on standalone `L3_Bank`, `HyperRAM_AXI`, `Ethernet_RMII_AXI`, `USB_ULPI_Host_AXI`, and hierarchical Dual-Core `RISCV_SoC_Top`; verify CDC STA reports `0` cross-domain setup/hold violations and `L3_Bank` sustains `>= 100 MHz`.
