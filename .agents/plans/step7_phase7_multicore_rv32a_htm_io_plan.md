# Phase 7 Implementation Plan: Multi-Core (`NUM_CORES = 2..4`), Private MESI L2, `RV32A` → Best-Effort HTM, & Sky130 High-Speed I/O

## Goal Description

Phase 7 stamps multiple Phase 5 2-way SMT OoO core tiles onto the **Phase 6 `SoC_Uncore` + Shared Directory-Coherent L3 Cache (`MSI` → `MESI`)**, turning the single-RTL-core hybrid system into a **full-RTL coherent multi-core SoC** (`NUM_CORES = 2` baseline = **4 logical harts**, parameterized cleanly for `NUM_CORES = 4` = **8 logical harts**), adds **`RV32A` atomics (7A)** followed by **Best-Effort Hardware Transactional Memory riding on MESI snoops (7B)**, and populates the **Sky130-synthesizable main memory and high-speed I/O ports (7C)**:

- **Sub-Phase 7A — Private MESI `L2_Cache`, `Core_Cluster` Stamping (`NUM_CORES = 2..4`), & `RV32A` (with Reserved HTM Hooks):**
  - Wrap `RISCV_Core_Tile` + private `AXI_Interconnect` + private **`L2_Cache`** (16 KB, promoted to live **`MSI` → `MESI`** coherence + inclusive L2→L1 back-invalidation) into a reusable **`Core_Cluster.sv`** macro plugged into Phase 6 `SoC_Uncore.port[0..NUM_CORES-1]`.
  - Implement full **`RV32A`** (`LR.W`/`SC.W`, `AMO*`, `FENCE`) across `ControlUnit`, `LSQ`, `L1D_Cache_64` (per-hart reservation register cleared on snoop invalidation), private `L2_Cache`, and Phase 6 `L3_Bank` far-AMO ALUs.
  - Reserve per-hart `tx_r`/`tx_w` metadata slots and `snoop_conflict` hooks in L1D/L2 so Sub-Phase 7B drops in cleanly.
  - Execute **Stage B Full-RTL Multi-Core Signoff** (`2×`/`4×` real RTL `Core_Cluster`s on `SoC_Uncore`), complementing Phase 6's Stage A Hybrid (`1×` RTL + `(N-1)×` ISS) adversarial suite.
- **Sub-Phase 7B — Best-Effort Hardware Transactional Memory (HTM on MESI Snoops):**
  - Add custom RISC-V `custom-0` HTM instructions (`TSTART`, `TCOMMIT`, `TABORT`, `TTEST`) leveraging Phase 4/5 RAT/ROB checkpoints + speculative dirty buffering in L1D/L2 + Phase 6/7A MESI snoop-driven conflict aborts, with automatic software `RV32A` spinlock fallback.
- **Sub-Phase 7C — Sky130-Synthesizable DRAM Controller, Networking & USB HIDs:**
  - **HyperRAM / Octal PSRAM Controller** (`12` pins, `100 MHz` DDR, `200 MB/s`) plugged into Phase 6 `SoC_Uncore`'s `ext_mem_axi` port.
  - **10/100 Ethernet MAC (RMII, `50 MHz`, ~9 pins)** plugged into `SoC_Uncore`'s ACE-Lite I/O-coherent DMA port.
  - **USB 2.0 Host Controller (ULPI, `60 MHz`, `12` pins)** plugged into `SoC_Uncore`'s ACE-Lite I/O-coherent DMA port for keyboard/mouse HIDs (and hubs) in Phase 9.

---

## User Review Required

> [!IMPORTANT]
> **Option 2 Confirmed (`MSI`→`MESI` + `RV32A` in 7A → Best-Effort HTM in 7B):**
> Base `MSI`→`MESI` coherence (already proven at the Uncore/L3 level in Phase 6) + private L2 back-invalidation + `RV32A` are formally verified (`sby`) and proven under both Stage A Hybrid and Stage B Full-RTL SMP workloads *before* activating Best-Effort HTM in Sub-Phase 7B. Best-Effort HTM reuses MESI snoop invalidations for conflict detection — avoiding pure transactional coherence's global commit serialization, DMA incompatibility, and HyperRAM bandwidth penalty.

> [!WARNING]
> **Sky130 Die Budget: Dual-Core (Baseline) vs. Quad-Core (Expansion):**
> Using verified Phase 3/5/6 Sky130 macro areas (`L2_Cache` = `5.46 mm²`, `L3_Bank` = `5.72 mm²`, `RISCV_Core_Tile` ≈ `8.40 mm²`), a **Dual-Core + Private L2 + 64 KB L3 + I/O** SoC targets roughly **`45–52 mm²`** (feasible with hierarchical tile hardening on a multi-reticle/research Sky130 floorplan). Scaling to **Quad-Core + 128 KB L3** doubles tile area to `~85–100 mm²` — keeping `NUM_CORES` and `L3_BANKS` parameterized lets you run Quad-Core in Verilator (Phase 9) and evaluate Dual-Core vs. Quad-Core Sky130 PnR cleanly.

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph C0["Core_Cluster 0 (Harts 0 & 1 — Real RTL)"]
        T0["RISCV_Core_Tile 0<br/>4-Wide OoO • 2-Way SMT<br/>L1I/L1D (LR/SC + Back-Inval + TX Bits)"]
        L2_0["Private L2_Cache 0 (16 KB)<br/>MESI + Snoop + TX Buffer"]
        T0 <--> L2_0
    end

    subgraph C1["Core_Cluster 1 (Harts 2 & 3 — Real RTL)"]
        T1["RISCV_Core_Tile 1<br/>4-Wide OoO • 2-Way SMT<br/>L1I/L1D (LR/SC + Back-Inval + TX Bits)"]
        L2_1["Private L2_Cache 1 (16 KB)<br/>MESI + Snoop + TX Buffer"]
        T1 <--> L2_1
    end

    subgraph Uncore["Phase 6 SoC_Uncore.sv (Proven MSI -> MESI Directory)"]
        COH["Coherent_Interconnect (NUM_CORES = 2..4)"]
        L3["Shared L3_Cache (64 KB -> 128 KB+ Param)<br/>4x L3_Bank • Directory Sharer Mask • Far-AMO"]
        SYS["CLINT_AXI • PLIC_AXI (32-Src + MSI) • AXI_to_APB_Bridge"]
        COH <--> L3
        COH --> SYS
    end

    L2_0 <-->|"core_coh_if[0]"| COH
    L2_1 <-->|"core_coh_if[1]"| COH

    subgraph IO["7C: Memory & High-Speed I/O (Plugged Into SoC_Uncore)"]
        HYP["HyperRAM / Octal PSRAM Ctrl<br/>(12 pins • 100 MHz DDR • 200 MB/s)"]
        ETH["10/100 Ethernet MAC (RMII 50 MHz)<br/>SG-DMA -> L3"]
        USB["USB 2.0 Host (ULPI 60 MHz)<br/>xHCI-Lite DMA -> L3 (HIDs)"]
    end

    L3 -->|"64b Multi-ID AXI4"| HYP
    ETH <-->|"ACE-Lite I/O-Coherent DMA"| COH
    USB <-->|"ACE-Lite I/O-Coherent DMA"| COH
    COH -.->|"Phase 8 Reserved Port"| GPU["Phase 8 Hybrid GPU"]
```

---

## Proposed Changes

### Sub-Phase 7A: Private MESI L2, `Core_Cluster` Stamping (`NUM_CORES = 2..4`) & `RV32A`

#### [MODIFY] `rtl/Memory/L1D_Cache_64.sv` & `rtl/Fetch/L1_Instr_cache.sv`
- Activate **L2→L1 back-invalidation port** (`snoop_inval_valid`, `snoop_inval_addr`, `snoop_inval_dirty_wb`, `snoop_inval_ready`): when a remote core or coherent I/O write invalidates a line, L1D flushes dirty data back to L2 (or invalidates cleanly) and clears any matching `LR.W` reservation register.
- Add **`LR.W` / `SC.W` reservation tracker** per hart (cleared on remote snoop invalidation, context switch/exception, or local `SC.W`).
- Reserve **per-hart HTM metadata slots** (`tx_read_set[NUM_HARTS][WAYS][SETS]`, `tx_write_set[NUM_HARTS][WAYS][SETS]`, parameterized `ENABLE_HTM = 0` in 7A → `1` in 7B) so L1D geometry and timing are validated early.

#### [MODIFY] `rtl/Memory/L2_Cache.sv` & [NEW] `rtl/Top_Level/Core_Cluster.sv`
- Move `L2_Cache` inside a reusable **`Core_Cluster.sv`** wrapper (1 `RISCV_Core_Tile` + 1 private `AXI_Interconnect` + 1 private `L2_Cache`) matching Phase 6 `SoC_Uncore`'s `core_coh_if` port.
- Promote `L2_Cache`'s reserved `coh_state[1:0]` (`sram_sp_88x256_wm4`) to live **MESI states** (`2'b00 = I`, `2'b01 = S`, `2'b10 = E`, `2'b11 = M` — bringing up `MSI` first, then enabling `E` silent-upgrade), and extend `snoop_inval_*` into the full **snoop request/response channel** (`SNOOP_RD_SHARED`, `SNOOP_RD_UNIQUE`, `SNOOP_INVAL`, `SNOOP_DATA_WB`) with inclusive back-invalidation to L1D/L1I.

#### [MODIFY] `rtl/Decode/ControlUnit.sv`, `rtl/Memory/LSQ.sv`, `rtl/Top_Level/RISCV_Core.sv`
- Implement full **`RV32A`** (`opcode = 7'b0101111`: `LR.W`, `SC.W`, `AMO*`) and strict `FENCE` (`rw, rw` / `iorw, iorw`) draining the Store Queue to PoC before proceeding.

---

### Sub-Phase 7B: Best-Effort Hardware Transactional Memory (HTM on MESI Snoops)

#### [NEW] `rtl/Memory/HTM_Controller.sv` & [MODIFY] `rtl/Commit/ROB.sv`, `rtl/Rename/RenameUnit.sv`
- **Custom-0 ISA Extension (`opcode = 7'b0001011`):**
  - `TSTART rd`: Saves a ROB/RAT/PC fallback checkpoint (reusing Phase 4/5 branch checkpoint hardware), sets `in_tx[hart] = 1`, returns `0` on start or non-zero **abort status code** (`CONFLICT`, `CAPACITY`, `EXPLICIT`, `IRQ/EXC`, `MMIO`) upon rollback.
  - `TCOMMIT`: Atomically flash-clears `tx_read_set`/`tx_write_set` bits in L1D/L2 (converting speculative dirty lines into normal architectural `M` lines in 1 cycle) and releases the checkpoint.
  - `TABORT imm` / `TTEST rd`: Explicit user abort and nesting-depth query.
- **MESI-Driven Conflict & Capacity Handling:**
  - Any incoming MESI L2/L3 snoop hitting a line with `tx_read_set[h] == 1` or `tx_write_set[h] == 1` triggers an immediate **HTM abort + rollback** to `TSTART` with `rd = ABORT_CONFLICT`.
  - Evicting a speculative `tx_write_set` line from L1D/L2, taking an interrupt/exception, or hitting uncacheable MMIO triggers `ABORT_CAPACITY` / `ABORT_EXC`; software falls back cleanly to a standard `RV32A` lock.

---

### Sub-Phase 7C: Sky130 DRAM Controller, Networking & USB HIDs

#### [NEW] `rtl/Memory/HyperRAM_AXI.sv`
- **AXI4-to-HyperRAM / Octal PSRAM Controller:** 12-pin external interface (`ck_p`, `ck_n`, `cs_n`, `rwds`, `dq[7:0]`), 100 MHz DDR (`200 MB/s`), handles CA 48-bit command/address header, variable initial latency (`RWDS` refresh collision stall), linear burst reads/writes (16 B / 64 B lines), and `tCSM` max chip-select time splitting. Connects directly to Phase 6 `SoC_Uncore.ext_mem_axi`.

#### [NEW] `rtl/IO/Ethernet_RMII_AXI.sv`
- **10/100 Mbps Ethernet MAC:**
  - TX/RX ring-buffer **Scatter-Gather DMA** master connected to `SoC_Uncore` (L3 ACE-Lite I/O-coherent), MMIO control/MDIO registers (`0x2000_0000`), IEEE 802.3 CRC32 gen/check, async gray-coded FIFO crossing `clk` (`100 MHz`) ↔ `rmii_ref_clk` (`50 MHz`, 9 pins: `rmii_ref_clk`, `txd[1:0]`, `tx_en`, `rxd[1:0]`, `crs_dv`, `mdc`, `mdio`).

#### [NEW] `rtl/IO/USB_ULPI_Host_AXI.sv`
- **USB 2.0 Host Controller (OHCI/xHCI-Lite Register Model + ULPI PHY Interface):**
  - 12-pin `60 MHz` synchronous **ULPI** port (`ulpi_clk`, `ulpi_dir`, `ulpi_nxt`, `ulpi_stp`, `ulpi_data[7:0]`) with async FIFO crossing to `100 MHz` SoC clock.
  - Supports Control + Interrupt + Bulk transfers and L3-coherent Transfer Descriptor (TD) ring DMA — specifically covering **USB HID Boot Protocol (Keyboard + Mouse)** and basic hub enumeration for Phase 9.

#### [MODIFY] `rtl/Top_Level/RISCV_SoC_Top.sv`
- Connect `NUM_CORES` (`2` default, scalable to `4`) `Core_Cluster` instances + `HyperRAM_AXI`, `Ethernet_RMII_AXI`, and `USB_ULPI_Host_AXI` to Phase 6 `SoC_Uncore`.
- **Phase 7 Physical Address Map (32-bit PA subset, `PA[31]=1` cacheable):**
  - `0x0000_0000 – 0x1FFF_FFFF`: BootROM, CLINT, PLIC (32-src + MSI), APB Peripherals (UART, GPIO, Timer, SPI, I2C, WDT)
  - `0x2000_0000 – 0x2000_FFFF`: `Ethernet_RMII_AXI` MMIO
  - `0x2001_0000 – 0x2001_FFFF`: `USB_ULPI_Host_AXI` MMIO
  - `0x3000_0000 – 0x3FFF_FFFF`: Reserved for Phase 8 GPU MMIO / Tile / Display Registers
  - `0x8000_0000 – 0xFFFF_FFFF`: Cacheable Main Memory via Shared L3 → `HyperRAM_AXI` (up to 2 GB PA window; 16–64 MB physical HyperRAM)

---

## Sky130 Physical Design & Hierarchical Layout Plan

Building directly on Phase 5's hardened `RISCV_Core_Tile` (`~8.40 mm²`) and Phase 6's hardened `L3_Bank` (`~5.72 mm²`):

1. **Multi-Clock SDC Constraints (`LibreLane/constraints/RISCV_SoC_Top.sdc`):**
   - Add `create_clock` domains for `clk` (`100 MHz`), `rmii_ref_clk` (`50 MHz`), `ulpi_clk` (`60 MHz`), and `hyper_rwds` (`100 MHz` DDR), with `set_clock_groups -asynchronous` across the gray-coded CDC FIFOs so OpenSTA optimizes each domain cleanly.
2. **Hierarchical SoC Floorplan (`Dual-Core` Baseline — All Heavy Blocks Hardened):**
   - **North Row:** `4×` Phase 6 hardened `L3_Bank` macros (`L3_Bank[0..3]`) flanking the central `Coherent_Interconnect` + `HyperRAM_AXI` spine (East edge pins for `hyper_*` to minimize trace lengths).
   - **South Row:** `2×` Hardened `Core_Cluster` macros (`Core_Cluster[0]` Southwest, `Core_Cluster[1]` Southeast, each containing `RISCV_Core_Tile` + private MESI `L2_Cache`), with `CLINT`/`PLIC`/APB/`Ethernet`/`USB` placed in the South-Center I/O bay facing North/South chip edges.
   - **Quad-Core Scalability:** Mirrors the South `Core_Cluster` row onto the East/West flanks around the central 4-bank `L3_Cache` spine.

---

## Verification Plan

### Automated Tests
1. **Formal Verification (`./flow.py sby` locally):**
   - Private MESI `L2_Cache` + L2→L1 back-invalidation + Phase 6 `L3_Bank`: extend the SWMR proof to cover `LR`/`SC` reservation invalidation on snoop and (in 7B) HTM `tx_r`/`tx_w` conflict-abort soundness.
2. **Clean-Room Black-Box C++ DV (`clean_dv_workflow.py`, 10 seeds, using `verif/common/` v3.1) & `cocotb` (`./flow.py cocotb`):**
   - Updated `L1D_Cache_64` (`LR`/`SC` + back-invalidation + HTM hooks) and `L2_Cache` (`MSI`→`MESI` + snoop data writebacks).
   - `cocotb` suites for `HyperRAM_AXI` (variable `RWDS` latency, `tCSM` split bursts), `Ethernet_RMII_AXI` (loopback frame TX/RX, CRC error injection, SG-DMA), and `USB_ULPI_Host_AXI` (ULPI register R/W, HID interrupt IN packet DMA).
3. **2-Stage Multi-Core System Simulation (`./flow.py sys-sim --all-modes`):**
   - **Stage A (Hybrid `1×` RTL + `(N-1)×` ISS/MESI-L2 Proxy, fast adversarial races):** Exact-cycle snoop-vs-`LR`/`SC` races and snoop-vs-`TCOMMIT` HTM conflict injection.
   - **Stage B (Full-RTL `2×`/`4×` `Core_Cluster` Signoff):**
     - `tests/isa/14_smp_rv32a.S` (4-hart Peterson/ticket/AMO spinlocks, producer-consumer rings across Core 0 ↔ Core 1, `FENCE` litmus tests: MP, SB, LB).
     - `tests/isa/15_htm_transactions.S` (Sub-Phase 7B: conflict-free parallel `TSTART`/`TCOMMIT`, forced cross-core snoop `ABORT_CONFLICT`, capacity overflow `ABORT_CAPACITY`, automatic `RV32A` fallback).
     - `tests/isa/16_io_hyper_eth_usb.S` (Sub-Phase 7C: loopback Ethernet packet DMA, simulated ULPI HID keystroke packet DMA, HyperRAM burst integrity).

### Manual Verification (Outside Sandbox)
- Run LibreLane `--tier1` on standalone `HyperRAM_AXI`, `Ethernet_RMII_AXI`, `USB_ULPI_Host_AXI`, and hierarchical Dual-Core `RISCV_SoC_Top`; verify CDC STA reports `0` cross-domain setup/hold violations and `>= 100 MHz` closure.
