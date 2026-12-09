# Development Roadmap

Return to the [main README](../readme.md).

## Architecture & Development Roadmap

The project follows a staged progression: solidify and physically characterize the **single-core `RV32IMFD` processor** first, scale its microarchitecture and privileged/system capabilities, and then expand into **dual-core / multithreading** and full **SoC integration**.

### Phase 0 (Step 1): Baseline Single-Core Stabilization & OpenRAM SRAMs *(Complete)*

- [x] 5-stage in-order `RV32IMFD` core (`RISCV_Core` / `RISCV_SoC_Top`) with full integer/FP forwarding, load-use & multi-cycle hazard stalls, `L1I_Cache`, `L1D_Cache_64`, `AXI_Interconnect`, and `BootROM_AXI` BIST
- [x] Complete RTL documentation database (`27/27` modules) compiled to [`RTL_Documentation.pdf`](RTL_Documentation.pdf)
- [x] Sky130 **OpenRAM SRAM macros** (`sram_sp_32x128`, `sram_sp_64x128_wm`, `sram_sp_88x64_wm4`) and `OpenRAM/wrappers/sram_macros_sky130.sv` integrated into LibreLane (`--sky130-sram`)
- [x] Expand black-box Verilator C++ DV coverage (`7/27` units passing 10-seed regression)

### Phase 1: PPA Optimization & Silicon Characterization *(Complete)*

- [x] Reusable-block PPA optimizations for `FPU`, `RV32M` and the L1 caches: `FPU` optimized to 100+ MHz @ `nom_tt`; `RV32M` 2-cycle pipelined 33×33 multiplier; `L1I_Cache` lookahead SRAM; `L1D_Cache_64` `88x64` Tag-SRAM + decoupled 1-entry 128-bit writeback victim buffer
- [x] Obtain **LibreLane area & timing baseline** (`100 MHz @ nom_tt` target) for `FPU`, `ALU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, and `RISCV_SoC_Top`

### Phase 2 (Step 2): Privileged Architecture, Interrupts, Error Handling & System I/O *(Complete)*

- [x] Full **`CSR_File`** (`fcsr`/`frm`/`fflags`, `mcycle`/`minstret`, M/S trap CSRs, `satp`) and `SYSTEM` instructions (`CSRRW`/`CSRRS`/`CSRRC`, `ECALL`, `EBREAK`, `MRET`/`SRET`)
- [x] **Privilege modes** (`M-mode` → `S-mode` → `U-mode`)
- [x] **Single-commit-point precise exception & error handling** across the pipeline (illegal instruction, misaligned address, AXI bus access faults via `rresp`/`bresp`, `DECERR` unmapped responder)
- [x] **Interrupt controllers**: `CLINT_AXI` (`msip`, `mtime`, `mtimecmp`) and `PLIC_AXI` (priorities, enables, thresholds, claim/complete) wired into `RISCV_SoC_Top`
- [x] **Baseline MMIO peripherals** (`UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI`) & Phase 2 closeout (`docs/RTL_Documentation.pdf` rebuild)

### Phase 2.5: `RISCV_SoC_Top` 100 MHz Timing Optimization *(RTL Complete — Moving to Phase 3)*

Post-Phase-2.5 Tier 1 characterization (`p2_5_tier1_100mhz_v3`, Sky130 `nom_tt_025C_1v80`, `10.0 ns` target, pre-`ResizerTimingPostCTS`) improved Pre-PnR to **`98.4 MHz` (`-0.158 ns`)** and Mid-PnR + CTS from **`66.34 MHz` (`-7.788 ns`) → `83.37 MHz` (`-1.995 ns`)** (`102.6k` stdcells = `1.108 mm²`, `7` SRAM macros = `1.026 mm²`, `2500 × 2400 µm` / `6.00 mm²` die, `22.7%` stdcell util, `0` hold violations at `nom_tt`):

- [x] **Break `L1D` Tag SRAM (`negedge`) → `L1I` Cache half-cycle path (`-7.788 ns`, 2,447 paths)**: added registered `TAG_RESP` stage, `hit_rdata_q`, deferred store write, and registered `perf_miss_pulse` in `L1D_Cache_64`
- [x] **Break `csr_addr_MEM` → `CSR_File` → `EX` Forwarding → `RV32M` `p_ll_q` (`-3.811 ns`, ~246 paths)**: stalled CSR reads 1 cycle via `HazardUnit.is_load_EX` and forwarded from WB flop
- [x] **Break `WB/MEM → EX → ALU → next_pc_IF → L1I_Cache` (`-2.476 ns`, 555 paths)**: registered `ResultWB`/`fp_ResultWB_final` at `MEM/WB` and registered `EX → IF` branch/jump redirect (`branch_redirect_q`/`branch_target_q`)
- [x] **Congestion-Free Floorplan & Custom SDC**: expanded grouped SRAM floorplan to `2500 × 2400 µm` (`16.1%` GPL overflow, `MAX_FANOUT=24`, `--density 0.40`) + `RISCV_SoC_Top.sdc` + `RISCV_SoC_Top_pins.cfg` (`0` hold violations at `nom_tt`)
- [ ] **Full Tier 2 `100 MHz` Signoff (`ResizerTimingPostCTS` + `PostGRT`, 9 corners)**: deferred until Phase 3 Stage 2 macro hardening (`FPU` / `RV32M` / `L2_Cache`) to cut flat stdcell count and signoff runtime

### Phase 3 (Step 3): Single-Core Memory Hierarchy & Virtual Memory (`Sv32`) *(Planned)*

- [ ] **Step 3A — Unified PIPT `L2_Cache`**: write-back, PLRU, OpenRAM-backed, coherence-ready inclusive/NINE policy, optional hardware OBL tagged prefetcher
- [ ] **Step 3B — `Sv32` Virtual Memory**: split **I-TLB** and **D-TLB** (ASID-tagged, `R/W/X/U` permission checks, `SFENCE.VMA` invalidation) and hardware **Sv32** 2-level Page Table Walker (**PTW**) with precise page-fault reporting
- [ ] **VIPT L1 Integration**: integrate `Sv32` translation with `L1I_Cache` and `L1D_Cache_64` (both already satisfy zero-synonym VIPT geometry: way size ≤ 4 KB page size)

### Phase 4: Single-Core Out-of-Order Execution, Enhanced Branching & Superscalar Scaling

- [ ] **Enhanced Branch Prediction** *(deferred from earlier in-order stages)*: Branch Target Buffer (**BTB**), two-level adaptive direction predictor (**Gshare** / Tournament), Return Address Stack (**RAS**) with speculative TOS checkpoint/rollback, and indirect jump target prediction
- [ ] **Register Renaming**: Register Alias Table (**RAT**) with branch checkpointing, Physical Register File (**PRF**), and Free List
- [ ] **Reorder Buffer (ROB)** supporting out-of-order execution/completion with strictly in-order architectural commit and precise exception/misprediction rollback
- [ ] Distributed Reservation Stations / Issue Queues (`INT`, `FP`, `MEM`) with tag-broadcast wakeup and select arbitration
- [ ] Split **Load-Store Queue (LSQ)** with ROB-gated store commits, store-to-load forwarding, dynamic memory disambiguation, and **non-blocking cache MSHRs**
- [ ] **Superscalar pipeline** scaling (e.g., 2-wide fetch/decode/rename/issue/commit with multi-instruction aligned fetch buffer)

### Phase 5: Dual-Core, Multithreading & Full SoC Integration

- [ ] **Dual-Core CPU** connected to the shared L2 cache with hardware **cache coherency** (bus-snooping `MSI`/`MESI` + inclusive L2 back-invalidation)
- [ ] RISC-V `RV32A` atomic instructions (`LR`/`SC`, `AMO*`) and `FENCE` memory consistency support
- [ ] **Hardware multithreading** (Fine/Coarse-Grained MT or 2-way SMT with `ICOUNT` fetch policy and context-tagged TLB/RAT)
- [ ] Full SoC subsystem integration: **USB Controller** and **Small GPU** on the AXI4 fabric
- [ ] Full-SoC physical implementation in LibreLane (floorplan, SRAM macro placement, CTS, routing, DRC/LVS signoff)

---

## Physical Implementation & Hybrid Floorplanning Strategy

Because Phase 4 (Out-of-Order execution) will change the number of execution/issue stations and replace in-order structures (`RegFile`, `FP_RegFile`, `HazardUnit`), physical floorplanning follows a **phased hybrid manual/automatic strategy** — investing manual effort only in blocks and boundaries that remain stable across Phases 2.5–5:

- **Stage 1 (Phase 2.5 — Active): Grouped Manual SRAM Floorplan + Pin Order, Automatic Stdcells**
  - Group all 5 `L1D_Cache_64` SRAM macros together (South/West bay) and both `L1I_Cache` SRAM macros together (North), oriented so every macro's primary pin edge faces inward toward the central stdcell sea.
  - Constrain top-level I/O via `FP_PIN_ORDER_CFG` (`LibreLane/constraints/RISCV_SoC_Top_pins.cfg`) to group `m_axi_*`, `gpio_*`, serial peripherals, and `clk`/`reset` cleanly while leaving all stdcells automatically placed by OpenROAD.
- **Stage 2 (Phase 3 / Pre-Phase 4): Hybrid Hierarchical Hardening of Stable Compute & Cache Blocks**
  - Harden heavy, interface-stable blocks (`FPU`, `RV32M`, and unified `L2_Cache`) as hard macros in parallel across the host's 16 cores, cutting flat top-level stdcells by ~45% and speeding up Tier 1/Tier 2 PnR by 2–3×.
  - Keep volatile control/issue/decode/glue logic (`RISCV_Core` pipeline, future OoO reservation stations/ROB/RAT/LSQ, `AXI_Interconnect`, peripherals) as automatic flat stdcells so architectural iterations stay fast.
- **Stage 3 (Phase 5 — Full Dual-Core SoC): Core-Tile Hierarchical Integration**
  - Harden a finalized `RISCV_Core` tile (with its L1s and finalized OoO execution stations) as a reusable macro and stamp it 2× around the shared `L2_Cache`, `AXI_Interconnect`, `USB`, and `GPU` subsystems.

---
