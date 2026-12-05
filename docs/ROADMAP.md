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
