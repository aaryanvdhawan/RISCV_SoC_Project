# Development Roadmap

Return to the [main README](../readme.md).

## Architecture & Development Roadmap

The project follows a staged progression: solidify and physically characterize the **single-core `RV32IMFD` processor** first, scale its microarchitecture through **2-wide Out-of-Order** and **2-way SMT**, expand into **coherent Dual/Quad-Core with Private L2 + Scalable Shared L3 + `RV32A`/HTM + Sky130-implementable DRAM/Network/USB I/O**, add an **On-Die Hybrid GPU**, and bring up a full **No-FPGA Verilator OS/GUI emulation environment**.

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

### Phase 3 (Step 3): Single-Core Memory Hierarchy & Virtual Memory (`Sv32`) *(Complete)*

- [x] **Step 3A — Unified PIPT `L2_Cache`**: 16 KB 4-way write-back, tree-PLRU, OpenRAM-backed (`8× 64x256` data + `1× 88x256` tag), coherence-ready (`coh_state[1:0]` + `snoop_inval_*`), page-clamped OBL tagged prefetcher; closed standalone Sky130 Mid-PnR + CTS at **`135.6 MHz` overall / `146.1 MHz` r2r** (`5.46 mm²`, `0` violations)
- [x] **Step 3B — `Sv32` Virtual Memory**: parameterized 16-entry FA split **I-TLB** and **D-TLB** (`Svade`, 9-bit ASID, 4 KB & 4 MB superpages, `SUM`/`MXR`/`MPRV`, all 4 `SFENCE.VMA` modes, `100+ MHz` Sky130) and shared hardware 2-level **`Sv32_PTW`** (`100+ MHz` Sky130)
- [x] **VIPT L1 Integration & System Verification**: zero-synonym VIPT `L1I_Cache` (`512 B/way`) and `L1D_Cache_64` (`1 KB/way`, `!dtlb_pa_ppn[19]` MMIO classification); 42/42 RTL modules documented, 16 C++ DV units (10-seed PASS), 3 formal suites (`sby`), and **33/33** system-sim PASS (`01`–`11_sv32_vm`)

### Phase 4 (Step 4): 2-Wide Out-of-Order Execution, Branch Prediction & Non-Blocking Caches *(Planned — `.agents/plans/step4_phase4_ooo_superscalar_plan.md`)*

- [ ] **Step 4A — Enhanced Branch Prediction & 2-Wide Frontend**: 128-entry 2-way **BTB**, 1024-entry **Gshare** (checkpointed GHR), 8-entry **RAS**, 64-bit aligned fetch from `L1I_Cache`, and 8-entry decoupled **FetchBuffer**
- [ ] **Step 4B — 2-Wide Merged-PRF OoO Core Engine & Decomposed Execute Pool**: Speculative & Architected **RAT** (4 branch checkpoints), **64-entry INT (`6R/3W`) / 64-entry FP (`3R/2W`) PRF**, Free Lists, **32-entry ROB** (in-order 2-wide commit & single-commit-point precise traps), and distributed **Issue Queues** (`INT 12e`, `FP 12e`, `MEM 8e`) feeding **`4× ALU`**, **`1× RV32M`**, **`FP_ExecCluster`** (`3× ACU_Core`, `2× FMA_Core`, `1× DIV_SQRT_Core` replacing serial `FPU.sv`), and `LSU`
- [ ] **Step 4C — Split LSQ & Non-Blocking L1D**: **16-entry Split LSQ** (`8 LQ / 8 SQ`) with store-to-load forwarding, speculative load replay, ROB-gated store/MMIO commit, and **4-entry Non-Blocking L1D MSHRs** (`ARID`/`RID` tagged fills)
- [ ] **Step 4D — Stage 2 Sky130 Leaf Macro Hardening**: harden independent `ACU_Core` (×3), `FMA_Core` (×2), `DIV_SQRT_Core` (×1), `RV32M` (×1), and `L2_Cache` (`135.6 MHz`) leaf macros to keep flat stdcells compact and close `100 MHz` on the `4400 × 3800 µm` Phase 4 SoC floorplan

### Phase 5 (Step 5): 2-Way Simultaneous Multithreading (SMT) *(Planned — `.agents/plans/step5_phase5_smt_multithreading_plan.md`)*

- [ ] **`ICOUNT` 2-Hart Fetch Engine**: per-hart PC/GHR/RAS and split 2× 4-entry FetchBuffers dynamically steering fetch bandwidth away from stalled harts
- [ ] **Per-Hart Architectural State**: duplicated Speculative/Architected RATs, partitioned **2× 16-entry ROBs**, dual `CSR_File` instances (`mhartid = {core_id, hart_id}`, independent `satp`/priv/traps), and 2-hart `CLINT_AXI` + 4-context `PLIC_AXI`
- [ ] **Hart-Tagged Shared OoO & Memory Resources**: expanded shared **96-entry INT / 96-entry FP PRF**, hart-tagged Issue Queues (1-cycle single-hart squash), watermarked shared LSQ, and hart-tagged `TLB`/`Sv32_PTW`
- [ ] **Hardened Core-Tile Checkpoint**: close Sky130 `100 MHz` PnR on a reusable 2-hart **`RISCV_Core_Tile`** macro (`~2800 × 2600 µm`) ready to stamp in Phase 6

### Phase 6 (Step 6): Multi-Core (`NUM_CORES = 2..4`), Private L2 + Scalable Shared L3, `RV32A` → Best-Effort HTM & Sky130 I/O *(Planned — `.agents/plans/step6_phase6_multicore_l3_htm_io_plan.md`)*

- [ ] **Step 6A — Multi-Core Coherence & `RV32A` (with Reserved HTM Hooks)**: move `L2_Cache` private inside each `Core_Cluster` (`NUM_CORES = 2` baseline = 4 harts, parameterized to `4` cores = 8 harts), add **64 KB Shared L3 (`4 banks × 16 KB`, parameterized to scale to `128 KB+` / 64 B lines)** with MESI directory + L2→L1 back-invalidation, full **`RV32A`** (`LR.W`/`SC.W`, `AMO*`, `FENCE`) with far-atomic L3 ALU, and reserved per-hart `tx_r`/`tx_w` hooks
- [ ] **Step 6B — Best-Effort Hardware Transactional Memory (HTM)**: custom-0 `TSTART`/`TCOMMIT`/`TABORT`/`TTEST` reusing ROB/RAT checkpoints + speculative L1D/L2 write-set buffering + L3 snoop conflict-abort with automatic `RV32A` software fallback
- [ ] **Step 6C — Sky130-Synthesizable Main Memory & Advanced I/O**: **HyperRAM / Octal PSRAM** controller (`12` pins, `100 MHz` DDR, `200 MB/s`), **10/100 Ethernet MAC (RMII, `50 MHz`)** with L3 I/O-coherent SG-DMA, **USB 2.0 Host Controller (ULPI, `60 MHz`)** with L3-coherent DMA for keyboard/mouse HIDs, **AXI4-to-APB** slow peripheral bridge, and expanded 32-source / MSI-capable **`PLIC_AXI`**

### Phase 7 (Step 7): On-Die Hybrid GPU on Shared L3 *(Planned — `.agents/plans/step7_phase7_hybrid_gpu_plan.md`)*

- [ ] **Step 7A — Command Processor, Fixed-Function 2D/Tile Engine & Parallel RGB/DPI Scanout**: L3-coherent command ring DMA + doorbell/MSI IRQ, 2D blitter/compositor (fill, BitBLT, alpha blend, glyph expansion, span rasterizer), and **Parallel RGB/DPI Display Controller** using non-allocating L3 DMA (`~800 MB/s` internal fabric, zero SerDes)
- [ ] **Step 7B — Compact 4-Lane SIMD/SIMT Micro-Shader & Tile SRAM**: **8 KB OpenRAM Tile Buffer** (`4×` proven `sky130_sram_2kbyte_1rw_64x256`) + 4-lane lockstep `FP32-lite`/`INT32` SIMD/SIMT shader unit (4-bit divergence mask stack, shared SFU, 2 KB shader I-RAM) hardened as a single `~2600 × 2200 µm` Sky130 macro

### Phase 8 (Step 8): No-FPGA Verilator Full-System Emulation Ladder *(Planned — `.agents/plans/step8_phase8_verilator_os_emulation_plan.md`)*

- [ ] **Step 8A — Pin-Level C++ Device Wrappers & Bare-Metal GUI Demo**: extend `verif/System/RISCV_SoC_sim.cpp` with `HyperRamModel`, `DpiSdlDisplay` (SDL2 window), `UlpiHidDevice` (SDL2 keyboard/mouse → USB 2.0 HID packets), `RmiiTapBridge` (Linux `tap0`), and `UartPtyBridge`; boot a bare-metal interactive graphical/network shell in milliseconds
- [ ] **Step 8B — `xv6` RV32 SMP Bring-Up**: boot `xv6` across all harts (`Sv32`, `RV32A`, `CLINT`/`PLIC`, GPU framebuffer + USB HID) in seconds of wall-clock time + run HTM mutex microbenchmarks
- [ ] **Step 8C — Full Linux + Verilator Checkpointing**: boot **OpenSBI + Linux RV32 SMP + BusyBox** with Device Tree, platform drivers, and Verilator `--savable` post-boot snapshots (`< 2 s` resume into interactive SDL2 terminal + live `tap0` networking)

---

## Physical Implementation & Hybrid Floorplanning Strategy

Because the microarchitecture scales from a single in-order core to a coherent multi-core SMT SoC with an on-die hybrid GPU, Sky130 physical floorplanning follows a **5-stage hierarchical macro-hardening progression** anchored in the Phase 2.5/3 LibreLane baseline (`100 MHz @ nom_tt_025C_1v80`, `FPU = 105.8 MHz`, `L2_Cache = 135.6 MHz`, flat Phase 3 `RISCV_SoC_Top = 11.20 mm²` @ `65.9 MHz` pre-resizer due to flat wirelength):

- **Stage 1 (Phase 2.5/3 — Complete): Grouped Manual SRAM Floorplan + Pin Order, Automatic Stdcells**
  - Grouped inward-facing OpenRAM bays (`FS` south / `N` north) + `RISCV_SoC_Top.sdc` + `RISCV_SoC_Top_pins.cfg` (`6.00 mm²` 7-macro Phase 2.5; `11.20 mm²` 16-macro Phase 3). Proved registered `S_TAG_CHECK -> S_TAG_RESP` SRAM capture (`+3.16 ns` r2r on `L2_Cache`) and identified flat-stdcell wirelength as the trigger for hierarchical hardening.
- **Stage 2 (Phase 4D): Harden Independent Compute & Cache Leaf Macros (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`, `L2_Cache`)**
  - Harden `ACU_Core` (`~0.25 mm²` ×3), `FMA_Core` (`~0.48 mm²` ×2), `DIV_SQRT_Core` (`~0.18 mm²`), `RV32M` (`~0.20 mm²`), and `L2_Cache` (`5.46 mm²`) in parallel, keeping `4× ALU` (`33.6k µm²`) and volatile OoO control/ROB/IQ/PRF/LSQ logic as automatic flat stdcells inside a `4400 × 3800 µm` (`16.72 mm²`) Phase 4 floorplan.
- **Stage 3 (Phase 5): Hardened 2-Hart `RISCV_Core_Tile` Checkpoint**
  - Close `100 MHz` timing on the finalized 2-wide OoO + 2-way SMT `RISCV_Core_Tile` (`~3000 × 2800 µm` = `8.40 mm²`) as a reusable hierarchical macro with `route_supplies = True` OpenRAM macros.
- **Stage 4 (Phase 6): Multi-Core `Core_Cluster` + Banked `L3_Bank` + Multi-Clock CDC Signoff**
  - Stamp `2×` (scalable to `4×`) hardened `Core_Cluster` (`RISCV_Core_Tile` + private `L2_Cache`) around `4×` hardened `L3_Bank` (`16 KB` baseline → `32 KB` expansion) macros, with asynchronous `create_clock` domains in `RISCV_SoC_Top.sdc` for `clk` (`100 MHz`), `rmii_ref_clk` (`50 MHz`), `ulpi_clk` (`60 MHz`), and `hyper_rwds` (`100 MHz` DDR).
- **Stage 5 (Phase 7–8): `GPU_Top` Macro Drop-In & Workload-Driven Power Signoff**
  - Slot hardened `GPU_Top` (`~2600 × 2200 µm`, reusing `6×` proven `sky130_sram_2kbyte_1rw_64x256` macros + async `dpi_pclk`) into the SoC I/O bay and correlate Phase 8 Linux/GUI toggle activity into final OpenSTA timing/power signoff.

---
