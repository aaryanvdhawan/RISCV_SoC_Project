# Development Roadmap

Return to the [main README](../readme.md).

## Architecture & Development Roadmap

The project follows a staged progression: solidify and physically characterize the **single-core `RV32IMFD` processor** first, scale its microarchitecture through **4-wide Out-of-Order** and **2-way SMT**, establish a clean **`SoC_Uncore` + Scalable Directory-Coherent Shared L3 (`MSI` → `MESI`) + Hybrid Multi-Core Verification** boundary, expand into **coherent Dual/Quad-Core with Private MESI L2 + `RV32A`/HTM + Sky130-implementable DRAM/Network/USB I/O**, add an **On-Die Hybrid GPU**, and bring up a full **No-FPGA Verilator OS/GUI emulation environment**.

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

### Phase 4 (Step 4 + 4.5 + 4.5.5): 4-Wide Out-of-Order Execution, Branch Prediction, Non-Blocking Caches & Streaming AMAT *(Complete — `.agents/plans/step4_phase4_ooo_superscalar_plan.md`)*

- [x] **Step 4A–4C — 4-Wide, 10-Stage OoO Core & Non-Blocking L1D**: 128e 2-way BTB + 1024e Gshare + 8e RAS, 4-wide 128b `L1I_Cache`, 16e `FetchBuffer`, 4-wide `RenameUnit` (80 INT / 64 FP PRFs), 64e `ROB`, 3× `IssueQueue` (`4× ALU` + `2× RV32M` + `3× ACU` + `2× FMA` + `2× DIV_SQRT`), split `LSQ` (8 LQ / 8 SQ), and 4-MSHR `L1D_Cache_64`
- [x] **Step 4D + 4.5 + 4.5.5 — Timing Closure, Compute Macro GDSII Signoff & AMAT Opt**: 4/4 Compute Leaf Macros Tier 2 9-corner GDSII PASS (`RV32M` `130.5 MHz`, `ACU_Core` `169.2 MHz`, `DIV_SQRT_Core` `143.6 MHz`, `FMA_Core` `111.0 MHz`), `L1D_Cache_64` `100.4 MHz` (compressed MSHR install + stride-gated `+2` PF), `L2_Cache` `138.3 MHz` r2r (fair `AR↔AW` + dual-line 32 B burst + Stream Buffer), 13/13 SBY formal PASS, 39/39 ISA + 10/10 random co-sim PASS, 13/13 C++ DV PASS

### Phase 5 (Step 5): 2-Way Simultaneous Multithreading (SMT) *(Complete — `.agents/plans/step5_phase5_smt_multithreading_plan.md`)*

- [x] **`ICOUNT` 2-Hart Fetch Engine**: `SMT_FetchArbiter` + per-hart PC/GHR/RAS/checkpoints in `BranchPredictor` (with hart-XORed Gshare PHT) and split `2× 8`-entry per-hart `FetchBuffer`s dynamically steering fetch/decode bandwidth away from stalled or `WFI`-parked harts
- [x] **Per-Hart Architectural State**: duplicated Speculative/Architected RATs + 2×4 checkpoints sharing unified 96-bit INT/FP free bitmaps (`RenameUnit`), partitioned **2× 32-entry ROBs** (64e total, round-robin 4-wide commit), dual `CSR_File` instances (`HART_ID=0/1`, independent `satp`/priv/traps/`wfi_wake`), multi-hart `BootROM_AXI` trampoline, and 2-hart `CLINT_AXI` + 4-context `PLIC_AXI`
- [x] **Hart-Tagged Shared OoO, Memory & Verification**: expanded shared **96-entry INT / 96-entry FP PRF**, hart-tagged `IssueQueue`s (1-cycle single-hart squash + per-hart ICOUNT), partitioned `2× 6e` `LSQ` with cross-hart RVWMO committed-store coherence, hart-tagged `TLB`/`Sv32_PTW`, **14/14** SBY formal PASS, **13/13** C++ DV PASS, **42/42** 2-hart RVFI co-sim PASS (`14_smt_dual_hart.S` `1.44×` SMT speedup: `1,961c → 1,361c`), and **56/56** `sv-doc-gen` docs + PDF rebuilt

### Phase 5.5 (Step 5.5): Hierarchical Full-Core GDSII Physical Layout — Release 2 *(Planned — `.agents/plans/step5_5_phase5_5_core_tile_gds_layout_plan.md`)*

- [ ] **Reusable Core-Tile Boundary (`RISCV_Core_Tile` / `RISCV_Core[X]`)**: split local `Core_AXI_Arbiter` inside `RISCV_Core` and group shared chip-wide peripherals (`CLINT`, `PLIC`, `UART`, `GPIO`, `Timer`, `SPI`, `BootROM`) into North `SoC_Peripherals` so `RISCV_Core_Tile` (`RISCV_Core` + private `L2_Cache`, East-facing `AXI` bus, mirrorable `N`/`MY`) has zero redundant peripherals and drops directly into Phase 6–7 multi-core
- [ ] **3-Tier Sky130 PDN & Hierarchical LibreLane Flow**: extend `scripts/run_librelane.py` with generic user-macro hardening (`--macro`, `--pdn-mode {met4_only|ring_met5|top_ring}`, `--pass1` fast 2-corner full GDSII) — `met4`-only full rails on Tier 0/1A macros, `met4`/`met5` + perimeter power ring on Tier-1B nested subsystems (`L2`, `L1D`, `L1I`, `BP`, `FP_ExecCluster`), and outer core ring + macro-ring tap mesh at top level
- [ ] **Two-Pass Full-Core GDSII Signoff (`5600 × 5650 µm` Tile)**: harden all post-SMT scaled macros (`ROB` `2×32e`, `PRF_INT` `96×32`, `PRF_FP` `96×64`, `INT/FP Exec`, `BP`, `L1I`, `L1D`, `L2`, `Core_Ctrl_MMU`), validate Pass 1 (2-corner full GDSII + KLayout visual match + `PSM-0040` + DRC/LVS), then promote to Pass 2 (`--tier2 --prod` 9-corner signoff) for GitHub Release 2

### Phase 6 (Step 6): `SoC_Uncore`, Scalable Shared L3 Directory (`MSI` → `MESI`), & Hybrid Multi-Core Verification *(Planned — `.agents/plans/step6_phase6_uncore_and_l3_cache_plan.md`)*

- [ ] **Step 6A — `SoC_Uncore` Boundary & Shared Infrastructure**: parameterized `SoC_Uncore.sv` (`NUM_CORES = 2..4` uniform `core_coh_if` + IRQ ports + ACE-Lite I/O/GPU DMA ports + `ext_mem_axi`), `Coherent_Interconnect.sv`, `AXI_to_APB_Bridge.sv`, multi-hart `CLINT_AXI`, and 32-source/MSI `PLIC_AXI`
- [ ] **Step 6B — Scalable 4-Bank Shared L3 Directory (`MSI` → `MESI`)**: **64 KB (`4 × 16 KB`, parameterized to scale to `128 KB+` / 64 B lines)** with `{state[1:0], sharer_mask}`, staged `MSI` formal SWMR proof → `MESI` `E`-state activation (skipping `MOESI`), far-AMO ALU, `non_alloc` DMA bypass, and hardened `L3_Bank` macro (`>= 100 MHz`)
- [ ] **Step 6C — `verif/common/` v3.1 & Stage A Hybrid Multi-Core Harness**: pipelined multi-ID writes (`queue_write`/OOO `BID`), SFINAE `ARCACHE`/snoop BFM, `CoherentRefModel` SWMR scoreboard, and `1×` RTL `Core_Cluster` + `(N-1)×` in-process `rv32_iss.hpp` + Behavioral MESI-L2 proxies wired to real RTL `SoC_Uncore` + `L3_Cache`

### Phase 7 (Step 7): Multi-Core (`NUM_CORES = 2..4`), Private MESI L2, `RV32A` → Best-Effort HTM & Sky130 I/O *(Planned — `.agents/plans/step7_phase7_multicore_rv32a_htm_io_plan.md`)*

- [ ] **Step 7A — Private MESI L2, `Core_Cluster` Stamping & `RV32A` (with Reserved HTM Hooks)**: move `L2_Cache` (`MSI`→`MESI` + L2→L1 back-invalidation) private inside `Core_Cluster` (`NUM_CORES = 2..4` plugged into Phase 6 `SoC_Uncore`), full **`RV32A`** (`LR.W`/`SC.W`, `AMO*`, `FENCE`), reserved per-hart `tx_r`/`tx_w` hooks, and Stage B full-RTL multi-core signoff
- [ ] **Step 7B — Best-Effort Hardware Transactional Memory (HTM on MESI Snoops)**: custom-0 `TSTART`/`TCOMMIT`/`TABORT`/`TTEST` reusing ROB/RAT checkpoints + speculative L1D/L2 write-set buffering + MESI snoop conflict-abort with automatic `RV32A` software fallback
- [ ] **Step 7C — Sky130-Synthesizable Main Memory & Advanced I/O**: **HyperRAM / Octal PSRAM** controller (`12` pins, `100 MHz` DDR, `200 MB/s`), **10/100 Ethernet MAC (RMII, `50 MHz`)** with L3 I/O-coherent SG-DMA, and **USB 2.0 Host Controller (ULPI, `60 MHz`)** with L3-coherent DMA for keyboard/mouse HIDs

### Phase 8 (Step 8): On-Die Hybrid GPU on Shared L3 *(Planned — `.agents/plans/step8_phase8_hybrid_gpu_plan.md`)*

- [ ] **Step 8A — Command Processor, Fixed-Function 2D/Tile Engine & Parallel RGB/DPI Scanout**: L3-coherent command ring DMA + doorbell/MSI IRQ, 2D blitter/compositor (fill, BitBLT, alpha blend, glyph expansion, span rasterizer), and **Parallel RGB/DPI Display Controller** using non-allocating L3 DMA (`~800 MB/s` internal fabric, zero SerDes)
- [ ] **Step 8B — Compact 4-Lane SIMD/SIMT Micro-Shader & Tile SRAM**: **8 KB OpenRAM Tile Buffer** (`4×` proven `sky130_sram_2kbyte_1rw_64x256`) + 4-lane lockstep `FP32-lite`/`INT32` SIMD/SIMT shader unit (4-bit divergence mask stack, shared SFU, 2 KB shader I-RAM) hardened as a single `~2600 × 2200 µm` Sky130 macro

### Phase 9 (Step 9): No-FPGA Verilator Full-System Emulation Ladder *(Planned — `.agents/plans/step9_phase9_verilator_os_emulation_plan.md`)*

- [ ] **Step 9A — Pin-Level C++ Device Wrappers & Bare-Metal GUI Demo**: extend `verif/System/RISCV_SoC_sim.cpp` with `HyperRamModel`, `DpiSdlDisplay` (SDL2 window), `UlpiHidDevice` (SDL2 keyboard/mouse → USB 2.0 HID packets), `RmiiTapBridge` (Linux `tap0`), and `UartPtyBridge`; boot a bare-metal interactive graphical/network shell in milliseconds
- [ ] **Step 9B — `xv6` RV32 SMP Bring-Up**: boot `xv6` across all harts (`Sv32`, `RV32A`, `CLINT`/`PLIC`, GPU framebuffer + USB HID) in seconds of wall-clock time + run HTM mutex microbenchmarks
- [ ] **Step 9C — Full Linux + Verilator Checkpointing**: boot **OpenSBI + Linux RV32 SMP + BusyBox** with Device Tree, platform drivers, and Verilator `--savable` post-boot snapshots (`< 2 s` resume into interactive SDL2 terminal + live `tap0` networking)

---

## Physical Implementation & Hybrid Floorplanning Strategy

Because the microarchitecture scales from a single in-order core to a coherent multi-core SMT SoC with an on-die hybrid GPU, Sky130 physical floorplanning follows a **6-stage hierarchical macro-hardening progression** anchored in the Phase 2.5/3/4D LibreLane baseline (`100 MHz @ nom_tt_025C_1v80`, `RV32M = 130.5 MHz`, `ACU_Core = 169.2 MHz`, `DIV_SQRT_Core = 143.6 MHz`, `FMA_Core = 111.0 MHz`, `L2_Cache = 138.3 MHz` r2r):

- **Stage 1 (Phase 2.5/3 — Complete): Grouped Manual SRAM Floorplan + Pin Order, Automatic Stdcells**
  - Grouped inward-facing OpenRAM bays (`FS` south / `N` north) + `RISCV_SoC_Top.sdc` + `RISCV_SoC_Top_pins.cfg` (`6.00 mm²` 7-macro Phase 2.5; `11.20 mm²` 16-macro Phase 3). Proved registered `S_TAG_CHECK -> S_TAG_RESP` SRAM capture (`+3.16 ns` r2r on `L2_Cache`) and identified flat-stdcell wirelength as the trigger for hierarchical hardening.
- **Stage 2 (Phase 4D — Leaf Signoff Complete): Harden Independent Compute & Cache Leaf Macros (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `RV32M`, `L2_Cache`)**
  - All 4 compute leaf macros passed Tier 2 9-corner GDSII (`111–169 MHz`), keeping `4× ALU` and volatile OoO control/ROB/IQ/PRF/LSQ logic as flat stdcells inside the Phase 4 floorplan.
- **Stage 3 (Phase 5.5): Hardened 2-Hart `RISCV_Core_Tile` (`RISCV_Core[X]`) Full GDSII — Release 2**
  - Assemble the finalized 4-wide OoO + 2-way SMT core + private `L2_Cache` into the mirror-tileable **`RISCV_Core_Tile`** macro (`5600 × 5650 µm` = `31.64 mm²`, 10 hardened sub-macros + 19 `route_supplies = True` OpenRAMs, 3-tier `met4`/`ring_met5`/top-ring PDN) matching the target quad-core floorplan, wrapped with North `SoC_Peripherals` in `RISCV_SoC_Top` (`5800 × 6500 µm`) for Release 2.
- **Stage 4 (Phase 6): Hardened `L3_Bank` Macro & `SoC_Uncore` Spine**
  - Close `>= 100 MHz` on standalone `L3_Bank` (`16 KB` baseline, `~2600 × 2200 µm` = `5.72 mm²`, `8× 64x256` + `1× 96x256` directory tag SRAM) ready to stamp 4× inside `SoC_Uncore`.
- **Stage 5 (Phase 7): Multi-Core `Core_Cluster` + `SoC_Uncore` + Multi-Clock CDC Signoff**
  - Stamp `2×` (scalable to `4×`) hardened `Core_Cluster` (`RISCV_Core_Tile` + private MESI `L2_Cache`) around `4×` hardened `L3_Bank` macros, with asynchronous `create_clock` domains in `RISCV_SoC_Top.sdc` for `clk` (`100 MHz`), `rmii_ref_clk` (`50 MHz`), `ulpi_clk` (`60 MHz`), and `hyper_rwds` (`100 MHz` DDR).
- **Stage 6 (Phase 8–9): `GPU_Top` Macro Drop-In & Workload-Driven Power Signoff**
  - Slot hardened `GPU_Top` (`~2600 × 2200 µm`, reusing `6×` proven `sky130_sram_2kbyte_1rw_64x256` macros + async `dpi_pclk`) into the SoC I/O bay and correlate Phase 9 Linux/GUI toggle activity into final OpenSTA timing/power signoff.

---
