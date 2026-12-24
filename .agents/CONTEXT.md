# `.agents/CONTEXT.md` — RISC-V SoC Live Engineering Context & Routing Table

> **Scope:** Designer, Architecture, and EDA Session Context (ICM Layer 1). **Clean-Room DV (`[CLEAN-ROOM-DV-SESSION]`) agents must ignore this file and `.agents/plans/`** and derive testbenches exclusively from `dv_manager.py spec <Module>` and `docs/rtl_docs_db/`.
> **Last Updated:** 2026-12-23 (`SMT` branch — **Phase 5.5 Core Tile GDSII Hardening IN PROGRESS**: **5.5A** RTL refactoring COMPLETE & verified; **5.5B** hierarchical LibreLane tooling, 3-tier PDN TCL, pin-order configs & inter-macro SDCs COMPLETE; **5.5C Pass 1** Wave 1 (`ACU_Core`, `DIV_SQRT_Core`, `FMA_Core`) 3/3 DRC/LVS/PSM-0040 clean & Wave 2 `ROB` DRC/LVS/PSM-0040 clean; **Banked `PRF_INT` & `PRF_FP` (`3× PRF_INT_Bank` / `3× PRF_FP_Bank`, `met4_only` leaves → `ring_met5` wrappers) COMPLETE & verified** (`lint` 0 err, unit DV 2/2 PASS, RVFI co-sim 14/14 PASS, 5/5 dry-run configs & 0-overlap floorplans verified); next: harden PRF banks + remaining Wave 2 (`INT_ExecCluster`, `Core_Ctrl_MMU`, `SoC_Peripherals`) → Wave 3 → Wave 4 (`RISCV_Core_Tile`) → Wave 5 (`RISCV_SoC_Top`))

---

## 0. Repository Map (Quick Navigation)

| Folder / File | What's Inside | Details |
| :--- | :--- | :--- |
| `rtl/` | SystemVerilog sources by subsystem (`Top_Level`, `Fetch`, `Decode`, `Execute`, `Memory`, `Other`) | `rtl/README.md` |
| `docs/` | Per-module RTL documentation JSON database (`docs/rtl_docs_db/`), compiled `docs/RTL_Documentation.pdf`, `docs/ROADMAP.md` | `docs/README.md` |
| `verif/` | 4-Tier Verification Stack: SymbiYosys formal (`verif/formal/`), system-sim & in-repo `RV32IMFD`/`Sv32` ISS co-sim (`verif/System/`), lean C++ unit DV (`verif/common/`, `verif/<Stage>/<Module>/`), and Python `cocotb` (`verif/cocotb/`) | `verif/README.md`, `verif/formal/README.md` |
| `tests/` | Modular `RV32IMFD` assembly ISA tests (`tests/isa/*.S`), Python assembler (`tests/asm_rv32.py`), seeded random `RV32IMFD` generator (`tests/gen_random_rv32.py`) | `tests/README.md` |
| `Testbenches/` | Legacy standalone SystemVerilog testbenches | `Testbenches/README.md` |
| `LibreLane/` | Sky130 RTL-to-GDSII runs, SDC constraints, and PPA baseline | `LibreLane/README.md` |
| `OpenRAM/` | Sky130 SRAM macro configs, sky130 wrappers, generated macros | `OpenRAM/README.md` |
| `scripts/` | Unified batch engine (`batch_ui.py`) & `flow.py` backends (`run_verilator.py`, `run_sys_sim.py`, `run_sby.py`, `run_cocotb.py`, `run_librelane.py`, `run_librelane_batch.py`, `run_openram.py`, `flow_utils.py`) | `scripts/README.md` |
| `.agents/` | Agent skills (`sv-doc-gen`, `verilator-dv`), phase plans (`.agents/plans/`), hooks (`.agents/hooks/`), and this live context | `.agents/README.md` |
| `flow.py`, `setup.sh`, `env.sh`, `sram_config.py` | Unified CLI (auto-sources `env.sh`), WSL/Linux toolchain installer (Verilator, LibreLane, OpenRAM, `.venv-cocotb`), environment script, example SRAM config | `scripts/README.md` |

---

## 1. Active Roadmap & Plan Routing

We are executing a staged single-core progression before scaling to 4-Wide Out-of-Order (Phase 4), 2-Way SMT (Phase 5), `SoC_Uncore` + Scalable Shared L3 Directory `MSI`→`MESI` & Hybrid Multi-Core Verification (Phase 6), Coherent Multi-Core + Private MESI L2 + `RV32A`/HTM + Sky130 I/O (Phase 7), On-Die Hybrid GPU (Phase 8), and No-FPGA Verilator OS Emulation (Phase 9):

| Step | Scope | Status | Plan File *(tracked in `.agents/plans/`)* |
| :--- | :--- | :---: | :--- |
| **Step 0_A *(Side-Step)*** | *Nice-to-Do (Active Pre-Step 2 on `main`):* **Part A:** `verif/common/` consolidation (`dv_harness`, `trace_logger`, generic `dv_monitor`, `dv_rand` weighted/GIGO policy, `fp_golden`, `axi4_dv`) + **Part B:** Scalable System-Sim RAM `.hex`/`.bin` loader (`verif/System/RISCV_SoC_sim.cpp`) & `tohost` BIST (`tests/isa/*.S`) | **Complete** | `.agents/plans/step0_A_verif_cpp_consolidation_plan.md` |
| **Step 1 (Phase 0 Closeout)** | Reusable-block PPA (`RV32M`, `L1I`, `L1D` Tag-SRAM + Victim Buffer), Sky130 OpenRAM wrapper, `100 MHz @ nom_tt` SoC baseline | **Complete** | `.agents/plans/step1_phase0_ppa_optimizations_plan.md` |
| **Step 2 (Phase 2 Privileged)** | `CSR_File` (`fcsr`, `mcycle`/`minstret`, M/S trap CSRs, `satp`), `M`/`S`/`U` modes, single-commit-point precise exceptions, `CLINT_AXI`/`PLIC_AXI` + `DECERR`, `UART_AXI`/`GPIO_AXI`/`Timer_AXI`/`SPI_AXI` | **Complete** | `.agents/plans/step2_phase2_privileged_csr_traps_plan.md` |
| **Step 2.5 (Phase 2.5 Timing)** | `RISCV_SoC_Top` `100 MHz` timing closure (`L1D` registered `TAG_RESP`, CSR load-use stall, registered `ResultWB`/`fp_ResultWB_final` & `EX→IF` branch redirect, `2500×2400` grouped SRAM floorplan + SDC/pin-order) | **RTL Complete** *(83.4 MHz pre-resizer; Tier 2 signoff deferred)* | `.agents/plans/step2_5_phase2_5_100mhz_timing_closure_plan.md` |
| **Step 3 (Phase 3 Memory)** | **3A:** Unified PIPT `L2_Cache` (16 KB 4-way, OpenRAM, OBL prefetcher) → **3B:** `Sv32` split I/D-TLB (`Svade`, 32-bit PA subset), Hardware 2-level `Sv32_PTW`, Zero-Synonym VIPT L1 tags | **Complete** | `.agents/plans/step3_phase3_l2_and_sv32_vm_plan.md` |
| **Step 3.5 (Phase 3.5 DV Refactor)** | **3.5A:** Formal expansion (`CLINT_AXI`, `Timer_AXI`, `CSR_File`, `TLB`) + `PLIC_AXI` C++ retirement → **3.5B:** `verif/common/` v2 (`Axi4Master`, fault-injecting `Axi4Slave`) + lean cache/PTW C++ refactor + slim `verilator-dv` → **3.5C:** `cocotb` runner + `UART_AXI`/`SPI_AXI` migration → **3.5D:** `RISCV_Core` simulation-gated RVFI commit port + custom in-repo `RV32IMFD`/`Sv32` ISS Differential Co-Simulation + random `RV32IMFD` generator | **Complete** | `.agents/plans/step3_5_phase3_5_dv_architecture_refactor_plan.md` |
| **Step 4 (Phase 4 OoO Core)** | **4A–4C (Complete):** 4-wide, 10-stage OoO `RISCV_Core` (`BranchPredictor` + 4 KB 128b `L1I_Cache` + `FetchBuffer` + `RenameUnit` + 64e `ROB` + `PRF_INT`/`PRF_FP` + 3× `IssueQueue` + `INT_ExecCluster`/`FP_ExecCluster` + Split `LSQ` + 4-MSHR `L1D_Cache_64`; 36/36 ISA + 10/10 random co-sim, `1.83×` AMAT / `3.23×` random speedup) → **4D (RTL Timing Closure Complete; Macro Signoff & Floorplan → `ipc_opt`):** Closed all 4 leaf RTL bottlenecks to `>= 100 MHz` R2R (`IssueQueue`, `LSQ`, `BranchPredictor`, `L1D_Cache_64`), converted entire SoC to synchronous resets, hardened `RV32M` (`130.5 MHz` Tier 2 GDSII PASS) | **Functional + RTL Timing Complete** *(merge `OutOfOrderCore` → `main`; remaining 4D PD/4.5 → `ipc_opt`)* | `.agents/plans/step4_phase4_ooo_superscalar_plan.md`, `.agents/plans/step4d_phase4d_100mhz_timing_closure_plan.md` |
| **Step 4.5 (Phase 4.5 & 4.5.5 OoO Perf, AMAT & Timing Opt)** | *Verified on `ipc_opt` (Merge-Ready → `OutOfOrderCore` → `main`):* **4D Signoff:** 4/4 Compute Leaf Macros Tier 2 9-corner GDSII PASS (`RV32M` `130.5 MHz`, `ACU_Core` `169.2 MHz`, `DIV_SQRT_Core` `143.6 MHz`, `FMA_Core` `111.0 MHz`) → **4.5A:** `13_perf_kernels.S` + `scripts/compare_perf.py` + `--dump-mem` → **4.5B:** `4× ALU + 2× RV32M`, `PRF_INT 12R/8W`, `4I/9-port CDB` → **4.5C:** Stage 1 (`2c`) + Stage 2 (`1c` ISS wakeup + registered `WB→EX` bypass) → **4.5D:** `L1D_Cache_64` 4 KB page-clamped prefetcher + `BranchPredictor` BTB SRAM write-collision fix (`sram_wr_en && upd_mispred`) → **4.5E:** `IssueQueue` (`111.9 MHz` R2R) & `LSQ` (`114.6 MHz` R2R) boundary timing closed (`p45_close`, `sby` 5/5 PASS) → **4.5.5A–C:** `L1D_Cache_64` compressed MSHR install + `MISS_ALLOC→INST_DRAIN` + stride-gated `+2` PF (`100.4 MHz` `p45_cache_opts`), `L2_Cache` 2c OBL cooldown + fair `AR↔AW` + `S_TAG_RESP`/`S_ALLOCATE`/`S_WRITE_HIT` overlap + stride-gated 32 B dual-line DRAM burst & 128b Stream Buffer (`138.3 MHz` r2r / `133.7 MHz` overall `p45_cache_opts`), `AXI_Interconnect` 0-bubble `AR_IDLE→SERVE_*_AR` on `rlast` (`sby` 3/3 PASS) | **Complete** | `.agents/plans/step4_5_phase4_5_ooo_perf_and_timing_opt_plan.md`, `.agents/plans/step4_5_5_phase4_5_5_l1d_l2_streaming_amat_opt_plan.md` |
| **Step 5 (Phase 5 SMT)** | 2-way SMT on 4-wide OoO core (`ICOUNT` `SMT_FetchArbiter`, dual-hart `BranchPredictor` + `2× 8e` `FetchBuffer`, 2-hart `RenameUnit` w/ unified 96-bit INT/FP free bitmaps, split `2× 32e` `ROB`, dual `CSR_File` w/ `wfi_wake`, hart-tagged shared `96e` `PRF_INT`/`PRF_FP`, hart-tagged `IQ`s, partitioned `2× 6e` `LSQ`, hart-tagged `TLB`/`Sv32_PTW`, 2-hart `CLINT`/`PLIC`, `14_smt_dual_hart.S` `1.44×` speedup, 14/14 SBY formal, 56/56 docs) | **Complete** *(merge `SMT` → `main`; Tile GDSII → Step 5.5)* | `.agents/plans/step5_phase5_smt_multithreading_plan.md` |
| **Step 5.5 (Phase 5.5 Core GDSII)** | Hierarchical Sky130 GDSII layout (**Release 2**) matching `Impromptu Core layout` sheet: reusable 2-hart **`RISCV_Core_Tile`** (`RISCV_Core[X]` + private `L2_Cache`, `5900×6000 µm`, 3-tier `met4`/`ring_met5`/top-ring PDN, 10 hardened macros) + North **`SoC_Peripherals`** strip in `RISCV_SoC_Top` (`6100×6900 µm`); Two-Pass (`--pass1` 2-corner GDSII → `--tier2` 9-corner signoff); **5.5A–B Complete, 5.5C Wave 1 & ROB Pass 1 DRC/LVS/PSM clean; next: 3× banked `PRF_INT_Bank`/`PRF_FP_Bank`** | **In Progress** | `.agents/plans/step5_5_phase5_5_core_tile_gds_layout_plan.md` |
| **Step 6 (Phase 6 Uncore & L3)** | **6A:** `SoC_Uncore.sv` boundary (`NUM_CORES=2..4` uniform coherence/IRQ ports + ACE-Lite I/O/GPU ports), `Coherent_Interconnect`, `AXI_to_APB_Bridge`, 32-src/MSI `PLIC_AXI` & multi-hart `CLINT_AXI` → **6B:** Scalable 4-bank Shared `L3_Cache`/`L3_Bank` (`64 KB`→`128 KB+`, staged `MSI`→`MESI` directory, far-AMO ALU, `non_alloc` DMA) + hardened `L3_Bank` macro → **6C:** `verif/common/` v3.1 (`queue_write`/OOO `BID`, `ARCACHE`/snoop BFM, `CoherentRefModel`) + Stage A Hybrid Multi-Core Harness (`1×` RTL Core + `(N-1)×` ISS/Behavioral MESI-L2 Proxies) | **Planned** | `.agents/plans/step6_phase6_uncore_and_l3_cache_plan.md` |
| **Step 7 (Phase 7 Multi-Core & I/O)** | **7A:** Parameterized Dual/Quad-Core (`NUM_CORES=2..4`), Private MESI `L2_Cache` (`MSI`→`MESI`, L2→L1 back-inval), `RV32A`, reserved HTM hooks, Stage B full-RTL signoff → **7B:** Best-Effort HTM (`TSTART`/`TCOMMIT`/`TABORT`/`TTEST` on MESI snoops) → **7C:** HyperRAM/PSRAM (12p DDR), 10/100 RMII Ethernet MAC, USB 2.0 ULPI Host (HIDs) plugged into Phase 6 `SoC_Uncore` | **Planned** | `.agents/plans/step7_phase7_multicore_rv32a_htm_io_plan.md` |
| **Step 8 (Phase 8 Hybrid GPU)** | On-Die Hybrid GPU on Phase 6 `SoC_Uncore`/Shared L3: **8A:** Command Ring DMA + Fixed-Function 2D Blitter/Compositor + Parallel RGB/DPI Scanout (non-allocating L3 DMA) → **8B:** Compact 4-lane SIMD/SIMT Micro-Shader (`FP32-lite`/`INT32`) + 8 KB OpenRAM Tile SRAM | **Planned** | `.agents/plans/step8_phase8_hybrid_gpu_plan.md` |
| **Step 9 (Phase 9 Verilator OS)** | No-FPGA Verilator Emulation Ladder (`RISCV_SoC_sim.cpp` + C++ HyperRAM/SDL2-DPI/ULPI-HID/RMII-TAP/PTY wrappers + `--savable` checkpointing): **9A:** Bare-Metal GUI/HID Demo → **9B:** `xv6` RV32 SMP → **9C:** Full Linux (OpenSBI + Kernel + BusyBox) | **Planned** | `.agents/plans/step9_phase9_verilator_os_emulation_plan.md` |

* **Explicitly Deferred to Phase 4 (OoO):** Enhanced branch prediction (BTB/Gshare/RAS), non-blocking cache MSHRs, and deep tuning of `RegFile`/`FP_RegFile`/`HazardUnit` (all replaced by PRF/RAT/ROB/LSQ).
* **Branch Hygiene:** `OutOfOrderCore` / `ipc_opt` are merged into `main`. `SMT` (Phase 5 2-Way SMT RTL, Formal, C++ DV, 2-hart Co-Sim, and 56/56 RTL docs) is closed and ready to merge into `main` before starting Phase 5.5 (`RISCV_Core_Tile` Sky130 GDSII layout).

---

## 2. Core Microarchitecture & Memory Invariants

* **SoC-Wide Synchronous Reset Rule (Mandatory):** Every sequential `always_ff` block across all of `rtl/` **MUST** use a **synchronous active-high reset** (`always_ff @(posedge clk)` with `if (reset) ...`). Never use asynchronous reset sensitivity lists (`or posedge reset` / `or negedge rst_n`) — this prevents Sky130 `ss` corner async removal/recovery STA violations and keeps reset distribution uniform across all hardened macros and the top-level SoC.
* **CPU Core (`rtl/Top_Level/RISCV_Core.sv`):** 4-wide, 10-stage, **2-way SMT** (`mhartid` 0 & 1) Out-of-Order superscalar `RV32IMFD`+`Sv32` core (`IF1/IF2 → ID → RN → DISP → ISS → RR → EX → WB → CM`). Integrates dual-hart PCs + ICOUNT `SMT_FetchArbiter`, 2-hart Fetch-Block `BranchPredictor` (shared 128e 2-way BTB w/ mispredict-only SRAM writes, hart-XORed 1024e Gshare, per-hart GHR/8e RAS/4 ckpts), `2× 8`-entry per-hart `FetchBuffer`s, 2-hart 4-wide `RenameUnit` (dual RAT/4-ckpt + unified 96-bit INT/FP free bitmaps w/ 12×8b find-first-4 allocators, `33` INT / `32` FP initially free, 6-pair RAW/WAW bypass), split `2× 32`-entry `ROB` (64e total, `{hart_id, slot[4:0]}` global index, fair round-robin 4-wide commit, 4-wide `` `ifdef SIMULATION `` hart-tagged RVFI port with prefix-OR `fflags`), 3× hart-tagged age-ordered `IssueQueue` (`u_iq_int` 20e/4D/4I, `u_iq_fp` 16e/2D/2I, `u_iq_mem` 12e/2D/1I, 9-port CDB wakeup w/ speculative ISS-stage 1-cycle ALU wakeup + registered `WB→EX` bypass, per-hart ICOUNT outputs), `PRF_INT` (`96×32b`, `12R/8W`) + `PRF_FP` (`96×64b`, `6R/3W`), partitioned `2× 6e` `LSQ` (`{hart_id, slot[2:0]}` global tags, per-hart registered 6×6 CAM, cross-hart RVWMO committed-SQ coherence stall, in-flight L1D aliasing replay guard, stale-MSHR load-tag collision guard, per-hart uncacheable MMIO store ROB bridge, per-hart dispatch barrier fence), and dual head-serialized `CSR_File` instances (`HART_ID=0/1`, `M`/`S`/`U` modes, `wfi_wake` true WFI sleep/wake, `minstret` +0..+4/cycle).
* **Execute Units:**
  * `INT_ExecCluster`: **4× general `ALU`** (`ALU0..ALU3`; `ALU2` shares RV32M launch, `ALU3` resolves branches/jumps with `hart_id` pass-through) + **2× concurrent `RV32M`** leaf macros (each a 2-cycle pipelined 33×33 multiplier + 19-cycle `SRT_Radix4_Divider`) behind a 2→1 CDB skid arbiter.
  * `FP_ExecCluster`: **3× `ACU_Core`**, **2× `FMA_Core`**, and **2× `DIV_SQRT_Core`** (7 concurrent IEEE-754 single/double subcores) behind an asymmetric 2-wide FP issue port (per-hart dynamic `frm` selection; `Port 0`: FMA/ACU/DIV/INT→FP; `Port 1`: ACU/DIV) and 7→2 CDB arbiter (Port 1 FP-dest only, guaranteeing ≤1 FP→INT PRF write/cycle).
* **L1/L2 Memory Hierarchy & `Sv32` Virtual Memory (Zero-Synonym VIPT: $\text{Way Size} \le 4\text{ KB Page Size}$):**
  * `TLB` (`rtl/Memory/TLB.sv`): Parameterized 16-entry FA hart-tagged CAM (`e_hart`, `u_itlb` `IS_ITLB=1`, `u_dtlb` `IS_ITLB=0`), 0-cycle Bare-mode bypass, 4 KB pages & 4 MB superpages, 1-bit `hart_id` + 9-bit ASID + Global (`G`), `Svade` permission/`A`/`D` checks (`SUM`/`MXR`/`MPRV`), binary Tree-PLRU, per-hart isolated 4-mode `SFENCE.VMA` (sibling PTW refills proceed concurrently).
  * `Sv32_PTW` (`rtl/Memory/Sv32_PTW.sv`): Shared 2-level read-only `Svade` hardware PTW arbitrating 4 requestors (`H0/H1 D-TLB > H0/H1 I-TLB`) with per-hart `satp`, 32-bit PA subset with `PPN[21:20]!=0` access fault, AXI4-safe per-hart abort on flush/branch-squash/SFENCE, connected to `AXI_Interconnect` Master 2 → `L2_Cache`.
  * `L1I_Cache` (`rtl/Fetch/L1_Instr_cache.sv`): **4 KB**, 2-way × 128 sets × 16 B (**2 KB/way**, VIPT: virtual index `pc[10:4]`, physical tag `{pa_ppn, pc[11]}`), `4× sram_sp_64x128_wm`, returning full 128-bit (4-instruction) aligned fetch lines with `0`-stall lookahead hits and stale wrong-path fault suppression (`l1i_flush_in_flight_q`).
  * `L1D_Cache_64` (`rtl/Memory/L1D_Cache_64.sv`): **4 KB**, 4-way × 64 sets × 16 B (**1 KB/way**, VIPT: virtual index `addr[9:4]`, physical tag `{pa_ppn, addr[11:10]}`). Parallel `88x64` Tag SRAM + 4-way Data SRAM (`IDLE -> TAG_CHECK -> TAG_RESP`), **4-entry Non-Blocking MSHRs** (hit-under-miss, miss-under-miss, secondary-miss merging, 2-bit AXI4 `ARID`/`RID`), compressed MSHR install FSM (skips `INST_TAG_RD`, clean `INST_DECIDE`, and `!vb_busy` `VB_CAP_0`, plus direct `MISS_ALLOC -> INST_DRAIN` chaining), 4 KB page-clamped stride-gated `+2` prefetcher (`ENABLE_PREFETCH=1`), physical-address uncacheable MMIO classification (`!dtlb_pa_ppn[19]`), 3-bit tree PLRU, write-back/write-allocate, decoupled 1-entry 128-bit Victim Buffer, 64-bit AXI4 RW.
  * `L2_Cache` (`rtl/Memory/L2_Cache.sv`): **16 KB**, 4-way × 256 sets × 16 B Unified PIPT L2 instantiated in `RISCV_SoC_Top` (outside `RISCV_Core`, ready for Phase 5 dual-core sharing). 8× `sram_sp_64x256_wm` dual-bank data macros + 1× `sram_sp_88x256_wm4` tag macro, 2-bit `s_axi_arid`/`s_axi_rid` echo, `S_TAG_CHECK -> S_TAG_RESP` registered SRAM capture + pre-muxed 256-set FF arrays, fair `AR↔AW` alternation (`last_was_ar_q`), fast-path `S_TAG_RESP` dirty VB push & `S_ALLOCATE`/`S_WRITE_HIT` AXI beat/B-resp overlap, 3-bit tree PLRU, full-line write-miss bypass, decoupled 128-bit Victim Buffer, 4 KB page-clamped OBL Tagged Prefetcher with 2-cycle idle cooldown (`pf_idle_cnt_q`), stride-gated 32 B dual-line (`arlen=7`) DRAM burst refill + 1-entry 128-bit Next-Line Stream Buffer (`sb`), Phase 5 `snoop_inval_*` hook, 64-bit slave → 32-bit external `m_axi_*`.
* **Bus & Address Map (`AXI_Interconnect.sv`):** 3-master (`L1D` 64b w/ 2-bit `arid`/`rid` > `PTW` 32b > `L1I` 32b priority, zero-bubble `AR_IDLE -> SERVE_*_AR` re-arbitration on `r_finishing_now`; native 64b passthrough to `s_mainmem` L2, 64→32 read unpacker for `L1I`/`PTW`, 64↔32 converters for 32b peripherals) to 8-slave (`0x0000_xxxx` → `BootROM_AXI` RO, `0x0200_xxxx` → `CLINT_AXI`, `0x0C00_xxxx` → `PLIC_AXI`, `0x1000_xxxx` → `UART_AXI` [PLIC ID 1], `0x1001_xxxx` → `GPIO_AXI` [PLIC ID 2], `0x1002_xxxx` → `Timer_AXI` [PLIC ID 3], `0x1003_xxxx` → `SPI_AXI` [PLIC ID 4], `0x8000_xxxx` → 64-bit `L2_Cache` → `ext_mainmem_bus` / `Dummy_AXI_RAM`) + internal `DECERR` (`2'b11`) responder on unmapped/BootROM-write accesses.
* **Verified Phase 4.5 + 4.5.5 Final IPC & AMAT Baseline (`main` In-Order `6445ac8` vs. `OutOfOrderCore` `59547f4` vs. `ipc_opt` Final `d24b852`, identical `.hex` binaries via `scripts/compare_perf.py`):**
  * `13_perf_kernels.S` (`fast`): `K1` Dep ALU Chain `870c` (`main`) / `1,564c` (4C) → **`630c` (`1.019` IPC, `2.48×` vs 4C, `1.38×` vs `main`)**; `K2` Wide ALU ILP `1,408c` / `845c` → **`530c` (`2.177` IPC, `1.59×` vs 4C, `2.66×` vs `main`)**; `K3` Mixed INT+FP `3,153c` → **`933c` (`3.38×` vs `main`)**; `K4` L1D Ptr-Chase `2,332c` / `2,556c` → **`2,556c` (`4.99 cyc/ld`, `1.00×` vs 4C)**; `K5` L2 Stream 8 KB `12,562c` / `6,060c` → **`5,036c` (`9.84 cyc/ld`, `1.20×` vs 4C, `2.49×` vs `main`)**; `K6` DRAM Stream 24 KB `11,056c` / `9,467c` → **`6,788c` (`13.26 cyc/ld`, `1.39×` vs 4C, `1.63×` vs `main`)**; `K7` Pred Branch `3,878c` / `3,149c` → **`1,195c` (`1.930` IPC, `2.64×` vs 4C, `3.25×` vs `main`)**; `K8` Unpred LFSR Branch `3,525c` / `3,179c` → **`2,335c` (`1.36×` vs 4C, `1.51×` vs `main`)**; Total `97,867c` / `77,492c` → **`58,252c` (`1.33×` vs 4C, `1.68×` vs `main`, `1.17×` vs pre-4.5.5 `176dabc`)**.
  * `13_perf_kernels.S` (`--dram-latency 16`, `max-cycles=250000`): `K4` **`2,556c`** (`1.00×`), `K5` `6,235c` → **`5,149c` (`1.21×` vs `176dabc`)**, `K6` `17,692c` → **`12,091c` (`1.46×` vs `176dabc`)**, Total **`98,856c`**.
  * `10_l2_cache_amat.S` (8 KB streaming, 2,048 ops): `fast` `45,443c` (`main`) / `25,810c` (4C) → **`19,407c` (`2.34×` vs `main`, `1.33×` vs 4C, `1.29×` vs `176dabc`)**; `rand_bp` `45,270c` → **`21,775c` (`2.08×` vs `main`, `1.23×` vs `176dabc`)**; `--dram-latency 16` **`27,546c`**.
  * `rand_rv32imfd` (10-seed avg, `51,515` retired insns, heavy 10% RV32M / 28% FP / 6% branch / 4% CSR / 20% mem): `24,707c` (`0.205` IPC) → **`7,724c` (`0.667` IPC, `3.20×` vs `main`)**.
  * `12_ooo_hazards.S` full run: `2,373c` (4C) → **`1,887c`** (`fast`).
  * **Phase 5 2-Way SMT (`14_smt_dual_hart.S`, `--cosim`, `fast`):** `8,522` total cycles (`4,798` retired: `h0=3,518`, `h1=1,280`); Phase C identical 96-iter mixed INT/MUL/FP latency chain: 1-Hart `1,961c` (`0.661` IPC) → **2-Hart SMT `1,361c` (`0.952` IPC, `1.44×` aggregate throughput speedup)**; Phase B verified `8/8` concurrent Hart 0 store page faults + `8/8` ECALLs with `0` traps on Hart 1 under independent `satp0 != satp1`.

---

## 3. Verified Sky130 Silicon Baseline (`100 MHz` Target @ `nom_tt_025C_1v80`)

### Phase 4D OoO Leaf & Compute Macro Baseline (Dec 2026)

| Block | Flow Stage | Stdcells | Stdcell Area | `r2r` Slack (Fmax) | Overall WNS (Fmax) | Notes |
| :--- | :--- | ---: | ---: | :---: | :---: | :--- |
| **`RV32M`** | **Tier 2 Full GDSII** | `9,723` | `98.0k µm²` | **`+2.34 ns` (`130.5 MHz`)** | **`+0.50 ns` (`105.2 MHz`)** | 9-corner DRC/LVS/Antenna/Hold **PASS** (`p4d_leaf_t2`) |
| **`ACU_Core`** | **Tier 2 Full GDSII** | `7,466` | `77.7k µm²` | **`+4.09 ns` (`169.2 MHz`)** | **`+1.83 ns` (`122.4 MHz`)** | 9-corner DRC/LVS/Antenna/Hold **PASS** (`p4d_fp_t2`, sync reset) |
| **`FMA_Core`** | **Tier 2 Full GDSII** | `31,419` | `318.9k µm²` | **`+0.99 ns` (`111.0 MHz`)** | **`+0.99 ns` (`111.0 MHz`)** | 9-corner DRC/LVS/Antenna/Hold **PASS** (`p4d_fma_t2`, `+0.22 ns` min hold, `clkbuf_16` clk drive) |
| **`DIV_SQRT_Core`** | **Tier 2 Full GDSII** | `6,283` | `64.9k µm²` | **`+3.03 ns` (`143.6 MHz`)** | **`+2.86 ns` (`140.1 MHz`)** | 9-corner DRC/LVS/Antenna/Hold **PASS** (`p4d_fp_t2`, sync reset) |
| **`L1D_Cache_64`** *(4-MSHR + 4.5.5A)* | Mid-PnR + CTS | `27,778` *(post-CTS)* | `262.4k µm²` | **`+0.04 ns` (`100.4 MHz`)** | **`+0.04 ns` (`100.4 MHz`)** | `p45_cache_opts` (`0` setup/hold viols @ `nom_tt` & `min_ff`; 2nd path `+0.59 ns`) |
| **`L2_Cache`** *(16 KB + 4.5.5B)* | Mid-PnR + CTS | `65,615` *(post-CTS)* | `404.6k µm²` | **`+2.77 ns` (`138.3 MHz`)** | **`+2.52 ns` (`133.7 MHz`)** | `p45_cache_opts` (`0` setup/hold viols @ `nom_tt` & `min_ff`; dual-line burst + SB) |
| **`L1I_Cache`** *(4 KB 128b)* | Mid-PnR + CTS | `21,503` | `265.0k µm²` | **`+6.37 ns` (`275.6 MHz`)** | `-0.84 ns` (`reg2out` only) | `4× sram_sp_64x128_wm` |
| **`FetchBuffer`** | Mid-PnR + CTS | `13,757` | `161.5k µm²` | **`+6.45 ns` (`281.9 MHz`)** | **`+2.57 ns` (`134.6 MHz`)** | **PASS** |
| **`BranchPredictor`** | Mid-PnR + CTS | `26,267` | `313.7k µm²` | **`0` R2R viol (`>100 MHz`)** | `-0.96 ns` (`+0.28 ns` Pre-PnR) | `p4d_bp_opt2` (`sram_sp_112x64_wm2` + pre-reg shadow tags) |
| **`RenameUnit`** | Mid-PnR + CTS | `30,773` | `355.6k µm²` | `+1.15 ns` (`in2reg`) | `-1.94 ns` (`in2out` only) | 4-wide RAT + 4 checkpoints |
| **`IssueQueue`** *(20e/4I)* | Mid-PnR + CTS | `27,977` | `294.2k µm²` | **`+1.07 ns` (`111.9 MHz`)** | `-0.62 ns` *(4 pre-resizer `reg2out`)* | `p45_close`: registered `base_rdy`, post-select squash/avail gate, decoupled `src_rdy`/`bmask`/`age_q` (`-15.0%` cells, `0` Pre-PnR/in-out/in-reg viols, `sby` 3/3 PASS) |
| **`ROB`** *(64e/9-WB)* | Mid-PnR + CTS | `58,452` | `646.0k µm²` | **`+0.89 ns` (`109.8 MHz`)** | `-2.19 ns` (`reg2out` only) | `0` R2R violations |
| **`PRF_INT`** *(80×32, 12R/8W)* | Mid-PnR + CTS | `97,668` *(post-CTS)* | `969.8k µm²` | **`+8.90 ns` (`905.7 MHz`)** | `-0.32 ns` (`in2out` only) | `p45_tier1` (trimmed from `16R/10W` → `12R/8W`) |
| **`PRF_FP`** *(64×64, 6R/3W)* | Mid-PnR + CTS | `32,739` | `425.2k µm²` | — | **`+1.56 ns` (`118.5 MHz`)** | **PASS** |
| **`LSQ`** *(8 LQ + 8 SQ)* | Mid-PnR + CTS | `15,637` | `174.0k µm²` | **`+1.27 ns` (`114.6 MHz`)** | `-1.70 ns` *(pre-resizer boundary)* | `p45_close`: AGU-updated reg 8×8 CAM + `lq_older_sq_q` + 1e `fwd_pipe_*_q` (`-19.5%` cells, `0` `ld_wb_data` reg-out viols, `0` IPC delta, `sby` 2/2 PASS) |
| **`INT_ExecCluster`** | Mid-PnR + CTS | `36,917` *(post-CTS)* | `293.0k µm²` | **`+0.30 ns` (`103.1 MHz`)** | **`+0.30 ns` (`103.1 MHz`)** | `p45_tier1` **PASS** (`4× ALU + 2× RV32M`, `-38%` area vs 4D, `0` viols) |

### Phase 0–3 Reference Baseline

| Block | Flow Stage | Runtime | Stdcell Area | Macro Area | `r2r` Slack (Fmax) | Overall WNS (Fmax) |
| :--- | :--- | :---: | ---: | ---: | :---: | :---: |
| **`FPU`** | Full GDSII | `90.1m` *(9-corner)* | `582.8k µm²` | — | — | **`+0.55 ns` (`105.8 MHz`)** |
| **`ALU`** | Pre-PnR STA | `<1m` | `8.4k µm²` | — | — | **`+1.33 ns` (`115.4 MHz`)** |
| **`RV32M`** | Mid-PnR + CTS | `2.8m` | `106.5k µm²` | — | **`+7.90 ns` (`475.6 MHz`)** | `-0.08 ns` (`99.2 MHz`, w/ 4 ns ext I/O) |
| **`L1I_Cache`** | Mid-PnR + CTS | `2.3m` | `79.5k µm²` | `128.2k µm²` (2) | **`+6.68 ns` (`300.8 MHz`)** | **`+0.81 ns` (`108.8 MHz`)** |
| **`L1D_Cache_64`** | Mid-PnR + CTS | `1.2m` | `87.9k µm²` | `869.3k µm²` (5) | **`+0.23 ns` (`102.3 MHz`)** | `-1.68 ns` (`85.6 MHz`; `9.43 ns` arrival w/ 2 ns ext out) |
| **`TLB`** | Mid-PnR + CTS | — | `85.6k µm²` | — | **`+0.00 ns` (`100+ MHz`)** | **`+0.00 ns` (`100+ MHz`)** *(`43.4%` util; `-3.69 ns` @ `nom_ss`)* |
| **`Sv32_PTW`** | Mid-PnR + CTS | — | `8.6k µm²` | — | **`+0.00 ns` (`100+ MHz`)** | **`+0.00 ns` (`100+ MHz`)** *(`50.3%` util; `+3.49 ns` @ `nom_ss`)* |
| **`L2_Cache`** | Mid-PnR + CTS *(`p3_l2_tier1_v3`)* | — | `378.5k µm²` | `2.726 mm²` (9) | **`+3.16 ns` (`146.1 MHz`)** | **`+2.63 ns` (`135.6 MHz`)** *(`5.46 mm²` die, `57.7%` util)* |
| **`RISCV_SoC_Top`** | Mid-PnR + CTS *(Phase 2.5, pre-resizer)* | `~12m` | `1.108 mm²` (`102.6k`) | `1.026 mm²` (7) | **`-1.995 ns` (`83.4 MHz`)** | `-1.995 ns` (`6.00 mm²` die: `2.5×2.4 mm`, `22.7%` stdcell util) |
| **`RISCV_SoC_Top`** | Mid-PnR + CTS *(Phase 3, `p3_soc_tier1_v2`, pre-resizer)* | `~26m` | `1.906 mm²` | `3.752 mm²` (16) | **`-5.161 ns` (`65.9 MHz`)** | `-5.161 ns` (`11.20 mm²` die: `3.5×3.2 mm`, `26.0%` stdcell util) |

* **Phase 3 `L2_Cache` Timing Closure (`p3_l2_tier1` → `v2` → `v3`):**
  1. `p3_l2_tier1`: `-5.022 ns` (`66.6 MHz`) due to `negedge` `u_tag_sram` → `S_TAG_CHECK` 4-way compare + 128-bit mux + 1024-bit FF array fanout in a single 5.0 ns half-cycle.
  2. `p3_l2_tier1_v2`: Added `S_TAG_CHECK -> S_TAG_RESP` SRAM output capture (`way_tag_q`, `data_dout_q`) → `-1.321 ns` (`88.3 MHz`, bottlenecked by `req_set` 256:1 FF mux trees).
  3. `p3_l2_tier1_v3`: Pre-muxed `set_valid_q`/`set_dirty_q`/`set_prefetched_q`/`set_plru_q` in `S_TAG_CHECK` → **`+3.157 ns` (`146.1 MHz` r2r) / `+2.628 ns` (`135.6 MHz` overall)**, `0` setup violations, `0` r2r hold violations (`+0.186 ns`).
* **Phase 3 `RISCV_SoC_Top` (`p3_soc_tier1_v2`, 16-Macro `3500 × 3200 µm` Floorplan):**
  - Dedicated 16-macro floorplan in `scripts/run_librelane.py` (`11.20 mm²` die, `51.05%` total util / `26.00%` stdcell util): 7 L1 macros in South/lower-center bay + 9 `u_l2_cache` macros in North bay.
  - Pre-resizer Mid-PnR + CTS @ `nom_tt`: `-5.161 ns` (`65.9 MHz`, `5,887` paths, `-8,234.5 ns` TNS; top path `u_riscv_core.if_exc_tval[20]` across flat `11.20 mm²` die; `0` violations @ `min_ff`), Hold = `+0.066 ns` (`0` violations @ `nom_tt`), `0` max-slew, `0` max-fanout, `7` max-cap, clock skew `-1.038 / +0.899 ns`. Hardening `L2_Cache` (`146.1 MHz` r2r) and `FPU` (`105.8 MHz`) as macros in Stage 2 will cut flat SoC stdcells & wirelength substantially.

* **Phase 2.5 Timing & Placement Progress (`p2_5_tier1_100mhz_v3` vs. Phase 2 `RUN_2026-12-05_23-49-23`):**
  1. **Pre-PnR STA (`12-openroad-staprepnr` @ `nom_tt`):** **`-0.158 ns` (`98.4 MHz`)**, `78` paths (`-8.21 ns` TNS), `0` hold violations (`+0.128 ns`).
  2. **Mid-PnR + CTS (`36-openroad-stamidpnr-1`, pre-resizer @ `nom_tt`):** Improved **`-7.788 ns` (`66.3 MHz`) → `-1.995 ns` (`83.4 MHz`)** (`1,187` paths, `-1,138.2 ns` TNS); Hold = **`+0.066 ns` (`0` violations)**; `0` max-slew, `0` max-fanout, `1` max-cap; clock skew `-0.861 / +0.925 ns`.
  3. **Eliminated Bottlenecks:** `0` `csr_addr_MEM` paths, `0` `ResultWB` paths, `L1D` `u_tag_sram` reduced from `-7.79 ns` (2,447 paths) → local `< 1 ns` paths (`80` paths), `L1I` reduced to `13` paths; top remaining pre-resizer paths are `if_exc_tval[11]` / `aluSrc_EX` (`-1.995 ns`), `L1D` local (`80` paths), and `FPU` (`63` paths) — all resizer-closable.
  4. **Floorplan & Congestion (`2500 × 2400 µm` = `6.00 mm²`, `--density 0.40`, `MAX_FANOUT=24`):** `22.65%` stdcell util (`36.06%` total w/ 7 SRAM macros), GPL overflow `16.13%` (`513.1` overflow vs. `32.2%` / `1,792` on `2100 × 2000`; `0 / 0 / 0` GRT overflow verified on `2800 × 2600` in `p2_5_tier2_100mhz_v2`).
  5. **Tier 2 Note:** `KLAYOUT_DRC_THREADS=16` stalled at `sky130A_mr.drc:825` (`4.72 GB`) on `p2_5_tier2_100mhz_v2`; Phase 3 Stage 2 will harden `FPU` / `RV32M` / `L2_Cache` as macros to cut flat stdcell count by ~45% and speed up Tier 2 signoff.

---

## 4. OpenRAM Macros & EDA Flow Gotchas

* **Compiled Sky130 OpenRAM Macros** (`OpenRAM/configs/*.py` → `OpenRAM/<macro>/test_run/`):
  * `sram_sp_32x128` → `sky130_sram_512b_1rw_32x128` (`312.9 × 204.8 µm`, 33b w/ 1 spare col)
  * `sram_sp_64x128_wm` → `sky130_sram_1kbyte_1rw_64x128` (`541.9 × 324.8 µm`, 65b w/ 1 spare col)
  * `sram_sp_88x64_wm4` → `sky130_sram_704b_1rw_88x64` (`675.4 × 244.7 µm`, 89b w/ 1 spare col, 4×22b mask)
  * `sram_sp_64x256_wm` → `sky130_sram_2kbyte_1rw_64x256` (compiled from `OpenRAM/configs/l2_sram_64x256.py`)
  * `sram_sp_88x256_wm4` → `sky130_sram_2816b_1rw_88x256` (compiled from `OpenRAM/configs/l2_tag_sram_88x256.py`)
  * `sram_sp_112x64_wm2` → `sky130_sram_896b_1rw_112x64` (`828.74 × 258.10 µm`, `0.2139 mm²`, compiled from `OpenRAM/configs/btb_sram_112x64.py` for `BranchPredictor` BTB)
* **Behavioral vs. Physical Swap:** `rtl/Memory/sram_macros_behav.sv` is used for Verilator/slang/docs; `OpenRAM/wrappers/sram_macros_sky130.sv` is swapped in automatically by `scripts/run_librelane.py --sky130-sram` (kept outside `rtl/` to avoid duplicate module defs in `.vscode/rtl.f`).
* **PDK / Tooling Gotchas:**
  1. **OpenRAM Power Pins:** All 6 compiled OpenRAM macros under `OpenRAM/sky130_sram_*/test_run/` already use `route_supplies = True` with physical `vccd1`/`vssd1` abutment rings on `met3`+`met4` (`OBS` `met1..met4`, zero `met5`). `run_librelane.py` auto-detects these shapes and enables `PDN_CONNECT_MACROS_TO_GRID: true` + `PDN_MACRO_CONNECTIONS` (PSM-0040 verified on `L1D_Cache_64` and `L2_Cache`). Existing Phase 4D compute leaf macros (`RV32M`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`) currently have `met5` PDN straps (`FP_PDN_MULTILAYER: true`) and must be re-hardened with `FP_PDN_MULTILAYER: false` + `RT_MAX_LAYER: met4` in Phase 5.5 before nesting inside parent macros.
  2. **LibreLane Two-Tier Workflow (`scripts/run_librelane.py`):**
     - **Tier 1 (`--tier1` / `--fast` / `--battery`):** Battery/efficiency estimate (`--mid-pnr`, `DELAY 4` + Booth, `keep` hierarchy, `2` corners `[nom_tt, min_ff]`, capped threads `DRT/KLayout=6`, `STA=2`, ~10–13 min on `RISCV_SoC_Top`).
     - **Tier 2 (`--tier2` / `--full-opt` / `--signoff`):** Plugged-in 80W full-bore signoff (`--full`, all **9** PDK corners across all stages, `keep` hierarchy for future floorplanning, `ABC_BUFFERING` + `SYNTH_SIZING`, `PL_TIMING_DRIVEN`, `100%` TNS post-CTS & post-GRT resizer, `DRT/KLayout=16`, RAM-safe `STA_THREADS`). Auto-loads `LibreLane/constraints/<DesignName>.sdc` when present.
  3. **Sandbox Verilator Builds:** `ccache` fails on read-only `~/.cache` inside the sandbox; prefix standalone SV testbenches with `CCACHE_DISABLE=1` (`dv_manager.py` auto-handles this).
  4. **LibreLane Execution:** `librelane` and `PDK_ROOT` live in Nix/`~/pdk` outside the sandbox; generate/verify configs with `--dry-run` and hand exact commands to the user to run locally.
  5. **SymbiYosys Multi-Port Arrays & k-Induction:** For queues, CAMs, RATs, and multi-port tables, add `memory_map` + `opt -fast` after `prep -top <Top>` and use `smtbmc bitwuzla` (eliminates SMT `Array` `store`/`select` blowup and false `$mem_v2` cell-level logic loops). Inside DUT `` `ifdef FORMAL `` blocks using `f_past_valid`, always add `if (!f_past_valid) assume(reset == 1'b1);` and gate pure state invariants on `if (!reset)` so k-induction (`prove`) cannot seed garbage step-0 state.
  6. **Unified Parallel Batch Engine & Live Terminal UI (`scripts/batch_ui.py`):** All `flow.py` runners (`librelane`, `batch`, `openram`, `sby`, `sys-sim`, `cocotb`, `verilator`) and `dv_manager.py` (`run`/`regress`) share `scripts/batch_ui.py`:
     - **Defaults:** `-j 2` max concurrent worker process groups (WSL OOM-safe; override via `-j N`/`--jobs N`) and **fail-fast enabled by default** (stops queued jobs as `SKIPPED`, terminates active worker PGIDs via `os.killpg(..., SIGTERM)` → `SIGKILL` as `ABORTED`, and prints error excerpt + log/trace path). Pass `--no-fail-fast` / `--keep-going` to run the full batch regardless of failures. *(LibreLane `TIMING` violations with `rc == 0` remain warnings unless `--fail-on-timing` is passed.)*
     - **Live Dashboard & Single-Job UI:** Multi-row in-place ANSI table showing status badge, elapsed time, live/peak `/proc` PGID RAM, and per-tool step/result; single-job runs use the same 1-row table plus a compact 1–2 line live log tail strip. Pass `-v`/`--verbose` on any runner to stream raw tool output directly; non-TTY stdout automatically falls back to plain `[START]`/`[PASS]`/`[FAIL]` lines.
     - **Per-Tool Notes:** `sby` runs suite-level 1-line jobs with live per-task progress (`bmc:✓ prove:step N`) and early fail-fast on `DONE (FAIL/ERROR)`; `sys-sim` compiles `VRISCV_SoC_Top` once then fans out `(test, axi_mode)` / `--random` runs; `openram` accepts multiple configs or `--all` and outputs a consolidated view + LEF area table; `cocotb` and `dv_manager.py` dispatch isolated worker subprocesses (`dv_manager.py` merges `coverage_db.json` and `verif/README.md` sequentially in the coordinator to avoid write races).
  7. **Phase 4D `RISCV_Core` / `RISCV_SoC_Top` Floorplan Update Pending:** Standalone `L1I_Cache` in `scripts/run_librelane.py` is updated to `4× sky130_sram_1kbyte_1rw_64x128` (`[0, 0, 1260, 1020]`); `RISCV_SoC_Top`'s default floorplan still reflects Phase 3's 16-macro layout and will be replaced once the Phase 4D core/SoC floorplan is finalized.

---

## 5. Verification & Documentation Status

* **RTL Docs (`sv-doc-gen`):** All **56/56** modules documented & stamped (`0` Modified / `0` Stale / `0` Undocumented) in `docs/rtl_docs_db/` and compiled into `docs/RTL_Documentation.pdf`.
* **Verification Method Selection Policy (Coverage & Efficiency First — Not Preference-Based Tiering):**
  - Do **not** rank or default to verification methods by preference; for every module/unit, select the method that delivers **the highest coverage while remaining efficient** for that block's structure:
    - **SymbiYosys Formal (`verif/formal/`):** Highest coverage + efficiency for control-, queue-, CAM-, arbiter-, renaming-, commit-, and ordering-centric blocks (`AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI`, `CLINT_AXI`, `Timer_AXI`, `CSR_File`, `TLB`, `SMT_FetchArbiter`, `FetchBuffer`, `BranchPredictor`, `RenameUnit`, `ROB`, `IssueQueue`, `LSQ`) where exhaustive SMT proofs verify conservation, ordering, cross-hart isolation, and rollback invariants across all reachable states.
    - **Black-Box C++ Verilator DV (`verif/<Stage>/<Module>/`):** Highest coverage + efficiency for wide arithmetic/IEEE-754 datapaths, multi-port register files, and SRAM/AXI cache/PTW engines (`ACU_Core`, `DIV_SQRT_Core`, `FMA_Core`, `FPU`, `RV32M`, `INT_ExecCluster`, `FP_ExecCluster`, `PRF_INT`, `PRF_FP`, `L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `Sv32_PTW`) where bit-exact numerical widths or multi-cycle SRAM/AXI transactions make SMT intractable.
    - **Python `cocotb` + Verilator (`verif/cocotb/`):** Highest coverage + efficiency for serial/packet I/O peripherals (`UART_AXI`, `SPI_AXI`, and future Phase 7–8 I/O & GPU blocks).
    - **System Simulation & ISS Co-Sim (`verif/System/`):** Lockstep architectural verification of full-core/SoC integration against `rv32_iss.hpp`.
    - **Boundary & Retirement Rule:** When a module sits on the coverage/efficiency boundary between methods, discuss the trade-offs with the user before building testbenches; retire redundant C++ testbenches once formal proofs provide stronger coverage more efficiently (Phase 4 retired `FetchBuffer`, `BranchPredictor`, `RenameUnit`, `ROB`, and `IssueQueue` C++ TBs — 8,768 lines — after all 6 OoO formal suites passed 16/16).
  1. **Formal Verification (`verif/formal/<Module>/`, `./flow.py sby`):** **14** SymbiYosys suites (`AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI`, `CLINT_AXI`, `Timer_AXI`, `CSR_File`, `TLB`, `SMT_FetchArbiter`, `FetchBuffer`, `BranchPredictor`, `RenameUnit`, `ROB`, `IssueQueue`, `LSQ`) — all PASS (including Phase 5 2-hart isolation, 96-entry bitmap conservation, and RVWMO coherence proofs).
  2. **Differential Co-Simulation (`verif/System/rv32_iss.hpp` + `RISCV_SoC_sim.cpp`, `./flow.py sys-sim --cosim`):** Self-contained in-repo 2-hart `RV32IMFD`+`Sv32` ISS checking `RISCV_Core`'s 4-wide hart-tagged `` `ifdef SIMULATION `` RVFI commit port in lockstep (`RVFI_NRET = 4`). **42/42 PASS** on `tests/isa/01`–`14_smt_dual_hart.S` (`fast`/`slow_wr`/`rand_bp`; `14_smt_dual_hart.S` = `1.44×` 2-hart SMT throughput speedup) + **10/10 PASS** (`51,515` retired insns, `0` divergences) on seeded random `RV32IMFD` programs (`tests/gen_random_rv32.py`).
  3. **Black-Box C++ Unit DV (`verif/`, 10-seed PASS via `dv_manager.py`):** **13** datapath, PRF, and cache/PTW units (`ACU_Core`, `DIV_SQRT_Core`, `FMA_Core`, `FPU`, `RV32M`, `INT_ExecCluster`, `FP_ExecCluster`, `PRF_INT`, `PRF_FP`, `L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `Sv32_PTW`) built on `verif/common/` v3 (`Axi4OooSlave64`, multi-ID pipelined `Axi4Master32/64`, extended `Axi4StabilityMonitor`, `dv::TagPool<N>`). Always invoke via `clean_dv_workflow.py` from designer sessions.
  4. **Python `cocotb` + Verilator (`verif/cocotb/`, `./flow.py cocotb`):** `UART_AXI` (6/6) and `SPI_AXI` (5/5) using `cocotbext-axi` + continuous per-cycle AMBA AXI4 Section A3.2.1 stability monitor (`verif/cocotb/common/axi4_helpers.py`), installed in git-ignored `.venv-cocotb/`.
* **DV Suite Capabilities & Simulation Commands** *(all runners default to `-j 2` and fail-fast via `scripts/batch_ui.py`; add `--no-fail-fast` to keep going or `-v` for raw stream)*:
  ```bash
  # 0. RTL Lint (zero errors; verifies synthesis port list without -DSIMULATION)
  ./flow.py verilator lint

  # 1. SymbiYosys Formal Verification (13 suites, parallel -j 2, run locally outside sandbox)
  ./flow.py sby                              # all 13 suites (bmc + prove + cover)
  ./flow.py sby FetchBuffer ROB LSQ -j 2     # specific suite(s) with live per-task progress & solver RAM

  # 2. System Simulation & In-Repo RV32IMFD+Sv32 ISS Differential Co-Sim (sandbox-safe, parallel -j 2)
  ./flow.py sys-sim --all-modes              # 39/39 tohost runs (fast, slow_wr, rand_bp)
  ./flow.py sys-sim --cosim --all-modes      # 39/39 lockstep RVFI <-> ISS co-sim runs
  ./flow.py sys-sim --cosim --random 10 --max-cycles 200000   # 10 seeded random RV32IMFD programs (>=50k retired insns)
  ./flow.py sys-sim tests/isa/11_sv32_vm.S --cosim --axi-mode rand_bp --vcd

  # 3. Black-Box Unit C++ DV (13 datapath/PRF/cache/PTW units, sandbox-safe, parallel -j 2)
  ./flow.py verilator list
  ./flow.py verilator L2_Cache --seed 0x20261114 --trace --io-trace
  ./flow.py verilator regress --all --num-seeds 10 --vcd-on-fail -j 2
  python3 .agents/skills/verilator-dv/scripts/dv_manager.py coverage --holes

  # 4. Python cocotb + Verilator Peripheral Suites (auto-uses .venv-cocotb, sandbox-safe, parallel -j 2)
  ./flow.py cocotb --list
  ./flow.py cocotb                           # run UART_AXI + SPI_AXI in parallel with continuous AXI4 A3.2.1 monitor
  ./flow.py cocotb UART_AXI --seed 0x12345678 --waves -k loopback

  # 5. LibreLane & OpenRAM (run locally outside sandbox, parallel -j 2)
  ./flow.py batch --preset phase4-leaf --tier1 --test --clock clk --tag leaf_t1 -j 2
  ./flow.py openram --all --test -j 2
  ```

> **Maintenance & Workflow Rules:**
> - Update this file at phase/milestone completions (new PPA baselines, completed steps, new macros/CSR/memory map invariants) so every fresh session starts with accurate ground truth.
> - **Between-Phase Checkpoints:** Whenever completing a phase or sub-phase and reaching a transition checkpoint before starting the next phase or closeout, always use the `ask_question` tool to present clear options and confirm the next step with the user.
