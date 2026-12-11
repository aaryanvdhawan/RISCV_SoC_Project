# Step 3.5 (Phase 3.5): Verification Architecture Refactor — Formal Expansion, Lean C++ DV, `cocotb` I/O, and Custom In-Repo ISS Differential Co-Simulation

> [!NOTE]
> **Status & Scope — Pre-Phase-4 Verification Architecture Refactor (Branch: `main`):**
> Execute this step on **`main`** after Phase 3 completion and **before** Phase 4 Out-of-Order Superscalar (`Step 4`). Its purpose is to restructure the verification stack so Phases 4–8 (Out-of-Order, Simultaneous Multi-Threading, Coherent Multi-Core + Input/Output, Hybrid Graphics Processing Unit, and Operating System Emulation) scale cleanly without C++ testbench bloat, while showcasing all three pillars of silicon engineering (**Register-Transfer Level Architecture**, **Multi-Tier Verification**, and **Sky130 Physical Design**).
>
> **Fresh-Context Entry Point:** Read `.agents/CONTEXT.md`, this plan, and `.agents/skills/verilator-dv/SKILL.md`, then execute **Stages 3.5A → 3.5B → 3.5C → 3.5D** in staged commits on `main`.

---

## 1. Executive Summary & Quantified Targets

### Baseline (End of Phase 3)
- **C++ (`verif/**/*.cpp` + `verif/common/*.hpp`):** `20,603` lines (**46.4%** of tracked code — `1.69×` larger than `rtl/`).
- **SystemVerilog (`rtl/`, `verif/formal/`, `Testbenches/`, `OpenRAM/`):** `13,636` lines (`12,221` in `rtl/`).
- **Python (`.agents/`, `scripts/`, `tests/`, `flow.py`):** `8,601` lines.
- **Root Causes:**
  1. `verif/common/axi4_dv.hpp` lacks reusable AXI4 Master Bus Functional Models and fault-injecting AXI4 Slaves, causing every peripheral/memory testbench to hand-roll 400–600 lines of AXI4 plumbing.
  2. `verilator-dv` mandates verbose per-module UVM-lite boilerplate (20-field `InTx`/`OutTx` structs, separate monitor classes, custom `.trace` column formatters), inflating peripheral and memory testbenches to `900–1,929` lines (`4.0×–6.5×` larger than their RTL).
  3. Unit C++ testbenches were used by default for control/register/CAM blocks (`PLIC_AXI`, `CLINT_AXI`, `Timer_AXI`, `CSR_File`, `TLB`) where Formal Verification (`sby`, ~115–250 lines SV) and Differential Co-Simulation are both far more concise and stronger.

### Target After Step 3.5
| Metric | Before (Phase 3) | Target (After Step 3.5) | Phase 4–8 Scaling |
| :--- | :---: | :---: | :--- |
| **C++ Footprint** | `20,603` lines (`46.4%`) | `~6,500–7,500` lines (`~21–24%`) | Flat (only datapaths, caches, & Phase 8 OS device models) |
| **SystemVerilog Share** | `13,636` lines (`30.7%`) | `~14,500+` lines (`~46%`) | Primary language of repo (RTL + Formal properties) |
| **Verification Tiers** | Heavy Unit C++ + 3 Formal + `tohost` Sim | **4-Tier Pyramid:** Formal (`sby`) + Custom ISS Differential Co-Sim + Lean C++ (`<= 500` LOC/TB) + `cocotb` Python | Covers 15+ OoO/SMT/Multi-Core pipeline blocks via 1 in-repo ISS |

---

## 2. Four-Tier Verification Policy (Effective Step 3.5 Onward)

| Tier | Tool / Language | Assigned Modules (Existing + Phases 4–8) | Target Size / Module |
| :--- | :--- | :--- | :---: |
| **Tier 1: Formal Verification** | SystemVerilog + SymbiYosys (`sby` + `z3`) | Arbiters (`AXI_Interconnect`), interrupt/timer/register blocks (`PLIC_AXI`, `GPIO_AXI`, `CLINT_AXI`, `Timer_AXI`, `CSR_File`), CAM/lookup blocks (`TLB`), OoO control invariants (`ROB`, `RAT`, `LSQ` ordering), L3 `MESI` coherence directory, Hardware Transactional Memory (`HTM`) | `110–300` lines SV |
| **Tier 2: Differential Co-Simulation** | Verilator + Custom In-Repo `RV32IMFD`/`Sv32` ISS (`verif/System/rv32_iss.hpp`) + RVFI-style Commit Port + Random Program Generator | Full-core & multi-core pipeline integration: Fetch, BTB, Gshare, RAS, Rename/RAT, ROB, PRF, Issue Queues, Split LSQ, MSHRs, SMT, `Sv32` VM, `RV32A` atomics, custom `HTM` instructions, `xv6`/Linux boot | `~800–1,000` lines C++ ISS (zero external deps; scales across entire SoC) |
| **Tier 3: Lean Unit C++ DV** | C++17 + `verif/common/` v2 (`dv_manager.py`) | Bit-exact numeric datapaths (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `FPU`, `RV32M`, Phase 7 GPU SIMD Shader), high-cycle cache/PTW stress (`L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `Sv32_PTW`, L3 data), Phase 8 OS emulation device models | `350–500` lines C++ |
| **Tier 4: `cocotb` (Python + Verilator)** | Python + `cocotbext-axi` (`./flow.py cocotb`) | Serial & packet I/O peripherals (`UART_AXI`, `SPI_AXI`, Phase 6 HyperRAM, RMII Ethernet MAC, USB ULPI Host) and Phase 7 GPU 2D Blitter / DPI Scanout (`NumPy`/`Pillow` golden framebuffers) | `150–300` lines Python |

### Guardrails
1. **Strict Black-Box DV Isolation** remains mandatory for Clean-Room `verilator-dv` sessions (`clean_dv_workflow.py` + `.agents/hooks/dv_blackbox_guard.py`).
2. **Zero Synthesis Overhead for Co-Simulation:** All commit-trace ports and internal taps on `RISCV_Core.sv` / `RISCV_SoC_Top.sv` MUST be wrapped in `` `ifdef SIMULATION `` so LibreLane/Sky130 synthesis sees zero extra ports or gates.
3. **Full Sandbox Compatibility:** Both `./flow.py sys-sim --all-modes` and `./flow.py sys-sim --cosim` (using our self-contained in-repo ISS) as well as `dv_manager.py regress` MUST compile and pass natively inside the sandbox with zero external simulator dependencies. Only `./flow.py sby` (SymbiYosys) requires local execution outside the sandbox.
4. **Repository-Relative Paths Only** in all reports, scripts, and configs.

---

## 3. Staged Implementation Plan

### Stage 3.5A — Formal Expansion & Redundant C++ Retirement (`-6,191` C++ / `+~850` SV)

**Goal:** Prove control, register, interrupt, timer, and TLB invariants exhaustively in SymbiYosys (`verif/formal/<Module>/`) and retire the superseded 900–1,684 line C++ testbenches.

1. **`PLIC_AXI` Cleanup (Immediate):**
   - `verif/formal/PLIC_AXI/PLIC_AXI_formal.sv` already proves arbitration, priority, claim/complete, threshold, and AXI4 protocol invariants.
   - Remove `verif/Top_Level/PLIC_AXI/` (`PLIC_AXI_tb.cpp` 957 lines, `.archive/`, report) and update `dv_manager.py` / `CONTEXT.md`.
2. **New SymbiYosys Formal Suites (`bmc` + `prove` + `cover`, registered in `scripts/run_sby.py`):**
   - **`verif/formal/CLINT_AXI/`** (`~150` lines SV):
     - `msip` software interrupt bit masking & readback, `mtime` monotonic increment & write override, `mtimecmp` 64-bit unsigned comparison (`timer_irq == (mtime >= mtimecmp)`), byte-enable (`wstrb`) masking, AXI4 handshake stability & `OKAY` response, synchronous reset state.
   - **`verif/formal/Timer_AXI/`** (`~180` lines SV):
     - `CTRL` enable/auto-reload/IRQ-enable/PWM-enable bits, `PRESCALER`/`COUNT`/`COMPARE`/`PWM_DUTY` write & `wstrb` rules, `STATUS` W1C (write-1-to-clear) collision with match event, `timer_irq` gating, `pwm_out` duty-cycle invariant, AXI4 burst/handshake stability.
   - **`verif/formal/CSR_File/`** (`~280` lines SV):
     - Privilege-level access matrix (`M`/`S`/`U`) & `csr_illegal` completeness (including read-only CSR write faults and counter-enable `mcounteren`/`scounteren` gating).
     - `WARL`/`WPRI` field masking on `mstatus`/`sstatus`, `misa`, `satp`, `fcsr`/`frm`/`fflags`, `medeleg`/`mideleg`.
     - Precise trap entry (`mepc`/`sepc`, `mcause`/`scause`, `mtval`/`stval`, `MPP`/`SPP`, `MPIE`/`SPIE`, `MIE`/`SIE`) and `MRET`/`SRET` restoration invariants.
     - `mcycle`/`minstret` 64-bit increment & write-override precedence.
   - **`verif/formal/TLB/`** (`~220` lines SV):
     - Zero-cycle Bare-mode bypass (`satp.MODE == 0` → `pa == va`, no fault).
     - Fully-associative CAM hit/miss mutual exclusion (at most one entry hits for unique refills), 9-bit ASID + Global (`G`) bit matching, 4 KB vs. 4 MB superpage PPN composition.
     - `Svade` permission checks (`R`/`W`/`X`/`U`, `SUM`, `MXR`, `MPRV`, `A`/`D` dirty/accessed fault rules) for both `IS_ITLB=1` and `IS_ITLB=0`.
     - All 4 `SFENCE.VMA` invalidation modes (all, by-ASID, by-VA, by-VA+ASID) preserving/invalidating Global entries per RISC-V spec.
3. **Retire Superseded C++ Testbenches:**
   - Once `./flow.py sby` passes `bmc`/`prove`/`cover` on all 4 new suites (plus existing `AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI`) AND `./flow.py sys-sim --all-modes` remains `33/33 PASS`, remove the monolithic C++ testbenches for `CLINT_AXI`, `Timer_AXI`, `CSR_File`, and `TLB`.

---

### Stage 3.5B — `verif/common/` v2, Slim `verilator-dv` Skill & Lean Cache/PTW Refactor (`-5,941` → `~2,000` C++)

**Goal:** Eliminate duplicated AXI4 Master/Slave and monitor boilerplate so every remaining/future unit C++ testbench stays within **350–500 lines**.

1. **Upgrade `verif/common/axi4_dv.hpp`:**
   - Add **`Axi4Master32`** and **`Axi4Master64`** Bus Functional Models:
     - Clean pin-struct binding (`bind_ar`, `bind_r`, `bind_aw`, `bind_w`, `bind_b`), single and `INCR` burst read/write queues, `wstrb` support, configurable `rready`/`bready`/`wvalid` backpressure, and simultaneous AR+AW launch for arbitration tests.
   - Add **Fault-Injection Support** (`FaultRule{line_addr, beat, resp}`) to `Axi4Slave32` and `Axi4Slave64` (so `L2_Cache` and `Sv32_PTW` never re-implement custom DRAM slaves).
   - Add shared **`apply_wstrb32`** / **`apply_wstrb64`** helpers.
2. **Slim `.agents/skills/verilator-dv/` (`SKILL.md`, `verilator_cpp_guide.md`, `dv_manager.py`):**
   - Keep strict Black-Box isolation and passive `const VDut*` pin observation.
   - Allow lightweight `verif/common/` BFM + compact monitor/checker composition instead of mandatory 20-field manual `InTx`/`OutTx` structs and bespoke 100-line `.trace` column formatters.
   - Update `dv_manager.py scaffold` to generate lean `~180`-line starters targeting `<= 500` lines per finished TB.
3. **Refactor Memory & PTW Unit TBs onto `verif/common/` v2:**
   - `verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp` (`1,035` → `~400` lines)
   - `verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp` (`1,228` → `~480` lines)
   - `verif/Memory/L2_Cache/L2_Cache_tb.cpp` (`1,929` → `~550` lines)
   - `verif/Memory/Sv32_PTW/Sv32_PTW_tb.cpp` (`1,749` → `~480` lines)
   - Verify all 4 refactored TBs + the 5 existing lean FPU/RV32M TBs (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `FPU`, `RV32M`) pass 10-seed regression via `dv_manager.py regress --all --num-seeds 10`.

---

### Stage 3.5C — `cocotb` Integration & Serial I/O Peripheral Migration (`-3,355` C++ / `+~500` Python)

**Goal:** Establish a clean, reusable Python `cocotb` + Verilator test flow for serial/packet I/O peripherals (Phase 6 HyperRAM, RMII Ethernet, USB ULPI) and framebuffer/GPU blocks (Phase 7 Blitter, DPI Scanout).

1. **Tooling & CLI Integration (`scripts/run_cocotb.py` + `./flow.py cocotb`):**
   - Add `./flow.py cocotb [modules...] [--waves] [--seed <N>]` invoking `cocotb` with `SIM=verilator`.
   - Create `verif/cocotb/common/axi4_helpers.py` wrapping `cocotbext-axi` (`AxiLiteMaster` / `AxiMaster`) with register read/write, `wstrb`, and burst helpers.
   - Reuse the auto-generated `axi4_if` flattening wrapper (or a small SV wrapper under `verif/cocotb/wrappers/`) so `cocotb` drives flattened AXI4 pins cleanly.
2. **Migrate `UART_AXI` and `SPI_AXI` to `cocotb`:**
   - **`verif/cocotb/test_UART_AXI.py`** (`~220` lines Python): TX/RX 8N1 bit-level serialization/deserialization at multiple baud dividers, TX/RX FIFO depth & overrun/empty status, framing error detection, loopback, IRQ assertion/clearing, AXI4 bursts & `wstrb`.
   - **`verif/cocotb/test_SPI_AXI.py`** (`~220` lines Python): All 4 SPI modes (`CPOL`/`CPHA` 0–3), clock divider, chip-select polarity/deassertion, full-duplex shift register MISO/MOSI verification, TX/RX FIFOs, IRQ, AXI4 bursts & `wstrb`.
3. **Retire Monolithic Peripheral C++ TBs:**
   - Once `./flow.py cocotb` passes for both `UART_AXI` and `SPI_AXI` (and `./flow.py sys-sim --all-modes` remains green), retire `verif/Top_Level/UART_AXI/` (`1,713` C++) and `verif/Top_Level/SPI_AXI/` (`1,642` C++).

---

### Stage 3.5D — `RISCV_Core` Commit Port & Custom In-Repo `RV32IMFD`+`Sv32` ISS Differential Co-Simulation (`+~900` C++ ISS)

**Goal:** Build our own self-contained, zero-dependency, multi-hart-ready architectural Instruction Set Simulator and lockstep checker that runs inside the sandbox and natively scales to Phase 4 (2-Wide Out-of-Order), Phase 5 (2-Way SMT), Phase 6 (Coherent Multi-Core + `RV32A` + custom `HTM` instructions + I/O), Phase 7 (Hybrid GPU MMIO/DMA sync), and Phase 8 (`xv6` / Linux) without per-stage unit C++ testbenches.

1. **Synthesis-Gated RVFI-Style Commit Port (`rtl/Top_Level/RISCV_Core.sv` & `RISCV_SoC_Top.sv`):**
   - Parameterize `localparam int RVFI_NRET = 1` (becomes `2` in Phase 4 OoO, multi-hart array in Phase 5–6).
   - Under `` `ifdef SIMULATION ``, expose per-retire-slot commit signals:
     - `rvfi_valid`, `rvfi_hart_id`, `rvfi_order`, `rvfi_insn`
     - `rvfi_trap`, `rvfi_trap_cause`, `rvfi_mode` (`M`/`S`/`U`)
     - `rvfi_pc_rdata`, `rvfi_pc_wdata`
     - `rvfi_rd_addr`, `rvfi_rd_wdata`, `rvfi_rd_is_fp`
     - `rvfi_mem_addr`, `rvfi_mem_rmask`, `rvfi_mem_wmask`, `rvfi_mem_rdata`, `rvfi_mem_wdata`
     - `rvfi_csr_mstatus`, `rvfi_csr_fflags`, `rvfi_csr_satp`
   - Wire through `RISCV_SoC_Top.sv` under `` `ifdef SIMULATION ``.
   - Verify `./flow.py verilator lint` passes both with and without `-DSIMULATION`, and verify Sky130 synthesis port list is unchanged without `-DSIMULATION`.
2. **Custom In-Repo `RV32IMFD` + `Sv32` Instruction Set Simulator (`verif/System/rv32_iss.hpp` + `RISCV_SoC_sim.cpp`):**
   - Clean, modular C++17 header (`~800–1,000` lines) reusing our existing IEEE-754 golden math (`verif/common/fp_golden.hpp` + `fp_types.hpp`!) and `Axi4SparseMemory` (`verif/common/axi4_dv.hpp`) — zero duplicated floating-point or sparse-RAM logic!
   - **Architectural Scope (Phase 3 Baseline, Extensible to Phases 4–8):**
     - `HartState` struct per hardware thread (`x[32]`, `f[32]`, `pc`, privilege mode `M`/`S`/`U`, full architectural CSRs matching our SoC, `LR`/`SC` reservation slot ready for Phase 6 `RV32A`, and clean extension hook for Phase 6 custom `HTM` opcodes).
     - Complete `RV32I` + `RV32M` + `RV32FD` (`Zicsr`, `Zifencei`) decoder/executor, delegating IEEE-754 arithmetic/rounding/flags to `verif/common/fp_golden.hpp`.
     - Software 2-level `Sv32` (`Svade`) page-table walker with 4 KB pages, 4 MB superpages, `SUM`/`MXR`/`MPRV`, and `SFENCE.VMA`.
     - Shared coherent backing memory across harts matching our exact SoC memory map (`BootROM` `0x0000_0000`, `RAM` `0x8000_0000`, uncacheable MMIO `0x0200_0000..0x1FFF_FFFF`).
   - Add `--cosim` CLI flag to `RISCV_SoC_sim.cpp` and `scripts/run_sys_sim.py` (always built by default — works inside the sandbox and CI with zero external dependencies!).
   - **Lockstep Checker Logic (on every `rvfi_valid` commit):**
     1. **Volatile MMIO Load Sync:** If the committed instruction loaded from an uncacheable peripheral range (`0x0200_0000..0x1FFF_FFFF`), feed `rvfi_rd_wdata` into the ISS's destination register so peripherals and future Phase 6–7 devices remain synchronized across the whole SoC.
     2. **Asynchronous Interrupt Sync:** If `rvfi_trap` is an asynchronous interrupt (`rvfi_trap_cause[31] == 1`), inject the matching interrupt cause into the ISS hart at that exact instruction boundary.
     3. **Step & Compare:** Step `iss.step(rvfi_hart_id)` by 1 instruction and assert exact match on `pc_rdata`, `insn`, `pc_wdata`, `rd_addr`/`rd_wdata` (INT & FP), `mem_addr`/`mem_wdata`/`mem_wmask`, `fflags`, `satp`, and `trap`/`trap_cause`.
     4. **Instant Pinpoint Diagnostics:** On any divergence, dump cycle, hart ID, retired order, PC, raw instruction, expected vs. actual state, and flush VCD if `--vcd` is enabled.
3. **Lightweight Seeded Random RV32IMFD Program Generator (`tests/gen_random_rv32.py`):**
   - `~180`-line Python generator producing self-terminating (`tohost = 1`) randomized `RV32IMFD` instruction streams (ALU, `RV32M` mul/div, FP32/FP64 ops + rounding modes, short forward/backward branches, load/store hazards to scratch RAM, CSR reads) compiled with `riscv64-unknown-elf-gcc` and executed under `./flow.py sys-sim --cosim`.
4. **Documentation & Environment Sync:**
   - Document `cocotb` local setup in `env.sh` / `README.md`.
   - Update `.agents/CONTEXT.md` and `AGENTS.md` with the 4-Tier Verification Policy, new `./flow.py cocotb` and `./flow.py sys-sim --cosim` commands, and updated verification status.

---

## 4. Verification & Exit Criteria

- [ ] **Formal (`./flow.py sby`):** All **7** formal suites pass `bmc`, `prove`, and `cover` (`AXI_Interconnect`, `PLIC_AXI`, `GPIO_AXI`, `CLINT_AXI`, `Timer_AXI`, `CSR_File`, `TLB`).
- [ ] **Lean C++ Unit DV (`dv_manager.py regress --all --num-seeds 10`):** All **9** remaining unit C++ TBs (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `FPU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `L2_Cache`, `Sv32_PTW`) pass 10-seed regressions, with every TB `<= 550` lines.
- [ ] **`cocotb` (`./flow.py cocotb`):** `UART_AXI` and `SPI_AXI` pass full directed + randomized tests under Verilator.
- [ ] **System Simulation (`./flow.py sys-sim --all-modes`):** `33/33 PASS` (sandbox-compatible default build).
- [ ] **Custom ISS Differential Co-Simulation (`./flow.py sys-sim --cosim`):** All 11 `tests/isa/*.S` programs + 10 seeded random `RV32IMFD` programs (`>= 50,000` retired instructions) pass inside the sandbox with `0` architectural divergences.
- [ ] **Codebase Hygiene:** Git-tracked C++ drops from `20.6k` (`46.4%`) to `<= 8.0k` (`<= 25%`), and SystemVerilog is the largest language in the repository (`>= 45%`).

---

## 5. Suggested Staged Commit Order (on `main`)

1. `verif(formal): retire redundant PLIC_AXI C++ TB and add CLINT_AXI + Timer_AXI formal suites`
2. `verif(formal): add CSR_File and TLB formal suites and retire superseded C++ TBs`
3. `verif(common): add Axi4Master32/64 and fault-injecting Axi4Slave to axi4_dv.hpp; slim verilator-dv skill`
4. `verif(dv): refactor L1I, L1D, L2, and Sv32_PTW C++ TBs onto verif/common v2`
5. `verif(cocotb): add flow.py cocotb runner and migrate UART_AXI and SPI_AXI from C++ to Python`
6. `rtl+verif(cosim): add simulation-gated RVFI commit port and custom in-repo RV32IMFD+Sv32 ISS co-simulation`
7. `docs(context): update CONTEXT.md and AGENTS.md for Step 3.5 4-tier verification architecture`
