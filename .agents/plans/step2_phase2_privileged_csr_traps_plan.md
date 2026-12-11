# Step 2 Implementation Plan: Full Phase 2 Privileged Core — CSRs, `M`/`S`/`U` Modes, Precise Exceptions, Interrupts & MMIO Peripherals

## Goal Description

`RISCV_Core` currently executes user-level `RV32IMFD` instructions with only a 2-register `frm_csr`/`fflags_csr` stub (`rtl/Top_Level/RISCV_Core.sv` lines 476–493), no `SYSTEM` instructions, no privilege modes, no exception handling, and `m_axi_rresp`/`m_axi_bresp` tied off as unused.

This plan completes **all Phase 2 objectives** from `readme.md` in **6 staged, self-contained commits** (each linted, documented via `sv-doc-gen`, and verified via Black-Box Verilator C++ DV / system tests) so commits stay small, reviewable, and bisectable:
- Unblocks **Step 3 (`Sv32` Virtual Memory)** with `satp`, `M`/`S`/`U` privilege tracking, `mstatus.SUM`/`MXR`/`TVM`, `SFENCE.VMA` decode, and precise page-fault hooks.
- Establishes the **single-commit-point precise-exception contract** (MEM/WB boundary) before scaling to Out-of-Order (Phase 4 ROB).
- Enables **quantitative architecture measurement** via real `fcsr`/`frm`/`fflags` and 64-bit `mcycle`, `minstret`, and L1I/L1D miss counters (`mhpmcounter3`/`4`).
- Delivers the complete **Phase 2 interrupt & MMIO peripheral suite**: `CLINT_AXI`, `PLIC_AXI`, `UART_AXI` (TX/RX), `GPIO_AXI`, `Timer_AXI`, and `SPI_AXI` over an extended `AXI_Interconnect` with `DECERR` unmapped fault handling.

---

## Stage Roadmap & Commit Tracker

| Stage | Status | Primary Deliverables | Verification Gate |
| :--- | :---: | :--- | :--- |
| **Stage 2.1 — `CSR_File`** | **[x] Complete** | New `rtl/Top_Level/CSR_File.sv` (`M`/`S`/`U`, `fcsr`, M/S trap CSRs, `satp`, `mcounteren`/`scounteren`, 64-bit `mcycle`/`minstret`/`mhpmcounter3-4`, interrupt priority) | `sv-doc-gen` stamped + Clean-Room C++ DV (`10/10` seeds PASS) |
| **Stage 2.2 — `ControlUnit` Decode** | **[x] Complete** | Update `rtl/Decode/ControlUnit.sv` for `SYSTEM` (`CSRRW/RS/RC[I]`, `ECALL`, `EBREAK`, `MRET`, `SRET`, `WFI`, `SFENCE.VMA`), `MISC-MEM` (`FENCE`, `FENCE.I`), and full `illegal_instr` | `sv-doc-gen` stamped + `./flow.py verilator lint` + `./flow.py sys-sim --all-modes` + legacy BootROM BIST *(per `Step0_A` §0_A.8: control glue verified via System-Sim)* |
| **Stage 2.3 — L1I/L1D Faults & MMIO Bypass** | **[x] Complete** | Update `L1I_Cache` & `L1D_Cache_64`: `rresp`/`bresp` fault propagation (`cpu_bus_fault`, victim invalidation on fault), `FENCE.I` I-cache invalidate, `perf_miss_pulse`, L1D uncacheable MMIO bypass | `sv-doc-gen` stamped + Clean-Room C++ DV (`L1I_Cache` & `L1D_Cache_64`, `10/10` seeds PASS, 0 holes) + `./flow.py sys-sim --all-modes` |
| **Stage 2.4 — Core Precise Traps & `fcsr`** | **[x] Complete** | Integrate `CSR_File`, per-stage exception payloads (`IF/ID/EX/MEM`), single commit/trap point at `MEM`, global `trap_flush_MEM` in `HazardUnit`, real `fcsr` wiring to `FPU`, `instr_valid` for exact `minstret`; extended `tests/asm_rv32.py` for `SYSTEM`/`MISC-MEM` | `sv-doc-gen` stamped + `./flow.py sys-sim --all-modes` (`21/21` PASS: `01..05` + `06_csr_fcsr.S`, `07_priv_traps.S`) + legacy BootROM BIST PASS |
| **Stage 2.5 — Interrupt Controllers & MMIO Fabric** | **[x] Complete** | New `CLINT_AXI` (`mtime`/`mtimecmp`/`msip`) and `PLIC_AXI` (priorities, enables, thresholds, claim/complete → M/S external IRQs); extend `AXI_Interconnect` address map + `DECERR` unmapped responder + `verif/formal/{AXI_Interconnect,PLIC_AXI}/` | `sv-doc-gen` stamped *(PDF rebuild deferred to Stage 2.6 closeout)* + Formal (`sby` `bmc`/`prove`/`cover` PASS) + Clean-Room C++ DV (`CLINT_AXI` & `PLIC_AXI`, `10/10` seeds PASS) + `./flow.py sys-sim --all-modes` (`24/24` PASS incl. `08_clint_plic_irqs.S`) + legacy BootROM BIST PASS |
| **Stage 2.6 — Baseline Peripherals & SoC Closeout** | **[x] Complete** | New `UART_AXI` (TX/RX + IRQ), `GPIO_AXI` (dir/in/out + IRQ + `verif/formal/GPIO_AXI/`), `Timer_AXI` (GP timer/PWM + IRQ), `SPI_AXI` (master TX/RX Modes 0–3 + IRQ); 8-slave `AXI_Interconnect` (+ formal update), wired into `RISCV_SoC_Top`, strictly-once MMIO hold latch (`uc_done_q`) in `RISCV_Core`, rebuilt `docs/RTL_Documentation.pdf`, updated `.agents/CONTEXT.md` | `sv-doc-gen render` + Clean-Room C++ DV (`UART_AXI`, `Timer_AXI`, `SPI_AXI`, 10/10 seeds each, 100% cov) + Formal (`GPIO_AXI`, `AXI_Interconnect`) + `tests/isa/09_mmio_peripherals.S` (`27/27` PASS via `./flow.py sys-sim --all-modes`) + full 13-unit `dv_manager.py regress --all --num-seeds 10` |

---

## Key Architecture Decisions

- **Decision 1 — Full `M`/`S`/`U` Privilege Modes:** Implemented directly in `CSR_File` with `medeleg`/`mideleg` delegation so Step 3 (`Sv32` VM) requires zero CSR refactoring.
- **Decision 2 — Full Phase 2 Interrupt & MMIO Peripheral Suite:** Includes both **CLINT** and **PLIC** plus all four baseline peripherals (**UART**, **GPIO**, **Timer**, **SPI**) and clean `DECERR` (`2'b11`) on unmapped addresses.
- **Decision 3 — Unaligned Load/Store Handling:** Misaligned loads/stores (`LH`/`LW`/`SW`/`FLW`/`FLD` on non-natural boundaries) raise precise **Load/Store Address Misaligned exceptions (causes `4`/`6`)** in EX (matching Rocket Chip and avoiding multi-beat split-access FSM complexity in `L1D_Cache_64`).

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph Pipe["RISCV_Core 5-Stage Pipeline (Single Commit Point at MEM)"]
        IF["IF Stage<br/>• PC Misalign (0)<br/>• Instr Access Fault (1)<br/>• [Step 3: Instr Page Fault (12)]"]
        ID["ID Stage<br/>• Illegal Instr (2)<br/>• ECALL (8/9/11), EBREAK (3)<br/>• SYSTEM / CSR / MRET / SRET / SFENCE.VMA"]
        EX["EX Stage<br/>• CSR ALU (RW/RS/RC)<br/>• Load/Store Misalign (4/6)"]
        MEM["MEM Stage (Commit & Trap Point)<br/>• Load/Store Access Fault (5/7)<br/>• [Step 3: Load/Store Page Fault (13/15)]<br/>• Interrupt Sampling (Timer/SW/Ext)<br/>• Trap Vectoring -> Flush IF/ID/EX"]
        WB["WB Stage<br/>• Non-Faulting Arch Commit<br/>• minstret++ / fflags |= ..."]
        IF --> ID --> EX --> MEM --> WB
    end

    MEM <-->|"Trap / CSR Write / Priv Mode"| CSR["CSR_File<br/>M/S/U Priv • fcsr • mcycle/minstret<br/>mstatus/sstatus • mtvec/stvec<br/>mepc/sepc • mcause/scause • satp"]
    CSR -->|"trap_pc / mret_pc / sret_pc"| IF
    CSR -->|"frm_csr"| EX
    CSR -->|"satp / priv_mode / SUM / MXR"| VM_HOOK["[Step 3: I-TLB / D-TLB / PTW]"]

    subgraph Bus["AXI_Interconnect (Extended Address Map + DECERR)"]
        AXI["AXI_Interconnect<br/>+ DECERR (2'b11) on unmapped"]
        AXI --> ROM["BootROM_AXI<br/>0x0000_0000"]
        AXI --> CLINT["CLINT_AXI<br/>0x0200_0000"]
        AXI --> PLIC["PLIC_AXI<br/>0x0C00_0000"]
        AXI --> UART["UART_AXI<br/>0x1000_0000"]
        AXI --> GPIO["GPIO_AXI<br/>0x1001_0000"]
        AXI --> TIMER["Timer_AXI<br/>0x1002_0000"]
        AXI --> SPI["SPI_AXI<br/>0x1003_0000"]
        AXI --> RAM["MainMem / Future L2<br/>0x8000_0000"]
    end

    UART & GPIO & TIMER & SPI -->|"irq_src[1..N]"| PLIC
    CLINT -->|"mtip, msip, mtime"| CSR
    PLIC -->|"meip, seip"| CSR
```

---

## Staged Implementation Details

### Stage 2.1 — `CSR_File` (`M`/`S`/`U` Privilege + Perf Counters + `fcsr` + `satp`) *(Complete)*

#### [NEW] `rtl/Top_Level/CSR_File.sv`
Implemented RISC-V Privileged v1.12 CSR bank with strict privilege/read-only/counter-enable access validation:

1. **Implemented CSR Map:**
   | Category | CSRs (Addresses) | Key Fields / Behavior |
   | :--- | :--- | :--- |
   | **FP Control (`Zicsr` + `F`/`D`)** | `fflags` (`0x001`), `frm` (`0x002`), `fcsr` (`0x003`) | Replaces `RISCV_Core` stub; accumulates `fpu_fflags_in` on non-trapping FPU commit |
   | **Perf Counters (`Zicntr` + HPM)** | `mcycle`/`h` (`0xB00`/`0xB80`), `minstret`/`h` (`0xB02`/`0xB82`), `mhpmcounter3`/`4` (`0xB03`/`0xB04` + `h`), RO shadows `cycle`/`time`/`instret`/`hpmcounter3-4` (`0xC00`–`0xC84`) | 64-bit counters; RO shadows gated by `mcounteren` (`0x306`) & `scounteren` (`0x106`) |
   | **M-Mode Info & Trap** | `mvendorid`/`marchid`/`mimpid`/`mhartid` (`0xF11`–`0xF14`), `misa` (`0x301` = `0x4014_1128`), `mstatus`/`h` (`0x300`/`0x310`), `medeleg` (`0x302`), `mideleg` (`0x303`), `mie` (`0x304`), `mtvec` (`0x305`), `mscratch` (`0x340`), `mepc` (`0x341`), `mcause` (`0x342`), `mtval` (`0x343`), `mip` (`0x344`) | Direct (`MODE=0`) and Vectored (`MODE=1`) trap dispatch; WARL masking on writable fields |
   | **S-Mode Trap & VM** | `sstatus` (`0x100`), `sie` (`0x104`), `stvec` (`0x105`), `scounteren` (`0x106`), `sscratch` (`0x140`), `sepc` (`0x141`), `scause` (`0x142`), `stval` (`0x143`), `sip` (`0x144`), **`satp`** (`0x180`) | `sstatus`/`sie`/`sip` masked aliases; `satp` holds `{MODE[31], ASID[30:22], PPN[21:0]}` |

2. **Verification (Done):** Verilator lint PASS, `docs/rtl_docs_db/Top_Level/CSR_File.json` stamped `READY`, Clean-Room C++ DV (`verif/Top_Level/CSR_File/`) **10/10 seeds PASS**.

---

### Stage 2.2 — `ControlUnit` `SYSTEM` & `MISC-MEM` Decode + Illegal Instruction Detection

#### [MODIFY] `rtl/Decode/ControlUnit.sv`
- Add decode inputs (`funct3`, `rs1`, `rs2`, `rd`, `funct12`/`instr[31:20]`) and new control outputs:
  - `csr_op_valid`, `csr_cmd[1:0]` (`RW`/`RS`/`RC`), `csr_use_imm`, `csr_we`
  - `sys_ecall`, `sys_ebreak`, `sys_mret`, `sys_sret`, `sys_wfi`, `sys_sfence_vma`, `sys_fence_i`
  - `illegal_instr_ID`
- Decode `opcode == 7'b1110011` (`SYSTEM`):
  - `funct3 != 3'b000` (excluding reserved `funct3 == 3'b100`): CSR instructions (`CSRRW`/`CSRRS`/`CSRRC`/`CSRRWI`/`CSRRSI`/`CSRRCI`) — `regWrite = 1'b1`, `ResultSrc = 3'b101`, `uses_int_rs1 = !funct3[2]`, `csr_we = (funct3[1:0] == 2'b01) || (rs1 != 5'd0)`.
  - `funct3 == 3'b000`:
    - `funct12 == 12'h000 && rs1 == 0 && rd == 0` $\implies$ `ECALL`
    - `funct12 == 12'h001 && rs1 == 0 && rd == 0` $\implies$ `EBREAK`
    - `funct12 == 12'h302 && rs1 == 0 && rd == 0` $\implies$ `MRET`
    - `funct12 == 12'h102 && rs1 == 0 && rd == 0` $\implies$ `SRET`
    - `funct12 == 12'h105 && rs1 == 0 && rd == 0` $\implies$ `WFI`
    - `funct7 == 7'b0001001 && rd == 0` $\implies$ `SFENCE.VMA`
- Decode `opcode == 7'b0001111` (`MISC-MEM`): `FENCE` (`funct3 == 3'b000`, NOP on in-order core) and `FENCE.I` (`funct3 == 3'b001`, pipeline flush + I-cache invalidate).
- Assert `illegal_instr_ID = 1'b1` for any unmatched opcode, invalid `funct3`/`funct7`, reserved `SYSTEM` encoding, or invalid FP encoding.
- **Verification:** Update `docs/rtl_docs_db/Decode/ControlUnit.json` (`sv-doc-gen`), run Clean-Room C++ DV (`verif/Decode/ControlUnit/`, 10 seeds), and verify `RISCV_Core_InOrder_tb` still passes with new ports wired/defaulted.

---

### Stage 2.3 — L1I/L1D Bus Fault Propagation, `FENCE.I` Invalidate & Uncacheable MMIO Bypass

#### [MODIFY] `rtl/Fetch/L1_Instr_cache.sv` & `rtl/Memory/L1D_Cache_64.sv`
- **`L1I_Cache`**:
  - Add `output logic cpu_bus_fault`, `input logic cache_inv_all` (for `FENCE.I`), and `output logic perf_miss_pulse` (for `mhpmcounter3`).
  - Stop tying off `m_axi_rresp`: latch `m_axi_rresp != 2'b00` during refill; on error, suppress `valid[][]` line allocation and assert `cpu_bus_fault` for 1 cycle while releasing `cpu_stall` so IF tags the instruction with Instruction Access Fault (cause `1`).
- **`L1D_Cache_64`**:
  - Add `output logic cpu_bus_fault` and `output logic perf_miss_pulse` (for `mhpmcounter4`).
  - Stop tying off `m_axi_rresp`/`m_axi_bresp`: propagate `rresp != 2'b00` on refill (suppressing line allocation and raising Load/Store Access Fault causes `5`/`7`).
  - **Uncacheable MMIO Bypass:** Accesses to MMIO space (`addr[31] == 1'b0`, e.g., `0x0200_xxxx`–`0x1003_xxxx`) bypass L1D tag/data SRAM allocation and perform single-beat non-allocating AXI4 read/write transactions so peripheral registers (`mtime`, `PLIC`, `UART`, `GPIO`, `Timer`, `SPI`) are never cached or stale; propagate `rresp`/`bresp != 2'b00` directly to `cpu_bus_fault`.
- **Verification:** Update `L1I_Cache.json` and `L1D_Cache_64.json`, update & regress both Clean-Room C++ DV suites (10 seeds each), and run `RISCV_Core_InOrder_tb`.

---

### Stage 2.4 — `RISCV_Core` & `HazardUnit` Precise Exception/Interrupt Pipeline + Real `fcsr`

#### [MODIFY] `rtl/Top_Level/RISCV_Core.sv` & `rtl/Top_Level/HazardUnit.sv`
1. **Per-Stage Exception Payload (`exc_valid`, `exc_cause[3:0]`, `exc_tval[31:0]`, `instr_valid`):**
   - Carry the **earliest** (highest-priority) exception down `IF/ID -> ID/EX -> EX/MEM` (a stage only overwrites `exc_*` if `!prev_exc_valid`):
     - **IF**: `pc_IF[1:0] != 2'b00` $\to$ Cause `0` (`tval = pc_IF`); `l1i_bus_fault` $\to$ Cause `1` (`tval = pc_IF`).
     - **ID**: `illegal_instr_ID` or privilege violation (`MRET` in S/U, `SRET` in U or `TSR=1`, `SFENCE.VMA` in U or `TVM=1`, `WFI` in S/U when `TW=1`) $\to$ Cause `2` (`tval = instr_ID`); `EBREAK` $\to$ Cause `3` (`tval = pc_ID`); `ECALL` $\to$ Cause `8/9/11` based on `priv_mode`.
     - **EX**: Misaligned load/store (`LH`/`LHU`/`SH` `addr[0]!=0`; `LW`/`SW`/`FLW`/`FSW` `addr[1:0]!=0`; `FLD`/`FSD` `addr[2:0]!=0`) $\to$ Cause `4` (Load) or `6` (Store), `tval = alu_result_EX`. Suppress L1D request whenever `exc_valid_EX` is set.
     - **MEM (Single Architectural Commit Point)**:
       - Sample `irq_pending && !l1_stall` ahead of the MEM instruction (saving `pc_MEM` as `mepc`/`sepc` so the interrupted instruction restarts cleanly).
       - Otherwise, if `exc_valid_MEM || l1d_bus_fault`: assert `trap_taken_MEM = 1'b1`.
       - Suppress `RegWrite_MEM`, `fpRegWrite_MEM`, `MemWrite_MEM`, `csr_commit`, and `fpu_fflags_we` on `trap_taken_MEM` so faulting instructions leave **zero** architectural side effects.
2. **Global Trap / System Flush (`HazardUnit.sv`):**
   - Add `trap_flush_MEM` (asserted on `trap_taken_MEM`, `mret_MEM`, `sret_MEM`, `fence_i_MEM`, `sfence_vma_MEM`, or serializing CSR writes to `satp`/`mstatus`/`frm`).
   - Flush `IF/ID`, `ID/EX`, `EX/MEM` and redirect `next_pc_IF` to `trap_target_MEM`.
   - Track `instr_valid` through `WB` so `minstret` counts only real retiring instructions (never stall/flush bubbles).
3. **Wire Real `fcsr` & External IRQ Ports:**
   - Remove the `frm_csr`/`fflags_csr` stub in `RISCV_Core.sv`; connect `FPU.frm_in` to `CSR_File.frm_out` and `CSR_File.fpu_fflags_in` to retiring WB FPU flags.
   - Expose `msip_irq`, `mtip_irq`, `meip_irq`, `seip_irq`, and `mtime_in` inputs on `RISCV_Core` (tied to `0` in `RISCV_SoC_Top` until Stage 2.5).
- **Verification:** Update `RISCV_Core.json` & `HazardUnit.json`; pass `RISCV_Core_InOrder_tb` (zero regressions) + privileged system tests (using the `Step 0_A` Part B RAM `.hex` + `tohost` system-sim harness / `Testbenches/RISCV_Priv_tb.sv`) testing `fcsr` dynamic rounding, `M/S/U` transitions & delegation, misaligned/illegal/access faults, and precise flush semantics. *(Per `Step 0_A` Part B, `ControlUnit` and `HazardUnit` control logic is verified via System Simulation rather than standalone unit TBs.)*

---

### Stage 2.5 — Interrupt Controllers (`CLINT_AXI`, `PLIC_AXI`) & Extended `AXI_Interconnect` MMIO Fabric

#### [NEW] `rtl/Top_Level/CLINT_AXI.sv` (`0x0200_0000`–`0x0200_FFFF`)
- Standard SiFive/RISC-V CLINT register map:
  - `+0x0000`: `msip` (bit 0 drives `msip_irq`)
  - `+0x4000` / `+0x4004`: `mtimecmp` (64-bit)
  - `+0xBFF8` / `+0xBFFC`: `mtime` (64-bit free-running counter; drives `mtip_irq = (mtime >= mtimecmp)` and `mtime_out[63:0]`)

#### [NEW] `rtl/Top_Level/PLIC_AXI.sv` (`0x0C00_0000`–`0x0CFF_FFFF`)
- RISC-V PLIC supporting configurable `NUM_SOURCES` (e.g., 8 external IRQ sources: UART, GPIO, Timer, SPI, + spares) and 2 contexts (Context 0 = Hart 0 M-mode `meip_irq`, Context 1 = Hart 0 S-mode `seip_irq`):
  - `+0x000004..+0x000020`: Source priority registers (`1..NUM_SOURCES`, 3-bit priority `0..7`)
  - `+0x001000`: Interrupt pending bitmap (RO, latched from source inputs until claimed)
  - `+0x002000` / `+0x002080`: Context 0 (M) / Context 1 (S) enable bitmaps
  - `+0x200000` / `+0x201000`: Context 0 / Context 1 priority threshold registers
  - `+0x200004` / `+0x201004`: Context 0 / Context 1 claim (read returns highest-priority pending enabled ID and clears pending) & complete (write re-enables gateway)

#### [MODIFY] `rtl/Top_Level/AXI_Interconnect.sv`
- Extend address decoder to full Phase 2 SoC map + internal **Error Responder** (`rresp`/`bresp = 2'b11` `DECERR` on any unmapped address):
  | Address Range | Slave | Notes |
  | :--- | :--- | :--- |
  | `0x0000_0000`–`0x01FF_FFFF` | `s_bootrom` | BootROM (`BootROM_AXI`) |
  | `0x0200_0000`–`0x0200_FFFF` | `s_clint` | `CLINT_AXI` (Uncacheable MMIO) |
  | `0x0C00_0000`–`0x0CFF_FFFF` | `s_plic` | `PLIC_AXI` (Uncacheable MMIO) |
  | `0x1000_0000`–`0x1000_FFFF` | `s_uart` | `UART_AXI` (Stage 2.6) |
  | `0x1001_0000`–`0x1001_FFFF` | `s_gpio` | `GPIO_AXI` (Stage 2.6) |
  | `0x1002_0000`–`0x1002_FFFF` | `s_timer` | `Timer_AXI` (Stage 2.6) |
  | `0x1003_0000`–`0x1003_FFFF` | `s_spi` | `SPI_AXI` (Stage 2.6) |
  | `0x8000_0000`–`0xFFFF_FFFF` | `s_mainmem` | MainMem / Future L2 (Cacheable) |
  | All other addresses | Internal Error Responder | Returns `DECERR` (`2'b11`) — never deadlocks |
- **Verification:** Document & stamp `CLINT_AXI`, `PLIC_AXI`, and `AXI_Interconnect`; run Clean-Room C++ DV for `CLINT_AXI` and `PLIC_AXI` (10 seeds each); verify CLINT timer/SW interrupts and PLIC external interrupts end-to-end in `RISCV_Priv_tb`.
  - **Formal Verification Note (`verif/formal/`):** Good candidate to pilot SymbiYosys (`sby` + `z3`/`bitwuzla`) on `AXI_Interconnect` (mutual-exclusion / no double-grant, `DECERR` unmapped-address completeness, AXI4 valid/ready stability under stall, no bus deadlock) and `PLIC_AXI` (claim/complete & highest-priority arbitration invariants).

---

### Stage 2.6 — Baseline MMIO Peripherals (`UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI`) & SoC Closeout

#### [NEW] `rtl/Top_Level/UART_AXI.sv` (`0x1000_0000`)
- Full-duplex 8N1 UART with TX/RX FIFOs (or single-entry buffers + ready/valid status), programmable baud divider, TX/RX interrupt enable & `uart_irq` output to PLIC, plus simulation console output (`ifndef SYNTHESIS`: `$write("%c", wdata[7:0])`).

#### [NEW] `rtl/Top_Level/GPIO_AXI.sv` (`0x1001_0000`)
- 32-bit General-Purpose I/O controller: `DATA_IN` (`+0x00`), `DATA_OUT` (`+0x04`), `DIR` (`+0x08`, `1`=output), `IRQ_EN` (`+0x0C`), `IRQ_RISE`/`IRQ_FALL` edge detect & `IRQ_STATUS` (W1C) driving `gpio_irq` to PLIC.

#### [NEW] `rtl/Top_Level/Timer_AXI.sv` (`0x1002_0000`)
- General-purpose 32-bit timer/PWM peripheral: `CTRL` (`+0x00`: enable, auto-reload, IRQ enable), `PRESCALER` (`+0x04`), `COUNT` (`+0x08`), `COMPARE` (`+0x0C`), `STATUS` (`+0x10`, W1C match flag) driving `timer_irq` to PLIC and `pwm_out`.

#### [NEW] `rtl/Top_Level/SPI_AXI.sv` (`0x1003_0000`)
- SPI Master controller (Modes 0–3, programmable `CLKDIV`, chip-select `CS`, 8-bit TX/RX shift register, `STATUS` busy/tx_empty/rx_valid, `IRQ_EN`) driving `spi_sclk`, `spi_mosi`, `spi_miso`, `spi_cs_n`, and `spi_irq` to PLIC.

#### [MODIFY] `rtl/Top_Level/RISCV_SoC_Top.sv`
- Instantiate and wire `CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, and `SPI_AXI` onto `AXI_Interconnect`, expose external peripheral I/O pins cleanly on `RISCV_SoC_Top`, and connect `CLINT`/`PLIC` interrupt lines into `RISCV_Core`.

#### Phase 2 Closeout Verification & Signoff
1. **Documentation:** `sv_doc_manager.py sync --modified`, `check --stamp` for all new/modified modules, and rebuild unified PDF (`sv_doc_manager.py render` — deferred from Stages 2.1–2.5 to Stage 2.6 closeout).
2. **Unit Clean-Room DV (10 seeds each):** `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI` + full regression (`dv_manager.py regress --all --num-seeds 10`).
3. **End-to-End SoC Testbench (`RISCV_Priv_tb.sv` + `RISCV_Core_InOrder_tb.sv`):** Verify all RV32IMFD BIST tests, `fcsr` dynamic rounding, `M/S/U` delegation & traps, CLINT timer/SW IRQs, PLIC-routed UART/GPIO/Timer/SPI external IRQs, unmapped `DECERR` access fault, and quantitative CPI printed over `UART_AXI`.
4. **Physical Timing Check (LibreLane — run locally by user):**
   ```bash
   ./flow.py librelane rtl/Top_Level/CSR_File.sv -m CSR_File --test --mid-pnr --tt-only --clock clk --clock-period 10.0
   ./flow.py librelane rtl/Top_Level/RISCV_SoC_Top.sv -m RISCV_SoC_Top --test --mid-pnr --synth-strategy "DELAY 4" --booth --tt-only --sky130-sram --clock clk --clock-period 10.0
   ```
5. **Formal Verification Track (`verif/formal/`, Optional Pilot / Deferred):** When ready to spin up `verif/formal/` (`sby` + `z3`/`bitwuzla`, installed via `setup.sh`), prioritize formal properties for:
   - `ControlUnit`: exhaustive proof that illegal/reserved opcodes never assert `regWrite`, `memWrite`, `fpRegWrite`, or `csr_we`.
   - `CSR_File` & Trap Commit: no faulting instruction commits architectural state; `mret`/`sret` never escalate privilege; illegal CSR writes leave state unchanged.
   - `AXI_Interconnect`: no double-grant, AXI4 handshake stability, `DECERR` (`2'b11`) on all unmapped addresses, and bounded liveness (no deadlock).
6. **Context Maintenance:** Update `.agents/CONTEXT.md` and `readme.md` Phase 2 checkboxes.
