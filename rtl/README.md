# RTL Source (`rtl/`)

SystemVerilog sources for the **4-wide, 10-stage Out-of-Order** privileged `RV32IMFD` + `Sv32` SoC. Return to the [main README](../readme.md).

Per-module ports, parameters, FSMs, and hierarchy are documented in [`docs/rtl_docs_db/`](../docs/README.md) and [`docs/RTL_Documentation.pdf`](../docs/RTL_Documentation.pdf).

## Subsystems

| Directory | Modules | Notes |
| --- | --- | --- |
| [`Top_Level/`](Top_Level) | `RISCV_SoC_Top`, `RISCV_Core`, `CSR_File`, `AXI_Interconnect`, `axi4_if`, `BootROM`, `CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI` | 4-wide OoO core integration, `M`/`S`/`U` privilege/traps, 3M×8S AXI4 fabric w/ 2-bit `arid`/`rid`, MMIO peripherals |
| [`Fetch/`](Fetch) | `BranchPredictor`, `L1_Instr_cache.sv` (`L1I_Cache`), `FetchBuffer` | 128e 2-way BTB (`sram_sp_112x64_wm2`) + 1024e Gshare + 8e RAS (4 ckpts), 4 KB 128-bit VIPT I-cache, 16-entry 4-wide fetch queue |
| [`Decode/`](Decode) | `ControlUnit`, `ALUControl`, `SignExtend` | 4-wide instruction decode incl. `RV32IMFD`, `SYSTEM`/`MISC-MEM`, and illegal-instruction detection |
| [`Rename/`](Rename) | `RenameUnit` | 4-wide speculative/architectural RAT (80 INT / 64 FP PRFs), 6-pair intra-bundle RAW/WAW bypass, 4 branch checkpoints |
| [`Issue/`](Issue) | `IssueQueue` | Parameterized non-compacting age-matrix IQ (`u_iq_int` 20e/4D/5I, `u_iq_fp` 16e/2D/2I, `u_iq_mem` 12e/2D/1I), registered wakeup, parallel home-port select |
| [`Execute/`](Execute) | `INT_ExecCluster`, `FP_ExecCluster`, `PRF_INT`, `PRF_FP`, `ALU`, `RV32M`, `SRT_Radix4_Divider`, `ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `FPU_Rounding_Unit`, `LZC_64`, `FPU`, `fp_pkg` | `5× ALU + 4× RV32M`, `3× ACU + 2× FMA + 2× DIV_SQRT`, `80×32` (`16R/10W`) INT PRF & `64×64` (`6R/3W`) FP PRF |
| [`Memory/`](Memory) | `LSQ`, `L1D_Cache_64`, `L2_Cache`, `TLB`, `Sv32_PTW`, `sram_macros_behav.sv` | 16-entry split `LSQ` (8 LQ / 8 SQ), 4 KB 4-way 4-MSHR non-blocking VIPT `L1D_Cache_64`, 16 KB 4-way PIPT `L2_Cache` w/ OBL prefetcher, split 16e `TLB`, 2-level `Sv32_PTW` |
| [`Commit/`](Commit) | `ROB` | 64-entry 9-WB Reorder Buffer, 4-wide in-order commit, 1-cycle branch rollback, head-serialized CSR/MMIO/traps, 4-wide RVFI commit port |
| [`Other/`](Other) | `Dummy_AXI_RAM` | Simulation-only external main memory |

## Key Architecture Facts

- **Core (`RISCV_Core`)**: 4-wide, 10-stage Out-of-Order pipeline (`IF1 → IF2 → ID → RN → DISP → ISS → RR → EX → WB → CM`) with `M`/`S`/`U` privilege, 4 speculative branch checkpoints, head-serialized precise traps/CSRs/MMIO, and 4-wide `` `ifdef SIMULATION `` RVFI commit port.
- **Caches & VM**: Zero-synonym VIPT L1s (`L1I` 2 KB/way, `L1D` 1 KB/way ≤ 4 KB page), 4-entry non-blocking L1D MSHRs, 16 KB unified PIPT `L2_Cache` (outside `RISCV_Core`, ready for multi-core sharing), split 16-entry `TLB` + hardware `Sv32_PTW`.
- **Bus & address map** (`AXI_Interconnect`, 3 masters [`L1D` 64b w/ 2b `arid`/`rid` > `PTW` 32b > `L1I` 32b] × 8 slaves, `DECERR` responder for unmapped accesses):

  | Base | Slave |
  | --- | --- |
  | `0x0000_xxxx` | `BootROM_AXI` (RO) |
  | `0x0200_xxxx` | `CLINT_AXI` |
  | `0x0C00_xxxx` | `PLIC_AXI` |
  | `0x1000_xxxx` | `UART_AXI` (PLIC ID 1) |
  | `0x1001_xxxx` | `GPIO_AXI` (PLIC ID 2) |
  | `0x1002_xxxx` | `Timer_AXI` (PLIC ID 3) |
  | `0x1003_xxxx` | `SPI_AXI` (PLIC ID 4) |
  | `0x8000_xxxx` | 64-bit `L2_Cache` → External main memory / `Dummy_AXI_RAM` |

## Conventions

- **Mandatory Synchronous Resets**: Every `always_ff` block across all of `rtl/` MUST use a synchronous active-high reset (`always_ff @(posedge clk)` with `if (reset) ...`). Keep resets on control/valid/dirty/PLRU state only, never on bulk tag/data arrays.
- Behavioral SRAMs (`Memory/sram_macros_behav.sv`) are used for simulation, linting and docs; the Sky130 OpenRAM wrappers live in [`OpenRAM/wrappers/`](../OpenRAM/README.md) and are swapped in by `run_librelane.py --sky130-sram`.
- After editing RTL, sync docs (`sv_doc_manager.py sync --modified`) and regenerate `.vscode/rtl.f` with `./flow.py pathfinder`. See [`scripts/`](../scripts/README.md) and [`.agents/`](../.agents/README.md).

## Core Block Diagram (`RISCV_Core`)

```mermaid
flowchart TD
    subgraph CORE["RISCV_Core — 4-Wide, 10-Stage Out-of-Order RV32IMFD + Sv32 Pipeline"]
        direction TB

        subgraph FE["1–2. IF1 / IF2 — Fetch & Prediction"]
            direction LR
            BP["BranchPredictor (128e BTB SRAM + 1024e Gshare + 8e RAS, 4 ckpts)"]
            ITLB["u_itlb (16e Sv32)"]
            L1I["L1I_Cache (4 KB 128-bit VIPT, 4x 64x128 SRAM)"]
            FB["FetchBuffer (16-entry, 4-wide)"]
            BP --> L1I
            ITLB --> L1I
            L1I --> FB
        end

        subgraph DEC_RN["3–5. ID / RN / DISP — 4-Wide Decode, Rename & Dispatch"]
            direction LR
            DEC["4x Decode (ControlUnit + ALUControl + SignExtend)"]
            RN["RenameUnit (4-wide RAT, 80 INT / 64 FP PRFs, 4 ckpts)"]
            ROB["ROB (64-entry, 9-WB, 4-wide In-Order Commit + RVFI)"]
            DEC --> RN --> ROB
        end

        FB --> DEC

        subgraph ISS_RR["6–7. ISS / RR — Distributed Issue & Physical Register Read"]
            direction LR
            IQI["u_iq_int (20e, 4D/5I)"]
            IQF["u_iq_fp (16e, 2D/2I)"]
            IQM["u_iq_mem (12e, 2D/1I)"]
            PRFI["PRF_INT (80x32b, 16R/10W)"]
            PRFF["PRF_FP (64x64b, 6R/3W)"]
            IQI --> PRFI
            IQF --> PRFF
            IQM --> PRFI
        end

        RN --> IQI
        RN --> IQF
        RN --> IQM

        subgraph EX_WB["8–9. EX / WB — Parallel Execution Clusters & Memory"]
            direction LR
            INTC["INT_ExecCluster (5x ALU + 4x RV32M)"]
            FPC["FP_ExecCluster (3x ACU + 2x FMA + 2x DIV_SQRT)"]
            LSQ["LSQ (8 LQ / 8 SQ, Forwarding & Replay) + u_dtlb"]
            L1D["L1D_Cache_64 (4 KB 4-way VIPT, 4 MSHRs, Victim Buffer)"]
            PTW["Sv32_PTW (Shared 2-level Hardware Page Walker)"]
            LSQ <--> L1D
            LSQ <--> PTW
        end

        PRFI --> INTC
        PRFI --> LSQ
        PRFF --> FPC
        PRFF --> LSQ
        INTC -.->|CDB WB| PRFI
        FPC -.->|CDB WB| PRFF
        LSQ -.->|Load WB| PRFI
        LSQ -.->|Load WB| PRFF
        INTC -.->|9-Port ROB WB| ROB
        FPC -.->|9-Port ROB WB| ROB
        LSQ -.->|9-Port ROB WB| ROB

        subgraph CM["10. CM — Commit & Privileged State"]
            direction LR
            CSR["CSR_File (M/S/U, Traps, fcsr, satp, minstret +0..+4)"]
        end

        ROB <--> CSR
        ROB -.->|Branch / Trap Redirect| BP
    end

    subgraph SOC["RISCV_SoC_Top — AXI4 Fabric, Unified L2 & Peripherals"]
        direction TB
        XBAR["AXI_Interconnect (3M x 8S Crossbar + 2-bit ARID/RID + DECERR)"]
        L2["L2_Cache (16 KB 4-way PIPT, 9 OpenRAM Macros, OBL Prefetcher)"]
        PERIPH["BootROM | CLINT | PLIC | UART | GPIO | Timer | SPI"]
        XBAR <--> L2
        XBAR <--> PERIPH
    end

    L1I <-->|32b RO| XBAR
    PTW <-->|32b RO| XBAR
    L1D <-->|64b RW + 2b ID| XBAR
    PERIPH -.->|IRQs| CSR
```
