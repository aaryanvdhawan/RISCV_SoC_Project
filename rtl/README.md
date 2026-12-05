# RTL Source (`rtl/`)

SystemVerilog sources for the single-core privileged `RV32IMFD` 5-stage in-order SoC. Return to the [main README](../readme.md).

Per-module ports, parameters, FSMs, and hierarchy are documented in [`docs/rtl_docs_db/`](../docs/README.md) and [`docs/RTL_Documentation.pdf`](../docs/RTL_Documentation.pdf).

## Subsystems

| Directory | Modules | Notes |
| --- | --- | --- |
| [`Top_Level/`](Top_Level) | `RISCV_SoC_Top`, `RISCV_Core`, `CSR_File`, `HazardUnit`, `AXI_Interconnect`, `axi4_if`, `BootROM`, `CLINT_AXI`, `PLIC_AXI`, `UART_AXI`, `GPIO_AXI`, `Timer_AXI`, `SPI_AXI` | SoC integration, privilege/CSR/traps, AXI4 fabric, MMIO peripherals |
| [`Fetch/`](Fetch) | `L1_Instr_cache.sv` (`L1I_Cache`) | 1 KB 2-way I-cache, lookahead SRAM, `FENCE.I` invalidation |
| [`Decode/`](Decode) | `ControlUnit`, `ALUControl`, `RegFile`, `FP_RegFile`, `SignExtend` | Instruction decode incl. `SYSTEM`/`MISC-MEM` and illegal-instruction detection |
| [`Execute/`](Execute) | `ALU`, `RV32M` + `SRT_Radix4_Divider`, `FPU` (`ACU_Core`, `FMA_Core`, `DIV_SQRT_Core`, `FPU_Rounding_Unit`, `LZC_64`), `fp_pkg` | Integer, M-extension and IEEE-754 single/double units |
| [`Memory/`](Memory) | `L1D_Cache_64`, `sram_macros_behav.sv` | 4 KB 4-way 64-bit write-back D-cache with victim buffer; behavioral SRAM models |
| [`Other/`](Other) | `Dummy_AXI_RAM` | Simulation-only external main memory |

## Key Architecture Facts

- **Core**: `M`/`S`/`U` privilege, full integer/FP forwarding, load-use and multi-cycle stalls, single-commit-point precise traps at MEM, uncacheable MMIO bypass.
- **Caches**: Both L1s satisfy zero-synonym VIPT geometry (way size ≤ 4 KB page).
- **Bus & address map** (`AXI_Interconnect`, 2 masters × 8 slaves, `DECERR` responder for unmapped accesses):

  | Base | Slave |
  | --- | --- |
  | `0x0000_xxxx` | `BootROM_AXI` (RO) |
  | `0x0200_xxxx` | `CLINT_AXI` |
  | `0x0C00_xxxx` | `PLIC_AXI` |
  | `0x1000_xxxx` | `UART_AXI` (PLIC ID 1) |
  | `0x1001_xxxx` | `GPIO_AXI` (PLIC ID 2) |
  | `0x1002_xxxx` | `Timer_AXI` (PLIC ID 3) |
  | `0x1003_xxxx` | `SPI_AXI` (PLIC ID 4) |
  | `0x8000_xxxx` | External main memory / `Dummy_AXI_RAM` |

## Conventions

- Keep synchronous resets on control/valid/dirty/PLRU state only, never on bulk tag/data arrays.
- Behavioral SRAMs (`Memory/sram_macros_behav.sv`) are used for simulation, linting and docs; the Sky130 OpenRAM wrappers live in [`OpenRAM/wrappers/`](../OpenRAM/README.md) and are swapped in by `run_librelane.py --sky130-sram`.
- After editing RTL, sync docs (`sv_doc_manager.py sync --modified`) and regenerate `.vscode/rtl.f` with `./flow.py pathfinder`. See [`scripts/`](../scripts/README.md) and [`.agents/`](../.agents/README.md).

## Core Block Diagram (`RISCV_Core`)

```mermaid
flowchart TD
    subgraph CORE["RISCV_Core — 5-Stage In-Order RV32IMFD Pipeline"]
        direction TB

        %% 1. FETCH
        subgraph IF["1. IF — Instruction Fetch"]
            direction TB
            PC["PC Mux (PC+4 / Branch / Trap / xRET)"]
            L1I["L1I_Cache (1 KB 2-way, Lookahead, FENCE.I)"]
            L1I_SRAM["sram_sp_32x128 (2x Data SRAM)"]
            PC --> L1I
            L1I <--> L1I_SRAM
        end

        IFID["IF / ID Pipeline Register"]
        L1I --> IFID

        %% 2. DECODE
        subgraph ID["2. ID — Instruction Decode & Register Read"]
            direction TB
            subgraph DEC["Decode & Immediate"]
                direction LR
                CU["ControlUnit"]
                ALUC["ALUControl"]
                SE["SignExtend"]
                CU --> ALUC
            end
            subgraph REGS["Register Files"]
                direction LR
                RF["RegFile (32x32b INT)"]
                FPRF["FP_RegFile (32x64b FP)"]
            end
        end

        IFID --> CU
        IFID --> SE
        IFID --> RF
        IFID --> FPRF

        IDEX["ID / EX Pipeline Register"]
        ALUC --> IDEX
        SE --> IDEX
        RF --> IDEX
        FPRF --> IDEX

        %% 3. EXECUTE
        subgraph EX["3. EX — Execute"]
            direction TB
            FWD["Forwarding Muxes (INT & FP)"]

            subgraph INT_EX["Integer & Branch"]
                direction LR
                ALU["ALU (32-bit INT)"]
                BR["Branch / Jump Target"]
            end

            subgraph M_EX["RV32M"]
                direction TB
                RV32M["RV32M (2c Pipelined 33x33 Mul)"]
                SRT["SRT_Radix4_Divider (19c Div)"]
                RV32M <--> SRT
            end

            subgraph FPU_EX["FPU (IEEE-754 Single / Double)"]
                direction TB
                FPU_TOP["FPU Dispatch & Latch"]
                subgraph FPU_CORES["FP Execution Cores"]
                    direction LR
                    ACU["ACU_Core"]
                    FMA["FMA_Core"]
                    DIVSQ["DIV_SQRT_Core"]
                end
                subgraph FPU_POST["Normalize & Round"]
                    direction LR
                    LZC["LZC_64"]
                    RND["FPU_Rounding_Unit"]
                end
                FPU_TOP --> ACU
                FPU_TOP --> FMA
                FPU_TOP --> DIVSQ
                ACU --> LZC
                FMA --> LZC
                DIVSQ --> LZC
                LZC --> RND
            end

            FWD --> ALU
            FWD --> BR
            FWD --> RV32M
            FWD --> FPU_TOP
        end

        IDEX --> FWD

        EXMEM["EX / MEM Pipeline Register"]
        ALU --> EXMEM
        RV32M --> EXMEM
        RND --> EXMEM
        BR -.->|Branch / Jump PC| PC

        %% 4. MEMORY & COMMIT
        subgraph MEM["4. MEM — Memory Access & Single Commit Point"]
            direction TB
            subgraph DCACHE["Data Cache"]
                direction TB
                L1D["L1D_Cache_64 (4 KB 4-way WB + Victim Buffer + MMIO Bypass)"]
                L1D_DATA["sram_sp_64x128_wm (4x Data SRAM)"]
                L1D_TAG["sram_sp_88x64_wm4 (Tag SRAM)"]
                L1D <--> L1D_DATA
                L1D <--> L1D_TAG
            end
            CSR["CSR_File (M/S/U, Traps, fcsr/frm/fflags, satp, Counters)"]
        end

        EXMEM --> L1D
        EXMEM --> CSR
        RND -.->|fflags| CSR
        CSR -.->|Trap / xRET PC| PC

        MEMWB["MEM / WB Pipeline Register"]
        L1D --> MEMWB
        CSR --> MEMWB

        %% 5. WRITEBACK
        subgraph WB["5. WB — Writeback"]
            direction TB
            WBMUX["WB Mux (ALU / RV32M / FPU / Load / CSR / PC+4)"]
        end

        MEMWB --> WBMUX
        WBMUX -.->|INT WB| RF
        WBMUX -.->|FP WB| FPRF

        EXMEM -.->|MEM Forward| FWD
        MEMWB -.->|WB Forward| FWD
    end

    %% SIDE BLOCK 1: HAZARD CONTROL
    subgraph CTRL["Pipeline Control"]
        direction TB
        HZ["HazardUnit (Load-Use / Multi-Cycle Stalls, Flushes, Forward Select)"]
    end

    HZ -.->|Stall / Flush| IFID
    HZ -.->|Stall / Flush| IDEX
    HZ -.->|Forward Select| FWD

    %% SIDE BLOCK 2: AXI4 BUS & SOC PERIPHERALS
    subgraph SOC["RISCV_SoC_Top — AXI4 Fabric, Memory & Peripherals"]
        direction TB
        XBAR["AXI_Interconnect (2M x 8S Crossbar + DECERR, via axi4_if)"]

        subgraph MEM_SLV["Memory Slaves"]
            direction TB
            BROM["BootROM_AXI (0x0000_xxxx, RO)"]
            DRAM["Dummy_AXI_RAM (0x8000_xxxx, Ext MainMem)"]
        end

        subgraph IRQ_SLV["Interrupt Controllers"]
            direction TB
            CLINT["CLINT_AXI (0x0200_xxxx — msip, mtime)"]
            PLIC["PLIC_AXI (0x0C00_xxxx — Ext IRQs 1..4)"]
        end

        subgraph IO_SLV["MMIO Peripherals"]
            direction TB
            UART["UART_AXI (0x1000_xxxx, IRQ 1)"]
            GPIO["GPIO_AXI (0x1001_xxxx, IRQ 2)"]
            TIMER["Timer_AXI (0x1002_xxxx, IRQ 3)"]
            SPI["SPI_AXI (0x1003_xxxx, IRQ 4)"]
        end

        XBAR <--> BROM
        XBAR <--> DRAM
        XBAR <--> CLINT
        XBAR <--> PLIC
        XBAR <--> UART
        XBAR <--> GPIO
        XBAR <--> TIMER
        XBAR <--> SPI

        UART -.-> PLIC
        GPIO -.-> PLIC
        TIMER -.-> PLIC
        SPI -.-> PLIC
    end

    L1I <-->|axi4_if 32-bit RO| XBAR
    L1D <-->|axi4_if 64-bit RW| XBAR
    CLINT -.->|MTI / MSI| CSR
    PLIC -.->|MEI / SEI| CSR
```
