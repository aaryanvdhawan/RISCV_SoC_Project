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
