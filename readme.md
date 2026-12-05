# RISC-V SoC Project

This repository contains the design and implementation of a RISC-V System on Chip (SoC) with the following specifications:

- **Dual Core CPU** with a shared L2 Cache (`RV32IMFD` 5-stage pipelined architecture)
- **USB Controller** for USB interface
- **System Memory** for storage and data transfer (L1I Cache, 64-bit Write-Back L1D Cache, AXI4 Interconnect, BootROM)
- **Small GPU** for graphical operations (details to be specified)

## DISCLAIMER

This project is/was being developed using Google Gemini IE Generative AI. I am using it to develop my skills and understanding of proper practices, and quite frankly, using this as a living documentary on how AI is getting better at low-level digital logic design and verification. ***IT IS EXTREMELY IMPORTANT*** that anyone who uses generative AI for anything understands that AI is not a replacement, but a tool. This tool is here to stay so I've elected to get better at using it.

***I DO NOT CONDONE THE USE OF AI*** for things like creative work (art, graphics, music, video). AI has serious impacts on society as it has shown to raise energy prices, water bills, and air quality. In my usage of local AI models, I've found that they run out of context extremely quickly, hence I'm using a cloud-based one. I'd prefer local, but just don't have the capabilities yet.

---

## Status Snapshot

*Checkpoint: December 5, 2026* — Phases 0–2 complete; Phase 3 (`L2_Cache` + `Sv32`) next.

- **RTL**: single-core privileged `RV32IMFD` 5-stage SoC (`M`/`S`/`U` modes, precise traps, L1I/L1D, AXI4 interconnect, CLINT/PLIC/UART/GPIO/Timer/SPI, BootROM self-test).
- **Docs**: 37/37 RTL units documented.
- **Verification**: 13 units pass 10-seed black-box C++ DV, 3 proven formally, 27/27 system-sim runs pass.
- **Physical**: Sky130 baseline at 100 MHz for `FPU`, `ALU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `RISCV_SoC_Top` with OpenRAM macros.
- **Planned**: L2 + `Sv32`, out-of-order/superscalar, dual-core, USB, GPU.

## Repository Map

| Folder / File | What's inside | Details |
| --- | --- | --- |
| [`rtl/`](rtl) | SystemVerilog sources by subsystem (Top_Level, Fetch, Decode, Execute, Memory, Other) | [rtl/README.md](rtl/README.md) |
| [`docs/`](docs) | RTL documentation database, compiled PDF, course material | [docs/README.md](docs/README.md) |
| [`verif/`](verif) | Black-box Verilator C++ DV, SymbiYosys formal, system simulation, coverage | [verif/README.md](verif/README.md), [formal](verif/formal/README.md) |
| [`tests/`](tests) | RISC-V assembly test programs and assembler | [tests/README.md](tests/README.md) |
| [`Testbenches/`](Testbenches) | Legacy standalone SystemVerilog testbenches | [Testbenches/README.md](Testbenches/README.md) |
| [`LibreLane/`](LibreLane) | Sky130 RTL-to-GDSII runs and PPA baseline | [LibreLane/README.md](LibreLane/README.md) |
| [`OpenRAM/`](OpenRAM) | SRAM macro configs, wrappers, generated macros | [OpenRAM/README.md](OpenRAM/README.md) |
| [`scripts/`](scripts) | `flow.py` backends, toolchain setup, VS Code tooling | [scripts/README.md](scripts/README.md) |
| [`.agents/`](.agents) | Agent skills (`sv-doc-gen`, `verilator-dv`) and live engineering context | [.agents/README.md](.agents/README.md) |
| [`flow.py`](flow.py), [`setup.sh`](setup.sh), [`env.sh`](env.sh), [`sram_config.py`](sram_config.py) | Unified CLI, toolchain installer, environment, example SRAM config | [scripts/README.md](scripts/README.md) |

## Roadmap

| Phase | Goal | State |
| --- | --- | --- |
| 0 | Single-core stabilization, OpenRAM SRAMs | Complete |
| 1 | PPA optimization (`FPU`, `RV32M`, L1 caches) and Sky130 characterization | Complete |
| 2 | Privileged architecture, interrupts, error handling, MMIO peripherals | Complete |
| 3 | Unified L2 cache and `Sv32` virtual memory | Planned |
| 4 | Out-of-order execution, branch prediction, superscalar | Planned |
| 5 | Dual-core, multithreading, USB, GPU, full-SoC physical design | Planned |

Full checklists: [docs/ROADMAP.md](docs/ROADMAP.md).

## Quick Start

```bash
./setup.sh                          # install Verilator, LibreLane, OpenRAM, Sky130 PDK (Debian/Ubuntu/WSL2)
source ./env.sh                     # load environment in a new shell
./flow.py verilator lint            # lint the RTL
./flow.py verilator RV32M           # run a unit DV testbench
./flow.py sys-sim --all-modes       # system simulation of tests/isa programs
./flow.py sby                       # formal verification
./flow.py rtl/Execute/ALU.sv --test --synth --no-clock   # LibreLane synthesis
```

Toolchain details and every `flow.py` subcommand: [scripts/README.md](scripts/README.md).

## Tools

Verilator, SymbiYosys (`sby` + `z3`), LibreLane (Yosys/OpenROAD, Sky130), OpenRAM, and Google Gemini / Antigravity skills for documentation and DV automation.
