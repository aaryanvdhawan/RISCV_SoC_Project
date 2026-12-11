# RISC-V SoC Project

This repository contains the design and implementation of a Sky130-targeted RISC-V System on Chip (SoC) progressing toward:

- **Coherent Multi-Core CPU** (`NUM_CORES = 2..4`, 2-wide OoO, 2-way SMT `RV32IMAFD` + Best-Effort HTM) with **Core-Private L2** and **Scalable Shared L3 Directory Cache**
- **Sky130-Synthesizable Memory & I/O**: HyperRAM/Octal PSRAM main memory controller, 10/100 RMII Ethernet MAC, USB 2.0 ULPI Host Controller (HIDs), and APB peripheral suite
- **On-Die Hybrid GPU** attached to Shared L3 (fixed-function 2D blitter/compositor + Parallel RGB/DPI scanout + compact 4-lane SIMD/SIMT micro-shader)
- **No-FPGA Verilator Emulation**: C++ pin-level wrappers (SDL2 display/HID, Linux TAP/TUN, PTY, `--savable` checkpoints) targeting bare-metal GUI → `xv6` SMP → Full Linux

## DISCLAIMER

This project is/was being developed using Google Gemini IE Generative AI. I am using it to develop my skills and understanding of proper practices, and quite frankly, using this as a living documentary on how AI is getting better at low-level digital logic design and verification. ***IT IS EXTREMELY IMPORTANT*** that anyone who uses generative AI for anything understands that AI is not a replacement, but a tool. This tool is here to stay so I've elected to get better at using it.

***I DO NOT CONDONE THE USE OF AI*** for things like creative work (art, graphics, music, video). AI has serious impacts on society as it has shown to raise energy prices, water bills, and air quality. In my usage of local AI models, I've found that they run out of context extremely quickly, hence I'm using a cloud-based one. I'd prefer local, but just don't have the capabilities yet.

---

## Status Snapshot

*Checkpoint: December 10, 2026* — Phases 0–3 complete; Phases 4–8 roadmap & workplans finalized (Phase 4 2-Wide OoO next).

- **RTL**: single-core privileged `RV32IMFD` 5-stage SoC (`M`/`S`/`U` modes, precise traps, `Sv32` split I/D-TLB + hardware `Sv32_PTW`, zero-synonym VIPT `L1I`/`L1D`, 16 KB unified PIPT `L2_Cache` with OBL prefetcher, AXI4 interconnect, `CLINT`/`PLIC`/`UART`/`GPIO`/`Timer`/`SPI`, `BootROM` self-test).
- **Docs**: 42/42 RTL units documented and compiled into `docs/RTL_Documentation.pdf`.
- **Verification**: 16 units pass 10-seed black-box C++ DV, 3 proven formally (`sby`), 33/33 system-sim runs pass (`01`–`11_sv32_vm`).
- **Physical**: Sky130 `100 MHz` baseline for `FPU` (`105.8 MHz`), `ALU`, `RV32M`, `L1I_Cache`, `L1D_Cache_64`, `TLB`, `Sv32_PTW`, `L2_Cache` (`135.6 MHz`), and 16-macro `RISCV_SoC_Top` (`11.20 mm²`) with OpenRAM macros.
- **Planned**: 2-wide OoO (Phase 4), 2-way SMT (Phase 5), Dual/Quad-Core + Private L2/Shared L3 + `RV32A`/HTM + HyperRAM/RMII/ULPI (Phase 6), On-Die Hybrid GPU (Phase 7), and No-FPGA Verilator OS/GUI Emulation (Phase 8).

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
| 3 | Unified PIPT `L2_Cache` and `Sv32` VIPT virtual memory (TLBs + hardware PTW) | Complete |
| 4 | 2-wide Out-of-Order execution, BTB/Gshare/RAS, non-blocking L1D MSHRs, leaf macro hardening | Planned |
| 5 | 2-way Simultaneous Multithreading (SMT) + hardened 2-hart `RISCV_Core_Tile` | Planned |
| 6 | Dual/Quad-Core, Private L2 + Scalable Shared L3, `RV32A` → Best-Effort HTM, HyperRAM, RMII Ethernet, ULPI USB | Planned |
| 7 | On-Die Hybrid GPU on Shared L3 (2D blitter/DPI scanout + 4-lane SIMD/SIMT micro-shader) | Planned |
| 8 | No-FPGA Verilator Emulation Ladder (Bare-Metal GUI → `xv6` SMP → Full Linux + Checkpointing) | Planned |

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
