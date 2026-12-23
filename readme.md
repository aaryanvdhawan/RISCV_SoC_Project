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

*Checkpoint: December 15, 2026* — **Phase 4 (4-Wide, 10-Stage Out-of-Order Core) functionally complete + leaf RTL `100 MHz` timing closure complete** (`OutOfOrderCore` ready to merge to `main`; remaining Tier 2 macro hardening, core floorplan & Phase 4.5 IPC/area optimizations move to `ipc_opt`).

- **RTL**: 4-wide, 10-stage Out-of-Order privileged `RV32IMFD` + `Sv32` SoC (`BranchPredictor` BTB/Gshare/RAS, 4 KB 128-bit VIPT `L1I_Cache`, 16-entry `FetchBuffer`, 4-wide `RenameUnit` w/ 4 branch checkpoints, 64-entry 9-WB `ROB`, 3× `IssueQueue`, `PRF_INT` `80×32` / `PRF_FP` `64×64`, `INT_ExecCluster` `5× ALU + 4× RV32M`, `FP_ExecCluster` `3× ACU + 2× FMA + 2× DIV_SQRT`, 16-entry split `LSQ` w/ store-to-load forwarding & disambiguation replay, 4-MSHR non-blocking `L1D_Cache_64`, `Sv32` split I/D-TLB + `Sv32_PTW`, 16 KB unified PIPT `L2_Cache` w/ OBL prefetcher, AXI4 interconnect, `CLINT`/`PLIC`/`UART`/`GPIO`/`Timer`/`SPI`, `BootROM` self-test, and SoC-wide synchronous resets).
- **Performance (Verified vs. Phase 3 In-Order `main`)**: **`1.83×`** speedup on `10_l2_cache_amat.S` (`45,443`c → `24,883`c), **`3.23×`** speedup on 5-seed random `RV32IMFD` (`0.205` → `0.672` IPC), and **`1.71` IPC** on `12_ooo_hazards.S` ALU ILP kernel.
- **Verification (4-Tier Stack)**: **13** SymbiYosys formal suites PASS (`sby` + `z3`/`bitwuzla`), **36/36** ISA + **10/10** random `RV32IMFD` (~51.2k retired insns, 0 divergences) lockstep RVFI co-sim PASS, **13** black-box 10-seed C++ unit DV suites PASS, and **2** Python `cocotb` peripheral suites PASS (`UART_AXI` 6/6, `SPI_AXI` 5/5).
- **Physical (Sky130 `100 MHz` @ `nom_tt_025C_1v80`)**: All Phase 4 OoO leaf modules closed `>= 100 MHz` R2R (`IssueQueue` `101.3 MHz`, `LSQ` `101.7 MHz`, `BranchPredictor` `>100 MHz`, `L1D_Cache_64` `110.6 MHz`, `ROB` `109.8 MHz`, `FetchBuffer` `281.9 MHz`, `L1I_Cache` `275.6 MHz`, `PRF_FP` `118.5 MHz`, `INT_ExecCluster` `100.0 MHz`, `L2_Cache` `135.6 MHz`), `RV32M` passed full 9-corner Tier 2 GDSII signoff (`130.5 MHz`), and `ACU_Core`/`FMA_Core`/`DIV_SQRT_Core` passed `100+ MHz` `nom_tt` + DRC/LVS.
- **Next (`ipc_opt` branch)**: Finish Tier 2 FP leaf macro signoff & core floorplan, then Phase 4.5 `IPC × Fmax` optimizations (width right-sizing, early ALU wakeup/bypass, L1D prefetcher), followed by 2-way SMT (Phase 5), Multi-Core + L3 + `RV32A`/HTM + I/O (Phase 6), On-Die Hybrid GPU (Phase 7), and Verilator OS/GUI Emulation (Phase 8).

## Repository Map

| Folder / File | What's inside | Details |
| --- | --- | --- |
| [`rtl/`](rtl) | SystemVerilog sources by subsystem (`Top_Level`, `Fetch`, `Decode`, `Rename`, `Issue`, `Execute`, `Memory`, `Commit`, `Other`) | [rtl/README.md](rtl/README.md) |
| [`docs/`](docs) | RTL documentation database, compiled PDF, roadmap | [docs/README.md](docs/README.md) |
| [`verif/`](verif) | 4-Tier verification: SymbiYosys formal, ISS co-sim, black-box C++ DV, `cocotb`, coverage | [verif/README.md](verif/README.md), [formal](verif/formal/README.md) |
| [`tests/`](tests) | RISC-V `RV32IMFD`+`Sv32` assembly ISA tests (`01`–`12`), assembler, random generator | [tests/README.md](tests/README.md) |
| [`Testbenches/`](Testbenches) | Legacy standalone SystemVerilog testbenches | [Testbenches/README.md](Testbenches/README.md) |
| [`LibreLane/`](LibreLane) | Sky130 RTL-to-GDSII runs, parallel batch PPA, and silicon baseline | [LibreLane/README.md](LibreLane/README.md) |
| [`OpenRAM/`](OpenRAM) | Sky130 SRAM macro configs, wrappers, generated macros (L1I, L1D, L2, BTB) | [OpenRAM/README.md](OpenRAM/README.md) |
| [`scripts/`](scripts) | Unified parallel batch dashboard (`batch_ui.py`), `flow.py` backends, toolchain setup, VS Code tooling | [scripts/README.md](scripts/README.md) |
| [`.agents/`](.agents) | Agent skills (`sv-doc-gen`, `verilator-dv`), phase plans, and live engineering context | [.agents/README.md](.agents/README.md) |
| [`flow.py`](flow.py), [`setup.sh`](setup.sh), [`env.sh`](env.sh), [`sram_config.py`](sram_config.py) | Unified CLI, toolchain installer, environment, example SRAM config | [scripts/README.md](scripts/README.md) |

## Roadmap

| Phase | Goal | State |
| --- | --- | --- |
| 0 | Single-core stabilization, OpenRAM SRAMs | Complete |
| 1 | PPA optimization (`FPU`, `RV32M`, L1 caches) and Sky130 characterization | Complete |
| 2 | Privileged architecture, interrupts, error handling, MMIO peripherals | Complete |
| 3 | Unified PIPT `L2_Cache` and `Sv32` VIPT virtual memory (TLBs + hardware PTW) | Complete |
| 4 | 4-wide, 10-stage Out-of-Order core, BTB/Gshare/RAS, split LSQ, 4-MSHR L1D, leaf `100 MHz` timing closure | **Functional + Leaf Timing Complete** *(macro signoff & floorplan → `ipc_opt`)* |
| 4.5 | PD-guided `IPC × Fmax` optimization (`PRF_INT`/ALU width trim, early ALU wakeup/bypass, L1D prefetcher) | Next (`ipc_opt`) |
| 5 | 2-way Simultaneous Multithreading (SMT) + hardened 2-hart `RISCV_Core_Tile` | Planned |
| 6 | Dual/Quad-Core, Private L2 + Scalable Shared L3, `RV32A` → Best-Effort HTM, HyperRAM, RMII Ethernet, ULPI USB | Planned |
| 7 | On-Die Hybrid GPU on Shared L3 (2D blitter/DPI scanout + 4-lane SIMD/SIMT micro-shader) | Planned |
| 8 | No-FPGA Verilator Emulation Ladder (Bare-Metal GUI → `xv6` SMP → Full Linux + Checkpointing) | Planned |

Full checklists: [docs/ROADMAP.md](docs/ROADMAP.md).

## Quick Start

```bash
./setup.sh                                             # install Verilator, LibreLane, OpenRAM, Sky130 PDK
source ./env.sh                                        # load environment in a new shell
./flow.py verilator lint                               # lint the RTL (0 errors)
./flow.py sys-sim --cosim --all-modes                  # 36/36 lockstep RVFI <-> ISS co-sim runs
./flow.py sys-sim --cosim --random 10                  # 10 seeded random RV32IMFD co-sim programs
./flow.py sby                                          # 13 SymbiYosys formal suites in parallel (-j 2, local)
./flow.py cocotb                                       # Python cocotb peripheral suites in parallel (-j 2)
./flow.py verilator regress --all --num-seeds 10       # parallel black-box C++ unit DV regression (-j 2)
./flow.py openram --all --test                         # parallel OpenRAM Sky130 SRAM macro builds (-j 2, local)
./flow.py batch --preset phase4 --tier1 -j 2           # parallel Sky130 LibreLane PPA batch (local)
```

All `flow.py` runners share [`scripts/batch_ui.py`](scripts/batch_ui.py) (`-j 2` default, fail-fast on by default with `--no-fail-fast`/`--keep-going`, `-v`/`--verbose` for raw output). Toolchain details and every `flow.py` subcommand: [scripts/README.md](scripts/README.md).

## Tools

Verilator, SymbiYosys (`sby` + `z3`), LibreLane (Yosys/OpenROAD, Sky130), OpenRAM, and Google Gemini / Antigravity skills for documentation and DV automation.
