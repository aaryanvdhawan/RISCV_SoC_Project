# RISC-V SoC Project

This repository contains the design and implementation of a Sky130-targeted RISC-V System on Chip (SoC) progressing toward:

- **Coherent Multi-Core CPU** (`NUM_CORES = 2..4`, 4-wide OoO, 2-way SMT `RV32IMAFD` + Best-Effort HTM) with **Core-Private L2** and **Scalable Shared L3 Directory Cache**
- **Sky130-Synthesizable Memory & I/O**: HyperRAM/Octal PSRAM main memory controller, 10/100 RMII Ethernet MAC, USB 2.0 ULPI Host Controller (HIDs), and APB peripheral suite
- **On-Die Hybrid GPU** attached to Shared L3 (fixed-function 2D blitter/compositor + Parallel RGB/DPI scanout + compact 4-lane SIMD/SIMT micro-shader)
- **No-FPGA Verilator Emulation**: C++ pin-level wrappers (SDL2 display/HID, Linux TAP/TUN, PTY, `--savable` checkpoints) targeting bare-metal GUI → `xv6` SMP → Full Linux

## DISCLAIMER

This project is/was being developed using Google Gemini IE Generative AI. I am using it to develop my skills and understanding of proper practices, and quite frankly, using this as a living documentary on how AI is getting better at low-level digital logic design and verification. ***IT IS EXTREMELY IMPORTANT*** that anyone who uses generative AI for anything understands that AI is not a replacement, but a tool. This tool is here to stay so I've elected to get better at using it.

***I DO NOT CONDONE THE USE OF AI*** for things like creative work (art, graphics, music, video). AI has serious impacts on society as it has shown to raise energy prices, water bills, and air quality. In my usage of local AI models, I've found that they run out of context extremely quickly, hence I'm using a cloud-based one. I'd prefer local, but just don't have the capabilities yet.

---

## Status Snapshot

*Checkpoint: December 23, 2026* — **Phase 5 (2-Way Simultaneous Multithreading on 4-Wide OoO Core) functionally, formally, and documentation complete** (`SMT` branch ready to merge to `main`; next: Phase 5.5 hierarchical Sky130 `RISCV_Core_Tile` GDSII physical layout — Release 2).

- **RTL**: 4-wide, 10-stage, **2-way SMT** (`mhartid` 0 & 1) Out-of-Order privileged `RV32IMFD` + `Sv32` SoC (`SMT_FetchArbiter` ICOUNT, 2-hart `BranchPredictor` BTB/hart-XORed Gshare/RAS, 4 KB 128-bit VIPT `L1I_Cache`, `2× 8`-entry per-hart `FetchBuffer`s, 2-hart 4-wide `RenameUnit` w/ dual RAT/4-ckpt + unified 96-bit INT/FP free bitmaps, split `2× 32`-entry `ROB`, 3× hart-tagged `IssueQueue`, `PRF_INT` `96×32` (`12R/8W`) / `PRF_FP` `96×64` (`6R/3W`), `INT_ExecCluster` `4× ALU + 2× RV32M`, `FP_ExecCluster` `3× ACU + 2× FMA + 2× DIV_SQRT`, partitioned `2× 6e` `LSQ` w/ same-hart forwarding & cross-hart RVWMO coherence, 4-MSHR non-blocking `L1D_Cache_64` w/ stride-gated `+2` prefetcher, hart-tagged `Sv32` split I/D-TLB + 4-requestor `Sv32_PTW`, 16 KB unified PIPT `L2_Cache` w/ OBL prefetcher + dual-line stream burst, AXI4 interconnect, 2-hart `CLINT` / 4-context `PLIC` / `UART` / `GPIO` / `Timer` / `SPI`, dual `CSR_File` w/ true `WFI` wake, multi-hart `BootROM`, and SoC-wide synchronous resets).
- **Performance (Verified)**: **`2.34×`** speedup on `10_l2_cache_amat.S`, **`1.68×`** speedup on `13_perf_kernels.S`, **`3.20×`** speedup on 10-seed random `RV32IMFD` (`0.205` → `0.667` IPC) vs. Phase 3 In-Order `main`; **`1.44×`** 2-hart SMT throughput speedup on `14_smt_dual_hart.S` (`1,961c` 1-hart → `1,361c` 2-hart, `0.661` → `0.952` IPC).
- **Verification (4-Tier Stack) & Docs**: **14** SymbiYosys formal suites PASS (`sby` + `z3`/`bitwuzla`), **42/42** ISA (`01`–`14_smt_dual_hart.S`) + **10/10** random `RV32IMFD` (~51.5k retired insns, 0 divergences) lockstep 2-hart RVFI co-sim PASS, **13** black-box 10-seed C++ unit DV suites PASS, **2** Python `cocotb` peripheral suites PASS (`UART_AXI` 6/6, `SPI_AXI` 5/5), and **56/56** RTL modules documented & compiled into [`docs/RTL_Documentation.pdf`](docs/RTL_Documentation.pdf).
- **Physical (Sky130 `100 MHz` @ `nom_tt_025C_1v80`, Phase 4.5.5 Baseline)**: 4/4 compute leaf macros passed full 9-corner Tier 2 GDSII signoff (`RV32M` `130.5 MHz`, `ACU_Core` `169.2 MHz`, `DIV_SQRT_Core` `143.6 MHz`, `FMA_Core` `111.0 MHz`); `L1D_Cache_64` `100.4 MHz`, `L2_Cache` `138.3 MHz` r2r (`133.7 MHz` overall), `INT_ExecCluster` `103.1 MHz`, `IssueQueue` `111.9 MHz` r2r, `LSQ` `114.6 MHz` r2r Tier 1 PASS.
- **Next (Phase 5.5)**: Hierarchical Sky130 GDSII physical layout of the reusable 2-hart `RISCV_Core_Tile` (`5600×5650 µm`, 10 hardened sub-macros, 3-tier PDN) + North `SoC_Peripherals` strip (Release 2), followed by `SoC_Uncore` + Shared L3 (Phase 6), Multi-Core + `RV32A`/HTM + I/O (Phase 7), On-Die Hybrid GPU (Phase 8), and Verilator OS/GUI Emulation (Phase 9).

## Repository Map

| Folder / File | What's inside | Details |
| --- | --- | --- |
| [`rtl/`](rtl) | SystemVerilog sources by subsystem (`Top_Level`, `Fetch`, `Decode`, `Rename`, `Issue`, `Execute`, `Memory`, `Commit`, `Other`) | [rtl/README.md](rtl/README.md) |
| [`docs/`](docs) | RTL documentation database, compiled PDF, roadmap | [docs/README.md](docs/README.md) |
| [`verif/`](verif) | 4-Tier verification: SymbiYosys formal, ISS co-sim, black-box C++ DV, `cocotb`, coverage | [verif/README.md](verif/README.md), [formal](verif/formal/README.md) |
| [`tests/`](tests) | RISC-V `RV32IMFD`+`Sv32`+SMT assembly ISA tests (`01`–`14`), assembler, random generator | [tests/README.md](tests/README.md) |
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
| 4 | 4-wide, 10-stage Out-of-Order core, BTB/Gshare/RAS, split LSQ, 4-MSHR L1D, leaf `100 MHz` timing closure | Complete |
| 4.5 / 4.5.5 | Compute macro GDSII signoff (`RV32M`/`ACU`/`FMA`/`DIV_SQRT`), `IPC × Fmax` & L1D/L2 streaming AMAT optimizations | Complete |
| 5 | 2-way Simultaneous Multithreading (SMT) on 4-wide OoO core (`ICOUNT`, split ROB/LSQ, 96e PRFs, 2-hart `CLINT`/`PLIC`) | **Complete** |
| 5.5 | Hierarchical Sky130 GDSII physical layout (`RISCV_Core_Tile` + North `SoC_Peripherals`, 3-tier PDN — Release 2) | **Next** |
| 6 | `SoC_Uncore`, Scalable Shared L3 Directory (`MSI`→`MESI`), & Hybrid Multi-Core Verification | Planned |
| 7 | Multi-Core (`NUM_CORES=2..4`), Private MESI L2, `RV32A` → Best-Effort HTM, HyperRAM, RMII Ethernet, ULPI USB | Planned |
| 8 | On-Die Hybrid GPU on Shared L3 (2D blitter/DPI scanout + 4-lane SIMD/SIMT micro-shader) | Planned |
| 9 | No-FPGA Verilator Emulation Ladder (Bare-Metal GUI → `xv6` SMP → Full Linux + Checkpointing) | Planned |

Full checklists: [docs/ROADMAP.md](docs/ROADMAP.md).

## Quick Start

```bash
./setup.sh                                             # install Verilator, LibreLane, OpenRAM, Sky130 PDK
source ./env.sh                                        # load environment in a new shell
./flow.py verilator lint                               # lint the RTL (0 errors)
./flow.py sys-sim --cosim --all-modes                  # 42/42 lockstep 2-hart RVFI <-> ISS co-sim runs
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
