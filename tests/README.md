# Software Test Programs (`tests/`)

RISC-V `RV32IMFD` + `Sv32` assembly programs and random test generator run by the C++ system simulation and lockstep ISS co-simulator. Return to the [main README](../readme.md).

| Path | Contents |
| --- | --- |
| [`isa/`](isa) | `01`–`12` `.S` programs: ALU/forwarding, branches/hazards, `RV32M`, L1D cache, `RV32FD` FPU, CSR/`fcsr`, privilege traps, CLINT/PLIC IRQs, MMIO peripherals, `10_l2_cache_amat` (8 KB streaming AMAT), `11_sv32_vm` (Sv32 paging/TLB/PTW), `12_ooo_hazards` (OoO RAW/WAR/WAW, mispredicts, aliasing, IPC > 1.0) |
| [`asm_rv32.py`](asm_rv32.py) | Python `RV32IMFD` + `Zicsr` + Privileged assembler producing `.hex` images |
| [`gen_random_rv32.py`](gen_random_rv32.py) | Seeded random `RV32IMFD` program generator (~5k insns/program) for lockstep ISS co-sim |
| `build/` | Generated `.hex` outputs |

```bash
./flow.py sys-sim --cosim --all-modes                       # 36/36 runs × fast / slow_wr / rand_bp AXI4 profiles
./flow.py sys-sim --cosim --random 10 --max-cycles 200000   # 10 seeded random RV32IMFD co-sim programs
```

Simulator & ISS source: [`verif/System/`](../verif/README.md).
