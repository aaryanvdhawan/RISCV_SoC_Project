# Software Test Programs (`tests/`)

RISC-V assembly programs run by the C++ system simulation. Return to the [main README](../readme.md).

| Path | Contents |
| --- | --- |
| [`isa/`](isa) | `01`–`09` `.S` programs: ALU/forwarding, branches/hazards, `RV32M`, L1D cache, `RV32FD` FPU, CSR/`fcsr`, privilege traps, CLINT/PLIC IRQs, MMIO peripherals |
| [`asm_rv32.py`](asm_rv32.py) | Python RV32 assembler producing `.hex` images |
| `build/` | Generated `.hex` outputs |

```bash
./flow.py sys-sim --all-modes       # all programs × fast / slow_wr / rand_bp AXI4 profiles
```

Simulator source: [`verif/System/`](../verif/README.md).
