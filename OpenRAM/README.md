# OpenRAM SRAM Macros (`OpenRAM/`)

Sky130 SRAM macro configurations and generated outputs for the caches. Return to the [main README](../readme.md).

## Contents

| Path | Purpose |
| --- | --- |
| [`configs/`](configs) | OpenRAM config scripts (`l1i_sram_32x128.py`, `l1d_sram_64x128.py`, `l1d_tag_sram_88x64.py`) |
| [`wrappers/sram_macros_sky130.sv`](wrappers/sram_macros_sky130.sv) | Physical macro wrappers; swapped in for `rtl/Memory/sram_macros_behav.sv` by `run_librelane.py --sky130-sram` (kept outside `rtl/` to avoid duplicate module definitions) |
| `sky130_sram_*` , `test_run/` | Generated LEF/GDS/LIB/Verilog views and smoke-test output |

## Compiled Macros

| RTL macro | OpenRAM macro | Size | Use |
| --- | --- | --- | --- |
| `sram_sp_32x128` | `sky130_sram_512b_1rw_32x128` | 312.9 × 204.8 µm | `L1I_Cache` data |
| `sram_sp_64x128_wm` | `sky130_sram_1kbyte_1rw_64x128` | 541.9 × 324.8 µm | `L1D_Cache_64` data |
| `sram_sp_88x64_wm4` | `sky130_sram_704b_1rw_88x64` | 675.4 × 244.7 µm | `L1D_Cache_64` tags (4×22b write mask) |

## Usage

```bash
source ./env.sh
./flow.py openram ...        # compile a macro (see scripts/run_openram.py)
```

The root [`sram_config.py`](../sram_config.py) is a documented 1 KB example config used by the setup smoke test. See [`scripts/README.md`](../scripts/README.md).
