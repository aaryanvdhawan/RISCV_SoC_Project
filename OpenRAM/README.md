# OpenRAM SRAM Macros (`OpenRAM/`)

Sky130 SRAM macro configurations and generated outputs for the caches. Return to the [main README](../readme.md).

## Contents

| Path | Purpose |
| --- | --- |
| [`configs/`](configs) | OpenRAM config scripts (`l1i_sram_32x128.py`, `l1d_sram_64x128.py`, `l1d_tag_sram_88x64.py`, `l2_sram_64x256.py`, `l2_tag_sram_88x256.py`, `btb_sram_112x64.py`) |
| [`wrappers/sram_macros_sky130.sv`](wrappers/sram_macros_sky130.sv) | Physical macro wrappers; swapped in for `rtl/Memory/sram_macros_behav.sv` by `run_librelane.py --sky130-sram` (kept outside `rtl/` to avoid duplicate module definitions) |
| `sky130_sram_*` , `test_run/` | Generated LEF/GDS/LIB/Verilog views and smoke-test output |

## Compiled Macros

| RTL macro | OpenRAM macro | Size | Use |
| --- | --- | --- | --- |
| `sram_sp_32x128` | `sky130_sram_512b_1rw_32x128` | 312.9 × 204.8 µm | Legacy 1 KB `L1I_Cache` data |
| `sram_sp_64x128_wm` | `sky130_sram_1kbyte_1rw_64x128` | 541.9 × 324.8 µm | 4 KB `L1I_Cache` (4×) & `L1D_Cache_64` (4×) data |
| `sram_sp_88x64_wm4` | `sky130_sram_704b_1rw_88x64` | 675.4 × 244.7 µm | `L1D_Cache_64` tags (4×22b write mask) |
| `sram_sp_64x256_wm` | `sky130_sram_2kbyte_1rw_64x256` | 2 KB 1RW | `L2_Cache` dual-bank data (8×) |
| `sram_sp_88x256_wm4` | `sky130_sram_2816b_1rw_88x256` | 2.8 KB 1RW | `L2_Cache` tags (4×22b write mask) |
| `sram_sp_112x64_wm2` | `sky130_sram_896b_1rw_112x64` | 828.7 × 258.1 µm | `BranchPredictor` 128-entry 2-way BTB |

## Usage

```bash
source ./env.sh
./flow.py openram ...        # compile a macro (see scripts/run_openram.py)
```

The root [`sram_config.py`](../sram_config.py) is a documented 1 KB example config used by the setup smoke test. See [`scripts/README.md`](../scripts/README.md).
