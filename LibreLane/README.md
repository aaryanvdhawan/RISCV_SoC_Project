# ASIC Implementation Runs (`LibreLane/`)

Per-module RTL-to-GDSII runs (Yosys / OpenROAD via LibreLane) targeting the **Sky130** PDK. Return to the [main README](../readme.md).

## Layout

`LibreLane/<Module>/{test_run,run}/` holds the generated `config.yaml`, synthesis, PnR and signoff output. Runs exist for `ALU`, `FPU`, `FP_RegFile`, `RegFile`, `RV32M`, `L1I_Cache`(`_PD`), `L1D_Cache_64`(`_PD`), and `RISCV_SoC_Top`(`_PD`). Directories are produced by the flow, not hand-written.

## Running

```bash
./flow.py rtl/Execute/ALU.sv --test --synth --no-clock          # synthesis-only test run
./flow.py rtl/Execute/RV32M.sv rtl/Execute/SRT_Radix4_Divider.sv -m RV32M --prod --full --clock clk
./scripts/run_librelane.py --sky130-sram ...                    # bind real OpenRAM macros (see ../OpenRAM)
```

`--test` writes to `test_run/`, `--prod` to `run/`. Full option list: [`scripts/README.md`](../scripts/README.md).

## Verified Sky130 Baseline (100 MHz target @ `nom_tt_025C_1v80`)

| Block | Flow stage | Stdcell area | Macro area | Overall WNS (Fmax) |
| :--- | :--- | ---: | ---: | :--- |
| `FPU` | Full GDSII | 582.8k µm² | — | +0.55 ns (105.8 MHz) |
| `ALU` | Pre-PnR STA | 8.4k µm² | — | +1.33 ns (115.4 MHz) |
| `RV32M` | Mid-PnR + CTS | 106.5k µm² | — | −0.08 ns (99.2 MHz, w/ 4 ns ext I/O) |
| `L1I_Cache` | Mid-PnR + CTS | 79.5k µm² | 128.2k µm² (2) | +0.81 ns (108.8 MHz) |
| `L1D_Cache_64` | Mid-PnR + CTS | 87.9k µm² | 869.3k µm² (5) | −1.68 ns (85.6 MHz) |
| `RISCV_SoC_Top` | Mid-PnR + CTS | 1.118 mm² | 0.997 mm² (7) | −4.57 ns (68.6 MHz), 4.20 mm² die |

Remaining sub-100 MHz paths on `RISCV_SoC_Top`: the D-cache tag SRAM → `dcache_stall` → `stall_IF` → `next_pc_IF` → I-cache tag path (−4.57 ns), and `fma_inst.b_norm_q → mul_row_c` (−1.77 ns pre-resizer; closes post-CTS resizing). For live numbers see [`.agents/CONTEXT.md`](../.agents/CONTEXT.md).
