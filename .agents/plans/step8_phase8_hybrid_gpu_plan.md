# Phase 8 Implementation Plan: On-Die Hybrid GPU (Fixed-Function 2D/Tile Engine + 4-Lane SIMD/SIMT Micro-Shader on Shared L3)

## Goal Description

Phase 8 integrates a **Sky130-implementable On-Die Hybrid GPU (`GPU_Top`)** directly onto the Phase 6 **`SoC_Uncore` / Shared L3 Coherent Interconnect** (`64-bit @ 100 MHz = 800 MB/s` internal bandwidth, zero multi-GHz SerDes required).

Combining the practicality of a fixed-function 2D compositor with programmable compute/shader capability, Phase 8 is split into two cleanly separable stages:
- **Sub-Phase 8A — Command Processor, Fixed-Function 2D Blitter/Compositor & Parallel RGB/DPI Display Controller:**
  - L3-coherent **Command Ring DMA** (CPU writes command descriptors in RAM, rings MMIO doorbell, GPU signals completion via `PLIC_AXI` / MSI).
  - Fixed-function **2D Blitter & Alpha Compositor** (solid fills, rectangular blits, alpha blending, glyph/bitmap expansion for crisp terminal/GUI rendering, optional edge-function 2D/flat-3D triangle span fill).
  - **Parallel RGB / DPI Display Scanout Engine** (`24-bit RGB` or `16-bit RGB565` + `HSYNC`/`VSYNC`/`DE`/`PCLK`) reading framebuffers via **non-allocating L3 DMA** so scanout never thrashes CPU working sets (drives LCD panels, off-chip HDMI bridges, or the Phase 9 SDL2 window directly!).
- **Sub-Phase 8B — Compact 4-Lane SIMD/SIMT Micro-Shader Core + 8 KB OpenRAM Tile Buffer:**
  - A small **4-lane lockstep SIMD/SIMT shader unit** (reusing `RV32F`/fixed-point vector ops, 4-lane active-mask execution for branch divergence, shared `8 KB` OpenRAM tile/scratchpad SRAM) able to run programmable pixel/fragment shaders and small parallel compute kernels directly against tiles before writing finished tiles back to the framebuffer.

---

## User Review Required

> [!IMPORTANT]
> **Hybrid Feature Staging (Explore Exact Shader Features in 8B):**
> Sub-Phase **8A** delivers immediate graphical output (Linux `DRM`/`FBDEV`, terminal acceleration, window blits, SDL2 display in Phase 9) with zero shader-compiler dependency. Sub-Phase **8B** plugs into the exact same `GPU_CmdProc` and `8 KB` Tile SRAM, allowing us to finalize the exact shader ISA subset (FP32 vs. Q16.16 fixed-point / FP16) once 8A area and timing numbers are measured on Sky130.

> [!WARNING]
> **Sky130 Area & FPU Discipline for the 4-Lane Micro-Shader:**
> Your verified single-precision/double-precision scalar `FPU` is `582.8k µm²` in Sky130. Stamping 4 full IEEE-754 double-precision FPUs inside the GPU would consume `~2.33 mm²` before register files or SRAM! Therefore, Stage 8B's 4-lane shader **must drop FP64 (`D`) and `DIV/SQRT` per lane**, using compact **FP32-only (or FP16/Q16.16) MAC + INT32 ALU lanes** (`~85–110k µm²/lane`) plus a single shared reciprocal/SFU unit, keeping the entire `GPU_Top` hardened macro within **`~4.5–6.0 mm²`**.

---

## Architecture Overview

```mermaid
flowchart TB
    L3["Phase 6 SoC_Uncore Coherent Interconnect & Shared L3<br/>(64-bit @ 100 MHz = 800 MB/s)"]

    subgraph GPU["GPU_Top (Hardened Sky130 Macro)"]
        MMIO["GPU MMIO Regs & Doorbell<br/>(0x3000_xxxx) + PLIC/MSI IRQ"]
        CMD["GPU_CmdProc<br/>Ring-Buffer DMA Fetch & Dispatch<br/>(Coherent Reads)"]

        subgraph S8A["Stage 8A: Fixed-Function 2D + Scanout"]
            BLIT["2D Blitter / Compositor<br/>Fill • BitBLT • Alpha • Glyph • Span"]
            DISP["Parallel RGB/DPI Scanout<br/>Line FIFO • HSYNC/VSYNC/DE/PCLK<br/>(Non-Allocating L3 Reads)"]
        end

        subgraph S8B["Stage 8B: 4-Lane SIMD/SIMT Micro-Shader"]
            SCHED["Micro-Shader Frontend<br/>PC • 4-Bit Exec Mask Stack • 2 KB I-Cache"]
            LANES["4-Lane SIMD Exec (FP32-Lite / INT32)<br/>+ Shared SFU (RCP/RSQRT)"]
            VRF["Vector RF (4 Lanes x 32 Regs)"]
            SCHED --> VRF --> LANES
        end

        TILE["Shared 8 KB OpenRAM Tile SRAM<br/>(4x sky130_sram_2kbyte_1rw_64x256)<br/>Tile Load/Store DMA Engine"]

        MMIO --> CMD
        CMD --> BLIT & SCHED & TILE
        BLIT <--> TILE
        LANES <--> TILE
    end

    L3 <-->|"Coherent Cmd/Tile DMA"| CMD & TILE
    L3 -->|"Non-Allocating Scanout DMA"| DISP
    L3 -->|"MMIO Slave"| MMIO
    DISP -->|"RGB[23:0], HSYNC, VSYNC, DE, PCLK"| PINS["External Display / HDMI Bridge / Phase 9 SDL2"]
```

---

## Proposed Changes

### Sub-Phase 8A: Command Processor, 2D Blitter & Parallel RGB/DPI Scanout

#### [NEW] `rtl/GPU/GPU_CmdProc.sv`
- **MMIO Register Space (`0x3000_0000 – 0x3000_0FFF`):** `RING_BASE`, `RING_SIZE`, `RING_HEAD` (RO), `RING_TAIL` (doorbell RW), `FENCE_SEQ`, `IRQ_STATUS`/`ENABLE`, `STATUS`.
- Fetches 64-bit command packets over an **L3 I/O-coherent AXI4 read port**; supports `CMD_NOP`, `CMD_FILL_RECT`, `CMD_BLIT_2D`, `CMD_GLYPH_BLIT`, `CMD_TILE_LOAD`, `CMD_TILE_STORE`, `CMD_SHADER_LAUNCH` (8B), and `CMD_FENCE_IRQ` (writes sequence number coherently to RAM + pulses PLIC/MSI IRQ).

#### [NEW] `rtl/GPU/GPU_Blitter2D.sv`
- Hardware 2D accelerator operating directly on the `8 KB` Tile SRAM (e.g., `64 × 32` RGB565 or `64 × 32` ARGB8888 sub-tiles):
  - Solid rectangle fill, clipped rectangular copy (`BitBLT`), Porter-Duff `SRC_OVER` alpha blend, 1-bpp font glyph color expansion (accelerated terminal scrolling & text rendering), and fixed-point 2D/3D triangle edge-walker feeding either solid/interpolated color (8A) or the 4-lane pixel shader (8B).

#### [NEW] `rtl/GPU/GPU_Display_DPI.sv`
- Configurable timing generator (`640×480@60Hz` / `800×600@60Hz` / `1024×600@60Hz`, programmable `HTOTAL`/`VTOTAL`/`HSYNC`/`VSYNC`, `FB_BASE`, `FB_STRIDE`, `RGB565`/`XRGB8888`, double-buffering `VSYNC` page-flip + `VSYNC` IRQ).
- **Non-Allocating L3 Burst Reader + 2-Line Ping-Pong FIFO:** Issues 64-bit bursts with `ARCACHE = non-allocate` into `SoC_Uncore` / `Coherent_Interconnect` so display scanout gets coherent latest frames without evicting CPU instructions/data from L3.
- Async FIFO crossing from `100 MHz` SoC clock to `dpi_pclk` (`25–50 MHz`).

---

### Sub-Phase 8B: Compact 4-Lane SIMD/SIMT Micro-Shader & Tile SRAM

#### [NEW] `rtl/GPU/GPU_Tile_SRAM.sv`
- **8 KB On-Die Tile/Scratchpad Buffer:** Instantiates `4×` proven **`sky130_sram_2kbyte_1rw_64x256`** OpenRAM macros (`4 × 2 KB = 8 KB`, `4` banks for simultaneous 4-lane SIMD access or ping-pong tile DMA + compute overlap).
- Includes a dedicated **2D Strided Tile DMA Engine** converting `(x, y, stride)` framebuffer coordinates into linear 64-bit AXI4 bursts to/from L3.

#### [NEW] `rtl/GPU/GPU_MicroShader.sv`
- **4-Lane Lockstep SIMD/SIMT Execution Unit:**
  - **ISA Subset:** Clean, tiny RV32-aligned 32-bit instruction format (so standard binutils/tiny Python assembler works easily) with `INT32` ALU + `FP32-lite` FMA (trimmed single-precision MAC without subnormal/FP64 bloat, derived from `FMA_Core.sv` lessons) + shared 1-lane SFU (`RCP`, `RSQRT`) + `TEX/TILE_LD/ST` into the 4-bank `GPU_Tile_SRAM`.
  - **Control Flow:** 4-bit active execution mask (`exec_mask[3:0]`) with a shallow 4-deep divergence stack (`IF`/`ELSE`/`ENDIF`) + `2 KB` OpenRAM shader program SRAM (`1× sky130_sram_2kbyte_1rw_64x256`).
  - Launches 2D workgroups `(wg_x, wg_y)` from `GPU_CmdProc`, writing shaded pixels into the tile buffer before `GPU_Tile_SRAM` bursts the tile back to DRAM/L3.

#### [NEW] `rtl/GPU/GPU_Top.sv` & [MODIFY] `rtl/Top_Level/RISCV_SoC_Top.sv`
- Wraps `GPU_CmdProc`, `GPU_Blitter2D`, `GPU_Display_DPI`, `GPU_Tile_SRAM`, and `GPU_MicroShader` behind a single AXI4-MMIO slave + dual AXI4 master (Coherent DMA + Non-Allocating Scanout) interface connected to the Phase 6 `SoC_Uncore` reserved GPU port.

---

## Sky130 Physical Design & Layout Plan

Grounded in verified Phase 3 OpenRAM and `FPU` Sky130 measurements:
- **OpenRAM Macro Reuse (Zero New OpenRAM Compiles Needed!):**
  - `4×` `sky130_sram_2kbyte_1rw_64x256` (`8 KB` Tile SRAM) + `1×` `sky130_sram_2kbyte_1rw_64x256` (`2 KB` Shader I-RAM) + `1×` `sky130_sram_2kbyte_1rw_64x256` (Display Scanout Line FIFO) = **`6` proven 2 KB OpenRAM macros (`~1.82 mm²` macro area)**.
- **Stdcell Budget (Targeting `100 MHz` @ `nom_tt`):**
  - Stage 8A (`GPU_CmdProc` + `GPU_Blitter2D` + `GPU_Display_DPI`): `~250–350k µm²`.
  - Stage 8B (`4×` FP32-lite/INT32 SIMD lanes + Vector RF + Shader control + Tile DMA): `~650–850k µm²` (strictly avoiding full FP64 `FPU` replication).
  - **Total Hardened `GPU_Top` Macro Footprint:** **`~2600 × 2200 µm` (`5.72 mm²`)** — almost identical in size to a single hardened `L2_Cache` (`5.46 mm²`), letting it slot cleanly into the **East/West Bay** of the Phase 7 SoC floorplan with `dpi_*` output pins aligned along the chip edge!
- **Timing & SDC:**
  - `GPU_Top` internal pipeline runs on the `100 MHz` SoC clock (`10.0 ns`); apply the exact `L2_Cache` lesson (registered `SRAM -> stage` capture on `GPU_Tile_SRAM` reads) to guarantee `>= 100 MHz` r2r closure.
  - Constrain `dpi_pclk` (`25–50 MHz`) as an asynchronous clock group in `RISCV_SoC_Top.sdc`.

---

## Verification Plan

### Automated Tests
1. **Clean-Room Black-Box C++ DV (`clean_dv_workflow.py`, 10 seeds, using `verif/common/` v3.1) & `cocotb` (`./flow.py cocotb`):**
   - `GPU_CmdProc` (ring wrap-around, doorbell races, fence ordering, PLIC/MSI IRQ generation).
   - `GPU_Blitter2D` (pixel-exact comparison against a software rasterizer golden model for fill, BitBLT, clipping, alpha blend, glyph expansion).
   - `GPU_Display_DPI` (verify exact HSYNC/VSYNC/DE timing counters, VSYNC page-flip atomicity, non-allocating `ARCACHE` attribute, no FIFO underflow under AXI backpressure).
   - `GPU_MicroShader` (Stage 8B: 4-lane SIMD arithmetic, divergent `exec_mask` stack, tile read/write coherence).
2. **System Simulation (`./flow.py sys-sim --all-modes`):**
   - `tests/isa/17_gpu_2d_blit.S`: CPU constructs a command ring in cached DRAM (`0x8000_xxxx`), rings doorbell without manual cache flushes (proving L3 I/O-coherence!), verifies rendered CRC & dumps a `.ppm` test frame.
   - `tests/isa/18_gpu_shader_tile.S`: Stage 8B shader kernel computes a Mandelbrot / Gouraud-shaded triangle into a framebuffer and checks pixel golden checksum.

### Manual Verification (Outside Sandbox)
- Harden `GPU_Top` via LibreLane (`--tier1 --sky130-sram` on `2600 × 2200 µm` floorplan) and inspect rendered `.ppm` frames visually; verify `>= 100 MHz` timing closure before integrating into `RISCV_SoC_Top`.
