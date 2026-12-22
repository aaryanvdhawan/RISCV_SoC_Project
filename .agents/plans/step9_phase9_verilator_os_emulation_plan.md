# Phase 9 Implementation Plan: No-FPGA Verilator Full-System Emulation Ladder (Bare-Metal GUI → `xv6` SMP → Full Linux)

## Goal Description

Phase 9 turns the existing C++ Verilator system harness (`verif/System/RISCV_SoC_sim.cpp`) into a **complete interactive no-FPGA computer emulator** driving the actual RTL of your Dual/Quad-Core 2-way SMT OoO + `SoC_Uncore` / Shared L3 (MESI) + HyperRAM + Ethernet + USB + Hybrid GPU SoC on a standard Linux host.

Because Verilating a full multi-core OoO+GPU SoC runs at ~`20–150 kHz` (requiring careful performance engineering and incremental bring-up), Phase 9 executes a **3-stage hybrid emulation ladder** (with optional Stage A Hybrid `1×` RTL + `(N-1)×` ISS/MESI-L2 mode from Phase 6 for rapid OS driver bring-up before full-RTL runs):
- **Stage 9A — C++ Pin-Level Device Wrappers + Bare-Metal / Microkernel Interactive GUI Demo:**
  - Build pin-accurate C++ Verilator models for **HyperRAM**, **Parallel RGB/DPI → SDL2 Window**, **ULPI USB 2.0 PHY → SDL2 Keyboard/Mouse HID**, **RMII Ethernet PHY → Linux TAP/TUN**, and **UART → Host PTY**.
  - Boot a lightweight bare-metal graphical shell / microkernel in **milliseconds of wall-clock time**, proving interactive mouse cursor, keyboard typing, 2D GPU blits, and ping/UDP replies end-to-end before touching OS kernels.
- **Stage 9B — `xv6-riscv` (RV32 SMP Port) Bring-Up:**
  - Boot **`xv6`** across all harts (`2` cores × `2` SMT harts = `4` harts) in **seconds of wall-clock time** to validate `Sv32` virtual memory, `RV32A` spinlocks, `CLINT` timer/IPI ticks, `PLIC` multi-hart IRQs, and console/framebuffer/network drivers under real preemptive multitasking.
- **Stage 9C — Full Linux (OpenSBI + Linux Kernel + BusyBox / Buildroot) + Verilator State Checkpointing:**
  - Boot mainline **32-bit RISC-V Linux (`RV32IMAFD`, `Sv32`)** with Device Tree (`.dtb`), OpenSBI, Linux `fbdev`/`drm` driver (Phase 8 GPU), USB HID driver, and RMII Ethernet driver (`ping`, `telnet`/`nc`, interactive BusyBox shell in the SDL2 GPU terminal or host PTY).
  - Add **Verilator `--savable` snapshot/checkpointing** right after kernel boot so interactive Linux sessions launch in **< 2 seconds** instead of re-waiting for boot!

---

## User Review Required

> [!IMPORTANT]
> **Host Simulation Acceleration Strategy (Making Interactive Linux Usable Without an FPGA):**
> 1. **Verilator Multi-Threading + PGO:** Compile `VRISCV_SoC_Top` with `--threads <N> -O3 -march=native --x-assign fast --x-initial fast` and disable VCD tracing during interactive runs (`--vcd` toggled on-demand via hotkey/signal).
> 2. **Post-Boot Checkpointing (`--savable`):** Boot Linux once (headless, maximum host speed, ~10–25 min wall-clock) and automatically dump `linux_shell_ready.ckpt` when `/sbin/init` prints the prompt. Every subsequent interactive session restores the checkpoint in ~1–2 seconds.
> 3. **Optional Fast-Forward / Hybrid Mode:** Support both `--display-decimate N` (refresh SDL2 on VSYNC or every `N` frames) and Phase 6's Stage A Hybrid (`1×` RTL + `(N-1)×` ISS) mode for rapid kernel/driver bring-up before full-RTL checkpoint capture.

> [!NOTE]
> **Physical Design Scope for Phase 9 (No RTL Area Penalty):**
> Phase 9 adds **zero new synthesizable RTL** unless OS bring-up exposes an architectural bug (e.g., `CSR_File` edge case, `Sv32` fault priority, or `PLIC`/`CLINT` spec quirk). All device wrappers live strictly in `verif/System/devices/` in C++, exercising the **exact physical top-level Sky130 pins** (`hyper_*`, `rmii_*`, `ulpi_*`, `dpi_*`, `uart_*`, `gpio_*`).

---

## Architecture Overview

```mermaid
flowchart LR
    subgraph RTL["Verilated Sky130-Ready RTL (VRISCV_SoC_Top)"]
        SOC["Dual/Quad-Core 2-Way SMT OoO<br/>Private L2 • Shared L3 • RV32A/HTM<br/>HyperRAM • RMII • ULPI • Hybrid GPU"]
    end

    subgraph Sim["verif/System/ C++ Host Emulation Wrappers (--threads + --savable)"]
        HYP_M["HyperRamModel<br/>(64 MB Host RAM + ELF/Bin/DTB Loader)"]
        DPI_M["DpiSdlDisplay<br/>(RGB/HSYNC/VSYNC -> SDL2 Texture)"]
        ULPI_M["UlpiHidDevice<br/>(SDL2 Key/Mouse -> USB 2.0 HID Packets)"]
        RMII_M["RmiiTapBridge<br/>(RMII 50 MHz <-> Linux /dev/net/tun TAP0)"]
        UART_M["UartPtyBridge<br/>(UART TX/RX <-> Interactive Host Terminal)"]
        CKPT["CheckpointManager<br/>(Verilator Save/Restore Snapshots)"]
    end

    subgraph Host["Linux Host Environment"]
        WIN["SDL2 Window<br/>(Live Display + Keyboard + Mouse)"]
        TERM["Host Terminal / PTY<br/>(Serial Console)"]
        NET["Host Network Stack<br/>(tap0: ping / ssh / http)"]
    end

    SOC <-->|"hyper_* (12p DDR)"| HYP_M
    SOC -->|"dpi_* (RGB+Sync)"| DPI_M --> WIN
    WIN -->|"Key/Mouse Events"| ULPI_M <-->|"ulpi_* (12p 60MHz)"| SOC
    SOC <-->|"rmii_* (9p 50MHz)"| RMII_M <--> NET
    SOC <-->|"uart_tx/rx"| UART_M <--> TERM
    SOC <--> CKPT
```

---

## Proposed Changes

### Stage 9A: Pin-Accurate C++ Device Wrappers & Bare-Metal Graphical Shell

#### [NEW] `verif/System/devices/hyperram_model.hpp`
- Cycle-accurate C++ slave matching `HyperRAM_AXI.sv` (`ck_p/ck_n`, `cs_n`, `rwds`, `dq[7:0]`), backed by a flat `64 MB` host `std::vector<uint8_t>` with ELF/binary/DTB pre-loading (`--kernel`, `--dtb`, `--initrd`) and configurable refresh collision latency.

#### [NEW] `verif/System/devices/dpi_sdl_display.hpp`
- Samples `dpi_pclk`, `dpi_hsync`, `dpi_vsync`, `dpi_de`, and `dpi_rgb` from `VRISCV_SoC_Top`, reconstructs the framebuffer, and presents it in an **SDL2 window** (with `--headless` + PNG/PPM frame-capture mode for automated CI).

#### [NEW] `verif/System/devices/ulpi_hid_model.hpp`
- Implements a **pin-level ULPI USB 2.0 PHY + Virtual USB Hub** hosting a standard **USB HID Boot Keyboard** (`EP1 IN`) and **USB HID Boot Mouse** (`EP2 IN`). Translates live SDL2 `SDL_KEYDOWN`/`SDL_MOUSEMOTION`/`SDL_MOUSEBUTTONDOWN` events into real USB HID reports pulled by `USB_ULPI_Host_AXI.sv`.

#### [NEW] `verif/System/devices/rmii_tap_bridge.hpp` & `verif/System/devices/uart_pty_bridge.hpp`
- **`RmiiTapBridge`:** Implements a 50 MHz RMII PHY + MDIO register stub bridged to a Linux **`tap0`** interface (or loopback pcap file in sandboxed CI), enabling real `ping`/UDP/TCP between the Linux host and the Verilated RISC-V SoC!
- **`UartPtyBridge`:** Connects `uart_tx`/`uart_rx` to a host POSIX PTY (or raw stdin/stdout) for zero-overhead interactive console access.

#### [MODIFY] `verif/System/RISCV_SoC_sim.cpp` & `scripts/run_sys_sim.py`
- Refactor `RISCV_SoC_sim.cpp` to support both **CI regression mode** (legacy `--hex`/`--tohost` tests `01`–`18`, zero SDL2 dependency) and **interactive emulator mode** (`--interactive --sdl --tap tap0 --save-ckpt <file> --load-ckpt <file>`).

#### [NEW] `software/baremetal_gui/`
- Compact bare-metal C microkernel/demo (`fb_shell.c`): renders a live terminal + movable mouse cursor + 2D GPU blitter + 4-lane shader demo window via `GPU_Top`, receives SDL2 keyboard/mouse events via `USB_ULPI_Host_AXI`, and replies to ARP/ICMP `ping` via `Ethernet_RMII_AXI`.

---

### Stage 9B: `xv6-riscv` (RV32IMAFD SMP) Bring-Up

#### [NEW] `software/xv6_port/`
- Target a clean 32-bit `Sv32` SMP `xv6` build (configured with `NCPU = 4` for Dual-Core 2-way SMT, `UART_AXI` console, `CLINT_AXI` timer/IPI, `PLIC_AXI` multi-hart IRQ routing, and a `/dev/fb0` GPU framebuffer + `/dev/input` USB HID driver).
- Validates:
  - Multi-hart `Sv32` page tables + `SFENCE.VMA` TLB shootdowns across cores.
  - `RV32A` spinlocks + optional Phase 7B HTM-accelerated mutex microbenchmark (`htmbench`).
  - Preemptive process scheduling, `fork`/`exec`/`pipe`, and interrupt-driven console/HID I/O — all booting to an interactive `xv6` shell in **seconds** of wall-clock time!

---

### Stage 9C: Full Linux (`OpenSBI` + `Linux RV32` + `BusyBox`) & Checkpointing

#### [NEW] `software/linux/`
- **Device Tree (`riscv_soc.dts` → `.dtb`):** Declares `cpus` (`4` or `8` `rv32imafd` `Sv32` harts), `clint@2000000`, `plic@c000000`, `memory@80000000` (`64 MB`), `uart@10000000`, `ethernet@20000000`, `usb@20010000`, and `gpu-fb@30000000`.
- **Firmware & Kernel Build Scripts (`build_linux.sh`):**
  - Builds **OpenSBI** (`PLATFORM=generic`, `FW_PAYLOAD`) + **Linux 6.x (`ARCH=riscv`, `CONFIG_ARCH_RV32I=y`, `CONFIG_SMP=y`, `CONFIG_MMU=y`)** + minimal **Buildroot/BusyBox `initramfs`** (eliminating slow disk I/O during initial bring-up) + simple platform drivers for `UART_AXI`, `Ethernet_RMII_AXI`, `USB_ULPI_Host_AXI`, and `GPU_Display_DPI` (`simplefb` / custom `fbdev`).
- **Verilator Checkpointing (`--savable`):**
  - `CheckpointManager` hooks into `VerilatedSave` / `VerilatedRestore` alongside `HyperRamModel` RAM dump so a fully booted Linux shell (`root@riscv-soc:~#`) can be snapshotted once and resumed interactively in `< 2` seconds.

---

## Sky130 Physical Design Correlation (Post-Silicon-Style Validation)

Even though Phase 9 executes in C++ Verilator without an FPGA, it serves as the **final full-system signoff loop** for your Sky130 layout:
1. **Exact Pin-Level Parity:** All Phase 9 C++ wrappers connect strictly to the **synthesizable top-level I/O pins** defined in `LibreLane/constraints/RISCV_SoC_Top_pins.cfg` (`hyper_*`, `rmii_*`, `ulpi_*`, `dpi_*`, `uart_*`, `gpio_*`), verifying that every CDC FIFO (`100 MHz` ↔ `50 MHz` RMII / `60 MHz` ULPI / `25–50 MHz` DPI / `100 MHz` DDR HyperRAM) handles real asynchronous traffic without metastability or underrun.
2. **Workload-Driven Power & PPA Profiling:** Capture real Linux/GUI instruction mixes, L1/L2/L3 miss rates, and GPU DMA burst profiles from Verilator toggle/perf counters (`mcycle`, `minstret`, `mhpmcounter3-4`) to feed realistic activity factors (SAIF/VCD windows) back into OpenSTA power analysis for the final Sky130 GDSII signoff!

---

## Verification Plan

### Automated Tests (Headless CI)
1. **Stage 9A Automated Smoke:** `./flow.py sys-sim --bin software/baremetal_gui/fb_shell.bin --headless --inject-hid script.json --dump-frame out.ppm` → verifies boot in `< 200k` cycles, HID cursor move + keypress echoed to framebuffer, golden frame CRC match, and loopback ICMP ping reply.
2. **Stage 9B Automated `xv6` Regression:** Headless `RISCV_SoC_sim` boots `xv6`, injects `usertests` subset + `htmbench` over `UartPtyBridge`, asserts zero kernel panics and `ALL TESTS PASSED`.
3. **Stage 9C Automated Linux Boot & Checkpoint Verification:** Headless run boots OpenSBI → Linux → BusyBox init, saves `linux_ready.ckpt`, restores in a fresh process, executes `uname -a && cat /proc/cpuinfo && ping -c 2 10.0.2.1`, and checks exit code `0`.

### Manual Interactive Verification
- Launch `./verif/System/RISCV_SoC_sim --load-ckpt linux_ready.ckpt --sdl --tap tap0`, type commands in the SDL2 graphical terminal using the host keyboard/mouse, run the 2D/shader GPU demo, and `ping` the emulated RISC-V SoC from a host Linux shell.
