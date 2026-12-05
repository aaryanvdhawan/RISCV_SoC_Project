# Black-Box Design Verification Report: `UART_AXI` (`Top_Level`)

## 1. Verification Artifacts & References
- **Specification Source**: `docs/rtl_docs_db/Top_Level/UART_AXI.json`
- **Layered C++ Testbench**: `verif/Top_Level/UART_AXI/UART_AXI_tb.cpp`
- **Representative I/O Trace**: `verif/Top_Level/UART_AXI/UART_AXI.trace` (seed `0x6CDC265E`)
- **Regression Summary JSON**: `verif/Top_Level/UART_AXI/build/regress/summary.json`
- **Coverage Database**: `verif/coverage_db.json`

---

## 2. Testbench Architecture & Test Plan

The testbench (`verif/Top_Level/UART_AXI/UART_AXI_tb.cpp`) implements the mandatory 4-layer black-box DV architecture derived exclusively from `docs/rtl_docs_db/Top_Level/UART_AXI.json`:

1. **Generator (`UART_AXI_Generator`)**:
   - **Phase 1 (Reset Defaults)**: Synchronous active-high reset followed by reads of `TXDATA`, `RXDATA`, `STATUS`, `BAUD_DIV` (`16'd867`), and `CTRL` (`0`).
   - **Phase 2 (Register RW, Byte Strobes, Zero-Strobe & Unmapped RAZ/WI)**: Tests `wstrb=0x0` no-op writes, byte-strobed `BAUD_DIV` (`wstrb=0x1`, `0x2`, `0x3`, `0xC`), `CTRL` bit-masking (`[4:0]`) and non-byte-0 strobes, ignored `RXDATA` writes, and unmapped offsets (`+0x14`, `+0xFFFC`) returning `0` with `OKAY`.
   - **Phase 3 (TX FIFO Full/Overflow & 8N1 Framing)**: Fills 16-entry TX FIFO with `tx_en=0`, verifies `tx_full=1` on `STATUS[0]` and `TXDATA[31]`, drops 17th push, enables `tx_en=1`, and verifies exact LSB-first 8N1 serialization at `baud_div = 0` and `1` across corner bytes (`0x00`, `0xFF`, `0x55`, `0xAA`, `0x01`, `0x80`, etc.).
   - **Phase 4 (External RX Path, Glitch Rejection, Framing Error, Overrun & W1C)**: Tests `rx_en=0` ignore, false-start glitch rejection (`RX_START -> RX_IDLE`), bad stop-bit framing error drop, valid 8N1 reception at `baud_div = 0` and `1`, 16-byte RX FIFO fill + 17th-byte `rx_overrun` set, non-W1C / zero-strobe non-clear, and `STATUS[5]` W1C clear.
   - **Phase 5 (Internal Loopback)**: Enables `CTRL.loopback=1` at `baud_div = 0` and `2` while injecting conflicting external `uart_rx` traffic to confirm `uart_rx` is ignored and TX bytes loop back cleanly through the 2-FF synchronizer into RX FIFO.
   - **Phase 6 (Interrupt Matrix)**: Sweeps `CTRL.tx_irq_en`, `CTRL.rx_irq_en`, `tx_empty`, and `rx_empty` combinations, checking `uart_irq` on every cycle.
   - **Phase 7 (AXI4 INCR Bursts, Backpressure & Concurrent R+W)**: 5-beat INCR read burst with `rready` stalls, 2-beat INCR write burst with `wvalid`/`bready` stalls, and simultaneous AXI Read + Write issued on the same cycle.
   - **Phase 8 (Seeded Constrained-Random Full-Duplex Stress + Mid-Flight Reset)**: Randomized baud dividers, AXI single/burst R/W, concurrent R+W, random `wstrb`, backpressure, external RX frames/glitches/framing errors, unmapped accesses, and a mid-flight synchronous reset with post-reset recovery checks.
2. **Driver (`UART_AXI_Driver`)**: Independently drives AXI4 Read, AXI4 Write, external 8N1 `uart_rx`, and `reset` with monotonically increasing `seq_id`.
3. **Passive Monitors (`UART_AXI_InMonitor`, `UART_AXI_OutMonitor`)**: Strictly `const VUART_AXI_dv*` pin-level observers enforcing AXI4 master and slave channel payload stability rules (`VALID && !READY`).
4. **Checker / Scoreboard (`UART_AXI_Checker`)**: Spec-derived cycle-accurate Golden Reference Model (including registered `r_rdata_q` latched on `AR` handshake and non-last `R` handshakes per updated `r_state_t` spec) verifying every DUT output pin (`bus_arready`, `bus_rvalid`, `bus_rdata`, `bus_rresp`, `bus_rlast`, `bus_awready`, `bus_wready`, `bus_bvalid`, `bus_bresp`, `uart_tx`, `uart_irq`) on every clock cycle.

---

## 3. Final Multi-Seed Regression & Coverage Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run UART_AXI --num-seeds 10 --vcd-on-fail
```

| Metric | Result |
| :--- | :--- |
| **Overall Status** | **PASS** |
| **Seeds Passed / Run** | `10 / 10` (`100%`) |
| **Total Sequences Verified** | `3,222` across 10 seeds (plus `365` on re-verified seed `0x6CDC265E`) |
| **Functional Golden-Model Pin Checks** | **100% PASS** (`0` mismatches) |
| **AXI4 Protocol Stability Checks** | **100% PASS** (`0` violations) |
| **Functional Coverage** | `36 / 36` bins goal-met (`100%`) |

### Per-Seed Summary

| Seed | Status | Sequences Verified | Wall Time |
| :--- | :--- | :---: | :---: |
| `0xE8944CD9` | PASS | 308 | 0.02s |
| `0xF3964A88` | PASS | 373 | 0.02s |
| `0xCA89E23B` | PASS | 289 | 0.03s |
| `0x4618DE39` | PASS | 329 | 0.02s |
| `0x403573C3` | PASS | 336 | 0.03s |
| `0xA527A075` | PASS | 306 | 0.02s |
| `0x5051A36A` | PASS | 319 | 0.02s |
| `0x54C7B4CB` | PASS | 350 | 0.02s |
| `0x35C4D1DA` | PASS | 317 | 0.02s |
| `0xE4A2B774` | PASS | 295 | 0.02s |
| `0x6CDC265E` *(repro seed)* | PASS | 365 | 0.02s |

---

## 4. Resolved Black-Box DV Findings

### Finding #1 (RESOLVED): AXI4 Read Channel `bus_rdata` Stability Under `bus_rvalid && !bus_rready`
- **Initial Failure**: Previously failed 10/10 seeds (e.g., seed `0x6CDC265E`, `SEQ#0123`, Cycle `1530`) because combinational `bus.rdata` mutated while `bus.rvalid=1 && bus.rready=0` during concurrent AXI writes or UART TX/RX state transitions, violating AMBA AXI4 Section A3.2.1.
- **Resolution Verified**: After updating `r_state_t` in `docs/rtl_docs_db/Top_Level/UART_AXI.json` and the DUT to register `r_rdata_q` on the `AR` handshake (and non-last `R` handshakes), the updated Golden Reference Model and passive AXI4 stability monitors pass **10/10 randomized seeds** plus the exact prior failing seed `0x6CDC265E` (`365/365` sequences, `2,492/2,492` cycle pin checks, `0` failures, `36/36` coverage bins).
