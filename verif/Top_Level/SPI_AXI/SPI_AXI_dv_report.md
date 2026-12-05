# Black-Box Design Verification Report: `SPI_AXI`

## 1. Verification Summary & Artifacts

| Field | Value |
| :--- | :--- |
| **Target Module** | `SPI_AXI` (`Top_Level`) |
| **Specification Source** | `docs/rtl_docs_db/Top_Level/SPI_AXI.json` & `docs/RTL_Documentation.pdf` |
| **Testbench Source** | `verif/Top_Level/SPI_AXI/SPI_AXI_tb.cpp` |
| **Representative Trace** | `verif/Top_Level/SPI_AXI/SPI_AXI.trace` (Seed `0xB726D64B`, 5,339 cycles) |
| **Regression Summary JSON** | `verif/Top_Level/SPI_AXI/build/regress/summary.json` |
| **Coverage Database** | `verif/coverage_db.json` |
| **Overall Status** | **PASS** (10 / 10 seeds passed, 0 failures) |
| **Total Sequences Verified** | **4,432** (across 10 randomized seeds) |
| **Functional Coverage** | **39 / 39 bins goal-met (100%)** |

---

## 2. Layered Black-Box Testbench Architecture

`verif/Top_Level/SPI_AXI/SPI_AXI_tb.cpp` implements the mandatory decoupled 4-component verification architecture derived strictly from `docs/rtl_docs_db/Top_Level/SPI_AXI.json`:

1. **Generator (`SPI_AXI_Generator`)**: Combines directed test phases (reset defaults, register RW/masking/strobes, all 4 SPI modes external & loopback, corner data patterns, `CLKDIV` sweep, busy-write ignore, simultaneous `spi_done` + `RXDATA` read priority, AXI4 INCR burst reads/writes, concurrent AXI R+W, mid-flight reset during `SPI_RUN`) with a seeded (`std::mt19937`) weighted constrained-random and negative/`DOC_ERROR` stimulus bank.
2. **Driver (`SPI_AXI_Driver`)**: Assigns monotonically increasing `seq_id` (`1, 2, 3, ...`) to each command, drives AXI4 slave channels (`ar*`, `rready`, `aw*`, `w*`, `bready`) with configurable handshake backpressure/delays, drives `reset`, and runs a mode-aware virtual SPI slave driving `spi_miso`.
3. **Passive Input & Output Monitors (`SPI_AXI_InMonitor`, `SPI_AXI_OutMonitor`)**: Strictly coupled only to `const VSPI_AXI_dv* dut`, sampling all physical input and output pins cycle-by-cycle with zero access to the Driver or Generator.
4. **Checker / Scoreboard (`SPI_AXI_Checker`)**: Implements an independent, cycle-accurate golden reference model of all three documented FSMs (`spi_state_t`, `r_state_t`, `w_state_t`) and all six registers (`TXDATA`, `RXDATA`, `STATUS`, `CTRL`, `CLKDIV`, `CS`), checking every AXI4 and SPI output pin on every active cycle and logging a cycle-collapsed, column-aligned trace to `verif/Top_Level/SPI_AXI/SPI_AXI.trace`.

---

## 3. Verification Plan & Functional Coverage Matrix

All **39 / 39** pre-registered black-box functional coverage bins met their target goals across the 10-seed regression:

| Category | Verified Scenarios & Coverage Bins | Status |
| :--- | :--- | :--- |
| **SPI Modes & Loopback** | Modes 0–3 (`CPOL`/`CPHA` combinations `spi/mode0`..`spi/mode3`), external full-duplex MISO (`spi/loopback_off`), internal MOSI→MISO loopback ignoring external `spi_miso` (`spi/loopback_on`) | Covered |
| **Clock Divider & Timing** | Exact `16 * (CLKDIV + 1)` transfer duration verified for `CLKDIV=0` (`spi/clkdiv_0`), reset default `CLKDIV=1` (`spi/clkdiv_1_default`), small dividers `2..12` (`spi/clkdiv_small`), and larger divider `15` (`spi/clkdiv_large`) | Covered |
| **Data Corner Patterns** | MSB-first shifting of `0x00`, `0xFF`, `0xAA`, `0x55`, `0x81`, `0x42`, and randomized bytes (`spi/data_00`, `spi/data_ff`, `spi/data_aa`, `spi/data_55`) | Covered |
| **Chip Select & Interrupts** | Active-low `spi_cs_n = ~CS[0]` assertion/deassertion (`spi/cs_assert`, `spi/cs_deassert`), `spi_irq = CTRL.irq_en && STATUS.rx_valid` assertion (`spi/irq_assert`), masking when `irq_en=0` (`spi/irq_masked_by_en`), and clearing on `RXDATA` read (`spi/irq_clear_on_rxread`) | Covered |
| **Critical Corner Cases** | `TXDATA` write while `SPI_RUN` ignored (`corner/tx_write_while_busy_ignored`), simultaneous `spi_done` and `RXDATA` read preserving `rx_valid=1` and latching new byte (`corner/simultaneous_spi_done_and_rxread`), and mid-flight synchronous reset during `SPI_RUN` (`corner/mid_flight_reset_spi_run`) | Covered |
| **AXI4 Slave Protocol** | All 6 registers (`axi/reg_txdata_rw`, `axi/reg_rxdata_r`, `axi/reg_status_r`, `axi/reg_ctrl_rw`, `axi/reg_clkdiv_rw`, `axi/reg_cs_rw`), multi-beat INCR burst read & write (`axi/burst_read`, `axi/burst_write`), concurrent independent R+W (`axi/concurrent_rw`), `rready`/`bready` backpressure & `wvalid` delays (`axi/backpressure_rready`, `axi/backpressure_bready`, `axi/wvalid_delay`) | Covered |
| **Negative / `DOC_ERROR`** | Zero-strobe write filtering (`neg/zero_wstrb_ignored`), byte-level `CLKDIV` partial strobes (`neg/partial_wstrb_clkdiv`), RO register writes ignored (`neg/ro_reg_write_ignored`), unmapped offsets RAZ/WI with `OKAY` (`neg/unmapped_raz_wi`), and upper reserved bit masking (`neg/reserved_bits_masked`) | Covered |

---

## 4. Multi-Seed Regression Results

Command executed:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run SPI_AXI --num-seeds 10 --vcd-on-fail --io-trace
```

| Seed | Verdict | Sequences Verified | Runtime |
| :--- | :--- | ---: | ---: |
| `0xB726D64B` | PASS | 416 | 0.03s |
| `0xCD7000DC` | PASS | 388 | 0.05s |
| `0x24F41E3A` | PASS | 546 | 0.05s |
| `0x0DDC3924` | PASS | 424 | 0.04s |
| `0xB172CD2D` | PASS | 476 | 0.05s |
| `0x8748691F` | PASS | 444 | 0.05s |
| `0x34483B57` | PASS | 438 | 0.04s |
| `0x1F8DCD0A` | PASS | 528 | 0.05s |
| `0xD8DB7D7D` | PASS | 372 | 0.04s |
| `0xA874C727` | PASS | 400 | 0.04s |
| **Total (10 / 10)** | **PASS** | **4,432** | **4.42s wall** |

---

## 5. Black-Box DV Findings

**None.** All 4,432 verified sequences and every cycle-accurate pin check across all 10 randomized seeds matched the documented specification in `docs/rtl_docs_db/Top_Level/SPI_AXI.json` with zero discrepancies.
