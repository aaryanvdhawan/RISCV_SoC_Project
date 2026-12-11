# Step 2.5 (Phase 2.5) — `RISCV_SoC_Top` 100 MHz Critical Path Optimization Plan

> **Target:** Close `RISCV_SoC_Top` at **`100 MHz` (`10.0 ns`) @ `nom_tt_025C_1v80`** with clean hold across all 9 Sky130 PDK corners and zero DRC/LVS violations, before starting Phase 3 (`L2_Cache` + `Sv32` VM).
> **Baseline:** `RUN_2026-12-05_23-49-23` (Mid-PnR + CTS, pre-ResizerTiming) — `15.07 ns` (`66.34 MHz`), Setup WNS = `-7.788 ns`, TNS = `-7,304.6 ns`, `2,983` violating paths, `156.6k` stdcells (`1.283 mm²`), `7` SRAM macros (`0.997 mm²`), `4.20 mm²` die.

---

## 1. Root-Cause Breakdown of Sub-100 MHz Paths

| Priority | Path Family | Violations | Worst Slack | Root Cause | Fix Type |
| :---: | :--- | :---: | :---: | :--- | :--- |
| **P0** | `l1_dcache_inst.u_tag_sram` (`negedge`) → `l1_icache_inst.way_tag_q` / `u_data_sram/addr0` | `2,447` (82%) | **`-7.788 ns`** | Sky130 OpenRAM `dout0` launches on `negedge clk` (`5.0 ns`); combinational `hit` → `dcache_stall` → `stall_IF` → `next_pc_IF` → `L1I` crosses die in a `5.0 ns` half-cycle (`12.8 ns` actual) | **RTL (`L1D_Cache_64.sv`)** + SRAM grouping |
| **P1** | `csr_addr_MEM` → `CSR_File` → `Forward_Data_MEM` → `rv32m_unit.p_ll_q` | `~246` (8%) | **`-3.811 ns`** | Combinational `CSR_File` read mux in `MEM` forwards (`ResultSrc_MEM == 3'b101`) directly into `EX` `RV32M` 17×17 partial-product multiplier (~61 logic levels) | **RTL (`RISCV_Core.sv` + `HazardUnit.sv`)** |
| **P2** | `fpu_unit.fma_inst.b_norm_q/a_norm_q` → `mul_row_a/c` & `acu_inst.i2f_abs` → `shift_amt_q` | `~198` (7%) | **`-3.116 ns`** / `-1.745 ns` | Pre-resizer; `FPU` already closes `100+ MHz` post-`ResizerTimingPostCTS` | **Flow (Tier 2 Resizer + ABC sizing)** |
| **P3** | Async peripheral I/O (`gpio_in`, `uart_rx`, `pwm_out`, `m_axi_*`) | `36` hold / `1` setup | `-0.329 ns` / `-1.290 ns` | Generic `base.sdc` applied `2.0 ns` I/O delay to asynchronous peripheral ports | **Done** (`RISCV_SoC_Top.sdc` + `RISCV_SoC_Top_pins.cfg`) |

---

## 2. Workstream 1 — Break `L1D_Cache_64` Tag SRAM Half-Cycle Path (`-7.788 ns`)

### Problem
In `rtl/Memory/L1D_Cache_64.sv` (lines 168–202, 569–573):
- `u_tag_sram` (`sky130_sram_704b_1rw_88x64`) latches `addr` on `posedge clk` and launches `tag_dout` on **`negedge clk` (`5.0 ns`)**.
- In `state == TAG_CHECK`, `hit_ways` and `hit` are computed combinationally from `tag_dout` and immediately drive `dcache_stall = !hit`, which ripples through `l1_stall` → `HazardUnit` → `stall_IF` → `next_pc_IF` → `L1I_Cache` SRAM address/tag capture on `posedge clk` (`10.0 ns`).

### Solution: Registered Tag-Compare / Hit-Response Stage (`TAG_CHECK` → `TAG_RESP`)
1. **Split `TAG_CHECK` into two clean single-cycle stages** in `rtl/Memory/L1D_Cache_64.sv`:
   - **`TAG_CHECK` (cycle 1 after `IDLE`)**:
     - `u_tag_sram` (`negedge`, `5.0 ns`) feeds ONLY local 4× 22-bit tag comparators (`hit_ways`, `hit`, `hit_way_idx`) and `victim_way` / `evict_tag` muxes, which are **registered at `posedge clk`** into `hit_ways_q`, `hit_q`, `hit_way_idx_q`, `victim_way_reg`, `evict_tag_reg`.
     - Capture the 4-way speculative Data SRAM outputs (or re-read/hold `sram_dout` into a single 64-bit `hit_rdata_q` selected by `hit_ways` at `posedge clk` — wait: check timing of 4:1 64-bit mux from `sram_dout` (`5.0 ns`) + `hit_ways` (`~1.5 ns` after `5.0 ns`) = `~2.5 ns` total vs `5.0 ns` half-cycle → plenty of margin, AND `cpu_read_data` becomes a **pure flop output**!).
     - `dcache_stall` in `TAG_CHECK` is unconditionally `1'b1` (pure FSM state decode — **zero dependence on `tag_dout`!**).
     - Next state:
       - If `hit` and `!req_write_en_reg` (read hit): transition to `TAG_RESP` (1 cycle where `dcache_stall = 1'b0` and `cpu_read_data = hit_rdata_q`).
       - If `hit` and `req_write_en_reg` (write hit): perform the Data SRAM masked write during `TAG_RESP` (using registered `hit_way_idx_q`) and deassert `dcache_stall = 1'b0` in `TAG_RESP`! *(Bonus: this also breaks the half-cycle `u_tag_sram.dout0 -> sram_we_n / sram_cs_n` path into the 4 Data SRAMs!)*
       - If `!hit` (miss): transition directly to `VB_CAP_0` (if dirty victim) or `AXI_AR_START` (if clean/invalid victim), keeping `dcache_stall = 1'b1`.
   - **`TAG_RESP` (cycle 2 after `IDLE`, hit completion)**:
     - `dcache_stall = 1'b0` (pure `posedge clk` flop decode → full `10.0 ns` cycle to `HazardUnit` → `L1I_Cache`!).
     - `cpu_read_data = hit_rdata_q` (pure `posedge clk` flop output!).
     - Transitions back to `IDLE` on the next `posedge clk` (or accepts back-to-back request if desired; returning to `IDLE` matches existing 1-cycle-return contract cleanly).
2. **Expected Timing & Performance Impact**:
   - Eliminates **all 2,447** `u_tag_sram -> L1I_Cache` half-cycle violations (`-7.788 ns` → `> +2.0 ns` slack).
   - Also eliminates any `u_tag_sram -> Data SRAM we_n` half-cycle path on store hits.
   - Cacheable L1D hit latency changes from `2` cycles → `3` cycles (minimal in-order IPC delta; hidden in Phase 4 OoO).
3. **Documentation & Verification**:
   - Sync `docs/rtl_docs_db/Memory/L1D_Cache_64.json` via `sv-doc-gen` (`sync --modified` + `check L1D_Cache_64 --stamp`).
   - Run Clean-Room C++ DV via `clean_dv_workflow.py` (`module: "L1D_Cache_64"`, `mode: "update"`, `num_seeds: 10`).

---

## 3. Workstream 2 — Break `csr_addr_MEM` → `CSR_File` → `RV32M` Path (`-3.811 ns`)

### Problem
In `rtl/Top_Level/RISCV_Core.sv` (line 867):
- `Forward_Data_MEM` muxes `3'b101: Forward_Data_MEM = csr_rdata_MEM;` combinationally from `CSR_File` into `EX` operand forwarding (`srcA_EX` / `srcB_EX`), stacking the `CSR_File` read mux + `Forward_Data_MEM` mux + `forwardA/B_EX` mux + `RV32M` 17×17 partial-product multiplier (`p_ll_q`) into a single `10.0 ns` cycle (~61 logic levels, `15.67 ns` arrival).

### Solution: Treat CSR Reads as Load-Use Hazards (1-Cycle Stall, Forward from `WB` Flop)
1. **`rtl/Top_Level/RISCV_Core.sv`**:
   - Change `is_load_EX` input to `HazardUnit` from `(ResultSrc_EX == 3'b001)` to `(ResultSrc_EX == 3'b001) || (ResultSrc_EX == 3'b101)` (or add a dedicated `is_csr_read_EX` port on `HazardUnit` for clarity).
   - Remove `3'b101: Forward_Data_MEM = csr_rdata_MEM;` from the `Forward_Data_MEM` `case` statement (any consumer of a CSR read is stalled 1 cycle in `ID` and receives the registered `csr_rdata_WB` cleanly from `MEM/WB` via `forward*_EX == 2'b01`).
2. **`rtl/Top_Level/HazardUnit.sv`** (if adding explicit `is_csr_read_EX` port, or updating comment on `is_load_EX`):
   - Keep `int_load_use_hazard` triggering whenever `(is_load_EX || is_csr_read_EX)` matches `rs1_ID` or `rs2_ID` (with `RegWrite_EX && rd_EX != 5'd0`).
3. **Expected Timing & Performance Impact**:
   - Eliminates **all ~246** `csr_addr_MEM -> rv32m_unit.p_ll_q` violations (`-3.811 ns` → `> +2.0 ns` slack).
   - Adds 1 stall cycle only when an instruction immediately following a `CSR*` instruction reads its `rd` (negligible IPC impact).
4. **Documentation & Verification**:
   - Sync `HazardUnit` / `RISCV_Core` JSON specs via `sv-doc-gen`.
   - Run `./flow.py verilator lint`, `CCACHE_DISABLE=1 ./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv --no-vcd`, and `./flow.py sys-sim --all-modes` (must pass **27/27**, specifically checking `07_privileged_traps`, `08_clint_plic_irq`, `09_mmio_peripherals`).

---

## 4. Workstream 3 — Physical Floorplan, Pin Order & Custom SDC Validation

1. **Already Staged**:
   - Grouped inward-facing SRAM macro placement in `scripts/run_librelane.py` (all 5 `L1D` macros clustered in South bay with `FS`/`N` inward pins; 2 `L1I` macros on North edge with `N` inward pins).
   - Bus-grouped pin placement in `LibreLane/constraints/RISCV_SoC_Top_pins.cfg` (`#E` AXI4, `#W` `clk`/`reset`/`start` + GPIO, `#N` UART/SPI/PWM).
   - Asynchronous peripheral I/O exemptions in `LibreLane/constraints/RISCV_SoC_Top.sdc`.
2. **Pre-RTL & Post-RTL Tier 1 Checkpoints**:
   - Run Tier 1 before RTL edits (optional A/B check of floorplan + pin order + SDC alone):
     ```bash
     ./flow.py librelane RISCV_SoC_Top --test --clock clk --tier1 --tag p2_5_fp_check
     ```
   - Run Tier 1 after Workstreams 1 & 2:
     ```bash
     ./flow.py librelane RISCV_SoC_Top --test --clock clk --tier1 --tag p2_5_rtl_fixed
     ```
   - **Gate to proceed to Tier 2**: Tier 1 pre-resizer WNS at `nom_tt` must be better than `-3.5 ns` with **only FPU/ACU paths remaining** (zero `u_tag_sram` or `csr_addr_MEM` violations).

---

## 5. Workstream 4 — Full 100 MHz Signoff Closure (Tier 2, 80W Plugged-In)

1. **Run Tier 2 (All 9 Corners, Full Optimization, Full GDSII)**:
   ```bash
   ./flow.py librelane RISCV_SoC_Top --test --clock clk --tier2 --tag p2_5_100mhz_signoff
   ```
2. **Optional Tuning if Residual Slack < 0 after First Tier 2**:
   - Inspect post-route `max.rpt` for any remaining FPU/ALU/AXI bottlenecks.
   - Adjust `PL_TARGET_DENSITY_PCT` (`50` → `55`–`60`) or tighten `DIE_AREA` (`2100 × 2000` → `1950 × 1850`) if stdcell utilization stays below `45%` and wire delay dominates.
   - Consider bumping WSL2 `memory=` in `%USERPROFILE%\.wslconfig` to `24GB`–`32GB` (if host has 32 GB+ RAM) to raise `STA_THREADS` from `3` → `6`.
3. **Acceptance Criteria**:
   - Post-PnR RC-extracted `nom_tt_025C_1v80` setup WNS `>= 0.00 ns` (**`>= 100.0 MHz`**).
   - Hold WNS `>= 0.00 ns` across all 9 Sky130 corners.
   - `0` DRC, `0` LVS, `0` antenna, `0` PDN violations.
   - Update `.agents/CONTEXT.md` (Section 3 PPA baseline) and mark Phase 2.5 complete in `docs/ROADMAP.md`.
