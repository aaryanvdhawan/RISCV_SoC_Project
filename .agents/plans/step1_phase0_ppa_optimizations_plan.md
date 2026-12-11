# Step 1 Implementation Plan: Surgical Phase 0 Closeout — Reusable-Block PPA Optimizations & 100 MHz SoC Baseline

## Goal Description

The floating-point unit (`FPU`) now closes **100 MHz** at `nom_tt_025C_1v80` (`+0.55 ns` setup slack post-PnR, `582.8k µm²` stdcells). Under the Iron Law and Amdahl's Law, that effort yields **0% full-chip $f_{\max}$ gain** until the remaining sub-100 MHz critical paths also close.

This plan targets **only reusable blocks and optimizations that survive into Phase 2 (Privileged), Phase 3 (L2/VM), Phase 4 (Out-of-Order), and Phase 5 (Dual-Core)**:

1. **`RV32M`**: Replace 4 parallel combinational 64-bit multipliers (`144.9k µm²`, `-5.23 ns` WNS) with **1 shared 2-cycle pipelined 33×33 signed multiplier**.
2. **`L1I_Cache`**: Eliminate the 389-fanout combinational tag-mux critical path (`-6.96 ns` WNS) by pre-reading the target set's tags/valids on `cpu_next_pc[8:4]` in parallel with the existing data SRAM lookahead read (zero port changes).
3. **`L1D_Cache_64` (Unchanged CPU Port List)**:
   - Decouple the 4-way 64:1 tag mux + 22-bit comparator from the SRAM `cs_n` setup critical path via **speculative all-way SRAM reads on loads** (directly preparing for Step 3 VIPT parallel TLB/SRAM lookup and Phase 4 OoO LSQ pipelined access).
   - Decouple dirty evictions (`AW`/`W`/`B`) from demand line refills (`AR`/`R`) with a **1-entry writeback victim buffer** (Read Priority over Writes).
4. **Reset Hygiene & Sky130 SRAM Macro Flow**: Keep synchronous resets strictly on control/valid/dirty/PLRU state (never bulk tag/data arrays) and restore clean Sky130 OpenRAM macro binding for a verified **100 MHz (`nom_tt_025C_1v80`) `RISCV_SoC_Top` PnR baseline**.

> [!IMPORTANT]
> **Explicitly Out of Scope (Throwaway-Work Protection):**
> - Deep micro-optimization of `RegFile`, `FP_RegFile` (`120.7k µm²`, `-8.55 ns`), and `HazardUnit` is skipped beyond basic synthesis/reset hygiene because Phase 4 (OoO) replaces them with a Physical Register File (`PRF`), Register Alias Table (`RAT`), `ROB`, and Wakeup/Select schedulers.
> - In-order EX-stage lookahead ports (`cpu_next_addr`/`cpu_next_rd_en`) on `L1D_Cache_64` are intentionally **omitted** because Phase 4's Load-Store Queue (LSQ) uses a pipelined `Req -> Resp` interface rather than deterministic EX lookahead.

---

## Approved Design Decisions

- **Multiplier Latency:** **2-cycle pipelined shared 33×33 signed multiplier** in `RV32M` (reusing existing `busy`/`valid` handshake; updating `RV32M` docs & black-box DV from `1c` to `2c` for `MUL*`).
- **`L1D_Cache_64` Interface:** **100% unchanged CPU port list** (no in-order lookahead ports; retains clean `IDLE -> READ_RESP` load handshake for future LSQ compatibility).
- **Target Signoff Corner:** **100 MHz (`10.0 ns` clock period) at `nom_tt_025C_1v80`** in Sky130 (matching the optimized `FPU`).

---

## Architecture Overview

```mermaid
flowchart LR
    subgraph EX["EX Stage (RISCV_Core)"]
        FWD["Fwd Muxes"] --> ALU["ALU (+1.33 ns)"]
        FWD --> RV32M["RV32M<br/>1x Shared 33x33 Mul (2c)<br/>+ SRT-4 Div"]
        FWD --> FPU["FPU (+0.55 ns)"]
        ALU -->|"pc_target_EX -> next_pc_IF"| L1I
    end

    subgraph MEM_IF["Cache Subsystems (100% Reusable into VIPT / OoO / Dual-Core)"]
        L1I["L1I_Cache (1KB 2-Way)<br/>Lookahead Data SRAM +<br/>Lookahead Tag/Valid Regs"]
        L1D["L1D_Cache_64 (4KB 4-Way)<br/>Speculative 4-Way Load Read +<br/>1-Entry Dirty Victim Buffer<br/>(Unchanged CPU Ports)"]
    end

    L1I -->|"32b AXI4"| AXI["AXI_Interconnect"]
    L1D -->|"64b AXI4"| AXI
    AXI --> EXT["External RAM / Future L2"]
```

---

## Proposed Changes

### Component 1: `RV32M` Shared 2-Cycle Pipelined Multiplier

Currently `rtl/Execute/RV32M.sv` (lines 15–23) infers four separate 64-bit combinational multiply trees in a `case (funct3)` block (`144,903 µm²`, `14,374` cells, `-5.23 ns` nom WNS).

#### [MODIFY] `rtl/Execute/RV32M.sv`
- Unify all four multiply variants (`MUL`, `MULH`, `MULHSU`, `MULHU`) into a **single 33×33 signed operand pair**:
  ```systemverilog
  logic mul_a_signed, mul_b_signed;
  assign mul_a_signed = (funct3 != 3'b011);                      // MUL, MULH, MULHSU
  assign mul_b_signed = (funct3 == 3'b000) || (funct3 == 3'b001); // MUL, MULH

  logic signed [32:0] op_a_ext, op_b_ext;
  assign op_a_ext = {mul_a_signed ? rs1[31] : 1'b0, rs1};
  assign op_b_ext = {mul_b_signed ? rs2[31] : 1'b0, rs2};
  ```
- Split the 33×33 multiplication across **2 cycles** (17×17 partial-product decomposition registered at Stage 0 $\to$ 64-bit final carry-propagate add + high/low word select at Stage 1):
  - Decompose `op_a_ext = {a_hi[16:0], a_lo[15:0]}` and `op_b_ext = {b_hi[16:0], b_lo[15:0]}`:
    - **Cycle 0 (Launch, `mul_start = start && !funct3[2] && !mul_active`)**: Compute and register `p_ll = a_lo * b_lo` (32b unsigned), `p_lh = a_lo * b_hi` (33b signed), `p_hl = a_hi * b_lo` (33b signed), `p_hh = a_hi * b_hi` (34b signed), plus `mul_hi_sel_q <= (funct3[1:0] != 2'b00)` and `mul_active <= 1'b1`. Drive `busy = 1'b1`, `valid = 1'b0`.
    - **Cycle 1 (`mul_active == 1`)**: Sum shifted partial products `prod_66 = p_ll + ((p_lh + p_hl) << 16) + (p_hh << 32)`, drive `result = mul_hi_sel_q ? prod_66[63:32] : prod_66[31:0]`, assert `valid = 1'b1`, `busy = 1'b0`, and clear `mul_active <= 1'b0`.
- **Expected PPA Impact:** Area drops from `144.9k µm²` to `~40–50k µm²` (`~65%` reduction); combinational delay drops from `10.98 ns` to `~4.8 ns` (`+3 ns` margin at 100 MHz `nom_tt`).
- **Pipeline Compatibility:** `RISCV_Core.sv` already stalls `IF`/`ID`/`EX` via `HazardUnit.busy_EX` and latches `m_ext_result_EX` when `is_rv32m_instr_EX && m_ext_valid` — zero changes needed in `RISCV_Core.sv` or `HazardUnit.sv`.

---

### Component 2: `L1I_Cache` Lookahead Tag Pre-Read

Currently `rtl/Fetch/L1_Instr_cache.sv` (lines 34–66) indexes the 2×32×23-bit tag FF array combinationally with `cpu_pc[8:4]` (`389` fanout, `-6.96 ns` pre-PnR WNS).

#### [MODIFY] `rtl/Fetch/L1_Instr_cache.sv`
- Add registered lookahead tag & valid shadows synced to `cpu_next_pc[8:4]` (identical timing domain to `sram_sp_32x128`'s existing lookahead read):
  ```systemverilog
  logic [4:0]  next_index;
  assign next_index = cpu_next_pc[8:4];

  logic [22:0] way_tag_q   [0:WAYS-1];
  logic        way_valid_q [0:WAYS-1];

  always_ff @(posedge clk) begin
      if (reset) begin
          for (int w = 0; w < WAYS; w++) begin
              way_tag_q[w]   <= 23'b0;
              way_valid_q[w] <= 1'b0;
          end
      end else if (state == COMPARE || state == ALLOCATE) begin
          for (int w = 0; w < WAYS; w++) begin
              // Forward newly allocated line if ALLOCATE writes the exact set being pre-read
              if (state == ALLOCATE && (w[0] == target_way) && (next_index == miss_index)) begin
                  way_tag_q[w]   <= miss_tag;
                  way_valid_q[w] <= 1'b1;
              end else begin
                  way_tag_q[w]   <= tags[w][next_index];
                  way_valid_q[w] <= valid[w][next_index];
              end
          end
      end
  end
  ```
- Replace combinational array indexing in hit detection:
  ```systemverilog
  assign hit_ways[0] = way_valid_q[0] && (way_tag_q[0] == tag);
  assign hit_ways[1] = way_valid_q[1] && (way_tag_q[1] == tag);
  ```
- **Reset Hygiene:** Keep reset strictly on `valid[0:1][0:31]` (64 bits), `way_valid_q`, and FSM state (never bulk `tags`).
- **Expected PPA Impact:** `cpu_pc[8:4]` fanout drops from `389` to `< 8`; `COMPARE`-stage `cpu_pc` $\to$ `cpu_instr_out` delay drops to `~2.5 ns`. Zero extra stall cycles, zero port changes.

---

### Component 3: `L1D_Cache_64` Speculative All-Way Load Read + 1-Entry Writeback Victim Buffer

Currently `rtl/Memory/L1D_Cache_64.sv` (lines 166–355):
1. Gates `sram_cs_n[hit_way_idx]` behind combinational 4-way tag comparison (`if (hit)`), placing the 64:1 tag mux + 22-bit comparator directly on the SRAM chip-select setup path.
2. Blocks `AXI_AR_START` demand line refills until the entire dirty eviction (`AXI_AW_START -> AXI_W_WAIT -> AXI_B_WAIT`) finishes.

#### [MODIFY] `rtl/Memory/L1D_Cache_64.sv` *(Zero CPU Port Changes)*
1. **Speculative All-Way SRAM Read on Loads (Timing + Step 3 VIPT Prep):**
   - In `IDLE`, whenever `cpu_req_valid && !cpu_write_en`, assert `sram_cs_n[0:3] = 1'b0`, `sram_we_n[0:3] = 1'b1`, and `sram_addr[0:3] = {index, offset}` **unconditionally across all 4 ways** in parallel with tag comparison!
     - On a **Load Hit**: `hit_way_reg <= hit_way_idx` transitions to `READ_RESP` where `cpu_read_data = sram_dout[hit_way_reg]` is already ready (same clean `2c` load-hit handshake, with tag comparison completely removed from the SRAM `cs_n` setup path).
     - On a **Load Miss**: the speculative SRAM read result is simply discarded as the FSM enters victim capture / refill.
   - *(On a Store Hit, check mid-PnR timing on `hit -> sram_we_n[hit_way_idx]`; if tag-to-`we_n` is tight at 100 MHz, optionally pipeline store hits into a 2-cycle `Tag-Check -> SRAM-Write` state, which also matches standard OoO LSQ store-drain pipelines.)*
2. **1-Entry Writeback Victim Buffer (Read Priority Over Writes, Lecture 8–9 §6.2 & 9–10 §7.2):**
   - Add a decoupled 128-bit victim buffer + independent AW/W/B writeback FSM:
     ```systemverilog
     logic                  vb_valid;
     logic [ADDR_WIDTH-1:0] vb_addr;
     logic [127:0]          vb_data;
     ```
   - On a dirty miss in `IDLE`:
     - If `vb_valid == 1'b1` (previous eviction still draining over AXI), stall in `WAIT_VB` until the prior `BVALID && BREADY` clears `vb_valid`.
     - Capture both 64-bit beats of `victim_way` from SRAM locally into `vb_data` (`VB_CAP_0 -> VB_CAP_1`, 2 local SRAM cycles), latch `vb_addr <= {evict_tag, index, 4'b0}`, and assert `vb_valid <= 1'b1`.
     - Immediately transition the main refill FSM to **`AXI_AR_START`** so the demand refill executes **in parallel** while the independent victim-buffer FSM drains `AW`/`W`/`B` over AXI4's separate write channels!
   - **Coherency Guard (Critical!):** Before asserting `m_axi_arvalid` in `AXI_AR_START`, check `!(vb_valid && (vb_addr == m_axi_araddr))`. If the new miss targets the exact line currently sitting in the victim buffer, wait for `vb_valid` to clear before issuing `AR` (preventing stale reads from RAM — Lecture 9–10 §7.2).
   - **No changes required in `RISCV_Core.sv`!** The CPU port list remains 100% identical.
3. **Reset Hygiene:** Keep synchronous reset strictly on `valid`, `dirty`, `plru`, `vb_valid`, and FSM control registers (never `tags` or `vb_data`).

---

### Component 4: Sky130 OpenRAM Macro Integration & Full-SoC 100 MHz PnR Flow

Currently `LibreLane/RISCV_SoC_Top_PD/test_run/config.yaml` references removed `rtl/PD/` wrappers, while `rtl/Memory/sram_macros_behav.sv` provides behavioral SRAMs for simulation.

#### [NEW] `rtl/Memory/sram_macros_sky130.sv`
- Synthesis-only wrapper exposing the exact same `sram_sp_32x128` and `sram_sp_64x128_wm` module interfaces, instantiating:
  - `sky130_sram_512b_1rw_32x128` (`OpenRAM/sky130_sram_512b_1rw_32x128/test_run/`)
  - `sky130_sram_1kbyte_1rw_64x128` (`OpenRAM/sky130_sram_1kbyte_1rw_64x128/test_run/`)

#### [MODIFY] `scripts/run_librelane.py`
- Add `--sky130-sram` flag (or auto-detect when `sram_sp_32x128` / `sram_sp_64x128_wm` is referenced):
  - Swaps `rtl/Memory/sram_macros_behav.sv` for `rtl/Memory/sram_macros_sky130.sv`.
  - Automatically injects the `MACROS:` LEF/GDS/LIB/NL entries for the OpenRAM macros into the generated `config.yaml`.

---

## Verification Plan

### 1. Documentation Sync (`sv-doc-gen`)
After RTL edits to `RV32M`, `L1I_Cache`, and `L1D_Cache_64`:
```bash
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --modified
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check RV32M --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check L1I_Cache --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check L1D_Cache_64 --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render
```

### 2. Automated Black-Box Verilator DV & System BIST
1. **Clean-Room DV Regressions (10 seeds each via `clean_dv_workflow.py` / `dv_manager.py`):**
   - Update & regress `RV32M` (verifying 2c `MUL*` handshake + 19c `DIV*` + boundary cross-product):
     ```bash
     python3 .agents/skills/verilator-dv/scripts/dv_manager.py run RV32M --num-seeds 10 --vcd-on-fail
     ```
   - Create & regress new black-box C++ DV for `L1I_Cache` (covering lookahead tag hit, `ALLOCATE` bypass, toggle eviction, AXI backpressure):
     ```bash
     python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1I_Cache --num-seeds 10 --vcd-on-fail
     ```
   - Update & regress `L1D_Cache_64` (covering speculative all-way load hits, victim-buffer overlapping `AW/W/B` + `AR/R`, back-to-back dirty evictions hitting `WAIT_VB`, and same-address victim-buffer coherency stall):
     ```bash
     python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1D_Cache_64 --num-seeds 10 --vcd-on-fail
     ```
2. **Full-Core Lint & System BIST:**
   ```bash
   ./flow.py verilator lint
   ./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv
   ```
   Verify all RV32IMFD, forwarding, hazard, and IEEE-754 BIST tests pass cleanly.

### 3. LibreLane Physical Timing & Area Verification (`100 MHz @ nom_tt_025C_1v80`)
Run mid-PnR buffered STA (`--mid-pnr --perf`) on each optimized block, then full-SoC PnR:
```bash
# 1. Per-block buffered timing check (target: >= 0.0 ns WNS at 10.0 ns nom_tt)
./flow.py librelane rtl/Execute/RV32M.sv rtl/Execute/SRT_Radix4_Divider.sv -m RV32M --test --mid-pnr --perf --clock clk --clock-period 10.0
./flow.py librelane rtl/Fetch/L1_Instr_cache.sv -m L1I_Cache --test --mid-pnr --perf --sky130-sram --clock clk --clock-period 10.0
./flow.py librelane rtl/Memory/L1D_Cache_64.sv -m L1D_Cache_64 --test --mid-pnr --perf --sky130-sram --clock clk --clock-period 10.0

# 2. Full-SoC 100 MHz Baseline (Post-FPU + Post-Step-1 Optimizations)
./flow.py librelane rtl/Top_Level/RISCV_SoC_Top.sv -m RISCV_SoC_Top --test --mid-pnr --perf --sky130-sram --clock clk --clock-period 10.0
```
Record final `RISCV_SoC_Top` stdcell area, SRAM macro area, die area, `nom_tt_025C_1v80` WNS/TNS, and top 5 critical paths as the Phase 0 silicon baseline.
