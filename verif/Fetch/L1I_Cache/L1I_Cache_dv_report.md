# Black-Box Design Verification Report: `L1I_Cache`

- **Target Module**: `L1I_Cache` (1KB 2-Way Set-Associative Lookahead Synchronous-SRAM L1 Instruction Cache)
- **Stage / Category**: `Fetch`
- **Specification Sources**:
  - `docs/rtl_docs_db/Fetch/L1I_Cache.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Fetch/L1I_Cache/L1I_Cache.trace`

---

## 1. Layered Testbench Architecture

1. **`L1I_Cache_Generator`**: Generates 59 directed instruction fetch sequences plus 240 seeded constrained-random operations (mix of sequential fetches, non-sequential jumps across hot sets/tags, and idle bubbles) parameterized by a reproducible 32-bit `--seed`.
2. **`L1I_Cache_Driver`**:
   - **CPU Fetch Driver**: Assigns monotonically increasing `seq_id`, drives `reset`, `cpu_pc`, `cpu_req_valid`, and lookahead `cpu_next_pc` (holding `cpu_pc` and `cpu_next_pc == cpu_pc` across miss refills including `ALLOCATE`, and presenting the upcoming cycle's PC whenever `cpu_stall == 0`), and handles multi-cycle mid-simulation reset sequences.
   - **AXI4 Read-Only Instruction Memory Responder**: Services 4-beat 32-bit `INCR` AXI4 read bursts (`AR`/`R`) from a deterministic non-zero address-hashed instruction ROM, supporting zero-wait-state bursts, fixed directed `AR`/`R` wait states, and randomized AXI4 backpressure.
3. **Passive `L1I_Cache_InMonitor` & `L1I_Cache_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VL1I_Cache_dv* dut`** with zero coupling to the Driver or Generator.
   - `InMonitor` samples input pins (`reset`, `cpu_pc`, `cpu_next_pc`, `cpu_req_valid`), detects transaction launches and stalls from DUT handshake pins, verifies `cpu_pc`/`cpu_req_valid` pin stability during stalls, resets the golden model on `reset`, and forwards `L1I_InTx` to the Checker.
   - `OutMonitor` observes DUT outputs (`cpu_instr_out`, `cpu_stall`, `m_axi_ar*`, `m_axi_rready`), checks per-cycle AXI4 and idle invariants, tracks `AR` wait states, `R` wait states, and beat counts, and forwards completed `L1I_OutTx` transactions to the Checker.
4. **`L1I_Cache_Checker`**: Implements an independent spec-derived 2-way x 32-set cache golden reference model with global 1-bit `target_way` toggle replacement (`SETS = 32`, `WAYS = 2`, 16-byte lines), verifying:
   - Exact 32-bit instruction output (`cpu_instr_out`) against backing memory on every completed fetch.
   - `cpu_instr_out == 32'h00000000` on the miss launch cycle in `COMPARE`.
   - Zero-stall-cycle hits (`1c` latency, no AXI4 `AR` refill) via lookahead SRAM and tag/valid shadow pre-read (`way_tag_q`, `way_valid_q`) including `ALLOCATE` write-through bypass forwarding.
   - Exact miss refill latency (`8 + W_ar + W_r` cycles: `COMPARE` miss + `AXI_AR_REQ` + 4 `AXI_R_WAIT` beats + `ALLOCATE` + `COMPARE` hit).
   - Strict idle behavior (`cpu_stall == 0`, no `m_axi_arvalid`/`m_axi_rready` when `cpu_req_valid == 0`).
   - AXI4 protocol invariants: 16-byte aligned `m_axi_araddr == {cpu_pc[31:4], 4'b0000}`, `m_axi_arlen == 3`, `m_axi_arsize == 3'b010`, `m_axi_arburst == 2'b01`, `AR` channel stability while waiting for `m_axi_arready`, `m_axi_arvalid`/`m_axi_rready` mutual exclusion, and 4 `R` beats per miss refill.

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1I_Cache --num-seeds 10 --vcd-on-fail`
- **Seeds Run**: `10 / 10` (`0x8FAB0195`, `0x9C85E817`, `0x745F3641`, `0x91771B53`, `0x4702EC6B`, `0xB3D559BB`, `0xAAC70AB0`, `0x6CF663AD`, `0xE8FFA015`, `0x7228CC30`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `2,731` (`267`–`282` active fetch sequences per seed, plus randomized idle bubbles)
- **Representative Trace Seed**: `0x8FAB0195` (`1,378` cycles, `282` verified fetches, `174` 0-cycle hits, `108` misses / AXI4 `AR` refills, `282 / 282 PASS`)

---

## 3. Verification Coverage Summary (Representative Seed `0x8FAB0195`)

| Test Phase | Scenarios Verified | Sequences | Observed Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **A. Cold Misses & All 4 Word Offsets** | Cold misses starting at word offsets `0`, `1`, `2`, `3` (`+0x0`, `+0x4`, `+0x8`, `+0xC`), immediate 0-cycle hits across all words of each refilled line, and non-zero `offset[1:0]` (`0x80000006`) word selection | 18 | `8c` (miss) / `1c` (hit) | **PASS** |
| **B. 2-Way Associativity & Toggle Eviction** | Fill both ways of Set 5 (`0x80000050`, `0x80000250`), alternating 0-cycle hits across both ways and all word offsets, 3rd-tag conflict eviction (`0x80000450`), and re-fetch eviction checks | 12 | `8c` (miss) / `1c` (hit) | **PASS** |
| **C. Global `target_way` Toggle Across Sets** | Fill Set 6 Way A/B, inject 1 miss in Set 7 to flip global `target_way`, verify Set 6 conflict evicts the toggled way while preserving the other way | 6 | `8c` (miss) / `1c` (hit) | **PASS** |
| **D. Set Index & Tag Boundaries** | Min/max 23-bit tags (`0x000000`, `0x7FFFFF`) and min/max set indices (`Set 0`, `Set 31`: `0x00000000`, `0xFFFFFE00`, `0x000001F0`, `0xFFFFFFFC`) plus 2-way residency in Set 31 | 10 | `8c` (miss) / `1c` (hit) | **PASS** |
| **E. Idle Bubbles & Lookahead Pre-Read** | `cpu_req_valid = 0` with uncached PCs (verifying `cpu_stall == 0` and no spurious AXI4 refill), followed immediately by 0-cycle hits via lookahead pre-read during idle `COMPARE` | 3 (+3 idle) | `1c` (hit) / `8c` (cold miss) | **PASS** |
| **F. Directed AXI4 Backpressure** | Fixed slow `AR` (`W_ar=3c`), stalled `R` (`W_r=2c/beat`), and combined `AR`+`R` (`W_ar=4c, W_r=3c/beat`) bursts with channel stability checks and immediate post-refill 0-cycle hits | 6 | `11c`, `16c`, `24c` (miss) / `1c` (hit) | **PASS** |
| **G. Mid-Simulation Reset Invalidation** | Pre-reset hot hit, 3-cycle `reset = 1`, followed by re-fetching previously resident lines (`0x800000D4`, `0xFFFFFFF0`) confirming all `valid` bits cleared and full refill occurs | 4 (+3 reset) | `8c` (post-reset miss) / `1c` (hit) | **PASS** |
| **H. Seeded Constrained-Random Stress** | 240 randomized operations (sequential `+4` fetches, random jumps across 4 hot sets x 4 tags, random idle bubbles; first 80 zero-wait AXI, next 160 randomized `AR`/`R` wait states) | 223 (+17 idle) | `1c` (hit) / `8c`–`18c` (miss) | **PASS** |
| **Total (Representative Seed)** | **174 Hits + 108 Misses (108 AXI4 `AR` 4-Beat Refills)** | **282** | **1,378 Total Cycles** | **282 / 282 PASS (0 FAIL)** |

---

## 4. Black-Box DV Findings

- **No RTL bugs or documentation discrepancies found.** Across all 10 randomized seeds (`2,731` verified fetch sequences), `L1I_Cache` strictly satisfied `docs/rtl_docs_db/Fetch/L1I_Cache.json`: zero-stall-cycle hits via lookahead SRAM and tag/valid shadow pre-read (`cpu_next_pc`), `ALLOCATE` write-through bypass forwarding across all 4 word offsets, 2-way set associativity with global `target_way` toggle replacement, `32'b0` instruction output on miss in `COMPARE`, full reset invalidation of `valid` bits, idle non-stalling behavior, and 4-beat 32-bit `INCR` AXI4 read burst protocol and backpressure invariants.
