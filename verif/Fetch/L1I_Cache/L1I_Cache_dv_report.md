# Black-Box Design Verification Report: `L1I_Cache`

- **Target Module**: `L1I_Cache` (4KB 2-Way Set-Associative, 128-Bit / 4-Wide Zero-Synonym VIPT Lookahead Dual-Bank SRAM L1 Instruction Cache)
- **Stage / Category**: `Fetch`
- **Specification Sources**:
  - `docs/rtl_docs_db/Fetch/L1I_Cache.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Fetch/L1I_Cache/L1I_Cache.trace`
- **Verification Status**: **PASS** (`10 / 10` seeds passed, `3,269 / 3,269` sequences verified, `0` failures, `19 / 19` coverage bins goal-met)

---

## 1. Layered Testbench Architecture

1. **`L1I_Generator`**: Generates directed instruction fetch / control sequences across Phases A–I and Phase K (128-bit full-line hits across all 4 word offsets, 2-way associativity with 2KB conflict stride `0x800`, global `target_way` toggle across sets, 7-bit set-index quadrant independence across sets `0..127`, min/max 21-bit tag boundaries, idle bubbles, directed AXI4 backpressure + idle `rresp` noise, mid-simulation reset invalidation, `FENCE.I` invalidation across idle/hit/miss/`ALLOCATE`/`TLB_WAIT`, AXI4 bus faults across beats `0..3` with victim invalidation and sibling preservation, Zero-Synonym VIPT aliasing/homonym/`cpu_pc[11]` low-tag differentiation, multi-cycle I-TLB miss stalls, and immediate/post-stall `cpu_page_fault` & permission faults) plus `180–340` seeded constrained-random operations (Phase J) parameterized by a reproducible 32-bit `--seed`.
2. **`L1I_Driver`**:
   - **CPU Fetch, I-TLB & Control Driver**: Assigns monotonically increasing `seq_id`, drives `reset`, `cpu_pc`, `cpu_pa_ppn`, `cpu_tlb_hit`, `cpu_page_fault`, `cpu_req_valid`, `cache_inv_all` (including `ALLOCATE`-cycle invalidation timed from the local AXI `R`-last handshake with zero monitor coupling), and lookahead `cpu_next_pc` (holding `cpu_pc` and `cpu_next_pc == cpu_pc` across TLB miss stalls and cache miss refills, while injecting bogus `cpu_pa_ppn` during `!cpu_tlb_hit && !cpu_page_fault` cycles to verify untranslated PPNs are ignored).
   - **AXI4 Read-Only Instruction Memory Responder**: Uses `Axi4ReadSlave32` from `verif/common/axi4_dv.hpp` to service 4-beat 32-bit `INCR` AXI4 read bursts (`AR`/`R`) indexed by physical address (`PA = {cpu_pa_ppn, cpu_pc[11:0]}`) from `Axi4SparseMemory::hash_instr_word`, supporting zero-wait-state bursts, fixed `AR`/`R` wait states, randomized backpressure, per-beat `m_axi_rresp` injection (`OKAY`, `EXOKAY`, `SLVERR`, `DECERR`), and `m_axi_rresp` bus noise while `m_axi_rvalid == 0`.
3. **Passive `L1I_InMonitor` & `L1I_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VL1I_Cache_dv* dut`** with zero coupling to the Generator or Driver.
   - `L1I_InMonitor` samples input pins (`reset`, `cpu_pc`, `cpu_next_pc`, `cpu_pa_ppn`, `cpu_tlb_hit`, `cpu_page_fault`, `cpu_req_valid`, `cache_inv_all`), detects transaction launches and stalls from DUT handshake pins, verifies `cpu_pc`/`cpu_req_valid` stability while stalled and `cpu_pa_ppn`/`cpu_tlb_hit`/`cpu_page_fault` stability during refill stalls, tracks `tlb_wait_cycles` and `inv_launch_delay`, and forwards `L1I_InTx` to `L1I_Checker`.
   - `L1I_OutMonitor` observes DUT outputs (`cpu_fetch_line[127:0]`, `cpu_instr_out[31:0]`, `cpu_stall`, `cpu_bus_fault`, `perf_miss_pulse`, `m_axi_ar*`, `m_axi_rready`) and AXI4 handshake pins, runs `Axi4StabilityMonitor` on `AR`, checks per-cycle invariants (`cpu_fetch_line == 0` and `cpu_instr_out == 0` whenever idle, stalled, TLB-missed, page-faulted, or bus-faulted; `ARVALID`/`RREADY` mutual exclusion; `perf_miss_pulse == 0` during `cache_inv_all`), and forwards completed `L1I_OutTx` transactions to `L1I_Checker`.
4. **`L1I_Checker`**: Implements an independent spec-derived 4KB 2-way x 128-set VIPT 128-bit golden reference model (`SETS = 128`, `WAYS = 2`, 16-byte lines, virtual index `cpu_pc[10:4]`, 21-bit physical tag `{cpu_pa_ppn[19:0], cpu_pc[11]}`, global 1-bit `target_way` toggle replacement, and per-way 4-word line storage), verifying:
   - Exact full 128-bit `cpu_fetch_line` (`{word3, word2, word1, word0}`) and selected 32-bit `cpu_instr_out` (`word[cpu_pc[3:2]]`) against physical backing memory `PA = {cpu_pa_ppn, cpu_pc[11:0]}` on every clean fetch, and `0` on idle, TLB miss, refill stall, `cpu_page_fault == 1`, and `cpu_bus_fault == 1`.
   - Zero-stall-cycle hits (`1 + W_tlb` cycles, `0` AXI `AR` bursts, `perf_miss_pulse == 0`) via lookahead dual-bank SRAM and `way_tag_q`/`way_valid_q` shadow pre-read including `ALLOCATE` bypass forwarding and Zero-Synonym VIPT virtual aliasing hits.
   - Exact cycle latencies: clean miss (`8 + W_tlb + W_ar + W_r + W_inv_launch` cycles; `15 + ...` when `cache_inv_all` suppresses `ALLOCATE`), bus fault (`7 + W_tlb + W_ar + W_r + W_inv_launch` cycles, completing in `ALLOCATE` with `cpu_bus_fault == 1` and `cpu_stall == 0`), and page fault (`1 + W_tlb` cycles, `cpu_stall == 0`, no AXI AR, cache untouched).
   - Bus fault allocation suppression & victim invalidation in `ALLOCATE` (`refill_err_q == 1`): `tags` and `target_way` remain unchanged, while `valid[target_way][miss_index]` (and lookahead `way_valid_q[target_way]` on `miss_index`) is invalidated to `0`.
   - AXI4 protocol invariants: 16-byte aligned physical `m_axi_araddr == {cpu_pa_ppn, cpu_pc[11:4], 4'b0000}`, `m_axi_arlen == 3`, `m_axi_arsize == 3'b010`, `m_axi_arburst == 2'b01`, `AR` stability, `ARVALID`/`RREADY` mutual exclusion, and 4 `R` beats per refill.

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1I_Cache --num-seeds 10 --vcd-on-fail --io-trace`
- **Seeds Run**: `10 / 10` (`0x4883A255`, `0x559EBF5D`, `0xB55E7542`, `0x1D52031F`, `0x1218BC87`, `0x6C224BCA`, `0xE68A5DC2`, `0xFFD143B6`, `0x20F4D7F0`, `0x0E26BA15`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `3,269` (`3,269 PASS` / `0 FAIL`)
- **Functional Coverage**: `19 / 19` bins goal-met (`verif/coverage_db.json`)
- **Representative Trace Seed**: `0x4883A255` (`2,519` cycles, `383` verified fetches, `108` hits, `229` misses, `12` bus faults, `34` page faults, `24` invalidations, `242` AXI AR bursts, `383 PASS` / `0 FAIL`)
- **Reproduction Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1I_Cache --seed 0x4883A255 --io-trace`

---

## 3. Verification Coverage Summary (Representative Seed `0x4883A255`)

| Test Phase | Scenarios Verified | Status |
| :--- | :--- | :---: |
| **A. Cold Misses, 128-Bit `cpu_fetch_line` & All 4 Word Offsets** | Cold misses starting at word offsets `0..3`, immediate 0-cycle hits checking all 4 words `{word3..word0}` of `cpu_fetch_line` and `cpu_instr_out`, non-zero `pc[1:0]` (`0x80000006`) | **PASS** |
| **B. 2-Way Associativity & Toggle Eviction (2KB Stride)** | Fill both ways of Set 5 (`0x80000050`, `0x80000850`), alternating 0-cycle hits, 3rd-tag conflict eviction (`0x80001050`), sibling way preservation (`0x8000085C`), evicted line miss (`0x80000050`) | **PASS** |
| **C1. Global `target_way` Toggle Across Sets** | Fill Set 6 Way 0/1 (`0x80000060`, `0x80000860`), inject 1 miss in Set 7 (`0x80000070`) to flip global `target_way`, verify Set 6 conflict (`0x80001060`) evicts toggled way | **PASS** |
| **C2. 7-Bit Set Index Quadrant Independence (`cpu_pc[10:4]`)** | Fill and simultaneously retain sets across all 4 quadrants (`5`, `37`, `69`, `101`, `63`, `64`) verifying zero aliasing at 32-set or 64-set boundaries | **PASS** |
| **D. Boundary Sets (`0`, `127`) & 21-Bit Tag Boundaries** | Min/max 21-bit tags (`0x000000` at `0x00000000`, `0x1FFFFF` at `0xFFFFFFFC`), both ways of Set `127` (`0x800007F0`, `0x80000FF0`) | **PASS** |
| **E. Idle Bubbles & Lookahead Pre-Read** | `cpu_req_valid = 0` (normal, `tlb_hit=0`, `page_fault=1`) with zero stall/fault/data output (`cpu_fetch_line == 0`, `cpu_instr_out == 0`), followed by 0-cycle hits | **PASS** |
| **F. Directed AXI4 Backpressure + `RRESP` Noise** | Fixed `AR`/`R` wait states (`3/0`, `0/2`, `4/3`) + non-zero `m_axi_rresp = 2'b10` while `m_axi_rvalid == 0` (ignored) | **PASS** |
| **G. Mid-Simulation Reset Invalidation** | Pre-reset hit (`0x800007F0`), 3-cycle `reset = 1`, post-reset miss confirming all `valid[0:1][0:127]` cleared and `target_way` reset | **PASS** |
| **H. Directed `cache_inv_all` (`FENCE.I`)** | Idle `FENCE.I`, concurrent `COMPARE` hit + `cache_inv_all`, concurrent `COMPARE` miss + `cache_inv_all` (1c suppression, `perf_miss_pulse == 0`), `ALLOCATE`-cycle `cache_inv_all` (suppresses allocation, forces 2nd refill), and `TLB_WAIT`-cycle `cache_inv_all` | **PASS** |
| **I. Directed AXI4 Bus Faults (`DOC_ERROR`)** | `SLVERR`/`DECERR`/`EXOKAY` across beats `0..3` (with and without `AR`/`R` backpressure), victim way + lookahead `way_valid_q` invalidation in Set 9, surviving sibling way 0-cycle hit, cached other-set 0-cycle hit (`ALLOCATE` lookahead), and `target_way` preservation | **PASS** |
| **K. Zero-Synonym VIPT, `cpu_pc[11]` Low-Tag, TLB Waits & Page/Perm Faults** | `VA != PA` refills (`m_axi_araddr == PA & ~0xF`), zero-synonym alias 0-cycle hits, homonym misses, `cpu_pc[11]` low-tag bit differentiation (`0x00100000` vs `0x00100800`), multi-cycle TLB miss stalls (`1..4c` resolving to hit/miss/bus-fault/perm-fault) with bogus PPNs, and immediate/post-stall `cpu_page_fault == 1` (`cpu_stall=0`, `cpu_fetch_line=0`, `cpu_instr_out=0`, cache preserved) | **PASS** |
| **J. Seeded Constrained-Random Stress** | 180–340 randomized Bare/VIPT sequential/jump/idle/`FENCE.I`/TLB-miss/page-fault/bus-fault operations across all 128 sets with randomized AXI4 backpressure | **PASS** |

---

## 4. Black-Box DV Findings

No open Black-Box DV findings. All 10 randomized seeds (`3,269` transactions) and all 19 functional coverage bins passed against `docs/rtl_docs_db/Fetch/L1I_Cache.json`.
