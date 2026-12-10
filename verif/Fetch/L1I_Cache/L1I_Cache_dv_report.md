# Black-Box Design Verification Report: `L1I_Cache`

- **Target Module**: `L1I_Cache` (1KB 2-Way Set-Associative Zero-Synonym VIPT Lookahead Synchronous-SRAM L1 Instruction Cache)
- **Stage / Category**: `Fetch`
- **Specification Sources**:
  - `docs/rtl_docs_db/Fetch/L1I_Cache.json`
  - `docs/RTL_Documentation.pdf`
- **Testbench File**: `verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp`
- **Cycle-by-Cycle Trace Log**: `verif/Fetch/L1I_Cache/L1I_Cache.trace`
- **Verification Status**: **PASS** (`10 / 10` seeds passed, `3,343 / 3,343` sequences verified, `0` failures, `16 / 16` coverage bins goal-met)

---

## 1. Layered Testbench Architecture

1. **`L1I_Cache_Generator`**: Generates directed instruction fetch / control sequences across Phases A–I and Phase K (Zero-Synonym VIPT tagging, virtual aliasing hits, homonym misses, `cpu_pc[11:9]` physical tag differentiation, multi-cycle I-TLB miss stalls, immediate and post-stall `cpu_page_fault` / permission faults, and idle TLB/fault gating) plus 180–340 seeded constrained-random operations (Phase J: mixed Bare/VIPT sequential fetches, non-sequential jumps across hot sets/PPNs, idle bubbles, random `cache_inv_all` strobes, random TLB miss stalls, random page/permission faults, and random `SLVERR`/`DECERR` AXI4 bus faults) parameterized by a reproducible 32-bit `--seed`.
2. **`L1I_Cache_Driver`**:
   - **CPU Fetch, I-TLB & Control Driver**: Assigns monotonically increasing `seq_id`, drives `reset`, `cpu_pc`, `cpu_pa_ppn`, `cpu_tlb_hit`, `cpu_page_fault`, `cpu_req_valid`, `cache_inv_all` (including idle `FENCE.I`, concurrent `COMPARE` hit/miss, and `ALLOCATE`-cycle invalidation), and lookahead `cpu_next_pc` (holding `cpu_pc` and `cpu_next_pc == cpu_pc` across TLB miss stalls and cache miss refills, while injecting bogus `cpu_pa_ppn` during `!cpu_tlb_hit && !cpu_page_fault` cycles to verify DUT ignores untranslated PPNs).
   - **AXI4 Read-Only Instruction Memory Responder**: Wraps `Axi4ReadSlave32` to service 4-beat 32-bit `INCR` AXI4 read bursts (`AR`/`R`) indexed by **physical address** (`PA = {cpu_pa_ppn, cpu_pc[11:0]}`) from a deterministic non-zero address-hashed instruction ROM, supporting zero-wait-state bursts, fixed directed `AR`/`R` wait states, randomized AXI4 backpressure, per-beat `m_axi_rresp` injection (`OKAY`, `EXOKAY`, `SLVERR`, `DECERR`), and `m_axi_rresp` bus noise while `m_axi_rvalid == 0`.
3. **Passive `L1I_Cache_InMonitor` & `L1I_Cache_OutMonitor` (Pin-Level Observers)**: Connected **only to `const VL1I_Cache_dv* dut`** with zero coupling to the Driver or Generator.
   - `L1I_Cache_InMonitor` samples input pins (`reset`, `cpu_pc`, `cpu_next_pc`, `cpu_pa_ppn`, `cpu_tlb_hit`, `cpu_page_fault`, `cpu_req_valid`, `cache_inv_all`), detects transaction launches and stalls from DUT handshake pins, verifies `cpu_pc`/`cpu_req_valid` stability during stalls and `cpu_pa_ppn`/`cpu_tlb_hit`/`cpu_page_fault` stability once `tlb_ready` is asserted during refill stalls, models synchronous `cache_inv_all` and `reset` invalidation, and forwards `L1I_InTx` to the Checker.
   - `L1I_Cache_OutMonitor` observes DUT outputs (`cpu_instr_out`, `cpu_stall`, `cpu_bus_fault`, `perf_miss_pulse`, `m_axi_ar*`, `m_axi_rready`) and AXI4/TLB handshake pins, checks per-cycle AXI4/idle/TLB-miss/page-fault invariants (verifying `cpu_stall == 1` with no AXI AR or `perf_miss_pulse` on TLB miss, and `cpu_stall == 0`, `cpu_instr_out == 0`, no AXI AR on `cpu_page_fault == 1`), tracks `tlb_wait_cycles`, and forwards completed `L1I_OutTx` transactions to the Checker.
4. **`L1I_Cache_Checker`**: Implements an independent spec-derived 2-way x 32-set VIPT cache golden reference model with virtual indexing (`cpu_pc[8:4]`), physical tagging (`{cpu_pa_ppn, cpu_pc[11:9]}`), and global 1-bit `target_way` toggle replacement (`SETS = 32`, `WAYS = 2`, 16-byte lines), verifying:
   - Exact 32-bit instruction output (`cpu_instr_out`) against physical backing memory `PA = {cpu_pa_ppn, cpu_pc[11:0]}` on every clean fetch, and `32'h00000000` on TLB miss, cache miss launch, `cpu_page_fault == 1`, and `cpu_bus_fault == 1`.
   - Zero-stall-cycle hits (`1 + W_tlb` cycles, no AXI4 `AR` refill, `perf_miss_pulse == 0`) via virtual lookahead SRAM and tag/valid shadow pre-read (`way_tag_q`, `way_valid_q`) including `ALLOCATE` bypass forwarding and zero-synonym virtual aliasing hits.
   - Exact clean miss latency (`8 + W_tlb + W_ar + W_r + W_inv_launch` cycles; `15 + W_tlb + W_ar + W_r` when `cache_inv_all` suppresses `ALLOCATE`), exact bus-fault latency (`7 + W_tlb + W_ar + W_r + W_inv_launch` cycles, completing in `ALLOCATE` with `cpu_bus_fault == 1`, `cpu_stall == 0`), and exact page-fault latency (`1 + W_tlb` cycles, completing with `cpu_stall == 0`, `cpu_instr_out == 0`, no AXI AR, no cache mutation).
   - Bus fault allocation suppression & victim invalidation in `ALLOCATE` (`refill_err_q == 1`): `tags` and `target_way` remain unchanged, while `valid[target_way][miss_index]` (and lookahead `way_valid_q[target_way]` on `miss_index`) is invalidated to `0`.
   - Exact `perf_miss_pulse` count (`1` per miss launch in `COMPARE` when `tlb_ready && !cache_inv_all`, `0` on hits, idles, TLB misses, page faults, and `cache_inv_all`-suppressed cycles).
   - AXI4 protocol invariants: 16-byte aligned physical `m_axi_araddr == {cpu_pa_ppn, cpu_pc[11:4], 4'b0000}`, `m_axi_arlen == 3`, `m_axi_arsize == 3'b010`, `m_axi_arburst == 2'b01`, `AR` channel stability, `ARVALID`/`RREADY` mutual exclusion, and 4 `R` beats per refill.

---

## 2. Multi-Seed Regression Summary

- **Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1I_Cache --num-seeds 10 --vcd-on-fail`
- **Seeds Run**: `10 / 10` (`0x160A13A8`, `0x1AC1C316`, `0x9391149F`, `0x4F3597A7`, `0x409A6516`, `0x908C9987`, `0x3B62548B`, `0x272BE3B5`, `0xBA90D77C`, `0x57F6DF17`)
- **Seeds Passed / Failed**: `10 PASS` / `0 FAIL`
- **Total Sequences Verified**: `3,343` (`3,343 PASS` / `0 FAIL`)
- **Functional Coverage**: `16 / 16` bins goal-met (`verif/coverage_db.json`)
- **Representative Trace Seed**: `0x160A13A8` (`2,523` cycles, `314` verified fetches, `79` hits, `218` misses, `20` bus faults, `17` page faults, `21` invalidations, `219` AXI AR bursts, `314 PASS` / `0 FAIL`)
- **Reproduction Command**: `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run L1I_Cache --seed 0x160A13A8 --io-trace`

---

## 3. Verification Coverage Summary (Representative Seed `0x160A13A8`)

| Test Phase | Scenarios Verified | Status |
| :--- | :--- | :---: |
| **A. Cold Misses & All 4 Word Offsets** | Cold misses starting at word offsets `0..3`, immediate 0-cycle hits across all words, non-zero `offset[1:0]` (`0x80000006`) | **PASS** |
| **B. 2-Way Associativity & Toggle Eviction** | Fill both ways of Set 5 (`0x80000050`, `0x80000250`), alternating 0-cycle hits, 3rd-tag conflict eviction (`0x80000450`) | **PASS** |
| **C. Global `target_way` Toggle Across Sets** | Fill Set 6 Way 0/1, inject 1 miss in Set 7 to flip global `target_way`, verify Set 6 conflict evicts toggled way | **PASS** |
| **D. Set Index & Tag Boundaries** | Min/max 23-bit tags (`0x000000`, `0x7FFFFF`) and Set `0`/`31` boundaries (`0x00000000`–`0xFFFFFFFC`) | **PASS** |
| **E. Idle Bubbles & Lookahead Pre-Read** | `cpu_req_valid = 0` with uncached PCs (`cpu_stall == 0`, `perf_miss_pulse == 0`, no AXI), followed by 0-cycle hits | **PASS** |
| **F. Directed AXI4 Backpressure + `RRESP` Noise** | Fixed `AR`/`R` wait states (`3/0`, `0/2`, `4/3`) + non-zero `m_axi_rresp = 2'b10` while `m_axi_rvalid == 0` (correctly ignored) | **PASS** |
| **G. Mid-Simulation Reset Invalidation** | Pre-reset hit, 3-cycle `reset = 1`, post-reset misses confirming all `valid` bits cleared | **PASS** |
| **H. Directed `cache_inv_all` (`FENCE.I`)** | Idle `FENCE.I`, concurrent `COMPARE` hit + `cache_inv_all`, concurrent `COMPARE` miss + `cache_inv_all` (1c delay, `perf_miss_pulse == 0`), and `ALLOCATE`-cycle `cache_inv_all` (suppresses allocation, forces 2nd refill) | **PASS** |
| **I1–I5. Directed AXI4 Bus Faults (`DOC_ERROR`)** | `SLVERR`/`DECERR`/`EXOKAY` across beats `0..3`, fault with `AR`/`R` backpressure, victim way invalidation (Set 9), and post-fault non-victim 0-cycle hit + `target_way` preservation (Set 10) | **PASS** |
| **K1–K3. Zero-Synonym VIPT Physical Tagging** | `VA != PA` refills (`m_axi_araddr == PA & ~0xF`), zero-synonym alias 0-cycle hits (different VAs -> same `cpu_pa_ppn`), homonym misses (same VA -> different `cpu_pa_ppn`), and low-tag `cpu_pc[11:9]` differentiation within the same physical page | **PASS** |
| **K4–K6. I-TLB Miss Stalls & Page/Access Faults** | Multi-cycle `!cpu_tlb_hit && !cpu_page_fault` stalls (1c->hit, 5c->miss, 3c->bus fault, 4c->page fault) with bogus PPNs and zero AXI/miss-pulse leakage; immediate `cpu_page_fault == 1` on both uncached (`tlb_hit=0`) and cached (`tlb_hit=1` permission fault) lines (`cpu_stall=0`, `cpu_instr_out=0`, cache preserved); idle `tlb_hit=0`/`page_fault=1` non-stall | **PASS** |
| **J. Seeded Constrained-Random Stress** | 180–340 randomized Bare/VIPT sequential/jump/idle/`FENCE.I`/TLB-miss/page-fault/bus-fault operations with randomized AXI4 backpressure | **PASS** |

---

## 4. Black-Box DV Findings

No open Black-Box DV findings. All 10 randomized seeds (`3,343` transactions) and all 16 functional coverage bins passed against `docs/rtl_docs_db/Fetch/L1I_Cache.json`.
