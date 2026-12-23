# Black-Box Design Verification Report: `PRF_FP`

- **Module**: `PRF_FP` (Stage / Category: `Execute`)
- **Verification Methodology**: Clean-room Black-Box Verilator C++ DV (strictly derived from documentation; zero RTL inspection)
- **Specification Source**: `docs/rtl_docs_db/Execute/PRF_FP.json`
- **Testbench**: `verif/Execute/PRF_FP/PRF_FP_tb.cpp`
- **Representative I/O Trace**: `verif/Execute/PRF_FP/PRF_FP.trace`
- **Regression Summary JSON**: `verif/Execute/PRF_FP/build/regress/summary.json`
- **Coverage Database**: `verif/coverage_db.json`
- **Overall Verdict**: **PASS** (`10 / 10` seeds passed, `11,031` sequences verified, `0` failures, `57 / 57` functional coverage bins goal-met)

---

## 1. Layered C++ Testbench Architecture

`verif/Execute/PRF_FP/PRF_FP_tb.cpp` implements the decoupled 4-component black-box architecture using shared `verif/common/` infrastructure (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`) updated for the 96-entry, 7-bit-tag, 2-copy replicated-bank (`bank_a` / `bank_b`) specification:

1. **Generator (`PRF_FP_Generator`)**: Combines directed suites across all 96 physical FP registers (`p0..p95`), simultaneous dual-bank coherence sweeps (`bank_a` `r0..r2` paired with `bank_b` `r3..r5`), 64-bit walking-1/walking-0 and IEEE-754 `FP64_CORNERS` / NaN-boxed `FP32_CORNERS` sweeps, full 7-bit out-of-range (`96..127`) negative/boundary suites, disabled-write poison tests, mid-simulation reset-over-write tests, and a seeded weighted constrained-random stress bank (`dv::DvRng` + `dv::WeightedPicker`).
2. **Driver (`PRF_FP_Driver`)**: Pops transactions, tracks monotonic `seq_id`, and drives packed DUT inputs (`reset`, `we[2:0]`, `waddr[20:0]` = `3 x 7-bit`, `wdata[191:0]`, `raddr[41:0]` = `6 x 7-bit`) on the falling clock edge (`clk = 0`).
3. **Passive Pin-Level Monitors (`PRF_FP_InMonitor`, `PRF_FP_OutMonitor`)**: Connected strictly to `const VPRF_FP_dv* dut` with zero coupling to the Generator or Driver.
   - Samples and verifies combinational `rdata[383:0]` **before `posedge clk`** (directly proving true zero-cycle combinational write-to-read bypass before synchronous storage latches).
   - Samples `rdata[383:0]` again **after `posedge clk`** to verify glitch-free post-edge stability across both replicated banks, then commits synchronous state in the golden model.
   - Writes cycle-collapsed, strictly column-aligned trace logs via `dv::CycleTraceLogger`.
4. **Checker / Scoreboard (`PRF_FP_Checker`)**: Independent 96x64-bit golden register file (`p0..p95`, all writable including `p0`) modeling 2-copy bank coherence (`bank_a` serving `r0..r2`, `bank_b` serving `r3..r5`), synchronous active-high reset, 3-port synchronous write (highest port index `w` priority on collision), 6-port combinational read with highest-port-index same-cycle bypass, and out-of-range tag (`>= 96`) read-zero / write-ignore semantics.

---

## 2. Verification Test Plan & Coverage Matrix

All 57 black-box functional coverage bins reached their target goals across the 10-seed regression (`57 / 57` bins covered in every seed):

| Test Phase / Feature | Verification Description | Coverage Bins | Status |
| :--- | :--- | :--- | :--- |
| **Initial Synchronous Reset (Dual-Bank)** | Hold `reset=1` for 3 cycles; read all 96 registers `p0..p95` simultaneously on both `bank_a` (`r0..r2`) and `bank_b` (`r3..r5`) verifying `64'h0`. | `reset/initial_reset`, `reg/all_96_entries_read_bank_a`, `reg/all_96_entries_read_bank_b` | PASS |
| **Writable `p0` & Boundary Regs (`p63`, `p64`, `p95`)** | Write distinct FP64 & NaN-boxed FP32 values to `p0`, `p63`, `p64` (6-to-7-bit SMT boundary), and `p95` via each write port `w0`, `w1`, `w2`; verify same-cycle 6-port broadcast bypass and next-cycle dual-bank persistence. | `reg/p0_write_and_read`, `reg/p63_write_and_read`, `reg/p64_write_and_read`, `reg/p95_write_and_read` | PASS |
| **Full 96-Entry & Dual-Bank Coherence** | Walking-1 (`p0..p63`) + unique 64-bit signatures (`p64..p95`), `FP64_CORNERS`, NaN-boxed `FP32_CORNERS`, and walking-0 written at full `3W` rate and read simultaneously on `bank_a` and `bank_b` with zero aliasing or bank divergence. | `reg/all_96_entries_written`, `bank/dual_bank_coherence_non_bypass`, `bank/dual_bank_coherence_bypass`, `data/full_64bit_ones_and_zeros`, `bandwidth/full_3w_6r_distinct` | PASS |
| **Exhaustive `6R x 3W` Bypass Matrix** | Every `(r, w)` pair (`r in 0..5`, `w in 0..2`) tested pre-`posedge clk` across lower and upper SMT registers against stale storage + disabled-port poison on the same target address, followed by next-cycle `we=0` dual-bank commit check. | `bypass/r0_from_w0` .. `bypass/r5_from_w2` (18 bins), `bypass/non_bypass_read` | PASS |
| **Broadcast Bypass** | Each write port `w0`, `w1`, `w2` simultaneously bypassed onto all 6 read ports (`bank_a` + `bank_b`) on `p0`, `p31`, `p64`, and `p95`, followed by commit verification. | `bypass/broadcast_all_6r` | PASS |
| **Write-Write Collision Priority** | Same-cycle collisions across `w0+w1` (`w1` wins), `w0+w2` (`w2` wins), `w1+w2` (`w2` wins), and `w0+w1+w2` (`w2` wins) on `p0`, mid-range, `p63`, `p64`, and `p95`, verifying both same-cycle bypass and next-cycle committed storage identically on `bank_a` and `bank_b`. | `collision/w0_vs_w1_w1_wins`, `collision/w0_vs_w2_w2_wins`, `collision/w1_vs_w2_w2_wins`, `collision/w0_w1_w2_w2_wins` | PASS |
| **Out-of-Range Tags (`96..127`)** | Sweep all 32 OOR tags (`96..127`) on both `bank_a` and `bank_b` verifying `64'h0`; drive active OOR writes (`w0`, `w1`, `w2`, all 3) with matching same-cycle OOR reads verifying zero bypass, zero persistence, and zero aliasing onto valid registers (`tag - 96`, `tag & 0x3F`); test mixed valid + OOR concurrent writes/reads. | `oor/read_p96_bank_a`, `oor/read_p96_bank_b`, `oor/read_p127_bank_a`, `oor/read_p127_bank_b`, `oor/all_32_oor_tags_read`, `oor/write_ignored_w0..w2`, `oor/write_no_same_cycle_bypass`, `oor/mixed_valid_and_oor_writes` | PASS |
| **Disabled Write Negative / `we` Masks** | All 8 `we[2:0]` bitmasks (`0..7`); `we=0` with poison `wdata` matching `raddr`; disabled higher ports (`w1`/`w2`) matching an active lower port's valid `waddr` with poison data (must not override). | `we_mask/0` .. `we_mask/7`, `bypass/disabled_we_no_bypass`, `collision/disabled_higher_port_no_override` | PASS |
| **Mid-Sim Reset Over Active Writes** | Assert `reset=1` simultaneously with `we=3'b111` and non-zero `wdata` targeting `p0`, `p64`, `p95`; immediately read all 96 registers on `reset=0, we=0` across both `bank_a` and `bank_b` verifying all entries cleared to `64'h0`. | `reset/mid_sim_reset_with_active_we` | PASS |
| **Weighted Constrained-Random Stress** | Seed-derived `550..850` random cycles per seed mixing full `3W+6R` (with 25% mirrored dual-bank reads), 6-reg SMT hotset contention (`p0, p1, p63, p64, p94, p95`), forced collisions, mixed valid/OOR stress (`96..127`), `we=0` poison, broadcast bypasses, and random mid-sim reset spikes. | All 57 bins re-hit across randomized sequences | PASS |

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run PRF_FP --num-seeds 10 --vcd-on-fail --io-trace
```

| Metric | Result |
| :--- | :--- |
| **Seeds Run** | `10 / 10` |
| **Seeds Passed** | `10` |
| **Seeds Failed** | `0` |
| **Total Sequences Verified** | `11,031` (pre-edge + post-edge 6-port checks = `132,372` 64-bit read comparisons) |
| **Functional Coverage** | `57 / 57` bins goal-met (`100%`) |
| **Wall Time** | `9.70s` |

### Per-Seed Breakdown

| Seed | Status | Sequences Verified | Elapsed |
| :--- | :--- | ---: | ---: |
| `0xE34C00D3` | PASS | 1,150 | 0.03s |
| `0x059A3C2B` | PASS | 1,222 | 0.03s |
| `0x1340E84E` | PASS | 1,044 | 0.03s |
| `0xB141F484` | PASS | 988 | 0.03s |
| `0x4E6CAB09` | PASS | 1,042 | 0.03s |
| `0xD4F67218` | PASS | 1,164 | 0.03s |
| `0x88D00E36` | PASS | 1,164 | 0.03s |
| `0x366B468D` | PASS | 1,168 | 0.03s |
| `0xDE3A51A4` | PASS | 976 | 0.02s |
| `0x5F4A3A91` | PASS | 1,113 | 0.02s |

---

## 4. Black-Box DV Findings

**None.** All 10 randomized seeds (`11,031` verified sequences, `132,372` 64-bit pre/post-edge read comparisons) matched the documented 96-entry, 7-bit-tag, 2-copy replicated-bank `PRF_FP` specification with zero mismatches, zero post-edge glitches, zero out-of-range bypass/aliasing violations, and `57 / 57` functional coverage bins satisfied.
