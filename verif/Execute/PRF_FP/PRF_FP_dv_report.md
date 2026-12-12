# Black-Box Design Verification Report: `PRF_FP`

- **Module**: `PRF_FP` (Stage / Category: `Execute`)
- **Verification Methodology**: Clean-room Black-Box Verilator C++ DV (strictly derived from documentation; zero RTL inspection)
- **Specification Source**: `docs/rtl_docs_db/Execute/PRF_FP.json`
- **Testbench**: `verif/Execute/PRF_FP/PRF_FP_tb.cpp`
- **Representative I/O Trace**: `verif/Execute/PRF_FP/PRF_FP.trace`
- **Regression Summary JSON**: `verif/Execute/PRF_FP/build/regress/summary.json`
- **Coverage Database**: `verif/coverage_db.json`
- **Overall Verdict**: **PASS** (`10 / 10` seeds passed, `8,488` sequences verified, `0` failures, `42 / 42` functional coverage bins goal-met)

---

## 1. Layered C++ Testbench Architecture

`verif/Execute/PRF_FP/PRF_FP_tb.cpp` implements the decoupled 4-component black-box architecture using shared `verif/common/` infrastructure (`dv_harness.hpp`, `dv_rand.hpp`, `dv_coverage.hpp`, `trace_logger.hpp`):

1. **Generator (`PRF_FP_Generator`)**: Combines directed suites, 64-bit walking-1/walking-0 and IEEE-754 `FP64_CORNERS` / NaN-boxed `FP32_CORNERS` sweeps, negative/disabled-write poison tests, mid-simulation reset-over-write tests, and a seeded weighted constrained-random stress bank (`dv::DvRng` + `dv::WeightedPicker`).
2. **Driver (`PRF_FP_Driver`)**: Pops transactions, tracks monotonic `seq_id`, and drives packed DUT inputs (`reset`, `we[2:0]`, `waddr[17:0]`, `wdata[191:0]`, `raddr[35:0]`) on the falling clock edge (`clk = 0`).
3. **Passive Pin-Level Monitors (`PRF_FP_InMonitor`, `PRF_FP_OutMonitor`)**: Connected strictly to `const VPRF_FP_dv* dut` with zero coupling to the Generator or Driver.
   - Samples and verifies combinational `rdata[383:0]` **before `posedge clk`** (directly proving true zero-cycle combinational write-to-read bypass before synchronous storage latches).
   - Samples `rdata[383:0]` again **after `posedge clk`** to verify glitch-free post-edge stability, then commits synchronous state in the golden model.
   - Writes cycle-collapsed, strictly column-aligned trace logs via `dv::CycleTraceLogger`.
4. **Checker / Scoreboard (`PRF_FP_Checker`)**: Independent 64x64-bit golden register file (`p0..p63`, all writable including `p0`) with synchronous active-high reset, 3-port synchronous write (highest port index `w` priority on collision), and 6-port combinational read with highest-port-index same-cycle bypass.

---

## 2. Verification Test Plan & Coverage Matrix

All 42 black-box functional coverage bins reached their target goals across the 10-seed regression (`42 / 42` bins covered in every seed):

| Test Phase / Feature | Verification Description | Coverage Bins | Status |
| :--- | :--- | :--- | :--- |
| **Initial Synchronous Reset** | Hold `reset=1` for 3 cycles; read all 64 registers `p0..p63` across `r0..r5` verifying `64'h0`. | `reset/initial_reset`, `reg/all_64_entries_read` | PASS |
| **Writable `p0` (`f0 != x0`)** | Write distinct FP64 & NaN-boxed FP32 values to `p0` via each port `w0`, `w1`, `w2`; verify same-cycle broadcast bypass and next-cycle persistence. | `reg/p0_write_and_read` | PASS |
| **Full 64-Entry & 64-Bit Integrity** | Walking-1 (`1ULL << i`), walking-0 (`~(1ULL << i)`), `FP64_CORNERS`, and NaN-boxed `FP32_CORNERS` written across `p0..p63` at full `3W` rate and read back across `6R` with zero aliasing. | `reg/all_64_entries_written`, `reg/p63_write_and_read`, `data/full_64bit_ones_and_zeros`, `bandwidth/full_3w_6r_distinct` | PASS |
| **Exhaustive `6R x 3W` Bypass Matrix** | Every `(r, w)` pair (`r in 0..5`, `w in 0..2`) tested pre-`posedge clk` against stale storage + disabled-port poison on the same target address, followed by next-cycle `we=0` commit check. | `bypass/r0_from_w0` .. `bypass/r5_from_w2` (18 bins), `bypass/non_bypass_read` | PASS |
| **Broadcast Bypass** | Each write port `w0`, `w1`, `w2` simultaneously bypassed onto all 6 read ports (`r0..r5`) on `p0`, `p31`, and `p63`. | `bypass/broadcast_all_6r` | PASS |
| **Write-Write Collision Priority** | Same-cycle collisions across `w0+w1` (`w1` wins), `w0+w2` (`w2` wins), `w1+w2` (`w2` wins), and `w0+w1+w2` (`w2` wins) on `p0`, mid-range, and `p63`, checking both same-cycle bypass and next-cycle committed storage. | `collision/w0_vs_w1_w1_wins`, `collision/w0_vs_w2_w2_wins`, `collision/w1_vs_w2_w2_wins`, `collision/w0_w1_w2_w2_wins` | PASS |
| **Disabled Write Negative / `we` Masks** | All 8 `we[2:0]` bitmasks (`0..7`); `we=0` with poison `wdata` matching `raddr`; disabled higher ports (`w1`/`w2`) matching an active lower port's `waddr` with poison data (must not override). | `we_mask/0` .. `we_mask/7`, `bypass/disabled_we_no_bypass`, `collision/disabled_higher_port_no_override` | PASS |
| **Mid-Sim Reset Over Active Writes** | Assert `reset=1` simultaneously with `we=3'b111` and non-zero `wdata` targeting `p0`, `p31`, `p63`; immediately read all 64 registers on `reset=0, we=0` verifying all entries cleared to `64'h0`. | `reset/mid_sim_reset_with_active_we` | PASS |
| **Weighted Constrained-Random Stress** | Seed-derived `450..750` random cycles per seed mixing full `3W+6R`, 4-reg hotset contention (`p0, p1, p31, p63`), forced collisions, `we=0` poison, broadcast bypasses, and random mid-sim reset spikes. | All 42 bins re-hit across randomized sequences | PASS |

> **Parameter Boundary Note**: With default parameters `ENTRIES = 64` and `TAG_W = 6`, all 6-bit addresses `0..63` satisfy `addr < ENTRIES`, so out-of-range tags (`addr >= ENTRIES`) are structurally unreachable on the default 6-bit port interface.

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
| **Total Sequences Verified** | `8,488` (pre-edge + post-edge 6-port checks = `101,856` 64-bit read comparisons) |
| **Functional Coverage** | `42 / 42` bins goal-met (`100%`) |
| **Wall Time** | `3.69s` |

### Per-Seed Breakdown

| Seed | Status | Sequences Verified | Cycles | Elapsed |
| :--- | :--- | ---: | ---: | ---: |
| `0x92D0CFFC` | PASS | 888 | 914 | 0.027s |
| `0x80113277` | PASS | 903 | 927 | 0.021s |
| `0x077958C1` | PASS | 855 | 880 | 0.019s |
| `0xE4DDC8CE` | PASS | 884 | 914 | 0.021s |
| `0x83F21B16` | PASS | 857 | 885 | 0.020s |
| `0xE37453FF` | PASS | 771 | 793 | 0.019s |
| `0x239C98F7` | PASS | 840 | 860 | 0.019s |
| `0x172761BD` | PASS | 750 | 764 | 0.023s |
| `0xDCA6BF41` | PASS | 917 | 938 | 0.019s |
| `0x0C18E62C` | PASS | 823 | 837 | 0.019s |

---

## 4. Black-Box DV Findings

**None.** All 10 randomized seeds (`8,488` verified sequences) matched the documented `PRF_FP` specification with zero mismatches, zero post-edge glitches, and `42 / 42` functional coverage bins satisfied.
