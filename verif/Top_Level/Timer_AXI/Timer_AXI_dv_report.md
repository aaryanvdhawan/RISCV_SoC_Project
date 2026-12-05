# Black-Box Design Verification Report: `Timer_AXI`

- **Module**: `Timer_AXI` (`Top_Level`)
- **Specification Source**: `docs/rtl_docs_db/Top_Level/Timer_AXI.json`
- **Testbench**: `verif/Top_Level/Timer_AXI/Timer_AXI_tb.cpp`
- **Cycle-Collapsed Trace (on `--io-trace`)**: `verif/Top_Level/Timer_AXI/Timer_AXI.trace`
- **Coverage Database**: `verif/coverage_db.json`
- **Verification Status**: **PASS** (10 / 10 seeds passed, 0 failures, 0 protocol errors)

---

## 1. Layered Black-Box Verification Architecture

Derived strictly from `docs/rtl_docs_db/Top_Level/Timer_AXI.json` without inspecting RTL source files:

1. **`Timer_AXI_Generator`**: Produces a directed, corner-case, collision, AXI burst/backpressure, and seeded constrained-random stimulus stream (`dv::DvRng` + `dv::WeightedPicker` + `dv::INT32_CORNERS`).
2. **`Timer_AXI_Driver`**: Assigns monotonically increasing `seq_id` values and drives flattened `axi4_if.slave` master pins (`bus_ar*`, `bus_rready`, `bus_aw*`, `bus_w*`, `bus_bready`) and synchronous `reset` with configurable `rready`, `wvalid`, and `bready` wait-state stalls and concurrent R+W launches.
3. **`Timer_AXI_InMonitor` & `Timer_AXI_OutMonitor`**: Strictly passive pin-level observers (`const VTimer_AXI_dv* dut` only) that sample all inputs/outputs every cycle, verify AXI4 channel stability across `valid && !ready` stalls, and feed transactions to the Checker and `dv::CycleTraceLogger`.
4. **`Timer_AXI_Checker`**: Independent cycle-accurate Golden Reference Model implementing both AXI4 FSMs (`r_state_t`, `w_state_t`), the 6-register map + RAZ/WI unmapped space, byte-strobed & zero-strobe write filtering, prescaler/counter/match/one-shot/auto-reload semantics, same-cycle write/tick/W1C precedence, combinational `pwm_out`, and level-sensitive `timer_irq`. Checks every output pin on every active cycle.

---

## 2. Test Plan & Functional Coverage (36 / 36 Bins — 100.0%)

| Category | Verified Scenarios & Corner Cases | Coverage Bins (Goal-Met) |
| :--- | :--- | :--- |
| **Reset** | Initial synchronous active-high reset & mid-flight reset; verifies `CTRL=0`, `PRESCALER=0`, `COUNT=0`, `COMPARE=0xFFFF_FFFF`, `STATUS=0`, `PWM_DUTY=0`, `pwm_out=0`, `timer_irq=0`, and AXI idle ready states. | `reset/initial`, `reset/mid_flight` |
| **Register Map & Strobes** | Full-word & partial byte-strobed (`0x1..0xE`) RW across `CTRL`, `PRESCALER`, `COUNT`, `COMPARE`, `STATUS` (W1C bit 0), and `PWM_DUTY`; `CTRL[31:4]` and `STATUS[31:1]` RAZ masking; zero-strobe (`wstrb=4'b0000`) write filtering (no register update, no `presc_cnt_q` clear, no W1C clear); unmapped offsets RAZ/WI with `OKAY` (`2'b00`) and upper-address aliasing. | `reg_rd/{CTRL,PRESCALER,COUNT,COMPARE,STATUS,PWM_DUTY,UNMAPPED_RAZ}`, `reg_wr/{CTRL,PRESCALER,COUNT,COMPARE,STATUS_W1C,PWM_DUTY,UNMAPPED_WI}`, `wstrb/{zero_filtered,partial,full}` |
| **Prescaler & Counting** | `PRESCALER=0` (1-cycle tick) and `PRESCALER>0` (tick every `PRESCALER+1` cycles); hold behavior when `CTRL.en=0`; mid-count `PRESCALER` write clearing `presc_cnt_q=0`; 32-bit boundary (`0xFFFFFFFE -> 0xFFFFFFFF`). | `timer/tick_presc0`, `timer/tick_presc_gt0`, `timer/presc_wr_clears_cnt` |
| **One-Shot & Auto-Reload** | One-shot match (`auto_reload=0`: sets `STATUS.match_flag`, clears `CTRL.en`, holds `COUNT`); `COUNT > COMPARE` and `COUNT == COMPARE == 0` immediate-match edge cases; auto-reload match (`auto_reload=1`: sets `STATUS.match_flag`, resets `COUNT=0`, keeps `CTRL.en=1`). | `timer/match_oneshot`, `timer/match_autoreload` |
| **Same-Cycle Precedence** | Match tick vs. same-cycle `STATUS` W1C (match wins -> `match_flag=1`); tick vs. same-cycle `COUNT` AXI write (AXI write overrides tick update); one-shot match vs. same-cycle `CTRL` write keeping `en=1` (AXI write overrides one-shot clear). | `collision/match_vs_w1c`, `collision/tick_vs_count_wr`, `collision/oneshot_vs_ctrl_wr` |
| **Interrupt & PWM** | `timer_irq = STATUS.match_flag && CTRL.irq_en` (asserted & masked); `pwm_out = CTRL.pwm_en && CTRL.en && (COUNT < PWM_DUTY)` across 0%, partial, 100% duty cycles, `COUNT == PWM_DUTY` boundary, and `en`/`pwm_en` gating. | `irq/asserted`, `irq/masked`, `pwm/high`, `pwm/low_while_en` |
| **AXI4 Protocol & Stress** | Multi-beat INCR read bursts (`arlen=1..7`), multi-beat INCR write bursts (`awlen=1..5`), concurrent independent Read + Write transactions, `rready` / `wvalid` / `bready` backpressure stalls, and AXI channel pin-stability checks. | `axi/burst_read`, `axi/burst_write`, `axi/concurrent_rw`, `axi/rready_backpressure`, `axi/bready_backpressure` |

---

## 3. Multi-Seed Regression Results

Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run Timer_AXI --num-seeds 10 --vcd-on-fail
```

- **Seeds Run**: 10 / 10
- **Seeds Passed**: 10
- **Seeds Failed**: 0
- **Total Sequences Verified**: 4,783
- **Functional Coverage**: 36 / 36 bins (100.0%)
- **AXI Protocol Stability Errors**: 0

| Seed | Status | Sequences Verified | Wall Time |
| :--- | :---: | :---: | :---: |
| `0x0316C541` | PASS | 464 | 0.02s |
| `0x359548EC` | PASS | 613 | 0.02s |
| `0x4DCD48A8` | PASS | 452 | 0.02s |
| `0x507C82BE` | PASS | 465 | 0.01s |
| `0x97B93B78` | PASS | 487 | 0.01s |
| `0x9E2F21A1` | PASS | 387 | 0.01s |
| `0xA1C9873E` | PASS | 393 | 0.01s |
| `0xA5488887` | PASS | 511 | 0.02s |
| `0xAC896139` | PASS | 515 | 0.02s |
| `0xCCA8B3CD` | PASS | 496 | 0.01s |

---

## 4. Black-Box DV Findings

- **No RTL defects found.** All 10 randomized multi-seed regressions (4,783 checked sequences across all directed, corner, collision, AXI burst/backpressure, and constrained-random scenarios) passed with zero mismatches against `docs/rtl_docs_db/Top_Level/Timer_AXI.json`.
- **Verified Specification Detail**: When a partial-strobe AXI write (`wstrb != 4'b0000`) to `COUNT` occurs on the exact same cycle as a `timer_tick`, the AXI write completely overrides the tick update (`count_q` takes the byte-strobed merge against pre-edge `count_q`, preventing torn carry corruption), consistent with the specification rule *"Same-cycle AXI writes to CTRL or COUNT override the tick update."*
