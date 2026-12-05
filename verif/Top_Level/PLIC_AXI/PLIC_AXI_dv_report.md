# Black-Box Design Verification Report: `PLIC_AXI`

## 1. Verification Artifacts & References
- **Specification**: [PLIC_AXI.json](docs/rtl_docs_db/Top_Level/PLIC_AXI.json) & [RTL_Documentation.pdf](docs/RTL_Documentation.pdf)
- **Testbench**: [PLIC_AXI_tb.cpp](verif/Top_Level/PLIC_AXI/PLIC_AXI_tb.cpp)
- **Representative Trace**: [PLIC_AXI.trace](verif/Top_Level/PLIC_AXI/PLIC_AXI.trace) (seed `0x6D4C3B2F`)
- **Regression Summary**: [summary.json](verif/Top_Level/PLIC_AXI/build/regress/summary.json)

---

## 2. Layered Black-Box DV Architecture
The testbench is derived strictly from `docs/rtl_docs_db/Top_Level/PLIC_AXI.json` with zero inspection of RTL sources:
1. **Generator (`PLIC_AXI_Generator`)**: Combines directed functional tests, boundary/corner cases, negative/GIGO stimulus (`dv::NegPolicy`), and weighted constrained-random sequences (`dv::DvRng`, `dv::WeightedPicker`).
2. **Driver**: Assigns monotonically increasing `seq_id` values and drives flattened AXI4 slave channels (`bus_ar*`, `bus_rready`, `bus_aw*`, `bus_w*`, `bus_bready`), `irq_src`, and `reset` with configurable AXI4 wait-state backpressure (`r_wait`, `w_delay`, `b_wait`).
3. **Passive Pin-Level Monitors (`PLIC_AXI_InMonitor`, `PLIC_AXI_OutMonitor`)**: Observe only `const VPLIC_AXI_dv*` pins each cycle, verify AXI4 `R` and `B` channel stability while `rready=0` or `bready=0`, and log cycle-collapsed activity to `verif/Top_Level/PLIC_AXI/PLIC_AXI.trace`.
4. **Checker / Scoreboard (`PLIC_AXI_Checker`)**: Independent C++ golden reference model tracking `priority[1..8]`, `enable[0..1][1..8]`, `threshold[0..1]`, `pending[1..8]`, `in_flight[1..8]`, and AXI4 read/write FSM state, checking `meip_irq`, `seip_irq`, `rdata`, `rresp`, `rlast`, and `bresp` on every cycle.

---

## 3. Test Plan & Coverage Summary
### Verified Features & Scenarios
- **Post-Reset Defaults**: Verified all 8 priority registers, pending bitmap, Context 0/1 enable bitmaps, Context 0/1 thresholds, and claim registers read `0x00000000` after synchronous reset, with `meip_irq=0` and `seip_irq=0`.
- **Register Map R/W & Masking**: Verified 3-bit masking (`0..7`) on `priority_q[1..8]` (`+0x000004..+0x000020`) and `threshold_q[0..1]` (`+0x200000`, `+0x201000`), and Context 0/1 enable bitmaps (`+0x002000`, `+0x002080`).
- **Level-Sensitive Gateway & Claim/Complete**:
  - Verified `irq_src[i]` latches `pending_q[i]=1` and persists after `irq_src[i]` deasserts.
  - Verified atomic claim (`+0x200004` / `+0x201004` read handshake) clears `pending_q[id]` and sets `in_flight_q[id]=1`, preventing re-latching while in-flight.
  - Verified complete write clears `in_flight_q[id]`, allowing re-latching if `irq_src[id]` remains high.
- **Priority Arbitration & Dual-Context Independence**:
  - Verified strict `priority > threshold` comparison (equal priority does not fire).
  - Verified tie-breaking in favor of the lowest source ID.
  - Verified independent Context 0 (`meip_irq`) and Context 1 (`seip_irq`) arbitration.
- **AXI4 Protocol & Bursts**: Verified single-beat and multi-beat `INCR` burst reads/writes, `rready`/`bready` backpressure stability, and `wvalid` delays.
- **Negative / GIGO & Mid-Flight Reset**: Verified writes to read-only `pending` (`+0x001000`), `wstrb=0` writes, invalid complete IDs (`0`, `15`), unmapped address reads/writes (`+0x300000`, `+0x000000`), and mid-flight synchronous reset recovery.

---

## 4. Multi-Seed Regression Results
Executed via:
```bash
python3 .agents/skills/verilator-dv/scripts/dv_manager.py run PLIC_AXI --num-seeds 10 --vcd-on-fail
```

| Metric | Value |
| :--- | :--- |
| **Seeds Run** | 10 / 10 |
| **Seeds Passed** | 10 |
| **Seeds Failed** | 0 |
| **Total Sequences Verified** | 2122 |
| **Wall Time** | 9.97s |
| **Functional Coverage** | 15 / 16 bins goal-met (`verif/coverage_db.json`) |

### Per-Seed Breakdown
| Seed | Status | Sequences Verified | Cycles | Elapsed |
| :--- | :--- | :---: | :---: | :---: |
| `0x6D4C3B2F` | PASS | 221 | 740 | 0.02s |
| `0x3ABF255F` | PASS | 177 | 568 | 0.02s |
| `0xB765A6F2` | PASS | 176 | 575 | 0.02s |
| `0x8CBA9B4F` | PASS | 215 | — | 0.01s |
| `0xE7F5D88F` | PASS | 176 | 585 | 0.02s |
| `0xFFF7EE83` | PASS | 230 | 809 | 0.02s |
| `0xECDA9C3C` | PASS | 214 | — | 0.01s |
| `0x708D9453` | PASS | 178 | — | 0.01s |
| `0xFAC099C9` | PASS | 274 | — | 0.01s |
| `0x054F3F60` | PASS | 261 | — | 0.01s |

---

## 5. Black-Box DV Findings
No failures or specification discrepancies were observed across all 10 seeds (2122 sequences).
