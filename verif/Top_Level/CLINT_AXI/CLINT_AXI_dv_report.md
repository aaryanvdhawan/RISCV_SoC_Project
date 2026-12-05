# Black-Box Design Verification Report: `CLINT_AXI` (`Top_Level`)

## 1. Verification Artifacts & References
- **Specification**: [CLINT_AXI.json](docs/rtl_docs_db/Top_Level/CLINT_AXI.json)
- **Layered C++ Testbench**: [CLINT_AXI_tb.cpp](verif/Top_Level/CLINT_AXI/CLINT_AXI_tb.cpp)
- **Representative Cycle Trace**: [CLINT_AXI.trace](verif/Top_Level/CLINT_AXI/CLINT_AXI.trace)
- **Regression Summary JSON**: [summary.json](verif/Top_Level/CLINT_AXI/build/regress/summary.json)

---

## 2. Test Plan & Coverage Summary
The black-box layered C++ testbench (`CLINT_AXI_Generator`, `CLINT_AXI_Driver`, passive `CLINT_AXI_InMonitor` & `CLINT_AXI_OutMonitor`, and `CLINT_AXI_Checker`) is derived strictly from `docs/rtl_docs_db/Top_Level/CLINT_AXI.json` and verifies:
- **Synchronous Reset**: Initial and mid-test `reset` assertion verifying `msip_q=0`, `mtime_q=0`, `mtimecmp_q=0xFFFF_FFFF_FFFF_FFFF`, `msip_irq=0`, `mtip_irq=0`, and `mtime_out=0`.
- **Register Map & Interrupt Logic**:
  - `msip` (`+0x0000`): bit-0 read/write, upper-bit ignore, `wstrb` byte-0 masking, and `msip_irq` propagation.
  - `mtimecmp` (`+0x4000` / `+0x4004`): 64-bit read/write, partial `wstrb`, and `mtip_irq = (mtime_q >= mtimecmp_q)` threshold transitions (`0 -> 1` and `1 -> 0`).
  - `mtime` (`+0xBFF8` / `+0xBFFC`): free-running `+1` increment per non-reset cycle (`next_mtime = mtime_q + 1`), per-byte `wstrb` write override precedence (unwritten bytes receive `next_mtime`), 32-bit-to-64-bit rollover (`0xFFFF_FFFF -> 0x1_0000_0000`), and `mtime_out` export.
- **AXI4 Protocol & Negative/GIGO Cases**:
  - Single-beat and multi-beat INCR reads/writes (`arlen`/`awlen` 0..3).
  - Byte-lane `wstrb` masking including `wstrb == 4'b0000` (ignored without side effects).
  - Unmapped offsets (RAZ/WI with `OKAY` response).
  - AXI4 backpressure (`rready=0`, `bready=0`, `wvalid=0` stall cycles).
- **Functional Coverage**: `6/6` bins goal-met (`axi_read_beat`, `axi_read_burst`, `axi_write_resp`, `axi_write_burst`, `msip_irq_high`, `mtip_irq_high`).

---

## 3. Multi-Seed Regression Result
Executed `python3 .agents/skills/verilator-dv/scripts/dv_manager.py run CLINT_AXI --num-seeds 10 --vcd-on-fail`:

| Metric | Value |
| :--- | :--- |
| **Status** | **PASS** |
| **Seeds Run** | 10 / 10 |
| **Seeds Passed** | 10 |
| **Seeds Failed** | 0 |
| **Total Sequences Verified** | 3,612 |
| **Wall Time** | 9.56s |

### Per-Seed Breakdown
| Seed | Status | Sequences | Duration |
| :--- | :--- | :--- | :--- |
| `0x36ACD16D` | PASS | 394 | 0.01s |
| `0x02C93925` | PASS | 265 | 0.02s |
| `0xDACD912B` | PASS | 393 | 0.01s |
| `0xAD3A57ED` | PASS | 427 | 0.01s |
| `0x3A6ADE8D` | PASS | 361 | 0.02s |
| `0x83F8575D` | PASS | 327 | 0.02s |
| `0x267192D0` | PASS | 316 | 0.03s |
| `0x2F366E14` | PASS | 412 | 0.03s |
| `0x20232EC2` | PASS | 268 | 0.02s |
| `0x6DE4ADAB` | PASS | 449 | 0.01s |

---

## 4. Black-Box DV Findings
None. All 10 randomized seeds (3,612 sequences) passed with zero assertion or golden-model mismatches against `docs/rtl_docs_db/Top_Level/CLINT_AXI.json`.
