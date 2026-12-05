# Formal Verification (`verif/formal/`)

SymbiYosys (`sby`) formal verification suites for high-ROI control/arbitration blocks.

## Suites

| Suite | Target | Tasks | Key Properties |
| :--- | :--- | :--- | :--- |
| `AXI_Interconnect.sby` | `rtl/Top_Level/AXI_Interconnect.sv` | `bmc`, `prove`, `cover` | No double-grant (AR/R/AW/W/B), `DECERR` (`2'b11`) on all unmapped & BootROM-write accesses, address decode soundness, read-only protection |
| `PLIC_AXI.sby` | `rtl/Top_Level/PLIC_AXI.sv` | `bmc`, `prove`, `cover` | Gateway mutual exclusion (`!(pending && in_flight)`), claim ID bounds, enable/threshold masking, AXI4 `rdata`/`bresp` stability under stall |

## Running Locally (Outside Sandbox with Nix `sby` + `z3`)

```bash
source env.sh
sby -f verif/formal/AXI_Interconnect.sby
sby -f verif/formal/PLIC_AXI.sby
```
