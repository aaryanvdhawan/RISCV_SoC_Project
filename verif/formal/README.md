# Formal Verification (`verif/formal/`)

SymbiYosys (`sby` + `z3`) formal verification suites organized in per-unit folders (`verif/formal/<Module>/`).

## Suites

| Suite | Target | Tasks | Status | Key Properties |
| :--- | :--- | :--- | :---: | :--- |
| `verif/formal/AXI_Interconnect/AXI_Interconnect.sby` | `rtl/Top_Level/AXI_Interconnect.sv` | `bmc`, `prove`, `cover` | **PASS** | No double-grant (AR/R/AW/W/B), `DECERR` (`2'b11`) on all unmapped & BootROM-write accesses across 8 slaves, address decode soundness, read-only protection |
| `verif/formal/PLIC_AXI/PLIC_AXI.sby` | `rtl/Top_Level/PLIC_AXI.sv` | `bmc`, `prove`, `cover` | **PASS** | Gateway mutual exclusion (`!(pending && in_flight)`), claim ID bounds, enable/threshold masking, AXI4 `rdata`/`bresp` stability under stall |
| `verif/formal/GPIO_AXI/GPIO_AXI.sby` | `rtl/Top_Level/GPIO_AXI.sv` | `bmc`, `prove`, `cover` | **PASS** | Reset clears outputs/IRQs, AXI4 channel mutual exclusion & `OKAY` response, zero-strobe write filtering, 2-FF input sync & W1C vs. edge race, RO `DATA_IN` |

## Running Locally (Outside Sandbox with Nix `sby` + `z3`)

```bash
./flow.py sby                                  # Run all formal suites
./flow.py sby AXI_Interconnect GPIO_AXI        # Run specific suite(s)

# Or invoke SymbiYosys directly:
source env.sh
sby -f verif/formal/AXI_Interconnect/AXI_Interconnect.sby
sby -f verif/formal/PLIC_AXI/PLIC_AXI.sby
sby -f verif/formal/GPIO_AXI/GPIO_AXI.sby
```
