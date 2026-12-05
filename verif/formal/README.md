# Formal Verification (`verif/formal/`)

SymbiYosys (`sby` + `z3`) formal verification suites organized in per-unit folders (`verif/formal/<Module>/`).

## Suites

| Suite | Target | Tasks | Status | Key Properties |
| :--- | :--- | :--- | :---: | :--- |
| `verif/formal/AXI_Interconnect/AXI_Interconnect.sby` | `rtl/Top_Level/AXI_Interconnect.sv` | `bmc`, `prove`, `cover` | **PASS** | No double-grant (AR/R/AW/W/B), `DECERR` (`2'b11`) on all unmapped & BootROM-write accesses, address decode soundness, read-only protection |
| `verif/formal/PLIC_AXI/PLIC_AXI.sby` | `rtl/Top_Level/PLIC_AXI.sv` | `bmc`, `prove`, `cover` | **PASS** | Gateway mutual exclusion (`!(pending && in_flight)`), claim ID bounds, enable/threshold masking, AXI4 `rdata`/`bresp` stability under stall |

## Running Locally (Outside Sandbox with Nix `sby` + `z3`)

```bash
source env.sh
sby -f verif/formal/AXI_Interconnect/AXI_Interconnect.sby 2>&1 | tee verif/formal/AXI_Interconnect/AXI_Interconnect_sby.log
sby -f verif/formal/PLIC_AXI/PLIC_AXI.sby 2>&1 | tee verif/formal/PLIC_AXI/PLIC_AXI_sby.log
```
