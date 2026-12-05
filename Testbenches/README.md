# Legacy SystemVerilog Testbenches (`Testbenches/`)

Standalone `.sv` testbenches kept alongside the C++ DV suite. Return to the [main README](../readme.md).

- [`RISCV_Core_InOrder_tb.sv`](RISCV_Core_InOrder_tb.sv): runs the `BootROM_AXI` self-test (RV32IMFD, hazards, IEEE-754 special values).
- [`RV32M_tb.sv`](RV32M_tb.sv): `RV32M` unit testbench.

```bash
./flow.py verilator Testbenches/RISCV_Core_InOrder_tb.sv
```

New verification belongs in [`verif/`](../verif/README.md).
