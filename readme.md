# RISC-V SoC Project

This repository contains the design and implementation of a RISC-V System on Chip (SoC) with the following specifications:
- **Dual Core CPU** with a shared L2 Cache
- **USB Controller** for USB interface
- **System Memory** for storage and data transfer
- **Small GPU** for graphical operations (details to be specified)

## Tools Used

- **Verilator**: For linting, simulation, and verification of the RTL (Register-Transfer Level) design.
- **LibreLane**: For synthesis, place, and route of the RTL design.
- **OpenRAM**: For creating SRAM macros to be integrated into the SoC.

## Directory Structure

- **rtl/**: Contains the Verilog and SystemVerilog source files for the SoC components.
- **LibreLane/**: Includes the LibreLane scripts and configuration files for synthesis.
- **OpenRAM/**: Houses the OpenRAM configuration files and generated SRAM macros.
- **Verilator/**: Contains the Verilator scripts for simulation and verification.
- **scripts/**: Contains utility scripts for automating various tasks in the project.
- **docs/**: Documentation related to the project, including design specifications and user guides.

