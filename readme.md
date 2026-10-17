# RISC-V SoC Project

This repository contains the design and implementation of a RISC-V System on Chip (SoC) with the following specifications:

- **Dual Core CPU** with a shared L2 Cache
- **USB Controller** for USB interface
- **System Memory** for storage and data transfer
- **Small GPU** for graphical operations (details to be specified)

## DISCLAIMER

This project is/was being developed using Google Gemini IE Generative AI. I am using/used this because I felt that the plans for the project were extremely ambitious (For a single person) and I wanted to test how much AI can actually assist in Hardware Design. For reference, I have accredited degrees in computer architecture and VLSI circuit design, as such I can understand the output and discern right from wrong in this context. ***IT IS EXTREMELY IMPORTANT*** that anyone who uses generative AI for anything understands that AI is not a replacement, but a tool.

***I DO NOT CONDONE THE USE OF AI*** for things like creative work (art, graphics, music, video) and the expansive, infititely scaling nature of the AI industry and the expansion of data centers as they have legitmate impacts on the environment and society. While I'd very much prefer to use a local LLM for this project, my testing with my current configuration has not yielded good results. When I have the resources to do so, I will look to switch to a local LLM for this project.

## Tools Used

- **Verilator**: For linting, simulation, and verification of the RTL (Register-Transfer Level) design.
- **LibreLane**: For synthesis, place, and route of the RTL design.
- **OpenRAM**: For creating SRAM macros to be integrated into the SoC.
- **Google Gemini/Anigravity**: For generating code and assisting in the design process.

## Directory Structure

- **rtl/**: Contains the Verilog and SystemVerilog source files for the SoC components.
- **LibreLane/**: Includes the LibreLane scripts and configuration files for synthesis.
- **OpenRAM/**: Houses the OpenRAM configuration files and generated SRAM macros.
- **Verilator/**: Contains the Verilator scripts for simulation and verification.
- **scripts/**: Contains utility scripts for automating various tasks in the project.
- **docs/**: Documentation related to the project, including design specifications and user guides.
