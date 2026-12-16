`timescale 1ns/1ps
// ============================================================================
// sram_macros_sky130.sv — Sky130 OpenRAM Macro Synthesis/PnR Wrappers
// ============================================================================
// Drop-in physical implementation replacement for `rtl/Memory/sram_macros_behav.sv`
// selected automatically by `scripts/run_librelane.py --sky130-sram`.
// Lives under `OpenRAM/wrappers/` so `rtl/**/*.sv` simulation/lint/doc scans
// never encounter duplicate module definitions.
//
// Macro mapping:
//   - sram_sp_32x128     -> sky130_sram_512b_1rw_32x128    (33b w/ 1 spare col)
//   - sram_sp_64x128_wm  -> sky130_sram_1kbyte_1rw_64x128  (65b w/ 1 spare col)
//   - sram_sp_88x64_wm4  -> sky130_sram_704b_1rw_88x64     (89b w/ 1 spare col)
//   - sram_sp_64x256_wm  -> sky130_sram_2kbyte_1rw_64x256  (65b w/ 1 spare col)
//   - sram_sp_88x256_wm4 -> sky130_sram_2816b_1rw_88x256   (89b w/ 1 spare col)
// ============================================================================

module sram_sp_32x128 (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [6:0]  addr,   // 7-bit word address (128 words)
    input  logic [31:0] din,    // 32-bit write data
    output logic [31:0] dout    // 32-bit synchronous read data
);
    logic [32:0] dout_raw;
    logic        _unused_spare;
    assign dout          = dout_raw[31:0];
    assign _unused_spare = dout_raw[32];

    /* verilator lint_off PINMISSING */
    sky130_sram_512b_1rw_32x128 u_sram_macro (
        .clk0       (clk),
        .csb0       (cs_n),
        .web0       (we_n),
        .spare_wen0 (1'b0),
        .addr0      (addr),
        .din0       ({1'b0, din}),
        .dout0      (dout_raw)
    );
    /* verilator lint_on PINMISSING */
endmodule


module sram_sp_64x128_wm (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [7:0]  wmask,  // Active-high per-byte write mask
    input  logic [6:0]  addr,   // 7-bit word address (128 words)
    input  logic [63:0] din,    // 64-bit write data
    output logic [63:0] dout    // 64-bit synchronous read data
);
    logic [64:0] dout_raw;
    logic        _unused_spare;
    assign dout          = dout_raw[63:0];
    assign _unused_spare = dout_raw[64];

    /* verilator lint_off PINMISSING */
    sky130_sram_1kbyte_1rw_64x128 u_sram_macro (
        .clk0       (clk),
        .csb0       (cs_n),
        .web0       (we_n),
        .wmask0     (wmask),
        .spare_wen0 (1'b0),
        .addr0      (addr),
        .din0       ({1'b0, din}),
        .dout0      (dout_raw)
    );
    /* verilator lint_on PINMISSING */
endmodule


module sram_sp_88x64_wm4 (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [3:0]  wmask,  // Active-high per-way (22-bit) write mask
    input  logic [5:0]  addr,   // 6-bit set address (64 sets)
    input  logic [87:0] din,    // 88-bit write data (4 ways x 22-bit tag)
    output logic [87:0] dout    // 88-bit synchronous read data
);
    logic [88:0] dout_raw;
    logic        _unused_spare;
    assign dout          = dout_raw[87:0];
    assign _unused_spare = dout_raw[88];

    /* verilator lint_off PINMISSING */
    sky130_sram_704b_1rw_88x64 u_sram_macro (
        .clk0       (clk),
        .csb0       (cs_n),
        .web0       (we_n),
        .wmask0     (wmask),
        .spare_wen0 (1'b0),
        .addr0      (addr),
        .din0       ({1'b0, din}),
        .dout0      (dout_raw)
    );
    /* verilator lint_on PINMISSING */
endmodule


module sram_sp_64x256_wm (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [7:0]  wmask,  // Active-high per-byte write mask
    input  logic [7:0]  addr,   // 8-bit set address (256 words)
    input  logic [63:0] din,    // 64-bit write data
    output logic [63:0] dout    // 64-bit synchronous read data
);
    logic [64:0] dout_raw;
    logic        _unused_spare;
    assign dout          = dout_raw[63:0];
    assign _unused_spare = dout_raw[64];

    /* verilator lint_off PINMISSING */
    sky130_sram_2kbyte_1rw_64x256 u_sram_macro (
        .clk0       (clk),
        .csb0       (cs_n),
        .web0       (we_n),
        .wmask0     (wmask),
        .spare_wen0 (1'b0),
        .addr0      (addr),
        .din0       ({1'b0, din}),
        .dout0      (dout_raw)
    );
    /* verilator lint_on PINMISSING */
endmodule


module sram_sp_88x256_wm4 (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [3:0]  wmask,  // Active-high per-way (22-bit) write mask
    input  logic [7:0]  addr,   // 8-bit set address (256 sets)
    input  logic [87:0] din,    // 88-bit write data (4 ways x {coh_state[1:0], tag[19:0]})
    output logic [87:0] dout    // 88-bit synchronous read data
);
    logic [88:0] dout_raw;
    logic        _unused_spare;
    assign dout          = dout_raw[87:0];
    assign _unused_spare = dout_raw[88];

    /* verilator lint_off PINMISSING */
    sky130_sram_2816b_1rw_88x256 u_sram_macro (
        .clk0       (clk),
        .csb0       (cs_n),
        .web0       (we_n),
        .wmask0     (wmask),
        .spare_wen0 (1'b0),
        .addr0      (addr),
        .din0       ({1'b0, din}),
        .dout0      (dout_raw)
    );
    /* verilator lint_on PINMISSING */
endmodule


module sram_sp_112x64_wm2 (
    input  logic         clk,
    input  logic         cs_n,
    input  logic         we_n,
    input  logic [1:0]   wmask,
    input  logic [5:0]   addr,
    input  logic [111:0] din,
    output logic [111:0] dout
);
    logic [112:0] dout_raw;
    logic         _unused_spare;
    assign dout          = dout_raw[111:0];
    assign _unused_spare = dout_raw[112];

    /* verilator lint_off PINMISSING */
    sky130_sram_896b_1rw_112x64 u_sram_macro (
        .clk0       (clk),
        .csb0       (cs_n),
        .web0       (we_n),
        .wmask0     (wmask),
        .spare_wen0 (1'b0),
        .addr0      (addr),
        .din0       ({1'b0, din}),
        .dout0      (dout_raw)
    );
    /* verilator lint_on PINMISSING */
endmodule
