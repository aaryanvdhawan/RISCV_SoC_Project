`timescale 1ns/1ps
// ============================================================================
// sram_macros_behav.sv — PDK-Independent Behavioral Synchronous SRAM Models
// ============================================================================
// Exposes the exact same module names and port lists as
// `rtl/PD/sram_macros_sky130.sv` so functional simulation, Verilator lint,
// BootROM BIST, and black-box DV run cleanly without Sky130 PDK dependencies.
//
// Both modules model clean, deterministic single-edge `posedge clk`
// synchronous read/write behavior matching the Sky130 OpenRAM macros:
//   - sram_sp_32x128    : 128 x 32-bit (512 B)  -> sky130_sram_512b_1rw_32x128
//   - sram_sp_64x128_wm : 128 x 64-bit (1 KB)   -> sky130_sram_1kbyte_1rw_64x128
// ============================================================================

module sram_sp_32x128 (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [6:0]  addr,   // 7-bit word address (128 words)
    input  logic [31:0] din,    // 32-bit write data
    output logic [31:0] dout    // 32-bit synchronous read data
);

    logic [31:0] mem [0:127];

    always_ff @(posedge clk) begin
        if (!cs_n) begin
            if (!we_n) begin
                mem[addr] <= din;
            end else begin
                dout <= mem[addr];
            end
        end
    end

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

    logic [63:0] mem [0:127];

    always_ff @(posedge clk) begin
        if (!cs_n) begin
            if (!we_n) begin
                for (int b = 0; b < 8; b++) begin
                    if (wmask[b]) begin
                        mem[addr][b*8 +: 8] <= din[b*8 +: 8];
                    end
                end
            end else begin
                dout <= mem[addr];
            end
        end
    end

endmodule
