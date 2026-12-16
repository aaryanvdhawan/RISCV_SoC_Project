`timescale 1ns/1ps
// ============================================================================
// sram_macros_behav.sv — PDK-Independent Behavioral Synchronous SRAM Models
// ============================================================================
// Exposes the exact same module names and port lists as
// `OpenRAM/wrappers/sram_macros_sky130.sv` so functional simulation, Verilator
// lint, BootROM BIST, and black-box DV run cleanly without Sky130 PDK deps.
//
// All modules model clean, deterministic single-edge `posedge clk`
// synchronous read/write behavior matching the Sky130 OpenRAM macros:
//   - sram_sp_32x128     : 128 x 32-bit (512 B)    -> sky130_sram_512b_1rw_32x128
//   - sram_sp_64x128_wm  : 128 x 64-bit (1 KB)     -> sky130_sram_1kbyte_1rw_64x128
//   - sram_sp_88x64_wm4  : 64  x 88-bit (704 B)    -> sky130_sram_704b_1rw_88x64
//   - sram_sp_64x256_wm  : 256 x 64-bit (2 KB)     -> sky130_sram_2kbyte_1rw_64x256
//   - sram_sp_88x256_wm4 : 256 x 88-bit (2816 B)   -> sky130_sram_2816b_1rw_88x256
//   - sram_sp_112x64_wm2 : 64  x 112-bit (896 B)   -> sky130_sram_896b_1rw_112x64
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


module sram_sp_88x64_wm4 (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [3:0]  wmask,  // Active-high per-way (22-bit) write mask
    input  logic [5:0]  addr,   // 6-bit set address (64 sets)
    input  logic [87:0] din,    // 88-bit write data (4 ways x 22-bit tag)
    output logic [87:0] dout    // 88-bit synchronous read data
);

    logic [87:0] mem [0:63];

    always_ff @(posedge clk) begin
        if (!cs_n) begin
            if (!we_n) begin
                for (int w = 0; w < 4; w++) begin
                    if (wmask[w]) begin
                        mem[addr][w*22 +: 22] <= din[w*22 +: 22];
                    end
                end
            end else begin
                dout <= mem[addr];
            end
        end
    end

endmodule


module sram_sp_64x256_wm (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [7:0]  wmask,  // Active-high per-byte write mask
    input  logic [7:0]  addr,   // 8-bit set address (256 sets)
    input  logic [63:0] din,    // 64-bit write data
    output logic [63:0] dout    // 64-bit synchronous read data
);

    logic [63:0] mem [0:255];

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


module sram_sp_88x256_wm4 (
    input  logic        clk,
    input  logic        cs_n,   // Active-low chip select
    input  logic        we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [3:0]  wmask,  // Active-high per-way (22-bit) write mask
    input  logic [7:0]  addr,   // 8-bit set address (256 sets)
    input  logic [87:0] din,    // 88-bit write data (4 ways x {coh_state[1:0], tag[19:0]})
    output logic [87:0] dout    // 88-bit synchronous read data
);

    logic [87:0] mem [0:255];

    always_ff @(posedge clk) begin
        if (!cs_n) begin
            if (!we_n) begin
                for (int w = 0; w < 4; w++) begin
                    if (wmask[w]) begin
                        mem[addr][w*22 +: 22] <= din[w*22 +: 22];
                    end
                end
            end else begin
                dout <= mem[addr];
            end
        end
    end

endmodule


module sram_sp_112x64_wm2 (
    input  logic         clk,
    input  logic         cs_n,   // Active-low chip select
    input  logic         we_n,   // Active-low write enable (0 = write, 1 = read)
    input  logic [1:0]   wmask,  // Active-high per-way (56-bit) write mask
    input  logic [5:0]   addr,   // 6-bit set address (64 sets)
    input  logic [111:0] din,    // 112-bit write data (2 ways x 56-bit BTB entry)
    output logic [111:0] dout    // 112-bit synchronous read data
);

    logic [111:0] mem [0:63];

    always_ff @(posedge clk) begin
        if (!cs_n) begin
            if (!we_n) begin
                for (int w = 0; w < 2; w++) begin
                    if (wmask[w]) begin
                        mem[addr][w*56 +: 56] <= din[w*56 +: 56];
                    end
                end
            end else begin
                dout <= mem[addr];
            end
        end
    end

endmodule
