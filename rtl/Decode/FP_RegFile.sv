`timescale 1ns/1ps
module FP_RegFile (
    input  logic        clk,
    input  logic        reset,
    
    // Write Port
    input  logic [4:0]  rd_addr,
    input  logic [63:0] rd_data,
    input  logic        we,        // Write Enable
    
    // Read Ports
    input  logic [4:0]  rs1_addr,
    output logic [63:0] rs1_data,
    
    input  logic [4:0]  rs2_addr,
    output logic [63:0] rs2_data,
    
    input  logic [4:0]  rs3_addr,
    output logic [63:0] rs3_data
);

    // 32 registers, each 64-bits wide
    logic [63:0] f_regs [31:0];

    // Synchronous Write: f0 is writable in RISC-V FP
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int i = 0; i < 32; i++) begin
                f_regs[i] <= 64'hFFFFFFFFFFFFFFFF; // Initialize to boxed NaNs
            end
        end else if (we) begin
            f_regs[rd_addr] <= rd_data;
        end
    end

    // Asynchronous Reads with WB-to-ID write-through bypass (f0 is writable in RISC-V FP)
    assign rs1_data = (we && (rd_addr == rs1_addr)) ? rd_data : f_regs[rs1_addr];
    assign rs2_data = (we && (rd_addr == rs2_addr)) ? rd_data : f_regs[rs2_addr];
    assign rs3_data = (we && (rd_addr == rs3_addr)) ? rd_data : f_regs[rs3_addr];

endmodule
