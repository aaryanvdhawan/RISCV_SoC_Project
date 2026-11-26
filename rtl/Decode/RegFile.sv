`timescale 1ns/1ps
module RegFile #(
    parameter ADDR_WIDTH = 5,
    parameter DATA_WIDTH = 32
)(
    input  logic                   clk,
    input  logic                   reset,
    input  logic [ADDR_WIDTH-1:0]  rs1_addr,
    input  logic [ADDR_WIDTH-1:0]  rs2_addr,
    input  logic [ADDR_WIDTH-1:0]  rd_addr,
    input  logic [DATA_WIDTH-1:0]  rd_data,
    input  logic                   rd_we,
    output logic [DATA_WIDTH-1:0]  rs1_data,
    output logic [DATA_WIDTH-1:0]  rs2_data
);

    // Physical Register Array (32 Registers x 32 Bits)
    logic [DATA_WIDTH-1:0] regs [0:(1<<ADDR_WIDTH)-1];

    // Asynchronous Read Ports with WB-to-ID write-through bypass (x0 hardwired to 0)
    assign rs1_data = (rs1_addr == 5'd0) ? '0 :
                      (rd_we && (rd_addr == rs1_addr)) ? rd_data : regs[rs1_addr];
    assign rs2_data = (rs2_addr == 5'd0) ? '0 :
                      (rd_we && (rd_addr == rs2_addr)) ? rd_data : regs[rs2_addr];

    // Sequential Write Port 
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int j = 0; j < (1<<ADDR_WIDTH); j++) begin
                regs[j] <= '0;
            end
        end 
        else if (rd_we && (rd_addr != 5'd0)) begin
            regs[rd_addr] <= rd_data;
        end
    end

endmodule
