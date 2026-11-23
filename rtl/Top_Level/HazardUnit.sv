`timescale 1ns/1ps
module HazardUnit (
    input  logic [4:0]  rs1_ID, rs2_ID,
    input  logic [4:0]  rd_EX, rs1_EX, rs2_EX,
    input  logic        PCSrc_EX, ResultSrc_EX,
    input  logic [4:0]  rd_MEM,
    input  logic        RegWrite_MEM,
    input  logic [4:0]  rd_WB,
    input  logic        RegWrite_WB,
    input  logic        busy_EX,    // From RV32M Multiplier/Divider
    input  logic        l1_stall,  // From IF stage L1I Cache Miss
    input  logic [4:0]  rs3_EX,
    input  logic        fpRegWrite_MEM,
    input  logic        fpRegWrite_WB,

    output logic        stall_IF,
    output logic        stall_ID,
    output logic        stall_EX,
    output logic        stall_MEM,
    output logic        stall_WB,
    output logic        flush_ID,
    output logic        flush_EX,
    output logic        flush_MEM,
    output logic [1:0]  forwardA_EX,
    output logic [1:0]  forwardB_EX,
    output logic [1:0]  forwardA_fp_EX,
    output logic [1:0]  forwardB_fp_EX,
    output logic [1:0]  forwardC_fp_EX
);

    // Load-use hazard detection
    logic load_use_hazard;
    assign load_use_hazard = ResultSrc_EX && ((rs1_ID == rd_EX) || (rs2_ID == rd_EX));

    // Ripple Stall Logic 
    assign stall_WB   = l1_stall;
    assign stall_MEM  = l1_stall;
    assign stall_EX   = l1_stall || busy_EX;
    assign stall_ID   = l1_stall || busy_EX || load_use_hazard;
    assign stall_IF   = l1_stall || busy_EX || load_use_hazard;

    // Flushing Logic 
    // Clear ID/EX when a branch is taken (2-cycle penalty)
    assign flush_ID   = PCSrc_EX && !l1_stall;
    
    // Clear EX/MEM for branch OR to insert a bubble for Load-Use
    assign flush_EX   = (PCSrc_EX || load_use_hazard) && !l1_stall && !busy_EX;
    assign flush_MEM  = 1'b0;

    // Forwarding logic for Intger ALU
    always_comb begin
        if(rs1_EX == rd_MEM && RegWrite_MEM && (rs1_EX != 5'd0)) begin
            forwardA_EX = 2'b10;
        end else if(rs1_EX == rd_WB && RegWrite_WB && (rs1_EX != 5'd0)) begin
            forwardA_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardA_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if(rs2_EX == rd_MEM && RegWrite_MEM && (rs2_EX != 5'd0)) begin
            forwardB_EX = 2'b10;
        end else if(rs2_EX == rd_WB && RegWrite_WB && (rs2_EX != 5'd0)) begin
            forwardB_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardB_EX = 2'b00; // No forwarding
        end
    end

    // Forwarding logic for FPU
    always_comb begin
        if(rs1_EX == rd_MEM && fpRegWrite_MEM && (rs1_EX != 5'd0)) begin
            forwardA_fp_EX = 2'b10;
        end else if(rs1_EX == rd_WB && fpRegWrite_WB && (rs1_EX != 5'd0)) begin
            forwardA_fp_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardA_fp_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if(rs2_EX == rd_MEM && fpRegWrite_MEM && (rs2_EX != 5'd0)) begin
            forwardB_fp_EX = 2'b10;
        end else if(rs2_EX == rd_WB && fpRegWrite_WB && (rs2_EX != 5'd0)) begin
            forwardB_fp_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardB_fp_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if(rs3_EX == rd_MEM && fpRegWrite_MEM && (rs3_EX != 5'd0)) begin
            forwardC_fp_EX = 2'b10;
        end else if(rs3_EX == rd_WB && fpRegWrite_WB && (rs3_EX != 5'd0)) begin
            forwardC_fp_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardC_fp_EX = 2'b00; // No forwarding
        end
    end

endmodule
