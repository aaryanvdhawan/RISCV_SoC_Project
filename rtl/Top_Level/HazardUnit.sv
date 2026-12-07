`timescale 1ns/1ps
module HazardUnit (
    input  logic [4:0]  rs1_ID, rs2_ID, rs3_ID,
    input  logic        uses_int_rs1_ID,
    input  logic        uses_int_rs2_ID,
    input  logic        uses_fp_rs1_ID,
    input  logic        uses_fp_rs2_ID,
    input  logic        uses_fp_rs3_ID,
    input  logic [4:0]  rd_EX, rs1_EX, rs2_EX, rs3_EX,
    input  logic        PCSrc_EX,
    input  logic        is_load_EX,      // 1 when ResultSrc_EX == 3'b001 (LW/FLW/FLD) or 3'b101 (CSR read, stalled 1 cycle so csr_rdata_WB forwards from WB flop)
    input  logic        RegWrite_EX,
    input  logic        fpRegWrite_EX,
    input  logic [4:0]  rd_MEM,
    input  logic        RegWrite_MEM,
    input  logic        fpRegWrite_MEM,
    input  logic [4:0]  rd_WB,
    input  logic        RegWrite_WB,
    input  logic        fpRegWrite_WB,
    input  logic        busy_EX,         // From RV32M Multiplier/Divider
    input  logic        fpu_stall,       // From FPU multi-cycle execution
    input  logic        l1_stall,        // From L1I / L1D Cache Miss
    input  logic        trap_flush_MEM,  // Global precise trap/MRET/SRET/FENCE.I/CSR serialize flush in MEM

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

    logic ex_busy;
    assign ex_busy = busy_EX || fpu_stall;

    // Exact Register-File & Source-Use Aware Load-Use Hazard Detection (Option 5B)
    logic int_load_use_hazard;
    logic fp_load_use_hazard;
    logic load_use_hazard;

    assign int_load_use_hazard = is_load_EX && RegWrite_EX && (rd_EX != 5'd0) &&
                                 ((uses_int_rs1_ID && (rs1_ID == rd_EX)) ||
                                  (uses_int_rs2_ID && (rs2_ID == rd_EX)));

    // f0 is writable in RISC-V FP, so do NOT exclude rd_EX == 5'd0
    assign fp_load_use_hazard  = is_load_EX && fpRegWrite_EX &&
                                 ((uses_fp_rs1_ID && (rs1_ID == rd_EX)) ||
                                  (uses_fp_rs2_ID && (rs2_ID == rd_EX)) ||
                                  (uses_fp_rs3_ID && (rs3_ID == rd_EX)));

    assign load_use_hazard = int_load_use_hazard || fp_load_use_hazard;

    // Ripple Stall Logic (Option 4B: MEM/WB drain while EX is busy; trap_flush_MEM overrides younger stalls)
    assign stall_WB   = l1_stall;
    assign stall_MEM  = l1_stall;
    assign stall_EX   = (l1_stall || ex_busy) && !trap_flush_MEM;
    assign stall_ID   = (l1_stall || ex_busy || load_use_hazard) && !trap_flush_MEM;
    assign stall_IF   = (l1_stall || ex_busy || load_use_hazard) && !trap_flush_MEM;

    // Flushing Logic
    // Clear IF/ID on MEM trap/system redirect or taken EX branch/jump
    assign flush_ID   = trap_flush_MEM || (PCSrc_EX && !l1_stall && !ex_busy);

    // Clear ID/EX on MEM trap/system redirect, taken EX branch/jump, or Load-Use bubble
    assign flush_EX   = trap_flush_MEM || ((PCSrc_EX || load_use_hazard) && !l1_stall && !ex_busy);

    // Clear EX/MEM on MEM trap/system redirect or while EX is busy
    assign flush_MEM  = trap_flush_MEM || (ex_busy && !l1_stall);

    // Forwarding logic for Integer ALU (x0 hardwired to 0)
    always_comb begin
        if (rs1_EX == rd_MEM && RegWrite_MEM && (rs1_EX != 5'd0)) begin
            forwardA_EX = 2'b10; // Forward from MEM stage
        end else if (rs1_EX == rd_WB && RegWrite_WB && (rs1_EX != 5'd0)) begin
            forwardA_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardA_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if (rs2_EX == rd_MEM && RegWrite_MEM && (rs2_EX != 5'd0)) begin
            forwardB_EX = 2'b10; // Forward from MEM stage
        end else if (rs2_EX == rd_WB && RegWrite_WB && (rs2_EX != 5'd0)) begin
            forwardB_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardB_EX = 2'b00; // No forwarding
        end
    end

    // Forwarding logic for FPU (f0 is writable in RISC-V FP — do NOT mask rd/rs == 5'd0)
    always_comb begin
        if (rs1_EX == rd_MEM && fpRegWrite_MEM) begin
            forwardA_fp_EX = 2'b10; // Forward from MEM stage
        end else if (rs1_EX == rd_WB && fpRegWrite_WB) begin
            forwardA_fp_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardA_fp_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if (rs2_EX == rd_MEM && fpRegWrite_MEM) begin
            forwardB_fp_EX = 2'b10; // Forward from MEM stage
        end else if (rs2_EX == rd_WB && fpRegWrite_WB) begin
            forwardB_fp_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardB_fp_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if (rs3_EX == rd_MEM && fpRegWrite_MEM) begin
            forwardC_fp_EX = 2'b10; // Forward from MEM stage
        end else if (rs3_EX == rd_WB && fpRegWrite_WB) begin
            forwardC_fp_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardC_fp_EX = 2'b00; // No forwarding
        end
    end

endmodule
