`timescale 1ns/1ps
module ControlUnit (
    input  logic [6:0] opcode,
    input  logic [6:0] funct7,
    output logic       regWrite,
    output logic       memWrite,
    output logic       branch,
    output logic [1:0] aluOp,
    output logic       aluSrc,
    output logic [2:0] ImmSrc,
    output logic [2:0] ResultSrc, 
    output logic       jump,
    output logic       FpRegWrite,
    output logic       fpuOp,
    output logic       fpPrecision // 0 = Single, 1 = Double (for OP-FP instructions)       
);

    always_comb begin
        // Standard default assignments to prevent latches
        regWrite   = 1'b0;
        memWrite   = 1'b0;
        branch     = 1'b0;
        aluOp      = 2'b00;
        aluSrc     = 1'b0;
        ImmSrc     = 3'b000;
        ResultSrc  = 3'b000;
        jump       = 1'b0;
        FpRegWrite  = 1'b0;
        fpuOp       = 1'b0;
        fpPrecision = 1'b0;
        case (opcode)
            7'b0110011: begin // R-type
                regWrite = 1'b1;
                aluOp = 2'b10;
            end
            7'b0000011: begin // Load
                regWrite = 1'b1;
                aluSrc = 1'b1; 
                ResultSrc = 3'b001;
            end
            7'b0100011: begin // Store
                memWrite = 1'b1;
                aluSrc = 1'b1; 
                ImmSrc = 3'b001; // S-type
            end
            7'b1100011: begin // Branch
                branch = 1'b1;
                aluOp = 2'b01; 
                ImmSrc = 3'b010; // B-type
            end
            7'b0010011: begin // I-type ALU
                regWrite = 1'b1;
                aluSrc = 1'b1; 
                aluOp = 2'b10;
            end
            7'b1101111: begin // JAL
                regWrite = 1'b1;
                jump = 1'b1; 
                ImmSrc = 3'b011; 
                ResultSrc = 3'b010; // J-type
            end
            7'b1100111: begin // JALR
                regWrite = 1'b1;
                jump = 1'b1; 
                aluSrc = 1'b1; 
                ImmSrc = 3'b000; 
                ResultSrc = 3'b010;
            end
            7'b0110111: begin // LUI
                regWrite = 1'b1;
                aluSrc = 1'b1; 
                ImmSrc = 3'b100; 
                ResultSrc = 3'b011; // U-type
            end
            7'b0010111: begin // AUIPC
                regWrite = 1'b1;
                aluSrc = 1'b1; 
                ImmSrc = 3'b100; // U-type, ResultSrc 000 (ALU)
            end
            7'b0000111: begin // LOAD-FP (FLW, FLD)
                FpRegWrite = 1'b1;
                aluSrc = 1'b1;     // Use ALU to calculate memory address (rs1 + imm)
                ImmSrc = 3'b000;   // I-type immediate
                ResultSrc = 3'b001;// Read from Memory
            end
            7'b0100111: begin // STORE-FP (FSW, FSD)
                memWrite = 1'b1;
                aluSrc = 1'b1;     // Use ALU to calculate memory address
                ImmSrc = 3'b001;   // S-type immediate
            end
            7'b1010011: begin // OP-FP (FADD, FSUB, FMUL, etc.)
                fpuOp = 1'b1;      // Signal to use FPU control logic
                ResultSrc = 3'b100; // Route FPU result to RegFile
                // Single vs Double Precision is determined by funct7[1:0] (0 = Single, 1 = Double)
                fpPrecision = (funct7[1:0] == 2'b00) ? 1'b0 : 1'b1;
                if (funct7[6:2] == 5'b10100 || funct7[6:2] == 5'b11000 || funct7[6:2] == 5'b11100) begin
                    regWrite = 1'b1;   // Route to Integer Register File (FCMP, FCVT.W.S, FMV.X.W, FCLASS)
                    FpRegWrite = 1'b0;
                end 
                else begin
                    regWrite = 1'b0;
                    FpRegWrite = 1'b1; // Route to FP Register File
                end
            end
            7'b1000011, // FMADD
            7'b1000111, // FMSUB
            7'b1001011, // FNMSUB
            7'b1001111: begin // FNMADD
                fpuOp = 1'b1;
                FpRegWrite = 1'b1;
                ResultSrc = 3'b100; // Route FPU result
                // Single vs Double Precision is determined by funct7[1:0] (0 = Single, 1 = Double)
                fpPrecision = (funct7[1:0] == 2'b00) ? 1'b0 : 1'b1;
            end
            default: ; // Defaults handled above
        endcase
    end
endmodule
