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
    output logic       fpPrecision, // 0 = Single, 1 = Double (for OP-FP / FMA instructions)
    // Source-register-file usage flags for exact load-use hazard detection
    output logic       uses_int_rs1,
    output logic       uses_int_rs2,
    output logic       uses_fp_rs1,
    output logic       uses_fp_rs2,
    output logic       uses_fp_rs3
);

    always_comb begin
        // Standard default assignments to prevent latches
        regWrite     = 1'b0;
        memWrite     = 1'b0;
        branch       = 1'b0;
        aluOp        = 2'b00;
        aluSrc       = 1'b0;
        ImmSrc       = 3'b000;
        ResultSrc    = 3'b000;
        jump         = 1'b0;
        FpRegWrite   = 1'b0;
        fpuOp        = 1'b0;
        fpPrecision  = 1'b0;
        uses_int_rs1 = 1'b0;
        uses_int_rs2 = 1'b0;
        uses_fp_rs1  = 1'b0;
        uses_fp_rs2  = 1'b0;
        uses_fp_rs3  = 1'b0;

        case (opcode)
            7'b0110011: begin // R-type (RV32I + RV32M)
                regWrite     = 1'b1;
                aluOp        = 2'b10;
                uses_int_rs1 = 1'b1;
                uses_int_rs2 = 1'b1;
            end
            7'b0000011: begin // Integer Load (LB/LH/LW/LBU/LHU)
                regWrite     = 1'b1;
                aluSrc       = 1'b1;
                ResultSrc    = 3'b001;
                uses_int_rs1 = 1'b1;
            end
            7'b0100011: begin // Integer Store (SB/SH/SW)
                memWrite     = 1'b1;
                aluSrc       = 1'b1;
                ImmSrc       = 3'b001; // S-type
                uses_int_rs1 = 1'b1;
                uses_int_rs2 = 1'b1;
            end
            7'b1100011: begin // Branch
                branch       = 1'b1;
                aluOp        = 2'b01;
                ImmSrc       = 3'b010; // B-type
                uses_int_rs1 = 1'b1;
                uses_int_rs2 = 1'b1;
            end
            7'b0010011: begin // I-type ALU
                regWrite     = 1'b1;
                aluSrc       = 1'b1;
                aluOp        = 2'b10;
                uses_int_rs1 = 1'b1;
            end
            7'b1101111: begin // JAL
                regWrite  = 1'b1;
                jump      = 1'b1;
                ImmSrc    = 3'b011;
                ResultSrc = 3'b010; // J-type
            end
            7'b1100111: begin // JALR
                regWrite     = 1'b1;
                jump         = 1'b1;
                aluSrc       = 1'b1;
                ImmSrc       = 3'b000;
                ResultSrc    = 3'b010;
                uses_int_rs1 = 1'b1;
            end
            7'b0110111: begin // LUI
                regWrite  = 1'b1;
                aluSrc    = 1'b1;
                ImmSrc    = 3'b100;
                ResultSrc = 3'b011; // U-type
            end
            7'b0010111: begin // AUIPC
                regWrite = 1'b1;
                aluSrc   = 1'b1;
                ImmSrc   = 3'b100; // U-type, ResultSrc 000 (ALU)
            end
            7'b0000111: begin // LOAD-FP (FLW, FLD)
                FpRegWrite   = 1'b1;
                aluSrc       = 1'b1;   // Use ALU to calculate memory address (rs1 + imm)
                ImmSrc       = 3'b000; // I-type immediate
                ResultSrc    = 3'b001; // Read from Memory (FLW/FLD precision from funct3 in WB)
                uses_int_rs1 = 1'b1;   // Base address is in integer rs1
            end
            7'b0100111: begin // STORE-FP (FSW, FSD)
                memWrite     = 1'b1;
                aluSrc       = 1'b1;   // Use ALU to calculate memory address
                ImmSrc       = 3'b001; // S-type immediate
                uses_int_rs1 = 1'b1;   // Base address is in integer rs1
                uses_fp_rs2  = 1'b1;   // Store data is in FP rs2
            end
            7'b1010011: begin // OP-FP (RV32F / RV32D)
                // Only valid formats for RV32FD are 2'b00 (Single) and 2'b01 (Double)
                if (funct7[1] == 1'b0) begin
                    fpPrecision = (funct7[1:0] == 2'b01);
                    case (funct7[6:2])
                        5'b00000, // FADD
                        5'b00001, // FSUB
                        5'b00010, // FMUL
                        5'b00011, // FDIV
                        5'b00100, // FSGNJ / FSGNJN / FSGNJX
                        5'b00101: begin // FMIN / FMAX
                            fpuOp       = 1'b1;
                            FpRegWrite  = 1'b1;
                            ResultSrc   = 3'b100;
                            uses_fp_rs1 = 1'b1;
                            uses_fp_rs2 = 1'b1;
                        end
                        5'b01000, // FCVT.S.D / FCVT.D.S (rs2 is fmt modifier)
                        5'b01011: begin // FSQRT (rs2 is 00000)
                            fpuOp       = 1'b1;
                            FpRegWrite  = 1'b1;
                            ResultSrc   = 3'b100;
                            uses_fp_rs1 = 1'b1;
                        end
                        5'b10100: begin // FEQ / FLT / FLE -> Integer rd
                            fpuOp       = 1'b1;
                            regWrite    = 1'b1;
                            ResultSrc   = 3'b100;
                            uses_fp_rs1 = 1'b1;
                            uses_fp_rs2 = 1'b1;
                        end
                        5'b11000, // FCVT.W(U).S/D -> Integer rd (rs2 is signed/unsigned modifier)
                        5'b11100: begin // FMV.X.W / FCLASS.S/D -> Integer rd
                            fpuOp       = 1'b1;
                            regWrite    = 1'b1;
                            ResultSrc   = 3'b100;
                            uses_fp_rs1 = 1'b1;
                        end
                        5'b11010: begin // FCVT.S/D.W(U) <- Integer rs1
                            fpuOp        = 1'b1;
                            FpRegWrite   = 1'b1;
                            ResultSrc    = 3'b100;
                            uses_int_rs1 = 1'b1;
                        end
                        5'b11110: begin // FMV.W.X <- Integer rs1 (RV32 Single only)
                            if (funct7[1:0] == 2'b00) begin
                                fpuOp        = 1'b1;
                                FpRegWrite   = 1'b1;
                                ResultSrc    = 3'b100;
                                uses_int_rs1 = 1'b1;
                            end
                        end
                        default: ; // Invalid OP-FP funct5
                    endcase
                end
            end
            7'b1000011, // FMADD
            7'b1000111, // FMSUB
            7'b1001011, // FNMSUB
            7'b1001111: begin // FNMADD
                if (funct7[1] == 1'b0) begin
                    fpuOp       = 1'b1;
                    FpRegWrite  = 1'b1;
                    ResultSrc   = 3'b100; // Route FPU result
                    fpPrecision = (funct7[1:0] == 2'b01);
                    uses_fp_rs1 = 1'b1;
                    uses_fp_rs2 = 1'b1;
                    uses_fp_rs3 = 1'b1;
                end
            end
            default: ; // Defaults handled above
        endcase
    end
endmodule
