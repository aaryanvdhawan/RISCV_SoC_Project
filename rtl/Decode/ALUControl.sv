`timescale 1ns/1ps
module ALUControl (
    input  logic [6:0] funct7,
    input  logic [2:0] funct3,
    input  logic [1:0] ALUOp,
    input  logic [6:0] opcode,
    input  logic       fpuOp,
    output logic [4:0] ALUCtrl, // Bit 4: M-Ext Flag | Bits 3-0: Op
    output logic [4:0] FPUCtrl
);

    logic fmt_valid;
    logic rm_valid;
    assign fmt_valid = (funct7[1] == 1'b0); // 2'b00 = Single, 2'b01 = Double
    assign rm_valid  = (funct3 != 3'b101) && (funct3 != 3'b110); // Valid RNE/RTZ/RDN/RUP/RMM/DYN

    always_comb begin
        // Default to an invalid control code to catch unhandled cases
        ALUCtrl = 5'b11111; // Invalid code
        FPUCtrl = 5'b11111; // Invalid code
        if (fpuOp && fmt_valid) begin
            if (opcode == 7'b1010011) begin // OP-FP (FPUCtrl aligned with RISC-V funct5 = funct7[6:2])
                case (funct7[6:2])
                    5'b00000: FPUCtrl = rm_valid ? 5'b00000 : 5'b11111; // FADD.S/D
                    5'b00001: FPUCtrl = rm_valid ? 5'b00001 : 5'b11111; // FSUB.S/D
                    5'b00010: FPUCtrl = rm_valid ? 5'b00010 : 5'b11111; // FMUL.S/D
                    5'b00011: FPUCtrl = rm_valid ? 5'b00011 : 5'b11111; // FDIV.S/D
                    5'b01000: FPUCtrl = rm_valid ? 5'b01000 : 5'b11111; // FCVT.S.D / FCVT.D.S
                    5'b01011: FPUCtrl = rm_valid ? 5'b01011 : 5'b11111; // FSQRT.S/D
                    5'b00100: begin               // FSGNJ / FSGNJN / FSGNJX (sub-op via funct3)
                        case (funct3)
                            3'b000,
                            3'b001,
                            3'b010:  FPUCtrl = 5'b00100;
                            default: FPUCtrl = 5'b11111;
                        endcase
                    end
                    5'b00101: begin               // FMIN / FMAX (sub-op via funct3)
                        case (funct3)
                            3'b000,
                            3'b001:  FPUCtrl = 5'b00101;
                            default: FPUCtrl = 5'b11111;
                        endcase
                    end
                    5'b10100: begin               // FLE / FLT / FEQ (sub-op via funct3)
                        case (funct3)
                            3'b000,
                            3'b001,
                            3'b010:  FPUCtrl = 5'b10100;
                            default: FPUCtrl = 5'b11111;
                        endcase
                    end
                    5'b11000: FPUCtrl = rm_valid ? 5'b11000 : 5'b11111; // FCVT.W(U).S/D (FP to Int; rs2[0]=unsigned)
                    5'b11010: FPUCtrl = rm_valid ? 5'b11010 : 5'b11111; // FCVT.S/D.W(U) (Int to FP; rs2[0]=unsigned)
                    5'b11100: begin               // FMV.X.W (000, Single only) / FCLASS.S/D (001)
                        if ((funct3 == 3'b000 && funct7[1:0] == 2'b00) || (funct3 == 3'b001))
                            FPUCtrl = 5'b11100;
                        else
                            FPUCtrl = 5'b11111;
                    end
                    5'b11110: begin               // FMV.W.X (000, Single only on RV32FD)
                        if (funct3 == 3'b000 && funct7[1:0] == 2'b00)
                            FPUCtrl = 5'b11110;
                        else
                            FPUCtrl = 5'b11111;
                    end
                    default:  FPUCtrl = 5'b11111; // Invalid
                endcase
            end else if (rm_valid) begin
                case (opcode)
                    7'b1000011: FPUCtrl = 5'b10000; // FMADD.S/D
                    7'b1000111: FPUCtrl = 5'b10001; // FMSUB.S/D
                    7'b1001011: FPUCtrl = 5'b10010; // FNMSUB.S/D
                    7'b1001111: FPUCtrl = 5'b10011; // FNMADD.S/D
                    default:    FPUCtrl = 5'b11111; // Invalid
                endcase
            end
        end else if (!fpuOp) begin
            case (ALUOp)
                2'b00: ALUCtrl = 5'b00010; // Load/Store/AUIPC: ADD
                2'b01: begin // Branching (Comparisons)
                    case (funct3)
                        3'b000, 3'b001: ALUCtrl = 5'b01100; // BEQ/BNE (SUB)
                        3'b100, 3'b101: ALUCtrl = 5'b00011; // BLT/BGE (SLT)
                        3'b110, 3'b111: ALUCtrl = 5'b00100; // BLTU/BGEU (SLTU)
                        default:        ALUCtrl = 5'b11111;
                    endcase
                end
                2'b10: begin // R-type, I-type, or M-extension
                    if (opcode == 7'b0110011 && funct7 == 7'b0000001) begin
                        // RV32M EXTENSION 
                        // Flag bit 4 high to signal the RV32M unit
                        ALUCtrl = {2'b10, funct3}; 
                    end else begin
                        // STANDARD ALU (R & I Type) 
                        case (funct3)
                            3'b000: ALUCtrl = (opcode[5] && funct7[5]) ? 5'b01100 : 5'b00010; // SUB : ADD
                            3'b001: ALUCtrl = 5'b00101; // SLL
                            3'b010: ALUCtrl = 5'b00011; // SLT
                            3'b011: ALUCtrl = 5'b00100; // SLTU
                            3'b100: ALUCtrl = 5'b00110; // XOR
                            3'b101: ALUCtrl = (funct7[5]) ? 5'b00111 : 5'b01000; // SRA : SRL
                            3'b110: ALUCtrl = 5'b00001; // OR
                            3'b111: ALUCtrl = 5'b00000; // AND
                            default: ALUCtrl = 5'b11111;
                        endcase
                    end
                end
                default: ALUCtrl = 5'b11111;
            endcase
        end
    end
endmodule
