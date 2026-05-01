module ALUControl (
    input  logic [6:0] funct7,
    input  logic [2:0] funct3,
    input  logic [1:0] ALUOp,
    input  logic [6:0] opcode,
    output logic [4:0] ALUCtrl // Bit 4: M-Ext Flag | Bits 3-0: Op
);

    always_comb begin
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
                    // --- RV32M EXTENSION ---
                    // Flag bit 4 high to signal the RV32M unit
                    ALUCtrl = {2'b10, funct3}; 
                end else begin
                    // --- STANDARD ALU (R & I Type) ---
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
endmodule