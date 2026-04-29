module ALUControl (
    input  logic [6:0] funct7,
    input  logic [2:0] funct3,
    input  logic [1:0] ALUOp,
    input  logic [6:0] opcode,
    output logic [4:0] ALUCtrl
);

    always_comb begin
        unique case (ALUOp)
            2'b00: ALUCtrl = 5'b00010; // Load/Store: ADD
            2'b01: begin
                unique case (funct3)
                    3'b000: ALUCtrl = 5'b01100; // BEQ (Use SUB)
                    3'b001: ALUCtrl = 5'b01100; // BNE (Use SUB)
                    3'b100: ALUCtrl = 5'b10000; // BLT (Use Signed Comparison)
                    3'b101: ALUCtrl = 5'b10000; // BGE (Use Signed Comparison)
                    3'b110: ALUCtrl = 5'b10010; // BLTU (Use Unsigned Comparison)
                    3'b111: ALUCtrl = 5'b10010; // BGEU (Use Unsigned Comparison)
                    default: ALUCtrl = 5'b11111; // Invalid
                endcase
            end
            2'b10: begin // R-type/I-type
                unique case (opcode)
                    7'b0110011: begin // R-type
                        unique case ({funct7, funct3})
                            // --- Base R-type Instructions ---
                            {7'b0000000, 3'b000}: ALUCtrl = 5'b00010; // ADD
                            {7'b0100000, 3'b000}: ALUCtrl = 5'b01100; // SUB
                            {7'b0000000, 3'b111}: ALUCtrl = 5'b00000; // AND
                            {7'b0000000, 3'b110}: ALUCtrl = 5'b00010; // OR
                            {7'b0000000, 3'b100}: ALUCtrl = 5'b00110; // XOR
                            {7'b0000000, 3'b001}: ALUCtrl = 5'b01000; // SLL
                            {7'b0000000, 3'b101}: ALUCtrl = 5'b01010; // SRL
                            {7'b0100000, 3'b101}: ALUCtrl = 5'b01110; // SRA
                            {7'b0000000, 3'b010}: ALUCtrl = 5'b10000; // SLT
                            {7'b0000000, 3'b011}: ALUCtrl = 5'b10010; // SLTU

                            // --- RV32M Extension (funct7 is 0x01) ---
                            {7'b0000001, 3'b000}: ALUCtrl = 5'b10000; // MUL
                            {7'b0000001, 3'b001}: ALUCtrl = 5'b10001; // MULH
                            {7'b0000001, 3'b010}: ALUCtrl = 5'b10010; // MULSU
                            {7'b0000001, 3'b011}: ALUCtrl = 5'b10011; // MULU
                            {7'b0000001, 3'b100}: ALUCtrl = 5'b10100; // DIV
                            {7'b0000001, 3'b101}: ALUCtrl = 5'b10101; // DIVU
                            {7'b0000001, 3'b110}: ALUCtrl = 5'b10110; // REM
                            {7'b0000001, 3'b111}: ALUCtrl = 5'b10111; // REMU
                            default: ALUCtrl = 5'b11111;
                        endcase
                    end
                    7'b0010011: begin // I-type
                        unique case (funct3)
                            3'b000: ALUCtrl = 5'b00010; // ADDI
                            3'b111: ALUCtrl = 5'b00000; // ANDI
                            3'b110: ALUCtrl = 5'b00001; // ORI
                            3'b100: ALUCtrl = 5'b00011; // XORI
                            3'b001: ALUCtrl = 5'b00100; // SLLI
                            3'b101: begin
                                if (funct7 == 7'b0000000)
                                    ALUCtrl = 5'b00101; // SRLI
                                else if (funct7 == 7'b0100000)
                                    ALUCtrl = 5'b00111; // SRAI
                                else
                                    ALUCtrl = 5'b01111;
                            end
                            3'b010: ALUCtrl = 5'b01000; // SLTI
                            3'b011: ALUCtrl = 5'b01001; // SLTIU
                            default: ALUCtrl = 5'b01111;
                        endcase
                    end
                    default: ALUCtrl = 5'b01111;
                endcase
            end
            default: ALUCtrl = 5'b01111;
        endcase
    end

endmodule