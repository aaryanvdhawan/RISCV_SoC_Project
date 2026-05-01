module ControlUnit (
    input  logic [6:0] opcode,
    output logic       regWrite,
    output logic       memWrite,
    output logic       branch,
    output logic [1:0] aluOp,
    output logic       aluSrc,
    output logic [2:0] ImmSrc,
    output logic [1:0] ResultSrc, 
    output logic       jump       
);

    always_comb begin
        // Standard default assignments to prevent latches
        regWrite  = 1'b0;
        memWrite  = 1'b0;
        branch    = 1'b0;
        aluOp     = 2'b00;
        aluSrc    = 1'b0;
        ImmSrc    = 3'b000;
        ResultSrc = 2'b00;
        jump      = 1'b0;

        case (opcode)
            7'b0110011: begin // R-type
                regWrite = 1'b1; aluOp = 2'b10;
            end
            7'b0000011: begin // Load
                regWrite = 1'b1; aluSrc = 1'b1; ResultSrc = 2'b01;
            end
            7'b0100011: begin // Store
                memWrite = 1'b1; aluSrc = 1'b1; ImmSrc = 3'b001; // S-type
            end
            7'b1100011: begin // Branch
                branch = 1'b1; aluOp = 2'b01; ImmSrc = 3'b010; // B-type
            end
            7'b0010011: begin // I-type ALU
                regWrite = 1'b1; aluSrc = 1'b1; aluOp = 2'b10;
            end
            7'b1101111: begin // JAL
                regWrite = 1'b1; jump = 1'b1; ImmSrc = 3'b011; ResultSrc = 2'b10; // J-type
            end
            7'b1100111: begin // JALR
                regWrite = 1'b1; jump = 1'b1; aluSrc = 1'b1; ImmSrc = 3'b000; ResultSrc = 2'b10; // I-type
            end
            7'b0110111: begin // LUI
                regWrite = 1'b1; aluSrc = 1'b1; ImmSrc = 3'b100; ResultSrc = 2'b11; // U-type
            end
            7'b0010111: begin // AUIPC
                regWrite = 1'b1; aluSrc = 1'b1; ImmSrc = 3'b100; // U-type, ResultSrc 00 (ALU)
            end
            default: ; // Defaults handled above
        endcase
    end
endmodule