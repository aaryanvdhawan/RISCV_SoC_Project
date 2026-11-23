`timescale 1ns/1ps
module ALU #(
    parameter WIDTH = 32
) (
    input  logic [WIDTH-1:0]  a,
    input  logic [WIDTH-1:0]  b,
    input  logic [4:0]        alu_op,
    output logic [WIDTH-1:0]  result,
    output logic              lt_signed, 
    output logic              lt_unsigned,
    output logic              zero
);

    // Operation Encodings (Aligned with updated ALUControl)
    localparam ALU_AND  = 5'b00000;
    localparam ALU_OR   = 5'b00001;
    localparam ALU_ADD  = 5'b00010;
    localparam ALU_XOR  = 5'b00110; 
    localparam ALU_SLL  = 5'b00101;
    localparam ALU_SRL  = 5'b01000;
    localparam ALU_SUB  = 5'b01100;
    localparam ALU_SRA  = 5'b00111;
    localparam ALU_SLT  = 5'b00011;
    localparam ALU_SLTU = 5'b00100;

    // Arithmetic Shared Logic
    // A single subtractor handles SUB, SLT, SLTU, and Zero
    logic [WIDTH-1:0] sub_res;
    assign sub_res = a - b;

    // --- 2. Result Mux ---
    assign zero = (a == b);
    assign lt_signed = ($signed(a) < $signed(b));
    assign lt_unsigned = (a < b);

    // 2. Main ALU Result Case Statement
    always_comb begin
        case (alu_op)
            ALU_AND:  result = a & b;
            ALU_OR:   result = a | b;
            ALU_ADD:  result = a + b;
            ALU_XOR:  result = a ^ b;
            ALU_SLL:  result = a << b[4:0];
            ALU_SRL:  result = a >> b[4:0];
            ALU_SUB:  result = sub_res;
            ALU_SRA:  result = $unsigned($signed(a) >>> b[4:0]);
            
            // Reusing the flags calculated above for SLT/SLTU results
            ALU_SLT:  result = {31'b0, lt_signed};   
            ALU_SLTU: result = {31'b0, lt_unsigned};

            default:  result = 32'h0;
        endcase
    end
endmodule
