module ALU #(
    parameter WIDTH = 32
) (
    input  logic [WIDTH-1:0]  a,
    input  logic [WIDTH-1:0]  b,
    input  logic [4:0]        alu_op, // ALU operation selector
    output logic [WIDTH-1:0]  result,
    output logic              zero
);

    // ALU operation encoding (matches ALUControl)
    // RV32I Base Instructions
    localparam ALU_AND  = 5'b00000;
    localparam ALU_OR   = 5'b00001;
    localparam ALU_ADD  = 5'b00010;
    localparam ALU_XOR  = 5'b00011;
    localparam ALU_SLL  = 5'b00100;
    localparam ALU_SRL  = 5'b00101;
    localparam ALU_SUB  = 5'b01100;
    localparam ALU_SRA  = 5'b00111;
    localparam ALU_SLT  = 5'b01000;
    localparam ALU_SLTU = 5'b01001;

    always_comb begin
        case (alu_op)
            ALU_AND:   result = a & b;
            ALU_OR:    result = a | b;
            ALU_ADD:   result = a + b;
            ALU_XOR:   result = a ^ b;
            ALU_SLL:   result = a << b[4:0];
            ALU_SRL:   result = a >> b[4:0];
            ALU_SUB:   result = a - b;
            ALU_SRA:   result = $signed(a) >>> b[4:0];
            ALU_SLT:   result = ($signed(a) < $signed(b)) ? 'd1 : 'd0;
            ALU_SLTU:  result = (a < b) ? 'd1 : 'd0;
            default:   result = 'd0;
        endcase
    end

    assign zero = (result == 'd0);

endmodule