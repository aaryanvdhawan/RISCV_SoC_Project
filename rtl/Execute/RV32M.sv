`timescale 1ns/1ps
module RV32M (
    input  logic        clk, reset, start,
    input  logic [2:0]  funct3,
    input  logic [31:0] rs1, rs2,
    output logic [31:0] result,
    output logic        busy, valid
);
    // Internal Signals [cite: 2, 3]
    logic [63:0] mul_res;
    logic [31:0] div_res, rem_res;
    logic        div_start, div_busy, div_valid;

    // --- Multiplier Logic (Existing) [cite: 4, 5, 6] ---
    always_comb begin
        case (funct3)
            3'b000:  mul_res = $unsigned($signed({{32{rs1[31]}}, rs1}) * $signed({{32{rs2[31]}}, rs2})); // MUL
            3'b001:  mul_res = $unsigned($signed({{32{rs1[31]}}, rs1}) * $signed({{32{rs2[31]}}, rs2})); // MULH
            3'b010:  mul_res = $unsigned($signed({{32{rs1[31]}}, rs1}) * $signed({32'b0, rs2}));         // MULHSU
            3'b011:  mul_res = {32'b0, rs1} * {32'b0, rs2};                                              // MULHU
            default: mul_res = 64'd0;
        endcase
    end

    // --- Divider Instance Integration ---
    // Start signal: Only trigger if the instruction is DIV/REM and 'start' is asserted
    assign div_start = start && funct3[2];

    SRT_Radix4_Divider u_divider (
        .clk     (clk),
        .reset   (reset),
        .start   (div_start),
        .is_signed(~funct3[0]), // 100(DIV) and 110(REM) are signed 
        .dividend(rs1),
        .divisor (rs2),
        .quotient(div_res),
        .remainder(rem_res),
        .busy    (div_busy),
        .valid   (div_valid)
    );

    // --- Output Multiplexer [cite: 7, 8, 9] ---
    always_comb begin
        if (funct3[2]) begin
            // Division/Remainder results
            result = funct3[1] ? rem_res : div_res;
        end 
        else begin
            // Multiplication results
            case (funct3[1:0])
                2'b00:   result = mul_res[31:0];
                default: result = mul_res[63:32];
            endcase
        end
    end

    assign busy  = div_busy || (div_start && !div_valid);
    assign valid = funct3[2] ? div_valid : start; // Multiplier is 1-cycle [cite: 10]

endmodule
