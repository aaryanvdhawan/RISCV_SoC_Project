module M_Extension_Unit (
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
            3'b000:  mul_res = 64'($signed(rs1) * $signed(rs2)); // MUL
            3'b001:  mul_res = 64'($signed(rs1) * $signed(rs2)); // MULH
            3'b010:  mul_res = 64'($signed(rs1) * $signed({1'b0, rs2})); // MULHSU
            3'b011:  mul_res = 64'({1'b0, rs1} * {1'b0, rs2}); // MULHU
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

    assign busy  = div_busy;
    assign valid = funct3[2] ? div_valid : start; // Multiplier is 1-cycle [cite: 10]

endmodule

/**
 * Radix-4 SRT-style Divider Unit
 * Calculates 2 bits per cycle.
 */
module SRT_Radix4_Divider (
    input  logic        clk, reset, start,
    input  logic        is_signed,
    input  logic [31:0] dividend,
    input  logic [31:0] divisor,
    output logic [31:0] quotient,
    output logic [31:0] remainder,
    output logic        busy, valid
);

    typedef enum logic [1:0] {IDLE, DIVIDING, FINISH} state_t;
    state_t state;

    logic [31:0] Q, D, R; // Quotient, Divisor, Remainder
    logic [5:0]  count;
    logic        sign_q, sign_r;

    // Internal sign handling logic
    logic [31:0] abs_dividend, abs_divisor;
    assign abs_dividend = (is_signed && dividend[31]) ? -dividend : dividend;
    assign abs_divisor  = (is_signed && divisor[31])  ? -divisor  : divisor;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= IDLE;
            busy  <= 0;
            valid <= 0;
            count <= 0;
        end else begin
            case (state)
                IDLE: begin
                    valid <= 0;
                    if (start) begin
                        // Handle Division by Zero 
                        if (divisor == 0) begin
                            quotient  <= 32'hFFFFFFFF;
                            remainder <= dividend;
                            valid     <= 1;
                        end else begin
                            busy    <= 1;
                            count   <= 16; // 32 bits / 2 bits per cycle
                            Q       <= abs_dividend;
                            D       <= abs_divisor;
                            R       <= 32'b0;
                            sign_q  <= is_signed && (dividend[31] ^ divisor[31]);
                            sign_r  <= is_signed && dividend[31];
                            state   <= DIVIDING;
                        end
                    end
                end

                DIVIDING: begin
                    // Radix-4 Step: Unrolled 2 bits of division [cite: 37, 39]
                    logic [33:0] temp_R;
                    logic [31:0] next_R, next_Q;
                    
                    next_R = R;
                    next_Q = Q;

                    // Iterate twice per clock cycle for Radix-4
                    repeat (2) begin
                        {next_R, next_Q} = {next_R[30:0], next_Q, 1'b0};
                        if (next_R >= D) begin
                            next_R = next_R - D;
                            next_Q[0] = 1'b1;
                        end
                    end

                    R <= next_R;
                    Q <= next_Q;
                    count <= count - 1;
                    
                    if (count == 1) state <= FINISH;
                end

                FINISH: begin
                    busy  <= 0;
                    valid <= 1;
                    // Apply signs to results 
                    quotient  <= sign_q ? -Q : Q;
                    remainder <= sign_r ? -R : R;
                    state <= IDLE;
                end
            endcase
        end
    end
endmodule