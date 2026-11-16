`timescale 1ns/1ps
module SRT_Radix4_Divider (
    input  logic        clk, reset, start,
    input  logic        is_signed,
    input  logic [31:0] dividend,
    input  logic [31:0] divisor,
    output logic [31:0] quotient,
    output logic [31:0] remainder,
    output logic        busy, valid
);

    typedef enum logic [1:0] {
        IDLE, 
        DIVIDING, 
        FINISH
    } state_t;
    state_t state;

    logic [31:0] Q, D, R; // Quotient, Divisor, Remainder
    logic [5:0]  count;
    logic        sign_q, sign_r;
  
  	logic [31:0] next_R;
    logic [31:0] next_Q;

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
                    if (start && !valid) begin
                        if (divisor == 0) begin
                            quotient  <= 32'hFFFFFFFF;
                            remainder <= dividend;
                            valid     <= 1;
                        end 
                        else begin
                            busy    <= 1;
                            count   <= 16; 
                            Q       <= next_Q; // Uses the output of always_comb
                            R       <= next_R; // Uses the output of always_comb
                            D       <= abs_divisor;
                            sign_q  <= is_signed && (dividend[31] ^ divisor[31]);
                            sign_r  <= is_signed && dividend[31];
                            state   <= DIVIDING;
                        end
                    end
                end
                DIVIDING: begin
                    R <= next_R; // Latches the combinational math
                    Q <= next_Q; // Latches the combinational math
                    count <= count - 1;
                    if (count == 1) 
                        state <= FINISH;
                end
                FINISH: begin
                    busy  <= 0;
                    valid <= 1;
                    quotient  <= sign_q ? -Q : Q;
                    remainder <= sign_r ? -R : R;
                    state <= IDLE;
                end
              default: state <= IDLE;
            endcase
        end
    end

    always_comb begin
        // IMPORTANT: Default assignments to prevent inferred latches!
        next_R = R;
        next_Q = Q;
        if (state == DIVIDING) begin 
            for (int i = 0; i < 2; i = i + 1) begin
                {next_R, next_Q} = {next_R[30:0], next_Q, 1'b0};
                if (next_R >= D) begin
                    next_R = next_R - D;
                    next_Q[0] = 1'b1;
                end
            end
        end 
        else if (state == IDLE && start && divisor != 0) begin
            // Load initial values when starting
            next_Q = abs_dividend;
            next_R = 32'b0;
        end
    end
endmodule
