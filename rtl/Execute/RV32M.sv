`timescale 1ns/1ps
module RV32M (
    input  logic        clk, reset, start,
    input  logic [2:0]  funct3,
    input  logic [31:0] rs1, rs2,
    output logic [31:0] result,
    output logic        busy, valid
);
    // Internal Signals
    logic [31:0] mul_res;
    logic [31:0] div_res, rem_res;
    logic        div_start, div_busy, div_valid;

    // =========================================================================
    // Shared 2-Cycle Pipelined 33x33 Signed Multiplier (MUL / MULH / MULHSU / MULHU)
    // =========================================================================
    // Stage 0 (Launch): Decompose 33-bit signed operands into 17-bit signed
    // upper halves and 16-bit unsigned lower halves, compute the four 17x17
    // partial products, and register them. Asserts busy=1, valid=0.
    // Stage 1 (Commit): Recombine registered partial products into the 64-bit
    // product and select lower (MUL) or upper (MULH/MULHSU/MULHU) 32 bits.
    // Asserts valid=1, busy=0.
    logic mul_active;
    logic mul_start;
    logic mul_a_signed, mul_b_signed;
    logic mul_hi_sel_q;

    assign mul_start    = start && !funct3[2] && !mul_active;
    assign mul_a_signed = (funct3 != 3'b011);                       // MUL, MULH, MULHSU
    assign mul_b_signed = (funct3 == 3'b000) || (funct3 == 3'b001); // MUL, MULH

    // 17-bit signed operand slices: A = a_hi * 2^16 + a_lo, B = b_hi * 2^16 + b_lo
    logic signed [16:0] a_hi_s, b_hi_s;
    logic signed [16:0] a_lo_s, b_lo_s;
    assign a_hi_s = $signed({mul_a_signed ? rs1[31] : 1'b0, rs1[31:16]});
    assign b_hi_s = $signed({mul_b_signed ? rs2[31] : 1'b0, rs2[31:16]});
    assign a_lo_s = $signed({1'b0, rs1[15:0]});
    assign b_lo_s = $signed({1'b0, rs2[15:0]});

    // Stage 0 partial products (17x17 max width for fast 100 MHz Sky130 closure)
    logic        [31:0] p_ll_comb;
    logic signed [33:0] p_lh_comb, p_hl_comb, p_hh_comb;

    assign p_ll_comb = rs1[15:0] * rs2[15:0];
    assign p_lh_comb = a_lo_s * b_hi_s;
    assign p_hl_comb = a_hi_s * b_lo_s;
    assign p_hh_comb = a_hi_s * b_hi_s;

    // Stage 0 -> Stage 1 pipeline registers (only mul_active needs reset)
    logic        [31:0] p_ll_q;
    logic signed [33:0] p_lh_q, p_hl_q, p_hh_q;

    always_ff @(posedge clk) begin
        if (reset) begin
            mul_active   <= 1'b0;
            mul_hi_sel_q <= 1'b0;
        end else if (mul_start) begin
            mul_active   <= 1'b1;
            mul_hi_sel_q <= (funct3[1:0] != 2'b00);
        end else begin
            mul_active   <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (mul_start) begin
            p_ll_q <= p_ll_comb;
            p_lh_q <= p_lh_comb;
            p_hl_q <= p_hl_comb;
            p_hh_q <= p_hh_comb;
        end
    end

    // Stage 1 final accumulation: prod_66 = p_ll + ((p_lh + p_hl) << 16) + (p_hh << 32)
    logic signed [65:0] term_ll, term_lh, term_hl, term_hh, prod_66;
    assign term_ll = $signed({34'd0, p_ll_q});
    assign term_lh = $signed({{16{p_lh_q[33]}}, p_lh_q, 16'd0});
    assign term_hl = $signed({{16{p_hl_q[33]}}, p_hl_q, 16'd0});
    assign term_hh = $signed({p_hh_q, 32'd0});
    assign prod_66 = term_ll + term_lh + term_hl + term_hh;

    assign mul_res = mul_hi_sel_q ? prod_66[63:32] : prod_66[31:0];

    // Tie off unused upper two sign-extension bits of prod_66
    logic _unused_rv32m;
    assign _unused_rv32m = &{1'b0, prod_66[65:64]};

    // =========================================================================
    // Radix-4 SRT Divider Instance (DIV / DIVU / REM / REMU)
    // =========================================================================
    assign div_start = start && funct3[2];

    SRT_Radix4_Divider u_divider (
        .clk      (clk),
        .reset    (reset),
        .start    (div_start),
        .is_signed(~funct3[0]), // 100(DIV) and 110(REM) are signed
        .dividend (rs1),
        .divisor  (rs2),
        .quotient (div_res),
        .remainder(rem_res),
        .busy     (div_busy),
        .valid    (div_valid)
    );

    // =========================================================================
    // Output Multiplexer & Handshake
    // =========================================================================
    always_comb begin
        if (funct3[2]) begin
            result = funct3[1] ? rem_res : div_res;
        end else begin
            result = mul_res;
        end
    end

    assign busy  = funct3[2] ? (div_busy || (div_start && !div_valid)) : mul_start;
    assign valid = funct3[2] ? div_valid : mul_active;

endmodule
