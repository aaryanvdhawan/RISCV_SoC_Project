`timescale 1ns/1ps

// ============================================================================
// MAIN MODULE: DIV_SQRT_Core (RV32F / RV32D — Full IEEE-754 FDIV & FSQRT)
//   Supports: FDIV.S, FDIV.D, FSQRT.S, FSQRT.D
//   - Single-cycle combinational fast path for NaNs, Infs, Zeros, 0/0,
//     Inf/Inf, finite/0 (DZ), and negative non-zero FSQRT (NV)
//   - Shared Radix-4 restoring digit-recurrence engine (2 bits/cycle):
//       * Single Precision: 12 iterations (14 clock edges / 15c inclusive)
//       * Double Precision: 27 iterations (29 clock edges / 30c inclusive)
//   - Full subnormal input/output support (gradual underflow, tininess after
//     rounding) and all 5 IEEE-754 rounding modes (RNE, RTZ, RDN, RUP, RMM)
// ============================================================================
module DIV_SQRT_Core
    import fp_pkg::*;
(
    input  logic        clk,
    input  logic        reset,
    input  logic        start,
    input  logic        fmt,       // 0 = Single, 1 = Double
    input  fp_data_t    opA,
    input  fp_data_t    opB,
    input  logic [4:0]  FPUCtrl,
    input  logic [2:0]  rm,        // Resolved IEEE-754 rounding mode
    output logic [63:0] result,
    output logic [4:0]  fflags,    // NV, DZ, OF, UF, NX
    output logic        done
);

    // ========================================================================
    // Helper Functions (Self-Contained to Avoid Submodule Name Collisions)
    // ========================================================================

    function automatic logic [63:0] canonical_qnan(input logic is_double);
        return is_double ? CANONICAL_QNAN_D : CANONICAL_QNAN_S;
    endfunction

    function automatic logic [63:0] pack_inf(input logic sign_in, input logic is_double);
        return is_double ? {sign_in, 11'h7FF, 52'd0}
                         : {32'hFFFFFFFF, sign_in, 8'hFF, 23'd0};
    endfunction

    function automatic logic [63:0] pack_zero(input logic sign_in, input logic is_double);
        return is_double ? {sign_in, 63'd0}
                         : {32'hFFFFFFFF, sign_in, 31'd0};
    endfunction

    function automatic logic [63:0] pack_max_finite(input logic sign_in, input logic is_double);
        return is_double ? {sign_in, 11'h7FE, 52'hF_FFFF_FFFF_FFFF}
                         : {32'hFFFFFFFF, sign_in, 8'hFE, 23'h7FFFFF};
    endfunction

    // Hierarchical 64-bit Leading Zero Counter -> returns {valid, cnt[5:0]}
    function automatic logic [6:0] lzc64(input logic [63:0] in);
        logic [15:0] v4;
        logic [1:0]  c4  [16];
        logic [3:0]  v16;
        logic [3:0]  c16 [4];
        logic [5:0]  cnt;
        logic        valid;

        for (int i = 0; i < 16; i++) begin
            logic [3:0] nib;
            nib      = in[i*4 +: 4];
            v4[i]    = |nib;
            c4[i][1] = ~(nib[3] | nib[2]);
            c4[i][0] = ~nib[3] & (nib[2] | ~nib[1]);
        end

        for (int j = 0; j < 4; j++) begin
            v16[j] = |v4[j*4 +: 4];
            if      (v4[j*4 + 3]) c16[j] = {2'd0, c4[j*4 + 3]};
            else if (v4[j*4 + 2]) c16[j] = {2'd1, c4[j*4 + 2]};
            else if (v4[j*4 + 1]) c16[j] = {2'd2, c4[j*4 + 1]};
            else                  c16[j] = {2'd3, c4[j*4 + 0]};
        end

        valid = |v16;
        if      (v16[3]) cnt = {2'd0, c16[3]};
        else if (v16[2]) cnt = {2'd1, c16[2]};
        else if (v16[1]) cnt = {2'd2, c16[1]};
        else             cnt = {2'd3, c16[0]};

        return {valid, cnt};
    endfunction

    // ========================================================================
    // Operation Decode & Operand Classification
    //   FPU_FDIV  = 5'b00011 : opA / opB
    //   FPU_FSQRT = 5'b01011 : sqrt(opA) (opB completely ignored)
    // ========================================================================
    logic is_sqrt;
    logic div_sign_in;
    logic a_nan,  b_nan;
    logic a_snan, b_snan;
    logic a_inf,  b_inf;
    logic a_zero, b_zero;

    assign is_sqrt     = (FPUCtrl == FPU_FSQRT);
    assign div_sign_in = opA.sign ^ opB.sign;

    assign a_nan  = opA.is_nan;
    assign b_nan  = !is_sqrt && opB.is_nan;
    assign a_snan = opA.is_snan;
    assign b_snan = !is_sqrt && opB.is_snan;
    assign a_inf  = opA.is_inf;
    assign b_inf  = !is_sqrt && opB.is_inf;
    assign a_zero = opA.is_zero;
    assign b_zero = !is_sqrt && opB.is_zero;

    // ========================================================================
    // FSM Definition (IDLE -> ITER -> ROUND -> IDLE)
    // ========================================================================
    typedef enum logic [1:0] {
        IDLE,
        ITER,
        ROUND
    } state_t;

    state_t state, next_state;

    logic is_fast_op, fast_path_active;
    always_comb begin
        if (is_sqrt) begin
            is_fast_op = a_nan || a_zero || opA.sign || a_inf;
        end else begin
            is_fast_op = a_nan || b_nan || a_inf || b_inf || a_zero || b_zero;
        end
    end
    assign fast_path_active = (state == IDLE) && start && is_fast_op;

    // ========================================================================
    // FAST PATH (1 Cycle Combinational)
    //   Handles all NaNs, Infinities, Zeros, 0/0, Inf/Inf, finite/0 (DZ),
    //   and negative non-zero FSQRT (NV); sqrt(-0) = -0 without NV.
    // ========================================================================
    logic [63:0] fast_result;
    logic [4:0]  fast_fflags;

    always_comb begin
        fast_result = 64'd0;
        fast_fflags = 5'b00000;

        if (is_sqrt) begin
            if (a_nan) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = a_snan;
            end else if (a_zero) begin
                // IEEE-754: sqrt(+0) = +0, sqrt(-0) = -0 (no exception)
                fast_result = pack_zero(opA.sign, fmt);
            end else if (opA.sign) begin
                // Negative non-zero (finite or -Inf) -> canonical qNaN, NV=1
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = 1'b1;
            end else if (a_inf) begin
                // sqrt(+Inf) = +Inf
                fast_result = pack_inf(1'b0, fmt);
            end
        end else begin
            if (a_nan || b_nan) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = a_snan || b_snan;
            end else if ((a_zero && b_zero) || (a_inf && b_inf)) begin
                // 0/0 or Inf/Inf -> canonical qNaN, NV=1
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = 1'b1;
            end else if (a_inf) begin
                // Inf / finite_nonzero or Inf / 0 -> signed Inf, DZ=0
                fast_result = pack_inf(div_sign_in, fmt);
            end else if (b_zero) begin
                // finite_nonzero / 0 -> signed Inf, DZ=1
                fast_result    = pack_inf(div_sign_in, fmt);
                fast_fflags[3] = 1'b1;
            end else if (a_zero || b_inf) begin
                // 0 / finite_nonzero, 0 / Inf, or finite_nonzero / Inf -> signed Zero
                fast_result = pack_zero(div_sign_in, fmt);
            end
        end
    end

    // ========================================================================
    // STAGE 0 (IDLE): Subnormal Pre-Normalization & Recurrence Initialization
    //   Guarantees a_norm[52] = 1 and b_norm[52] = 1 for all finite non-zero
    //   inputs so quotient/root always starts with leading bit Q[0] = 1.
    // ========================================================================
    logic [10:0] a_exp_eff, b_exp_eff;
    assign a_exp_eff = (opA.is_sub && opA.exp == 11'd0) ? (fmt ? 11'd1 : 11'd897) : opA.exp;
    assign b_exp_eff = (opB.is_sub && opB.exp == 11'd0) ? (fmt ? 11'd1 : 11'd897) : opB.exp;

    logic [6:0] lzc_a_res, lzc_b_res;
    logic [5:0] lzc_a, lzc_b;
    assign lzc_a_res = lzc64({opA.frac, 11'd0});
    assign lzc_b_res = lzc64({opB.frac, 11'd0});
    assign lzc_a     = opA.is_sub ? lzc_a_res[5:0] : 6'd0;
    assign lzc_b     = opB.is_sub ? lzc_b_res[5:0] : 6'd0;

    logic [52:0]        a_norm_comb, b_norm_comb;
    logic signed [12:0] a_exp_comb,  b_exp_comb;
    assign a_norm_comb = opA.frac << lzc_a;
    assign b_norm_comb = opB.frac << lzc_b;
    assign a_exp_comb  = $signed({2'b00, a_exp_eff}) - $signed({7'd0, lzc_a});
    assign b_exp_comb  = $signed({2'b00, b_exp_eff}) - $signed({7'd0, lzc_b});

    // FDIV initial alignment: ensure N0 in [b_norm, 2*b_norm) so Q in [1, 2)
    logic               div_a_lt_b;
    logic [53:0]        div_n0;
    logic [53:0]        div_rem0;
    logic [54:0]        div_b3_comb;
    logic signed [12:0] div_exp_init;

    assign div_a_lt_b   = (a_norm_comb < b_norm_comb);
    assign div_n0       = div_a_lt_b ? {a_norm_comb, 1'b0} : {1'b0, a_norm_comb};
    assign div_rem0     = div_n0 - {1'b0, b_norm_comb};
    assign div_b3_comb  = {2'b00, b_norm_comb} + {1'b0, b_norm_comb, 1'b0};
    assign div_exp_init = a_exp_comb - b_exp_comb + (div_a_lt_b ? 13'sd1022 : 13'sd1023);

    // FSQRT initial alignment: unbiased e = a_exp_comb - 1023; even iff a_exp_comb[0]==1
    logic signed [12:0] sqrt_exp_init;
    logic [55:0]        sqrt_rem0;
    logic [51:0]        sqrt_rad0;

    assign sqrt_exp_init = (a_exp_comb + 13'sd1023) >>> 1;
    assign sqrt_rem0     = a_exp_comb[0] ? 56'd0
                                         : {54'd0, a_norm_comb[51] ? 2'd2 : 2'd1};
    assign sqrt_rad0     = a_exp_comb[0] ? a_norm_comb[51:0]
                                         : {a_norm_comb[50:0], 1'b0};

    // Iteration & Control Registers
    logic               is_sqrt_q;
    logic               fmt_q;
    logic [2:0]         rm_q;
    logic               res_sign_q;
    logic signed [12:0] res_exp_q;
    logic [4:0]         iter_cnt_q;

    logic [54:0]        q_q;      // Quotient / Root accumulator (up to 55 bits)
    logic [55:0]        rem_q;    // Non-negative partial remainder (up to 56 bits)
    logic [51:0]        rad_q;    // Remaining radicand fractional bits (FSQRT)
    logic [52:0]        b_q;      // Normalized divisor B (FDIV)
    logic [54:0]        b3_q;     // Precomputed 3 * B (FDIV)

    // ========================================================================
    // STAGE 1 (ITER): Shared Radix-4 Restoring Step (2 bits / cycle)
    //   FDIV : W = 4*rem,                  T_k = k*B            (k = 1, 2, 3)
    //   FSQRT: W = 16*rem + rad[51:48],    T_k = 8*k*Q + k^2    (k = 1, 2, 3)
    // ========================================================================
    logic [57:0] w_comb;
    logic [57:0] t1_comb, t2_comb, t3_comb;
    logic [58:0] d1_comb, d2_comb, d3_comb;
    logic [1:0]  digit_comb;
    logic [55:0] rem_next_comb;

    always_comb begin
        if (is_sqrt_q) begin
            w_comb  = {rem_q[53:0], rad_q[51:48]};
            t1_comb = {2'b00, q_q[52:0], 3'b001};
            t2_comb = {1'b0,  q_q[52:0], 4'b0100};
            t3_comb = {1'b0,  q_q[52:0], 4'b0000} + {2'b00, q_q[52:0], 3'b000} + 58'd9;
        end else begin
            w_comb  = {3'b000, rem_q[52:0], 2'b00};
            t1_comb = {5'b00000, b_q};
            t2_comb = {4'b0000,  b_q, 1'b0};
            t3_comb = {3'b000,   b3_q};
        end

        d1_comb = {1'b0, w_comb} - {1'b0, t1_comb};
        d2_comb = {1'b0, w_comb} - {1'b0, t2_comb};
        d3_comb = {1'b0, w_comb} - {1'b0, t3_comb};

        if (!d3_comb[58]) begin
            digit_comb    = 2'd3;
            rem_next_comb = d3_comb[55:0];
        end else if (!d2_comb[58]) begin
            digit_comb    = 2'd2;
            rem_next_comb = d2_comb[55:0];
        end else if (!d1_comb[58]) begin
            digit_comb    = 2'd1;
            rem_next_comb = d1_comb[55:0];
        end else begin
            digit_comb    = 2'd0;
            rem_next_comb = w_comb[55:0];
        end
    end

    // ========================================================================
    // STAGE 2 (ROUND): Gradual Underflow Right-Shift, IEEE-754 Rounding & Pack
    // ========================================================================
    logic               rem_nz;
    logic [55:0]        sub_in;
    logic signed [12:0] min_norm_exp;
    logic               subnormal_path;
    logic signed [12:0] sub_rshift_s;
    logic [52:0]        round_frac_in;
    logic               round_g_in, round_r_in, round_s_in;
    logic signed [12:0] round_exp_in;

    assign rem_nz         = |rem_q;
    assign sub_in         = fmt_q ? {q_q[54:2], q_q[1], q_q[0], rem_nz}
                                  : {q_q[24:1], q_q[0], 28'd0, 2'b00, rem_nz};
    assign min_norm_exp   = fmt_q ? 13'sd1 : 13'sd897;
    assign subnormal_path = (res_exp_q < min_norm_exp);
    assign sub_rshift_s   = min_norm_exp - res_exp_q;

    always_comb begin
        logic [55:0] sub_shifted;
        logic [55:0] sub_mask;
        logic        sub_sticky_out;

        sub_shifted    = 56'd0;
        sub_mask       = 56'd0;
        sub_sticky_out = 1'b0;

        if (subnormal_path) begin
            round_exp_in = min_norm_exp;
            if (sub_rshift_s >= 13'sd56) begin
                round_frac_in = 53'd0;
                round_g_in    = 1'b0;
                round_r_in    = 1'b0;
                round_s_in    = 1'b1; // Guaranteed non-zero magnitude
            end else begin
                sub_shifted    = sub_in >> sub_rshift_s[5:0];
                sub_mask       = ~(56'hFF_FFFF_FFFF_FFFF << sub_rshift_s[5:0]);
                sub_sticky_out = |(sub_in & sub_mask);
                round_frac_in  = sub_shifted[55:3];
                round_g_in     = sub_shifted[2];
                round_r_in     = sub_shifted[1];
                round_s_in     = sub_shifted[0] | sub_sticky_out;
            end
        end else begin
            round_exp_in  = res_exp_q;
            round_frac_in = sub_in[55:3];
            round_g_in    = sub_in[2];
            round_r_in    = sub_in[1];
            round_s_in    = sub_in[0];
        end
    end

    // IEEE-754 Rounding Logic (Single & Double, All 5 Rounding Modes)
    logic               rnd_lsb, rnd_g, rnd_r, rnd_s;
    logic               round_nx, round_up, mant_ovf;
    logic [52:0]        round_frac_out;
    logic signed [12:0] round_exp_out;
    logic               round_ovf_to_inf;
    logic [10:0]        round_exp_s;

    always_comb begin
        if (fmt_q) begin
            rnd_lsb = round_frac_in[0];
            rnd_g   = round_g_in;
            rnd_r   = round_r_in;
            rnd_s   = round_s_in;
        end else begin
            rnd_lsb = round_frac_in[29];
            rnd_g   = round_frac_in[28];
            rnd_r   = round_frac_in[27];
            rnd_s   = (|round_frac_in[26:0]) | round_g_in | round_r_in | round_s_in;
        end
    end

    assign round_nx = rnd_g | rnd_r | rnd_s;

    always_comb begin
        case (rm_q)
            RM_RNE:  round_up = rnd_g & (rnd_r | rnd_s | rnd_lsb);
            RM_RTZ:  round_up = 1'b0;
            RM_RDN:  round_up = res_sign_q & round_nx;
            RM_RUP:  round_up = (~res_sign_q) & round_nx;
            RM_RMM:  round_up = rnd_g;
            default: round_up = 1'b0;
        endcase
    end

    assign mant_ovf       = (fmt_q ? (&round_frac_in) : (&round_frac_in[52:29])) & round_up;
    assign round_frac_out = mant_ovf ? {1'b1, 52'd0}
                                     : (fmt_q ? (round_frac_in + {52'd0, round_up})
                                              : {round_frac_in[52:29] + {23'd0, round_up}, 29'd0});
    assign round_exp_out  = mant_ovf ? (round_exp_in + 13'sd1) : round_exp_in;

    assign round_ovf_to_inf = (rm_q == RM_RNE) || (rm_q == RM_RMM) ||
                              ((rm_q == RM_RDN) &&  res_sign_q) ||
                              ((rm_q == RM_RUP) && !res_sign_q);

    assign round_exp_s = round_exp_out[10:0] - 11'd896;

    // ========================================================================
    // FSM Sequential Logic & Output Registers
    // ========================================================================
    logic [63:0] fsm_result_reg;
    logic [4:0]  flags_reg;
    logic        fsm_done_reg;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state          <= IDLE;
            fsm_done_reg   <= 1'b0;
            flags_reg      <= 5'd0;
            fsm_result_reg <= 64'd0;
            is_sqrt_q      <= 1'b0;
            fmt_q          <= 1'b0;
            rm_q           <= 3'd0;
            res_sign_q     <= 1'b0;
            res_exp_q      <= 13'sd0;
            iter_cnt_q     <= 5'd0;
            q_q            <= 55'd0;
            rem_q          <= 56'd0;
            rad_q          <= 52'd0;
            b_q            <= 53'd0;
            b3_q           <= 55'd0;
        end else begin
            state <= next_state;

            case (state)
                IDLE: begin
                    fsm_done_reg <= 1'b0;
                    flags_reg    <= 5'd0;

                    if (start && !is_fast_op) begin
                        is_sqrt_q  <= is_sqrt;
                        fmt_q      <= fmt;
                        rm_q       <= rm;
                        iter_cnt_q <= fmt ? 5'd27 : 5'd12;
                        q_q        <= 55'd1;

                        if (is_sqrt) begin
                            res_sign_q <= 1'b0;
                            res_exp_q  <= sqrt_exp_init;
                            rem_q      <= sqrt_rem0;
                            rad_q      <= sqrt_rad0;
                            b_q        <= 53'd0;
                            b3_q       <= 55'd0;
                        end else begin
                            res_sign_q <= div_sign_in;
                            res_exp_q  <= div_exp_init;
                            rem_q      <= {2'b00, div_rem0};
                            rad_q      <= 52'd0;
                            b_q        <= b_norm_comb;
                            b3_q       <= div_b3_comb;
                        end
                    end
                end

                ITER: begin
                    fsm_done_reg <= 1'b0;
                    q_q          <= {q_q[52:0], digit_comb};
                    rem_q        <= rem_next_comb;
                    rad_q        <= {rad_q[47:0], 4'b0000};
                    iter_cnt_q   <= iter_cnt_q - 5'd1;
                end

                ROUND: begin
                    fsm_done_reg <= 1'b1;
                    if (subnormal_path) begin
                        if (round_frac_out[52]) begin
                            // Rounded up from max subnormal to min normal (tininess after rounding: UF=0)
                            fsm_result_reg <= fmt_q ? {res_sign_q, 11'd1, 52'd0}
                                                    : {32'hFFFFFFFF, res_sign_q, 8'd1, 23'd0};
                            flags_reg      <= {4'b0000, round_nx};
                        end else begin
                            // Gradual underflow: subnormal or signed zero
                            fsm_result_reg <= fmt_q ? {res_sign_q, 11'd0, round_frac_out[51:0]}
                                                    : {32'hFFFFFFFF, res_sign_q, 8'd0, round_frac_out[51:29]};
                            flags_reg      <= {3'b000, round_nx, round_nx};
                        end
                    end else if (round_exp_out >= (fmt_q ? 13'sd2047 : 13'sd1151)) begin
                        // Overflow to +/-Inf or +/-MAX_FINITE per rounding mode (OF | NX)
                        fsm_result_reg <= round_ovf_to_inf ? pack_inf(res_sign_q, fmt_q)
                                                           : pack_max_finite(res_sign_q, fmt_q);
                        flags_reg      <= 5'b00101;
                    end else begin
                        // Normal IEEE-754 Single (NaN-boxed) or Double result
                        fsm_result_reg <= fmt_q ? {res_sign_q, round_exp_out[10:0], round_frac_out[51:0]}
                                                : {32'hFFFFFFFF, res_sign_q, round_exp_s[7:0], round_frac_out[51:29]};
                        flags_reg      <= {4'b0000, round_nx};
                    end
                end

                default: begin
                    fsm_done_reg <= 1'b0;
                end
            endcase
        end
    end

    // FSM Next-State Logic
    always_comb begin
        next_state = state;
        case (state)
            IDLE:    if (start && !is_fast_op) next_state = ITER;
            ITER:    if (iter_cnt_q == 5'd1)   next_state = ROUND;
            ROUND:   next_state = IDLE;
            default: next_state = IDLE;
        endcase
    end

    // Unused-signal sink for Verilator -Wall cleanliness
    logic _unused_div;
    assign _unused_div = &{1'b0, lzc_a_res[6], lzc_b_res[6],
                           d1_comb[57:56], d2_comb[57:56], d3_comb[57:56],
                           w_comb[57:56], round_exp_out[12:11],
                           round_exp_s[10:8], sub_rshift_s[12:6]};

    // Output Routing
    assign result = fast_path_active ? fast_result : fsm_result_reg;
    assign done   = fast_path_active ? 1'b1        : fsm_done_reg;
    assign fflags = fast_path_active ? fast_fflags : flags_reg;

endmodule
