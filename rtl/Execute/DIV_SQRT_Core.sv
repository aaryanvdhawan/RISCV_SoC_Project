`timescale 1ns/1ps

// ============================================================================
// MAIN MODULE: DIV_SQRT_Core (RV32F / RV32D — Full IEEE-754 FDIV & FSQRT)
//   Supports: FDIV.S, FDIV.D, FSQRT.S, FSQRT.D
//   - Single-cycle combinational fast path for NaNs, Infs, Zeros, 0/0,
//     Inf/Inf, finite/0 (DZ), and negative non-zero FSQRT (NV)
//   - Shared Carry-Save SRT Radix-4 engine (q_i in {-2,-1,0,+1,+2}, 2 bits/cycle):
//       * Zero 59-bit carry-propagating adders inside ITER (9-bit QDS + 3:2 CSA
//         + On-The-Fly Q/QM1 conversion)
//       * Single Precision: FDIV 13 iters (19c incl.), FSQRT 11 iters (17c incl.)
//       * Double Precision: FDIV 28 iters (34c incl.), FSQRT 26 iters (32c incl.)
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

    // 4-Segment Carry-Select 62-bit Adder (used once in CPA for final rem_s + rem_c)
    // Cuts 62-bit carry chain to 15/16-bit segments for 100+ MHz TT.
    function automatic logic [61:0] add62_cs(input logic [61:0] a, input logic [61:0] b);
        logic        c0;
        logic [15:0] s0;
        logic        c1_0, c1_1, c1;
        logic [15:0] s1_0, s1_1, s1;
        logic        c2_0, c2_1, c2;
        logic [14:0] s2_0, s2_1, s2;
        logic [14:0] s3_0, s3_1, s3;

        {c0, s0}     = {1'b0, a[15:0]}  + {1'b0, b[15:0]};
        {c1_0, s1_0} = {1'b0, a[31:16]} + {1'b0, b[31:16]};
        {c1_1, s1_1} = {1'b0, a[31:16]} + {1'b0, b[31:16]} + 17'd1;
        c1           = c0 ? c1_1 : c1_0;
        s1           = c0 ? s1_1 : s1_0;
        {c2_0, s2_0} = {1'b0, a[46:32]} + {1'b0, b[46:32]};
        {c2_1, s2_1} = {1'b0, a[46:32]} + {1'b0, b[46:32]} + 16'd1;
        c2           = c1 ? c2_1 : c2_0;
        s2           = c1 ? s2_1 : s2_0;
        s3_0         = a[61:47] + b[61:47];
        s3_1         = a[61:47] + b[61:47] + 15'd1;
        s3           = c2 ? s3_1 : s3_0;
        return {s3, s2, s1, s0};
    endfunction

    // SRT Radix-4 Quotient Digit Selection (QDS) LUT
    //   r_hat: 9-bit signed (5 int + 4 frac bits, unit = 1/16)
    //   d_idx: 5-bit unsigned in [8..16] (1.xxx in 1/8 steps, plus 16 for S=2.0)
    //   returns signed 3-bit digit q in {-2, -1, 0, +1, +2}
    function automatic logic signed [2:0] srt4_qds(
        input logic signed [8:0] r_hat,
        input logic        [4:0] d_idx
    );
        logic signed [8:0] m2, m1, m0, m_1;
        case (d_idx)
            5'd8:    begin m2 = 9'sd24; m1 = 9'sd7;  m0 = -9'sd8;  m_1 = -9'sd25; end
            5'd9:    begin m2 = 9'sd27; m1 = 9'sd8;  m0 = -9'sd9;  m_1 = -9'sd28; end
            5'd10:   begin m2 = 9'sd30; m1 = 9'sd9;  m0 = -9'sd10; m_1 = -9'sd31; end
            5'd11:   begin m2 = 9'sd33; m1 = 9'sd10; m0 = -9'sd11; m_1 = -9'sd34; end
            5'd12:   begin m2 = 9'sd36; m1 = 9'sd11; m0 = -9'sd12; m_1 = -9'sd37; end
            5'd13:   begin m2 = 9'sd39; m1 = 9'sd12; m0 = -9'sd13; m_1 = -9'sd40; end
            5'd14:   begin m2 = 9'sd42; m1 = 9'sd13; m0 = -9'sd14; m_1 = -9'sd43; end
            5'd15:   begin m2 = 9'sd45; m1 = 9'sd14; m0 = -9'sd15; m_1 = -9'sd46; end
            default: begin m2 = 9'sd47; m1 = 9'sd15; m0 = -9'sd16; m_1 = -9'sd48; end
        endcase
        if      (r_hat >= m2)  return  3'sd2;
        else if (r_hat >= m1)  return  3'sd1;
        else if (r_hat >= m0)  return  3'sd0;
        else if (r_hat >= m_1) return -3'sd1;
        else                   return -3'sd2;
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
    // FSM Definition (IDLE -> PRE_ALIGN -> ITER -> CPA -> NORM -> ROUND -> IDLE)
    // ========================================================================
    typedef enum logic [2:0] {
        IDLE,
        PRE_ALIGN,
        ITER,
        CPA,
        NORM,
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
                fast_result = pack_zero(opA.sign, fmt);
            end else if (opA.sign) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = 1'b1;
            end else if (a_inf) begin
                fast_result = pack_inf(1'b0, fmt);
            end
        end else begin
            if (a_nan || b_nan) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = a_snan || b_snan;
            end else if ((a_zero && b_zero) || (a_inf && b_inf)) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = 1'b1;
            end else if (a_inf) begin
                fast_result = pack_inf(div_sign_in, fmt);
            end else if (b_zero) begin
                fast_result    = pack_inf(div_sign_in, fmt);
                fast_fflags[3] = 1'b1;
            end else if (a_zero || b_inf) begin
                fast_result = pack_zero(div_sign_in, fmt);
            end
        end
    end

    // ========================================================================
    // STAGE 0 (IDLE): Subnormal Pre-Normalization (LZC + 53-bit Left-Shift)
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

    // Control & SRT-4 Iteration Registers (F = 57 frac bits, W = 62 signed bits)
    logic               is_sqrt_q;
    logic               fmt_q;
    logic [2:0]         rm_q;
    logic               res_sign_q;
    logic signed [12:0] res_exp_q;
    logic signed [12:0] b_exp_q;
    logic [4:0]         iter_cnt_q;

    logic [52:0]        a_norm_q;
    logic [52:0]        b_q;
    logic [61:0]        rem_s_q;   // Carry-save partial remainder (sum)
    logic [61:0]        rem_c_q;   // Carry-save partial remainder (carry)
    logic [59:0]        q_fp_q;    // On-the-fly quotient/root Q (bit 57 = 2^0)
    logic [59:0]        qm1_fp_q;  // On-the-fly Q - ulp (bit 57 = 2^0)
    logic [56:0]        m_fp_q;    // One-hot shifting weight mask (1/2 * 4^{-j})

    // ========================================================================
    // STAGE 1 (PRE_ALIGN): SRT-4 Initialization on Registered Operands
    // ========================================================================
    // FDIV: N0 in [B, 2*B), rem_0 = N0 / 4 in [0.25*B, 0.5*B) <= (2/3)*B
    logic               div_a_lt_b;
    logic [53:0]        div_n0;
    logic signed [12:0] div_exp_init;
    logic [61:0]        div_rem0;

    assign div_a_lt_b   = (a_norm_q < b_q);
    assign div_n0       = div_a_lt_b ? {a_norm_q, 1'b0} : {1'b0, a_norm_q};
    assign div_exp_init = res_exp_q - b_exp_q + (div_a_lt_b ? 13'sd1022 : 13'sd1023);
    // rem_0 = n0 << (57 - 54) = n0 << 3
    assign div_rem0     = {5'd0, div_n0, 3'b000};

    // FSQRT: X in [1, 4), 5-entry initial S_1 in {1.00, 1.25, 1.50, 1.75, 2.00}
    // Guarantees |P_1| / S_1 <= 0.55 < 2/3 everywhere in [1, 4).
    logic signed [12:0] sqrt_exp_init;
    logic [53:0]        sqrt_x_int;
    logic [4:0]         sqrt_top5;
    logic [3:0]         sqrt_s1;
    logic [6:0]         sqrt_s1_sq;
    logic [55:0]        sqrt_diff_raw;
    logic [61:0]        sqrt_rem0;
    logic [59:0]        sqrt_q0_fp, sqrt_qm1_0_fp;

    assign sqrt_exp_init = (res_exp_q + 13'sd1023) >>> 1;
    // Unbiased e = res_exp_q - 1023 is even iff res_exp_q[0] == 1
    assign sqrt_x_int    = res_exp_q[0] ? {1'b0, a_norm_q} : {a_norm_q, 1'b0};
    assign sqrt_top5     = sqrt_x_int[53:49];

    always_comb begin
        if      (sqrt_top5 <= 5'd9)  begin sqrt_s1 = 4'd4; sqrt_s1_sq = 7'd16; end
        else if (sqrt_top5 <= 5'd14) begin sqrt_s1 = 4'd5; sqrt_s1_sq = 7'd25; end
        else if (sqrt_top5 <= 5'd20) begin sqrt_s1 = 4'd6; sqrt_s1_sq = 7'd36; end
        else if (sqrt_top5 <= 5'd27) begin sqrt_s1 = 4'd7; sqrt_s1_sq = 7'd49; end
        else                         begin sqrt_s1 = 4'd8; sqrt_s1_sq = 7'd64; end

        // P_1 = (X_int - s1^2 * 2^48) << (57 - 51) = diff[55:0] << 6 (sign-extended)
        sqrt_diff_raw = {2'b00, sqrt_x_int} - {1'b0, sqrt_s1_sq, 48'd0};
        sqrt_rem0     = {sqrt_diff_raw, 6'd0};
        sqrt_q0_fp    = {1'b0, sqrt_s1, 55'd0};
        sqrt_qm1_0_fp = {1'b0, (sqrt_s1 - 4'd1), 55'd0};
    end

    // ========================================================================
    // STAGE 2 (ITER): Carry-Save SRT Radix-4 Step (9-bit QDS + 3:2 CSA + OTFC)
    //   Zero wide carry-propagating adders in the iteration loop!
    // ========================================================================
    logic [61:0]       ws_comb, wc_comb;
    logic signed [8:0] r_hat_comb;
    logic [4:0]        d_idx_comb;
    logic signed [2:0] q_dig_comb;

    logic [61:0]       d_fp_comb;
    logic [61:0]       csa_in_comb;
    logic              csa_cin_comb;
    logic [61:0]       rem_s_next, rem_c_next;
    logic [59:0]       q_fp_next, qm1_fp_next;

    assign ws_comb    = {rem_s_q[59:0], 2'b00};
    assign wc_comb    = {rem_c_q[59:0], 2'b00};
    assign r_hat_comb = $signed(ws_comb[61:53]) + $signed(wc_comb[61:53]);

    always_comb begin
        logic [4:0] s_idx;
        s_idx = q_fp_q[58:54];
        if (is_sqrt_q) begin
            if      (s_idx >= 5'd16) d_idx_comb = 5'd16;
            else if (s_idx <= 5'd8)  d_idx_comb = 5'd8;
            else                     d_idx_comb = s_idx;
        end else begin
            d_idx_comb = {1'b0, b_q[52:49]};
        end
    end

    assign q_dig_comb = srt4_qds(r_hat_comb, d_idx_comb);
    assign d_fp_comb  = {4'b0000, b_q, 5'b00000}; // b_q << (57 - 52) = b_q << 5

    // Select CSA addend (pure bitwise OR/shift/invert — zero adders!)
    always_comb begin
        logic [61:0] term_pos1, term_pos2, term_neg1, term_neg2;
        logic [61:0] m_ext, m_x2, m_x4, m_x7, m_x12;

        m_ext = {5'd0, m_fp_q};
        m_x2  = {4'd0, m_fp_q, 1'b0};
        m_x4  = {3'd0, m_fp_q, 2'b00};
        // m_fp_q is one-hot, so 7*m = (4|2|1)*m and 12*m = (8|4)*m (pure wire OR!)
        m_x7  = m_x4 | m_x2 | m_ext;
        m_x12 = {2'd0, m_fp_q, 3'b000} | m_x4;

        if (is_sqrt_q) begin
            term_pos1 = {2'b00, q_fp_q}         | m_ext;
            term_pos2 = {1'b0,  q_fp_q,   1'b0} | m_x4;
            term_neg1 = {2'b00, qm1_fp_q}       | m_x7;
            term_neg2 = {1'b0,  qm1_fp_q, 1'b0} | m_x12;
        end else begin
            term_pos1 = d_fp_comb;
            term_pos2 = {d_fp_comb[60:0], 1'b0};
            term_neg1 = d_fp_comb;
            term_neg2 = {d_fp_comb[60:0], 1'b0};
        end

        case (q_dig_comb)
            3'sd1:   begin csa_in_comb = ~term_pos1; csa_cin_comb = 1'b1; end
            3'sd2:   begin csa_in_comb = ~term_pos2; csa_cin_comb = 1'b1; end
            -3'sd1:  begin csa_in_comb =  term_neg1; csa_cin_comb = 1'b0; end
            -3'sd2:  begin csa_in_comb =  term_neg2; csa_cin_comb = 1'b0; end
            default: begin csa_in_comb = 62'd0;      csa_cin_comb = 1'b0; end
        endcase

        if (q_dig_comb == 3'sd0) begin
            rem_s_next = ws_comb;
            rem_c_next = wc_comb;
        end else begin
            rem_s_next = ws_comb ^ wc_comb ^ csa_in_comb;
            rem_c_next = {((ws_comb[60:0] & wc_comb[60:0]) |
                           (wc_comb[60:0] & csa_in_comb[60:0]) |
                           (ws_comb[60:0] & csa_in_comb[60:0])), csa_cin_comb};
        end
    end

    // On-The-Fly Quotient/Root Conversion (pure OR + mux using one-hot m_fp_q)
    always_comb begin
        logic [59:0] w1, w2, w3;
        w1 = {2'b00, m_fp_q, 1'b0};        // 1 * 4^{-j}
        w2 = {1'b0,  m_fp_q, 2'b00};       // 2 * 4^{-j}
        w3 = w2 | w1;                      // 3 * 4^{-j}

        case (q_dig_comb)
            3'sd2:   begin q_fp_next = q_fp_q   | w2; qm1_fp_next = q_fp_q   | w1; end
            3'sd1:   begin q_fp_next = q_fp_q   | w1; qm1_fp_next = q_fp_q;        end
            3'sd0:   begin q_fp_next = q_fp_q;        qm1_fp_next = qm1_fp_q | w3; end
            -3'sd1:  begin q_fp_next = qm1_fp_q | w3; qm1_fp_next = qm1_fp_q | w2; end
            -3'sd2:  begin q_fp_next = qm1_fp_q | w2; qm1_fp_next = qm1_fp_q | w1; end
            default: begin q_fp_next = q_fp_q;        qm1_fp_next = qm1_fp_q;      end
        endcase
    end

    // ========================================================================
    // STAGE 3 (CPA): Final 62-bit Carry-Propagate Add & Sign Restoration
    // ========================================================================
    logic [61:0] rem_final_comb;
    logic [59:0] q_final_fp_comb;
    logic [54:0] q_final_comb;
    logic        rem_nz_comb;

    assign rem_final_comb  = add62_cs(rem_s_q, rem_c_q);
    assign q_final_fp_comb = rem_final_comb[61] ? qm1_fp_q : q_fp_q;
    assign q_final_comb    = fmt_q ? q_final_fp_comb[57:3]
                                   : {30'd0, q_final_fp_comb[57:33]};
    assign rem_nz_comb     = |rem_final_comb;

    // Registers latched on CPA -> NORM
    logic [54:0] q_final_q;
    logic        rem_nz_q;

    // ========================================================================
    // STAGE 4 (NORM): Gradual Underflow Right-Shift & Sticky Computation
    // ========================================================================
    logic [55:0]        sub_in;
    logic signed [12:0] min_norm_exp;
    logic               subnormal_path;
    logic signed [12:0] sub_rshift_s;
    logic [52:0]        norm_frac_comb;
    logic               norm_g_comb, norm_r_comb, norm_s_comb;
    logic signed [12:0] norm_exp_comb;

    assign sub_in         = fmt_q ? {q_final_q[54:2], q_final_q[1], q_final_q[0], rem_nz_q}
                                  : {q_final_q[24:1], q_final_q[0], 28'd0, 2'b00, rem_nz_q};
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
            norm_exp_comb = min_norm_exp;
            if (sub_rshift_s >= 13'sd56) begin
                norm_frac_comb = 53'd0;
                norm_g_comb    = 1'b0;
                norm_r_comb    = 1'b0;
                norm_s_comb    = 1'b1; // Guaranteed non-zero magnitude
            end else begin
                sub_shifted    = sub_in >> sub_rshift_s[5:0];
                sub_mask       = ~(56'hFF_FFFF_FFFF_FFFF << sub_rshift_s[5:0]);
                sub_sticky_out = |(sub_in & sub_mask);
                norm_frac_comb = sub_shifted[55:3];
                norm_g_comb    = sub_shifted[2];
                norm_r_comb    = sub_shifted[1];
                norm_s_comb    = sub_shifted[0] | sub_sticky_out;
            end
        end else begin
            norm_exp_comb  = res_exp_q;
            norm_frac_comb = sub_in[55:3];
            norm_g_comb    = sub_in[2];
            norm_r_comb    = sub_in[1];
            norm_s_comb    = sub_in[0];
        end
    end

    // Registers latched on NORM -> ROUND
    logic [52:0]        round_frac_q;
    logic               round_g_q, round_r_q, round_s_q;
    logic signed [12:0] round_exp_q;
    logic               round_subnorm_q;

    // ========================================================================
    // STAGE 5 (ROUND): IEEE-754 Rounding (Single & Double) & Pack
    // ========================================================================
    logic               rnd_lsb, rnd_g, rnd_r, rnd_s;
    logic               round_nx, round_up, mant_ovf;
    logic [52:0]        round_frac_out;
    logic signed [12:0] round_exp_out;
    logic               round_ovf_to_inf;
    logic [10:0]        round_exp_s;

    always_comb begin
        if (fmt_q) begin
            rnd_lsb = round_frac_q[0];
            rnd_g   = round_g_q;
            rnd_r   = round_r_q;
            rnd_s   = round_s_q;
        end else begin
            rnd_lsb = round_frac_q[29];
            rnd_g   = round_frac_q[28];
            rnd_r   = round_frac_q[27];
            rnd_s   = (|round_frac_q[26:0]) | round_g_q | round_r_q | round_s_q;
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

    assign mant_ovf       = (fmt_q ? (&round_frac_q) : (&round_frac_q[52:29])) & round_up;
    assign round_frac_out = mant_ovf ? {1'b1, 52'd0}
                                     : (fmt_q ? (round_frac_q + {52'd0, round_up})
                                              : {round_frac_q[52:29] + {23'd0, round_up}, 29'd0});
    assign round_exp_out  = mant_ovf ? (round_exp_q + 13'sd1) : round_exp_q;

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

    // Control & Output Registers (async reset)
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
            iter_cnt_q     <= 5'd0;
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
                        res_sign_q <= is_sqrt ? 1'b0 : div_sign_in;
                        if (is_sqrt)
                            iter_cnt_q <= fmt ? 5'd26 : 5'd11;
                        else
                            iter_cnt_q <= fmt ? 5'd28 : 5'd13;
                    end
                end

                PRE_ALIGN, CPA, NORM: begin
                    fsm_done_reg <= 1'b0;
                end

                ITER: begin
                    fsm_done_reg <= 1'b0;
                    iter_cnt_q   <= iter_cnt_q - 5'd1;
                end

                ROUND: begin
                    fsm_done_reg <= 1'b1;
                    if (round_subnorm_q) begin
                        if (round_frac_out[52]) begin
                            fsm_result_reg <= fmt_q ? {res_sign_q, 11'd1, 52'd0}
                                                    : {32'hFFFFFFFF, res_sign_q, 8'd1, 23'd0};
                            flags_reg      <= {4'b0000, round_nx};
                        end else begin
                            fsm_result_reg <= fmt_q ? {res_sign_q, 11'd0, round_frac_out[51:0]}
                                                    : {32'hFFFFFFFF, res_sign_q, 8'd0, round_frac_out[51:29]};
                            flags_reg      <= {3'b000, round_nx, round_nx};
                        end
                    end else if (round_exp_out >= (fmt_q ? 13'sd2047 : 13'sd1151)) begin
                        fsm_result_reg <= round_ovf_to_inf ? pack_inf(res_sign_q, fmt_q)
                                                           : pack_max_finite(res_sign_q, fmt_q);
                        flags_reg      <= 5'b00101;
                    end else begin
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

    // Wide Internal Datapath Registers (no async reset to minimize reset fanout & area)
    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                if (start && !is_fast_op) begin
                    a_norm_q  <= a_norm_comb;
                    b_q       <= b_norm_comb;
                    res_exp_q <= a_exp_comb;
                    b_exp_q   <= b_exp_comb;
                end
            end

            PRE_ALIGN: begin
                rem_c_q <= 62'd0;
                if (is_sqrt_q) begin
                    res_exp_q <= sqrt_exp_init;
                    rem_s_q   <= sqrt_rem0;
                    q_fp_q    <= sqrt_q0_fp;
                    qm1_fp_q  <= sqrt_qm1_0_fp;
                    m_fp_q    <= 57'd1 << 52; // 1 << (57 - 5) = weight 2^-5
                end else begin
                    res_exp_q <= div_exp_init;
                    rem_s_q   <= div_rem0;
                    q_fp_q    <= 60'd0;
                    qm1_fp_q  <= 60'd0;
                    m_fp_q    <= 57'd1 << 56; // 1 << (57 - 1) -> w1 = 1 << 57 (2^0)
                end
            end

            ITER: begin
                rem_s_q  <= rem_s_next;
                rem_c_q  <= rem_c_next;
                q_fp_q   <= q_fp_next;
                qm1_fp_q <= qm1_fp_next;
                m_fp_q   <= {2'b00, m_fp_q[56:2]};
            end

            CPA: begin
                q_final_q <= q_final_comb;
                rem_nz_q  <= rem_nz_comb;
            end

            NORM: begin
                round_frac_q    <= norm_frac_comb;
                round_g_q       <= norm_g_comb;
                round_r_q       <= norm_r_comb;
                round_s_q       <= norm_s_comb;
                round_exp_q     <= norm_exp_comb;
                round_subnorm_q <= subnormal_path;
            end

            default: ;
        endcase
    end

    // FSM Next-State Logic
    always_comb begin
        next_state = state;
        case (state)
            IDLE:      if (start && !is_fast_op) next_state = PRE_ALIGN;
            PRE_ALIGN: next_state = ITER;
            ITER:      if (iter_cnt_q == 5'd1)   next_state = CPA;
            CPA:       next_state = NORM;
            NORM:      next_state = ROUND;
            ROUND:     next_state = IDLE;
            default:   next_state = IDLE;
        endcase
    end

    // Unused-signal sink for Verilator -Wall cleanliness
    logic _unused_div;
    assign _unused_div = &{1'b0, lzc_a_res[6], lzc_b_res[6],
                           q_final_fp_comb[59:58], q_final_fp_comb[2:0],
                           q_fp_q[59], qm1_fp_q[59],
                           round_exp_out[12:11], round_exp_s[10:8], sub_rshift_s[12:6]};

    // Output Routing
    assign result = fast_path_active ? fast_result : fsm_result_reg;
    assign done   = fast_path_active ? 1'b1        : fsm_done_reg;
    assign fflags = fast_path_active ? fast_fflags : flags_reg;

endmodule
