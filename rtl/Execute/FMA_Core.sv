`timescale 1ns/1ps

// ============================================================================
// MAIN MODULE: FMA Core (RV32F / RV32D — Full IEEE-754 FMUL & Fused Multiply-Add)
//   Supports: FMUL, FMADD, FMSUB, FNMSUB, FNMADD (.S and .D)
//   - Single-cycle combinational fast path for NaNs, Infs, 0*Inf, FMUL-by-0,
//     and FMA with zero product (0*b +/- c)
//   - 9-stage FSM (IDLE -> MUL_PP -> MUL_SUM -> ADD_LO -> ADD_HI -> LZC -> SHIFT -> SUBNORM -> ROUND -> IDLE)
//   - Full 163-bit exact intermediate precision with single IEEE-754 rounding
//   - All 5 IEEE-754 rounding modes (RNE, RTZ, RDN, RUP, RMM) and gradual underflow
// ============================================================================
module FMA_Core
    import fp_pkg::*;
(
    input  logic        clk,
    input  logic        reset,
    input  logic        start,
    input  logic        fmt,       // 0 = Single, 1 = Double
    input  fp_data_t    opA,
    input  fp_data_t    opB,
    input  fp_data_t    opC,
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

    // Pack an already-valid finite fp_data_t (normal or subnormal) to Single or Double
    function automatic logic [63:0] pack_fp_data(
        input fp_data_t d,
        input logic     sign_in,
        input logic     is_double
    );
        logic [10:0] exp_d;
        logic [7:0]  exp_s;
        logic [10:0] exp_s_sub;
        logic        _unused_fn;
        exp_s_sub  = d.exp - 11'd896;
        _unused_fn = &{1'b0, d.sign, d.is_snan, d.frac[52], exp_s_sub[10:8]};
        if (is_double) begin
            exp_d = d.is_sub ? 11'd0 : d.exp;
            return {sign_in, exp_d, d.frac[51:0]};
        end else begin
            if (d.is_zero || d.is_sub)
                exp_s = 8'h00;
            else if (d.is_inf || d.is_nan)
                exp_s = 8'hFF;
            else
                exp_s = exp_s_sub[7:0];
            return {32'hFFFFFFFF, sign_in, exp_s, d.frac[51:29]};
        end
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

    // 5-Segment Carry-Select 81-bit Adder: returns 82-bit {carry_out, sum[80:0]}
    // Cuts 81-bit carry chain into five 16/17-bit segments for 100+ MHz TT.
    function automatic logic [81:0] add81_cs(
        input logic [80:0] a,
        input logic [80:0] b,
        input logic        cin
    );
        logic        c0;
        logic [16:0] s0;
        logic        c1_0, c1_1, c1;
        logic [15:0] s1_0, s1_1, s1;
        logic        c2_0, c2_1, c2;
        logic [15:0] s2_0, s2_1, s2;
        logic        c3_0, c3_1, c3;
        logic [15:0] s3_0, s3_1, s3;
        logic        c4_0, c4_1, c4;
        logic [15:0] s4_0, s4_1, s4;

        {c0, s0}     = {1'b0, a[16:0]}  + {1'b0, b[16:0]}  + {17'd0, cin};
        {c1_0, s1_0} = {1'b0, a[32:17]} + {1'b0, b[32:17]};
        {c1_1, s1_1} = {1'b0, a[32:17]} + {1'b0, b[32:17]} + 17'd1;
        c1           = c0 ? c1_1 : c1_0;
        s1           = c0 ? s1_1 : s1_0;
        {c2_0, s2_0} = {1'b0, a[48:33]} + {1'b0, b[48:33]};
        {c2_1, s2_1} = {1'b0, a[48:33]} + {1'b0, b[48:33]} + 17'd1;
        c2           = c1 ? c2_1 : c2_0;
        s2           = c1 ? s2_1 : s2_0;
        {c3_0, s3_0} = {1'b0, a[64:49]} + {1'b0, b[64:49]};
        {c3_1, s3_1} = {1'b0, a[64:49]} + {1'b0, b[64:49]} + 17'd1;
        c3           = c2 ? c3_1 : c3_0;
        s3           = c2 ? s3_1 : s3_0;
        {c4_0, s4_0} = {1'b0, a[80:65]} + {1'b0, b[80:65]};
        {c4_1, s4_1} = {1'b0, a[80:65]} + {1'b0, b[80:65]} + 17'd1;
        c4           = c3 ? c4_1 : c4_0;
        s4           = c3 ? s4_1 : s4_0;
        return {c4, s4, s3, s2, s1, s0};
    endfunction

    // 6-Segment Carry-Select 88-bit Adder for MUL_SUM final CSA recombination (~15b carry depth)
    function automatic logic [87:0] add88_cs(
        input logic [87:0] a,
        input logic [87:0] b
    );
        logic        c0;
        logic [14:0] s0;
        logic        c1_0, c1_1, c1;
        logic [14:0] s1_0, s1_1, s1;
        logic        c2_0, c2_1, c2;
        logic [14:0] s2_0, s2_1, s2;
        logic        c3_0, c3_1, c3;
        logic [14:0] s3_0, s3_1, s3;
        logic        c4_0, c4_1, c4;
        logic [13:0] s4_0, s4_1, s4;
        logic [13:0] s5_0, s5_1, s5;

        {c0, s0}     = {1'b0, a[14:0]}  + {1'b0, b[14:0]};
        {c1_0, s1_0} = {1'b0, a[29:15]} + {1'b0, b[29:15]};
        {c1_1, s1_1} = {1'b0, a[29:15]} + {1'b0, b[29:15]} + 16'd1;
        c1           = c0 ? c1_1 : c1_0;
        s1           = c0 ? s1_1 : s1_0;
        {c2_0, s2_0} = {1'b0, a[44:30]} + {1'b0, b[44:30]};
        {c2_1, s2_1} = {1'b0, a[44:30]} + {1'b0, b[44:30]} + 16'd1;
        c2           = c1 ? c2_1 : c2_0;
        s2           = c1 ? s2_1 : s2_0;
        {c3_0, s3_0} = {1'b0, a[59:45]} + {1'b0, b[59:45]};
        {c3_1, s3_1} = {1'b0, a[59:45]} + {1'b0, b[59:45]} + 16'd1;
        c3           = c2 ? c3_1 : c3_0;
        s3           = c2 ? s3_1 : s3_0;
        {c4_0, s4_0} = {1'b0, a[73:60]} + {1'b0, b[73:60]};
        {c4_1, s4_1} = {1'b0, a[73:60]} + {1'b0, b[73:60]} + 15'd1;
        c4           = c3 ? c4_1 : c4_0;
        s4           = c3 ? s4_1 : s4_0;
        s5_0         = a[87:74] + b[87:74];
        s5_1         = a[87:74] + b[87:74] + 14'd1;
        s5           = c4 ? s5_1 : s5_0;
        return {s5, s4, s3, s2, s1, s0};
    endfunction

    // ========================================================================
    // Operation Decode & Sign Determination
    //   FPU_FMUL   = 5'b00010 : +(a * b)
    //   FPU_FMADD  = 5'b10000 : +(a * b) + c
    //   FPU_FMSUB  = 5'b10001 : +(a * b) - c
    //   FPU_FNMSUB = 5'b10010 : -(a * b) + c
    //   FPU_FNMADD = 5'b10011 : -(a * b) - c
    // ========================================================================
    logic is_fma, is_fmul;
    logic neg_prod, neg_c;
    logic prod_sign_in, c_sign_in, eff_sub_in;

    assign is_fma       = (FPUCtrl == FPU_FMADD)  || (FPUCtrl == FPU_FMSUB) ||
                          (FPUCtrl == FPU_FNMSUB) || (FPUCtrl == FPU_FNMADD);
    assign is_fmul      = (FPUCtrl == FPU_FMUL);
    assign neg_prod     = (FPUCtrl == FPU_FNMSUB) || (FPUCtrl == FPU_FNMADD);
    assign neg_c        = (FPUCtrl == FPU_FMSUB)  || (FPUCtrl == FPU_FNMADD);
    assign prod_sign_in = (opA.sign ^ opB.sign) ^ neg_prod;
    assign c_sign_in    = opC.sign ^ neg_c;
    assign eff_sub_in   = is_fma && (prod_sign_in ^ c_sign_in);

    // Pre-decoded operand classification (opC is gated off for FMUL)
    logic a_nan,  b_nan,  c_nan;
    logic a_snan, b_snan, c_snan;
    logic a_inf,  b_inf,  c_inf;
    logic a_zero, b_zero, c_zero;

    assign a_nan  = opA.is_nan;
    assign b_nan  = opB.is_nan;
    assign c_nan  = is_fma && opC.is_nan;
    assign a_snan = opA.is_snan;
    assign b_snan = opB.is_snan;
    assign c_snan = is_fma && opC.is_snan;
    assign a_inf  = opA.is_inf;
    assign b_inf  = opB.is_inf;
    assign c_inf  = is_fma && opC.is_inf;
    assign a_zero = opA.is_zero;
    assign b_zero = opB.is_zero;
    assign c_zero = is_fma && opC.is_zero;

    logic prod_invalid, any_nan, prod_inf, prod_zero;
    assign prod_invalid = (a_inf && b_zero) || (a_zero && b_inf);
    assign any_nan      = a_nan || b_nan || c_nan;
    assign prod_inf     = a_inf || b_inf;
    assign prod_zero    = a_zero || b_zero;

    // ========================================================================
    // FSM Definition (IDLE -> MUL_PP -> MUL_SUM -> ADD_LO -> ADD_HI -> LZC -> SHIFT -> SUBNORM -> ROUND -> IDLE)
    // ========================================================================
    typedef enum logic [3:0] {
        IDLE,
        MUL_PP,
        MUL_SUM,
        ADD_LO,
        ADD_HI,
        LZC,
        SHIFT,
        SUBNORM,
        ROUND
    } state_t;

    state_t state, next_state;

    logic is_fast_op, fast_path_active;
    assign is_fast_op       = any_nan || prod_invalid || prod_inf || c_inf || prod_zero;
    assign fast_path_active = (state == IDLE) && start && is_fast_op;

    // ========================================================================
    // FAST PATH (1 Cycle Combinational)
    //   Handles NaNs, 0*Inf (NV even when opC is qNaN per RISC-V spec),
    //   Infinities, FMUL with zero, and FMA with zero product (0 +/- c)
    // ========================================================================
    logic [63:0] fast_result;
    logic [4:0]  fast_fflags;

    always_comb begin
        fast_result = 64'd0;
        fast_fflags = 5'b00000;

        if (any_nan || prod_invalid) begin
            fast_result    = canonical_qnan(fmt);
            fast_fflags[4] = a_snan || b_snan || c_snan || prod_invalid;
        end else if (prod_inf && c_inf) begin
            if (eff_sub_in) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = 1'b1; // NV on (+Inf) + (-Inf)
            end else begin
                fast_result    = pack_inf(prod_sign_in, fmt);
            end
        end else if (prod_inf) begin
            fast_result = pack_inf(prod_sign_in, fmt);
        end else if (c_inf) begin
            fast_result = pack_inf(c_sign_in, fmt);
        end else if (prod_zero) begin
            if (is_fmul) begin
                fast_result = pack_zero(prod_sign_in, fmt);
            end else if (c_zero) begin
                // IEEE-754 Section 6.3: (+0)+(-0) = -0 only under RM_RDN
                fast_result = pack_zero((prod_sign_in == c_sign_in) ? prod_sign_in : (rm == RM_RDN), fmt);
            end else begin
                // 0 + finite_non_zero_C = exact (+/-opC), no rounding or flags
                fast_result = pack_fp_data(opC, c_sign_in, fmt);
            end
        end
    end

    // ========================================================================
    // STAGE 0 (IDLE): Pre-Normalize Subnormal Operands (opA, opB, opC)
    //   Guarantees MSB (bit 52) = 1 for all finite non-zero inputs so that:
    //     - prod = a_norm * b_norm has leading 1 at bit 105 or 104
    //     - c_norm has leading 1 at bit 52
    // ========================================================================
    logic [10:0] a_exp_eff, b_exp_eff, c_exp_eff;
    assign a_exp_eff = (opA.is_sub && opA.exp == 11'd0) ? (fmt ? 11'd1 : 11'd897) : opA.exp;
    assign b_exp_eff = (opB.is_sub && opB.exp == 11'd0) ? (fmt ? 11'd1 : 11'd897) : opB.exp;
    assign c_exp_eff = (opC.is_sub && opC.exp == 11'd0) ? (fmt ? 11'd1 : 11'd897) : opC.exp;

    logic [6:0] lzc_a_res, lzc_b_res, lzc_c_res;
    logic [5:0] lzc_a, lzc_b, lzc_c;

    assign lzc_a_res = lzc64({opA.frac, 11'd0});
    assign lzc_b_res = lzc64({opB.frac, 11'd0});
    assign lzc_c_res = lzc64({opC.frac, 11'd0});
    assign lzc_a     = opA.is_sub ? lzc_a_res[5:0] : 6'd0;
    assign lzc_b     = opB.is_sub ? lzc_b_res[5:0] : 6'd0;
    assign lzc_c     = opC.is_sub ? lzc_c_res[5:0] : 6'd0;

    logic [52:0]        a_norm_comb, b_norm_comb, c_norm_comb;
    logic signed [12:0] a_exp_comb,  b_exp_comb,  c_exp_comb;

    assign a_norm_comb = opA.frac << lzc_a;
    assign b_norm_comb = opB.frac << lzc_b;
    assign c_norm_comb = opC.frac << lzc_c;
    assign a_exp_comb  = $signed({2'b00, a_exp_eff}) - $signed({7'd0, lzc_a});
    assign b_exp_comb  = $signed({2'b00, b_exp_eff}) - $signed({7'd0, lzc_b});
    assign c_exp_comb  = $signed({2'b00, c_exp_eff}) - $signed({7'd0, lzc_c});

    // Registers latched on IDLE -> MUL
    logic [52:0]        a_norm_q, b_norm_q, c_norm_q;
    logic signed [12:0] a_exp_q,  b_exp_q,  c_exp_q;
    logic               prod_sign_q, c_sign_q, eff_sub_q;
    logic               use_c_q; // 1 for FMA with finite non-zero C; 0 for FMUL or C == 0
    logic               fmt_q;
    logic [2:0]         rm_q;

    // ========================================================================
    // STAGE 1 (MUL_PP): 9x <=18x18 Partial Products || 162-bit Alignment of C
    //   53 = 18 + 18 + 17: same 2,916 bit-products as 4x 27x27, ~30% shallower!
    // ========================================================================
    logic [35:0]        pp00_comb, pp01_comb, pp10_comb, pp11_comb;
    logic [34:0]        pp02_comb, pp20_comb, pp12_comb, pp21_comb;
    logic [33:0]        pp22_comb;
    logic signed [12:0] p_exp_comb;
    logic signed [12:0] exp_diff_comb;
    logic               c_dominant_comb;
    logic signed [12:0] anchor_exp_comb;
    logic [161:0]       c_vec_comb;

    assign pp00_comb     = a_norm_q[17:0]  * b_norm_q[17:0];
    assign pp01_comb     = a_norm_q[17:0]  * b_norm_q[35:18];
    assign pp10_comb     = a_norm_q[35:18] * b_norm_q[17:0];
    assign pp02_comb     = a_norm_q[17:0]  * b_norm_q[52:36];
    assign pp11_comb     = a_norm_q[35:18] * b_norm_q[35:18];
    assign pp20_comb     = a_norm_q[52:36] * b_norm_q[17:0];
    assign pp12_comb     = a_norm_q[35:18] * b_norm_q[52:36];
    assign pp21_comb     = a_norm_q[52:36] * b_norm_q[35:18];
    assign pp22_comb     = a_norm_q[52:36] * b_norm_q[52:36];
    assign p_exp_comb    = a_exp_q + b_exp_q - 13'sd1023;
    assign exp_diff_comb = p_exp_comb - c_exp_q;

    always_comb begin
        logic signed [12:0] shamt_s;
        logic [7:0]         shamt;
        logic [161:0]       c_ext;
        logic [161:0]       c_raw;
        logic [161:0]       c_mask;
        logic               c_sticky;

        c_dominant_comb = use_c_q && (exp_diff_comb <= -13'sd57);
        c_ext           = {c_norm_q, 109'd0};
        shamt_s         = exp_diff_comb + 13'sd56;
        shamt           = (shamt_s >= 13'sd161) ? 8'd161 : shamt_s[7:0];
        c_raw           = 162'd0;
        c_mask          = 162'd0;
        c_sticky        = 1'b0;

        if (!use_c_q) begin
            // FMUL or FMA with C == 0: pass product directly
            anchor_exp_comb = p_exp_comb + 13'sd56;
            c_vec_comb      = 162'd0;
        end else if (c_dominant_comb) begin
            // C >> P (c_exp - p_exp >= 57): P collapses cleanly into sticky bit 0
            anchor_exp_comb = c_exp_q;
            c_vec_comb      = c_ext;
        end else begin
            // Aligned on P's grid: bit 161 has weight 2^(p_exp + 56), P[105:0] at [106:1]
            anchor_exp_comb = p_exp_comb + 13'sd56;
            if (shamt >= 8'd161) begin
                c_vec_comb = 162'd1; // C != 0 shifted completely into sticky bit 0
            end else begin
                c_raw      = c_ext >> shamt;
                c_mask     = ~(162'h3_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF << shamt);
                c_sticky   = |(c_ext & c_mask);
                c_vec_comb = {c_raw[161:1], c_raw[0] | c_sticky};
            end
        end
    end

    // Registers latched on MUL_PP -> MUL_SUM
    logic [35:0]        pp00_q, pp01_q, pp10_q, pp11_q;
    logic [34:0]        pp02_q, pp20_q, pp12_q, pp21_q;
    logic [33:0]        pp22_q;
    logic               c_dominant_q;
    logic [161:0]       c_vec_q;
    logic signed [12:0] anchor_exp_q;

    // ========================================================================
    // STAGE 2 (MUL_SUM): 5-Row 3:2 CSA Tree + 88-bit Carry-Select -> p_vec_q
    // ========================================================================
    logic [87:0]  mul_row_a, mul_row_b, mul_row_c, mul_row_d, mul_row_e;
    logic [87:0]  csa1_s, csa1_c, csa2_s, csa2_c, csa3_s, csa3_c;
    logic [87:0]  mul_upper_88;
    logic [105:0] mul_prod_comb;
    logic [161:0] p_vec_comb;

    always_comb begin
        mul_row_a    = {pp22_q, pp11_q, pp00_q[35:18]};
        mul_row_b    = {17'd0,  pp12_q, pp01_q};
        mul_row_c    = {17'd0,  pp21_q, pp10_q};
        mul_row_d    = {35'd0,  pp02_q, 18'd0};
        mul_row_e    = {35'd0,  pp20_q, 18'd0};

        csa1_s       = mul_row_a ^ mul_row_b ^ mul_row_c;
        csa1_c       = {((mul_row_a[86:0] & mul_row_b[86:0]) | (mul_row_b[86:0] & mul_row_c[86:0]) | (mul_row_a[86:0] & mul_row_c[86:0])), 1'b0};
        csa2_s       = csa1_s ^ csa1_c ^ mul_row_d;
        csa2_c       = {((csa1_s[86:0] & csa1_c[86:0]) | (csa1_c[86:0] & mul_row_d[86:0]) | (csa1_s[86:0] & mul_row_d[86:0])), 1'b0};
        csa3_s       = csa2_s ^ csa2_c ^ mul_row_e;
        csa3_c       = {((csa2_s[86:0] & csa2_c[86:0]) | (csa2_c[86:0] & mul_row_e[86:0]) | (csa2_s[86:0] & mul_row_e[86:0])), 1'b0};

        mul_upper_88  = add88_cs(csa3_s, csa3_c);
        mul_prod_comb = {mul_upper_88, pp00_q[17:0]};
        p_vec_comb    = c_dominant_q ? 162'd1 : {55'd0, mul_prod_comb, 1'b0};
    end

    // Register latched on MUL_SUM -> ADD_LO
    logic [161:0] p_vec_q;

    // ========================================================================
    // STAGE 3 (ADD_LO) & STAGE 4 (ADD_HI): Split 163-bit Magnitude Add / Sub
    //   Each stage uses 5-segment carry-select (16/17-bit carry depth).
    // ========================================================================
    logic [81:0] add_pc_lo_comb, sub_cp_lo_comb;
    always_comb begin
        if (!eff_sub_q || !use_c_q) begin
            add_pc_lo_comb = add81_cs(p_vec_q[80:0], c_vec_q[80:0], 1'b0);
            sub_cp_lo_comb = 82'd0;
        end else begin
            add_pc_lo_comb = add81_cs(p_vec_q[80:0], ~c_vec_q[80:0], 1'b1);
            sub_cp_lo_comb = add81_cs(c_vec_q[80:0], ~p_vec_q[80:0], 1'b1);
        end
    end

    // Registers latched on ADD_LO -> ADD_HI
    logic [80:0] sum_pc_lo_q, sum_cp_lo_q;
    logic        add_c_lo_q,  sub_cp_c_lo_q;

    logic [162:0] sum_abs_comb;
    logic         res_sign_comb;
    logic [81:0]  add_pc_hi_comb, sub_cp_hi_comb;

    always_comb begin
        if (!eff_sub_q || !use_c_q) begin
            add_pc_hi_comb = add81_cs(p_vec_q[161:81], c_vec_q[161:81], add_c_lo_q);
            sub_cp_hi_comb = 82'd0;
            sum_abs_comb   = {add_pc_hi_comb, sum_pc_lo_q};
            res_sign_comb  = prod_sign_q;
        end else begin
            add_pc_hi_comb = add81_cs(p_vec_q[161:81], ~c_vec_q[161:81], add_c_lo_q);
            sub_cp_hi_comb = add81_cs(c_vec_q[161:81], ~p_vec_q[161:81], sub_cp_c_lo_q);
            if (add_pc_hi_comb[81]) begin
                sum_abs_comb  = {1'b0, add_pc_hi_comb[80:0], sum_pc_lo_q};
                res_sign_comb = prod_sign_q;
            end else begin
                sum_abs_comb  = {1'b0, sub_cp_hi_comb[80:0], sum_cp_lo_q};
                res_sign_comb = c_sign_q;
            end
        end
    end

    // Registers latched on ADD_HI -> LZC
    logic [162:0]       sum_abs_q;
    logic               res_sign_q;
    logic signed [12:0] top_exp_q;

    // ========================================================================
    // STAGE 5 (LZC): 163-bit Leading Zero Count
    // ========================================================================
    logic [191:0]       lzc_in_192;
    logic [6:0]         lzc_hi, lzc_mid, lzc_lo;
    logic               lzc_valid_comb;
    logic [7:0]         lzc_cnt_comb;
    logic signed [12:0] norm_exp_comb;

    assign lzc_in_192 = {sum_abs_q, 29'd0};
    assign lzc_hi     = lzc64(lzc_in_192[191:128]);
    assign lzc_mid    = lzc64(lzc_in_192[127:64]);
    assign lzc_lo     = lzc64(lzc_in_192[63:0]);

    always_comb begin
        lzc_valid_comb = lzc_hi[6] | lzc_mid[6] | lzc_lo[6];
        if      (lzc_hi[6])  lzc_cnt_comb = {2'd0, lzc_hi[5:0]};
        else if (lzc_mid[6]) lzc_cnt_comb = 8'd64  + {2'd0, lzc_mid[5:0]};
        else                 lzc_cnt_comb = 8'd128 + {2'd0, lzc_lo[5:0]};
    end

    assign norm_exp_comb = top_exp_q - $signed({5'd0, lzc_cnt_comb});

    // Registers latched on LZC -> SHIFT
    logic [7:0]         lzc_cnt_q;
    logic signed [12:0] norm_exp_q;
    logic               norm_zero_q;

    // ========================================================================
    // STAGE 6 (SHIFT): 163-bit Left Normalization Shift & 108-bit Sticky OR
    // ========================================================================
    logic [162:0] norm_sig_comb;
    assign norm_sig_comb = sum_abs_q << lzc_cnt_q;

    // Registers latched on SHIFT -> SUBNORM
    logic [54:0] norm_top_q;    // norm_sig[162:108] = 53-bit sig + G + R
    logic        norm_sticky_q; // |norm_sig[107:0]

    // ========================================================================
    // STAGE 7 (SUBNORM): Gradual Underflow Right-Shift & Sticky Computation
    // ========================================================================
    logic signed [12:0] min_norm_exp;
    logic               subnormal_path;
    logic signed [12:0] sub_rshift_s;
    logic [52:0]        sub_frac_comb;
    logic               sub_g_comb, sub_r_comb, sub_s_comb;
    logic signed [12:0] sub_exp_comb;

    assign min_norm_exp   = fmt_q ? 13'sd1 : 13'sd897;
    assign subnormal_path = !norm_zero_q && (norm_exp_q < min_norm_exp);
    assign sub_rshift_s   = min_norm_exp - norm_exp_q;

    always_comb begin
        logic [55:0] sub_in;
        logic [55:0] sub_shifted;
        logic [55:0] sub_mask;
        logic        sub_sticky_out;

        sub_in         = {norm_top_q, norm_sticky_q};
        sub_shifted    = 56'd0;
        sub_mask       = 56'd0;
        sub_sticky_out = 1'b0;

        if (subnormal_path) begin
            sub_exp_comb = min_norm_exp;
            if (sub_rshift_s >= 13'sd56) begin
                sub_frac_comb = 53'd0;
                sub_g_comb    = 1'b0;
                sub_r_comb    = 1'b0;
                sub_s_comb    = 1'b1; // Guaranteed non-zero magnitude
            end else begin
                sub_shifted    = sub_in >> sub_rshift_s[5:0];
                sub_mask       = ~(56'hFF_FFFF_FFFF_FFFF << sub_rshift_s[5:0]);
                sub_sticky_out = |(sub_in & sub_mask);
                sub_frac_comb  = sub_shifted[55:3];
                sub_g_comb     = sub_shifted[2];
                sub_r_comb     = sub_shifted[1];
                sub_s_comb     = sub_shifted[0] | sub_sticky_out;
            end
        end else begin
            sub_exp_comb  = norm_exp_q;
            sub_frac_comb = norm_top_q[54:2];
            sub_g_comb    = norm_top_q[1];
            sub_r_comb    = norm_top_q[0];
            sub_s_comb    = norm_sticky_q;
        end
    end

    // Registers latched on SUBNORM -> ROUND
    logic [52:0]        round_frac_q;
    logic               round_g_q, round_r_q, round_s_q;
    logic signed [12:0] round_exp_q;
    logic               round_subnorm_q;

    // ========================================================================
    // STAGE 8 (ROUND): IEEE-754 Rounding (Single & Double) & Pack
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
            prod_sign_q    <= 1'b0;
            c_sign_q       <= 1'b0;
            eff_sub_q      <= 1'b0;
            use_c_q        <= 1'b0;
            fmt_q          <= 1'b0;
            rm_q           <= 3'd0;
        end else begin
            state <= next_state;

            case (state)
                IDLE: begin
                    fsm_done_reg <= 1'b0;
                    flags_reg    <= 5'd0;

                    if (start && !is_fast_op) begin
                        prod_sign_q <= prod_sign_in;
                        c_sign_q    <= c_sign_in;
                        eff_sub_q   <= eff_sub_in;
                        use_c_q     <= is_fma && !c_zero;
                        fmt_q       <= fmt;
                        rm_q        <= rm;
                    end
                end

                MUL_PP, MUL_SUM, ADD_LO, ADD_HI, LZC, SHIFT, SUBNORM: begin
                    fsm_done_reg <= 1'b0;
                end

                ROUND: begin
                    fsm_done_reg <= 1'b1;
                    if (norm_zero_q) begin
                        // Exact cancellation to zero (IEEE-754 Section 6.3 sign rule)
                        fsm_result_reg <= pack_zero(rm_q == RM_RDN, fmt_q);
                        flags_reg      <= 5'b00000;
                    end else if (round_subnorm_q) begin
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

    // Wide Internal Datapath Registers (no async reset to minimize reset fanout & area)
    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                if (start && !is_fast_op) begin
                    a_norm_q <= a_norm_comb;
                    b_norm_q <= b_norm_comb;
                    c_norm_q <= c_norm_comb;
                    a_exp_q  <= a_exp_comb;
                    b_exp_q  <= b_exp_comb;
                    c_exp_q  <= c_exp_comb;
                end
            end

            MUL_PP: begin
                pp00_q       <= pp00_comb;
                pp01_q       <= pp01_comb;
                pp10_q       <= pp10_comb;
                pp02_q       <= pp02_comb;
                pp11_q       <= pp11_comb;
                pp20_q       <= pp20_comb;
                pp12_q       <= pp12_comb;
                pp21_q       <= pp21_comb;
                pp22_q       <= pp22_comb;
                c_dominant_q <= c_dominant_comb;
                c_vec_q      <= c_vec_comb;
                anchor_exp_q <= anchor_exp_comb;
            end

            MUL_SUM: begin
                p_vec_q <= p_vec_comb;
            end

            ADD_LO: begin
                sum_pc_lo_q   <= add_pc_lo_comb[80:0];
                add_c_lo_q    <= add_pc_lo_comb[81];
                sum_cp_lo_q   <= sub_cp_lo_comb[80:0];
                sub_cp_c_lo_q <= sub_cp_lo_comb[81];
            end

            ADD_HI: begin
                sum_abs_q  <= sum_abs_comb;
                res_sign_q <= res_sign_comb;
                top_exp_q  <= anchor_exp_q + 13'sd1;
            end

            LZC: begin
                lzc_cnt_q   <= lzc_cnt_comb;
                norm_exp_q  <= norm_exp_comb;
                norm_zero_q <= !lzc_valid_comb;
            end

            SHIFT: begin
                norm_top_q    <= norm_sig_comb[162:108];
                norm_sticky_q <= |norm_sig_comb[107:0];
            end

            SUBNORM: begin
                round_frac_q    <= sub_frac_comb;
                round_g_q       <= sub_g_comb;
                round_r_q       <= sub_r_comb;
                round_s_q       <= sub_s_comb;
                round_exp_q     <= sub_exp_comb;
                round_subnorm_q <= subnormal_path;
            end

            default: ;
        endcase
    end

    // FSM Next-State Logic
    always_comb begin
        next_state = state;
        case (state)
            IDLE:    if (start && !is_fast_op) next_state = MUL_PP;
            MUL_PP:  next_state = MUL_SUM;
            MUL_SUM: next_state = ADD_LO;
            ADD_LO:  next_state = ADD_HI;
            ADD_HI:  next_state = LZC;
            LZC:     next_state = SHIFT;
            SHIFT:   next_state = SUBNORM;
            SUBNORM: next_state = ROUND;
            ROUND:   next_state = IDLE;
            default: next_state = IDLE;
        endcase
    end

    // Unused-signal sink for Verilator -Wall cleanliness
    logic _unused_fma;
    assign _unused_fma = &{1'b0, lzc_a_res[6], lzc_b_res[6], lzc_c_res[6],
                           sub_cp_hi_comb[81],
                           round_exp_out[12:11], round_exp_s[10:8], sub_rshift_s[12:6]};

    // Output Routing
    assign result = fast_path_active ? fast_result : fsm_result_reg;
    assign done   = fast_path_active ? 1'b1        : fsm_done_reg;
    assign fflags = fast_path_active ? fast_fflags : flags_reg;

endmodule
