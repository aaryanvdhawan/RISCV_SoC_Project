`timescale 1ns/1ps
// ============================================================================
// MAIN MODULE: ACU Core (RV32F / RV32D — Full IEEE-754 Single & Double Support)
// ============================================================================
module ACU_Core
    import fp_pkg::*;
(
    input  logic        clk, reset, start, fmt,
    input  fp_data_t    opA, opB,
    input  logic [31:0] raw_a_lo,  // Raw lower 32 bits of rs1 for FMV.X.W (bypasses NaN-box check)
    input  logic [31:0] rs1_int,   // 32-bit integer operand (RV32)
    input  logic [4:0]  FPUCtrl,
    input  logic [2:0]  Funct3,
    input  logic [2:0]  rm,        // Resolved IEEE-754 rounding mode
    input  logic        rs2_subop, // rs2[0]: 0=signed/S-src, 1=unsigned/D-src
    output logic [63:0] result,
    output logic [4:0]  fflags,    // NV, DZ, OF, UF, NX
    output logic        done
);

    // --- Helper: Pack an already-valid unpacked fp_data_t to Single (NaN-boxed) or Double ---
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

    // --- Helper: Pack Canonical Quiet NaN / Infinity / Zero / Max Finite ---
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

    // --- Operation Decode ---
    logic is_add_sub, is_sgnj, is_min_max, is_compare;
    logic is_cvt_sd, is_cvt_i2f, is_cvt_f2i, is_mv_f2i_class, is_mv_i2f;

    assign is_add_sub      = (FPUCtrl == FPU_FADD || FPUCtrl == FPU_FSUB);
    assign is_sgnj         = (FPUCtrl == FPU_FSGNJ);
    assign is_min_max      = (FPUCtrl == FPU_FMINMAX);
    assign is_cvt_sd       = (FPUCtrl == FPU_FCVT_SD);   // FCVT.S.D (fmt=0, rs2_subop=1) / FCVT.D.S (fmt=1, rs2_subop=0)
    assign is_compare      = (FPUCtrl == FPU_FCMP);
    assign is_cvt_i2f      = (FPUCtrl == FPU_FCVT_I2F);  // FCVT.S/D.W(U)
    assign is_cvt_f2i      = (FPUCtrl == FPU_FCVT_F2I);  // FCVT.W(U).S/D
    assign is_mv_f2i_class = (FPUCtrl == FPU_FMV_CLASS); // FMV.X.W (Funct3=000) or FCLASS (Funct3=001)
    assign is_mv_i2f       = (FPUCtrl == FPU_FMV_I2F);   // FMV.W.X (Funct3=000)

    // --- 6-State Execution FSM (IDLE -> ALIGN -> EXEC -> LZC -> SHIFT -> ROUND -> IDLE) ---
    // Separates exponent diff (IDLE) from 56b align right-shift (ALIGN), LZC_64 from
    // 64b barrel left-shift (SHIFT), and isolates FPU_Rounding_Unit in ROUND.
    typedef enum logic [2:0] {IDLE, ALIGN, EXEC, LZC, SHIFT, ROUND} state_t;
    state_t state, next_state;

    logic [63:0] fsm_result_reg;
    logic [4:0]  flags_reg;
    logic        fsm_done_reg;

    // --- Pre-Decoded Operand Classification (Reused from fp_data_t) ---
    logic a_is_nan, b_is_nan, a_is_snan, b_is_snan;
    logic a_is_inf, b_is_inf, a_is_zero, b_is_zero, a_is_sub, b_is_sub;
    logic both_zero;

    assign a_is_nan  = opA.is_nan;
    assign b_is_nan  = opB.is_nan;
    assign a_is_snan = opA.is_snan;
    assign b_is_snan = opB.is_snan;
    assign a_is_inf  = opA.is_inf;
    assign b_is_inf  = opB.is_inf;
    assign a_is_zero = opA.is_zero;
    assign b_is_zero = opB.is_zero;
    assign a_is_sub  = opA.is_sub;
    assign b_is_sub  = opB.is_sub;
    assign both_zero = a_is_zero && b_is_zero;

    // Normalize subnormal exponent handling across both fp_pkg::unpack_fp and raw (exp=0) inputs
    logic        src_a_is_double;
    logic [10:0] a_exp_eff, b_exp_eff;
    assign src_a_is_double = is_cvt_sd ? rs2_subop : fmt;
    assign a_exp_eff = (a_is_sub && opA.exp == 11'd0) ? (src_a_is_double ? 11'd1 : 11'd897) : opA.exp;
    assign b_exp_eff = (b_is_sub && opB.exp == 11'd0) ? (fmt             ? 11'd1 : 11'd897) : opB.exp;

    logic b_eff_sign_addsub, eff_sub_addsub;
    logic addsub_special_case, addsub_early_done;
    logic is_fast_op, fast_path_active;

    assign b_eff_sign_addsub   = (FPUCtrl == FPU_FSUB) ? ~opB.sign : opB.sign;
    assign eff_sub_addsub      = opA.sign ^ b_eff_sign_addsub;
    assign addsub_special_case = a_is_nan || b_is_nan || a_is_inf || b_is_inf;
    assign addsub_early_done   = is_add_sub && addsub_special_case;
    assign is_fast_op          = is_sgnj || is_mv_f2i_class || is_mv_i2f || addsub_early_done;
    assign fast_path_active    = (state == IDLE) && start && is_fast_op;

    // --- Shared Hardware: Single Consolidated Floating-Point Comparator ---
    // Parallel 11-bit exponent + 53-bit fraction compare (operand-isolated when idle).
    logic        acu_active;
    logic [10:0] a_exp_cmp, b_exp_cmp;
    logic [52:0] a_frac_cmp, b_frac_cmp;
    logic        exp_lt_cmp, exp_eq_cmp, frac_lt_cmp, frac_eq_cmp;
    logic        a_mag_lt_b, a_mag_eq_b, a_mag_gt_b;
    logic        a_eq_b, a_lt_b;

    assign acu_active  = start || (state != IDLE);
    assign a_exp_cmp   = acu_active ? a_exp_eff : 11'd0;
    assign b_exp_cmp   = acu_active ? b_exp_eff : 11'd0;
    assign a_frac_cmp  = acu_active ? opA.frac  : 53'd0;
    assign b_frac_cmp  = acu_active ? opB.frac  : 53'd0;
    assign exp_lt_cmp  = (a_exp_cmp  <  b_exp_cmp);
    assign exp_eq_cmp  = (a_exp_cmp  == b_exp_cmp);
    assign frac_lt_cmp = (a_frac_cmp <  b_frac_cmp);
    assign frac_eq_cmp = (a_frac_cmp == b_frac_cmp);
    assign a_mag_lt_b  = exp_lt_cmp || (exp_eq_cmp && frac_lt_cmp);
    assign a_mag_eq_b  = exp_eq_cmp && frac_eq_cmp;
    assign a_mag_gt_b  = !a_mag_lt_b && !a_mag_eq_b;

    always_comb begin
        a_eq_b = both_zero || ((opA.sign == opB.sign) && a_mag_eq_b);
        if (opA.sign != opB.sign)
            a_lt_b = opA.sign && !both_zero;
        else if (opA.sign)
            a_lt_b = a_mag_gt_b;
        else
            a_lt_b = a_mag_lt_b;
    end

    // --- Datapath Registers (FADD/FSUB Alignment & Mantissa Add/Sub) ---
    logic [10:0] algn_exp;
    logic        algn_sign;
    logic        algn_zero_sign;
    logic        algn_eff_sub;
    logic        algn_exp_eq_q;
    logic        algn_shift_ge56_q;
    logic [5:0]  algn_shift_amt_q;
    logic [52:0] algn_big_frac_q, algn_small_frac_q;
    logic [55:0] algn_frac_big, algn_frac_small; // 53-bit significand + G, R, S
    logic [56:0] exec_frac_res;                  // Carry + 53-bit significand + G, R, S

    // --- Stage 0 (IDLE): Exponent Difference & Swap Decode (No Barrel Shift in IDLE) ---
    logic signed [11:0] exp_diff_ab;
    logic               exp_a_lt_b;
    logic               exp_eq;
    logic [10:0]        exp_diff_abs;
    logic               align_shift_ge56;
    logic [5:0]         align_shift_amt;
    logic               swap_ab;
    logic [10:0]        align_big_exp;
    logic               align_res_sign;
    logic [52:0]        align_big_frac_comb;
    logic [52:0]        align_small_frac_comb;

    always_comb begin
        exp_diff_ab      = $signed({1'b0, a_exp_eff}) - $signed({1'b0, b_exp_eff});
        exp_a_lt_b       = exp_diff_ab[11];
        exp_eq           = (a_exp_eff == b_exp_eff);
        exp_diff_abs     = exp_a_lt_b ? (b_exp_eff - a_exp_eff) : exp_diff_ab[10:0];
        align_shift_ge56 = (exp_diff_abs >= 11'd56);
        align_shift_amt  = align_shift_ge56 ? 6'd56 : exp_diff_abs[5:0];

        swap_ab        = a_mag_lt_b;
        align_big_exp  = exp_a_lt_b ? b_exp_eff : a_exp_eff;
        align_res_sign = swap_ab ? b_eff_sign_addsub : opA.sign;

        if (exp_eq) begin
            align_big_frac_comb   = swap_ab ? opB.frac : opA.frac;
            align_small_frac_comb = swap_ab ? opA.frac : opB.frac;
        end else begin
            align_big_frac_comb   = exp_a_lt_b ? opB.frac : opA.frac;
            align_small_frac_comb = exp_a_lt_b ? opA.frac : opB.frac;
        end
    end

    // --- Stage 1 (ALIGN): 56-bit Barrel Right-Shifter & Sticky on Registered Inputs ---
    logic [55:0] align_shift_ext;
    logic [55:0] align_shifted_raw;
    logic [55:0] align_sticky_mask;
    logic        align_sticky_out;
    logic [55:0] align_small_aligned;

    always_comb begin
        align_shift_ext = {algn_small_frac_q, 3'b000};
        if (algn_exp_eq_q) begin
            align_shifted_raw   = align_shift_ext;
            align_sticky_mask   = 56'd0;
            align_sticky_out    = 1'b0;
            align_small_aligned = align_shift_ext;
        end else if (algn_shift_ge56_q) begin
            align_shifted_raw   = 56'd0;
            align_sticky_mask   = 56'hFF_FFFF_FFFF_FFFF;
            align_sticky_out    = |algn_small_frac_q;
            align_small_aligned = {55'd0, align_sticky_out};
        end else begin
            align_shifted_raw   = align_shift_ext >> algn_shift_amt_q;
            align_sticky_mask   = ~(56'hFF_FFFF_FFFF_FFFF << algn_shift_amt_q);
            align_sticky_out    = |(align_shift_ext & align_sticky_mask);
            align_small_aligned = {align_shifted_raw[55:1], align_shifted_raw[0] | align_sticky_out};
        end
    end

    // --- FCVT.I2F Pre-Processing (Shares LZC_64, shifted_frac, and FPU_Rounding_Unit in IDLE) ---
    logic        i2f_sign;
    logic [31:0] i2f_abs;
    assign i2f_sign = (!rs2_subop) && rs1_int[31]; // rs2_subop: 0=signed (.W), 1=unsigned (.WU)
    assign i2f_abs  = i2f_sign ? (~rs1_int + 32'd1) : rs1_int;

    // --- FCVT.S.D Pre-Processing (Double -> Single subnormal right-shift, shares FPU_Rounding_Unit in IDLE) ---
    logic        cvt_s_d_is_sub;
    logic [10:0] cvt_s_d_shift_full;
    logic [52:0] cvt_s_d_frac_in;
    logic        cvt_s_d_sticky;
    logic [11:0] cvt_s_d_exp_in;

    always_comb begin
        cvt_s_d_is_sub     = (a_exp_eff < 11'd897);
        cvt_s_d_shift_full = 11'd897 - a_exp_eff;
        cvt_s_d_frac_in    = opA.frac;
        cvt_s_d_sticky     = 1'b0;
        cvt_s_d_exp_in     = {1'b0, a_exp_eff};

        if (cvt_s_d_is_sub) begin
            cvt_s_d_exp_in = 12'd897;
            if (cvt_s_d_shift_full >= 11'd26) begin
                cvt_s_d_frac_in = 53'd0;
                cvt_s_d_sticky  = !a_is_zero;
            end else begin
                cvt_s_d_frac_in = opA.frac >> cvt_s_d_shift_full[4:0];
                cvt_s_d_sticky  = |(opA.frac & ~(53'h1F_FFFF_FFFF_FFFF << cvt_s_d_shift_full[4:0]));
            end
        end
    end

    // --- FCVT.F2I Stage 0 (IDLE: Exp Unbias & Special-Case Detect) & Stage 1 (ALIGN: 85b Shift) ---
    logic signed [11:0] f2i_exp_unbias;
    logic               f2i_special;
    logic [31:0]        f2i_special_res;
    logic               f2i_special_nv;

    always_comb begin
        f2i_exp_unbias  = $signed({1'b0, a_exp_eff}) - 12'sd1023;
        f2i_special     = 1'b0;
        f2i_special_res = 32'd0;
        f2i_special_nv  = 1'b0;

        if (a_is_nan) begin
            f2i_special     = 1'b1;
            f2i_special_res = rs2_subop ? 32'hFFFF_FFFF : 32'h7FFF_FFFF;
            f2i_special_nv  = 1'b1;
        end else if (a_is_inf) begin
            f2i_special     = 1'b1;
            f2i_special_res = rs2_subop ? (opA.sign ? 32'h0000_0000 : 32'hFFFF_FFFF)
                                        : (opA.sign ? 32'h8000_0000 : 32'h7FFF_FFFF);
            f2i_special_nv  = 1'b1;
        end else if (a_is_zero) begin
            f2i_special     = 1'b1;
            f2i_special_res = 32'd0;
            f2i_special_nv  = 1'b0;
        end else if (f2i_exp_unbias >= 12'sd33) begin
            // Guaranteed out-of-range for both signed and unsigned 32-bit integers
            f2i_special     = 1'b1;
            f2i_special_res = rs2_subop ? (opA.sign ? 32'h0000_0000 : 32'hFFFF_FFFF)
                                        : (opA.sign ? 32'h8000_0000 : 32'h7FFF_FFFF);
            f2i_special_nv  = 1'b1;
        end
    end

    // Pipeline Registers Feeding ALIGN Stage for FCVT.F2I
    logic               align_is_f2i_q;
    logic signed [11:0] f2i_exp_unbias_q;
    logic [52:0]        f2i_frac_q;
    logic [31:0]        f2i_special_res_q;

    // FCVT.F2I Stage 1 Combinational (ALIGN: 85-bit Barrel Left-Shift & 51-bit Sticky OR)
    logic [84:0] f2i_shifted;
    logic [32:0] f2i_int_mag;
    logic        f2i_g, f2i_rs;

    always_comb begin
        f2i_shifted = 85'd0;
        f2i_int_mag = 33'd0;
        f2i_g       = 1'b0;
        f2i_rs      = 1'b0;

        if (f2i_exp_unbias_q < -12'sd1) begin
            f2i_int_mag = 33'd0;
            f2i_g       = 1'b0;
            f2i_rs      = 1'b1; // Non-zero finite value < 0.5
        end else if (f2i_exp_unbias_q == -12'sd1) begin
            f2i_int_mag = 33'd0;
            f2i_g       = f2i_frac_q[52];
            f2i_rs      = |f2i_frac_q[51:0];
        end else begin
            // 0 <= f2i_exp_unbias_q <= 32
            f2i_shifted = {32'd0, f2i_frac_q} << f2i_exp_unbias_q[5:0];
            f2i_int_mag = f2i_shifted[84:52];
            f2i_g       = f2i_shifted[51];
            f2i_rs      = |f2i_shifted[50:0];
        end
    end

    // --- EXEC Stage: 4-Segment Carry-Select 57-bit Adder/Subtractor ---
    // Cuts 57-bit carry chain into four 14/15-bit segments for 100+ MHz TT (0 extra cycles).
    logic [56:0] exec_a_57, exec_b_57, exec_b_eff;
    logic        exec_c0, exec_c1_0, exec_c1_1, exec_c1, exec_c2_0, exec_c2_1, exec_c2;
    logic [14:0] exec_s0;
    logic [13:0] exec_s1_0, exec_s1_1, exec_s1;
    logic [13:0] exec_s2_0, exec_s2_1, exec_s2;
    logic [13:0] exec_s3_0, exec_s3_1, exec_s3;
    logic [56:0] exec_frac_next;
    logic [10:0] exp_above_min_q;

    always_comb begin
        exec_a_57  = {1'b0, algn_frac_big};
        exec_b_57  = {1'b0, algn_frac_small};
        exec_b_eff = algn_eff_sub ? ~exec_b_57 : exec_b_57;

        {exec_c0,   exec_s0}   = {1'b0, exec_a_57[14:0]}  + {1'b0, exec_b_eff[14:0]}  + {15'd0, algn_eff_sub};
        {exec_c1_0, exec_s1_0} = {1'b0, exec_a_57[28:15]} + {1'b0, exec_b_eff[28:15]};
        {exec_c1_1, exec_s1_1} = {1'b0, exec_a_57[28:15]} + {1'b0, exec_b_eff[28:15]} + 15'd1;
        exec_c1                = exec_c0 ? exec_c1_1 : exec_c1_0;
        exec_s1                = exec_c0 ? exec_s1_1 : exec_s1_0;
        {exec_c2_0, exec_s2_0} = {1'b0, exec_a_57[42:29]} + {1'b0, exec_b_eff[42:29]};
        {exec_c2_1, exec_s2_1} = {1'b0, exec_a_57[42:29]} + {1'b0, exec_b_eff[42:29]} + 15'd1;
        exec_c2                = exec_c1 ? exec_c2_1 : exec_c2_0;
        exec_s2                = exec_c1 ? exec_s2_1 : exec_s2_0;
        exec_s3_0              = exec_a_57[56:43] + exec_b_eff[56:43];
        exec_s3_1              = exec_a_57[56:43] + exec_b_eff[56:43] + 14'd1;
        exec_s3                = exec_c2 ? exec_s3_1 : exec_s3_0;
        exec_frac_next         = {exec_s3, exec_s2, exec_s1, exec_s0};
    end

    // --- Shared LZC Unit (IDLE for FCVT.I2F/FCVT.D.S subnormal, LZC for FADD/FSUB) ---
    // Separated from 64-bit barrel left-shifter (SHIFT) by pipeline registers.
    logic        lzc_sel_i2f;
    logic        lzc_sel_cvt_ds;
    logic [63:0] lzc_in;
    logic [5:0]  lzc_count;
    logic        lzc_valid;
    logic [10:0] exp_bias_offset;
    logic        subnormal_path;
    logic [5:0]  norm_shift_amt;

    assign lzc_sel_i2f    = (state == IDLE) && is_cvt_i2f;
    assign lzc_sel_cvt_ds = (state == IDLE) && is_cvt_sd && fmt; // FCVT.D.S (subnormal normalization)

    always_comb begin
        if (lzc_sel_i2f)
            lzc_in = {i2f_abs, 32'b0};
        else if (lzc_sel_cvt_ds)
            lzc_in = {opA.frac, 11'b0};
        else
            lzc_in = {exec_frac_res, 7'b0};
    end

    LZC_64 norm_lzc (
        .in(lzc_in),
        .cnt(lzc_count),
        .valid(lzc_valid)
    );

    // Clamp left shift at pre-registered exp_above_min_q (computed in EXEC)
    assign exp_bias_offset = fmt ? 11'd0 : 11'd896;
    assign subnormal_path  = (state == LZC) && ({5'b0, lzc_count} > exp_above_min_q);
    assign norm_shift_amt  = subnormal_path ? exp_above_min_q[5:0] : lzc_count;

    // --- Pipeline Registers Feeding SHIFT Stage (Breaks LZC_64 -> 64b Barrel Shift) ---
    logic [1:0]  shift_op_q;        // 0=FADD/FSUB, 1=FCVT.I2F, 2=FCVT.D.S subnormal
    logic [63:0] shift_in_q;
    logic [5:0]  shift_amt_q;
    logic [5:0]  shift_lzc_cnt_q;
    logic        shift_lzc_valid_q;
    logic        shift_subnorm_q;
    logic        shift_sign_q;
    logic        shift_fmt_q;
    logic [2:0]  shift_rm_q;
    logic [63:0] shifted_frac;

    assign shifted_frac = shift_in_q << shift_amt_q;

    // --- Pipeline Registers Feeding ROUND Stage (Isolates FPU_Rounding_Unit & F2I Round) ---
    logic        round_is_f2i_q;
    logic        round_fmt_q;
    logic        round_sign_q;
    logic [2:0]  round_rm_q;
    logic [11:0] round_exp_q;
    logic [52:0] round_frac_q;
    logic        round_g_q, round_r_q, round_s_q;
    logic        round_subnorm_q;
    logic        round_zero_q;
    logic        round_zero_sign_q;
    // FCVT.F2I Stage 2 Pipeline Registers
    logic        f2i_unsigned_q;
    logic        f2i_special_q;
    logic        f2i_special_nv_q;
    logic [32:0] f2i_int_mag_q;
    logic        f2i_g_q, f2i_rs_q;

    // --- FCVT.F2I Stage 2 Combinational Datapath (ROUND: Round, Range Check, 2's Comp) ---
    logic        f2i_inexact, f2i_round_up;
    logic [33:0] f2i_mag_rounded;
    logic [31:0] f2i_out_u32;
    logic        f2i_nv, f2i_nx;

    always_comb begin
        f2i_inexact     = f2i_g_q | f2i_rs_q;
        f2i_round_up    = 1'b0;
        f2i_mag_rounded = 34'd0;
        f2i_out_u32     = 32'd0;
        f2i_nv          = 1'b0;
        f2i_nx          = 1'b0;

        if (f2i_special_q) begin
            f2i_out_u32 = f2i_int_mag_q[31:0];
            f2i_nv      = f2i_special_nv_q;
        end else begin
            case (round_rm_q)
                RM_RNE:  f2i_round_up = f2i_g_q & (f2i_rs_q | f2i_int_mag_q[0]);
                RM_RTZ:  f2i_round_up = 1'b0;
                RM_RDN:  f2i_round_up = round_sign_q & f2i_inexact;
                RM_RUP:  f2i_round_up = (~round_sign_q) & f2i_inexact;
                RM_RMM:  f2i_round_up = f2i_g_q;
                default: f2i_round_up = 1'b0;
            endcase

            f2i_mag_rounded = {1'b0, f2i_int_mag_q} + {33'd0, f2i_round_up};

            // Range check AFTER rounding (per RISC-V ISA specification)
            if (f2i_unsigned_q) begin
                // Unsigned 32-bit (FCVT.WU.S/D)
                if (round_sign_q && (f2i_mag_rounded != 34'd0)) begin
                    f2i_out_u32 = 32'h0000_0000;
                    f2i_nv      = 1'b1;
                end else if (f2i_mag_rounded > 34'h0_FFFF_FFFF) begin
                    f2i_out_u32 = 32'hFFFF_FFFF;
                    f2i_nv      = 1'b1;
                end else begin
                    f2i_out_u32 = f2i_mag_rounded[31:0];
                    f2i_nx      = f2i_inexact;
                end
            end else begin
                // Signed 32-bit (FCVT.W.S/D)
                if (!round_sign_q) begin
                    if (f2i_mag_rounded > 34'h0_7FFF_FFFF) begin
                        f2i_out_u32 = 32'h7FFF_FFFF;
                        f2i_nv      = 1'b1;
                    end else begin
                        f2i_out_u32 = f2i_mag_rounded[31:0];
                        f2i_nx      = f2i_inexact;
                    end
                end else begin
                    if (f2i_mag_rounded > 34'h0_8000_0000) begin
                        f2i_out_u32 = 32'h8000_0000;
                        f2i_nv      = 1'b1;
                    end else begin
                        f2i_out_u32 = ~f2i_mag_rounded[31:0] + 32'd1;
                        f2i_nx      = f2i_inexact;
                    end
                end
            end
        end
    end

    // --- Shared Rounding Unit (Driven Exclusively by Registered round_*_q Inputs) ---
    logic [11:0] round_exp_out;
    logic [52:0] round_frac_out;
    logic        round_nx;
    logic        round_ovf_to_inf;

    FPU_Rounding_Unit round_unit (
        .fmt(round_fmt_q),
        .sign(round_sign_q),
        .rm(round_rm_q),
        .exp_in(round_exp_q),
        .frac_in(round_frac_q),
        .guard(round_g_q),
        .round(round_r_q),
        .sticky(round_s_q),
        .exp_out(round_exp_out),
        .frac_out(round_frac_out),
        .inexact_flag(round_nx)
    );

    // IEEE-754 overflow destination: +/-Inf vs +/-MAX_FINITE depending on rounding mode & sign
    assign round_ovf_to_inf = (round_rm_q == RM_RNE) || (round_rm_q == RM_RMM) ||
                              ((round_rm_q == RM_RDN) &&  round_sign_q) ||
                              ((round_rm_q == RM_RUP) && !round_sign_q);

    // Re-biased Single exponent for normal rounded results
    logic [10:0] round_exp_s;
    assign round_exp_s = round_exp_out[10:0] - 11'd896;

    // ========================================================================
    // FAST PATH (1 Cycle - Combinational)
    //   FSGNJ*, FMV.X.W/FCLASS, FMV.W.X, and FADD/FSUB NaN/Inf special cases
    // ========================================================================
    logic [63:0] fast_result;
    logic [4:0]  fast_fflags;

    always_comb begin
        fast_result = 64'b0;
        fast_fflags = 5'b00000;

        if (is_sgnj) begin
            case (Funct3)
                3'b000:  fast_result = pack_fp_data(opA, opB.sign,             fmt);
                3'b001:  fast_result = pack_fp_data(opA, ~opB.sign,            fmt);
                3'b010:  fast_result = pack_fp_data(opA, opA.sign ^ opB.sign,  fmt);
                default: fast_result = 64'b0;
            endcase
        end else if (is_mv_f2i_class) begin
            if (Funct3 == 3'b000) begin // FMV.X.W: raw lower 32 bits, sign-extended (bypasses NaN-boxing)
                fast_result = {{32{raw_a_lo[31]}}, raw_a_lo};
            end else if (Funct3 == 3'b001) begin // FCLASS.S / FCLASS.D
                if (a_is_nan)       fast_result = a_is_snan ? 64'h100 : 64'h200; // sNaN (bit 8) : qNaN (bit 9)
                else if (a_is_inf)  fast_result = opA.sign  ? 64'h001 : 64'h080; // -inf (bit 0) : +inf (bit 7)
                else if (a_is_zero) fast_result = opA.sign  ? 64'h008 : 64'h010; // -0   (bit 3) : +0   (bit 4)
                else if (a_is_sub)  fast_result = opA.sign  ? 64'h004 : 64'h020; // -sub (bit 2) : +sub (bit 5)
                else                fast_result = opA.sign  ? 64'h002 : 64'h040; // -norm(bit 1) : +norm(bit 6)
            end
        end else if (is_mv_i2f) begin // FMV.W.X (NaN-boxed Single)
            fast_result = {32'hFFFFFFFF, rs1_int[31:0]};
        end else if (addsub_early_done) begin
            if (a_is_nan || b_is_nan) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = a_is_snan || b_is_snan; // NV on sNaN only
            end else if (a_is_inf && b_is_inf && eff_sub_addsub) begin
                fast_result    = canonical_qnan(fmt);
                fast_fflags[4] = 1'b1;                   // NV on Inf - Inf
            end else if (a_is_inf) begin
                fast_result = pack_inf(opA.sign, fmt);
            end else begin
                fast_result = pack_inf(b_eff_sign_addsub, fmt);
            end
        end
    end

    // Registered 1-Edge Path (2c inclusive) for FMIN/FMAX and FEQ/FLT/FLE
    // Breaks the 64-bit comparator -> FPU active_res cross-module critical path.
    logic [63:0] cmp_minmax_res;
    logic [4:0]  cmp_minmax_flags;

    always_comb begin
        cmp_minmax_res   = 64'b0;
        cmp_minmax_flags = 5'b00000;

        if (is_min_max) begin
            cmp_minmax_flags[4] = a_is_snan || b_is_snan; // NV on sNaN
            if (a_is_nan && b_is_nan) begin
                cmp_minmax_res = canonical_qnan(fmt);
            end else if (a_is_nan) begin
                cmp_minmax_res = pack_fp_data(opB, opB.sign, fmt);
            end else if (b_is_nan) begin
                cmp_minmax_res = pack_fp_data(opA, opA.sign, fmt);
            end else if (both_zero) begin
                if (Funct3 == 3'b000)      cmp_minmax_res = pack_zero(opA.sign || opB.sign, fmt);
                else if (Funct3 == 3'b001) cmp_minmax_res = pack_zero(opA.sign && opB.sign, fmt);
            end else if (Funct3 == 3'b000) begin
                cmp_minmax_res = a_lt_b ? pack_fp_data(opA, opA.sign, fmt)
                                        : pack_fp_data(opB, opB.sign, fmt);
            end else if (Funct3 == 3'b001) begin
                cmp_minmax_res = a_lt_b ? pack_fp_data(opB, opB.sign, fmt)
                                        : pack_fp_data(opA, opA.sign, fmt);
            end
        end else if (is_compare) begin
            if (a_is_nan || b_is_nan) begin
                cmp_minmax_res = 64'd0;
                if (Funct3 == 3'b010)
                    cmp_minmax_flags[4] = a_is_snan || b_is_snan; // FEQ: NV on sNaN only
                else if (Funct3 == 3'b000 || Funct3 == 3'b001)
                    cmp_minmax_flags[4] = 1'b1;                   // FLE/FLT: NV on any NaN
            end else begin
                case (Funct3)
                    3'b010:  cmp_minmax_res = a_eq_b ? 64'd1 : 64'd0;
                    3'b001:  cmp_minmax_res = a_lt_b ? 64'd1 : 64'd0;
                    3'b000:  cmp_minmax_res = (a_lt_b || a_eq_b) ? 64'd1 : 64'd0;
                    default: cmp_minmax_res = 64'd0;
                endcase
            end
        end
    end

    // ========================================================================
    // MULTI-CYCLE PATH FSM (IDLE -> ALIGN -> EXEC -> LZC -> SHIFT -> ROUND -> IDLE)
    //   - FCVT.D.S (non-subnormal) / FCVT.S.D special cases: 1 clock edge  (2c inclusive)
    //   - FCVT.D.S (subnormal) / FCVT.F2I / FCVT.S.D finite: 2 clock edges (3c inclusive)
    //   - FCVT.I2F (FCVT.S/D.W(U)):                          3 clock edges (4c inclusive)
    //   - Normal FADD / FSUB (.S and .D):                    6 clock edges (7c inclusive):
    //       Cycle 1 (IDLE, start=1): Exp diff & swap  -> ALIGN
    //       Cycle 2 (ALIGN):         56b Right-Shift  -> EXEC
    //       Cycle 3 (EXEC):          57b CS Add/Sub   -> LZC
    //       Cycle 4 (LZC):           LZC_64           -> SHIFT
    //       Cycle 5 (SHIFT):         64b Left-Shift   -> ROUND
    //       Cycle 6 (ROUND):         Round + Pack     -> IDLE (fsm_done_reg <= 1)
    //       Cycle 7 (IDLE):          Present result & flags with done = 1
    // ========================================================================
    // Control & Output Registers (async reset)
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state          <= IDLE;
            fsm_done_reg   <= 1'b0;
            flags_reg      <= 5'b0;
            fsm_result_reg <= 64'b0;
        end else begin
            state <= next_state;

            case (state)
                IDLE: begin
                    fsm_done_reg <= 1'b0;
                    flags_reg    <= 5'b0;

                    if (start && !is_fast_op) begin
                        if (is_min_max || is_compare) begin
                            fsm_result_reg <= cmp_minmax_res;
                            flags_reg      <= cmp_minmax_flags;
                            fsm_done_reg   <= 1'b1;
                        end else if (is_cvt_sd) begin
                            if (fmt && !a_is_sub) begin
                                // FCVT.D.S non-subnormal (exact, no LZC/shift required)
                                if (a_is_nan) begin
                                    fsm_result_reg <= CANONICAL_QNAN_D;
                                    flags_reg      <= {a_is_snan, 4'b0000};
                                end else if (a_is_inf) begin
                                    fsm_result_reg <= pack_inf(opA.sign, 1'b1);
                                    flags_reg      <= 5'b00000;
                                end else if (a_is_zero) begin
                                    fsm_result_reg <= pack_zero(opA.sign, 1'b1);
                                    flags_reg      <= 5'b00000;
                                end else begin
                                    fsm_result_reg <= {opA.sign, a_exp_eff, opA.frac[51:0]};
                                    flags_reg      <= 5'b00000;
                                end
                                fsm_done_reg <= 1'b1;
                            end else if (!fmt && (a_is_nan || a_is_inf || a_is_zero)) begin
                                // FCVT.S.D special cases (no rounding required)
                                if (a_is_nan) begin
                                    fsm_result_reg <= CANONICAL_QNAN_S;
                                    flags_reg      <= {a_is_snan, 4'b0000};
                                end else if (a_is_inf) begin
                                    fsm_result_reg <= pack_inf(opA.sign, 1'b0);
                                    flags_reg      <= 5'b00000;
                                end else begin
                                    fsm_result_reg <= pack_zero(opA.sign, 1'b0);
                                    flags_reg      <= 5'b00000;
                                end
                                fsm_done_reg <= 1'b1;
                            end
                        end
                    end
                end

                ALIGN, EXEC, LZC: begin
                    fsm_done_reg <= 1'b0;
                end

                SHIFT: begin
                    if (shift_op_q == 2'd2) begin
                        // FCVT.D.S Single subnormal -> Double normal (exact, no rounding needed)
                        fsm_result_reg <= {
                            shift_sign_q,
                            (11'd897 - {5'd0, shift_lzc_cnt_q}),
                            shifted_frac[62:11]
                        };
                        flags_reg    <= 5'b00000;
                        fsm_done_reg <= 1'b1;
                    end else begin
                        fsm_done_reg <= 1'b0;
                    end
                end

                ROUND: begin
                    fsm_done_reg <= 1'b1;
                    if (round_is_f2i_q) begin
                        fsm_result_reg <= {{32{f2i_out_u32[31]}}, f2i_out_u32};
                        flags_reg      <= {f2i_nv, 3'b000, f2i_nx};
                    end else if (round_zero_q) begin
                        // Exact zero result (IEEE-754 signed-zero & exact cancellation rules)
                        fsm_result_reg <= pack_zero(round_zero_sign_q, round_fmt_q);
                        flags_reg      <= 5'b00000;
                    end else if (round_subnorm_q) begin
                        if (round_frac_out[52]) begin
                            // Rounded up from max subnormal to minimum normal (tininess after rounding: UF=0)
                            fsm_result_reg <= round_fmt_q ? {round_sign_q, 11'd1, 52'd0}
                                                          : {32'hFFFFFFFF, round_sign_q, 8'd1, 23'd0};
                            flags_reg      <= {4'b0000, round_nx};
                        end else begin
                            // Gradual underflow: IEEE-754 subnormal (or underflow to signed zero)
                            fsm_result_reg <= round_fmt_q ? {round_sign_q, 11'd0, round_frac_out[51:0]}
                                                          : {32'hFFFFFFFF, round_sign_q, 8'd0, round_frac_out[51:29]};
                            flags_reg      <= {3'b000, round_nx, round_nx};
                        end
                    end else if (round_exp_out >= (round_fmt_q ? 12'd2047 : 12'd1151)) begin
                        // Overflow to +/-Inf or +/-MAX_FINITE per rounding mode (OF | NX)
                        fsm_result_reg <= round_ovf_to_inf ? pack_inf(round_sign_q, round_fmt_q)
                                                           : pack_max_finite(round_sign_q, round_fmt_q);
                        flags_reg      <= 5'b00101;
                    end else begin
                        // Normal IEEE-754 Single (NaN-boxed) or Double result
                        fsm_result_reg <= round_fmt_q ? {round_sign_q, round_exp_out[10:0], round_frac_out[51:0]}
                                                      : {32'hFFFFFFFF, round_sign_q, round_exp_s[7:0], round_frac_out[51:29]};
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
                    if (is_add_sub) begin
                        align_is_f2i_q    <= 1'b0;
                        algn_exp          <= align_big_exp;
                        algn_sign         <= align_res_sign;
                        // IEEE-754 Section 6.3 exact-zero sign rule across all rounding modes
                        if (both_zero)
                            algn_zero_sign <= (opA.sign == b_eff_sign_addsub) ? opA.sign : (rm == RM_RDN);
                        else
                            algn_zero_sign <= (rm == RM_RDN);
                        algn_eff_sub      <= eff_sub_addsub;
                        algn_exp_eq_q     <= exp_eq;
                        algn_shift_ge56_q <= align_shift_ge56;
                        algn_shift_amt_q  <= align_shift_amt;
                        algn_big_frac_q   <= align_big_frac_comb;
                        algn_small_frac_q <= align_small_frac_comb;
                    end else if (is_cvt_i2f) begin
                        shift_op_q        <= 2'd1;
                        shift_in_q        <= {i2f_abs, 32'b0};
                        shift_amt_q       <= lzc_count;
                        shift_lzc_cnt_q   <= lzc_count;
                        shift_lzc_valid_q <= lzc_valid;
                        shift_subnorm_q   <= 1'b0;
                        shift_sign_q      <= i2f_sign;
                        shift_fmt_q       <= fmt;
                        shift_rm_q        <= rm;
                    end else if (is_cvt_f2i) begin
                        align_is_f2i_q    <= 1'b1;
                        f2i_exp_unbias_q  <= f2i_exp_unbias;
                        f2i_frac_q        <= opA.frac;
                        f2i_special_res_q <= f2i_special_res;
                        round_sign_q      <= opA.sign;
                        round_rm_q        <= rm;
                        f2i_unsigned_q    <= rs2_subop;
                        f2i_special_q     <= f2i_special;
                        f2i_special_nv_q  <= f2i_special_nv;
                    end else if (is_cvt_sd && fmt && a_is_sub) begin
                        shift_op_q        <= 2'd2;
                        shift_in_q        <= {opA.frac, 11'b0};
                        shift_amt_q       <= lzc_count;
                        shift_lzc_cnt_q   <= lzc_count;
                        shift_lzc_valid_q <= lzc_valid;
                        shift_subnorm_q   <= 1'b0;
                        shift_sign_q      <= opA.sign;
                        shift_fmt_q       <= 1'b1;
                        shift_rm_q        <= rm;
                    end else if (is_cvt_sd && !fmt && !(a_is_nan || a_is_inf || a_is_zero)) begin
                        round_is_f2i_q    <= 1'b0;
                        round_fmt_q       <= 1'b0;
                        round_sign_q      <= opA.sign;
                        round_rm_q        <= rm;
                        round_exp_q       <= cvt_s_d_exp_in;
                        round_frac_q      <= cvt_s_d_frac_in;
                        round_g_q         <= 1'b0;
                        round_r_q         <= 1'b0;
                        round_s_q         <= cvt_s_d_sticky;
                        round_subnorm_q   <= cvt_s_d_is_sub;
                        round_zero_q      <= 1'b0;
                        round_zero_sign_q <= 1'b0;
                    end
                end
            end

            ALIGN: begin
                if (align_is_f2i_q) begin
                    round_is_f2i_q <= 1'b1;
                    f2i_int_mag_q  <= f2i_special_q ? {1'b0, f2i_special_res_q} : f2i_int_mag;
                    f2i_g_q        <= f2i_g;
                    f2i_rs_q       <= f2i_rs;
                end else begin
                    algn_frac_big   <= {algn_big_frac_q, 3'b000};
                    algn_frac_small <= align_small_aligned;
                end
            end

            EXEC: begin
                exec_frac_res   <= exec_frac_next;
                exp_above_min_q <= algn_exp - exp_bias_offset;
            end

            LZC: begin
                shift_op_q        <= 2'd0;
                shift_in_q        <= {exec_frac_res, 7'b0};
                shift_amt_q       <= norm_shift_amt;
                shift_lzc_cnt_q   <= lzc_count;
                shift_lzc_valid_q <= lzc_valid;
                shift_subnorm_q   <= subnormal_path;
                shift_sign_q      <= algn_sign;
                shift_fmt_q       <= fmt;
                shift_rm_q        <= rm;
            end

            SHIFT: begin
                if (shift_op_q == 2'd0) begin
                    // FADD / FSUB
                    round_is_f2i_q    <= 1'b0;
                    round_fmt_q       <= shift_fmt_q;
                    round_sign_q      <= shift_sign_q;
                    round_rm_q        <= shift_rm_q;
                    round_exp_q       <= shift_subnorm_q ? (shift_fmt_q ? 12'd1 : 12'd897)
                                                         : ({1'b0, algn_exp} + 12'd1 - {6'b0, shift_lzc_cnt_q});
                    round_frac_q      <= shifted_frac[63:11];
                    round_g_q         <= shifted_frac[10];
                    round_r_q         <= shifted_frac[9];
                    round_s_q         <= |shifted_frac[8:7];
                    round_subnorm_q   <= shift_subnorm_q;
                    round_zero_q      <= !shift_lzc_valid_q;
                    round_zero_sign_q <= algn_zero_sign;
                end else if (shift_op_q == 2'd1) begin
                    // FCVT.I2F
                    round_is_f2i_q    <= 1'b0;
                    round_fmt_q       <= shift_fmt_q;
                    round_sign_q      <= shift_sign_q;
                    round_rm_q        <= shift_rm_q;
                    round_exp_q       <= 12'd1054 - {6'b0, shift_lzc_cnt_q};
                    round_frac_q      <= shifted_frac[63:11];
                    round_g_q         <= 1'b0;
                    round_r_q         <= 1'b0;
                    round_s_q         <= 1'b0;
                    round_subnorm_q   <= 1'b0;
                    round_zero_q      <= !shift_lzc_valid_q;
                    round_zero_sign_q <= 1'b0;
                end
            end

            default: ;
        endcase
    end

    // FSM Next-State Logic
    always_comb begin
        next_state = state;
        case (state)
            IDLE: begin
                if (start && !is_fast_op) begin
                    if (is_add_sub || is_cvt_f2i)
                        next_state = ALIGN;
                    else if (is_cvt_i2f || (is_cvt_sd && fmt && a_is_sub))
                        next_state = SHIFT;
                    else if (is_cvt_sd && !fmt && !(a_is_nan || a_is_inf || a_is_zero))
                        next_state = ROUND;
                end
            end
            ALIGN:   next_state = align_is_f2i_q ? ROUND : EXEC;
            EXEC:    next_state = LZC;
            LZC:     next_state = SHIFT;
            SHIFT:   next_state = (shift_op_q == 2'd2) ? IDLE : ROUND;
            ROUND:   next_state = IDLE;
            default: next_state = IDLE;
        endcase
    end

    // --- Output Routing ---
    assign result = fast_path_active ? fast_result : fsm_result_reg;
    assign done   = fast_path_active ? 1'b1        : fsm_done_reg;
    assign fflags = fast_path_active ? fast_fflags : flags_reg;

    // Unused sink for guaranteed-zero lower padding bits and upper re-bias bits
    logic _unused_acu;
    assign _unused_acu = &{1'b0, shifted_frac[6:0], round_exp_s[10:8]};

endmodule


// ============================================================================
// Submodule: 64-bit Hierarchical Tree Leading Zero Counter (LZC_64)
// ============================================================================
module LZC_64 (
    input  logic [63:0] in,
    output logic [5:0]  cnt,
    output logic        valid
);
    // Level 1: 16x 4-bit nibbles
    logic [15:0] v4;
    logic [1:0]  c4 [16];

    always_comb begin
        for (int i = 0; i < 16; i++) begin
            logic [3:0] nib;
            nib     = in[i*4 +: 4];
            v4[i]   = |nib;
            c4[i][1] = ~(nib[3] | nib[2]);
            c4[i][0] = ~nib[3] & (nib[2] | ~nib[1]);
        end
    end

    // Level 2: 4x 16-bit chunks
    logic [3:0] v16;
    logic [3:0] c16 [4];

    always_comb begin
        for (int j = 0; j < 4; j++) begin
            v16[j] = |v4[j*4 +: 4];
            if      (v4[j*4 + 3]) c16[j] = {2'd0, c4[j*4 + 3]};
            else if (v4[j*4 + 2]) c16[j] = {2'd1, c4[j*4 + 2]};
            else if (v4[j*4 + 1]) c16[j] = {2'd2, c4[j*4 + 1]};
            else                  c16[j] = {2'd3, c4[j*4 + 0]};
        end
    end

    // Level 3: 64-bit root
    always_comb begin
        valid = |v16;
        if      (v16[3]) cnt = {2'd0, c16[3]};
        else if (v16[2]) cnt = {2'd1, c16[2]};
        else if (v16[1]) cnt = {2'd2, c16[1]};
        else             cnt = {2'd3, c16[0]};
    end
endmodule


// ============================================================================
// Submodule: FPU Rounding Unit (Single & Double, All 5 IEEE-754 Rounding Modes)
// ============================================================================
module FPU_Rounding_Unit (
    input  logic        fmt,      // 0 = Single (24-bit sig), 1 = Double (53-bit sig)
    input  logic        sign,     // Result sign (used for RDN / RUP)
    input  logic [2:0]  rm,       // Resolved IEEE-754 rounding mode
    input  logic [11:0] exp_in,
    input  logic [52:0] frac_in,
    input  logic        guard,
    input  logic        round,
    input  logic        sticky,

    output logic [11:0] exp_out,
    output logic [52:0] frac_out,
    output logic        inexact_flag
);
    logic        lsb, g, r, s;
    logic        round_up;
    logic        mant_ovf;
    logic [52:0] frac_inc;
    logic [11:0] exp_inc;

    always_comb begin
        if (fmt) begin
            lsb = frac_in[0];
            g   = guard;
            r   = round;
            s   = sticky;
        end else begin
            lsb = frac_in[29];
            g   = frac_in[28];
            r   = frac_in[27];
            s   = (|frac_in[26:0]) | guard | round | sticky;
        end
    end

    assign inexact_flag = g | r | s;

    always_comb begin
        case (rm)
            fp_pkg::RM_RNE: round_up = g & (r | s | lsb);
            fp_pkg::RM_RTZ: round_up = 1'b0;
            fp_pkg::RM_RDN: round_up = sign & inexact_flag;
            fp_pkg::RM_RUP: round_up = (~sign) & inexact_flag;
            fp_pkg::RM_RMM: round_up = g;
            default:        round_up = 1'b0;
        endcase
    end

    // Detect carry-out via (&sig) & round_up to break serial carry -> exp_out path
    assign mant_ovf = (fmt ? (&frac_in) : (&frac_in[52:29])) & round_up;
    assign frac_inc = fmt ? (frac_in + {52'b0, round_up})
                          : {frac_in[52:29] + {23'b0, round_up}, 29'b0};
    assign exp_inc  = exp_in + 12'd1;

    assign frac_out = mant_ovf ? {1'b1, 52'd0} : frac_inc;
    assign exp_out  = mant_ovf ? exp_inc       : exp_in;
endmodule
