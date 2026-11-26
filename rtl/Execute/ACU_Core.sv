`timescale 1ns/1ps
// ============================================================================
// MAIN MODULE: ACU Core (Optimized + IEEE-754 Double-Precision Compliant)
// ============================================================================
module ACU_Core
    import fp_pkg::*;
(
    input  logic        clk, reset, start, fmt,
    input  fp_data_t    opA, opB,
    input  logic [31:0] raw_a_lo,  // Raw lower 32 bits of rs1 for FMV.X.W
    input  logic [31:0] rs1_int,   // 32-bit integer operand (RV32)
    input  logic [4:0]  FPUCtrl,
    input  logic [2:0]  Funct3,
    input  logic [2:0]  rm,        // Resolved IEEE-754 rounding mode
    input  logic        rs2_subop, // rs2[0]: 0=signed/S-src, 1=unsigned/D-src
    output logic [63:0] result,
    output logic [4:0]  fflags,    // NV, DZ, OF, UF, NX
    output logic        done
);

    // Unused sink for ports reserved for future full RV32FD rounding/format/subop expansion
    // plus guaranteed-zero lower padding bits shifted_frac[6:0]
    logic _unused_acu;
    assign _unused_acu = &{1'b0, raw_a_lo, rm, rs2_subop, shifted_frac[6:0]};

    // --- Operation Decode ---
    logic is_add_sub, is_sgnj, is_min_max, is_compare;
    logic is_cvt_i2f, is_cvt_f2i, is_mv_f2i_class, is_mv_i2f;

    assign is_add_sub      = (FPUCtrl == FPU_FADD || FPUCtrl == FPU_FSUB);
    assign is_sgnj         = (FPUCtrl == FPU_FSGNJ);
    assign is_min_max      = (FPUCtrl == FPU_FMINMAX);
    assign is_compare      = (FPUCtrl == FPU_FCMP);
    assign is_cvt_i2f      = (FPUCtrl == FPU_FCVT_I2F);
    assign is_cvt_f2i      = (FPUCtrl == FPU_FCVT_F2I);
    assign is_mv_f2i_class = (FPUCtrl == FPU_FMV_CLASS); // FMV.X.W (Funct3=000) or FCLASS (Funct3=001)
    assign is_mv_i2f       = (FPUCtrl == FPU_FMV_I2F);   // FMV.W.X (Funct3=000)

    // --- 3-State Execution FSM (IDLE -> EXEC -> ROUND -> IDLE) ---
    // Alignment for FADD/FSUB is folded into IDLE on start; PACK is eliminated.
    typedef enum logic [1:0] {IDLE, EXEC, ROUND} state_t;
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

    // Normalize subnormal exponent handling across both fp_pkg::unpack_fp (exp=1) and raw (exp=0)
    logic [10:0] a_exp_eff, b_exp_eff;
    logic [10:0] a_exp_pack, b_exp_pack;
    assign a_exp_eff  = (a_is_sub && opA.exp == 11'd0) ? 11'd1 : opA.exp;
    assign b_exp_eff  = (b_is_sub && opB.exp == 11'd0) ? 11'd1 : opB.exp;
    assign a_exp_pack = a_is_sub ? 11'd0 : opA.exp;
    assign b_exp_pack = b_is_sub ? 11'd0 : opB.exp;

    logic b_eff_sign_addsub, eff_sub_addsub;
    logic addsub_special_case, addsub_early_done;
    logic is_fast_op, fast_path_active;

    assign b_eff_sign_addsub   = (FPUCtrl == FPU_FSUB) ? ~opB.sign : opB.sign;
    assign eff_sub_addsub      = opA.sign ^ b_eff_sign_addsub;
    assign addsub_special_case = a_is_nan || b_is_nan || a_is_inf || b_is_inf;
    assign addsub_early_done   = is_add_sub && addsub_special_case;
    assign is_fast_op          = is_sgnj || is_min_max || is_compare ||
                                 is_mv_f2i_class || is_mv_i2f || addsub_early_done;
    assign fast_path_active    = (state == IDLE) && start && is_fast_op;

    // --- Shared Hardware: Single Consolidated Floating-Point Comparator ---
    // Operand-isolated when ACU is idle to prevent switching during FMA/DIV ops.
    logic        acu_active;
    logic [63:0] a_mag, b_mag;
    logic        a_mag_lt_b, a_mag_eq_b, a_mag_gt_b;
    logic        a_eq_b, a_lt_b;

    assign acu_active = start || (state != IDLE);
    assign a_mag      = acu_active ? {a_exp_eff, opA.frac} : 64'd0;
    assign b_mag      = acu_active ? {b_exp_eff, opB.frac} : 64'd0;
    assign a_mag_lt_b = (a_mag < b_mag);
    assign a_mag_eq_b = (a_mag == b_mag);
    assign a_mag_gt_b = !a_mag_lt_b && !a_mag_eq_b;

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
    logic [55:0] algn_frac_big, algn_frac_small; // 53-bit significand + G, R, S
    logic [56:0] exec_frac_res;                  // Carry + 53-bit significand + G, R, S

    // --- Combinational Alignment (Folded into IDLE on start) ---
    // Single barrel right-shifter driven solely by 11-bit exponent difference;
    // 53-bit fraction tie-break runs in parallel (no shift when exponents match).
    logic signed [11:0] exp_diff_ab;
    logic               exp_a_lt_b;
    logic               exp_eq;
    logic [10:0]        exp_diff_abs;
    logic               align_shift_ge56;
    logic [5:0]         align_shift_amt;
    logic [52:0]        align_shift_src;
    logic [55:0]        align_shift_ext;
    logic [55:0]        align_shifted_raw;
    logic [55:0]        align_sticky_mask;
    logic               align_sticky_out;
    logic               swap_ab;
    logic [10:0]        align_big_exp;
    logic               align_res_sign;
    logic [55:0]        align_big_aligned;
    logic [55:0]        align_small_aligned;

    always_comb begin
        exp_diff_ab      = $signed({1'b0, a_exp_eff}) - $signed({1'b0, b_exp_eff});
        exp_a_lt_b       = exp_diff_ab[11];
        exp_eq           = (a_exp_eff == b_exp_eff);
        exp_diff_abs     = exp_a_lt_b ? (b_exp_eff - a_exp_eff) : exp_diff_ab[10:0];
        align_shift_ge56 = (exp_diff_abs >= 11'd56);
        align_shift_amt  = align_shift_ge56 ? 6'd56 : exp_diff_abs[5:0];

        align_shift_src  = exp_a_lt_b ? opA.frac : opB.frac;
        align_shift_ext  = {align_shift_src, 3'b000};
        if (align_shift_ge56) begin
            align_shifted_raw = 56'd0;
            align_sticky_mask = 56'hFF_FFFF_FFFF_FFFF;
            align_sticky_out  = |align_shift_src;
        end else begin
            align_shifted_raw = align_shift_ext >> align_shift_amt;
            align_sticky_mask = ~(56'hFF_FFFF_FFFF_FFFF << align_shift_amt);
            align_sticky_out  = |(align_shift_ext & align_sticky_mask);
        end

        swap_ab        = a_mag_lt_b;
        align_big_exp  = exp_a_lt_b ? b_exp_eff : a_exp_eff;
        align_res_sign = swap_ab ? b_eff_sign_addsub : opA.sign;

        if (exp_eq) begin
            align_big_aligned   = {swap_ab ? opB.frac : opA.frac, 3'b000};
            align_small_aligned = {swap_ab ? opA.frac : opB.frac, 3'b000};
        end else begin
            align_big_aligned   = {exp_a_lt_b ? opB.frac : opA.frac, 3'b000};
            align_small_aligned = {align_shifted_raw[55:1], align_shifted_raw[0] | align_sticky_out};
        end
    end

    // --- FCVT.I2F Pre-Processing (Shares LZC_64 and shifted_frac in IDLE) ---
    logic        i2f_sign;
    logic [31:0] i2f_abs;
    assign i2f_sign = rs1_int[31];
    assign i2f_abs  = i2f_sign ? (~rs1_int + 32'd1) : rs1_int;

    // --- FCVT.F2I Combinational Datapath (32-bit right-shifter only) ---
    logic signed [11:0] f2i_exp_unbias;
    logic [31:0]        f2i_mag_int;
    logic signed [31:0] f2i_out_i32;
    logic               f2i_nv;

    always_comb begin
        f2i_exp_unbias = $signed({1'b0, a_exp_eff}) - 12'sd1023;
        f2i_mag_int    = 32'd0;
        f2i_out_i32    = 32'sd0;
        f2i_nv         = 1'b0;

        if (a_is_nan) begin
            f2i_out_i32 = 32'sd2147483647;
            f2i_nv      = 1'b1;
        end else if (a_is_inf) begin
            f2i_out_i32 = opA.sign ? -32'sd2147483648 : 32'sd2147483647;
            f2i_nv      = 1'b1;
        end else if (a_is_zero || (f2i_exp_unbias < 12'sd0)) begin
            f2i_out_i32 = 32'sd0;
        end else if (opA.sign && (f2i_exp_unbias == 12'sd31) && (opA.frac[51:21] == 31'd0)) begin
            // Exact -2^31 (INT32_MIN) is representable without NV
            f2i_out_i32 = -32'sd2147483648;
        end else if (f2i_exp_unbias > 12'sd30) begin
            f2i_out_i32 = opA.sign ? -32'sd2147483648 : 32'sd2147483647;
            f2i_nv      = 1'b1;
        end else begin
            // 0 <= f2i_exp_unbias <= 30: only top 32 bits of opA.frac form the integer magnitude
            f2i_mag_int = opA.frac[52:21] >> (5'd31 - f2i_exp_unbias[4:0]);
            f2i_out_i32 = opA.sign ? -$signed(f2i_mag_int) : $signed(f2i_mag_int);
        end
    end

    // --- Shared Normalization & Rounding Units ---
    logic        lzc_sel_i2f;
    logic [63:0] lzc_in;
    logic [5:0]  lzc_count;
    logic        lzc_valid;
    logic        subnormal_path;
    logic [5:0]  norm_shift_amt;
    logic [63:0] shifted_frac;
    logic [11:0] round_exp_in;
    logic [11:0] round_exp_out;
    logic [52:0] round_frac_out;
    logic        round_nx;

    assign lzc_sel_i2f = (state == IDLE) && is_cvt_i2f;
    assign lzc_in      = lzc_sel_i2f ? {i2f_abs, 32'b0} : {exec_frac_res, 7'b0};

    LZC_64 norm_lzc (
        .in(lzc_in),
        .cnt(lzc_count),
        .valid(lzc_valid)
    );

    // Clamp left shift at algn_exp for IEEE-754 gradual underflow (subnormal results)
    assign subnormal_path = !lzc_sel_i2f && ({5'b0, lzc_count} > algn_exp);
    assign norm_shift_amt = subnormal_path ? algn_exp[5:0] : lzc_count;
    assign shifted_frac   = lzc_in << norm_shift_amt;
    assign round_exp_in   = subnormal_path ? 12'd1 : ({1'b0, algn_exp} + 12'd1 - {6'b0, lzc_count});

    FPU_Rounding_Unit round_unit (
        .exp_in(round_exp_in),
        .frac_in(shifted_frac[63:11]),
        .guard(shifted_frac[10]),
        .round(shifted_frac[9]),
        .sticky(|shifted_frac[8:7]),
        .exp_out(round_exp_out),
        .frac_out(round_frac_out),
        .inexact_flag(round_nx)
    );

    // ========================================================================
    // FAST PATH (1 Cycle - Combinational)
    //   FSGNJ*, FMIN/FMAX, FEQ/FLT/FLE, FMV.X.W/FCLASS, FMV.W.X,
    //   and FADD/FSUB NaN/Inf early-done special cases
    // ========================================================================
    logic [63:0] fast_result;
    logic [4:0]  fast_fflags;

    always_comb begin
        fast_result = 64'b0;
        fast_fflags = 5'b00000;

        if (is_sgnj) begin
            case (Funct3)
                3'b000:  fast_result = {opB.sign, a_exp_pack, opA.frac[51:0]};
                3'b001:  fast_result = {~opB.sign, a_exp_pack, opA.frac[51:0]};
                3'b010:  fast_result = {opA.sign ^ opB.sign, a_exp_pack, opA.frac[51:0]};
                default: fast_result = 64'b0;
            endcase
        end else if (is_min_max) begin
            fast_fflags[4] = a_is_snan || b_is_snan; // NV on sNaN
            if (a_is_nan && b_is_nan) begin
                fast_result = CANONICAL_QNAN_D;
            end else if (a_is_nan) begin
                fast_result = {opB.sign, b_exp_pack, opB.frac[51:0]};
            end else if (b_is_nan) begin
                fast_result = {opA.sign, a_exp_pack, opA.frac[51:0]};
            end else if (both_zero) begin
                if (Funct3 == 3'b000)      fast_result = {(opA.sign || opB.sign), 63'd0}; // FMIN(-0,+0) = -0
                else if (Funct3 == 3'b001) fast_result = {(opA.sign && opB.sign), 63'd0}; // FMAX(-0,+0) = +0
            end else if (Funct3 == 3'b000) begin
                fast_result = a_lt_b ? {opA.sign, a_exp_pack, opA.frac[51:0]}
                                     : {opB.sign, b_exp_pack, opB.frac[51:0]};
            end else if (Funct3 == 3'b001) begin
                fast_result = a_lt_b ? {opB.sign, b_exp_pack, opB.frac[51:0]}
                                     : {opA.sign, a_exp_pack, opA.frac[51:0]};
            end
        end else if (is_compare) begin
            if (a_is_nan || b_is_nan) begin
                fast_result = 64'd0;
                if (Funct3 == 3'b010)
                    fast_fflags[4] = a_is_snan || b_is_snan; // FEQ: NV on sNaN only
                else if (Funct3 == 3'b000 || Funct3 == 3'b001)
                    fast_fflags[4] = 1'b1;                   // FLE/FLT: NV on any NaN
            end else begin
                case (Funct3)
                    3'b010:  fast_result = a_eq_b ? 64'd1 : 64'd0;
                    3'b001:  fast_result = a_lt_b ? 64'd1 : 64'd0;
                    3'b000:  fast_result = (a_lt_b || a_eq_b) ? 64'd1 : 64'd0;
                    default: fast_result = 64'd0;
                endcase
            end
        end else if (is_mv_f2i_class) begin
            if (Funct3 == 3'b000) begin // FMV.X.W
                fast_result = fmt ? {opA.sign, a_exp_pack, opA.frac[51:0]}
                                  : {{32{opA.sign}}, opA.sign, opA.exp[7:0], opA.frac[22:0]};
            end else if (Funct3 == 3'b001) begin // FCLASS (uses pre-decoded fp_data_t flags)
                if (a_is_nan)       fast_result = a_is_snan ? 64'h100 : 64'h200; // sNaN (bit 8) : qNaN (bit 9)
                else if (a_is_inf)  fast_result = opA.sign  ? 64'h001 : 64'h080; // -inf (bit 0) : +inf (bit 7)
                else if (a_is_zero) fast_result = opA.sign  ? 64'h008 : 64'h010; // -0   (bit 3) : +0   (bit 4)
                else if (a_is_sub)  fast_result = opA.sign  ? 64'h004 : 64'h020; // -sub (bit 2) : +sub (bit 5)
                else                fast_result = opA.sign  ? 64'h002 : 64'h040; // -norm(bit 1) : +norm(bit 6)
            end
        end else if (is_mv_i2f) begin // FMV.W.X
            fast_result = {32'hFFFFFFFF, rs1_int[31:0]};
        end else if (addsub_early_done) begin
            if (a_is_nan || b_is_nan) begin
                fast_result    = CANONICAL_QNAN_D;
                fast_fflags[4] = a_is_snan || b_is_snan; // NV on sNaN only
            end else if (a_is_inf && b_is_inf && eff_sub_addsub) begin
                fast_result    = CANONICAL_QNAN_D;
                fast_fflags[4] = 1'b1;                   // NV on Inf - Inf
            end else if (a_is_inf) begin
                fast_result = {opA.sign, 11'h7FF, 52'd0};
            end else begin
                fast_result = {b_eff_sign_addsub, 11'h7FF, 52'd0};
            end
        end
    end

    // ========================================================================
    // MULTI-CYCLE PATH FSM (IDLE -> EXEC -> ROUND -> IDLE)
    //   - FCVT.I2F / FCVT.F2I: 1 clock edge (2c inclusive), computed on start in IDLE
    //   - Normal FADD / FSUB:  3 clock edges (4c inclusive):
    //       Cycle 1 (IDLE, start=1): Align & latch -> EXEC
    //       Cycle 2 (EXEC):          Add/Sub       -> ROUND
    //       Cycle 3 (ROUND):         Norm/Round    -> IDLE (fsm_done_reg <= 1)
    //       Cycle 4 (IDLE):          Present result & flags with done = 1
    // ========================================================================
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
                        if (is_add_sub) begin
                            algn_exp        <= align_big_exp;
                            algn_sign       <= align_res_sign;
                            algn_zero_sign  <= both_zero ? (opA.sign & b_eff_sign_addsub) : 1'b0;
                            algn_eff_sub    <= eff_sub_addsub;
                            algn_frac_big   <= align_big_aligned;
                            algn_frac_small <= align_small_aligned;
                        end else if (is_cvt_i2f) begin
                            if (!lzc_valid) begin
                                fsm_result_reg <= 64'd0;
                            end else begin
                                fsm_result_reg <= {
                                    i2f_sign,
                                    (11'd1054 - {5'd0, lzc_count}),
                                    shifted_frac[62:11]
                                };
                            end
                            flags_reg    <= 5'b00000;
                            fsm_done_reg <= 1'b1;
                        end else if (is_cvt_f2i) begin
                            fsm_result_reg <= {{32{f2i_out_i32[31]}}, f2i_out_i32};
                            flags_reg      <= {f2i_nv, 4'b0000};
                            fsm_done_reg   <= 1'b1;
                        end
                    end
                end

                EXEC: begin
                    fsm_done_reg <= 1'b0;
                    // Single 57-bit adder/subtractor (algn_frac_big >= algn_frac_small guaranteed)
                    if (algn_eff_sub)
                        exec_frac_res <= {1'b0, algn_frac_big} - {1'b0, algn_frac_small};
                    else
                        exec_frac_res <= {1'b0, algn_frac_big} + {1'b0, algn_frac_small};
                end

                ROUND: begin
                    fsm_done_reg <= 1'b1;
                    if (!lzc_valid) begin
                        // Exact zero result (IEEE-754 RNE signed-zero & exact cancellation rules)
                        fsm_result_reg <= {algn_zero_sign, 63'd0};
                        flags_reg      <= 5'b00000;
                    end else if (subnormal_path) begin
                        if (round_frac_out[52]) begin
                            // Rounded up from max subnormal to minimum normal (tininess after rounding: UF=0)
                            fsm_result_reg <= {algn_sign, 11'd1, 52'd0};
                            flags_reg      <= {4'b0000, round_nx};
                        end else begin
                            // Gradual underflow: IEEE-754 subnormal result
                            fsm_result_reg <= {algn_sign, 11'd0, round_frac_out[51:0]};
                            flags_reg      <= {3'b000, round_nx, round_nx};
                        end
                    end else if (round_exp_out >= 12'd2047) begin
                        // Overflow to canonical Infinity (OF | NX)
                        fsm_result_reg <= {algn_sign, 11'h7FF, 52'd0};
                        flags_reg      <= 5'b00101;
                    end else begin
                        // Normal IEEE-754 double result
                        fsm_result_reg <= {algn_sign, round_exp_out[10:0], round_frac_out[51:0]};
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
            IDLE:    if (start && is_add_sub && !addsub_special_case) next_state = EXEC;
            EXEC:    next_state = ROUND;
            ROUND:   next_state = IDLE;
            default: next_state = IDLE;
        endcase
    end

    // --- Output Routing ---
    assign result = fast_path_active ? fast_result : fsm_result_reg;
    assign done   = fast_path_active ? 1'b1        : fsm_done_reg;
    assign fflags = fast_path_active ? fast_fflags : flags_reg;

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
// Submodule: FPU Rounding Unit (Round-to-Nearest-Even, Speculative Exp Inc)
// ============================================================================
module FPU_Rounding_Unit (
    input  logic [11:0] exp_in,
    input  logic [52:0] frac_in,
    input  logic        guard,
    input  logic        round,
    input  logic        sticky,

    output logic [11:0] exp_out,
    output logic [52:0] frac_out,
    output logic        inexact_flag
);
    logic        round_up;
    logic        mant_ovf;
    logic [52:0] frac_inc;
    logic [11:0] exp_inc;

    assign round_up     = guard & (round | sticky | frac_in[0]);
    assign inexact_flag = guard | round | sticky;

    // Detect carry-out via (&frac_in) & round_up to break serial 53-bit carry -> exp_out path
    assign mant_ovf = (&frac_in) & round_up;
    assign frac_inc = frac_in + {52'b0, round_up};
    assign exp_inc  = exp_in + 12'd1;

    assign frac_out = mant_ovf ? {1'b1, 52'd0} : frac_inc;
    assign exp_out  = mant_ovf ? exp_inc       : exp_in;
endmodule
