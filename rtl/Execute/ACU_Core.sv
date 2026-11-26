`timescale 1ns/1ps
// ============================================================================
// MAIN MODULE: ACU Core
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

    // Temporary sink until full IEEE-754 ACU implementation uses these in the next step
    logic _unused_acu;
    assign _unused_acu = &{1'b0, raw_a_lo, rm, rs2_subop};

    // --- Decode ---
    logic is_add_sub, is_sgnj, is_min_max, is_compare, is_cvt_i2f, is_cvt_f2i, is_mv_f2i_class, is_mv_i2f, fast_path_active;
    
    assign is_add_sub      = (FPUCtrl == 5'b00000 || FPUCtrl == 5'b00001); 
    assign is_sgnj         = (FPUCtrl == 5'b00100); 
    assign is_min_max      = (FPUCtrl == 5'b00101); 
    assign is_compare      = (FPUCtrl == 5'b10100); 
    assign is_cvt_i2f      = (FPUCtrl == 5'b11010); 
    assign is_cvt_f2i      = (FPUCtrl == 5'b11000); 
    assign is_mv_f2i_class = (FPUCtrl == 5'b11100); // FMV.X.W (Funct3=000) or FCLASS (Funct3=001)
    assign is_mv_i2f       = (FPUCtrl == 5'b11110); // FMV.W.X (Funct3=000)
    assign fast_path_active = is_sgnj || is_min_max || is_mv_f2i_class || is_mv_i2f;

    // --- FSM Setup ---
    typedef enum logic [2:0] {IDLE, ALIGN, EXEC, ROUND, PACK} state_t;
    state_t state, next_state;

    logic [63:0] fsm_result_reg;
    logic [4:0]  flags_reg;
    logic        fsm_done_reg;

    // --- Shared Hardware: Floating Point Comparator ---
    logic a_is_nan, b_is_nan, a_is_inf, b_is_inf, a_eq_b, a_lt_b;
    assign a_is_nan = (opA.exp == 11'h7FF && opA.frac[51:0] != 0);
    assign b_is_nan = (opB.exp == 11'h7FF && opB.frac[51:0] != 0);
    assign a_is_inf = (opA.exp == 11'h7FF && opA.frac[51:0] == 0);
    assign b_is_inf = (opB.exp == 11'h7FF && opB.frac[51:0] == 0);
    
    logic [63:0] a_mag, b_mag;
    logic        a_mag_gt_b, a_mag_ge_b;
    logic        both_zero;
    assign both_zero = ({opA.exp, opA.frac} == 64'b0 && {opB.exp, opB.frac} == 64'b0);
    assign a_mag     = {opA.exp, opA.frac};
    assign b_mag     = {opB.exp, opB.frac};
    assign a_mag_gt_b = (a_mag > b_mag);
    assign a_mag_ge_b = (a_mag >= b_mag);
    
    always_comb begin
        a_eq_b = both_zero || ((opA.sign == opB.sign) && (opA.exp == opB.exp) && (opA.frac == opB.frac));
        if (opA.sign != opB.sign)
            a_lt_b = opA.sign && !both_zero;
        else if (opA.sign)
            a_lt_b = a_mag > b_mag;
        else
            a_lt_b = a_mag < b_mag;
    end

    // --- Datapath Registers ---
    logic [11:0] algn_exp;     
    logic [54:0] algn_frac_a, algn_frac_b;  
    logic        algn_sign;
    logic [55:0] exec_frac_res; 
    logic        addsub_special_case;

    logic b_eff_sign_addsub;
    logic eff_sub_addsub;
    logic addsub_early_done;
    assign b_eff_sign_addsub = (FPUCtrl == 5'b00001) ? ~opB.sign : opB.sign;
    assign eff_sub_addsub = opA.sign ^ b_eff_sign_addsub;
    assign addsub_special_case = a_is_nan || b_is_nan || a_is_inf || b_is_inf;
    assign addsub_early_done = is_add_sub && addsub_special_case;

    // --- Normalization & Rounding Modules ---
    logic [5:0]  lzc_count;
    logic        lzc_valid;
    logic [11:0] round_exp_out;
    logic [52:0] round_frac_out;
    logic        round_nx;
    
    LZC_64 norm_lzc (
        .in({exec_frac_res, 8'b0}), 
        .cnt(lzc_count), .valid(lzc_valid)
    );

    logic [63:0] shifted_frac;
    assign shifted_frac = {exec_frac_res, 8'b0} << lzc_count;
    
    FPU_Rounding_Unit round_unit (
        .exp_in(algn_exp + 12'd1 - {6'b0, lzc_count}),
        .frac_in(shifted_frac[63:11]), 
        .guard(shifted_frac[10]),
        .round(shifted_frac[9]),
        .sticky(|shifted_frac[8:0]),
        .exp_out(round_exp_out),
        .frac_out(round_frac_out),
        .inexact_flag(round_nx)
    );

    // ========================================================================
    // FAST PATH (1 Cycle - Combinational)
    // ========================================================================
    logic [63:0] fast_result;
    always_comb begin
        fast_result = 64'b0;
        if (is_sgnj) begin
            case (Funct3)
                3'b000: fast_result = {opB.sign, opA.exp, opA.frac[51:0]};          
                3'b001: fast_result = {~opB.sign, opA.exp, opA.frac[51:0]};         
                3'b010: fast_result = {opA.sign ^ opB.sign, opA.exp, opA.frac[51:0]}; 
                default: fast_result = 64'b0;
            endcase
        end else if (is_min_max) begin
            if (a_is_nan && b_is_nan)  fast_result = 64'h7FF8000000000000; 
            else if (a_is_nan)         fast_result = {opB.sign, opB.exp, opB.frac[51:0]};
            else if (b_is_nan)         fast_result = {opA.sign, opA.exp, opA.frac[51:0]};
            else if (Funct3 == 3'b000) fast_result = a_lt_b ? {opA.sign, opA.exp, opA.frac[51:0]} : {opB.sign, opB.exp, opB.frac[51:0]};
            else if (Funct3 == 3'b001) fast_result = a_lt_b ? {opB.sign, opB.exp, opB.frac[51:0]} : {opA.sign, opA.exp, opA.frac[51:0]};
        end else if (is_mv_f2i_class) begin
            if (Funct3 == 3'b000) begin // FMV.X.W
                fast_result = fmt ? {opA.sign, opA.exp, opA.frac[51:0]}
                                  : {{32{opA.sign}}, opA.sign, opA.exp[7:0], opA.frac[22:0]};
            end else if (Funct3 == 3'b001) begin // FCLASS
                if (a_is_nan)                                    fast_result = opA.frac[51] ? 64'h200 : 64'h100; // qNaN (bit 9) : sNaN (bit 8)
                else if (a_is_inf)                               fast_result = opA.sign     ? 64'h001 : 64'h080; // -inf (bit 0) : +inf (bit 7)
                else if (opA.exp == 11'd0 && opA.frac[51:0] == 0) fast_result = opA.sign    ? 64'h008 : 64'h010; // -0   (bit 3) : +0   (bit 4)
                else if (opA.exp == 11'd0)                       fast_result = opA.sign     ? 64'h004 : 64'h020; // -sub (bit 2) : +sub (bit 5)
                else                                             fast_result = opA.sign     ? 64'h002 : 64'h040; // -norm(bit 1) : +norm(bit 6)
            end
        end else if (is_mv_i2f) begin // FMV.W.X
            fast_result = {32'hFFFFFFFF, rs1_int[31:0]};
        end
    end

    // ========================================================================
    // COMPLEX PATH FSM
    // ========================================================================
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= IDLE;
            fsm_done_reg <= 1'b0;
            flags_reg <= 5'b0;
            fsm_result_reg <= 64'b0;
        end else begin
            state <= next_state;
            fsm_done_reg <= (next_state == PACK) || (state == EXEC && (is_compare || is_cvt_f2i || is_cvt_i2f || addsub_early_done)); 
            
            case (state)
                IDLE: flags_reg <= 5'b0;
                
                ALIGN: begin
                    if (is_add_sub) begin
                        logic [11:0] exp_diff;
                        logic [5:0]  shift_amt;
                        if (a_mag_gt_b) begin
                            algn_exp <= {1'b0, opA.exp};
                            algn_sign <= opA.sign;
                            exp_diff = {1'b0, opA.exp} - {1'b0, opB.exp};
                            shift_amt = (exp_diff > 12'd55) ? 6'd55 : exp_diff[5:0];
                            algn_frac_a <= {opA.frac, 2'b00};
                            algn_frac_b <= {opB.frac, 2'b00} >> shift_amt;
                        end else begin
                            algn_exp <= {1'b0, opB.exp};
                            algn_sign <= b_eff_sign_addsub;
                            exp_diff = {1'b0, opB.exp} - {1'b0, opA.exp};
                            shift_amt = (exp_diff > 12'd55) ? 6'd55 : exp_diff[5:0];
                            algn_frac_a <= {opA.frac, 2'b00} >> shift_amt;
                            algn_frac_b <= {opB.frac, 2'b00};
                        end
                    end
                end

                EXEC: begin
                    if (is_compare) begin
                        if (a_is_nan || b_is_nan) begin
                            fsm_result_reg <= 64'd0;
                            if (Funct3 == 3'b001 || Funct3 == 3'b000) flags_reg[4] <= 1'b1; 
                        end else case (Funct3)
                            3'b010:  fsm_result_reg <= a_eq_b ? 64'd1 : 64'd0;            
                            3'b001:  fsm_result_reg <= a_lt_b ? 64'd1 : 64'd0;            
                            3'b000:  fsm_result_reg <= (a_lt_b || a_eq_b) ? 64'd1 : 64'd0; 
                            default: fsm_result_reg <= 64'd0;
                        endcase
                    end else if (is_add_sub) begin
                        if (a_is_nan || b_is_nan) begin
                            fsm_result_reg <= 64'h7FF8000000000000;
                            flags_reg[4] <= 1'b1; // NV
                        end else if (a_is_inf && b_is_inf && (opA.sign != b_eff_sign_addsub)) begin
                            // inf - inf is invalid, return canonical NaN
                            fsm_result_reg <= 64'h7FF8000000000000;
                            flags_reg[4] <= 1'b1; // NV
                        end else if (a_is_inf) begin
                            fsm_result_reg <= {opA.sign, 11'h7FF, 52'd0};
                        end else if (b_is_inf) begin
                            fsm_result_reg <= {b_eff_sign_addsub, 11'h7FF, 52'd0};
                        end else begin
                        if (eff_sub_addsub) begin
                            if (a_mag_ge_b) exec_frac_res <= algn_frac_a - algn_frac_b;
                            else                                           exec_frac_res <= algn_frac_b - algn_frac_a;
                        end else begin
                            exec_frac_res <= algn_frac_a + algn_frac_b;
                        end
                        end
                    end else if (is_cvt_i2f) begin
                        logic [31:0] int_val;
                        logic [31:0] abs_val;
                        logic [5:0] msb_idx;
                        logic found_one;
                        logic [52:0] norm_frac;

                        int_val = rs1_int[31:0];
                        if (int_val == 32'd0) begin
                            fsm_result_reg <= 64'd0;
                        end else begin
                            abs_val = int_val[31] ? (~int_val + 32'd1) : int_val;
                            msb_idx = 6'd0;
                            found_one = 1'b0;

                            for (int i = 31; i >= 0; i--) begin
                                if (!found_one && abs_val[i]) begin
                                    msb_idx = i[5:0];
                                    found_one = 1'b1;
                                end
                            end

                            norm_frac = {21'd0, abs_val} << (6'd52 - msb_idx);
                            fsm_result_reg <= {
                                int_val[31],
                                (11'd1023 + {5'd0, msb_idx}),
                                norm_frac[51:0]
                            };
                        end
                    end else if (is_cvt_f2i) begin
                        logic signed [11:0] exp_unbias;
                        logic [63:0] mag_int;
                        logic signed [31:0] out_i32;

                        exp_unbias = $signed({1'b0, opA.exp}) - 12'sd1023;

                        if (a_is_nan) begin
                            out_i32 = 32'sd2147483647;
                            flags_reg[4] <= 1'b1; // NV
                        end else if (a_is_inf) begin
                            out_i32 = opA.sign ? -32'sd2147483648 : 32'sd2147483647;
                            flags_reg[4] <= 1'b1; // NV
                        end else if (exp_unbias < 12'sd0) begin
                            out_i32 = 32'sd0;
                        end else if (exp_unbias > 12'sd30) begin
                            out_i32 = opA.sign ? -32'sd2147483648 : 32'sd2147483647;
                            flags_reg[4] <= 1'b1; // NV (overflow)
                        end else begin
                            if (exp_unbias >= 12'sd52)
                                mag_int = {11'd0, opA.frac} << (exp_unbias - 12'sd52);
                            else
                                mag_int = {11'd0, opA.frac} >> (12'sd52 - exp_unbias);

                            if (opA.sign)
                                out_i32 = -$signed(mag_int[31:0]);
                            else
                                out_i32 = $signed(mag_int[31:0]);
                        end

                        fsm_result_reg <= {{32{out_i32[31]}}, out_i32};
                    end
                end

                ROUND: begin
                    if (is_add_sub) begin
                        if (lzc_valid == 1'b0) begin
                            // Fix #3: Preserve sign for exact cancellation
                            fsm_result_reg <= {algn_sign, 63'd0}; 
                        end else begin
                            // Fix #2: Cast to $signed to catch underflow wrap-arounds (e.g. 12'hFFF -> -1)
                            if ($signed(round_exp_out) >= 12'sd2047) begin
                                // Fix #1: Explicitly pack canonical Infinity on Overflow
                                fsm_result_reg <= {algn_sign, 11'h7FF, 52'd0};
                                flags_reg[2] <= 1'b1; // OF
                                flags_reg[0] <= 1'b1; // NX (Overflows are inexact)
                            end 
                            else if ($signed(round_exp_out) <= 12'sd0) begin
                                // Handle Underflow (Flush to zero for this simplified implementation)
                                fsm_result_reg <= {algn_sign, 11'h000, 52'd0};
                                flags_reg[1] <= 1'b1; // UF
                                flags_reg[0] <= 1'b1; // NX 
                            end 
                            else begin
                                // Normal IEEE 754 Packing
                                fsm_result_reg <= {algn_sign, round_exp_out[10:0], round_frac_out[51:0]};
                                flags_reg[0] <= round_nx; 
                            end
                        end
                    end
                end
                PACK: ;
                default: ;
            endcase
        end
    end

    // FSM Transitions
    always_comb begin
        next_state = state;
        case (state)
            IDLE:   if (start && !fast_path_active) next_state = ALIGN;
            ALIGN:  next_state = EXEC;
            EXEC:   next_state = (is_compare || is_cvt_f2i || is_cvt_i2f || addsub_early_done) ? IDLE : ROUND;
            ROUND:  next_state = PACK;
            PACK:   next_state = IDLE;
            default: next_state = IDLE;
        endcase
    end

    // --- Output Routing ---
    assign result = fast_path_active ? fast_result : fsm_result_reg;
    assign done   = fast_path_active ? start       : fsm_done_reg;
    assign fflags = fast_path_active ? 5'b00000    : flags_reg; 

endmodule


// ============================================================================
// Submodule: 64-bit Leading Zero Counter (LZC)
// ============================================================================
module LZC_64 (
    input  logic [63:0] in,
    output logic [5:0]  cnt,   
    output logic        valid  
);
    always_comb begin
        cnt = 6'd63; 
        valid = |in; 
        
        for (int i = 0; i < 64; i++) begin
            if (in[i]) cnt = 6'd63 - i[5:0];
        end
    end
endmodule

// ============================================================================
// Submodule: FPU Rounding Unit (Round-to-Nearest-Even)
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
    logic round_up;
    logic [53:0] frac_rounded; 

    assign round_up = guard & (round | sticky | frac_in[0]);
    assign frac_rounded = {1'b0, frac_in} + {53'b0, round_up};
    assign inexact_flag = guard | round | sticky;

    always_comb begin
        if (frac_rounded[53]) begin 
            frac_out = frac_rounded[53:1]; 
            exp_out  = exp_in + 12'd1;     
        end else begin
            frac_out = frac_rounded[52:0];
            exp_out  = exp_in;
        end
    end
endmodule
