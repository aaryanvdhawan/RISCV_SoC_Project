`timescale 1ns/1ps
// ============================================================================
// Shared FPU Package (RV32F / RV32D — Full IEEE-754 Support)
// ============================================================================
package fp_pkg;

    // Unified unpacked IEEE-754 internal representation (Double-biased exponent: bias = 1023)
    // For every finite non-zero value (Single/Double, Normal/Subnormal):
    //   value = (-1)^sign * (frac[52].frac[51:0])_2 * 2^(exp - 1023)
    //   - Single Normal:    exp = e8 + 896,  frac = {1'b1, f23, 29'b0}
    //   - Single Subnormal: exp = 11'd897,   frac = {1'b0, f23, 29'b0}, is_sub = 1
    //   - Double Normal:    exp = e11,       frac = {1'b1, f52}
    //   - Double Subnormal: exp = 11'd1,     frac = {1'b0, f52},        is_sub = 1
    //   - Zero:             exp = 11'd0,     frac = 53'd0,              is_zero = 1
    //   - Inf / NaN:        exp = 11'h7FF,   frac = {1'b1, payload},    is_inf / is_nan / is_snan
    typedef struct packed {
        logic        sign;
        logic [10:0] exp;
        logic [52:0] frac;
        logic        is_zero;
        logic        is_sub;
        logic        is_inf;
        logic        is_nan;
        logic        is_snan;
    } fp_data_t;

    // IEEE-754 / RISC-V Rounding Modes (resolved static rm)
    typedef enum logic [2:0] {
        RM_RNE = 3'b000, // Round to Nearest, ties to Even
        RM_RTZ = 3'b001, // Round towards Zero
        RM_RDN = 3'b010, // Round Down (towards -infinity)
        RM_RUP = 3'b011, // Round Up (towards +infinity)
        RM_RMM = 3'b100  // Round to Nearest, ties to Max Magnitude
    } fp_rm_t;

    // Canonical IEEE-754 Quiet NaNs (RISC-V spec: positive, MSB of fraction = 1, rest 0)
    localparam logic [63:0] CANONICAL_QNAN_S = 64'hFFFFFFFF_7FC00000;
    localparam logic [63:0] CANONICAL_QNAN_D = 64'h7FF80000_00000000;

    // FPUCtrl encodings (OP-FP aligned with funct7[6:2]; R4-type FMA uses unused 5'b100xx)
    localparam logic [4:0] FPU_FADD       = 5'b00000;
    localparam logic [4:0] FPU_FSUB       = 5'b00001;
    localparam logic [4:0] FPU_FMUL       = 5'b00010;
    localparam logic [4:0] FPU_FDIV       = 5'b00011;
    localparam logic [4:0] FPU_FSGNJ      = 5'b00100;
    localparam logic [4:0] FPU_FMINMAX    = 5'b00101;
    localparam logic [4:0] FPU_FCVT_SD    = 5'b01000; // FCVT.S.D / FCVT.D.S
    localparam logic [4:0] FPU_FSQRT      = 5'b01011;
    localparam logic [4:0] FPU_FMADD      = 5'b10000;
    localparam logic [4:0] FPU_FMSUB      = 5'b10001;
    localparam logic [4:0] FPU_FNMSUB     = 5'b10010;
    localparam logic [4:0] FPU_FNMADD     = 5'b10011;
    localparam logic [4:0] FPU_FCMP       = 5'b10100;
    localparam logic [4:0] FPU_FCVT_F2I   = 5'b11000; // FCVT.W(U).S/D
    localparam logic [4:0] FPU_FCVT_I2F   = 5'b11010; // FCVT.S/D.W(U)
    localparam logic [4:0] FPU_FMV_CLASS  = 5'b11100; // FMV.X.W / FCLASS.S/D
    localparam logic [4:0] FPU_FMV_I2F    = 5'b11110; // FMV.W.X
    localparam logic [4:0] FPU_INVALID    = 5'b11111;

    // Unpack IEEE-754 Single (with RISC-V NaN-boxing check) or Double into fp_data_t
    function automatic fp_data_t unpack_fp(input logic [63:0] raw, input logic fmt);
        fp_data_t d;
        logic       boxed;
        logic [7:0] e8;
        logic [22:0] f23;
        logic [10:0] e11;
        logic [51:0] f52;

        d = '0;
        if (!fmt) begin
            // Single Precision (binary32): check RISC-V NaN-boxing
            boxed = (raw[63:32] == 32'hFFFFFFFF);
            if (!boxed) begin
                // Improperly boxed single is treated as canonical quiet NaN
                d.sign   = 1'b0;
                d.exp    = 11'h7FF;
                d.frac   = {1'b1, 1'b1, 51'd0};
                d.is_nan = 1'b1;
            end else begin
                e8     = raw[30:23];
                f23    = raw[22:0];
                d.sign = raw[31];
                if (e8 == 8'hFF) begin
                    d.exp     = 11'h7FF;
                    d.frac    = {1'b1, f23, 29'd0};
                    d.is_inf  = (f23 == 23'd0);
                    d.is_nan  = (f23 != 23'd0);
                    d.is_snan = (f23 != 23'd0) && !f23[22];
                end else if (e8 == 8'h00) begin
                    if (f23 == 23'd0) begin
                        d.exp     = 11'd0;
                        d.frac    = 53'd0;
                        d.is_zero = 1'b1;
                    end else begin
                        // Single subnormal: 0.f23 * 2^(-126) -> double-biased exp = 1023 - 126 = 897
                        d.exp    = 11'd897;
                        d.frac   = {1'b0, f23, 29'd0};
                        d.is_sub = 1'b1;
                    end
                end else begin
                    // Single normal: rebias from 127 to 1023 (+896)
                    d.exp  = {3'b000, e8} + 11'd896;
                    d.frac = {1'b1, f23, 29'd0};
                end
            end
        end else begin
            // Double Precision (binary64)
            e11    = raw[62:52];
            f52    = raw[51:0];
            d.sign = raw[63];
            if (e11 == 11'h7FF) begin
                d.exp     = 11'h7FF;
                d.frac    = {1'b1, f52};
                d.is_inf  = (f52 == 52'd0);
                d.is_nan  = (f52 != 52'd0);
                d.is_snan = (f52 != 52'd0) && !f52[51];
            end else if (e11 == 11'h000) begin
                if (f52 == 52'd0) begin
                    d.exp     = 11'd0;
                    d.frac    = 53'd0;
                    d.is_zero = 1'b1;
                end else begin
                    // Double subnormal: 0.f52 * 2^(-1022) -> biased exp = 1 with hidden bit 0
                    d.exp    = 11'd1;
                    d.frac   = {1'b0, f52};
                    d.is_sub = 1'b1;
                end
            end else begin
                d.exp  = e11;
                d.frac = {1'b1, f52};
            end
        end
        return d;
    endfunction

endpackage
