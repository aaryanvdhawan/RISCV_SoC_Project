// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: FPU (Execute)
// Location: verif/Execute/FPU/FPU_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/FPU.json
//   - docs/rtl_docs_db/Execute/ACU_Core.json
//   - docs/rtl_docs_db/Execute/FMA_Core.json
//   - docs/rtl_docs_db/Execute/DIV_SQRT_Core.json
//   - docs/rtl_docs_db/Decode/ALUControl.json
//   - docs/RTL_Documentation.pdf
//
// Full Top-Level RV32FD FPU Verification (All 3 Sub-Cores Instantiated):
//   - ACU_Core      : FADD, FSUB, FSGNJ/N/X, FMIN/FMAX, FCVT.S.D/D.S,
//                     FEQ/FLT/FLE, FCVT.W(U).S/D, FCVT.S/D.W(U),
//                     FMV.X.W, FCLASS.S/D, FMV.W.X
//   - FMA_Core      : FMUL, FMADD, FMSUB, FNMSUB, FNMADD
//   - DIV_SQRT_Core : FDIV, FSQRT
//   - Top-Level FPU :
//       * 4-state coordinator FSM (IDLE -> LAUNCH -> BUSY -> WRITE_BACK)
//       * Single-precision NaN-boxing validation & canonical qNaN promotion
//         (and FMV.X.W bypass of NaN-boxing)
//       * Dynamic rounding mode resolution (Funct3_EX == 3'b111 -> frm_in)
//         and static rounding mode override across all 5 IEEE-754 RMs
//       * Boundary operand latch isolation during fpu_stall
//       * Downstream stall_mem hold in WRITE_BACK (fpu_valid & output stability)
//       * Back-to-back cross-core dispatch (ACU <-> FMA <-> DIV)
//       * Asynchronous reset mid-execution recovery across all 3 sub-cores
//       * Seeded constrained-random mixed-core regression stress
//
// Architecture (Strict Passive Pin-Level Monitoring):
//   1. FPU_Generator  : Directed, integration, corner-case, & seeded random
//   2. FPU_Driver     : Assigns seq_id & drives DUT input pins per protocol
//   3. FPU_InMonitor  : Passive observer (const VFPU_dv* dut only)
//   4. FPU_OutMonitor : Passive observer (const VFPU_dv* dut only)
//   5. FPU_Checker    : Unified independent IEEE-754 golden model (all 3 cores)
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VFPU_dv.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// ============================================================================
// Documented FPU Control, Rounding Mode & Flag Encodings
// (docs/rtl_docs_db/Execute/FPU.json & Decode/ALUControl.json)
// ============================================================================
enum FPU_Ctrl : uint8_t {
    CTRL_FADD      = 0b00000, // ACU: FADD.S/D
    CTRL_FSUB      = 0b00001, // ACU: FSUB.S/D
    CTRL_FMUL      = 0b00010, // FMA: FMUL.S/D
    CTRL_FDIV      = 0b00011, // DIV: FDIV.S/D
    CTRL_FSGNJ     = 0b00100, // ACU: FSGNJ/N/X.S/D
    CTRL_FMINMAX   = 0b00101, // ACU: FMIN/FMAX.S/D
    CTRL_FCVT_SD   = 0b01000, // ACU: FCVT.S.D / FCVT.D.S
    CTRL_FSQRT     = 0b01011, // DIV: FSQRT.S/D
    CTRL_FMADD     = 0b10000, // FMA: FMADD.S/D
    CTRL_FMSUB     = 0b10001, // FMA: FMSUB.S/D
    CTRL_FNMSUB    = 0b10010, // FMA: FNMSUB.S/D
    CTRL_FNMADD    = 0b10011, // FMA: FNMADD.S/D
    CTRL_FCMP      = 0b10100, // ACU: FLE/FLT/FEQ.S/D
    CTRL_FCVT_F2I  = 0b11000, // ACU: FCVT.W(U).S/D
    CTRL_FCVT_I2F  = 0b11010, // ACU: FCVT.S/D.W(U)
    CTRL_FMV_CLASS = 0b11100, // ACU: FMV.X.W / FCLASS.S/D
    CTRL_FMV_I2F   = 0b11110, // ACU: FMV.W.X
    CTRL_INVALID   = 0b11111  // Idle / NOP
};

enum FPU_RM : uint8_t {
    RM_RNE = 0, // 3'b000: Round to Nearest, ties to Even
    RM_RTZ = 1, // 3'b001: Round towards Zero
    RM_RDN = 2, // 3'b010: Round Down (towards -Inf)
    RM_RUP = 3, // 3'b011: Round Up (towards +Inf)
    RM_RMM = 4, // 3'b100: Round to Nearest, ties to Max Magnitude
    RM_DYN = 7  // 3'b111: Dynamic rounding mode (selects frm_in)
};

static constexpr uint8_t FLAG_NV = 0x10;
static constexpr uint8_t FLAG_DZ = 0x08;
static constexpr uint8_t FLAG_OF = 0x04;
static constexpr uint8_t FLAG_UF = 0x02;
static constexpr uint8_t FLAG_NX = 0x01;

static constexpr uint64_t CANONICAL_QNAN64 = 0x7FF8000000000000ULL;
static constexpr uint64_t CANONICAL_QNAN32 = 0xFFFFFFFF7FC00000ULL;

static bool is_fma_ctrl(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FMUL || c == CTRL_FMADD || c == CTRL_FMSUB ||
           c == CTRL_FNMSUB || c == CTRL_FNMADD;
}

static bool is_div_ctrl(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FDIV || c == CTRL_FSQRT;
}

static const char* core_tag_3(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    if (c == CTRL_INVALID) return "---";
    if (is_fma_ctrl(c))    return "FMA";
    if (is_div_ctrl(c))    return "DIV";
    return "ACU";
}

static const char* rm_name_3(uint8_t rm) {
    switch (rm & 0x7U) {
        case RM_RNE: return "RNE";
        case RM_RTZ: return "RTZ";
        case RM_RDN: return "RDN";
        case RM_RUP: return "RUP";
        case RM_RMM: return "RMM";
        default:     return "RM?";
    }
}

static std::string fflags_str(uint8_t fl) {
    std::string s;
    s += (fl & FLAG_NV) ? 'V' : '.';
    s += (fl & FLAG_DZ) ? 'Z' : '.';
    s += (fl & FLAG_OF) ? 'O' : '.';
    s += (fl & FLAG_UF) ? 'U' : '.';
    s += (fl & FLAG_NX) ? 'X' : '.';
    return s;
}

static std::string hex64(uint64_t v) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "0x%016llX", (unsigned long long)v);
    return std::string(buf);
}

static std::string hex32_pad18(uint32_t v) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "        0x%08X", v);
    return std::string(buf);
}

static uint64_t nanbox32(uint32_t f32) {
    return 0xFFFFFFFF00000000ULL | (uint64_t)f32;
}

static uint64_t double_to_bits(double d) {
    uint64_t b = 0;
    std::memcpy(&b, &d, sizeof(b));
    return b;
}

static uint32_t float_to_bits(float f) {
    uint32_t b = 0;
    std::memcpy(&b, &f, sizeof(b));
    return b;
}

static uint64_t float_to_nanbox(float f) {
    return nanbox32(float_to_bits(f));
}

// Fixed 8-character mnemonic for trace alignment
static const char* op_mnemonic_8(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rs2_sub) {
    switch (ctrl & 0x1FU) {
        case CTRL_FADD:     return fmt ? "FADD.D  " : "FADD.S  ";
        case CTRL_FSUB:     return fmt ? "FSUB.D  " : "FSUB.S  ";
        case CTRL_FMUL:     return fmt ? "FMUL.D  " : "FMUL.S  ";
        case CTRL_FDIV:     return fmt ? "FDIV.D  " : "FDIV.S  ";
        case CTRL_FSQRT:    return fmt ? "FSQRT.D " : "FSQRT.S ";
        case CTRL_FMADD:    return fmt ? "FMADD.D " : "FMADD.S ";
        case CTRL_FMSUB:    return fmt ? "FMSUB.D " : "FMSUB.S ";
        case CTRL_FNMSUB:   return fmt ? "FNMSUB.D" : "FNMSUB.S";
        case CTRL_FNMADD:   return fmt ? "FNMADD.D" : "FNMADD.S";
        case CTRL_FSGNJ:
            if (f3 == 0) return fmt ? "FSGNJ.D " : "FSGNJ.S ";
            if (f3 == 1) return fmt ? "FSGNJN.D" : "FSGNJN.S";
            if (f3 == 2) return fmt ? "FSGNJX.D" : "FSGNJX.S";
            return "FSGNJ?  ";
        case CTRL_FMINMAX:
            if (f3 == 0) return fmt ? "FMIN.D  " : "FMIN.S  ";
            if (f3 == 1) return fmt ? "FMAX.D  " : "FMAX.S  ";
            return "FMINM?  ";
        case CTRL_FCVT_SD:
            return fmt ? "FCVT.D.S" : "FCVT.S.D";
        case CTRL_FCMP:
            if (f3 == 0) return fmt ? "FLE.D   " : "FLE.S   ";
            if (f3 == 1) return fmt ? "FLT.D   " : "FLT.S   ";
            if (f3 == 2) return fmt ? "FEQ.D   " : "FEQ.S   ";
            return "FCMP?   ";
        case CTRL_FCVT_F2I:
            if (rs2_sub) return fmt ? "FCVT.WUD" : "FCVT.WUS";
            return fmt ? "FCVT.W.D" : "FCVT.W.S";
        case CTRL_FCVT_I2F:
            if (rs2_sub) return fmt ? "FCVT.DWU" : "FCVT.SWU";
            return fmt ? "FCVT.D.W" : "FCVT.S.W";
        case CTRL_FMV_CLASS:
            if (f3 == 0) return "FMV.X.W ";
            if (f3 == 1) return fmt ? "FCLASS.D" : "FCLASS.S";
            return "FMVCL?  ";
        case CTRL_FMV_I2F:  return "FMV.W.X ";
        case CTRL_INVALID:  return "IDLE    ";
        default:            return "UNKN    ";
    }
}

static bool op_uses_rm(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FADD || c == CTRL_FSUB || c == CTRL_FMUL || c == CTRL_FDIV ||
           c == CTRL_FSQRT || c == CTRL_FMADD || c == CTRL_FMSUB || c == CTRL_FNMSUB ||
           c == CTRL_FNMADD || c == CTRL_FCVT_SD || c == CTRL_FCVT_F2I || c == CTRL_FCVT_I2F;
}

static bool op_uses_opB(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FADD || c == CTRL_FSUB || c == CTRL_FMUL || c == CTRL_FDIV ||
           c == CTRL_FSGNJ || c == CTRL_FMINMAX || c == CTRL_FCMP ||
           c == CTRL_FMADD || c == CTRL_FMSUB || c == CTRL_FNMSUB || c == CTRL_FNMADD;
}

static bool op_uses_opC(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FMADD || c == CTRL_FMSUB || c == CTRL_FNMSUB || c == CTRL_FNMADD;
}

static bool op_uses_rs1_int(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FCVT_I2F || c == CTRL_FMV_I2F;
}

// ============================================================================
// Documented Unpacked fp_data_t & NaN-Boxing Unpacker (fp_pkg::unpack_fp)
// ============================================================================
struct FpUnpacked {
    uint8_t  sign    = 0;
    uint16_t exp     = 0; // double-biased (bias=1023)
    uint64_t frac    = 0; // 53-bit explicit hidden bit at [52]
    uint8_t  is_zero = 0;
    uint8_t  is_sub  = 0;
    uint8_t  is_inf  = 0;
    uint8_t  is_nan  = 0;
    uint8_t  is_snan = 0;
};

static FpUnpacked unpack_fp_golden(uint64_t raw, uint8_t fmt) {
    FpUnpacked fp{};
    if (fmt) {
        fp.sign = (uint8_t)((raw >> 63) & 1ULL);
        uint16_t exp_raw = (uint16_t)((raw >> 52) & 0x7FFULL);
        uint64_t mant    = raw & 0x000FFFFFFFFFFFFFULL;
        fp.is_zero = (exp_raw == 0 && mant == 0) ? 1 : 0;
        fp.is_sub  = (exp_raw == 0 && mant != 0) ? 1 : 0;
        fp.is_inf  = (exp_raw == 0x7FF && mant == 0) ? 1 : 0;
        fp.is_nan  = (exp_raw == 0x7FF && mant != 0) ? 1 : 0;
        fp.is_snan = (fp.is_nan && (((mant >> 51) & 1ULL) == 0)) ? 1 : 0;
        if (exp_raw != 0 && exp_raw != 0x7FF) {
            fp.exp  = exp_raw;
            fp.frac = (1ULL << 52) | mant;
        } else if (fp.is_sub) {
            fp.exp  = 1U;
            fp.frac = mant;
        } else {
            fp.exp  = exp_raw;
            fp.frac = mant;
        }
    } else {
        // Single-precision NaN-boxing check: raw[63:32] must equal 32'hFFFF_FFFF
        uint32_t hi32 = (uint32_t)(raw >> 32);
        if (hi32 != 0xFFFFFFFFU) {
            // Improperly boxed Single -> canonical quiet NaN
            fp.sign    = 0;
            fp.exp     = 0x7FFU;
            fp.frac    = (1ULL << 51);
            fp.is_zero = 0;
            fp.is_sub  = 0;
            fp.is_inf  = 0;
            fp.is_nan  = 1;
            fp.is_snan = 0;
            return fp;
        }
        uint32_t bits   = (uint32_t)(raw & 0xFFFFFFFFULL);
        fp.sign         = (uint8_t)((bits >> 31) & 1U);
        uint16_t exp8   = (uint16_t)((bits >> 23) & 0xFFU);
        uint32_t mant23 = bits & 0x7FFFFFU;
        fp.is_zero = (exp8 == 0 && mant23 == 0) ? 1 : 0;
        fp.is_sub  = (exp8 == 0 && mant23 != 0) ? 1 : 0;
        fp.is_inf  = (exp8 == 0xFF && mant23 == 0) ? 1 : 0;
        fp.is_nan  = (exp8 == 0xFF && mant23 != 0) ? 1 : 0;
        fp.is_snan = (fp.is_nan && (((mant23 >> 22) & 1U) == 0)) ? 1 : 0;
        if (exp8 != 0 && exp8 != 0xFF) {
            fp.exp  = (uint16_t)(exp8 + 896U);
            fp.frac = (1ULL << 52) | ((uint64_t)mant23 << 29);
        } else if (fp.is_sub) {
            fp.exp  = 897U;
            fp.frac = ((uint64_t)mant23 << 29);
        } else if (fp.is_zero) {
            fp.exp  = 0U;
            fp.frac = 0ULL;
        } else {
            fp.exp  = 0x7FFU;
            fp.frac = ((uint64_t)mant23 << 29);
        }
    }
    return fp;
}

static uint64_t canonical_qnan(uint8_t fmt) {
    return fmt ? CANONICAL_QNAN64 : CANONICAL_QNAN32;
}

static uint64_t pack_inf(uint8_t sign, uint8_t fmt) {
    if (fmt) return ((uint64_t)(sign & 1U) << 63) | 0x7FF0000000000000ULL;
    return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) | 0x7F800000ULL;
}

static uint64_t pack_zero(uint8_t sign, uint8_t fmt) {
    if (fmt) return ((uint64_t)(sign & 1U) << 63);
    return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31);
}

static uint64_t pack_max_finite(uint8_t sign, uint8_t fmt) {
    if (fmt) return ((uint64_t)(sign & 1U) << 63) | 0x7FEFFFFFFFFFFFFFULL;
    return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) | 0x7F7FFFFFULL;
}

static uint64_t pack_fp_result(const FpUnpacked& fp, uint8_t sign, uint8_t fmt) {
    if (fmt) {
        uint16_t exp_pack = (fp.is_sub || fp.is_zero) ? 0U
                          : ((fp.is_inf || fp.is_nan) ? 0x7FFU : (fp.exp & 0x7FFU));
        return ((uint64_t)(sign & 1U) << 63) |
               ((uint64_t)exp_pack << 52) |
               (fp.frac & 0x000FFFFFFFFFFFFFULL);
    } else {
        uint8_t exp8_pack = (fp.is_sub || fp.is_zero) ? 0U
                          : ((fp.is_inf || fp.is_nan) ? 0xFFU : (uint8_t)((fp.exp - 896U) & 0xFFU));
        uint32_t mant23 = (uint32_t)((fp.frac >> 29) & 0x7FFFFFU);
        return 0xFFFFFFFF00000000ULL |
               ((uint64_t)(sign & 1U) << 31) |
               ((uint64_t)exp8_pack << 23) |
               (uint64_t)mant23;
    }
}

static bool ovf_to_inf(uint8_t rm, uint8_t sign) {
    switch (rm & 7U) {
        case RM_RNE: return true;
        case RM_RMM: return true;
        case RM_RTZ: return false;
        case RM_RDN: return (sign & 1U) != 0;
        case RM_RUP: return (sign & 1U) == 0;
        default:     return true;
    }
}

// ============================================================================
// Exact 256-Bit Unsigned Integer & 128-Bit Integer Square Root (Golden Models)
// ============================================================================
struct UInt256 {
    std::array<uint64_t, 4> w = {0, 0, 0, 0};

    static UInt256 from_u128(__uint128_t v) {
        UInt256 r;
        r.w[0] = (uint64_t)v;
        r.w[1] = (uint64_t)(v >> 64);
        return r;
    }
    bool is_zero() const { return (w[0] | w[1] | w[2] | w[3]) == 0; }
    int msb() const {
        for (int i = 3; i >= 0; --i) {
            if (w[i] != 0) return i * 64 + (63 - __builtin_clzll(w[i]));
        }
        return -1;
    }
    bool get_bit(int b) const {
        if (b < 0 || b >= 256) return false;
        return ((w[b / 64] >> (b % 64)) & 1ULL) != 0;
    }
    bool any_below(int b) const {
        if (b <= 0) return false;
        if (b >= 256) return !is_zero();
        int full = b / 64, rem = b % 64;
        for (int i = 0; i < full; ++i) if (w[i] != 0) return true;
        if (rem > 0 && (w[full] & ((1ULL << rem) - 1ULL)) != 0) return true;
        return false;
    }
    UInt256 shl(int s) const {
        UInt256 r;
        if (s <= 0) return *this;
        if (s >= 256) return r;
        int ws = s / 64, bs = s % 64;
        for (int i = 3; i >= ws; --i) {
            uint64_t val = w[i - ws] << bs;
            if (bs != 0 && (i - ws - 1) >= 0) val |= w[i - ws - 1] >> (64 - bs);
            r.w[i] = val;
        }
        return r;
    }
    UInt256 shr(int s) const {
        UInt256 r;
        if (s <= 0) return *this;
        if (s >= 256) return r;
        int ws = s / 64, bs = s % 64;
        for (int i = 0; i + ws < 4; ++i) {
            uint64_t val = w[i + ws] >> bs;
            if (bs != 0 && (i + ws + 1) < 4) val |= w[i + ws + 1] << (64 - bs);
            r.w[i] = val;
        }
        return r;
    }
    static int cmp(const UInt256& a, const UInt256& b) {
        for (int i = 3; i >= 0; --i) {
            if (a.w[i] < b.w[i]) return -1;
            if (a.w[i] > b.w[i]) return 1;
        }
        return 0;
    }
    static UInt256 add(const UInt256& a, const UInt256& b) {
        UInt256 r;
        __uint128_t carry = 0;
        for (int i = 0; i < 4; ++i) {
            __uint128_t s = (__uint128_t)a.w[i] + (__uint128_t)b.w[i] + carry;
            r.w[i] = (uint64_t)s;
            carry  = s >> 64;
        }
        return r;
    }
    static UInt256 sub(const UInt256& a, const UInt256& b) {
        UInt256 r;
        uint64_t borrow = 0;
        for (int i = 0; i < 4; ++i) {
            uint64_t bi = b.w[i];
            uint64_t d1 = a.w[i] - bi;
            uint64_t b1 = (a.w[i] < bi) ? 1ULL : 0ULL;
            uint64_t d2 = d1 - borrow;
            uint64_t b2 = (d1 < borrow) ? 1ULL : 0ULL;
            r.w[i] = d2;
            borrow = b1 | b2;
        }
        return r;
    }
};

static uint64_t isqrt128(__uint128_t n) {
    if (n == 0) return 0;
    uint64_t lo = 0, hi = (1ULL << 63) - 1ULL;
    while (lo < hi) {
        uint64_t mid = lo + ((hi - lo + 1ULL) >> 1);
        if ((__uint128_t)mid * (__uint128_t)mid <= n) lo = mid;
        else hi = mid - 1ULL;
    }
    assert((__uint128_t)lo * (__uint128_t)lo <= n);
    assert((__uint128_t)(lo + 1ULL) * (__uint128_t)(lo + 1ULL) > n);
    return lo;
}

// ============================================================================
// Unified Independent Golden Reference Model (FPU + ACU + FMA + DIV_SQRT)
// ============================================================================
struct GoldenResult {
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint64_t expected_latency = 3; // Total FPU inclusive latency = sub_core_lat + 2
};

struct RoundOut {
    uint16_t exp_out = 0;
    uint64_t frac_out = 0;
    uint8_t  inexact = 0;
};

static RoundOut golden_round_unit(uint8_t fmt, uint8_t sign, uint8_t rm,
                                  uint16_t exp_in, uint64_t frac_in,
                                  uint8_t guard, uint8_t round_b, uint8_t sticky) {
    RoundOut r{};
    uint8_t lsb = fmt ? (uint8_t)(frac_in & 1ULL) : (uint8_t)((frac_in >> 29) & 1ULL);
    uint8_t g   = fmt ? (guard & 1U) : (uint8_t)((frac_in >> 28) & 1ULL);
    uint8_t rb  = fmt ? (round_b & 1U) : (uint8_t)((frac_in >> 27) & 1ULL);
    uint8_t s   = fmt ? (sticky & 1U)
                      : (((frac_in & 0x7FFFFFFULL) != 0ULL || guard || round_b || sticky) ? 1U : 0U);
    uint8_t nx  = (g | rb | s) ? 1U : 0U;

    uint8_t round_up = 0;
    switch (rm & 7U) {
        case RM_RNE: round_up = g & (rb | s | lsb); break;
        case RM_RTZ: round_up = 0; break;
        case RM_RDN: round_up = (sign & 1U) & nx; break;
        case RM_RUP: round_up = ((sign ^ 1U) & 1U) & nx; break;
        case RM_RMM: round_up = g; break;
        default:     round_up = g & (rb | s | lsb); break;
    }

    bool mant_ovf = fmt ? ((frac_in == 0x001FFFFFFFFFFFFFULL) && (round_up != 0))
                        : ((((frac_in >> 29) & 0xFFFFFFULL) == 0xFFFFFFULL) && (round_up != 0));
    r.exp_out = mant_ovf ? (uint16_t)((exp_in + 1U) & 0xFFFU) : (uint16_t)(exp_in & 0xFFFU);
    if (mant_ovf) {
        r.frac_out = (1ULL << 52);
    } else if (fmt) {
        r.frac_out = (frac_in + (uint64_t)round_up) & 0x001FFFFFFFFFFFFFULL;
    } else {
        uint64_t sig24 = (((frac_in >> 29) & 0xFFFFFFULL) + (uint64_t)round_up) & 0xFFFFFFULL;
        r.frac_out = sig24 << 29;
    }
    r.inexact = nx;
    return r;
}

static void normalize_finite_operand(const FpUnpacked& fp, uint8_t fmt,
                                     uint64_t& norm_sig, int& norm_exp_biased) {
    int e = fp.is_sub ? (fmt ? 1 : 897) : (int)fp.exp;
    uint64_t s = fp.frac & 0x001FFFFFFFFFFFFFULL;
    if (s != 0) {
        int lz = __builtin_clzll(s) - 11;
        if (lz > 0) {
            s <<= lz;
            e -= lz;
        }
    }
    norm_sig = s;
    norm_exp_biased = e;
}

static GoldenResult golden_fma_subcore(uint8_t ctrl, uint8_t fmt, uint8_t rm,
                                       const FpUnpacked& opA, const FpUnpacked& opB,
                                       const FpUnpacked& opC) {
    GoldenResult g{};
    const bool is_fma   = (ctrl != CTRL_FMUL);
    const bool neg_prod = (ctrl == CTRL_FNMSUB || ctrl == CTRL_FNMADD);
    const bool neg_c    = (ctrl == CTRL_FMSUB  || ctrl == CTRL_FNMADD);

    const uint8_t prod_sign = (opA.sign ^ opB.sign ^ (neg_prod ? 1U : 0U)) & 1U;
    const uint8_t c_sign    = (opC.sign ^ (neg_c ? 1U : 0U)) & 1U;

    const bool a_zero = opA.is_zero != 0;
    const bool b_zero = opB.is_zero != 0;
    const bool c_zero = is_fma && (opC.is_zero != 0);
    const bool a_inf  = opA.is_inf != 0;
    const bool b_inf  = opB.is_inf != 0;
    const bool c_inf  = is_fma && (opC.is_inf != 0);
    const bool a_nan  = opA.is_nan != 0;
    const bool b_nan  = opB.is_nan != 0;
    const bool c_nan  = is_fma && (opC.is_nan != 0);
    const bool a_snan = opA.is_snan != 0;
    const bool b_snan = opB.is_snan != 0;
    const bool c_snan = is_fma && (opC.is_snan != 0);

    const bool prod_invalid = (a_zero && b_inf) || (a_inf && b_zero);
    const bool prod_inf     = (a_inf || b_inf) && !prod_invalid && !a_nan && !b_nan;
    const bool prod_zero    = (a_zero || b_zero) && !prod_invalid && !a_nan && !b_nan;
    const bool any_nan      = a_nan || b_nan || c_nan;

    if (any_nan || prod_invalid || prod_inf || c_inf || prod_zero) {
        g.expected_latency = 1;
        if (any_nan || prod_invalid) {
            g.result = canonical_qnan(fmt);
            g.fflags = (a_snan || b_snan || c_snan || prod_invalid) ? FLAG_NV : 0;
            return g;
        }
        if (prod_inf && c_inf) {
            if (prod_sign != c_sign) { g.result = canonical_qnan(fmt); g.fflags = FLAG_NV; }
            else                     { g.result = pack_inf(prod_sign, fmt); g.fflags = 0; }
            return g;
        }
        if (prod_inf) { g.result = pack_inf(prod_sign, fmt); g.fflags = 0; return g; }
        if (c_inf)    { g.result = pack_inf(c_sign, fmt);    g.fflags = 0; return g; }
        if (!is_fma)  { g.result = pack_zero(prod_sign, fmt); g.fflags = 0; return g; }
        if (c_zero) {
            uint8_t zsign = (prod_sign == c_sign) ? prod_sign : ((rm == RM_RDN) ? 1U : 0U);
            g.result = pack_zero(zsign, fmt);
            g.fflags = 0;
            return g;
        }
        g.result = pack_fp_result(opC, c_sign, fmt);
        g.fflags = 0;
        return g;
    }

    g.expected_latency = 10;
    uint64_t sigA = 0, sigB = 0, sigC = 0;
    int expA = 0, expB = 0, expC = 0;
    normalize_finite_operand(opA, fmt, sigA, expA);
    normalize_finite_operand(opB, fmt, sigB, expB);

    __uint128_t prod128 = (__uint128_t)sigA * (__uint128_t)sigB;
    int eP_lsb = (expA - 1075) + (expB - 1075);
    UInt256 P = UInt256::from_u128(prod128);
    int eP_top = eP_lsb + P.msb();

    UInt256 M;
    int e_min = eP_lsb;
    uint8_t res_sign = prod_sign;

    if (!is_fma || opC.is_zero) {
        M = P;
    } else {
        normalize_finite_operand(opC, fmt, sigC, expC);
        int eC_lsb = expC - 1075;
        UInt256 C = UInt256::from_u128((__uint128_t)sigC);
        int eC_top = eC_lsb + C.msb();
        const bool eff_sub = (prod_sign != c_sign);
        int diff = eP_top - eC_top;

        if (diff > 120) {
            UInt256 P_s = P.shl(4);
            UInt256 one = UInt256::from_u128(1);
            e_min = eP_lsb - 4;
            res_sign = prod_sign;
            M = eff_sub ? UInt256::sub(P_s, one) : UInt256::add(P_s, one);
        } else if (diff < -120) {
            UInt256 C_s = C.shl(4);
            UInt256 one = UInt256::from_u128(1);
            e_min = eC_lsb - 4;
            res_sign = c_sign;
            M = eff_sub ? UInt256::sub(C_s, one) : UInt256::add(C_s, one);
        } else {
            e_min = std::min(eP_lsb, eC_lsb);
            UInt256 P_s = P.shl(eP_lsb - e_min);
            UInt256 C_s = C.shl(eC_lsb - e_min);
            if (!eff_sub) {
                M = UInt256::add(P_s, C_s);
                res_sign = prod_sign;
            } else {
                int c = UInt256::cmp(P_s, C_s);
                if (c >= 0) { M = UInt256::sub(P_s, C_s); res_sign = prod_sign; }
                else        { M = UInt256::sub(C_s, P_s); res_sign = c_sign; }
            }
        }
    }

    if (M.is_zero()) {
        g.result = pack_zero((rm == RM_RDN) ? 1U : 0U, fmt);
        g.fflags = 0;
        return g;
    }

    const int p    = fmt ? 53 : 24;
    const int emin = fmt ? -1022 : -126;
    const int emax = fmt ? 1023 : 127;
    const int bias = fmt ? 1023 : 127;

    int msbM = M.msb();
    int E    = e_min + msbM;
    bool sub_path = (E < emin);
    int shift = sub_path ? ((emin - (p - 1)) - e_min) : (msbM - (p - 1));

    uint64_t sig_out = 0;
    bool guard = false, sticky = false;
    if (shift <= 0) {
        sig_out = M.shl(-shift).w[0];
    } else {
        sig_out = M.shr(shift).w[0];
        guard   = M.get_bit(shift - 1);
        sticky  = M.any_below(shift - 1);
    }

    const bool inexact = guard || sticky;
    const bool lsb     = (sig_out & 1ULL) != 0;
    bool round_up = false;
    switch (rm & 7U) {
        case RM_RNE: round_up = guard && (sticky || lsb); break;
        case RM_RTZ: round_up = false; break;
        case RM_RDN: round_up = (res_sign != 0) && inexact; break;
        case RM_RUP: round_up = (res_sign == 0) && inexact; break;
        case RM_RMM: round_up = guard; break;
        default:     round_up = guard && (sticky || lsb); break;
    }
    if (round_up) sig_out += 1ULL;

    if (sub_path) {
        if (sig_out == (1ULL << (p - 1))) {
            g.result = fmt ? (((uint64_t)res_sign << 63) | (1ULL << 52))
                           : (0xFFFFFFFF00000000ULL | ((uint64_t)res_sign << 31) | (1ULL << 23));
            g.fflags = inexact ? FLAG_NX : 0;
        } else {
            uint64_t mant = sig_out & ((1ULL << (p - 1)) - 1ULL);
            g.result = fmt ? (((uint64_t)res_sign << 63) | mant)
                           : (0xFFFFFFFF00000000ULL | ((uint64_t)res_sign << 31) | mant);
            g.fflags = inexact ? (FLAG_UF | FLAG_NX) : 0;
        }
        return g;
    }

    if (sig_out == (1ULL << p)) { sig_out >>= 1; E += 1; }
    if (E > emax) {
        g.result = ovf_to_inf(rm, res_sign) ? pack_inf(res_sign, fmt) : pack_max_finite(res_sign, fmt);
        g.fflags = FLAG_OF | FLAG_NX;
        return g;
    }
    uint64_t exp_b = (uint64_t)(E + bias);
    uint64_t mant  = sig_out & ((1ULL << (p - 1)) - 1ULL);
    g.result = fmt ? (((uint64_t)res_sign << 63) | (exp_b << 52) | mant)
                   : (0xFFFFFFFF00000000ULL | ((uint64_t)res_sign << 31) | (exp_b << 23) | mant);
    g.fflags = inexact ? FLAG_NX : 0;
    return g;
}

static GoldenResult golden_div_round_pack(uint8_t sign, int32_t e_res, uint64_t sig_p,
                                          uint8_t g, uint8_t r, uint8_t s,
                                          uint8_t fmt, uint8_t rm, bool is_sqrt) {
    GoldenResult gr{};
    gr.expected_latency = is_sqrt ? (fmt ? 32ULL : 17ULL) : (fmt ? 34ULL : 19ULL);

    const int p     = fmt ? 53 : 24;
    const int e_min = fmt ? -1022 : -126;
    const int e_max = fmt ?  1023 :  127;
    const int bias  = fmt ?  1023 :  127;

    uint64_t v = (sig_p << 3) | ((uint64_t)(g & 1U) << 2) |
                 ((uint64_t)(r & 1U) << 1) | (uint64_t)(s & 1U);

    bool sub_path = (e_res < e_min);
    if (sub_path) {
        int shift = e_min - e_res;
        if (shift >= p + 3) {
            v = (v != 0) ? 1ULL : 0ULL;
        } else {
            bool lost_nz = (v & ((1ULL << shift) - 1ULL)) != 0;
            v = (v >> shift) | (lost_nz ? 1ULL : 0ULL);
        }
        e_res = e_min;
    }

    uint64_t sig = v >> 3;
    uint8_t g_f  = (uint8_t)((v >> 2) & 1ULL);
    uint8_t r_f  = (uint8_t)((v >> 1) & 1ULL);
    uint8_t s_f  = (uint8_t)(v & 1ULL);
    bool sticky  = (r_f != 0) || (s_f != 0);
    bool lsb     = (sig & 1ULL) != 0;
    bool nx      = (g_f != 0) || sticky;

    bool inc = false;
    switch (rm & 7U) {
        case RM_RNE: inc = (g_f != 0) && (sticky || lsb); break;
        case RM_RTZ: inc = false; break;
        case RM_RDN: inc = (sign != 0) && nx; break;
        case RM_RUP: inc = (sign == 0) && nx; break;
        case RM_RMM: inc = (g_f != 0); break;
        default:     inc = (g_f != 0) && (sticky || lsb); break;
    }

    uint64_t sig_r = sig + (inc ? 1ULL : 0ULL);
    if (sub_path) {
        if (sig_r == (1ULL << (p - 1))) {
            gr.result = fmt ? (((uint64_t)sign << 63) | (1ULL << 52))
                            : (0xFFFFFFFF00000000ULL | ((uint64_t)sign << 31) | (1ULL << 23));
            gr.fflags = nx ? FLAG_NX : 0;
        } else {
            gr.result = fmt ? (((uint64_t)sign << 63) | (sig_r & 0x000FFFFFFFFFFFFFULL))
                            : (0xFFFFFFFF00000000ULL | ((uint64_t)sign << 31) | (sig_r & 0x7FFFFFULL));
            gr.fflags = nx ? (FLAG_UF | FLAG_NX) : 0;
        }
        return gr;
    }

    if (sig_r == (1ULL << p)) { sig_r >>= 1; e_res += 1; }
    if (e_res > e_max) {
        gr.result = ovf_to_inf(rm, sign) ? pack_inf(sign, fmt) : pack_max_finite(sign, fmt);
        gr.fflags = FLAG_OF | FLAG_NX;
        return gr;
    }
    uint64_t exp_b = (uint64_t)(e_res + bias);
    gr.result = fmt ? (((uint64_t)sign << 63) | (exp_b << 52) | (sig_r & 0x000FFFFFFFFFFFFFULL))
                    : (0xFFFFFFFF00000000ULL | ((uint64_t)sign << 31) | (exp_b << 23) | (sig_r & 0x7FFFFFULL));
    gr.fflags = nx ? FLAG_NX : 0;
    return gr;
}

static GoldenResult golden_div_subcore(uint8_t ctrl, uint8_t fmt, uint8_t rm,
                                       const FpUnpacked& a, const FpUnpacked& b) {
    GoldenResult gr{};
    if ((ctrl & 0x1FU) == CTRL_FSQRT) {
        if (a.is_nan)  { gr.result = canonical_qnan(fmt); gr.fflags = a.is_snan ? FLAG_NV : 0; gr.expected_latency = 1; return gr; }
        if (a.is_zero) { gr.result = pack_zero(a.sign, fmt); gr.fflags = 0; gr.expected_latency = 1; return gr; }
        if (a.sign)    { gr.result = canonical_qnan(fmt); gr.fflags = FLAG_NV; gr.expected_latency = 1; return gr; }
        if (a.is_inf)  { gr.result = pack_inf(0, fmt); gr.fflags = 0; gr.expected_latency = 1; return gr; }

        uint64_t m_a = 0; int exp_a = 0;
        normalize_finite_operand(a, fmt, m_a, exp_a);
        int32_t e_a = exp_a - 1023;
        int32_t e_res = (e_a & 1) == 0 ? (e_a / 2) : ((e_a - 1) / 2);
        __uint128_t rad = (e_a & 1) == 0 ? (__uint128_t)m_a : ((__uint128_t)m_a << 1);

        __uint128_t R = rad << 56;
        uint64_t q55  = isqrt128(R);
        bool rem_nz   = ((__uint128_t)q55 * (__uint128_t)q55 != R);
        if (fmt) {
            return golden_div_round_pack(0, e_res, q55 >> 2, (uint8_t)((q55 >> 1) & 1ULL),
                                         (uint8_t)(q55 & 1ULL), rem_nz ? 1U : 0U, fmt, rm, true);
        } else {
            uint8_t s = (((q55 & ((1ULL << 29) - 1ULL)) != 0) || rem_nz) ? 1U : 0U;
            return golden_div_round_pack(0, e_res, q55 >> 31, (uint8_t)((q55 >> 30) & 1ULL),
                                         (uint8_t)((q55 >> 29) & 1ULL), s, fmt, rm, true);
        }
    } else {
        uint8_t div_sign = (uint8_t)((a.sign ^ b.sign) & 1U);
        if (a.is_nan || b.is_nan) {
            gr.result = canonical_qnan(fmt);
            gr.fflags = (a.is_snan || b.is_snan) ? FLAG_NV : 0;
            gr.expected_latency = 1;
            return gr;
        }
        if ((a.is_zero && b.is_zero) || (a.is_inf && b.is_inf)) {
            gr.result = canonical_qnan(fmt); gr.fflags = FLAG_NV; gr.expected_latency = 1; return gr;
        }
        if (a.is_inf) {
            gr.result = pack_inf(div_sign, fmt); gr.fflags = 0; gr.expected_latency = 1; return gr;
        }
        if (b.is_zero) {
            gr.result = pack_inf(div_sign, fmt); gr.fflags = FLAG_DZ; gr.expected_latency = 1; return gr;
        }
        if (a.is_zero || b.is_inf) {
            gr.result = pack_zero(div_sign, fmt); gr.fflags = 0; gr.expected_latency = 1; return gr;
        }

        uint64_t m_a = 0, m_b = 0; int exp_a = 0, exp_b = 0;
        normalize_finite_operand(a, fmt, m_a, exp_a);
        normalize_finite_operand(b, fmt, m_b, exp_b);
        int32_t e_res = (exp_a - 1023) - (exp_b - 1023);
        __uint128_t num = (__uint128_t)m_a;
        if (m_a < m_b) { num <<= 1; e_res -= 1; }
        __uint128_t num_scaled = num << (fmt ? 54 : 25);
        uint64_t q_p = (uint64_t)(num_scaled / (__uint128_t)m_b);
        bool rem_nz  = (num_scaled % (__uint128_t)m_b) != 0;
        return golden_div_round_pack(div_sign, e_res, q_p >> 2, (uint8_t)((q_p >> 1) & 1ULL),
                                     (uint8_t)(q_p & 1ULL), rem_nz ? 1U : 0U, fmt, rm, false);
    }
}

static GoldenResult golden_acu_subcore(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rm,
                                       uint8_t rs2s, uint32_t raw_a_lo, uint32_t rs1_int,
                                       const FpUnpacked& a, const FpUnpacked& b) {
    GoldenResult g{};
    uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? rs2s : fmt;
    uint64_t a_frac53 = a.frac & 0x001FFFFFFFFFFFFFULL;
    uint64_t b_frac53 = b.frac & 0x001FFFFFFFFFFFFFULL;

    bool a_is_zero = a.is_zero != 0, b_is_zero = b.is_zero != 0;
    bool a_is_sub  = a.is_sub  != 0, b_is_sub  = b.is_sub  != 0;
    bool a_is_inf  = a.is_inf  != 0, b_is_inf  = b.is_inf  != 0;
    bool a_is_nan  = a.is_nan  != 0, b_is_nan  = b.is_nan  != 0;
    bool a_is_snan = a.is_snan != 0, b_is_snan = b.is_snan != 0;
    bool both_zero = a_is_zero && b_is_zero;

    uint16_t a_exp_eff = (a_is_sub && (a.exp & 0x7FFU) == 0U) ? (src_fmt ? 1U : 897U) : (a.exp & 0x7FFU);
    uint16_t b_exp_eff = (b_is_sub && (b.exp & 0x7FFU) == 0U) ? (fmt ? 1U : 897U) : (b.exp & 0x7FFU);

    uint64_t mag_a = ((uint64_t)a_exp_eff << 53) | a_frac53;
    uint64_t mag_b = ((uint64_t)b_exp_eff << 53) | b_frac53;
    bool a_mag_lt_b = (mag_a < mag_b);
    bool a_mag_eq_b = (mag_a == mag_b);
    bool a_mag_gt_b = (!a_mag_lt_b && !a_mag_eq_b);

    bool a_eq_b = (!a_is_nan && !b_is_nan) && (both_zero || (a.sign == b.sign && a_mag_eq_b));
    bool a_lt_b = false;
    if (!a_is_nan && !b_is_nan && !both_zero) {
        if (a.sign != b.sign) a_lt_b = (a.sign == 1);
        else if (a.sign == 0) a_lt_b = a_mag_lt_b;
        else                  a_lt_b = a_mag_gt_b;
    }

    uint64_t pack_a = pack_fp_result(a, a.sign, fmt);
    uint64_t pack_b = pack_fp_result(b, b.sign, fmt);

    switch (ctrl & 0x1FU) {
        case CTRL_FSGNJ: {
            uint8_t s = a.sign;
            if (f3 == 0)      s = b.sign;
            else if (f3 == 1) s = b.sign ^ 1U;
            else if (f3 == 2) s = a.sign ^ b.sign;
            g.result = pack_fp_result(a, s, fmt);
            g.fflags = 0;
            g.expected_latency = 1;
            break;
        }
        case CTRL_FMINMAX: {
            if (a_is_nan && b_is_nan) g.result = canonical_qnan(fmt);
            else if (a_is_nan)        g.result = pack_b;
            else if (b_is_nan)        g.result = pack_a;
            else if (both_zero) {
                uint8_t zs = (f3 == 0) ? (a.sign | b.sign) : (a.sign & b.sign);
                g.result = pack_zero(zs, fmt);
            } else if (f3 == 0)       g.result = a_lt_b ? pack_a : pack_b;
            else                      g.result = a_lt_b ? pack_b : pack_a;
            g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
            g.expected_latency = 2;
            break;
        }
        case CTRL_FMV_CLASS: {
            if (f3 == 0) {
                g.result = (uint64_t)(int64_t)(int32_t)raw_a_lo;
            } else {
                uint64_t cls = 0;
                if (a_is_nan)       cls = a_is_snan ? 0x100ULL : 0x200ULL;
                else if (a_is_inf)  cls = a.sign ? 0x001ULL : 0x080ULL;
                else if (a_is_zero) cls = a.sign ? 0x008ULL : 0x010ULL;
                else if (a_is_sub)  cls = a.sign ? 0x004ULL : 0x020ULL;
                else                cls = a.sign ? 0x002ULL : 0x040ULL;
                g.result = cls;
            }
            g.fflags = 0;
            g.expected_latency = 1;
            break;
        }
        case CTRL_FMV_I2F: {
            g.result = 0xFFFFFFFF00000000ULL | (uint64_t)rs1_int;
            g.fflags = 0;
            g.expected_latency = 1;
            break;
        }
        case CTRL_FCMP: {
            g.expected_latency = 2;
            if (a_is_nan || b_is_nan) {
                g.result = 0;
                if (f3 == 0 || f3 == 1) g.fflags = FLAG_NV;
                else if (f3 == 2)       g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
            } else {
                if (f3 == 0)      g.result = (a_lt_b || a_eq_b) ? 1ULL : 0ULL;
                else if (f3 == 1) g.result = a_lt_b ? 1ULL : 0ULL;
                else if (f3 == 2) g.result = a_eq_b ? 1ULL : 0ULL;
                g.fflags = 0;
            }
            break;
        }
        case CTRL_FCVT_I2F: {
            g.expected_latency = 4;
            uint8_t  i2f_sign = rs2s ? 0U : (uint8_t)((rs1_int >> 31) & 1U);
            uint32_t i2f_abs  = i2f_sign ? (0U - rs1_int) : rs1_int;
            if (i2f_abs == 0U) {
                g.result = pack_zero(0, fmt);
                g.fflags = 0;
            } else {
                uint64_t lzc_in = ((uint64_t)i2f_abs) << 32;
                uint32_t lzc_cnt = (uint32_t)__builtin_clzll(lzc_in);
                uint64_t shifted = lzc_in << lzc_cnt;
                uint16_t exp_in  = (uint16_t)(1054U - lzc_cnt);
                uint64_t frac_in = (shifted >> 11) & 0x001FFFFFFFFFFFFFULL;
                if (fmt) {
                    g.result = ((uint64_t)i2f_sign << 63) | ((uint64_t)(exp_in & 0x7FFU) << 52) |
                               (frac_in & 0x000FFFFFFFFFFFFFULL);
                    g.fflags = 0;
                } else {
                    RoundOut r = golden_round_unit(0, i2f_sign, rm, exp_in, frac_in, 0, 0, 0);
                    uint8_t exp8 = (uint8_t)((r.exp_out - 896U) & 0xFFU);
                    uint32_t m23 = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                    g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)i2f_sign << 31) |
                               ((uint64_t)exp8 << 23) | (uint64_t)m23;
                    g.fflags = r.inexact ? FLAG_NX : 0;
                }
            }
            break;
        }
        case CTRL_FCVT_F2I: {
            g.expected_latency = 4;
            const uint64_t SAT_SMAX = 0x000000007FFFFFFFULL;
            const uint64_t SAT_SMIN = 0xFFFFFFFF80000000ULL;
            const uint64_t SAT_UMAX = 0xFFFFFFFFFFFFFFFFULL;
            const uint64_t SAT_UMIN = 0x0000000000000000ULL;

            if (a_is_nan)       { g.result = rs2s ? SAT_UMAX : SAT_SMAX; g.fflags = FLAG_NV; }
            else if (a_is_inf)  { g.result = rs2s ? (a.sign ? SAT_UMIN : SAT_UMAX) : (a.sign ? SAT_SMIN : SAT_SMAX); g.fflags = FLAG_NV; }
            else if (a_is_zero) { g.result = 0; g.fflags = 0; }
            else {
                int exp_unbias = (int)a_exp_eff - 1023;
                if (exp_unbias > 32) {
                    g.result = rs2s ? (a.sign ? SAT_UMIN : SAT_UMAX) : (a.sign ? SAT_SMIN : SAT_SMAX);
                    g.fflags = FLAG_NV;
                } else {
                    uint64_t int_mag = 0;
                    uint8_t guard = 0, sticky = 0;
                    if (exp_unbias < -1) {
                        sticky = (a_frac53 != 0) ? 1U : 0U;
                    } else if (exp_unbias == -1) {
                        guard  = (uint8_t)((a_frac53 >> 52) & 1ULL);
                        sticky = ((a_frac53 & 0x000FFFFFFFFFFFFFULL) != 0ULL) ? 1U : 0U;
                    } else {
                        int fb = 52 - exp_unbias;
                        int_mag = a_frac53 >> fb;
                        guard   = (uint8_t)((a_frac53 >> (fb - 1)) & 1ULL);
                        sticky  = ((a_frac53 & ((1ULL << (fb - 1)) - 1ULL)) != 0ULL) ? 1U : 0U;
                    }
                    uint8_t inexact = (guard | sticky) ? 1U : 0U;
                    uint8_t lsb = (uint8_t)(int_mag & 1ULL);
                    uint8_t inc = 0;
                    switch (rm & 7U) {
                        case RM_RNE: inc = guard & (sticky | lsb); break;
                        case RM_RTZ: inc = 0; break;
                        case RM_RDN: inc = (a.sign & 1U) & inexact; break;
                        case RM_RUP: inc = ((a.sign ^ 1U) & 1U) & inexact; break;
                        case RM_RMM: inc = guard; break;
                        default:     inc = guard & (sticky | lsb); break;
                    }
                    uint64_t rounded_mag = int_mag + (uint64_t)inc;
                    int64_t  signed_val  = a.sign ? -(int64_t)rounded_mag : (int64_t)rounded_mag;
                    if (rs2s) {
                        if (signed_val < 0)               { g.result = SAT_UMIN; g.fflags = FLAG_NV; }
                        else if (signed_val > 0xFFFFFFFFLL) { g.result = SAT_UMAX; g.fflags = FLAG_NV; }
                        else { g.result = (uint64_t)(int64_t)(int32_t)(uint32_t)signed_val; g.fflags = inexact ? FLAG_NX : 0; }
                    } else {
                        if (signed_val < -2147483648LL)     { g.result = SAT_SMIN; g.fflags = FLAG_NV; }
                        else if (signed_val > 2147483647LL) { g.result = SAT_SMAX; g.fflags = FLAG_NV; }
                        else { g.result = (uint64_t)(int64_t)(int32_t)signed_val; g.fflags = inexact ? FLAG_NX : 0; }
                    }
                }
            }
            break;
        }
        case CTRL_FCVT_SD: {
            g.expected_latency = 2;
            if (fmt == 1) {
                if (a_is_nan)       { g.result = canonical_qnan(1); g.fflags = a_is_snan ? FLAG_NV : 0; }
                else if (a_is_inf)  { g.result = pack_inf(a.sign, 1); g.fflags = 0; }
                else if (a_is_zero) { g.result = pack_zero(a.sign, 1); g.fflags = 0; }
                else if (a_is_sub) {
                    g.expected_latency = 3;
                    uint64_t lzc_in = a_frac53 << 11;
                    uint32_t lzc_cnt = (uint32_t)__builtin_clzll(lzc_in);
                    uint64_t shifted = lzc_in << lzc_cnt;
                    uint16_t d_exp   = (uint16_t)(897U - lzc_cnt);
                    uint64_t d_mant  = (shifted >> 11) & 0x000FFFFFFFFFFFFFULL;
                    g.result = ((uint64_t)a.sign << 63) | ((uint64_t)d_exp << 52) | d_mant;
                    g.fflags = 0;
                } else {
                    g.result = pack_fp_result(a, a.sign, 1);
                    g.fflags = 0;
                }
            } else {
                if (a_is_nan)       { g.result = canonical_qnan(0); g.fflags = a_is_snan ? FLAG_NV : 0; }
                else if (a_is_inf)  { g.result = pack_inf(a.sign, 0); g.fflags = 0; }
                else if (a_is_zero) { g.result = pack_zero(a.sign, 0); g.fflags = 0; }
                else if (a_exp_eff < 897U) {
                    g.expected_latency = 3;
                    uint32_t shift = 897U - (uint32_t)a_exp_eff;
                    uint64_t frac_in = 0;
                    uint8_t sticky = 0;
                    if (shift >= 53U) {
                        sticky = (a_frac53 != 0ULL) ? 1U : 0U;
                    } else {
                        frac_in = a_frac53 >> shift;
                        sticky  = ((a_frac53 & ((1ULL << shift) - 1ULL)) != 0ULL) ? 1U : 0U;
                    }
                    RoundOut r = golden_round_unit(0, a.sign, rm, 897U, frac_in, 0, 0, sticky);
                    if ((r.frac_out >> 52) & 1ULL) {
                        g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)a.sign << 31) | (1ULL << 23);
                        g.fflags = r.inexact ? FLAG_NX : 0;
                    } else {
                        uint32_t m23 = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                        g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)a.sign << 31) | (uint64_t)m23;
                        g.fflags = r.inexact ? (FLAG_UF | FLAG_NX) : 0;
                    }
                } else {
                    g.expected_latency = 3;
                    RoundOut r = golden_round_unit(0, a.sign, rm, a_exp_eff, a_frac53, 0, 0, 0);
                    if (r.exp_out >= 1151U) {
                        g.result = ovf_to_inf(rm, a.sign) ? pack_inf(a.sign, 0) : pack_max_finite(a.sign, 0);
                        g.fflags = FLAG_OF | FLAG_NX;
                    } else {
                        uint8_t  exp8 = (uint8_t)((r.exp_out - 896U) & 0xFFU);
                        uint32_t m23  = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                        g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)a.sign << 31) |
                                   ((uint64_t)exp8 << 23) | (uint64_t)m23;
                        g.fflags = r.inexact ? FLAG_NX : 0;
                    }
                }
            }
            break;
        }
        case CTRL_FADD:
        case CTRL_FSUB: {
            uint8_t b_eff_sign = (ctrl == CTRL_FSUB) ? (b.sign ^ 1U) : b.sign;
            if (a_is_nan || b_is_nan || a_is_inf || b_is_inf) {
                g.expected_latency = 1;
                if (a_is_nan || b_is_nan) {
                    g.result = canonical_qnan(fmt);
                    g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                } else if (a_is_inf && b_is_inf) {
                    if (a.sign != b_eff_sign) { g.result = canonical_qnan(fmt); g.fflags = FLAG_NV; }
                    else                      { g.result = pack_inf(a.sign, fmt); g.fflags = 0; }
                } else if (a_is_inf) {
                    g.result = pack_inf(a.sign, fmt); g.fflags = 0;
                } else {
                    g.result = pack_inf(b_eff_sign, fmt); g.fflags = 0;
                }
                break;
            }
            g.expected_latency = 7;
            bool swap_ab = a_mag_lt_b;
            uint16_t algn_exp       = swap_ab ? b_exp_eff : a_exp_eff;
            uint16_t small_exp_eff  = swap_ab ? a_exp_eff : b_exp_eff;
            uint8_t  algn_sign      = swap_ab ? b_eff_sign : a.sign;
            uint8_t  algn_zero_sign = (both_zero && (a.sign == b_eff_sign))
                                          ? a.sign : ((rm == RM_RDN) ? 1U : 0U);
            bool     algn_eff_sub   = (a.sign != b_eff_sign);

            uint64_t algn_frac_big   = (swap_ab ? b_frac53 : a_frac53) << 3;
            uint64_t align_shift_src = (swap_ab ? a_frac53 : b_frac53) << 3;
            uint32_t exp_diff_abs    = (algn_exp >= small_exp_eff) ? (uint32_t)(algn_exp - small_exp_eff) : 0U;

            uint64_t algn_frac_small = 0;
            if (exp_diff_abs == 0U) {
                algn_frac_small = align_shift_src;
            } else if (exp_diff_abs >= 56U) {
                algn_frac_small = (align_shift_src != 0ULL) ? 1ULL : 0ULL;
            } else {
                uint64_t shifted   = align_shift_src >> exp_diff_abs;
                uint64_t sticky_b  = ((align_shift_src & ((1ULL << exp_diff_abs) - 1ULL)) != 0ULL) ? 1ULL : 0ULL;
                algn_frac_small    = shifted | sticky_b;
            }

            uint64_t exec_frac_res = algn_eff_sub
                ? ((algn_frac_big - algn_frac_small) & 0x01FFFFFFFFFFFFFFULL)
                : ((algn_frac_big + algn_frac_small) & 0x01FFFFFFFFFFFFFFULL);

            uint64_t lzc_in = exec_frac_res << 7;
            if (lzc_in == 0ULL) {
                g.result = pack_zero(algn_zero_sign, fmt);
                g.fflags = 0;
            } else {
                uint32_t lzc_cnt       = (uint32_t)__builtin_clzll(lzc_in);
                uint32_t exp_above_min = (uint32_t)algn_exp - (fmt ? 0U : 896U);
                bool     sub_path      = (lzc_cnt > exp_above_min);
                uint32_t norm_shift    = sub_path ? exp_above_min : lzc_cnt;
                uint64_t shifted_frac  = lzc_in << norm_shift;
                uint16_t exp_in12      = sub_path ? (fmt ? 1U : 897U)
                                                  : (uint16_t)(((uint32_t)algn_exp + 1U - lzc_cnt) & 0xFFFU);

                uint64_t frac_in = (shifted_frac >> 11) & 0x001FFFFFFFFFFFFFULL;
                uint8_t  guard   = (uint8_t)((shifted_frac >> 10) & 1ULL);
                uint8_t  round_b = (uint8_t)((shifted_frac >> 9) & 1ULL);
                uint8_t  sticky  = ((shifted_frac & 0x180ULL) != 0ULL) ? 1U : 0U;

                RoundOut r = golden_round_unit(fmt, algn_sign, rm, exp_in12, frac_in, guard, round_b, sticky);
                if (sub_path) {
                    if ((r.frac_out >> 52) & 1ULL) {
                        g.result = fmt ? (((uint64_t)algn_sign << 63) | (1ULL << 52))
                                       : (0xFFFFFFFF00000000ULL | ((uint64_t)algn_sign << 31) | (1ULL << 23));
                        g.fflags = r.inexact ? FLAG_NX : 0;
                    } else {
                        g.result = fmt ? (((uint64_t)algn_sign << 63) | (r.frac_out & 0x000FFFFFFFFFFFFFULL))
                                       : (0xFFFFFFFF00000000ULL | ((uint64_t)algn_sign << 31) |
                                          ((r.frac_out >> 29) & 0x7FFFFFULL));
                        g.fflags = r.inexact ? (FLAG_UF | FLAG_NX) : 0;
                    }
                } else if (r.exp_out >= (fmt ? 2047U : 1151U)) {
                    g.result = ovf_to_inf(rm, algn_sign) ? pack_inf(algn_sign, fmt) : pack_max_finite(algn_sign, fmt);
                    g.fflags = FLAG_OF | FLAG_NX;
                } else {
                    if (fmt) {
                        g.result = ((uint64_t)algn_sign << 63) | ((uint64_t)(r.exp_out & 0x7FFU) << 52) |
                                   (r.frac_out & 0x000FFFFFFFFFFFFFULL);
                    } else {
                        uint8_t  exp8 = (uint8_t)((r.exp_out - 896U) & 0xFFU);
                        uint32_t m23  = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                        g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)algn_sign << 31) |
                                   ((uint64_t)exp8 << 23) | (uint64_t)m23;
                    }
                    g.fflags = r.inexact ? FLAG_NX : 0;
                }
            }
            break;
        }
        default:
            break;
    }
    return g;
}

// ============================================================================
// Transaction Structs
// ============================================================================
struct FPU_InTx {
    uint64_t    seq_id = 0;
    uint64_t    start_cycle = 0;
    std::string desc;
    std::string suite;

    uint64_t SR_A_fp_EX   = 0;
    uint64_t SR_B_fp_EX   = 0;
    uint64_t SR_C_fp_EX   = 0;
    uint32_t rs1_int_EX   = 0;
    uint8_t  FPUCtrl      = CTRL_INVALID;
    uint8_t  Funct3_EX    = 0;
    uint8_t  fmt_EX       = 0;
    uint8_t  rs2_subop_EX = 0;
    uint8_t  frm_in       = 0;

    // Driver-only stimulus controls (never read by passive monitors)
    uint32_t wb_stall_cycles   = 0;     // Hold stall_mem=1 for N cycles in WRITE_BACK
    bool     mutate_on_stall   = false; // Corrupt EX inputs while fpu_stall=1 (boundary latch test)
    bool     inject_mid_reset  = false; // Assert async reset mid-flight
    uint32_t reset_after_cycs  = 0;
};

struct FPU_OutTx {
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0; // Inclusive cycles from IDLE launch to first WRITE_BACK cycle
    uint64_t fpu_result_EX  = 0;
    uint8_t  fpu_stall      = 0;
    uint8_t  fpu_valid      = 0;
    uint8_t  fpu_flags_EX   = 0;
};

// ============================================================================
// 1. GENERATOR: Directed, Integration, Corner-Case & Seeded Random Stimulus
// ============================================================================
class FPU_Generator {
public:
    std::queue<FPU_InTx> tx_queue;
    std::map<std::string, int> suite_planned;

    void push_op(const std::string& suite, const std::string& desc,
                 uint8_t ctrl, uint8_t f3, uint8_t fmt,
                 uint64_t a, uint64_t b = 0, uint64_t c = 0,
                 uint32_t rs1_i = 0, uint8_t rs2_sub = 0, uint8_t frm = RM_RNE,
                 uint32_t wb_stall = 0, bool mutate = false,
                 bool mid_rst = false, uint32_t rst_cycs = 0) {
        FPU_InTx tx;
        tx.suite            = suite;
        tx.desc             = desc;
        tx.FPUCtrl          = ctrl & 0x1FU;
        tx.Funct3_EX        = f3 & 0x7U;
        tx.fmt_EX           = fmt & 0x1U;
        tx.SR_A_fp_EX       = a;
        tx.SR_B_fp_EX       = b;
        tx.SR_C_fp_EX       = c;
        tx.rs1_int_EX       = rs1_i;
        tx.rs2_subop_EX     = rs2_sub & 0x1U;
        tx.frm_in           = frm & 0x7U;
        tx.wb_stall_cycles  = wb_stall;
        tx.mutate_on_stall  = mutate;
        tx.inject_mid_reset = mid_rst;
        tx.reset_after_cycs = rst_cycs;
        tx_queue.push(tx);
        suite_planned[suite]++;
    }

    void push_idle(const std::string& desc = "Idle bubble") {
        FPU_InTx tx;
        tx.suite   = "Idle";
        tx.desc    = desc;
        tx.FPUCtrl = CTRL_INVALID;
        tx_queue.push(tx);
    }

    static uint64_t rand_fp64(std::mt19937& rng) {
        uint32_t sel = rng() % 100;
        if (sel < 5)  return (rng() & 1U) ? 0x8000000000000000ULL : 0x0000000000000000ULL;
        if (sel < 9)  return (rng() & 1U) ? 0xFFF0000000000000ULL : 0x7FF0000000000000ULL;
        if (sel < 12) return 0x7FF8000000000000ULL | (rng() & 0xFFFFULL); // qNaN
        if (sel < 14) return 0x7FF0000000000001ULL | (rng() & 0xFFFFULL); // sNaN
        if (sel < 22) { // Subnormal
            uint64_t s = (uint64_t)(rng() & 1U) << 63;
            uint64_t m = ((((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL) | 1ULL;
            return s | m;
        }
        uint64_t s = (uint64_t)(rng() & 1U) << 63;
        uint64_t e = (sel < 65) ? (uint64_t)(1023 - 20 + (rng() % 41)) : (uint64_t)(1 + (rng() % 2046));
        uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
        return s | (e << 52) | m;
    }

    static uint64_t rand_fp32_boxed(std::mt19937& rng, bool allow_unboxed = false) {
        uint32_t bits = 0;
        uint32_t sel = rng() % 100;
        if (sel < 5)       bits = (rng() & 1U) ? 0x80000000U : 0x00000000U;
        else if (sel < 9)  bits = (rng() & 1U) ? 0xFF800000U : 0x7F800000U;
        else if (sel < 12) bits = 0x7FC00000U | (rng() & 0x7FFFU);
        else if (sel < 14) bits = 0x7F800001U | (rng() & 0x7FFFU);
        else if (sel < 22) bits = ((rng() & 1U) << 31) | ((rng() & 0x7FFFFFU) | 1U);
        else {
            uint32_t s = (rng() & 1U) << 31;
            uint32_t e = (sel < 65) ? (127 - 15 + (rng() % 31)) : (1 + (rng() % 254));
            uint32_t m = rng() & 0x7FFFFFU;
            bits = s | (e << 23) | m;
        }
        if (allow_unboxed && (rng() % 20 == 0)) {
            uint32_t bad_hi = rng();
            if (bad_hi == 0xFFFFFFFFU) bad_hi = 0xFFFFFFFEU;
            return ((uint64_t)bad_hi << 32) | (uint64_t)bits;
        }
        return nanbox32(bits);
    }

    void generate(uint32_t seed) {
        std::mt19937 rng(seed);

        // Double constants
        const uint64_t d_p0     = 0x0000000000000000ULL;
        const uint64_t d_n0     = 0x8000000000000000ULL;
        const uint64_t d_p1     = double_to_bits(1.0);
        const uint64_t d_n1     = double_to_bits(-1.0);
        const uint64_t d_p1_5   = double_to_bits(1.5);
        const uint64_t d_p2     = double_to_bits(2.0);
        const uint64_t d_p3     = double_to_bits(3.0);
        const uint64_t d_p4     = double_to_bits(4.0);
        const uint64_t d_n7_5   = double_to_bits(-7.5);
        const uint64_t d_pinf   = 0x7FF0000000000000ULL;
        const uint64_t d_ninf   = 0xFFF0000000000000ULL;
        const uint64_t d_qnan   = 0x7FF8000000000000ULL;
        const uint64_t d_snan   = 0x7FF0000000000001ULL;
        const uint64_t d_psub   = 0x0000000000000001ULL;
        const uint64_t d_maxsub = 0x000FFFFFFFFFFFFFULL;
        const uint64_t d_minn   = 0x0010000000000000ULL;
        const uint64_t d_pmax   = 0x7FEFFFFFFFFFFFFFULL;
        const uint64_t d_nmax   = 0xFFEFFFFFFFFFFFFFULL;

        // Properly NaN-boxed Single constants
        const uint64_t s_p0     = nanbox32(0x00000000U);
        const uint64_t s_n0     = nanbox32(0x80000000U);
        const uint64_t s_p1     = float_to_nanbox(1.0f);
        const uint64_t s_n1     = float_to_nanbox(-1.0f);
        const uint64_t s_p1_5   = float_to_nanbox(1.5f);
        const uint64_t s_p2     = float_to_nanbox(2.0f);
        const uint64_t s_p3     = float_to_nanbox(3.0f);
        const uint64_t s_p4     = float_to_nanbox(4.0f);
        const uint64_t s_n7_5   = float_to_nanbox(-7.5f);
        const uint64_t s_pinf   = nanbox32(0x7F800000U);
        const uint64_t s_ninf   = nanbox32(0xFF800000U);
        const uint64_t s_qnan   = nanbox32(0x7FC00000U);
        const uint64_t s_snan   = nanbox32(0x7F800001U);
        const uint64_t s_psub   = nanbox32(0x00000001U);
        const uint64_t s_maxsub = nanbox32(0x007FFFFFU);
        const uint64_t s_minn   = nanbox32(0x00800000U);
        const uint64_t s_pmax   = nanbox32(0x7F7FFFFFU);
        const uint64_t s_nmax   = nanbox32(0xFF7FFFFFU);

        // ====================================================================
        // SUITE 1: ACU_Core Full Instruction Coverage via FPU (Single & Double)
        // ====================================================================
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            uint64_t p0 = fmt ? d_p0 : s_p0, n0 = fmt ? d_n0 : s_n0;
            uint64_t p1 = fmt ? d_p1 : s_p1, n1 = fmt ? d_n1 : s_n1;
            uint64_t p15 = fmt ? d_p1_5 : s_p1_5, n75 = fmt ? d_n7_5 : s_n7_5;
            uint64_t pi = fmt ? d_pinf : s_pinf, ni = fmt ? d_ninf : s_ninf;
            uint64_t qn = fmt ? d_qnan : s_qnan, sn = fmt ? d_snan : s_snan;
            uint64_t sb = fmt ? d_psub : s_psub, mn = fmt ? d_minn : s_minn;
            uint64_t pm = fmt ? d_pmax : s_pmax, nm = fmt ? d_nmax : s_nmax;
            uint64_t ms = fmt ? d_maxsub : s_maxsub;

            // FSGNJ / FSGNJN / FSGNJX
            for (uint8_t f3 = 0; f3 <= 2; ++f3) {
                push_op("ACU", "FSGNJ* (+,-)", CTRL_FSGNJ, f3, fmt, p15, n75);
                push_op("ACU", "FSGNJ* (-,+)", CTRL_FSGNJ, f3, fmt, n75, p15);
            }
            // FMIN / FMAX
            for (uint8_t f3 = 0; f3 <= 1; ++f3) {
                push_op("ACU", "FMIN/MAX (-0,+0)", CTRL_FMINMAX, f3, fmt, n0, p0);
                push_op("ACU", "FMIN/MAX (qNaN,1)", CTRL_FMINMAX, f3, fmt, qn, p1);
                push_op("ACU", "FMIN/MAX (sNaN,1)", CTRL_FMINMAX, f3, fmt, sn, p1);
                push_op("ACU", "FMIN/MAX (qNaN,qNaN)", CTRL_FMINMAX, f3, fmt, qn, qn);
            }
            // FLE / FLT / FEQ
            for (uint8_t f3 = 0; f3 <= 2; ++f3) {
                push_op("ACU", "FCMP (+0,-0)",   CTRL_FCMP, f3, fmt, p0, n0);
                push_op("ACU", "FCMP (-7.5,1.5)", CTRL_FCMP, f3, fmt, n75, p15);
                push_op("ACU", "FCMP (qNaN,1)",  CTRL_FCMP, f3, fmt, qn, p1);
                push_op("ACU", "FCMP (sNaN,1)",  CTRL_FCMP, f3, fmt, sn, p1);
            }
            // FCLASS
            push_op("ACU", "FCLASS -Inf", CTRL_FMV_CLASS, 1, fmt, ni);
            push_op("ACU", "FCLASS -0",   CTRL_FMV_CLASS, 1, fmt, n0);
            push_op("ACU", "FCLASS +Sub", CTRL_FMV_CLASS, 1, fmt, sb);
            push_op("ACU", "FCLASS +Norm",CTRL_FMV_CLASS, 1, fmt, p15);
            push_op("ACU", "FCLASS sNaN", CTRL_FMV_CLASS, 1, fmt, sn);
            push_op("ACU", "FCLASS qNaN", CTRL_FMV_CLASS, 1, fmt, qn);

            // FADD / FSUB special (3c), normal, cancel, overflow, subnormal (9c)
            push_op("ACU", "FADD +Inf+-Inf", CTRL_FADD, RM_RNE, fmt, pi, ni);
            push_op("ACU", "FADD 1+sNaN",    CTRL_FADD, RM_RNE, fmt, p1, sn);
            for (uint8_t rm = 0; rm <= 4; ++rm) {
                push_op("ACU", "FADD cancel", CTRL_FADD, rm, fmt, p15, fmt ? double_to_bits(-1.5) : float_to_nanbox(-1.5f));
                push_op("ACU", "FADD +OVF",   CTRL_FADD, rm, fmt, pm, pm);
                push_op("ACU", "FSUB -OVF",   CTRL_FSUB, rm, fmt, nm, pm);
            }
            push_op("ACU", "FADD maxsub+minsub->minN", CTRL_FADD, RM_RNE, fmt, ms, sb);
            push_op("ACU", "FSUB minN-sub",            CTRL_FSUB, RM_RNE, fmt, mn, sb);

            // FCVT.S/D.W(U) & FCVT.W(U).S/D
            for (uint8_t rs2s = 0; rs2s <= 1; ++rs2s) {
                push_op("ACU", "FCVT.I2F -1/0xFFFFFFFF", CTRL_FCVT_I2F, RM_RNE, fmt, 0, 0, 0, 0xFFFFFFFFU, rs2s);
                push_op("ACU", "FCVT.I2F 0x01000001",    CTRL_FCVT_I2F, RM_RUP, fmt, 0, 0, 0, 0x01000001U, rs2s);
                push_op("ACU", "FCVT.F2I 1.5",           CTRL_FCVT_F2I, RM_RMM, fmt, p15, 0, 0, 0, rs2s);
                push_op("ACU", "FCVT.F2I -7.5",          CTRL_FCVT_F2I, RM_RDN, fmt, n75, 0, 0, 0, rs2s);
                push_op("ACU", "FCVT.F2I qNaN",          CTRL_FCVT_F2I, RM_RNE, fmt, qn,  0, 0, 0, rs2s);
                push_op("ACU", "FCVT.F2I +Inf",          CTRL_FCVT_F2I, RM_RNE, fmt, pi,  0, 0, 0, rs2s);
            }
        }
        // FMV.X.W & FMV.W.X & FCVT.S.D / FCVT.D.S
        push_op("ACU", "FMV.X.W +1.0f",            CTRL_FMV_CLASS, 0, 0, float_to_nanbox(1.0f));
        push_op("ACU", "FMV.X.W -1.0f (sign-ext)", CTRL_FMV_CLASS, 0, 0, float_to_nanbox(-1.0f));
        push_op("ACU", "FMV.W.X 0xBF800000",       CTRL_FMV_I2F,   0, 0, 0, 0, 0, 0xBF800000U);
        push_op("ACU", "FCVT.D.S min_sub",         CTRL_FCVT_SD,   RM_RNE, 1, s_psub, 0, 0, 0, 0);
        push_op("ACU", "FCVT.D.S max_sub",         CTRL_FCVT_SD,   RM_RNE, 1, s_maxsub, 0, 0, 0, 0);
        for (uint8_t rm = 0; rm <= 4; ++rm) {
            // Tininess-after-rounding boundary in FCVT.S.D: max_sub_s + 0.5 ULP_sub
            push_op("ACU", "FCVT.S.D tiny-after-rnd", CTRL_FCVT_SD, rm, 0, 0x380FFFFFF0000000ULL, 0, 0, 0, 1);
            push_op("ACU", "FCVT.S.D ovf boundary",   CTRL_FCVT_SD, rm, 0, 0x47EFFFFFF0000000ULL, 0, 0, 0, 1);
        }

        // ====================================================================
        // SUITE 2: FMA_Core Full Instruction Coverage via FPU (Single & Double)
        // ====================================================================
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            uint64_t p0 = fmt ? d_p0 : s_p0, n0 = fmt ? d_n0 : s_n0;
            uint64_t p1 = fmt ? d_p1 : s_p1, p15 = fmt ? d_p1_5 : s_p1_5;
            uint64_t p2 = fmt ? d_p2 : s_p2, p3 = fmt ? d_p3 : s_p3, p4 = fmt ? d_p4 : s_p4;
            uint64_t pi = fmt ? d_pinf : s_pinf, ni = fmt ? d_ninf : s_ninf;
            uint64_t qn = fmt ? d_qnan : s_qnan, sn = fmt ? d_snan : s_snan;
            uint64_t pm = fmt ? d_pmax : s_pmax, sb = fmt ? d_psub : s_psub;

            // Fast path special cases (3c total FPU)
            push_op("FMA", "FMUL 0*Inf -> NV",         CTRL_FMUL,   RM_RNE, fmt, p0, pi, sn);
            push_op("FMA", "FMUL ignores sNaN opC",    CTRL_FMUL,   RM_RNE, fmt, p15, p2, sn);
            push_op("FMA", "FMADD 0*Inf+qNaN -> NV=1", CTRL_FMADD,  RM_RNE, fmt, p0, pi, qn);
            push_op("FMA", "FMADD (+Inf)+(-Inf) -> NV",CTRL_FMADD,  RM_RNE, fmt, p2, pi, ni);
            push_op("FMA", "FMADD 0*1 + 3.0",          CTRL_FMADD,  RM_RNE, fmt, p0, p1, p3);
            push_op("FMA", "FMSUB +0*1 - +0 (RDN)",    CTRL_FMSUB,  RM_RDN, fmt, p0, p1, p0);

            // Finite non-zero all 5 ops (12c total FPU)
            push_op("FMA", "FMUL 1.5*3.0",            CTRL_FMUL,   RM_RNE, fmt, p15, p3, sn);
            push_op("FMA", "FMADD 1.5*2.0+3.0",       CTRL_FMADD,  RM_RNE, fmt, p15, p2, p3);
            push_op("FMA", "FMSUB 1.5*2.0-3.0 (RDN)", CTRL_FMSUB,  RM_RDN, fmt, p15, p2, p3);
            push_op("FMA", "FNMSUB -(1.5*2)+4.0",     CTRL_FNMSUB, RM_RNE, fmt, p15, p2, p4);
            push_op("FMA", "FNMADD -(1.5*2)-3.0",     CTRL_FNMADD, RM_RNE, fmt, p15, p2, p3);

            // Overflow saturation across all 5 RMs & subnormal product + C
            for (uint8_t rm = 0; rm <= 4; ++rm) {
                push_op("FMA", "FMUL +OVF all RM",  CTRL_FMUL,  rm, fmt, pm, p2, p0);
                push_op("FMA", "FNMADD -OVF all RM",CTRL_FNMADD,rm, fmt, pm, p2, p1);
            }
            // Intermediate product overflow rescued by huge negative C
            push_op("FMA", "FMSUB pm*2 - pm (intermediate OVF)", CTRL_FMSUB, RM_RNE, fmt, pm, p2, pm);
            // Subnormal * 1.5 + min_sub
            push_op("FMA", "FMADD sub*1.5+sub", CTRL_FMADD, RM_RNE, fmt, sb, p15, sb);
        }

        // ====================================================================
        // SUITE 3: DIV_SQRT_Core Full Instruction Coverage via FPU (Single & Double)
        // ====================================================================
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            uint64_t p0 = fmt ? d_p0 : s_p0, n0 = fmt ? d_n0 : s_n0;
            uint64_t p1 = fmt ? d_p1 : s_p1, n1 = fmt ? d_n1 : s_n1;
            uint64_t p2 = fmt ? d_p2 : s_p2, p3 = fmt ? d_p3 : s_p3, p4 = fmt ? d_p4 : s_p4;
            uint64_t pi = fmt ? d_pinf : s_pinf, ni = fmt ? d_ninf : s_ninf;
            uint64_t qn = fmt ? d_qnan : s_qnan, sn = fmt ? d_snan : s_snan;
            uint64_t pm = fmt ? d_pmax : s_pmax, mn = fmt ? d_minn : s_minn, sb = fmt ? d_psub : s_psub;

            // Special cases (3c total FPU)
            push_op("DIV", "FDIV 0/0 -> NV",           CTRL_FDIV,  RM_RNE, fmt, p0, p0);
            push_op("DIV", "FDIV Inf/Inf -> NV",       CTRL_FDIV,  RM_RNE, fmt, pi, ni);
            push_op("DIV", "FDIV 1.0/0 -> +Inf DZ",    CTRL_FDIV,  RM_RNE, fmt, p1, p0);
            push_op("DIV", "FDIV 1.0/-0 -> -Inf DZ",   CTRL_FDIV,  RM_RNE, fmt, p1, n0);
            push_op("DIV", "FDIV +Inf/0 -> +Inf DZ=0", CTRL_FDIV,  RM_RNE, fmt, pi, p0);
            push_op("DIV", "FDIV 0/1.0 -> +0",         CTRL_FDIV,  RM_RNE, fmt, p0, p1);
            push_op("DIV", "FDIV 1.0/Inf -> +0",       CTRL_FDIV,  RM_RNE, fmt, p1, pi);
            push_op("DIV", "FDIV qNaN/1",              CTRL_FDIV,  RM_RNE, fmt, qn, p1);
            push_op("DIV", "FDIV 1/sNaN -> NV",        CTRL_FDIV,  RM_RNE, fmt, p1, sn);
            push_op("DIV", "FSQRT +0 -> +0",           CTRL_FSQRT, RM_RNE, fmt, p0, sn);
            push_op("DIV", "FSQRT -0 -> -0 (no NV)",   CTRL_FSQRT, RM_RNE, fmt, n0, sn);
            push_op("DIV", "FSQRT -1 -> qNaN NV",      CTRL_FSQRT, RM_RNE, fmt, n1, p0);
            push_op("DIV", "FSQRT +Inf -> +Inf",       CTRL_FSQRT, RM_RNE, fmt, pi, sn);
            push_op("DIV", "FSQRT -Inf -> qNaN NV",    CTRL_FSQRT, RM_RNE, fmt, ni, p0);

            // Finite multi-cycle (19c FSQRT.S, 21c FDIV.S, 34c FSQRT.D, 36c FDIV.D)
            push_op("DIV", "FSQRT 4.0 (ignores sNaN B)", CTRL_FSQRT, RM_RNE, fmt, p4, sn);
            push_op("DIV", "FSQRT 2.0 (inexact)",        CTRL_FSQRT, RM_RNE, fmt, p2, p0);
            push_op("DIV", "FSQRT min_sub",              CTRL_FSQRT, RM_RNE, fmt, sb, p0);
            push_op("DIV", "FDIV 1.0/3.0 (inexact)",     CTRL_FDIV,  RM_RNE, fmt, p1, p3);
            push_op("DIV", "FDIV sub/2.0 (gradual UF)",  CTRL_FDIV,  RM_RNE, fmt, mn, p4);
            for (uint8_t rm = 0; rm <= 4; ++rm) {
                push_op("DIV", "FDIV +OVF all RM",  CTRL_FDIV,  rm, fmt, pm, fmt ? double_to_bits(0.5) : float_to_nanbox(0.5f));
                push_op("DIV", "FSQRT 3.0 all RM",  CTRL_FSQRT, rm, fmt, p3, p0);
            }
        }

        // ====================================================================
        // SUITE 4: Top-Level FPU Integration Features
        // ====================================================================
        // 4a. NaN-Boxing Validation & FMV.X.W Bypass
        const uint64_t unboxed_1f   = 0x000000003F800000ULL; // upper32 = 0 (invalid box)
        const uint64_t unboxed_neg  = 0xFFFFFFFEBF800000ULL; // upper32 = 0xFFFFFFFE (1 bit off)
        const uint64_t unboxed_dead = 0x12345678DEADBEEFULL; // arbitrary upper32
        push_op("NANBOX", "FADD.S unboxed A -> qNaN",   CTRL_FADD,      RM_RNE, 0, unboxed_1f, s_p1);
        push_op("NANBOX", "FADD.S unboxed B -> qNaN",   CTRL_FADD,      RM_RNE, 0, s_p1, unboxed_neg);
        push_op("NANBOX", "FMIN.S unboxed A -> nonNaN", CTRL_FMINMAX,   0,      0, unboxed_1f, s_p2);
        push_op("NANBOX", "FEQ.S unboxed A -> 0 NV=0",  CTRL_FCMP,      2,      0, unboxed_1f, s_p1);
        push_op("NANBOX", "FLT.S unboxed A -> 0 NV=1",  CTRL_FCMP,      1,      0, unboxed_1f, s_p1);
        push_op("NANBOX", "FCLASS.S unboxed -> qNaN",   CTRL_FMV_CLASS, 1,      0, unboxed_neg);
        push_op("NANBOX", "FCVT.D.S unboxed -> qNaN",   CTRL_FCVT_SD,   RM_RNE, 1, unboxed_1f, 0, 0, 0, 0);
        push_op("NANBOX", "FCVT.W.S unboxed -> SMAX NV",CTRL_FCVT_F2I,  RM_RNE, 0, unboxed_1f, 0, 0, 0, 0);
        push_op("NANBOX", "FMV.X.W bypasses NaN-box",   CTRL_FMV_CLASS, 0,      0, unboxed_dead);
        push_op("NANBOX", "FMUL.S unboxed A -> qNaN",   CTRL_FMUL,      RM_RNE, 0, unboxed_1f, s_p2);
        push_op("NANBOX", "FMADD.S unboxed C -> qNaN",  CTRL_FMADD,     RM_RNE, 0, s_p1, s_p2, unboxed_neg);
        push_op("NANBOX", "FMUL.S ignores unboxed C",   CTRL_FMUL,      RM_RNE, 0, s_p2, s_p3, unboxed_neg);
        push_op("NANBOX", "FDIV.S unboxed B -> qNaN",   CTRL_FDIV,      RM_RNE, 0, s_p2, unboxed_1f);
        push_op("NANBOX", "FSQRT.S unboxed A -> qNaN",  CTRL_FSQRT,     RM_RNE, 0, unboxed_1f, s_p1);
        push_op("NANBOX", "FSQRT.S ignores unboxed B",  CTRL_FSQRT,     RM_RNE, 0, s_p4, unboxed_1f);

        // 4b. Dynamic Rounding Mode (Funct3_EX == 3'b111 -> frm_in) & Static Override
        for (uint8_t frm = 0; frm <= 4; ++frm) {
            push_op("DYN_RM", "FADD.D DYN frm",  CTRL_FADD,    RM_DYN, 1, double_to_bits(1.0), 0x3CA0000000000000ULL, 0, 0, 0, frm);
            push_op("DYN_RM", "FMADD.S DYN frm", CTRL_FMADD,   RM_DYN, 0, s_p1, s_p1, nanbox32(0x33800000U), 0, 0, frm);
            push_op("DYN_RM", "FDIV.S DYN frm",  CTRL_FDIV,    RM_DYN, 0, s_p1, s_p3, 0, 0, 0, frm);
            push_op("DYN_RM", "FSQRT.S DYN frm", CTRL_FSQRT,   RM_DYN, 0, s_p2, 0,    0, 0, 0, frm);
            push_op("DYN_RM", "FCVT.W.D DYN frm",CTRL_FCVT_F2I,RM_DYN, 1, d_p1_5, 0,  0, 0, 0, frm);
        }
        // Static Funct3 overrides conflicting frm_in
        push_op("DYN_RM", "Static RTZ overrides frm=RUP (FADD)", CTRL_FADD, RM_RTZ, 1, d_pmax, d_pmax, 0, 0, 0, RM_RUP);
        push_op("DYN_RM", "Static RDN overrides frm=RUP (FMUL)", CTRL_FMUL, RM_RDN, 0, s_pmax, s_p2,   0, 0, 0, RM_RUP);
        push_op("DYN_RM", "Static RUP overrides frm=RTZ (FDIV)", CTRL_FDIV, RM_RUP, 0, s_p1,   s_p3,   0, 0, 0, RM_RTZ);

        // 4c. Back-to-Back Cross-Core Dispatch (Zero Idle Bubbles)
        push_op("XCORE", "B2B ACU->FMA->DIV: FADD.D",   CTRL_FADD,   RM_RNE, 1, d_p1_5, d_p3);
        push_op("XCORE", "B2B ACU->FMA->DIV: FMADD.D",  CTRL_FMADD,  RM_RNE, 1, d_p2, d_p3, d_p1_5);
        push_op("XCORE", "B2B ACU->FMA->DIV: FDIV.S",   CTRL_FDIV,   RM_RNE, 0, s_p3, s_p2);
        push_op("XCORE", "B2B DIV->ACU->FMA: FCLASS.D", CTRL_FMV_CLASS, 1,   1, d_n7_5);
        push_op("XCORE", "B2B ACU->DIV->FMA: FSQRT.D",  CTRL_FSQRT,  RM_RNE, 1, d_p4);
        push_op("XCORE", "B2B DIV->FMA->ACU: FNMADD.S", CTRL_FNMADD, RM_RNE, 0, s_p2, s_p3, s_p1);
        push_op("XCORE", "B2B FMA->ACU: FCVT.S.D",      CTRL_FCVT_SD,RM_RNE, 0, d_p1_5, 0, 0, 0, 1);

        // 4d. Downstream stall_mem Hold in WRITE_BACK (All 3 Sub-Cores)
        push_op("STALL_MEM", "ACU fast-path + 3c stall_mem", CTRL_FSGNJ,  1,      1, d_p1_5, d_n7_5, 0, 0, 0, RM_RNE, 3);
        push_op("STALL_MEM", "ACU 9c FADD + 4c stall_mem",   CTRL_FADD,   RM_RNE, 1, d_p1_5, d_p3,   0, 0, 0, RM_RNE, 4);
        push_op("STALL_MEM", "FMA 12c FMADD + 3c stall_mem", CTRL_FMADD,  RM_RNE, 1, d_p1_5, d_p2,   d_p3, 0, 0, RM_RNE, 3);
        push_op("STALL_MEM", "DIV 21c FDIV.S + 5c stall_mem",CTRL_FDIV,   RM_RNE, 0, s_p1,   s_p3,   0, 0, 0, RM_RNE, 5);
        push_op("STALL_MEM", "DIV 34c FSQRT.D + 2c stall_mem",CTRL_FSQRT, RM_RNE, 1, d_p2,   0,      0, 0, 0, RM_RNE, 2);

        // 4e. Boundary Operand Latch Isolation (Mutate EX Inputs While fpu_stall == 1)
        push_op("ISOLATE", "ACU FADD.D boundary isolation",  CTRL_FADD,  RM_RNE, 1, d_p1_5, d_p3, 0,    0, 0, RM_RNE, 1, true);
        push_op("ISOLATE", "FMA FMADD.D boundary isolation", CTRL_FMADD, RM_RNE, 1, d_p2,   d_p3, d_p4, 0, 0, RM_RNE, 1, true);
        push_op("ISOLATE", "DIV FDIV.D boundary isolation",  CTRL_FDIV,  RM_RNE, 1, d_p3,   d_p2, 0,    0, 0, RM_RNE, 1, true);
        push_op("ISOLATE", "DIV FSQRT.S boundary isolation", CTRL_FSQRT, RM_RNE, 0, s_p4,   0,    0,    0, 0, RM_RNE, 0, true);

        // 4f. Asynchronous Reset Mid-Execution Recovery (All 3 Sub-Cores)
        push_op("MID_RST", "Mid-reset ACU FADD.D (2c)",  CTRL_FADD,  RM_RNE, 1, d_p1_5, d_p3, 0,    0, 0, RM_RNE, 0, false, true, 2);
        push_op("MID_RST", "Post-reset ACU FADD.D",      CTRL_FADD,  RM_RNE, 1, d_p2,   d_p4);
        push_op("MID_RST", "Mid-reset FMA FMADD.D (3c)", CTRL_FMADD, RM_RNE, 1, d_p1_5, d_p2, d_p3, 0, 0, RM_RNE, 0, false, true, 3);
        push_op("MID_RST", "Post-reset FMA FMADD.D",     CTRL_FMADD, RM_RNE, 1, d_p2,   d_p3, d_p4);
        push_op("MID_RST", "Mid-reset DIV FDIV.D (10c)", CTRL_FDIV,  RM_RNE, 1, d_p1,   d_p3, 0,    0, 0, RM_RNE, 0, false, true, 10);
        push_op("MID_RST", "Post-reset DIV FSQRT.D",     CTRL_FSQRT, RM_RNE, 1, d_p4);

        push_idle("Idle before seeded random mixed-core suite");

        // ====================================================================
        // SUITE 5: Seeded Constrained-Random Mixed-Core Regression (400 Ops)
        // ====================================================================
        const std::vector<uint8_t> all_ctrls = {
            CTRL_FADD, CTRL_FSUB, CTRL_FMUL, CTRL_FDIV, CTRL_FSGNJ,
            CTRL_FMINMAX, CTRL_FCVT_SD, CTRL_FSQRT, CTRL_FMADD, CTRL_FMSUB,
            CTRL_FNMSUB, CTRL_FNMADD, CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FCVT_I2F,
            CTRL_FMV_CLASS, CTRL_FMV_I2F
        };

        for (int i = 0; i < 400; ++i) {
            uint8_t ctrl = all_ctrls[rng() % all_ctrls.size()];
            uint8_t fmt  = (uint8_t)(rng() & 1U);
            uint8_t rs2s = (uint8_t)(rng() & 1U);
            uint8_t f3   = 0;
            uint8_t frm  = (uint8_t)(rng() % 5U);

            if (ctrl == CTRL_FSGNJ || ctrl == CTRL_FCMP) {
                f3 = (uint8_t)(rng() % 3U);
            } else if (ctrl == CTRL_FMINMAX) {
                f3 = (uint8_t)(rng() % 2U);
            } else if (ctrl == CTRL_FMV_CLASS) {
                f3 = (uint8_t)(rng() % 2U);
                if (f3 == 0) fmt = 0; // FMV.X.W is Single
            } else if (ctrl == CTRL_FMV_I2F) {
                f3 = 0; fmt = 0;
            } else if (ctrl == CTRL_FCVT_SD) {
                rs2s = fmt ^ 1U; // FCVT.S.D (fmt=0, rs2s=1) or FCVT.D.S (fmt=1, rs2s=0)
                f3 = (rng() % 3 == 0) ? RM_DYN : (uint8_t)(rng() % 5U);
            } else {
                // Arithmetic/conversion ops: 33% dynamic rounding mode (Funct3 == 7)
                f3 = (rng() % 3 == 0) ? RM_DYN : (uint8_t)(rng() % 5U);
            }

            uint8_t src_fmt_a = (ctrl == CTRL_FCVT_SD) ? rs2s : fmt;
            uint64_t a = src_fmt_a ? rand_fp64(rng) : rand_fp32_boxed(rng, true);
            uint64_t b = fmt       ? rand_fp64(rng) : rand_fp32_boxed(rng, true);
            uint64_t c = fmt       ? rand_fp64(rng) : rand_fp32_boxed(rng, true);
            uint32_t rs1_i = rng();

            uint32_t wb_stall = (rng() % 8 == 0) ? (1U + (rng() % 3U)) : 0U;
            bool mutate = (rng() % 10 == 0);

            std::ostringstream oss;
            oss << "Rand[" << i << "] " << core_tag_3(ctrl);
            push_op("RANDOM", oss.str(), ctrl, f3, fmt, a, b, c, rs1_i, rs2s, frm, wb_stall, mutate);

            if (i % 37 == 0) {
                push_idle("Random inter-op idle bubble");
            }
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    FPU_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Unified Golden Model for FPU + All 3 Sub-Cores)
// ============================================================================
struct FailureRecord {
    uint64_t    seq_id;
    uint64_t    cycle;
    std::string core;
    std::string op;
    uint8_t     ctrl, f3, fmt, rm, rs2s;
    uint64_t    a, b, c;
    uint32_t    rs1_i;
    uint64_t    exp_res, got_res;
    uint8_t     exp_flags, got_flags;
    uint64_t    exp_lat, got_lat;
};

class FPU_Checker {
public:
    std::map<uint64_t, FPU_InTx> pending_in;
    int total_checked = 0;
    int pass_count = 0;
    int fail_count = 0;
    int protocol_fail_count = 0;
    int wb_stall_checks = 0;

    std::map<std::string, int> core_pass_counts;
    std::map<std::string, int> core_fail_counts;
    std::map<std::string, int> op_pass_counts;
    std::map<std::string, int> op_fail_counts;
    std::vector<FailureRecord> failures;

    static GoldenResult compute_golden(const FPU_InTx& tx) {
        uint8_t ctrl = tx.FPUCtrl & 0x1FU;
        uint8_t f3   = tx.Funct3_EX & 0x7U;
        uint8_t fmt  = tx.fmt_EX & 0x1U;
        uint8_t rs2s = tx.rs2_subop_EX & 0x1U;
        uint8_t rm   = (f3 == RM_DYN) ? (tx.frm_in & 0x7U) : f3;
        uint8_t src_fmt_a = (ctrl == CTRL_FCVT_SD) ? rs2s : fmt;

        FpUnpacked opA = unpack_fp_golden(tx.SR_A_fp_EX, src_fmt_a);
        FpUnpacked opB = unpack_fp_golden(tx.SR_B_fp_EX, fmt);
        FpUnpacked opC = unpack_fp_golden(tx.SR_C_fp_EX, fmt);
        uint32_t raw_a_lo = (uint32_t)(tx.SR_A_fp_EX & 0xFFFFFFFFULL);

        GoldenResult sub{};
        if (is_fma_ctrl(ctrl)) {
            sub = golden_fma_subcore(ctrl, fmt, rm, opA, opB, opC);
        } else if (is_div_ctrl(ctrl)) {
            sub = golden_div_subcore(ctrl, fmt, rm, opA, opB);
        } else {
            sub = golden_acu_subcore(ctrl, f3, fmt, rm, rs2s, raw_a_lo, tx.rs1_int_EX, opA, opB);
        }
        // Top-level FPU adds 2 cycles (IDLE boundary latch + LAUNCH -> WRITE_BACK register)
        sub.expected_latency += 2ULL;
        return sub;
    }

    void write_input(const FPU_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    void on_reset() {
        pending_in.clear();
    }

    void record_protocol_error(uint64_t cycle, const std::string& msg) {
        fail_count++;
        protocol_fail_count++;
        std::cerr << "[PROTOCOL-FAIL] Cycle " << cycle << ": " << msg << "\n";
    }

    std::string write_output(const FPU_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            protocol_fail_count++;
            std::cerr << "[CHECKER-FAIL] Output observed for unknown seq_id=" << out_tx.seq_id << "\n";
            return "FAIL (Unknown SeqID)";
        }

        const FPU_InTx& in_tx = it->second;
        GoldenResult exp = compute_golden(in_tx);
        total_checked++;

        bool res_ok   = (out_tx.fpu_result_EX == exp.result);
        bool flags_ok = ((out_tx.fpu_flags_EX & 0x1FU) == (exp.fflags & 0x1FU));
        bool lat_ok   = (out_tx.latency_cycles == exp.expected_latency);

        std::string core_k = core_tag_3(in_tx.FPUCtrl);
        std::string op_k   = op_mnemonic_8(in_tx.FPUCtrl, in_tx.Funct3_EX, in_tx.fmt_EX, in_tx.rs2_subop_EX);
        while (!op_k.empty() && op_k.back() == ' ') op_k.pop_back();

        std::ostringstream verdict;
        if (res_ok && flags_ok && lat_ok) {
            pass_count++;
            core_pass_counts[core_k]++;
            op_pass_counts[op_k]++;
            verdict << "COMPLETE (" << out_tx.latency_cycles << "c) -> PASS";
        } else {
            fail_count++;
            core_fail_counts[core_k]++;
            op_fail_counts[op_k]++;
            verdict << "FAIL [exp=" << hex64(exp.result)
                    << " got=" << hex64(out_tx.fpu_result_EX)
                    << " exp_f=" << fflags_str(exp.fflags)
                    << " got_f=" << fflags_str(out_tx.fpu_flags_EX)
                    << " exp_lat=" << exp.expected_latency << "c"
                    << " got_lat=" << out_tx.latency_cycles << "c]";
            uint8_t rm = (in_tx.Funct3_EX == RM_DYN) ? in_tx.frm_in : in_tx.Funct3_EX;
            failures.push_back({
                in_tx.seq_id, out_tx.complete_cycle, core_k, op_k,
                in_tx.FPUCtrl, in_tx.Funct3_EX, in_tx.fmt_EX, rm, in_tx.rs2_subop_EX,
                in_tx.SR_A_fp_EX, in_tx.SR_B_fp_EX, in_tx.SR_C_fp_EX, in_tx.rs1_int_EX,
                exp.result, out_tx.fpu_result_EX, exp.fflags, out_tx.fpu_flags_EX,
                exp.expected_latency, out_tx.latency_cycles
            });
            std::cerr << "[CHECKER-FAIL] SEQ#" << in_tx.seq_id << " (" << core_k << " " << op_k
                      << "): " << verdict.str() << "\n";
        }
        pending_in.erase(it);
        return verdict.str();
    }
};

// ============================================================================
// 2. DRIVER: Assigns seq_id & Drives DUT Input Pins Per Documented Protocol
// ============================================================================
class FPU_Driver {
public:
    VFPU_dv* dut;
    uint64_t next_seq_id = 1;
    bool     tx_in_flight = false;
    uint32_t cycs_in_flight = 0;
    uint32_t wb_stall_rem = 0;
    bool     in_wb = false;
    FPU_InTx current_tx;

    explicit FPU_Driver(VFPU_dv* d) : dut(d) {}

    void drive_reset() {
        dut->reset        = 1;
        dut->SR_A_fp_EX   = 0;
        dut->SR_B_fp_EX   = 0;
        dut->SR_C_fp_EX   = 0;
        dut->rs1_int_EX   = 0;
        dut->FPUCtrl      = CTRL_INVALID;
        dut->Funct3_EX    = 0;
        dut->fmt_EX       = 0;
        dut->rs2_subop_EX = 0;
        dut->frm_in       = 0;
        dut->stall_mem    = 0;
        tx_in_flight      = false;
        cycs_in_flight    = 0;
        wb_stall_rem      = 0;
        in_wb             = false;
        current_tx        = FPU_InTx{};
    }

    bool drive_cycle(FPU_Generator& gen, uint64_t cycle_num) {
        // Mid-execution async reset injection
        if (tx_in_flight && current_tx.inject_mid_reset &&
            cycs_in_flight >= current_tx.reset_after_cycs) {
            drive_reset();
            return true;
        }

        dut->reset = 0;

        if (!tx_in_flight) {
            if (!gen.has_next()) {
                dut->SR_A_fp_EX   = 0;
                dut->SR_B_fp_EX   = 0;
                dut->SR_C_fp_EX   = 0;
                dut->rs1_int_EX   = 0;
                dut->FPUCtrl      = CTRL_INVALID;
                dut->Funct3_EX    = 0;
                dut->fmt_EX       = 0;
                dut->rs2_subop_EX = 0;
                dut->frm_in       = 0;
                dut->stall_mem    = 0;
                return false;
            }
            current_tx = gen.next();
            current_tx.start_cycle = cycle_num;
            if (current_tx.FPUCtrl != CTRL_INVALID) {
                current_tx.seq_id = next_seq_id++;
                tx_in_flight      = true;
                cycs_in_flight    = 0;
                wb_stall_rem      = current_tx.wb_stall_cycles;
                in_wb             = false;
            } else {
                current_tx.seq_id = 0;
                tx_in_flight      = false;
            }
            dut->SR_A_fp_EX   = current_tx.SR_A_fp_EX;
            dut->SR_B_fp_EX   = current_tx.SR_B_fp_EX;
            dut->SR_C_fp_EX   = current_tx.SR_C_fp_EX;
            dut->rs1_int_EX   = current_tx.rs1_int_EX;
            dut->FPUCtrl      = current_tx.FPUCtrl;
            dut->Funct3_EX    = current_tx.Funct3_EX;
            dut->fmt_EX       = current_tx.fmt_EX;
            dut->rs2_subop_EX = current_tx.rs2_subop_EX;
            dut->frm_in       = current_tx.frm_in;
            dut->stall_mem    = 0;
        } else {
            // Transaction is in LAUNCH, BUSY, or WRITE_BACK
            if (current_tx.mutate_on_stall && !in_wb) {
                // Intentionally perturb EX inputs while FPU is stalled to verify boundary latching
                uint64_t junk = 0xA5A5A5A55A5A5A5AULL ^ (cycle_num * 0x9E3779B97F4A7C15ULL);
                dut->SR_A_fp_EX   = junk;
                dut->SR_B_fp_EX   = ~junk;
                dut->SR_C_fp_EX   = junk ^ 0x123456789ABCDEF0ULL;
                dut->rs1_int_EX   = (uint32_t)junk;
                dut->FPUCtrl      = CTRL_INVALID;
                dut->Funct3_EX    = (uint8_t)(cycle_num & 7U);
                dut->fmt_EX       = current_tx.fmt_EX ^ 1U;
                dut->rs2_subop_EX = current_tx.rs2_subop_EX ^ 1U;
                dut->frm_in       = (uint8_t)((cycle_num + 2U) % 5U);
            } else {
                dut->SR_A_fp_EX   = current_tx.SR_A_fp_EX;
                dut->SR_B_fp_EX   = current_tx.SR_B_fp_EX;
                dut->SR_C_fp_EX   = current_tx.SR_C_fp_EX;
                dut->rs1_int_EX   = current_tx.rs1_int_EX;
                dut->FPUCtrl      = current_tx.FPUCtrl;
                dut->Funct3_EX    = current_tx.Funct3_EX;
                dut->fmt_EX       = current_tx.fmt_EX;
                dut->rs2_subop_EX = current_tx.rs2_subop_EX;
                dut->frm_in       = current_tx.frm_in;
            }
            dut->stall_mem = 0;
        }
        return true;
    }

    // Called after combinational eval() to apply stall_mem when DUT enters WRITE_BACK
    void update_stall_mem_post_eval() {
        if (dut->reset) {
            dut->stall_mem = 0;
            return;
        }
        if (tx_in_flight && dut->fpu_valid) {
            in_wb = true;
            dut->stall_mem = (wb_stall_rem > 0) ? 1 : 0;
        } else {
            dut->stall_mem = 0;
        }
    }

    void on_cycle_end() {
        if (dut->reset) {
            tx_in_flight = false;
            return;
        }
        if (tx_in_flight) {
            cycs_in_flight++;
            if (dut->fpu_valid) {
                if (wb_stall_rem > 0) {
                    wb_stall_rem--;
                } else {
                    tx_in_flight = false;
                    in_wb = false;
                }
            }
        }
    }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Observes ONLY const VFPU_dv* dut pins)
// ============================================================================
class FPU_InMonitor {
public:
    const VFPU_dv* dut;
    uint64_t mon_seq_id = 0;
    bool     in_flight = false;
    bool     new_launch_this_cycle = false;
    FPU_InTx latched_tx;

    explicit FPU_InMonitor(const VFPU_dv* d) : dut(d) {}

    FPU_InTx sample(uint64_t cycle_num, FPU_Checker& checker) {
        new_launch_this_cycle = false;
        FPU_InTx s{};
        s.SR_A_fp_EX   = dut->SR_A_fp_EX;
        s.SR_B_fp_EX   = dut->SR_B_fp_EX;
        s.SR_C_fp_EX   = dut->SR_C_fp_EX;
        s.rs1_int_EX   = dut->rs1_int_EX;
        s.FPUCtrl      = dut->FPUCtrl & 0x1FU;
        s.Funct3_EX    = dut->Funct3_EX & 0x7U;
        s.fmt_EX       = dut->fmt_EX & 0x1U;
        s.rs2_subop_EX = dut->rs2_subop_EX & 0x1U;
        s.frm_in       = dut->frm_in & 0x7U;

        if (dut->reset) {
            if (in_flight) checker.on_reset();
            in_flight = false;
            s.seq_id = 0;
            s.start_cycle = cycle_num;
            return s;
        }

        if (!in_flight) {
            if (s.FPUCtrl != CTRL_INVALID) {
                mon_seq_id++;
                in_flight = true;
                new_launch_this_cycle = true;
                s.seq_id = mon_seq_id;
                s.start_cycle = cycle_num;
                latched_tx = s;
                checker.write_input(s);
                // Documented rule: fpu_stall MUST assert combinationally in IDLE when FPUCtrl != FPU_INVALID
                if (!dut->fpu_stall) {
                    checker.record_protocol_error(cycle_num, "fpu_stall not asserted on IDLE launch");
                }
            } else {
                s.seq_id = 0;
                s.start_cycle = cycle_num;
                if (dut->fpu_stall) {
                    checker.record_protocol_error(cycle_num, "fpu_stall asserted while IDLE with FPU_INVALID");
                }
            }
        } else {
            // Return latched boundary transaction for trace/reporting
            s = latched_tx;
        }
        return s;
    }

    void on_wb_released() {
        in_flight = false;
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Observes ONLY const VFPU_dv* dut pins)
// ============================================================================
class FPU_OutMonitor {
public:
    const VFPU_dv* dut;
    bool     wb_active = false;
    uint64_t wb_latched_res = 0;
    uint8_t  wb_latched_flags = 0;

    explicit FPU_OutMonitor(const VFPU_dv* d) : dut(d) {}

    struct SampleResult {
        bool        completed_first_wb = false;
        bool        held_wb = false;
        bool        released_wb = false;
        FPU_OutTx   out_tx{};
        std::string verdict;
    };

    SampleResult sample(uint64_t cycle_num, const FPU_InTx& in_tx, bool in_flight,
                        FPU_Checker& checker) {
        SampleResult res{};
        res.out_tx.fpu_result_EX = dut->fpu_result_EX;
        res.out_tx.fpu_stall     = dut->fpu_stall;
        res.out_tx.fpu_valid     = dut->fpu_valid;
        res.out_tx.fpu_flags_EX  = dut->fpu_flags_EX & 0x1FU;

        if (dut->reset) {
            wb_active = false;
            if (dut->fpu_valid) {
                checker.record_protocol_error(cycle_num, "fpu_valid asserted during reset");
            }
            return res;
        }

        if (!in_flight) {
            wb_active = false;
            if (dut->fpu_valid) {
                checker.record_protocol_error(cycle_num, "Spurious fpu_valid when no op in flight");
            }
            return res;
        }

        if (dut->fpu_valid) {
            if (dut->fpu_stall) {
                checker.record_protocol_error(cycle_num, "fpu_stall asserted simultaneously with fpu_valid in WRITE_BACK");
            }
            if (!wb_active) {
                // First cycle in WRITE_BACK -> check result, flags, and latency
                wb_active        = true;
                wb_latched_res   = res.out_tx.fpu_result_EX;
                wb_latched_flags = res.out_tx.fpu_flags_EX;
                res.completed_first_wb     = true;
                res.out_tx.seq_id          = in_tx.seq_id;
                res.out_tx.complete_cycle  = cycle_num;
                res.out_tx.latency_cycles  = (cycle_num - in_tx.start_cycle) + 1ULL;
                res.verdict                = checker.write_output(res.out_tx);
            } else {
                // Subsequent cycle held in WRITE_BACK due to stall_mem
                res.held_wb = true;
                checker.wb_stall_checks++;
                if (res.out_tx.fpu_result_EX != wb_latched_res ||
                    res.out_tx.fpu_flags_EX  != wb_latched_flags) {
                    checker.record_protocol_error(cycle_num, "fpu_result_EX/fpu_flags_EX mutated during stall_mem WRITE_BACK hold");
                }
            }
            if (!dut->stall_mem) {
                res.released_wb = true;
                wb_active = false;
            }
        } else {
            // In IDLE(launch), LAUNCH, or BUSY
            if (!dut->fpu_stall) {
                checker.record_protocol_error(cycle_num, "fpu_stall deasserted before WRITE_BACK");
            }
        }
        return res;
    }
};

// ============================================================================
// Cycle-Collapsed Aligned Trace Logger (Strict Column Alignment)
// ============================================================================
// Column widths (including 1 leading + 1 trailing space between '|' bars):
//   Cycle   : 11  (" 1234..5678" -> 9 chars + 2 spaces)
//   SeqID   : 10  (" SEQ#0001 "  -> 8 chars + 2 spaces)
//   Core    :  5  (" ACU "       -> 3 chars + 2 spaces)
//   Op      : 10  (" FNMSUB.D "  -> 8 chars + 2 spaces)
//   RM      :  5  (" RNE "       -> 3 chars + 2 spaces)
//   SR_A    : 20  (" 0x0000000000000000 " -> 18 chars + 2 spaces)
//   SR_B/C  : 20  (" 0x0000000000000000 " -> 18 chars + 2 spaces)
//   Result  : 20  (" 0x0000000000000000 " -> 18 chars + 2 spaces)
//   Flags   :  7  (" VZOUX "     -> 5 chars + 2 spaces)
//   Event & Verdict : free-form
class FPU_TraceLogger {
public:
    std::ofstream ofs;
    bool        run_active = false;
    uint64_t    run_start = 0, run_end = 0;
    std::string run_seq, run_core, run_op, run_rm, run_a, run_b, run_res, run_fl, run_tag;

    void open(const std::string& path, uint32_t seed) {
        ofs.open(path);
        ofs << "==============================================================================================================================================\n";
        ofs << " FPU Top-Level Layered Black-Box Verification Trace (Cycle-Collapsed)\n";
        ofs << " Spec Sources : docs/rtl_docs_db/Execute/FPU.json (+ ACU_Core, FMA_Core, DIV_SQRT_Core)\n";
        ofs << " Testbench    : verif/Execute/FPU/FPU_tb.cpp\n";
        ofs << " Test Seed    : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << " Repro Command: python3 .agents/skills/verilator-dv/scripts/dv_manager.py run FPU --seed 0x"
            << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed << std::dec << "\n";
        ofs << "==============================================================================================================================================\n";
        ofs << "   Cycle   |  SeqID   |Core |    Op    | RM  |     SR_A / rs1     |       SR_B         |       Result       | Flags | Event & Verdict\n";
        ofs << "-----------+----------+-----+----------+-----+--------------------+--------------------+--------------------+-------+-------------------------\n";
    }

    static std::string fmt_cycle_9(uint64_t s, uint64_t e) {
        std::ostringstream oss;
        if (s == e) oss << s;
        else        oss << s << ".." << e;
        std::string str = oss.str();
        if (str.size() < 9) str = std::string(9 - str.size(), ' ') + str;
        return str;
    }

    static std::string fmt_seq_8(uint64_t seq_id, const char* special = nullptr) {
        if (special) {
            std::string s(special);
            if (s.size() < 8) s = std::string(8 - s.size(), ' ') + s;
            return s.substr(0, 8);
        }
        char buf[16];
        std::snprintf(buf, sizeof(buf), "SEQ#%04llu", (unsigned long long)seq_id);
        return std::string(buf);
    }

    static std::string pad18(const std::string& s) {
        if (s.size() >= 18) return s.substr(0, 18);
        return std::string(18 - s.size(), ' ') + s;
    }

    void flush_run() {
        if (!run_active) return;
        uint64_t cnt = (run_end - run_start) + 1ULL;
        ofs << " " << fmt_cycle_9(run_start, run_end)
            << " | " << run_seq
            << " | " << run_core
            << " | " << run_op
            << " | " << run_rm
            << " | " << run_a
            << " | " << run_b
            << " | " << run_res
            << " | " << run_fl
            << " | " << run_tag << " (" << cnt << "c)\n";
        run_active = false;
    }

    void log_collapsible(uint64_t cycle, const std::string& seq, const std::string& core,
                         const std::string& op, const std::string& rm,
                         const std::string& a, const std::string& b,
                         const std::string& res, const std::string& fl,
                         const std::string& tag) {
        if (run_active && cycle == run_end + 1 &&
            run_seq == seq && run_core == core && run_op == op && run_rm == rm &&
            run_a == a && run_b == b && run_res == res && run_fl == fl && run_tag == tag) {
            run_end = cycle;
            return;
        }
        flush_run();
        run_active = true;
        run_start = run_end = cycle;
        run_seq = seq; run_core = core; run_op = op; run_rm = rm;
        run_a = a; run_b = b; run_res = res; run_fl = fl; run_tag = tag;
    }

    void log_event(uint64_t cycle, const std::string& seq, const std::string& core,
                   const std::string& op, const std::string& rm,
                   const std::string& a, const std::string& b,
                   const std::string& res, const std::string& fl,
                   const std::string& event_str) {
        flush_run();
        ofs << " " << fmt_cycle_9(cycle, cycle)
            << " | " << seq
            << " | " << core
            << " | " << op
            << " | " << rm
            << " | " << a
            << " | " << b
            << " | " << res
            << " | " << fl
            << " | " << event_str << "\n";
    }

    void close(int checked, int passed, int failed, int proto_fails, int wb_holds) {
        flush_run();
        ofs << "==============================================================================================================================================\n";
        ofs << " Summary: Checked=" << checked << "  Passed=" << passed << "  Failed=" << failed
            << "  ProtocolErrors=" << proto_fails << "  WBStallHoldChecks=" << wb_holds << "\n";
        ofs << "==============================================================================================================================================\n";
        ofs.close();
    }
};

// ============================================================================
// Main Simulation Harness
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    uint32_t seed = 0;
    bool seed_provided = false;
    bool vcd_trace = false;
    std::string trace_file_path = "../FPU.trace";

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--trace" || arg == "--vcd") {
            vcd_trace = true;
        } else if (arg == "--trace-file" && i + 1 < argc) {
            trace_file_path = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
            seed_provided = true;
        }
    }
    if (!seed_provided) {
        std::random_device rd;
        seed = rd();
        if (seed == 0) seed = 1;
    }

    VFPU_dv* dut = new VFPU_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("FPU_waveform.vcd");
    }

    FPU_Generator   gen;
    FPU_Driver      drv(dut);
    FPU_InMonitor   in_mon(dut);
    FPU_OutMonitor  out_mon(dut);
    FPU_Checker     chk;
    FPU_TraceLogger logger;

    gen.generate(seed);
    logger.open(trace_file_path, seed);

    uint64_t sim_time = 0;
    uint64_t cycle = 0;
    const uint64_t MAX_CYCLES = 200000;

    auto tick_clock = [&]() {
        // Rising edge
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time);
        sim_time += 5;
        // Falling edge
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time);
        sim_time += 5;
    };

    dut->clk = 0;
    // Initial 3-cycle async reset
    for (int r = 0; r < 3; ++r) {
        drv.drive_reset();
        dut->eval();
        in_mon.sample(cycle, chk);
        out_mon.sample(cycle, FPU_InTx{}, false, chk);
        logger.log_collapsible(cycle, "  RESET ", "---", "RESET   ", "---",
                               FPU_TraceLogger::pad18("-"), FPU_TraceLogger::pad18("-"),
                               FPU_TraceLogger::pad18("-"), "-----", "DUT Reset asserted");
        tick_clock();
        cycle++;
    }

    int drain_idle = 0;
    while (cycle < MAX_CYCLES) {
        bool active = drv.drive_cycle(gen, cycle);
        dut->eval();
        drv.update_stall_mem_post_eval();
        dut->eval();

        FPU_InTx in_tx = in_mon.sample(cycle, chk);
        auto out_res   = out_mon.sample(cycle, in_tx, in_mon.in_flight, chk);

        // Format trace fields from passive monitors only
        const std::string dash18 = FPU_TraceLogger::pad18("-");
        if (dut->reset) {
            logger.log_collapsible(cycle, "  RESET ", "---", "RESET   ", "---",
                                   dash18, dash18, dash18, "-----", "Mid-op Async Reset");
        } else if (!in_mon.in_flight) {
            logger.log_collapsible(cycle, "   IDLE ", "---", "IDLE    ", "---",
                                   dash18, dash18, dash18, "-----", "IDLE");
        } else {
            uint8_t ctrl = in_tx.FPUCtrl;
            uint8_t rm   = (in_tx.Funct3_EX == RM_DYN) ? in_tx.frm_in : in_tx.Funct3_EX;
            std::string seq_s  = FPU_TraceLogger::fmt_seq_8(in_tx.seq_id);
            std::string core_s = core_tag_3(ctrl);
            std::string op_s   = op_mnemonic_8(ctrl, in_tx.Funct3_EX, in_tx.fmt_EX, in_tx.rs2_subop_EX);
            std::string rm_s   = op_uses_rm(ctrl) ? rm_name_3(rm) : "---";
            std::string a_s    = op_uses_rs1_int(ctrl) ? hex32_pad18(in_tx.rs1_int_EX) : hex64(in_tx.SR_A_fp_EX);
            std::string b_s    = op_uses_opB(ctrl) ? hex64(in_tx.SR_B_fp_EX) : dash18;

            if (in_mon.new_launch_this_cycle) {
                std::ostringstream ev;
                ev << "LAUNCH";
                if (op_uses_opC(ctrl)) ev << " [C=" << hex64(in_tx.SR_C_fp_EX) << "]";
                if (in_tx.Funct3_EX == RM_DYN) ev << " [DYN->frm=" << rm_name_3(in_tx.frm_in) << "]";
                logger.log_event(cycle, seq_s, core_s, op_s, rm_s, a_s, b_s, dash18, "-----", ev.str());
            } else if (out_res.completed_first_wb) {
                std::string res_s = hex64(out_res.out_tx.fpu_result_EX);
                std::string fl_s  = fflags_str(out_res.out_tx.fpu_flags_EX);
                std::string ev    = out_res.verdict + (dut->stall_mem ? " [WB_HOLD]" : "");
                logger.log_event(cycle, seq_s, core_s, op_s, rm_s, a_s, b_s, res_s, fl_s, ev);
            } else if (out_res.held_wb) {
                std::string res_s = hex64(out_res.out_tx.fpu_result_EX);
                std::string fl_s  = fflags_str(out_res.out_tx.fpu_flags_EX);
                logger.log_collapsible(cycle, seq_s, core_s, op_s, rm_s, dash18, dash18, res_s, fl_s,
                                       "WRITE_BACK held (stall_mem=1)");
            } else {
                logger.log_collapsible(cycle, seq_s, core_s, op_s, rm_s, dash18, dash18, dash18, "-----",
                                       "STALLED (fpu_stall=1)");
            }
        }

        if (out_res.released_wb) {
            in_mon.on_wb_released();
        }

        drv.on_cycle_end();
        tick_clock();
        cycle++;

        if (!active && !in_mon.in_flight) {
            drain_idle++;
            if (drain_idle >= 3) break;
        } else {
            drain_idle = 0;
        }
    }

    if (!chk.pending_in.empty()) {
        chk.fail_count += (int)chk.pending_in.size();
        std::cerr << "[TIMEOUT-FAIL] " << chk.pending_in.size()
                  << " pending FPU transactions never completed!\n";
    }

    logger.close(chk.total_checked, chk.pass_count, chk.fail_count,
                 chk.protocol_fail_count, chk.wb_stall_checks);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " FPU Layered Black-Box DV Summary (All 3 Sub-Cores)\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed          : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Total Cycles       : " << cycle << "\n";
    std::cout << " Sequences Verified : " << chk.total_checked << "\n";
    std::cout << " Passed             : " << chk.pass_count << "\n";
    std::cout << " Failed             : " << chk.fail_count << "\n";
    std::cout << " Protocol Errors    : " << chk.protocol_fail_count << "\n";
    std::cout << " WB Stall Checks    : " << chk.wb_stall_checks << "\n";
    std::cout << " Sub-Core Breakdown : ACU=" << chk.core_pass_counts["ACU"] << "/" << (chk.core_pass_counts["ACU"] + chk.core_fail_counts["ACU"])
              << "  FMA=" << chk.core_pass_counts["FMA"] << "/" << (chk.core_pass_counts["FMA"] + chk.core_fail_counts["FMA"])
              << "  DIV=" << chk.core_pass_counts["DIV"] << "/" << (chk.core_pass_counts["DIV"] + chk.core_fail_counts["DIV"]) << "\n";
    std::cout << " Trace File         : verif/Execute/FPU/FPU.trace\n";
    std::cout << "========================================================\n";

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
