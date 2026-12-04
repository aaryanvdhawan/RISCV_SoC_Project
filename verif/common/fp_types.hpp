// ============================================================================
// verif/common/fp_types.hpp
// Shared RV32FD IEEE-754 Types, fp_data_t Packing (VlWide<3>), Formatting,
// Random FP Operand Generators, & 256-Bit Exact Arithmetic Helpers
//
// Strictly derived from docs/rtl_docs_db/Execute/{FPU,ACU_Core,FMA_Core,
// DIV_SQRT_Core}.json and IEEE-754-2008 / RISC-V F/D Specifications.
// ============================================================================
#ifndef VERIF_COMMON_FP_TYPES_HPP
#define VERIF_COMMON_FP_TYPES_HPP

#include <verilated.h>

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "dv_rand.hpp"

namespace dv {
namespace fp {

// ----------------------------------------------------------------------------
// Documented FPU Control, Rounding Mode & Exception Flag Encodings
// ----------------------------------------------------------------------------
enum FPU_Ctrl : uint8_t {
    CTRL_FADD      = 0b00000,
    CTRL_FSUB      = 0b00001,
    CTRL_FMUL      = 0b00010,
    CTRL_FDIV      = 0b00011,
    CTRL_FSGNJ     = 0b00100,
    CTRL_FMINMAX   = 0b00101,
    CTRL_FCVT_SD   = 0b01000,
    CTRL_FSQRT     = 0b01011,
    CTRL_FMADD     = 0b10000,
    CTRL_FMSUB     = 0b10001,
    CTRL_FNMSUB    = 0b10010,
    CTRL_FNMADD    = 0b10011,
    CTRL_FCMP      = 0b10100,
    CTRL_FCVT_F2I  = 0b11000,
    CTRL_FCVT_I2F  = 0b11010,
    CTRL_FMV_CLASS = 0b11100,
    CTRL_FMV_I2F   = 0b11110,
    CTRL_INVALID   = 0b11111
};

enum FPU_RM : uint8_t {
    RM_RNE = 0,
    RM_RTZ = 1,
    RM_RDN = 2,
    RM_RUP = 3,
    RM_RMM = 4,
    RM_DYN = 7
};

inline constexpr uint8_t FLAG_NV = 0x10;
inline constexpr uint8_t FLAG_DZ = 0x08;
inline constexpr uint8_t FLAG_OF = 0x04;
inline constexpr uint8_t FLAG_UF = 0x02;
inline constexpr uint8_t FLAG_NX = 0x01;

inline constexpr uint64_t CANONICAL_QNAN64 = 0x7FF8000000000000ULL;
inline constexpr uint64_t CANONICAL_QNAN32 = 0xFFFFFFFF7FC00000ULL;

inline bool is_fma_ctrl(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FMUL || c == CTRL_FMADD || c == CTRL_FMSUB ||
           c == CTRL_FNMSUB || c == CTRL_FNMADD;
}

inline bool is_div_ctrl(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FDIV || c == CTRL_FSQRT;
}

inline const char* core_tag_3(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    if (c == CTRL_INVALID) return "---";
    if (is_fma_ctrl(c))    return "FMA";
    if (is_div_ctrl(c))    return "DIV";
    return "ACU";
}

inline const char* rm_name_3(uint8_t rm) {
    switch (rm & 0x7U) {
        case RM_RNE: return "RNE";
        case RM_RTZ: return "RTZ";
        case RM_RDN: return "RDN";
        case RM_RUP: return "RUP";
        case RM_RMM: return "RMM";
        default:     return "RM?";
    }
}

inline std::string fflags_str(uint8_t fl) {
    std::string s;
    s += (fl & FLAG_NV) ? 'V' : '.';
    s += (fl & FLAG_DZ) ? 'Z' : '.';
    s += (fl & FLAG_OF) ? 'O' : '.';
    s += (fl & FLAG_UF) ? 'U' : '.';
    s += (fl & FLAG_NX) ? 'X' : '.';
    return s;
}

inline const char* op_mnemonic_8(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rs2_sub) {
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

inline bool op_uses_rm(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FADD || c == CTRL_FSUB || c == CTRL_FMUL || c == CTRL_FDIV ||
           c == CTRL_FSQRT || c == CTRL_FMADD || c == CTRL_FMSUB || c == CTRL_FNMSUB ||
           c == CTRL_FNMADD || c == CTRL_FCVT_SD || c == CTRL_FCVT_F2I || c == CTRL_FCVT_I2F;
}

inline bool op_uses_opB(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FADD || c == CTRL_FSUB || c == CTRL_FMUL || c == CTRL_FDIV ||
           c == CTRL_FSGNJ || c == CTRL_FMINMAX || c == CTRL_FCMP ||
           c == CTRL_FMADD || c == CTRL_FMSUB || c == CTRL_FNMSUB || c == CTRL_FNMADD;
}

inline bool op_uses_opC(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FMADD || c == CTRL_FMSUB || c == CTRL_FNMSUB || c == CTRL_FNMADD;
}

inline bool op_uses_rs1_int(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    return c == CTRL_FCVT_I2F || c == CTRL_FMV_I2F;
}

inline uint64_t nanbox32(uint32_t f32) {
    return 0xFFFFFFFF00000000ULL | static_cast<uint64_t>(f32);
}

inline uint64_t double_to_bits(double d) {
    uint64_t b = 0;
    std::memcpy(&b, &d, sizeof(b));
    return b;
}

inline uint32_t float_to_bits(float f) {
    uint32_t b = 0;
    std::memcpy(&b, &f, sizeof(b));
    return b;
}

inline uint64_t float_to_nanbox(float f) {
    return nanbox32(float_to_bits(f));
}

inline std::string hex32_pad18(uint32_t v) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "        0x%08X", v);
    return std::string(buf);
}

// ----------------------------------------------------------------------------
// Unpacked 70-bit `fp_data_t` Representation & `VlWide<3>` Converters
// ----------------------------------------------------------------------------
struct FpUnpacked {
    uint8_t  sign    = 0;
    uint16_t exp     = 0;  // double-biased (bias=1023)
    uint64_t frac    = 0;  // 53-bit explicit hidden bit at [52]
    uint8_t  is_zero = 0;
    uint8_t  is_sub  = 0;
    uint8_t  is_inf  = 0;
    uint8_t  is_nan  = 0;
    uint8_t  is_snan = 0;
};

inline VlWide<3> pack_fp_data_t(const FpUnpacked& fp) {
    VlWide<3> w;
    uint64_t flags5 = (static_cast<uint64_t>(fp.is_zero & 1U) << 4) |
                      (static_cast<uint64_t>(fp.is_sub  & 1U) << 3) |
                      (static_cast<uint64_t>(fp.is_inf  & 1U) << 2) |
                      (static_cast<uint64_t>(fp.is_nan  & 1U) << 1) |
                      (static_cast<uint64_t>(fp.is_snan & 1U) << 0);
    uint64_t frac53 = fp.frac & 0x001FFFFFFFFFFFFFULL;
    uint16_t exp11  = fp.exp & 0x7FFU;
    uint64_t low64  = (static_cast<uint64_t>(exp11 & 0x3FU) << 58) | (frac53 << 5) | flags5;
    uint32_t hi6    = (static_cast<uint32_t>(fp.sign & 1U) << 5) |
                      static_cast<uint32_t>((exp11 >> 6) & 0x1FU);
    w[0] = static_cast<uint32_t>(low64 & 0xFFFFFFFFULL);
    w[1] = static_cast<uint32_t>(low64 >> 32);
    w[2] = hi6 & 0x3FU;
    return w;
}

inline FpUnpacked unpack_fp_data_t(const VlWide<3>& w) {
    FpUnpacked fp{};
    uint64_t low64 = (static_cast<uint64_t>(w[1]) << 32) | static_cast<uint64_t>(w[0]);
    uint32_t hi6   = w[2] & 0x3FU;
    fp.is_snan = static_cast<uint8_t>((low64 >> 0) & 1ULL);
    fp.is_nan  = static_cast<uint8_t>((low64 >> 1) & 1ULL);
    fp.is_inf  = static_cast<uint8_t>((low64 >> 2) & 1ULL);
    fp.is_sub  = static_cast<uint8_t>((low64 >> 3) & 1ULL);
    fp.is_zero = static_cast<uint8_t>((low64 >> 4) & 1ULL);
    fp.frac    = (low64 >> 5) & 0x001FFFFFFFFFFFFFULL;
    fp.exp     = static_cast<uint16_t>(((hi6 & 0x1FU) << 6) | ((low64 >> 58) & 0x3FULL));
    fp.sign    = static_cast<uint8_t>((hi6 >> 5) & 1U);
    return fp;
}

inline bool vlwide3_eq(const VlWide<3>& a, const VlWide<3>& b) {
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

inline FpUnpacked fp_from_ieee32(uint32_t bits) {
    FpUnpacked fp{};
    fp.sign         = static_cast<uint8_t>((bits >> 31) & 1U);
    uint16_t exp8   = static_cast<uint16_t>((bits >> 23) & 0xFFU);
    uint32_t mant23 = bits & 0x7FFFFFU;
    fp.is_zero = (exp8 == 0 && mant23 == 0) ? 1 : 0;
    fp.is_sub  = (exp8 == 0 && mant23 != 0) ? 1 : 0;
    fp.is_inf  = (exp8 == 0xFF && mant23 == 0) ? 1 : 0;
    fp.is_nan  = (exp8 == 0xFF && mant23 != 0) ? 1 : 0;
    fp.is_snan = (fp.is_nan && (((mant23 >> 22) & 1U) == 0)) ? 1 : 0;
    if (exp8 != 0 && exp8 != 0xFF) {
        fp.exp  = static_cast<uint16_t>(exp8 + 896U);
        fp.frac = (1ULL << 52) | (static_cast<uint64_t>(mant23) << 29);
    } else if (fp.is_sub) {
        fp.exp  = 897U;
        fp.frac = static_cast<uint64_t>(mant23) << 29;
    } else if (fp.is_zero) {
        fp.exp  = 0U;
        fp.frac = 0ULL;
    } else {
        fp.exp  = 0x7FFU;
        fp.frac = static_cast<uint64_t>(mant23) << 29;
    }
    return fp;
}

inline FpUnpacked fp_from_ieee64(uint64_t raw) {
    FpUnpacked fp{};
    fp.sign          = static_cast<uint8_t>((raw >> 63) & 1ULL);
    uint16_t exp_raw = static_cast<uint16_t>((raw >> 52) & 0x7FFULL);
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
    return fp;
}

// Documented `fp_pkg::unpack_fp` with RV32FD Single-Precision NaN-Boxing check
inline FpUnpacked unpack_fp_golden(uint64_t raw, uint8_t fmt) {
    if (fmt) return fp_from_ieee64(raw);
    uint32_t hi32 = static_cast<uint32_t>(raw >> 32);
    if (hi32 != 0xFFFFFFFFU) {
        FpUnpacked fp{};
        fp.exp    = 0x7FFU;
        fp.frac   = (1ULL << 51);
        fp.is_nan = 1;
        return fp;
    }
    return fp_from_ieee32(static_cast<uint32_t>(raw & 0xFFFFFFFFULL));
}

inline uint64_t canonical_qnan(uint8_t fmt) {
    return fmt ? CANONICAL_QNAN64 : CANONICAL_QNAN32;
}

inline uint64_t pack_inf(uint8_t sign, uint8_t fmt) {
    if (fmt) return (static_cast<uint64_t>(sign & 1U) << 63) | 0x7FF0000000000000ULL;
    return 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(sign & 1U) << 31) | 0x7F800000ULL;
}

inline uint64_t pack_zero(uint8_t sign, uint8_t fmt) {
    if (fmt) return (static_cast<uint64_t>(sign & 1U) << 63);
    return 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(sign & 1U) << 31);
}

inline uint64_t pack_max_finite(uint8_t sign, uint8_t fmt) {
    if (fmt) return (static_cast<uint64_t>(sign & 1U) << 63) | 0x7FEFFFFFFFFFFFFFULL;
    return 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(sign & 1U) << 31) | 0x7F7FFFFFULL;
}

inline uint64_t pack_fp_result(const FpUnpacked& fp, uint8_t sign, uint8_t fmt) {
    if (fmt) {
        uint16_t exp_pack = (fp.is_sub || fp.is_zero) ? 0U
                          : ((fp.is_inf || fp.is_nan) ? 0x7FFU : (fp.exp & 0x7FFU));
        return (static_cast<uint64_t>(sign & 1U) << 63) |
               (static_cast<uint64_t>(exp_pack) << 52) |
               (fp.frac & 0x000FFFFFFFFFFFFFULL);
    }
    uint8_t exp8_pack = (fp.is_sub || fp.is_zero) ? 0U
                      : ((fp.is_inf || fp.is_nan) ? 0xFFU : static_cast<uint8_t>((fp.exp - 896U) & 0xFFU));
    uint32_t mant23 = static_cast<uint32_t>((fp.frac >> 29) & 0x7FFFFFU);
    return 0xFFFFFFFF00000000ULL |
           (static_cast<uint64_t>(sign & 1U) << 31) |
           (static_cast<uint64_t>(exp8_pack) << 23) |
           static_cast<uint64_t>(mant23);
}

inline uint64_t fp_to_trace_hex(const FpUnpacked& fp, uint8_t fmt) {
    return pack_fp_result(fp, fp.sign, fmt);
}

inline bool ovf_to_inf(uint8_t rm, uint8_t sign) {
    switch (rm & 7U) {
        case RM_RNE: return true;
        case RM_RMM: return true;
        case RM_RTZ: return false;
        case RM_RDN: return (sign & 1U) != 0;
        case RM_RUP: return (sign & 1U) == 0;
        default:     return true;
    }
}

// ----------------------------------------------------------------------------
// Random IEEE-754 Operand Generators (Corner-Biased)
// ----------------------------------------------------------------------------
inline uint32_t rand_fp32_bits(DvRng& rng) {
    uint32_t sel = rng.u32() % 100;
    if (sel < 5)  return (rng.u32() & 1U) ? 0x80000000U : 0x00000000U;
    if (sel < 9)  return (rng.u32() & 1U) ? 0xFF800000U : 0x7F800000U;
    if (sel < 12) return 0x7FC00000U | (rng.u32() & 0x7FFFU);
    if (sel < 14) return 0x7F800001U | (rng.u32() & 0x7FFFU);
    if (sel < 22) return ((rng.u32() & 1U) << 31) | ((rng.u32() & 0x7FFFFFU) | 1U);
    uint32_t s = (rng.u32() & 1U) << 31;
    uint32_t e = (sel < 65) ? (127 - 15 + (rng.u32() % 31)) : (1 + (rng.u32() % 254));
    uint32_t m = rng.u32() & 0x7FFFFFU;
    return s | (e << 23) | m;
}

inline uint64_t rand_fp32_boxed(DvRng& rng, bool allow_unboxed = false) {
    uint32_t bits = rand_fp32_bits(rng);
    if (allow_unboxed && (rng.u32() % 20 == 0)) {
        uint32_t bad_hi = rng.u32();
        if (bad_hi == 0xFFFFFFFFU) bad_hi = 0xFFFFFFFEU;
        return (static_cast<uint64_t>(bad_hi) << 32) | static_cast<uint64_t>(bits);
    }
    return nanbox32(bits);
}

inline uint64_t rand_fp64_bits(DvRng& rng) {
    uint32_t sel = rng.u32() % 100;
    if (sel < 5)  return (rng.u32() & 1U) ? 0x8000000000000000ULL : 0x0000000000000000ULL;
    if (sel < 9)  return (rng.u32() & 1U) ? 0xFFF0000000000000ULL : 0x7FF0000000000000ULL;
    if (sel < 12) return 0x7FF8000000000000ULL | (rng.u32() & 0xFFFFULL);
    if (sel < 14) return 0x7FF8000000000001ULL | (rng.u32() & 0xFFFFULL);
    if (sel < 22) {
        uint64_t s = static_cast<uint64_t>(rng.u32() & 1U) << 63;
        uint64_t m = (rng.u64() & 0x000FFFFFFFFFFFFFULL) | 1ULL;
        return s | m;
    }
    uint64_t s = static_cast<uint64_t>(rng.u32() & 1U) << 63;
    uint64_t e = (sel < 65) ? static_cast<uint64_t>(1023 - 20 + (rng.u32() % 41))
                            : static_cast<uint64_t>(1 + (rng.u32() % 2046));
    uint64_t m = rng.u64() & 0x000FFFFFFFFFFFFFULL;
    return s | (e << 52) | m;
}

// ----------------------------------------------------------------------------
// Exact 256-Bit Unsigned Integer & 128-Bit Integer Square Root
// ----------------------------------------------------------------------------
struct UInt256 {
    std::array<uint64_t, 4> w = {0, 0, 0, 0};

    static UInt256 from_u128(__uint128_t v) {
        UInt256 r;
        r.w[0] = static_cast<uint64_t>(v);
        r.w[1] = static_cast<uint64_t>(v >> 64);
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
            __uint128_t s = static_cast<__uint128_t>(a.w[i]) + static_cast<__uint128_t>(b.w[i]) + carry;
            r.w[i] = static_cast<uint64_t>(s);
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

inline uint64_t isqrt128(__uint128_t n) {
    if (n == 0) return 0;
    uint64_t lo = 0, hi = (1ULL << 63) - 1ULL;
    while (lo < hi) {
        uint64_t mid = lo + ((hi - lo + 1ULL) >> 1);
        if (static_cast<__uint128_t>(mid) * static_cast<__uint128_t>(mid) <= n) lo = mid;
        else hi = mid - 1ULL;
    }
    assert(static_cast<__uint128_t>(lo) * static_cast<__uint128_t>(lo) <= n);
    assert(static_cast<__uint128_t>(lo + 1ULL) * static_cast<__uint128_t>(lo + 1ULL) > n);
    return lo;
}

}  // namespace fp
}  // namespace dv

#endif  // VERIF_COMMON_FP_TYPES_HPP
