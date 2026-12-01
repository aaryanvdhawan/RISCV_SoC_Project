// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: FMA_Core (Execute)
// Location: verif/Execute/FMA_Core/FMA_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/FMA_Core.json
//   - docs/RTL_Documentation.pdf
//
// Full RV32F (Single, fmt=0, NaN-boxed) & RV32D (Double, fmt=1) Verification:
//   - All 5 operations: FMUL, FMADD, FMSUB, FNMSUB, FNMADD
//   - All 5 IEEE-754 rounding modes: RNE, RTZ, RDN, RUP, RMM
//   - Special cases (1c fast path): qNaN, sNaN, 0*Inf (+qNaN -> NV=1),
//     (+Inf)+(-Inf), same-sign Infs, FMUL ignoring opC (even sNaN/Inf),
//     signed zeros (+0/-0 under RDN vs other modes), 0 + finite C
//   - Finite non-zero path (10c / 9 clock edges): exact cancellation to zero,
//     single-rounding precision, subnormal inputs (standard & raw exp==0),
//     gradual underflow, tininess-after-rounding (max_sub -> min_norm, UF=0),
//     intermediate product overflow/underflow with opC, C-dominant/P-dominant
//     alignment boundaries, overflow saturation (+/-Inf vs +/-MAX_FINITE)
//   - Asynchronous reset mid-FSM recovery & high-volume seeded random stress
//
// Architecture (Strict Passive Pin-Level Monitoring):
//   1. FMA_Core_Generator  : Directed, corner-case, & seeded random sequences
//   2. FMA_Core_Driver     : Assigns seq_id & drives DUT input pins per protocol
//   3. FMA_Core_InMonitor  : Passive observer (const VFMA_Core_dv* dut only)
//   4. FMA_Core_OutMonitor : Passive observer (const VFMA_Core_dv* dut only)
//   5. FMA_Core_Checker    : Independent exact IEEE-754 golden reference model
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VFMA_Core_dv.h"

#include <algorithm>
#include <array>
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
// Documented FMA_Core Encodings (docs/rtl_docs_db/Execute/FMA_Core.json)
// ============================================================================
enum FMA_FPUCtrl : uint8_t {
    CTRL_FMUL   = 0b00010, // +(a*b), ignores opC
    CTRL_FMADD  = 0b10000, // +(a*b) + c
    CTRL_FMSUB  = 0b10001, // +(a*b) - c
    CTRL_FNMSUB = 0b10010, // -(a*b) + c
    CTRL_FNMADD = 0b10011  // -(a*b) - c
};

enum FMA_RM : uint8_t {
    RM_RNE = 0, // 3'b000: Round to Nearest, ties to Even
    RM_RTZ = 1, // 3'b001: Round towards Zero
    RM_RDN = 2, // 3'b010: Round Down (towards -Inf)
    RM_RUP = 3, // 3'b011: Round Up (towards +Inf)
    RM_RMM = 4  // 3'b100: Round to Nearest, ties to Max Magnitude
};

static constexpr uint8_t FLAG_NV = 0x10;
static constexpr uint8_t FLAG_DZ = 0x08;
static constexpr uint8_t FLAG_OF = 0x04;
static constexpr uint8_t FLAG_UF = 0x02;
static constexpr uint8_t FLAG_NX = 0x01;

static constexpr uint64_t CANONICAL_QNAN64 = 0x7FF8000000000000ULL;
static constexpr uint64_t CANONICAL_QNAN32 = 0xFFFFFFFF7FC00000ULL;

static const char* ctrl_name(uint8_t ctrl) {
    switch (ctrl & 0x1FU) {
        case CTRL_FMUL:   return "FMUL  ";
        case CTRL_FMADD:  return "FMADD ";
        case CTRL_FMSUB:  return "FMSUB ";
        case CTRL_FNMSUB: return "FNMSUB";
        case CTRL_FNMADD: return "FNMADD";
        default:          return "UNK   ";
    }
}

static const char* rm_name(uint8_t rm) {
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

// ============================================================================
// 70-bit fp_data_t Helpers (Documented in docs/rtl_docs_db/Execute/FMA_Core.json)
// struct packed {
//   logic        sign;     // [69]
//   logic [10:0] exp;      // [68:58] (double-biased)
//   logic [52:0] frac;     // [57:5]  (explicit hidden bit at [52])
//   logic        is_zero;  // [4]
//   logic        is_sub;   // [3]
//   logic        is_inf;   // [2]
//   logic        is_nan;   // [1]
//   logic        is_snan;  // [0]
// }
// ============================================================================
struct FpUnpacked {
    uint8_t  sign    = 0;
    uint16_t exp     = 0;
    uint64_t frac    = 0;
    uint8_t  is_zero = 0;
    uint8_t  is_sub  = 0;
    uint8_t  is_inf  = 0;
    uint8_t  is_nan  = 0;
    uint8_t  is_snan = 0;
};

static VlWide<3> pack_fp_data_t(const FpUnpacked& fp) {
    VlWide<3> w;
    uint64_t flags5 = ((uint64_t)(fp.is_zero & 1U) << 4) |
                      ((uint64_t)(fp.is_sub  & 1U) << 3) |
                      ((uint64_t)(fp.is_inf  & 1U) << 2) |
                      ((uint64_t)(fp.is_nan  & 1U) << 1) |
                      ((uint64_t)(fp.is_snan & 1U) << 0);
    uint64_t frac53 = fp.frac & 0x001FFFFFFFFFFFFFULL;
    uint16_t exp11  = fp.exp & 0x7FFU;
    uint64_t low64  = (((uint64_t)(exp11 & 0x3FU)) << 58) | (frac53 << 5) | flags5;
    uint32_t hi6    = (((uint32_t)(fp.sign & 1U)) << 5) | ((uint32_t)((exp11 >> 6) & 0x1FU));
    w[0] = (uint32_t)(low64 & 0xFFFFFFFFULL);
    w[1] = (uint32_t)(low64 >> 32);
    w[2] = hi6 & 0x3FU;
    return w;
}

static FpUnpacked unpack_fp_data_t(const VlWide<3>& w) {
    FpUnpacked fp;
    uint64_t low64 = ((uint64_t)w[1] << 32) | (uint64_t)w[0];
    uint32_t hi6   = w[2] & 0x3FU;
    fp.is_snan = (uint8_t)((low64 >> 0) & 1ULL);
    fp.is_nan  = (uint8_t)((low64 >> 1) & 1ULL);
    fp.is_inf  = (uint8_t)((low64 >> 2) & 1ULL);
    fp.is_sub  = (uint8_t)((low64 >> 3) & 1ULL);
    fp.is_zero = (uint8_t)((low64 >> 4) & 1ULL);
    fp.frac    = (low64 >> 5) & 0x001FFFFFFFFFFFFFULL;
    fp.exp     = (uint16_t)(((hi6 & 0x1FU) << 6) | ((low64 >> 58) & 0x3FU));
    fp.sign    = (uint8_t)((hi6 >> 5) & 1U);
    return fp;
}

static FpUnpacked fp_from_ieee64(uint64_t bits, bool raw_sub_exp0 = false) {
    FpUnpacked fp;
    fp.sign = (uint8_t)((bits >> 63) & 1ULL);
    uint16_t exp_raw = (uint16_t)((bits >> 52) & 0x7FFULL);
    uint64_t mant    = bits & 0x000FFFFFFFFFFFFFULL;
    fp.is_zero = (exp_raw == 0 && mant == 0) ? 1 : 0;
    fp.is_sub  = (exp_raw == 0 && mant != 0) ? 1 : 0;
    fp.is_inf  = (exp_raw == 0x7FF && mant == 0) ? 1 : 0;
    fp.is_nan  = (exp_raw == 0x7FF && mant != 0) ? 1 : 0;
    fp.is_snan = (fp.is_nan && (((mant >> 51) & 1ULL) == 0)) ? 1 : 0;
    if (exp_raw != 0 && exp_raw != 0x7FF) {
        fp.exp  = exp_raw;
        fp.frac = (1ULL << 52) | mant;
    } else if (fp.is_sub) {
        fp.exp  = raw_sub_exp0 ? 0U : 1U;
        fp.frac = mant;
    } else {
        fp.exp  = exp_raw;
        fp.frac = mant;
    }
    return fp;
}

static FpUnpacked fp_from_ieee32(uint32_t bits, bool raw_sub_exp0 = false) {
    FpUnpacked fp;
    fp.sign = (uint8_t)((bits >> 31) & 1U);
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
        fp.exp  = raw_sub_exp0 ? 0U : 897U;
        fp.frac = ((uint64_t)mant23 << 29);
    } else if (fp.is_zero) {
        fp.exp  = 0U;
        fp.frac = 0ULL;
    } else {
        fp.exp  = 0x7FFU;
        fp.frac = ((uint64_t)mant23 << 29);
    }
    return fp;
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

static uint64_t canonical_qnan(uint8_t fmt) {
    return fmt ? CANONICAL_QNAN64 : CANONICAL_QNAN32;
}

static uint64_t pack_inf(uint8_t sign, uint8_t fmt) {
    if (fmt) {
        return ((uint64_t)(sign & 1U) << 63) | 0x7FF0000000000000ULL;
    }
    return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) | 0x7F800000ULL;
}

static uint64_t pack_zero(uint8_t sign, uint8_t fmt) {
    if (fmt) {
        return ((uint64_t)(sign & 1U) << 63);
    }
    return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31);
}

static uint64_t pack_max_finite(uint8_t sign, uint8_t fmt) {
    if (fmt) {
        return ((uint64_t)(sign & 1U) << 63) | 0x7FEFFFFFFFFFFFFFULL;
    }
    return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) | 0x7F7FFFFFULL;
}

static uint64_t pack_fp_unpacked(const FpUnpacked& fp, uint8_t sign, uint8_t fmt) {
    if (fp.is_nan)  return canonical_qnan(fmt);
    if (fp.is_inf)  return pack_inf(sign, fmt);
    if (fp.is_zero) return pack_zero(sign, fmt);
    if (fmt) {
        uint64_t exp_f = fp.is_sub ? 0ULL : (uint64_t)(fp.exp & 0x7FFU);
        uint64_t mant  = fp.frac & 0x000FFFFFFFFFFFFFULL;
        return ((uint64_t)(sign & 1U) << 63) | (exp_f << 52) | mant;
    } else {
        uint32_t exp8   = fp.is_sub ? 0U : (uint32_t)((fp.exp - 896U) & 0xFFU);
        uint32_t mant23 = (uint32_t)((fp.frac >> 29) & 0x7FFFFFU);
        return 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) |
               ((uint64_t)exp8 << 23) | (uint64_t)mant23;
    }
}

static std::string fp_hex_str(const FpUnpacked& fp, uint8_t fmt) {
    uint64_t bits = pack_fp_unpacked(fp, fp.sign, fmt);
    std::ostringstream oss;
    if (fmt) {
        oss << "0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << bits;
    } else {
        uint32_t b32 = (uint32_t)(bits & 0xFFFFFFFFULL);
        oss << "        0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << b32;
    }
    return oss.str();
}

static std::string u64_hex_str(uint64_t v) {
    std::ostringstream oss;
    oss << "0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << v;
    return oss.str();
}

// ============================================================================
// Exact 256-Bit Unsigned Integer for Independent IEEE-754 Golden Reference
// ============================================================================
struct UInt256 {
    std::array<uint64_t, 4> w = {0, 0, 0, 0}; // little-endian limbs

    static UInt256 from_u128(__uint128_t v) {
        UInt256 r;
        r.w[0] = (uint64_t)v;
        r.w[1] = (uint64_t)(v >> 64);
        return r;
    }

    bool is_zero() const {
        return (w[0] | w[1] | w[2] | w[3]) == 0;
    }

    int msb() const {
        for (int i = 3; i >= 0; --i) {
            if (w[i] != 0) {
                return i * 64 + (63 - __builtin_clzll(w[i]));
            }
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
        int full = b / 64;
        int rem  = b % 64;
        for (int i = 0; i < full; ++i) {
            if (w[i] != 0) return true;
        }
        if (rem > 0) {
            uint64_t mask = (1ULL << rem) - 1ULL;
            if ((w[full] & mask) != 0) return true;
        }
        return false;
    }

    UInt256 shl(int s) const {
        UInt256 r;
        if (s <= 0) return *this;
        if (s >= 256) return r;
        int ws = s / 64;
        int bs = s % 64;
        for (int i = 3; i >= ws; --i) {
            uint64_t val = w[i - ws] << bs;
            if (bs != 0 && (i - ws - 1) >= 0) {
                val |= w[i - ws - 1] >> (64 - bs);
            }
            r.w[i] = val;
        }
        return r;
    }

    UInt256 shr(int s) const {
        UInt256 r;
        if (s <= 0) return *this;
        if (s >= 256) return r;
        int ws = s / 64;
        int bs = s % 64;
        for (int i = 0; i + ws < 4; ++i) {
            uint64_t val = w[i + ws] >> bs;
            if (bs != 0 && (i + ws + 1) < 4) {
                val |= w[i + ws + 1] << (64 - bs);
            }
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
        // Assumes a >= b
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

// ============================================================================
// Independent Exact IEEE-754 FMA Golden Model (Derived Strictly from Spec)
// ============================================================================
struct GoldenResult {
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint64_t exp_latency = 1; // 1c fast path, 10c finite non-zero path
};

static void normalize_finite_operand(const FpUnpacked& fp, uint8_t fmt,
                                     uint64_t& norm_sig, int& norm_exp_biased) {
    int e = fp.is_sub ? (fmt ? 1 : 897) : (int)fp.exp;
    uint64_t s = fp.frac & 0x001FFFFFFFFFFFFFULL;
    if (s != 0) {
        int lz = __builtin_clzll(s) - 11; // bit 52 is MSB of 53-bit significand
        if (lz > 0) {
            s <<= lz;
            e -= lz;
        }
    }
    norm_sig = s;
    norm_exp_biased = e;
}

static GoldenResult golden_fma(uint8_t ctrl, uint8_t fmt, uint8_t rm,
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

    const bool is_fast = any_nan || prod_invalid || prod_inf || c_inf || prod_zero;
    if (is_fast) {
        g.exp_latency = 1;
        if (any_nan || prod_invalid) {
            g.result = canonical_qnan(fmt);
            g.fflags = (a_snan || b_snan || c_snan || prod_invalid) ? FLAG_NV : 0;
            return g;
        }
        if (prod_inf && c_inf) {
            if (prod_sign != c_sign) {
                g.result = canonical_qnan(fmt);
                g.fflags = FLAG_NV;
            } else {
                g.result = pack_inf(prod_sign, fmt);
                g.fflags = 0;
            }
            return g;
        }
        if (prod_inf) {
            g.result = pack_inf(prod_sign, fmt);
            g.fflags = 0;
            return g;
        }
        if (c_inf) {
            g.result = pack_inf(c_sign, fmt);
            g.fflags = 0;
            return g;
        }
        // prod_zero
        if (!is_fma) {
            g.result = pack_zero(prod_sign, fmt);
            g.fflags = 0;
            return g;
        }
        if (c_zero) {
            uint8_t zsign = (prod_sign == c_sign) ? prod_sign : ((rm == RM_RDN) ? 1U : 0U);
            g.result = pack_zero(zsign, fmt);
            g.fflags = 0;
            return g;
        }
        // prod_zero && !c_zero -> exact +/- opC
        g.result = pack_fp_unpacked(opC, c_sign, fmt);
        g.fflags = 0;
        return g;
    }

    // Finite non-zero path: 9 clock edges / 10c inclusive
    g.exp_latency = 10;

    uint64_t sigA = 0, sigB = 0, sigC = 0;
    int expA = 0, expB = 0, expC = 0;
    normalize_finite_operand(opA, fmt, sigA, expA);
    normalize_finite_operand(opB, fmt, sigB, expB);

    __uint128_t prod128 = (__uint128_t)sigA * (__uint128_t)sigB;
    int eP_lsb = (expA - 1075) + (expB - 1075); // weight of bit 0 of prod128
    UInt256 P = UInt256::from_u128(prod128);
    int msbP  = P.msb(); // 104 or 105
    int eP_top = eP_lsb + msbP;

    UInt256 M;
    int e_min = eP_lsb;
    uint8_t res_sign = prod_sign;

    if (!is_fma || opC.is_zero) {
        M = P;
        e_min = eP_lsb;
        res_sign = prod_sign;
    } else {
        normalize_finite_operand(opC, fmt, sigC, expC);
        int eC_lsb = expC - 1075;
        UInt256 C = UInt256::from_u128((__uint128_t)sigC);
        int msbC  = C.msb(); // 52
        int eC_top = eC_lsb + msbC;

        const bool eff_sub = (prod_sign != c_sign);
        int diff = eP_top - eC_top;

        if (diff > 120) {
            // P >> C: shift P left by 4 and represent C as sticky bit 0 (= 1)
            UInt256 P_s = P.shl(4);
            UInt256 one = UInt256::from_u128(1);
            e_min = eP_lsb - 4;
            res_sign = prod_sign;
            M = eff_sub ? UInt256::sub(P_s, one) : UInt256::add(P_s, one);
        } else if (diff < -120) {
            // C >> P: shift C left by 4 and represent P as sticky bit 0 (= 1)
            UInt256 C_s = C.shl(4);
            UInt256 one = UInt256::from_u128(1);
            e_min = eC_lsb - 4;
            res_sign = c_sign;
            M = eff_sub ? UInt256::sub(C_s, one) : UInt256::add(C_s, one);
        } else {
            // Exact 256-bit arithmetic
            e_min = std::min(eP_lsb, eC_lsb);
            UInt256 P_s = P.shl(eP_lsb - e_min);
            UInt256 C_s = C.shl(eC_lsb - e_min);
            if (!eff_sub) {
                M = UInt256::add(P_s, C_s);
                res_sign = prod_sign;
            } else {
                int c = UInt256::cmp(P_s, C_s);
                if (c >= 0) {
                    M = UInt256::sub(P_s, C_s);
                    res_sign = prod_sign;
                } else {
                    M = UInt256::sub(C_s, P_s);
                    res_sign = c_sign;
                }
            }
        }
    }

    // Exact cancellation to zero
    if (M.is_zero()) {
        uint8_t zsign = (rm == RM_RDN) ? 1U : 0U;
        g.result = pack_zero(zsign, fmt);
        g.fflags = 0;
        return g;
    }

    // IEEE-754 single-step rounding
    const int p    = fmt ? 53 : 24;
    const int emin = fmt ? -1022 : -126;
    const int emax = fmt ? 1023 : 127;
    const int bias = fmt ? 1023 : 127;

    int msbM = M.msb();
    int E    = e_min + msbM; // unbiased exponent of leading 1

    bool sub_path = (E < emin);
    int shift = sub_path ? ((emin - (p - 1)) - e_min) : (msbM - (p - 1));

    uint64_t sig_out = 0;
    bool guard  = false;
    bool sticky = false;

    if (shift <= 0) {
        UInt256 shifted = M.shl(-shift);
        sig_out = shifted.w[0];
        guard   = false;
        sticky  = false;
    } else {
        UInt256 shifted = M.shr(shift);
        sig_out = shifted.w[0];
        guard   = M.get_bit(shift - 1);
        sticky  = M.any_below(shift - 1);
    }

    const bool inexact = guard || sticky;
    const bool lsb     = (sig_out & 1ULL) != 0;
    bool round_up = false;
    switch (rm & 0x7U) {
        case RM_RNE: round_up = guard && (sticky || lsb); break;
        case RM_RTZ: round_up = false; break;
        case RM_RDN: round_up = (res_sign != 0) && inexact; break;
        case RM_RUP: round_up = (res_sign == 0) && inexact; break;
        case RM_RMM: round_up = guard; break;
        default:     round_up = false; break;
    }

    if (round_up) {
        sig_out += 1ULL;
    }

    if (sub_path) {
        if (sig_out == (1ULL << (p - 1))) {
            // Rounded up from max subnormal to min normal -> tininess after rounding: UF = 0!
            uint64_t exp_field = 1ULL;
            if (fmt) {
                g.result = ((uint64_t)res_sign << 63) | (exp_field << 52);
            } else {
                g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)res_sign << 31) | (exp_field << 23);
            }
            g.fflags = inexact ? FLAG_NX : 0;
        } else {
            // Subnormal or underflowed to signed zero
            uint64_t mant = sig_out & ((1ULL << (p - 1)) - 1ULL);
            if (fmt) {
                g.result = ((uint64_t)res_sign << 63) | mant;
            } else {
                g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)res_sign << 31) | mant;
            }
            g.fflags = inexact ? (FLAG_UF | FLAG_NX) : 0;
        }
        return g;
    }

    // Normal path
    if (sig_out == (1ULL << p)) {
        sig_out >>= 1;
        E += 1;
    }

    if (E > emax) {
        bool ovf_to_inf = (rm == RM_RNE) || (rm == RM_RMM) ||
                          (rm == RM_RUP && res_sign == 0) ||
                          (rm == RM_RDN && res_sign != 0);
        g.result = ovf_to_inf ? pack_inf(res_sign, fmt) : pack_max_finite(res_sign, fmt);
        g.fflags = FLAG_OF | FLAG_NX;
        return g;
    }

    uint64_t exp_field = (uint64_t)(E + bias);
    uint64_t mant      = sig_out & ((1ULL << (p - 1)) - 1ULL);
    if (fmt) {
        g.result = ((uint64_t)res_sign << 63) | (exp_field << 52) | mant;
    } else {
        g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)res_sign << 31) |
                   (exp_field << 23) | mant;
    }
    g.fflags = inexact ? FLAG_NX : 0;
    return g;
}

// ============================================================================
// Transaction Structs
// ============================================================================
struct FMA_Core_InTx {
    uint64_t    seq_id = 0;
    uint64_t    start_cycle = 0;
    std::string desc;
    uint8_t     fmt = 0;
    uint8_t     FPUCtrl = CTRL_FMUL;
    uint8_t     rm = RM_RNE;
    FpUnpacked  opA{};
    FpUnpacked  opB{};
    FpUnpacked  opC{};
    bool        inject_mid_reset = false;
    int         reset_after_cycles = 0;
};

struct FMA_Core_OutTx {
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint8_t  done = 0;
};

// ============================================================================
// Cycle-Collapsed Aligned Trace Logger
// ============================================================================
class TraceLogger {
public:
    std::ofstream ofs;

    // Buffered collapsible run state
    enum RunKind { RUN_NONE, RUN_RESET, RUN_IDLE, RUN_BUSY };
    RunKind     run_kind = RUN_NONE;
    uint64_t    run_start_cyc = 0;
    uint64_t    run_end_cyc = 0;
    uint64_t    run_seq_id = 0;

    void open(const std::string& path, uint32_t seed) {
        ofs.open(path);
        ofs << "========================================================================================================================================================================\n";
        ofs << " FMA_Core Black-Box Design Verification Cycle-Collapsed Trace\n";
        ofs << " Documentation Source : docs/rtl_docs_db/Execute/FMA_Core.json & docs/RTL_Documentation.pdf\n";
        ofs << " Testbench Source     : verif/Execute/FMA_Core/FMA_Core_tb.cpp\n";
        ofs << " Seed                 : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "========================================================================================================================================================================\n";
        // Exact column widths:
        // Cycle:    "    12..345 " -> 12 chars ("   Cycle    ")
        // SeqID:    " SEQ#0001 "   -> 10 chars ("  SeqID   ")
        // Op:       " FNMSUB "     ->  8 chars ("   Op   ")
        // Fmt:      " D "          ->  3 chars (" F ")
        // RM:       " RNE "        ->  5 chars (" RM  ")
        // opA:      " 0x0000000000000000 " -> 20 chars ("     opA (Hex)      ")
        // opB:      " 0x0000000000000000 " -> 20 chars ("     opB (Hex)      ")
        // opC:      " 0x0000000000000000 " -> 20 chars ("     opC (Hex)      ")
        // Result:   " 0x0000000000000000 " -> 20 chars ("    Result (Hex)    ")
        // Flg:      " VZOUX "      ->  7 chars (" Flags ")
        // Event:    free width
        ofs << "   Cycle    |  SeqID   |   Op   | F | RM  |     opA (Hex)      |     opB (Hex)      |     opC (Hex)      |    Result (Hex)    | Flags | Event & Verdict\n";
        ofs << "------------+----------+--------+---+-----+--------------------+--------------------+--------------------+--------------------+-------+---------------------------------\n";
    }

    static std::string fmt_cycle(uint64_t c) {
        std::ostringstream oss;
        oss << std::setw(10) << c;
        return oss.str();
    }

    static std::string fmt_cycle_range(uint64_t a, uint64_t b) {
        std::ostringstream oss;
        if (a == b) {
            oss << std::setw(10) << a;
        } else {
            std::string r = std::to_string(a) + ".." + std::to_string(b);
            oss << std::setw(10) << r;
        }
        return oss.str();
    }

    static std::string fmt_seq(uint64_t id) {
        std::ostringstream oss;
        oss << "SEQ#" << std::setw(4) << std::setfill('0') << id;
        return oss.str();
    }

    void flush_run() {
        if (run_kind == RUN_NONE) return;
        uint64_t cnt = run_end_cyc - run_start_cyc + 1;
        std::string cyc_s = fmt_cycle_range(run_start_cyc, run_end_cyc);
        if (run_kind == RUN_RESET) {
            ofs << " " << cyc_s << " |  RESET   |   -    | - |  -  |         -          |         -          |         -          |         -          |   -   | DUT Reset asserted (" << cnt << "c)\n";
        } else if (run_kind == RUN_IDLE) {
            ofs << " " << cyc_s << " |   IDLE   |   -    | - |  -  |         -          |         -          |         -          |         -          |   -   | Idle (" << cnt << "c)\n";
        } else if (run_kind == RUN_BUSY) {
            ofs << " " << cyc_s << " | " << fmt_seq(run_seq_id) << " |   -    | - |  -  |         -          |         -          |         -          |         -          |   -   | FSM Executing (" << cnt << "c, done=0)\n";
        }
        run_kind = RUN_NONE;
    }

    void log_collapsible(uint64_t cyc, RunKind kind, uint64_t seq_id = 0) {
        if (run_kind == kind && run_seq_id == seq_id && cyc == run_end_cyc + 1) {
            run_end_cyc = cyc;
        } else {
            flush_run();
            run_kind      = kind;
            run_start_cyc = cyc;
            run_end_cyc   = cyc;
            run_seq_id    = seq_id;
        }
    }

    void log_event(uint64_t cyc, uint64_t seq_id, const FMA_Core_InTx* in_tx,
                   bool has_out, uint64_t result, uint8_t fflags, const std::string& msg) {
        flush_run();
        std::string seq_s = seq_id ? fmt_seq(seq_id) : "   IDLE ";
        std::string op_s  = in_tx ? ctrl_name(in_tx->FPUCtrl) : "  -   ";
        std::string f_s   = in_tx ? (in_tx->fmt ? "D" : "S") : "-";
        std::string rm_s  = in_tx ? rm_name(in_tx->rm) : " - ";
        std::string a_s   = in_tx ? fp_hex_str(in_tx->opA, in_tx->fmt) : "        -         ";
        std::string b_s   = in_tx ? fp_hex_str(in_tx->opB, in_tx->fmt) : "        -         ";
        std::string c_s   = (in_tx && in_tx->FPUCtrl != CTRL_FMUL)
                            ? fp_hex_str(in_tx->opC, in_tx->fmt)
                            : "        -         ";
        std::string r_s   = has_out ? u64_hex_str(result) : "        -         ";
        std::string fl_s  = has_out ? fflags_str(fflags)  : "  -  ";

        ofs << " " << fmt_cycle(cyc)
            << " | " << seq_s
            << " | " << op_s
            << " | " << f_s
            << " | " << rm_s
            << " | " << a_s
            << " | " << b_s
            << " | " << c_s
            << " | " << r_s
            << " | " << fl_s
            << " | " << msg << "\n";
    }

    void close(int total, int pass, int fail) {
        flush_run();
        ofs << "========================================================================================================================================================================\n";
        ofs << " Summary: Sequences Verified=" << total << ", Passed=" << pass << ", Failed=" << fail << "\n";
        ofs << "========================================================================================================================================================================\n";
        ofs.close();
    }
};

// ============================================================================
// 1. GENERATOR (Directed + Corner Cases + Seeded Constrained-Random)
// ============================================================================
class FMA_Core_Generator {
public:
    std::queue<FMA_Core_InTx> tx_queue;

    void push_d(uint8_t ctrl, uint8_t rm, uint64_t a, uint64_t b, uint64_t c,
                const std::string& desc = "", bool raw_sub_a = false,
                bool raw_sub_b = false, bool raw_sub_c = false) {
        FMA_Core_InTx tx;
        tx.fmt     = 1;
        tx.FPUCtrl = ctrl;
        tx.rm      = rm;
        tx.opA     = fp_from_ieee64(a, raw_sub_a);
        tx.opB     = fp_from_ieee64(b, raw_sub_b);
        tx.opC     = fp_from_ieee64(c, raw_sub_c);
        tx.desc    = desc;
        tx_queue.push(tx);
    }

    void push_s(uint8_t ctrl, uint8_t rm, uint32_t a, uint32_t b, uint32_t c,
                const std::string& desc = "", bool raw_sub_a = false,
                bool raw_sub_b = false, bool raw_sub_c = false) {
        FMA_Core_InTx tx;
        tx.fmt     = 0;
        tx.FPUCtrl = ctrl;
        tx.rm      = rm;
        tx.opA     = fp_from_ieee32(a, raw_sub_a);
        tx.opB     = fp_from_ieee32(b, raw_sub_b);
        tx.opC     = fp_from_ieee32(c, raw_sub_c);
        tx.desc    = desc;
        tx_queue.push(tx);
    }

    static uint64_t rand_double_bits(std::mt19937& rng) {
        uint32_t pick = rng() % 100;
        uint64_t sign = (uint64_t)(rng() & 1U) << 63;
        auto rand52 = [&]() -> uint64_t {
            return (((uint64_t)rng() << 32) | (uint64_t)rng()) & 0x000FFFFFFFFFFFFFULL;
        };
        if (pick < 4)  return sign; // +/-0.0
        if (pick < 7)  return sign | 0x7FF0000000000000ULL; // +/-Inf
        if (pick < 10) return sign | 0x7FF8000000000000ULL | (rand52() & 0x0007FFFFFFFFFFFFULL); // qNaN
        if (pick < 12) return sign | 0x7FF0000000000001ULL | (rand52() & 0x0007FFFFFFFFFFFFULL); // sNaN
        if (pick < 24) {
            // Subnormal (various bit positions)
            uint64_t m = rand52();
            if (m == 0) m = 1;
            if ((rng() & 3U) == 0) m = (1ULL << (rng() % 52));
            return sign | m;
        }
        if (pick < 36) {
            // Near overflow / max finite
            uint64_t exp = 2046 - (rng() % 8);
            return sign | (exp << 52) | rand52();
        }
        if (pick < 48) {
            // Near underflow / min normal
            uint64_t exp = 1 + (rng() % 10);
            return sign | (exp << 52) | rand52();
        }
        if (pick < 65) {
            // Mid-range normal (exp 1000..1046) for frequent cancellation/alignment
            uint64_t exp = 1000 + (rng() % 47);
            return sign | (exp << 52) | rand52();
        }
        // Full normal range
        uint64_t exp = 1 + (rng() % 2046);
        return sign | (exp << 52) | rand52();
    }

    static uint32_t rand_float_bits(std::mt19937& rng) {
        uint32_t pick = rng() % 100;
        uint32_t sign = (rng() & 1U) << 31;
        auto rand23 = [&]() -> uint32_t { return rng() & 0x7FFFFFU; };
        if (pick < 4)  return sign; // +/-0.0
        if (pick < 7)  return sign | 0x7F800000U; // +/-Inf
        if (pick < 10) return sign | 0x7FC00000U | (rand23() & 0x3FFFFFU); // qNaN
        if (pick < 12) return sign | 0x7F800001U | (rand23() & 0x3FFFFFU); // sNaN
        if (pick < 24) {
            uint32_t m = rand23();
            if (m == 0) m = 1;
            if ((rng() & 3U) == 0) m = (1U << (rng() % 23));
            return sign | m;
        }
        if (pick < 36) {
            uint32_t exp = 254 - (rng() % 6);
            return sign | (exp << 23) | rand23();
        }
        if (pick < 48) {
            uint32_t exp = 1 + (rng() % 8);
            return sign | (exp << 23) | rand23();
        }
        if (pick < 65) {
            uint32_t exp = 115 + (rng() % 25);
            return sign | (exp << 23) | rand23();
        }
        uint32_t exp = 1 + (rng() % 254);
        return sign | (exp << 23) | rand23();
    }

    void generate(uint32_t seed) {
        const uint8_t all_ops[5] = {CTRL_FMUL, CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD};
        const uint8_t all_rms[5] = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM};

        // --------------------------------------------------------------------
        // Constants (Double & Single)
        // --------------------------------------------------------------------
        const uint64_t D_PZERO   = 0x0000000000000000ULL;
        const uint64_t D_NZERO   = 0x8000000000000000ULL;
        const uint64_t D_ONE     = 0x3FF0000000000000ULL;
        const uint64_t D_TWO     = 0x4000000000000000ULL;
        const uint64_t D_THREE   = 0x4008000000000000ULL;
        const uint64_t D_HALF    = 0x3FE0000000000000ULL;
        const uint64_t D_PINF    = 0x7FF0000000000000ULL;
        const uint64_t D_NINF    = 0xFFF0000000000000ULL;
        const uint64_t D_QNAN    = 0x7FF8000000000001ULL; // non-canonical qNaN input
        const uint64_t D_SNAN    = 0x7FF0000000000001ULL;
        const uint64_t D_MINSUB  = 0x0000000000000001ULL;
        const uint64_t D_MAXSUB  = 0x000FFFFFFFFFFFFFULL;
        const uint64_t D_MINNORM = 0x0010000000000000ULL;
        const uint64_t D_MAXFIN  = 0x7FEFFFFFFFFFFFFFULL;

        const uint32_t S_PZERO   = 0x00000000U;
        const uint32_t S_NZERO   = 0x80000000U;
        const uint32_t S_ONE     = 0x3F800000U;
        const uint32_t S_TWO     = 0x40000000U;
        const uint32_t S_THREE   = 0x40400000U;
        const uint32_t S_HALF    = 0x3F000000U;
        const uint32_t S_PINF    = 0x7F800000U;
        const uint32_t S_NINF    = 0xFF800000U;
        const uint32_t S_QNAN    = 0x7FC00001U;
        const uint32_t S_SNAN    = 0x7F800001U;
        const uint32_t S_MINSUB  = 0x00000001U;
        const uint32_t S_MAXSUB  = 0x007FFFFFU;
        const uint32_t S_MINNORM = 0x00800000U;
        const uint32_t S_MAXFIN  = 0x7F7FFFFFU;

        // --------------------------------------------------------------------
        // 1. Basic Smoke across all 5 ops, Single & Double, all 5 RMs
        // --------------------------------------------------------------------
        for (uint8_t op : all_ops) {
            for (uint8_t rm : all_rms) {
                push_d(op, rm, D_TWO, D_THREE, D_ONE, "basic-D");
                push_s(op, rm, S_TWO, S_THREE, S_ONE, "basic-S");
            }
        }

        // --------------------------------------------------------------------
        // 2. Special Cases (Fast Path 1c): NaNs, 0*Inf, Infs, FMUL ignores opC
        // --------------------------------------------------------------------
        // qNaN & sNaN in A, B, C
        for (uint8_t op : all_ops) {
            push_d(op, RM_RNE, D_QNAN, D_ONE, D_ONE, "qNaN-A-D");
            push_d(op, RM_RNE, D_ONE, D_QNAN, D_ONE, "qNaN-B-D");
            push_d(op, RM_RNE, D_ONE, D_ONE, D_QNAN, "qNaN-C-D");
            push_d(op, RM_RNE, D_SNAN, D_ONE, D_ONE, "sNaN-A-D");
            push_d(op, RM_RNE, D_ONE, D_SNAN, D_ONE, "sNaN-B-D");
            push_d(op, RM_RNE, D_ONE, D_ONE, D_SNAN, "sNaN-C-D");

            push_s(op, RM_RNE, S_QNAN, S_ONE, S_ONE, "qNaN-A-S");
            push_s(op, RM_RNE, S_ONE, S_QNAN, S_ONE, "qNaN-B-S");
            push_s(op, RM_RNE, S_ONE, S_ONE, S_QNAN, "qNaN-C-S");
            push_s(op, RM_RNE, S_SNAN, S_ONE, S_ONE, "sNaN-A-S");
            push_s(op, RM_RNE, S_ONE, S_SNAN, S_ONE, "sNaN-B-S");
            push_s(op, RM_RNE, S_ONE, S_ONE, S_SNAN, "sNaN-C-S");
        }

        // FMUL ignoring opC even when opC is sNaN/qNaN/+Inf/-Inf (both finite & 0*finite)
        push_d(CTRL_FMUL, RM_RNE, D_TWO, D_THREE, D_SNAN, "FMUL-ign-sNaN-D");
        push_d(CTRL_FMUL, RM_RNE, D_TWO, D_THREE, D_PINF, "FMUL-ign-Inf-D");
        push_d(CTRL_FMUL, RM_RNE, D_PZERO, D_THREE, D_SNAN, "FMUL-0-ign-sNaN-D");
        push_s(CTRL_FMUL, RM_RNE, S_TWO, S_THREE, S_SNAN, "FMUL-ign-sNaN-S");
        push_s(CTRL_FMUL, RM_RNE, S_TWO, S_THREE, S_NINF, "FMUL-ign-Inf-S");
        push_s(CTRL_FMUL, RM_RNE, S_PZERO, S_THREE, S_SNAN, "FMUL-0-ign-sNaN-S");

        // 0 * Inf and Inf * 0 (including 0 * Inf + qNaN -> NV=1!)
        for (uint8_t op : all_ops) {
            push_d(op, RM_RNE, D_PZERO, D_PINF, D_ONE,  "0*Inf+1-D");
            push_d(op, RM_RNE, D_PINF, D_NZERO, D_ONE,  "Inf*0+1-D");
            push_d(op, RM_RNE, D_PZERO, D_PINF, D_QNAN, "0*Inf+qNaN-D");
            push_d(op, RM_RNE, D_NINF, D_PZERO, D_QNAN, "Inf*0+qNaN-D");
            push_s(op, RM_RNE, S_PZERO, S_PINF, S_ONE,  "0*Inf+1-S");
            push_s(op, RM_RNE, S_PINF, S_NZERO, S_ONE,  "Inf*0+1-S");
            push_s(op, RM_RNE, S_PZERO, S_PINF, S_QNAN, "0*Inf+qNaN-S");
            push_s(op, RM_RNE, S_NINF, S_PZERO, S_QNAN, "Inf*0+qNaN-S");
        }

        // Infinity combinations: (+Inf)+(-Inf) -> NV=1, same-sign Inf, single Inf
        for (uint8_t op : all_ops) {
            push_d(op, RM_RNE, D_PINF, D_ONE,  D_PINF, "Inf+Inf-D");
            push_d(op, RM_RNE, D_PINF, D_ONE,  D_NINF, "Inf-Inf-D");
            push_d(op, RM_RNE, D_NINF, D_ONE,  D_PINF, "NInf+Inf-D");
            push_d(op, RM_RNE, D_NINF, D_ONE,  D_NINF, "NInf+NInf-D");
            push_d(op, RM_RNE, D_TWO,  D_THREE, D_PINF, "Fin+Inf-D");
            push_d(op, RM_RNE, D_TWO,  D_THREE, D_NINF, "Fin+NInf-D");
            push_d(op, RM_RNE, D_PINF, D_TWO,  D_ONE,  "Inf*2+1-D");

            push_s(op, RM_RNE, S_PINF, S_ONE,  S_PINF, "Inf+Inf-S");
            push_s(op, RM_RNE, S_PINF, S_ONE,  S_NINF, "Inf-Inf-S");
            push_s(op, RM_RNE, S_NINF, S_ONE,  S_PINF, "NInf+Inf-S");
            push_s(op, RM_RNE, S_NINF, S_ONE,  S_NINF, "NInf+NInf-S");
            push_s(op, RM_RNE, S_TWO,  S_THREE, S_PINF, "Fin+Inf-S");
            push_s(op, RM_RNE, S_PINF, S_TWO,  S_ONE,  "Inf*2+1-S");
        }

        // Signed Zeros: FMUL with +/-0, FMA with 0*b +/- 0 across all 5 RMs
        uint64_t dzs[2] = {D_PZERO, D_NZERO};
        uint32_t szs[2] = {S_PZERO, S_NZERO};
        for (uint8_t op : all_ops) {
            for (uint8_t rm : all_rms) {
                for (int sa = 0; sa < 2; ++sa) {
                    for (int sc = 0; sc < 2; ++sc) {
                        push_d(op, rm, dzs[sa], D_ONE, dzs[sc], "zero-zero-D");
                        push_s(op, rm, szs[sa], S_ONE, szs[sc], "zero-zero-S");
                    }
                }
            }
        }

        // Exact 0 * b +/- finite C (normal, subnormal, raw exp==0 subnormal)
        for (uint8_t op : {CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD}) {
            push_d(op, RM_RNE, D_PZERO, D_TWO, D_THREE,  "0+normC-D");
            push_d(op, RM_RNE, D_NZERO, D_TWO, D_MINSUB, "0+subC-D", false, false, false);
            push_d(op, RM_RNE, D_PZERO, D_TWO, D_MAXSUB, "0+rawsubC-D", false, false, true);
            push_s(op, RM_RNE, S_PZERO, S_TWO, S_THREE,  "0+normC-S");
            push_s(op, RM_RNE, S_NZERO, S_TWO, S_MINSUB, "0+subC-S", false, false, false);
            push_s(op, RM_RNE, S_PZERO, S_TWO, S_MAXSUB, "0+rawsubC-S", false, false, true);
        }

        // --------------------------------------------------------------------
        // 3. Exact Cancellation to Zero (All 5 RMs: RDN -> -0, others -> +0)
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            push_d(CTRL_FMSUB,  rm, D_TWO, D_THREE, double_to_bits(6.0),  "cancel-FMSUB-D");
            push_d(CTRL_FNMSUB, rm, D_TWO, D_THREE, double_to_bits(6.0),  "cancel-FNMSUB-D");
            push_d(CTRL_FMADD,  rm, D_TWO, D_THREE, double_to_bits(-6.0), "cancel-FMADD-D");
            push_d(CTRL_FNMADD, rm, D_TWO, D_THREE, double_to_bits(-6.0), "cancel-FNMADD-D");
            push_s(CTRL_FMSUB,  rm, S_TWO, S_THREE, float_to_bits(6.0f),  "cancel-FMSUB-S");
            push_s(CTRL_FNMSUB, rm, S_TWO, S_THREE, float_to_bits(6.0f),  "cancel-FNMSUB-S");
            push_s(CTRL_FMADD,  rm, S_TWO, S_THREE, float_to_bits(-6.0f), "cancel-FMADD-S");
            push_s(CTRL_FNMADD, rm, S_TWO, S_THREE, float_to_bits(-6.0f), "cancel-FNMADD-S");
        }

        // --------------------------------------------------------------------
        // 4. Single-Rounding Precision (Catastrophic Cancellation of 106-bit Prod)
        // --------------------------------------------------------------------
        // (1 + 2^-52) * (1 + 2^-52) - (1 + 2^-51) = 2^-104 (exact!)
        push_d(CTRL_FMSUB, RM_RNE, 0x3FF0000000000001ULL, 0x3FF0000000000001ULL,
               0x3FF0000000000002ULL, "fma-exact-2^-104-D");
        // (1 + 2^-23) * (1 + 2^-23) - (1 + 2^-22) = 2^-46 (exact!)
        push_s(CTRL_FMSUB, RM_RNE, 0x3F800001U, 0x3F800001U,
               0x3F800002U, "fma-exact-2^-46-S");
        // (1 + 2^-26) * (1 - 2^-26) - 1 = -2^-52
        push_d(CTRL_FMSUB, RM_RNE, double_to_bits(1.0 + std::ldexp(1.0, -26)),
               double_to_bits(1.0 - std::ldexp(1.0, -26)), D_ONE, "fma-diff-sq-D");
        push_s(CTRL_FMSUB, RM_RNE, float_to_bits(1.0f + std::ldexp(1.0f, -12)),
               float_to_bits(1.0f - std::ldexp(1.0f, -12)), S_ONE, "fma-diff-sq-S");

        // --------------------------------------------------------------------
        // 5. Subnormals (Standard & Raw exp==0), Gradual Underflow, Tininess-After-Rounding
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            // Raw exp==0 subnormal inputs
            push_d(CTRL_FMUL,  rm, D_MINSUB, D_TWO, D_PZERO, "raw-subA-D", true, false, false);
            push_d(CTRL_FMUL,  rm, D_TWO, D_MAXSUB, D_PZERO, "raw-subB-D", false, true, false);
            push_d(CTRL_FMADD, rm, D_MINSUB, D_TWO, D_MINSUB, "raw-subABC-D", true, false, true);
            push_s(CTRL_FMUL,  rm, S_MINSUB, S_TWO, S_PZERO, "raw-subA-S", true, false, false);
            push_s(CTRL_FMUL,  rm, S_TWO, S_MAXSUB, S_PZERO, "raw-subB-S", false, true, false);
            push_s(CTRL_FMADD, rm, S_MINSUB, S_TWO, S_MINSUB, "raw-subABC-S", true, false, true);

            // Gradual underflow (exact and inexact subnormal results)
            push_d(CTRL_FMUL, rm, D_MINNORM, D_HALF, D_PZERO, "grad-uf-exact-D");
            push_d(CTRL_FMUL, rm, D_MINSUB,  D_HALF, D_PZERO, "grad-uf-inexact-D");
            push_d(CTRL_FMUL, rm, D_MINSUB | (1ULL << 63), D_HALF, D_PZERO, "grad-uf-neg-D");
            push_s(CTRL_FMUL, rm, S_MINNORM, S_HALF, S_PZERO, "grad-uf-exact-S");
            push_s(CTRL_FMUL, rm, S_MINSUB,  S_HALF, S_PZERO, "grad-uf-inexact-S");
            push_s(CTRL_FMUL, rm, S_MINSUB | (1U << 31), S_HALF, S_PZERO, "grad-uf-neg-S");

            // Tininess-after-rounding: max_subnormal + 0.5*ulp_sub -> min_normal (UF=0, NX=1 in RNE/RUP/RMM!)
            // Double: D_MAXSUB * 1.0 + 0.5*2^-1074 = D_MAXSUB * (1 + 2^-53)? Use FMADD:
            // D_MINSUB * 0.5 + D_MAXSUB = (2^-1022 - 2^-1074) + 2^-1075 = 2^-1022 - 2^-1075
            // Exact midpoint between MAXSUB (odd) and MINNORM (even) -> rounds to MINNORM in RNE/RUP/RMM!
            push_d(CTRL_FMADD, rm, D_MINSUB, D_HALF, D_MAXSUB, "tiny-after-rnd-pos-D");
            push_d(CTRL_FNMADD, rm, D_MINSUB, D_HALF, D_MAXSUB, "tiny-after-rnd-neg-D");
            push_s(CTRL_FMADD, rm, S_MINSUB, S_HALF, S_MAXSUB, "tiny-after-rnd-pos-S");
            push_s(CTRL_FNMADD, rm, S_MINSUB, S_HALF, S_MAXSUB, "tiny-after-rnd-neg-S");

            // Slightly above midpoint: D_MINSUB * 0.75 + D_MAXSUB -> strictly closer to MINNORM
            push_d(CTRL_FMADD, rm, D_MINSUB, double_to_bits(0.75), D_MAXSUB, "tiny-after-rnd-3q-D");
            push_s(CTRL_FMADD, rm, S_MINSUB, float_to_bits(0.75f), S_MAXSUB, "tiny-after-rnd-3q-S");
        }

        // --------------------------------------------------------------------
        // 6. Intermediate Product Overflow / Underflow Cancelled or Absorbed by opC
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            // Double: 2^512 * 2^512 = 2^1024 (overflows Double!) - 2^1023 = +2^1023 (normal!)
            uint64_t d_2p512  = (uint64_t)(512 + 1023) << 52;
            uint64_t d_2p1023 = (uint64_t)(1023 + 1023) << 52;
            push_d(CTRL_FMSUB, rm, d_2p512, d_2p512, d_2p1023, "interm-ovf-cancel-D");

            // Single: 2^64 * 2^64 = 2^128 (overflows Single!) - 2^127 = +2^127 (normal!)
            uint32_t s_2p64  = (uint32_t)(64 + 127) << 23;
            uint32_t s_2p127 = (uint32_t)(127 + 127) << 23;
            push_s(CTRL_FMSUB, rm, s_2p64, s_2p64, s_2p127, "interm-ovf-cancel-S");

            // Intermediate product extreme underflow (2^-1200) + 1.0 -> sticky bit rounds under RUP!
            uint64_t d_2m600 = (uint64_t)(-600 + 1023) << 52;
            push_d(CTRL_FMADD, rm, d_2m600, d_2m600, D_ONE, "interm-uf-sticky-D");
            push_d(CTRL_FMSUB, rm, d_2m600, d_2m600, D_ONE, "interm-uf-sub-D");

            uint32_t s_2m80 = (uint32_t)(-80 + 127) << 23;
            push_s(CTRL_FMADD, rm, s_2m80, s_2m80, S_ONE, "interm-uf-sticky-S");
            push_s(CTRL_FMSUB, rm, s_2m80, s_2m80, S_ONE, "interm-uf-sub-S");
        }

        // --------------------------------------------------------------------
        // 7. Alignment Boundary Sweep (exp_diff around -57, -56, 0, +56, +106, +161)
        // --------------------------------------------------------------------
        const int diffs[] = {-80, -58, -57, -56, -55, -53, -1, 0, 1, 52, 53, 55, 56, 57, 105, 106, 107, 160, 161, 162, 200};
        for (int d : diffs) {
            uint64_t c_d = (uint64_t)(1023 - d) << 52;
            push_d(CTRL_FMADD, RM_RNE, D_ONE, D_ONE, c_d, "align-add-D");
            push_d(CTRL_FMSUB, RM_RNE, D_ONE, D_ONE, c_d, "align-sub-D");
            push_d(CTRL_FMADD, RM_RUP, D_ONE, D_ONE, c_d, "align-rup-D");
            if (127 - d >= 1 && 127 - d <= 254) {
                uint32_t c_s = (uint32_t)(127 - d) << 23;
                push_s(CTRL_FMADD, RM_RNE, S_ONE, S_ONE, c_s, "align-add-S");
                push_s(CTRL_FMSUB, RM_RNE, S_ONE, S_ONE, c_s, "align-sub-S");
            }
        }

        // --------------------------------------------------------------------
        // 8. Overflow Saturation (+/-Inf vs +/-MAX_FINITE across all 5 RMs)
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            push_d(CTRL_FMUL,   rm, D_MAXFIN, D_TWO, D_PZERO, "ovf-pos-D");
            push_d(CTRL_FMUL,   rm, D_MAXFIN | (1ULL << 63), D_TWO, D_PZERO, "ovf-neg-D");
            push_d(CTRL_FMADD,  rm, D_MAXFIN, D_ONE, D_MAXFIN, "ovf-fma-pos-D");
            push_d(CTRL_FNMADD, rm, D_MAXFIN, D_ONE, D_MAXFIN, "ovf-fma-neg-D");

            push_s(CTRL_FMUL,   rm, S_MAXFIN, S_TWO, S_PZERO, "ovf-pos-S");
            push_s(CTRL_FMUL,   rm, S_MAXFIN | (1U << 31), S_TWO, S_PZERO, "ovf-neg-S");
            push_s(CTRL_FMADD,  rm, S_MAXFIN, S_ONE, S_MAXFIN, "ovf-fma-pos-S");
            push_s(CTRL_FNMADD, rm, S_MAXFIN, S_ONE, S_MAXFIN, "ovf-fma-neg-S");
        }

        // --------------------------------------------------------------------
        // 9. Mid-Flight Asynchronous Reset Recovery Test
        // --------------------------------------------------------------------
        {
            FMA_Core_InTx rst_tx;
            rst_tx.fmt     = 1;
            rst_tx.FPUCtrl = CTRL_FMADD;
            rst_tx.rm      = RM_RNE;
            rst_tx.opA     = fp_from_ieee64(D_TWO);
            rst_tx.opB     = fp_from_ieee64(D_THREE);
            rst_tx.opC     = fp_from_ieee64(D_ONE);
            rst_tx.desc    = "mid-fsm-async-reset";
            rst_tx.inject_mid_reset   = true;
            rst_tx.reset_after_cycles = 4; // assert reset mid-FSM (ADD_HI state)
            tx_queue.push(rst_tx);
            // Immediately follow with normal finite & fast-path ops to confirm clean recovery
            push_d(CTRL_FMADD, RM_RNE, D_TWO, D_THREE, D_ONE, "post-reset-10c-D");
            push_s(CTRL_FMUL,  RM_RNE, S_PZERO, S_THREE, S_ONE, "post-reset-1c-S");
        }

        // --------------------------------------------------------------------
        // 10. High-Volume Seeded Randomized Stress (1500 transactions)
        // --------------------------------------------------------------------
        std::mt19937 rng(seed);
        for (int i = 0; i < 1500; ++i) {
            uint8_t op  = all_ops[rng() % 5];
            uint8_t rm  = all_rms[rng() % 5];
            uint8_t fmt = (uint8_t)(rng() & 1U);
            bool raw_sub = ((rng() % 5) == 0);
            if (fmt == 1) {
                uint64_t a = rand_double_bits(rng);
                uint64_t b = rand_double_bits(rng);
                uint64_t c = rand_double_bits(rng);
                // 10% chance: force near-cancellation (c ~= -(a*b))
                if ((rng() % 10) == 0) {
                    double da, db;
                    std::memcpy(&da, &a, 8);
                    std::memcpy(&db, &b, 8);
                    double dc = da * db;
                    if (std::isfinite(dc) && dc != 0.0) {
                        uint64_t bc = double_to_bits(dc);
                        // Perturb LSBs slightly
                        int delta = (int)(rng() % 9) - 4;
                        bc = (uint64_t)((int64_t)bc + delta);
                        if (rng() & 1U) bc ^= (1ULL << 63);
                        c = bc;
                    }
                }
                push_d(op, rm, a, b, c, "rand-D", raw_sub, raw_sub, raw_sub);
            } else {
                uint32_t a = rand_float_bits(rng);
                uint32_t b = rand_float_bits(rng);
                uint32_t c = rand_float_bits(rng);
                if ((rng() % 10) == 0) {
                    float fa, fb;
                    std::memcpy(&fa, &a, 4);
                    std::memcpy(&fb, &b, 4);
                    float fc = fa * fb;
                    if (std::isfinite(fc) && fc != 0.0f) {
                        uint32_t bc = float_to_bits(fc);
                        int delta = (int)(rng() % 9) - 4;
                        bc = (uint32_t)((int32_t)bc + delta);
                        if (rng() & 1U) bc ^= (1U << 31);
                        c = bc;
                    }
                }
                push_s(op, rm, a, b, c, "rand-S", raw_sub, raw_sub, raw_sub);
            }
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    FMA_Core_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER (Assigns seq_id & Drives DUT Input Pins)
// ============================================================================
class FMA_Core_Driver {
public:
    VFMA_Core_dv* dut;
    FMA_Core_Generator& gen;
    uint64_t next_seq_id = 1;

    bool in_flight = false;
    bool cur_inject_reset = false;
    int  cur_reset_countdown = 0;
    bool mid_reset_active = false;

    FMA_Core_Driver(VFMA_Core_dv* d, FMA_Core_Generator& g) : dut(d), gen(g) {}

    void drive_idle() {
        dut->start   = 0;
        dut->fmt     = 0;
        dut->FPUCtrl = CTRL_FMUL;
        dut->rm      = RM_RNE;
        FpUnpacked z{};
        dut->opA = pack_fp_data_t(z);
        dut->opB = pack_fp_data_t(z);
        dut->opC = pack_fp_data_t(z);
    }

    void drive_tx(const FMA_Core_InTx& tx) {
        dut->start   = 1;
        dut->fmt     = tx.fmt & 1U;
        dut->FPUCtrl = tx.FPUCtrl & 0x1FU;
        dut->rm      = tx.rm & 0x7U;
        dut->opA     = pack_fp_data_t(tx.opA);
        dut->opB     = pack_fp_data_t(tx.opB);
        dut->opC     = pack_fp_data_t(tx.opC);
    }

    bool done_driving() const {
        return !in_flight && !mid_reset_active && !gen.has_next();
    }

    // Called at start of each cycle (before combinational eval)
    void pre_cycle(bool ext_reset) {
        if (ext_reset) {
            dut->reset = 1;
            drive_idle();
            in_flight = false;
            mid_reset_active = false;
            return;
        }

        if (mid_reset_active) {
            // Release mid-flight reset after 1 cycle
            dut->reset = 0;
            drive_idle();
            mid_reset_active = false;
            in_flight = false;
            return;
        }

        dut->reset = 0;

        if (in_flight) {
            // Deassert start strobe after launch cycle
            dut->start = 0;
            if (cur_inject_reset) {
                if (--cur_reset_countdown <= 0) {
                    dut->reset = 1;
                    drive_idle();
                    in_flight = false;
                    cur_inject_reset = false;
                    mid_reset_active = true;
                }
            }
            return;
        }

        if (gen.has_next()) {
            FMA_Core_InTx tx = gen.next();
            tx.seq_id = next_seq_id++;
            drive_tx(tx);
            in_flight = true;
            cur_inject_reset = tx.inject_mid_reset;
            cur_reset_countdown = tx.reset_after_cycles;
        } else {
            drive_idle();
        }
    }

    // Called after combinational eval to check if DUT completed this cycle
    void post_eval() {
        if (dut->reset) {
            in_flight = false;
            return;
        }
        if (in_flight && dut->done) {
            in_flight = false;
            cur_inject_reset = false;
        }
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Independent Golden Reference Model)
// ============================================================================
class FMA_Core_Checker {
public:
    std::map<uint64_t, FMA_Core_InTx> pending_in;
    int pass_count = 0;
    int fail_count = 0;
    int reset_abort_count = 0;

    struct CheckDetail {
        bool        ok = true;
        uint64_t    exp_result = 0;
        uint8_t     exp_fflags = 0;
        uint64_t    exp_latency = 0;
        std::string reason;
    };

    void write_input(const FMA_Core_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    void on_reset() {
        if (!pending_in.empty()) {
            reset_abort_count += (int)pending_in.size();
            pending_in.clear();
        }
    }

    CheckDetail write_output(const FMA_Core_OutTx& out_tx, FMA_Core_InTx& matched_in) {
        CheckDetail d;
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            d.ok = false;
            d.reason = "Unexpected output for unrecorded seq_id=" + std::to_string(out_tx.seq_id);
            return d;
        }
        matched_in = it->second;
        pending_in.erase(it);

        GoldenResult g = golden_fma(matched_in.FPUCtrl, matched_in.fmt, matched_in.rm,
                                    matched_in.opA, matched_in.opB, matched_in.opC);
        d.exp_result  = g.result;
        d.exp_fflags  = g.fflags;
        d.exp_latency = g.exp_latency;

        bool res_ok = (out_tx.result == g.result);
        bool flg_ok = ((out_tx.fflags & 0x1FU) == (g.fflags & 0x1FU));
        bool lat_ok = (out_tx.latency_cycles == g.exp_latency);

        d.ok = res_ok && flg_ok && lat_ok;
        if (d.ok) {
            pass_count++;
        } else {
            fail_count++;
            std::ostringstream oss;
            oss << "FAIL [";
            if (!res_ok) {
                oss << "res exp=" << u64_hex_str(g.result) << " got=" << u64_hex_str(out_tx.result) << " ";
            }
            if (!flg_ok) {
                oss << "fflags exp=" << fflags_str(g.fflags) << " got=" << fflags_str(out_tx.fflags) << " ";
            }
            if (!lat_ok) {
                oss << "lat exp=" << g.exp_latency << "c got=" << out_tx.latency_cycles << "c";
            }
            oss << "]";
            d.reason = oss.str();
            if (fail_count <= 20) {
                std::cerr << "[FAIL] SEQ#" << out_tx.seq_id << " cyc=" << out_tx.complete_cycle
                          << " " << ctrl_name(matched_in.FPUCtrl) << (matched_in.fmt ? " D " : " S ")
                          << rm_name(matched_in.rm) << " " << d.reason << "\n";
            }
        }
        return d;
    }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Observes ONLY const VFMA_Core_dv* dut)
// ============================================================================
class FMA_Core_InMonitor {
public:
    const VFMA_Core_dv* dut;
    uint64_t mon_seq_id = 0;
    bool     busy = false;
    FMA_Core_InTx active_tx{};

    explicit FMA_Core_InMonitor(const VFMA_Core_dv* d) : dut(d) {}

    // Returns true if a new transaction was launched on this cycle
    bool sample(uint64_t cycle, FMA_Core_Checker& checker, FMA_Core_InTx& out_launched) {
        if (dut->reset) {
            busy = false;
            checker.on_reset();
            return false;
        }
        if (!busy && dut->start) {
            FMA_Core_InTx tx;
            tx.seq_id      = ++mon_seq_id;
            tx.start_cycle = cycle;
            tx.fmt         = dut->fmt & 1U;
            tx.FPUCtrl     = dut->FPUCtrl & 0x1FU;
            tx.rm          = dut->rm & 0x7U;
            tx.opA         = unpack_fp_data_t(dut->opA);
            tx.opB         = unpack_fp_data_t(dut->opB);
            tx.opC         = unpack_fp_data_t(dut->opC);

            checker.write_input(tx);
            active_tx = tx;
            out_launched = tx;
            if (!dut->done) {
                busy = true;
            }
            return true;
        }
        if (busy && dut->done) {
            busy = false;
        }
        return false;
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Observes ONLY const VFMA_Core_dv* dut)
// ============================================================================
class FMA_Core_OutMonitor {
public:
    const VFMA_Core_dv* dut;
    uint64_t mon_seq_id = 0;
    bool     tracking = false;
    uint64_t active_seq_id = 0;
    uint64_t active_start_cycle = 0;
    int      spurious_done_count = 0;

    explicit FMA_Core_OutMonitor(const VFMA_Core_dv* d) : dut(d) {}

    // Returns true if a transaction completed on this cycle
    bool sample(uint64_t cycle, FMA_Core_OutTx& out_tx) {
        if (dut->reset) {
            if (dut->done) {
                spurious_done_count++;
            }
            tracking = false;
            return false;
        }
        // Track launches passively from dut->start
        if (!tracking && dut->start) {
            active_seq_id      = ++mon_seq_id;
            active_start_cycle = cycle;
            tracking = true;
        }
        if (dut->done) {
            if (!tracking) {
                spurious_done_count++;
                return false;
            }
            out_tx.seq_id         = active_seq_id;
            out_tx.complete_cycle = cycle;
            out_tx.latency_cycles = cycle - active_start_cycle + 1;
            out_tx.result         = dut->result;
            out_tx.fflags         = dut->fflags & 0x1FU;
            out_tx.done           = dut->done & 1U;
            tracking = false;
            return true;
        }
        return false;
    }
};

// ============================================================================
// MAIN SIMULATION LOOP
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    uint32_t seed = 0;
    bool seed_provided = false;
    bool vcd_trace = false;
    std::string trace_file_path = "../FMA_Core.trace";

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

    VFMA_Core_dv* dut = new VFMA_Core_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("FMA_Core_waveform.vcd");
    }

    FMA_Core_Generator  gen;
    gen.generate(seed);
    FMA_Core_Driver     drv(dut, gen);
    FMA_Core_InMonitor  in_mon(dut);
    FMA_Core_OutMonitor out_mon(dut);
    FMA_Core_Checker    checker;
    TraceLogger         logger;
    logger.open(trace_file_path, seed);

    uint64_t sim_time = 0;
    uint64_t cycle = 0;
    const uint64_t max_cycles = 60000;
    int idle_drain = 0;

    dut->clk = 0;
    dut->reset = 1;
    drv.drive_idle();
    dut->eval();

    while (cycle < max_cycles) {
        bool init_reset = (cycle < 3);

        // 1. Drive inputs for this cycle (clk=0 phase)
        dut->clk = 0;
        drv.pre_cycle(init_reset);
        dut->eval();
        if (tfp) tfp->dump(sim_time);
        sim_time += 5;

        // 2. Passive pin-level monitoring (pre-posedge combinational observation)
        FMA_Core_InTx launched_tx{};
        FMA_Core_OutTx completed_tx{};
        bool launched  = in_mon.sample(cycle, checker, launched_tx);
        bool completed = out_mon.sample(cycle, completed_tx);

        // 3. Log cycle activity (collapsed for RESET/IDLE/BUSY, explicit for LAUNCH/COMPLETE/FAIL)
        if (dut->reset) {
            logger.log_collapsible(cycle, TraceLogger::RUN_RESET, 0);
        } else if (launched && completed) {
            // 1c combinational fast path
            FMA_Core_InTx matched_in{};
            auto chk = checker.write_output(completed_tx, matched_in);
            std::string msg = chk.ok
                ? ("FAST COMPLETE (" + std::to_string(completed_tx.latency_cycles) + "c) -> PASS")
                : chk.reason;
            logger.log_event(cycle, completed_tx.seq_id, &matched_in, true,
                             completed_tx.result, completed_tx.fflags, msg);
        } else if (launched) {
            logger.log_event(cycle, launched_tx.seq_id, &launched_tx, false, 0, 0, "LAUNCH (FSM)");
        } else if (completed) {
            FMA_Core_InTx matched_in{};
            auto chk = checker.write_output(completed_tx, matched_in);
            std::string msg = chk.ok
                ? ("COMPLETE (" + std::to_string(completed_tx.latency_cycles) + "c) -> PASS")
                : chk.reason;
            logger.log_event(cycle, completed_tx.seq_id, &matched_in, true,
                             completed_tx.result, completed_tx.fflags, msg);
        } else if (in_mon.busy) {
            logger.log_collapsible(cycle, TraceLogger::RUN_BUSY, in_mon.active_tx.seq_id);
        } else {
            logger.log_collapsible(cycle, TraceLogger::RUN_IDLE, 0);
        }

        drv.post_eval();

        // 4. Rising clock edge
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time);
        sim_time += 5;

        cycle++;

        if (!init_reset && drv.done_driving()) {
            if (++idle_drain >= 3) break;
        }
    }

    // Check for any dangling uncompleted transactions or spurious done strobes
    if (!checker.pending_in.empty()) {
        std::cerr << "[ERROR] " << checker.pending_in.size() << " transactions never completed!\n";
        checker.fail_count += (int)checker.pending_in.size();
    }
    if (out_mon.spurious_done_count > 0) {
        std::cerr << "[ERROR] Detected " << out_mon.spurious_done_count << " spurious done strobes!\n";
        checker.fail_count += out_mon.spurious_done_count;
    }

    int total_verified = checker.pass_count + checker.fail_count;
    logger.close(total_verified, checker.pass_count, checker.fail_count);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " FMA_Core Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed          : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Total Cycles       : " << cycle << "\n";
    std::cout << " Sequences Verified : " << total_verified << "\n";
    std::cout << " Reset Aborts       : " << checker.reset_abort_count << "\n";
    std::cout << " Passed             : " << checker.pass_count << "\n";
    std::cout << " Failed             : " << checker.fail_count << "\n";
    std::cout << " Trace File         : verif/Execute/FMA_Core/FMA_Core.trace\n";
    std::cout << "========================================================\n";

    return (checker.fail_count == 0) ? 0 : 1;
}
