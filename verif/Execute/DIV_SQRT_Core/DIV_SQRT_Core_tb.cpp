// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: DIV_SQRT_Core (Execute)
// Location: verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/DIV_SQRT_Core.json
//   - docs/RTL_Documentation.pdf
//
// Full RV32F (Single, fmt=0, NaN-boxed) & RV32D (Double, fmt=1) Verification:
//   - Both operations: FDIV (5'b00011) and FSQRT (5'b01011)
//   - All 5 IEEE-754 rounding modes: RNE, RTZ, RDN, RUP, RMM
//   - 1-cycle combinational fast path (1c inclusive, 0 clock edges):
//     qNaN, sNaN, 0/0, Inf/Inf, Inf/finite, Inf/0 (DZ=0), finite/0 (DZ=1),
//     0/finite, 0/Inf, finite/Inf, FSQRT(+/-0, +Inf, -Inf, -finite, NaN)
//   - FSQRT opB isolation (sNaN/qNaN/0/Inf on opB completely ignored)
//   - Multi-cycle 6-state Carry-Save SRT Radix-4 FSM (FDIV.S 19c, FSQRT.S 17c,
//     FDIV.D 34c, FSQRT.D 32c): exact & inexact normals, exact halfway ties
//     (RNE vs RMM), subnormal inputs (standard & raw exp==0), gradual underflow,
//     tininess-after-rounding (max_sub -> min_norm with UF=0, NX=1), overflow
//     saturation (+/-Inf vs +/-MAX_FINITE across all 5 RMs), QDS/CPA restoration
//   - Asynchronous reset mid-FSM recovery (PRE_ALIGN, ITER, CPA, NORM, ROUND)
//     & high-volume seeded random stress
//
// Architecture (Strict Passive Pin-Level Monitoring):
//   1. DIV_SQRT_Core_Generator  : Directed, corner-case, & seeded random items
//   2. DIV_SQRT_Core_Driver     : Assigns seq_id & drives DUT input pins
//   3. DIV_SQRT_Core_InMonitor  : Passive observer (const VDIV_SQRT_Core_dv*)
//   4. DIV_SQRT_Core_OutMonitor : Passive observer (const VDIV_SQRT_Core_dv*)
//   5. DIV_SQRT_Core_Checker    : Independent exact __uint128_t IEEE-754 model
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VDIV_SQRT_Core_dv.h"

#include <algorithm>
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
// Documented Encodings (docs/rtl_docs_db/Execute/DIV_SQRT_Core.json)
// ============================================================================
enum DIV_FPUCtrl : uint8_t {
    CTRL_FDIV  = 0b00011, // opA / opB
    CTRL_FSQRT = 0b01011  // sqrt(opA), ignores opB
};

enum DIV_RM : uint8_t {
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

static const char* op_name(uint8_t ctrl, uint8_t fmt) {
    if ((ctrl & 0x1FU) == CTRL_FDIV)  return fmt ? "FDIV.D " : "FDIV.S ";
    if ((ctrl & 0x1FU) == CTRL_FSQRT) return fmt ? "FSQRT.D" : "FSQRT.S";
    return "UNK    ";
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

static std::string hex64(uint64_t v) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "0x%016llX", (unsigned long long)v);
    return std::string(buf);
}

static std::string hex32(uint32_t v) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%08X", v);
    return std::string(buf);
}

// ============================================================================
// 70-bit fp_data_t Helpers (docs/rtl_docs_db/Execute/DIV_SQRT_Core.json)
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

// Reconstruct displayable IEEE-754 hex from unpacked fp_data_t (for passive trace)
static std::string fp_to_display_hex(const FpUnpacked& fp, uint8_t fmt) {
    if (fmt) {
        uint64_t bits = ((uint64_t)(fp.sign & 1U) << 63);
        if (fp.is_zero) {
            // bits already signed zero
        } else if (fp.is_inf) {
            bits |= 0x7FF0000000000000ULL;
        } else if (fp.is_nan) {
            uint64_t m = fp.frac & 0x000FFFFFFFFFFFFFULL;
            if (m == 0) m = fp.is_snan ? 1ULL : (1ULL << 51);
            bits |= 0x7FF0000000000000ULL | m;
        } else if (fp.is_sub) {
            bits |= (fp.frac & 0x000FFFFFFFFFFFFFULL);
        } else {
            bits |= ((uint64_t)(fp.exp & 0x7FFU) << 52) | (fp.frac & 0x000FFFFFFFFFFFFFULL);
        }
        return hex64(bits);
    } else {
        uint32_t bits = ((uint32_t)(fp.sign & 1U) << 31);
        if (fp.is_zero) {
            // signed zero
        } else if (fp.is_inf) {
            bits |= 0x7F800000U;
        } else if (fp.is_nan) {
            uint32_t m = (uint32_t)((fp.frac >> 29) & 0x7FFFFFU);
            if (m == 0) m = fp.is_snan ? 1U : (1U << 22);
            bits |= 0x7F800000U | m;
        } else if (fp.is_sub) {
            bits |= (uint32_t)((fp.frac >> 29) & 0x7FFFFFU);
        } else {
            uint32_t e8 = (fp.exp >= 896U) ? (uint32_t)(fp.exp - 896U) : 0U;
            bits |= ((e8 & 0xFFU) << 23) | (uint32_t)((fp.frac >> 29) & 0x7FFFFFU);
        }
        return "        " + hex32(bits); // pad to 18 chars to match hex64
    }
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

// ============================================================================
// Exact Integer Square Root for __uint128_t (for Independent Golden Model)
// Returns floor(sqrt(n)) for any n < 2^126.
// ============================================================================
static uint64_t isqrt128(__uint128_t n) {
    if (n == 0) return 0;
    // Binary search over [0, 2^63 - 1]
    uint64_t lo = 0;
    uint64_t hi = (1ULL << 63) - 1ULL;
    while (lo < hi) {
        uint64_t mid = lo + ((hi - lo + 1ULL) >> 1);
        __uint128_t sq = (__uint128_t)mid * (__uint128_t)mid;
        if (sq <= n) {
            lo = mid;
        } else {
            hi = mid - 1ULL;
        }
    }
    // Mathematical exactness self-check
    assert((__uint128_t)lo * (__uint128_t)lo <= n);
    assert((__uint128_t)(lo + 1ULL) * (__uint128_t)(lo + 1ULL) > n);
    return lo;
}

// ============================================================================
// Independent Exact IEEE-754 Golden Reference Model (FDIV & FSQRT)
// Derived strictly from docs/rtl_docs_db/Execute/DIV_SQRT_Core.json
// ============================================================================
struct GoldenResult {
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint64_t expected_latency = 1; // 1c fast path, 19c FDIV.S, 17c FSQRT.S, 34c FDIV.D, 32c FSQRT.D
};

static void normalize_finite_nonzero(const FpUnpacked& fp, uint8_t fmt,
                                     int32_t& unbiased_exp, uint64_t& norm_frac53) {
    uint64_t f = fp.frac & 0x001FFFFFFFFFFFFFULL;
    int32_t eff_exp = (int32_t)fp.exp;
    if (fp.is_sub && eff_exp == 0) {
        eff_exp = fmt ? 1 : 897;
    }
    int32_t shift = 0;
    while (f != 0 && ((f >> 52) & 1ULL) == 0) {
        f <<= 1;
        shift++;
    }
    unbiased_exp = (eff_exp - 1023) - shift;
    norm_frac53  = f;
}

static GoldenResult round_and_pack(uint8_t sign, int32_t e_res, uint64_t sig_p,
                                   uint8_t g, uint8_t r, uint8_t s,
                                   uint8_t fmt, uint8_t rm, bool is_sqrt) {
    GoldenResult gr;
    if (is_sqrt) {
        gr.expected_latency = fmt ? 32ULL : 17ULL;
    } else {
        gr.expected_latency = fmt ? 34ULL : 19ULL;
    }

    const int p     = fmt ? 53 : 24;
    const int e_min = fmt ? -1022 : -126;
    const int e_max = fmt ?  1023 :  127;
    const int bias  = fmt ?  1023 :  127;

    uint64_t v = (sig_p << 3) | ((uint64_t)(g & 1U) << 2) |
                 ((uint64_t)(r & 1U) << 1) | (uint64_t)(s & 1U);

    bool subnormal_path = (e_res < e_min);
    if (subnormal_path) {
        int shift = e_min - e_res;
        if (shift >= p + 3) {
            v = (v != 0) ? 1ULL : 0ULL;
        } else {
            uint64_t lost_mask = (1ULL << shift) - 1ULL;
            bool lost_nz = (v & lost_mask) != 0;
            v = (v >> shift) | (lost_nz ? 1ULL : 0ULL);
        }
        e_res = e_min;
    }

    uint64_t sig = v >> 3;
    uint8_t  g_f = (uint8_t)((v >> 2) & 1ULL);
    uint8_t  r_f = (uint8_t)((v >> 1) & 1ULL);
    uint8_t  s_f = (uint8_t)(v & 1ULL);

    bool sticky = (r_f != 0) || (s_f != 0);
    bool lsb    = (sig & 1ULL) != 0;
    bool nx     = (g_f != 0) || sticky;

    bool inc = false;
    switch (rm & 0x7U) {
        case RM_RNE: inc = (g_f != 0) && (sticky || lsb); break;
        case RM_RTZ: inc = false;                         break;
        case RM_RDN: inc = (sign != 0) && nx;             break;
        case RM_RUP: inc = (sign == 0) && nx;             break;
        case RM_RMM: inc = (g_f != 0);                    break;
        default:     inc = (g_f != 0) && (sticky || lsb); break;
    }

    uint64_t sig_rounded = sig + (inc ? 1ULL : 0ULL);
    uint8_t flags = 0;

    if (subnormal_path) {
        if (sig_rounded == (1ULL << (p - 1))) {
            // Tininess after rounding: rounded up to minimum normal -> UF = 0!
            if (nx) flags |= FLAG_NX;
            if (fmt) {
                gr.result = ((uint64_t)(sign & 1U) << 63) | (1ULL << 52);
            } else {
                gr.result = 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) | (1ULL << 23);
            }
        } else {
            // Remains subnormal (or signed zero if sig_rounded == 0)
            if (nx) flags |= (FLAG_UF | FLAG_NX);
            if (fmt) {
                gr.result = ((uint64_t)(sign & 1U) << 63) | (sig_rounded & 0x000FFFFFFFFFFFFFULL);
            } else {
                gr.result = 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) | (sig_rounded & 0x7FFFFFULL);
            }
        }
        gr.fflags = flags;
        return gr;
    }

    // Normal path
    if (sig_rounded == (1ULL << p)) {
        sig_rounded >>= 1;
        e_res += 1;
    }

    if (e_res > e_max) {
        flags = FLAG_OF | FLAG_NX;
        bool ovf_to_inf = false;
        switch (rm & 0x7U) {
            case RM_RNE: ovf_to_inf = true;          break;
            case RM_RMM: ovf_to_inf = true;          break;
            case RM_RTZ: ovf_to_inf = false;         break;
            case RM_RDN: ovf_to_inf = (sign != 0);   break;
            case RM_RUP: ovf_to_inf = (sign == 0);   break;
            default:     ovf_to_inf = true;          break;
        }
        gr.result = ovf_to_inf ? pack_inf(sign, fmt) : pack_max_finite(sign, fmt);
        gr.fflags = flags;
        return gr;
    }

    if (nx) flags |= FLAG_NX;
    uint64_t exp_biased = (uint64_t)(e_res + bias);
    if (fmt) {
        gr.result = ((uint64_t)(sign & 1U) << 63) | (exp_biased << 52) | (sig_rounded & 0x000FFFFFFFFFFFFFULL);
    } else {
        gr.result = 0xFFFFFFFF00000000ULL | ((uint64_t)(sign & 1U) << 31) |
                    (exp_biased << 23) | (sig_rounded & 0x7FFFFFULL);
    }
    gr.fflags = flags;
    return gr;
}

static GoldenResult compute_golden(const FpUnpacked& a, const FpUnpacked& b,
                                   uint8_t ctrl, uint8_t fmt, uint8_t rm) {
    GoldenResult gr;
    bool is_sqrt = ((ctrl & 0x1FU) == CTRL_FSQRT);

    if (is_sqrt) {
        // opB is completely ignored during FSQRT
        if (a.is_nan) {
            gr.result = canonical_qnan(fmt);
            gr.fflags = a.is_snan ? FLAG_NV : 0;
            gr.expected_latency = 1;
            return gr;
        }
        if (a.is_zero) {
            gr.result = pack_zero(a.sign, fmt);
            gr.fflags = 0;
            gr.expected_latency = 1;
            return gr;
        }
        if (a.sign) {
            // Negative non-zero (finite or -Inf) -> canonical qNaN, NV=1
            gr.result = canonical_qnan(fmt);
            gr.fflags = FLAG_NV;
            gr.expected_latency = 1;
            return gr;
        }
        if (a.is_inf) {
            // +Inf -> +Inf, fflags=0
            gr.result = pack_inf(0, fmt);
            gr.fflags = 0;
            gr.expected_latency = 1;
            return gr;
        }

        // Finite positive non-zero FSQRT
        int32_t e_a = 0;
        uint64_t m_a = 0;
        normalize_finite_nonzero(a, fmt, e_a, m_a);

        int32_t e_res = 0;
        __uint128_t rad = 0;
        if ((e_a & 1) == 0) {
            e_res = e_a / 2;
            rad   = (__uint128_t)m_a;
        } else {
            e_res = (e_a - 1) / 2;
            rad   = (__uint128_t)m_a << 1;
        }

        // Exact 55-bit root (53-bit sig + G + R) in [2^54, 2^55 - 1]
        __uint128_t R = rad << 56;
        uint64_t q55 = isqrt128(R);
        bool rem_nz = ((__uint128_t)q55 * (__uint128_t)q55 != R);

        if (fmt) {
            uint64_t sig53 = q55 >> 2;
            uint8_t  g     = (uint8_t)((q55 >> 1) & 1ULL);
            uint8_t  r     = (uint8_t)(q55 & 1ULL);
            uint8_t  s     = rem_nz ? 1U : 0U;
            return round_and_pack(0, e_res, sig53, g, r, s, fmt, rm, true);
        } else {
            uint64_t sig24 = q55 >> 31;
            uint8_t  g     = (uint8_t)((q55 >> 30) & 1ULL);
            uint8_t  r     = (uint8_t)((q55 >> 29) & 1ULL);
            uint8_t  s     = (((q55 & ((1ULL << 29) - 1ULL)) != 0) || rem_nz) ? 1U : 0U;
            return round_and_pack(0, e_res, sig24, g, r, s, fmt, rm, true);
        }
    } else {
        // FDIV (opA / opB)
        uint8_t div_sign = (uint8_t)((a.sign ^ b.sign) & 1U);

        if (a.is_nan || b.is_nan) {
            gr.result = canonical_qnan(fmt);
            gr.fflags = (a.is_snan || b.is_snan) ? FLAG_NV : 0;
            gr.expected_latency = 1;
            return gr;
        }
        if ((a.is_zero && b.is_zero) || (a.is_inf && b.is_inf)) {
            gr.result = canonical_qnan(fmt);
            gr.fflags = FLAG_NV;
            gr.expected_latency = 1;
            return gr;
        }
        if (a.is_inf) {
            // Inf / finite or Inf / 0 -> pack_inf(div_sign), DZ=0
            gr.result = pack_inf(div_sign, fmt);
            gr.fflags = 0;
            gr.expected_latency = 1;
            return gr;
        }
        if (b.is_zero) {
            // finite non-zero / 0 -> pack_inf(div_sign), DZ=1
            gr.result = pack_inf(div_sign, fmt);
            gr.fflags = FLAG_DZ;
            gr.expected_latency = 1;
            return gr;
        }
        if (a.is_zero || b.is_inf) {
            // 0/finite, 0/Inf, finite/Inf -> pack_zero(div_sign), fflags=0
            gr.result = pack_zero(div_sign, fmt);
            gr.fflags = 0;
            gr.expected_latency = 1;
            return gr;
        }

        // Finite non-zero FDIV
        int32_t e_a = 0, e_b = 0;
        uint64_t m_a = 0, m_b = 0;
        normalize_finite_nonzero(a, fmt, e_a, m_a);
        normalize_finite_nonzero(b, fmt, e_b, m_b);

        int32_t e_res = e_a - e_b;
        __uint128_t num = (__uint128_t)m_a;
        if (m_a < m_b) {
            num <<= 1;
            e_res -= 1;
        }

        const int shift_bits = fmt ? 54 : 25;
        __uint128_t num_scaled = num << shift_bits;
        uint64_t q_p = (uint64_t)(num_scaled / (__uint128_t)m_b);
        bool rem_nz  = (num_scaled % (__uint128_t)m_b) != 0;

        uint64_t sig_p = q_p >> 2;
        uint8_t  g     = (uint8_t)((q_p >> 1) & 1ULL);
        uint8_t  r     = (uint8_t)(q_p & 1ULL);
        uint8_t  s     = rem_nz ? 1U : 0U;
        return round_and_pack(div_sign, e_res, sig_p, g, r, s, fmt, rm, false);
    }
}

// ============================================================================
// Transaction Structs
// ============================================================================
struct DIV_SQRT_Core_InTx {
    uint64_t    seq_id      = 0;
    uint64_t    start_cycle = 0;
    std::string desc;
    uint8_t     fmt         = 0;
    VlWide<3>   opA{};
    VlWide<3>   opB{};
    uint8_t     FPUCtrl     = CTRL_FDIV;
    uint8_t     rm          = RM_RNE;
    bool        inject_mid_reset = false;
    uint32_t    reset_after_cycles = 0;
};

struct DIV_SQRT_Core_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t result         = 0;
    uint8_t  fflags         = 0;
    uint8_t  done           = 0;
};

struct CheckVerdict {
    bool        passed   = true;
    uint64_t    exp_res  = 0;
    uint8_t     exp_fl   = 0;
    uint64_t    exp_lat  = 0;
    std::string detail;
};

// ============================================================================
// Cycle-Collapsed Trace Logger (Strict Column Alignment)
// Columns:
//   Cycle        (11): "   Cycle   "
//   SeqID        (10): "  SeqID   "
//   Op           ( 9): "   Op    "
//   RM           ( 5): " RM  "
//   opA          (20): "   opA (IEEE Hex)   "
//   opB          (20): "   opB (IEEE Hex)   "
//   Result       (20): "    Result (Hex)    "
//   Flags        ( 7): " Flags "
//   Event & Verdict
// ============================================================================
class TraceLogger {
public:
    std::ofstream ofs;

    // Pending collapsible run state
    enum RunKind { RUN_NONE, RUN_RESET, RUN_IDLE, RUN_STALL };
    RunKind     run_kind   = RUN_NONE;
    uint64_t    run_start  = 0;
    uint64_t    run_end    = 0;
    uint64_t    run_seq    = 0;
    std::string run_op;
    std::string run_rm;
    std::string run_opa;
    std::string run_opb;

    void open(const std::string& path, uint32_t seed) {
        ofs.open(path);
        ofs << "========================================================================================================================================\n";
        ofs << " DIV_SQRT_Core Black-Box Verilator Cycle-Collapsed Trace\n";
        ofs << " Spec Source : docs/rtl_docs_db/Execute/DIV_SQRT_Core.json & docs/RTL_Documentation.pdf\n";
        ofs << " Testbench   : verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp\n";
        ofs << " Seed        : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "========================================================================================================================================\n";
        ofs << "     Cycle     |  SeqID   |   Op    | RM  |   opA (IEEE Hex)   |   opB (IEEE Hex)   |    Result (Hex)    | Flags | Event & Verdict\n";
        ofs << "---------------+----------+---------+-----+--------------------+--------------------+--------------------+-------+------------------------\n";
    }

    static std::string fmt_cycle_col(uint64_t c1, uint64_t c2) {
        char buf[32];
        if (c1 == c2) {
            std::snprintf(buf, sizeof(buf), " %13llu ", (unsigned long long)c1);
        } else {
            std::string r = std::to_string(c1) + ".." + std::to_string(c2);
            std::snprintf(buf, sizeof(buf), " %13s ", r.c_str());
        }
        return std::string(buf);
    }

    static std::string fmt_seq_col(uint64_t seq, RunKind k = RUN_NONE) {
        char buf[32];
        if (k == RUN_RESET) return "  RESET   ";
        if (k == RUN_IDLE || seq == 0) return "   IDLE   ";
        std::snprintf(buf, sizeof(buf), " SEQ#%04llu ", (unsigned long long)seq);
        return std::string(buf);
    }

    void flush_run() {
        if (run_kind == RUN_NONE) return;
        uint64_t cnt = run_end - run_start + 1;
        if (run_kind == RUN_RESET) {
            ofs << fmt_cycle_col(run_start, run_end)
                << "|  RESET   |    -    |  -  |         -          |         -          |         -          |   -   | "
                << "DUT Reset asserted (" << cnt << "c)\n";
        } else if (run_kind == RUN_IDLE) {
            ofs << fmt_cycle_col(run_start, run_end)
                << "|   IDLE   |    -    |  -  |         -          |         -          |         -          |   -   | "
                << "Idle (" << cnt << "c)\n";
        } else if (run_kind == RUN_STALL) {
            ofs << fmt_cycle_col(run_start, run_end)
                << "|" << fmt_seq_col(run_seq)
                << "| " << run_op << " | " << run_rm
                << " | " << run_opa << " | " << run_opb
                << " |         -          |   -   | "
                << "STALLED (" << cnt << "c, done=0)\n";
        }
        run_kind = RUN_NONE;
    }

    void log_reset(uint64_t cyc) {
        if (run_kind == RUN_RESET && cyc == run_end + 1) {
            run_end = cyc;
        } else {
            flush_run();
            run_kind = RUN_RESET;
            run_start = run_end = cyc;
        }
    }

    void log_idle(uint64_t cyc) {
        if (run_kind == RUN_IDLE && cyc == run_end + 1) {
            run_end = cyc;
        } else {
            flush_run();
            run_kind = RUN_IDLE;
            run_start = run_end = cyc;
        }
    }

    void log_stall(uint64_t cyc, uint64_t seq, const std::string& op, const std::string& rm,
                   const std::string& opa, const std::string& opb) {
        if (run_kind == RUN_STALL && run_seq == seq && cyc == run_end + 1) {
            run_end = cyc;
        } else {
            flush_run();
            run_kind  = RUN_STALL;
            run_start = run_end = cyc;
            run_seq   = seq;
            run_op    = op;
            run_rm    = rm;
            run_opa   = opa;
            run_opb   = opb;
        }
    }

    void log_launch(uint64_t cyc, uint64_t seq, const std::string& op, const std::string& rm,
                    const std::string& opa, const std::string& opb) {
        flush_run();
        ofs << fmt_cycle_col(cyc, cyc)
            << "|" << fmt_seq_col(seq)
            << "| " << op << " | " << rm
            << " | " << opa << " | " << opb
            << " |         -          |   -   | LAUNCH\n";
    }

    void log_complete(uint64_t cyc, uint64_t seq, const std::string& op, const std::string& rm,
                      const std::string& opa, const std::string& opb,
                      uint64_t res, uint8_t fl, uint64_t lat, bool fast_path,
                      const CheckVerdict& v) {
        flush_run();
        ofs << fmt_cycle_col(cyc, cyc)
            << "|" << fmt_seq_col(seq)
            << "| " << op << " | " << rm
            << " | " << opa << " | " << opb
            << " | " << hex64(res) << " | " << fflags_str(fl) << " | ";
        if (v.passed) {
            ofs << (fast_path ? "FAST " : "COMPLETE ") << "(" << lat << "c) -> PASS\n";
        } else {
            ofs << (fast_path ? "FAST " : "COMPLETE ") << "(" << lat << "c) -> FAIL [" << v.detail << "]\n";
        }
    }

    void log_note(uint64_t cyc, const std::string& note) {
        flush_run();
        ofs << fmt_cycle_col(cyc, cyc)
            << "|   NOTE   |    -    |  -  |         -          |         -          |         -          |   -   | "
            << note << "\n";
    }

    void close(int passed, int failed, int total_fast,
               int total_fdiv_s, int total_fsqrt_s,
               int total_fdiv_d, int total_fsqrt_d) {
        flush_run();
        ofs << "========================================================================================================================================\n";
        ofs << " Summary: Verified=" << (passed + failed)
            << "  Passed=" << passed
            << "  Failed=" << failed
            << "  (Fast1c=" << total_fast
            << ", FDIV.S_19c=" << total_fdiv_s
            << ", FSQRT.S_17c=" << total_fsqrt_s
            << ", FDIV.D_34c=" << total_fdiv_d
            << ", FSQRT.D_32c=" << total_fsqrt_d << ")\n";
        ofs << "========================================================================================================================================\n";
        ofs.close();
    }
};

// ============================================================================
// 1. GENERATOR (Directed + Corner Cases + Seeded Constrained-Random)
// ============================================================================
class DIV_SQRT_Core_Generator {
public:
    std::queue<DIV_SQRT_Core_InTx> tx_queue;

    void push_op(uint8_t ctrl, uint8_t fmt, uint8_t rm,
                 const FpUnpacked& a, const FpUnpacked& b,
                 const std::string& desc,
                 bool mid_reset = false, uint32_t reset_after = 0) {
        DIV_SQRT_Core_InTx tx;
        tx.FPUCtrl = ctrl;
        tx.fmt     = fmt;
        tx.rm      = rm;
        tx.opA     = pack_fp_data_t(a);
        tx.opB     = pack_fp_data_t(b);
        tx.desc    = desc;
        tx.inject_mid_reset   = mid_reset;
        tx.reset_after_cycles = reset_after;
        tx_queue.push(tx);
    }

    void push_d(uint8_t ctrl, uint8_t rm, uint64_t a_bits, uint64_t b_bits,
                const std::string& desc, bool raw_sub_a = false, bool raw_sub_b = false,
                bool mid_reset = false, uint32_t reset_after = 0) {
        push_op(ctrl, 1, rm, fp_from_ieee64(a_bits, raw_sub_a),
                fp_from_ieee64(b_bits, raw_sub_b), desc, mid_reset, reset_after);
    }

    void push_s(uint8_t ctrl, uint8_t rm, uint32_t a_bits, uint32_t b_bits,
                const std::string& desc, bool raw_sub_a = false, bool raw_sub_b = false,
                bool mid_reset = false, uint32_t reset_after = 0) {
        push_op(ctrl, 0, rm, fp_from_ieee32(a_bits, raw_sub_a),
                fp_from_ieee32(b_bits, raw_sub_b), desc, mid_reset, reset_after);
    }

    void generate(uint32_t seed) {
        std::mt19937 rng(seed);
        const uint8_t all_rms[5] = { RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM };

        // Common Single constants
        const uint32_t S_PZERO   = 0x00000000U;
        const uint32_t S_NZERO   = 0x80000000U;
        const uint32_t S_PINF    = 0x7F800000U;
        const uint32_t S_NINF    = 0xFF800000U;
        const uint32_t S_QNAN    = 0x7FC12345U;
        const uint32_t S_SNAN    = 0x7F812345U;
        const uint32_t S_ONE     = 0x3F800000U;
        const uint32_t S_NONE    = 0xBF800000U;
        const uint32_t S_TWO     = 0x40000000U;
        const uint32_t S_THREE   = 0x40400000U;
        const uint32_t S_FOUR    = 0x40800000U;
        const uint32_t S_HALF    = 0x3F000000U;
        const uint32_t S_MIN_SUB = 0x00000001U;
        const uint32_t S_MAX_SUB = 0x007FFFFFU;
        const uint32_t S_MIN_NRM = 0x00800000U;
        const uint32_t S_MAX_FIN = 0x7F7FFFFFU;
        const uint32_t S_NMAX_FN = 0xFF7FFFFFU;

        // Common Double constants
        const uint64_t D_PZERO   = 0x0000000000000000ULL;
        const uint64_t D_NZERO   = 0x8000000000000000ULL;
        const uint64_t D_PINF    = 0x7FF0000000000000ULL;
        const uint64_t D_NINF    = 0xFFF0000000000000ULL;
        const uint64_t D_QNAN    = 0x7FF8123456789ABCULL;
        const uint64_t D_SNAN    = 0x7FF0123456789ABCULL;
        const uint64_t D_ONE     = 0x3FF0000000000000ULL;
        const uint64_t D_NONE    = 0xBFF0000000000000ULL;
        const uint64_t D_TWO     = 0x4000000000000000ULL;
        const uint64_t D_THREE   = 0x4008000000000000ULL;
        const uint64_t D_FOUR    = 0x4010000000000000ULL;
        const uint64_t D_HALF    = 0x3FE0000000000000ULL;
        const uint64_t D_MIN_SUB = 0x0000000000000001ULL;
        const uint64_t D_MAX_SUB = 0x000FFFFFFFFFFFFFULL;
        const uint64_t D_MIN_NRM = 0x0010000000000000ULL;
        const uint64_t D_MAX_FIN = 0x7FEFFFFFFFFFFFFFULL;
        const uint64_t D_NMAX_FN = 0xFFEFFFFFFFFFFFFFULL;

        // --------------------------------------------------------------------
        // 1. Fast Path Special Cases: FDIV.S & FDIV.D
        // --------------------------------------------------------------------
        // NaN propagation & sNaN NV priority
        push_s(CTRL_FDIV, RM_RNE, S_QNAN, S_ONE,   "FDIV.S qNaN/1");
        push_s(CTRL_FDIV, RM_RNE, S_ONE,  S_QNAN,  "FDIV.S 1/qNaN");
        push_s(CTRL_FDIV, RM_RNE, S_SNAN, S_ONE,   "FDIV.S sNaN/1");
        push_s(CTRL_FDIV, RM_RNE, S_ONE,  S_SNAN,  "FDIV.S 1/sNaN");
        push_s(CTRL_FDIV, RM_RNE, S_QNAN, S_SNAN,  "FDIV.S qNaN/sNaN");
        push_s(CTRL_FDIV, RM_RNE, S_SNAN, S_PZERO, "FDIV.S sNaN/0");
        push_s(CTRL_FDIV, RM_RNE, S_PZERO, S_SNAN, "FDIV.S 0/sNaN");
        push_d(CTRL_FDIV, RM_RNE, D_QNAN, D_ONE,   "FDIV.D qNaN/1");
        push_d(CTRL_FDIV, RM_RNE, D_ONE,  D_QNAN,  "FDIV.D 1/qNaN");
        push_d(CTRL_FDIV, RM_RNE, D_SNAN, D_ONE,   "FDIV.D sNaN/1");
        push_d(CTRL_FDIV, RM_RNE, D_ONE,  D_SNAN,  "FDIV.D 1/sNaN");
        push_d(CTRL_FDIV, RM_RNE, D_QNAN, D_SNAN,  "FDIV.D qNaN/sNaN");
        push_d(CTRL_FDIV, RM_RNE, D_SNAN, D_PZERO, "FDIV.D sNaN/0");

        // 0/0 and Inf/Inf -> canonical qNaN, NV=1
        for (uint32_t za : {S_PZERO, S_NZERO})
            for (uint32_t zb : {S_PZERO, S_NZERO})
                push_s(CTRL_FDIV, RM_RNE, za, zb, "FDIV.S 0/0");
        for (uint32_t ia : {S_PINF, S_NINF})
            for (uint32_t ib : {S_PINF, S_NINF})
                push_s(CTRL_FDIV, RM_RNE, ia, ib, "FDIV.S Inf/Inf");
        for (uint64_t za : {D_PZERO, D_NZERO})
            for (uint64_t zb : {D_PZERO, D_NZERO})
                push_d(CTRL_FDIV, RM_RNE, za, zb, "FDIV.D 0/0");
        for (uint64_t ia : {D_PINF, D_NINF})
            for (uint64_t ib : {D_PINF, D_NINF})
                push_d(CTRL_FDIV, RM_RNE, ia, ib, "FDIV.D Inf/Inf");

        // Inf/finite, Inf/0 (DZ=0!), finite/0 (DZ=1!), 0/finite, 0/Inf, finite/Inf
        for (uint32_t ia : {S_PINF, S_NINF}) {
            push_s(CTRL_FDIV, RM_RNE, ia, S_ONE,   "FDIV.S Inf/+1");
            push_s(CTRL_FDIV, RM_RNE, ia, S_NONE,  "FDIV.S Inf/-1");
            push_s(CTRL_FDIV, RM_RNE, ia, S_PZERO, "FDIV.S Inf/+0 (DZ=0)");
            push_s(CTRL_FDIV, RM_RNE, ia, S_NZERO, "FDIV.S Inf/-0 (DZ=0)");
        }
        for (uint32_t fa : {S_ONE, S_NONE, S_MIN_SUB, S_MIN_SUB | 0x80000000U}) {
            push_s(CTRL_FDIV, RM_RNE, fa, S_PZERO, "FDIV.S fin/+0 (DZ=1)");
            push_s(CTRL_FDIV, RM_RNE, fa, S_NZERO, "FDIV.S fin/-0 (DZ=1)");
            push_s(CTRL_FDIV, RM_RNE, fa, S_PINF,  "FDIV.S fin/+Inf");
            push_s(CTRL_FDIV, RM_RNE, fa, S_NINF,  "FDIV.S fin/-Inf");
        }
        for (uint32_t za : {S_PZERO, S_NZERO}) {
            push_s(CTRL_FDIV, RM_RNE, za, S_ONE,     "FDIV.S 0/+1");
            push_s(CTRL_FDIV, RM_RNE, za, S_NONE,    "FDIV.S 0/-1");
            push_s(CTRL_FDIV, RM_RNE, za, S_MIN_SUB, "FDIV.S 0/+min_sub");
            push_s(CTRL_FDIV, RM_RNE, za, S_PINF,    "FDIV.S 0/+Inf");
            push_s(CTRL_FDIV, RM_RNE, za, S_NINF,    "FDIV.S 0/-Inf");
        }

        for (uint64_t ia : {D_PINF, D_NINF}) {
            push_d(CTRL_FDIV, RM_RNE, ia, D_ONE,   "FDIV.D Inf/+1");
            push_d(CTRL_FDIV, RM_RNE, ia, D_NONE,  "FDIV.D Inf/-1");
            push_d(CTRL_FDIV, RM_RNE, ia, D_PZERO, "FDIV.D Inf/+0 (DZ=0)");
            push_d(CTRL_FDIV, RM_RNE, ia, D_NZERO, "FDIV.D Inf/-0 (DZ=0)");
        }
        for (uint64_t fa : {D_ONE, D_NONE, D_MIN_SUB, static_cast<uint64_t>(D_MIN_SUB | (1ULL << 63))}) {
            push_d(CTRL_FDIV, RM_RNE, fa, D_PZERO, "FDIV.D fin/+0 (DZ=1)");
            push_d(CTRL_FDIV, RM_RNE, fa, D_NZERO, "FDIV.D fin/-0 (DZ=1)");
            push_d(CTRL_FDIV, RM_RNE, fa, D_PINF,  "FDIV.D fin/+Inf");
            push_d(CTRL_FDIV, RM_RNE, fa, D_NINF,  "FDIV.D fin/-Inf");
        }
        for (uint64_t za : {D_PZERO, D_NZERO}) {
            push_d(CTRL_FDIV, RM_RNE, za, D_ONE,     "FDIV.D 0/+1");
            push_d(CTRL_FDIV, RM_RNE, za, D_NONE,    "FDIV.D 0/-1");
            push_d(CTRL_FDIV, RM_RNE, za, D_MIN_SUB, "FDIV.D 0/+min_sub");
            push_d(CTRL_FDIV, RM_RNE, za, D_PINF,    "FDIV.D 0/+Inf");
            push_d(CTRL_FDIV, RM_RNE, za, D_NINF,    "FDIV.D 0/-Inf");
        }

        // --------------------------------------------------------------------
        // 2. Fast Path Special Cases: FSQRT.S & FSQRT.D + opB Isolation
        // --------------------------------------------------------------------
        push_s(CTRL_FSQRT, RM_RNE, S_QNAN,  S_PZERO, "FSQRT.S qNaN");
        push_s(CTRL_FSQRT, RM_RNE, S_SNAN,  S_PZERO, "FSQRT.S sNaN");
        push_s(CTRL_FSQRT, RM_RNE, S_PZERO, S_PZERO, "FSQRT.S +0");
        push_s(CTRL_FSQRT, RM_RNE, S_NZERO, S_PZERO, "FSQRT.S -0 (sign preserved, NV=0)");
        push_s(CTRL_FSQRT, RM_RNE, S_PINF,  S_PZERO, "FSQRT.S +Inf");
        push_s(CTRL_FSQRT, RM_RNE, S_NINF,  S_PZERO, "FSQRT.S -Inf (NV=1)");
        push_s(CTRL_FSQRT, RM_RNE, S_NONE,  S_PZERO, "FSQRT.S -1.0 (NV=1)");
        push_s(CTRL_FSQRT, RM_RNE, S_MIN_SUB | 0x80000000U, S_PZERO, "FSQRT.S -min_sub (NV=1)");
        push_s(CTRL_FSQRT, RM_RNE, S_MIN_SUB | 0x80000000U, S_PZERO, "FSQRT.S -min_sub raw exp=0", true, false);

        push_d(CTRL_FSQRT, RM_RNE, D_QNAN,  D_PZERO, "FSQRT.D qNaN");
        push_d(CTRL_FSQRT, RM_RNE, D_SNAN,  D_PZERO, "FSQRT.D sNaN");
        push_d(CTRL_FSQRT, RM_RNE, D_PZERO, D_PZERO, "FSQRT.D +0");
        push_d(CTRL_FSQRT, RM_RNE, D_NZERO, D_PZERO, "FSQRT.D -0 (sign preserved, NV=0)");
        push_d(CTRL_FSQRT, RM_RNE, D_PINF,  D_PZERO, "FSQRT.D +Inf");
        push_d(CTRL_FSQRT, RM_RNE, D_NINF,  D_PZERO, "FSQRT.D -Inf (NV=1)");
        push_d(CTRL_FSQRT, RM_RNE, D_NONE,  D_PZERO, "FSQRT.D -1.0 (NV=1)");
        push_d(CTRL_FSQRT, RM_RNE, D_MIN_SUB | (1ULL << 63), D_PZERO, "FSQRT.D -min_sub (NV=1)");
        push_d(CTRL_FSQRT, RM_RNE, D_MIN_SUB | (1ULL << 63), D_PZERO, "FSQRT.D -min_sub raw exp=0", true, false);

        // FSQRT opB isolation: opB = sNaN, qNaN, +0, -0, +Inf, -Inf must be ignored!
        for (uint32_t bad_b : {S_SNAN, S_QNAN, S_PZERO, S_NZERO, S_PINF, S_NINF}) {
            push_s(CTRL_FSQRT, RM_RNE, S_FOUR,  bad_b, "FSQRT.S opB isolation (finite 4.0)");
            push_s(CTRL_FSQRT, RM_RNE, S_PZERO, bad_b, "FSQRT.S opB isolation (+0)");
            push_s(CTRL_FSQRT, RM_RNE, S_QNAN,  bad_b, "FSQRT.S opB isolation (qNaN)");
        }
        for (uint64_t bad_b : {D_SNAN, D_QNAN, D_PZERO, D_NZERO, D_PINF, D_NINF}) {
            push_d(CTRL_FSQRT, RM_RNE, D_FOUR,  bad_b, "FSQRT.D opB isolation (finite 4.0)");
            push_d(CTRL_FSQRT, RM_RNE, D_PZERO, bad_b, "FSQRT.D opB isolation (+0)");
            push_d(CTRL_FSQRT, RM_RNE, D_QNAN,  bad_b, "FSQRT.D opB isolation (qNaN)");
        }

        // --------------------------------------------------------------------
        // 3. Exact & Inexact Normal Operations Across All 5 Rounding Modes
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            // Exact divisions (NX=0)
            push_s(CTRL_FDIV, rm, S_ONE,   S_ONE,   "FDIV.S 1/1 exact");
            push_s(CTRL_FDIV, rm, S_FOUR,  S_TWO,   "FDIV.S 4/2 exact");
            push_s(CTRL_FDIV, rm, S_THREE, S_TWO,   "FDIV.S 3/2 exact");
            push_s(CTRL_FDIV, rm, S_NONE,  S_TWO,   "FDIV.S -1/2 exact");
            push_d(CTRL_FDIV, rm, D_ONE,   D_ONE,   "FDIV.D 1/1 exact");
            push_d(CTRL_FDIV, rm, D_FOUR,  D_TWO,   "FDIV.D 4/2 exact");
            push_d(CTRL_FDIV, rm, D_THREE, D_TWO,   "FDIV.D 3/2 exact");
            push_d(CTRL_FDIV, rm, D_NONE,  D_TWO,   "FDIV.D -1/2 exact");

            // Inexact divisions (positive & negative)
            push_s(CTRL_FDIV, rm, S_ONE,   S_THREE, "FDIV.S +1/3 inexact");
            push_s(CTRL_FDIV, rm, S_NONE,  S_THREE, "FDIV.S -1/3 inexact");
            push_s(CTRL_FDIV, rm, S_TWO,   S_THREE, "FDIV.S +2/3 inexact");
            push_s(CTRL_FDIV, rm, float_to_bits(-2.0f), S_THREE, "FDIV.S -2/3 inexact");
            push_d(CTRL_FDIV, rm, D_ONE,   D_THREE, "FDIV.D +1/3 inexact");
            push_d(CTRL_FDIV, rm, D_NONE,  D_THREE, "FDIV.D -1/3 inexact");
            push_d(CTRL_FDIV, rm, D_TWO,   D_THREE, "FDIV.D +2/3 inexact");
            push_d(CTRL_FDIV, rm, double_to_bits(-2.0), D_THREE, "FDIV.D -2/3 inexact");

            // Exact halfway ties for FDIV (critical RNE vs RMM distinction!)
            // Single: (1 + 2^-23) / (1 + 2^-23)... construct exact halfway:
            // opA = 1.0 + 1*ulp_s = 0x3F800001 (value (2^23+1)*2^-23), opB = 2.0
            // Exact quotient = (2^23 + 1) * 2^-24 = 0.5 + 0.5*ulp(0.5)!
            // LSB of 0.5 is 0 -> RNE rounds to even (0.5), RMM rounds away from 0 (0.5 + ulp)!
            push_s(CTRL_FDIV, rm, 0x3F800001U, S_TWO, "FDIV.S exact tie LSB=0 (+)");
            push_s(CTRL_FDIV, rm, 0xBF800001U, S_TWO, "FDIV.S exact tie LSB=0 (-)");
            // opA = 0x3F800003 -> quotient = 0.5 + 1.5*ulp(0.5), LSB=1 -> RNE & RMM both round up
            push_s(CTRL_FDIV, rm, 0x3F800003U, S_TWO, "FDIV.S exact tie LSB=1 (+)");
            push_s(CTRL_FDIV, rm, 0xBF800003U, S_TWO, "FDIV.S exact tie LSB=1 (-)");

            // Double exact halfway ties:
            push_d(CTRL_FDIV, rm, 0x3FF0000000000001ULL, D_TWO, "FDIV.D exact tie LSB=0 (+)");
            push_d(CTRL_FDIV, rm, 0xBFF0000000000001ULL, D_TWO, "FDIV.D exact tie LSB=0 (-)");
            push_d(CTRL_FDIV, rm, 0x3FF0000000000003ULL, D_TWO, "FDIV.D exact tie LSB=1 (+)");
            push_d(CTRL_FDIV, rm, 0xBFF0000000000003ULL, D_TWO, "FDIV.D exact tie LSB=1 (-)");

            // Exact & Inexact FSQRT (both even and odd unbiased exponents)
            push_s(CTRL_FSQRT, rm, S_ONE,   S_PZERO, "FSQRT.S sqrt(1.0) exact");
            push_s(CTRL_FSQRT, rm, S_FOUR,  S_PZERO, "FSQRT.S sqrt(4.0) exact");
            push_s(CTRL_FSQRT, rm, S_TWO,   S_PZERO, "FSQRT.S sqrt(2.0) odd exp");
            push_s(CTRL_FSQRT, rm, S_THREE, S_PZERO, "FSQRT.S sqrt(3.0) odd exp");
            push_s(CTRL_FSQRT, rm, S_HALF,  S_PZERO, "FSQRT.S sqrt(0.5) neg odd exp");
            push_s(CTRL_FSQRT, rm, float_to_bits(0.25f), S_PZERO, "FSQRT.S sqrt(0.25) neg even exp exact");
            push_s(CTRL_FSQRT, rm, S_MAX_FIN, S_PZERO, "FSQRT.S sqrt(max_finite)");
            push_s(CTRL_FSQRT, rm, S_MIN_NRM, S_PZERO, "FSQRT.S sqrt(min_norm)");

            push_d(CTRL_FSQRT, rm, D_ONE,   D_PZERO, "FSQRT.D sqrt(1.0) exact");
            push_d(CTRL_FSQRT, rm, D_FOUR,  D_PZERO, "FSQRT.D sqrt(4.0) exact");
            push_d(CTRL_FSQRT, rm, D_TWO,   D_PZERO, "FSQRT.D sqrt(2.0) odd exp");
            push_d(CTRL_FSQRT, rm, D_THREE, D_PZERO, "FSQRT.D sqrt(3.0) odd exp");
            push_d(CTRL_FSQRT, rm, D_HALF,  D_PZERO, "FSQRT.D sqrt(0.5) neg odd exp");
            push_d(CTRL_FSQRT, rm, double_to_bits(0.25), D_PZERO, "FSQRT.D sqrt(0.25) neg even exp exact");
            push_d(CTRL_FSQRT, rm, D_MAX_FIN, D_PZERO, "FSQRT.D sqrt(max_finite)");
            push_d(CTRL_FSQRT, rm, D_MIN_NRM, D_PZERO, "FSQRT.D sqrt(min_norm)");
        }

        // --------------------------------------------------------------------
        // 4. Overflow Saturation Across All 5 Rounding Modes
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            push_s(CTRL_FDIV, rm, S_MAX_FIN, S_HALF,    "FDIV.S +max/0.5 overflow");
            push_s(CTRL_FDIV, rm, S_NMAX_FN, S_HALF,    "FDIV.S -max/0.5 overflow");
            push_s(CTRL_FDIV, rm, S_ONE,     S_MIN_SUB, "FDIV.S +1/min_sub huge overflow");
            push_s(CTRL_FDIV, rm, S_NONE,    S_MIN_SUB, "FDIV.S -1/min_sub huge overflow");
            push_d(CTRL_FDIV, rm, D_MAX_FIN, D_HALF,    "FDIV.D +max/0.5 overflow");
            push_d(CTRL_FDIV, rm, D_NMAX_FN, D_HALF,    "FDIV.D -max/0.5 overflow");
            push_d(CTRL_FDIV, rm, D_ONE,     D_MIN_SUB, "FDIV.D +1/min_sub huge overflow");
            push_d(CTRL_FDIV, rm, D_NONE,    D_MIN_SUB, "FDIV.D -1/min_sub huge overflow");
        }

        // --------------------------------------------------------------------
        // 5. Subnormal Inputs (Standard & Raw exp==0), Gradual Underflow,
        //    and Tininess After Rounding Across All 5 Rounding Modes
        // --------------------------------------------------------------------
        for (uint8_t rm : all_rms) {
            // Tininess after rounding:
            // opA = 0x00FFFFFF (exp=1, mant=max), opB = 2.0 -> exact = max_sub + 0.5*ulp
            // Rounds up to min_norm under RNE/RUP/RMM with UF=0, NX=1!
            push_s(CTRL_FDIV, rm, 0x00FFFFFFU, S_TWO, "FDIV.S tininess-after-rounding (+)");
            push_s(CTRL_FDIV, rm, 0x80FFFFFFU, S_TWO, "FDIV.S tininess-after-rounding (-)");
            push_d(CTRL_FDIV, rm, 0x001FFFFFFFFFFFFFULL, D_TWO, "FDIV.D tininess-after-rounding (+)");
            push_d(CTRL_FDIV, rm, 0x801FFFFFFFFFFFFFULL, D_TWO, "FDIV.D tininess-after-rounding (-)");

            // Exact subnormal (NX=0, UF=0!)
            push_s(CTRL_FDIV, rm, S_MIN_NRM, S_TWO,   "FDIV.S min_norm/2 exact subnormal");
            push_d(CTRL_FDIV, rm, D_MIN_NRM, D_TWO,   "FDIV.D min_norm/2 exact subnormal");

            // Inexact gradual underflow
            push_s(CTRL_FDIV, rm, S_MIN_NRM, S_THREE, "FDIV.S min_norm/3 gradual underflow");
            push_s(CTRL_FDIV, rm, S_MIN_SUB, S_TWO,   "FDIV.S min_sub/2 deep underflow (+)");
            push_s(CTRL_FDIV, rm, S_MIN_SUB | 0x80000000U, S_TWO, "FDIV.S -min_sub/2 deep underflow (-)");
            push_s(CTRL_FDIV, rm, S_MIN_NRM, S_MAX_FIN, "FDIV.S min_norm/max_fin total underflow");

            push_d(CTRL_FDIV, rm, D_MIN_NRM, D_THREE, "FDIV.D min_norm/3 gradual underflow");
            push_d(CTRL_FDIV, rm, D_MIN_SUB, D_TWO,   "FDIV.D min_sub/2 deep underflow (+)");
            push_d(CTRL_FDIV, rm, D_MIN_SUB | (1ULL << 63), D_TWO, "FDIV.D -min_sub/2 deep underflow (-)");
            push_d(CTRL_FDIV, rm, D_MIN_NRM, D_MAX_FIN, "FDIV.D min_norm/max_fin total underflow");
        }

        // Subnormal inputs: both standard (exp=1/897) and raw (exp=0)
        for (bool raw_exp0 : {false, true}) {
            push_s(CTRL_FDIV,  RM_RNE, S_MIN_SUB, S_MIN_SUB, "FDIV.S min_sub/min_sub == 1", raw_exp0, raw_exp0);
            push_s(CTRL_FDIV,  RM_RNE, S_MAX_SUB, S_MIN_SUB, "FDIV.S max_sub/min_sub", raw_exp0, raw_exp0);
            push_s(CTRL_FDIV,  RM_RNE, S_MIN_SUB, S_MAX_SUB, "FDIV.S min_sub/max_sub", raw_exp0, raw_exp0);
            push_s(CTRL_FSQRT, RM_RNE, S_MIN_SUB, S_PZERO,   "FSQRT.S sqrt(min_sub)", raw_exp0, false);
            push_s(CTRL_FSQRT, RM_RNE, S_MIN_SUB << 1, S_PZERO, "FSQRT.S sqrt(2*min_sub)", raw_exp0, false);
            push_s(CTRL_FSQRT, RM_RNE, S_MAX_SUB, S_PZERO,   "FSQRT.S sqrt(max_sub)", raw_exp0, false);

            push_d(CTRL_FDIV,  RM_RNE, D_MIN_SUB, D_MIN_SUB, "FDIV.D min_sub/min_sub == 1", raw_exp0, raw_exp0);
            push_d(CTRL_FDIV,  RM_RNE, D_MAX_SUB, D_MIN_SUB, "FDIV.D max_sub/min_sub", raw_exp0, raw_exp0);
            push_d(CTRL_FDIV,  RM_RNE, D_MIN_SUB, D_MAX_SUB, "FDIV.D min_sub/max_sub", raw_exp0, raw_exp0);
            push_d(CTRL_FSQRT, RM_RNE, D_MIN_SUB, D_PZERO,   "FSQRT.D sqrt(min_sub)", raw_exp0, false);
            push_d(CTRL_FSQRT, RM_RNE, D_MIN_SUB << 1, D_PZERO, "FSQRT.D sqrt(2*min_sub)", raw_exp0, false);
            push_d(CTRL_FSQRT, RM_RNE, D_MAX_SUB, D_PZERO,   "FSQRT.D sqrt(max_sub)", raw_exp0, false);
        }

        // --------------------------------------------------------------------
        // 5b. SRT-4 QDS / Initial-Root / Negative-Remainder CPA Restoration Cases
        // --------------------------------------------------------------------
        // FDIV boundary ratios near 1.0, 2.0-ulp, and across divisor intervals
        push_s(CTRL_FDIV, RM_RNE, 0x3F800000U, 0x3FFFFFFFU, "FDIV.S 1.0/(2-ulp) CPA restore");
        push_s(CTRL_FDIV, RM_RNE, 0x3FFFFFFFU, 0x3F800001U, "FDIV.S (2-ulp)/(1+ulp)");
        push_s(CTRL_FDIV, RM_RNE, 0x3FC00000U, 0x3FC00001U, "FDIV.S 1.5/(1.5+ulp)");
        push_d(CTRL_FDIV, RM_RNE, 0x3FF0000000000000ULL, 0x3FFFFFFFFFFFFFFFULL, "FDIV.D 1.0/(2-ulp) CPA restore");
        push_d(CTRL_FDIV, RM_RNE, 0x3FFFFFFFFFFFFFFFULL, 0x3FF0000000000001ULL, "FDIV.D (2-ulp)/(1+ulp)");
        push_d(CTRL_FDIV, RM_RNE, 0x3FF8000000000000ULL, 0x3FF8000000000001ULL, "FDIV.D 1.5/(1.5+ulp)");

        // FSQRT across all 5 initial-root regions S_1 in {1.00, 1.25, 1.50, 1.75, 2.00}
        push_s(CTRL_FSQRT, RM_RNE, 0x3F800001U, S_PZERO, "FSQRT.S sqrt(1+ulp)");
        push_s(CTRL_FSQRT, RM_RNE, 0x3FC80000U, S_PZERO, "FSQRT.S sqrt(1.5625) exact 1.25");
        push_s(CTRL_FSQRT, RM_RNE, 0x40100000U, S_PZERO, "FSQRT.S sqrt(2.25) exact 1.50");
        push_s(CTRL_FSQRT, RM_RNE, 0x40440000U, S_PZERO, "FSQRT.S sqrt(3.0625) exact 1.75");
        push_s(CTRL_FSQRT, RM_RNE, 0x407FFFFFU, S_PZERO, "FSQRT.S sqrt(4-ulp) S_1=2.00 restore");
        push_d(CTRL_FSQRT, RM_RNE, 0x3FF0000000000001ULL, D_PZERO, "FSQRT.D sqrt(1+ulp)");
        push_d(CTRL_FSQRT, RM_RNE, 0x3FF9000000000000ULL, D_PZERO, "FSQRT.D sqrt(1.5625) exact 1.25");
        push_d(CTRL_FSQRT, RM_RNE, 0x4002000000000000ULL, D_PZERO, "FSQRT.D sqrt(2.25) exact 1.50");
        push_d(CTRL_FSQRT, RM_RNE, 0x4008800000000000ULL, D_PZERO, "FSQRT.D sqrt(3.0625) exact 1.75");
        push_d(CTRL_FSQRT, RM_RNE, 0x400FFFFFFFFFFFFFULL, D_PZERO, "FSQRT.D sqrt(4-ulp) S_1=2.00 restore");

        // --------------------------------------------------------------------
        // 6. Asynchronous Reset Mid-FSM Recovery Test (PRE_ALIGN, ITER, CPA, NORM, ROUND)
        // --------------------------------------------------------------------
        push_d(CTRL_FDIV,  RM_RNE, D_ONE, D_THREE, "FDIV.D aborted in PRE_ALIGN by async reset", false, false, true, 0);
        push_d(CTRL_FDIV,  RM_RNE, D_FOUR, D_TWO,  "FDIV.D post-PRE_ALIGN reset recovery");
        push_d(CTRL_FDIV,  RM_RNE, D_ONE, D_THREE, "FDIV.D aborted mid-ITER by async reset", false, false, true, 7);
        push_d(CTRL_FDIV,  RM_RNE, D_FOUR, D_TWO,  "FDIV.D post-ITER reset recovery");
        push_s(CTRL_FSQRT, RM_RNE, S_TWO, S_PZERO, "FSQRT.S aborted mid-ITER by async reset", false, false, true, 5);
        push_s(CTRL_FSQRT, RM_RNE, S_FOUR, S_PZERO,"FSQRT.S post-ITER reset recovery");
        push_s(CTRL_FDIV,  RM_RNE, S_ONE, S_THREE, "FDIV.S aborted in CPA by async reset", false, false, true, 14);
        push_s(CTRL_FDIV,  RM_RNE, S_THREE, S_TWO, "FDIV.S post-CPA reset recovery");
        push_s(CTRL_FDIV,  RM_RNE, S_ONE, S_THREE, "FDIV.S aborted in NORM by async reset", false, false, true, 15);
        push_s(CTRL_FDIV,  RM_RNE, S_THREE, S_TWO, "FDIV.S post-NORM reset recovery");
        push_s(CTRL_FSQRT, RM_RNE, S_THREE, S_PZERO, "FSQRT.S aborted in ROUND by async reset", false, false, true, 14);
        push_s(CTRL_FSQRT, RM_RNE, S_ONE, S_PZERO,   "FSQRT.S post-ROUND reset recovery");

        // --------------------------------------------------------------------
        // 7. Seeded Constrained-Random Stress (400 randomized transactions)
        // --------------------------------------------------------------------
        auto rand_ieee32 = [&](bool positive_only) -> uint32_t {
            uint32_t bucket = rng() % 100;
            uint32_t sign = positive_only ? 0U : (rng() & 1U);
            if (bucket < 8) {
                // Special values
                uint32_t pick = rng() % 4;
                if (pick == 0) return sign << 31; // +/-0
                if (pick == 1) return (sign << 31) | 0x7F800000U; // +/-Inf
                if (pick == 2) return (sign << 31) | 0x7FC00000U | (rng() & 0x3FFFFFU); // qNaN
                return (sign << 31) | 0x7F800000U | (1U + (rng() & 0x3FFFFEU)); // sNaN
            } else if (bucket < 25) {
                // Subnormals
                uint32_t mant = 1U + (rng() % 0x7FFFFFU);
                return (sign << 31) | mant;
            } else if (bucket < 45) {
                // Extreme exponents (near underflow / overflow)
                uint32_t exp = (rng() & 1U) ? (1U + (rng() % 20U)) : (235U + (rng() % 20U));
                uint32_t mant = rng() & 0x7FFFFFU;
                return (sign << 31) | (exp << 23) | mant;
            } else {
                // Normal range
                uint32_t exp = 1U + (rng() % 254U);
                uint32_t mant = rng() & 0x7FFFFFU;
                return (sign << 31) | (exp << 23) | mant;
            }
        };

        auto rand_ieee64 = [&](bool positive_only) -> uint64_t {
            uint32_t bucket = rng() % 100;
            uint64_t sign = positive_only ? 0ULL : (uint64_t)(rng() & 1U);
            uint64_t r64 = (((uint64_t)rng()) << 32) | (uint64_t)rng();
            if (bucket < 8) {
                uint32_t pick = rng() % 4;
                if (pick == 0) return sign << 63;
                if (pick == 1) return (sign << 63) | 0x7FF0000000000000ULL;
                if (pick == 2) return (sign << 63) | 0x7FF8000000000000ULL | (r64 & 0x0007FFFFFFFFFFFFULL);
                return (sign << 63) | 0x7FF0000000000000ULL | (1ULL + (r64 & 0x0007FFFFFFFFFFFEULL));
            } else if (bucket < 25) {
                uint64_t mant = 1ULL + (r64 & 0x000FFFFFFFFFFFFEULL);
                return (sign << 63) | mant;
            } else if (bucket < 45) {
                uint64_t exp = (rng() & 1U) ? (1ULL + (rng() % 60U)) : (1987ULL + (rng() % 60U));
                uint64_t mant = r64 & 0x000FFFFFFFFFFFFFULL;
                return (sign << 63) | (exp << 52) | mant;
            } else {
                uint64_t exp = 1ULL + (rng() % 2046U);
                uint64_t mant = r64 & 0x000FFFFFFFFFFFFFULL;
                return (sign << 63) | (exp << 52) | mant;
            }
        };

        for (int i = 0; i < 400; ++i) {
            uint8_t fmt  = (uint8_t)(rng() & 1U);
            uint8_t ctrl = (rng() & 1U) ? CTRL_FDIV : CTRL_FSQRT;
            uint8_t rm   = all_rms[rng() % 5];
            bool raw_a   = (rng() % 3 == 0);
            bool raw_b   = (rng() % 3 == 0);
            // For FSQRT, bias 80% positive so we thoroughly exercise the multi-cycle recurrence
            bool pos_a   = (ctrl == CTRL_FSQRT) && ((rng() % 10) < 8);
            if (fmt) {
                uint64_t a_b = rand_ieee64(pos_a);
                uint64_t b_b = rand_ieee64(false); // Even on FSQRT, drive random opB (including NaNs/0/Inf)!
                push_d(ctrl, rm, a_b, b_b, "RAND.D", raw_a, raw_b);
            } else {
                uint32_t a_b = rand_ieee32(pos_a);
                uint32_t b_b = rand_ieee32(false);
                push_s(ctrl, rm, a_b, b_b, "RAND.S", raw_a, raw_b);
            }
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    DIV_SQRT_Core_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Golden Reference Model)
// ============================================================================
class DIV_SQRT_Core_Checker {
public:
    std::map<uint64_t, DIV_SQRT_Core_InTx> pending_in;
    int pass_count    = 0;
    int fail_count    = 0;
    int fast_count    = 0;
    int fdiv_s_count  = 0;
    int fsqrt_s_count = 0;
    int fdiv_d_count  = 0;
    int fsqrt_d_count = 0;
    std::vector<std::string> failure_logs;

    void write_input(const DIV_SQRT_Core_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    void abort_pending_on_reset() {
        pending_in.clear();
    }

    CheckVerdict write_output(const DIV_SQRT_Core_OutTx& out_tx) {
        CheckVerdict v;
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            v.passed = false;
            v.detail = "UNEXPECTED_DONE seq_id=" + std::to_string(out_tx.seq_id);
            failure_logs.push_back(v.detail);
            return v;
        }
        const auto& in_tx = it->second;
        FpUnpacked a = unpack_fp_data_t(in_tx.opA);
        FpUnpacked b = unpack_fp_data_t(in_tx.opB);
        GoldenResult gr = compute_golden(a, b, in_tx.FPUCtrl, in_tx.fmt, in_tx.rm);

        v.exp_res = gr.result;
        v.exp_fl  = gr.fflags;
        v.exp_lat = gr.expected_latency;

        bool res_ok = (out_tx.result == gr.result);
        bool fl_ok  = ((out_tx.fflags & 0x1FU) == (gr.fflags & 0x1FU));
        bool lat_ok = (out_tx.latency_cycles == gr.expected_latency);

        v.passed = res_ok && fl_ok && lat_ok;

        if (gr.expected_latency == 1)       fast_count++;
        else if (gr.expected_latency == 19) fdiv_s_count++;
        else if (gr.expected_latency == 17) fsqrt_s_count++;
        else if (gr.expected_latency == 34) fdiv_d_count++;
        else if (gr.expected_latency == 32) fsqrt_d_count++;

        if (v.passed) {
            pass_count++;
        } else {
            fail_count++;
            std::ostringstream oss;
            oss << "SEQ#" << out_tx.seq_id
                << " " << op_name(in_tx.FPUCtrl, in_tx.fmt) << " " << rm_name(in_tx.rm)
                << " opA=" << fp_to_display_hex(a, in_tx.fmt)
                << " opB=" << ((in_tx.FPUCtrl == CTRL_FSQRT) ? "-" : fp_to_display_hex(b, in_tx.fmt))
                << " | exp_res=" << hex64(gr.result) << " got_res=" << hex64(out_tx.result)
                << " exp_fl=" << fflags_str(gr.fflags) << " got_fl=" << fflags_str(out_tx.fflags)
                << " exp_lat=" << gr.expected_latency << "c got_lat=" << out_tx.latency_cycles << "c";
            v.detail = oss.str();
            if (failure_logs.size() < 50) {
                failure_logs.push_back(v.detail);
            }
        }
        pending_in.erase(it);
        return v;
    }
};

// ============================================================================
// 2. DRIVER (Assigns seq_id & drives DUT input pins per protocol)
// ============================================================================
class DIV_SQRT_Core_Driver {
public:
    VDIV_SQRT_Core_dv* dut;
    uint64_t next_seq_id = 1;
    bool     busy        = false;
    bool     has_cur     = false;
    DIV_SQRT_Core_InTx cur_tx{};
    uint32_t cycles_in_flight = 0;

    explicit DIV_SQRT_Core_Driver(VDIV_SQRT_Core_dv* d) : dut(d) {}

    void drive_idle() {
        dut->start   = 0;
        dut->fmt     = 0;
        dut->FPUCtrl = CTRL_FDIV;
        dut->rm      = RM_RNE;
        dut->opA[0] = dut->opA[1] = dut->opA[2] = 0;
        dut->opB[0] = dut->opB[1] = dut->opB[2] = 0;
    }

    // Called before combinational eval() on each cycle
    // Returns true if injecting an async mid-FSM reset on this cycle
    bool drive_cycle(DIV_SQRT_Core_Generator& gen, bool prev_done) {
        if (busy && prev_done) {
            busy    = false;
            has_cur = false;
        }

        if (busy && has_cur && cur_tx.inject_mid_reset &&
            cycles_in_flight >= cur_tx.reset_after_cycles) {
            // Assert asynchronous reset mid-FSM!
            dut->reset = 1;
            dut->start = 0;
            busy       = false;
            has_cur    = false;
            cycles_in_flight = 0;
            return true;
        }

        dut->reset = 0;

        if (!busy && gen.has_next()) {
            cur_tx        = gen.next();
            cur_tx.seq_id = next_seq_id++;
            dut->start    = 1;
            dut->fmt      = cur_tx.fmt;
            dut->FPUCtrl  = cur_tx.FPUCtrl;
            dut->rm       = cur_tx.rm;
            dut->opA[0]   = cur_tx.opA[0];
            dut->opA[1]   = cur_tx.opA[1];
            dut->opA[2]   = cur_tx.opA[2];
            dut->opB[0]   = cur_tx.opB[0];
            dut->opB[1]   = cur_tx.opB[1];
            dut->opB[2]   = cur_tx.opB[2];
            busy          = true;
            has_cur       = true;
            cycles_in_flight = 0;
        } else if (busy) {
            // 1-cycle start strobe deasserted; hold operands/control stable
            dut->start = 0;
            cycles_in_flight++;
        } else {
            drive_idle();
        }
        return false;
    }

    // If combinational fast-path completed on the launch cycle, clear busy immediately
    void notify_comb_done(bool done_now) {
        if (busy && done_now) {
            busy    = false;
            has_cur = false;
        }
    }
};

// ============================================================================
// 3a & 3b. PASSIVE INPUT & OUTPUT MONITORS
// Strictly observe ONLY const VDIV_SQRT_Core_dv* dut pins!
// ============================================================================
class DIV_SQRT_Core_InMonitor {
public:
    const VDIV_SQRT_Core_dv* dut;
    uint64_t mon_seq_id = 0;
    bool     in_flight  = false;
    DIV_SQRT_Core_InTx active_tx{};

    explicit DIV_SQRT_Core_InMonitor(const VDIV_SQRT_Core_dv* d) : dut(d) {}

    // Returns true if a new transaction was launched on this cycle
    bool sample(uint64_t cycle, DIV_SQRT_Core_Checker& checker) {
        if (dut->reset) {
            if (in_flight) {
                checker.abort_pending_on_reset();
                in_flight = false;
            }
            return false;
        }
        if (!in_flight && dut->start) {
            DIV_SQRT_Core_InTx tx;
            tx.seq_id      = ++mon_seq_id;
            tx.start_cycle = cycle;
            tx.fmt         = dut->fmt & 1U;
            tx.FPUCtrl     = dut->FPUCtrl & 0x1FU;
            tx.rm          = dut->rm & 0x7U;
            tx.opA[0]      = dut->opA[0];
            tx.opA[1]      = dut->opA[1];
            tx.opA[2]      = dut->opA[2];
            tx.opB[0]      = dut->opB[0];
            tx.opB[1]      = dut->opB[1];
            tx.opB[2]      = dut->opB[2];
            active_tx      = tx;
            in_flight      = true;
            checker.write_input(tx);
            return true;
        }
        return false;
    }

    void observe_done() {
        if (!dut->reset && in_flight && dut->done) {
            in_flight = false;
        }
    }
};

class DIV_SQRT_Core_OutMonitor {
public:
    const VDIV_SQRT_Core_dv* dut;
    uint64_t tracked_seq_id = 0;
    uint64_t tracked_start  = 0;
    bool     tracking       = false;
    std::string tracked_op;
    std::string tracked_rm;
    std::string tracked_opa;
    std::string tracked_opb;

    explicit DIV_SQRT_Core_OutMonitor(const VDIV_SQRT_Core_dv* d) : dut(d) {}

    void sample(uint64_t cycle, bool launched_this_cycle,
                DIV_SQRT_Core_Checker& checker, TraceLogger& logger) {
        if (dut->reset) {
            if (tracking) {
                logger.log_note(cycle, "Async reset asserted mid-FSM (SEQ#" +
                                std::to_string(tracked_seq_id) + " aborted)");
                tracking = false;
            }
            if (dut->done) {
                checker.fail_count++;
                logger.log_note(cycle, "FAIL: done=1 observed while reset=1");
            }
            logger.log_reset(cycle);
            return;
        }

        if (launched_this_cycle && !tracking) {
            tracking       = true;
            tracked_seq_id++;
            tracked_start  = cycle;
            uint8_t fmt    = dut->fmt & 1U;
            uint8_t ctrl   = dut->FPUCtrl & 0x1FU;
            uint8_t rm     = dut->rm & 0x7U;
            FpUnpacked a   = unpack_fp_data_t(dut->opA);
            FpUnpacked b   = unpack_fp_data_t(dut->opB);
            tracked_op     = op_name(ctrl, fmt);
            tracked_rm     = rm_name(rm);
            tracked_opa    = fp_to_display_hex(a, fmt);
            tracked_opb    = (ctrl == CTRL_FSQRT) ? "        -         " : fp_to_display_hex(b, fmt);
        }

        if (dut->done) {
            DIV_SQRT_Core_OutTx otx;
            otx.seq_id         = tracking ? tracked_seq_id : 0;
            otx.complete_cycle = cycle;
            otx.latency_cycles = tracking ? (cycle - tracked_start + 1) : 0;
            otx.result         = dut->result;
            otx.fflags         = dut->fflags & 0x1FU;
            otx.done           = dut->done & 1U;

            CheckVerdict v = checker.write_output(otx);
            bool is_fast   = launched_this_cycle;
            logger.log_complete(cycle, otx.seq_id, tracked_op, tracked_rm,
                                tracked_opa, tracked_opb,
                                otx.result, otx.fflags, otx.latency_cycles, is_fast, v);
            tracking = false;
        } else if (launched_this_cycle) {
            logger.log_launch(cycle, tracked_seq_id, tracked_op, tracked_rm,
                              tracked_opa, tracked_opb);
        } else if (tracking) {
            logger.log_stall(cycle, tracked_seq_id, tracked_op, tracked_rm,
                             tracked_opa, tracked_opb);
        } else {
            logger.log_idle(cycle);
        }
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
    std::string trace_file_path = "../DIV_SQRT_Core.trace";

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

    VDIV_SQRT_Core_dv* dut = new VDIV_SQRT_Core_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("DIV_SQRT_Core_waveform.vcd");
    }

    DIV_SQRT_Core_Generator  gen;
    DIV_SQRT_Core_Driver     drv(dut);
    DIV_SQRT_Core_InMonitor  in_mon(dut);
    DIV_SQRT_Core_OutMonitor out_mon(dut);
    DIV_SQRT_Core_Checker    chk;
    TraceLogger              logger;

    gen.generate(seed);
    logger.open(trace_file_path, seed);

    vluint64_t sim_time = 0;
    uint64_t   cycle    = 0;

    // Initial asynchronous reset (3 cycles)
    dut->clk   = 0;
    dut->reset = 1;
    drv.drive_idle();
    for (int r = 0; r < 3; ++r) {
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);

        bool launched = in_mon.sample(cycle, chk);
        out_mon.sample(cycle, launched, chk, logger);
        in_mon.observe_done();

        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        cycle++;
    }
    dut->reset = 0;

    // Main simulation loop
    bool prev_done = false;
    uint64_t idle_drain = 0;
    const uint64_t max_cycles = 200000;

    while (cycle < max_cycles) {
        dut->clk = 0;
        bool mid_rst = drv.drive_cycle(gen, prev_done);
        dut->eval();
        if (tfp) tfp->dump(sim_time++);

        // Sample passive monitors before rising clock edge
        bool launched = in_mon.sample(cycle, chk);
        out_mon.sample(cycle, launched, chk, logger);

        bool done_now = (dut->done != 0) && !mid_rst;
        in_mon.observe_done();
        if (launched && done_now) {
            drv.notify_comb_done(true);
        }

        // Rising clock edge
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);

        prev_done = done_now && !launched; // multi-cycle done clears busy on next cycle
        cycle++;

        if (!gen.has_next() && !drv.busy && !in_mon.in_flight) {
            idle_drain++;
            if (idle_drain >= 3) break;
        } else {
            idle_drain = 0;
        }
    }

    if (!chk.pending_in.empty()) {
        chk.fail_count += (int)chk.pending_in.size();
        logger.log_note(cycle, "FAIL: Simulation ended with " +
                        std::to_string(chk.pending_in.size()) + " pending transaction(s)!");
    }

    logger.close(chk.pass_count, chk.fail_count, chk.fast_count,
                 chk.fdiv_s_count, chk.fsqrt_s_count,
                 chk.fdiv_d_count, chk.fsqrt_d_count);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " DIV_SQRT_Core Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed               : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Sequences Verified      : " << (chk.pass_count + chk.fail_count) << "\n";
    std::cout << "   Fast Path (1c)        : " << chk.fast_count << "\n";
    std::cout << "   FDIV.S FSM (19c)      : " << chk.fdiv_s_count << "\n";
    std::cout << "   FSQRT.S FSM (17c)     : " << chk.fsqrt_s_count << "\n";
    std::cout << "   FDIV.D FSM (34c)      : " << chk.fdiv_d_count << "\n";
    std::cout << "   FSQRT.D FSM (32c)     : " << chk.fsqrt_d_count << "\n";
    std::cout << " Passed                  : " << chk.pass_count << "\n";
    std::cout << " Failed                  : " << chk.fail_count << "\n";
    std::cout << " Total Cycles            : " << cycle << "\n";
    std::cout << " Trace File              : verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace\n";
    std::cout << "========================================================\n";

    if (!chk.failure_logs.empty()) {
        std::cerr << "\nFirst Failure Details:\n";
        for (const auto& line : chk.failure_logs) {
            std::cerr << "  [FAIL] " << line << "\n";
        }
    }

    return (chk.fail_count == 0) ? 0 : 1;
}
