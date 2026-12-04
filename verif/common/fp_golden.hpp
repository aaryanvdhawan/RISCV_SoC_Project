// ============================================================================
// verif/common/fp_golden.hpp
// Unified Independent IEEE-754 Golden Reference Models for:
//   - FPU_Rounding_Unit (`golden_round_unit`)
//   - ACU_Core          (`golden_acu_op`)
//   - FMA_Core          (`golden_fma_op`)
//   - DIV_SQRT_Core     (`golden_div_op`)
//   - Top-Level FPU     (`golden_fpu_top`)
//
// Strictly derived from docs/rtl_docs_db/Execute/*.json & IEEE-754-2008.
// ============================================================================
#ifndef VERIF_COMMON_FP_GOLDEN_HPP
#define VERIF_COMMON_FP_GOLDEN_HPP

#include <algorithm>
#include <cstdint>

#include "fp_types.hpp"

namespace dv {
namespace fp {

struct GoldenResult {
    uint64_t result           = 0;
    uint8_t  fflags           = 0;
    uint64_t expected_latency = 1;
};

struct RoundOut {
    uint16_t exp_out  = 0;
    uint64_t frac_out = 0;
    uint8_t  inexact  = 0;
};

inline RoundOut golden_round_unit(uint8_t fmt, uint8_t sign, uint8_t rm,
                                  uint16_t exp_in, uint64_t frac_in,
                                  uint8_t guard, uint8_t round_b, uint8_t sticky) {
    RoundOut r{};
    uint8_t lsb = fmt ? static_cast<uint8_t>(frac_in & 1ULL)
                      : static_cast<uint8_t>((frac_in >> 29) & 1ULL);
    uint8_t g   = fmt ? (guard & 1U)
                      : static_cast<uint8_t>((frac_in >> 28) & 1ULL);
    uint8_t rb  = fmt ? (round_b & 1U)
                      : static_cast<uint8_t>((frac_in >> 27) & 1ULL);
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
    r.exp_out = mant_ovf ? static_cast<uint16_t>((exp_in + 1U) & 0xFFFU)
                         : static_cast<uint16_t>(exp_in & 0xFFFU);
    if (mant_ovf) {
        r.frac_out = (1ULL << 52);
    } else if (fmt) {
        r.frac_out = (frac_in + static_cast<uint64_t>(round_up)) & 0x001FFFFFFFFFFFFFULL;
    } else {
        uint64_t sig24 = (((frac_in >> 29) & 0xFFFFFFULL) + static_cast<uint64_t>(round_up)) & 0xFFFFFFULL;
        r.frac_out = sig24 << 29;
    }
    r.inexact = nx;
    return r;
}

inline void normalize_finite_operand(const FpUnpacked& fp, uint8_t fmt,
                                     uint64_t& norm_sig, int& norm_exp_biased) {
    int e = fp.is_sub ? (fmt ? 1 : 897) : static_cast<int>(fp.exp);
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

// ----------------------------------------------------------------------------
// FMA_Core Golden Reference (FMUL, FMADD, FMSUB, FNMSUB, FNMADD)
// ----------------------------------------------------------------------------
inline GoldenResult golden_fma_op(uint8_t ctrl, uint8_t fmt, uint8_t rm,
                                  const FpUnpacked& opA, const FpUnpacked& opB,
                                  const FpUnpacked& opC) {
    GoldenResult g{};
    const bool is_fma   = (ctrl != CTRL_FMUL);
    const bool neg_prod = (ctrl == CTRL_FNMSUB || ctrl == CTRL_FNMADD);
    const bool neg_c    = (ctrl == CTRL_FMSUB  || ctrl == CTRL_FNMADD);

    const uint8_t prod_sign = (opA.sign ^ opB.sign ^ (neg_prod ? 1U : 0U)) & 1U;
    const uint8_t c_sign    = (opC.sign ^ (neg_c ? 1U : 0U)) & 1U;

    const bool a_zero = opA.is_zero != 0, b_zero = opB.is_zero != 0, c_zero = is_fma && (opC.is_zero != 0);
    const bool a_inf  = opA.is_inf  != 0, b_inf  = opB.is_inf  != 0, c_inf  = is_fma && (opC.is_inf  != 0);
    const bool a_nan  = opA.is_nan  != 0, b_nan  = opB.is_nan  != 0, c_nan  = is_fma && (opC.is_nan  != 0);
    const bool a_snan = opA.is_snan != 0, b_snan = opB.is_snan != 0, c_snan = is_fma && (opC.is_snan != 0);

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
        if (prod_inf) { g.result = pack_inf(prod_sign, fmt); return g; }
        if (c_inf)    { g.result = pack_inf(c_sign, fmt);    return g; }
        if (!is_fma)  { g.result = pack_zero(prod_sign, fmt); return g; }
        if (c_zero) {
            uint8_t zsign = (prod_sign == c_sign) ? prod_sign : ((rm == RM_RDN) ? 1U : 0U);
            g.result = pack_zero(zsign, fmt);
            return g;
        }
        g.result = pack_fp_result(opC, c_sign, fmt);
        return g;
    }

    g.expected_latency = 10;
    uint64_t sigA = 0, sigB = 0, sigC = 0;
    int expA = 0, expB = 0, expC = 0;
    normalize_finite_operand(opA, fmt, sigA, expA);
    normalize_finite_operand(opB, fmt, sigB, expB);

    __uint128_t prod128 = static_cast<__uint128_t>(sigA) * static_cast<__uint128_t>(sigB);
    int eP_lsb = (expA - 1075) + (expB - 1075);
    UInt256 P  = UInt256::from_u128(prod128);
    int eP_top = eP_lsb + P.msb();

    UInt256 M;
    int e_min        = eP_lsb;
    uint8_t res_sign = prod_sign;

    if (!is_fma || opC.is_zero) {
        M = P;
    } else {
        normalize_finite_operand(opC, fmt, sigC, expC);
        int eC_lsb = expC - 1075;
        UInt256 C  = UInt256::from_u128(static_cast<__uint128_t>(sigC));
        int eC_top = eC_lsb + C.msb();
        const bool eff_sub = (prod_sign != c_sign);
        int diff = eP_top - eC_top;

        if (diff > 120) {
            UInt256 P_s = P.shl(4), one = UInt256::from_u128(1);
            e_min    = eP_lsb - 4;
            res_sign = prod_sign;
            M        = eff_sub ? UInt256::sub(P_s, one) : UInt256::add(P_s, one);
        } else if (diff < -120) {
            UInt256 C_s = C.shl(4), one = UInt256::from_u128(1);
            e_min    = eC_lsb - 4;
            res_sign = c_sign;
            M        = eff_sub ? UInt256::sub(C_s, one) : UInt256::add(C_s, one);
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
        return g;
    }

    const int p    = fmt ? 53 : 24;
    const int emin = fmt ? -1022 : -126;
    const int emax = fmt ? 1023 : 127;
    const int bias = fmt ? 1023 : 127;

    int msbM      = M.msb();
    int E         = e_min + msbM;
    bool sub_path = (E < emin);
    int shift     = sub_path ? ((emin - (p - 1)) - e_min) : (msbM - (p - 1));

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
            g.result = fmt ? ((static_cast<uint64_t>(res_sign) << 63) | (1ULL << 52))
                           : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(res_sign) << 31) | (1ULL << 23));
            g.fflags = inexact ? FLAG_NX : 0;
        } else {
            uint64_t mant = sig_out & ((1ULL << (p - 1)) - 1ULL);
            g.result = fmt ? ((static_cast<uint64_t>(res_sign) << 63) | mant)
                           : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(res_sign) << 31) | mant);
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
    uint64_t exp_b = static_cast<uint64_t>(E + bias);
    uint64_t mant  = sig_out & ((1ULL << (p - 1)) - 1ULL);
    g.result = fmt ? ((static_cast<uint64_t>(res_sign) << 63) | (exp_b << 52) | mant)
                   : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(res_sign) << 31) | (exp_b << 23) | mant);
    g.fflags = inexact ? FLAG_NX : 0;
    return g;
}

// ----------------------------------------------------------------------------
// DIV_SQRT_Core Golden Reference (FDIV, FSQRT)
// ----------------------------------------------------------------------------
inline GoldenResult golden_div_round_pack(uint8_t sign, int32_t e_res, uint64_t sig_p,
                                          uint8_t g, uint8_t r, uint8_t s,
                                          uint8_t fmt, uint8_t rm, bool is_sqrt) {
    GoldenResult gr{};
    gr.expected_latency = is_sqrt ? (fmt ? 32ULL : 17ULL) : (fmt ? 34ULL : 19ULL);

    const int p     = fmt ? 53 : 24;
    const int e_min = fmt ? -1022 : -126;
    const int e_max = fmt ?  1023 :  127;
    const int bias  = fmt ?  1023 :  127;

    uint64_t v = (sig_p << 3) | (static_cast<uint64_t>(g & 1U) << 2) |
                 (static_cast<uint64_t>(r & 1U) << 1) | static_cast<uint64_t>(s & 1U);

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
    uint8_t g_f  = static_cast<uint8_t>((v >> 2) & 1ULL);
    uint8_t r_f  = static_cast<uint8_t>((v >> 1) & 1ULL);
    uint8_t s_f  = static_cast<uint8_t>(v & 1ULL);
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
            gr.result = fmt ? ((static_cast<uint64_t>(sign) << 63) | (1ULL << 52))
                            : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(sign) << 31) | (1ULL << 23));
            gr.fflags = nx ? FLAG_NX : 0;
        } else {
            gr.result = fmt ? ((static_cast<uint64_t>(sign) << 63) | (sig_r & 0x000FFFFFFFFFFFFFULL))
                            : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(sign) << 31) | (sig_r & 0x7FFFFFULL));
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
    uint64_t exp_b = static_cast<uint64_t>(e_res + bias);
    gr.result = fmt ? ((static_cast<uint64_t>(sign) << 63) | (exp_b << 52) | (sig_r & 0x000FFFFFFFFFFFFFULL))
                    : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(sign) << 31) | (exp_b << 23) | (sig_r & 0x7FFFFFULL));
    gr.fflags = nx ? FLAG_NX : 0;
    return gr;
}

inline GoldenResult golden_div_op(uint8_t ctrl, uint8_t fmt, uint8_t rm,
                                  const FpUnpacked& a, const FpUnpacked& b) {
    GoldenResult gr{};
    if ((ctrl & 0x1FU) == CTRL_FSQRT) {
        if (a.is_nan)  { gr.result = canonical_qnan(fmt); gr.fflags = a.is_snan ? FLAG_NV : 0; gr.expected_latency = 1; return gr; }
        if (a.is_zero) { gr.result = pack_zero(a.sign, fmt); gr.expected_latency = 1; return gr; }
        if (a.sign)    { gr.result = canonical_qnan(fmt); gr.fflags = FLAG_NV; gr.expected_latency = 1; return gr; }
        if (a.is_inf)  { gr.result = pack_inf(0, fmt); gr.expected_latency = 1; return gr; }

        uint64_t m_a = 0; int exp_a = 0;
        normalize_finite_operand(a, fmt, m_a, exp_a);
        int32_t e_a   = exp_a - 1023;
        int32_t e_res = (e_a & 1) == 0 ? (e_a / 2) : ((e_a - 1) / 2);
        __uint128_t rad = (e_a & 1) == 0 ? static_cast<__uint128_t>(m_a) : (static_cast<__uint128_t>(m_a) << 1);

        __uint128_t R = rad << 56;
        uint64_t q55  = isqrt128(R);
        bool rem_nz   = (static_cast<__uint128_t>(q55) * static_cast<__uint128_t>(q55) != R);
        if (fmt) {
            return golden_div_round_pack(0, e_res, q55 >> 2, static_cast<uint8_t>((q55 >> 1) & 1ULL),
                                         static_cast<uint8_t>(q55 & 1ULL), rem_nz ? 1U : 0U, fmt, rm, true);
        }
        uint8_t s = (((q55 & ((1ULL << 29) - 1ULL)) != 0) || rem_nz) ? 1U : 0U;
        return golden_div_round_pack(0, e_res, q55 >> 31, static_cast<uint8_t>((q55 >> 30) & 1ULL),
                                     static_cast<uint8_t>((q55 >> 29) & 1ULL), s, fmt, rm, true);
    }

    uint8_t div_sign = static_cast<uint8_t>((a.sign ^ b.sign) & 1U);
    if (a.is_nan || b.is_nan) {
        gr.result = canonical_qnan(fmt);
        gr.fflags = (a.is_snan || b.is_snan) ? FLAG_NV : 0;
        gr.expected_latency = 1;
        return gr;
    }
    if ((a.is_zero && b.is_zero) || (a.is_inf && b.is_inf)) {
        gr.result = canonical_qnan(fmt); gr.fflags = FLAG_NV; gr.expected_latency = 1; return gr;
    }
    if (a.is_inf)  { gr.result = pack_inf(div_sign, fmt); gr.expected_latency = 1; return gr; }
    if (b.is_zero) { gr.result = pack_inf(div_sign, fmt); gr.fflags = FLAG_DZ; gr.expected_latency = 1; return gr; }
    if (a.is_zero || b.is_inf) { gr.result = pack_zero(div_sign, fmt); gr.expected_latency = 1; return gr; }

    uint64_t m_a = 0, m_b = 0; int exp_a = 0, exp_b = 0;
    normalize_finite_operand(a, fmt, m_a, exp_a);
    normalize_finite_operand(b, fmt, m_b, exp_b);
    int32_t e_res = (exp_a - 1023) - (exp_b - 1023);
    __uint128_t num = static_cast<__uint128_t>(m_a);
    if (m_a < m_b) { num <<= 1; e_res -= 1; }
    __uint128_t num_scaled = num << (fmt ? 54 : 25);
    uint64_t q_p = static_cast<uint64_t>(num_scaled / static_cast<__uint128_t>(m_b));
    bool rem_nz  = (num_scaled % static_cast<__uint128_t>(m_b)) != 0;
    return golden_div_round_pack(div_sign, e_res, q_p >> 2, static_cast<uint8_t>((q_p >> 1) & 1ULL),
                                 static_cast<uint8_t>(q_p & 1ULL), rem_nz ? 1U : 0U, fmt, rm, false);
}

// ----------------------------------------------------------------------------
// ACU_Core Golden Reference (FADD, FSUB, FSGNJ, FMINMAX, FCVT, FCMP, FMV/CLASS)
// ----------------------------------------------------------------------------
inline GoldenResult golden_acu_op(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rm,
                                  uint8_t rs2s, uint32_t raw_a_lo, uint32_t rs1_int,
                                  const FpUnpacked& a, const FpUnpacked& b) {
    GoldenResult g{};
    uint8_t  src_fmt  = (ctrl == CTRL_FCVT_SD) ? rs2s : fmt;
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

    uint64_t mag_a = (static_cast<uint64_t>(a_exp_eff) << 53) | a_frac53;
    uint64_t mag_b = (static_cast<uint64_t>(b_exp_eff) << 53) | b_frac53;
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
                g.result = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(raw_a_lo)));
            } else {
                uint64_t cls = 0;
                if (a_is_nan)       cls = a_is_snan ? 0x100ULL : 0x200ULL;
                else if (a_is_inf)  cls = a.sign ? 0x001ULL : 0x080ULL;
                else if (a_is_zero) cls = a.sign ? 0x008ULL : 0x010ULL;
                else if (a_is_sub)  cls = a.sign ? 0x004ULL : 0x020ULL;
                else                cls = a.sign ? 0x002ULL : 0x040ULL;
                g.result = cls;
            }
            g.expected_latency = 1;
            break;
        }
        case CTRL_FMV_I2F: {
            g.result = 0xFFFFFFFF00000000ULL | static_cast<uint64_t>(rs1_int);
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
            }
            break;
        }
        case CTRL_FCVT_I2F: {
            g.expected_latency = 4;
            uint8_t  i2f_sign = rs2s ? 0U : static_cast<uint8_t>((rs1_int >> 31) & 1U);
            uint32_t i2f_abs  = i2f_sign ? (0U - rs1_int) : rs1_int;
            if (i2f_abs == 0U) {
                g.result = pack_zero(0, fmt);
            } else {
                uint64_t lzc_in  = static_cast<uint64_t>(i2f_abs) << 32;
                uint32_t lzc_cnt = static_cast<uint32_t>(__builtin_clzll(lzc_in));
                uint64_t shifted = lzc_in << lzc_cnt;
                uint16_t exp_in  = static_cast<uint16_t>(1054U - lzc_cnt);
                uint64_t frac_in = (shifted >> 11) & 0x001FFFFFFFFFFFFFULL;
                if (fmt) {
                    g.result = (static_cast<uint64_t>(i2f_sign) << 63) |
                               (static_cast<uint64_t>(exp_in & 0x7FFU) << 52) |
                               (frac_in & 0x000FFFFFFFFFFFFFULL);
                } else {
                    RoundOut r = golden_round_unit(0, i2f_sign, rm, exp_in, frac_in, 0, 0, 0);
                    uint8_t exp8 = static_cast<uint8_t>((r.exp_out - 896U) & 0xFFU);
                    uint32_t m23 = static_cast<uint32_t>((r.frac_out >> 29) & 0x7FFFFFU);
                    g.result = 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(i2f_sign) << 31) |
                               (static_cast<uint64_t>(exp8) << 23) | static_cast<uint64_t>(m23);
                    g.fflags = r.inexact ? FLAG_NX : 0;
                }
            }
            break;
        }
        case CTRL_FCVT_F2I: {
            g.expected_latency = 4;
            constexpr uint64_t SAT_SMAX = 0x000000007FFFFFFFULL;
            constexpr uint64_t SAT_SMIN = 0xFFFFFFFF80000000ULL;
            constexpr uint64_t SAT_UMAX = 0xFFFFFFFFFFFFFFFFULL;
            constexpr uint64_t SAT_UMIN = 0x0000000000000000ULL;

            if (a_is_nan)       { g.result = rs2s ? SAT_UMAX : SAT_SMAX; g.fflags = FLAG_NV; }
            else if (a_is_inf)  { g.result = rs2s ? (a.sign ? SAT_UMIN : SAT_UMAX) : (a.sign ? SAT_SMIN : SAT_SMAX); g.fflags = FLAG_NV; }
            else if (a_is_zero) { g.result = 0; }
            else {
                int exp_unbias = static_cast<int>(a_exp_eff) - 1023;
                if (exp_unbias > 32) {
                    g.result = rs2s ? (a.sign ? SAT_UMIN : SAT_UMAX) : (a.sign ? SAT_SMIN : SAT_SMAX);
                    g.fflags = FLAG_NV;
                } else {
                    uint64_t int_mag = 0;
                    uint8_t guard = 0, sticky = 0;
                    if (exp_unbias < -1) {
                        sticky = (a_frac53 != 0) ? 1U : 0U;
                    } else if (exp_unbias == -1) {
                        guard  = static_cast<uint8_t>((a_frac53 >> 52) & 1ULL);
                        sticky = ((a_frac53 & 0x000FFFFFFFFFFFFFULL) != 0ULL) ? 1U : 0U;
                    } else {
                        int fb = 52 - exp_unbias;
                        int_mag = a_frac53 >> fb;
                        guard   = static_cast<uint8_t>((a_frac53 >> (fb - 1)) & 1ULL);
                        sticky  = ((a_frac53 & ((1ULL << (fb - 1)) - 1ULL)) != 0ULL) ? 1U : 0U;
                    }
                    uint8_t inexact = (guard | sticky) ? 1U : 0U;
                    uint8_t lsb = static_cast<uint8_t>(int_mag & 1ULL);
                    uint8_t inc = 0;
                    switch (rm & 7U) {
                        case RM_RNE: inc = guard & (sticky | lsb); break;
                        case RM_RTZ: inc = 0; break;
                        case RM_RDN: inc = (a.sign & 1U) & inexact; break;
                        case RM_RUP: inc = ((a.sign ^ 1U) & 1U) & inexact; break;
                        case RM_RMM: inc = guard; break;
                        default:     inc = guard & (sticky | lsb); break;
                    }
                    uint64_t rounded_mag = int_mag + static_cast<uint64_t>(inc);
                    int64_t  signed_val  = a.sign ? -static_cast<int64_t>(rounded_mag) : static_cast<int64_t>(rounded_mag);
                    if (rs2s) {
                        if (signed_val < 0)                 { g.result = SAT_UMIN; g.fflags = FLAG_NV; }
                        else if (signed_val > 0xFFFFFFFFLL) { g.result = SAT_UMAX; g.fflags = FLAG_NV; }
                        else { g.result = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(static_cast<uint32_t>(signed_val)))); g.fflags = inexact ? FLAG_NX : 0; }
                    } else {
                        if (signed_val < -2147483648LL)     { g.result = SAT_SMIN; g.fflags = FLAG_NV; }
                        else if (signed_val > 2147483647LL) { g.result = SAT_SMAX; g.fflags = FLAG_NV; }
                        else { g.result = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(signed_val))); g.fflags = inexact ? FLAG_NX : 0; }
                    }
                }
            }
            break;
        }
        case CTRL_FCVT_SD: {
            g.expected_latency = 2;
            if (fmt == 1) {
                if (a_is_nan)       { g.result = canonical_qnan(1); g.fflags = a_is_snan ? FLAG_NV : 0; }
                else if (a_is_inf)  { g.result = pack_inf(a.sign, 1); }
                else if (a_is_zero) { g.result = pack_zero(a.sign, 1); }
                else if (a_is_sub) {
                    g.expected_latency = 3;
                    uint64_t lzc_in  = a_frac53 << 11;
                    uint32_t lzc_cnt = static_cast<uint32_t>(__builtin_clzll(lzc_in));
                    uint64_t shifted = lzc_in << lzc_cnt;
                    uint16_t d_exp   = static_cast<uint16_t>(897U - lzc_cnt);
                    uint64_t d_mant  = (shifted >> 11) & 0x000FFFFFFFFFFFFFULL;
                    g.result = (static_cast<uint64_t>(a.sign) << 63) | (static_cast<uint64_t>(d_exp) << 52) | d_mant;
                } else {
                    g.result = pack_fp_result(a, a.sign, 1);
                }
            } else {
                if (a_is_nan)       { g.result = canonical_qnan(0); g.fflags = a_is_snan ? FLAG_NV : 0; }
                else if (a_is_inf)  { g.result = pack_inf(a.sign, 0); }
                else if (a_is_zero) { g.result = pack_zero(a.sign, 0); }
                else if (a_exp_eff < 897U) {
                    g.expected_latency = 3;
                    uint32_t shift   = 897U - static_cast<uint32_t>(a_exp_eff);
                    uint64_t frac_in = (shift >= 53U) ? 0ULL : (a_frac53 >> shift);
                    uint8_t  sticky  = (shift >= 53U) ? ((a_frac53 != 0ULL) ? 1U : 0U)
                                                      : (((a_frac53 & ((1ULL << shift) - 1ULL)) != 0ULL) ? 1U : 0U);
                    RoundOut r = golden_round_unit(0, a.sign, rm, 897U, frac_in, 0, 0, sticky);
                    if ((r.frac_out >> 52) & 1ULL) {
                        g.result = 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(a.sign) << 31) | (1ULL << 23);
                        g.fflags = r.inexact ? FLAG_NX : 0;
                    } else {
                        uint32_t m23 = static_cast<uint32_t>((r.frac_out >> 29) & 0x7FFFFFU);
                        g.result = 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(a.sign) << 31) | static_cast<uint64_t>(m23);
                        g.fflags = r.inexact ? (FLAG_UF | FLAG_NX) : 0;
                    }
                } else {
                    g.expected_latency = 3;
                    RoundOut r = golden_round_unit(0, a.sign, rm, a_exp_eff, a_frac53, 0, 0, 0);
                    if (r.exp_out >= 1151U) {
                        g.result = ovf_to_inf(rm, a.sign) ? pack_inf(a.sign, 0) : pack_max_finite(a.sign, 0);
                        g.fflags = FLAG_OF | FLAG_NX;
                    } else {
                        uint8_t  exp8 = static_cast<uint8_t>((r.exp_out - 896U) & 0xFFU);
                        uint32_t m23  = static_cast<uint32_t>((r.frac_out >> 29) & 0x7FFFFFU);
                        g.result = 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(a.sign) << 31) |
                                   (static_cast<uint64_t>(exp8) << 23) | static_cast<uint64_t>(m23);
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
                    else                      { g.result = pack_inf(a.sign, fmt); }
                } else if (a_is_inf) {
                    g.result = pack_inf(a.sign, fmt);
                } else {
                    g.result = pack_inf(b_eff_sign, fmt);
                }
                break;
            }
            g.expected_latency = 7;
            bool swap_ab            = a_mag_lt_b;
            uint16_t algn_exp       = swap_ab ? b_exp_eff : a_exp_eff;
            uint16_t small_exp_eff  = swap_ab ? a_exp_eff : b_exp_eff;
            uint8_t  algn_sign      = swap_ab ? b_eff_sign : a.sign;
            uint8_t  algn_zero_sign = (both_zero && (a.sign == b_eff_sign))
                                          ? a.sign : ((rm == RM_RDN) ? 1U : 0U);
            bool     algn_eff_sub   = (a.sign != b_eff_sign);

            uint64_t algn_frac_big   = (swap_ab ? b_frac53 : a_frac53) << 3;
            uint64_t align_shift_src = (swap_ab ? a_frac53 : b_frac53) << 3;
            uint32_t exp_diff_abs    = (algn_exp >= small_exp_eff) ? static_cast<uint32_t>(algn_exp - small_exp_eff) : 0U;

            uint64_t algn_frac_small = 0;
            if (exp_diff_abs == 0U) {
                algn_frac_small = align_shift_src;
            } else if (exp_diff_abs >= 56U) {
                algn_frac_small = (align_shift_src != 0ULL) ? 1ULL : 0ULL;
            } else {
                uint64_t shifted  = align_shift_src >> exp_diff_abs;
                uint64_t sticky_b = ((align_shift_src & ((1ULL << exp_diff_abs) - 1ULL)) != 0ULL) ? 1ULL : 0ULL;
                algn_frac_small   = shifted | sticky_b;
            }

            uint64_t exec_frac_res = algn_eff_sub
                ? ((algn_frac_big - algn_frac_small) & 0x01FFFFFFFFFFFFFFULL)
                : ((algn_frac_big + algn_frac_small) & 0x01FFFFFFFFFFFFFFULL);

            uint64_t lzc_in = exec_frac_res << 7;
            if (lzc_in == 0ULL) {
                g.result = pack_zero(algn_zero_sign, fmt);
            } else {
                uint32_t lzc_cnt       = static_cast<uint32_t>(__builtin_clzll(lzc_in));
                uint32_t exp_above_min = static_cast<uint32_t>(algn_exp) - (fmt ? 0U : 896U);
                bool     sub_path      = (lzc_cnt > exp_above_min);
                uint32_t norm_shift    = sub_path ? exp_above_min : lzc_cnt;
                uint64_t shifted_frac  = lzc_in << norm_shift;
                uint16_t exp_in12      = sub_path ? (fmt ? 1U : 897U)
                                                  : static_cast<uint16_t>((static_cast<uint32_t>(algn_exp) + 1U - lzc_cnt) & 0xFFFU);

                uint64_t frac_in = (shifted_frac >> 11) & 0x001FFFFFFFFFFFFFULL;
                uint8_t  guard   = static_cast<uint8_t>((shifted_frac >> 10) & 1ULL);
                uint8_t  round_b = static_cast<uint8_t>((shifted_frac >> 9) & 1ULL);
                uint8_t  sticky  = ((shifted_frac & 0x180ULL) != 0ULL) ? 1U : 0U;

                RoundOut r = golden_round_unit(fmt, algn_sign, rm, exp_in12, frac_in, guard, round_b, sticky);
                if (sub_path) {
                    if ((r.frac_out >> 52) & 1ULL) {
                        g.result = fmt ? ((static_cast<uint64_t>(algn_sign) << 63) | (1ULL << 52))
                                       : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(algn_sign) << 31) | (1ULL << 23));
                        g.fflags = r.inexact ? FLAG_NX : 0;
                    } else {
                        g.result = fmt ? ((static_cast<uint64_t>(algn_sign) << 63) | (r.frac_out & 0x000FFFFFFFFFFFFFULL))
                                       : (0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(algn_sign) << 31) |
                                          ((r.frac_out >> 29) & 0x7FFFFFULL));
                        g.fflags = r.inexact ? (FLAG_UF | FLAG_NX) : 0;
                    }
                } else if (r.exp_out >= (fmt ? 2047U : 1151U)) {
                    g.result = ovf_to_inf(rm, algn_sign) ? pack_inf(algn_sign, fmt) : pack_max_finite(algn_sign, fmt);
                    g.fflags = FLAG_OF | FLAG_NX;
                } else {
                    if (fmt) {
                        g.result = (static_cast<uint64_t>(algn_sign) << 63) |
                                   (static_cast<uint64_t>(r.exp_out & 0x7FFU) << 52) |
                                   (r.frac_out & 0x000FFFFFFFFFFFFFULL);
                    } else {
                        uint8_t  exp8 = static_cast<uint8_t>((r.exp_out - 896U) & 0xFFU);
                        uint32_t m23  = static_cast<uint32_t>((r.frac_out >> 29) & 0x7FFFFFU);
                        g.result = 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(algn_sign) << 31) |
                                   (static_cast<uint64_t>(exp8) << 23) | static_cast<uint64_t>(m23);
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

// ----------------------------------------------------------------------------
// Top-Level FPU Golden Reference (Dynamic RM + NaN-Boxing + Sub-Core Dispatch)
// ----------------------------------------------------------------------------
inline GoldenResult golden_fpu_top(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rs2_sub,
                                   uint8_t frm_in, uint64_t raw_a, uint64_t raw_b,
                                   uint64_t raw_c, uint32_t rs1_int) {
    uint8_t rm      = (f3 == RM_DYN) ? (frm_in & 0x7U) : (f3 & 0x7U);
    uint8_t src_fmt = ((ctrl & 0x1FU) == CTRL_FCVT_SD) ? (rs2_sub & 0x1U) : (fmt & 0x1U);

    FpUnpacked opA = unpack_fp_golden(raw_a, src_fmt);
    FpUnpacked opB = unpack_fp_golden(raw_b, fmt & 0x1U);
    FpUnpacked opC = unpack_fp_golden(raw_c, fmt & 0x1U);

    GoldenResult g{};
    if (is_fma_ctrl(ctrl)) {
        g = golden_fma_op(ctrl, fmt, rm, opA, opB, opC);
    } else if (is_div_ctrl(ctrl)) {
        g = golden_div_op(ctrl, fmt, rm, opA, opB);
    } else {
        g = golden_acu_op(ctrl, f3, fmt, rm, rs2_sub,
                          static_cast<uint32_t>(raw_a & 0xFFFFFFFFULL), rs1_int, opA, opB);
    }
    // Top-level FPU FSM adds 2 cycles (IDLE->LAUNCH + BUSY->WRITE_BACK)
    g.expected_latency += 2;
    return g;
}

}  // namespace fp
}  // namespace dv

#endif  // VERIF_COMMON_FP_GOLDEN_HPP
