// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: ACU_Core (Execute)
// Location: verif/Execute/ACU_Core/ACU_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/ACU_Core.json
//   - docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json
//   - docs/rtl_docs_db/Execute/FPU.json
//   - docs/RTL_Documentation.pdf
//
// Full RV32F (Single, fmt=0, NaN-boxed) & RV32D (Double, fmt=1) Verification:
//   - All 5 IEEE-754 rounding modes (RNE, RTZ, RDN, RUP, RMM)
//   - FADD.S/D, FSUB.S/D (subnormals, gradual underflow, tininess after
//     rounding, rm-aware overflow, signed-zero/cancellation under RDN,
//     NaN/Inf fast paths)
//   - FSGNJ/N/X.S/D, FMIN/FMAX.S/D, FEQ/FLT/FLE.S/D, FCLASS.S/D
//   - FMV.X.W (raw_a_lo sign-extension bypassing NaN-boxing) & FMV.W.X
//   - FCVT.S.D & FCVT.D.S (Double->Single subnormal & Single-subnormal->Double)
//   - FCVT.S/D.W & FCVT.S/D.WU (signed/unsigned, Single rounding + NX)
//   - FCVT.W(U).S/D (rounding before range check, saturation, NV vs NX)
//
// Architecture (Strict Passive Pin-Level Monitoring):
//   1. ACU_Core_Generator  : Directed, corner-case, & seeded random sequences
//   2. ACU_Core_Driver     : Assigns seq_id & drives DUT input pins per protocol
//   3. ACU_Core_InMonitor  : Passive observer (const VACU_Core_dv* dut only)
//   4. ACU_Core_OutMonitor : Passive observer (const VACU_Core_dv* dut only)
//   5. ACU_Core_Checker    : Golden reference model derived strictly from docs
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VACU_Core_dv.h"

#include <algorithm>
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
// Documented ACU_Core Control, Rounding Mode & Flag Encodings
// (docs/rtl_docs_db/Execute/ACU_Core.json & FPU_Rounding_Unit.json)
// ============================================================================
enum ACU_FPUCtrl : uint8_t {
    CTRL_FADD      = 0b00000, // 0x00
    CTRL_FSUB      = 0b00001, // 0x01
    CTRL_FSGNJ     = 0b00100, // 0x04 (Funct3: 000=FSGNJ, 001=FSGNJN, 010=FSGNJX)
    CTRL_FMINMAX   = 0b00101, // 0x05 (Funct3: 000=FMIN, 001=FMAX)
    CTRL_FCVT_SD   = 0b01000, // 0x08 (fmt=0/rs2=1: FCVT.S.D, fmt=1/rs2=0: FCVT.D.S)
    CTRL_FCMP      = 0b10100, // 0x14 (Funct3: 000=FLE, 001=FLT, 010=FEQ)
    CTRL_FCVT_F2I  = 0b11000, // 0x18 (rs2_subop: 0=W, 1=WU)
    CTRL_FCVT_I2F  = 0b11010, // 0x1A (rs2_subop: 0=W, 1=WU)
    CTRL_FMV_CLASS = 0b11100, // 0x1C (Funct3: 000=FMV.X.W, 001=FCLASS)
    CTRL_FMV_I2F   = 0b11110  // 0x1E (FMV.W.X)
};

enum ACU_RM : uint8_t {
    RM_RNE = 0, // 3'b000: Round to Nearest, ties to Even
    RM_RTZ = 1, // 3'b001: Round towards Zero
    RM_RDN = 2, // 3'b010: Round Down (towards -Inf)
    RM_RUP = 3, // 3'b011: Round Up (towards +Inf)
    RM_RMM = 4  // 3'b100: Round to Nearest, ties to Max Magnitude
};

static const char* rm_name_3(uint8_t rm) {
    switch (rm & 7U) {
        case RM_RNE: return "RNE";
        case RM_RTZ: return "RTZ";
        case RM_RDN: return "RDN";
        case RM_RUP: return "RUP";
        case RM_RMM: return "RMM";
        default:     return "RM?";
    }
}

// Documented 5-bit fflags vector: {NV[4], DZ[3], OF[2], UF[1], NX[0]}
static constexpr uint8_t FLAG_NV = 0x10;
static constexpr uint8_t FLAG_DZ = 0x08;
static constexpr uint8_t FLAG_OF = 0x04;
static constexpr uint8_t FLAG_UF = 0x02;
static constexpr uint8_t FLAG_NX = 0x01;

static constexpr uint64_t CANONICAL_QNAN64 = 0x7FF8000000000000ULL;
static constexpr uint64_t CANONICAL_QNAN32 = 0xFFFFFFFF7FC00000ULL;

// ============================================================================
// 70-bit fp_data_t Helpers (Documented in ACU_Core.json & FPU.json)
// struct packed {
//   logic        sign;     // [69]
//   logic [10:0] exp;      // [68:58]
//   logic [52:0] frac;     // [57:5]
//   logic        is_zero;  // [4]
//   logic        is_sub;   // [3]
//   logic        is_inf;   // [2]
//   logic        is_nan;   // [1]
//   logic        is_snan;  // [0]
// }
// ============================================================================
struct FpUnpacked {
    uint8_t  sign    = 0;
    uint16_t exp     = 0; // 11 bits (double-biased: bias=1023)
    uint64_t frac    = 0; // 53 bits (explicit hidden bit at bit 52)
    uint8_t  is_zero = 0;
    uint8_t  is_sub  = 0;
    uint8_t  is_inf  = 0;
    uint8_t  is_nan  = 0;
    uint8_t  is_snan = 0;
};

static VlWide<3> pack_fp_data_t(const FpUnpacked& fp) {
    VlWide<3> w;
    uint64_t flags5 = ((uint64_t)(fp.is_zero & 1) << 4) |
                      ((uint64_t)(fp.is_sub  & 1) << 3) |
                      ((uint64_t)(fp.is_inf  & 1) << 2) |
                      ((uint64_t)(fp.is_nan  & 1) << 1) |
                      ((uint64_t)(fp.is_snan & 1) << 0);
    uint64_t frac53 = fp.frac & 0x001FFFFFFFFFFFFFULL;
    uint16_t exp11  = fp.exp & 0x7FFU;
    uint64_t low64  = (((uint64_t)(exp11 & 0x3FU)) << 58) | (frac53 << 5) | flags5;
    uint32_t hi     = (((uint32_t)(fp.sign & 1U)) << 5) | ((uint32_t)((exp11 >> 6) & 0x1FU));
    w[0] = (uint32_t)(low64 & 0xFFFFFFFFULL);
    w[1] = (uint32_t)(low64 >> 32);
    w[2] = hi;
    return w;
}

static FpUnpacked unpack_fp_data_t(const VlWide<3>& w) {
    FpUnpacked fp;
    uint64_t low64 = ((uint64_t)w[1] << 32) | (uint64_t)w[0];
    uint32_t hi    = w[2];
    fp.is_snan = (uint8_t)((low64 >> 0) & 1ULL);
    fp.is_nan  = (uint8_t)((low64 >> 1) & 1ULL);
    fp.is_inf  = (uint8_t)((low64 >> 2) & 1ULL);
    fp.is_sub  = (uint8_t)((low64 >> 3) & 1ULL);
    fp.is_zero = (uint8_t)((low64 >> 4) & 1ULL);
    fp.frac    = (low64 >> 5) & 0x001FFFFFFFFFFFFFULL;
    fp.exp     = (uint16_t)(((hi & 0x1FU) << 6) | ((low64 >> 58) & 0x3FU));
    fp.sign    = (uint8_t)((hi >> 5) & 1U);
    return fp;
}

static FpUnpacked fp_from_ieee64(uint64_t bits, bool sub_exp1 = true) {
    FpUnpacked fp;
    fp.sign = (uint8_t)((bits >> 63) & 1ULL);
    uint16_t exp_raw = (uint16_t)((bits >> 52) & 0x7FFULL);
    uint64_t mant = bits & 0x000FFFFFFFFFFFFFULL;
    fp.is_zero = (exp_raw == 0 && mant == 0) ? 1 : 0;
    fp.is_sub  = (exp_raw == 0 && mant != 0) ? 1 : 0;
    fp.is_inf  = (exp_raw == 0x7FF && mant == 0) ? 1 : 0;
    fp.is_nan  = (exp_raw == 0x7FF && mant != 0) ? 1 : 0;
    fp.is_snan = (fp.is_nan && (((mant >> 51) & 1ULL) == 0)) ? 1 : 0;
    if (exp_raw != 0 && exp_raw != 0x7FF) {
        fp.exp  = exp_raw;
        fp.frac = (1ULL << 52) | mant;
    } else if (fp.is_sub) {
        fp.exp  = sub_exp1 ? 1U : 0U;
        fp.frac = mant;
    } else {
        fp.exp  = exp_raw;
        fp.frac = mant;
    }
    return fp;
}

static FpUnpacked fp_from_double(double d) {
    uint64_t bits = 0;
    std::memcpy(&bits, &d, sizeof(bits));
    return fp_from_ieee64(bits);
}

static FpUnpacked fp_from_ieee32(uint32_t bits, bool sub_exp897 = true) {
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
        fp.exp  = sub_exp897 ? 897U : 0U;
        fp.frac = ((uint64_t)mant23 << 29);
    } else if (fp.is_zero) {
        fp.exp  = 0U;
        fp.frac = 0ULL;
    } else { // Inf or NaN
        fp.exp  = 0x7FFU;
        fp.frac = ((uint64_t)mant23 << 29);
    }
    return fp;
}

static FpUnpacked fp_from_float(float f) {
    uint32_t bits = 0;
    std::memcpy(&bits, &f, sizeof(bits));
    return fp_from_ieee32(bits);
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
        uint32_t mant23 = (uint32_t)((fp.frac >> 29) & 0x7FFFFFULL);
        return 0xFFFFFFFF00000000ULL |
               ((uint64_t)(sign & 1U) << 31) |
               ((uint64_t)exp8_pack << 23) |
               (uint64_t)mant23;
    }
}

static uint64_t fp_to_trace_hex(const FpUnpacked& fp, uint8_t fmt) {
    return pack_fp_result(fp, fp.sign, fmt);
}

static bool vlwide3_eq(const VlWide<3>& a, const VlWide<3>& b) {
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

// Combinational 1-cycle fast-path classification (ACU_Core.json):
//   FSGNJ*, FMV.X.W/FCLASS, FMV.W.X, and FADD/FSUB NaN/Inf special cases.
static bool is_fast_path(uint8_t ctrl, const FpUnpacked& a, const FpUnpacked& b) {
    uint8_t c = ctrl & 0x1FU;
    if (c == CTRL_FSGNJ || c == CTRL_FMV_CLASS || c == CTRL_FMV_I2F) {
        return true;
    }
    if (c == CTRL_FADD || c == CTRL_FSUB) {
        return (a.is_nan != 0) || (b.is_nan != 0) ||
               (a.is_inf != 0) || (b.is_inf != 0);
    }
    return false;
}

// Fixed 8-character mnemonic for trace alignment
static const char* op_mnemonic_8(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rs2_sub, uint8_t active) {
    if (!active) return "IDLE    ";
    switch (ctrl & 0x1F) {
        case CTRL_FADD:     return fmt ? "FADD.D  " : "FADD.S  ";
        case CTRL_FSUB:     return fmt ? "FSUB.D  " : "FSUB.S  ";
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
        default:            return "UNKN    ";
    }
}

static std::string flags_to_bin5(uint8_t f) {
    std::string s(5, '0');
    for (int i = 0; i < 5; ++i) {
        s[i] = ((f >> (4 - i)) & 1U) ? '1' : '0';
    }
    return s;
}

// ============================================================================
// Transaction Structs
// ============================================================================
struct ACU_Core_InTx {
    uint64_t    seq_id = 0;
    uint64_t    start_cycle = 0;
    std::string desc;
    std::string category;
    uint8_t     start = 0;
    uint8_t     fmt = 1;
    VlWide<3>   opA{};
    VlWide<3>   opB{};
    uint32_t    raw_a_lo = 0;
    uint32_t    rs1_int = 0;
    uint8_t     FPUCtrl = 0;
    uint8_t     Funct3 = 0;
    uint8_t     rm = 0;
    uint8_t     rs2_subop = 0;
};

struct ACU_Core_OutTx {
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint8_t  done = 0;
};

// ============================================================================
// 1. GENERATOR: Directed, Boundary/Special-Value, and Seeded Random Stimulus
// ============================================================================
class ACU_Core_Generator {
public:
    std::queue<ACU_Core_InTx> tx_queue;
    std::map<std::string, int> category_planned;

    void push_tx(const std::string& cat, const std::string& desc,
                 uint8_t ctrl, uint8_t f3, const FpUnpacked& a, const FpUnpacked& b,
                 uint32_t rs1_i = 0, uint8_t fmt = 1, uint8_t rm = 0,
                 uint8_t rs2_sub = 0, uint32_t raw_lo = 0) {
        ACU_Core_InTx tx;
        tx.start     = 1;
        tx.fmt       = fmt & 1U;
        tx.opA       = pack_fp_data_t(a);
        tx.opB       = pack_fp_data_t(b);
        tx.raw_a_lo  = raw_lo;
        tx.rs1_int   = rs1_i;
        tx.FPUCtrl   = ctrl & 0x1FU;
        tx.Funct3    = f3 & 0x07U;
        tx.rm        = rm & 0x07U;
        tx.rs2_subop = rs2_sub & 0x01U;
        tx.desc      = desc;
        tx.category  = cat;
        tx_queue.push(tx);
        category_planned[cat]++;
    }

    void push_idle(const std::string& desc = "Idle bubble") {
        ACU_Core_InTx tx;
        tx.start = 0;
        tx.desc  = desc;
        tx.category = "Idle";
        tx_queue.push(tx);
    }

    void generate(uint32_t seed) {
        // Double constants
        const FpUnpacked d_p0      = fp_from_ieee64(0x0000000000000000ULL);
        const FpUnpacked d_n0      = fp_from_ieee64(0x8000000000000000ULL);
        const FpUnpacked d_p1      = fp_from_double(1.0);
        const FpUnpacked d_n1      = fp_from_double(-1.0);
        const FpUnpacked d_p1_5    = fp_from_double(1.5);
        const FpUnpacked d_n1_5    = fp_from_double(-1.5);
        const FpUnpacked d_p3_25   = fp_from_double(3.25);
        const FpUnpacked d_n7_5    = fp_from_double(-7.5);
        const FpUnpacked d_pinf    = fp_from_ieee64(0x7FF0000000000000ULL);
        const FpUnpacked d_ninf    = fp_from_ieee64(0xFFF0000000000000ULL);
        const FpUnpacked d_qnan    = fp_from_ieee64(0x7FF8000000000000ULL);
        const FpUnpacked d_qnan2   = fp_from_ieee64(0xFFF8000000000001ULL);
        const FpUnpacked d_snan    = fp_from_ieee64(0x7FF0000000000001ULL);
        const FpUnpacked d_snan2   = fp_from_ieee64(0xFFF0000000001234ULL);
        const FpUnpacked d_psub0   = fp_from_ieee64(0x0000000000000001ULL, false); // raw exp=0
        const FpUnpacked d_psub1   = fp_from_ieee64(0x0000000000000001ULL, true);  // fp_pkg exp=1
        const FpUnpacked d_nsub0   = fp_from_ieee64(0x8008000000000000ULL, false);
        const FpUnpacked d_pmax    = fp_from_ieee64(0x7FEFFFFFFFFFFFFFULL);
        const FpUnpacked d_nmax    = fp_from_ieee64(0xFFEFFFFFFFFFFFFFULL);
        const FpUnpacked d_pmin_n  = fp_from_ieee64(0x0010000000000000ULL);
        const FpUnpacked d_nmin_n  = fp_from_ieee64(0x8010000000000000ULL);

        // Single constants
        const FpUnpacked s_p0      = fp_from_ieee32(0x00000000U);
        const FpUnpacked s_n0      = fp_from_ieee32(0x80000000U);
        const FpUnpacked s_p1      = fp_from_float(1.0f);
        const FpUnpacked s_n1      = fp_from_float(-1.0f);
        const FpUnpacked s_p1_5    = fp_from_float(1.5f);
        const FpUnpacked s_n1_5    = fp_from_float(-1.5f);
        const FpUnpacked s_p3_25   = fp_from_float(3.25f);
        const FpUnpacked s_n7_5    = fp_from_float(-7.5f);
        const FpUnpacked s_pinf    = fp_from_ieee32(0x7F800000U);
        const FpUnpacked s_ninf    = fp_from_ieee32(0xFF800000U);
        const FpUnpacked s_qnan    = fp_from_ieee32(0x7FC00000U);
        const FpUnpacked s_qnan2   = fp_from_ieee32(0xFFC00001U);
        const FpUnpacked s_snan    = fp_from_ieee32(0x7F800001U);
        const FpUnpacked s_snan2   = fp_from_ieee32(0xFF801234U);
        const FpUnpacked s_psub0   = fp_from_ieee32(0x00000001U, false); // raw exp=0
        const FpUnpacked s_psub897 = fp_from_ieee32(0x00000001U, true);  // fp_pkg exp=897
        const FpUnpacked s_nsub0   = fp_from_ieee32(0x80400000U, false);
        const FpUnpacked s_pmax    = fp_from_ieee32(0x7F7FFFFFU);
        const FpUnpacked s_nmax    = fp_from_ieee32(0xFF7FFFFFU);
        const FpUnpacked s_pmin_n  = fp_from_ieee32(0x00800000U);
        const FpUnpacked s_nmin_n  = fp_from_ieee32(0x80800000U);

        // ====================================================================
        // 1. Fast Path (1c): FSGNJ / FSGNJN / FSGNJX (Single & Double)
        // ====================================================================
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            const auto& p3 = fmt ? d_p3_25 : s_p3_25;
            const auto& n7 = fmt ? d_n7_5  : s_n7_5;
            const auto& p0 = fmt ? d_p0    : s_p0;
            const auto& n0 = fmt ? d_n0    : s_n0;
            const auto& qn = fmt ? d_qnan  : s_qnan;
            const auto& ni = fmt ? d_ninf  : s_ninf;
            const auto& sb = fmt ? d_psub1 : s_psub897;
            const auto& n1 = fmt ? d_n1    : s_n1;
            for (uint8_t f3 = 0; f3 <= 2; ++f3) {
                push_tx("FSGNJ", "FSGNJ* (+,+)", CTRL_FSGNJ, f3, p3, p3, 0, fmt);
                push_tx("FSGNJ", "FSGNJ* (+,-)", CTRL_FSGNJ, f3, p3, n7, 0, fmt);
                push_tx("FSGNJ", "FSGNJ* (-,+)", CTRL_FSGNJ, f3, n7, p3, 0, fmt);
                push_tx("FSGNJ", "FSGNJ* (-,-)", CTRL_FSGNJ, f3, n7, n1, 0, fmt);
                push_tx("FSGNJ", "FSGNJ* (+0,-0)", CTRL_FSGNJ, f3, p0, n0, 0, fmt);
                push_tx("FSGNJ", "FSGNJ* (qNaN,-Inf)", CTRL_FSGNJ, f3, qn, ni, 0, fmt);
                push_tx("FSGNJ", "FSGNJ* (+sub,-1.0)", CTRL_FSGNJ, f3, sb, n1, 0, fmt);
            }
        }

        // ====================================================================
        // 2. Registered Path (2c): FMIN / FMAX (Single & Double)
        // ====================================================================
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            const auto& p15 = fmt ? d_p1_5  : s_p1_5;
            const auto& p32 = fmt ? d_p3_25 : s_p3_25;
            const auto& n15 = fmt ? d_n1_5  : s_n1_5;
            const auto& n75 = fmt ? d_n7_5  : s_n7_5;
            const auto& p0  = fmt ? d_p0    : s_p0;
            const auto& n0  = fmt ? d_n0    : s_n0;
            const auto& sb  = fmt ? d_psub1 : s_psub897;
            const auto& mn  = fmt ? d_pmin_n : s_pmin_n;
            const auto& pi  = fmt ? d_pinf  : s_pinf;
            const auto& ni  = fmt ? d_ninf  : s_ninf;
            const auto& qn  = fmt ? d_qnan  : s_qnan;
            const auto& qn2 = fmt ? d_qnan2 : s_qnan2;
            const auto& sn  = fmt ? d_snan  : s_snan;
            const auto& sn2 = fmt ? d_snan2 : s_snan2;
            for (uint8_t f3 = 0; f3 <= 1; ++f3) {
                push_tx("FMINMAX", "FMIN/MAX (1.5,3.25)",   CTRL_FMINMAX, f3, p15, p32, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (3.25,1.5)",   CTRL_FMINMAX, f3, p32, p15, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (-1.5,-7.5)",  CTRL_FMINMAX, f3, n15, n75, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (-1.5,+1.5)",  CTRL_FMINMAX, f3, n15, p15, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (-0.0,+0.0)",  CTRL_FMINMAX, f3, n0,  p0,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (+0.0,-0.0)",  CTRL_FMINMAX, f3, p0,  n0,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (-0.0,-0.0)",  CTRL_FMINMAX, f3, n0,  n0,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (+sub,+minN)", CTRL_FMINMAX, f3, sb,  mn,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (-Inf,+Inf)",  CTRL_FMINMAX, f3, ni,  pi,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (qNaN,1.5)",   CTRL_FMINMAX, f3, qn,  p15, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (1.5,qNaN)",   CTRL_FMINMAX, f3, p15, qn,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (sNaN,-7.5)",  CTRL_FMINMAX, f3, sn,  n75, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (1.5,sNaN)",   CTRL_FMINMAX, f3, p15, sn,  0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (qNaN,qNaN2)", CTRL_FMINMAX, f3, qn,  qn2, 0, fmt);
                push_tx("FMINMAX", "FMIN/MAX (sNaN,sNaN2)", CTRL_FMINMAX, f3, sn,  sn2, 0, fmt);
            }
        }

        // ====================================================================
        // 3. Fast Path (1c): FMV.X.W (raw_a_lo), FCLASS.S/D, FMV.W.X
        // ====================================================================
        // FMV.X.W: verify raw_a_lo sign-extension bypassing NaN-boxing / opA
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=+0x3F800000 (opA=qNaN)", CTRL_FMV_CLASS, 0, s_qnan, s_p0, 0, 0, 0, 0, 0x3F800000U);
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=-0xBF800000 (opA=qNaN)", CTRL_FMV_CLASS, 0, s_qnan, s_p0, 0, 0, 0, 0, 0xBF800000U);
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=0x00000000",             CTRL_FMV_CLASS, 0, d_n7_5, d_p0, 0, 0, 0, 0, 0x00000000U);
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=0x7FFFFFFF",             CTRL_FMV_CLASS, 0, d_n7_5, d_p0, 0, 0, 0, 0, 0x7FFFFFFFU);
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=0x80000000 (sign-ext)",  CTRL_FMV_CLASS, 0, d_p3_25, d_p0, 0, 0, 0, 0, 0x80000000U);
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=0xDEADBEEF (fmt=1)",     CTRL_FMV_CLASS, 0, d_p3_25, d_p0, 0, 1, 0, 0, 0xDEADBEEFU);
        push_tx("FMV_CLASS", "FMV.X.W raw_a_lo=0x12345678 (fmt=1)",     CTRL_FMV_CLASS, 0, d_n7_5, d_p0, 0, 1, 0, 0, 0x12345678U);

        // FCLASS.S and FCLASS.D: all 10 IEEE-754 classes (bits 0..9)
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            push_tx("FMV_CLASS", "FCLASS -Inf",      CTRL_FMV_CLASS, 1, fmt ? d_ninf  : s_ninf,  d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS -Norm",     CTRL_FMV_CLASS, 1, fmt ? d_n7_5  : s_n7_5,  d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS -Sub",      CTRL_FMV_CLASS, 1, fmt ? d_nsub0 : s_nsub0, d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS -0",        CTRL_FMV_CLASS, 1, fmt ? d_n0    : s_n0,    d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS +0",        CTRL_FMV_CLASS, 1, fmt ? d_p0    : s_p0,    d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS +Sub raw0", CTRL_FMV_CLASS, 1, fmt ? d_psub0 : s_psub0, d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS +Sub norm", CTRL_FMV_CLASS, 1, fmt ? d_psub1 : s_psub897, d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS +Norm",     CTRL_FMV_CLASS, 1, fmt ? d_p3_25 : s_p3_25, d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS +Inf",      CTRL_FMV_CLASS, 1, fmt ? d_pinf  : s_pinf,  d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS sNaN",      CTRL_FMV_CLASS, 1, fmt ? d_snan  : s_snan,  d_p0, 0, fmt);
            push_tx("FMV_CLASS", "FCLASS qNaN",      CTRL_FMV_CLASS, 1, fmt ? d_qnan  : s_qnan,  d_p0, 0, fmt);
        }

        // FMV.W.X (NaN-boxing)
        push_tx("FMV_I2F", "FMV.W.X 0x00000000", CTRL_FMV_I2F, 0, s_p0, s_p0, 0x00000000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0x3F800000", CTRL_FMV_I2F, 0, s_p0, s_p0, 0x3F800000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0xBF800000", CTRL_FMV_I2F, 0, s_p0, s_p0, 0xBF800000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0x80000000", CTRL_FMV_I2F, 0, s_p0, s_p0, 0x80000000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0xFFFFFFFF", CTRL_FMV_I2F, 0, s_p0, s_p0, 0xFFFFFFFFU, 0);

        // ====================================================================
        // 4. Registered Path (2c): FCMP (FLE/FLT/FEQ, Single & Double)
        // ====================================================================
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            const auto& p15 = fmt ? d_p1_5  : s_p1_5;
            const auto& p32 = fmt ? d_p3_25 : s_p3_25;
            const auto& n15 = fmt ? d_n1_5  : s_n1_5;
            const auto& n75 = fmt ? d_n7_5  : s_n7_5;
            const auto& p0  = fmt ? d_p0    : s_p0;
            const auto& n0  = fmt ? d_n0    : s_n0;
            const auto& sb0 = fmt ? d_psub0 : s_psub0;
            const auto& sb1 = fmt ? d_psub1 : s_psub897;
            const auto& mn  = fmt ? d_pmin_n : s_pmin_n;
            const auto& pi  = fmt ? d_pinf  : s_pinf;
            const auto& ni  = fmt ? d_ninf  : s_ninf;
            const auto& qn  = fmt ? d_qnan  : s_qnan;
            const auto& sn  = fmt ? d_snan  : s_snan;
            for (uint8_t f3 = 0; f3 <= 2; ++f3) {
                push_tx("FCMP", "FCMP (1.5,3.25)",    CTRL_FCMP, f3, p15, p32, 0, fmt);
                push_tx("FCMP", "FCMP (3.25,1.5)",    CTRL_FCMP, f3, p32, p15, 0, fmt);
                push_tx("FCMP", "FCMP (1.5,1.5)",     CTRL_FCMP, f3, p15, p15, 0, fmt);
                push_tx("FCMP", "FCMP (-7.5,-1.5)",   CTRL_FCMP, f3, n75, n15, 0, fmt);
                push_tx("FCMP", "FCMP (-1.5,+1.5)",   CTRL_FCMP, f3, n15, p15, 0, fmt);
                push_tx("FCMP", "FCMP (+0.0,-0.0)",   CTRL_FCMP, f3, p0,  n0,  0, fmt);
                push_tx("FCMP", "FCMP (-0.0,+0.0)",   CTRL_FCMP, f3, n0,  p0,  0, fmt);
                push_tx("FCMP", "FCMP (sub_n,sub_0)", CTRL_FCMP, f3, sb1, sb0, 0, fmt);
                push_tx("FCMP", "FCMP (sub_n,min_n)", CTRL_FCMP, f3, sb1, mn,  0, fmt);
                push_tx("FCMP", "FCMP (-Inf,+Inf)",   CTRL_FCMP, f3, ni,  pi,  0, fmt);
                push_tx("FCMP", "FCMP (+Inf,+Inf)",   CTRL_FCMP, f3, pi,  pi,  0, fmt);
                push_tx("FCMP", "FCMP (qNaN,1.5)",    CTRL_FCMP, f3, qn,  p15, 0, fmt);
                push_tx("FCMP", "FCMP (1.5,sNaN)",    CTRL_FCMP, f3, p15, sn,  0, fmt);
                push_tx("FCMP", "FCMP (qNaN,qNaN)",   CTRL_FCMP, f3, qn,  qn,  0, fmt);
            }
        }

        push_idle("Idle between fast-path and conversion suites");

        // ====================================================================
        // 5. Registered Path (4c: IDLE -> SHIFT -> ROUND -> IDLE): FCVT.S/D.W & FCVT.S/D.WU (All 5 RMs)
        // ====================================================================
        const std::vector<uint32_t> i2f_vals = {
            0x00000000U, 0x00000001U, 0xFFFFFFFFU, 0x00000002U, 0xFFFFFFFEU,
            0x0000002AU, 0xFFFFFFD6U, 0x00FFFFFFU, 0x01000001U, // 2^24+1 (exact/inexact boundary for Single)
            0x01000002U, 0x01000003U, // tie-to-even (LSB=0 vs LSB=1) in Single
            0x7FFFFFFFU, 0x80000000U, 0x80000001U, 0xFEFFFFFFU, 0xFF000001U
        };
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            for (uint8_t rs2_sub = 0; rs2_sub <= 1; ++rs2_sub) {
                for (uint32_t v : i2f_vals) {
                    if (fmt == 0) {
                        for (uint8_t rm = 0; rm <= 4; ++rm) {
                            push_tx("FCVT_I2F", "FCVT.S.W(U) all RM", CTRL_FCVT_I2F, 0, s_p0, s_p0, v, 0, rm, rs2_sub);
                        }
                    } else {
                        push_tx("FCVT_I2F", "FCVT.D.W(U)", CTRL_FCVT_I2F, 0, d_p0, d_p0, v, 1, RM_RNE, rs2_sub);
                    }
                }
            }
        }

        // ====================================================================
        // 6. Registered Path (4c: IDLE -> ALIGN -> ROUND -> IDLE): FCVT.W(U).S/D (All 5 RMs, Round-Before-Range)
        // ====================================================================
        const std::vector<double> f2i_double_vals = {
            0.0, -0.0, 0.25, -0.25, 0.5, -0.5, 0.75, -0.75,
            1.0, -1.0, 1.5, -1.5, 2.5, -2.5, 42.75, -42.75,
            2147483647.0, 2147483647.25, 2147483647.5, 2147483648.0,
            -2147483647.5, -2147483648.0, -2147483648.25, -2147483648.5, -2147483648.75, -2147483649.0,
            4294967295.0, 4294967295.25, 4294967295.5, 4294967296.0, 1e20, -1e20
        };
        for (uint8_t rs2_sub = 0; rs2_sub <= 1; ++rs2_sub) {
            for (double dv : f2i_double_vals) {
                FpUnpacked fp = fp_from_double(dv);
                for (uint8_t rm = 0; rm <= 4; ++rm) {
                    push_tx("FCVT_F2I", "FCVT.W(U).D", CTRL_FCVT_F2I, 0, fp, d_p0, 0, 1, rm, rs2_sub);
                }
            }
            for (const auto& sp : {d_psub0, d_psub1, d_nsub0, d_pinf, d_ninf, d_qnan, d_snan}) {
                for (uint8_t rm = 0; rm <= 4; ++rm) {
                    push_tx("FCVT_F2I", "FCVT.W(U).D special", CTRL_FCVT_F2I, 0, sp, d_p0, 0, 1, rm, rs2_sub);
                }
            }
        }
        const std::vector<float> f2i_single_vals = {
            0.0f, -0.0f, 0.25f, -0.25f, 0.5f, -0.5f, 0.75f, -0.75f,
            1.5f, -1.5f, 2.5f, -2.5f, 16777215.0f,
            2147483520.0f, 2147483648.0f, -2147483648.0f, -2147483904.0f,
            4294967040.0f, 4294967296.0f
        };
        for (uint8_t rs2_sub = 0; rs2_sub <= 1; ++rs2_sub) {
            for (float fv : f2i_single_vals) {
                FpUnpacked fp = fp_from_float(fv);
                for (uint8_t rm = 0; rm <= 4; ++rm) {
                    push_tx("FCVT_F2I", "FCVT.W(U).S", CTRL_FCVT_F2I, 0, fp, s_p0, 0, 0, rm, rs2_sub);
                }
            }
            for (const auto& sp : {s_psub0, s_psub897, s_nsub0, s_pinf, s_ninf, s_qnan, s_snan}) {
                push_tx("FCVT_F2I", "FCVT.W(U).S special", CTRL_FCVT_F2I, 0, sp, s_p0, 0, 0, RM_RNE, rs2_sub);
            }
        }

        // ====================================================================
        // 7. Registered Path (2c non-subnormal FCVT.D.S / special FCVT.S.D,
        //    3c subnormal FCVT.D.S / finite FCVT.S.D): FCVT.D.S & FCVT.S.D (All 5 RMs)
        // ====================================================================
        // FCVT.D.S (fmt=1, rs2_subop=0): Single -> Double
        const std::vector<FpUnpacked> cvt_ds_vals = {
            s_p0, s_n0, s_p1, s_n1, s_p3_25, s_n7_5, s_pmax, s_nmax, s_pmin_n, s_nmin_n,
            s_psub0, s_psub897, s_nsub0,
            fp_from_ieee32(0x007FFFFFU, true),  // +max single subnormal -> exact double normal
            fp_from_ieee32(0x80000001U, false), // -min single subnormal (raw exp=0)
            s_pinf, s_ninf, s_qnan, s_snan
        };
        for (const auto& sv : cvt_ds_vals) {
            push_tx("FCVT_SD", "FCVT.D.S", CTRL_FCVT_SD, 0, sv, d_p0, 0, 1, RM_RNE, 0);
        }

        // FCVT.S.D (fmt=0, rs2_subop=1): Double -> Single across all 5 RMs
        const std::vector<FpUnpacked> cvt_sd_vals = {
            d_p0, d_n0, d_p1, d_n1, d_p3_25, d_n7_5,
            // Exact Single tie-to-even boundaries (bit 28 = guard)
            fp_from_ieee64(0x3FF0000010000000ULL), // 1.0 + 0.5 ULP_s (LSB=0)
            fp_from_ieee64(0x3FF0000030000000ULL), // 1.0 + 1.5 ULP_s (LSB=1)
            fp_from_ieee64(0xBFF0000010000000ULL), // -1.0 - 0.5 ULP_s
            fp_from_ieee64(0x3FF0000010000001ULL), // 1.0 + 0.5 ULP_s + sticky
            // Overflow & rounding-induced overflow (FLT_MAX = 0x47EFFFFFE0000000 in Double)
            fp_from_ieee64(0x47EFFFFFE0000000ULL), // exact +FLT_MAX
            fp_from_ieee64(0x47EFFFFFF0000000ULL), // +FLT_MAX + 0.5 ULP_s (rounds to +Inf in RNE/RUP/RMM, +FLT_MAX in RTZ/RDN)
            fp_from_ieee64(0xC7EFFFFFF0000000ULL), // -FLT_MAX - 0.5 ULP_s (rounds to -Inf in RNE/RDN/RMM, -FLT_MAX in RTZ/RUP)
            d_pmax, d_nmax,
            // Tininess after rounding boundary: just below 2^-126 (0x3810000000000000)
            fp_from_ieee64(0x380FFFFFF0000000ULL), // max_sub_s + 0.5 ULP_sub -> promotes to 2^-126 in RNE/RUP/RMM (UF=0, NX=1), stays max_sub in RTZ/RDN (UF=1, NX=1)
            fp_from_ieee64(0xB80FFFFFF0000000ULL), // negative tininess-after-rounding boundary
            fp_from_ieee64(0x380FFFFFE0000000ULL), // exact +max_sub_s (UF=0, NX=0)
            // Single subnormal & deep underflow
            fp_from_ieee64(0x36A0000000000000ULL), // exact +min_sub_s = 2^-149 (UF=0, NX=0)
            fp_from_ieee64(0x3690000000000000ULL), // 0.5 * min_sub_s = 2^-150 (tie -> 0 in RNE/RTZ/RDN, min_sub in RUP/RMM; UF=1, NX=1)
            fp_from_ieee64(0xB690000000000000ULL), // -0.5 * min_sub_s
            fp_from_ieee64(0x3690000000000001ULL), // > 0.5 * min_sub_s (sticky=1)
            fp_from_ieee64(0x3000000000000000ULL), // deep underflow +2^-255
            fp_from_ieee64(0xB000000000000000ULL), // deep underflow -2^-255
            d_psub1, d_pinf, d_ninf, d_qnan, d_snan
        };
        for (const auto& dv : cvt_sd_vals) {
            for (uint8_t rm = 0; rm <= 4; ++rm) {
                push_tx("FCVT_SD", "FCVT.S.D all RM", CTRL_FCVT_SD, 0, dv, d_p0, 0, 0, rm, 1);
            }
        }

        push_idle("Idle before FADD/FSUB directed suite");

        // ====================================================================
        // 8. FADD.S/D & FSUB.S/D (Special 1c, Normal/Round/OF/UF/Cancel 7c)
        // ====================================================================
        // 8a. Special cases (1c) for both Single and Double
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            const auto& p1 = fmt ? d_p1   : s_p1;
            const auto& pi = fmt ? d_pinf : s_pinf;
            const auto& ni = fmt ? d_ninf : s_ninf;
            const auto& qn = fmt ? d_qnan : s_qnan;
            const auto& sn = fmt ? d_snan : s_snan;
            push_tx("FADD_SPECIAL", "FADD qNaN+1",     CTRL_FADD, 0, qn, p1, 0, fmt);
            push_tx("FADD_SPECIAL", "FADD 1+sNaN",     CTRL_FADD, 0, p1, sn, 0, fmt);
            push_tx("FADD_SPECIAL", "FADD +Inf++Inf",  CTRL_FADD, 0, pi, pi, 0, fmt);
            push_tx("FADD_SPECIAL", "FADD +Inf+-Inf",  CTRL_FADD, 0, pi, ni, 0, fmt);
            push_tx("FADD_SPECIAL", "FSUB +Inf-+Inf",  CTRL_FSUB, 0, pi, pi, 0, fmt);
            push_tx("FADD_SPECIAL", "FSUB 1-+Inf",     CTRL_FSUB, 0, p1, pi, 0, fmt);
        }

        // 8b. Exact Cancellation & Signed Zero across ALL 5 Rounding Modes (Single & Double)
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            const auto& p15 = fmt ? d_p1_5 : s_p1_5;
            const auto& n15 = fmt ? d_n1_5 : s_n1_5;
            const auto& p0  = fmt ? d_p0   : s_p0;
            const auto& n0  = fmt ? d_n0   : s_n0;
            for (uint8_t rm = 0; rm <= 4; ++rm) {
                push_tx("FADD_CANCEL", "FSUB +1.5-+1.5", CTRL_FSUB, 0, p15, p15, 0, fmt, rm);
                push_tx("FADD_CANCEL", "FADD +1.5+-1.5", CTRL_FADD, 0, p15, n15, 0, fmt, rm);
                push_tx("FADD_CANCEL", "FADD +0.0+-0.0", CTRL_FADD, 0, p0,  n0,  0, fmt, rm);
                push_tx("FADD_CANCEL", "FADD -0.0+-0.0", CTRL_FADD, 0, n0,  n0,  0, fmt, rm);
                push_tx("FADD_CANCEL", "FSUB -0.0-+0.0", CTRL_FSUB, 0, n0,  p0,  0, fmt, rm);
                push_tx("FADD_CANCEL", "FSUB -0.0--0.0", CTRL_FSUB, 0, n0,  n0,  0, fmt, rm);
            }
        }

        // 8c. 5-Mode Rounding, Alignment Sticky, Carry-Out Renorm (Double & Single)
        for (uint8_t rm = 0; rm <= 4; ++rm) {
            // Double tie LSB=0 & LSB=1, positive & negative, sticky break
            push_tx("FADD_ROUND", "D tie LSB=0 +", CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3CA0000000000000ULL), 0, 1, rm);
            push_tx("FADD_ROUND", "D tie LSB=1 +", CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000001ULL), fp_from_ieee64(0x3CA0000000000000ULL), 0, 1, rm);
            push_tx("FADD_ROUND", "D tie LSB=0 -", CTRL_FADD, 0, fp_from_ieee64(0xBFF0000000000000ULL), fp_from_ieee64(0xBCA0000000000000ULL), 0, 1, rm);
            push_tx("FADD_ROUND", "D sticky diff=60", CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C30000000000000ULL), 0, 1, rm);
            push_tx("FADD_ROUND", "D eff-sub diff=60", CTRL_FSUB, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C30000000000000ULL), 0, 1, rm);
            push_tx("FADD_ROUND", "D carry renorm", CTRL_FADD, 0, fp_from_ieee64(0x3FFFFFFFFFFFFFFFULL), fp_from_ieee64(0x3CA0000000000000ULL), 0, 1, rm);

            // Single tie LSB=0 & LSB=1, positive & negative, sticky break (2^-24 = 0x33800000, 2^-30 = 0x30800000)
            push_tx("FADD_ROUND", "S tie LSB=0 +", CTRL_FADD, 0, fp_from_ieee32(0x3F800000U), fp_from_ieee32(0x33800000U), 0, 0, rm);
            push_tx("FADD_ROUND", "S tie LSB=1 +", CTRL_FADD, 0, fp_from_ieee32(0x3F800001U), fp_from_ieee32(0x33800000U), 0, 0, rm);
            push_tx("FADD_ROUND", "S tie LSB=0 -", CTRL_FADD, 0, fp_from_ieee32(0xBF800000U), fp_from_ieee32(0xB3800000U), 0, 0, rm);
            push_tx("FADD_ROUND", "S sticky diff=30", CTRL_FADD, 0, fp_from_ieee32(0x3F800000U), fp_from_ieee32(0x30800000U), 0, 0, rm);
            push_tx("FADD_ROUND", "S eff-sub diff=30", CTRL_FSUB, 0, fp_from_ieee32(0x3F800000U), fp_from_ieee32(0x30800000U), 0, 0, rm);
            push_tx("FADD_ROUND", "S carry renorm", CTRL_FADD, 0, fp_from_ieee32(0x3FFFFFFFU), fp_from_ieee32(0x33800000U), 0, 0, rm);
        }

        // 8d. RM-Aware Overflow (+/-Inf vs +/-MAX_FINITE) for Single & Double across ALL 5 RMs
        for (uint8_t rm = 0; rm <= 4; ++rm) {
            push_tx("FADD_OF_UF", "D +OVF", CTRL_FADD, 0, d_pmax, d_pmax, 0, 1, rm);
            push_tx("FADD_OF_UF", "D -OVF", CTRL_FSUB, 0, d_nmax, d_pmax, 0, 1, rm);
            push_tx("FADD_OF_UF", "D rnd-OVF +", CTRL_FADD, 0, d_pmax, fp_from_ieee64(0x7C90000000000000ULL), 0, 1, rm);
            push_tx("FADD_OF_UF", "S +OVF", CTRL_FADD, 0, s_pmax, s_pmax, 0, 0, rm);
            push_tx("FADD_OF_UF", "S -OVF", CTRL_FSUB, 0, s_nmax, s_pmax, 0, 0, rm);
            push_tx("FADD_OF_UF", "S rnd-OVF +", CTRL_FADD, 0, s_pmax, fp_from_ieee32(0x73000000U), 0, 0, rm);
        }

        // 8e. Gradual Underflow & Subnormals (Single & Double)
        for (uint8_t rm = 0; rm <= 4; ++rm) {
            // Double exact subnormal & subnormal-to-min-normal carry
            push_tx("FADD_OF_UF", "D gradual UF exact", CTRL_FSUB, 0, fp_from_ieee64(0x0018000000000000ULL), d_pmin_n, 0, 1, rm);
            push_tx("FADD_OF_UF", "D sub+sub->minN",    CTRL_FADD, 0, fp_from_ieee64(0x000FFFFFFFFFFFFFULL), d_psub1, 0, 1, rm);
            // Single exact subnormal & subnormal-to-min-normal carry
            push_tx("FADD_OF_UF", "S gradual UF exact", CTRL_FSUB, 0, fp_from_ieee32(0x00C00000U), s_pmin_n, 0, 0, rm);
            push_tx("FADD_OF_UF", "S sub+sub->minN",    CTRL_FADD, 0, fp_from_ieee32(0x007FFFFFU), s_psub897, 0, 0, rm);
            push_tx("FADD_OF_UF", "S sub(exp=0)+sub",   CTRL_FADD, 0, s_psub0, s_psub0, 0, 0, rm);
        }

        // ====================================================================
        // 9. Seeded Constrained-Random Stress (420 operations + idle bubbles)
        // ====================================================================
        std::mt19937 rng(seed);
        const uint8_t ctrls[] = {
            CTRL_FADD, CTRL_FSUB, CTRL_FSGNJ, CTRL_FMINMAX, CTRL_FCVT_SD,
            CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FCVT_I2F, CTRL_FMV_CLASS, CTRL_FMV_I2F
        };

        auto rand_fp_double = [&](int mode) -> FpUnpacked {
            int bucket = mode % 10;
            if (bucket == 0) {
                return (rng() & 1U) ? d_p0 : d_n0;
            } else if (bucket == 1) {
                uint32_t k = rng() % 4;
                if (k == 0) return d_pinf;
                if (k == 1) return d_ninf;
                if (k == 2) return fp_from_ieee64(0x7FF8000000000000ULL | (rng() & 0xFFFFULL));
                return fp_from_ieee64(0x7FF0000000000001ULL | (rng() & 0xFFFFULL));
            } else if (bucket == 2) {
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                if (m == 0) m = 1;
                return fp_from_ieee64(s | m, (rng() & 1U) != 0);
            } else if (bucket == 3) {
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t e = (rng() & 1U) ? (2044 + (rng() % 3)) : (1 + (rng() % 4));
                uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                return fp_from_ieee64(s | (e << 52) | m);
            } else if (bucket == 4) {
                // Single-range Double values (good for FCVT.S.D subnormal/overflow boundaries)
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t e = (rng() & 1U) ? (872 + (rng() % 30)) : (1145 + (rng() % 10));
                uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                return fp_from_ieee64(s | (e << 52) | m);
            } else {
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t e = 1000 + (rng() % 56);
                uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                return fp_from_ieee64(s | (e << 52) | m);
            }
        };

        auto rand_fp_single = [&](int mode) -> FpUnpacked {
            int bucket = mode % 10;
            if (bucket == 0) {
                return (rng() & 1U) ? s_p0 : s_n0;
            } else if (bucket == 1) {
                uint32_t k = rng() % 4;
                if (k == 0) return s_pinf;
                if (k == 1) return s_ninf;
                if (k == 2) return fp_from_ieee32(0x7FC00000U | (rng() & 0xFFFFU));
                return fp_from_ieee32(0x7F800001U | (rng() & 0xFFFFU));
            } else if (bucket == 2) {
                uint32_t s = (rng() & 1U) << 31;
                uint32_t m = rng() & 0x7FFFFFU;
                if (m == 0) m = 1;
                return fp_from_ieee32(s | m, (rng() & 1U) != 0);
            } else if (bucket == 3) {
                uint32_t s = (rng() & 1U) << 31;
                uint32_t e = (rng() & 1U) ? (252 + (rng() % 3)) : (1 + (rng() % 4));
                uint32_t m = rng() & 0x7FFFFFU;
                return fp_from_ieee32(s | (e << 23) | m);
            } else {
                uint32_t s = (rng() & 1U) << 31;
                uint32_t e = 104 + (rng() % 56);
                uint32_t m = rng() & 0x7FFFFFU;
                return fp_from_ieee32(s | (e << 23) | m);
            }
        };

        for (int i = 0; i < 420; ++i) {
            uint8_t ctrl = ctrls[rng() % 10];
            uint8_t fmt  = (uint8_t)(rng() & 1U);
            uint8_t rm   = (uint8_t)(rng() % 5);
            uint8_t rs2_s = (uint8_t)(rng() & 1U);
            uint8_t f3 = 0;
            if (ctrl == CTRL_FSGNJ || ctrl == CTRL_FCMP) f3 = (uint8_t)(rng() % 3);
            else if (ctrl == CTRL_FMINMAX || ctrl == CTRL_FMV_CLASS) f3 = (uint8_t)(rng() % 2);
            else f3 = rm;

            if (ctrl == CTRL_FCVT_SD) {
                // FCVT.S.D: fmt=0, rs2_subop=1; FCVT.D.S: fmt=1, rs2_subop=0
                rs2_s = fmt ^ 1U;
            }
            uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? rs2_s : fmt;

            FpUnpacked a = src_fmt ? rand_fp_double((int)(rng() % 10)) : rand_fp_single((int)(rng() % 10));
            FpUnpacked b = fmt     ? rand_fp_double((int)(rng() % 10)) : rand_fp_single((int)(rng() % 10));

            // Nearby exponents for half of random FADD/FSUB to stress alignment & rounding
            if ((ctrl == CTRL_FADD || ctrl == CTRL_FSUB) && (i % 2 == 0) &&
                !a.is_nan && !a.is_inf && !a.is_zero) {
                if (fmt && a.exp > 60 && a.exp < 1980) {
                    int delta = (int)(rng() % 113) - 56;
                    uint16_t eb = (uint16_t)((int)a.exp + delta);
                    uint64_t sb = (uint64_t)(rng() & 1U) << 63;
                    uint64_t mb = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                    b = fp_from_ieee64(sb | ((uint64_t)eb << 52) | mb);
                } else if (!fmt && a.exp > 925 && a.exp < 1120) {
                    int delta = (int)(rng() % 55) - 27;
                    uint32_t eb8 = (uint32_t)((int)(a.exp - 896) + delta);
                    uint32_t sb  = (rng() & 1U) << 31;
                    uint32_t mb  = rng() & 0x7FFFFFU;
                    b = fp_from_ieee32(sb | (eb8 << 23) | mb);
                }
            }

            uint32_t rs1_i = rng();
            uint32_t raw_l = rng();

            std::ostringstream oss;
            oss << "Random[" << i << "] " << op_mnemonic_8(ctrl, f3, fmt, rs2_s, 1);
            push_tx("RANDOM", oss.str(), ctrl, f3, a, b, rs1_i, fmt, rm, rs2_s, raw_l);

            if (i % 29 == 0) {
                push_idle("Random inter-op idle bubble");
            }
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    ACU_Core_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD: Independent Golden Reference Model
//    Derived strictly from docs/rtl_docs_db/Execute/ACU_Core.json &
//    docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json
// ============================================================================
struct GoldenResult {
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint64_t expected_latency = 1; // 1=comb fast path, 2=1-edge IDLE reg, 3=2-edge (SHIFT/ROUND), 4=3-edge (I2F/F2I), 7=6-edge FSM (FADD/FSUB)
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

struct FailureRecord {
    uint64_t    seq_id;
    uint64_t    cycle;
    std::string op;
    uint8_t     ctrl;
    uint8_t     f3;
    uint8_t     fmt;
    uint8_t     rm;
    uint8_t     rs2_sub;
    uint64_t    opA_hex;
    uint64_t    opB_hex;
    uint32_t    rs1_int;
    uint32_t    raw_a_lo;
    uint64_t    exp_res;
    uint8_t     exp_flags;
    uint64_t    exp_lat;
    uint64_t    got_res;
    uint8_t     got_flags;
    uint64_t    got_lat;
};

class ACU_Core_Checker {
public:
    std::map<uint64_t, ACU_Core_InTx> pending_in;
    int total_checked = 0;
    int pass_count = 0;
    int fail_count = 0;
    int protocol_fail_count = 0;

    std::map<std::string, int> op_pass_counts;
    std::map<std::string, int> op_fail_counts;
    std::vector<FailureRecord> failures;

    static GoldenResult compute_golden(const ACU_Core_InTx& tx) {
        GoldenResult g{};
        FpUnpacked a = unpack_fp_data_t(tx.opA);
        FpUnpacked b = unpack_fp_data_t(tx.opB);
        uint8_t ctrl = tx.FPUCtrl & 0x1FU;
        uint8_t fmt  = tx.fmt & 1U;
        uint8_t rm   = tx.rm & 7U;
        uint8_t rs2s = tx.rs2_subop & 1U;
        uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? rs2s : fmt;

        uint64_t a_frac53 = a.frac & 0x001FFFFFFFFFFFFFULL;
        uint64_t b_frac53 = b.frac & 0x001FFFFFFFFFFFFFULL;

        bool a_is_zero = (a.is_zero != 0);
        bool b_is_zero = (b.is_zero != 0);
        bool a_is_sub  = (a.is_sub  != 0);
        bool b_is_sub  = (b.is_sub  != 0);
        bool a_is_inf  = (a.is_inf  != 0);
        bool b_is_inf  = (b.is_inf  != 0);
        bool a_is_nan  = (a.is_nan  != 0);
        bool b_is_nan  = (b.is_nan  != 0);
        bool a_is_snan = (a.is_snan != 0);
        bool b_is_snan = (b.is_snan != 0);
        bool both_zero = a_is_zero && b_is_zero;

        uint16_t a_exp_eff = (a_is_sub && (a.exp & 0x7FFU) == 0U) ? (src_fmt ? 1U : 897U) : (a.exp & 0x7FFU);
        uint16_t b_exp_eff = (b_is_sub && (b.exp & 0x7FFU) == 0U) ? (fmt ? 1U : 897U) : (b.exp & 0x7FFU);

        uint64_t mag_a = ((uint64_t)a_exp_eff << 53) | a_frac53;
        uint64_t mag_b = ((uint64_t)b_exp_eff << 53) | b_frac53;
        bool a_mag_lt_b = (mag_a < mag_b);
        bool a_mag_eq_b = (mag_a == mag_b);
        bool a_mag_gt_b = (!a_mag_lt_b && !a_mag_eq_b);

        bool a_eq_b = (!a_is_nan && !b_is_nan) &&
                      (both_zero || (a.sign == b.sign && a_mag_eq_b));
        bool a_lt_b = false;
        if (!a_is_nan && !b_is_nan && !both_zero) {
            if (a.sign != b.sign)       a_lt_b = (a.sign == 1);
            else if (a.sign == 0)       a_lt_b = a_mag_lt_b;
            else                        a_lt_b = a_mag_gt_b;
        }

        uint64_t pack_a = pack_fp_result(a, a.sign, fmt);
        uint64_t pack_b = pack_fp_result(b, b.sign, fmt);

        switch (ctrl) {
            // --- FAST PATH (1c): FSGNJ / FSGNJN / FSGNJX ---
            case CTRL_FSGNJ: {
                uint8_t s = a.sign;
                if (tx.Funct3 == 0)      s = b.sign;
                else if (tx.Funct3 == 1) s = b.sign ^ 1U;
                else if (tx.Funct3 == 2) s = a.sign ^ b.sign;
                g.result = pack_fp_result(a, s, fmt);
                g.fflags = 0;
                g.expected_latency = 1;
                break;
            }
            // --- REGISTERED PATH (2c): FMIN / FMAX ---
            case CTRL_FMINMAX: {
                if (a_is_nan && b_is_nan) {
                    g.result = canonical_qnan(fmt);
                } else if (a_is_nan) {
                    g.result = pack_b;
                } else if (b_is_nan) {
                    g.result = pack_a;
                } else if (both_zero) {
                    uint8_t zs = (tx.Funct3 == 0) ? (a.sign | b.sign) : (a.sign & b.sign);
                    g.result = pack_zero(zs, fmt);
                } else if (tx.Funct3 == 0) {
                    g.result = a_lt_b ? pack_a : pack_b;
                } else {
                    g.result = a_lt_b ? pack_b : pack_a;
                }
                g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                g.expected_latency = 2;
                break;
            }
            // --- FAST PATH (1c): FMV.X.W / FCLASS ---
            case CTRL_FMV_CLASS: {
                if (tx.Funct3 == 0) { // FMV.X.W: sign-extend raw_a_lo bypassing NaN-boxing
                    g.result = (uint64_t)(int64_t)(int32_t)tx.raw_a_lo;
                } else { // FCLASS.S/D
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
            // --- FAST PATH (1c): FMV.W.X ---
            case CTRL_FMV_I2F: {
                g.result = 0xFFFFFFFF00000000ULL | (uint64_t)tx.rs1_int;
                g.fflags = 0;
                g.expected_latency = 1;
                break;
            }
            // --- REGISTERED PATH (2c): FCMP (FLE/FLT/FEQ) ---
            case CTRL_FCMP: {
                g.expected_latency = 2;
                if (a_is_nan || b_is_nan) {
                    g.result = 0;
                    if (tx.Funct3 == 0 || tx.Funct3 == 1) g.fflags = FLAG_NV;
                    else if (tx.Funct3 == 2)              g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                    else                                  g.fflags = 0;
                } else {
                    if (tx.Funct3 == 0)      g.result = (a_lt_b || a_eq_b) ? 1ULL : 0ULL;
                    else if (tx.Funct3 == 1) g.result = a_lt_b ? 1ULL : 0ULL;
                    else if (tx.Funct3 == 2) g.result = a_eq_b ? 1ULL : 0ULL;
                    g.fflags = 0;
                }
                break;
            }
            // --- REGISTERED PATH (4c: IDLE -> SHIFT -> ROUND -> IDLE): FCVT.S/D.W(U) ---
            case CTRL_FCVT_I2F: {
                g.expected_latency = 4;
                uint8_t  i2f_sign = rs2s ? 0U : (uint8_t)((tx.rs1_int >> 31) & 1U);
                uint32_t i2f_abs  = i2f_sign ? (0U - tx.rs1_int) : tx.rs1_int;
                if (i2f_abs == 0U) {
                    g.result = pack_zero(0, fmt);
                    g.fflags = 0;
                } else {
                    uint64_t lzc_in = ((uint64_t)i2f_abs) << 32;
                    uint32_t lzc_cnt = 0;
                    while (((lzc_in >> (63U - lzc_cnt)) & 1ULL) == 0ULL) lzc_cnt++;
                    uint64_t shifted_frac = lzc_in << lzc_cnt;
                    uint16_t exp_in = (uint16_t)(1054U - lzc_cnt);
                    uint64_t frac_in = (shifted_frac >> 11) & 0x001FFFFFFFFFFFFFULL;
                    if (fmt) {
                        g.result = ((uint64_t)i2f_sign << 63) |
                                   ((uint64_t)(exp_in & 0x7FFU) << 52) |
                                   (frac_in & 0x000FFFFFFFFFFFFFULL);
                        g.fflags = 0;
                    } else {
                        RoundOut r = golden_round_unit(0, i2f_sign, rm, exp_in, frac_in, 0, 0, 0);
                        uint8_t exp8 = (uint8_t)((r.exp_out - 896U) & 0xFFU);
                        uint32_t mant23 = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                        g.result = 0xFFFFFFFF00000000ULL |
                                   ((uint64_t)i2f_sign << 31) |
                                   ((uint64_t)exp8 << 23) |
                                   (uint64_t)mant23;
                        g.fflags = r.inexact ? FLAG_NX : 0;
                    }
                }
                break;
            }
            // --- REGISTERED PATH (4c: IDLE -> ALIGN -> ROUND -> IDLE): FCVT.W(U).S/D (Round Before Range Check) ---
            case CTRL_FCVT_F2I: {
                g.expected_latency = 4;
                const uint64_t SAT_SMAX = 0x000000007FFFFFFFULL;
                const uint64_t SAT_SMIN = 0xFFFFFFFF80000000ULL;
                const uint64_t SAT_UMAX = 0xFFFFFFFFFFFFFFFFULL;
                const uint64_t SAT_UMIN = 0x0000000000000000ULL;

                if (a_is_nan) {
                    g.result = rs2s ? SAT_UMAX : SAT_SMAX;
                    g.fflags = FLAG_NV;
                } else if (a_is_inf) {
                    if (rs2s) g.result = a.sign ? SAT_UMIN : SAT_UMAX;
                    else      g.result = a.sign ? SAT_SMIN : SAT_SMAX;
                    g.fflags = FLAG_NV;
                } else if (a_is_zero) {
                    g.result = 0;
                    g.fflags = 0;
                } else {
                    int exp_unbias = (int)a_exp_eff - 1023;
                    if (exp_unbias > 32) {
                        // Magnitude >= 2^33 (out of both signed and unsigned 32-bit range)
                        if (rs2s) g.result = a.sign ? SAT_UMIN : SAT_UMAX;
                        else      g.result = a.sign ? SAT_SMIN : SAT_SMAX;
                        g.fflags = FLAG_NV;
                    } else {
                        // Extract exact integer magnitude (33 bits) + guard + sticky
                        uint64_t int_mag = 0;
                        uint8_t  guard = 0;
                        uint8_t  sticky = 0;
                        if (exp_unbias < -1) {
                            int_mag = 0;
                            guard   = 0;
                            sticky  = (a_frac53 != 0) ? 1U : 0U;
                        } else if (exp_unbias == -1) {
                            int_mag = 0;
                            guard   = (uint8_t)((a_frac53 >> 52) & 1ULL);
                            sticky  = ((a_frac53 & 0x000FFFFFFFFFFFFFULL) != 0ULL) ? 1U : 0U;
                        } else {
                            // 0 <= exp_unbias <= 32
                            // value = a_frac53 * 2^(exp_unbias - 52)
                            int frac_bits = 52 - exp_unbias; // 20..52
                            int_mag = a_frac53 >> frac_bits;
                            guard   = (uint8_t)((a_frac53 >> (frac_bits - 1)) & 1ULL);
                            uint64_t smask = (1ULL << (frac_bits - 1)) - 1ULL;
                            sticky  = ((a_frac53 & smask) != 0ULL) ? 1U : 0U;
                        }

                        uint8_t inexact = (guard | sticky) ? 1U : 0U;
                        uint8_t lsb = (uint8_t)(int_mag & 1ULL);
                        uint8_t inc = 0;
                        switch (rm) {
                            case RM_RNE: inc = guard & (sticky | lsb); break;
                            case RM_RTZ: inc = 0; break;
                            case RM_RDN: inc = (a.sign & 1U) & inexact; break;
                            case RM_RUP: inc = ((a.sign ^ 1U) & 1U) & inexact; break;
                            case RM_RMM: inc = guard; break;
                            default:     inc = guard & (sticky | lsb); break;
                        }
                        uint64_t rounded_mag = int_mag + (uint64_t)inc;
                        int64_t  signed_val  = a.sign ? -(int64_t)rounded_mag : (int64_t)rounded_mag;

                        if (rs2s) { // Unsigned [0, 2^32 - 1]
                            if (signed_val < 0) {
                                g.result = SAT_UMIN;
                                g.fflags = FLAG_NV;
                            } else if (signed_val > 0xFFFFFFFFLL) {
                                g.result = SAT_UMAX;
                                g.fflags = FLAG_NV;
                            } else {
                                g.result = (uint64_t)(int64_t)(int32_t)(uint32_t)signed_val;
                                g.fflags = inexact ? FLAG_NX : 0;
                            }
                        } else { // Signed [-2^31, 2^31 - 1]
                            if (signed_val < -2147483648LL) {
                                g.result = SAT_SMIN;
                                g.fflags = FLAG_NV;
                            } else if (signed_val > 2147483647LL) {
                                g.result = SAT_SMAX;
                                g.fflags = FLAG_NV;
                            } else {
                                g.result = (uint64_t)(int64_t)(int32_t)signed_val;
                                g.fflags = inexact ? FLAG_NX : 0;
                            }
                        }
                    }
                }
                break;
            }
            // --- REGISTERED PATH (2c non-subnormal FCVT.D.S / special FCVT.S.D,
            //     3c subnormal FCVT.D.S / finite FCVT.S.D): FCVT.S.D & FCVT.D.S ---
            case CTRL_FCVT_SD: {
                g.expected_latency = 2;
                if (fmt == 1) { // FCVT.D.S (Single -> Double, exact: 2c non-subnormal, 3c subnormal)
                    if (a_is_nan) {
                        g.result = canonical_qnan(1);
                        g.fflags = a_is_snan ? FLAG_NV : 0;
                    } else if (a_is_inf) {
                        g.result = pack_inf(a.sign, 1);
                        g.fflags = 0;
                    } else if (a_is_zero) {
                        g.result = pack_zero(a.sign, 1);
                        g.fflags = 0;
                    } else if (a_is_sub) {
                        g.expected_latency = 3;
                        uint64_t lzc_in = a_frac53 << 11; // {opA.frac[52:0], 11'b0}
                        uint32_t lzc_cnt = 0;
                        while (((lzc_in >> (63U - lzc_cnt)) & 1ULL) == 0ULL) lzc_cnt++;
                        uint64_t shifted = lzc_in << lzc_cnt;
                        uint16_t d_exp = (uint16_t)(897U - lzc_cnt);
                        uint64_t d_mant = (shifted >> 11) & 0x000FFFFFFFFFFFFFULL;
                        g.result = ((uint64_t)a.sign << 63) | ((uint64_t)d_exp << 52) | d_mant;
                        g.fflags = 0;
                    } else {
                        g.result = pack_fp_result(a, a.sign, 1);
                        g.fflags = 0;
                    }
                } else { // FCVT.S.D (Double -> Single: 2c NaN/Inf/Zero, 3c finite rounded)
                    if (a_is_nan) {
                        g.result = canonical_qnan(0);
                        g.fflags = a_is_snan ? FLAG_NV : 0;
                    } else if (a_is_inf) {
                        g.result = pack_inf(a.sign, 0);
                        g.fflags = 0;
                    } else if (a_is_zero) {
                        g.result = pack_zero(a.sign, 0);
                        g.fflags = 0;
                    } else if (a_exp_eff < 897U) {
                        g.expected_latency = 3;
                        // Single subnormal / underflow path
                        uint32_t shift = 897U - (uint32_t)a_exp_eff;
                        uint64_t frac_in = 0;
                        uint8_t  sticky = 0;
                        if (shift >= 53U) {
                            frac_in = 0;
                            sticky  = (a_frac53 != 0ULL) ? 1U : 0U;
                        } else {
                            frac_in = a_frac53 >> shift;
                            uint64_t lost_mask = (1ULL << shift) - 1ULL;
                            sticky  = ((a_frac53 & lost_mask) != 0ULL) ? 1U : 0U;
                        }
                        RoundOut r = golden_round_unit(0, a.sign, rm, 897U, frac_in, 0, 0, sticky);
                        if ((r.frac_out >> 52) & 1ULL) {
                            // Tininess after rounding: promoted to Single min normal
                            g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)a.sign << 31) | (1ULL << 23);
                            g.fflags = r.inexact ? FLAG_NX : 0;
                        } else {
                            uint32_t mant23 = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                            g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)a.sign << 31) | (uint64_t)mant23;
                            g.fflags = r.inexact ? (FLAG_UF | FLAG_NX) : 0;
                        }
                    } else {
                        g.expected_latency = 3;
                        RoundOut r = golden_round_unit(0, a.sign, rm, a_exp_eff, a_frac53, 0, 0, 0);
                        if (r.exp_out >= 1151U) {
                            g.result = ovf_to_inf(rm, a.sign) ? pack_inf(a.sign, 0) : pack_max_finite(a.sign, 0);
                            g.fflags = FLAG_OF | FLAG_NX;
                        } else {
                            uint8_t  exp8   = (uint8_t)((r.exp_out - 896U) & 0xFFU);
                            uint32_t mant23 = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                            g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)a.sign << 31) |
                                       ((uint64_t)exp8 << 23) | (uint64_t)mant23;
                            g.fflags = r.inexact ? FLAG_NX : 0;
                        }
                    }
                }
                break;
            }
            // --- FADD / FSUB (1c special fast path, 7c / 6-edge normal FSM) ---
            case CTRL_FADD:
            case CTRL_FSUB: {
                uint8_t b_eff_sign = (ctrl == CTRL_FSUB) ? (b.sign ^ 1U) : b.sign;

                if (is_fast_path(ctrl, a, b)) {
                    g.expected_latency = 1;
                    if (a_is_nan || b_is_nan) {
                        g.result = canonical_qnan(fmt);
                        g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                    } else if (a_is_inf && b_is_inf) {
                        if (a.sign != b_eff_sign) {
                            g.result = canonical_qnan(fmt);
                            g.fflags = FLAG_NV;
                        } else {
                            g.result = pack_inf(a.sign, fmt);
                            g.fflags = 0;
                        }
                    } else if (a_is_inf) {
                        g.result = pack_inf(a.sign, fmt);
                        g.fflags = 0;
                    } else {
                        g.result = pack_inf(b_eff_sign, fmt);
                        g.fflags = 0;
                    }
                    break;
                }

                g.expected_latency = 7;

                bool     swap_ab        = a_mag_lt_b;
                uint16_t algn_exp       = swap_ab ? b_exp_eff : a_exp_eff;
                uint16_t small_exp_eff  = swap_ab ? a_exp_eff : b_exp_eff;
                uint8_t  algn_sign      = swap_ab ? b_eff_sign : a.sign;
                uint8_t  algn_zero_sign = (both_zero && (a.sign == b_eff_sign))
                                              ? a.sign
                                              : ((rm == RM_RDN) ? 1U : 0U);
                bool     algn_eff_sub   = (a.sign != b_eff_sign);

                uint64_t algn_frac_big   = (swap_ab ? b_frac53 : a_frac53) << 3;
                uint64_t align_shift_src = (swap_ab ? a_frac53 : b_frac53) << 3;
                uint32_t exp_diff_abs    = (algn_exp >= small_exp_eff)
                                               ? (uint32_t)(algn_exp - small_exp_eff)
                                               : 0U;

                uint64_t algn_frac_small = 0;
                if (exp_diff_abs == 0U) {
                    algn_frac_small = align_shift_src;
                } else if (exp_diff_abs >= 56U) {
                    algn_frac_small = (align_shift_src != 0ULL) ? 1ULL : 0ULL;
                } else {
                    uint64_t shifted    = align_shift_src >> exp_diff_abs;
                    uint64_t lost_mask  = (1ULL << exp_diff_abs) - 1ULL;
                    uint64_t sticky_bit = ((align_shift_src & lost_mask) != 0ULL) ? 1ULL : 0ULL;
                    algn_frac_small     = shifted | sticky_bit;
                }

                uint64_t exec_frac_res = algn_eff_sub
                    ? ((algn_frac_big - algn_frac_small) & 0x01FFFFFFFFFFFFFFULL)
                    : ((algn_frac_big + algn_frac_small) & 0x01FFFFFFFFFFFFFFULL);

                uint64_t lzc_in = exec_frac_res << 7;
                if (lzc_in == 0ULL) {
                    g.result = pack_zero(algn_zero_sign, fmt);
                    g.fflags = 0;
                } else {
                    uint32_t lzc_cnt = 0;
                    while (((lzc_in >> (63U - lzc_cnt)) & 1ULL) == 0ULL) lzc_cnt++;

                    uint32_t exp_above_min  = (uint32_t)algn_exp - (fmt ? 0U : 896U);
                    bool     subnormal_path = (lzc_cnt > exp_above_min);
                    uint32_t norm_shift_amt = subnormal_path ? exp_above_min : lzc_cnt;
                    uint64_t shifted_frac   = lzc_in << norm_shift_amt;

                    uint16_t exp_in12 = subnormal_path
                        ? (fmt ? 1U : 897U)
                        : (uint16_t)(((uint32_t)algn_exp + 1U - lzc_cnt) & 0xFFFU);

                    uint64_t frac_in = (shifted_frac >> 11) & 0x001FFFFFFFFFFFFFULL;
                    uint8_t  guard   = (uint8_t)((shifted_frac >> 10) & 1ULL);
                    uint8_t  round_b = (uint8_t)((shifted_frac >> 9) & 1ULL);
                    uint8_t  sticky  = ((shifted_frac & 0x180ULL) != 0ULL) ? 1U : 0U;

                    RoundOut r = golden_round_unit(fmt, algn_sign, rm, exp_in12, frac_in, guard, round_b, sticky);

                    if (subnormal_path) {
                        if ((r.frac_out >> 52) & 1ULL) {
                            // Tininess after rounding: promoted to min normal (UF=0)
                            if (fmt) g.result = ((uint64_t)algn_sign << 63) | (1ULL << 52);
                            else     g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)algn_sign << 31) | (1ULL << 23);
                            g.fflags = r.inexact ? FLAG_NX : 0;
                        } else {
                            if (fmt) {
                                g.result = ((uint64_t)algn_sign << 63) | (r.frac_out & 0x000FFFFFFFFFFFFFULL);
                            } else {
                                g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)algn_sign << 31) |
                                           ((r.frac_out >> 29) & 0x7FFFFFULL);
                            }
                            g.fflags = r.inexact ? (FLAG_UF | FLAG_NX) : 0;
                        }
                    } else if (r.exp_out >= (fmt ? 2047U : 1151U)) {
                        g.result = ovf_to_inf(rm, algn_sign)
                                       ? pack_inf(algn_sign, fmt)
                                       : pack_max_finite(algn_sign, fmt);
                        g.fflags = FLAG_OF | FLAG_NX;
                    } else {
                        if (fmt) {
                            g.result = ((uint64_t)algn_sign << 63) |
                                       ((uint64_t)(r.exp_out & 0x7FFU) << 52) |
                                       (r.frac_out & 0x000FFFFFFFFFFFFFULL);
                        } else {
                            uint8_t  exp8   = (uint8_t)((r.exp_out - 896U) & 0xFFU);
                            uint32_t mant23 = (uint32_t)((r.frac_out >> 29) & 0x7FFFFFULL);
                            g.result = 0xFFFFFFFF00000000ULL | ((uint64_t)algn_sign << 31) |
                                       ((uint64_t)exp8 << 23) | (uint64_t)mant23;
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

    void write_input(const ACU_Core_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    void on_reset() {
        pending_in.clear();
    }

    std::string write_output(const ACU_Core_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            protocol_fail_count++;
            std::cerr << "[CHECKER-FAIL] Output observed for unknown seq_id=" << out_tx.seq_id << "\n";
            return "FAIL(Unknown SeqID)";
        }

        const ACU_Core_InTx& in_tx = it->second;
        GoldenResult exp = compute_golden(in_tx);
        total_checked++;

        bool res_ok   = (out_tx.result == exp.result);
        bool flags_ok = ((out_tx.fflags & 0x1F) == (exp.fflags & 0x1F));
        bool lat_ok   = (out_tx.latency_cycles == exp.expected_latency);

        std::string op_key = op_mnemonic_8(in_tx.FPUCtrl, in_tx.Funct3, in_tx.fmt, in_tx.rs2_subop, 1);
        while (!op_key.empty() && op_key.back() == ' ') op_key.pop_back();

        std::ostringstream verdict;
        if (res_ok && flags_ok && lat_ok) {
            pass_count++;
            op_pass_counts[op_key]++;
            verdict << "PASS";
        } else {
            fail_count++;
            op_fail_counts[op_key]++;
            verdict << "FAIL [exp=0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << exp.result
                    << " got=0x" << std::setw(16) << out_tx.result
                    << " exp_f=" << flags_to_bin5(exp.fflags)
                    << " got_f=" << flags_to_bin5(out_tx.fflags)
                    << " exp_lat=" << std::dec << std::nouppercase << exp.expected_latency << "c"
                    << " got_lat=" << out_tx.latency_cycles << "c]";

            FpUnpacked a = unpack_fp_data_t(in_tx.opA);
            FpUnpacked b = unpack_fp_data_t(in_tx.opB);
            uint8_t src_fmt = (in_tx.FPUCtrl == CTRL_FCVT_SD) ? in_tx.rs2_subop : in_tx.fmt;
            failures.push_back({
                in_tx.seq_id, out_tx.complete_cycle, op_key,
                in_tx.FPUCtrl, in_tx.Funct3, in_tx.fmt, in_tx.rm, in_tx.rs2_subop,
                fp_to_trace_hex(a, src_fmt), fp_to_trace_hex(b, in_tx.fmt),
                in_tx.rs1_int, in_tx.raw_a_lo,
                exp.result, exp.fflags, exp.expected_latency,
                out_tx.result, out_tx.fflags, out_tx.latency_cycles
            });
            std::cerr << "[CHECKER-FAIL] SEQ#" << in_tx.seq_id << " (" << op_key
                      << " rm=" << rm_name_3(in_tx.rm)
                      << " ctrl=0x" << std::hex << int(in_tx.FPUCtrl)
                      << " f3=" << int(in_tx.Funct3) << std::dec << "): "
                      << verdict.str() << "\n";
        }

        pending_in.erase(it);
        return verdict.str();
    }
};

// ============================================================================
// 2. DRIVER: Assigns seq_id & Drives DUT Input Pins Per Protocol
// ============================================================================
class ACU_Core_Driver {
public:
    VACU_Core_dv* dut;
    uint64_t next_seq_id = 1;
    bool tx_in_flight = false;
    ACU_Core_InTx current_tx;

    explicit ACU_Core_Driver(VACU_Core_dv* d) : dut(d) {}

    void drive_reset() {
        dut->reset     = 1;
        dut->start     = 0;
        dut->fmt       = 0;
        dut->opA[0]    = 0; dut->opA[1] = 0; dut->opA[2] = 0;
        dut->opB[0]    = 0; dut->opB[1] = 0; dut->opB[2] = 0;
        dut->raw_a_lo  = 0;
        dut->rs1_int   = 0;
        dut->FPUCtrl   = 0;
        dut->Funct3    = 0;
        dut->rm        = 0;
        dut->rs2_subop = 0;
        tx_in_flight   = false;
        current_tx     = ACU_Core_InTx{};
    }

    bool drive_cycle(ACU_Core_Generator& gen, uint64_t cycle_num) {
        dut->reset = 0;

        if (!tx_in_flight) {
            if (!gen.has_next()) {
                dut->start     = 0;
                dut->fmt       = 0;
                dut->opA[0]    = 0; dut->opA[1] = 0; dut->opA[2] = 0;
                dut->opB[0]    = 0; dut->opB[1] = 0; dut->opB[2] = 0;
                dut->raw_a_lo  = 0;
                dut->rs1_int   = 0;
                dut->FPUCtrl   = 0;
                dut->Funct3    = 0;
                dut->rm        = 0;
                dut->rs2_subop = 0;
                current_tx     = ACU_Core_InTx{};
                return false;
            }
            current_tx = gen.next();
            current_tx.start_cycle = cycle_num;
            if (current_tx.start) {
                current_tx.seq_id = next_seq_id++;
                tx_in_flight = true;
            } else {
                current_tx.seq_id = 0;
                tx_in_flight = false;
            }

            dut->start     = current_tx.start;
            dut->fmt       = current_tx.fmt;
            dut->opA[0]    = current_tx.opA[0];
            dut->opA[1]    = current_tx.opA[1];
            dut->opA[2]    = current_tx.opA[2];
            dut->opB[0]    = current_tx.opB[0];
            dut->opB[1]    = current_tx.opB[1];
            dut->opB[2]    = current_tx.opB[2];
            dut->raw_a_lo  = current_tx.raw_a_lo;
            dut->rs1_int   = current_tx.rs1_int;
            dut->FPUCtrl   = current_tx.FPUCtrl;
            dut->Funct3    = current_tx.Funct3;
            dut->rm        = current_tx.rm;
            dut->rs2_subop = current_tx.rs2_subop;
        } else {
            // In-flight multi-cycle op: deassert 1-cycle start pulse, hold all operands/controls stable
            dut->start     = 0;
            dut->fmt       = current_tx.fmt;
            dut->opA[0]    = current_tx.opA[0];
            dut->opA[1]    = current_tx.opA[1];
            dut->opA[2]    = current_tx.opA[2];
            dut->opB[0]    = current_tx.opB[0];
            dut->opB[1]    = current_tx.opB[1];
            dut->opB[2]    = current_tx.opB[2];
            dut->raw_a_lo  = current_tx.raw_a_lo;
            dut->rs1_int   = current_tx.rs1_int;
            dut->FPUCtrl   = current_tx.FPUCtrl;
            dut->Funct3    = current_tx.Funct3;
            dut->rm        = current_tx.rm;
            dut->rs2_subop = current_tx.rs2_subop;
        }
        return true;
    }

    void on_cycle_end() {
        if (tx_in_flight && dut->done) {
            tx_in_flight = false;
        }
    }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Observes ONLY const VACU_Core_dv* dut pins)
// ============================================================================
class ACU_Core_InMonitor {
public:
    const VACU_Core_dv* dut;
    uint64_t mon_seq_id = 0;
    bool in_flight = false;
    bool new_launch_this_cycle = false;
    ACU_Core_InTx latched_tx;

    explicit ACU_Core_InMonitor(const VACU_Core_dv* d) : dut(d) {}

    ACU_Core_InTx sample(uint64_t cycle_num, ACU_Core_Checker& checker) {
        new_launch_this_cycle = false;

        ACU_Core_InTx s;
        s.start     = dut->start;
        s.fmt       = dut->fmt;
        s.opA[0]    = dut->opA[0]; s.opA[1] = dut->opA[1]; s.opA[2] = dut->opA[2];
        s.opB[0]    = dut->opB[0]; s.opB[1] = dut->opB[1]; s.opB[2] = dut->opB[2];
        s.raw_a_lo  = dut->raw_a_lo;
        s.rs1_int   = dut->rs1_int;
        s.FPUCtrl   = dut->FPUCtrl;
        s.Funct3    = dut->Funct3;
        s.rm        = dut->rm;
        s.rs2_subop = dut->rs2_subop;

        if (dut->reset) {
            if (in_flight) {
                checker.on_reset();
            }
            in_flight = false;
            s.seq_id = 0;
            s.start_cycle = cycle_num;
            return s;
        }

        if (!in_flight) {
            if (s.start) {
                mon_seq_id++;
                in_flight = true;
                new_launch_this_cycle = true;
                s.seq_id = mon_seq_id;
                s.start_cycle = cycle_num;
                latched_tx = s;
                checker.write_input(s);
            } else {
                s.seq_id = 0;
                s.start_cycle = cycle_num;
            }
        } else {
            s.seq_id = latched_tx.seq_id;
            s.start_cycle = latched_tx.start_cycle;

            if (s.fmt != latched_tx.fmt ||
                !vlwide3_eq(s.opA, latched_tx.opA) ||
                !vlwide3_eq(s.opB, latched_tx.opB) ||
                s.raw_a_lo != latched_tx.raw_a_lo ||
                s.rs1_int != latched_tx.rs1_int ||
                s.FPUCtrl != latched_tx.FPUCtrl ||
                s.Funct3 != latched_tx.Funct3 ||
                s.rm != latched_tx.rm ||
                s.rs2_subop != latched_tx.rs2_subop) {
                checker.fail_count++;
                checker.protocol_fail_count++;
                std::cerr << "[INMON-PROTOCOL-FAIL] Cycle " << cycle_num
                          << ": Input pins changed while SEQ#" << s.seq_id << " was in flight!\n";
            }
        }
        return s;
    }

    void on_cycle_end() {
        if (!dut->reset && in_flight && dut->done) {
            in_flight = false;
        }
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Observes ONLY const VACU_Core_dv* dut pins)
// ============================================================================
class ACU_Core_OutMonitor {
public:
    const VACU_Core_dv* dut;
    explicit ACU_Core_OutMonitor(const VACU_Core_dv* d) : dut(d) {}

    ACU_Core_OutTx sample(const ACU_Core_InTx& in_s, uint64_t cycle_num,
                          ACU_Core_Checker& checker, std::string& out_verdict) {
        ACU_Core_OutTx out;
        out.seq_id         = in_s.seq_id;
        out.complete_cycle = cycle_num;
        out.latency_cycles = (in_s.seq_id > 0) ? (cycle_num - in_s.start_cycle + 1) : 0;
        out.result         = dut->result;
        out.fflags         = dut->fflags & 0x1FU;
        out.done           = dut->done & 1U;

        out_verdict.clear();
        if (!dut->reset) {
            if (in_s.seq_id > 0 && out.done) {
                out_verdict = checker.write_output(out);
            } else if (in_s.seq_id == 0 && out.done) {
                checker.fail_count++;
                checker.protocol_fail_count++;
                out_verdict = "FAIL(Spurious done while IDLE)";
                std::cerr << "[OUTMON-PROTOCOL-FAIL] Cycle " << cycle_num
                          << ": Spurious done=1 while IDLE!\n";
            }
        } else {
            if (out.done != 0 || out.fflags != 0 || out.result != 0) {
                checker.fail_count++;
                checker.protocol_fail_count++;
                out_verdict = "FAIL(Non-zero output during reset)";
            }
        }
        return out;
    }
};

// ============================================================================
// Cycle-Collapsed Aligned Trace Logger -> verif/Execute/ACU_Core/ACU_Core.trace
// ============================================================================
class TraceLogger {
public:
    std::ofstream ofs;

    struct PendingRun {
        bool active = false;
        uint64_t start_cycle = 0;
        uint64_t end_cycle = 0;
        std::string key;
        std::string cols;
        std::string base_event;
    } pending;

    static std::string fmt_cycle(uint64_t s, uint64_t e) {
        std::string txt = (s == e) ? std::to_string(s) : (std::to_string(s) + ".." + std::to_string(e));
        std::ostringstream oss;
        oss << std::setw(9) << std::setfill(' ') << txt;
        return oss.str();
    }

    static std::string fmt_hex64(uint64_t v) {
        std::ostringstream oss;
        oss << "0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << v;
        return oss.str();
    }

    static std::string fmt_u32_tag(const char* tag, uint32_t v) {
        std::ostringstream oss;
        oss << "  " << tag << "=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << v << "  ";
        return oss.str();
    }

    void flush_pending() {
        if (!pending.active || !ofs.is_open()) return;
        uint64_t count = pending.end_cycle - pending.start_cycle + 1;
        ofs << " " << fmt_cycle(pending.start_cycle, pending.end_cycle) << " |"
            << pending.cols << " " << pending.base_event;
        if (count > 1) {
            ofs << " (" << count << "c)";
        }
        ofs << "\n";
        pending.active = false;
    }

    bool open(const std::string& path, uint32_t seed) {
        ofs.open(path, std::ios::out | std::ios::trunc);
        if (!ofs.is_open()) return false;

        ofs << "========================================================================================================================================================\n";
        ofs << " ACU_Core CYCLE-COLLAPSED I/O & SEQUENCE TRACE LOG (Black-Box DV) | Test Seed: 0x"
            << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "========================================================================================================================================================\n";
        ofs << "   Cycle   |  SeqID   | Fmt |  RM |    Op    |    opA / raw_lo    |     opB / rs1      ||   result (Hex64)   | Flags | Event & Verdict\n";
        ofs << "-----------+----------+-----+-----+----------+--------------------+--------------------++--------------------+-------+--------------------------------\n";
        return true;
    }

    void log_cycle(uint64_t cycle, bool rst, bool new_launch,
                   const ACU_Core_InTx& in_s, const ACU_Core_OutTx& out_s,
                   const std::string& verdict) {
        if (!ofs.is_open()) return;

        std::ostringstream seq_str;
        if (rst) {
            seq_str << "  RESET   ";
        } else if (in_s.seq_id == 0) {
            seq_str << "   IDLE   ";
        } else {
            seq_str << " SEQ#" << std::setw(4) << std::setfill('0') << in_s.seq_id << " ";
        }

        uint8_t active = (!rst && in_s.seq_id > 0) ? 1 : 0;
        const char* mnem = op_mnemonic_8(in_s.FPUCtrl, in_s.Funct3, in_s.fmt, in_s.rs2_subop, active);
        const char* fmt_col = active ? (in_s.fmt ? "  D  " : "  S  ") : "  -  ";
        std::string rm_col  = active ? (std::string(" ") + rm_name_3(in_s.rm) + " ") : "  -  ";

        uint8_t ctrl = in_s.FPUCtrl & 0x1FU;
        bool is_fmv_xw = active && (ctrl == CTRL_FMV_CLASS && in_s.Funct3 == 0);
        bool uses_opA  = active && !is_fmv_xw && (ctrl != CTRL_FMV_I2F && ctrl != CTRL_FCVT_I2F);
        bool uses_opB  = active && (ctrl == CTRL_FADD || ctrl == CTRL_FSUB ||
                                    ctrl == CTRL_FSGNJ || ctrl == CTRL_FMINMAX || ctrl == CTRL_FCMP);
        bool uses_rs1  = active && (ctrl == CTRL_FMV_I2F || ctrl == CTRL_FCVT_I2F);
        uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? in_s.rs2_subop : in_s.fmt;

        const std::string dash18 = "        -         ";
        std::string col_a = is_fmv_xw ? fmt_u32_tag("raw", in_s.raw_a_lo)
                          : (uses_opA ? fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_s.opA), src_fmt)) : dash18);
        std::string col_b = uses_opB ? fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_s.opB), in_s.fmt))
                          : (uses_rs1 ? fmt_u32_tag("rs1", in_s.rs1_int) : dash18);
        std::string col_r = (!rst && active && out_s.done) ? fmt_hex64(out_s.result) : dash18;
        std::string col_f = (!rst && active && out_s.done) ? flags_to_bin5(out_s.fflags) : "  -  ";

        std::ostringstream cols_ss;
        cols_ss << seq_str.str() << "|" << fmt_col << "|" << rm_col << "| " << mnem << " | "
                << col_a << " | " << col_b << " || " << col_r << " | " << col_f << " |";
        std::string cols = cols_ss.str();

        bool is_fail = (!verdict.empty() && verdict.rfind("PASS", 0) != 0);
        bool collapsible = false;
        std::string collapse_key;
        std::string event_str;

        if (rst && !is_fail) {
            collapsible = true;
            collapse_key = "RESET";
            event_str = "DUT Reset asserted";
        } else if (in_s.seq_id == 0 && !is_fail) {
            collapsible = true;
            collapse_key = "IDLE";
            event_str = "Idle bubble";
        } else if (!rst && !out_s.done && !new_launch && !is_fail) {
            collapsible = true;
            collapse_key = "STALL#" + std::to_string(in_s.seq_id);
            event_str = "STALLED (in-flight FSM)";
        } else {
            if (rst) {
                event_str = "DUT Reset asserted -> " + verdict;
            } else if (in_s.seq_id == 0) {
                event_str = "Idle bubble -> " + verdict;
            } else if (out_s.done) {
                if (new_launch) {
                    event_str = verdict + " (1c)";
                } else {
                    event_str = "COMPLETE (" + std::to_string(out_s.latency_cycles) + "c) -> " + verdict;
                }
            } else {
                if (ctrl == CTRL_FCVT_SD) {
                    FpUnpacked a_tmp = unpack_fp_data_t(in_s.opA);
                    if (in_s.fmt == 1) {
                        event_str = a_tmp.is_sub ? "LAUNCH (IDLE -> SHIFT)" : "LAUNCH (2c reg)";
                    } else {
                        bool is_2c_cvt = (a_tmp.is_nan || a_tmp.is_inf || a_tmp.is_zero);
                        event_str = is_2c_cvt ? "LAUNCH (2c reg)" : "LAUNCH (IDLE -> ROUND)";
                    }
                } else if (ctrl == CTRL_FMINMAX || ctrl == CTRL_FCMP) {
                    event_str = "LAUNCH (2c reg)";
                } else if (ctrl == CTRL_FCVT_I2F) {
                    event_str = "LAUNCH (IDLE -> SHIFT)";
                } else if (ctrl == CTRL_FCVT_F2I) {
                    event_str = "LAUNCH (IDLE -> ALIGN)";
                } else {
                    event_str = "LAUNCH (IDLE -> ALIGN)";
                }
            }
        }

        if (collapsible) {
            if (pending.active && pending.key == collapse_key && pending.end_cycle + 1 == cycle) {
                pending.end_cycle = cycle;
                return;
            }
            flush_pending();
            pending.active = true;
            pending.start_cycle = cycle;
            pending.end_cycle = cycle;
            pending.key = collapse_key;
            pending.cols = cols;
            pending.base_event = event_str;
            return;
        }

        flush_pending();
        ofs << " " << fmt_cycle(cycle, cycle) << " |" << cols << " " << event_str << "\n";
    }

    void log_footer(const ACU_Core_Checker& chk, uint64_t total_cycles, uint32_t seed) {
        if (!ofs.is_open()) return;
        flush_pending();
        ofs << "========================================================================================================================================================\n";
        ofs << " TRACE SUMMARY: Seed=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase
            << " | Total Cycles=" << total_cycles
            << " | Sequences Verified=" << chk.total_checked
            << " | Passed=" << chk.pass_count
            << " | Failed=" << chk.fail_count
            << " | Protocol Fails=" << chk.protocol_fail_count << "\n";
        ofs << "========================================================================================================================================================\n";
        ofs.flush();
    }
};

// ============================================================================
// Main Simulation Entry Point
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    uint32_t seed = 0;
    bool seed_provided = false;
    bool vcd_trace = false;
    std::string trace_file_path = "../ACU_Core.trace";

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

    VACU_Core_dv* dut = new VACU_Core_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("ACU_Core_waveform.vcd");
    }

    ACU_Core_Generator  generator;
    ACU_Core_Driver     driver(dut);
    ACU_Core_InMonitor  in_mon(dut);
    ACU_Core_OutMonitor out_mon(dut);
    ACU_Core_Checker    checker;
    TraceLogger         trace_log;

    if (!trace_log.open(trace_file_path, seed)) {
        std::cerr << "[ERROR] Could not open trace output file: " << trace_file_path << "\n";
        return 1;
    }

    generator.generate(seed);

    uint64_t sim_time = 0;
    uint64_t cycle = 0;

    auto posedge_clk = [&]() {
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
    };

    // 1. Reset sequence (3 cycles)
    for (int r = 0; r < 3; ++r) {
        driver.drive_reset();
        dut->eval();
        std::string verdict;
        ACU_Core_InTx  in_s  = in_mon.sample(cycle, checker);
        ACU_Core_OutTx out_s = out_mon.sample(in_s, cycle, checker, verdict);
        trace_log.log_cycle(cycle, true, false, in_s, out_s, verdict);
        in_mon.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    // 2. Main stimulus & passive monitoring loop
    const uint64_t max_cycles = 50000;
    uint64_t in_flight_watch = 0;
    while ((generator.has_next() || driver.tx_in_flight) && cycle < max_cycles) {
        driver.drive_cycle(generator, cycle);
        dut->eval();

        std::string verdict;
        ACU_Core_InTx  in_s  = in_mon.sample(cycle, checker);
        ACU_Core_OutTx out_s = out_mon.sample(in_s, cycle, checker, verdict);

        trace_log.log_cycle(cycle, false, in_mon.new_launch_this_cycle, in_s, out_s, verdict);

        if (driver.tx_in_flight && !out_s.done) {
            in_flight_watch++;
            if (in_flight_watch > 20) {
                std::cerr << "[TIMEOUT-WATCH] SEQ#" << in_s.seq_id
                          << " stuck in-flight > 20 cycles at cycle " << cycle << "!\n";
                checker.fail_count++;
                break;
            }
        } else {
            in_flight_watch = 0;
        }

        in_mon.on_cycle_end();
        driver.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    // 3. Trailing idle cycle to verify clean return to IDLE (done == 0)
    if (cycle < max_cycles) {
        driver.drive_cycle(generator, cycle);
        dut->eval();
        std::string verdict;
        ACU_Core_InTx  in_s  = in_mon.sample(cycle, checker);
        ACU_Core_OutTx out_s = out_mon.sample(in_s, cycle, checker, verdict);
        trace_log.log_cycle(cycle, false, in_mon.new_launch_this_cycle, in_s, out_s, verdict);
        in_mon.on_cycle_end();
        driver.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    // 4. Mid-flight asynchronous reset recovery test
    {
        ACU_Core_Generator reset_gen;
        reset_gen.push_tx("RESET_ABORT", "Mid-flight aborted FADD.D", CTRL_FADD, 0,
                          fp_from_double(1.5), fp_from_double(2.5), 0, 1, RM_RNE);
        driver.drive_cycle(reset_gen, cycle);
        dut->eval();
        std::string verdict;
        ACU_Core_InTx  in_s  = in_mon.sample(cycle, checker);
        ACU_Core_OutTx out_s = out_mon.sample(in_s, cycle, checker, verdict);
        trace_log.log_cycle(cycle, false, in_mon.new_launch_this_cycle, in_s, out_s, verdict);
        in_mon.on_cycle_end();
        driver.on_cycle_end();
        posedge_clk();
        cycle++;

        for (int r = 0; r < 2; ++r) {
            driver.drive_reset();
            dut->eval();
            verdict.clear();
            in_s  = in_mon.sample(cycle, checker);
            out_s = out_mon.sample(in_s, cycle, checker, verdict);
            trace_log.log_cycle(cycle, true, false, in_s, out_s, verdict);
            in_mon.on_cycle_end();
            posedge_clk();
            cycle++;
        }

        reset_gen.push_tx("POST_RESET", "Post-reset FADD.S", CTRL_FADD, 0,
                          fp_from_float(10.5f), fp_from_float(2.25f), 0, 0, RM_RNE);
        reset_gen.push_tx("POST_RESET", "Post-reset FCLASS.D -Inf", CTRL_FMV_CLASS, 1,
                          fp_from_ieee64(0xFFF0000000000000ULL), fp_from_double(0.0), 0, 1, RM_RNE);
        while ((reset_gen.has_next() || driver.tx_in_flight) && cycle < max_cycles) {
            driver.drive_cycle(reset_gen, cycle);
            dut->eval();
            verdict.clear();
            in_s  = in_mon.sample(cycle, checker);
            out_s = out_mon.sample(in_s, cycle, checker, verdict);
            trace_log.log_cycle(cycle, false, in_mon.new_launch_this_cycle, in_s, out_s, verdict);
            in_mon.on_cycle_end();
            driver.on_cycle_end();
            posedge_clk();
            cycle++;
        }
    }

    if (cycle >= max_cycles) {
        std::cerr << "[TIMEOUT] Simulation hit max_cycles=" << max_cycles << "!\n";
        checker.fail_count++;
    }
    if (!checker.pending_in.empty()) {
        std::cerr << "[CHECKER-FAIL] " << checker.pending_in.size()
                  << " pending transaction(s) never completed!\n";
        checker.fail_count += (int)checker.pending_in.size();
    }

    trace_log.log_footer(checker, cycle, seed);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " ACU_Core Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed               : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Total Simulation Cycles : " << cycle << "\n";
    std::cout << " Sequences Verified      : " << checker.total_checked << "\n";
    std::cout << " Passed                  : " << checker.pass_count << "\n";
    std::cout << " Failed                  : " << checker.fail_count << "\n";
    std::cout << " Protocol Failures       : " << checker.protocol_fail_count << "\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Per-Operation Spec Coverage:\n" << std::setfill(' ');
    for (const auto& kv : checker.op_pass_counts) {
        int fc = checker.op_fail_counts[kv.first];
        std::cout << "   " << std::left << std::setw(10) << kv.first << std::right
                  << ": " << std::setw(3) << kv.second << " PASS, "
                  << std::setw(3) << fc << " FAIL\n";
    }
    for (const auto& kv : checker.op_fail_counts) {
        if (checker.op_pass_counts.find(kv.first) == checker.op_pass_counts.end() && kv.second > 0) {
            std::cout << "   " << std::left << std::setw(10) << kv.first << std::right
                      << ":   0 PASS, " << std::setw(3) << kv.second << " FAIL\n";
        }
    }
    if (!checker.failures.empty()) {
        std::cout << "--------------------------------------------------------\n";
        std::cout << " First " << std::min<size_t>(20, checker.failures.size()) << " Spec Mismatches:\n";
        for (size_t i = 0; i < std::min<size_t>(20, checker.failures.size()); ++i) {
            const auto& f = checker.failures[i];
            std::cout << "   SEQ#" << f.seq_id << " (cyc " << f.cycle << ") " << f.op
                      << " rm=" << rm_name_3(f.rm)
                      << " A=0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << f.opA_hex
                      << " B=0x" << std::setw(16) << f.opB_hex
                      << " rs1=0x" << std::setw(8) << f.rs1_int
                      << " raw=0x" << std::setw(8) << f.raw_a_lo
                      << " | exp=0x" << std::setw(16) << f.exp_res << "(" << flags_to_bin5(f.exp_flags) << "," << std::dec << f.exp_lat << "c)"
                      << " got=0x" << std::hex << std::setw(16) << f.got_res << "(" << flags_to_bin5(f.got_flags) << "," << std::dec << f.got_lat << "c)\n";
        }
    }
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Trace File              : verif/Execute/ACU_Core/ACU_Core.trace\n";
    std::cout << "========================================================\n";

    return (checker.fail_count == 0 && checker.total_checked > 0) ? 0 : 1;
}
