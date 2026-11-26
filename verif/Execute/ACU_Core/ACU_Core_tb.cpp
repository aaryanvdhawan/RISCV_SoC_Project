// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: ACU_Core (Execute)
// Location: verif/Execute/ACU_Core/ACU_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/ACU_Core.json
//   - docs/rtl_docs_db/Execute/LZC_64.json
//   - docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json
//   - docs/rtl_docs_db/Execute/FPU.json
//   - docs/RTL_Documentation.pdf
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

#include <cfenv>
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

#pragma STDC FENV_ACCESS ON

// ============================================================================
// Documented ACU_Core Control & Flag Encodings (docs/rtl_docs_db/Execute/ACU_Core.json)
// ============================================================================
enum ACU_FPUCtrl : uint8_t {
    CTRL_FADD      = 0b00000, // 0x00
    CTRL_FSUB      = 0b00001, // 0x01
    CTRL_FSGNJ     = 0b00100, // 0x04 (Funct3: 000=FSGNJ, 001=FSGNJN, 010=FSGNJX)
    CTRL_FMINMAX   = 0b00101, // 0x05 (Funct3: 000=FMIN, 001=FMAX)
    CTRL_FCMP      = 0b10100, // 0x14 (Funct3: 000=FLE, 001=FLT, 010=FEQ)
    CTRL_FCVT_F2I  = 0b11000, // 0x18
    CTRL_FCVT_I2F  = 0b11010, // 0x1A
    CTRL_FMV_CLASS = 0b11100, // 0x1C (Funct3: 000=FMV.X.W, 001=FCLASS)
    CTRL_FMV_I2F   = 0b11110  // 0x1E (FMV.W.X)
};

// Documented 5-bit fflags vector: {NV[4], DZ[3], OF[2], UF[1], NX[0]}
static constexpr uint8_t FLAG_NV = 0x10;
static constexpr uint8_t FLAG_DZ = 0x08;
static constexpr uint8_t FLAG_OF = 0x04;
static constexpr uint8_t FLAG_UF = 0x02;
static constexpr uint8_t FLAG_NX = 0x01;

static constexpr uint64_t CANONICAL_QNAN64 = 0x7FF8000000000000ULL;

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
    uint16_t exp     = 0; // 11 bits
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

static FpUnpacked fp_from_ieee64(uint64_t bits) {
    FpUnpacked fp;
    fp.sign = (uint8_t)((bits >> 63) & 1ULL);
    fp.exp  = (uint16_t)((bits >> 52) & 0x7FFULL);
    uint64_t mant = bits & 0x000FFFFFFFFFFFFFULL;
    fp.is_zero = (fp.exp == 0 && mant == 0) ? 1 : 0;
    fp.is_sub  = (fp.exp == 0 && mant != 0) ? 1 : 0;
    fp.is_inf  = (fp.exp == 0x7FF && mant == 0) ? 1 : 0;
    fp.is_nan  = (fp.exp == 0x7FF && mant != 0) ? 1 : 0;
    fp.is_snan = (fp.is_nan && (((mant >> 51) & 1ULL) == 0)) ? 1 : 0;
    if (fp.exp != 0 && fp.exp != 0x7FF) {
        fp.frac = (1ULL << 52) | mant;
    } else {
        fp.frac = mant;
    }
    return fp;
}

static FpUnpacked fp_from_double(double d) {
    uint64_t bits = 0;
    std::memcpy(&bits, &d, sizeof(bits));
    return fp_from_ieee64(bits);
}

static uint64_t fp_to_ieee64(const FpUnpacked& fp) {
    uint16_t exp_pack = fp.is_sub ? 0U : (fp.exp & 0x7FFU);
    return ((uint64_t)(fp.sign & 1U) << 63) |
           ((uint64_t)exp_pack << 52) |
           (fp.frac & 0x000FFFFFFFFFFFFFULL);
}

static bool vlwide3_eq(const VlWide<3>& a, const VlWide<3>& b) {
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

// Combinational 1-cycle fast-path classification (ACU_Core.json):
//   FSGNJ*, FMIN/FMAX, FEQ/FLT/FLE, FMV.X.W/FCLASS, FMV.W.X,
//   and FADD/FSUB NaN/Inf special cases (addsub_early_done).
static bool is_fast_path(uint8_t ctrl, const FpUnpacked& a, const FpUnpacked& b) {
    uint8_t c = ctrl & 0x1FU;
    if (c == CTRL_FSGNJ || c == CTRL_FMINMAX || c == CTRL_FCMP ||
        c == CTRL_FMV_CLASS || c == CTRL_FMV_I2F) {
        return true;
    }
    if (c == CTRL_FADD || c == CTRL_FSUB) {
        return (a.is_nan != 0) || (b.is_nan != 0) ||
               (a.is_inf != 0) || (b.is_inf != 0);
    }
    return false;
}

// Fixed 7-character mnemonic for trace alignment
static const char* op_mnemonic_7(uint8_t ctrl, uint8_t f3, uint8_t active) {
    if (!active) return "IDLE   ";
    switch (ctrl & 0x1F) {
        case CTRL_FADD:     return "FADD   ";
        case CTRL_FSUB:     return "FSUB   ";
        case CTRL_FSGNJ:
            if (f3 == 0) return "FSGNJ  ";
            if (f3 == 1) return "FSGNJN ";
            if (f3 == 2) return "FSGNJX ";
            return "FSGNJ? ";
        case CTRL_FMINMAX:
            if (f3 == 0) return "FMIN   ";
            if (f3 == 1) return "FMAX   ";
            return "FMINM? ";
        case CTRL_FCMP:
            if (f3 == 0) return "FLE    ";
            if (f3 == 1) return "FLT    ";
            if (f3 == 2) return "FEQ    ";
            return "FCMP?  ";
        case CTRL_FCVT_F2I: return "FCVT.FI";
        case CTRL_FCVT_I2F: return "FCVT.IF";
        case CTRL_FMV_CLASS:
            if (f3 == 0) return "FMV.XW ";
            if (f3 == 1) return "FCLASS ";
            return "FMVCL? ";
        case CTRL_FMV_I2F:  return "FMV.WX ";
        default:            return "UNKN   ";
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
        const FpUnpacked fp_p0     = fp_from_ieee64(0x0000000000000000ULL); // +0.0
        const FpUnpacked fp_n0     = fp_from_ieee64(0x8000000000000000ULL); // -0.0
        const FpUnpacked fp_p1     = fp_from_double(1.0);
        const FpUnpacked fp_n1     = fp_from_double(-1.0);
        const FpUnpacked fp_p2     = fp_from_double(2.0);
        const FpUnpacked fp_p1_5   = fp_from_double(1.5);
        const FpUnpacked fp_n1_5   = fp_from_double(-1.5);
        const FpUnpacked fp_p3_25  = fp_from_double(3.25);
        const FpUnpacked fp_n7_5   = fp_from_double(-7.5);
        const FpUnpacked fp_pinf   = fp_from_ieee64(0x7FF0000000000000ULL); // +Inf
        const FpUnpacked fp_ninf   = fp_from_ieee64(0xFFF0000000000000ULL); // -Inf
        const FpUnpacked fp_qnan   = fp_from_ieee64(0x7FF8000000000000ULL); // canonical qNaN
        const FpUnpacked fp_qnan2  = fp_from_ieee64(0xFFF8000000000001ULL); // -qNaN w/ payload
        const FpUnpacked fp_snan   = fp_from_ieee64(0x7FF0000000000001ULL); // +sNaN
        const FpUnpacked fp_snan2  = fp_from_ieee64(0xFFF0000000001234ULL); // -sNaN
        const FpUnpacked fp_psub   = fp_from_ieee64(0x0000000000000001ULL); // +min subnormal (raw exp=0)
        const FpUnpacked fp_nsub   = fp_from_ieee64(0x8008000000000000ULL); // -subnormal (raw exp=0)
        FpUnpacked fp_psub_exp1    = fp_psub;
        fp_psub_exp1.exp           = 1;                                     // +min subnormal (fp_pkg::unpack_fp exp=1)
        const FpUnpacked fp_pmax   = fp_from_ieee64(0x7FEFFFFFFFFFFFFFULL); // +DBL_MAX
        const FpUnpacked fp_nmax   = fp_from_ieee64(0xFFEFFFFFFFFFFFFFULL); // -DBL_MAX
        const FpUnpacked fp_pmin_n = fp_from_ieee64(0x0010000000000000ULL); // +min normal (2^-1022)
        const FpUnpacked fp_nmin_n = fp_from_ieee64(0x8010000000000000ULL); // -min normal

        // ====================================================================
        // 1. Fast Path (1c): FSGNJ / FSGNJN / FSGNJX (All sign pairs & specials)
        // ====================================================================
        for (uint8_t f3 = 0; f3 <= 2; ++f3) {
            push_tx("FSGNJ", "FSGNJ* (+,+)", CTRL_FSGNJ, f3, fp_p3_25, fp_p2);
            push_tx("FSGNJ", "FSGNJ* (+,-)", CTRL_FSGNJ, f3, fp_p3_25, fp_n7_5);
            push_tx("FSGNJ", "FSGNJ* (-,+)", CTRL_FSGNJ, f3, fp_n7_5,  fp_p2);
            push_tx("FSGNJ", "FSGNJ* (-,-)", CTRL_FSGNJ, f3, fp_n7_5,  fp_n1_5);
            push_tx("FSGNJ", "FSGNJ* (+0,-0)", CTRL_FSGNJ, f3, fp_p0, fp_n0);
            push_tx("FSGNJ", "FSGNJ* (qNaN,-Inf)", CTRL_FSGNJ, f3, fp_qnan, fp_ninf);
            push_tx("FSGNJ", "FSGNJ* (+sub_exp1,-1.0)", CTRL_FSGNJ, f3, fp_psub_exp1, fp_n1);
        }

        // ====================================================================
        // 2. Fast Path (1c): FMIN / FMAX (with signed-zero ordering & sNaN NV)
        // ====================================================================
        for (uint8_t f3 = 0; f3 <= 1; ++f3) {
            const std::string op = (f3 == 0) ? "FMIN" : "FMAX";
            push_tx("FMINMAX", op + " (1.5, 3.25)",     CTRL_FMINMAX, f3, fp_p1_5, fp_p3_25);
            push_tx("FMINMAX", op + " (3.25, 1.5)",     CTRL_FMINMAX, f3, fp_p3_25, fp_p1_5);
            push_tx("FMINMAX", op + " (-1.5, -7.5)",    CTRL_FMINMAX, f3, fp_n1_5, fp_n7_5);
            push_tx("FMINMAX", op + " (-7.5, -1.5)",    CTRL_FMINMAX, f3, fp_n7_5, fp_n1_5);
            push_tx("FMINMAX", op + " (-1.5, +1.5)",    CTRL_FMINMAX, f3, fp_n1_5, fp_p1_5);
            push_tx("FMINMAX", op + " (+1.5, -1.5)",    CTRL_FMINMAX, f3, fp_p1_5, fp_n1_5);
            push_tx("FMINMAX", op + " (+1.5, +1.5)",    CTRL_FMINMAX, f3, fp_p1_5, fp_p1_5);
            push_tx("FMINMAX", op + " (-0.0, +0.0)",    CTRL_FMINMAX, f3, fp_n0, fp_p0);
            push_tx("FMINMAX", op + " (+0.0, -0.0)",    CTRL_FMINMAX, f3, fp_p0, fp_n0);
            push_tx("FMINMAX", op + " (-0.0, -0.0)",    CTRL_FMINMAX, f3, fp_n0, fp_n0);
            push_tx("FMINMAX", op + " (+0.0, +0.0)",    CTRL_FMINMAX, f3, fp_p0, fp_p0);
            push_tx("FMINMAX", op + " (+sub_exp1, +min_n)", CTRL_FMINMAX, f3, fp_psub_exp1, fp_pmin_n);
            push_tx("FMINMAX", op + " (-Inf, +Inf)",    CTRL_FMINMAX, f3, fp_ninf, fp_pinf);
            push_tx("FMINMAX", op + " (qNaN, 1.5)",     CTRL_FMINMAX, f3, fp_qnan, fp_p1_5);
            push_tx("FMINMAX", op + " (1.5, qNaN)",     CTRL_FMINMAX, f3, fp_p1_5, fp_qnan);
            push_tx("FMINMAX", op + " (sNaN, -7.5)",    CTRL_FMINMAX, f3, fp_snan, fp_n7_5);
            push_tx("FMINMAX", op + " (1.5, sNaN)",     CTRL_FMINMAX, f3, fp_p1_5, fp_snan);
            push_tx("FMINMAX", op + " (qNaN, qNaN2)",   CTRL_FMINMAX, f3, fp_qnan, fp_qnan2);
            push_tx("FMINMAX", op + " (sNaN, sNaN2)",   CTRL_FMINMAX, f3, fp_snan, fp_snan2);
        }

        // ====================================================================
        // 3. Fast Path (1c): FMV.X.W (fmt=0 & fmt=1), FCLASS (all 10), FMV.W.X
        // ====================================================================
        push_tx("FMV_CLASS", "FMV.X.W fmt=1 (+3.25)",       CTRL_FMV_CLASS, 0, fp_p3_25, fp_p0, 0, 1, 0, 0, 0xDEADBEEFU);
        push_tx("FMV_CLASS", "FMV.X.W fmt=1 (-7.5)",        CTRL_FMV_CLASS, 0, fp_n7_5,  fp_p0, 0, 1, 0, 0, 0xCAFEBABEU);
        push_tx("FMV_CLASS", "FMV.X.W fmt=1 (+sub_exp1)",   CTRL_FMV_CLASS, 0, fp_psub_exp1, fp_p0, 0, 1, 0, 0, 0x00000001U);
        push_tx("FMV_CLASS", "FMV.X.W fmt=0 (+val, s=0)",   CTRL_FMV_CLASS, 0, fp_from_ieee64(0x3FF0000000123456ULL), fp_p0, 0, 0, 0, 0, 0x11223344U);
        push_tx("FMV_CLASS", "FMV.X.W fmt=0 (-val, s=1)",   CTRL_FMV_CLASS, 0, fp_from_ieee64(0xBFF0000000654321ULL), fp_p0, 0, 0, 0, 0, 0x55667788U);

        // FCLASS all 10 IEEE-754 classes (bits 0..9)
        push_tx("FMV_CLASS", "FCLASS -Inf (0x001)",     CTRL_FMV_CLASS, 1, fp_ninf,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS -Norm (0x002)",    CTRL_FMV_CLASS, 1, fp_n7_5,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS -Sub (0x004)",     CTRL_FMV_CLASS, 1, fp_nsub,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS -0 (0x008)",       CTRL_FMV_CLASS, 1, fp_n0,        fp_p0);
        push_tx("FMV_CLASS", "FCLASS +0 (0x010)",       CTRL_FMV_CLASS, 1, fp_p0,        fp_p0);
        push_tx("FMV_CLASS", "FCLASS +Sub (0x020)",     CTRL_FMV_CLASS, 1, fp_psub,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS +Sub exp1 (0x020)",CTRL_FMV_CLASS, 1, fp_psub_exp1, fp_p0);
        push_tx("FMV_CLASS", "FCLASS +Norm (0x040)",    CTRL_FMV_CLASS, 1, fp_p3_25,     fp_p0);
        push_tx("FMV_CLASS", "FCLASS +Inf (0x080)",     CTRL_FMV_CLASS, 1, fp_pinf,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS sNaN (0x100)",     CTRL_FMV_CLASS, 1, fp_snan,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS qNaN (0x200)",     CTRL_FMV_CLASS, 1, fp_qnan,      fp_p0);
        push_tx("FMV_CLASS", "FCLASS -sNaN (0x100)",    CTRL_FMV_CLASS, 1, fp_snan2,     fp_p0);
        push_tx("FMV_CLASS", "FCLASS -qNaN (0x200)",    CTRL_FMV_CLASS, 1, fp_qnan2,     fp_p0);

        // FMV.W.X (NaN-boxing)
        push_tx("FMV_I2F", "FMV.W.X 0x00000000", CTRL_FMV_I2F, 0, fp_p0, fp_p0, 0x00000000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0x3F800000", CTRL_FMV_I2F, 0, fp_p0, fp_p0, 0x3F800000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0xBF800000", CTRL_FMV_I2F, 0, fp_p0, fp_p0, 0xBF800000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0x80000000", CTRL_FMV_I2F, 0, fp_p0, fp_p0, 0x80000000U, 0);
        push_tx("FMV_I2F", "FMV.W.X 0xFFFFFFFF", CTRL_FMV_I2F, 0, fp_p0, fp_p0, 0xFFFFFFFFU, 0);

        // ====================================================================
        // 4. Fast Path (1c): FCMP (FLE=000, FLT=001, FEQ=010)
        // ====================================================================
        for (uint8_t f3 = 0; f3 <= 2; ++f3) {
            const std::string op = (f3 == 0) ? "FLE" : (f3 == 1 ? "FLT" : "FEQ");
            push_tx("FCMP", op + " (1.5, 3.25)",       CTRL_FCMP, f3, fp_p1_5, fp_p3_25);
            push_tx("FCMP", op + " (3.25, 1.5)",       CTRL_FCMP, f3, fp_p3_25, fp_p1_5);
            push_tx("FCMP", op + " (1.5, 1.5)",        CTRL_FCMP, f3, fp_p1_5, fp_p1_5);
            push_tx("FCMP", op + " (-7.5, -1.5)",      CTRL_FCMP, f3, fp_n7_5, fp_n1_5);
            push_tx("FCMP", op + " (-1.5, -7.5)",      CTRL_FCMP, f3, fp_n1_5, fp_n7_5);
            push_tx("FCMP", op + " (-1.5, +1.5)",      CTRL_FCMP, f3, fp_n1_5, fp_p1_5);
            push_tx("FCMP", op + " (+0.0, -0.0)",      CTRL_FCMP, f3, fp_p0, fp_n0);
            push_tx("FCMP", op + " (-0.0, +0.0)",      CTRL_FCMP, f3, fp_n0, fp_p0);
            push_tx("FCMP", op + " (+sub_exp1, +sub)", CTRL_FCMP, f3, fp_psub_exp1, fp_psub);
            push_tx("FCMP", op + " (+sub_exp1, +min)", CTRL_FCMP, f3, fp_psub_exp1, fp_pmin_n);
            push_tx("FCMP", op + " (-Inf, +Inf)",      CTRL_FCMP, f3, fp_ninf, fp_pinf);
            push_tx("FCMP", op + " (+Inf, +Inf)",      CTRL_FCMP, f3, fp_pinf, fp_pinf);
            push_tx("FCMP", op + " (qNaN, 1.5)",       CTRL_FCMP, f3, fp_qnan, fp_p1_5);
            push_tx("FCMP", op + " (1.5, qNaN)",       CTRL_FCMP, f3, fp_p1_5, fp_qnan);
            push_tx("FCMP", op + " (sNaN, 1.5)",       CTRL_FCMP, f3, fp_snan, fp_p1_5);
            push_tx("FCMP", op + " (1.5, sNaN)",       CTRL_FCMP, f3, fp_p1_5, fp_snan);
            push_tx("FCMP", op + " (qNaN, qNaN)",      CTRL_FCMP, f3, fp_qnan, fp_qnan);
        }

        push_idle("Idle between fast-path and registered/FSM tests");

        // ====================================================================
        // 5. Registered IDLE Path (1-edge = 2c): FCVT.I2F (int32 -> double)
        // ====================================================================
        const std::vector<std::pair<uint32_t, std::string>> i2f_cases = {
            {0x00000000U, "0"},
            {0x00000001U, "+1"},
            {0xFFFFFFFFU, "-1"},
            {0x00000002U, "+2"},
            {0xFFFFFFFEU, "-2"},
            {0x0000002AU, "+42"},
            {0xFFFFFFD6U, "-42"},
            {0x0000FFFFU, "+65535"},
            {0xFFFF0001U, "-65535"},
            {0x40000000U, "+2^30"},
            {0xC0000000U, "-2^30"},
            {0x7FFFFFFFU, "INT32_MAX"},
            {0x80000001U, "INT32_MIN+1"},
            {0x80000000U, "INT32_MIN"}
        };
        for (const auto& c : i2f_cases) {
            push_tx("FCVT_I2F", "FCVT.I2F (" + c.second + ")", CTRL_FCVT_I2F, 0, fp_p0, fp_p0, c.first);
        }

        // ====================================================================
        // 6. Registered IDLE Path (1-edge = 2c): FCVT.F2I (double -> int32)
        // ====================================================================
        const std::vector<std::pair<FpUnpacked, std::string>> f2i_cases = {
            {fp_p0, "+0.0"},
            {fp_n0, "-0.0"},
            {fp_psub, "+min_sub"},
            {fp_psub_exp1, "+min_sub (exp=1)"},
            {fp_from_double(0.25), "+0.25"},
            {fp_from_double(-0.25), "-0.25"},
            {fp_from_double(0.5), "+0.5"},
            {fp_from_double(-0.5), "-0.5"},
            {fp_from_double(0.999999), "+0.999999"},
            {fp_p1, "+1.0"},
            {fp_n1, "-1.0"},
            {fp_from_double(42.75), "+42.75"},
            {fp_from_double(-42.75), "-42.75"},
            {fp_from_double(1048575.5), "+1048575.5"},
            {fp_from_double(-1048575.5), "-1048575.5"},
            {fp_from_double(2147483647.0), "+INT32_MAX (2^31-1)"},
            {fp_from_double(-2147483647.0), "-2147483647.0"},
            {fp_from_double(-2147483648.0), "-2^31 (exact INT32_MIN, NV=0)"},
            {fp_from_double(-2147483648.5), "-2^31-0.5 (frac[51:21]==0, NV=0)"},
            {fp_from_double(2147483648.0), "+2^31 (overflow, NV=1)"},
            {fp_from_double(-2147483649.0), "-2^31-1 (underflow, NV=1)"},
            {fp_from_double(1e20), "+1e20 (overflow)"},
            {fp_from_double(-1e20), "-1e20 (underflow)"},
            {fp_pinf, "+Inf"},
            {fp_ninf, "-Inf"},
            {fp_qnan, "qNaN"},
            {fp_snan, "sNaN"}
        };
        for (const auto& c : f2i_cases) {
            push_tx("FCVT_F2I", "FCVT.F2I (" + c.second + ")", CTRL_FCVT_F2I, 0, c.first, fp_p0);
        }

        push_idle("Idle before FADD/FSUB directed suite");

        // ====================================================================
        // 7. FADD & FSUB (Fast-Path Special 1c, 3-edge 4c Normal/Round/OF/Sub)
        // ====================================================================
        // 7a. Special Cases (Combinational Fast Path: 1c)
        push_tx("FADD_SPECIAL", "FADD qNaN + 1.0 (NV=0)", CTRL_FADD, 0, fp_qnan, fp_p1);
        push_tx("FADD_SPECIAL", "FADD 1.0 + qNaN (NV=0)", CTRL_FADD, 0, fp_p1, fp_qnan);
        push_tx("FADD_SPECIAL", "FADD 1.0 + sNaN (NV=1)", CTRL_FADD, 0, fp_p1, fp_snan);
        push_tx("FADD_SPECIAL", "FADD sNaN + 1.0 (NV=1)", CTRL_FADD, 0, fp_snan, fp_p1);
        push_tx("FADD_SPECIAL", "FADD qNaN + qNaN (NV=0)", CTRL_FADD, 0, fp_qnan, fp_qnan2);
        push_tx("FADD_SPECIAL", "FADD sNaN + qNaN (NV=1)", CTRL_FADD, 0, fp_snan, fp_qnan);
        push_tx("FADD_SPECIAL", "FADD +Inf + +Inf",       CTRL_FADD, 0, fp_pinf, fp_pinf);
        push_tx("FADD_SPECIAL", "FADD -Inf + -Inf",       CTRL_FADD, 0, fp_ninf, fp_ninf);
        push_tx("FADD_SPECIAL", "FADD +Inf + -Inf (NV)",  CTRL_FADD, 0, fp_pinf, fp_ninf);
        push_tx("FADD_SPECIAL", "FSUB +Inf - +Inf (NV)",  CTRL_FSUB, 0, fp_pinf, fp_pinf);
        push_tx("FADD_SPECIAL", "FSUB +Inf - -Inf",       CTRL_FSUB, 0, fp_pinf, fp_ninf);
        push_tx("FADD_SPECIAL", "FADD +Inf + 3.25",       CTRL_FADD, 0, fp_pinf, fp_p3_25);
        push_tx("FADD_SPECIAL", "FADD 3.25 + -Inf",       CTRL_FADD, 0, fp_p3_25, fp_ninf);
        push_tx("FADD_SPECIAL", "FSUB 3.25 - +Inf",       CTRL_FSUB, 0, fp_p3_25, fp_pinf);

        // 7b. Normal FADD/FSUB (3-edge FSM: IDLE -> EXEC -> ROUND -> IDLE = 4c)
        push_tx("FADD_NORM", "FADD 1.5 + 3.25 = 4.75",       CTRL_FADD, 0, fp_p1_5, fp_p3_25);
        push_tx("FADD_NORM", "FADD 3.25 + 1.5 = 4.75",       CTRL_FADD, 0, fp_p3_25, fp_p1_5);
        push_tx("FADD_NORM", "FADD -1.5 + -7.5 = -9.0",      CTRL_FADD, 0, fp_n1_5, fp_n7_5);
        push_tx("FADD_NORM", "FADD 3.25 + -1.5 = 1.75",      CTRL_FADD, 0, fp_p3_25, fp_n1_5);
        push_tx("FADD_NORM", "FADD -7.5 + 3.25 = -4.25",     CTRL_FADD, 0, fp_n7_5, fp_p3_25);
        push_tx("FADD_NORM", "FSUB 3.25 - 1.5 = 1.75",       CTRL_FSUB, 0, fp_p3_25, fp_p1_5);
        push_tx("FADD_NORM", "FSUB 1.5 - 3.25 = -1.75",      CTRL_FSUB, 0, fp_p1_5, fp_p3_25);
        push_tx("FADD_NORM", "FSUB -1.5 - -7.5 = +6.0",      CTRL_FSUB, 0, fp_n1_5, fp_n7_5);
        push_tx("FADD_NORM", "FSUB 1.5 - -7.5 = +9.0",       CTRL_FSUB, 0, fp_p1_5, fp_n7_5);

        // 7c. Exact Cancellation & Signed Zeros (IEEE-754 RNE rules)
        push_tx("FADD_CANCEL", "FSUB +1.5 - +1.5 (+0.0)",    CTRL_FSUB, 0, fp_p1_5, fp_p1_5);
        push_tx("FADD_CANCEL", "FSUB -1.5 - -1.5 (+0.0)",    CTRL_FSUB, 0, fp_n1_5, fp_n1_5);
        push_tx("FADD_CANCEL", "FADD +1.5 + -1.5 (+0.0)",    CTRL_FADD, 0, fp_p1_5, fp_n1_5);
        push_tx("FADD_CANCEL", "FADD -1.5 + +1.5 (+0.0)",    CTRL_FADD, 0, fp_n1_5, fp_p1_5);
        push_tx("FADD_CANCEL", "FADD +0.0 + +0.0 (+0.0)",    CTRL_FADD, 0, fp_p0, fp_p0);
        push_tx("FADD_CANCEL", "FADD -0.0 + -0.0 (-0.0)",    CTRL_FADD, 0, fp_n0, fp_n0);
        push_tx("FADD_CANCEL", "FADD +0.0 + -0.0 (+0.0)",    CTRL_FADD, 0, fp_p0, fp_n0);
        push_tx("FADD_CANCEL", "FADD -0.0 + +0.0 (+0.0)",    CTRL_FADD, 0, fp_n0, fp_p0);
        push_tx("FADD_CANCEL", "FSUB +0.0 - +0.0 (+0.0)",    CTRL_FSUB, 0, fp_p0, fp_p0);
        push_tx("FADD_CANCEL", "FSUB -0.0 - +0.0 (-0.0)",    CTRL_FSUB, 0, fp_n0, fp_p0);
        push_tx("FADD_CANCEL", "FSUB +0.0 - -0.0 (+0.0)",    CTRL_FSUB, 0, fp_p0, fp_n0);
        push_tx("FADD_CANCEL", "FSUB -0.0 - -0.0 (+0.0)",    CTRL_FSUB, 0, fp_n0, fp_n0);
        push_tx("FADD_CANCEL", "FADD +3.25 + +0.0",          CTRL_FADD, 0, fp_p3_25, fp_p0);
        push_tx("FADD_CANCEL", "FSUB +0.0 - +3.25",          CTRL_FSUB, 0, fp_p0, fp_p3_25);

        // 7d. RNE Rounding, Alignment Sticky Preservation, Carry-Out Renorm, OF & Gradual Underflow
        // Tie-to-even (LSB=0 -> round down, LSB=1 -> round up)
        push_tx("FADD_ROUND", "RNE tie LSB=0: 1.0 + 2^-53",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3CA0000000000000ULL));
        push_tx("FADD_ROUND", "RNE tie LSB=1: (1+2^-52) + 2^-53",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000001ULL), fp_from_ieee64(0x3CA0000000000000ULL));
        // Tie broken by round bit (G=1, R=1)
        push_tx("FADD_ROUND", "RNE >half: 1.0 + (2^-53 + 2^-54)",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3CA8000000000000ULL));
        // Alignment sticky-bit preservation breaking tie upward (1.0 + 2^-53 + 2^-60)
        push_tx("FADD_ROUND", "RNE sticky-after-shift: 1.0 + (2^-53 + 2^-60)",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3CA0200000000000ULL));
        // Very large exponent diff (shift >= 55/56): sticky sets NX=1
        push_tx("FADD_ROUND", "Large shift diff=60: 1.0 + 2^-60 (NX=1)",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C30000000000000ULL));
        push_tx("FADD_ROUND", "Large shift diff=55: 1.0 + 2^-55 (NX=1)",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C80000000000000ULL));
        // Effective subtraction with sticky bits (diff=60, diff=54 tie, diff=54 >half)
        push_tx("FADD_ROUND", "Eff-sub large shift diff=60: 1.0 - 2^-60",
                CTRL_FSUB, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C30000000000000ULL));
        push_tx("FADD_ROUND", "Eff-sub RNE tie: 1.0 - 2^-54",
                CTRL_FSUB, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C90000000000000ULL));
        push_tx("FADD_ROUND", "Eff-sub sticky breaks tie: 1.0 - (2^-54 + 2^-60)",
                CTRL_FSUB, 0, fp_from_ieee64(0x3FF0000000000000ULL), fp_from_ieee64(0x3C90400000000000ULL));
        // Mantissa carry-out renormalization during RNE rounding: (2 - 2^-52) + 2^-53 -> 2.0
        push_tx("FADD_ROUND", "Rounding carry-out renorm: (2-ulp) + half-ulp",
                CTRL_FADD, 0, fp_from_ieee64(0x3FFFFFFFFFFFFFFFULL), fp_from_ieee64(0x3CA0000000000000ULL));
        // Near-cancellation requiring large LZC left-shift (50-bit shift)
        push_tx("FADD_ROUND", "Near cancellation (LZC=50)",
                CTRL_FADD, 0, fp_from_ieee64(0x3FF0000000000004ULL), fp_from_ieee64(0xBFF0000000000000ULL));

        // Overflow -> Inf + OF|NX
        push_tx("FADD_OF_UF", "Overflow +DBL_MAX + +DBL_MAX",
                CTRL_FADD, 0, fp_pmax, fp_pmax);
        push_tx("FADD_OF_UF", "Overflow -DBL_MAX - +DBL_MAX",
                CTRL_FSUB, 0, fp_nmax, fp_pmax);
        // Rounding-induced overflow: exp=2046, all-1s mantissa + 2^(1023-53) -> exp_out=2047
        push_tx("FADD_OF_UF", "Rounding-induced Overflow (exp 2046->2047)",
                CTRL_FADD, 0, fp_pmax, fp_from_ieee64(0x7C90000000000000ULL));

        // Gradual Underflow & Subnormal Arithmetic (no flush-to-zero)
        push_tx("FADD_OF_UF", "Gradual UF +1.5*min_norm - +min_norm -> +0.5*min_norm",
                CTRL_FSUB, 0, fp_from_ieee64(0x0018000000000000ULL), fp_from_ieee64(0x0010000000000000ULL));
        push_tx("FADD_OF_UF", "Gradual UF -near_min_norm + +min_norm -> -4*min_sub",
                CTRL_FADD, 0, fp_from_ieee64(0x8010000000000004ULL), fp_from_ieee64(0x0010000000000000ULL));
        push_tx("FADD_OF_UF", "Gradual UF +min_norm + -(min_norm+1ulp) -> -min_sub",
                CTRL_FADD, 0, fp_pmin_n, fp_from_ieee64(0x8010000000000001ULL));
        push_tx("FADD_OF_UF", "Exact cancellation -min_norm + +min_norm -> +0.0",
                CTRL_FADD, 0, fp_nmin_n, fp_pmin_n);
        push_tx("FADD_OF_UF", "Subnormal + Subnormal (raw exp=0)",
                CTRL_FADD, 0, fp_psub, fp_psub);
        push_tx("FADD_OF_UF", "Subnormal + Subnormal (fp_pkg exp=1)",
                CTRL_FADD, 0, fp_psub_exp1, fp_psub_exp1);
        push_tx("FADD_OF_UF", "Subnormal -> Min Normal carry (max_sub + min_sub)",
                CTRL_FADD, 0, fp_from_ieee64(0x000FFFFFFFFFFFFFULL), fp_psub);

        // Unused sink inputs check (varying rm and rs2_subop should not affect result)
        push_tx("FADD_NORM", "FADD with rm=3 (RTZ sink check) & rs2_subop=1",
                CTRL_FADD, 0, fp_p1_5, fp_p3_25, 0, 1, 3, 1, 0x12345678U);
        push_tx("FCVT_I2F", "FCVT.I2F with rs2_subop=1 (sink check)",
                CTRL_FCVT_I2F, 0, fp_p0, fp_p0, 0xFFFFFF9CU, 1, 2, 1, 0xABCD0123U);

        // ====================================================================
        // 8. Seeded Constrained-Random Stress (220 operations + idle bubbles)
        // ====================================================================
        std::mt19937 rng(seed);
        const uint8_t ctrls[] = {
            CTRL_FADD, CTRL_FSUB, CTRL_FSGNJ, CTRL_FMINMAX,
            CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FCVT_I2F, CTRL_FMV_CLASS, CTRL_FMV_I2F
        };

        auto rand_fp = [&](int mode) -> FpUnpacked {
            int bucket = mode % 10;
            if (bucket == 0) { // Zero
                return (rng() & 1U) ? fp_p0 : fp_n0;
            } else if (bucket == 1) { // Inf or NaN
                uint32_t k = rng() % 4;
                if (k == 0) return fp_pinf;
                if (k == 1) return fp_ninf;
                if (k == 2) return fp_from_ieee64(0x7FF8000000000000ULL | (rng() & 0xFFFFULL));
                return fp_from_ieee64(0x7FF0000000000001ULL | (rng() & 0xFFFFULL));
            } else if (bucket == 2) { // Subnormal
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t m = ((uint64_t)rng() << 20) ^ rng();
                m &= 0x000FFFFFFFFFFFFFULL;
                if (m == 0) m = 1;
                return fp_from_ieee64(s | m);
            } else if (bucket == 3) { // Extreme normal (near overflow/underflow)
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t e = (rng() & 1U) ? (2044 + (rng() % 3)) : (1 + (rng() % 4));
                uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                return fp_from_ieee64(s | (e << 52) | m);
            } else { // Moderate normal (good for arithmetic, rounding, F2I)
                uint64_t s = (uint64_t)(rng() & 1U) << 63;
                uint64_t e = 1000 + (rng() % 56); // 2^-23 .. 2^+32
                uint64_t m = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                return fp_from_ieee64(s | (e << 52) | m);
            }
        };

        for (int i = 0; i < 220; ++i) {
            uint8_t ctrl = ctrls[rng() % 9];
            uint8_t f3 = 0;
            if (ctrl == CTRL_FSGNJ || ctrl == CTRL_FCMP) f3 = (uint8_t)(rng() % 3);
            else if (ctrl == CTRL_FMINMAX || ctrl == CTRL_FMV_CLASS) f3 = (uint8_t)(rng() % 2);
            else f3 = (uint8_t)(rng() % 5);

            FpUnpacked a = rand_fp((int)(rng() % 10));
            FpUnpacked b = rand_fp((int)(rng() % 10));
            // Half of FADD/FSUB random tests use nearby exponents to stress alignment & rounding
            if ((ctrl == CTRL_FADD || ctrl == CTRL_FSUB) && (i % 2 == 0) &&
                !a.is_nan && !a.is_inf && a.exp > 60 && a.exp < 1980) {
                int delta = (int)(rng() % 113) - 56; // -56 .. +56
                uint16_t eb = (uint16_t)((int)a.exp + delta);
                uint64_t sb = (uint64_t)(rng() & 1U) << 63;
                uint64_t mb = (((uint64_t)rng() << 20) ^ rng()) & 0x000FFFFFFFFFFFFFULL;
                b = fp_from_ieee64(sb | ((uint64_t)eb << 52) | mb);
            }

            uint32_t rs1_i = rng();
            uint8_t fmt    = (uint8_t)(rng() & 1U);
            uint8_t rm     = (uint8_t)(rng() % 5);
            uint8_t rs2_s  = (uint8_t)(rng() & 1U);
            uint32_t raw_l = rng();

            std::ostringstream oss;
            oss << "Random[" << i << "] " << op_mnemonic_7(ctrl, f3, 1);
            push_tx("RANDOM", oss.str(), ctrl, f3, a, b, rs1_i, fmt, rm, rs2_s, raw_l);

            if (i % 19 == 0) {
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
// 4. CHECKER / SCOREBOARD: Golden Reference Model (Strictly from ACU_Core.json)
//    + Informational IEEE-754 / RV32FD Architectural Compliance Cross-Check
// ============================================================================
struct GoldenResult {
    uint64_t result = 0;
    uint8_t  fflags = 0;
    uint64_t expected_latency = 1; // Inclusive cycles: 1=comb fast path, 2=1-edge IDLE reg, 4=3-edge FSM
};

struct ArchDiffRecord {
    uint64_t    seq_id;
    std::string op;
    std::string note;
    uint64_t    dut_res;
    uint8_t     dut_flags;
    uint64_t    ieee_res;
    uint8_t     ieee_flags;
};

struct FailureRecord {
    uint64_t    seq_id;
    uint64_t    cycle;
    std::string op;
    uint8_t     ctrl;
    uint8_t     f3;
    uint8_t     fmt;
    uint64_t    opA_hex;
    uint64_t    opB_hex;
    uint32_t    rs1_int;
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
    std::vector<ArchDiffRecord> arch_diffs;

    // Documented Golden Reference Model derived strictly from:
    //   docs/rtl_docs_db/Execute/ACU_Core.json
    //   docs/rtl_docs_db/Execute/LZC_64.json
    //   docs/rtl_docs_db/Execute/FPU_Rounding_Unit.json
    static GoldenResult compute_golden(const ACU_Core_InTx& tx) {
        GoldenResult g{};
        FpUnpacked a = unpack_fp_data_t(tx.opA);
        FpUnpacked b = unpack_fp_data_t(tx.opB);

        uint64_t a_frac52 = a.frac & 0x000FFFFFFFFFFFFFULL;
        uint64_t b_frac52 = b.frac & 0x000FFFFFFFFFFFFFULL;
        uint64_t a_frac53 = a.frac & 0x001FFFFFFFFFFFFFULL;
        uint64_t b_frac53 = b.frac & 0x001FFFFFFFFFFFFFULL;

        // Directly consume pre-decoded fp_data_t flags & normalize subnormal exponents
        // (ACU_Core.json -> custom_types & Consolidated Operand-Isolated Comparator)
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

        uint16_t a_exp_eff  = (a_is_sub && (a.exp & 0x7FFU) == 0U) ? 1U : (a.exp & 0x7FFU);
        uint16_t b_exp_eff  = (b_is_sub && (b.exp & 0x7FFU) == 0U) ? 1U : (b.exp & 0x7FFU);
        uint16_t a_exp_pack = a_is_sub ? 0U : (a.exp & 0x7FFU);
        uint16_t b_exp_pack = b_is_sub ? 0U : (b.exp & 0x7FFU);

        // Single 64-bit magnitude comparator on {exp_eff[10:0], frac[52:0]}
        uint64_t mag_a = ((uint64_t)a_exp_eff << 53) | a_frac53;
        uint64_t mag_b = ((uint64_t)b_exp_eff << 53) | b_frac53;
        bool a_mag_lt_b = (mag_a < mag_b);
        bool a_mag_eq_b = (mag_a == mag_b);
        bool a_mag_gt_b = (!a_mag_lt_b && !a_mag_eq_b);

        bool a_eq_b = (!a_is_nan && !b_is_nan) &&
                      (both_zero || (a.sign == b.sign && a_mag_eq_b));
        bool a_lt_b = false;
        if (!a_is_nan && !b_is_nan && !both_zero) {
            if (a.sign != b.sign) {
                a_lt_b = (a.sign == 1);
            } else if (a.sign == 0) {
                a_lt_b = a_mag_lt_b;
            } else {
                a_lt_b = a_mag_gt_b;
            }
        }

        uint64_t pack_a = ((uint64_t)(a.sign & 1U) << 63) | ((uint64_t)a_exp_pack << 52) | a_frac52;
        uint64_t pack_b = ((uint64_t)(b.sign & 1U) << 63) | ((uint64_t)b_exp_pack << 52) | b_frac52;

        switch (tx.FPUCtrl & 0x1F) {
            // --- FAST PATH (1c): FSGNJ / FSGNJN / FSGNJX ---
            case CTRL_FSGNJ: {
                uint8_t s = a.sign;
                if (tx.Funct3 == 0)      s = b.sign;
                else if (tx.Funct3 == 1) s = b.sign ^ 1U;
                else if (tx.Funct3 == 2) s = a.sign ^ b.sign;
                g.result = ((uint64_t)s << 63) | ((uint64_t)a_exp_pack << 52) | a_frac52;
                g.fflags = 0;
                g.expected_latency = 1;
                break;
            }
            // --- FAST PATH (1c): FMIN / FMAX (with -0.0 < +0.0 & sNaN NV) ---
            case CTRL_FMINMAX: {
                if (a_is_nan && b_is_nan) {
                    g.result = CANONICAL_QNAN64;
                } else if (a_is_nan) {
                    g.result = pack_b;
                } else if (b_is_nan) {
                    g.result = pack_a;
                } else if (both_zero) {
                    if (tx.Funct3 == 0) { // FMIN: -0.0 < +0.0
                        g.result = (a.sign || b.sign) ? 0x8000000000000000ULL : 0x0000000000000000ULL;
                    } else { // FMAX: +0.0 > -0.0
                        g.result = (a.sign && b.sign) ? 0x8000000000000000ULL : 0x0000000000000000ULL;
                    }
                } else if (tx.Funct3 == 0) { // FMIN
                    g.result = a_lt_b ? pack_a : pack_b;
                } else { // FMAX
                    g.result = a_lt_b ? pack_b : pack_a;
                }
                g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                g.expected_latency = 1;
                break;
            }
            // --- FAST PATH (1c): FMV.X.W / FCLASS ---
            case CTRL_FMV_CLASS: {
                if (tx.Funct3 == 0) { // FMV.X.W
                    if (tx.fmt) {
                        g.result = pack_a;
                    } else {
                        uint32_t w = ((uint32_t)(a.sign & 1U) << 31) |
                                     (((uint32_t)(a.exp & 0xFFU)) << 23) |
                                     ((uint32_t)(a.frac & 0x7FFFFFU));
                        g.result = (a.sign ? 0xFFFFFFFF00000000ULL : 0ULL) | (uint64_t)w;
                    }
                } else { // FCLASS (uses pre-decoded opA.is_* flags)
                    uint64_t cls = 0;
                    if (a_is_nan) {
                        cls = a_is_snan ? 0x100ULL : 0x200ULL;
                    } else if (a_is_inf) {
                        cls = a.sign ? 0x001ULL : 0x080ULL;
                    } else if (a_is_zero) {
                        cls = a.sign ? 0x008ULL : 0x010ULL;
                    } else if (a_is_sub) {
                        cls = a.sign ? 0x004ULL : 0x020ULL;
                    } else {
                        cls = a.sign ? 0x002ULL : 0x040ULL;
                    }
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
            // --- FAST PATH (1c): FCMP (FLE/FLT/FEQ) ---
            case CTRL_FCMP: {
                g.expected_latency = 1; // 1-cycle combinational fast path
                if (a_is_nan || b_is_nan) {
                    g.result = 0;
                    if (tx.Funct3 == 0 || tx.Funct3 == 1) { // FLE / FLT: NV on any NaN
                        g.fflags = FLAG_NV;
                    } else if (tx.Funct3 == 2) { // FEQ: NV only on sNaN
                        g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                    } else {
                        g.fflags = 0;
                    }
                } else {
                    if (tx.Funct3 == 0)      g.result = (a_lt_b || a_eq_b) ? 1ULL : 0ULL;
                    else if (tx.Funct3 == 1) g.result = a_lt_b ? 1ULL : 0ULL;
                    else if (tx.Funct3 == 2) g.result = a_eq_b ? 1ULL : 0ULL;
                    g.fflags = 0;
                }
                break;
            }
            // --- REGISTERED IDLE PATH (1 edge = 2c): FCVT.I2F ---
            case CTRL_FCVT_I2F: {
                g.expected_latency = 2; // Registered in IDLE -> done next cycle
                uint8_t  i2f_sign = (uint8_t)((tx.rs1_int >> 31) & 1U);
                uint32_t i2f_abs  = i2f_sign ? (0U - tx.rs1_int) : tx.rs1_int;
                uint64_t lzc_in   = ((uint64_t)i2f_abs) << 32;
                if (lzc_in == 0) {
                    g.result = 0;
                    g.fflags = 0;
                } else {
                    uint32_t lzc_cnt = 0;
                    while (((lzc_in >> (63U - lzc_cnt)) & 1ULL) == 0) lzc_cnt++;
                    uint64_t shifted_frac = lzc_in << lzc_cnt;
                    uint16_t exp11 = (uint16_t)(1054U - lzc_cnt);
                    g.result = ((uint64_t)i2f_sign << 63) |
                               ((uint64_t)(exp11 & 0x7FFU) << 52) |
                               ((shifted_frac >> 11) & 0x000FFFFFFFFFFFFFULL);
                    g.fflags = 0;
                }
                break;
            }
            // --- REGISTERED IDLE PATH (1 edge = 2c): FCVT.F2I ---
            case CTRL_FCVT_F2I: {
                g.expected_latency = 2; // Registered in IDLE -> done next cycle
                if (a_is_nan) {
                    g.result = 0x000000007FFFFFFFULL;
                    g.fflags = FLAG_NV;
                } else if (a_is_inf) {
                    g.result = a.sign ? 0xFFFFFFFF80000000ULL : 0x000000007FFFFFFFULL;
                    g.fflags = FLAG_NV;
                } else {
                    int exp_unbias = (int)a_exp_eff - 1023;
                    bool exact_int32_min = (a.sign != 0) && (exp_unbias == 31) &&
                                           (((a_frac53 >> 21) & 0x7FFFFFFFULL) == 0ULL);
                    if (a_is_zero || exp_unbias < 0) {
                        g.result = 0;
                        g.fflags = 0;
                    } else if (exact_int32_min) {
                        g.result = 0xFFFFFFFF80000000ULL;
                        g.fflags = 0;
                    } else if (exp_unbias > 30) {
                        g.result = a.sign ? 0xFFFFFFFF80000000ULL : 0x000000007FFFFFFFULL;
                        g.fflags = FLAG_NV;
                    } else {
                        uint32_t frac_top32 = (uint32_t)((a_frac53 >> 21) & 0xFFFFFFFFULL);
                        uint32_t mag = frac_top32 >> (31 - exp_unbias);
                        int32_t out_i32 = a.sign ? -(int32_t)mag : (int32_t)mag;
                        g.result = (uint64_t)(int64_t)out_i32;
                        g.fflags = 0;
                    }
                }
                break;
            }
            // --- FADD / FSUB (1c fast-path special cases, 4c / 3-edge normal FSM) ---
            case CTRL_FADD:
            case CTRL_FSUB: {
                uint8_t b_eff_sign = (tx.FPUCtrl == CTRL_FSUB) ? (b.sign ^ 1U) : b.sign;

                // Special cases (addsub_early_done: 1c combinational fast path)
                if (is_fast_path(tx.FPUCtrl, a, b)) {
                    g.expected_latency = 1;
                    if (a_is_nan || b_is_nan) {
                        g.result = CANONICAL_QNAN64;
                        g.fflags = (a_is_snan || b_is_snan) ? FLAG_NV : 0;
                    } else if (a_is_inf && b_is_inf) {
                        if (a.sign != b_eff_sign) {
                            g.result = CANONICAL_QNAN64;
                            g.fflags = FLAG_NV;
                        } else {
                            g.result = ((uint64_t)a.sign << 63) | (0x7FFULL << 52);
                            g.fflags = 0;
                        }
                    } else if (a_is_inf) {
                        g.result = ((uint64_t)a.sign << 63) | (0x7FFULL << 52);
                        g.fflags = 0;
                    } else { // b_is_inf
                        g.result = ((uint64_t)b_eff_sign << 63) | (0x7FFULL << 52);
                        g.fflags = 0;
                    }
                    break;
                }

                // Normal 3-edge FSM path (IDLE -> EXEC -> ROUND -> IDLE = 4c inclusive)
                g.expected_latency = 4;

                // IDLE stage: decoupled sticky-preserving 56-bit alignment
                bool     swap_ab        = a_mag_lt_b;
                uint16_t algn_exp       = swap_ab ? b_exp_eff : a_exp_eff;
                uint16_t small_exp_eff  = swap_ab ? a_exp_eff : b_exp_eff;
                uint8_t  algn_sign      = swap_ab ? b_eff_sign : a.sign;
                uint8_t  algn_zero_sign = both_zero ? (a.sign & b_eff_sign) : 0U;
                bool     algn_eff_sub   = (a.sign != b_eff_sign);

                uint64_t algn_frac_big   = (swap_ab ? b_frac53 : a_frac53) << 3; // 56 bits
                uint64_t align_shift_src = (swap_ab ? a_frac53 : b_frac53) << 3; // 56 bits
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

                // EXEC stage: single 57-bit add/subtract (algn_frac_big >= algn_frac_small)
                uint64_t exec_frac_res = algn_eff_sub
                    ? ((algn_frac_big - algn_frac_small) & 0x01FFFFFFFFFFFFFFULL)
                    : ((algn_frac_big + algn_frac_small) & 0x01FFFFFFFFFFFFFFULL);

                // ROUND stage: LZC_64 normalization, gradual underflow clamp, FPU_Rounding_Unit
                uint64_t lzc_in = exec_frac_res << 7; // {exec_frac_res[56:0], 7'b0}
                if (lzc_in == 0ULL) {
                    // !lzc_valid -> IEEE-754 RNE signed-zero / exact cancellation (+0.0)
                    g.result = ((uint64_t)algn_zero_sign << 63);
                    g.fflags = 0;
                } else {
                    uint32_t lzc_cnt = 0;
                    while (((lzc_in >> (63U - lzc_cnt)) & 1ULL) == 0ULL) lzc_cnt++;

                    bool     subnormal_path = (lzc_cnt > (uint32_t)algn_exp);
                    uint32_t norm_shift_amt = subnormal_path ? (uint32_t)algn_exp : lzc_cnt;
                    uint64_t shifted_frac   = lzc_in << norm_shift_amt;

                    uint16_t exp_in12 = subnormal_path
                        ? 1U
                        : (uint16_t)(((uint32_t)algn_exp + 1U - lzc_cnt) & 0xFFFU);

                    uint64_t frac_in = (shifted_frac >> 11) & 0x001FFFFFFFFFFFFFULL;
                    uint8_t  guard   = (uint8_t)((shifted_frac >> 10) & 1ULL);
                    uint8_t  round_b = (uint8_t)((shifted_frac >> 9) & 1ULL);
                    uint8_t  sticky  = ((shifted_frac & 0x180ULL) != 0ULL) ? 1U : 0U; // |shifted_frac[8:7]

                    // FPU_Rounding_Unit (RNE with speculative exponent increment)
                    uint8_t  round_up = guard & (round_b | sticky | (uint8_t)(frac_in & 1ULL));
                    uint8_t  round_nx = (guard | round_b | sticky) ? 1U : 0U;
                    bool     mant_ovf = (frac_in == 0x001FFFFFFFFFFFFFULL) && (round_up != 0U);
                    uint64_t round_frac_out = mant_ovf
                        ? (1ULL << 52)
                        : ((frac_in + (uint64_t)round_up) & 0x001FFFFFFFFFFFFFULL);
                    uint16_t round_exp_out = mant_ovf
                        ? (uint16_t)((exp_in12 + 1U) & 0xFFFU)
                        : exp_in12;

                    if (subnormal_path) {
                        if ((round_frac_out >> 52) & 1ULL) {
                            // Rounded up to minimum normal (tininess after rounding -> UF=0)
                            g.result = ((uint64_t)algn_sign << 63) | (1ULL << 52);
                            g.fflags = round_nx ? FLAG_NX : 0;
                        } else {
                            g.result = ((uint64_t)algn_sign << 63) |
                                       (round_frac_out & 0x000FFFFFFFFFFFFFULL);
                            g.fflags = round_nx ? (FLAG_UF | FLAG_NX) : 0;
                        }
                    } else if (round_exp_out >= 2047U) {
                        g.result = ((uint64_t)algn_sign << 63) | (0x7FFULL << 52);
                        g.fflags = FLAG_OF | FLAG_NX;
                    } else {
                        g.result = ((uint64_t)algn_sign << 63) |
                                   ((uint64_t)(round_exp_out & 0x7FFU) << 52) |
                                   (round_frac_out & 0x000FFFFFFFFFFFFFULL);
                        g.fflags = round_nx ? FLAG_NX : 0;
                    }
                }
                break;
            }
            default:
                break;
        }
        return g;
    }

    // Informational cross-check against full IEEE-754 / RISC-V RV32FD architecture
    void check_ieee754_arch(const ACU_Core_InTx& tx, const ACU_Core_OutTx& out) {
        FpUnpacked a = unpack_fp_data_t(tx.opA);
        FpUnpacked b = unpack_fp_data_t(tx.opB);
        uint64_t abits = fp_to_ieee64(a);
        uint64_t bbits = fp_to_ieee64(b);
        double da = 0.0, db = 0.0;
        std::memcpy(&da, &abits, sizeof(da));
        std::memcpy(&db, &bbits, sizeof(db));

        auto record = [&](const std::string& note, uint64_t ir, uint8_t ifl) {
            arch_diffs.push_back({tx.seq_id, op_mnemonic_7(tx.FPUCtrl, tx.Funct3, 1),
                                  note, out.result, out.fflags, ir, ifl});
        };

        if (tx.FPUCtrl == CTRL_FADD || tx.FPUCtrl == CTRL_FSUB) {
            std::fesetround(FE_TONEAREST);
            std::feclearexcept(FE_ALL_EXCEPT);
            volatile double r = (tx.FPUCtrl == CTRL_FADD) ? (da + db) : (da - db);
            int exc = std::fetestexcept(FE_ALL_EXCEPT);
            uint64_t rbits = 0;
            double rv = r;
            std::memcpy(&rbits, &rv, sizeof(rbits));
            if (std::isnan(rv)) rbits = CANONICAL_QNAN64;
            uint8_t ifl = 0;
            if (exc & FE_INVALID)   ifl |= FLAG_NV;
            if (exc & FE_DIVBYZERO) ifl |= FLAG_DZ;
            if (exc & FE_OVERFLOW)  ifl |= FLAG_OF;
            if (exc & FE_UNDERFLOW) ifl |= FLAG_UF;
            if (exc & FE_INEXACT)   ifl |= FLAG_NX;
            if (out.result != rbits || out.fflags != ifl) {
                std::string why;
                if ((a.is_nan && !a.is_snan) || (b.is_nan && !b.is_snan)) {
                    why = "qNaN NV flag differs from IEEE-754";
                } else if (a.is_sub || b.is_sub) {
                    why = "Subnormal operand result/flags differ from IEEE-754";
                } else if ((out.result & 0x7FFFFFFFFFFFFFFFULL) == 0 && (rbits & 0x7FFFFFFFFFFFFFFFULL) == 0 && out.result != rbits) {
                    why = "Signed-zero sign differs from IEEE-754 RNE";
                } else if ((out.result != rbits) && ((rbits >> 52) & 0x7FF) == 0 && (rbits & 0x000FFFFFFFFFFFFFULL) != 0) {
                    why = "Gradual underflow subnormal result differs from IEEE-754";
                } else {
                    why = "Rounding / sticky / flags differ from IEEE-754 RNE";
                }
                record(why, rbits, ifl);
            }
        } else if (tx.FPUCtrl == CTRL_FMINMAX) {
            bool both_zero = (a.is_zero != 0) && (b.is_zero != 0);
            if (both_zero && a.sign != b.sign) {
                uint64_t exp_rv = (tx.Funct3 == 0) ? 0x8000000000000000ULL : 0x0000000000000000ULL;
                if (out.result != exp_rv) {
                    record("FMIN/FMAX(-0.0, +0.0) signed-zero ordering differs from RISC-V", exp_rv, 0);
                }
            }
            if (a.is_snan || b.is_snan) {
                if ((out.fflags & FLAG_NV) == 0) {
                    record("FMIN/FMAX with sNaN did not raise NV", out.result, FLAG_NV);
                }
            }
        } else if (tx.FPUCtrl == CTRL_FCMP && tx.Funct3 == 2) { // FEQ
            if ((a.is_snan || b.is_snan) && (out.fflags & FLAG_NV) == 0) {
                record("FEQ with sNaN did not raise NV", 0, FLAG_NV);
            }
        } else if (tx.FPUCtrl == CTRL_FCVT_F2I) {
            if (!a.is_nan && !a.is_inf && da == -2147483648.0 &&
                (out.result != 0xFFFFFFFF80000000ULL || (out.fflags & FLAG_NV))) {
                record("FCVT.F2I(-2^31) differs from exact RISC-V INT32_MIN (NV=0)",
                       0xFFFFFFFF80000000ULL, 0);
            }
        }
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

        std::string op_key = op_mnemonic_7(in_tx.FPUCtrl, in_tx.Funct3, 1);
        while (!op_key.empty() && op_key.back() == ' ') op_key.pop_back();

        check_ieee754_arch(in_tx, out_tx);

        std::ostringstream verdict;
        if (res_ok && flags_ok && lat_ok) {
            pass_count++;
            op_pass_counts[op_key]++;
            verdict << "PASS [exp=0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << exp.result
                    << " flg=" << flags_to_bin5(exp.fflags)
                    << " lat=" << std::dec << std::nouppercase << out_tx.latency_cycles << "c]";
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
            failures.push_back({
                in_tx.seq_id, out_tx.complete_cycle, op_key,
                in_tx.FPUCtrl, in_tx.Funct3, in_tx.fmt,
                fp_to_ieee64(a), fp_to_ieee64(b), in_tx.rs1_int,
                exp.result, exp.fflags, exp.expected_latency,
                out_tx.result, out_tx.fflags, out_tx.latency_cycles
            });
            std::cerr << "[CHECKER-FAIL] SEQ#" << in_tx.seq_id << " (" << op_key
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
//    - Fast-path ops: 1-cycle launch (done == start combinationally)
//    - Multi-cycle ops: 1-cycle start pulse, holds operands/controls stable
//      until done == 1 (matches FPU.json LAUNCH -> BUSY protocol)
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

            // Launch cycle: assert start=1 along with operands/controls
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

            // Verify operand/control pin stability while multi-cycle op is in flight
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
                // Note: During reset, fsm_done_reg/flags_reg/fsm_result_reg are cleared;
                // fast_path_active is 0 when start=0.
                checker.fail_count++;
                checker.protocol_fail_count++;
                out_verdict = "FAIL(Non-zero output during reset)";
            }
        }
        return out;
    }
};

// ============================================================================
// Aligned Cycle-by-Cycle Trace Logger -> verif/Execute/ACU_Core/ACU_Core.trace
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

    static std::string fmt_rs1(uint32_t v) {
        std::ostringstream oss;
        oss << "  rs1=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << v << "  ";
        return oss.str();
    }

    static std::string strip_pass_details(const std::string& verdict) {
        if (verdict.rfind("PASS", 0) == 0) return "PASS";
        return verdict;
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

        ofs << "=================================================================================================================================================\n";
        ofs << " ACU_Core CYCLE-COLLAPSED I/O & SEQUENCE TRACE LOG (Black-Box DV) | Test Seed: 0x"
            << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "=================================================================================================================================================\n";
        ofs << "   Cycle   |  SeqID   | Fmt |   Op    |    opA (Hex64)     |     opB / rs1      ||   result (Hex64)   | Flags | Event & Verdict\n";
        ofs << "-----------+----------+-----+---------+--------------------+--------------------++--------------------+-------+--------------------------------\n";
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
        const char* mnem = op_mnemonic_7(in_s.FPUCtrl, in_s.Funct3, active);
        const char* fmt_col = active ? (in_s.fmt ? "  D  " : "  S  ") : "  -  ";

        uint8_t ctrl = in_s.FPUCtrl & 0x1FU;
        bool uses_opA = active && (ctrl != CTRL_FMV_I2F && ctrl != CTRL_FCVT_I2F);
        bool uses_opB = active && (ctrl == CTRL_FADD || ctrl == CTRL_FSUB ||
                                   ctrl == CTRL_FSGNJ || ctrl == CTRL_FMINMAX || ctrl == CTRL_FCMP);
        bool uses_rs1 = active && (ctrl == CTRL_FMV_I2F || ctrl == CTRL_FCVT_I2F);

        const std::string dash18 = "        -         ";
        std::string col_a = uses_opA ? fmt_hex64(fp_to_ieee64(unpack_fp_data_t(in_s.opA))) : dash18;
        std::string col_b = uses_opB ? fmt_hex64(fp_to_ieee64(unpack_fp_data_t(in_s.opB)))
                          : (uses_rs1 ? fmt_rs1(in_s.rs1_int) : dash18);
        std::string col_r = (!rst && active && out_s.done) ? fmt_hex64(out_s.result) : dash18;
        std::string col_f = (!rst && active && out_s.done) ? flags_to_bin5(out_s.fflags) : "  -  ";

        std::ostringstream cols_ss;
        cols_ss << seq_str.str() << "|" << fmt_col << "| " << mnem << " | "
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
            std::string short_v = strip_pass_details(verdict);
            if (rst) {
                event_str = "DUT Reset asserted -> " + short_v;
            } else if (in_s.seq_id == 0) {
                event_str = "Idle bubble -> " + short_v;
            } else if (out_s.done) {
                if (new_launch) {
                    event_str = short_v + " (1c)";
                } else {
                    event_str = "COMPLETE (" + std::to_string(out_s.latency_cycles) + "c) -> " + short_v;
                }
            } else {
                event_str = (ctrl == CTRL_FCVT_I2F || ctrl == CTRL_FCVT_F2I)
                                ? "LAUNCH (2c reg)"
                                : "LAUNCH (IDLE -> EXEC)";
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
        ofs << "=================================================================================================================================================\n";
        ofs << " TRACE SUMMARY: Seed=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase
            << " | Total Cycles=" << total_cycles
            << " | Sequences Verified=" << chk.total_checked
            << " | Passed=" << chk.pass_count
            << " | Failed=" << chk.fail_count
            << " | Protocol Fails=" << chk.protocol_fail_count << "\n";
        ofs << "=================================================================================================================================================\n";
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
    const uint64_t max_cycles = 20000;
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

    // 4. Mid-flight asynchronous reset recovery test:
    //    Launch multi-cycle FADD -> advance IDLE->EXEC -> assert reset -> verify clean recovery
    {
        ACU_Core_Generator reset_gen;
        reset_gen.push_tx("RESET_ABORT", "Mid-flight aborted FADD", CTRL_FADD, 0,
                          fp_from_double(1.5), fp_from_double(2.5));
        // Cycle A: Launch FADD (align in IDLE, transitions IDLE -> EXEC on posedge)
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

        // Cycle B & C: Assert async reset while FSM is in EXEC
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

        // Post-reset recovery ops: multi-cycle FADD + fast-path FCLASS
        reset_gen.push_tx("POST_RESET", "Post-reset FADD 10.5 + 2.25", CTRL_FADD, 0,
                          fp_from_double(10.5), fp_from_double(2.25));
        reset_gen.push_tx("POST_RESET", "Post-reset FCLASS -Inf", CTRL_FMV_CLASS, 1,
                          fp_from_ieee64(0xFFF0000000000000ULL), fp_from_double(0.0));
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
    std::cout << " Passed (Spec Model)     : " << checker.pass_count << "\n";
    std::cout << " Failed (Spec Model)     : " << checker.fail_count << "\n";
    std::cout << " Protocol Failures       : " << checker.protocol_fail_count << "\n";
    std::cout << " IEEE-754 Arch Notes     : " << checker.arch_diffs.size() << " observed differences\n";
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
        std::cout << " First " << std::min<size_t>(15, checker.failures.size()) << " Spec Mismatches:\n";
        for (size_t i = 0; i < std::min<size_t>(15, checker.failures.size()); ++i) {
            const auto& f = checker.failures[i];
            std::cout << "   SEQ#" << f.seq_id << " (cyc " << f.cycle << ") " << f.op
                      << " A=0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << f.opA_hex
                      << " B=0x" << std::setw(16) << f.opB_hex
                      << " rs1=0x" << std::setw(8) << f.rs1_int
                      << " | exp=0x" << std::setw(16) << f.exp_res << "(" << flags_to_bin5(f.exp_flags) << "," << std::dec << f.exp_lat << "c)"
                      << " got=0x" << std::hex << std::setw(16) << f.got_res << "(" << flags_to_bin5(f.got_flags) << "," << std::dec << f.got_lat << "c)\n";
        }
    }
    if (!checker.arch_diffs.empty()) {
        std::cout << "--------------------------------------------------------\n";
        std::cout << " Sample IEEE-754 / RV32FD Arch Compliance Observations:\n";
        std::map<std::string, int> note_counts;
        for (const auto& d : checker.arch_diffs) note_counts[d.note]++;
        for (const auto& kv : note_counts) {
            std::cout << "   [" << kv.second << "x] " << kv.first << "\n";
        }
    }
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Trace File              : verif/Execute/ACU_Core/ACU_Core.trace\n";
    std::cout << "========================================================\n";

    return (checker.fail_count == 0 && checker.total_checked > 0) ? 0 : 1;
}
