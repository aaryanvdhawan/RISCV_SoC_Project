// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: FP_ExecCluster (Execute)
// Location: verif/Execute/FP_ExecCluster/FP_ExecCluster_tb.cpp
// Derived strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/FP_ExecCluster.json
//   - docs/RTL_Documentation.pdf
//
// Architecture:
//   1. FP_ExecCluster_Generator  : Directed + Corner + Arbitration + Speculation
//                                  + Negative/GIGO + Seeded Constrained-Random
//   2. FP_ExecCluster_Driver     : Drives DUT pins with unique active ROB IDs &
//                                  monotonic seq_id
//   3. FP_ExecCluster_InMonitor  : Strictly passive `const VFP_ExecCluster_dv*`
//      FP_ExecCluster_OutMonitor : Strictly passive `const VFP_ExecCluster_dv*`
//   4. FP_ExecCluster_Checker    : Independent 7-slot OoO shim, arbiter,
//                                  speculation, & IEEE-754 golden scoreboard
// ============================================================================

#include "VFP_ExecCluster_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "fp_golden.hpp"
#include "fp_types.hpp"
#include "trace_logger.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace dv::fp;

// ----------------------------------------------------------------------------
// Unified Subcore Slot Mapping (Spec Section 2 & Section 6)
//   Slots 0..1 : DIV_SQRT_Core (div_free[0..1] = subcore_free[5..6])
//   Slots 2..3 : FMA_Core      (fma_free[0..1] = subcore_free[3..4])
//   Slots 4..6 : ACU_Core      (acu_free[0..2] = subcore_free[0..2])
// ----------------------------------------------------------------------------
constexpr int NUM_SUB = 7;

enum class SubClass : uint8_t {
    NONE = 0,
    DIV  = 1,
    FMA  = 2,
    ACU  = 3
};

inline int slot_to_free_bit(int slot) {
    if (slot == 0) return 5;  // DIV0
    if (slot == 1) return 6;  // DIV1
    if (slot == 2) return 3;  // FMA0
    if (slot == 3) return 4;  // FMA1
    if (slot == 4) return 0;  // ACU0
    if (slot == 5) return 1;  // ACU1
    if (slot == 6) return 2;  // ACU2
    return -1;
}

inline bool is_slot_free_in_mask(uint8_t subcore_free, int slot) {
    int b = slot_to_free_bit(slot);
    if (b < 0) return false;
    return ((subcore_free >> b) & 1U) != 0;
}

inline const char* slot_name(int slot) {
    static constexpr const char* kNames[NUM_SUB] = {
        "S0:DIV0", "S1:DIV1", "S2:FMA0", "S3:FMA1", "S4:ACU0", "S5:ACU1", "S6:ACU2"
    };
    return (slot >= 0 && slot < NUM_SUB) ? kNames[slot] : "S?:????";
}

inline const char* slot_short(int slot) {
    static constexpr const char* kNames[NUM_SUB] = {
        "S0", "S1", "S2", "S3", "S4", "S5", "S6"
    };
    return (slot >= 0 && slot < NUM_SUB) ? kNames[slot] : "S?";
}

inline const char* slot_cov_name(int slot) {
    static constexpr const char* kNames[NUM_SUB] = {
        "slot/S0_DIV0", "slot/S1_DIV1", "slot/S2_FMA0", "slot/S3_FMA1",
        "slot/S4_ACU0", "slot/S5_ACU1", "slot/S6_ACU2"
    };
    return (slot >= 0 && slot < NUM_SUB) ? kNames[slot] : "slot/UNKNOWN";
}

inline SubClass classify_ctrl(uint8_t ctrl) {
    uint8_t c = ctrl & 0x1FU;
    if (c == CTRL_INVALID) return SubClass::NONE;
    if (c == CTRL_FMUL || ((c >> 2) & 0x7U) == 0x4U) return SubClass::FMA;
    if (c == CTRL_FDIV || c == CTRL_FSQRT) return SubClass::DIV;
    return SubClass::ACU;
}

inline bool is_documented_ctrl(uint8_t ctrl) {
    switch (ctrl & 0x1FU) {
        case CTRL_FADD:
        case CTRL_FSUB:
        case CTRL_FMUL:
        case CTRL_FDIV:
        case CTRL_FSGNJ:
        case CTRL_FMINMAX:
        case CTRL_FCVT_SD:
        case CTRL_FSQRT:
        case CTRL_FMADD:
        case CTRL_FMSUB:
        case CTRL_FNMSUB:
        case CTRL_FNMADD:
        case CTRL_FCMP:
        case CTRL_FCVT_F2I:
        case CTRL_FCVT_I2F:
        case CTRL_FMV_CLASS:
        case CTRL_FMV_I2F:
            return true;
        default:
            return false;
    }
}

inline int find_lowest_free_slot(SubClass cls, uint8_t subcore_free, int exclude_slot = -1) {
    int lo = 0, hi = -1;
    if (cls == SubClass::DIV)      { lo = 0; hi = 1; }
    else if (cls == SubClass::FMA) { lo = 2; hi = 3; }
    else if (cls == SubClass::ACU) { lo = 4; hi = 6; }
    for (int s = lo; s <= hi; ++s) {
        if (s == exclude_slot) continue;
        if (is_slot_free_in_mask(subcore_free, s)) return s;
    }
    return -1;
}

inline uint8_t popcount_u8(uint8_t v) {
    uint8_t c = 0;
    while (v) { c += (v & 1U); v >>= 1; }
    return c;
}

inline bool is_int_dest_op(uint8_t ctrl, uint8_t f3) {
    uint8_t c = ctrl & 0x1FU;
    if (c == CTRL_FCMP || c == CTRL_FCVT_F2I) return true;
    if (c == CTRL_FMV_CLASS && (f3 == 0 || f3 == 1)) return true;
    return false;
}

inline std::string pad_col(const std::string& s, size_t width) {
    if (s.size() >= width) return s.substr(0, width);
    return s + std::string(width - s.size(), ' ');
}

inline std::string trim_spaces(const char* s) {
    std::string out(s);
    while (!out.empty() && out.back() == ' ') out.pop_back();
    return out;
}

inline uint8_t hart_of_rob(uint8_t rob_idx) {
    return static_cast<uint8_t>((rob_idx >> 5) & 1U);
}

inline uint8_t frm_for_hart(uint8_t frm_in_h, uint8_t hart) {
    return static_cast<uint8_t>((frm_in_h >> ((hart & 1U) ? 3U : 0U)) & 0x7U);
}

inline uint8_t pack_frm_h(uint8_t frm_h0, uint8_t frm_h1) {
    return static_cast<uint8_t>(((frm_h1 & 0x7U) << 3) | (frm_h0 & 0x7U));
}

// ----------------------------------------------------------------------------
// Per-Port Request & Pin Snapshot Structs
// ----------------------------------------------------------------------------
struct PortReq {
    uint8_t  valid     = 0;
    uint8_t  fpu_ctrl  = CTRL_INVALID;
    uint8_t  funct3    = 0;
    uint8_t  fmt       = 0;
    uint8_t  rs2_subop = 0;
    uint64_t opA       = 0;
    uint64_t opB       = 0;
    uint64_t opC       = 0;  // Port 0 only
    uint32_t rs1_int   = 0;
    uint8_t  prd       = 0;
    uint8_t  rd_we     = 1;
    uint8_t  rd_is_int = 0;
    uint8_t  rob_idx   = 0;
    uint8_t  bmask     = 0;
    uint8_t  hart      = 0;
    bool     auto_rob  = true;
};

struct CycleCmd {
    uint8_t     reset              = 0;
    uint8_t     flush_hart         = 0;
    uint8_t     frm_in_h           = 0;  // {frm_h1[2:0], frm_h0[2:0]}
    uint8_t     br_resolve_valid   = 0;
    uint8_t     br_resolve_hart    = 0;
    uint8_t     br_resolve_mispred = 0;
    uint8_t     br_resolve_ckpt_id = 0;
    PortReq     p0{};
    PortReq     p1{};
    bool        wait_all_idle      = false;
    bool        wait_for_free      = false;
    std::string tag;
};

struct InPinSnapshot {
    uint64_t cycle              = 0;
    uint8_t  reset              = 0;
    uint8_t  flush_hart         = 0;
    uint8_t  frm_in_h           = 0;
    uint8_t  br_resolve_valid   = 0;
    uint8_t  br_resolve_hart    = 0;
    uint8_t  br_resolve_mispred = 0;
    uint8_t  br_resolve_ckpt_id = 0;
    uint8_t  subcore_free       = 0;
    PortReq  p0{};
    PortReq  p1{};
};

struct CdbLane {
    uint8_t  valid     = 0;
    uint64_t data      = 0;
    uint8_t  fflags    = 0;
    uint8_t  prd       = 0;
    uint8_t  rd_we     = 0;
    uint8_t  rd_is_int = 0;
    uint8_t  rob_idx   = 0;
};

struct OutPinSnapshot {
    uint64_t cycle        = 0;
    uint8_t  subcore_free = 0;
    uint8_t  acu_free_cnt = 0;
    uint8_t  fma_free_cnt = 0;
    uint8_t  div_free_cnt = 0;
    uint8_t  wb_fp_valid  = 0;
    CdbLane  cdb[2]{};
};

// Classify NegPolicy purely from observed pin values (zero coupling to Generator)
inline dv::NegPolicy classify_neg_policy(const PortReq& req, uint8_t frm_in_h, bool is_port1) {
    uint8_t c  = req.fpu_ctrl & 0x1FU;
    uint8_t f3 = req.funct3 & 0x7U;
    if (c == CTRL_INVALID) return dv::NegPolicy::DOC_ERROR;
    if (is_port1 && classify_ctrl(c) == SubClass::FMA) return dv::NegPolicy::DOC_ERROR;
    if (!is_documented_ctrl(c)) return dv::NegPolicy::PURE_GIGO;

    uint8_t hart   = hart_of_rob(req.rob_idx);
    uint8_t eff_rm = (f3 == RM_DYN) ? frm_for_hart(frm_in_h, hart) : f3;
    if (op_uses_rm(c) && (eff_rm == 5 || eff_rm == 6)) return dv::NegPolicy::PURE_GIGO;
    if (c == CTRL_FSGNJ && f3 >= 3)     return dv::NegPolicy::PURE_GIGO;
    if (c == CTRL_FMINMAX && f3 >= 2)   return dv::NegPolicy::PURE_GIGO;
    if (c == CTRL_FCMP && f3 >= 3)      return dv::NegPolicy::PURE_GIGO;
    if (c == CTRL_FMV_CLASS && f3 >= 2) return dv::NegPolicy::PURE_GIGO;

    // Documented NaN-boxing error fallback check
    bool unboxed = false;
    uint8_t src_fmt = (c == CTRL_FCVT_SD) ? (req.rs2_subop & 1U) : (req.fmt & 1U);
    if (!op_uses_rs1_int(c) && !(c == CTRL_FMV_CLASS && f3 == 0)) {
        if (src_fmt == 0 && (req.opA >> 32) != 0xFFFFFFFFULL) unboxed = true;
    }
    if (op_uses_opB(c) && (req.fmt & 1U) == 0 && (req.opB >> 32) != 0xFFFFFFFFULL) unboxed = true;
    if (!is_port1 && op_uses_opC(c) && (req.fmt & 1U) == 0 && (req.opC >> 32) != 0xFFFFFFFFULL) unboxed = true;
    if (unboxed) return dv::NegPolicy::DOC_ERROR;

    return dv::NegPolicy::NORMAL;
}

// ============================================================================
// 1. GENERATOR: Directed + Corner + Concurrency + CDB Arb + Speculation
//               + Negative/GIGO + Seeded Constrained-Random OoO Stress
// ============================================================================
class FP_ExecCluster_Generator {
public:
    std::queue<CycleCmd> cmd_queue;
    uint8_t              next_prd = 1;

    PortReq make_op(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint8_t rs2_sub,
                    uint64_t opA, uint64_t opB = 0, uint64_t opC = 0,
                    uint32_t rs1_int = 0, uint8_t bmask = 0, uint8_t rd_we = 1,
                    uint8_t hart = 0) {
        PortReq r{};
        r.valid     = 1;
        r.fpu_ctrl  = ctrl & 0x1FU;
        r.funct3    = f3 & 0x7U;
        r.fmt       = fmt & 1U;
        r.rs2_subop = rs2_sub & 1U;
        r.opA       = opA;
        r.opB       = opB;
        r.opC       = opC;
        r.rs1_int   = rs1_int;
        r.rd_is_int = is_int_dest_op(ctrl, f3) ? 1U : 0U;
        r.prd       = r.rd_is_int ? static_cast<uint8_t>(next_prd & 0x7FU)
                                  : static_cast<uint8_t>(next_prd & 0x3FU);
        next_prd    = static_cast<uint8_t>((next_prd + 1U) & 0x7FU);
        if (next_prd == 0) next_prd = 1;
        r.rd_we     = rd_we & 1U;
        r.bmask     = bmask & 0xFU;
        r.hart      = hart & 1U;
        r.auto_rob  = true;
        return r;
    }

    void push_single_p0(const PortReq& p0, uint8_t frm = RM_RNE, bool wait_idle = false,
                        const std::string& tag = "") {
        CycleCmd c{};
        c.frm_in_h      = pack_frm_h(frm, frm);
        c.p0            = p0;
        c.wait_all_idle = wait_idle;
        c.wait_for_free = !wait_idle;
        c.tag           = tag;
        cmd_queue.push(c);
    }

    void push_single_p1(const PortReq& p1, uint8_t frm = RM_RNE, bool wait_idle = false,
                        const std::string& tag = "") {
        CycleCmd c{};
        c.frm_in_h      = pack_frm_h(frm, frm);
        c.p1            = p1;
        c.wait_all_idle = wait_idle;
        c.wait_for_free = !wait_idle;
        c.tag           = tag;
        cmd_queue.push(c);
    }

    void push_dual(const PortReq& p0, const PortReq& p1, uint8_t frm = RM_RNE,
                   bool wait_idle = false, const std::string& tag = "") {
        CycleCmd c{};
        c.frm_in_h      = pack_frm_h(frm, frm);
        c.p0            = p0;
        c.p1            = p1;
        c.wait_all_idle = wait_idle;
        c.wait_for_free = !wait_idle;
        c.tag           = tag;
        cmd_queue.push(c);
    }

    void push_dual_frmh(const PortReq& p0, const PortReq& p1, uint8_t frm_h0, uint8_t frm_h1,
                        bool wait_idle = false, const std::string& tag = "") {
        CycleCmd c{};
        c.frm_in_h      = pack_frm_h(frm_h0, frm_h1);
        c.p0            = p0;
        c.p1            = p1;
        c.wait_all_idle = wait_idle;
        c.wait_for_free = !wait_idle;
        c.tag           = tag;
        cmd_queue.push(c);
    }

    void push_idle(int cycles, bool wait_idle_first = false) {
        for (int i = 0; i < cycles; ++i) {
            CycleCmd c{};
            c.wait_all_idle = (i == 0 && wait_idle_first);
            cmd_queue.push(c);
        }
    }

    void generate_phase1_directed_ops() {
        const uint64_t f32_p0   = nanbox32(0x00000000U);
        const uint64_t f32_n0   = nanbox32(0x80000000U);
        const uint64_t f32_1    = float_to_nanbox(1.5f);
        const uint64_t f32_2    = float_to_nanbox(-2.25f);
        const uint64_t f32_3    = float_to_nanbox(3.75f);
        const uint64_t f32_inf  = nanbox32(0x7F800000U);
        const uint64_t f32_ninf = nanbox32(0xFF800000U);
        const uint64_t f32_qnan = nanbox32(0x7FC00000U);
        const uint64_t f32_snan = nanbox32(0x7F800001U);
        const uint64_t f32_sub  = nanbox32(0x00000005U);
        const uint64_t f32_max  = nanbox32(0x7F7FFFFFU);

        const uint64_t f64_p0   = 0x0000000000000000ULL;
        const uint64_t f64_n0   = 0x8000000000000000ULL;
        const uint64_t f64_1    = double_to_bits(1.5);
        const uint64_t f64_2    = double_to_bits(-2.25);
        const uint64_t f64_3    = double_to_bits(3.75);
        const uint64_t f64_inf  = 0x7FF0000000000000ULL;
        const uint64_t f64_ninf = 0xFFF0000000000000ULL;
        const uint64_t f64_qnan = 0x7FF8000000000000ULL;
        const uint64_t f64_snan = 0x7FF0000000000001ULL;
        const uint64_t f64_sub  = 0x0000000000000007ULL;
        const uint64_t f64_max  = 0x7FEFFFFFFFFFFFFFULL;

        // FADD / FSUB (SP & DP, P0 & P1, corners, overflow, cancellation, Inf/NaN)
        push_single_p0(make_op(CTRL_FADD, RM_RNE, 0, 0, f32_1, f32_2), RM_RNE, true, "DIR_FADD_S");
        push_single_p1(make_op(CTRL_FSUB, RM_RDN, 0, 0, f32_1, f32_1), RM_RNE, false, "DIR_FSUB_S_CANCEL");
        push_single_p0(make_op(CTRL_FADD, RM_RUP, 0, 0, f32_max, f32_max), RM_RNE, false, "DIR_FADD_S_OVF");
        push_single_p1(make_op(CTRL_FADD, RM_RNE, 0, 0, f32_inf, f32_ninf), RM_RNE, false, "DIR_FADD_S_INFNV");
        push_single_p0(make_op(CTRL_FADD, RM_RNE, 1, 0, f64_1, f64_2), RM_RNE, false, "DIR_FADD_D");
        push_single_p1(make_op(CTRL_FSUB, RM_RTZ, 1, 0, f64_max, f64_2), RM_RNE, false, "DIR_FSUB_D");
        push_single_p0(make_op(CTRL_FADD, RM_RMM, 1, 0, f64_sub, f64_sub), RM_RNE, false, "DIR_FADD_D_SUB");
        push_single_p1(make_op(CTRL_FADD, RM_DYN, 1, 0, f64_1, f64_snan), RM_RDN, false, "DIR_FADD_D_SNAN");

        // FSGNJ / FSGNJN / FSGNJX (SP & DP)
        for (uint8_t f3 = 0; f3 < 3; ++f3) {
            push_single_p0(make_op(CTRL_FSGNJ, f3, 0, 0, f32_1, f32_2), RM_RNE, false, "DIR_FSGNJ_S");
            push_single_p1(make_op(CTRL_FSGNJ, f3, 1, 0, f64_n0, f64_p0), RM_RNE, false, "DIR_FSGNJ_D");
        }

        // FMIN / FMAX (SP & DP, +0/-0, NaN, sNaN)
        push_single_p0(make_op(CTRL_FMINMAX, 0, 0, 0, f32_p0, f32_n0), RM_RNE, false, "DIR_FMIN_S_Z");
        push_single_p1(make_op(CTRL_FMINMAX, 1, 0, 0, f32_p0, f32_n0), RM_RNE, false, "DIR_FMAX_S_Z");
        push_single_p0(make_op(CTRL_FMINMAX, 0, 1, 0, f64_qnan, f64_1), RM_RNE, false, "DIR_FMIN_D_NAN");
        push_single_p1(make_op(CTRL_FMINMAX, 1, 1, 0, f64_snan, f64_qnan), RM_RNE, false, "DIR_FMAX_D_SNAN");

        // FCVT.S.D & FCVT.D.S (normal, subnormal, underflow, overflow)
        push_single_p0(make_op(CTRL_FCVT_SD, RM_RNE, 0, 1, f64_1), RM_RNE, false, "DIR_FCVT_SD_NORM");
        push_single_p1(make_op(CTRL_FCVT_SD, RM_RNE, 0, 1, double_to_bits(1e-40)), RM_RNE, false, "DIR_FCVT_SD_SUB");
        push_single_p0(make_op(CTRL_FCVT_SD, RM_RTZ, 0, 1, f64_max), RM_RNE, false, "DIR_FCVT_SD_OVF");
        push_single_p1(make_op(CTRL_FCVT_SD, RM_RNE, 1, 0, f32_sub), RM_RNE, false, "DIR_FCVT_DS_SUB");
        push_single_p0(make_op(CTRL_FCVT_SD, RM_RNE, 1, 0, f32_1), RM_RNE, false, "DIR_FCVT_DS_NORM");

        // FCMP (FLE, FLT, FEQ; SP & DP; -0 == +0; qNaN/sNaN)
        for (uint8_t f3 = 0; f3 < 3; ++f3) {
            push_single_p0(make_op(CTRL_FCMP, f3, 0, 0, f32_p0, f32_n0), RM_RNE, false, "DIR_FCMP_S_Z");
            push_single_p1(make_op(CTRL_FCMP, f3, 1, 0, f64_1, f64_qnan), RM_RNE, false, "DIR_FCMP_D_NAN");
            push_single_p0(make_op(CTRL_FCMP, f3, 1, 0, f64_2, f64_1), RM_RNE, false, "DIR_FCMP_D");
        }

        // FCVT.W/WU.S/D (signed/unsigned, saturation, NaN, Inf)
        push_single_p0(make_op(CTRL_FCVT_F2I, RM_RNE, 0, 0, f32_1), RM_RNE, false, "DIR_F2I_WS");
        push_single_p1(make_op(CTRL_FCVT_F2I, RM_RTZ, 0, 1, f32_2), RM_RNE, false, "DIR_F2I_WUS_NEG");
        push_single_p0(make_op(CTRL_FCVT_F2I, RM_RNE, 1, 0, f64_inf), RM_RNE, false, "DIR_F2I_WD_INF");
        push_single_p1(make_op(CTRL_FCVT_F2I, RM_RNE, 1, 1, f64_qnan), RM_RNE, false, "DIR_F2I_WUD_NAN");
        push_single_p0(make_op(CTRL_FCVT_F2I, RM_RDN, 1, 0, double_to_bits(-2147483649.0)), RM_RNE, false, "DIR_F2I_WD_SMIN");

        // FCVT.S/D.W/WU
        push_single_p0(make_op(CTRL_FCVT_I2F, RM_RNE, 0, 0, 0, 0, 0, 0x80000000U), RM_RNE, false, "DIR_I2F_SW");
        push_single_p1(make_op(CTRL_FCVT_I2F, RM_RUP, 0, 1, 0, 0, 0, 0xFFFFFFFFU), RM_RNE, false, "DIR_I2F_SWU");
        push_single_p0(make_op(CTRL_FCVT_I2F, RM_RNE, 1, 0, 0, 0, 0, 0x7FFFFFFFU), RM_RNE, false, "DIR_I2F_DW");
        push_single_p1(make_op(CTRL_FCVT_I2F, RM_RNE, 1, 1, 0, 0, 0, 0x00000000U), RM_RNE, false, "DIR_I2F_DWU_0");

        // FMV.X.W (including non-NaN-boxed upper 32b!), FMV.W.X, FCLASS (all 10 classes)
        push_single_p0(make_op(CTRL_FMV_CLASS, 0, 0, 0, 0x1234567880001234ULL), RM_RNE, false, "DIR_FMV_XW_UNBOX");
        push_single_p1(make_op(CTRL_FMV_I2F, 0, 0, 0, 0, 0, 0, 0xDEADBEEFU), RM_RNE, false, "DIR_FMV_WX");
        const std::array<uint64_t, 10> cls64 = {
            f64_ninf, f64_2, 0x8000000000000001ULL, f64_n0, f64_p0,
            f64_sub, f64_1, f64_inf, f64_snan, f64_qnan
        };
        for (size_t i = 0; i < cls64.size(); ++i) {
            if (i % 2 == 0) push_single_p0(make_op(CTRL_FMV_CLASS, 1, 1, 0, cls64[i]), RM_RNE, false, "DIR_FCLASS_D");
            else            push_single_p1(make_op(CTRL_FMV_CLASS, 1, 1, 0, cls64[i]), RM_RNE, false, "DIR_FCLASS_D");
        }
        push_single_p0(make_op(CTRL_FMV_CLASS, 1, 0, 0, f32_sub), RM_RNE, false, "DIR_FCLASS_S_SUB");
        push_single_p1(make_op(CTRL_FMV_CLASS, 1, 0, 0, f32_snan), RM_RNE, false, "DIR_FCLASS_S_SNAN");

        // FMA_Core ops (Port 0): FMUL, FMADD, FMSUB, FNMSUB, FNMADD (SP & DP, fast & 10c)
        const uint8_t fma_ops[5] = {CTRL_FMUL, CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD};
        for (uint8_t op : fma_ops) {
            push_single_p0(make_op(op, RM_RNE, 0, 0, f32_1, f32_2, f32_3), RM_RNE, false, "DIR_FMA_S");
            push_single_p0(make_op(op, RM_DYN, 1, 0, f64_1, f64_2, f64_3), RM_RMM, false, "DIR_FMA_D");
        }
        // FMA special paths (0*Inf -> NV, Inf-Inf -> NV, 0*x+c)
        push_single_p0(make_op(CTRL_FMUL,  RM_RNE, 0, 0, f32_p0, f32_inf), RM_RNE, false, "DIR_FMUL_0INF");
        push_single_p0(make_op(CTRL_FMADD, RM_RNE, 1, 0, f64_inf, f64_1, f64_ninf), RM_RNE, false, "DIR_FMADD_INFNV");
        push_single_p0(make_op(CTRL_FMADD, RM_RNE, 1, 0, f64_p0, f64_1, f64_2), RM_RNE, false, "DIR_FMADD_0C");

        // DIV_SQRT_Core ops (P0 & P1): FDIV, FSQRT (SP & DP, normal, DZ, NV, subnormal)
        push_single_p0(make_op(CTRL_FDIV,  RM_RNE, 0, 0, f32_3, f32_1), RM_RNE, false, "DIR_FDIV_S");
        push_single_p1(make_op(CTRL_FDIV,  RM_RNE, 1, 0, f64_3, f64_2), RM_RNE, false, "DIR_FDIV_D");
        push_single_p0(make_op(CTRL_FDIV,  RM_RNE, 0, 0, f32_1, f32_p0), RM_RNE, false, "DIR_FDIV_DZ");
        push_single_p1(make_op(CTRL_FDIV,  RM_RNE, 1, 0, f64_p0, f64_n0), RM_RNE, false, "DIR_FDIV_00");
        push_single_p0(make_op(CTRL_FSQRT, RM_RNE, 0, 0, f32_3), RM_RNE, false, "DIR_FSQRT_S");
        push_single_p1(make_op(CTRL_FSQRT, RM_DYN, 1, 0, f64_3), RM_RDN, false, "DIR_FSQRT_D");
        push_single_p0(make_op(CTRL_FSQRT, RM_RNE, 0, 0, f32_2), RM_RNE, false, "DIR_FSQRT_NEG");
        push_single_p1(make_op(CTRL_FSQRT, RM_RNE, 1, 0, f64_n0), RM_RNE, false, "DIR_FSQRT_N0");

        // Dynamic RM sweep across all 5 valid frm_in values + rd_we=0 check
        for (uint8_t rm = 0; rm <= 4; ++rm) {
            PortReq r = make_op(CTRL_FADD, RM_DYN, 0, 0, float_to_nanbox(1.0f), float_to_nanbox(1e-7f),
                                0, 0, 0, (rm == 4) ? 0U : 1U);
            push_single_p0(r, rm, false, "DIR_DYN_RM");
        }
    }

    void generate_phase2_concurrency_and_dual_issue() {
        const uint64_t a32 = float_to_nanbox(3.25f), b32 = float_to_nanbox(1.75f), c32 = float_to_nanbox(-0.5f);
        const uint64_t a64 = double_to_bits(7.125),  b64 = double_to_bits(2.375),  c64 = double_to_bits(-1.25);

        // Dual ACU + 3rd ACU filling all 3 ACUs
        push_dual(make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32), RM_RNE, true, "DUAL_ACU_01");
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FADD, RM_RNE, 1, 0, a64, b64);
            c.tag = "FILL_ACU_2";
            cmd_queue.push(c);
        }

        // Dual DIV filling both DIV_SQRT cores concurrently
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FSQRT, RM_RNE, 0, 0, a32), RM_RNE, true, "DUAL_DIV_01");

        // Cross-class dual issue: FMA+ACU, FMA+DIV, DIV+ACU, ACU+DIV
        push_dual(make_op(CTRL_FMADD, RM_RNE, 0, 0, a32, b32, c32),
                  make_op(CTRL_FADD,  RM_RNE, 0, 0, a32, b32), RM_RNE, true, "DUAL_FMA_ACU");
        push_dual(make_op(CTRL_FMUL,  RM_RNE, 1, 0, a64, b64),
                  make_op(CTRL_FDIV,  RM_RNE, 0, 0, a32, b32), RM_RNE, true, "DUAL_FMA_DIV");
        push_dual(make_op(CTRL_FDIV,  RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FSGNJ, 2,      0, 0, a32, b32), RM_RNE, true, "DUAL_DIV_ACU");
        push_dual(make_op(CTRL_FCMP,  1,      1, 0, a64, b64),
                  make_op(CTRL_FSQRT, RM_RNE, 0, 0, a32),      RM_RNE, true, "DUAL_ACU_DIV");

        // Fill ALL 7 subcores simultaneously (2 DIV + 2 FMA + 3 ACU) -> subcore_free == 0x00!
        push_dual(make_op(CTRL_FDIV,  RM_RNE, 1, 0, a64, b64),
                  make_op(CTRL_FDIV,  RM_RNE, 1, 0, b64, a64), RM_RNE, true, "ALL7_DIV01");
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64);
            c.p1  = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64);
            c.tag = "ALL7_FMA0_ACU0";
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMSUB, RM_RNE, 1, 0, b64, c64, a64);
            c.p1  = make_op(CTRL_FSUB,  RM_RNE, 1, 0, a64, b64);
            c.tag = "ALL7_FMA1_ACU1";
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, c32);
            c.tag = "ALL7_ACU2";
            cmd_queue.push(c);
        }

        // Lowest-index slot reuse: ACU0=fast FSGNJ (1c), ACU1=slow FADD, ACU2=slow FADD -> ACU0 frees first -> new ACU takes ACU0
        push_dual(make_op(CTRL_FSGNJ, 0, 0, 0, a32, b32),
                  make_op(CTRL_FADD, RM_RNE, 1, 0, a64, b64), RM_RNE, true, "REUSE_ACU0_FAST");
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FSUB, RM_RNE, 1, 0, a64, b64);
            c.tag = "REUSE_ACU2_SLOW";
            cmd_queue.push(c);
        }
        push_idle(3);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMV_I2F, 0, 0, 0, 0, 0, 0, 0x3F800000U);
            c.tag = "REUSE_ACU0_REALLOC";
            cmd_queue.push(c);
        }
    }

    void generate_phase3_cdb_arbitration() {
        const uint64_t a32 = float_to_nanbox(5.5f), b32 = float_to_nanbox(2.25f), c32 = float_to_nanbox(1.125f);
        const uint64_t a64 = double_to_bits(13.5),  b64 = double_to_bits(3.25),   c64 = double_to_bits(0.75);

        // 1) 3-way ACU collision in FP_SKID (all 3 ACUs arrive simultaneously!)
        // Cycle 0: P0=FADD(7c), P1=FSUB(7c) -> land in SKID at T+8
        // Cycle 6: P0=FSGNJ(1c) on ACU2     -> lands in SKID at T+8
        push_dual(make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32), RM_RNE, true, "ARB3_ACU01");
        push_idle(5);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FSGNJ, 0, 0, 0, a32, b32);
            c.tag = "ARB3_ACU2";
            cmd_queue.push(c);
        }

        // 2) Full 7-slot simultaneous CDB collision!
        // Latencies from launch to SKID:
        //   FDIV.S (19c) -> launch at t=0  (DIV0, DIV1)
        //   FMA    (10c) -> launch at t=9  (FMA0), t=10 (FMA1) -- or fast FMA(1c) at t=18!
        //   ACU    (7c / 1c) -> launch FADD(7c) at t=12, FSGNJ(1c) at t=18!
        // Let's launch FDIV.S(19c) on DIV0 & DIV1 at t=0:
        //   t=0 : P0=FDIV.S (DIV0, 19c), P1=FDIV.S (DIV1, 19c)
        //   t=9 : P0=FMADD.D (FMA0, 10c)
        //   t=12: P0=FADD.D (ACU0, 7c),  P1=FSUB.D (ACU1, 7c)
        //   t=18: P0=FMUL.S (FMA1, 0*Inf fast 1c!), P1=FSGNJ.S (ACU2, 1c!)
        // All 7 slots hit FP_SKID around t=19..20, forcing 4 consecutive CDB arbitration cycles!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32), RM_RNE, true, "ARB7_T0_DIV01");
        push_idle(8);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64);
            c.tag = "ARB7_T9_FMA0";
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FADD, RM_RNE, 1, 0, a64, b64);
            c.p1  = make_op(CTRL_FSUB, RM_RNE, 1, 0, a64, b64);
            c.tag = "ARB7_T12_ACU01";
            cmd_queue.push(c);
        }
        push_idle(5);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMUL,  RM_RNE, 0, 0, nanbox32(0), nanbox32(0x7F800000U)); // 1c fast FMA
            c.p1  = make_op(CTRL_FSGNJ, 1,      0, 0, a32, b32);                            // 1c fast ACU
            c.tag = "ARB7_T18_FMA1_ACU2";
            cmd_queue.push(c);
        }

        // 3) Mixed FMA + ACU collision (FMA0, FMA1, ACU0, ACU1 all in SKID simultaneously)
        // t=0: P0=FMADD.S(10c), P1=FSQRT.S(17c) -> also brings DIV0!
        push_dual(make_op(CTRL_FMADD, RM_RNE, 0, 0, a32, b32, c32),
                  make_op(CTRL_FSQRT, RM_RNE, 0, 0, a32), RM_RNE, true, "ARBM_T0");
        push_idle(2);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32);
            c.p1  = make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32);
            c.tag = "ARBM_T3_ACU01";
            cmd_queue.push(c);
        }
        push_idle(5);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMUL, RM_RNE, 0, 0, nanbox32(0), a32);  // 1c fast FMA1
            c.p1  = make_op(CTRL_FMV_I2F, 0, 0, 0, 0, 0, 0, 0x40000000U); // 1c fast ACU2
            c.tag = "ARBM_T9_FMA1_ACU2";
            cmd_queue.push(c);
        }
    }

    void generate_phase3b_cdb_port1_fp_only() {
        const uint64_t a32 = float_to_nanbox(5.5f), b32 = float_to_nanbox(2.25f), c32 = float_to_nanbox(1.125f);
        const uint64_t a64 = double_to_bits(13.5),  b64 = double_to_bits(3.25),   c64 = double_to_bits(0.75);

        // 3B.1: Dual 1-cycle INT-dest collision (ACU0[INT] + ACU1[INT])
        // Must serialize over 2 cycles on CDB0 with CDB1 idle!
        push_dual(make_op(CTRL_FMV_CLASS, 0, 0, 0, a32),
                  make_op(CTRL_FMV_CLASS, 1, 0, 0, b32), RM_RNE, true, "P1FP_DUAL_INT_1C");

        // Also dual INT-dest with FCMP & FCVT.W.S/FCVT.WU.D & rd_we=0 on INT-dest
        push_dual(make_op(CTRL_FCMP, 2, 0, 0, a32, a32),
                  make_op(CTRL_FCMP, 1, 1, 0, b64, a64), RM_RNE, true, "P1FP_DUAL_FCMP");
        push_dual(make_op(CTRL_FCVT_F2I, RM_RNE, 0, 0, a32),
                  make_op(CTRL_FCVT_F2I, RM_RTZ, 1, 1, a64), RM_RNE, true, "P1FP_DUAL_F2I");
        push_dual(make_op(CTRL_FMV_CLASS, 0, 0, 0, a32, 0, 0, 0, 0, /*rd_we=*/0),
                  make_op(CTRL_FMV_CLASS, 1, 1, 0, a64, 0, 0, 0, 0, /*rd_we=*/0),
                  RM_RNE, true, "P1FP_DUAL_INT_WE0");

        // 3B.2: INT-dest on Port 0 + FP-dest on Port 1 (ACU0[INT] + ACU1[FP])
        // Must retire CONCURRENTLY: CDB0=ACU0[INT], CDB1=ACU1[FP]!
        push_dual(make_op(CTRL_FMV_CLASS, 0, 0, 0, a32),
                  make_op(CTRL_FSGNJ,     0, 0, 0, a32, b32), RM_RNE, true, "P1FP_INT0_FP1_1C");
        push_dual(make_op(CTRL_FCVT_F2I, RM_RNE, 0, 0, a32),
                  make_op(CTRL_FCVT_I2F, RM_RNE, 0, 0, 0, 0, 0, 42), RM_RNE, true, "P1FP_INT0_FP1_4C");

        // 3B.3: Port 1 SKIPS intermediate INT-dest slot: ACU0[INT], ACU1[INT], ACU2[FP]
        // t=0: P0=FCVT.W.S (ACU0, 4c, INT), P1=FCVT.WU.S (ACU1, 4c, INT) -> SKID at t=5
        // t=3: P0=FSGNJ.S  (ACU2, 1c, FP)                                -> SKID at t=5
        // Expected: t=5 -> CDB0=ACU0[INT], CDB1=ACU2[FP] (skipping ACU1!); t=6 -> CDB0=ACU1[INT]
        push_dual(make_op(CTRL_FCVT_F2I, RM_RNE, 0, 0, a32),
                  make_op(CTRL_FCVT_F2I, RM_RNE, 0, 1, b32), RM_RNE, true, "P1FP_SKIP_ACU01_INT");
        push_idle(2);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FSGNJ, 2, 0, 0, a32, b32);
            c.tag = "P1FP_SKIP_ACU2_FP";
            cmd_queue.push(c);
        }

        // 3B.4: Higher-priority FP-dest + lower-priority INT-dest ONLY -> CDB1 MUST stay idle!
        // Case A: ACU0[FP] + ACU1[INT]
        push_dual(make_op(CTRL_FSGNJ,     1, 0, 0, a32, b32),
                  make_op(CTRL_FMV_CLASS, 1, 1, 0, a64), RM_RNE, true, "P1FP_ACU0FP_ACU1INT");
        // Case B: FMA0[FP, 1c fast] + ACU0[INT, 1c fast]
        push_dual(make_op(CTRL_FMUL,      RM_RNE, 0, 0, nanbox32(0), nanbox32(0x7F800000U)),
                  make_op(CTRL_FMV_CLASS, 0,      0, 0, a32), RM_RNE, true, "P1FP_FMA0FP_ACU0INT");
        // Case C: DIV0[FP, 1c fast] + ACU0[INT, 1c fast]
        push_dual(make_op(CTRL_FDIV,      RM_RNE, 0, 0, a32, nanbox32(0)),
                  make_op(CTRL_FMV_CLASS, 1,      0, 0, b32), RM_RNE, true, "P1FP_DIV0FP_ACU0INT");

        // 3B.5: Higher-priority FP-dest (DIV0 / FMA0) + intermediate ACU0[INT] + lower ACU1[FP]
        // Port 1 must skip ACU0[INT] and grant ACU1[FP] alongside DIV0/FMA0 on CDB0!
        // Case A: DIV0[FP, 19c] at t=0; ACU0[INT, 1c] + ACU1[FP, 1c] at t=18 -> all 3 in SKID at t=20
        push_single_p0(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32), RM_RNE, true, "P1FP_DIV_SKIP_T0");
        push_idle(17);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMV_CLASS, 0, 0, 0, a32);      // ACU0[INT]
            c.p1  = make_op(CTRL_FSGNJ,     0, 0, 0, a32, b32); // ACU1[FP]
            c.tag = "P1FP_DIV_SKIP_T18";
            cmd_queue.push(c);
        }
        // Case B: FMA0[FP, 10c] at t=0; ACU0[INT, 1c] + ACU1[FP, 1c] at t=9 -> all 3 in SKID at t=11
        push_single_p0(make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64), RM_RNE, true, "P1FP_FMA_SKIP_T0");
        push_idle(8);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMV_CLASS, 1, 1, 0, a64);                // ACU0[INT]
            c.p1  = make_op(CTRL_FMV_I2F,   0, 0, 0, 0, 0, 0, 0x3F800000U); // ACU1[FP]
            c.tag = "P1FP_FMA_SKIP_T9";
            cmd_queue.push(c);
        }

        // 3B.6: 3-way ALL-INT collision (ACU0[INT], ACU1[INT], ACU2[INT]) -> 3 consecutive CDB0 cycles!
        push_dual(make_op(CTRL_FCVT_F2I, RM_RNE, 0, 0, a32),
                  make_op(CTRL_FCVT_F2I, RM_RNE, 0, 1, b32), RM_RNE, true, "P1FP_3INT_ACU01");
        push_idle(2);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMV_CLASS, 0, 0, 0, a32);
            c.tag = "P1FP_3INT_ACU2";
            cmd_queue.push(c);
        }

        // 3B.7: Full 7-slot mixed FP + 3x INT collision:
        // t=0 : DIV0[FP,19c], DIV1[FP,19c] -> SKID t=20
        // t=9 : FMA0[FP,10c]               -> SKID t=20
        // t=15: ACU0[INT,4c], ACU1[INT,4c] -> SKID t=20
        // t=18: FMA1[FP,1c],  ACU2[INT,1c] -> SKID t=20
        // Drains over 5 cycles: (DIV0,DIV1) -> (FMA0,FMA1) -> (ACU0,-) -> (ACU1,-) -> (ACU2,-)
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32), RM_RNE, true, "P1FP_7MIX_T0_DIV");
        push_idle(8);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64);
            c.tag = "P1FP_7MIX_T9_FMA0";
            cmd_queue.push(c);
        }
        push_idle(5);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FCVT_F2I, RM_RNE, 0, 0, a32);
            c.p1  = make_op(CTRL_FCVT_F2I, RM_RNE, 1, 1, a64);
            c.tag = "P1FP_7MIX_T15_ACU01_INT";
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMUL,      RM_RNE, 0, 0, nanbox32(0), nanbox32(0x7F800000U)); // FMA1[FP,1c]
            c.p1  = make_op(CTRL_FMV_CLASS, 1,      0, 0, b32);                                // ACU2[INT,1c]
            c.tag = "P1FP_7MIX_T18_FMA1_ACU2";
            cmd_queue.push(c);
        }

        // 3B.8: Speculative squash (br_resolve_mispred & flush_hart) of INT-dest slot held in FP_SKID!
        // Case A: br_resolve_mispred kills ACU1[INT] on t=3 after ACU0[INT] took CDB0 on t=2
        push_dual(make_op(CTRL_FMV_CLASS, 0, 0, 0, a32, 0, 0, 0, 0b0000),
                  make_op(CTRL_FMV_CLASS, 1, 0, 0, b32, 0, 0, 0, 0b0100), RM_RNE, true, "P1FP_SKID_MISPRED_SETUP");
        push_idle(2); // t=1: LAUNCH, t=2: CDB0=ACU0, ACU1 held in FP_SKID
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 2; // squashes ACU1[INT] while held in FP_SKID!
            c.tag = "P1FP_SKID_MISPRED_KILL";
            cmd_queue.push(c);
        }
        // Case B: flush_hart kills ACU1[INT] on t=3 after ACU0[INT] took CDB0 on t=2
        push_dual(make_op(CTRL_FMV_CLASS, 0, 0, 0, a32),
                  make_op(CTRL_FMV_CLASS, 1, 0, 0, b32), RM_RNE, true, "P1FP_SKID_FLUSH_SETUP");
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart = 0x1U;
            c.tag        = "P1FP_SKID_FLUSH_KILL";
            cmd_queue.push(c);
        }
    }

    void generate_phase4_speculation_flush_reset() {
        const uint64_t a32 = float_to_nanbox(6.5f), b32 = float_to_nanbox(1.25f), c32 = float_to_nanbox(0.5f);
        const uint64_t a64 = double_to_bits(11.0),  b64 = double_to_bits(3.0),    c64 = double_to_bits(2.0);

        // 1) Launch-cycle flush_hart gate (must NOT allocate any slot)
        {
            CycleCmd c{};
            c.wait_all_idle = true;
            c.flush_hart    = 0x3U;
            c.p0            = make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64);
            c.p1            = make_op(CTRL_FADD, RM_RNE, 1, 0, a64, b64);
            c.tag           = "SPEC_FLUSH_AT_LAUNCH";
            cmd_queue.push(c);
        }

        // 2) Launch-cycle br_resolve_mispred gate (P0 squashed, P1 survives!)
        {
            CycleCmd c{};
            c.wait_all_idle      = true;
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 2;
            c.p0 = make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64, 0, 0, 0b0100); // squashed!
            c.p1 = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0011); // survives!
            c.tag = "SPEC_BR_MISPRED_AT_LAUNCH";
            cmd_queue.push(c);
        }

        // 3) Kill in FP_LAUNCH (cycle T+1): FDIV.D must reclaim IMMEDIATELY on T+2!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64, 0, 0, 0b0001),
                  make_op(CTRL_FDIV, RM_RNE, 1, 0, b64, a64, 0, 0, 0b0010), RM_RNE, true, "SPEC_LAUNCH_KILL_SETUP");
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 0; // kills DIV0 in FP_LAUNCH; DIV1 survives!
            c.tag = "SPEC_BR_KILL_IN_FP_LAUNCH";
            cmd_queue.push(c);
        }

        // 4) flush_hart in FP_LAUNCH (cycle T+1): both slots reclaim immediately on T+2!
        push_dual(make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64),
                  make_op(CTRL_FSQRT, RM_RNE, 1, 0, a64), RM_RNE, true, "SPEC_FLUSH_LAUNCH_SETUP");
        {
            CycleCmd c{};
            c.flush_hart = 0x3U;
            c.tag        = "SPEC_FLUSH_IN_FP_LAUNCH";
            cmd_queue.push(c);
        }

        // 5) Selective branch mispred in FP_BUSY (some ops killed, some survive)
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0101), // killed by ckpt 2
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0b1001), // survives ckpt 2
                  RM_RNE, true, "SPEC_BUSY_MIX_DIV");
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0b0110); // killed by ckpt 2
            c.p1  = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64, 0,   0, 0b1000); // survives ckpt 2
            c.tag = "SPEC_BUSY_MIX_FMA_ACU";
            cmd_queue.push(c);
        }
        push_idle(3);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 2;
            c.tag = "SPEC_BR_KILL_IN_FP_BUSY";
            cmd_queue.push(c);
        }

        // 6) Sweep kill offsets T+2..T+9 on FADD(7c) to hit exact sub_done + kill coincidence
        for (int off = 2; off <= 9; ++off) {
            push_single_p0(make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32, 0, 0, 0b1000),
                           RM_RNE, true, "SPEC_SWEEP_FADD");
            if (off > 1) push_idle(off - 1);
            CycleCmd k{};
            if (off % 2 == 0) {
                k.flush_hart = 0x1U;
                k.tag        = "SPEC_SWEEP_FLUSH";
            } else {
                k.br_resolve_valid   = 1;
                k.br_resolve_hart    = 0;
                k.br_resolve_mispred = 1;
                k.br_resolve_ckpt_id = 3;
                k.tag                = "SPEC_SWEEP_MISPRED";
            }
            cmd_queue.push(k);
        }

        // 7) Kill in FP_SKID (while waiting behind higher-priority DIV/FMA in CDB arbiter)
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0), RM_RNE, true, "SPEC_SKID_DIV01");
        push_idle(17);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMUL,  RM_RNE, 0, 0, nanbox32(0), a32, 0, 0, 0b0010);
            c.p1  = make_op(CTRL_FSGNJ, 0,      0, 0, a32, b32,         0, 0, 0b0100);
            c.tag = "SPEC_SKID_FMA0_ACU0";
            cmd_queue.push(c);
        }
        push_idle(1);
        push_idle(1);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 1;
            c.tag = "SPEC_SKID_BR_KILL";
            cmd_queue.push(c);
        }

        // Also flush_hart while ops are in FP_SKID
        push_dual(make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32), RM_RNE, true, "SPEC_SKID_FLUSH_SETUP");
        push_idle(5);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FSGNJ, 0, 0, 0, a32, b32);
            c.tag = "SPEC_SKID_FLUSH_ACU2";
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart = 0x1U;
            c.tag        = "SPEC_SKID_FLUSH_KILL";
            cmd_queue.push(c);
        }

        // 8) Branch clear on SAME cycle as launch -> later mispred same ckpt_id MUST NOT squash!
        {
            CycleCmd c{};
            c.wait_all_idle      = true;
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 0;
            c.br_resolve_ckpt_id = 1;
            c.p0  = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0b0010);
            c.p1  = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64, 0,   0, 0b0110);
            c.tag = "SPEC_BR_CLEAR_AT_LAUNCH";
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 1;
            c.tag = "SPEC_BR_REUSE_MISPRED_AFTER_LAUNCH_CLEAR";
            cmd_queue.push(c);
        }

        // 9) Branch clear while IN-FLIGHT (FP_BUSY) -> later mispred same ckpt_id MUST NOT squash!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b1001),
                  make_op(CTRL_FADD, RM_RNE, 1, 0, a64, b64, 0, 0, 0b1001),
                  RM_RNE, true, "SPEC_BR_CLEAR_INFLIGHT_SETUP");
        push_idle(2);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 0;
            c.br_resolve_ckpt_id = 0;
            c.tag = "SPEC_BR_CLEAR_INFLIGHT";
            cmd_queue.push(c);
        }
        push_idle(1);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 0;
            c.tag = "SPEC_BR_MISPRED_CLEARED_BIT";
            cmd_queue.push(c);
        }

        // 9b) Branch clear in FP_LAUNCH (cycle T+1) & simultaneous flush_hart + br_resolve_valid
        push_dual(make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0b1000),
                  make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64, 0,   0, 0b1000),
                  RM_RNE, true, "SPEC_BR_CLEAR_LAUNCH_STATE_SETUP");
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 0;
            c.br_resolve_ckpt_id = 3;
            c.tag = "SPEC_BR_CLEAR_IN_FP_LAUNCH";
            cmd_queue.push(c);
        }
        push_idle(1);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 3;
            c.tag = "SPEC_BR_MISPRED_AFTER_LAUNCH_CLEAR";
            cmd_queue.push(c);
        }

        // 9c) Simultaneous flush_hart=2'b11 and br_resolve_valid=1 -> flush_hart flushes all
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0000),
                  make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0001),
                  RM_RNE, true, "SPEC_FLUSH_PLUS_BR_SETUP");
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart         = 0x3U;
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 0;
            c.br_resolve_ckpt_id = 0;
            c.tag = "SPEC_FLUSH_AND_BR_CLEAR";
            cmd_queue.push(c);
        }

        // 10) Full flush_hart=2'b11 with all 7 subcores busy -> clean drain -> immediate reuse
        push_dual(make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64),
                  make_op(CTRL_FDIV, RM_RNE, 1, 0, b64, a64), RM_RNE, true, "FLUSH7_DIV");
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64);
            c.p1 = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64);
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FMSUB, RM_RNE, 1, 0, b64, a64, c64);
            c.p1 = make_op(CTRL_FSUB,  RM_RNE, 1, 0, a64, b64);
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32);
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart = 0x3U;
            c.tag        = "FLUSH7_FIRE";
            cmd_queue.push(c);
        }
        // Immediately verify clean recovery once all 7 drain
        push_dual(make_op(CTRL_FMADD, RM_RNE, 0, 0, a32, b32, c32),
                  make_op(CTRL_FADD,  RM_RNE, 0, 0, a32, b32), RM_RNE, true, "FLUSH7_RECOVER");

        // 11) Mid-flight synchronous reset -> clean recovery
        push_dual(make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64, 0, 0, 0, 1, /*hart=*/0),
                  make_op(CTRL_FADD, RM_RNE, 1, 0, a64, b64, 0, 0, 0, 1, /*hart=*/1), RM_RNE, true, "MIDRST_LAUNCH");
        push_idle(3);
        for (int i = 0; i < 2; ++i) {
            CycleCmd c{};
            c.reset = 1;
            c.tag   = "MIDRST_ASSERT";
            cmd_queue.push(c);
        }
        push_dual(make_op(CTRL_FMUL,  RM_RNE, 1, 0, a64, b64, 0, 0, 0, 1, /*hart=*/1),
                  make_op(CTRL_FSQRT, RM_RNE, 0, 0, a32, 0,   0, 0, 0, 1, /*hart=*/0), RM_RNE, false, "MIDRST_RECOVER");
    }

    void generate_phase4b_smt_isolation() {
        const uint64_t a32 = float_to_nanbox(5.5f),  b32 = float_to_nanbox(2.25f), c32 = float_to_nanbox(1.125f);
        const uint64_t a64 = double_to_bits(13.5),   b64 = double_to_bits(3.25),   c64 = double_to_bits(0.75);
        const uint64_t inx_a32 = float_to_nanbox(1.0f), inx_b32 = float_to_nanbox(1e-7f);
        const uint64_t inx_a64 = double_to_bits(1.0),   inx_b64 = double_to_bits(1e-16);

        // SMT-1: Per-hart dynamic rounding modes (frm_in_h = {frm_h1, frm_h0}) on SAME cycle
        // Identical inexact operands on H0 and H1 must produce distinct rounded results!
        push_dual_frmh(
            make_op(CTRL_FADD, RM_DYN, 0, 0, inx_a32, inx_b32, 0, 0, 0, 1, /*hart=*/0),
            make_op(CTRL_FADD, RM_DYN, 0, 0, inx_a32, inx_b32, 0, 0, 0, 1, /*hart=*/1),
            RM_RDN, RM_RUP, true, "SMT_FRM_H0_RDN_H1_RUP");
        push_dual_frmh(
            make_op(CTRL_FADD, RM_DYN, 1, 0, inx_a64, inx_b64, 0, 0, 0, 1, /*hart=*/1),
            make_op(CTRL_FADD, RM_DYN, 1, 0, inx_a64, inx_b64, 0, 0, 0, 1, /*hart=*/0),
            RM_RUP, RM_RTZ, false, "SMT_FRM_H1_RTZ_H0_RUP");
        // Sweep all 5 valid dynamic RMs on Hart 1 while Hart 0 uses a distinct RM
        for (uint8_t rm1 = 0; rm1 <= 4; ++rm1) {
            uint8_t rm0 = static_cast<uint8_t>((rm1 + 2U) % 5U);
            push_dual_frmh(
                make_op(CTRL_FMADD, RM_DYN, 0, 0, inx_a32, float_to_nanbox(1.0f), inx_b32, 0, 0, 1, /*hart=*/0),
                make_op(CTRL_FDIV,  RM_DYN, 0, 0, float_to_nanbox(1.0f), float_to_nanbox(3.0f), 0, 0, 0, 1, /*hart=*/1),
                rm0, rm1, false, "SMT_FRM_SWEEP");
        }
        // Hart 0 uses valid dynamic RM while Hart 1 has reserved GIGO RM=5 (and vice versa)
        push_dual_frmh(
            make_op(CTRL_FADD, RM_DYN, 0, 0, inx_a32, inx_b32, 0, 0, 0, 1, /*hart=*/0),
            make_op(CTRL_FADD, RM_DYN, 0, 0, inx_a32, inx_b32, 0, 0, 0, 1, /*hart=*/1),
            RM_RUP, 5, true, "SMT_FRM_H0_VALID_H1_GIGO");
        push_dual_frmh(
            make_op(CTRL_FADD, RM_DYN, 0, 0, inx_a32, inx_b32, 0, 0, 0, 1, /*hart=*/1),
            make_op(CTRL_FADD, RM_DYN, 0, 0, inx_a32, inx_b32, 0, 0, 0, 1, /*hart=*/0),
            6, RM_RDN, false, "SMT_FRM_H1_VALID_H0_GIGO");

        // SMT-2: Per-hart flush_hart isolation at Launch Gate (and slot allocation order!)
        // Flush H0 while P0=H0(ACU, gated) and P1=H1(ACU, MUST claim ACU0!)
        {
            CycleCmd c{};
            c.wait_all_idle = true;
            c.flush_hart    = 0x1U; // Flush H0 only
            c.p0            = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32, 0, 0, 0, 1, /*hart=*/0);
            c.p1            = make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32, 0, 0, 0, 1, /*hart=*/1);
            c.tag           = "SMT_FLUSH_H0_LAUNCH_GATE";
            cmd_queue.push(c);
        }
        // Flush H1 while P0=H0(DIV, MUST launch!) and P1=H1(DIV, gated!)
        {
            CycleCmd c{};
            c.wait_all_idle = true;
            c.flush_hart    = 0x2U; // Flush H1 only
            c.p0            = make_op(CTRL_FDIV,  RM_RNE, 0, 0, a32, b32, 0, 0, 0, 1, /*hart=*/0);
            c.p1            = make_op(CTRL_FSQRT, RM_RNE, 0, 0, a32, 0,   0, 0, 0, 1, /*hart=*/1);
            c.tag           = "SMT_FLUSH_H1_LAUNCH_GATE";
            cmd_queue.push(c);
        }

        // SMT-3: Per-hart flush_hart isolation in FP_LAUNCH
        push_dual(make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64, 0, 0, 0, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 1, 0, b64, a64, 0, 0, 0, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_FLUSH_H0_LAUNCH_SETUP");
        {
            CycleCmd c{};
            c.flush_hart = 0x1U; // Reclaims DIV0 (H0) immediately; DIV1 (H1) proceeds to FP_BUSY!
            c.tag        = "SMT_FLUSH_H0_IN_FP_LAUNCH";
            cmd_queue.push(c);
        }
        push_dual(make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0, 1, /*hart=*/0),
                  make_op(CTRL_FSQRT, RM_RNE, 1, 0, a64, 0,   0,   0, 0, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_FLUSH_H1_LAUNCH_SETUP");
        {
            CycleCmd c{};
            c.flush_hart = 0x2U; // Reclaims DIV0 (H1) immediately; FMA0 (H0) proceeds to FP_BUSY!
            c.tag        = "SMT_FLUSH_H1_IN_FP_LAUNCH";
            cmd_queue.push(c);
        }

        // SMT-4: Per-hart flush_hart isolation in FP_BUSY with all 7 subcores interleaved (H0 & H1)
        push_dual(make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64, 0, 0, 0, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 1, 0, b64, a64, 0, 0, 0, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_FLUSH7_H0_DIV");
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0, 1, /*hart=*/0);
            c.p1 = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64, 0,   0, 0, 1, /*hart=*/1);
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FMSUB, RM_RNE, 1, 0, b64, a64, c64, 0, 0, 1, /*hart=*/1);
            c.p1 = make_op(CTRL_FSUB,  RM_RNE, 1, 0, a64, b64, 0,   0, 0, 1, /*hart=*/0);
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32, 0, 0, 0, 1, /*hart=*/0);
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart = 0x1U; // Kills H0 across DIV0/FMA0/ACU1/ACU2; H1 DIV1/FMA1/ACU0 survive!
            c.tag        = "SMT_FLUSH_H0_IN_FP_BUSY";
            cmd_queue.push(c);
        }

        // Symmetric: flush H1 in FP_BUSY while H0 survives
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0, 1, /*hart=*/1),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0, 1, /*hart=*/0),
                  RM_RNE, true, "SMT_FLUSH_H1_BUSY_SETUP");
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0, 1, /*hart=*/1);
            c.p1 = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64, 0,   0, 0, 1, /*hart=*/0);
            cmd_queue.push(c);
        }
        push_idle(3);
        {
            CycleCmd c{};
            c.flush_hart = 0x2U; // Kills H1; H0 survives!
            c.tag        = "SMT_FLUSH_H1_IN_FP_BUSY";
            cmd_queue.push(c);
        }

        // SMT-5: Per-hart flush_hart in FP_SKID (H0 suppressed combinatorially -> H1 promotes to CDB0+CDB1!)
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_SKID_FLUSH_DIV01");
        push_idle(17);
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FMUL,  RM_RNE, 0, 0, nanbox32(0), a32, 0, 0, 0, 1, /*hart=*/0); // FMA0 H0 (1c)
            c.p1  = make_op(CTRL_FSGNJ, 0,      0, 0, a32, b32,         0, 0, 0, 1, /*hart=*/1); // ACU0 H1 (1c)
            c.tag = "SMT_SKID_FLUSH_FMA0_ACU0";
            cmd_queue.push(c);
        }
        push_idle(1); // t=19: LAUNCH -> SKID; t=20: DIV0(H0), DIV1(H1), FMA0(H0), ACU0(H1) all in FP_SKID!
        {
            CycleCmd c{};
            c.flush_hart = 0x1U; // Suppresses DIV0(H0) & FMA0(H0) -> DIV1(H1) wins CDB0 & ACU0(H1) wins CDB1!
            c.tag        = "SMT_FLUSH_H0_IN_FP_SKID_PROMOTE_H1";
            cmd_queue.push(c);
        }

        // Also flush H1 in FP_SKID while H0 INT-dest + H0 FP-dest retire cleanly
        push_dual(make_op(CTRL_FMV_CLASS, 0, 0, 0, a32, 0, 0, 0, 0, 1, /*hart=*/1),
                  make_op(CTRL_FMV_CLASS, 1, 0, 0, b32, 0, 0, 0, 0, 1, /*hart=*/0),
                  RM_RNE, true, "SMT_SKID_FLUSH_H1_SETUP");
        push_idle(1);
        {
            CycleCmd c{};
            c.flush_hart = 0x2U; // Suppresses ACU0(H1,INT) -> ACU1(H0,INT) promotes to CDB0 immediately!
            c.tag        = "SMT_FLUSH_H1_IN_FP_SKID_PROMOTE_H0";
            cmd_queue.push(c);
        }

        // SMT-6: Per-hart br_resolve_mispred isolation (BOTH harts carry IDENTICAL bmask!)
        // At launch gate: mispred H0 ckpt 2 -> H0 gated, H1 launches!
        {
            CycleCmd c{};
            c.wait_all_idle      = true;
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 2;
            c.p0 = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0100, 1, /*hart=*/0); // squashed!
            c.p1 = make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0100, 1, /*hart=*/1); // survives & gets ACU0!
            c.tag = "SMT_BR_MISPRED_H0_LAUNCH_GATE";
            cmd_queue.push(c);
        }
        // In FP_LAUNCH: mispred H1 ckpt 0 -> H1 reclaimed immediately, H0 survives!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 1, 0, a64, b64, 0, 0, 0b0001, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 1, 0, b64, a64, 0, 0, 0b0001, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_BR_MISPRED_H1_LAUNCH_SETUP");
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 1;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 0; // kills DIV1(H1) in FP_LAUNCH; DIV0(H0) survives!
            c.tag = "SMT_BR_MISPRED_H1_IN_FP_LAUNCH";
            cmd_queue.push(c);
        }
        // In FP_BUSY: mispred H0 ckpt 3 -> H0 killed-draining, H1 with same bmask survives!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b1000, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0b1000, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_BR_MISPRED_H0_BUSY_SETUP");
        push_idle(3);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 3; // kills DIV0(H0); DIV1(H1) survives!
            c.tag = "SMT_BR_MISPRED_H0_IN_FP_BUSY";
            cmd_queue.push(c);
        }
        // In FP_SKID: mispred H0 ckpt 1 -> H0 suppressed, H1 with same bmask retires on CDB0!
        push_dual(make_op(CTRL_FSGNJ, 0, 0, 0, a32, b32, 0, 0, 0b0010, 1, /*hart=*/0),
                  make_op(CTRL_FSGNJ, 1, 0, 0, a32, b32, 0, 0, 0b0010, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_BR_MISPRED_H0_SKID_SETUP");
        push_idle(1); // Both hit FP_SKID on next cycle
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 1; // kills ACU0(H0) in FP_SKID; ACU1(H1) wins CDB0!
            c.tag = "SMT_BR_MISPRED_H0_IN_FP_SKID";
            cmd_queue.push(c);
        }

        // SMT-7: Per-hart br_resolve_clear isolation (H0 clear MUST NOT clear H1's bmask bit!)
        // Case A: br_clear at launch for H0 ckpt 2 while both H0 & H1 launch with bmask=0b0100
        {
            CycleCmd c{};
            c.wait_all_idle      = true;
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 0; // clear H0 bit 2 only!
            c.br_resolve_ckpt_id = 2;
            c.p0 = make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0100, 1, /*hart=*/0);
            c.p1 = make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0b0100, 1, /*hart=*/1);
            c.tag = "SMT_BR_CLEAR_H0_AT_LAUNCH";
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 2; // H0 bit 2 was cleared -> H0 MUST SURVIVE!
            c.tag = "SMT_BR_MISPRED_H0_AFTER_H0_CLEAR";
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 1;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 2; // H1 bit 2 was NOT cleared by H0's clear -> H1 MUST BE SQUASHED!
            c.tag = "SMT_BR_MISPRED_H1_UNTOUCHED_BY_H0_CLEAR";
            cmd_queue.push(c);
        }
        // Case B: in-flight br_clear for H1 ckpt 1 -> H1 survives H1 mispred, H0 squashed by H0 mispred!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0010, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0b0010, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_BR_CLEAR_H1_INFLIGHT_SETUP");
        push_idle(2);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 1;
            c.br_resolve_mispred = 0; // clear H1 bit 1 only!
            c.br_resolve_ckpt_id = 1;
            c.tag = "SMT_BR_CLEAR_H1_INFLIGHT";
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 1;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 1; // H1 survives!
            c.tag = "SMT_BR_MISPRED_H1_AFTER_H1_CLEAR";
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 1; // H0 squashed!
            c.tag = "SMT_BR_MISPRED_H0_UNTOUCHED_BY_H1_CLEAR";
            cmd_queue.push(c);
        }

        // SMT-8: Simultaneous flush_hart on Hart A + br_resolve on Hart B!
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0000, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0b0010, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_SIMUL_FLUSH0_BR1_DIV");
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_FMADD, RM_RNE, 1, 0, a64, b64, c64, 0, 0b0100, 1, /*hart=*/1); // survives!
            c.p1 = make_op(CTRL_FADD,  RM_RNE, 1, 0, a64, b64, 0,   0, 0b0001, 1, /*hart=*/0); // flushed!
            cmd_queue.push(c);
        }
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart         = 0x1U; // Flush H0
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 1;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 1;    // Simultaneously mispred H1 ckpt 1 (DIV1 killed, FMA0 survives!)
            c.tag = "SMT_SIMUL_FLUSH_H0_AND_MISPRED_H1";
            cmd_queue.push(c);
        }

        // Simultaneous flush H1 + br_clear H0
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32, 0, 0, 0b0001, 1, /*hart=*/0),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32, 0, 0, 0b0001, 1, /*hart=*/1),
                  RM_RNE, true, "SMT_SIMUL_FLUSH1_CLEAR0_SETUP");
        push_idle(2);
        {
            CycleCmd c{};
            c.flush_hart         = 0x2U; // Flush H1
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 0;
            c.br_resolve_ckpt_id = 0;    // Simultaneously clear H0 ckpt 0!
            c.tag = "SMT_SIMUL_FLUSH_H1_AND_CLEAR_H0";
            cmd_queue.push(c);
        }
        push_idle(1);
        {
            CycleCmd c{};
            c.br_resolve_valid   = 1;
            c.br_resolve_hart    = 0;
            c.br_resolve_mispred = 1;
            c.br_resolve_ckpt_id = 0;    // H0 bit 0 was cleared during H1 flush -> H0 survives!
            c.tag = "SMT_VERIFY_CLEAR_DURING_SIBLING_FLUSH";
            cmd_queue.push(c);
        }
    }

    void generate_phase5_negative_and_gigo() {
        const uint64_t a32 = float_to_nanbox(2.5f), b32 = float_to_nanbox(4.0f);
        const uint64_t unboxed1 = 0x000000003F800000ULL;
        const uint64_t unboxed2 = 0xFFFFFFFE40000000ULL;

        // DOC_ERROR 1: Port 1 given FMA-class ops -> must be IGNORED (Port 0 still launches cleanly!)
        const uint8_t fma_ops[5] = {CTRL_FMUL, CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD};
        for (uint8_t op : fma_ops) {
            CycleCmd c{};
            c.wait_all_idle = (op == CTRL_FMUL);
            c.p0            = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32);
            c.p1            = make_op(op,        RM_RNE, 0, 0, a32, b32);
            c.tag           = "DOCERR_P1_FMA_IGNORED";
            cmd_queue.push(c);
        }

        // DOC_ERROR 2: CTRL_INVALID on P0 and/or P1 with valid=1 -> must be IGNORED
        {
            CycleCmd c{};
            c.wait_all_idle = true;
            c.p0 = make_op(CTRL_INVALID, 0, 0, 0, a32, b32);
            c.p1 = make_op(CTRL_INVALID, 0, 0, 0, a32, b32);
            c.tag = "DOCERR_CTRL_INVALID_BOTH";
            cmd_queue.push(c);
        }
        {
            CycleCmd c{};
            c.p0 = make_op(CTRL_INVALID, 0, 0, 0, a32, b32);
            c.p1 = make_op(CTRL_FSGNJ, 0, 0, 0, a32, b32);
            c.tag = "DOCERR_P0_INVALID_P1_VALID";
            cmd_queue.push(c);
        }

        // DOC_ERROR 3: Non-NaN-boxed Single-Precision operands -> canonical qNaN
        push_dual(make_op(CTRL_FADD,    RM_RNE, 0, 0, unboxed1, b32),
                  make_op(CTRL_FCVT_SD, RM_RNE, 1, 0, unboxed2), RM_RNE, true, "DOCERR_UNBOX_ACU");
        push_dual(make_op(CTRL_FMADD,   RM_RNE, 0, 0, a32, b32, unboxed1),
                  make_op(CTRL_FDIV,    RM_RNE, 0, 0, unboxed2, b32), RM_RNE, false, "DOCERR_UNBOX_FMA_DIV");
        push_dual(make_op(CTRL_FCMP,      2, 0, 0, unboxed1, unboxed1),
                  make_op(CTRL_FMV_CLASS, 1, 0, 0, unboxed1), RM_RNE, false, "DOCERR_UNBOX_CMP_CLS");

        // DOC_ERROR 4: Resource exhaustion (issue to full ACU/FMA/DIV class + dual issue with only 1 free)
        push_dual(make_op(CTRL_FDIV, RM_RNE, 0, 0, a32, b32),
                  make_op(CTRL_FDIV, RM_RNE, 0, 0, b32, a32), RM_RNE, true, "DOCERR_FILL_DIV");
        {
            // Both DIVs full -> both ports ignored!
            CycleCmd c{};
            c.p0  = make_op(CTRL_FSQRT, RM_RNE, 0, 0, a32);
            c.p1  = make_op(CTRL_FDIV,  RM_RNE, 0, 0, a32, b32);
            c.tag = "DOCERR_DIV_FULL";
            cmd_queue.push(c);
        }
        // Fill 2 of 3 ACUs, then dual-issue ACU on P0+P1 -> P0 gets ACU2, P1 ignored!
        push_dual(make_op(CTRL_FADD, RM_RNE, 1, 0, double_to_bits(1.5), double_to_bits(2.5)),
                  make_op(CTRL_FSUB, RM_RNE, 1, 0, double_to_bits(1.5), double_to_bits(2.5)),
                  RM_RNE, true, "DOCERR_FILL_2ACU");
        {
            CycleCmd c{};
            c.p0  = make_op(CTRL_FADD, RM_RNE, 0, 0, a32, b32); // gets ACU2
            c.p1  = make_op(CTRL_FSUB, RM_RNE, 0, 0, a32, b32); // no ACU left -> ignored!
            c.tag = "DOCERR_ACU_1FREE_DUAL";
            cmd_queue.push(c);
        }

        // PURE_GIGO: Reserved rounding modes (5, 6) & invalid funct3 sub-ops
        push_dual(make_op(CTRL_FADD,    5,      0, 0, a32, b32),
                  make_op(CTRL_FADD,    RM_DYN, 0, 0, a32, b32), 6, true, "GIGO_RM56");
        push_dual(make_op(CTRL_FSGNJ,   5,      0, 0, a32, b32),
                  make_op(CTRL_FMINMAX, 4,      0, 0, a32, b32), RM_RNE, false, "GIGO_F3_SGNJ_MM");
        push_dual(make_op(CTRL_FCMP,    6,      1, 0, double_to_bits(1.0), double_to_bits(2.0)),
                  make_op(CTRL_FMV_CLASS, 3,    0, 0, a32), RM_RNE, false, "GIGO_F3_CMP_MV");
    }

    static constexpr uint8_t FCLASS_CTRL_ALIAS = CTRL_FMV_CLASS;

    PortReq make_random_op(dv::DvRng& rng, bool is_port1) {
        static constexpr std::array<uint8_t, 10> kAcuCtrls = {
            CTRL_FADD, CTRL_FSUB, CTRL_FSGNJ, CTRL_FMINMAX, CTRL_FCVT_SD,
            CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FCVT_I2F, CTRL_FMV_CLASS, CTRL_FMV_I2F
        };
        static constexpr std::array<uint8_t, 5> kFmaCtrls = {
            CTRL_FMUL, CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD
        };
        static constexpr std::array<uint8_t, 2> kDivCtrls = {
            CTRL_FDIV, CTRL_FSQRT
        };

        // Weighted mix of op classes + occasional DOC_ERROR / PURE_GIGO
        // Slightly boost INT-dest ACU ops to heavily stress Port-1 FP-only CDB arbitration
        int roll = rng.range_int(0, 99);
        uint8_t ctrl = CTRL_FADD;
        if (roll < 3) {
            ctrl = CTRL_INVALID;  // DOC_ERROR
        } else if (is_port1 && roll < 7) {
            ctrl = rng.pick_one(kFmaCtrls);  // DOC_ERROR: FMA on Port 1
        } else if (!is_port1 && roll < 32) {
            ctrl = rng.pick_one(kFmaCtrls);
        } else if (roll < (is_port1 ? 24 : 48)) {
            ctrl = rng.pick_one(kDivCtrls);
        } else if (roll < (is_port1 ? 52 : 70)) {
            static constexpr std::array<uint8_t, 3> kIntDestCtrls = {
                CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FMV_CLASS
            };
            ctrl = rng.pick_one(kIntDestCtrls);
        } else {
            ctrl = rng.pick_one(kAcuCtrls);
        }

        uint8_t fmt     = static_cast<uint8_t>(rng.range_u32(0, 1));
        uint8_t rs2_sub = static_cast<uint8_t>(rng.range_u32(0, 1));
        if (ctrl == CTRL_FCVT_SD) {
            rs2_sub = fmt ? 0U : 1U;  // FCVT.D.S (fmt=1,src=0) or FCVT.S.D (fmt=0,src=1)
        }
        if (ctrl == CTRL_FMV_I2F) fmt = 0;

        uint8_t f3 = 0;
        if (op_uses_rm(ctrl)) {
            int rm_roll = rng.range_int(0, 99);
            if (rm_roll < 2)       f3 = static_cast<uint8_t>(rng.range_u32(5, 6));  // PURE_GIGO RM
            else if (rm_roll < 25) f3 = RM_DYN;
            else                   f3 = static_cast<uint8_t>(rng.range_u32(0, 4));
        } else if (ctrl == CTRL_FSGNJ || ctrl == CTRL_FCMP) {
            f3 = rng.chance(3) ? static_cast<uint8_t>(rng.range_u32(3, 7))
                               : static_cast<uint8_t>(rng.range_u32(0, 2));
        } else if (ctrl == CTRL_FMINMAX || ctrl == CTRL_FMV_CLASS) {
            f3 = rng.chance(3) ? static_cast<uint8_t>(rng.range_u32(2, 7))
                               : static_cast<uint8_t>(rng.range_u32(0, 1));
        }
        if (ctrl == CTRL_FMV_CLASS && f3 == 0) fmt = 0;

        auto pick_fp = [&](uint8_t op_fmt) -> uint64_t {
            if (op_fmt) {
                return rng.chance(30) ? rng.pick_one(dv::FP64_CORNERS) : rand_fp64_bits(rng);
            }
            if (rng.chance(30)) {
                uint32_t c = rng.pick_one(dv::FP32_CORNERS);
                return rng.chance(8) ? (0x1234000000000000ULL | c) : nanbox32(c);
            }
            return rand_fp32_boxed(rng, /*allow_unboxed=*/true);
        };

        uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? rs2_sub : fmt;
        uint64_t opA    = pick_fp(src_fmt);
        uint64_t opB    = pick_fp(fmt);
        uint64_t opC    = pick_fp(fmt);
        uint32_t rs1    = rng.chance(35) ? rng.pick_one(dv::INT32_CORNERS) : rng.u32();
        uint8_t  bmask  = rng.chance(60) ? static_cast<uint8_t>(rng.range_u32(0, 15)) : 0U;
        uint8_t  rd_we  = rng.chance(90) ? 1U : 0U;
        uint8_t  hart   = static_cast<uint8_t>(rng.range_u32(0, 1));

        return make_op(ctrl, f3, fmt, rs2_sub, opA, opB, opC, rs1, bmask, rd_we, hart);
    }

    void generate_phase6_random_stress(dv::DvRng& rng, uint64_t rand_cycles) {
        // Wait for directed phases to drain before random stress
        push_idle(1, /*wait_idle_first=*/true);

        for (uint64_t i = 0; i < rand_cycles; ++i) {
            CycleCmd c{};
            uint8_t frm0 = rng.chance(2) ? static_cast<uint8_t>(rng.range_u32(5, 6))
                                         : static_cast<uint8_t>(rng.range_u32(0, 4));
            uint8_t frm1 = rng.chance(2) ? static_cast<uint8_t>(rng.range_u32(5, 6))
                                         : static_cast<uint8_t>(rng.range_u32(0, 4));
            c.frm_in_h = pack_frm_h(frm0, frm1);

            if (rng.chance(5)) {
                // Single-hart or dual-hart flush
                c.flush_hart = static_cast<uint8_t>(rng.range_u32(1, 3));
            }
            if (rng.chance(16)) {
                c.br_resolve_valid   = 1;
                c.br_resolve_hart    = static_cast<uint8_t>(rng.range_u32(0, 1));
                c.br_resolve_mispred = rng.chance(35) ? 1U : 0U;
                c.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
            }

            if (rng.chance(72)) c.p0 = make_random_op(rng, /*is_port1=*/false);
            if (rng.chance(65)) c.p1 = make_random_op(rng, /*is_port1=*/true);
            c.tag = "RAND";
            cmd_queue.push(c);
        }
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_cycles = rng.pick_test_length(450, 850, len_override);

        generate_phase1_directed_ops();
        generate_phase2_concurrency_and_dual_issue();
        generate_phase3_cdb_arbitration();
        generate_phase3b_cdb_port1_fp_only();
        generate_phase4_speculation_flush_reset();
        generate_phase4b_smt_isolation();
        generate_phase5_negative_and_gigo();
        generate_phase6_random_stress(rng, rand_cycles);
    }

    bool has_next() const { return !cmd_queue.empty(); }
    const CycleCmd& peek() const { return cmd_queue.front(); }
    CycleCmd pop() {
        CycleCmd c = cmd_queue.front();
        cmd_queue.pop();
        return c;
    }
};

// ============================================================================
// 2. DRIVER: Drives DUT Inputs, Manages Realistic Per-Hart ROB Index Allocation
// ============================================================================
class FP_ExecCluster_Driver {
public:
    uint64_t drv_seq_id        = 1;
    uint32_t rob_in_use[2]     = {0, 0};  // 32-bit bitmask of in-flight ROB entries per hart
    uint8_t  rob_bmask[2][32]{};
    uint8_t  rob_cursor[2]     = {0, 0};

    void on_reset() {
        for (int h = 0; h < 2; ++h) {
            rob_in_use[h] = 0;
            for (int i = 0; i < 32; ++i) rob_bmask[h][i] = 0;
        }
    }

    // Observe CDB completions to reclaim per-hart ROB indices (rob_idx[5] = hart)
    void observe_wb(const VFP_ExecCluster_dv* dut) {
        uint8_t v = dut->wb_fp_valid & 0x3U;
        if (v & 1U) {
            uint8_t r = dut->wb_fp_rob_idx & 0x3FU;
            rob_in_use[hart_of_rob(r)] &= ~(1U << (r & 0x1FU));
        }
        if (v & 2U) {
            uint8_t r = (dut->wb_fp_rob_idx >> 6) & 0x3FU;
            rob_in_use[hart_of_rob(r)] &= ~(1U << (r & 0x1FU));
        }
    }

    uint8_t alloc_rob(uint8_t hart, uint8_t bmask, bool mark_in_use) {
        uint8_t h = hart & 1U;
        for (int k = 0; k < 32; ++k) {
            uint8_t local = static_cast<uint8_t>((rob_cursor[h] + k) & 0x1FU);
            if (((rob_in_use[h] >> local) & 1U) == 0U) {
                rob_cursor[h] = static_cast<uint8_t>((local + 1U) & 0x1FU);
                if (mark_in_use) {
                    rob_in_use[h] |= (1U << local);
                    rob_bmask[h][local] = bmask & 0xFU;
                }
                return static_cast<uint8_t>((h << 5) | local);
            }
        }
        uint8_t local = rob_cursor[h];
        rob_cursor[h] = static_cast<uint8_t>((local + 1U) & 0x1FU);
        if (mark_in_use) rob_bmask[h][local] = bmask & 0xFU;
        return static_cast<uint8_t>((h << 5) | local);
    }

    void update_rob_on_spec(const CycleCmd& cmd) {
        if (cmd.reset) {
            on_reset();
            return;
        }
        for (int h = 0; h < 2; ++h) {
            if ((cmd.flush_hart >> h) & 1U) {
                rob_in_use[h] = 0;
                for (int r = 0; r < 32; ++r) rob_bmask[h][r] = 0;
            }
        }
        if (cmd.br_resolve_valid) {
            uint8_t h   = cmd.br_resolve_hart & 1U;
            uint8_t bit = static_cast<uint8_t>(1U << (cmd.br_resolve_ckpt_id & 3U));
            if (((cmd.flush_hart >> h) & 1U) == 0U) {
                for (int r = 0; r < 32; ++r) {
                    if (((rob_in_use[h] >> r) & 1U) == 0U) continue;
                    if (cmd.br_resolve_mispred) {
                        if (rob_bmask[h][r] & bit) rob_in_use[h] &= ~(1U << r);
                    } else {
                        rob_bmask[h][r] &= static_cast<uint8_t>(~bit);
                    }
                }
            }
        }
    }

    static bool can_satisfy_wait_for_free(const CycleCmd& cmd, uint8_t free_mask) {
        int s0 = -1;
        if (cmd.p0.valid) {
            SubClass c0 = classify_ctrl(cmd.p0.fpu_ctrl);
            if (c0 != SubClass::NONE) {
                s0 = find_lowest_free_slot(c0, free_mask);
                if (s0 < 0) return false;
            }
        }
        if (cmd.p1.valid) {
            SubClass c1 = classify_ctrl(cmd.p1.fpu_ctrl);
            if (c1 == SubClass::DIV || c1 == SubClass::ACU) {
                int s1 = find_lowest_free_slot(c1, free_mask, s0);
                if (s1 < 0) return false;
            }
        }
        return true;
    }

    void drive_idle(VFP_ExecCluster_dv* dut, uint8_t rst = 0) {
        dut->reset              = rst & 1U;
        dut->flush_hart         = 0;
        dut->frm_in_h           = pack_frm_h(RM_RNE, RM_RNE);
        dut->br_resolve_valid   = 0;
        dut->br_resolve_hart    = 0;
        dut->br_resolve_mispred = 0;
        dut->br_resolve_ckpt_id = 0;
        dut->p0_valid           = 0;
        dut->p0_fpu_ctrl        = CTRL_INVALID;
        dut->p0_funct3          = 0;
        dut->p0_fmt             = 0;
        dut->p0_rs2_subop       = 0;
        dut->p0_opA             = 0;
        dut->p0_opB             = 0;
        dut->p0_opC             = 0;
        dut->p0_rs1_int         = 0;
        dut->p0_prd             = 0;
        dut->p0_rd_we           = 0;
        dut->p0_rd_is_int       = 0;
        dut->p0_rob_idx         = 0;
        dut->p0_bmask           = 0;
        dut->p1_valid           = 0;
        dut->p1_fpu_ctrl        = CTRL_INVALID;
        dut->p1_funct3          = 0;
        dut->p1_fmt             = 0;
        dut->p1_rs2_subop       = 0;
        dut->p1_opA             = 0;
        dut->p1_opB             = 0;
        dut->p1_rs1_int         = 0;
        dut->p1_prd             = 0;
        dut->p1_rd_we           = 0;
        dut->p1_rd_is_int       = 0;
        dut->p1_rob_idx         = 0;
        dut->p1_bmask           = 0;
    }

    // Returns true if a command was consumed from generator
    bool drive_next(VFP_ExecCluster_dv* dut, FP_ExecCluster_Generator& gen) {
        uint8_t free_mask = dut->subcore_free & 0x7FU;
        if (!gen.has_next()) {
            drive_idle(dut, 0);
            return false;
        }
        const CycleCmd& peeked = gen.peek();
        if (peeked.wait_all_idle && free_mask != 0x7FU) {
            drive_idle(dut, 0);
            return false;
        }
        if (peeked.wait_for_free && !can_satisfy_wait_for_free(peeked, free_mask)) {
            drive_idle(dut, 0);
            return false;
        }

        CycleCmd cmd = gen.pop();
        update_rob_on_spec(cmd);

        bool br_clear   = (cmd.br_resolve_valid != 0 && cmd.br_resolve_mispred == 0);
        bool br_mispred = (cmd.br_resolve_valid != 0 && cmd.br_resolve_mispred != 0);
        uint8_t br_h    = cmd.br_resolve_hart & 1U;
        uint8_t br_bit  = static_cast<uint8_t>(1U << (cmd.br_resolve_ckpt_id & 3U));

        uint8_t p0_h = cmd.p0.auto_rob ? (cmd.p0.hart & 1U) : hart_of_rob(cmd.p0.rob_idx);
        uint8_t p1_h = cmd.p1.auto_rob ? (cmd.p1.hart & 1U) : hart_of_rob(cmd.p1.rob_idx);

        // Predict whether each port will actually allocate a subcore so ROB entries
        // are never leaked on ignored/gated launches.
        int p0_slot = -1;
        if (cmd.p0.valid && !cmd.reset && (((cmd.flush_hart >> p0_h) & 1U) == 0U) &&
            !(br_mispred && (br_h == p0_h) && (cmd.p0.bmask & br_bit)) &&
            cmd.p0.fpu_ctrl != CTRL_INVALID) {
            SubClass c0 = classify_ctrl(cmd.p0.fpu_ctrl);
            if (c0 != SubClass::NONE) p0_slot = find_lowest_free_slot(c0, free_mask);
        }
        int p1_slot = -1;
        if (cmd.p1.valid && !cmd.reset && (((cmd.flush_hart >> p1_h) & 1U) == 0U) &&
            !(br_mispred && (br_h == p1_h) && (cmd.p1.bmask & br_bit)) &&
            cmd.p1.fpu_ctrl != CTRL_INVALID) {
            SubClass c1 = classify_ctrl(cmd.p1.fpu_ctrl);
            if (c1 == SubClass::DIV || c1 == SubClass::ACU) {
                p1_slot = find_lowest_free_slot(c1, free_mask, p0_slot);
            }
        }

        if (cmd.p0.valid && cmd.p0.auto_rob) {
            uint8_t eff_bm = (br_clear && (br_h == p0_h))
                                 ? static_cast<uint8_t>(cmd.p0.bmask & ~br_bit)
                                 : cmd.p0.bmask;
            cmd.p0.rob_idx = alloc_rob(p0_h, eff_bm, /*mark_in_use=*/(p0_slot >= 0));
            drv_seq_id++;
        }
        if (cmd.p1.valid && cmd.p1.auto_rob) {
            uint8_t eff_bm = (br_clear && (br_h == p1_h))
                                 ? static_cast<uint8_t>(cmd.p1.bmask & ~br_bit)
                                 : cmd.p1.bmask;
            cmd.p1.rob_idx = alloc_rob(p1_h, eff_bm, /*mark_in_use=*/(p1_slot >= 0));
            drv_seq_id++;
        }

        dut->reset              = cmd.reset & 1U;
        dut->flush_hart         = cmd.flush_hart & 0x3U;
        dut->frm_in_h           = cmd.frm_in_h & 0x3FU;
        dut->br_resolve_valid   = cmd.br_resolve_valid & 1U;
        dut->br_resolve_hart    = cmd.br_resolve_hart & 1U;
        dut->br_resolve_mispred = cmd.br_resolve_mispred & 1U;
        dut->br_resolve_ckpt_id = cmd.br_resolve_ckpt_id & 0x3U;

        dut->p0_valid     = cmd.p0.valid & 1U;
        dut->p0_fpu_ctrl  = cmd.p0.fpu_ctrl & 0x1FU;
        dut->p0_funct3    = cmd.p0.funct3 & 0x7U;
        dut->p0_fmt       = cmd.p0.fmt & 1U;
        dut->p0_rs2_subop = cmd.p0.rs2_subop & 1U;
        dut->p0_opA       = cmd.p0.opA;
        dut->p0_opB       = cmd.p0.opB;
        dut->p0_opC       = cmd.p0.opC;
        dut->p0_rs1_int   = cmd.p0.rs1_int;
        dut->p0_prd       = cmd.p0.prd & 0x7FU;
        dut->p0_rd_we     = cmd.p0.rd_we & 1U;
        dut->p0_rd_is_int = cmd.p0.rd_is_int & 1U;
        dut->p0_rob_idx   = cmd.p0.rob_idx & 0x3FU;
        dut->p0_bmask     = cmd.p0.bmask & 0xFU;

        dut->p1_valid     = cmd.p1.valid & 1U;
        dut->p1_fpu_ctrl  = cmd.p1.fpu_ctrl & 0x1FU;
        dut->p1_funct3    = cmd.p1.funct3 & 0x7U;
        dut->p1_fmt       = cmd.p1.fmt & 1U;
        dut->p1_rs2_subop = cmd.p1.rs2_subop & 1U;
        dut->p1_opA       = cmd.p1.opA;
        dut->p1_opB       = cmd.p1.opB;
        dut->p1_rs1_int   = cmd.p1.rs1_int;
        dut->p1_prd       = cmd.p1.prd & 0x7FU;
        dut->p1_rd_we     = cmd.p1.rd_we & 1U;
        dut->p1_rd_is_int = cmd.p1.rd_is_int & 1U;
        dut->p1_rob_idx   = cmd.p1.rob_idx & 0x3FU;
        dut->p1_bmask     = cmd.p1.bmask & 0xFU;

        return true;
    }
};

// ============================================================================
// 3. STRICTLY PASSIVE PIN-LEVEL MONITORS (const VFP_ExecCluster_dv* ONLY)
// ============================================================================
class FP_ExecCluster_InMonitor {
public:
    const VFP_ExecCluster_dv* dut;

    explicit FP_ExecCluster_InMonitor(const VFP_ExecCluster_dv* d) : dut(d) {}

    InPinSnapshot sample(uint64_t cycle) const {
        InPinSnapshot s{};
        s.cycle              = cycle;
        s.reset              = dut->reset & 1U;
        s.flush_hart         = dut->flush_hart & 0x3U;
        s.frm_in_h           = dut->frm_in_h & 0x3FU;
        s.br_resolve_valid   = dut->br_resolve_valid & 1U;
        s.br_resolve_hart    = dut->br_resolve_hart & 1U;
        s.br_resolve_mispred = dut->br_resolve_mispred & 1U;
        s.br_resolve_ckpt_id = dut->br_resolve_ckpt_id & 0x3U;
        s.subcore_free       = dut->subcore_free & 0x7FU;

        s.p0.valid     = dut->p0_valid & 1U;
        s.p0.fpu_ctrl  = dut->p0_fpu_ctrl & 0x1FU;
        s.p0.funct3    = dut->p0_funct3 & 0x7U;
        s.p0.fmt       = dut->p0_fmt & 1U;
        s.p0.rs2_subop = dut->p0_rs2_subop & 1U;
        s.p0.opA       = dut->p0_opA;
        s.p0.opB       = dut->p0_opB;
        s.p0.opC       = dut->p0_opC;
        s.p0.rs1_int   = dut->p0_rs1_int;
        s.p0.prd       = dut->p0_prd & 0x7FU;
        s.p0.rd_we     = dut->p0_rd_we & 1U;
        s.p0.rd_is_int = dut->p0_rd_is_int & 1U;
        s.p0.rob_idx   = dut->p0_rob_idx & 0x3FU;
        s.p0.bmask     = dut->p0_bmask & 0xFU;
        s.p0.hart      = hart_of_rob(s.p0.rob_idx);

        s.p1.valid     = dut->p1_valid & 1U;
        s.p1.fpu_ctrl  = dut->p1_fpu_ctrl & 0x1FU;
        s.p1.funct3    = dut->p1_funct3 & 0x7U;
        s.p1.fmt       = dut->p1_fmt & 1U;
        s.p1.rs2_subop = dut->p1_rs2_subop & 1U;
        s.p1.opA       = dut->p1_opA;
        s.p1.opB       = dut->p1_opB;
        s.p1.rs1_int   = dut->p1_rs1_int;
        s.p1.prd       = dut->p1_prd & 0x7FU;
        s.p1.rd_we     = dut->p1_rd_we & 1U;
        s.p1.rd_is_int = dut->p1_rd_is_int & 1U;
        s.p1.rob_idx   = dut->p1_rob_idx & 0x3FU;
        s.p1.bmask     = dut->p1_bmask & 0xFU;
        s.p1.hart      = hart_of_rob(s.p1.rob_idx);
        return s;
    }
};

class FP_ExecCluster_OutMonitor {
public:
    const VFP_ExecCluster_dv* dut;

    explicit FP_ExecCluster_OutMonitor(const VFP_ExecCluster_dv* d) : dut(d) {}

    OutPinSnapshot sample(uint64_t cycle) const {
        OutPinSnapshot o{};
        o.cycle        = cycle;
        o.subcore_free = dut->subcore_free & 0x7FU;
        o.acu_free_cnt = dut->acu_free_cnt & 0x7U;
        o.fma_free_cnt = dut->fma_free_cnt & 0x7U;
        o.div_free_cnt = dut->div_free_cnt & 0x7U;
        o.wb_fp_valid  = dut->wb_fp_valid & 0x3U;

        // Port 0 = low half, Port 1 = high half
        o.cdb[0].valid     = o.wb_fp_valid & 1U;
        o.cdb[0].data      = (static_cast<uint64_t>(dut->wb_fp_data[1]) << 32) |
                              static_cast<uint64_t>(dut->wb_fp_data[0]);
        o.cdb[0].fflags    = static_cast<uint8_t>(dut->wb_fp_fflags & 0x1FU);
        o.cdb[0].prd       = static_cast<uint8_t>(dut->wb_fp_prd & 0x7FU);
        o.cdb[0].rd_we     = static_cast<uint8_t>(dut->wb_fp_rd_we & 1U);
        o.cdb[0].rd_is_int = static_cast<uint8_t>(dut->wb_fp_rd_is_int & 1U);
        o.cdb[0].rob_idx   = static_cast<uint8_t>(dut->wb_fp_rob_idx & 0x3FU);

        o.cdb[1].valid     = (o.wb_fp_valid >> 1) & 1U;
        o.cdb[1].data      = (static_cast<uint64_t>(dut->wb_fp_data[3]) << 32) |
                              static_cast<uint64_t>(dut->wb_fp_data[2]);
        o.cdb[1].fflags    = static_cast<uint8_t>((dut->wb_fp_fflags >> 5) & 0x1FU);
        o.cdb[1].prd       = static_cast<uint8_t>((dut->wb_fp_prd >> 7) & 0x7FU);
        o.cdb[1].rd_we     = static_cast<uint8_t>((dut->wb_fp_rd_we >> 1) & 1U);
        o.cdb[1].rd_is_int = static_cast<uint8_t>((dut->wb_fp_rd_is_int >> 1) & 1U);
        o.cdb[1].rob_idx   = static_cast<uint8_t>((dut->wb_fp_rob_idx >> 6) & 0x3FU);
        return o;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived 7-Slot OoO Reference)
// ============================================================================
class FP_ExecCluster_Checker {
public:
    enum class SlotTrackState : uint8_t {
        IDLE = 0,
        LAUNCH_NEXT,       // Launched on previous cycle -> must be FP_LAUNCH now (sub_free=0)
        ACTIVE,            // In FP_BUSY or FP_SKID (sub_free=0)
        EXPECT_FREE_NEXT,  // Retired via CDB or killed in FP_LAUNCH -> must be sub_free=1 now
        KILLED_DRAINING    // Killed in FP_BUSY or FP_SKID -> must never WB, must free within timeout
    };

    struct SlotEntry {
        SlotTrackState state       = SlotTrackState::IDLE;
        uint64_t       seq_id      = 0;
        uint64_t       launch_cyc  = 0;
        uint64_t       kill_cyc    = 0;
        uint8_t        src_port    = 0;
        uint8_t        hart        = 0;
        uint8_t        frm_eff     = 0;
        PortReq        req{};
        uint8_t        bmask       = 0;
        bool           had_clear   = false;
        bool           held_int_skid = false;
        dv::NegPolicy  neg_policy  = dv::NegPolicy::NORMAL;
        GoldenResult   golden{};
    };

    struct CycleReport {
        bool        is_reset     = false;
        bool        has_event    = false;
        bool        has_fail     = false;
        int         p0_slot      = -1;
        int         p1_slot      = -1;
        uint64_t    p0_seq       = 0;
        uint64_t    p1_seq       = 0;
        int         cdb_slot[2]  = {-1, -1};
        uint64_t    cdb_seq[2]   = {0, 0};
        std::string event_str;
    };

    std::array<SlotEntry, NUM_SUB> slots{};
    dv::CoverageCollector          cov;
    uint64_t                       mon_seq_id          = 1;
    bool                           prev_was_reset      = true;
    int                            total_checked       = 0;
    int                            pass_count          = 0;
    int                            fail_count          = 0;
    int                            killed_verified     = 0;
    int                            ignored_verified    = 0;
    int                            gigo_verified       = 0;
    int                            dual_retire_count   = 0;
    int                            dual_issue_count    = 0;
    int                            max_concurrent_busy = 0;
    int                            int_port1_blocks    = 0;
    int                            p1_skip_int_count   = 0;
    int                            consec_int_single   = 0;

    FP_ExecCluster_Checker() { init_coverage_bins(); }

    void init_coverage_bins() {
        const char* ops[] = {
            "FADD.S", "FADD.D", "FSUB.S", "FSUB.D", "FMUL.S", "FMUL.D",
            "FDIV.S", "FDIV.D", "FSQRT.S", "FSQRT.D",
            "FMADD.S", "FMADD.D", "FMSUB.S", "FMSUB.D", "FNMSUB.S", "FNMSUB.D", "FNMADD.S", "FNMADD.D",
            "FSGNJ.S", "FSGNJN.S", "FSGNJX.S", "FSGNJ.D", "FSGNJN.D", "FSGNJX.D",
            "FMIN.S", "FMAX.S", "FMIN.D", "FMAX.D",
            "FCVT.S.D", "FCVT.D.S",
            "FLE.S", "FLT.S", "FEQ.S", "FLE.D", "FLT.D", "FEQ.D",
            "FCVT.W.S", "FCVT.WUS", "FCVT.W.D", "FCVT.WUD",
            "FCVT.S.W", "FCVT.SWU", "FCVT.D.W", "FCVT.DWU",
            "FMV.X.W", "FCLASS.S", "FCLASS.D", "FMV.W.X"
        };
        for (const char* o : ops) cov.define(std::string("op/") + o);

        const char* bins[] = {
            "port/P0_ACU", "port/P0_FMA", "port/P0_DIV", "port/P1_ACU", "port/P1_DIV",
            "dual/ACU_ACU", "dual/DIV_DIV", "dual/FMA_ACU", "dual/FMA_DIV", "dual/DIV_ACU", "dual/ACU_DIV",
            "conc/all_7_busy", "conc/acu_all_3_busy", "conc/fma_all_2_busy", "conc/div_all_2_busy",
            "slot/S0_DIV0", "slot/S1_DIV1", "slot/S2_FMA0", "slot/S3_FMA1",
            "slot/S4_ACU0", "slot/S5_ACU1", "slot/S6_ACU2",
            "cdb/single_retire", "cdb/dual_retire",
            "cdb/dual_fp0_fp1", "cdb/dual_int0_fp1",
            "cdb/int_port1_blocked", "cdb/fp0_blocks_int1",
            "cdb/p1_skip_int_for_fp", "cdb/int_3way_serialized",
            "cdb/prio_DIV_over_DIV", "cdb/prio_DIV_over_FMA", "cdb/prio_DIV_over_ACU",
            "cdb/prio_FMA_over_FMA", "cdb/prio_FMA_over_ACU", "cdb/prio_ACU_over_ACU",
            "cdb/skid_backpressure_hold",
            "rm/RNE", "rm/RTZ", "rm/RDN", "rm/RUP", "rm/RMM", "rm/DYN_frm",
            "fflags/NV", "fflags/DZ", "fflags/OF", "fflags/UF", "fflags/NX", "fflags/CLEAN",
            "sideband/rd_is_int_0", "sideband/rd_is_int_1", "sideband/rd_we_0", "sideband/rd_we_1",
            "spec/flush_at_launch_gate", "spec/flush_in_FP_LAUNCH", "spec/flush_in_FP_BUSY_OR_SKID",
            "spec/br_mispred_at_launch_gate", "spec/br_mispred_in_FP_LAUNCH", "spec/br_mispred_in_FP_BUSY_OR_SKID",
            "spec/br_mispred_int_held_in_skid",
            "spec/br_clear_at_launch", "spec/br_clear_in_flight", "spec/br_selective_survive",
            "spec/mid_flight_reset",
            "smt/hart0_retire", "smt/hart1_retire",
            "smt/dual_hart_dual_issue", "smt/dual_hart_dual_cdb",
            "smt/dyn_frm_h0_h1_diff",
            "smt/flush_h0_isolates_h1", "smt/flush_h1_isolates_h0",
            "smt/flush_skid_promotes_sibling",
            "smt/br_mispred_isolates_sibling", "smt/br_clear_isolates_sibling",
            "smt/simul_flush_and_sibling_br",
            "neg/doc_err_p1_fma_ignored", "neg/doc_err_ctrl_invalid", "neg/doc_err_sp_unboxed",
            "neg/doc_err_class_full", "neg/pure_gigo_rm", "neg/pure_gigo_funct3"
        };
        for (const char* b : bins) cov.define(b);
    }

    void record_fail(CycleReport& rep, uint64_t cycle, const std::string& msg) {
        fail_count++;
        total_checked++;
        rep.has_fail  = true;
        rep.has_event = true;
        if (!rep.event_str.empty()) rep.event_str += " | ";
        rep.event_str += "FAIL: " + msg;
        std::cerr << "[FAIL cyc=" << cycle << "] " << msg << "\n";
    }

    void record_pass_event(CycleReport& rep, const std::string& msg) {
        rep.has_event = true;
        if (!rep.event_str.empty()) rep.event_str += " | ";
        rep.event_str += msg;
    }

    bool any_active() const {
        for (int s = 0; s < NUM_SUB; ++s) {
            if (slots[s].state != SlotTrackState::IDLE) return true;
        }
        return false;
    }

    CycleReport step(const InPinSnapshot& in, const OutPinSnapshot& out) {
        CycleReport rep{};
        const uint64_t cyc = in.cycle;

        // Handle synchronous reset
        if (in.reset) {
            bool was_busy = any_active();
            if (was_busy) cov.hit("spec/mid_flight_reset");
            for (int s = 0; s < NUM_SUB; ++s) slots[s] = SlotEntry{};
            prev_was_reset = true;
            rep.is_reset   = true;
            rep.event_str  = was_busy ? "MID-FLIGHT RESET" : "RESET";
            return rep;
        }

        // First cycle after reset: all 7 slots must be free and CDB idle
        if (prev_was_reset) {
            prev_was_reset = false;
            if (out.subcore_free != 0x7FU || out.acu_free_cnt != 3 ||
                out.fma_free_cnt != 2 || out.div_free_cnt != 2 || out.wb_fp_valid != 0) {
                std::ostringstream oss;
                oss << "Post-reset state mismatch: subcore_free=" << dv::fmt_hex8(out.subcore_free)
                    << " cnts=(" << (int)out.acu_free_cnt << "," << (int)out.fma_free_cnt
                    << "," << (int)out.div_free_cnt << ") wb_valid=" << (int)out.wb_fp_valid;
                record_fail(rep, cyc, oss.str());
            }
        }

        // --------------------------------------------------------------------
        // Step 1: Verify subcore_free bitmask & *_free_cnt invariants + slot transitions
        // --------------------------------------------------------------------
        uint8_t exp_acu_cnt = popcount_u8(out.subcore_free & 0x07U);
        uint8_t exp_fma_cnt = popcount_u8((out.subcore_free >> 3) & 0x03U);
        uint8_t exp_div_cnt = popcount_u8((out.subcore_free >> 5) & 0x03U);
        if (out.acu_free_cnt != exp_acu_cnt || out.fma_free_cnt != exp_fma_cnt || out.div_free_cnt != exp_div_cnt) {
            std::ostringstream oss;
            oss << "Free count mismatch: subcore_free=" << dv::fmt_hex8(out.subcore_free)
                << " exp=(" << (int)exp_acu_cnt << "," << (int)exp_fma_cnt << "," << (int)exp_div_cnt
                << ") got=(" << (int)out.acu_free_cnt << "," << (int)out.fma_free_cnt
                << "," << (int)out.div_free_cnt << ")";
            record_fail(rep, cyc, oss.str());
        }

        int busy_cnt = 7 - static_cast<int>(popcount_u8(out.subcore_free));
        if (busy_cnt > max_concurrent_busy) max_concurrent_busy = busy_cnt;
        if (out.subcore_free == 0x00U) cov.hit("conc/all_7_busy");
        if (out.acu_free_cnt == 0U)    cov.hit("conc/acu_all_3_busy");
        if (out.fma_free_cnt == 0U)    cov.hit("conc/fma_all_2_busy");
        if (out.div_free_cnt == 0U)    cov.hit("conc/div_all_2_busy");

        // Reconcile per-slot expected sub_free status from previous posedge
        for (int s = 0; s < NUM_SUB; ++s) {
            bool dut_free = is_slot_free_in_mask(out.subcore_free, s);
            auto& sl = slots[s];

            if (sl.state == SlotTrackState::IDLE) {
                if (!dut_free) {
                    std::ostringstream oss;
                    oss << slot_name(s) << " unexpectedly busy (sub_free=0) with no launched op";
                    record_fail(rep, cyc, oss.str());
                }
            } else if (sl.state == SlotTrackState::LAUNCH_NEXT) {
                if (dut_free) {
                    std::ostringstream oss;
                    oss << slot_name(s) << " SEQ#" << sl.seq_id
                        << " failed to assert busy (sub_free=1 on cycle after launch)";
                    record_fail(rep, cyc, oss.str());
                    sl = SlotEntry{};
                }
                // Remains in LAUNCH_NEXT for this cycle (meaning DUT is currently in FP_LAUNCH)
            } else if (sl.state == SlotTrackState::EXPECT_FREE_NEXT) {
                if (!dut_free) {
                    std::ostringstream oss;
                    oss << slot_name(s) << " SEQ#" << sl.seq_id
                        << " did not return to FP_IDLE (sub_free=0) on cycle after retire/FP_LAUNCH-kill";
                    record_fail(rep, cyc, oss.str());
                }
                sl = SlotEntry{};
            } else if (sl.state == SlotTrackState::ACTIVE) {
                if (dut_free) {
                    std::ostringstream oss;
                    oss << slot_name(s) << " SEQ#" << sl.seq_id
                        << " prematurely returned to FP_IDLE without CDB writeback or kill";
                    record_fail(rep, cyc, oss.str());
                    sl = SlotEntry{};
                } else if (cyc - sl.launch_cyc > 64) {
                    std::ostringstream oss;
                    oss << slot_name(s) << " SEQ#" << sl.seq_id
                        << " timed out (>64c without CDB completion)";
                    record_fail(rep, cyc, oss.str());
                    sl = SlotEntry{};
                }
            } else if (sl.state == SlotTrackState::KILLED_DRAINING) {
                if (dut_free) {
                    // Killed leaf subcore finished cleanly and dropped its result!
                    killed_verified++;
                    total_checked++;
                    pass_count++;
                    record_pass_event(rep, std::string("RECLAIM ") + slot_short(s) +
                                           " #" + std::to_string(sl.seq_id) + " (killed)");
                    sl = SlotEntry{};
                } else if (cyc - sl.launch_cyc > 55) {
                    std::ostringstream oss;
                    oss << slot_name(s) << " SEQ#" << sl.seq_id
                        << " killed slot hung (>55c without returning to FP_IDLE)";
                    record_fail(rep, cyc, oss.str());
                    sl = SlotEntry{};
                }
            }
        }

        // --------------------------------------------------------------------
        // Step 2: Verify Combinational CDB Writeback Outputs (`wb_fp_*`)
        // --------------------------------------------------------------------
        if (out.wb_fp_valid == 0x2U) {
            record_fail(rep, cyc, "Invalid CDB strobe wb_fp_valid=2'b10 (Port 1 valid without Port 0)");
        }
        if (in.flush_hart == 0x3U && out.wb_fp_valid != 0) {
            std::ostringstream oss;
            oss << "CDB fired (wb_fp_valid=" << (int)out.wb_fp_valid << ") while flush_hart=2'b11";
            record_fail(rep, cyc, oss.str());
        }
        // Spec rule: Port 1 is restricted to FP-destination slots (sub_rd_is_int_q[s] == 0),
        // capping FP->INT retirements at 1/cycle (always via Port 0).
        if (out.cdb[1].valid && out.cdb[1].rd_is_int != 0) {
            std::ostringstream oss;
            oss << "CDB1 retired INT-dest op (wb_fp_rd_is_int[1]=1, prd=" << (int)out.cdb[1].prd
                << ", rob=" << (int)out.cdb[1].rob_idx
                << ") violating Port 1 FP-destination-only spec!";
            record_fail(rep, cyc, oss.str());
        }
        if (out.cdb[0].valid && out.cdb[0].rd_is_int && out.cdb[1].valid && out.cdb[1].rd_is_int) {
            record_fail(rep, cyc, "More than one FP->INT writeback retired on the same cycle!");
        }

        const uint8_t br_bit = static_cast<uint8_t>(1U << (in.br_resolve_ckpt_id & 3U));
        const bool br_mispred_now = (in.br_resolve_valid != 0 && in.br_resolve_mispred != 0);
        const bool br_clear_now   = (in.br_resolve_valid != 0 && in.br_resolve_mispred == 0);
        const uint8_t br_h        = in.br_resolve_hart & 1U;

        auto slot_flushed_now = [&](uint8_t h) -> bool {
            return ((in.flush_hart >> (h & 1U)) & 1U) != 0;
        };
        auto slot_mispred_now = [&](uint8_t h, uint8_t bmask) -> bool {
            return br_mispred_now && (br_h == (h & 1U)) && ((bmask & br_bit) != 0);
        };

        // Identify slots guaranteed to be ready in FP_SKID on this cycle (non-GIGO ops
        // whose leaf execution latency has elapsed and are not flushed/squashed for their hart).
        std::array<bool, NUM_SUB> known_skid{};
        bool flushed_skid_present = false;
        for (int s = 0; s < NUM_SUB; ++s) {
            const auto& sl = slots[s];
            if (sl.state != SlotTrackState::ACTIVE) continue;
            if (sl.neg_policy == dv::NegPolicy::PURE_GIGO) continue;
            if (cyc >= sl.launch_cyc + sl.golden.expected_latency + 1) {
                if (slot_flushed_now(sl.hart)) {
                    flushed_skid_present = true;
                    continue;
                }
                if (slot_mispred_now(sl.hart, sl.bmask)) continue;
                known_skid[s] = true;
            }
        }

        int retired_slots[2] = {-1, -1};
        for (int c = 0; c < 2; ++c) {
            if (!out.cdb[c].valid) continue;
            const CdbLane& lane = out.cdb[c];

            // Find matching active slot by ROB index (and verify not killed/squashed)
            int matched = -1;
            for (int s = 0; s < NUM_SUB; ++s) {
                const auto& sl = slots[s];
                if (sl.state == SlotTrackState::ACTIVE && sl.req.rob_idx == lane.rob_idx) {
                    matched = s;
                    break;
                }
            }
            if (matched < 0) {
                // Check if it erroneously came from a killed or FP_LAUNCH slot!
                std::ostringstream oss;
                oss << "CDB" << c << " unexpected writeback rob_idx=" << (int)lane.rob_idx
                    << " prd=" << (int)lane.prd << " data=" << dv::fmt_hex64(lane.data);
                for (int s = 0; s < NUM_SUB; ++s) {
                    if (slots[s].state != SlotTrackState::IDLE && slots[s].req.rob_idx == lane.rob_idx) {
                        oss << " (matched " << slot_name(s) << " SEQ#" << slots[s].seq_id
                            << " in invalid/killed state=" << (int)slots[s].state << ")";
                    }
                }
                record_fail(rep, cyc, oss.str());
                continue;
            }

            SlotEntry& sl = slots[matched];
            retired_slots[c] = matched;
            rep.cdb_slot[c]  = matched;
            rep.cdb_seq[c]   = sl.seq_id;

            // Spec rule: FP_SKID must NOT request CDB if flushed or squashed for its owning hart!
            if (slot_flushed_now(sl.hart)) {
                std::ostringstream oss;
                oss << "CDB" << c << " retired flushed " << slot_name(matched)
                    << " H" << (int)sl.hart << " SEQ#" << sl.seq_id
                    << " while flush_hart=0x" << std::hex << (int)in.flush_hart << std::dec;
                record_fail(rep, cyc, oss.str());
                sl.state = SlotTrackState::EXPECT_FREE_NEXT;
                continue;
            }
            if (slot_mispred_now(sl.hart, sl.bmask)) {
                std::ostringstream oss;
                oss << "CDB" << c << " retired squashed " << slot_name(matched)
                    << " H" << (int)sl.hart << " SEQ#" << sl.seq_id
                    << " (bmask=0x" << std::hex << (int)sl.bmask
                    << " br_h=" << std::dec << (int)br_h
                    << " ckpt=" << (int)in.br_resolve_ckpt_id << ")";
                record_fail(rep, cyc, oss.str());
                sl.state = SlotTrackState::EXPECT_FREE_NEXT;
                continue;
            }

            if (flushed_skid_present && in.flush_hart != 0) {
                cov.hit("smt/flush_skid_promotes_sibling");
            }

            uint64_t lat = cyc - sl.launch_cyc;
            if (lat < 2) {
                std::ostringstream oss;
                oss << "CDB" << c << " " << slot_name(matched) << " SEQ#" << sl.seq_id
                    << " impossibly short latency=" << lat << "c (min 2c: IDLE->LAUNCH->SKID)";
                record_fail(rep, cyc, oss.str());
            }

            // Detect FP_SKID backpressure hold (latency > leaf_expected + 1)
            if (sl.neg_policy != dv::NegPolicy::PURE_GIGO && lat > sl.golden.expected_latency + 1) {
                cov.hit("cdb/skid_backpressure_hold");
            }

            // Sideband metadata check (applies to ALL policies including PURE_GIGO)
            bool meta_ok = (lane.prd == sl.req.prd) &&
                           (lane.rd_we == sl.req.rd_we) &&
                           (lane.rd_is_int == sl.req.rd_is_int) &&
                           (lane.rob_idx == sl.req.rob_idx);

            if (sl.neg_policy == dv::NegPolicy::PURE_GIGO) {
                if (!meta_ok) {
                    std::ostringstream oss;
                    oss << "CDB" << c << " GIGO " << slot_name(matched) << " SEQ#" << sl.seq_id
                        << " sideband mismatch exp(prd=" << (int)sl.req.prd
                        << ",we=" << (int)sl.req.rd_we << ",int=" << (int)sl.req.rd_is_int
                        << ",rob=" << (int)sl.req.rob_idx << ") got(prd=" << (int)lane.prd
                        << ",we=" << (int)lane.rd_we << ",int=" << (int)lane.rd_is_int
                        << ",rob=" << (int)lane.rob_idx << ")";
                    record_fail(rep, cyc, oss.str());
                } else {
                    total_checked++;
                    pass_count++;
                    gigo_verified++;
                    record_pass_event(rep, "CDB" + std::to_string(c) + " #" + std::to_string(sl.seq_id) +
                                           " (" + std::to_string(lat) + "c) GIGO-SAFE -> PASS");
                }
            } else {
                bool data_ok  = (lane.data == sl.golden.result);
                bool flags_ok = (lane.fflags == sl.golden.fflags);

                if (!meta_ok || !data_ok || !flags_ok) {
                    std::ostringstream oss;
                    oss << "CDB" << c << " " << slot_name(matched) << " H" << (int)sl.hart
                        << " SEQ#" << sl.seq_id
                        << " " << trim_spaces(op_mnemonic_8(sl.req.fpu_ctrl, sl.req.funct3, sl.req.fmt, sl.req.rs2_subop))
                        << " opA=" << dv::fmt_hex64(sl.req.opA)
                        << " opB=" << dv::fmt_hex64(sl.req.opB)
                        << " opC=" << dv::fmt_hex64(sl.req.opC)
                        << " rs1=" << dv::fmt_hex32(sl.req.rs1_int)
                        << " f3=" << (int)sl.req.funct3 << " frm=" << (int)sl.frm_eff
                        << " exp(data=" << dv::fmt_hex64(sl.golden.result)
                        << ",flg=" << fflags_str(sl.golden.fflags)
                        << ",prd=" << (int)sl.req.prd << ",we=" << (int)sl.req.rd_we
                        << ",int=" << (int)sl.req.rd_is_int << ",rob=" << (int)sl.req.rob_idx
                        << ") got(data=" << dv::fmt_hex64(lane.data)
                        << ",flg=" << fflags_str(lane.fflags)
                        << ",prd=" << (int)lane.prd << ",we=" << (int)lane.rd_we
                        << ",int=" << (int)lane.rd_is_int << ",rob=" << (int)lane.rob_idx << ")";
                    record_fail(rep, cyc, oss.str());
                } else {
                    total_checked++;
                    pass_count++;
                    record_pass_event(rep, "CDB" + std::to_string(c) + " #" + std::to_string(sl.seq_id) +
                                           " (" + std::to_string(lat) + "c) PASS");

                    // Functional coverage hits on passing completions
                    cov.hit(slot_cov_name(matched));
                    cov.hit(sl.hart ? "smt/hart1_retire" : "smt/hart0_retire");
                    cov.hit("op/" + trim_spaces(op_mnemonic_8(sl.req.fpu_ctrl, sl.req.funct3,
                                                              sl.req.fmt, sl.req.rs2_subop)));
                    cov.hit(sl.req.rd_is_int ? "sideband/rd_is_int_1" : "sideband/rd_is_int_0");
                    cov.hit(sl.req.rd_we ? "sideband/rd_we_1" : "sideband/rd_we_0");
                    if (lane.fflags == 0) cov.hit("fflags/CLEAN");
                    if (lane.fflags & FLAG_NV) cov.hit("fflags/NV");
                    if (lane.fflags & FLAG_DZ) cov.hit("fflags/DZ");
                    if (lane.fflags & FLAG_OF) cov.hit("fflags/OF");
                    if (lane.fflags & FLAG_UF) cov.hit("fflags/UF");
                    if (lane.fflags & FLAG_NX) cov.hit("fflags/NX");
                    if (op_uses_rm(sl.req.fpu_ctrl)) {
                        if (sl.req.funct3 == RM_DYN) cov.hit("rm/DYN_frm");
                        uint8_t eff_rm = (sl.req.funct3 == RM_DYN) ? sl.frm_eff : sl.req.funct3;
                        cov.hit(std::string("rm/") + rm_name_3(eff_rm));
                    }
                    if (sl.neg_policy == dv::NegPolicy::DOC_ERROR) {
                        cov.hit("neg/doc_err_sp_unboxed");
                    }
                    if (sl.had_clear) {
                        cov.hit("spec/br_selective_survive");
                    }
                }
            }

            // Slot won CDB grant -> must return to FP_IDLE on next cycle!
            sl.state = SlotTrackState::EXPECT_FREE_NEXT;
        }

        // Check CDB strict fixed-priority order & Port 1 FP-only arbitration invariants
        if (out.wb_fp_valid == 0x1U) {
            cov.hit("cdb/single_retire");
        } else if (out.wb_fp_valid == 0x3U) {
            dual_retire_count++;
            cov.hit("cdb/dual_retire");
            if (hart_of_rob(out.cdb[0].rob_idx) != hart_of_rob(out.cdb[1].rob_idx)) {
                cov.hit("smt/dual_hart_dual_cdb");
            }
            if (out.cdb[0].rd_is_int == 0 && out.cdb[1].rd_is_int == 0) {
                cov.hit("cdb/dual_fp0_fp1");
            } else if (out.cdb[0].rd_is_int == 1 && out.cdb[1].rd_is_int == 0) {
                cov.hit("cdb/dual_int0_fp1");
            }
            if (retired_slots[0] >= 0 && retired_slots[1] >= 0) {
                int s0 = retired_slots[0], s1 = retired_slots[1];
                if (s0 >= s1) {
                    std::ostringstream oss;
                    oss << "CDB priority violation: CDB0=" << slot_name(s0)
                        << " CDB1=" << slot_name(s1) << " (expected strict slot0 < slot1)";
                    record_fail(rep, cyc, oss.str());
                } else {
                    auto cls_tag = [](int s) -> std::string {
                        if (s <= 1) return "DIV";
                        if (s <= 3) return "FMA";
                        return "ACU";
                    };
                    cov.hit("cdb/prio_" + cls_tag(s0) + "_over_" + cls_tag(s1));
                }
            }
        }

        // Verify exact arbiter behavior against every slot guaranteed to be in FP_SKID
        for (int s = 0; s < NUM_SUB; ++s) {
            if (!known_skid[s]) continue;
            if (out.wb_fp_valid == 0x0U) {
                std::ostringstream oss;
                oss << slot_name(s) << " H" << (int)slots[s].hart << " SEQ#" << slots[s].seq_id
                    << " ready in FP_SKID but CDB0 remained idle (wb_fp_valid=0)";
                record_fail(rep, cyc, oss.str());
            } else if (retired_slots[0] >= 0 && s < retired_slots[0]) {
                std::ostringstream oss;
                oss << "CDB0 priority violation: " << slot_name(s) << " SEQ#" << slots[s].seq_id
                    << " ready in FP_SKID was bypassed by lower-priority "
                    << slot_name(retired_slots[0]);
                record_fail(rep, cyc, oss.str());
            } else if (s != retired_slots[0]) {
                if (slots[s].req.rd_is_int == 0) {
                    // Ready FP-dest slot MUST either win CDB1 or lose to an even higher-priority FP-dest slot
                    if (out.wb_fp_valid != 0x3U) {
                        std::ostringstream oss;
                        oss << "CDB1 failed to grant ready FP-dest " << slot_name(s)
                            << " SEQ#" << slots[s].seq_id << " (wb_fp_valid=" << (int)out.wb_fp_valid << ")";
                        record_fail(rep, cyc, oss.str());
                    } else if (retired_slots[1] >= 0 && s < retired_slots[1]) {
                        std::ostringstream oss;
                        oss << "CDB1 priority violation: ready FP-dest " << slot_name(s)
                            << " SEQ#" << slots[s].seq_id << " bypassed by lower-priority "
                            << slot_name(retired_slots[1]);
                        record_fail(rep, cyc, oss.str());
                    }
                } else {
                    // Ready INT-dest slot with s > retired_slots[0]: MUST be held in FP_SKID (never CDB1!)
                    slots[s].held_int_skid = true;
                    if (out.wb_fp_valid == 0x1U && retired_slots[0] >= 0) {
                        int_port1_blocks++;
                        if (slots[retired_slots[0]].req.rd_is_int == 1) {
                            cov.hit("cdb/int_port1_blocked");
                        } else {
                            cov.hit("cdb/fp0_blocks_int1");
                        }
                    } else if (out.wb_fp_valid == 0x3U && retired_slots[1] > s) {
                        p1_skip_int_count++;
                        cov.hit("cdb/p1_skip_int_for_fp");
                    }
                }
            }
        }

        // Track 3-way consecutive INT-dest serialization on CDB0 (with CDB1 idle)
        if (out.wb_fp_valid == 0x1U && out.cdb[0].rd_is_int == 1) {
            consec_int_single++;
            if (consec_int_single >= 3) cov.hit("cdb/int_3way_serialized");
        } else {
            consec_int_single = 0;
        }

        // --------------------------------------------------------------------
        // Step 3: Process Per-Hart flush_hart & br_resolve on In-Flight Slots (posedge)
        // --------------------------------------------------------------------
        if (in.flush_hart != 0) {
            std::string ftag = (in.flush_hart == 0x3U) ? "FLUSH_H01"
                             : (in.flush_hart == 0x1U) ? "FLUSH_H0" : "FLUSH_H1";
            record_pass_event(rep, ftag);
        }
        if (br_mispred_now) {
            record_pass_event(rep, "BR_MISPRED(H" + std::to_string(br_h) +
                                   ",ckpt=" + std::to_string(in.br_resolve_ckpt_id) + ")");
        } else if (br_clear_now) {
            record_pass_event(rep, "BR_CLEAR(H" + std::to_string(br_h) +
                                   ",ckpt=" + std::to_string(in.br_resolve_ckpt_id) + ")");
        }
        if ((in.flush_hart == 0x1U && in.br_resolve_valid && br_h == 1U) ||
            (in.flush_hart == 0x2U && in.br_resolve_valid && br_h == 0U)) {
            cov.hit("smt/simul_flush_and_sibling_br");
        }

        for (int s = 0; s < NUM_SUB; ++s) {
            auto& sl = slots[s];
            if (sl.state != SlotTrackState::LAUNCH_NEXT && sl.state != SlotTrackState::ACTIVE) continue;

            bool s_flushed = slot_flushed_now(sl.hart);
            bool s_mispred = slot_mispred_now(sl.hart, sl.bmask);
            bool s_clear   = br_clear_now && (br_h == sl.hart) && ((sl.bmask & br_bit) != 0);

            // Coverage for sibling-hart isolation
            if (!s_flushed && in.flush_hart != 0) {
                cov.hit(sl.hart ? "smt/flush_h0_isolates_h1" : "smt/flush_h1_isolates_h0");
            }
            if (br_mispred_now && (br_h != sl.hart) && ((sl.bmask & br_bit) != 0)) {
                cov.hit("smt/br_mispred_isolates_sibling");
            }
            if (br_clear_now && (br_h != sl.hart) && ((sl.bmask & br_bit) != 0)) {
                cov.hit("smt/br_clear_isolates_sibling");
            }

            if (s_flushed || s_mispred) {
                if (sl.state == SlotTrackState::LAUNCH_NEXT) {
                    // In FP_LAUNCH -> suppresses start, returns immediately to FP_IDLE on next cycle!
                    cov.hit(s_flushed ? "spec/flush_in_FP_LAUNCH" : "spec/br_mispred_in_FP_LAUNCH");
                    killed_verified++;
                    total_checked++;
                    pass_count++;
                    sl.state = SlotTrackState::EXPECT_FREE_NEXT;
                } else {
                    cov.hit(s_flushed ? "spec/flush_in_FP_BUSY_OR_SKID" : "spec/br_mispred_in_FP_BUSY_OR_SKID");
                    if (!s_flushed && sl.held_int_skid) cov.hit("spec/br_mispred_int_held_in_skid");
                    sl.kill_cyc = cyc;
                    sl.state    = SlotTrackState::KILLED_DRAINING;
                }
            } else {
                if (br_mispred_now && (br_h == sl.hart)) {
                    cov.hit("spec/br_selective_survive");
                }
                if (s_clear) {
                    sl.bmask &= static_cast<uint8_t>(~br_bit);
                    sl.had_clear = true;
                    cov.hit("spec/br_clear_in_flight");
                }
                if (sl.state == SlotTrackState::LAUNCH_NEXT) {
                    sl.state = SlotTrackState::ACTIVE;
                }
            }
        }

        // --------------------------------------------------------------------
        // Step 4: Process Port 0 & Port 1 Asymmetric 2-Wide Dispatch (posedge)
        // --------------------------------------------------------------------
        auto try_launch = [&](const PortReq& req, bool is_p1, int exclude_slot) -> int {
            if (!req.valid) return -1;

            if (req.fpu_ctrl == CTRL_INVALID) {
                cov.hit("neg/doc_err_ctrl_invalid");
                ignored_verified++;
                return -1;
            }
            SubClass cls = classify_ctrl(req.fpu_ctrl);
            if (is_p1 && cls == SubClass::FMA) {
                cov.hit("neg/doc_err_p1_fma_ignored");
                ignored_verified++;
                return -1;
            }
            uint8_t h = hart_of_rob(req.rob_idx);
            if (slot_flushed_now(h)) {
                cov.hit("spec/flush_at_launch_gate");
                ignored_verified++;
                return -1;
            }
            if (slot_mispred_now(h, req.bmask)) {
                cov.hit("spec/br_mispred_at_launch_gate");
                ignored_verified++;
                return -1;
            }

            int slot = find_lowest_free_slot(cls, out.subcore_free, exclude_slot);
            if (slot < 0) {
                cov.hit("neg/doc_err_class_full");
                ignored_verified++;
                return -1;
            }

            SlotEntry e{};
            e.state      = SlotTrackState::LAUNCH_NEXT;
            e.seq_id     = mon_seq_id++;
            e.launch_cyc = cyc;
            e.src_port   = is_p1 ? 1U : 0U;
            e.hart       = h;
            e.frm_eff    = frm_for_hart(in.frm_in_h, h);
            e.req        = req;
            e.bmask      = req.bmask;
            if (br_clear_now && (br_h == h) && (e.bmask & br_bit)) {
                e.bmask &= static_cast<uint8_t>(~br_bit);
                e.had_clear = true;
                cov.hit("spec/br_clear_at_launch");
            } else if (br_clear_now && (br_h != h) && (e.bmask & br_bit)) {
                cov.hit("smt/br_clear_isolates_sibling");
            }
            e.neg_policy = classify_neg_policy(req, in.frm_in_h, is_p1);

            if (e.neg_policy == dv::NegPolicy::PURE_GIGO) {
                uint8_t eff_rm = (req.funct3 == RM_DYN) ? e.frm_eff : req.funct3;
                if (op_uses_rm(req.fpu_ctrl) && (eff_rm == 5 || eff_rm == 6)) {
                    cov.hit("neg/pure_gigo_rm");
                } else {
                    cov.hit("neg/pure_gigo_funct3");
                }
            } else {
                // Compute independent IEEE-754 golden result (minus FPU.sv's +2c wrapper offset)
                GoldenResult gr = golden_fpu_top(
                    req.fpu_ctrl, req.funct3, req.fmt, req.rs2_subop,
                    e.frm_eff, req.opA, req.opB, is_p1 ? 0ULL : req.opC, req.rs1_int);
                if (gr.expected_latency >= 2) gr.expected_latency -= 2;
                e.golden = gr;
            }

            slots[slot] = e;

            // Port routing coverage
            if (!is_p1) {
                if (cls == SubClass::ACU)      cov.hit("port/P0_ACU");
                else if (cls == SubClass::FMA) cov.hit("port/P0_FMA");
                else if (cls == SubClass::DIV) cov.hit("port/P0_DIV");
            } else {
                if (cls == SubClass::ACU)      cov.hit("port/P1_ACU");
                else if (cls == SubClass::DIV) cov.hit("port/P1_DIV");
            }
            return slot;
        };

        int s0 = try_launch(in.p0, /*is_p1=*/false, -1);
        int s1 = try_launch(in.p1, /*is_p1=*/true,  s0);
        rep.p0_slot = s0;
        rep.p1_slot = s1;
        if (s0 >= 0) {
            rep.p0_seq = slots[s0].seq_id;
            rep.has_event = true;
        }
        if (s1 >= 0) {
            rep.p1_seq = slots[s1].seq_id;
            rep.has_event = true;
        }
        if (s0 >= 0 || s1 >= 0) {
            std::ostringstream lss;
            lss << "LAUNCH ";
            if (s0 >= 0) lss << "#" << rep.p0_seq;
            if (s0 >= 0 && s1 >= 0) lss << ", ";
            if (s1 >= 0) lss << "#" << rep.p1_seq;
            record_pass_event(rep, lss.str());
        }
        if (s0 >= 0 && s1 >= 0) {
            dual_issue_count++;
            if (slots[s0].hart != slots[s1].hart) {
                cov.hit("smt/dual_hart_dual_issue");
                if (in.p0.funct3 == RM_DYN && in.p1.funct3 == RM_DYN &&
                    op_uses_rm(in.p0.fpu_ctrl) && op_uses_rm(in.p1.fpu_ctrl) &&
                    slots[s0].frm_eff != slots[s1].frm_eff) {
                    cov.hit("smt/dyn_frm_h0_h1_diff");
                }
            }
            SubClass c0 = classify_ctrl(in.p0.fpu_ctrl);
            SubClass c1 = classify_ctrl(in.p1.fpu_ctrl);
            auto cn = [](SubClass c) -> std::string {
                if (c == SubClass::DIV) return "DIV";
                if (c == SubClass::FMA) return "FMA";
                return "ACU";
            };
            cov.hit("dual/" + cn(c0) + "_" + cn(c1));
        }

        if (!rep.has_event) {
            rep.event_str = (out.subcore_free == 0x7FU) ? "IDLE" : "BUSY (in-flight)";
        }
        return rep;
    }
};

// ============================================================================
// Trace Formatter (Strict Column Width Alignment)
// ============================================================================
std::string format_trace_cols(const InPinSnapshot& in, const OutPinSnapshot& out,
                              const FP_ExecCluster_Checker::CycleReport& rep) {
    // Col 1: Free(A,F,D) = 13 chars -> " 7F(3,2,2)   "
    char free_buf[24];
    std::snprintf(free_buf, sizeof(free_buf), " %02X(%u,%u,%u)  ",
                  out.subcore_free, out.acu_free_cnt, out.fma_free_cnt, out.div_free_cnt);
    std::string col_free = pad_col(free_buf, 13);

    // Col 2: Issue (P0 / P1) = 38 chars (includes hart h0/h1)
    std::string iss;
    if (rep.is_reset) {
        iss = " RESET";
    } else if (rep.p0_slot < 0 && rep.p1_slot < 0) {
        iss = " -";
    } else {
        std::ostringstream oss;
        oss << " ";
        if (rep.p0_slot >= 0) {
            oss << "P0:" << slot_short(rep.p0_slot) << "h" << (int)hart_of_rob(in.p0.rob_idx) << " "
                << trim_spaces(op_mnemonic_8(in.p0.fpu_ctrl, in.p0.funct3, in.p0.fmt, in.p0.rs2_subop));
        } else {
            oss << "P0:-";
        }
        oss << " / ";
        if (rep.p1_slot >= 0) {
            oss << "P1:" << slot_short(rep.p1_slot) << "h" << (int)hart_of_rob(in.p1.rob_idx) << " "
                << trim_spaces(op_mnemonic_8(in.p1.fpu_ctrl, in.p1.funct3, in.p1.fmt, in.p1.rs2_subop));
        } else {
            oss << "P1:-";
        }
        iss = oss.str();
    }
    std::string col_iss = pad_col(iss, 38);

    // Col 3 & 4: CDB0 / CDB1 = 38 chars each (includes domain tag I/F & hart h0/h1)
    auto fmt_cdb = [&](int c) -> std::string {
        if (!out.cdb[c].valid) return pad_col(" -", 38);
        char dom = out.cdb[c].rd_is_int ? 'I' : 'F';
        char buf[64];
        std::snprintf(buf, sizeof(buf), " %s%ch%u #%04llu 0x%016llX %s ",
                      slot_short(rep.cdb_slot[c]),
                      dom,
                      static_cast<unsigned>(hart_of_rob(out.cdb[c].rob_idx)),
                      static_cast<unsigned long long>(rep.cdb_seq[c]),
                      static_cast<unsigned long long>(out.cdb[c].data),
                      fflags_str(out.cdb[c].fflags).c_str());
        return pad_col(buf, 38);
    };

    return col_free + "|" + col_iss + "|" + fmt_cdb(0) + "|" + fmt_cdb(1) + "|";
}

}  // namespace

// ============================================================================
// MAIN SIMULATION LOOP
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../FP_ExecCluster.trace");
    dv::SimContext<VFP_ExecCluster_dv> sim(opt.vcd_trace, "FP_ExecCluster_waveform.vcd");

    FP_ExecCluster_Generator  gen;
    gen.generate(opt.seed, opt.len);
    FP_ExecCluster_Driver     drv;
    FP_ExecCluster_InMonitor  in_mon(sim.dut.get());
    FP_ExecCluster_OutMonitor out_mon(sim.dut.get());
    FP_ExecCluster_Checker    chk;
    dv::CycleTraceLogger      log;

    // Exact column widths: Cycle(12) | Free(13) | Issue(38) | CDB0(38) | CDB1(38) | Event & Verdict
    const std::string hdr =
        "   Cycle    | Free(A,F,D) |            Issue (P0 / P1)           |"
        "     CDB0 (SlotDH Seq Data Flg)       |     CDB1 (SlotDH Seq Data Flg)       | Event & Verdict";
    const std::string sep =
        "------------+-------------+--------------------------------------+"
        "--------------------------------------+--------------------------------------+--------------------------";
    if (!log.open(opt.trace_file_path, "FP_ExecCluster", opt.seed, hdr, sep, 175, 10)) {
        std::cerr << "[ERROR] Could not open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    auto run_one_cycle = [&](bool is_reset_cycle, bool drain_mode) {
        if (is_reset_cycle) {
            drv.on_reset();
            drv.drive_idle(sim.dut.get(), /*rst=*/1);
        } else if (drain_mode) {
            drv.drive_idle(sim.dut.get(), /*rst=*/0);
        } else {
            drv.drive_next(sim.dut.get(), gen);
        }

        // Falling edge: evaluate combinational logic (wb_fp_* gated by flush/br_resolve)
        sim.tick_negedge_only();

        // Driver observes CDB writebacks to recycle ROB indices (realistic ROB behavior)
        if (!is_reset_cycle) {
            drv.observe_wb(sim.dut.get());
        }

        // Passive pin-level monitoring (const VFP_ExecCluster_dv* ONLY)
        InPinSnapshot  in_snap  = in_mon.sample(sim.cycle);
        OutPinSnapshot out_snap = out_mon.sample(sim.cycle);
        auto rep = chk.step(in_snap, out_snap);

        bool collapsible = (!rep.has_event && !rep.has_fail);
        std::string key  = rep.is_reset ? "RST"
                         : ("IDLE_" + std::to_string(out_snap.subcore_free));
        log.log_row(sim.cycle, collapsible, key,
                    format_trace_cols(in_snap, out_snap, rep), rep.event_str);

        // Rising edge: advance DUT registers
        sim.tick_posedge_only();
    };

    // 1. Initial Reset (3 cycles)
    for (int i = 0; i < 3; ++i) {
        run_one_cycle(/*is_reset_cycle=*/true, /*drain_mode=*/false);
    }

    // 2. Drive all generated directed + corner + arbitration + speculation + random commands
    constexpr uint64_t kMaxCycles = 200000;
    while (gen.has_next() && sim.cycle < kMaxCycles) {
        run_one_cycle(/*is_reset_cycle=*/false, /*drain_mode=*/false);
    }

    // 3. Drain all in-flight subcores cleanly back to FP_IDLE
    uint64_t drain_cycles = 0;
    while ((chk.any_active() || (sim.dut->subcore_free & 0x7FU) != 0x7FU) && drain_cycles < 100) {
        run_one_cycle(/*is_reset_cycle=*/false, /*drain_mode=*/true);
        drain_cycles++;
    }
    // One extra idle cycle to confirm quiescence
    run_one_cycle(/*is_reset_cycle=*/false, /*drain_mode=*/true);

    if (chk.any_active() || (sim.dut->subcore_free & 0x7FU) != 0x7FU) {
        chk.fail_count++;
        chk.total_checked++;
        std::cerr << "[FAIL] Drain timeout! subcore_free=" << dv::fmt_hex8(sim.dut->subcore_free & 0x7FU)
                  << " active_slots_remaining=" << (chk.any_active() ? 1 : 0) << "\n";
    }

    std::ostringstream extra_trace;
    extra_trace << "Killed=" << chk.killed_verified
                << " | Ignored=" << chk.ignored_verified
                << " | GIGO=" << chk.gigo_verified
                << " | DualIssue=" << chk.dual_issue_count
                << " | DualCDB=" << chk.dual_retire_count
                << " | Cov=" << chk.cov.covered_bins() << "/" << chk.cov.total_bins();
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   extra_trace.str());

    chk.cov.write_json(opt.cov_out_path, "FP_ExecCluster", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    std::vector<std::pair<std::string, std::string>> extra_lines = {
        {"Killed Ops Reclaimed", std::to_string(chk.killed_verified)},
        {"Ignored Ops Verified", std::to_string(chk.ignored_verified)},
        {"GIGO Ops Verified",    std::to_string(chk.gigo_verified)},
        {"Dual-Issue Cycles",    std::to_string(chk.dual_issue_count)},
        {"Dual-CDB Cycles",      std::to_string(chk.dual_retire_count)},
        {"Port1 INT-Blocks",     std::to_string(chk.int_port1_blocks)},
        {"Port1 INT-Skips",      std::to_string(chk.p1_skip_int_count)},
        {"Max Concurrent Busy",  std::to_string(chk.max_concurrent_busy) + " / 7"},
        {"Functional Coverage",  std::to_string(chk.cov.covered_bins()) + " / " +
                                 std::to_string(chk.cov.total_bins()) + " bins"}
    };
    dv::print_dv_summary("FP_ExecCluster", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Execute/FP_ExecCluster/FP_ExecCluster.trace",
                         extra_lines);

    // Report any uncovered bins for diagnostics
    if (chk.cov.covered_bins() < chk.cov.total_bins()) {
        std::cout << "[COV-INFO] Uncovered bins:\n";
        for (const auto& kv : chk.cov.bins) {
            if (kv.second.hits < kv.second.goal) {
                std::cout << "  - " << kv.first << " (hits=" << kv.second.hits << ")\n";
            }
        }
    }

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
