// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: FPU (Execute Top-Level)
// Location: verif/Execute/FPU/FPU_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/{FPU,ACU_Core,FMA_Core,DIV_SQRT_Core}.json
// ============================================================================

#include "VFPU_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "fp_golden.hpp"
#include "fp_types.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

using namespace dv::fp;

struct FPU_InTx {
    uint64_t    seq_id           = 0;
    uint64_t    start_cycle      = 0;
    uint64_t    SR_A_fp_EX       = 0;
    uint64_t    SR_B_fp_EX       = 0;
    uint64_t    SR_C_fp_EX       = 0;
    uint32_t    rs1_int_EX       = 0;
    uint8_t     FPUCtrl          = CTRL_INVALID;
    uint8_t     Funct3_EX        = 0;
    uint8_t     fmt_EX           = 0;
    uint8_t     rs2_subop_EX     = 0;
    uint8_t     frm_in           = 0;
    // Driver-only stimulus controls (never read by passive monitors)
    uint32_t    wb_stall_cycles  = 0;
    bool        mutate_on_stall  = false;
    bool        inject_mid_reset = false;
    uint32_t    reset_after_cycs = 0;
    std::string desc;
};

struct FPU_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t fpu_result_EX  = 0;
    uint8_t  fpu_stall      = 0;
    uint8_t  fpu_valid      = 0;
    uint8_t  fpu_flags_EX   = 0;
};

// ============================================================================
// 1. GENERATOR: Cross-Core Integration, NaN-Boxing, Dynamic RM, Stall & Random
// ============================================================================
class FPU_Generator {
public:
    std::queue<FPU_InTx> q;

    void push_op(uint8_t ctrl, uint8_t f3, uint8_t fmt, uint64_t a, uint64_t b = 0, uint64_t c = 0,
                 uint32_t rs1_i = 0, uint8_t rs2_sub = 0, uint8_t frm = RM_RNE,
                 uint32_t wb_stall = 0, bool mutate = false, bool mid_rst = false,
                 uint32_t rst_cycs = 0, const std::string& desc = "") {
        FPU_InTx tx;
        tx.FPUCtrl = ctrl & 0x1FU; tx.Funct3_EX = f3 & 7U; tx.fmt_EX = fmt & 1U;
        tx.SR_A_fp_EX = a; tx.SR_B_fp_EX = b; tx.SR_C_fp_EX = c; tx.rs1_int_EX = rs1_i;
        tx.rs2_subop_EX = rs2_sub & 1U; tx.frm_in = frm & 7U;
        tx.wb_stall_cycles = wb_stall; tx.mutate_on_stall = mutate;
        tx.inject_mid_reset = mid_rst; tx.reset_after_cycs = rst_cycs; tx.desc = desc;
        q.push(tx);
    }

    void push_idle() { q.push(FPU_InTx{}); }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        static constexpr uint8_t RMS[5] = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM};
        const uint64_t d1 = double_to_bits(1.5), d2 = double_to_bits(2.25), d3 = double_to_bits(3.75);
        const uint64_t s1 = float_to_nanbox(1.5f), s2 = float_to_nanbox(2.25f), s3 = float_to_nanbox(3.75f);

        // A. Directed smoke across all 3 sub-cores (ACU, FMA, DIV) + B2B cross-core dispatch
        push_op(CTRL_FADD,      RM_RNE, 1, d1, d2, 0, 0, 0, RM_RNE, 0, false, false, 0, "FADD.D");
        push_op(CTRL_FMADD,     RM_RNE, 1, d1, d2, d3, 0, 0, RM_RNE, 0, false, false, 0, "FMADD.D");
        push_op(CTRL_FDIV,      RM_RNE, 1, d3, d1, 0, 0, 0, RM_RNE, 0, false, false, 0, "FDIV.D");
        push_op(CTRL_FSQRT,     RM_RNE, 0, s2, 0, 0, 0, 0, RM_RNE, 0, false, false, 0, "FSQRT.S");
        push_op(CTRL_FSUB,      RM_RNE, 0, s3, s1, 0, 0, 0, RM_RNE, 0, false, false, 0, "FSUB.S");
        push_op(CTRL_FMUL,      RM_RNE, 0, s1, s2, 0, 0, 0, RM_RNE, 0, false, false, 0, "FMUL.S");
        push_op(CTRL_FMSUB,     RM_RNE, 0, s1, s2, s3, 0, 0, RM_RNE, 0, false, false, 0, "FMSUB.S");
        push_op(CTRL_FNMSUB,    RM_RNE, 1, d1, d2, d3, 0, 0, RM_RNE, 0, false, false, 0, "FNMSUB.D");
        push_op(CTRL_FNMADD,    RM_RNE, 1, d1, d2, d3, 0, 0, RM_RNE, 0, false, false, 0, "FNMADD.D");
        push_op(CTRL_FSGNJ,     0,      1, d1, double_to_bits(-2.0));
        push_op(CTRL_FMINMAX,   0,      1, d1, d2);
        push_op(CTRL_FCMP,      1,      1, d1, d2);
        push_op(CTRL_FCVT_SD,   RM_RNE, 0, d1, 0, 0, 0, 1);
        push_op(CTRL_FCVT_SD,   RM_RNE, 1, s1, 0, 0, 0, 0);
        push_op(CTRL_FCVT_F2I,  RM_RNE, 1, d3, 0, 0, 0, 0);
        push_op(CTRL_FCVT_I2F,  RM_RNE, 1, 0, 0, 0, 0xFFFFFFF6U, 0);
        push_op(CTRL_FMV_CLASS, 1,      1, d1);
        push_op(CTRL_FMV_I2F,   0,      0, 0, 0, 0, 0x3F800000U);

        // B. Single-Precision NaN-Boxing Policy (DOC_ERROR: unboxed -> canonical qNaN; FMV.X.W bypasses)
        const uint64_t bad_box1 = 0x000000003F800000ULL;
        const uint64_t bad_box2 = 0x1234567840000000ULL;
        push_op(CTRL_FADD,      RM_RNE, 0, bad_box1, s1, 0, 0, 0, RM_RNE, 0, false, false, 0, "Unboxed FADD.S");
        push_op(CTRL_FMUL,      RM_RNE, 0, s1, bad_box2, 0, 0, 0, RM_RNE, 0, false, false, 0, "Unboxed FMUL.S");
        push_op(CTRL_FDIV,      RM_RNE, 0, bad_box1, s2, 0, 0, 0, RM_RNE, 0, false, false, 0, "Unboxed FDIV.S");
        push_op(CTRL_FMV_CLASS, 0,      0, bad_box2, 0, 0, 0, 0, RM_RNE, 0, false, false, 0, "FMV.X.W bypass");
        push_op(CTRL_FMV_CLASS, 1,      0, bad_box1, 0, 0, 0, 0, RM_RNE, 0, false, false, 0, "FCLASS.S unboxed");

        // C. Dynamic RM (RM_DYN -> frm_in) across all 5 RMs
        for (uint8_t rm : RMS) {
            push_op(CTRL_FDIV,  RM_DYN, 1, double_to_bits(1.0), double_to_bits(3.0), 0, 0, 0, rm, 0, false, false, 0, "DynRM FDIV.D");
            push_op(CTRL_FADD,  RM_DYN, 0, float_to_nanbox(1.0f), nanbox32(0x00000001U), 0, 0, 0, rm, 0, false, false, 0, "DynRM FADD.S");
            push_op(CTRL_FMADD, RM_DYN, 1, double_to_bits(1.1), double_to_bits(2.3), double_to_bits(-0.7), 0, 0, rm, 0, false, false, 0, "DynRM FMADD.D");
        }

        // D. Boundary Latch Isolation (mutate inputs during fpu_stall) & WRITE_BACK stall_mem Hold
        push_op(CTRL_FADD,  RM_RNE, 1, d1, d2, 0, 0, 0, RM_RNE, 3, true,  false, 0, "ACU Latch+WBStall");
        push_op(CTRL_FMADD, RM_RNE, 1, d1, d2, d3, 0, 0, RM_RNE, 4, true, false, 0, "FMA Latch+WBStall");
        push_op(CTRL_FDIV,  RM_RNE, 0, s3, s1, 0, 0, 0, RM_RNE, 5, true,  false, 0, "DIV Latch+WBStall");

        // E. Mid-Execution Async Reset Recovery across all 3 sub-cores
        push_op(CTRL_FADD,  RM_RNE, 1, d1, d2, 0, 0, 0, RM_RNE, 0, false, true, 3, "MidRst ACU");
        push_op(CTRL_FADD,  RM_RNE, 1, d1, d2, 0, 0, 0, RM_RNE, 0, false, false, 0, "PostRst ACU");
        push_op(CTRL_FMADD, RM_RNE, 1, d1, d2, d3, 0, 0, RM_RNE, 0, false, true, 5, "MidRst FMA");
        push_op(CTRL_FMADD, RM_RNE, 1, d1, d2, d3, 0, 0, RM_RNE, 0, false, false, 0, "PostRst FMA");
        push_op(CTRL_FDIV,  RM_RNE, 1, d3, d1, 0, 0, 0, RM_RNE, 0, false, true, 10, "MidRst DIV");
        push_op(CTRL_FDIV,  RM_RNE, 1, d3, d1, 0, 0, 0, RM_RNE, 0, false, false, 0, "PostRst DIV");

        // F. Seeded random-length weighted mixed-core stress bank
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(180, 380, len_override);
        static constexpr uint8_t ALL_OPS[] = {
            CTRL_FADD, CTRL_FSUB, CTRL_FMUL, CTRL_FDIV, CTRL_FSGNJ, CTRL_FMINMAX,
            CTRL_FCVT_SD, CTRL_FSQRT, CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD,
            CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FCVT_I2F, CTRL_FMV_CLASS, CTRL_FMV_I2F
        };
        for (uint64_t i = 0; i < rand_len; ++i) {
            if (rng.chance(6)) { push_idle(); continue; }
            uint8_t ctrl = ALL_OPS[rng.range_u32(0, 16)];
            uint8_t fmt  = static_cast<uint8_t>(rng.u32() & 1U);
            uint8_t frm  = RMS[rng.range_u32(0, 4)];
            uint8_t f3   = rng.chance(50) ? RM_DYN : RMS[rng.range_u32(0, 4)];
            uint8_t rs2s = 0;
            if (ctrl == CTRL_FSGNJ || ctrl == CTRL_FCMP) f3 = static_cast<uint8_t>(rng.range_u32(0, 2));
            else if (ctrl == CTRL_FMINMAX || ctrl == CTRL_FMV_CLASS) f3 = static_cast<uint8_t>(rng.u32() & 1U);
            if (ctrl == CTRL_FCVT_SD) rs2s = fmt ^ 1U;
            else if (ctrl == CTRL_FCVT_F2I || ctrl == CTRL_FCVT_I2F) rs2s = static_cast<uint8_t>(rng.u32() & 1U);
            if ((ctrl == CTRL_FMV_CLASS && f3 == 0) || ctrl == CTRL_FMV_I2F) fmt = 0;

            uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? rs2s : fmt;
            uint64_t a = src_fmt ? rand_fp64_bits(rng) : rand_fp32_boxed(rng, true);
            uint64_t b = fmt     ? rand_fp64_bits(rng) : rand_fp32_boxed(rng, true);
            uint64_t c = fmt     ? rand_fp64_bits(rng) : rand_fp32_boxed(rng, true);
            uint32_t wb_st  = rng.chance(15) ? rng.range_u32(1, 3) : 0;
            bool     mutate = rng.chance(20);
            push_op(ctrl, f3, fmt, a, b, c, rng.u32(), rs2s, frm, wb_st, mutate, false, 0, "Rand");
        }
    }

    bool has_next() const { return !q.empty(); }
    FPU_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD
// ============================================================================
class FPU_Checker {
public:
    std::map<uint64_t, FPU_InTx> pending;
    std::map<std::string, int>   core_pass, core_fail;
    dv::CoverageCollector        cov;
    int total_checked = 0, pass_count = 0, fail_count = 0, proto_fails = 0, wb_holds = 0;

    FPU_Checker() {
        for (const char* b : {"core/ACU", "core/FMA", "core/DIV",
                              "feature/dyn_rm", "feature/unboxed_sp_qnan", "feature/wb_stall_hold",
                              "flags/NV", "flags/DZ", "flags/OF", "flags/UF", "flags/NX"})
            cov.define(b, 3);
        cov.define("corner/mid_op_reset", 3);
    }

    void write_input(const FPU_InTx& tx) { pending[tx.seq_id] = tx; }
    void on_reset() {
        if (!pending.empty()) cov.hit("corner/mid_op_reset");
        pending.clear();
    }

    void record_protocol_error(uint64_t cyc, const std::string& msg) {
        proto_fails++; fail_count++;
        std::cerr << "[PROTOCOL-FAIL] Cycle " << cyc << ": " << msg << "\n";
    }

    std::string write_output(const FPU_OutTx& out) {
        auto it = pending.find(out.seq_id);
        if (it == pending.end()) {
            fail_count++;
            return "FAIL [Unknown SeqID]";
        }
        const auto in_tx = it->second;
        pending.erase(it);

        GoldenResult g = golden_fpu_top(in_tx.FPUCtrl, in_tx.Funct3_EX, in_tx.fmt_EX,
                                        in_tx.rs2_subop_EX, in_tx.frm_in,
                                        in_tx.SR_A_fp_EX, in_tx.SR_B_fp_EX,
                                        in_tx.SR_C_fp_EX, in_tx.rs1_int_EX);
        total_checked++;
        std::string core = core_tag_3(in_tx.FPUCtrl);
        cov.hit("core/" + core);
        if (in_tx.Funct3_EX == RM_DYN && op_uses_rm(in_tx.FPUCtrl)) cov.hit("feature/dyn_rm");
        if (in_tx.fmt_EX == 0 && ((in_tx.SR_A_fp_EX >> 32) != 0xFFFFFFFFULL ||
            (op_uses_opB(in_tx.FPUCtrl) && (in_tx.SR_B_fp_EX >> 32) != 0xFFFFFFFFULL)))
            cov.hit("feature/unboxed_sp_qnan");
        if (out.fpu_flags_EX & FLAG_NV) cov.hit("flags/NV");
        if (out.fpu_flags_EX & FLAG_DZ) cov.hit("flags/DZ");
        if (out.fpu_flags_EX & FLAG_OF) cov.hit("flags/OF");
        if (out.fpu_flags_EX & FLAG_UF) cov.hit("flags/UF");
        if (out.fpu_flags_EX & FLAG_NX) cov.hit("flags/NX");
        bool ok = (out.fpu_result_EX == g.result) &&
                  ((out.fpu_flags_EX & 0x1FU) == (g.fflags & 0x1FU)) &&
                  (out.latency_cycles == g.expected_latency);
        if (ok) {
            pass_count++; core_pass[core]++;
            return "COMPLETE (" + std::to_string(out.latency_cycles) + "c) -> PASS";
        }
        fail_count++; core_fail[core]++;
        std::ostringstream oss;
        oss << "FAIL [exp=" << dv::fmt_hex64(g.result) << " got=" << dv::fmt_hex64(out.fpu_result_EX)
            << " fl=" << fflags_str(g.fflags) << "/" << fflags_str(out.fpu_flags_EX)
            << " lat=" << g.expected_latency << "/" << out.latency_cycles << "c]";
        if (fail_count <= 20) {
            std::cerr << "[FAIL] SEQ#" << out.seq_id << " (" << core << " "
                      << op_mnemonic_8(in_tx.FPUCtrl, in_tx.Funct3_EX, in_tx.fmt_EX, in_tx.rs2_subop_EX)
                      << ") " << oss.str() << "\n";
        }
        return oss.str();
    }
};

// ============================================================================
// 3. DRIVER & PASSIVE PIN-LEVEL MONITORS (const VFPU_dv* ONLY)
// ============================================================================
class FPU_Driver {
public:
    VFPU_dv* dut;
    bool     tx_in_flight = false;
    FPU_InTx cur_tx{};
    uint32_t wb_stall_rem = 0, cycs_in_flight = 0;

    explicit FPU_Driver(VFPU_dv* d) : dut(d) {}

    void drive_reset() {
        dut->reset = 1; dut->stall_mem = 0; dut->FPUCtrl = CTRL_INVALID;
        dut->SR_A_fp_EX = dut->SR_B_fp_EX = dut->SR_C_fp_EX = 0;
        dut->rs1_int_EX = 0; dut->Funct3_EX = dut->fmt_EX = dut->rs2_subop_EX = dut->frm_in = 0;
        tx_in_flight = false; wb_stall_rem = cycs_in_flight = 0;
    }

    bool drive_cycle(FPU_Generator& gen) {
        if (tx_in_flight && cur_tx.inject_mid_reset && cycs_in_flight >= cur_tx.reset_after_cycs) {
            drive_reset();
            return true;
        }
        dut->reset = 0;
        if (!tx_in_flight) {
            if (!gen.has_next()) {
                dut->FPUCtrl = CTRL_INVALID; dut->stall_mem = 0;
                return false;
            }
            cur_tx = gen.next();
            dut->FPUCtrl      = cur_tx.FPUCtrl;
            dut->Funct3_EX    = cur_tx.Funct3_EX;
            dut->fmt_EX       = cur_tx.fmt_EX;
            dut->rs2_subop_EX = cur_tx.rs2_subop_EX;
            dut->frm_in       = cur_tx.frm_in;
            dut->SR_A_fp_EX   = cur_tx.SR_A_fp_EX;
            dut->SR_B_fp_EX   = cur_tx.SR_B_fp_EX;
            dut->SR_C_fp_EX   = cur_tx.SR_C_fp_EX;
            dut->rs1_int_EX   = cur_tx.rs1_int_EX;
            dut->stall_mem    = 0;
            if (cur_tx.FPUCtrl != CTRL_INVALID) {
                tx_in_flight   = true;
                wb_stall_rem   = cur_tx.wb_stall_cycles;
                cycs_in_flight = 0;
            }
            return true;
        }
        if (cur_tx.mutate_on_stall) {
            dut->SR_A_fp_EX ^= 0x5A5A5A5A5A5A5A5AULL;
            dut->SR_B_fp_EX ^= 0xA5A5A5A5A5A5A5A5ULL;
            dut->FPUCtrl     = CTRL_INVALID;
        }
        return true;
    }

    void update_stall_mem() {
        dut->stall_mem = (!dut->reset && tx_in_flight && dut->fpu_valid && wb_stall_rem > 0) ? 1 : 0;
    }

    void on_cycle_end() {
        if (dut->reset) { tx_in_flight = false; return; }
        if (tx_in_flight) {
            cycs_in_flight++;
            if (dut->fpu_valid) {
                if (wb_stall_rem > 0) wb_stall_rem--;
                else tx_in_flight = false;
            }
        }
    }
};

class FPU_InMonitor {
public:
    const VFPU_dv* dut;
    uint64_t mon_seq_id = 0;
    bool     in_flight = false, new_launch = false;
    FPU_InTx latched{};

    explicit FPU_InMonitor(const VFPU_dv* d) : dut(d) {}

    FPU_InTx sample(uint64_t cyc, FPU_Checker& chk) {
        new_launch = false;
        FPU_InTx s{};
        s.SR_A_fp_EX = dut->SR_A_fp_EX; s.SR_B_fp_EX = dut->SR_B_fp_EX; s.SR_C_fp_EX = dut->SR_C_fp_EX;
        s.rs1_int_EX = dut->rs1_int_EX; s.FPUCtrl = dut->FPUCtrl & 0x1FU; s.Funct3_EX = dut->Funct3_EX & 7U;
        s.fmt_EX = dut->fmt_EX & 1U; s.rs2_subop_EX = dut->rs2_subop_EX & 1U; s.frm_in = dut->frm_in & 7U;

        if (dut->reset) {
            if (in_flight) chk.on_reset();
            in_flight = false;
            return s;
        }
        if (!in_flight) {
            if (s.FPUCtrl != CTRL_INVALID) {
                s.seq_id = ++mon_seq_id; s.start_cycle = cyc;
                in_flight = new_launch = true; latched = s;
                chk.write_input(s);
                if (!dut->fpu_stall) chk.record_protocol_error(cyc, "fpu_stall not asserted on IDLE launch");
            } else if (dut->fpu_stall) {
                chk.record_protocol_error(cyc, "fpu_stall asserted during IDLE");
            }
            return s;
        }
        return latched;
    }
};

class FPU_OutMonitor {
public:
    const VFPU_dv* dut;
    bool     wb_active = false;
    uint64_t wb_res    = 0;
    uint8_t  wb_flags  = 0;

    explicit FPU_OutMonitor(const VFPU_dv* d) : dut(d) {}

    struct Res { bool first_wb = false, held_wb = false, released_wb = false; FPU_OutTx out{}; std::string verdict; };

    Res sample(uint64_t cyc, const FPU_InTx& in_tx, bool in_flight, FPU_Checker& chk) {
        Res r{};
        r.out.fpu_result_EX = dut->fpu_result_EX;
        r.out.fpu_stall     = dut->fpu_stall;
        r.out.fpu_valid     = dut->fpu_valid;
        r.out.fpu_flags_EX  = dut->fpu_flags_EX & 0x1FU;

        if (dut->reset) {
            wb_active = false;
            if (dut->fpu_valid) chk.record_protocol_error(cyc, "fpu_valid during reset");
            return r;
        }
        if (!in_flight) {
            wb_active = false;
            if (dut->fpu_valid) chk.record_protocol_error(cyc, "Spurious fpu_valid in IDLE");
            return r;
        }
        if (dut->fpu_valid) {
            if (dut->fpu_stall) chk.record_protocol_error(cyc, "fpu_stall & fpu_valid both high in WRITE_BACK");
            if (!wb_active) {
                wb_active = true; wb_res = r.out.fpu_result_EX; wb_flags = r.out.fpu_flags_EX;
                r.first_wb = true; r.out.seq_id = in_tx.seq_id; r.out.complete_cycle = cyc;
                r.out.latency_cycles = (cyc - in_tx.start_cycle) + 1ULL;
                r.verdict = chk.write_output(r.out);
            } else {
                r.held_wb = true; chk.wb_holds++; chk.cov.hit("feature/wb_stall_hold");
                if (r.out.fpu_result_EX != wb_res || r.out.fpu_flags_EX != wb_flags) {
                    chk.record_protocol_error(cyc, "fpu_result_EX/fpu_flags_EX mutated during stall_mem hold");
                }
            }
            if (!dut->stall_mem) { r.released_wb = true; wb_active = false; }
        } else if (!dut->fpu_stall) {
            chk.record_protocol_error(cyc, "fpu_stall deasserted before WRITE_BACK");
        }
        return r;
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../FPU.trace");
    dv::SimContext<VFPU_dv> sim(opt.vcd_trace, "FPU_waveform.vcd");

    FPU_Generator  gen;
    gen.generate(opt.seed, opt.len);
    FPU_Driver     drv(sim.dut.get());
    FPU_InMonitor  in_mon(sim.dut.get());
    FPU_OutMonitor out_mon(sim.dut.get());
    FPU_Checker    chk;
    dv::CycleTraceLogger log;

    const std::string hdr = "   Cycle    |  SeqID   |Core |    Op    | RM  |     SR_A / rs1     |       SR_B         ||       Result       | Flags | Event & Verdict";
    const std::string sep = "------------+----------+-----+----------+-----+--------------------+--------------------++--------------------+-------+-------------------------";
    if (!log.open(opt.trace_file_path, "FPU", opt.seed, hdr, sep, 155)) return 1;

    const std::string dash18 = "        -         ";
    auto tick_fpu = [&]() {
        sim.tick_posedge_only();
        sim.tick_negedge_only();
    };

    sim.dut->clk = 0;
    for (int r = 0; r < 3; ++r) {
        drv.drive_reset(); sim.eval();
        in_mon.sample(sim.cycle, chk);
        out_mon.sample(sim.cycle, FPU_InTx{}, false, chk);
        log.log_row(sim.cycle, true, "RESET",
                    "  RESET   | --- | RESET    | --- | " + dash18 + " | " + dash18 + " || " + dash18 + " | ----- |",
                    "DUT Reset asserted");
        tick_fpu();
    }

    int drain_idle = 0;
    constexpr uint64_t MAX_CYCLES = 200000;
    while (sim.cycle < MAX_CYCLES) {
        bool active = drv.drive_cycle(gen);
        sim.eval();
        drv.update_stall_mem();
        sim.eval();

        auto in_tx   = in_mon.sample(sim.cycle, chk);
        auto out_res = out_mon.sample(sim.cycle, in_tx, in_mon.in_flight, chk);

        if (log.is_open()) {
            if (sim.dut->reset) {
                log.log_row(sim.cycle, true, "RESET",
                            "  RESET   | --- | RESET    | --- | " + dash18 + " | " + dash18 + " || " + dash18 + " | ----- |",
                            "Mid-op Async Reset");
            } else if (!in_mon.in_flight) {
                log.log_row(sim.cycle, true, "IDLE",
                            "   IDLE   | --- | IDLE     | --- | " + dash18 + " | " + dash18 + " || " + dash18 + " | ----- |",
                            "IDLE");
            } else {
                uint8_t ctrl = in_tx.FPUCtrl;
                uint8_t rm   = (in_tx.Funct3_EX == RM_DYN) ? in_tx.frm_in : in_tx.Funct3_EX;
                std::string a_s = op_uses_rs1_int(ctrl) ? hex32_pad18(in_tx.rs1_int_EX) : dv::fmt_hex64(in_tx.SR_A_fp_EX);
                std::string b_s = op_uses_opB(ctrl) ? dv::fmt_hex64(in_tx.SR_B_fp_EX) : dash18;
                std::string r_s = (out_res.first_wb || out_res.held_wb) ? dv::fmt_hex64(out_res.out.fpu_result_EX) : dash18;
                std::string f_s = (out_res.first_wb || out_res.held_wb) ? fflags_str(out_res.out.fpu_flags_EX) : "-----";
                std::ostringstream cols;
                cols << dv::fmt_seq_id(in_tx.seq_id, false) << "| " << core_tag_3(ctrl)
                     << " | " << op_mnemonic_8(ctrl, in_tx.Funct3_EX, in_tx.fmt_EX, in_tx.rs2_subop_EX)
                     << " | " << (op_uses_rm(ctrl) ? rm_name_3(rm) : "---")
                     << " | " << a_s << " | " << b_s << " || " << r_s << " | " << f_s << " |";
                if (in_mon.new_launch)      log.log_row(sim.cycle, false, "", cols.str(), "LAUNCH");
                else if (out_res.first_wb)  log.log_row(sim.cycle, false, "", cols.str(), out_res.verdict);
                else if (out_res.held_wb)   log.log_row(sim.cycle, true, "WB#" + std::to_string(in_tx.seq_id), cols.str(), "WB held (stall_mem=1)");
                else                        log.log_row(sim.cycle, true, "STALL#" + std::to_string(in_tx.seq_id), cols.str(), "STALLED (fpu_stall=1)");
            }
        }

        if (out_res.released_wb) in_mon.in_flight = false;
        drv.on_cycle_end();
        tick_fpu();

        if (!active && !in_mon.in_flight) {
            if (++drain_idle >= 3) break;
        } else {
            drain_idle = 0;
        }
    }

    if (!chk.pending.empty()) chk.fail_count += static_cast<int>(chk.pending.size());

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "FPU", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    std::string sub_str = "ACU=" + std::to_string(chk.core_pass["ACU"]) +
                          " FMA=" + std::to_string(chk.core_pass["FMA"]) +
                          " DIV=" + std::to_string(chk.core_pass["DIV"]);
    dv::print_dv_summary("FPU", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                         "verif/Execute/FPU/FPU.trace", {
                             {"Protocol Errors",    std::to_string(chk.proto_fails)},
                             {"WB Stall Checks",    std::to_string(chk.wb_holds)},
                             {"Sub-Core Breakdown", sub_str},
                         });
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
