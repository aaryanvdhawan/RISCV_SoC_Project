// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: ACU_Core (Execute)
// Location: verif/Execute/ACU_Core/ACU_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/ACU_Core.json
// ============================================================================

#include "VACU_Core_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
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

struct ACU_InTx {
    uint64_t    seq_id      = 0;
    uint64_t    start_cycle = 0;
    uint8_t     start       = 0;
    uint8_t     fmt         = 0;
    VlWide<3>   opA{};
    VlWide<3>   opB{};
    uint32_t    raw_a_lo    = 0;
    uint32_t    rs1_int     = 0;
    uint8_t     FPUCtrl     = 0;
    uint8_t     Funct3      = 0;
    uint8_t     rm          = 0;
    uint8_t     rs2_subop   = 0;
    std::string desc;
};

struct ACU_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t result         = 0;
    uint8_t  fflags         = 0;
    uint8_t  done           = 0;
};

// ============================================================================
// 1. GENERATOR: All ACU Operations, Corners & Weighted Constrained-Random Bank
// ============================================================================
class ACU_Core_Generator {
public:
    std::queue<ACU_InTx> q;

    void push_tx(uint8_t ctrl, uint8_t f3, const FpUnpacked& a, const FpUnpacked& b,
                 uint32_t raw_lo, uint32_t rs1_i, uint8_t fmt, uint8_t rm,
                 uint8_t rs2_sub = 0, const std::string& desc = "") {
        ACU_InTx tx;
        tx.start = 1; tx.fmt = fmt & 1U; tx.opA = pack_fp_data_t(a); tx.opB = pack_fp_data_t(b);
        tx.raw_a_lo = raw_lo; tx.rs1_int = rs1_i; tx.FPUCtrl = ctrl & 0x1FU;
        tx.Funct3 = f3 & 7U; tx.rm = rm & 7U; tx.rs2_subop = rs2_sub & 1U; tx.desc = desc;
        q.push(tx);
    }

    void push_idle() { q.push(ACU_InTx{}); }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        static constexpr uint8_t RMS[5] = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM};
        FpUnpacked z = fp_from_ieee64(0);

        // A. Directed FSGNJ, FMINMAX, FCMP, FCLASS, FMV across S & D
        for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
            auto mk = [&](uint64_t v) { return fmt ? fp_from_ieee64(v) : fp_from_ieee32(static_cast<uint32_t>(v)); };
            static constexpr uint64_t D_V[] = {0ULL, 0x8000000000000000ULL, 0x3FF0000000000000ULL, 0xBFF0000000000000ULL,
                                               0x7FF0000000000000ULL, 0xFFF0000000000000ULL, 0x7FF8000000000000ULL,
                                               0x7FF0000000000001ULL, 0x0000000000000001ULL, 0x8000000000000001ULL};
            static constexpr uint32_t S_V[] = {0U, 0x80000000U, 0x3F800000U, 0xBF800000U, 0x7F800000U,
                                               0xFF800000U, 0x7FC00000U, 0x7F800001U, 0x00000001U, 0x80000001U};
            for (int i = 0; i < 10; ++i) {
                FpUnpacked a = fmt ? mk(D_V[i]) : mk(S_V[i]);
                push_tx(CTRL_FMV_CLASS, 1, a, z, 0, 0, fmt, RM_RNE, 0, "FCLASS");
                for (int j = 0; j < 4; ++j) {
                    FpUnpacked b = fmt ? mk(D_V[(i + j) % 10]) : mk(S_V[(i + j) % 10]);
                    for (uint8_t f3 = 0; f3 < 3; ++f3) push_tx(CTRL_FSGNJ, f3, a, b, 0, 0, fmt, RM_RNE, 0, "FSGNJ");
                    for (uint8_t f3 = 0; f3 < 2; ++f3) push_tx(CTRL_FMINMAX, f3, a, b, 0, 0, fmt, RM_RNE, 0, "FMINMAX");
                    for (uint8_t f3 = 0; f3 < 3; ++f3) push_tx(CTRL_FCMP, f3, a, b, 0, 0, fmt, RM_RNE, 0, "FCMP");
                }
            }
        }
        // FMV.X.W & FMV.W.X
        for (uint32_t v : {0x00000000U, 0x80000000U, 0x7FFFFFFFU, 0xDEADBEEFU, 0x3F800000U}) {
            push_tx(CTRL_FMV_CLASS, 0, z, z, v, 0, 0, RM_RNE, 0, "FMV.X.W");
            push_tx(CTRL_FMV_I2F,   0, z, z, 0, v, 0, RM_RNE, 0, "FMV.W.X");
        }

        // B. Directed FCVT.S.D, FCVT.D.S, FCVT.W(U).S/D, FCVT.S/D.W(U) across all 5 RMs
        for (uint8_t rm : RMS) {
            for (uint32_t s : {0x00000000U, 0x80000000U, 0x00000001U, 0x007FFFFFU, 0x7F800000U, 0x7FC00000U, 0x7F800001U, 0x3F800000U}) {
                push_tx(CTRL_FCVT_SD, 0, fp_from_ieee32(s), z, 0, 0, 1, rm, 0, "FCVT.D.S");
            }
            for (uint64_t d : {0ULL, 0x8000000000000000ULL, 0x7FF0000000000000ULL, 0x7FF8000000000000ULL,
                               0x7FF0000000000001ULL, 0x47EFFFFFE0000000ULL, 0x47F0000000000000ULL,
                               0x380FFFFFC0000000ULL, 0x36A0000000000000ULL, 0x3690000000000000ULL}) {
                push_tx(CTRL_FCVT_SD, 0, fp_from_ieee64(d), z, 0, 0, 0, rm, 1, "FCVT.S.D");
            }
            for (uint32_t iv : {0U, 1U, 0xFFFFFFFFU, 0x7FFFFFFFU, 0x80000000U, 0x00FFFFFFU, 0x01000001U}) {
                for (uint8_t fmt = 0; fmt <= 1; ++fmt) {
                    for (uint8_t uns = 0; uns <= 1; ++uns) {
                        push_tx(CTRL_FCVT_I2F, 0, z, z, 0, iv, fmt, rm, uns, "FCVT.I2F");
                    }
                }
            }
            for (uint64_t dv : {0ULL, 0x8000000000000000ULL, 0x3FE0000000000000ULL, 0xBFE0000000000000ULL,
                                0x3FF8000000000000ULL, 0x41DFFFFFFFC00000ULL, 0x41E0000000000000ULL,
                                0xC1E0000000000000ULL, 0x41F0000000000000ULL, 0x7FF0000000000000ULL,
                                0xFFF0000000000000ULL, 0x7FF8000000000000ULL}) {
                for (uint8_t uns = 0; uns <= 1; ++uns) {
                    push_tx(CTRL_FCVT_F2I, 0, fp_from_ieee64(dv), z, 0, 0, 1, rm, uns, "FCVT.F2I.D");
                }
            }
        }

        // C. Directed FADD/FSUB cancellation, overflow, underflow, subnormal & special cases
        for (uint8_t rm : RMS) {
            for (uint8_t op : {CTRL_FADD, CTRL_FSUB}) {
                push_tx(op, 0, fp_from_ieee32(0x7F7FFFFFU), fp_from_ieee32(0x7F7FFFFFU), 0, 0, 0, rm, 0, "OVF.S");
                push_tx(op, 0, fp_from_ieee32(0x00800000U), fp_from_ieee32(0x807FFFFFU), 0, 0, 0, rm, 0, "SubCancel.S");
                push_tx(op, 0, fp_from_ieee32(0x00000001U), fp_from_ieee32(0x80000001U), 0, 0, 0, rm, 0, "ExactZero.S");
                push_tx(op, 0, fp_from_ieee64(0x7FEFFFFFFFFFFFFFULL), fp_from_ieee64(0x7FEFFFFFFFFFFFFFULL), 0, 0, 1, rm, 0, "OVF.D");
                push_tx(op, 0, fp_from_ieee64(0x0010000000000000ULL), fp_from_ieee64(0x800FFFFFFFFFFFFFULL), 0, 0, 1, rm, 0, "SubCancel.D");
                push_tx(op, 0, fp_from_ieee64(0x7FF0000000000000ULL), fp_from_ieee64(0xFFF0000000000000ULL), 0, 0, 1, rm, 0, "InfCancel.D");
            }
        }

        // D. Seeded random-length weighted constrained-random bank
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(250, 500, len_override);
        static constexpr uint8_t ACU_OPS[] = {
            CTRL_FADD, CTRL_FSUB, CTRL_FSGNJ, CTRL_FMINMAX, CTRL_FCVT_SD,
            CTRL_FCMP, CTRL_FCVT_F2I, CTRL_FCVT_I2F, CTRL_FMV_CLASS, CTRL_FMV_I2F
        };
        for (uint64_t i = 0; i < rand_len; ++i) {
            if (rng.chance(5)) { push_idle(); continue; }
            uint8_t ctrl = ACU_OPS[rng.range_u32(0, 9)];
            uint8_t fmt  = static_cast<uint8_t>(rng.u32() & 1U);
            uint8_t rm   = RMS[rng.range_u32(0, 4)];
            uint8_t f3   = 0, rs2_sub = 0;
            if (ctrl == CTRL_FSGNJ || ctrl == CTRL_FCMP) f3 = static_cast<uint8_t>(rng.range_u32(0, 2));
            else if (ctrl == CTRL_FMINMAX || ctrl == CTRL_FMV_CLASS) f3 = static_cast<uint8_t>(rng.u32() & 1U);
            if (ctrl == CTRL_FCVT_SD) rs2_sub = fmt ^ 1U;
            else if (ctrl == CTRL_FCVT_F2I || ctrl == CTRL_FCVT_I2F) rs2_sub = static_cast<uint8_t>(rng.u32() & 1U);
            if (ctrl == CTRL_FMV_CLASS && f3 == 0) fmt = 0;
            if (ctrl == CTRL_FMV_I2F) fmt = 0;

            uint8_t src_fmt = (ctrl == CTRL_FCVT_SD) ? rs2_sub : fmt;
            FpUnpacked a = src_fmt ? fp_from_ieee64(rand_fp64_bits(rng)) : fp_from_ieee32(rand_fp32_bits(rng));
            FpUnpacked b = fmt     ? fp_from_ieee64(rand_fp64_bits(rng)) : fp_from_ieee32(rand_fp32_bits(rng));
            push_tx(ctrl, f3, a, b, rng.u32(), rng.u32(), fmt, rm, rs2_sub, "Rand");
        }
    }

    bool has_next() const { return !q.empty(); }
    ACU_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD
// ============================================================================
class ACU_Core_Checker {
public:
    std::map<uint64_t, ACU_InTx> pending;
    dv::CoverageCollector        cov;
    int total_checked = 0, pass_count = 0, fail_count = 0, proto_fails = 0;

    ACU_Core_Checker() {
        for (const char* b : {"op/FADD", "op/FSUB", "op/FSGNJ", "op/FMINMAX", "op/FCVT_SD",
                              "op/FCMP", "op/FCVT_F2I", "op/FCVT_I2F", "op/FMV_CLASS", "op/FMV_I2F",
                              "rm/RNE", "rm/RTZ", "rm/RDN", "rm/RUP", "rm/RMM",
                              "flags/NV", "flags/OF", "flags/UF", "flags/NX"})
            cov.define(b, 5);
        cov.define("corner/mid_op_reset", 1);
    }

    void write_input(const ACU_InTx& tx) { pending[tx.seq_id] = tx; }
    void on_reset() {
        if (!pending.empty()) cov.hit("corner/mid_op_reset");
        pending.clear();
    }

    std::string check_handshake(const ACU_InTx&, const ACU_OutTx& out, bool rst, uint64_t cyc) {
        if (rst && out.done) {
            fail_count++; proto_fails++;
            std::cerr << "[PROTOCOL-FAIL] Cycle " << cyc << ": done=1 during reset\n";
            return "FAIL [done=1 during reset]";
        }
        return "";
    }

    std::string write_output(const ACU_OutTx& out) {
        auto it = pending.find(out.seq_id);
        if (it == pending.end()) {
            fail_count++;
            return "FAIL [Unknown SeqID]";
        }
        const auto in_tx = it->second;
        pending.erase(it);

        GoldenResult exp = golden_acu_op(in_tx.FPUCtrl, in_tx.Funct3, in_tx.fmt, in_tx.rm,
                                         in_tx.rs2_subop, in_tx.raw_a_lo, in_tx.rs1_int,
                                         unpack_fp_data_t(in_tx.opA), unpack_fp_data_t(in_tx.opB));
        total_checked++;
        switch (in_tx.FPUCtrl & 0x1FU) {
            case CTRL_FADD:      cov.hit("op/FADD"); break;
            case CTRL_FSUB:      cov.hit("op/FSUB"); break;
            case CTRL_FSGNJ:     cov.hit("op/FSGNJ"); break;
            case CTRL_FMINMAX:   cov.hit("op/FMINMAX"); break;
            case CTRL_FCVT_SD:   cov.hit("op/FCVT_SD"); break;
            case CTRL_FCMP:      cov.hit("op/FCMP"); break;
            case CTRL_FCVT_F2I:  cov.hit("op/FCVT_F2I"); break;
            case CTRL_FCVT_I2F:  cov.hit("op/FCVT_I2F"); break;
            case CTRL_FMV_CLASS: cov.hit("op/FMV_CLASS"); break;
            case CTRL_FMV_I2F:   cov.hit("op/FMV_I2F"); break;
            default: break;
        }
        if (op_uses_rm(in_tx.FPUCtrl)) cov.hit(std::string("rm/") + rm_name_3(in_tx.rm));
        if (out.fflags & FLAG_NV) cov.hit("flags/NV");
        if (out.fflags & FLAG_OF) cov.hit("flags/OF");
        if (out.fflags & FLAG_UF) cov.hit("flags/UF");
        if (out.fflags & FLAG_NX) cov.hit("flags/NX");
        bool ok = (out.result == exp.result) &&
                  ((out.fflags & 0x1FU) == (exp.fflags & 0x1FU)) &&
                  (out.latency_cycles == exp.expected_latency);
        if (ok) { pass_count++; return "PASS"; }

        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [exp=" << dv::fmt_hex64(exp.result) << " got=" << dv::fmt_hex64(out.result)
            << " fl=" << fflags_str(exp.fflags) << "/" << fflags_str(out.fflags)
            << " lat=" << exp.expected_latency << "/" << out.latency_cycles << "c]";
        if (fail_count <= 20) {
            std::cerr << "[FAIL] SEQ#" << out.seq_id << " "
                      << op_mnemonic_8(in_tx.FPUCtrl, in_tx.Funct3, in_tx.fmt, in_tx.rs2_subop)
                      << " " << oss.str() << "\n";
        }
        return oss.str();
    }
};

// ============================================================================
// 3. DRIVER & PASSIVE MONITOR PIN ADAPTER
// ============================================================================
class ACU_Core_Driver {
public:
    VACU_Core_dv* dut;
    bool          tx_in_flight = false;
    ACU_InTx      cur_tx{};

    explicit ACU_Core_Driver(VACU_Core_dv* d) : dut(d) {}

    void apply(const ACU_InTx& tx, uint8_t rst) {
        dut->reset     = rst;
        dut->start     = rst ? 0 : tx.start;
        dut->fmt       = rst ? 0 : tx.fmt;
        dut->opA       = tx.opA;
        dut->opB       = tx.opB;
        dut->raw_a_lo  = rst ? 0 : tx.raw_a_lo;
        dut->rs1_int   = rst ? 0 : tx.rs1_int;
        dut->FPUCtrl   = rst ? 0 : tx.FPUCtrl;
        dut->Funct3    = rst ? 0 : tx.Funct3;
        dut->rm        = rst ? 0 : tx.rm;
        dut->rs2_subop = rst ? 0 : tx.rs2_subop;
    }

    void drive_reset() { tx_in_flight = false; cur_tx = ACU_InTx{}; apply(cur_tx, 1); }

    void drive_cycle(ACU_Core_Generator& gen) {
        if (!tx_in_flight) {
            cur_tx = gen.has_next() ? gen.next() : ACU_InTx{};
            tx_in_flight = (cur_tx.start != 0);
            apply(cur_tx, 0);
        } else {
            // Deassert 1-cycle start strobe while holding operands/controls stable
            dut->reset = 0;
            dut->start = 0;
        }
    }

    void on_cycle_end() {
        if (tx_in_flight && dut->done) tx_in_flight = false;
    }
};

struct ACU_PinAdapter {
    static bool is_reset(const VACU_Core_dv* d)      { return d->reset != 0; }
    static bool is_req_active(const VACU_Core_dv* d) { return d->start != 0; }
    static bool is_complete(const VACU_Core_dv* d)   { return d->done != 0; }

    static ACU_InTx sample_in(const VACU_Core_dv* d) {
        ACU_InTx tx;
        tx.start = d->start & 1U; tx.fmt = d->fmt & 1U;
        tx.opA = d->opA; tx.opB = d->opB;
        tx.raw_a_lo = d->raw_a_lo; tx.rs1_int = d->rs1_int;
        tx.FPUCtrl = d->FPUCtrl & 0x1FU; tx.Funct3 = d->Funct3 & 7U;
        tx.rm = d->rm & 7U; tx.rs2_subop = d->rs2_subop & 1U;
        return tx;
    }

    static ACU_OutTx sample_out(const VACU_Core_dv* d) {
        ACU_OutTx out;
        out.result = d->result; out.fflags = d->fflags & 0x1FU; out.done = d->done & 1U;
        return out;
    }

    static bool inputs_equal(const ACU_InTx& a, const ACU_InTx& b) {
        return a.fmt == b.fmt && a.FPUCtrl == b.FPUCtrl && a.Funct3 == b.Funct3 &&
               a.rm == b.rm && a.rs2_subop == b.rs2_subop && a.raw_a_lo == b.raw_a_lo &&
               a.rs1_int == b.rs1_int && vlwide3_eq(a.opA, b.opA) && vlwide3_eq(a.opB, b.opB);
    }
};

using ACU_Monitor = dv::GenericHandshakeMonitor<VACU_Core_dv, ACU_InTx, ACU_OutTx, ACU_PinAdapter>;

static void log_acu_cycle(dv::CycleTraceLogger& log, uint64_t cycle, bool rst, bool launched,
                          bool in_flight, const ACU_InTx& in_s, const ACU_OutTx& out_s,
                          const std::string& verdict) {
    if (!log.is_open()) return;
    bool active = (!rst && (launched || in_flight || out_s.done));
    uint8_t src_fmt = (in_s.FPUCtrl == CTRL_FCVT_SD) ? in_s.rs2_subop : in_s.fmt;
    const std::string dash18 = "        -         ";
    std::string op_s = active ? op_mnemonic_8(in_s.FPUCtrl, in_s.Funct3, in_s.fmt, in_s.rs2_subop) : "IDLE    ";
    std::string a_s  = active ? dv::fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_s.opA), src_fmt)) : dash18;
    std::string b_s  = (active && op_uses_opB(in_s.FPUCtrl)) ? dv::fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_s.opB), in_s.fmt))
                     : ((active && op_uses_rs1_int(in_s.FPUCtrl)) ? hex32_pad18(in_s.rs1_int) : dash18);
    std::string r_s  = (active && out_s.done) ? dv::fmt_hex64(out_s.result) : dash18;
    std::string f_s  = (active && out_s.done) ? fflags_str(out_s.fflags) : "  -  ";

    std::ostringstream cols;
    cols << dv::fmt_seq_id(in_s.seq_id, rst) << "| " << op_s << " | " << (active ? rm_name_3(in_s.rm) : "---")
         << " | " << a_s << " | " << b_s << " || " << r_s << " | " << f_s << " |";

    bool is_fail = dv::CycleTraceLogger::is_fail_verdict(verdict);
    if (rst && !is_fail) log.log_row(cycle, true, "RESET", cols.str(), "DUT Reset asserted");
    else if (!active && !is_fail) log.log_row(cycle, true, "IDLE", cols.str(), "Idle");
    else if (active && !out_s.done && !launched && !is_fail)
        log.log_row(cycle, true, "STALL#" + std::to_string(in_s.seq_id), cols.str(), "FSM Busy");
    else {
        std::string sv = dv::CycleTraceLogger::strip_pass_details(verdict);
        std::string ev = out_s.done
            ? (launched ? (sv + " (1c)") : ("COMPLETE (" + std::to_string(out_s.latency_cycles) + "c) -> " + sv))
            : (is_fail ? sv : "LAUNCH (FSM)");
        log.log_row(cycle, false, "", cols.str(), ev);
    }
}

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../ACU_Core.trace");
    dv::SimContext<VACU_Core_dv> sim(opt.vcd_trace, "ACU_Core_waveform.vcd");

    ACU_Core_Generator gen;
    gen.generate(opt.seed, opt.len);
    ACU_Core_Driver    drv(sim.dut.get());
    ACU_Monitor        mon(sim.dut.get());
    ACU_Core_Checker   chk;
    dv::CycleTraceLogger log;

    const std::string hdr = "   Cycle    |  SeqID   |    Op    | RM  |       opA (Hex)    |     opB / rs1      ||     result (Hex)   | Flags | Event & Verdict";
    const std::string sep = "------------+----------+----------+-----+--------------------+--------------------++--------------------+-------+-------------------------";
    if (!log.open(opt.trace_file_path, "ACU_Core", opt.seed, hdr, sep, 148)) return 1;

    auto step = [&](bool is_rst) {
        sim.eval();
        std::string v;
        auto in_s  = mon.sample_input(sim.cycle, chk);
        auto out_s = mon.sample_output(in_s, sim.cycle, chk, v);
        log_acu_cycle(log, sim.cycle, is_rst, mon.new_launch_this_cycle, mon.in_flight, in_s, out_s, v);
        mon.on_cycle_end();
        drv.on_cycle_end();
        sim.tick();
    };

    for (int r = 0; r < 3; ++r) { drv.drive_reset(); step(true); }

    constexpr uint64_t MAX_CYCLES = 50000;
    while ((gen.has_next() || drv.tx_in_flight) && sim.cycle < MAX_CYCLES) {
        drv.drive_cycle(gen);
        step(false);
    }
    // Trailing idle + Mid-flight async reset recovery test
    drv.drive_cycle(gen); step(false);
    {
        ACU_Core_Generator rgen;
        rgen.push_tx(CTRL_FADD, 0, fp_from_ieee64(double_to_bits(1.5)), fp_from_ieee64(double_to_bits(2.5)), 0, 0, 1, RM_RNE);
        drv.drive_cycle(rgen); step(false);
        for (int r = 0; r < 2; ++r) { drv.drive_reset(); step(true); }
        rgen.push_tx(CTRL_FADD, 0, fp_from_ieee32(float_to_bits(10.5f)), fp_from_ieee32(float_to_bits(2.25f)), 0, 0, 0, RM_RNE);
        rgen.push_tx(CTRL_FMV_CLASS, 1, fp_from_ieee64(0xFFF0000000000000ULL), fp_from_ieee64(0), 0, 0, 1, RM_RNE);
        while ((rgen.has_next() || drv.tx_in_flight) && sim.cycle < MAX_CYCLES) {
            drv.drive_cycle(rgen); step(false);
        }
    }

    if (!chk.pending.empty()) chk.fail_count += static_cast<int>(chk.pending.size());
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "ACU_Core", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("ACU_Core", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count, "verif/Execute/ACU_Core/ACU_Core.trace");
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
