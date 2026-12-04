// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: DIV_SQRT_Core (Execute)
// Location: verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/DIV_SQRT_Core.json
// ============================================================================

#include "VDIV_SQRT_Core_dv.h"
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
#include <vector>

using namespace dv::fp;

struct DIV_SQRT_InTx {
    uint64_t    seq_id             = 0;
    uint64_t    start_cycle        = 0;
    uint8_t     fmt                = 0;
    uint8_t     FPUCtrl            = CTRL_FDIV;
    uint8_t     rm                 = RM_RNE;
    VlWide<3>   opA{};
    VlWide<3>   opB{};
    std::string desc;
    bool        inject_mid_reset   = false;
    uint32_t    reset_after_cycles = 0;
};

struct DIV_SQRT_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t result         = 0;
    uint8_t  fflags         = 0;
    uint8_t  done           = 0;
};

// ============================================================================
// 1. GENERATOR: Directed Special/Corner Cases + Weighted Constrained-Random
// ============================================================================
class DIV_SQRT_Core_Generator {
public:
    std::queue<DIV_SQRT_InTx> q;

    void push_raw(uint8_t ctrl, uint8_t fmt, uint8_t rm, const FpUnpacked& a, const FpUnpacked& b,
                  const std::string& desc, bool mid_rst = false, uint32_t rst_cycs = 0) {
        DIV_SQRT_InTx tx;
        tx.fmt = fmt & 1U; tx.FPUCtrl = ctrl & 0x1FU; tx.rm = rm & 7U;
        tx.opA = pack_fp_data_t(a); tx.opB = pack_fp_data_t(b);
        tx.desc = desc; tx.inject_mid_reset = mid_rst; tx.reset_after_cycles = rst_cycs;
        q.push(tx);
    }

    void push_s(uint8_t ctrl, uint8_t rm, uint32_t a, uint32_t b, const std::string& desc,
                bool raw_sub = false, bool mid_rst = false, uint32_t rst_cycs = 0) {
        auto fa = fp_from_ieee32(a), fb = fp_from_ieee32(b);
        if (raw_sub && fa.is_sub) fa.exp = 0;
        if (raw_sub && fb.is_sub) fb.exp = 0;
        push_raw(ctrl, 0, rm, fa, fb, desc, mid_rst, rst_cycs);
    }

    void push_d(uint8_t ctrl, uint8_t rm, uint64_t a, uint64_t b, const std::string& desc,
                bool raw_sub = false, bool mid_rst = false, uint32_t rst_cycs = 0) {
        auto fa = fp_from_ieee64(a), fb = fp_from_ieee64(b);
        if (raw_sub && fa.is_sub) fa.exp = 0;
        if (raw_sub && fb.is_sub) fb.exp = 0;
        push_raw(ctrl, 1, rm, fa, fb, desc, mid_rst, rst_cycs);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        static constexpr uint8_t ALL_RMS[5] = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM};

        // A. Directed special-case fast-paths (NaN, Inf, Zero, Div-by-Zero, Sqrt(-x))
        static constexpr uint32_t S_SPEC[] = {
            0x00000000U, 0x80000000U, 0x3F800000U, 0xBF800000U,
            0x7F800000U, 0xFF800000U, 0x7FC00000U, 0x7F800001U
        };
        for (uint32_t a : S_SPEC) {
            push_s(CTRL_FSQRT, RM_RNE, a, 0x7F800001U, "Spec FSQRT.S");
            for (uint32_t b : S_SPEC) push_s(CTRL_FDIV, RM_RNE, a, b, "Spec FDIV.S");
        }
        static constexpr uint64_t D_SPEC[] = {
            0x0000000000000000ULL, 0x8000000000000000ULL, 0x3FF0000000000000ULL, 0xBFF0000000000000ULL,
            0x7FF0000000000000ULL, 0xFFF0000000000000ULL, 0x7FF8000000000000ULL, 0x7FF0000000000001ULL
        };
        for (uint64_t a : D_SPEC) {
            push_d(CTRL_FSQRT, RM_RNE, a, 0x7FF0000000000001ULL, "Spec FSQRT.D");
            for (uint64_t b : D_SPEC) push_d(CTRL_FDIV, RM_RNE, a, b, "Spec FDIV.D");
        }

        // B. Directed rounding, subnormal, overflow, underflow & exact powers of 2
        for (uint8_t rm : ALL_RMS) {
            push_s(CTRL_FDIV,  rm, float_to_bits(1.0f),   float_to_bits(3.0f),   "1/3.S");
            push_s(CTRL_FDIV,  rm, float_to_bits(-1.0f),  float_to_bits(3.0f),   "-1/3.S");
            push_s(CTRL_FSQRT, rm, float_to_bits(2.0f),   0,                     "sqrt(2).S");
            push_s(CTRL_FDIV,  rm, 0x7F7FFFFFU,           0x00800000U,           "OVF.S");
            push_s(CTRL_FDIV,  rm, 0x00800000U,           0x7F7FFFFFU,           "UF.S");
            push_s(CTRL_FDIV,  rm, 0x00000001U,           0x40000000U,           "SubUF.S", true);
            push_s(CTRL_FSQRT, rm, 0x00000001U,           0,                     "SqrtSub.S", true);

            push_d(CTRL_FDIV,  rm, double_to_bits(1.0),   double_to_bits(3.0),   "1/3.D");
            push_d(CTRL_FDIV,  rm, double_to_bits(-1.0),  double_to_bits(3.0),   "-1/3.D");
            push_d(CTRL_FSQRT, rm, double_to_bits(2.0),   0,                     "sqrt(2).D");
            push_d(CTRL_FDIV,  rm, 0x7FEFFFFFFFFFFFFFULL, 0x0010000000000000ULL, "OVF.D");
            push_d(CTRL_FDIV,  rm, 0x0010000000000000ULL, 0x7FEFFFFFFFFFFFFFULL, "UF.D");
            push_d(CTRL_FDIV,  rm, 0x0000000000000001ULL, 0x4000000000000000ULL, "SubUF.D", true);
            push_d(CTRL_FSQRT, rm, 0x0000000000000001ULL, 0,                     "SqrtSub.D", true);
        }

        // C. Mid-FSM Async Reset Recovery (abort mid-FDIV.D and mid-FSQRT.S)
        push_d(CTRL_FDIV,  RM_RNE, double_to_bits(22.0), double_to_bits(7.0), "MidRst FDIV.D", false, true, 12);
        push_d(CTRL_FDIV,  RM_RNE, double_to_bits(22.0), double_to_bits(7.0), "PostRst FDIV.D");
        push_s(CTRL_FSQRT, RM_RNE, float_to_bits(3.0f),  0,                   "MidRst FSQRT.S", false, true, 7);
        push_s(CTRL_FSQRT, RM_RNE, float_to_bits(9.0f),  0,                   "PostRst FSQRT.S");

        // D. Seeded random-length weighted constrained-random bank
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(240, 480, len_override);
        for (uint64_t i = 0; i < rand_len; ++i) {
            uint8_t fmt  = static_cast<uint8_t>(rng.u32() & 1U);
            uint8_t ctrl = (rng.u32() & 1U) ? CTRL_FDIV : CTRL_FSQRT;
            uint8_t rm   = ALL_RMS[rng.range_u32(0, 4)];
            bool raw_sub = rng.chance(30);
            bool use_corner = rng.chance(20);
            if (fmt) {
                uint64_t a = use_corner ? rng.pick_one(dv::FP64_CORNERS) : rand_fp64_bits(rng);
                uint64_t b = use_corner ? rng.pick_one(dv::FP64_CORNERS) : rand_fp64_bits(rng);
                if (ctrl == CTRL_FSQRT && rng.chance(80)) a &= ~(1ULL << 63);
                push_d(ctrl, rm, a, b, "Rand.D", raw_sub);
            } else {
                uint32_t a = use_corner ? rng.pick_one(dv::FP32_CORNERS) : rand_fp32_bits(rng);
                uint32_t b = use_corner ? rng.pick_one(dv::FP32_CORNERS) : rand_fp32_bits(rng);
                if (ctrl == CTRL_FSQRT && rng.chance(80)) a &= ~(1U << 31);
                push_s(ctrl, rm, a, b, "Rand.S", raw_sub);
            }
        }
    }

    bool has_next() const { return !q.empty(); }
    DIV_SQRT_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD
// ============================================================================
class DIV_SQRT_Core_Checker {
public:
    std::map<uint64_t, DIV_SQRT_InTx> pending;
    dv::CoverageCollector             cov;
    int pass_count = 0, fail_count = 0;
    int fast_c = 0, fdiv_s = 0, fsqrt_s = 0, fdiv_d = 0, fsqrt_d = 0;

    DIV_SQRT_Core_Checker() {
        for (const char* b : {"op/FDIV.S", "op/FDIV.D", "op/FSQRT.S", "op/FSQRT.D",
                              "path/fast_1c", "path/fsm_multi_cycle",
                              "rm/RNE", "rm/RTZ", "rm/RDN", "rm/RUP", "rm/RMM",
                              "flags/NV", "flags/DZ", "flags/OF", "flags/UF", "flags/NX"})
            cov.define(b, 5);
        cov.define("corner/mid_op_reset", 2);
    }

    void write_input(const DIV_SQRT_InTx& tx) { pending[tx.seq_id] = tx; }
    void on_reset() {
        if (!pending.empty()) cov.hit("corner/mid_op_reset");
        pending.clear();
    }

    std::string check_handshake(const DIV_SQRT_InTx&, const DIV_SQRT_OutTx& out,
                                bool rst, uint64_t cyc) {
        if (rst && out.done) {
            fail_count++;
            std::cerr << "[PROTOCOL-FAIL] Cycle " << cyc << ": done=1 while reset=1\n";
            return "FAIL [done=1 during reset]";
        }
        return "";
    }

    std::string write_output(const DIV_SQRT_OutTx& out) {
        auto it = pending.find(out.seq_id);
        if (it == pending.end()) {
            fail_count++;
            std::cerr << "[CHECKER-FAIL] Unknown seq_id=" << out.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const auto in_tx = it->second;
        pending.erase(it);

        FpUnpacked a = unpack_fp_data_t(in_tx.opA);
        FpUnpacked b = unpack_fp_data_t(in_tx.opB);
        GoldenResult gr = golden_div_op(in_tx.FPUCtrl, in_tx.fmt, in_tx.rm, a, b);

        if (gr.expected_latency == 1)       { fast_c++;  cov.hit("path/fast_1c"); }
        else if (gr.expected_latency == 19) { fdiv_s++;  cov.hit("path/fsm_multi_cycle"); }
        else if (gr.expected_latency == 17) { fsqrt_s++; cov.hit("path/fsm_multi_cycle"); }
        else if (gr.expected_latency == 34) { fdiv_d++;  cov.hit("path/fsm_multi_cycle"); }
        else if (gr.expected_latency == 32) { fsqrt_d++; cov.hit("path/fsm_multi_cycle"); }

        cov.hit(in_tx.FPUCtrl == CTRL_FSQRT ? (in_tx.fmt ? "op/FSQRT.D" : "op/FSQRT.S")
                                            : (in_tx.fmt ? "op/FDIV.D"  : "op/FDIV.S"));
        cov.hit(std::string("rm/") + rm_name_3(in_tx.rm));
        if (out.fflags & FLAG_NV) cov.hit("flags/NV");
        if (out.fflags & FLAG_DZ) cov.hit("flags/DZ");
        if (out.fflags & FLAG_OF) cov.hit("flags/OF");
        if (out.fflags & FLAG_UF) cov.hit("flags/UF");
        if (out.fflags & FLAG_NX) cov.hit("flags/NX");

        bool ok = (out.result == gr.result) &&
                  ((out.fflags & 0x1FU) == (gr.fflags & 0x1FU)) &&
                  (out.latency_cycles == gr.expected_latency);
        if (ok) { pass_count++; return "PASS"; }

        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [exp=" << dv::fmt_hex64(gr.result) << " got=" << dv::fmt_hex64(out.result)
            << " fl=" << fflags_str(gr.fflags) << "/" << fflags_str(out.fflags)
            << " lat=" << gr.expected_latency << "/" << out.latency_cycles << "c]";
        if (fail_count <= 20) {
            std::cerr << "[FAIL] SEQ#" << out.seq_id << " " << op_mnemonic_8(in_tx.FPUCtrl, 0, in_tx.fmt, 0)
                      << " " << oss.str() << "\n";
        }
        return oss.str();
    }
};

// ============================================================================
// 3. DRIVER & PASSIVE MONITOR PIN ADAPTER
// ============================================================================
class DIV_SQRT_Core_Driver {
public:
    VDIV_SQRT_Core_dv* dut;
    bool               busy = false;
    DIV_SQRT_InTx      cur_tx{};
    uint32_t           cycles_in_flight = 0;

    explicit DIV_SQRT_Core_Driver(VDIV_SQRT_Core_dv* d) : dut(d) {}

    void drive_idle() {
        dut->start = 0; dut->fmt = 0; dut->FPUCtrl = CTRL_FDIV; dut->rm = RM_RNE;
        dut->opA[0] = dut->opA[1] = dut->opA[2] = 0;
        dut->opB[0] = dut->opB[1] = dut->opB[2] = 0;
    }

    bool drive_cycle(DIV_SQRT_Core_Generator& gen, bool prev_done) {
        if (busy && prev_done) busy = false;
        if (busy && cur_tx.inject_mid_reset && cycles_in_flight >= cur_tx.reset_after_cycles) {
            dut->reset = 1; dut->start = 0; busy = false; cycles_in_flight = 0;
            return true;
        }
        dut->reset = 0;
        if (!busy && gen.has_next()) {
            cur_tx = gen.next();
            dut->start = 1; dut->fmt = cur_tx.fmt; dut->FPUCtrl = cur_tx.FPUCtrl; dut->rm = cur_tx.rm;
            for (int k = 0; k < 3; ++k) { dut->opA[k] = cur_tx.opA[k]; dut->opB[k] = cur_tx.opB[k]; }
            busy = true; cycles_in_flight = 0;
        } else if (busy) {
            dut->start = 0;
            cycles_in_flight++;
        } else {
            drive_idle();
        }
        return false;
    }

    void notify_comb_done(bool done_now) { if (busy && done_now) busy = false; }
};

struct DIV_SQRT_PinAdapter {
    static bool is_reset(const VDIV_SQRT_Core_dv* d)      { return d->reset != 0; }
    static bool is_req_active(const VDIV_SQRT_Core_dv* d) { return d->start != 0; }
    static bool is_complete(const VDIV_SQRT_Core_dv* d)   { return d->done != 0; }

    static DIV_SQRT_InTx sample_in(const VDIV_SQRT_Core_dv* d) {
        DIV_SQRT_InTx tx;
        tx.fmt = d->fmt & 1U; tx.FPUCtrl = d->FPUCtrl & 0x1FU; tx.rm = d->rm & 7U;
        for (int k = 0; k < 3; ++k) { tx.opA[k] = d->opA[k]; tx.opB[k] = d->opB[k]; }
        return tx;
    }

    static DIV_SQRT_OutTx sample_out(const VDIV_SQRT_Core_dv* d) {
        DIV_SQRT_OutTx out;
        out.result = d->result; out.fflags = d->fflags & 0x1FU; out.done = d->done & 1U;
        return out;
    }

    static bool inputs_equal(const DIV_SQRT_InTx& a, const DIV_SQRT_InTx& b) {
        return a.fmt == b.fmt && a.FPUCtrl == b.FPUCtrl && a.rm == b.rm &&
               vlwide3_eq(a.opA, b.opA) && vlwide3_eq(a.opB, b.opB);
    }
};

using DIV_SQRT_Monitor = dv::GenericHandshakeMonitor<VDIV_SQRT_Core_dv, DIV_SQRT_InTx, DIV_SQRT_OutTx, DIV_SQRT_PinAdapter>;

static void log_div_cycle(dv::CycleTraceLogger& log, uint64_t cycle, bool rst, bool launched,
                          bool in_flight, const DIV_SQRT_InTx& in_tx, const DIV_SQRT_OutTx& out_tx,
                          const std::string& verdict) {
    if (!log.is_open()) return;
    bool active = (!rst && (launched || in_flight || out_tx.done));
    FpUnpacked a = unpack_fp_data_t(in_tx.opA), b = unpack_fp_data_t(in_tx.opB);
    std::string op_s  = active ? op_mnemonic_8(in_tx.FPUCtrl, 0, in_tx.fmt, 0) : "IDLE    ";
    std::string rm_s  = active ? rm_name_3(in_tx.rm) : "---";
    std::string a_s   = active ? dv::fmt_hex64(fp_to_trace_hex(a, in_tx.fmt)) : "        -         ";
    std::string b_s   = (active && in_tx.FPUCtrl != CTRL_FSQRT) ? dv::fmt_hex64(fp_to_trace_hex(b, in_tx.fmt)) : "        -         ";
    std::string res_s = (active && out_tx.done) ? dv::fmt_hex64(out_tx.result) : "        -         ";
    std::string fl_s  = (active && out_tx.done) ? fflags_str(out_tx.fflags) : "  -  ";

    std::ostringstream cols;
    cols << dv::fmt_seq_id(in_tx.seq_id, rst) << "| " << op_s << " | " << rm_s
         << " | " << a_s << " | " << b_s << " || " << res_s << " | " << fl_s << " |";

    bool is_fail = dv::CycleTraceLogger::is_fail_verdict(verdict);
    if (rst && !is_fail) {
        log.log_row(cycle, true, "RESET", cols.str(), "DUT Reset asserted");
    } else if (!active && !is_fail) {
        log.log_row(cycle, true, "IDLE", cols.str(), "Idle");
    } else if (active && !out_tx.done && !launched && !is_fail) {
        log.log_row(cycle, true, "BUSY#" + std::to_string(in_tx.seq_id), cols.str(), "FSM Busy");
    } else {
        std::string sv = dv::CycleTraceLogger::strip_pass_details(verdict);
        std::string ev = out_tx.done
            ? ((launched ? "FAST " : "") + std::string("COMPLETE (") + std::to_string(out_tx.latency_cycles) + "c) -> " + sv)
            : (is_fail ? sv : "LAUNCH (FSM)");
        log.log_row(cycle, false, "", cols.str(), ev);
    }
}

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../DIV_SQRT_Core.trace");
    dv::SimContext<VDIV_SQRT_Core_dv> sim(opt.vcd_trace, "DIV_SQRT_Core_waveform.vcd");

    DIV_SQRT_Core_Generator gen;
    DIV_SQRT_Core_Driver    drv(sim.dut.get());
    DIV_SQRT_Monitor        mon(sim.dut.get());
    DIV_SQRT_Core_Checker   chk;
    dv::CycleTraceLogger    log;

    const std::string hdr = "   Cycle    |  SeqID   |    Op    | RM  |       opA (Hex)    |       opB (Hex)    ||     result (Hex)   | Flags | Event & Verdict";
    const std::string sep = "------------+----------+----------+-----+--------------------+--------------------++--------------------+-------+-------------------------";
    if (!log.open(opt.trace_file_path, "DIV_SQRT_Core", opt.seed, hdr, sep, 148)) return 1;

    gen.generate(opt.seed, opt.len);

    // 1. Async reset (3 cycles)
    sim.dut->reset = 1;
    drv.drive_idle();
    for (int r = 0; r < 3; ++r) {
        sim.tick_negedge_only();
        std::string v;
        auto in_s  = mon.sample_input(sim.cycle, chk);
        auto out_s = mon.sample_output(in_s, sim.cycle, chk, v);
        log_div_cycle(log, sim.cycle, true, mon.new_launch_this_cycle, mon.in_flight, in_s, out_s, v);
        mon.on_cycle_end();
        sim.tick_posedge_only();
    }
    sim.dut->reset = 0;

    // 2. Main loop
    bool prev_done = false;
    uint64_t idle_drain = 0;
    constexpr uint64_t MAX_CYCLES = 200000;
    while (sim.cycle < MAX_CYCLES) {
        sim.dut->clk = 0;
        bool mid_rst = drv.drive_cycle(gen, prev_done);
        sim.eval();
        sim.dump();

        std::string v;
        auto in_s  = mon.sample_input(sim.cycle, chk);
        auto out_s = mon.sample_output(in_s, sim.cycle, chk, v);
        log_div_cycle(log, sim.cycle, mid_rst, mon.new_launch_this_cycle, mon.in_flight, in_s, out_s, v);

        bool done_now = (sim.dut->done != 0) && !mid_rst;
        bool launched = mon.new_launch_this_cycle;
        mon.on_cycle_end();
        if (launched && done_now) drv.notify_comb_done(true);

        sim.tick_posedge_only();
        prev_done = done_now && !launched;

        if (!gen.has_next() && !drv.busy && !mon.in_flight) {
            if (++idle_drain >= 3) break;
        } else {
            idle_drain = 0;
        }
    }

    if (!chk.pending.empty()) chk.fail_count += static_cast<int>(chk.pending.size());

    int total = chk.pass_count + chk.fail_count;
    log.log_footer(opt.seed, sim.cycle, total, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "DIV_SQRT_Core", opt.seed, sim.cycle, total, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("DIV_SQRT_Core", opt.seed, sim.cycle, total, chk.pass_count, chk.fail_count,
                         "verif/Execute/DIV_SQRT_Core/DIV_SQRT_Core.trace", {
                             {"Fast Path (1c)",  std::to_string(chk.fast_c)},
                             {"FDIV.S (19c)",    std::to_string(chk.fdiv_s)},
                             {"FSQRT.S (17c)",   std::to_string(chk.fsqrt_s)},
                             {"FDIV.D (34c)",    std::to_string(chk.fdiv_d)},
                             {"FSQRT.D (32c)",   std::to_string(chk.fsqrt_d)},
                         });
    return (chk.fail_count == 0 && total > 0) ? 0 : 1;
}
