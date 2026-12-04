// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: FMA_Core (Execute)
// Location: verif/Execute/FMA_Core/FMA_Core_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/FMA_Core.json
// ============================================================================

#include "VFMA_Core_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
#include "dv_rand.hpp"
#include "fp_golden.hpp"
#include "fp_types.hpp"
#include "trace_logger.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

using namespace dv::fp;

struct FMA_InTx {
    uint64_t    seq_id             = 0;
    uint64_t    start_cycle        = 0;
    uint8_t     fmt                = 0;
    uint8_t     FPUCtrl            = CTRL_FMUL;
    uint8_t     rm                 = RM_RNE;
    VlWide<3>   opA{};
    VlWide<3>   opB{};
    VlWide<3>   opC{};
    std::string desc;
    bool        inject_mid_reset   = false;
    int         reset_after_cycles = 0;
};

struct FMA_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t result         = 0;
    uint8_t  fflags         = 0;
    uint8_t  done           = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + Cancellation + Weighted Random Bank
// ============================================================================
class FMA_Core_Generator {
public:
    std::queue<FMA_InTx> q;

    void push_raw(uint8_t ctrl, uint8_t fmt, uint8_t rm, const FpUnpacked& a, const FpUnpacked& b,
                  const FpUnpacked& c, const std::string& desc, bool mid_rst = false, int rst_cycs = 0) {
        FMA_InTx tx;
        tx.fmt = fmt & 1U; tx.FPUCtrl = ctrl & 0x1FU; tx.rm = rm & 7U;
        tx.opA = pack_fp_data_t(a); tx.opB = pack_fp_data_t(b); tx.opC = pack_fp_data_t(c);
        tx.desc = desc; tx.inject_mid_reset = mid_rst; tx.reset_after_cycles = rst_cycs;
        q.push(tx);
    }

    void push_s(uint8_t ctrl, uint8_t rm, uint32_t a, uint32_t b, uint32_t c, const std::string& desc,
                bool raw_sub = false, bool mid_rst = false, int rst_cycs = 0) {
        auto fa = fp_from_ieee32(a), fb = fp_from_ieee32(b), fc = fp_from_ieee32(c);
        if (raw_sub) { if (fa.is_sub) fa.exp = 0; if (fb.is_sub) fb.exp = 0; if (fc.is_sub) fc.exp = 0; }
        push_raw(ctrl, 0, rm, fa, fb, fc, desc, mid_rst, rst_cycs);
    }

    void push_d(uint8_t ctrl, uint8_t rm, uint64_t a, uint64_t b, uint64_t c, const std::string& desc,
                bool raw_sub = false, bool mid_rst = false, int rst_cycs = 0) {
        auto fa = fp_from_ieee64(a), fb = fp_from_ieee64(b), fc = fp_from_ieee64(c);
        if (raw_sub) { if (fa.is_sub) fa.exp = 0; if (fb.is_sub) fb.exp = 0; if (fc.is_sub) fc.exp = 0; }
        push_raw(ctrl, 1, rm, fa, fb, fc, desc, mid_rst, rst_cycs);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        static constexpr uint8_t OPS[5] = {CTRL_FMUL, CTRL_FMADD, CTRL_FMSUB, CTRL_FNMSUB, CTRL_FNMADD};
        static constexpr uint8_t RMS[5] = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM};

        // A. Directed special-case fast paths (NaN, Inf, Zero, 0*Inf, Inf-Inf)
        static constexpr uint32_t S_SP[] = {0x00000000U, 0x80000000U, 0x3F800000U, 0x7F800000U, 0xFF800000U, 0x7FC00000U, 0x7F800001U};
        for (uint8_t op : OPS) {
            for (uint32_t a : S_SP) {
                for (uint32_t b : {0x00000000U, 0x80000000U, 0x7F800000U, 0x7F800001U}) {
                    push_s(op, RM_RNE, a, b, 0xFF800000U, "Spec.S");
                }
            }
        }
        static constexpr uint64_t D_SP[] = {0x0000000000000000ULL, 0x8000000000000000ULL, 0x3FF0000000000000ULL,
                                            0x7FF0000000000000ULL, 0xFFF0000000000000ULL, 0x7FF8000000000000ULL, 0x7FF0000000000001ULL};
        for (uint8_t op : OPS) {
            for (uint64_t a : D_SP) {
                for (uint64_t b : {0x0000000000000000ULL, 0x8000000000000000ULL, 0x7FF0000000000000ULL, 0x7FF0000000000001ULL}) {
                    push_d(op, RM_RNE, a, b, 0xFFF0000000000000ULL, "Spec.D");
                }
            }
        }

        // B. Directed rounding, cancellation, overflow, underflow & subnormals
        for (uint8_t rm : RMS) {
            for (uint8_t op : OPS) {
                push_s(op, rm, float_to_bits(1.5f), float_to_bits(2.25f), float_to_bits(-3.375f), "Cancel.S");
                push_d(op, rm, double_to_bits(1.5), double_to_bits(2.25), double_to_bits(-3.375), "Cancel.D");
            }
            push_s(CTRL_FMUL,  rm, 0x7F7FFFFFU,           0x40000000U,           0, "OVF.S");
            push_s(CTRL_FMUL,  rm, 0x00800000U,           0x3F000000U,           0, "UF.S");
            push_s(CTRL_FMADD, rm, 0x00000001U,           0x3F800000U,           0x00000001U, "Sub.S", true);
            push_d(CTRL_FMUL,  rm, 0x7FEFFFFFFFFFFFFFULL, 0x4000000000000000ULL, 0, "OVF.D");
            push_d(CTRL_FMUL,  rm, 0x0010000000000000ULL, 0x3FE0000000000000ULL, 0, "UF.D");
            push_d(CTRL_FMADD, rm, 0x0000000000000001ULL, 0x3FF0000000000000ULL, 0x0000000000000001ULL, "Sub.D", true);
        }

        // C. Mid-FSM Async Reset Recovery
        push_d(CTRL_FMADD, RM_RNE, double_to_bits(3.14159), double_to_bits(2.71828), double_to_bits(1.41421), "MidRst.D", false, true, 4);
        push_d(CTRL_FMADD, RM_RNE, double_to_bits(3.14159), double_to_bits(2.71828), double_to_bits(1.41421), "PostRst.D");

        // D. Seeded random-length weighted constrained-random bank (including near-cancellation)
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(300, 600, len_override);
        for (uint64_t i = 0; i < rand_len; ++i) {
            uint8_t fmt  = static_cast<uint8_t>(rng.u32() & 1U);
            uint8_t op   = OPS[rng.range_u32(0, 4)];
            uint8_t rm   = RMS[rng.range_u32(0, 4)];
            bool raw_sub = rng.chance(25);
            bool corner  = rng.chance(15);
            if (fmt) {
                uint64_t a = corner ? rng.pick_one(dv::FP64_CORNERS) : rand_fp64_bits(rng);
                uint64_t b = corner ? rng.pick_one(dv::FP64_CORNERS) : rand_fp64_bits(rng);
                uint64_t c = corner ? rng.pick_one(dv::FP64_CORNERS) : rand_fp64_bits(rng);
                if (rng.chance(12)) {
                    double da, db; std::memcpy(&da, &a, 8); std::memcpy(&db, &b, 8);
                    double dc = da * db;
                    if (std::isfinite(dc) && dc != 0.0) {
                        uint64_t bc = double_to_bits(dc) + static_cast<uint64_t>(rng.range_int(-4, 4));
                        if (rng.u32() & 1U) bc ^= (1ULL << 63);
                        c = bc;
                    }
                }
                push_d(op, rm, a, b, c, "Rand.D", raw_sub);
            } else {
                uint32_t a = corner ? rng.pick_one(dv::FP32_CORNERS) : rand_fp32_bits(rng);
                uint32_t b = corner ? rng.pick_one(dv::FP32_CORNERS) : rand_fp32_bits(rng);
                uint32_t c = corner ? rng.pick_one(dv::FP32_CORNERS) : rand_fp32_bits(rng);
                if (rng.chance(12)) {
                    float fa, fb; std::memcpy(&fa, &a, 4); std::memcpy(&fb, &b, 4);
                    float fc = fa * fb;
                    if (std::isfinite(fc) && fc != 0.0f) {
                        uint32_t bc = float_to_bits(fc) + static_cast<uint32_t>(rng.range_int(-4, 4));
                        if (rng.u32() & 1U) bc ^= (1U << 31);
                        c = bc;
                    }
                }
                push_s(op, rm, a, b, c, "Rand.S", raw_sub);
            }
        }
    }

    bool has_next() const { return !q.empty(); }
    FMA_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD
// ============================================================================
class FMA_Core_Checker {
public:
    std::map<uint64_t, FMA_InTx> pending;
    dv::CoverageCollector        cov;
    int pass_count = 0, fail_count = 0, reset_aborts = 0;

    FMA_Core_Checker() {
        for (const char* b : {"op/FMUL", "op/FMADD", "op/FMSUB", "op/FNMSUB", "op/FNMADD",
                              "fmt/SP", "fmt/DP", "path/fast_1c", "path/fsm_10c",
                              "rm/RNE", "rm/RTZ", "rm/RDN", "rm/RUP", "rm/RMM",
                              "flags/NV", "flags/OF", "flags/UF", "flags/NX"})
            cov.define(b, 5);
        cov.define("corner/mid_op_reset", 1);
    }

    void write_input(const FMA_InTx& tx) { pending[tx.seq_id] = tx; }
    void on_reset() {
        if (!pending.empty()) {
            reset_aborts += static_cast<int>(pending.size());
            cov.hit("corner/mid_op_reset", pending.size());
        }
        pending.clear();
    }

    std::string check_handshake(const FMA_InTx&, const FMA_OutTx& out, bool rst, uint64_t cyc) {
        if (rst && out.done) {
            fail_count++;
            std::cerr << "[PROTOCOL-FAIL] Cycle " << cyc << ": done=1 during reset\n";
            return "FAIL [done=1 during reset]";
        }
        return "";
    }

    std::string write_output(const FMA_OutTx& out) {
        auto it = pending.find(out.seq_id);
        if (it == pending.end()) {
            fail_count++;
            return "FAIL [Unknown SeqID]";
        }
        const auto in_tx = it->second;
        pending.erase(it);

        GoldenResult g = golden_fma_op(in_tx.FPUCtrl, in_tx.fmt, in_tx.rm,
                                       unpack_fp_data_t(in_tx.opA),
                                       unpack_fp_data_t(in_tx.opB),
                                       unpack_fp_data_t(in_tx.opC));
        const char* op_b = (in_tx.FPUCtrl == CTRL_FMUL) ? "op/FMUL"
                         : (in_tx.FPUCtrl == CTRL_FMADD) ? "op/FMADD"
                         : (in_tx.FPUCtrl == CTRL_FMSUB) ? "op/FMSUB"
                         : (in_tx.FPUCtrl == CTRL_FNMSUB) ? "op/FNMSUB" : "op/FNMADD";
        cov.hit(op_b);
        cov.hit(in_tx.fmt ? "fmt/DP" : "fmt/SP");
        cov.hit(g.expected_latency == 1 ? "path/fast_1c" : "path/fsm_10c");
        cov.hit(std::string("rm/") + rm_name_3(in_tx.rm));
        if (out.fflags & FLAG_NV) cov.hit("flags/NV");
        if (out.fflags & FLAG_OF) cov.hit("flags/OF");
        if (out.fflags & FLAG_UF) cov.hit("flags/UF");
        if (out.fflags & FLAG_NX) cov.hit("flags/NX");
        bool ok = (out.result == g.result) &&
                  ((out.fflags & 0x1FU) == (g.fflags & 0x1FU)) &&
                  (out.latency_cycles == g.expected_latency);
        if (ok) { pass_count++; return "PASS"; }

        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [exp=" << dv::fmt_hex64(g.result) << " got=" << dv::fmt_hex64(out.result)
            << " fl=" << fflags_str(g.fflags) << "/" << fflags_str(out.fflags)
            << " lat=" << g.expected_latency << "/" << out.latency_cycles << "c]";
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
class FMA_Core_Driver {
public:
    VFMA_Core_dv* dut;
    bool          in_flight        = false;
    bool          cur_inject_rst   = false;
    int           cur_rst_cnt      = 0;
    bool          mid_rst_active   = false;

    explicit FMA_Core_Driver(VFMA_Core_dv* d) : dut(d) {}

    void drive_idle() {
        dut->start = 0; dut->fmt = 0; dut->FPUCtrl = CTRL_FMUL; dut->rm = RM_RNE;
        VlWide<3> z{}; z[0] = z[1] = z[2] = 0;
        dut->opA = z; dut->opB = z; dut->opC = z;
    }

    void pre_cycle(FMA_Core_Generator& gen, bool ext_rst) {
        if (ext_rst) {
            dut->reset = 1; drive_idle(); in_flight = false; mid_rst_active = false;
            return;
        }
        if (mid_rst_active) {
            dut->reset = 0; drive_idle(); mid_rst_active = false; in_flight = false;
            return;
        }
        dut->reset = 0;
        if (in_flight) {
            dut->start = 0;
            if (cur_inject_rst && --cur_rst_cnt <= 0) {
                dut->reset = 1; drive_idle(); in_flight = false; cur_inject_rst = false; mid_rst_active = true;
            }
            return;
        }
        if (gen.has_next()) {
            auto tx = gen.next();
            dut->start = 1; dut->fmt = tx.fmt; dut->FPUCtrl = tx.FPUCtrl; dut->rm = tx.rm;
            dut->opA = tx.opA; dut->opB = tx.opB; dut->opC = tx.opC;
            in_flight = true; cur_inject_rst = tx.inject_mid_reset; cur_rst_cnt = tx.reset_after_cycles;
        } else {
            drive_idle();
        }
    }

    void post_eval() {
        if (dut->reset) { in_flight = false; return; }
        if (in_flight && dut->done) { in_flight = false; cur_inject_rst = false; }
    }
};

struct FMA_PinAdapter {
    static bool is_reset(const VFMA_Core_dv* d)      { return d->reset != 0; }
    static bool is_req_active(const VFMA_Core_dv* d) { return d->start != 0; }
    static bool is_complete(const VFMA_Core_dv* d)   { return d->done != 0; }

    static FMA_InTx sample_in(const VFMA_Core_dv* d) {
        FMA_InTx tx;
        tx.fmt = d->fmt & 1U; tx.FPUCtrl = d->FPUCtrl & 0x1FU; tx.rm = d->rm & 7U;
        tx.opA = d->opA; tx.opB = d->opB; tx.opC = d->opC;
        return tx;
    }

    static FMA_OutTx sample_out(const VFMA_Core_dv* d) {
        FMA_OutTx out;
        out.result = d->result; out.fflags = d->fflags & 0x1FU; out.done = d->done & 1U;
        return out;
    }

    static bool inputs_equal(const FMA_InTx& a, const FMA_InTx& b) {
        return a.fmt == b.fmt && a.FPUCtrl == b.FPUCtrl && a.rm == b.rm &&
               vlwide3_eq(a.opA, b.opA) && vlwide3_eq(a.opB, b.opB) && vlwide3_eq(a.opC, b.opC);
    }
};

using FMA_Monitor = dv::GenericHandshakeMonitor<VFMA_Core_dv, FMA_InTx, FMA_OutTx, FMA_PinAdapter>;

static void log_fma_cycle(dv::CycleTraceLogger& log, uint64_t cycle, bool rst, bool launched,
                          bool in_flight, const FMA_InTx& in_tx, const FMA_OutTx& out_tx,
                          const std::string& verdict) {
    if (!log.is_open()) return;
    bool active = (!rst && (launched || in_flight || out_tx.done));
    std::string op_s  = active ? op_mnemonic_8(in_tx.FPUCtrl, 0, in_tx.fmt, 0) : "IDLE    ";
    std::string rm_s  = active ? rm_name_3(in_tx.rm) : "---";
    std::string a_s   = active ? dv::fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_tx.opA), in_tx.fmt)) : "        -         ";
    std::string b_s   = active ? dv::fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_tx.opB), in_tx.fmt)) : "        -         ";
    std::string c_s   = (active && op_uses_opC(in_tx.FPUCtrl)) ? dv::fmt_hex64(fp_to_trace_hex(unpack_fp_data_t(in_tx.opC), in_tx.fmt)) : "        -         ";
    std::string res_s = (active && out_tx.done) ? dv::fmt_hex64(out_tx.result) : "        -         ";
    std::string fl_s  = (active && out_tx.done) ? fflags_str(out_tx.fflags) : "  -  ";

    std::ostringstream cols;
    cols << dv::fmt_seq_id(in_tx.seq_id, rst) << "| " << op_s << " | " << rm_s
         << " | " << a_s << " | " << b_s << " | " << c_s << " || " << res_s << " | " << fl_s << " |";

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
    auto opt = dv::parse_dv_cli(argc, argv, "../FMA_Core.trace");
    dv::SimContext<VFMA_Core_dv> sim(opt.vcd_trace, "FMA_Core_waveform.vcd");

    FMA_Core_Generator gen;
    gen.generate(opt.seed, opt.len);
    FMA_Core_Driver    drv(sim.dut.get());
    FMA_Monitor        mon(sim.dut.get());
    FMA_Core_Checker   chk;
    dv::CycleTraceLogger log;

    const std::string hdr = "   Cycle    |  SeqID   |    Op    | RM  |       opA (Hex)    |       opB (Hex)    |       opC (Hex)    ||     result (Hex)   | Flags | Event & Verdict";
    const std::string sep = "------------+----------+----------+-----+--------------------+--------------------+--------------------++--------------------+-------+-------------------------";
    if (!log.open(opt.trace_file_path, "FMA_Core", opt.seed, hdr, sep, 169)) return 1;

    constexpr uint64_t MAX_CYCLES = 60000;
    int idle_drain = 0;
    while (sim.cycle < MAX_CYCLES) {
        bool init_rst = (sim.cycle < 3);
        sim.dut->clk = 0;
        drv.pre_cycle(gen, init_rst);
        sim.eval();
        sim.dump();

        std::string v;
        auto in_s  = mon.sample_input(sim.cycle, chk);
        auto out_s = mon.sample_output(in_s, sim.cycle, chk, v);
        log_fma_cycle(log, sim.cycle, sim.dut->reset != 0, mon.new_launch_this_cycle, mon.in_flight, in_s, out_s, v);

        mon.on_cycle_end();
        drv.post_eval();
        sim.tick_posedge_only();

        if (!init_rst && !drv.in_flight && !drv.mid_rst_active && !gen.has_next()) {
            if (++idle_drain >= 3) break;
        }
    }

    if (!chk.pending.empty()) chk.fail_count += static_cast<int>(chk.pending.size());

    int total = chk.pass_count + chk.fail_count;
    log.log_footer(opt.seed, sim.cycle, total, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "FMA_Core", opt.seed, sim.cycle, total, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("FMA_Core", opt.seed, sim.cycle, total, chk.pass_count, chk.fail_count,
                         "verif/Execute/FMA_Core/FMA_Core.trace", {
                             {"Reset Aborts", std::to_string(chk.reset_aborts)}
                         });
    return (chk.fail_count == 0 && total > 0) ? 0 : 1;
}
