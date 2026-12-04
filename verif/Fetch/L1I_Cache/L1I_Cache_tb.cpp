// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1I_Cache (Fetch)
// Location: verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Fetch/L1I_Cache.json
// ============================================================================

#include "VL1I_Cache_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace dv::axi4;

struct L1I_Stimulus {
    uint8_t         req_valid = 0;
    uint32_t        pc        = 0;
    bool            do_reset  = false;
    Axi4WaitProfile bp{};
    std::string     tag;
};

struct L1I_InTx {
    uint64_t seq_id = 0, start_cycle = 0;
    uint8_t  req_valid = 0;
    uint32_t cpu_pc = 0, cpu_next_pc = 0;
};

struct L1I_OutTx {
    uint64_t    seq_id = 0, complete_cycle = 0, latency_cycles = 0;
    uint32_t    cpu_instr_out = 0;
    uint8_t     cpu_stall = 0;
    bool        saw_axi_ar = false;
    uint32_t    axi_araddr = 0;
    int         axi_ar_count = 0, axi_r_beats = 0;
    uint64_t    ar_wait_cycles = 0, r_wait_cycles = 0;
    std::string protocol_err;
};

// ============================================================================
// 1. GENERATOR: Directed, 2-Way Toggle Eviction, Boundaries, BP & Random Bank
// ============================================================================
class L1I_Cache_Generator {
public:
    std::deque<L1I_Stimulus> q;

    void push_fetch(uint32_t pc, const std::string& tag = "", Axi4WaitProfile bp = {}) {
        q.push_back({1, pc, false, bp, tag});
    }
    void push_idle(uint32_t pc, const std::string& tag = "Idle") {
        q.push_back({0, pc, false, {}, tag});
    }
    void push_reset(const std::string& tag = "Mid-sim reset") {
        q.push_back({0, 0, true, {}, tag});
    }

    void generate_all(uint32_t seed, uint64_t len_override = 0) {
        // A. Cold misses on all 4 word offsets + 0-cycle hits + non-zero low bits
        for (uint32_t s = 0; s < 4; ++s) {
            uint32_t base = 0x80000000U + s * 16U;
            for (uint32_t k = 0; k < 4; ++k) push_fetch(base + ((s + k) % 4) * 4U, "PhaseA");
        }
        push_fetch(0x80000006U, "PhaseA low-bits");

        // B. 2-way associativity & toggle eviction (Set 5, stride 0x200)
        const uint32_t s5_0 = 0x80000050U, s5_1 = 0x80000250U, s5_2 = 0x80000450U;
        for (uint32_t pc : {s5_0, s5_1, s5_0 + 4, s5_1 + 8, s5_0 + 12, s5_1,
                            s5_2 + 4, s5_1 + 12, s5_2, s5_0 + 8, s5_2 + 12, s5_1 + 4}) {
            push_fetch(pc, "PhaseB 2-way");
        }

        // C. Global target_way toggle interaction across Sets 6 & 7
        for (uint32_t pc : {0x80000060U, 0x80000260U, 0x80000070U, 0x80000460U, 0x80000060U, 0x80000260U}) {
            push_fetch(pc, "PhaseC global-toggle");
        }

        // D. Tag & Set boundaries (Set 0/31, Tag 0/Max)
        for (uint32_t pc : {0x00000000U, 0x0000000CU, 0xFFFFFE00U, 0xFFFFFE04U,
                            0x000001F0U, 0x000001FCU, 0xFFFFFFF0U, 0xFFFFFFFCU, 0x000001F4U, 0xFFFFFFF8U}) {
            push_fetch(pc, "PhaseD boundary");
        }

        // E. Idle bubbles & lookahead pre-read
        push_idle(0x40000080U); push_idle(0x40000090U);
        push_fetch(0xFFFFFFF0U, "Post-Idle Hit");
        push_fetch(0x00000004U, "Jump Hit");
        push_idle(0x400000A0U);
        push_fetch(0x40000080U, "Uncached Idle Verify Miss");

        // F. Directed AXI4 backpressure (AR & R wait states)
        push_fetch(0x800000B0U, "BP AR=3", {AXI_FIXED, 3, 0}); push_fetch(0x800000B4U, "Post-BP Hit");
        push_fetch(0x800000C8U, "BP R=2",  {AXI_FIXED, 0, 2}); push_fetch(0x800000CCU, "Post-BP Hit");
        push_fetch(0x800000DCU, "BP 4/3",  {AXI_FIXED, 4, 3}); push_fetch(0x800000D0U, "Post-BP Hit");

        // G. Mid-sim reset invalidation
        push_fetch(0x800000D4U, "Pre-Rst Hit");
        push_reset();
        push_fetch(0x800000D4U, "Post-Rst Miss");
        push_fetch(0x800000D8U, "Post-Rst Hit");
        push_fetch(0xFFFFFFF0U, "Post-Rst Set31 Miss");

        // H. Seeded random-length weighted constrained-random bank
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(180, 340, len_override);
        static constexpr uint32_t HOT_SETS[4] = {0, 7, 15, 31};
        uint32_t cur_pc = 0x80001000U;
        for (uint64_t i = 0; i < rand_len; ++i) {
            Axi4WaitProfile bp = (i >= 80) ? Axi4WaitProfile{AXI_RAND_BP, 0, 0} : Axi4WaitProfile{AXI_FAST, 0, 0};
            uint32_t m = rng.range_u32(0, 99);
            if (m < 45) {
                cur_pc = (cur_pc + 4U) & 0xFFFFFFFCU;
                if ((cur_pc & 0xFFFU) >= 0x600U) {
                    cur_pc = 0x80000000U + (rng.range_u32(0, 3) * 0x200U) + (HOT_SETS[rng.range_u32(0, 3)] * 16U);
                }
                push_fetch(cur_pc, "RandSEQ", bp);
            } else if (m < 90) {
                cur_pc = 0x80000000U + (rng.range_u32(0, 3) * 0x200U) +
                         (HOT_SETS[rng.range_u32(0, 3)] * 16U) + (rng.range_u32(0, 3) * 4U);
                push_fetch(cur_pc, "RandJMP", bp);
            } else {
                push_idle(rng.u32() & 0xFFFFFFFCU, "RandIDLE");
            }
        }
    }

    bool has_next() const { return !q.empty(); }
    uint32_t peek_next_pc() const { return q.empty() ? 0U : q.front().pc; }
    L1I_Stimulus next() { auto s = q.front(); q.pop_front(); return s; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD (2-Way 32-Set Toggle Golden Model)
// ============================================================================
class L1I_Cache_Checker {
public:
    bool     valid[2][32]{};
    uint32_t tags[2][32]{};
    int      target_way = 0;
    std::map<uint64_t, L1I_InTx> pending;
    dv::CoverageCollector        cov;
    int total_checked = 0, hits = 0, misses = 0, axi_ar = 0, pass_count = 0, fail_count = 0, proto_errs = 0;
    bool initialized = false;

    L1I_Cache_Checker() {
        cov.define("cache/hit_0c", 20);
        cov.define("cache/miss_refill", 10);
        cov.define("axi/ar_burst", 10);
        cov.define("axi/ar_wait", 3);
        cov.define("axi/r_wait", 3);
        cov.define("corner/mid_sim_reset", 1);
    }

    void reset_model() {
        if (initialized && total_checked > 0) cov.hit("corner/mid_sim_reset");
        initialized = true;
        for (int w = 0; w < 2; ++w)
            for (int s = 0; s < 32; ++s) { valid[w][s] = false; tags[w][s] = 0; }
        target_way = 0;
        pending.clear();
    }

    void record_proto_err(uint64_t seq, uint64_t cyc, uint32_t pc, const std::string& msg) {
        proto_errs++; fail_count++;
        std::cerr << "[FAIL] Cycle=" << cyc << " SEQ#" << seq << " PC=" << dv::fmt_hex32(pc) << " : " << msg << "\n";
    }

    void write_input(const L1I_InTx& tx) { pending[tx.seq_id] = tx; }

    bool lookup_hit(uint32_t pc) const {
        uint32_t tag = (pc >> 9) & 0x7FFFFFU, idx = (pc >> 4) & 0x1FU;
        return (valid[0][idx] && tags[0][idx] == tag) || (valid[1][idx] && tags[1][idx] == tag);
    }

    void allocate(uint32_t pc) {
        uint32_t tag = (pc >> 9) & 0x7FFFFFU, idx = (pc >> 4) & 0x1FU;
        valid[target_way][idx] = true;
        tags[target_way][idx]  = tag;
        target_way ^= 1;
    }

    std::string write_output(const L1I_OutTx& out) {
        auto it = pending.find(out.seq_id);
        if (it == pending.end()) {
            record_proto_err(out.seq_id, out.complete_cycle, 0, "Unexpected SeqID");
            return "FAIL [Unknown SeqID]";
        }
        const auto in_tx = it->second;
        pending.erase(it);
        total_checked++;

        uint32_t pc = in_tx.cpu_pc;
        uint32_t exp_instr = Axi4SparseMemory::hash_instr_word(pc);
        uint32_t exp_ar    = pc & 0xFFFFFFF0U;
        bool     exp_hit   = lookup_hit(pc);
        if (out.saw_axi_ar) axi_ar += out.axi_ar_count;

        std::vector<std::string> errs;
        if (!out.protocol_err.empty()) errs.push_back(out.protocol_err);
        if (out.cpu_instr_out != exp_instr)
            errs.push_back("instr exp=" + dv::fmt_hex32(exp_instr) + " got=" + dv::fmt_hex32(out.cpu_instr_out));

        if (exp_hit) {
            hits++; cov.hit("cache/hit_0c");
            if (out.saw_axi_ar) errs.push_back("HIT issued AXI AR");
            if (out.latency_cycles != 1) errs.push_back("HIT lat=" + std::to_string(out.latency_cycles));
        } else {
            misses++; cov.hit("cache/miss_refill");
            if (out.saw_axi_ar) cov.hit("axi/ar_burst", static_cast<uint64_t>(out.axi_ar_count));
            if (out.ar_wait_cycles > 0) cov.hit("axi/ar_wait");
            if (out.r_wait_cycles > 0) cov.hit("axi/r_wait");
            if (!out.saw_axi_ar || out.axi_ar_count != 1) errs.push_back("MISS ar_count=" + std::to_string(out.axi_ar_count));
            else if (out.axi_araddr != exp_ar) errs.push_back("ARADDR mismatch");
            if (out.axi_r_beats != 4) errs.push_back("R beats=" + std::to_string(out.axi_r_beats));
            uint64_t exp_lat = 8ULL + out.ar_wait_cycles + out.r_wait_cycles;
            if (out.latency_cycles != exp_lat)
                errs.push_back("MISS lat exp=" + std::to_string(exp_lat) + " got=" + std::to_string(out.latency_cycles));
            allocate(pc);
        }

        if (errs.empty()) {
            pass_count++;
            return exp_hit ? "HIT (1c) -> PASS" : ("MISS (" + std::to_string(out.latency_cycles) + "c) -> PASS");
        }
        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [";
        for (size_t i = 0; i < errs.size(); ++i) oss << (i ? "; " : "") << errs[i];
        oss << "]";
        std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " PC=" << dv::fmt_hex32(pc) << " " << oss.str() << "\n";
        return oss.str();
    }
};

// ============================================================================
// 3. DRIVER (CPU + Shared Axi4ReadSlave32) & PASSIVE MONITORS
// ============================================================================
class L1I_Cache_Driver {
public:
    VL1I_Cache_dv*  dut;
    Axi4ReadSlave32 axi;
    bool            tx_in_flight = false;
    int             reset_rem    = 0;
    L1I_Stimulus    cur_stim{};

    L1I_Cache_Driver(VL1I_Cache_dv* d, uint32_t seed) : dut(d), axi(seed) {}

    void drive_reset(uint32_t next_pc = 0) {
        dut->reset = 1; dut->cpu_req_valid = 0; dut->cpu_pc = 0; dut->cpu_next_pc = next_pc;
        axi.reset(); axi.drive_outputs(dut, true);
        tx_in_flight = false;
    }

    void drive_cycle(L1I_Cache_Generator& gen) {
        if (reset_rem > 0) { drive_reset(gen.peek_next_pc()); dut->eval(); return; }
        if (!tx_in_flight) {
            if (gen.has_next()) {
                cur_stim = gen.next();
                if (cur_stim.do_reset) { reset_rem = 3; drive_reset(gen.peek_next_pc()); dut->eval(); return; }
                dut->reset = 0; dut->cpu_pc = cur_stim.pc; dut->cpu_req_valid = cur_stim.req_valid;
                if (cur_stim.req_valid) { tx_in_flight = true; axi.arm(cur_stim.bp); }
            } else {
                dut->reset = 0; dut->cpu_pc = 0; dut->cpu_req_valid = 0;
            }
        } else {
            dut->reset = 0; dut->cpu_pc = cur_stim.pc; dut->cpu_req_valid = 1;
        }
        axi.drive_outputs(dut, false);
        dut->eval();
        dut->cpu_next_pc = dut->cpu_stall ? dut->cpu_pc : gen.peek_next_pc();
        dut->eval();
    }

    void update_before_posedge() {
        if (reset_rem > 0) { reset_rem--; return; }
        axi.step_before_posedge(dut);
        if (tx_in_flight && !dut->cpu_stall) tx_in_flight = false;
    }

    bool busy() const { return tx_in_flight || reset_rem > 0; }
};

class L1I_Cache_Monitor {
public:
    const VL1I_Cache_dv* dut;
    Axi4StabilityMonitor axi_stab;
    uint64_t             mon_seq_id = 0;
    bool                 prev_stalled = false, new_launch = false;
    L1I_InTx             active_tx{};
    // Per-tx AXI accumulators
    bool        tx_saw_ar = false;
    uint32_t    tx_araddr = 0;
    int         tx_ar_cnt = 0, tx_r_beats = 0;
    uint64_t    tx_ar_w = 0, tx_r_w = 0;
    std::string tx_err;

    explicit L1I_Cache_Monitor(const VL1I_Cache_dv* d) : dut(d) {}

    void reset_accum() { tx_saw_ar = false; tx_araddr = 0; tx_ar_cnt = tx_r_beats = 0; tx_ar_w = tx_r_w = 0; tx_err.clear(); }

    void sample(uint64_t cyc, L1I_Cache_Checker& chk, L1I_InTx& in_out, L1I_OutTx& out_out, std::string& verdict) {
        new_launch = false;
        verdict.clear();
        if (dut->reset) {
            prev_stalled = false; active_tx = {}; reset_accum(); axi_stab.reset();
            chk.reset_model();
            in_out = {}; out_out = {};
            return;
        }
        // Input pin observation
        if (dut->cpu_req_valid) {
            if (!prev_stalled) {
                active_tx = {++mon_seq_id, cyc, 1, dut->cpu_pc, dut->cpu_next_pc};
                new_launch = true;
                chk.write_input(active_tx);
                reset_accum();
            } else {
                if (dut->cpu_pc != active_tx.cpu_pc)
                    chk.record_proto_err(active_tx.seq_id, cyc, dut->cpu_pc, "cpu_pc changed while stalled");
                active_tx.cpu_next_pc = dut->cpu_next_pc;
            }
            in_out = active_tx;
        } else {
            if (prev_stalled)
                chk.record_proto_err(active_tx.seq_id, cyc, active_tx.cpu_pc, "cpu_req_valid dropped while stalled");
            in_out = {0, cyc, 0, dut->cpu_pc, dut->cpu_next_pc};
        }

        // AXI4 AR/R protocol observation
        std::string stab_err = axi_stab.check_ar(dut->m_axi_arvalid, dut->m_axi_arready,
                                                 dut->m_axi_araddr, dut->m_axi_arlen,
                                                 dut->m_axi_arsize, dut->m_axi_arburst);
        if (!stab_err.empty()) tx_err += stab_err + "; ";
        if (dut->m_axi_arvalid) {
            if ((dut->m_axi_araddr & 0xFU) || dut->m_axi_arlen != 3 || dut->m_axi_arsize != 2 || dut->m_axi_arburst != 1)
                tx_err += "Bad AR burst params; ";
            if (dut->m_axi_arready) { tx_saw_ar = true; tx_araddr = dut->m_axi_araddr; tx_ar_cnt++; }
            else tx_ar_w++;
        }
        if (dut->m_axi_rready) {
            if (dut->m_axi_rvalid) tx_r_beats++;
            else tx_r_w++;
        }

        // Output observation
        out_out = {in_out.seq_id, cyc, in_out.req_valid ? (cyc - in_out.start_cycle + 1) : 0,
                   dut->cpu_instr_out, dut->cpu_stall, tx_saw_ar, tx_araddr, tx_ar_cnt,
                   tx_r_beats, tx_ar_w, tx_r_w, tx_err};

        if (!in_out.req_valid && (dut->cpu_stall || dut->m_axi_arvalid)) {
            chk.record_proto_err(0, cyc, dut->cpu_pc, "Stall/AR asserted during idle");
            verdict = "FAIL [Idle protocol]";
        } else if (in_out.req_valid && !dut->cpu_stall) {
            verdict = chk.write_output(out_out);
        }
    }

    void on_cycle_end() {
        prev_stalled = (!dut->reset && dut->cpu_req_valid && dut->cpu_stall);
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L1I_Cache.trace");
    dv::SimContext<VL1I_Cache_dv> sim(opt.vcd_trace, "L1I_Cache_waveform.vcd");

    L1I_Cache_Generator gen;
    gen.generate_all(opt.seed, opt.len);
    L1I_Cache_Driver    drv(sim.dut.get(), opt.seed);
    L1I_Cache_Monitor   mon(sim.dut.get());
    L1I_Cache_Checker   chk;
    dv::CycleTraceLogger log;

    const std::string hdr = "   Cycle    |  SeqID   |  CPU PC    |  Next PC   ||  InstrOut  | AXI Event | Event & Verdict";
    const std::string sep = "------------+----------+------------+------------++------------+-----------+-------------------------";
    if (!log.open(opt.trace_file_path, "L1I_Cache", opt.seed, hdr, sep, 112)) return 1;

    auto step = [&](bool in_rst) {
        L1I_InTx in_s{}; L1I_OutTx out_s{}; std::string v;
        mon.sample(sim.cycle, chk, in_s, out_s, v);
        if (log.is_open()) {
            std::string axi_ev = "    -    ";
            if (sim.dut->m_axi_arvalid && sim.dut->m_axi_arready) axi_ev = " AR_HS   ";
            else if (sim.dut->m_axi_rvalid && sim.dut->m_axi_rready) axi_ev = sim.dut->m_axi_rlast ? " R_LAST  " : " R_BEAT  ";
            bool active = (!in_rst && in_s.req_valid);
            std::ostringstream cols;
            cols << dv::fmt_seq_id(in_s.seq_id, in_rst)
                 << "| " << (active ? dv::fmt_hex32(in_s.cpu_pc) : "    -     ")
                 << " | " << dv::fmt_hex32(in_s.cpu_next_pc)
                 << " || " << ((active && !out_s.cpu_stall) ? dv::fmt_hex32(out_s.cpu_instr_out) : "    -     ")
                 << " | " << axi_ev << " |";
            bool has_axi = (axi_ev != "    -    ");
            bool is_fail = dv::CycleTraceLogger::is_fail_verdict(v);
            if (in_rst && !is_fail) log.log_row(sim.cycle, true, "RESET", cols.str(), "DUT Reset");
            else if (!active && !has_axi && !is_fail) log.log_row(sim.cycle, true, "IDLE", cols.str(), "Idle");
            else if (active && out_s.cpu_stall && !mon.new_launch && !has_axi && !is_fail)
                log.log_row(sim.cycle, true, "STALL#" + std::to_string(in_s.seq_id), cols.str(), "STALLED");
            else {
                std::string ev = !v.empty() ? v : (mon.new_launch ? "LAUNCH -> MISS" : "AXI Refill");
                log.log_row(sim.cycle, false, "", cols.str(), ev);
            }
        }
        mon.on_cycle_end();
        drv.update_before_posedge();
        sim.tick();
    };

    for (int r = 0; r < 3; ++r) { drv.drive_reset(gen.peek_next_pc()); sim.eval(); step(true); }

    constexpr uint64_t MAX_CYCLES = 50000;
    while ((gen.has_next() || drv.busy()) && sim.cycle < MAX_CYCLES) {
        drv.drive_cycle(gen);
        step(sim.dut->reset != 0);
    }

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "L1I_Cache", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("L1I_Cache", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                         "verif/Fetch/L1I_Cache/L1I_Cache.trace", {
                             {"Hits / Misses", std::to_string(chk.hits) + " / " + std::to_string(chk.misses)},
                             {"AXI AR Bursts", std::to_string(chk.axi_ar)},
                         });
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
