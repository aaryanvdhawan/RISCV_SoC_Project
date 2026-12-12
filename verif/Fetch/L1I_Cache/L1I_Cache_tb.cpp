// ============================================================================
// Lean Black-Box Verilator C++ Testbench: L1I_Cache (Fetch)
// Uses verif/common/ v2 (Axi4ReadSlave32 w/ FaultRule, Axi4StabilityMonitor,
// CycleTraceLogger, CoverageCollector, DvRng).
// ============================================================================
#include "VL1I_Cache_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <queue>
#include <string>

using namespace dv::axi4;

struct L1I_Stim {
    uint32_t pc = 0, pa_ppn = 0;
    uint8_t  req_valid = 1, inv_all = 0, reset_cycles = 0;
    uint8_t  tlb_wait = 0, page_fault = 0, tlb_hit_on_fault = 0;
    uint8_t  fault_resp = 0, idle_rresp_noise = 0;
    int      fault_beat = -1;
    bool     inv_on_alloc = false;
    Axi4WaitProfile axi{};
    std::string desc;
};

static L1I_Stim mk_fetch(uint32_t pc, std::string desc = "FETCH", uint8_t inv = 0) {
    L1I_Stim s; s.pc = pc; s.pa_ppn = (pc >> 12) & 0xFFFFFU; s.inv_all = inv; s.desc = std::move(desc); return s;
}
static L1I_Stim mk_vipt(uint32_t va, uint32_t ppn, std::string desc = "VIPT") {
    L1I_Stim s; s.pc = va; s.pa_ppn = ppn & 0xFFFFFU; s.desc = std::move(desc); return s;
}

class L1I_Generator {
public:
    std::queue<L1I_Stim> q;
    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        // A. Cold misses across all 4 word offsets + immediate 0c hits + unaligned offset[1:0]
        for (uint32_t off : {0U, 4U, 8U, 12U, 6U}) {
            q.push(mk_fetch(0x80000000U + off, "A_COLD_HIT"));
            q.push(mk_fetch(0x80000000U + ((off + 4U) & 0xCU), "A_HIT"));
        }
        // B. 2-way associativity & toggle eviction on Set 5
        q.push(mk_fetch(0x80000050U, "B_W0")); q.push(mk_fetch(0x80000250U, "B_W1"));
        q.push(mk_fetch(0x80000054U, "B_H0")); q.push(mk_fetch(0x80000258U, "B_H1"));
        q.push(mk_fetch(0x80000450U, "B_EVICT"));
        // C. Global target_way toggle across sets (Set 6 & Set 7)
        q.push(mk_fetch(0x80000060U, "C_S6_0")); q.push(mk_fetch(0x80000260U, "C_S6_1"));
        q.push(mk_fetch(0x80000070U, "C_S7_TOG")); q.push(mk_fetch(0x80000460U, "C_S6_EV"));
        // D. Boundary tags & sets (0 & 31)
        q.push(mk_fetch(0x00000000U, "D_MIN")); q.push(mk_fetch(0xFFFFFFFCU, "D_MAX"));
        // E. Idle bubble
        { L1I_Stim s = mk_fetch(0x800001F0U, "E_IDLE"); s.req_valid = 0; q.push(s); }
        q.push(mk_fetch(0x80000054U, "E_POST_IDLE_HIT"));
        // F. Fixed AXI4 AR/R backpressure + idle rresp noise
        for (auto [aw, rw] : std::array<std::pair<uint8_t,uint8_t>,3>{{{3,0},{0,2},{4,3}}}) {
            L1I_Stim s = mk_fetch(0x80001000U + aw * 16U + rw * 64U, "F_BP");
            s.axi = {AXI_FIXED, aw, rw}; s.idle_rresp_noise = 2; q.push(s);
        }
        // G. Mid-sim reset invalidation
        { L1I_Stim s; s.reset_cycles = 3; s.req_valid = 0; s.desc = "G_RST"; q.push(s); }
        q.push(mk_fetch(0x80000050U, "G_POST_RST_MISS"));
        // H. Directed FENCE.I (idle, hit+inv, miss+inv, alloc+inv)
        { L1I_Stim s = mk_fetch(0x80000050U, "H_IDLE_INV", 1); s.req_valid = 0; q.push(s); }
        q.push(mk_fetch(0x80000080U, "H_LOAD"));
        q.push(mk_fetch(0x80000084U, "H_HIT_INV", 1));
        q.push(mk_fetch(0x80000090U, "H_MISS_INV", 1));
        { L1I_Stim s = mk_fetch(0x800000A0U, "H_ALLOC_INV"); s.inv_on_alloc = true; q.push(s); }
        q.push(mk_fetch(0x800000A4U, "H_POST_ALLOC_INV"));
        // I. Directed AXI4 bus faults across beats 0..3 + victim invalidation
        q.push(mk_fetch(0x80000090U, "I_FILL_V0")); q.push(mk_fetch(0x80000290U, "I_FILL_V1"));
        for (int b = 0; b < 4; ++b) {
            L1I_Stim s = mk_fetch(0x80000490U + b * 0x200U, "I_FAULT");
            s.fault_resp = (b % 2 == 0) ? 2 : 3; s.fault_beat = b; q.push(s);
        }
        q.push(mk_fetch(0x80000290U, "I_SURVIVOR_HIT"));
        // K. Zero-Synonym VIPT aliasing, homonym, pc[11:9] low-tag, TLB waits, page/perm faults
        q.push(mk_vipt(0x00100000U, 0x80010U, "K_VIPT_FILL"));
        q.push(mk_vipt(0x00200004U, 0x80010U, "K_ALIAS_HIT"));      // Different VA, same PA -> 0c hit
        q.push(mk_vipt(0x00100000U, 0x80020U, "K_HOMONYM_MISS"));   // Same VA, diff PPN -> miss
        q.push(mk_vipt(0x00100200U, 0x80010U, "K_LOWTAG_DIFF"));    // Same PPN, diff pc[11:9]
        for (uint8_t tw : {1U, 4U}) {
            L1I_Stim s = mk_vipt(0x00200008U, 0x80010U, "K_TLB_WAIT_HIT"); s.tlb_wait = tw; q.push(s);
        }
        { L1I_Stim s = mk_vipt(0x00300010U, 0x80030U, "K_TLB_WAIT_MISS"); s.tlb_wait = 3; q.push(s); }
        { L1I_Stim s = mk_vipt(0x00400020U, 0x80040U, "K_PF_IMM"); s.page_fault = 1; s.tlb_hit_on_fault = 0; q.push(s); }
        { L1I_Stim s = mk_vipt(0x00200004U, 0x80010U, "K_PERM_FAULT"); s.page_fault = 1; s.tlb_hit_on_fault = 1; s.tlb_wait = 2; q.push(s); }
        // J. Seeded constrained-random stress
        uint64_t n = rng.pick_test_length(180, 320, len_override);
        static const uint32_t HOT_PPNS[4] = {0x80000U, 0x80001U, 0x80010U, 0x80011U};
        uint32_t cur_va = 0x80000000U, cur_ppn = 0x80000U;
        for (uint64_t i = 0; i < n; ++i) {
            uint32_t r = rng.u32() % 100U;
            if (r < 6U) {
                L1I_Stim s = mk_fetch(cur_va, "J_IDLE", (rng.u32() % 4 == 0) ? 1 : 0); s.req_valid = 0; q.push(s); continue;
            }
            if (r < 45U) { cur_va += 4U; if ((cur_va & 0xFFFU) == 0) cur_ppn = HOT_PPNS[rng.u32() % 4]; }
            else {
                uint32_t set = rng.u32() % 4U;
                cur_va  = (rng.u32() & 0xFFFFF000U) | ((rng.u32() & 0x7U) << 9) | (set << 4) | ((rng.u32() & 0x3U) << 2);
                cur_ppn = (r < 70U) ? ((cur_va >> 12) & 0xFFFFFU) : HOT_PPNS[rng.u32() % 4];
            }
            L1I_Stim s = mk_vipt(cur_va, cur_ppn, "J_RAND");
            s.axi.mode = (rng.u32() % 3 == 0) ? AXI_RAND_BP : AXI_FAST;
            if (rng.u32() % 18 == 0) s.inv_all = 1;
            if (rng.u32() % 10 == 0) s.tlb_wait = static_cast<uint8_t>(1 + (rng.u32() % 4));
            if (rng.u32() % 14 == 0) { s.page_fault = 1; s.tlb_hit_on_fault = rng.u32() & 1U; }
            else if (rng.u32() % 16 == 0) { s.fault_resp = (rng.u32() & 1U) ? 2 : 3; s.fault_beat = static_cast<int>(rng.u32() % 4); }
            q.push(s);
        }
    }
};

// Golden VIPT 2-way x 32-set L1I model + Passive Pin-Level Monitor/Checker
class L1I_MonitorChecker {
public:
    bool     valid[2][32]{};
    uint32_t tag[2][32]{};
    uint8_t  target_way = 0;
    bool     initialized = false;

    bool     in_tx = false, saw_ar = false, saw_inv = false, saw_inv_alloc = false;
    bool     saw_err = false, resolved = false, res_pf = false, res_tlb_hit = false;
    uint32_t tx_pc = 0, tx_ppn = 0, ar_addr = 0;
    int      tx_miss_pulses = 0, tx_r_beats = 0, tx_ar_cnt = 0, tlb_wait_c = 0;
    uint64_t seq_id = 0, start_cyc = 0;
    int      total = 0, pass = 0, fail = 0;

    Axi4StabilityMonitor axi_mon;
    dv::CoverageCollector cov;
    dv::CycleTraceLogger  trace;

    explicit L1I_MonitorChecker(const std::string& trace_path, uint32_t seed) {
        for (auto [n, g] : std::array<std::pair<const char*,uint64_t>,16>{{
            {"cache/hit_0c",20},{"cache/miss_refill",20},{"cache/eviction",5},{"cache/fence_i_inv",5},
            {"cache/inv_on_allocate",1},{"cache/fault_victim_inv",1},{"axi/ar_burst",20},{"axi/ar_wait",3},
            {"axi/r_wait",3},{"axi/bus_fault",4},{"vipt/va_ne_pa",10},{"vipt/alias_hit",1},
            {"vipt/tlb_miss_stall",5},{"vipt/page_fault",4},{"vipt/perm_fault_on_tlb_hit",1},{"corner/mid_sim_reset",1}
        }}) cov.define(n, g);
        trace.open(trace_path, "L1I_Cache", seed,
                   "   Cycle    |   SeqID    | Event",
                   "------------+------------+------------------------------------------------", 78, 10);
    }

    void fail_msg(uint64_t cyc, const std::string& m) {
        fail++;
        std::cerr << "[FAIL] cyc=" << cyc << " seq=" << seq_id << ": " << m << "\n";
        trace.log_row(cyc, false, "", dv::fmt_seq_id(seq_id, false) + " |", "FAIL: " + m);
    }

    void on_reset(uint64_t cyc) {
        if (initialized && total > 0) cov.hit("corner/mid_sim_reset");
        for (int w = 0; w < 2; ++w) for (int s = 0; s < 32; ++s) { valid[w][s] = false; tag[w][s] = 0; }
        target_way = 0; in_tx = false; axi_mon.reset(); initialized = true;
        trace.log_row(cyc, true, "RST", dv::fmt_seq_id(0, true) + " |", "RESET");
    }

    void sample_before_posedge(const VL1I_Cache_dv* dut, uint64_t cyc) {
        if (dut->reset) { on_reset(cyc); return; }
        std::string aerr = axi_mon.check_ar(dut->m_axi_arvalid, dut->m_axi_arready, dut->m_axi_araddr,
                                            dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst);
        if (!aerr.empty()) fail_msg(cyc, aerr);
        if (dut->m_axi_arvalid && dut->m_axi_rready) fail_msg(cyc, "ARVALID & RREADY simultaneous");

        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            saw_ar = true; tx_ar_cnt++; ar_addr = dut->m_axi_araddr;
            if (dut->m_axi_arlen != 3 || dut->m_axi_arsize != 2 || dut->m_axi_arburst != 1)
                fail_msg(cyc, "Bad AXI4 AR burst attrs");
            cov.hit("axi/ar_burst");
        }
        if (dut->m_axi_arvalid && !dut->m_axi_arready) cov.hit("axi/ar_wait");
        if (dut->m_axi_rready && !dut->m_axi_rvalid)   cov.hit("axi/r_wait");
        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            tx_r_beats++;
            if (dut->m_axi_rresp != 0) saw_err = true;
        }
        bool inv_this_cyc = (dut->cache_inv_all != 0);
        if (inv_this_cyc) {
            cov.hit("cache/fence_i_inv");
            if (in_tx && tx_r_beats == 4) saw_inv_alloc = true;
        }

        if (!dut->cpu_req_valid) {
            if (dut->cpu_stall || dut->perf_miss_pulse || dut->cpu_bus_fault)
                fail_msg(cyc, "Activity asserted while cpu_req_valid=0");
            in_tx = false;
            if (inv_this_cyc) for (int w = 0; w < 2; ++w) for (int s = 0; s < 32; ++s) valid[w][s] = false;
            trace.log_row(cyc, true, "IDLE", dv::fmt_seq_id(0, false) + " |", "IDLE");
            return;
        }

        if (!in_tx) {
            in_tx = true; seq_id++; start_cyc = cyc;
            tx_pc = dut->cpu_pc; tx_ppn = dut->cpu_pa_ppn;
            saw_ar = false; saw_inv = false; saw_inv_alloc = false; saw_err = false;
            resolved = false; res_pf = false; res_tlb_hit = false;
            tx_miss_pulses = 0; tx_r_beats = 0; tx_ar_cnt = 0; tlb_wait_c = 0;
        } else if (dut->cpu_pc != tx_pc) {
            fail_msg(cyc, "cpu_pc changed while stalled");
        }

        if (!resolved) {
            if (dut->cpu_page_fault || dut->cpu_tlb_hit) {
                resolved = true; res_pf = (dut->cpu_page_fault != 0);
                res_tlb_hit = (dut->cpu_tlb_hit != 0); tx_ppn = dut->cpu_pa_ppn;
            } else {
                tlb_wait_c++;
                if (!dut->cpu_stall || dut->m_axi_arvalid || dut->perf_miss_pulse)
                    fail_msg(cyc, "TLB miss stall invariant violated");
                if (inv_this_cyc) for (int w = 0; w < 2; ++w) for (int s = 0; s < 32; ++s) valid[w][s] = false;
                return;
            }
        }
        if (dut->perf_miss_pulse) tx_miss_pulses++;
        if (dut->cpu_stall) {
            if (inv_this_cyc) {
                saw_inv = true;
                for (int w = 0; w < 2; ++w) for (int s = 0; s < 32; ++s) valid[w][s] = false;
            }
            return;
        }

        // Transaction completed on this cycle
        total++;
        if (tlb_wait_c > 0) cov.hit("vipt/tlb_miss_stall");
        uint32_t idx = (tx_pc >> 4) & 0x1FU;
        uint32_t ptag = ((tx_ppn & 0xFFFFFU) << 3) | ((tx_pc >> 9) & 0x7U);
        uint32_t pa = ((tx_ppn & 0xFFFFFU) << 12) | (tx_pc & 0xFFFU);
        bool ok = true;

        if (res_pf) {
            cov.hit("vipt/page_fault");
            if (res_tlb_hit) cov.hit("vipt/perm_fault_on_tlb_hit");
            if (dut->cpu_instr_out != 0 || dut->cpu_bus_fault != 0 || saw_ar || tx_miss_pulses != 0) {
                fail_msg(cyc, "Page fault leaked data/bus_fault/AR/miss_pulse"); ok = false;
            }
        } else if (saw_err) {
            cov.hit("axi/bus_fault");
            if (valid[target_way][idx]) cov.hit("cache/fault_victim_inv");
            valid[target_way][idx] = false;
            if (!dut->cpu_bus_fault || dut->cpu_instr_out != 0) {
                fail_msg(cyc, "Bus fault missing cpu_bus_fault or non-zero instr"); ok = false;
            }
        } else {
            if (((tx_pc >> 12) & 0xFFFFFU) != (tx_ppn & 0xFFFFFU)) cov.hit("vipt/va_ne_pa");
            bool hit = (valid[0][idx] && tag[0][idx] == ptag) || (valid[1][idx] && tag[1][idx] == ptag);
            uint32_t exp_instr = Axi4SparseMemory::hash_instr_word(pa);
            if (dut->cpu_instr_out != exp_instr || dut->cpu_bus_fault != 0) {
                fail_msg(cyc, "Instr mismatch exp=" + dv::fmt_hex32(exp_instr) + " got=" + dv::fmt_hex32(dut->cpu_instr_out));
                ok = false;
            }
            if (hit && !saw_inv) {
                cov.hit("cache/hit_0c");
                if (((tx_pc >> 12) & 0xFFFFFU) != (tx_ppn & 0xFFFFFU)) cov.hit("vipt/alias_hit");
                if (saw_ar || tx_miss_pulses != 0) { fail_msg(cyc, "Unexpected AR/miss_pulse on hit"); ok = false; }
            } else {
                cov.hit("cache/miss_refill");
                if (saw_inv_alloc) cov.hit("cache/inv_on_allocate");
                if (!saw_ar || ar_addr != (pa & ~0xFU)) { fail_msg(cyc, "Bad refill AR addr"); ok = false; }
                if (valid[target_way][idx]) cov.hit("cache/eviction");
                valid[target_way][idx] = true; tag[target_way][idx] = ptag; target_way ^= 1U;
            }
        }
        if (inv_this_cyc) for (int w = 0; w < 2; ++w) for (int s = 0; s < 32; ++s) valid[w][s] = false;
        if (ok) {
            pass++;
            trace.log_row(cyc, false, "", dv::fmt_seq_id(seq_id, false) + " |",
                          "PC=" + dv::fmt_hex32(tx_pc) + " PASS");
        }
        in_tx = false;
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "verif/Fetch/L1I_Cache/L1I_Cache.trace");
    dv::SimContext<VL1I_Cache_dv> sim(opt.vcd_trace, "L1I_Cache_waveform.vcd");
    L1I_Generator gen; gen.generate(opt.seed, opt.len);
    Axi4ReadSlave32 axi(opt.seed);
    L1I_MonitorChecker mc(opt.trace_file_path, opt.seed);

    auto tick = [&](bool in_rst) {
        axi.drive_outputs(sim.dut.get(), in_rst);
        sim.dut->eval();
        mc.sample_before_posedge(sim.dut.get(), sim.cycle);
        if (!in_rst) axi.step_before_posedge(sim.dut.get());
        sim.tick();
    };

    // Initial reset (pre-load cpu_next_pc for lookahead SRAM)
    sim.dut->reset = 1; sim.dut->cpu_req_valid = 0; sim.dut->cpu_pc = 0;
    sim.dut->cpu_next_pc = (!gen.q.empty() && gen.q.front().req_valid) ? gen.q.front().pc : 0;
    sim.dut->cpu_pa_ppn = 0; sim.dut->cpu_tlb_hit = 1; sim.dut->cpu_page_fault = 0; sim.dut->cache_inv_all = 0;
    for (int i = 0; i < 3; ++i) tick(true);
    sim.dut->reset = 0;

    while (!gen.q.empty()) {
        L1I_Stim st = gen.q.front(); gen.q.pop();
        uint32_t next_pc = (!gen.q.empty() && gen.q.front().req_valid) ? gen.q.front().pc : st.pc;
        if (st.reset_cycles > 0) {
            axi.reset();
            sim.dut->reset = 1; sim.dut->cpu_req_valid = 0; sim.dut->cache_inv_all = 0;
            sim.dut->cpu_next_pc = next_pc;
            for (int r = 0; r < st.reset_cycles; ++r) tick(true);
            sim.dut->reset = 0; continue;
        }
        axi.arm(st.axi);
        axi.idle_rresp_noise = st.idle_rresp_noise;
        axi.clear_faults();
        if (st.fault_resp != 0) axi.inject_rd_fault(st.fault_resp, st.fault_beat, 0, 0, true);

        int tlb_rem = st.tlb_wait;
        bool first_cyc = true, inv_sent = false, was_stalled = false;
        int guard = 0;
        do {
            sim.dut->cpu_req_valid  = st.req_valid;
            sim.dut->cpu_pc         = st.pc;
            sim.dut->cache_inv_all  = (first_cyc ? st.inv_all : 0);
            if (st.inv_on_alloc && !inv_sent && mc.tx_r_beats == 4) {
                sim.dut->cache_inv_all = 1; inv_sent = true;
            }
            if (tlb_rem > 0) {
                sim.dut->cpu_tlb_hit = 0; sim.dut->cpu_page_fault = 0;
                sim.dut->cpu_pa_ppn  = (0xDEAD0U ^ (tlb_rem & 0xFU)) & 0xFFFFFU;
                tlb_rem--;
            } else if (st.page_fault) {
                sim.dut->cpu_tlb_hit = st.tlb_hit_on_fault; sim.dut->cpu_page_fault = 1;
                sim.dut->cpu_pa_ppn  = st.pa_ppn & 0xFFFFFU;
            } else {
                sim.dut->cpu_tlb_hit = 1; sim.dut->cpu_page_fault = 0;
                sim.dut->cpu_pa_ppn  = st.pa_ppn & 0xFFFFFU;
            }
            sim.dut->cpu_next_pc = st.pc;
            sim.dut->eval();
            was_stalled = (sim.dut->cpu_stall != 0);
            if (!was_stalled) sim.dut->cpu_next_pc = next_pc;
            tick(false);
            first_cyc = false;
            if (++guard > 200) { mc.fail_msg(sim.cycle, "Watchdog timeout"); break; }
        } while (st.req_valid && was_stalled);
    }

    mc.trace.log_footer(opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    mc.cov.write_json(opt.cov_out_path, "L1I_Cache", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    dv::print_dv_summary("L1I_Cache", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail, opt.trace_file_path);
    return (mc.fail == 0 && mc.total > 0) ? 0 : 1;
}
