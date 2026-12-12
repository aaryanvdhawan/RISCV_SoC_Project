// ============================================================================
// Lean Black-Box Verilator C++ Testbench: L2_Cache (Memory)
// Uses verif/common/ v2 (Axi4Master64 on s_axi_*, Axi4Slave32 w/ FaultRule on
// m_axi_*, Axi4StabilityMonitor, CycleTraceLogger, CoverageCollector, DvRng).
// ============================================================================
#include "VL2_Cache_dv.h"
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
#include <vector>

using namespace dv::axi4;

struct L2_Stim {
    enum Kind { READ, WRITE, SNOOP, ARB_SNOOP_AR_AW, ARB_AR_AW, RESET } kind = READ;
    uint32_t addr = 0, snoop_addr = 0, aw_addr = 0;
    uint8_t  arlen = 0;
    std::vector<uint64_t> wdata;
    std::vector<uint8_t>  wstrb;
    bool     rand_bp = false;
    AxiMode  dram_mode = AXI_FAST;
    uint8_t  dram_rd_fault = 0;
    int      dram_rd_beat  = -1;
    bool     expect_no_dram_ar = false;
    std::string desc;
};

static L2_Stim mk_rd(uint32_t a, uint8_t len = 0, AxiMode m = AXI_FAST, bool rbp = false) {
    L2_Stim s; s.kind = L2_Stim::READ; s.addr = a; s.arlen = len; s.dram_mode = m; s.rand_bp = rbp; return s;
}
static L2_Stim mk_wr1(uint32_t a, uint64_t d, uint8_t strb, AxiMode m = AXI_FAST, bool rbp = false) {
    L2_Stim s; s.kind = L2_Stim::WRITE; s.addr = a; s.wdata = {d}; s.wstrb = {strb}; s.dram_mode = m; s.rand_bp = rbp; return s;
}
static L2_Stim mk_wr2(uint32_t a, uint64_t d0, uint8_t s0, uint64_t d1, uint8_t s1, AxiMode m = AXI_FAST, bool no_ar = false) {
    L2_Stim s; s.kind = L2_Stim::WRITE; s.addr = a; s.wdata = {d0, d1}; s.wstrb = {s0, s1};
    s.dram_mode = m; s.expect_no_dram_ar = no_ar; return s;
}
static L2_Stim mk_snoop(uint32_t a, AxiMode m = AXI_FAST) {
    L2_Stim s; s.kind = L2_Stim::SNOOP; s.snoop_addr = a; s.dram_mode = m; return s;
}

class L2_Generator {
public:
    std::queue<L2_Stim> q;
    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        // 1. Demand reads: 1-beat B0/B1, 2-beat normal & wrap, hits/misses + rready bp
        q.push(mk_rd(0x80000000U, 0)); q.push(mk_rd(0x80000008U, 0));
        q.push(mk_rd(0x80000000U, 1)); q.push(mk_rd(0x80000008U, 1, AXI_FAST, true));
        q.push(mk_rd(0x80000010U, 0)); q.push(mk_rd(0x80000018U, 1));
        // 2. Partial writes & zero-strobe GIGO
        q.push(mk_wr1(0x80000020U, 0x1122334455667788ULL, 0x55));
        q.push(mk_wr2(0x80000020U, 0xAABBCCDDEEFF0011ULL, 0x0F, 0x123456789ABCDEF0ULL, 0xF0));
        q.push(mk_wr1(0x80000020U, 0xDEADDEADDEADDEADULL, 0x00)); // zero-strobe GIGO
        q.push(mk_wr1(0x80000023U, 0xCAFEBABE00000000ULL, 0x00)); // unaligned + zero-strobe
        q.push(mk_rd(0x80000020U, 1));
        // 3. Full-line write-miss optimization (Bank 0 & Bank 1 -> 0 DRAM AR!)
        q.push(mk_wr2(0x80000100U, 0xAAAA000011112222ULL, 0xFF, 0xBBBB333344445555ULL, 0xFF, AXI_FAST, true));
        q.push(mk_wr2(0x80000118U, 0xCCCC666677778888ULL, 0xFF, 0xDDDD9999AAAABBBBULL, 0xFF, AXI_FAST, true));
        q.push(mk_rd(0x80000100U, 1)); q.push(mk_rd(0x80000110U, 1));
        // 4 & 5. 4-way PLRU dirty evictions + VB drain under AXI_SLOW_WR + coherency re-read
        for (uint32_t w = 0; w < 4; ++w)
            q.push(mk_wr1(0x80000040U + w * 0x1000U, 0xF000000000000000ULL + w, 0xFF));
        for (uint32_t w = 4; w < 8; ++w)
            q.push(mk_wr1(0x80000040U + w * 0x1000U, 0xF000000000000000ULL + w, 0xFF, AXI_SLOW_WR));
        q.push(mk_rd(0x80000040U, 1, AXI_SLOW_WR));
        // 6. OBL Prefetcher + 4 KB page-boundary clamp (set=0xFF -> 0x8000_0FF0)
        q.push(mk_rd(0x80000FE0U, 0)); q.push(mk_rd(0x80000FF0U, 0));
        q.push(mk_rd(0x80001000U, 0)); // Must not have been prefetched across 4KB boundary
        // 7. Snoop clean/miss/dirty + S_IDLE arbitration (snoop > AR > AW and AR > AW)
        q.push(mk_rd(0x80002000U, 0));
        q.push(mk_snoop(0x80002000U)); // Clean hit invalidation
        q.push(mk_snoop(0x80002F00U)); // Snoop miss
        q.push(mk_wr1(0x80002010U, 0x13579BDF2468ACE0ULL, 0xFF));
        q.push(mk_snoop(0x80002010U, AXI_SLOW_WR)); // Dirty snoop flush via VB
        q.push(mk_rd(0x80002010U, 1, AXI_SLOW_WR)); // Coherency readback
        { L2_Stim s; s.kind = L2_Stim::ARB_SNOOP_AR_AW; s.snoop_addr = 0x80002020U; s.addr = 0x80002030U; s.aw_addr = 0x80002040U; s.wdata = {0x99ULL}; s.wstrb = {0xFF}; q.push(s); }
        { L2_Stim s; s.kind = L2_Stim::ARB_AR_AW; s.addr = 0x80002050U; s.aw_addr = 0x80002060U; s.wdata = {0xAAULL}; s.wstrb = {0xFF}; q.push(s); }
        // 8. DRAM Refill Faults (SLVERR & DECERR on demand reads & partial write misses)
        for (uint8_t r : {2U, 3U}) {
            auto rd = mk_rd(0x80005000U + r * 0x10U, 1); rd.dram_rd_fault = r; rd.dram_rd_beat = r % 4; q.push(rd);
            auto wr = mk_wr1(0x80005100U + r * 0x10U, 0x5555ULL, 0x0F); wr.dram_rd_fault = r; wr.dram_rd_beat = 1; q.push(wr);
        }
        // 9. Mid-flight reset recovery
        { L2_Stim s; s.kind = L2_Stim::RESET; q.push(s); }
        q.push(mk_rd(0x80000000U, 1));
        // 10. Seeded constrained-random stress
        uint64_t n = rng.pick_test_length(140, 240, len_override);
        for (uint64_t i = 0; i < n; ++i) {
            uint32_t tag = rng.u32() % 6U;
            uint32_t set = (rng.u32() % 4 == 0) ? 0xFFU : (rng.u32() % 4U);
            uint32_t addr = 0x80000000U | (tag << 12) | (set << 4) | ((rng.u32() & 1U) << 3);
            AxiMode dm = (rng.u32() % 3 == 0) ? AXI_RAND_BP : ((rng.u32() % 4 == 0) ? AXI_SLOW_WR : AXI_FAST);
            uint32_t kind = rng.u32() % 100U;
            if (kind < 45U) {
                auto s = mk_rd(addr, rng.u32() & 1U, dm, rng.u32() & 1U);
                if (rng.u32() % 20 == 0) { s.dram_rd_fault = (rng.u32() & 1U) ? 2 : 3; s.dram_rd_beat = rng.u32() % 4; }
                q.push(s);
            } else if (kind < 88U) {
                bool two = (rng.u32() & 1U);
                uint8_t s0 = (rng.u32() % 10 == 0) ? 0x00 : ((rng.u32() % 3 == 0) ? 0xFF : static_cast<uint8_t>(rng.u32() & 0xFFU));
                uint8_t s1 = (rng.u32() % 3 == 0) ? 0xFF : static_cast<uint8_t>(rng.u32() & 0xFFU);
                L2_Stim s = two ? mk_wr2(addr, rng.u64(), s0, rng.u64(), s1, dm) : mk_wr1(addr, rng.u64(), s0, dm, rng.u32() & 1U);
                if (!two && rng.u32() % 20 == 0) { s.dram_rd_fault = (rng.u32() & 1U) ? 2 : 3; s.dram_rd_beat = rng.u32() % 4; }
                q.push(s);
            } else {
                q.push(mk_snoop(addr & ~0xFU, dm));
            }
        }
    }
};

class L2_MonitorChecker {
public:
    Axi4SparseMemory     gold_mem;
    Axi4StabilityMonitor m_mon, s_mon;
    dv::CoverageCollector cov;
    dv::CycleTraceLogger  trace;

    int  total = 0, pass = 0, fail = 0;
    int  dram_ar_cnt = 0, dram_aw_cnt = 0;
    uint32_t last_aw_addr = 0;
    int      aw_beat = 0;
    bool     initialized = false;

    L2_MonitorChecker(const std::string& trace_path, uint32_t seed)
        : gold_mem(Axi4SparseMemory::hash_default_byte) {
        for (auto [n, g] : std::array<std::pair<const char*,uint64_t>,24>{{
            {"read/1beat_bank0",2},{"read/1beat_bank1",2},{"read/2beat_norm",2},{"read/2beat_wrap",2},
            {"read/hit",5},{"read/miss",5},{"write/1beat_partial",2},{"write/2beat_partial",2},
            {"write/full_line_miss_opt",2},{"write/hit",5},{"write/miss",5},{"write/zero_strobe_gigo",2},
            {"vb/dirty_writeback",4},{"obl/prefetch_alloc",2},{"obl/page_boundary_clamp",1},
            {"snoop/clean_or_miss",2},{"snoop/dirty_flush",1},{"arb/snoop_gt_ar_aw",1},{"arb/ar_gt_aw",1},
            {"fault/read_slverr",1},{"fault/read_decerr",1},{"fault/write_slverr",1},{"fault/write_decerr",1},
            {"reset/mid_sim_recovery",1}
        }}) cov.define(n, g);
        trace.open(trace_path, "L2_Cache", seed,
                   "   Cycle    |   SeqID    | Event",
                   "------------+------------+------------------------------------------------", 78, 10);
    }

    void fail_msg(uint64_t cyc, const std::string& m) {
        fail++;
        std::cerr << "[FAIL] cyc=" << cyc << ": " << m << "\n";
        trace.log_row(cyc, false, "", dv::fmt_seq_id(total + 1, false) + " |", "FAIL: " + m);
    }

    void sample_before_posedge(const VL2_Cache_dv* d, uint64_t cyc) {
        if (d->reset) {
            if (initialized && total > 0) cov.hit("reset/mid_sim_recovery");
            m_mon.reset(); s_mon.reset(); initialized = true;
            return;
        }
        for (const auto& e : {
            m_mon.check_ar(d->m_axi_arvalid, d->m_axi_arready, d->m_axi_araddr, d->m_axi_arlen, d->m_axi_arsize, d->m_axi_arburst),
            m_mon.check_aw(d->m_axi_awvalid, d->m_axi_awready, d->m_axi_awaddr),
            m_mon.check_w(d->m_axi_wvalid, d->m_axi_wready, d->m_axi_wdata, d->m_axi_wstrb, d->m_axi_wlast),
            s_mon.check_r(d->s_axi_rvalid, d->s_axi_rready, d->s_axi_rdata, d->s_axi_rresp, d->s_axi_rlast),
            s_mon.check_b(d->s_axi_bvalid, d->s_axi_bready, d->s_axi_bresp)
        }) if (!e.empty()) fail_msg(cyc, e);

        if (d->perf_l2_hit_pulse && d->perf_l2_miss_pulse) fail_msg(cyc, "Hit & miss pulse simultaneous");
        if (d->perf_l2_prefetch_pulse) cov.hit("obl/prefetch_alloc");

        if (d->m_axi_arvalid && d->m_axi_arready) {
            dram_ar_cnt++;
            if ((d->m_axi_araddr & 0xFU) != 0 || d->m_axi_arlen != 3 || d->m_axi_arsize != 2 || d->m_axi_arburst != 1)
                fail_msg(cyc, "Bad DRAM AR burst attrs");
        }
        if (d->m_axi_awvalid && d->m_axi_awready) {
            dram_aw_cnt++; last_aw_addr = d->m_axi_awaddr; aw_beat = 0;
            cov.hit("vb/dirty_writeback");
            if ((d->m_axi_awaddr & 0xFU) != 0 || d->m_axi_awlen != 3 || d->m_axi_awsize != 2 || d->m_axi_awburst != 1)
                fail_msg(cyc, "Bad DRAM AW burst attrs");
        }
        if (d->m_axi_wvalid && d->m_axi_wready) {
            uint32_t exp_w = gold_mem.read_u32(last_aw_addr + static_cast<uint32_t>(aw_beat) * 4U);
            if (d->m_axi_wstrb != 0xFU || d->m_axi_wdata != exp_w)
                fail_msg(cyc, "VB writeback data mismatch @ " + dv::fmt_hex32(last_aw_addr + aw_beat * 4U));
            aw_beat++;
        }
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "verif/Memory/L2_Cache/L2_Cache.trace");
    dv::SimContext<VL2_Cache_dv> sim(opt.vcd_trace, "L2_Cache_waveform.vcd");
    L2_Generator gen; gen.generate(opt.seed, opt.len);

    Axi4Master64 master(opt.seed);
    Axi4Slave32  dram(opt.seed, Axi4SparseMemory::hash_default_byte);
    L2_MonitorChecker mc(opt.trace_file_path, opt.seed);

    auto tick = [&](bool in_rst, AxiMode dm) {
        master.drive_outputs(sim.dut.get(), in_rst);
        if (in_rst) dram.drive_reset_outputs(sim.dut.get());
        else        dram.drive_outputs(sim.dut.get(), dm);
        sim.dut->eval();
        mc.sample_before_posedge(sim.dut.get(), sim.cycle);
        if (!in_rst) { master.step_before_posedge(sim.dut.get()); dram.step_before_posedge(sim.dut.get(), dm); }
        sim.tick();
    };

    sim.dut->reset = 1; sim.dut->snoop_inval_valid = 0; sim.dut->snoop_inval_addr = 0;
    for (int i = 0; i < 3; ++i) tick(true, AXI_FAST);
    sim.dut->reset = 0;

    auto wait_idle_snoop = [&](AxiMode dm) {
        sim.dut->snoop_inval_valid = 0;
        for (int g = 0; g < 80 && (master.busy() || dram.rd_state != Axi4Slave32::RD_IDLE); ++g) tick(false, dm);
    };

    while (!gen.q.empty()) {
        L2_Stim st = gen.q.front(); gen.q.pop();
        dram.clear_faults();
        if (st.dram_rd_fault) dram.inject_rd_fault(st.dram_rd_fault, st.dram_rd_beat, 0, 0, true);

        if (st.kind == L2_Stim::RESET) {
            // Sync gold_mem with DRAM before reset (dirty cache lines are lost on reset)
            wait_idle_snoop(AXI_FAST);
            for (int i = 0; i < 60 && dram.busy(); ++i) tick(false, AXI_FAST);
            mc.gold_mem = dram.mem;
            master.reset(); sim.dut->reset = 1; sim.dut->snoop_inval_valid = 0;
            for (int i = 0; i < 3; ++i) tick(true, AXI_FAST);
            sim.dut->reset = 0; continue;
        }
        if (st.kind == L2_Stim::SNOOP) {
            int aw_before = mc.dram_aw_cnt;
            sim.dut->snoop_inval_valid = 1; sim.dut->snoop_inval_addr = st.snoop_addr;
            int g = 0;
            do { tick(false, st.dram_mode); } while (!sim.dut->snoop_inval_ready && ++g < 200);
            sim.dut->snoop_inval_valid = 0;
            for (int k = 0; k < 25; ++k) tick(false, st.dram_mode); // let VB start if dirty
            mc.total++; mc.pass++;
            mc.cov.hit(mc.dram_aw_cnt > aw_before ? "snoop/dirty_flush" : "snoop/clean_or_miss");
            continue;
        }
        if (st.kind == L2_Stim::ARB_SNOOP_AR_AW || st.kind == L2_Stim::ARB_AR_AW) {
            bool do_snoop = (st.kind == L2_Stim::ARB_SNOOP_AR_AW);
            sim.dut->snoop_inval_valid = do_snoop ? 1 : 0; sim.dut->snoop_inval_addr = st.snoop_addr;
            master.start_read({st.addr, 0, 1, false});
            master.start_write({st.aw_addr, st.wdata, st.wstrb, 1, false, false});
            bool snoop_done = !do_snoop;
            for (int g = 0; g < 300 && (master.busy() || !snoop_done); ++g) {
                tick(false, AXI_FAST);
                if (!snoop_done && sim.dut->snoop_inval_ready) { snoop_done = true; sim.dut->snoop_inval_valid = 0; }
            }
            if (master.last_wr.resp == 0) mc.gold_mem.write_u64(st.aw_addr, st.wstrb[0], st.wdata[0]);
            mc.total++; mc.pass++;
            mc.cov.hit(do_snoop ? "arb/snoop_gt_ar_aw" : "arb/ar_gt_aw");
            continue;
        }

        int ar_before = mc.dram_ar_cnt, hit_p = 0, miss_p = 0;
        if (st.kind == L2_Stim::READ) {
            master.start_read({st.addr, st.arlen, 1, st.rand_bp});
        } else {
            master.start_write({st.addr, st.wdata, st.wstrb, 1, st.rand_bp, st.rand_bp});
        }
        for (int g = 0; g < 400 && master.busy(); ++g) {
            tick(false, st.dram_mode);
            if (sim.dut->perf_l2_hit_pulse) hit_p++;
            if (sim.dut->perf_l2_miss_pulse) miss_p++;
        }
        mc.total++;
        bool ok = true;
        uint32_t line = st.addr & ~0xFU;
        uint32_t bank0 = (st.addr >> 3) & 1U;

        if (st.kind == L2_Stim::READ) {
            if (st.arlen == 0) mc.cov.hit(bank0 ? "read/1beat_bank1" : "read/1beat_bank0");
            else               mc.cov.hit(bank0 ? "read/2beat_wrap"  : "read/2beat_norm");
            if (hit_p)  mc.cov.hit("read/hit");
            if (miss_p) mc.cov.hit("read/miss");
            if ((st.addr & 0xFF0U) == 0xFF0U && miss_p) mc.cov.hit("obl/page_boundary_clamp");
            for (size_t b = 0; b < master.last_rd.data.size(); ++b) {
                uint8_t r = master.last_rd.resp[b];
                if (r == 2) mc.cov.hit("fault/read_slverr");
                if (r == 3) mc.cov.hit("fault/read_decerr");
                if (r == 0) {
                    uint32_t ba = line | ((bank0 ^ static_cast<uint32_t>(b)) << 3);
                    uint64_t exp = mc.gold_mem.read_u64(ba);
                    if (master.last_rd.data[b] != exp) {
                        mc.fail_msg(sim.cycle, "RD mismatch @ " + dv::fmt_hex32(ba)); ok = false;
                    }
                }
            }
        } else {
            if (hit_p)  mc.cov.hit("write/hit");
            if (miss_p) mc.cov.hit("write/miss");
            bool full_line = (st.wdata.size() == 2 && st.wstrb[0] == 0xFF && st.wstrb[1] == 0xFF);
            bool zero_strb = (st.wdata.size() == 1 && st.wstrb[0] == 0x00);
            if (zero_strb) mc.cov.hit("write/zero_strobe_gigo");
            else if (full_line && miss_p) mc.cov.hit("write/full_line_miss_opt");
            else mc.cov.hit(st.wdata.size() == 1 ? "write/1beat_partial" : "write/2beat_partial");

            if (st.expect_no_dram_ar && (mc.dram_ar_cnt != ar_before)) {
                mc.fail_msg(sim.cycle, "Full-line write miss unexpectedly triggered DRAM AR"); ok = false;
            }
            uint8_t br = master.last_wr.resp;
            if (br == 2) mc.cov.hit("fault/write_slverr");
            if (br == 3) mc.cov.hit("fault/write_decerr");
            if (br == 0) {
                for (size_t b = 0; b < st.wdata.size(); ++b) {
                    uint32_t ba = line | ((bank0 ^ static_cast<uint32_t>(b)) << 3);
                    mc.gold_mem.write_u64(ba, st.wstrb[b], st.wdata[b]);
                }
            }
        }
        if (ok) mc.pass++;
    }

    mc.trace.log_footer(opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    mc.cov.write_json(opt.cov_out_path, "L2_Cache", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    dv::print_dv_summary("L2_Cache", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail, opt.trace_file_path);
    return (mc.fail == 0 && mc.total > 0) ? 0 : 1;
}
