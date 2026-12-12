// ============================================================================
// Lean Black-Box Verilator C++ Testbench: L1D_Cache_64 (Memory)
// Uses verif/common/ v2 (Axi4Slave64 w/ FaultRule, Axi4StabilityMonitor,
// CycleTraceLogger, CoverageCollector, DvRng).
// ============================================================================
#include "VL1D_Cache_64_dv.h"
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

struct L1D_Stim {
    uint32_t va = 0, pa_ppn = 0;
    uint8_t  write_en = 0, strb = 0xFF, uc = 0;
    uint64_t wdata = 0;
    uint8_t  tlb_wait = 0, page_fault = 0, tlb_hit_on_pf = 0;
    uint8_t  rd_fault_resp = 0, wr_fault_resp = 0;
    int      rd_fault_beat = -1;
    AxiMode  axi_mode = AXI_FAST;
    int      fixed_aw_wait = 0;
    std::string desc;
};

static L1D_Stim mk_ld(uint32_t pa, AxiMode m = AXI_FAST, uint8_t uc = 0, uint32_t va_override = 0xFFFFFFFFU) {
    L1D_Stim s; s.va = (va_override == 0xFFFFFFFFU) ? pa : va_override;
    s.pa_ppn = (pa >> 12) & 0xFFFFFU; s.uc = uc; s.axi_mode = m; return s;
}
static L1D_Stim mk_st(uint32_t pa, uint64_t d, uint8_t strb = 0xFF, AxiMode m = AXI_FAST, uint8_t uc = 0, uint32_t va_override = 0xFFFFFFFFU) {
    L1D_Stim s = mk_ld(pa, m, uc, va_override); s.write_en = 1; s.wdata = d; s.strb = strb; return s;
}

class L1D_Generator {
public:
    std::queue<L1D_Stim> q;
    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        // A-D: Cold load/store misses, 3c hits, byte strobes (incl. 0x00), Set 63 boundary
        q.push(mk_ld(0x80000000U)); q.push(mk_ld(0x80000008U));
        q.push(mk_st(0x80000000U, 0x1122334455667788ULL, 0xFF));
        q.push(mk_st(0x80000000U, 0xAABBCCDDEEFF0011ULL, 0x0F));
        q.push(mk_st(0x80000000U, 0xDEADDEADDEADDEADULL, 0x00)); // zero-strobe GIGO
        q.push(mk_ld(0x80000000U));
        q.push(mk_st(0x800003F0U, 0xCAFEBABE12345678ULL, 0xFF)); // Set 63
        q.push(mk_ld(0x800003F0U));

        // E-H: 4-way PLRU dirty evictions, decoupled VB drain + concurrent hits, VB-full stall, vb_addr_conflict
        for (uint32_t w = 0; w < 4; ++w) q.push(mk_st(0x80001010U + w * 0x400U, 0xA000000000000000ULL + w));
        // Evict way 0 (dirty) under AXI_SLOW_WR -> triggers VB drain
        q.push(mk_st(0x80002010U, 0xB000000000000001ULL, 0xFF, AXI_SLOW_WR));
        // Concurrent 3c hit while VB is draining
        q.push(mk_ld(0x80001410U, AXI_SLOW_WR));
        // Immediate re-read of evicted line -> triggers vb_addr_conflict
        q.push(mk_ld(0x80001010U, AXI_SLOW_WR));
        // Back-to-back dirty evictions -> triggers VB-full stall
        q.push(mk_st(0x80002410U, 0xB000000000000002ULL, 0xFF, AXI_SLOW_WR));
        q.push(mk_st(0x80002810U, 0xB000000000000003ULL, 0xFF, AXI_SLOW_WR));
        q.push(mk_ld(0x80001810U, AXI_FAST));

        // I: Uncacheable MMIO reads/writes, strobes, non-allocation, VB serialization + AW overlap
        q.push(mk_st(0x10000000U, 0x0102030405060708ULL, 0xFF, AXI_FAST, 1));
        q.push(mk_ld(0x10000000U, AXI_FAST, 1));
        q.push(mk_st(0x10000008U, 0xF0E0D0C0B0A09080ULL, 0x5A, AXI_FAST, 1));
        q.push(mk_ld(0x10000008U, AXI_FAST, 1));
        // Trigger VB drain with FIXED slow AW, then UC read/write to hit uc/wait_vb_drain & axi/overlap
        { auto s = mk_st(0x80002C10U, 0xC000000000000001ULL, 0xFF, AXI_FIXED); s.fixed_aw_wait = 10; q.push(s); }
        { auto s = mk_st(0x10000010U, 0x123456789ABCDEF0ULL, 0xFF, AXI_FIXED, 1); s.fixed_aw_wait = 4; q.push(s); }
        q.push(mk_ld(0x10000010U, AXI_FAST, 1));

        // J: AXI4 Bus Faults (UC read/write SLVERR/DECERR, cacheable load/store refill faults)
        { auto s = mk_ld(0x10000020U, AXI_FAST, 1); s.rd_fault_resp = 2; q.push(s); }
        { auto s = mk_ld(0x10000028U, AXI_FAST, 1); s.rd_fault_resp = 3; q.push(s); }
        { auto s = mk_st(0x10000020U, 0x55ULL, 0xFF, AXI_FAST, 1); s.wr_fault_resp = 2; q.push(s); }
        { auto s = mk_st(0x10000028U, 0x66ULL, 0xFF, AXI_FAST, 1); s.wr_fault_resp = 3; q.push(s); }
        { auto s = mk_ld(0x80005000U); s.rd_fault_resp = 2; s.rd_fault_beat = 0; q.push(s); }
        { auto s = mk_ld(0x80005000U); q.push(s); } // Must still miss & refetch clean
        { auto s = mk_st(0x80005010U, 0x77ULL); s.rd_fault_resp = 3; s.rd_fault_beat = 1; q.push(s); }
        { auto s = mk_ld(0x80005010U); q.push(s); }

        // L: Zero-Synonym VIPT (VA!=PA, alias hit, va[11:10] quadrants, homonym, translated UC, TLB wait, PFs)
        q.push(mk_st(0x80010020U, 0xFACEB00C12345678ULL, 0xFF, AXI_FAST, 0, 0x00100020U));
        q.push(mk_ld(0x80010020U, AXI_FAST, 0, 0x00200020U)); // Alias hit
        q.push(mk_ld(0x80010420U, AXI_FAST, 0, 0x00100420U)); // Same PPN, diff va[11:10]
        q.push(mk_ld(0x80020020U, AXI_FAST, 0, 0x00100020U)); // Homonym miss
        q.push(mk_st(0x10001000U, 0xDEADBEEF00001111ULL, 0xFF, AXI_FAST, 1, 0x00500000U)); // Translated UC
        q.push(mk_ld(0x10001000U, AXI_FAST, 1, 0x00500000U));
        { auto s = mk_ld(0x80010020U, AXI_FAST, 0, 0x00200020U); s.tlb_wait = 3; q.push(s); }
        { auto s = mk_st(0x80010030U, 0x99ULL, 0xFF, AXI_FAST, 0, 0x00200030U); s.tlb_wait = 2; q.push(s); }
        { auto s = mk_ld(0x80010040U); s.page_fault = 1; s.tlb_hit_on_pf = 0; q.push(s); } // imm PF
        { auto s = mk_st(0x80010020U, 0xEEULL, 0xFF, AXI_FAST, 0, 0x00200020U); s.page_fault = 1; s.tlb_hit_on_pf = 1; q.push(s); } // perm PF
        { auto s = mk_ld(0x80010050U); s.tlb_wait = 2; s.page_fault = 1; q.push(s); } // delayed PF

        // K: Weighted constrained-random stress
        uint64_t n = rng.pick_test_length(220, 360, len_override);
        static const uint32_t HOT_SETS[4] = {0, 1, 2, 63};
        for (uint64_t i = 0; i < n; ++i) {
            bool is_uc = (rng.u32() % 6 == 0);
            uint32_t pa = is_uc ? (0x10000000U | ((rng.u32() & 0x3FU) << 3))
                                : (0x80000000U | ((rng.u32() & 0x7U) << 10) | (HOT_SETS[rng.u32() % 4] << 4) | ((rng.u32() & 1U) << 3));
            uint32_t va = (rng.u32() % 3 == 0) ? ((rng.u32() & 0xFFFFF000U) | (pa & 0xFFFU)) : pa;
            AxiMode m = (rng.u32() % 3 == 0) ? AXI_RAND_BP : ((rng.u32() % 4 == 0) ? AXI_SLOW_WR : AXI_FAST);
            L1D_Stim s = (rng.u32() & 1U) ? mk_st(pa, rng.u64(), static_cast<uint8_t>(rng.u32() & 0xFFU), m, is_uc, va)
                                          : mk_ld(pa, m, is_uc, va);
            if (rng.u32() % 10 == 0) s.tlb_wait = static_cast<uint8_t>(1 + (rng.u32() % 4));
            if (rng.u32() % 14 == 0) { s.page_fault = 1; s.tlb_hit_on_pf = rng.u32() & 1U; }
            else if (rng.u32() % 16 == 0) {
                uint8_t r = (rng.u32() & 1U) ? 2 : 3;
                if (is_uc && s.write_en) s.wr_fault_resp = r;
                else { s.rd_fault_resp = r; s.rd_fault_beat = is_uc ? 0 : static_cast<int>(rng.u32() % 2); }
            }
            q.push(s);
        }
    }
};

class L1D_MonitorChecker {
public:
    Axi4SparseMemory     gold_mem;
    Axi4StabilityMonitor axi_mon;
    dv::CoverageCollector cov;
    dv::CycleTraceLogger  trace;

    bool     in_tx = false, resolved = false, res_pf = false, res_tlb_hit = false;
    bool     saw_ar = false, saw_aw = false, saw_r_err = false, saw_b_err = false, vb_busy = false;
    bool     tx_we = false, tx_uc = false, vb_busy_at_launch = false;
    uint32_t tx_va = 0, tx_ppn = 0, vb_addr = 0;
    uint8_t  tx_strb = 0;
    uint64_t tx_wdata = 0, seq_id = 0;
    int      tlb_wait_c = 0, miss_pulses = 0;
    int      total = 0, pass = 0, fail = 0;

    L1D_MonitorChecker(const std::string& trace_path, uint32_t seed)
        : gold_mem(Axi4SparseMemory::hash_default_byte) {
        for (const char* b : {
            "cpu/load_hit","cpu/load_miss","cpu/store_hit","cpu/store_miss",
            "uc/read_ok","uc/write_ok","uc/read_fault","uc/write_fault","uc/wait_vb_drain",
            "vb/dirty_evict","vb/hit_during_drain","vb/full_stall","vb/addr_conflict",
            "axi/ar_burst","axi/aw_burst","axi/overlap_cycle",
            "fault/refill_load","fault/refill_store",
            "vipt/non_identity_hit","vipt/non_identity_miss","vipt/uc_translated",
            "tlb/miss_stall","tlb/page_fault_imm","tlb/page_fault_perm","tlb/page_fault_delayed"
        }) cov.define(b, 1);
        trace.open(trace_path, "L1D_Cache_64", seed,
                   "   Cycle    |   SeqID    | Event",
                   "------------+------------+------------------------------------------------", 78, 10);
    }

    void fail_msg(uint64_t cyc, const std::string& m) {
        fail++;
        std::cerr << "[FAIL] cyc=" << cyc << " seq=" << seq_id << ": " << m << "\n";
        trace.log_row(cyc, false, "", dv::fmt_seq_id(seq_id, false) + " |", "FAIL: " + m);
    }

    void sample_before_posedge(const VL1D_Cache_64_dv* d, uint64_t cyc) {
        if (d->reset) { in_tx = false; vb_busy = false; axi_mon.reset(); return; }
        std::string e1 = axi_mon.check_ar(d->m_axi_arvalid, d->m_axi_arready, d->m_axi_araddr, d->m_axi_arlen, d->m_axi_arsize, d->m_axi_arburst);
        std::string e2 = axi_mon.check_aw(d->m_axi_awvalid, d->m_axi_awready, d->m_axi_awaddr);
        std::string e3 = axi_mon.check_w(d->m_axi_wvalid, d->m_axi_wready, d->m_axi_wdata, d->m_axi_wstrb, d->m_axi_wlast);
        if (!e1.empty()) fail_msg(cyc, e1);
        if (!e2.empty()) fail_msg(cyc, e2);
        if (!e3.empty()) fail_msg(cyc, e3);

        if ((d->m_axi_arvalid || d->m_axi_rvalid) && (d->m_axi_awvalid || d->m_axi_wvalid || d->m_axi_bvalid))
            cov.hit("axi/overlap_cycle");
        if (d->m_axi_arvalid && d->m_axi_arready) { saw_ar = true; cov.hit("axi/ar_burst"); }
        if (d->m_axi_awvalid && d->m_axi_awready) {
            saw_aw = true; cov.hit("axi/aw_burst");
            if (d->m_axi_awlen == 1) { vb_busy = true; vb_addr = d->m_axi_awaddr; cov.hit("vb/dirty_evict"); }
        }
        if (d->m_axi_rvalid && d->m_axi_rready && d->m_axi_rresp != 0) saw_r_err = true;
        if (d->m_axi_bvalid && d->m_axi_bready) {
            if (d->m_axi_bresp != 0) saw_b_err = true;
            if (vb_busy && (!in_tx || !tx_uc)) vb_busy = false;
        }

        if (!d->cpu_req_valid) { in_tx = false; return; }
        if (!in_tx) {
            in_tx = true; seq_id++; resolved = false; res_pf = false; res_tlb_hit = false;
            saw_ar = false; saw_aw = false; saw_r_err = false; saw_b_err = false;
            tx_va = d->cpu_req_addr; tx_ppn = d->cpu_pa_ppn; tx_we = d->cpu_write_en;
            tx_uc = d->cpu_uncacheable; tx_strb = d->cpu_write_strb; tx_wdata = d->cpu_write_data;
            vb_busy_at_launch = vb_busy; tlb_wait_c = 0; miss_pulses = 0;
        }
        if (!resolved) {
            if (d->cpu_page_fault || d->cpu_tlb_hit) {
                resolved = true; res_pf = (d->cpu_page_fault != 0);
                res_tlb_hit = (d->cpu_tlb_hit != 0); tx_ppn = d->cpu_pa_ppn;
                uint32_t pa = ((tx_ppn & 0xFFFFFU) << 12) | (tx_va & 0xFFFU);
                if (vb_busy && !tx_uc && ((pa & ~0xFU) == (vb_addr & ~0xFU))) cov.hit("vb/addr_conflict");
            } else {
                tlb_wait_c++;
                if (!d->dcache_stall) fail_msg(cyc, "dcache_stall=0 during TLB miss");
                return;
            }
        }
        if (d->perf_miss_pulse) miss_pulses++;
        if (d->dcache_stall) return;

        // Transaction completed
        total++;
        if (tlb_wait_c > 0) cov.hit("tlb/miss_stall");
        uint32_t pa = ((tx_ppn & 0xFFFFFU) << 12) | (tx_va & 0xFFFU);
        bool non_id = (((tx_va >> 12) & 0xFFFFFU) != (tx_ppn & 0xFFFFFU));
        bool ok = true;

        if (res_pf) {
            if (tlb_wait_c > 0) cov.hit("tlb/page_fault_delayed");
            else if (res_tlb_hit) cov.hit("tlb/page_fault_perm");
            else cov.hit("tlb/page_fault_imm");
            if (d->cpu_bus_fault || d->cpu_read_data != 0 || miss_pulses != 0) {
                fail_msg(cyc, "Page fault leaked bus_fault/rdata/miss_pulse"); ok = false;
            }
        } else if (tx_uc) {
            if (vb_busy_at_launch) cov.hit("uc/wait_vb_drain");
            if (non_id) cov.hit("vipt/uc_translated");
            bool exp_err = tx_we ? saw_b_err : saw_r_err;
            if ((d->cpu_bus_fault != 0) != exp_err) { fail_msg(cyc, "UC bus_fault mismatch"); ok = false; }
            if (tx_we) {
                cov.hit(exp_err ? "uc/write_fault" : "uc/write_ok");
                if (!exp_err) gold_mem.write_u64(pa, tx_strb, tx_wdata);
            } else {
                cov.hit(exp_err ? "uc/read_fault" : "uc/read_ok");
                uint64_t exp_d = exp_err ? 0ULL : gold_mem.read_u64(pa);
                if (d->cpu_read_data != exp_d) {
                    fail_msg(cyc, "UC rdata mismatch exp=" + dv::fmt_hex64(exp_d) + " got=" + dv::fmt_hex64(d->cpu_read_data));
                    ok = false;
                }
            }
        } else {
            bool is_miss = (miss_pulses > 0);
            if (non_id) cov.hit(is_miss ? "vipt/non_identity_miss" : "vipt/non_identity_hit");
            if (!is_miss && vb_busy) cov.hit("vb/hit_during_drain");
            if (is_miss && vb_busy_at_launch && saw_aw) cov.hit("vb/full_stall");
            if (saw_r_err) {
                cov.hit(tx_we ? "fault/refill_store" : "fault/refill_load");
                if (!d->cpu_bus_fault || d->cpu_read_data != 0) { fail_msg(cyc, "Refill fault mismatch"); ok = false; }
            } else {
                if (d->cpu_bus_fault) { fail_msg(cyc, "Spurious cpu_bus_fault"); ok = false; }
                if (tx_we) {
                    cov.hit(is_miss ? "cpu/store_miss" : "cpu/store_hit");
                    gold_mem.write_u64(pa, tx_strb, tx_wdata);
                } else {
                    cov.hit(is_miss ? "cpu/load_miss" : "cpu/load_hit");
                    uint64_t exp_d = gold_mem.read_u64(pa);
                    if (d->cpu_read_data != exp_d) {
                        fail_msg(cyc, "Load mismatch PA=" + dv::fmt_hex32(pa) +
                                 " exp=" + dv::fmt_hex64(exp_d) + " got=" + dv::fmt_hex64(d->cpu_read_data));
                        ok = false;
                    }
                }
            }
        }
        if (ok) {
            pass++;
            trace.log_row(cyc, false, "", dv::fmt_seq_id(seq_id, false) + " |",
                          (tx_we ? "ST " : "LD ") + dv::fmt_hex32(pa) + " PASS");
        }
        in_tx = false;
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "verif/Memory/L1D_Cache_64/L1D_Cache_64.trace");
    dv::SimContext<VL1D_Cache_64_dv> sim(opt.vcd_trace, "L1D_Cache_64_waveform.vcd");
    L1D_Generator gen; gen.generate(opt.seed, opt.len);
    Axi4Slave64 axi(opt.seed, Axi4SparseMemory::hash_default_byte);
    L1D_MonitorChecker mc(opt.trace_file_path, opt.seed);

    auto tick = [&](bool in_rst, AxiMode mode) {
        if (in_rst) axi.drive_reset_outputs(sim.dut.get());
        else        axi.drive_outputs(sim.dut.get(), mode);
        sim.dut->eval();
        mc.sample_before_posedge(sim.dut.get(), sim.cycle);
        if (!in_rst) axi.step_before_posedge(sim.dut.get(), mode);
        sim.tick();
    };

    sim.dut->reset = 1; sim.dut->cpu_req_valid = 0; sim.dut->cpu_tlb_hit = 1; sim.dut->cpu_page_fault = 0;
    for (int i = 0; i < 3; ++i) tick(true, AXI_FAST);
    sim.dut->reset = 0;

    while (!gen.q.empty()) {
        L1D_Stim st = gen.q.front(); gen.q.pop();
        axi.clear_faults();
        axi.fixed_aw_wait = st.fixed_aw_wait;
        if (st.rd_fault_resp) axi.inject_rd_fault(st.rd_fault_resp, st.rd_fault_beat, 0, 0, true);
        if (st.wr_fault_resp) axi.inject_wr_fault(st.wr_fault_resp, 0, 0, true);

        int tlb_rem = st.tlb_wait, guard = 0;
        bool was_stalled = false;
        do {
            sim.dut->cpu_req_valid   = 1;
            sim.dut->cpu_req_addr    = st.va;
            sim.dut->cpu_uncacheable = st.uc;
            sim.dut->cpu_write_en    = st.write_en;
            sim.dut->cpu_write_strb  = st.strb;
            sim.dut->cpu_write_data  = st.wdata;
            if (tlb_rem > 0) {
                sim.dut->cpu_tlb_hit = 0; sim.dut->cpu_page_fault = 0;
                sim.dut->cpu_pa_ppn  = (0xDEAD0U ^ (tlb_rem & 0xFU)) & 0xFFFFFU;
                tlb_rem--;
            } else if (st.page_fault) {
                sim.dut->cpu_tlb_hit = st.tlb_hit_on_pf; sim.dut->cpu_page_fault = 1;
                sim.dut->cpu_pa_ppn  = st.pa_ppn;
            } else {
                sim.dut->cpu_tlb_hit = 1; sim.dut->cpu_page_fault = 0;
                sim.dut->cpu_pa_ppn  = st.pa_ppn;
            }
            sim.dut->eval();
            was_stalled = (sim.dut->dcache_stall != 0);
            tick(false, st.axi_mode);
            if (++guard > 300) { mc.fail_msg(sim.cycle, "Watchdog timeout"); break; }
        } while (was_stalled);
    }

    // Drain any in-flight Victim Buffer writeback
    sim.dut->cpu_req_valid = 0;
    for (int i = 0; i < 60 && axi.busy(); ++i) tick(false, AXI_FAST);

    mc.trace.log_footer(opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    mc.cov.write_json(opt.cov_out_path, "L1D_Cache_64", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    dv::print_dv_summary("L1D_Cache_64", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail, opt.trace_file_path);
    return (mc.fail == 0 && mc.total > 0) ? 0 : 1;
}
