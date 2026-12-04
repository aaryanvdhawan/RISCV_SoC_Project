// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1D_Cache_64 (Memory)
// Location: verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Memory/L1D_Cache_64.json
// ============================================================================

#include "VL1D_Cache_64_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

using namespace dv::axi4;

struct L1D_InTx {
    uint64_t    seq_id = 0, start_cycle = 0;
    uint8_t     req_valid = 0, write_en = 0, write_strb = 0;
    uint32_t    addr = 0;
    uint64_t    write_data = 0;
    AxiMode     axi_mode = AXI_FAST;
    std::string tag;
};

struct L1D_OutTx {
    uint64_t seq_id = 0, complete_cycle = 0, latency_cycles = 0;
    uint64_t read_data = 0;
    uint8_t  stall = 0;
    bool     saw_axi_ar = false, saw_ar_wait = false, saw_r_wait = false;
    bool     saw_vb_started = false, vb_busy_at_launch = false, completed_during_vb = false;
};

// ============================================================================
// 1. GENERATOR: Directed, Victim Buffer, Coherency Hazards & Weighted Random
// ============================================================================
class L1D_Cache_64_Generator {
public:
    std::queue<L1D_InTx> q;

    void push_load(uint32_t addr, const std::string& tag = "LOAD", AxiMode m = AXI_FAST) {
        q.push({0, 0, 1, 0, 0, addr, 0, m, tag});
    }
    void push_store(uint32_t addr, uint8_t strb, uint64_t data, const std::string& tag = "STORE", AxiMode m = AXI_FAST) {
        q.push({0, 0, 1, 1, strb, addr, data, m, tag});
    }
    void push_idle(AxiMode m = AXI_FAST) { q.push({0, 0, 0, 0, 0, 0, 0, m, "Idle"}); }

    void generate_all(uint32_t seed, uint64_t len_override = 0) {
        // A. Cold read miss + warm/B2B hits
        push_load(0x80000000U); push_load(0x80000000U); push_load(0x80000008U); push_load(0x80000000U);

        // B. SB/SH/SW/SD/zero-strb store hits + turnaround readbacks
        push_store(0x80000000U, 0xFFU, 0x1122334455667788ULL); push_load(0x80000000U);
        push_store(0x80000000U, 0x01U, 0x00000000000000AAULL);
        push_store(0x80000000U, 0x80U, 0xBB00000000000000ULL); push_load(0x80000000U);
        push_store(0x80000000U, 0x0CU, 0x00000000DEAD0000ULL);
        push_store(0x80000000U, 0xF0U, 0xCAFEBABE00000000ULL);
        push_store(0x80000000U, 0x00U, 0xFFFFFFFFFFFFFFFFULL); push_load(0x80000000U);
        push_store(0x80000008U, 0x0FU, 0x0000000012345678ULL); push_load(0x80000008U);
        push_idle();

        // C. Cold write miss (write-allocate + partial strobe)
        push_store(0x80000100U, 0x0FU, 0xAAAAAAAA55AA55AAULL);
        push_load(0x80000100U); push_load(0x80000108U);

        // D. 4-Way PLRU fill, overlapped dirty eviction & verify (Set 5)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x80000050U + w * 0x400U;
            push_store(a,     0xFFU, 0xA000000000001111ULL | (uint64_t(w) << 32));
            push_store(a + 8, 0xFFU, 0xB000000000002222ULL | (uint64_t(w) << 32));
        }
        push_store(0x80000050U + 4 * 0x400U, 0xFFU, 0xC000000400009999ULL);
        push_load(0x80000050U + 5 * 0x400U);
        for (uint32_t t = 0; t < 6; ++t) {
            push_load(0x80000050U + t * 0x400U);
            push_load(0x80000050U + t * 0x400U + 8);
        }

        // E. Decoupled background victim drain + concurrent CPU hits (Set 6)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x80000060U + w * 0x400U;
            push_store(a,     0xFFU, 0x5600000000000001ULL | (uint64_t(w) << 16));
            push_store(a + 8, 0xFFU, 0x5600000000000002ULL | (uint64_t(w) << 16));
        }
        push_load(0x80000060U + 4 * 0x400U, "SlowVB", AXI_SLOW_WR);
        push_store(0x80000060U + 4 * 0x400U, 0xFFU, 0x1111222233334444ULL, "HitDuringVB", AXI_SLOW_WR);
        push_load(0x80000060U + 4 * 0x400U, "HitDuringVB", AXI_SLOW_WR);
        push_store(0x80000060U + 4 * 0x400U + 8, 0xF0U, 0xFEEDFACE00000000ULL, "HitDuringVB", AXI_SLOW_WR);
        push_load(0x80000060U + 4 * 0x400U + 8, "HitDuringVB", AXI_SLOW_WR);
        push_load(0x80000000U, "HitDuringVB Set0", AXI_SLOW_WR);
        for (uint32_t t = 0; t < 5; ++t) {
            push_load(0x80000060U + t * 0x400U); push_load(0x80000060U + t * 0x400U + 8);
        }

        // F. Victim buffer full stall (3 back-to-back dirty misses with AXI_SLOW_WR, Set 7)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x80000070U + w * 0x400U;
            push_store(a,     0xFFU, 0x570000000000AAA0ULL | (uint64_t(w) << 16));
            push_store(a + 8, 0xFFU, 0x570000000000BBB0ULL | (uint64_t(w) << 16));
        }
        push_store(0x80000070U + 4 * 0x400U, 0xFFU, 0x570400000000CAFEULL, "VBFull1", AXI_SLOW_WR);
        push_load(0x80000070U + 5 * 0x400U, "VBFull2", AXI_SLOW_WR);
        push_store(0x80000070U + 6 * 0x400U, 0xFFU, 0x570600000000BABEULL, "VBFull3", AXI_SLOW_WR);
        for (uint32_t t = 0; t < 7; ++t) {
            push_load(0x80000070U + t * 0x400U); push_load(0x80000070U + t * 0x400U + 8);
        }

        // G. Same-address victim buffer coherency guard (`vb_addr_conflict` on Load & Store)
        for (uint32_t base : {0x80000080U, 0x80000090U}) {
            push_store(base,     0xFFU, 0xD1A1C0DE00008001ULL);
            push_store(base + 8, 0xFFU, 0xD1A2C0DE00008002ULL);
            push_load(base + 1 * 0x400U); push_load(base + 2 * 0x400U); push_load(base + 3 * 0x400U);
            push_load(base + 4 * 0x400U, "EvictTag0Slow", AXI_SLOW_WR);
            if (base == 0x80000080U) push_load(base, "VBConflictLoad", AXI_SLOW_WR);
            else                     push_store(base, 0x0FU, 0xFFFFFFFFDEADBEEFULL, "VBConflictStore", AXI_SLOW_WR);
            push_load(base); push_load(base + 8);
        }

        // H. Max set index boundary (Set 63 = 0x3F0)
        push_store(0x800003F0U, 0xFFU, 0xFEEDC0DE12345678ULL);
        push_store(0x800003F8U, 0xFFU, 0x87654321CAFEBABEULL);
        push_load(0x800003F0U); push_load(0x800003F8U);

        // I. Seeded random-length weighted stress bank (FAST + SLOW_WR + RAND_BP)
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(140, 280, len_override);
        static constexpr uint32_t RSETS[4]  = {10, 20, 30, 40};
        static constexpr uint8_t  STRBS[8]  = {0x01U, 0x02U, 0x03U, 0x0CU, 0x0FU, 0xF0U, 0xFFU, 0x5AU};
        for (uint64_t i = 0; i < rand_len; ++i) {
            uint32_t addr = 0x80000000U + (rng.range_u32(0, 5) * 0x400U) +
                            (RSETS[rng.range_u32(0, 3)] * 16U) + (rng.range_u32(0, 1) * 8U);
            AxiMode mode = (i < 40) ? AXI_FAST : ((i < 80) ? AXI_SLOW_WR : AXI_RAND_BP);
            if (rng.chance(50)) push_store(addr, STRBS[rng.range_u32(0, 7)], rng.u64(), "RandST", mode);
            else                push_load(addr, "RandLD", mode);
            if (i % 23 == 0) push_idle(mode);
        }
    }

    bool has_next() const { return !q.empty(); }
    L1D_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD (Byte-Accurate Golden Mem + AXI4 + VB Coherency)
// ============================================================================
class L1D_Cache_64_Checker {
public:
    Axi4SparseMemory             golden_mem{Axi4SparseMemory::hash_default_byte};
    Axi4StabilityMonitor         axi_stab;
    std::map<uint64_t, L1D_InTx> active_tx;
    dv::CoverageCollector        cov;

    int total_checked = 0, load_checked = 0, store_checked = 0, load_hits = 0, store_hits = 0;
    int pass_count = 0, fail_count = 0, axi_ar = 0, axi_aw = 0, axi_b = 0;
    int axi_overlap = 0, hits_during_vb = 0, vb_full_stalls = 0, vb_conflicts = 0;

    L1D_Cache_64_Checker() {
        for (const char* b : {"cpu/load_hit", "cpu/load_miss", "cpu/store_hit", "cpu/store_miss",
                              "vb/dirty_evict", "vb/hit_during_drain", "vb/full_stall", "vb/addr_conflict",
                              "axi/ar_burst", "axi/aw_burst", "axi/overlap_cycle"})
            cov.define(b, 2);
    }

    int      axi_w_beat = 0;
    bool     vb_in_flight = false, vb_aw_done = false;
    uint32_t vb_addr = 0, conflict_addr = 0;
    uint64_t conflict_seq = 0;

    void write_input(const L1D_InTx& tx) { active_tx[tx.seq_id] = tx; }
    void on_reset() { active_tx.clear(); }

    bool check_cycle_invariants(const VL1D_Cache_64_dv* d, const L1D_InTx& in_s, uint64_t cyc) {
        if (d->reset) {
            axi_stab.reset();
            axi_w_beat = 0; vb_in_flight = vb_aw_done = false; vb_addr = 0; conflict_seq = 0;
            return false;
        }
        bool vb_started = false;

        // 1. AXI4 AW / AR / W stability via shared Axi4StabilityMonitor
        auto e_aw = axi_stab.check_aw(d->m_axi_awvalid, d->m_axi_awready, d->m_axi_awaddr);
        auto e_ar = axi_stab.check_ar(d->m_axi_arvalid, d->m_axi_arready, d->m_axi_araddr,
                                      d->m_axi_arlen, d->m_axi_arsize, d->m_axi_arburst);
        auto e_w  = axi_stab.check_w(d->m_axi_wvalid, d->m_axi_wready, d->m_axi_wdata, d->m_axi_wstrb, d->m_axi_wlast);
        for (const auto& e : {e_aw, e_ar, e_w}) {
            if (!e.empty()) { fail_count++; std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cyc << ": " << e << "\n"; }
        }

        // 2. Victim buffer AW lifecycle & burst params
        if (d->m_axi_awvalid) {
            if ((d->m_axi_awaddr & 0xFU) || d->m_axi_awlen != 1 || d->m_axi_awsize != 3 || d->m_axi_awburst != 1) {
                fail_count++; std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cyc << ": Bad AW params\n";
            }
            if (vb_aw_done) { fail_count++; std::cerr << "[VB-FAIL] Cycle " << cyc << ": AW before prev B\n"; }
            if (!vb_in_flight) { vb_in_flight = true; vb_addr = d->m_axi_awaddr; vb_started = true; }
        }
        // 3. CPU read data zero outside READ_RESP & demand refill stall invariant
        if ((d->dcache_stall || !d->cpu_req_valid || d->cpu_write_en) && d->cpu_read_data != 0) {
            fail_count++; std::cerr << "[CPU-FAIL] Cycle " << cyc << ": cpu_read_data non-zero outside READ_RESP\n";
        }
        if ((d->m_axi_arvalid || d->m_axi_rready) && !d->dcache_stall) {
            fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": dcache_stall=0 during AR/R\n";
        }
        // 4. AR params & vb_addr_conflict coherency guard
        if (d->m_axi_arvalid) {
            if ((d->m_axi_araddr & 0xFU) || d->m_axi_arlen != 1 || d->m_axi_arsize != 3 || d->m_axi_arburst != 1) {
                fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": Bad AR params\n";
            }
            if (vb_in_flight && d->m_axi_araddr == vb_addr) {
                fail_count++; std::cerr << "[COHERENCY-FAIL] Cycle " << cyc << ": AR while VB draining same line!\n";
            }
        }
        if (vb_in_flight && in_s.req_valid && d->dcache_stall && ((in_s.addr & ~0xFU) == vb_addr) &&
            !d->m_axi_arvalid && !d->m_axi_rready) {
            conflict_seq = in_s.seq_id; conflict_addr = vb_addr;
        }
        if (!vb_in_flight && d->m_axi_arvalid && d->m_axi_arready &&
            conflict_seq != 0 && in_s.seq_id == conflict_seq && d->m_axi_araddr == conflict_addr) {
            vb_conflicts++; cov.hit("vb/addr_conflict"); conflict_seq = 0;
        }
        // 5. W params & overlap tracking
        if (d->m_axi_wvalid && (d->m_axi_wstrb != 0xFFU || d->m_axi_wlast != (axi_w_beat == 1 ? 1 : 0))) {
            fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": Bad W strb/last\n";
        }
        if ((d->m_axi_awvalid || d->m_axi_wvalid || d->m_axi_bready) && (d->m_axi_arvalid || d->m_axi_rready)) {
            axi_overlap++; cov.hit("axi/overlap_cycle");
        }

        // Advance pin-level AXI state
        if (d->m_axi_awvalid && d->m_axi_awready) { axi_w_beat = 0; vb_aw_done = true; axi_aw++; cov.hit("axi/aw_burst"); }
        if (d->m_axi_arvalid && d->m_axi_arready) { axi_ar++; cov.hit("axi/ar_burst"); }
        if (d->m_axi_wvalid && d->m_axi_wready)   axi_w_beat = (axi_w_beat == 1) ? 0 : 1;
        if (d->m_axi_bvalid && d->m_axi_bready)   { vb_in_flight = vb_aw_done = false; vb_addr = 0; axi_b++; }
        return vb_started;
    }

    std::string write_output(const L1D_OutTx& out) {
        auto it = active_tx.find(out.seq_id);
        if (it == active_tx.end()) { fail_count++; return "FAIL [Unknown SeqID]"; }
        const auto in_tx = it->second;
        active_tx.erase(it);
        total_checked++;

        bool is_hit   = !out.saw_axi_ar;
        bool is_dirty = out.saw_axi_ar && out.saw_vb_started;
        bool zero_rd  = !out.saw_ar_wait && !out.saw_r_wait;
        if (is_dirty) cov.hit("vb/dirty_evict");
        if (is_hit && out.completed_during_vb) { hits_during_vb++; cov.hit("vb/hit_during_drain"); }
        if (is_dirty && out.vb_busy_at_launch) { vb_full_stalls++; cov.hit("vb/full_stall"); }
        cov.hit(in_tx.write_en ? (is_hit ? "cpu/store_hit" : "cpu/store_miss")
                               : (is_hit ? "cpu/load_hit"  : "cpu/load_miss"));

        bool lat_ok = true;
        uint64_t exp_lat = 0;
        if (is_hit) { exp_lat = 2; lat_ok = (out.latency_cycles == 2); }
        else if (!out.vb_busy_at_launch && zero_rd) {
            exp_lat = is_dirty ? 11 : 8;
            lat_ok = (out.latency_cycles == exp_lat);
        }

        if (in_tx.write_en) {
            store_checked++; if (is_hit) store_hits++;
            golden_mem.write_u64(in_tx.addr, in_tx.write_strb, in_tx.write_data);
            if (lat_ok) { pass_count++; return "STORE (" + std::to_string(out.latency_cycles) + "c) -> PASS"; }
            fail_count++;
            std::string msg = "FAIL [STORE lat exp=" + std::to_string(exp_lat) + " got=" + std::to_string(out.latency_cycles) + "]";
            std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " " << msg << "\n";
            return msg;
        }
        load_checked++; if (is_hit) load_hits++;
        uint64_t exp = golden_mem.read_u64(in_tx.addr);
        if (out.read_data == exp && lat_ok) {
            pass_count++;
            return "LOAD (" + std::to_string(out.latency_cycles) + "c) -> PASS";
        }
        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [LOAD exp=" << dv::fmt_hex64(exp) << " got=" << dv::fmt_hex64(out.read_data)
            << " lat=" << out.latency_cycles << "c]";
        std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " " << oss.str() << "\n";
        return oss.str();
    }
};

// ============================================================================
// 3. DRIVER (CPU + Shared Axi4Slave64) & PASSIVE MONITOR
// ============================================================================
class L1D_Cache_64_Driver {
public:
    VL1D_Cache_64_dv* dut;
    Axi4Slave64       axi;
    bool              tx_in_flight = false;
    L1D_InTx          cur_tx{};

    L1D_Cache_64_Driver(VL1D_Cache_64_dv* d, uint32_t seed) : dut(d), axi(seed) {}

    void drive_reset() {
        dut->reset = 1;
        dut->cpu_req_addr = 0; dut->cpu_req_valid = 0; dut->cpu_write_en = 0;
        dut->cpu_write_strb = 0; dut->cpu_write_data = 0;
        axi.drive_reset_outputs(dut);
        tx_in_flight = false; cur_tx = {};
    }

    void drive_cycle(L1D_Cache_64_Generator& gen, uint64_t cyc) {
        dut->reset = 0;
        if (!tx_in_flight) {
            if (!gen.has_next()) { cur_tx = {}; cur_tx.axi_mode = AXI_FAST; }
            else {
                cur_tx = gen.next(); cur_tx.start_cycle = cyc;
                tx_in_flight = (cur_tx.req_valid != 0);
            }
        }
        dut->cpu_req_addr   = cur_tx.addr;
        dut->cpu_req_valid  = cur_tx.req_valid;
        dut->cpu_write_en   = cur_tx.write_en;
        dut->cpu_write_strb = cur_tx.write_strb;
        dut->cpu_write_data = cur_tx.write_data;
        axi.drive_outputs(dut, cur_tx.axi_mode);
    }

    void update_before_posedge() {
        if (dut->reset) return;
        axi.step_before_posedge(dut, cur_tx.axi_mode);
        if (tx_in_flight && dut->cpu_req_valid && !dut->dcache_stall) tx_in_flight = false;
    }
};

struct L1D_PinAdapter {
    static bool is_reset(const VL1D_Cache_64_dv* d)      { return d->reset != 0; }
    static bool is_req_active(const VL1D_Cache_64_dv* d) { return d->cpu_req_valid != 0; }
    static bool is_complete(const VL1D_Cache_64_dv* d)   { return d->cpu_req_valid != 0 && !d->dcache_stall; }

    static L1D_InTx sample_in(const VL1D_Cache_64_dv* d) {
        return {0, 0, d->cpu_req_valid, d->cpu_write_en, d->cpu_write_strb, d->cpu_req_addr, d->cpu_write_data, AXI_FAST, ""};
    }

    static L1D_OutTx sample_out(const VL1D_Cache_64_dv* d) {
        L1D_OutTx o; o.read_data = d->cpu_read_data; o.stall = d->dcache_stall; return o;
    }

    static bool inputs_equal(const L1D_InTx& a, const L1D_InTx& b) {
        return a.req_valid == b.req_valid && a.write_en == b.write_en && a.addr == b.addr &&
               a.write_strb == b.write_strb && a.write_data == b.write_data;
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L1D_Cache_64.trace");
    dv::SimContext<VL1D_Cache_64_dv> sim(opt.vcd_trace, "L1D_Cache_64_waveform.vcd");

    L1D_Cache_64_Generator gen;
    gen.generate_all(opt.seed, opt.len);
    L1D_Cache_64_Driver    drv(sim.dut.get(), opt.seed);
    dv::GenericHandshakeMonitor<VL1D_Cache_64_dv, L1D_InTx, L1D_OutTx, L1D_PinAdapter> in_mon(sim.dut.get());
    L1D_Cache_64_Checker   chk;
    dv::CycleTraceLogger   log;

    const std::string hdr = "   Cycle    |  SeqID   |  Op   |  CPU Addr  | Strb |     CPU WData      ||     CPU RData      | Event & Verdict";
    const std::string sep = "------------+----------+-------+------------+------+--------------------++--------------------+-------------------------";
    if (!log.open(opt.trace_file_path, "L1D_Cache_64", opt.seed, hdr, sep, 128)) return 1;

    // Per-transaction AXI/VB flags tracked passively
    bool tx_ar = false, tx_ar_w = false, tx_r_w = false, tx_vb_st = false, tx_vb_launch = false;

    auto step = [&](bool is_rst) {
        sim.eval();
        auto in_s = in_mon.sample_input(sim.cycle, chk);
        if (is_rst) {
            tx_ar = tx_ar_w = tx_r_w = tx_vb_st = tx_vb_launch = false;
        } else if (in_mon.new_launch_this_cycle) {
            tx_ar = tx_ar_w = tx_r_w = tx_vb_st = false;
            tx_vb_launch = chk.vb_in_flight;
        }
        bool vb_now = chk.check_cycle_invariants(sim.dut.get(), in_s, sim.cycle);
        if (!is_rst && in_s.req_valid) {
            if (sim.dut->m_axi_arvalid) { tx_ar = true; if (!sim.dut->m_axi_arready) tx_ar_w = true; }
            if (sim.dut->m_axi_rready && !sim.dut->m_axi_rvalid) tx_r_w = true;
            if (vb_now) tx_vb_st = true;
        }

        std::string v;
        L1D_OutTx out_s = L1D_PinAdapter::sample_out(sim.dut.get());
        out_s.seq_id = in_s.seq_id; out_s.complete_cycle = sim.cycle;
        out_s.latency_cycles = (in_s.seq_id > 0) ? (sim.cycle - in_s.start_cycle + 1) : 0;
        out_s.saw_axi_ar = tx_ar; out_s.saw_ar_wait = tx_ar_w; out_s.saw_r_wait = tx_r_w;
        out_s.saw_vb_started = tx_vb_st; out_s.vb_busy_at_launch = tx_vb_launch;
        out_s.completed_during_vb = chk.vb_in_flight;
        if (!is_rst && in_mon.in_flight && L1D_PinAdapter::is_complete(sim.dut.get())) {
            v = chk.write_output(out_s);
        }

        if (log.is_open()) {
            bool active = (!is_rst && in_s.req_valid);
            const std::string dash18 = "        -         ";
            std::ostringstream cols;
            cols << dv::fmt_seq_id(in_s.seq_id, is_rst)
                 << "| " << (active ? (in_s.write_en ? "STORE" : "LOAD ") : "IDLE ")
                 << " | " << (active ? dv::fmt_hex32(in_s.addr) : "    -     ")
                 << " | " << ((active && in_s.write_en) ? dv::fmt_hex8(in_s.write_strb) : " -  ")
                 << " | " << ((active && in_s.write_en) ? dv::fmt_hex64(in_s.write_data) : dash18)
                 << " || " << ((active && !in_s.write_en && !out_s.stall) ? dv::fmt_hex64(out_s.read_data) : dash18)
                 << " |";
            bool is_fail = dv::CycleTraceLogger::is_fail_verdict(v);
            if (is_rst && !is_fail) log.log_row(sim.cycle, true, "RESET", cols.str(), "DUT Reset");
            else if (!active && !is_fail) log.log_row(sim.cycle, true, "IDLE", cols.str(), "Idle");
            else if (active && out_s.stall && !in_mon.new_launch_this_cycle && !is_fail)
                log.log_row(sim.cycle, true, "STALL#" + std::to_string(in_s.seq_id), cols.str(), "STALLED");
            else {
                std::string ev = !v.empty() ? v : "LAUNCH";
                log.log_row(sim.cycle, false, "", cols.str(), ev);
            }
        }

        in_mon.on_cycle_end();
        drv.update_before_posedge();
        sim.tick();
    };

    for (int r = 0; r < 3; ++r) { drv.drive_reset(); step(true); }

    constexpr uint64_t MAX_CYCLES = 50000;
    while ((gen.has_next() || drv.tx_in_flight || drv.axi.busy() || chk.vb_in_flight) && sim.cycle < MAX_CYCLES) {
        drv.drive_cycle(gen, sim.cycle);
        step(false);
    }

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "L1D_Cache_64", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("L1D_Cache_64", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                         "verif/Memory/L1D_Cache_64/L1D_Cache_64.trace", {
                             {"Loads / Stores",   std::to_string(chk.load_checked) + " / " + std::to_string(chk.store_checked)},
                             {"AXI AR / AW / B",  std::to_string(chk.axi_ar) + " / " + std::to_string(chk.axi_aw) + " / " + std::to_string(chk.axi_b)},
                             {"Hits During VB",   std::to_string(chk.hits_during_vb)},
                             {"VB Full / Confl",  std::to_string(chk.vb_full_stalls) + " / " + std::to_string(chk.vb_conflicts)},
                         });
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
