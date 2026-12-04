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
    uint8_t                req_valid                = 0;
    uint32_t               pc                       = 0;
    uint8_t                inv_all                  = 0;
    bool                   inv_on_allocate          = false;
    bool                   do_reset                 = false;
    Axi4WaitProfile        bp{};
    std::array<uint8_t, 4> rresp                    = {0, 0, 0, 0};
    bool                   rresp_noise_when_invalid = false;
    dv::NegPolicy          neg_policy               = dv::NegPolicy::NORMAL;
    std::string            tag;
};

struct L1I_InTx {
    uint64_t seq_id        = 0;
    uint64_t start_cycle   = 0;
    uint8_t  req_valid     = 0;
    uint8_t  cache_inv_all = 0;
    uint32_t cpu_pc        = 0;
    uint32_t cpu_next_pc   = 0;
};

struct L1I_OutTx {
    uint64_t    seq_id                   = 0;
    uint64_t    complete_cycle           = 0;
    uint64_t    latency_cycles           = 0;
    uint32_t    cpu_instr_out            = 0;
    uint8_t     cpu_stall                = 0;
    uint8_t     cpu_bus_fault            = 0;
    int         perf_miss_pulses         = 0;
    bool        fault_before_complete    = false;
    bool        instr_zero_on_miss_check = true;
    bool        saw_axi_ar               = false;
    uint32_t    axi_araddr               = 0;
    int         axi_ar_count             = 0;
    int         axi_r_beats              = 0;
    bool        saw_axi_rresp_err        = false;
    bool        saw_inv_on_allocate      = false;
    uint64_t    ar_wait_cycles           = 0;
    uint64_t    r_wait_cycles            = 0;
    uint64_t    inv_launch_delay_cycles  = 0;
    std::string protocol_err;
};

// ============================================================================
// 1. GENERATOR: Directed, 2-Way Toggle Eviction, Boundaries, BP, FENCE.I,
//               AXI4 Bus Faults (DOC_ERROR), and Seeded Random Bank
// ============================================================================
class L1I_Cache_Generator {
public:
    std::deque<L1I_Stimulus> q;

    void push_fetch(uint32_t pc, const std::string& tag = "", Axi4WaitProfile bp = {},
                    std::array<uint8_t, 4> rresp = {0, 0, 0, 0}, uint8_t inv_all = 0,
                    bool inv_on_alloc = false, bool rresp_noise = false) {
        bool has_err = (rresp[0] | rresp[1] | rresp[2] | rresp[3]) != 0;
        L1I_Stimulus s{};
        s.req_valid                = 1;
        s.pc                       = pc;
        s.inv_all                  = inv_all;
        s.inv_on_allocate          = inv_on_alloc;
        s.do_reset                 = false;
        s.bp                       = bp;
        s.rresp                    = rresp;
        s.rresp_noise_when_invalid = rresp_noise;
        s.neg_policy               = has_err ? dv::NegPolicy::DOC_ERROR : dv::NegPolicy::NORMAL;
        s.tag                      = tag;
        q.push_back(s);
    }

    void push_idle(uint32_t pc, const std::string& tag = "Idle", uint8_t inv_all = 0) {
        L1I_Stimulus s{};
        s.req_valid = 0;
        s.pc        = pc;
        s.inv_all   = inv_all;
        s.tag       = tag;
        q.push_back(s);
    }

    void push_reset(const std::string& tag = "Mid-sim reset") {
        L1I_Stimulus s{};
        s.do_reset = true;
        s.tag      = tag;
        q.push_back(s);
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
        push_idle(0x40000080U);
        push_idle(0x40000090U);
        push_fetch(0xFFFFFFF0U, "Post-Idle Hit");
        push_fetch(0x00000004U, "Jump Hit");
        push_idle(0x400000A0U);
        push_fetch(0x40000080U, "Uncached Idle Verify Miss");

        // F. Directed AXI4 backpressure (AR & R wait states + non-zero RRESP while RVALID=0)
        push_fetch(0x800000B0U, "BP AR=3", {AXI_FIXED, 3, 0});
        push_fetch(0x800000B4U, "Post-BP Hit");
        push_fetch(0x800000C8U, "BP R=2+RRESP_NOISE", {AXI_FIXED, 0, 2}, {0, 0, 0, 0}, 0, false, true);
        push_fetch(0x800000CCU, "Post-BP Hit");
        push_fetch(0x800000DCU, "BP 4/3", {AXI_FIXED, 4, 3});
        push_fetch(0x800000D0U, "Post-BP Hit");

        // G. Mid-sim reset invalidation
        push_fetch(0x800000D4U, "Pre-Rst Hit");
        push_reset();
        push_fetch(0x800000D4U, "Post-Rst Miss");
        push_fetch(0x800000D8U, "Post-Rst Hit");
        push_fetch(0xFFFFFFF0U, "Post-Rst Set31 Miss");

        // H. Directed cache_inv_all (FENCE.I) scenarios
        // H1: Idle FENCE.I invalidation clears both ways
        push_fetch(0x80000080U, "PhaseH warm W0");
        push_fetch(0x80000280U, "PhaseH warm W1");
        push_fetch(0x80000084U, "PhaseH hit W0");
        push_fetch(0x80000288U, "PhaseH hit W1");
        push_idle(0x80000080U, "PhaseH Idle FENCE.I", 1);
        push_fetch(0x80000084U, "PhaseH Post-Inv Miss W0");
        push_fetch(0x80000288U, "PhaseH Post-Inv Miss W1");

        // H2: cache_inv_all concurrent with a HIT in COMPARE (hits this cycle, next cycle misses)
        push_fetch(0x8000008CU, "PhaseH Hit+Inv", {}, {0, 0, 0, 0}, 1);
        push_fetch(0x8000008CU, "PhaseH Post-HitInv Miss");

        // H3: cache_inv_all concurrent with a MISS in COMPARE (suppresses miss launch for 1c, perf_miss_pulse=0)
        push_fetch(0x80000680U, "PhaseH Miss+Inv", {}, {0, 0, 0, 0}, 1);
        push_fetch(0x80000684U, "PhaseH Post-MissInv Hit");

        // H4: cache_inv_all asserted during ALLOCATE (suppresses allocation, forces re-refill)
        push_fetch(0x80000880U, "PhaseH InvOnAlloc", {}, {0, 0, 0, 0}, 0, true);
        push_fetch(0x80000884U, "PhaseH Post-InvOnAlloc Hit");

        // I. Directed AXI4 Bus Fault (m_axi_rresp != 2'b00 -> cpu_bus_fault) [DOC_ERROR]
        // I1: SLVERR (2'b10) on each beat 0..3
        push_fetch(0x800000E0U, "PhaseI SLVERR b0", {}, {2, 0, 0, 0});
        push_fetch(0x800000E4U, "PhaseI SLVERR b1", {}, {0, 2, 0, 0});
        push_fetch(0x800000E8U, "PhaseI SLVERR b2", {}, {0, 0, 2, 0});
        push_fetch(0x800000ECU, "PhaseI SLVERR b3", {}, {0, 0, 0, 2});

        // I2: DECERR (2'b11) on beat 0, beat 3, all beats; EXOKAY (2'b01) on beat 2
        push_fetch(0x800000F0U, "PhaseI DECERR b0", {}, {3, 0, 0, 0});
        push_fetch(0x800000F4U, "PhaseI DECERR b3", {}, {0, 0, 0, 3});
        push_fetch(0x800000F8U, "PhaseI DECERR all", {}, {3, 3, 3, 3});
        push_fetch(0x800000FCU, "PhaseI EXOKAY b2", {}, {0, 0, 1, 0});

        // I3: Bus fault with AXI4 AR & R backpressure
        push_fetch(0x800002E0U, "PhaseI Fault+BP", {AXI_FIXED, 2, 2}, {0, 2, 0, 0});

        // I4: Victim way invalidation on bus fault (immediate post-fault fetch of victim must MISS)
        const uint32_t s9_0 = 0x80000090U, s9_1 = 0x80000290U, s9_2 = 0x80000490U;
        push_fetch(s9_0, "PhaseI Set9 warm W0");
        push_fetch(s9_1, "PhaseI Set9 warm W1");
        push_fetch(s9_2 + 4U, "PhaseI Set9 Fault", {}, {0, 0, 3, 0});
        push_fetch(s9_0 + 4U, "PhaseI Post-Fault Victim Miss");      // Victim way invalidated (way_valid_q bypass)
        push_fetch(s9_1 + 8U, "PhaseI Post-Fault Other Way 0c Hit"); // Non-victim way still valid
        push_fetch(s9_2 + 4U, "PhaseI Re-fetch Faulted PC OKAY");    // Must MISS (not allocated on fault)
        push_fetch(s9_0 + 8U, "PhaseI Verify re-cached W0");
        push_fetch(s9_1 + 4U, "PhaseI Verify W1 after refill");

        // I5: Non-victim 0-cycle hit right after fault + target_way preservation check (Set 10)
        const uint32_t s10_0 = 0x800000A0U, s10_1 = 0x800002A0U, s10_2 = 0x800004A0U;
        push_fetch(s10_0, "PhaseI Set10 warm W0");
        push_fetch(s10_1, "PhaseI Set10 warm W1");
        push_fetch(s10_2 + 4U, "PhaseI Set10 Fault", {}, {0, 2, 0, 0});
        push_fetch(s10_1 + 8U, "PhaseI Post-Fault Non-Victim 0c Hit"); // Immediate 0c hit on non-victim way
        push_fetch(s10_2 + 4U, "PhaseI Set10 Re-fetch OKAY");          // Allocates into preserved target_way (W0)
        push_fetch(s10_1 + 4U, "PhaseI Set10 Verify W1 Preserved");    // Must still HIT (target_way was unchanged)
        push_fetch(s10_0 + 4U, "PhaseI Set10 Victim Evicted Miss");    // Must MISS (W0 now holds s10_2)

        // J. Seeded random-length weighted constrained-random bank
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(180, 340, len_override);
        static constexpr uint32_t HOT_SETS[4] = {0, 7, 15, 31};
        uint32_t cur_pc = 0x80001000U;
        for (uint64_t i = 0; i < rand_len; ++i) {
            Axi4WaitProfile bp = (i >= 80) ? Axi4WaitProfile{AXI_RAND_BP, 0, 0} : Axi4WaitProfile{AXI_FAST, 0, 0};
            uint32_t m = rng.range_u32(0, 99);
            if (m < 42) {
                cur_pc = (cur_pc + 4U) & 0xFFFFFFFCU;
                if ((cur_pc & 0xFFFU) >= 0x600U) {
                    cur_pc = 0x80000000U + (rng.range_u32(0, 3) * 0x200U) + (HOT_SETS[rng.range_u32(0, 3)] * 16U);
                }
                std::array<uint8_t, 4> rr = {0, 0, 0, 0};
                if (rng.range_u32(0, 99) < 5) rr[rng.range_u32(0, 3)] = rng.chance(50) ? 2 : 3;
                push_fetch(cur_pc, "RandSEQ", bp, rr);
            } else if (m < 84) {
                cur_pc = 0x80000000U + (rng.range_u32(0, 3) * 0x200U) +
                         (HOT_SETS[rng.range_u32(0, 3)] * 16U) + (rng.range_u32(0, 3) * 4U);
                std::array<uint8_t, 4> rr = {0, 0, 0, 0};
                if (rng.range_u32(0, 99) < 6) rr[rng.range_u32(0, 3)] = rng.chance(50) ? 2 : 3;
                uint8_t inv = (rng.range_u32(0, 99) < 3) ? 1 : 0;
                push_fetch(cur_pc, "RandJMP", bp, rr, inv);
            } else if (m < 90) {
                push_idle(rng.u32() & 0xFFFFFFFCU, "RandINV", 1);
            } else {
                push_idle(rng.u32() & 0xFFFFFFFCU, "RandIDLE", 0);
            }
        }
    }

    bool         has_next() const { return !q.empty(); }
    uint32_t     peek_next_pc() const { return q.empty() ? 0U : q.front().pc; }
    L1I_Stimulus next() {
        auto s = q.front();
        q.pop_front();
        return s;
    }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD (2-Way 32-Set Toggle Golden Model)
// ============================================================================
class L1I_Cache_Checker {
public:
    bool                         valid[2][32]{};
    uint32_t                     tags[2][32]{};
    int                          target_way = 0;
    std::map<uint64_t, L1I_InTx> pending;
    dv::CoverageCollector        cov;
    int total_checked = 0, hits = 0, misses = 0, faults = 0, inv_events = 0;
    int axi_ar = 0, pass_count = 0, fail_count = 0, proto_errs = 0;
    bool initialized = false;

    L1I_Cache_Checker() {
        cov.define("cache/hit_0c", 20);
        cov.define("cache/miss_refill", 10);
        cov.define("cache/fence_i_inv", 4);
        cov.define("cache/inv_on_allocate", 1);
        cov.define("cache/bus_fault_slverr", 4);
        cov.define("cache/bus_fault_decerr", 3);
        cov.define("cache/fault_victim_inv", 2);
        cov.define("axi/ar_burst", 10);
        cov.define("axi/ar_wait", 3);
        cov.define("axi/r_wait", 3);
        cov.define("corner/mid_sim_reset", 1);
    }

    void reset_model() {
        if (initialized && total_checked > 0) cov.hit("corner/mid_sim_reset");
        initialized = true;
        for (int w = 0; w < 2; ++w)
            for (int s = 0; s < 32; ++s) {
                valid[w][s] = false;
                tags[w][s]  = 0;
            }
        target_way = 0;
        pending.clear();
    }

    // Synchronous cache_inv_all clears valid[][] (tags & target_way unchanged per spec)
    void invalidate_all() {
        for (int w = 0; w < 2; ++w)
            for (int s = 0; s < 32; ++s) valid[w][s] = false;
        inv_events++;
        cov.hit("cache/fence_i_inv");
    }

    void record_proto_err(uint64_t seq, uint64_t cyc, uint32_t pc, const std::string& msg) {
        proto_errs++;
        fail_count++;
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

    // Spec (ALLOCATE on refill_err_q==1): tags & target_way unchanged, valid[target_way][miss_index] <= 0
    void invalidate_victim_on_fault(uint32_t pc) {
        uint32_t idx = (pc >> 4) & 0x1FU;
        if (valid[target_way][idx]) cov.hit("cache/fault_victim_inv");
        valid[target_way][idx] = false;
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

        uint32_t pc        = in_tx.cpu_pc;
        uint32_t exp_instr = Axi4SparseMemory::hash_instr_word(pc);
        uint32_t exp_ar    = pc & 0xFFFFFFF0U;
        bool     exp_hit   = lookup_hit(pc);
        if (out.saw_axi_ar) axi_ar += out.axi_ar_count;

        std::vector<std::string> errs;
        if (!out.protocol_err.empty()) errs.push_back(out.protocol_err);
        if (out.fault_before_complete) errs.push_back("cpu_bus_fault pulsed before completion");

        if (exp_hit) {
            hits++;
            cov.hit("cache/hit_0c");
            if (out.cpu_instr_out != exp_instr)
                errs.push_back("instr exp=" + dv::fmt_hex32(exp_instr) + " got=" + dv::fmt_hex32(out.cpu_instr_out));
            if (out.cpu_bus_fault) errs.push_back("HIT asserted cpu_bus_fault");
            if (out.perf_miss_pulses != 0) errs.push_back("HIT perf_miss_pulses=" + std::to_string(out.perf_miss_pulses));
            if (out.saw_axi_ar) errs.push_back("HIT issued AXI AR");
            if (out.latency_cycles != 1) errs.push_back("HIT lat=" + std::to_string(out.latency_cycles));
        } else {
            misses++;
            cov.hit("cache/miss_refill");
            if (!out.instr_zero_on_miss_check) errs.push_back("cpu_instr_out non-zero on miss launch");
            if (out.saw_axi_ar) cov.hit("axi/ar_burst", static_cast<uint64_t>(out.axi_ar_count));
            if (out.ar_wait_cycles > 0) cov.hit("axi/ar_wait");
            if (out.r_wait_cycles > 0) cov.hit("axi/r_wait");

            int exp_refills = out.saw_inv_on_allocate ? 2 : 1;
            if (out.saw_inv_on_allocate) cov.hit("cache/inv_on_allocate");

            if (!out.saw_axi_ar || out.axi_ar_count != exp_refills)
                errs.push_back("MISS ar_count exp=" + std::to_string(exp_refills) +
                               " got=" + std::to_string(out.axi_ar_count));
            else if (out.axi_araddr != exp_ar)
                errs.push_back("ARADDR mismatch exp=" + dv::fmt_hex32(exp_ar) +
                               " got=" + dv::fmt_hex32(out.axi_araddr));
            if (out.axi_r_beats != 4 * exp_refills)
                errs.push_back("R beats exp=" + std::to_string(4 * exp_refills) +
                               " got=" + std::to_string(out.axi_r_beats));
            if (out.perf_miss_pulses != exp_refills)
                errs.push_back("perf_miss_pulses exp=" + std::to_string(exp_refills) +
                               " got=" + std::to_string(out.perf_miss_pulses));

            if (out.saw_axi_rresp_err) {
                // Bus Fault (DOC_ERROR): completes in ALLOCATE with cpu_bus_fault=1, cpu_instr_out=0,
                // suppresses allocation (tags & target_way unchanged), and invalidates valid[target_way][miss_index].
                faults++;
                if (!out.cpu_bus_fault) errs.push_back("FAULT missing cpu_bus_fault=1");
                if (out.cpu_instr_out != 0U)
                    errs.push_back("FAULT instr exp=0x00000000 got=" + dv::fmt_hex32(out.cpu_instr_out));
                uint64_t exp_lat = 7ULL + out.ar_wait_cycles + out.r_wait_cycles + out.inv_launch_delay_cycles;
                if (out.latency_cycles != exp_lat)
                    errs.push_back("FAULT lat exp=" + std::to_string(exp_lat) +
                                   " got=" + std::to_string(out.latency_cycles));
                invalidate_victim_on_fault(pc);
            } else {
                // Clean refill: completes in COMPARE after ALLOCATE
                if (out.cpu_bus_fault) errs.push_back("Clean MISS asserted cpu_bus_fault");
                if (out.cpu_instr_out != exp_instr)
                    errs.push_back("instr exp=" + dv::fmt_hex32(exp_instr) + " got=" + dv::fmt_hex32(out.cpu_instr_out));
                uint64_t base_lat = out.saw_inv_on_allocate ? 15ULL : 8ULL;
                uint64_t exp_lat  = base_lat + out.ar_wait_cycles + out.r_wait_cycles + out.inv_launch_delay_cycles;
                if (out.latency_cycles != exp_lat)
                    errs.push_back("MISS lat exp=" + std::to_string(exp_lat) +
                                   " got=" + std::to_string(out.latency_cycles));
                allocate(pc);
            }
        }

        if (errs.empty()) {
            pass_count++;
            if (exp_hit) return "HIT (1c) -> PASS";
            if (out.saw_axi_rresp_err)
                return "FAULT (" + std::to_string(out.latency_cycles) + "c) -> PASS";
            return "MISS (" + std::to_string(out.latency_cycles) + "c) -> PASS";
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
// 3. DRIVER (CPU + Shared Axi4ReadSlave32 with RRESP Error Injection)
// ============================================================================
class L1I_Cache_Driver {
public:
    VL1I_Cache_dv*  dut;
    Axi4ReadSlave32 axi;
    bool            tx_in_flight          = false;
    bool            inv_on_alloc_armed    = false;
    bool            prev_cycle_was_rlast  = false;
    int             reset_rem             = 0;
    uint64_t        next_seq_id           = 1;
    uint64_t        cur_seq_id            = 0;
    L1I_Stimulus    cur_stim{};

    L1I_Cache_Driver(VL1I_Cache_dv* d, uint32_t seed) : dut(d), axi(seed) {}

    void drive_reset(uint32_t next_pc = 0) {
        dut->reset         = 1;
        dut->cpu_req_valid = 0;
        dut->cpu_pc        = 0;
        dut->cpu_next_pc   = next_pc;
        dut->cache_inv_all = 0;
        axi.reset();
        axi.drive_outputs(dut, true);
        tx_in_flight         = false;
        inv_on_alloc_armed   = false;
        prev_cycle_was_rlast = false;
        cur_seq_id           = 0;
    }

    void drive_cycle(L1I_Cache_Generator& gen) {
        if (reset_rem > 0) {
            drive_reset(gen.peek_next_pc());
            dut->eval();
            return;
        }
        if (!tx_in_flight) {
            if (gen.has_next()) {
                cur_stim = gen.next();
                if (cur_stim.do_reset) {
                    reset_rem = 3;
                    drive_reset(gen.peek_next_pc());
                    dut->eval();
                    return;
                }
                dut->reset         = 0;
                dut->cpu_pc        = cur_stim.pc;
                dut->cpu_req_valid = cur_stim.req_valid;
                dut->cache_inv_all = cur_stim.inv_all;
                if (cur_stim.req_valid) {
                    cur_seq_id         = next_seq_id++;
                    tx_in_flight       = true;
                    inv_on_alloc_armed = cur_stim.inv_on_allocate;
                    axi.arm(cur_stim.bp);
                } else {
                    cur_seq_id = 0;
                }
            } else {
                dut->reset         = 0;
                dut->cpu_pc        = 0;
                dut->cpu_req_valid = 0;
                dut->cache_inv_all = 0;
                cur_seq_id         = 0;
            }
        } else {
            dut->reset         = 0;
            dut->cpu_pc        = cur_stim.pc;
            dut->cpu_req_valid = 1;
            // Assert cache_inv_all on ALLOCATE cycle if armed, otherwise 0 after launch cycle
            if (inv_on_alloc_armed && prev_cycle_was_rlast) {
                dut->cache_inv_all = 1;
                inv_on_alloc_armed = false;
                // Re-arm AXI slave for the follow-up refill
                axi.arm(cur_stim.bp);
            } else {
                dut->cache_inv_all = 0;
            }
        }

        axi.drive_outputs(dut, false);
        // Inject configured RRESP on valid beats (or bus noise on invalid beats if requested)
        if (dut->m_axi_rvalid) {
            dut->m_axi_rresp = cur_stim.rresp[axi.beat_idx & 3U];
        } else if (cur_stim.rresp_noise_when_invalid && axi.state == Axi4ReadSlave32::State::SEND_R) {
            dut->m_axi_rresp = 2;  // SLVERR while RVALID=0 (must be ignored by DUT)
        }
        dut->eval();
        dut->cpu_next_pc = dut->cpu_stall ? dut->cpu_pc : gen.peek_next_pc();
        dut->eval();
    }

    void update_before_posedge() {
        if (reset_rem > 0) {
            reset_rem--;
            return;
        }
        prev_cycle_was_rlast = (dut->m_axi_rvalid && dut->m_axi_rready && dut->m_axi_rlast);
        axi.step_before_posedge(dut);
        if (tx_in_flight && !dut->cpu_stall) {
            tx_in_flight       = false;
            inv_on_alloc_armed = false;
        }
    }

    bool busy() const { return tx_in_flight || reset_rem > 0; }
};

// ============================================================================
// 4a. PASSIVE INPUT MONITOR (const VL1I_Cache_dv* dut ONLY)
// ============================================================================
class L1I_Cache_InMonitor {
public:
    const VL1I_Cache_dv* dut;
    uint64_t             mon_seq_id   = 0;
    bool                 prev_stalled = false;
    bool                 new_launch   = false;
    L1I_InTx             active_tx{};

    explicit L1I_Cache_InMonitor(const VL1I_Cache_dv* d) : dut(d) {}

    L1I_InTx sample(uint64_t cyc, L1I_Cache_Checker& chk) {
        new_launch = false;
        if (dut->reset) {
            prev_stalled = false;
            active_tx    = {};
            chk.reset_model();
            return {};
        }
        if (dut->cpu_req_valid) {
            if (!prev_stalled) {
                active_tx  = {++mon_seq_id, cyc, 1, dut->cache_inv_all, dut->cpu_pc, dut->cpu_next_pc};
                new_launch = true;
                chk.write_input(active_tx);
            } else {
                if (dut->cpu_pc != active_tx.cpu_pc)
                    chk.record_proto_err(active_tx.seq_id, cyc, dut->cpu_pc, "cpu_pc changed while stalled");
                active_tx.cpu_next_pc   = dut->cpu_next_pc;
                active_tx.cache_inv_all = dut->cache_inv_all;
            }
            return active_tx;
        } else {
            if (prev_stalled)
                chk.record_proto_err(active_tx.seq_id, cyc, active_tx.cpu_pc, "cpu_req_valid dropped while stalled");
            return {0, cyc, 0, dut->cache_inv_all, dut->cpu_pc, dut->cpu_next_pc};
        }
    }

    void on_cycle_end(L1I_Cache_Checker& chk) {
        if (!dut->reset && dut->cache_inv_all) {
            chk.invalidate_all();
        }
        prev_stalled = (!dut->reset && dut->cpu_req_valid && dut->cpu_stall);
    }
};

// ============================================================================
// 4b. PASSIVE OUTPUT MONITOR (const VL1I_Cache_dv* dut ONLY)
// ============================================================================
class L1I_Cache_OutMonitor {
public:
    const VL1I_Cache_dv* dut;
    Axi4StabilityMonitor axi_stab;
    // Per-tx accumulators
    bool        tx_saw_ar                = false;
    uint32_t    tx_araddr                = 0;
    int         tx_ar_cnt                = 0;
    int         tx_r_beats               = 0;
    int         tx_perf_miss_pulses      = 0;
    bool        tx_saw_rresp_err         = false;
    bool        tx_fault_before_complete = false;
    bool        tx_instr_zero_on_miss    = true;
    bool        tx_saw_inv_on_allocate   = false;
    bool        prev_was_rlast           = false;
    uint64_t    tx_ar_w                  = 0;
    uint64_t    tx_r_w                   = 0;
    uint64_t    tx_inv_launch_delay      = 0;
    std::string tx_err;

    explicit L1I_Cache_OutMonitor(const VL1I_Cache_dv* d) : dut(d) {}

    void reset_accum() {
        tx_saw_ar                = false;
        tx_araddr                = 0;
        tx_ar_cnt                = 0;
        tx_r_beats               = 0;
        tx_perf_miss_pulses      = 0;
        tx_saw_rresp_err         = false;
        tx_fault_before_complete = false;
        tx_instr_zero_on_miss    = true;
        tx_saw_inv_on_allocate   = false;
        tx_ar_w                  = 0;
        tx_r_w                   = 0;
        tx_inv_launch_delay      = 0;
        tx_err.clear();
    }

    L1I_OutTx sample(uint64_t cyc, const L1I_InTx& in_tx, bool new_launch,
                     L1I_Cache_Checker& chk, std::string& verdict) {
        verdict.clear();
        if (dut->reset) {
            reset_accum();
            axi_stab.reset();
            prev_was_rlast = false;
            return {};
        }
        if (new_launch) reset_accum();

        // AXI4 AR/R protocol observation
        std::string stab_err = axi_stab.check_ar(dut->m_axi_arvalid, dut->m_axi_arready,
                                                 dut->m_axi_araddr, dut->m_axi_arlen,
                                                 dut->m_axi_arsize, dut->m_axi_arburst);
        if (!stab_err.empty()) tx_err += stab_err + "; ";
        if (dut->m_axi_arvalid && dut->m_axi_rready)
            tx_err += "ARVALID & RREADY simultaneously asserted; ";

        if (dut->m_axi_arvalid) {
            if ((dut->m_axi_araddr & 0xFU) || dut->m_axi_arlen != 3 || dut->m_axi_arsize != 2 ||
                dut->m_axi_arburst != 1)
                tx_err += "Bad AR burst params; ";
            if (dut->m_axi_arready) {
                tx_saw_ar = true;
                tx_araddr = dut->m_axi_araddr;
                tx_ar_cnt++;
            } else {
                tx_ar_w++;
            }
        }
        if (dut->m_axi_rready) {
            if (dut->m_axi_rvalid) {
                tx_r_beats++;
                if (dut->m_axi_rresp != 0) {
                    tx_saw_rresp_err = true;
                    if (dut->m_axi_rresp == 2) chk.cov.hit("cache/bus_fault_slverr");
                    if (dut->m_axi_rresp == 3) chk.cov.hit("cache/bus_fault_decerr");
                }
            } else {
                tx_r_w++;
            }
        }

        // Track cache_inv_all during ALLOCATE (cycle immediately after RLAST)
        if (prev_was_rlast && dut->cache_inv_all) {
            tx_saw_inv_on_allocate = true;
        }

        // Track perf_miss_pulse & miss-launch invariants
        if (in_tx.req_valid) {
            if (dut->perf_miss_pulse) tx_perf_miss_pulses++;
            if (new_launch && dut->cpu_stall) {
                if (dut->cpu_instr_out != 0U) tx_instr_zero_on_miss = false;
                if (dut->cache_inv_all) {
                    tx_inv_launch_delay++;
                    if (dut->perf_miss_pulse) tx_err += "perf_miss_pulse asserted during cache_inv_all; ";
                } else {
                    if (!dut->perf_miss_pulse) tx_err += "perf_miss_pulse missing on miss launch; ";
                }
            }
            if (dut->cpu_stall && dut->cpu_bus_fault) {
                tx_fault_before_complete = true;
            }
        }

        L1I_OutTx out{};
        out.seq_id                   = in_tx.seq_id;
        out.complete_cycle           = cyc;
        out.latency_cycles           = in_tx.req_valid ? (cyc - in_tx.start_cycle + 1) : 0;
        out.cpu_instr_out            = dut->cpu_instr_out;
        out.cpu_stall                = dut->cpu_stall;
        out.cpu_bus_fault            = dut->cpu_bus_fault;
        out.perf_miss_pulses         = tx_perf_miss_pulses;
        out.fault_before_complete    = tx_fault_before_complete;
        out.instr_zero_on_miss_check = tx_instr_zero_on_miss;
        out.saw_axi_ar               = tx_saw_ar;
        out.axi_araddr               = tx_araddr;
        out.axi_ar_count             = tx_ar_cnt;
        out.axi_r_beats              = tx_r_beats;
        out.saw_axi_rresp_err        = tx_saw_rresp_err;
        out.saw_inv_on_allocate      = tx_saw_inv_on_allocate;
        out.ar_wait_cycles           = tx_ar_w;
        out.r_wait_cycles            = tx_r_w;
        out.inv_launch_delay_cycles  = tx_inv_launch_delay;
        out.protocol_err             = tx_err;

        if (!in_tx.req_valid) {
            if (dut->cpu_stall || dut->cpu_bus_fault || dut->perf_miss_pulse ||
                dut->m_axi_arvalid || dut->m_axi_rready) {
                chk.record_proto_err(0, cyc, dut->cpu_pc, "Stall/Fault/MissPulse/AXI asserted during idle");
                verdict = "FAIL [Idle protocol]";
            }
        } else if (!dut->cpu_stall) {
            verdict = chk.write_output(out);
        }
        return out;
    }

    void on_cycle_end() {
        prev_was_rlast = (!dut->reset && dut->m_axi_rvalid && dut->m_axi_rready && dut->m_axi_rlast);
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L1I_Cache.trace");
    dv::SimContext<VL1I_Cache_dv> sim(opt.vcd_trace, "L1I_Cache_waveform.vcd");

    L1I_Cache_Generator  gen;
    gen.generate_all(opt.seed, opt.len);
    L1I_Cache_Driver     drv(sim.dut.get(), opt.seed);
    L1I_Cache_InMonitor  in_mon(sim.dut.get());
    L1I_Cache_OutMonitor out_mon(sim.dut.get());
    L1I_Cache_Checker    chk;
    dv::CycleTraceLogger log;

    const std::string hdr =
        "   Cycle    |  SeqID   |  CPU PC    |  Next PC   | Inv ||  InstrOut  | Flt | Miss | AXI Event | Event & Verdict";
    const std::string sep =
        "------------+----------+------------+------------+-----++------------+-----+------+-----------+-------------------------";
    if (!log.open(opt.trace_file_path, "L1I_Cache", opt.seed, hdr, sep, 128)) return 1;

    auto step = [&](bool in_rst) {
        L1I_InTx  in_s  = in_mon.sample(sim.cycle, chk);
        std::string v;
        L1I_OutTx out_s = out_mon.sample(sim.cycle, in_s, in_mon.new_launch, chk, v);

        if (log.is_open()) {
            std::string axi_ev = "    -    ";
            if (sim.dut->m_axi_arvalid && sim.dut->m_axi_arready)
                axi_ev = " AR_HS   ";
            else if (sim.dut->m_axi_rvalid && sim.dut->m_axi_rready) {
                bool err = (sim.dut->m_axi_rresp != 0);
                if (sim.dut->m_axi_rlast) axi_ev = err ? " R_L_ERR " : " R_LAST  ";
                else axi_ev = err ? " R_ERR   " : " R_BEAT  ";
            }
            bool active  = (!in_rst && in_s.req_valid);
            bool has_inv = (!in_rst && in_s.cache_inv_all);
            std::ostringstream cols;
            cols << dv::fmt_seq_id(in_s.seq_id, in_rst)
                 << "| " << (active ? dv::fmt_hex32(in_s.cpu_pc) : "    -     ")
                 << " | " << dv::fmt_hex32(in_s.cpu_next_pc)
                 << " | " << (has_inv ? " 1 " : " - ")
                 << " || " << ((active && !out_s.cpu_stall) ? dv::fmt_hex32(out_s.cpu_instr_out) : "    -     ")
                 << " | " << (out_s.cpu_bus_fault ? " 1 " : " - ")
                 << " | " << (sim.dut->perf_miss_pulse ? " 1  " : " -  ")
                 << " | " << axi_ev << " |";
            bool has_axi = (axi_ev != "    -    ");
            bool is_fail = dv::CycleTraceLogger::is_fail_verdict(v);
            if (in_rst && !is_fail)
                log.log_row(sim.cycle, true, "RESET", cols.str(), "DUT Reset");
            else if (!active && !has_axi && !has_inv && !is_fail)
                log.log_row(sim.cycle, true, "IDLE", cols.str(), "Idle");
            else if (active && out_s.cpu_stall && !in_mon.new_launch && !has_axi && !has_inv && !is_fail)
                log.log_row(sim.cycle, true, "STALL#" + std::to_string(in_s.seq_id), cols.str(), "STALLED");
            else {
                std::string ev = !v.empty() ? v :
                                 (has_inv && !active ? "FENCE.I INV_ALL" :
                                  (in_mon.new_launch ? (has_inv ? "LAUNCH -> INV_DELAY" : "LAUNCH -> MISS") :
                                   (has_inv ? "ALLOCATE -> INV_SUPPRESS" : "AXI Refill")));
                log.log_row(sim.cycle, false, "", cols.str(), ev);
            }
        }
        out_mon.on_cycle_end();
        in_mon.on_cycle_end(chk);
        drv.update_before_posedge();
        sim.tick();
    };

    for (int r = 0; r < 3; ++r) {
        drv.drive_reset(gen.peek_next_pc());
        sim.eval();
        step(true);
    }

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
                             {"Bus Faults / Invs", std::to_string(chk.faults) + " / " + std::to_string(chk.inv_events)},
                             {"AXI AR Bursts", std::to_string(chk.axi_ar)},
                         });
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
