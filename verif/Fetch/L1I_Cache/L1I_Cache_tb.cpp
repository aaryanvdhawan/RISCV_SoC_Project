// ============================================================================
// Black-Box Verilator C++ Testbench: L1I_Cache (Fetch)
// Specification: docs/rtl_docs_db/Fetch/L1I_Cache.json
//
// 4KB, 2-way set-associative, 128-bit (4-wide) Zero-Synonym VIPT L1I Cache:
//   - SETS = 128 (virtual index cpu_pc[10:4]), WAYS = 2 (toggle target_way)
//   - 21-bit physical tag {cpu_pa_ppn[19:0], cpu_pc[11]}
//   - Dual-bank 128-bit lookahead SRAM (cpu_fetch_line[127:0] + cpu_instr_out[31:0])
//   - 4-beat 32-bit INCR AXI4 read refills, bus fault handling, FENCE.I, TLB/PF
//
// Layered Architecture:
//   1. L1I_Generator   : Directed phases A-K + seeded constrained-random Phase J
//   2. L1I_Driver      : Drives CPU/TLB/control pins (seq_id) + Axi4ReadSlave32
//   3. L1I_InMonitor   : Passive pin-level observer (const VL1I_Cache_dv*)
//   4. L1I_OutMonitor  : Passive pin-level observer (const VL1I_Cache_dv*)
//   5. L1I_Checker     : Spec-derived 2-way x 128-set VIPT 128-bit golden model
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
#include <map>
#include <queue>
#include <string>

using namespace dv::axi4;

static constexpr uint32_t L1I_SETS = 128U;
static constexpr uint32_t L1I_WAYS = 2U;

// ----------------------------------------------------------------------------
// 1. Transactions (Stimulus, Passive Input Tx, Passive Output Tx)
// ----------------------------------------------------------------------------
struct L1I_Stim {
    uint32_t        pc               = 0;
    uint32_t        pa_ppn           = 0;
    uint8_t         req_valid        = 1;
    uint8_t         inv_all          = 0;
    uint8_t         reset_cycles     = 0;
    uint8_t         tlb_wait         = 0;
    uint8_t         page_fault       = 0;
    uint8_t         tlb_hit_on_fault = 0;
    uint8_t         fault_resp       = 0;   // 0=OKAY, 1=EXOKAY, 2=SLVERR, 3=DECERR
    uint8_t         idle_rresp_noise = 0;
    int             fault_beat       = -1;  // 0..3 or -1
    bool            inv_on_alloc     = false;
    dv::NegPolicy   neg_policy       = dv::NegPolicy::NORMAL;
    Axi4WaitProfile axi{};
    std::string     desc;
};

struct L1I_InTx {
    uint64_t seq_id           = 0;
    uint64_t start_cycle      = 0;
    uint32_t pc               = 0;
    uint32_t pa_ppn           = 0;
    bool     page_fault       = false;
    bool     tlb_hit          = false;
    int      tlb_wait_cycles  = 0;
    int      inv_launch_delay = 0;  // COMPARE cycles where inv_all suppressed miss launch
    bool     inv_during_stall = false;
    bool     inv_on_complete  = false;
};

struct L1I_OutTx {
    uint64_t                seq_id           = 0;
    uint64_t                complete_cycle   = 0;
    std::array<uint32_t, 4> fetch_line       = {0, 0, 0, 0};
    uint32_t                instr_out        = 0;
    bool                    bus_fault        = false;
    int                     miss_pulses      = 0;
    int                     ar_count         = 0;
    uint32_t                ar_addr          = 0;
    int                     ar_wait_cycles   = 0;
    int                     r_beats          = 0;
    int                     r_wait_cycles    = 0;
    bool                    saw_rresp_err    = false;
    bool                    saw_inv_on_alloc = false;
};

static L1I_Stim mk_fetch(uint32_t pc, std::string desc = "FETCH", uint8_t inv = 0) {
    L1I_Stim s;
    s.pc      = pc;
    s.pa_ppn  = (pc >> 12) & 0xFFFFFU;
    s.inv_all = inv;
    s.desc    = std::move(desc);
    return s;
}

static L1I_Stim mk_vipt(uint32_t va, uint32_t ppn, std::string desc = "VIPT", uint8_t inv = 0) {
    L1I_Stim s;
    s.pc      = va;
    s.pa_ppn  = ppn & 0xFFFFFU;
    s.inv_all = inv;
    s.desc    = std::move(desc);
    return s;
}

// ----------------------------------------------------------------------------
// 2. Generator (Directed Phases A-K + Seeded Constrained-Random Phase J)
// ----------------------------------------------------------------------------
class L1I_Generator {
public:
    std::queue<L1I_Stim> q;

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // Phase A: Cold misses across all 4 word offsets, 0-cycle full-128b hits & unaligned pc[1:0]
        q.push(mk_fetch(0x80000000U, "A_COLD_W0"));
        q.push(mk_fetch(0x80000004U, "A_HIT_W1"));
        q.push(mk_fetch(0x80000008U, "A_HIT_W2"));
        q.push(mk_fetch(0x8000000CU, "A_HIT_W3"));
        q.push(mk_fetch(0x80000006U, "A_HIT_UNALIGNED"));
        for (uint32_t w = 1; w <= 3; ++w) {
            uint32_t base = 0x80000000U + w * 0x10U;
            q.push(mk_fetch(base + w * 4U, "A_COLD_OFF"));
            q.push(mk_fetch(base + ((w + 1U) & 3U) * 4U, "A_HIT_NEXT"));
            q.push(mk_fetch(base + ((w + 2U) & 3U) * 4U, "A_HIT_NEXT2"));
        }

        // Phase B: 2-way associativity & toggle eviction on Set 5 (stride = 2KB = 0x800)
        q.push(mk_fetch(0x80000050U, "B_S5_W0"));
        q.push(mk_fetch(0x80000850U, "B_S5_W1"));   // Same PPN, pc[11]=1 -> different 21-bit tag
        q.push(mk_fetch(0x80000054U, "B_S5_H0"));   // 0c hit Way 0
        q.push(mk_fetch(0x80000858U, "B_S5_H1"));   // 0c hit Way 1
        q.push(mk_fetch(0x80001050U, "B_S5_EVICT")); // 3rd tag in Set 5 -> evicts target_way
        q.push(mk_fetch(0x8000085CU, "B_S5_SURV1")); // Sibling way intact
        q.push(mk_fetch(0x80000050U, "B_S5_REFILL"));

        // Phase C1: Global target_way toggle across sets (Set 6 & Set 7)
        q.push(mk_fetch(0x80000060U, "C_S6_W0"));
        q.push(mk_fetch(0x80000860U, "C_S6_W1"));
        q.push(mk_fetch(0x80000070U, "C_S7_TOG"));   // Flips global target_way
        q.push(mk_fetch(0x80001060U, "C_S6_EVICT")); // Evicts toggled way in Set 6
        q.push(mk_fetch(0x80000064U, "C_S6_CHK0"));
        q.push(mk_fetch(0x80000864U, "C_S6_CHK1"));

        // Phase C2: Full 7-bit set index independence (pc[10:9] quadrant anti-aliasing: sets 5,37,69,101 & 63/64)
        for (uint32_t addr : {0x80002050U, 0x80002250U, 0x80002450U, 0x80002650U,
                              0x800023F0U, 0x80002BF0U, 0x80002400U, 0x80002C00U}) {
            q.push(mk_fetch(addr, "C2_QUAD_FILL"));
        }
        for (uint32_t addr : {0x80002054U, 0x80002258U, 0x8000245CU, 0x80002650U,
                              0x800023F4U, 0x80002BF8U, 0x8000240CU, 0x80002C04U}) {
            q.push(mk_fetch(addr, "C2_QUAD_HIT"));
        }

        // Phase D: Boundary sets (0, 127) & min/max 21-bit physical tags (0x000000, 0x1FFFFF)
        q.push(mk_fetch(0x00000000U, "D_MIN_FILL"));
        q.push(mk_fetch(0x0000000CU, "D_MIN_HIT"));
        q.push(mk_fetch(0xFFFFFFFCU, "D_MAX_FILL"));
        q.push(mk_fetch(0xFFFFFFF0U, "D_MAX_HIT"));
        q.push(mk_fetch(0x800007F0U, "D_S127_LOW"));
        q.push(mk_fetch(0x80000FF0U, "D_S127_HIGH"));
        q.push(mk_fetch(0x800007F8U, "D_S127_HIT0"));
        q.push(mk_fetch(0x80000FF4U, "D_S127_HIT1"));

        // Phase E: Idle bubbles (normal, tlb_hit=0, page_fault=1) + lookahead pre-read hit
        { L1I_Stim s = mk_fetch(0x800031F0U, "E_IDLE"); s.req_valid = 0; q.push(s); }
        q.push(mk_fetch(0x800007FCU, "E_POST_IDLE_HIT"));
        { L1I_Stim s = mk_fetch(0x800032F0U, "E_IDLE_TLB0"); s.req_valid = 0; s.tlb_wait = 1; q.push(s); }
        { L1I_Stim s = mk_fetch(0x800033F0U, "E_IDLE_PF"); s.req_valid = 0; s.page_fault = 1; q.push(s); }
        q.push(mk_fetch(0x80000FF8U, "E_POST_IDLE_HIT2"));

        // Phase F: Directed AXI4 AR/R backpressure + idle rresp noise
        for (auto [aw, rw] : std::array<std::pair<uint8_t, uint8_t>, 3>{{{3, 0}, {0, 2}, {4, 3}}}) {
            L1I_Stim s = mk_fetch(0x80004000U + aw * 16U + rw * 64U, "F_BP");
            s.axi = {AXI_FIXED, aw, rw};
            s.idle_rresp_noise = 2;
            q.push(s);
        }

        // Phase G: Mid-simulation reset invalidation
        q.push(mk_fetch(0x800007F0U, "G_PRE_RST_HIT"));
        { L1I_Stim s; s.reset_cycles = 3; s.req_valid = 0; s.desc = "G_RST"; q.push(s); }
        q.push(mk_fetch(0x800007F0U, "G_POST_RST_MISS"));

        // Phase H: Directed FENCE.I (idle, hit+inv, miss+inv, alloc+inv, tlb_wait+inv)
        { L1I_Stim s = mk_fetch(0x800007F0U, "H_IDLE_INV", 1); s.req_valid = 0; q.push(s); }
        q.push(mk_fetch(0x80000080U, "H_LOAD"));
        q.push(mk_fetch(0x80000084U, "H_HIT_INV", 1));   // Combinational hit + synchronous inv
        q.push(mk_fetch(0x80000088U, "H_POST_HIT_INV")); // Must miss
        q.push(mk_fetch(0x80000090U, "H_MISS_INV", 1));  // Miss launch suppressed 1c, then refills
        { L1I_Stim s = mk_fetch(0x800000A0U, "H_ALLOC_INV"); s.inv_on_alloc = true; q.push(s); }
        q.push(mk_fetch(0x800000A4U, "H_POST_ALLOC_INV")); // 0c hit
        {
            L1I_Stim s = mk_fetch(0x800000A8U, "H_TLBWAIT_INV", 1);
            s.tlb_wait = 2;
            q.push(s); // Invalidates during TLB wait -> must miss when TLB resolves
        }

        // Phase I: Directed AXI4 bus faults (DOC_ERROR) across beats 0..3, victim invalidation & sibling preservation
        // Fill Set 9 both ways (0x80000090 & 0x80000890) + Set 10 (0x800000A0)
        q.push(mk_fetch(0x80000090U, "I_FILL_V0"));
        q.push(mk_fetch(0x80000890U, "I_FILL_V1"));
        q.push(mk_fetch(0x800000A0U, "I_FILL_OTHER"));
        // Fault beat 0 (SLVERR) on Set 9 -> test immediate victim miss (verifies lookahead way_valid_q <= 0!)
        {
            L1I_Stim s = mk_fetch(0x80001090U, "I_FAULT_B0");
            s.fault_resp = 2; s.fault_beat = 0; s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        q.push(mk_fetch(0x80000894U, "I_POST_F0_CHK1"));
        q.push(mk_fetch(0x80000094U, "I_POST_F0_CHK0"));
        // Fault beat 1 (DECERR) on Set 9 -> immediately fetch cached other-set line (ALLOCATE lookahead)
        {
            L1I_Stim s = mk_fetch(0x80001890U, "I_FAULT_B1");
            s.fault_resp = 3; s.fault_beat = 1; s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        q.push(mk_fetch(0x800000A8U, "I_OTHER_SET_HIT"));
        // Fault beat 2 (EXOKAY) with AR/R backpressure
        {
            L1I_Stim s = mk_fetch(0x80002090U, "I_FAULT_B2_BP");
            s.fault_resp = 1; s.fault_beat = 2; s.axi = {AXI_FIXED, 2, 1};
            s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        // Fault beat 3 (SLVERR) -> verify non-victim survives & target_way unchanged
        {
            L1I_Stim s = mk_fetch(0x80002890U, "I_FAULT_B3");
            s.fault_resp = 2; s.fault_beat = 3; s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        q.push(mk_fetch(0x8000089CU, "I_SURVIVOR_CHK"));

        // Phase K: Zero-Synonym VIPT aliasing, homonyms, pc[11] low-tag bit, TLB waits & page/perm faults
        q.push(mk_vipt(0x00100000U, 0x80010U, "K_VIPT_FILL"));
        q.push(mk_vipt(0x00200004U, 0x80010U, "K_ALIAS_HIT"));     // Diff VA, same PA -> 0c hit
        q.push(mk_vipt(0x00100000U, 0x80020U, "K_HOMONYM_MISS"));  // Same VA, diff PPN -> miss
        q.push(mk_vipt(0x00100800U, 0x80010U, "K_PC11_TAG_DIFF")); // Same PPN & Set 0, pc[11]=1 -> miss
        q.push(mk_vipt(0x0020080CU, 0x80010U, "K_PC11_ALIAS_HIT"));// Alias to pc[11]=1 -> 0c hit
        for (uint8_t tw : {1U, 4U}) {
            L1I_Stim s = mk_vipt(0x00200808U, 0x80010U, "K_TLB_WAIT_HIT");
            s.tlb_wait = tw;
            q.push(s);
        }
        {
            L1I_Stim s = mk_vipt(0x00300010U, 0x80030U, "K_TLB_WAIT_MISS");
            s.tlb_wait = 3;
            q.push(s);
        }
        {
            L1I_Stim s = mk_vipt(0x00300810U, 0x80030U, "K_TLB_WAIT_BFAULT");
            s.tlb_wait = 2; s.fault_resp = 2; s.fault_beat = 1;
            s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        {
            L1I_Stim s = mk_vipt(0x00400020U, 0x80040U, "K_PF_IMM");
            s.page_fault = 1; s.tlb_hit_on_fault = 0; s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        {
            L1I_Stim s = mk_vipt(0x00200804U, 0x80010U, "K_PERM_FAULT");
            s.page_fault = 1; s.tlb_hit_on_fault = 1; s.tlb_wait = 2;
            s.neg_policy = dv::NegPolicy::DOC_ERROR;
            q.push(s);
        }
        q.push(mk_vipt(0x00200804U, 0x80010U, "K_POST_PF_HIT"));   // Cached line preserved after perm fault

        // Phase J: Seeded constrained-random stress across full 128-set space & VIPT/fault/AXI profiles
        uint64_t n = rng.pick_test_length(180, 340, len_override);
        static constexpr std::array<uint32_t, 4> HOT_PPNS = {0x80000U, 0x80001U, 0x80010U, 0x80011U};
        static constexpr std::array<uint32_t, 8> HOT_SETS = {0U, 5U, 31U, 32U, 63U, 64U, 96U, 127U};
        uint32_t cur_va = 0x80000000U, cur_ppn = 0x80000U;

        for (uint64_t i = 0; i < n; ++i) {
            uint32_t r = rng.u32() % 100U;
            if (r < 6U) {
                L1I_Stim s = mk_fetch(cur_va, "J_IDLE", (rng.u32() % 4 == 0) ? 1 : 0);
                s.req_valid = 0;
                q.push(s);
                continue;
            }
            if (r < 42U) {
                cur_va += 4U;
                if ((cur_va & 0xFFFU) == 0U) cur_ppn = rng.pick_one(HOT_PPNS);
            } else {
                uint32_t set   = (r < 75U) ? rng.pick_one(HOT_SETS) : (rng.u32() & 0x7FU);
                uint32_t pc11  = (rng.u32() & 1U) << 11;
                uint32_t woff  = (rng.u32() & 3U) << 2;
                cur_va  = (rng.u32() & 0xFFFFF000U) | pc11 | (set << 4) | woff;
                cur_ppn = (r < 68U) ? ((cur_va >> 12) & 0xFFFFFU) : rng.pick_one(HOT_PPNS);
            }
            L1I_Stim s = mk_vipt(cur_va, cur_ppn, "J_RAND");
            s.axi.mode = (rng.u32() % 3 == 0) ? AXI_RAND_BP : AXI_FAST;
            if (rng.u32() % 18 == 0) s.inv_all = 1;
            if (rng.u32() % 10 == 0) s.tlb_wait = static_cast<uint8_t>(1U + (rng.u32() % 4U));
            if (rng.u32() % 14 == 0) {
                s.page_fault = 1;
                s.tlb_hit_on_fault = static_cast<uint8_t>(rng.u32() & 1U);
                s.neg_policy = dv::NegPolicy::DOC_ERROR;
            } else if (rng.u32() % 16 == 0) {
                s.fault_resp = (rng.u32() & 1U) ? 2 : 3;
                s.fault_beat = static_cast<int>(rng.u32() % 4U);
                s.neg_policy = dv::NegPolicy::DOC_ERROR;
            }
            q.push(s);
        }
    }
};

// ----------------------------------------------------------------------------
// 3. Checker / Scoreboard (Spec-Derived 4KB 2-Way x 128-Set VIPT Golden Model)
// ----------------------------------------------------------------------------
class L1I_Checker {
public:
    bool                    valid[L1I_WAYS][L1I_SETS]{};
    uint32_t                tag[L1I_WAYS][L1I_SETS]{};
    std::array<uint32_t, 4> line_data[L1I_WAYS][L1I_SETS]{};
    uint8_t                 target_way  = 0;
    bool                    initialized = false;

    std::map<uint64_t, L1I_InTx>  in_map;
    std::map<uint64_t, L1I_OutTx> out_map;

    int total = 0, pass = 0, fail = 0;
    int cnt_hits = 0, cnt_misses = 0, cnt_bus_faults = 0, cnt_page_faults = 0;
    int cnt_invs = 0, cnt_ar_bursts = 0;
    std::array<bool, 4> seen_word_off{};
    std::array<bool, 4> seen_set_quad{};

    dv::CoverageCollector cov;
    dv::CycleTraceLogger  trace;

    explicit L1I_Checker(const std::string& trace_path, uint32_t seed) {
        for (auto [n, g] : std::array<std::pair<const char*, uint64_t>, 19>{{
            {"cache/hit_0c", 20}, {"cache/miss_refill", 20}, {"cache/eviction", 5},
            {"cache/fence_i_inv", 5}, {"cache/inv_on_allocate", 1}, {"cache/fault_victim_inv", 1},
            {"cache/set_upper_quadrants", 4}, {"cache/fetch_line_all_words", 4},
            {"axi/ar_burst", 20}, {"axi/ar_wait", 3}, {"axi/r_wait", 3}, {"axi/bus_fault", 4},
            {"vipt/va_ne_pa", 10}, {"vipt/alias_hit", 1}, {"vipt/pc11_tag_diff", 2},
            {"vipt/tlb_miss_stall", 5}, {"vipt/page_fault", 4}, {"vipt/perm_fault_on_tlb_hit", 1},
            {"corner/mid_sim_reset", 1}
        }}) cov.define(n, g);

        trace.open(trace_path, "L1I_Cache", seed,
                   "   Cycle    |  SeqID   |     PC     |     PA     |   Instr    | Event & Verdict",
                   "------------+----------+------------+------------+------------+----------------------------------------",
                   103, 10);
    }

    static std::string fmt_cols(uint64_t seq, bool is_rst, const std::string& pc_s,
                                const std::string& pa_s, const std::string& ins_s) {
        return dv::fmt_seq_id(seq, is_rst) + "| " + pc_s + " | " + pa_s + " | " + ins_s + " |";
    }

    static std::string dash10() { return "    -     "; }

    void record_protocol_error(uint64_t cyc, uint64_t seq_id, const std::string& msg) {
        fail++;
        std::cerr << "[FAIL] cyc=" << cyc << " seq=" << seq_id << ": " << msg << "\n";
        trace.log_row(cyc, false, "", fmt_cols(seq_id, false, dash10(), dash10(), dash10()),
                      "FAIL: " + msg);
    }

    void on_reset(uint64_t cyc) {
        if (initialized && total > 0) cov.hit("corner/mid_sim_reset");
        for (uint32_t w = 0; w < L1I_WAYS; ++w) {
            for (uint32_t s = 0; s < L1I_SETS; ++s) {
                valid[w][s] = false;
                tag[w][s]   = 0;
                line_data[w][s] = {0, 0, 0, 0};
            }
        }
        target_way  = 0;
        initialized = true;
        in_map.clear();
        out_map.clear();
        trace.log_row(cyc, true, "RST", fmt_cols(0, true, dash10(), dash10(), dash10()),
                      "DUT Reset asserted");
    }

    void invalidate_all() {
        for (uint32_t w = 0; w < L1I_WAYS; ++w)
            for (uint32_t s = 0; s < L1I_SETS; ++s)
                valid[w][s] = false;
    }

    void on_idle(uint64_t cyc, bool inv_all) {
        if (inv_all) {
            invalidate_all();
            cnt_invs++;
            cov.hit("cache/fence_i_inv");
            trace.log_row(cyc, false, "", fmt_cols(0, false, dash10(), dash10(), dash10()),
                          "IDLE + FENCE.I (cache_inv_all)");
        } else {
            trace.log_row(cyc, true, "IDLE", fmt_cols(0, false, dash10(), dash10(), dash10()),
                          "IDLE");
        }
    }

    void on_stall_inv(uint64_t cyc, uint64_t seq_id, bool is_alloc_inv) {
        invalidate_all();
        cnt_invs++;
        cov.hit("cache/fence_i_inv");
        if (is_alloc_inv) {
            cov.hit("cache/inv_on_allocate");
            trace.log_row(cyc, false, "", fmt_cols(seq_id, false, dash10(), dash10(), dash10()),
                          "ALLOCATE + FENCE.I (suppresses allocation)");
        }
    }

    void write_input(const L1I_InTx& in_tx) {
        in_map[in_tx.seq_id] = in_tx;
        try_check(in_tx.seq_id);
    }

    void write_output(const L1I_OutTx& out_tx) {
        out_map[out_tx.seq_id] = out_tx;
        try_check(out_tx.seq_id);
    }

private:
    void try_check(uint64_t seq_id) {
        auto it_in  = in_map.find(seq_id);
        auto it_out = out_map.find(seq_id);
        if (it_in == in_map.end() || it_out == out_map.end()) return;

        L1I_InTx  in  = it_in->second;
        L1I_OutTx out = it_out->second;
        in_map.erase(it_in);
        out_map.erase(it_out);

        total++;
        uint64_t cyc      = out.complete_cycle;
        int      lat      = static_cast<int>(out.complete_cycle - in.start_cycle + 1);
        uint32_t idx      = (in.pc >> 4) & 0x7FU;
        uint32_t word_off = (in.pc >> 2) & 0x3U;
        uint32_t ptag     = ((in.pa_ppn & 0xFFFFFU) << 1) | ((in.pc >> 11) & 0x1U);
        uint32_t pa       = ((in.pa_ppn & 0xFFFFFU) << 12) | (in.pc & 0xFFFU);
        uint32_t line_pa  = pa & ~0xFU;

        if (in.tlb_wait_cycles > 0) cov.hit("vipt/tlb_miss_stall");
        cnt_ar_bursts += out.ar_count;

        std::string pc_s  = dv::fmt_hex32(in.pc);
        std::string pa_s  = dv::fmt_hex32(pa);
        std::string ins_s = dv::fmt_hex32(out.instr_out);

        bool ok = true;
        std::string err_detail;
        auto add_err = [&](const std::string& e) {
            ok = false;
            if (!err_detail.empty()) err_detail += "; ";
            err_detail += e;
        };

        if (in.page_fault) {
            cnt_page_faults++;
            cov.hit("vipt/page_fault");
            if (in.tlb_hit) cov.hit("vipt/perm_fault_on_tlb_hit");
            int exp_lat = 1 + in.tlb_wait_cycles;
            if (out.instr_out != 0) add_err("PF cpu_instr_out!=0 got=" + dv::fmt_hex32(out.instr_out));
            for (int w = 0; w < 4; ++w)
                if (out.fetch_line[w] != 0)
                    add_err("PF cpu_fetch_line[" + std::to_string(w) + "]!=0");
            if (out.bus_fault)       add_err("PF cpu_bus_fault!=0");
            if (out.ar_count != 0)   add_err("PF leaked AXI AR");
            if (out.miss_pulses != 0) add_err("PF leaked perf_miss_pulse");
            if (lat != exp_lat)      add_err("PF lat exp=" + std::to_string(exp_lat) + " got=" + std::to_string(lat));
        } else if (out.saw_rresp_err) {
            cnt_bus_faults++;
            cov.hit("axi/bus_fault");
            int exp_ar  = out.saw_inv_on_alloc ? 2 : 1;
            int exp_lat = 7 + (exp_ar - 1) * 7 + in.tlb_wait_cycles + out.ar_wait_cycles + out.r_wait_cycles + in.inv_launch_delay;
            if (!out.bus_fault) add_err("Bus fault missing cpu_bus_fault=1");
            if (out.instr_out != 0) add_err("Bus fault cpu_instr_out!=0");
            for (int w = 0; w < 4; ++w)
                if (out.fetch_line[w] != 0)
                    add_err("Bus fault cpu_fetch_line[" + std::to_string(w) + "]!=0");
            if (out.ar_count != exp_ar) add_err("Bus fault ar_cnt exp=" + std::to_string(exp_ar) + " got=" + std::to_string(out.ar_count));
            if (out.ar_addr != line_pa) add_err("Bus fault ar_addr exp=" + dv::fmt_hex32(line_pa) + " got=" + dv::fmt_hex32(out.ar_addr));
            if (out.r_beats != exp_ar * 4) add_err("Bus fault r_beats exp=" + std::to_string(exp_ar * 4) + " got=" + std::to_string(out.r_beats));
            if (out.miss_pulses != exp_ar) add_err("Bus fault miss_pulses exp=" + std::to_string(exp_ar) + " got=" + std::to_string(out.miss_pulses));
            if (lat != exp_lat) add_err("Bus fault lat exp=" + std::to_string(exp_lat) + " got=" + std::to_string(lat));
            // Spec: suppress allocation (tags & target_way unchanged), invalidate valid[target_way][miss_index]
            if (valid[target_way][idx]) cov.hit("cache/fault_victim_inv");
            valid[target_way][idx] = false;
        } else {
            if (((in.pc >> 12) & 0xFFFFFU) != (in.pa_ppn & 0xFFFFFU)) cov.hit("vipt/va_ne_pa");
            // Check if sibling way in this set shares PPN with opposite pc[11]
            for (uint32_t w = 0; w < L1I_WAYS; ++w) {
                if (valid[w][idx] && ((tag[w][idx] >> 1) == (ptag >> 1)) && ((tag[w][idx] & 1U) != (ptag & 1U)))
                    cov.hit("vipt/pc11_tag_diff");
            }

            std::array<uint32_t, 4> exp_line{};
            for (uint32_t w = 0; w < 4; ++w)
                exp_line[w] = Axi4SparseMemory::hash_instr_word(line_pa + w * 4U);
            uint32_t exp_instr = exp_line[word_off];

            if (out.bus_fault) add_err("Unexpected cpu_bus_fault=1 on clean fetch");
            for (uint32_t w = 0; w < 4; ++w) {
                if (out.fetch_line[w] != exp_line[w]) {
                    add_err("fetch_line[" + std::to_string(w) + "] exp=" + dv::fmt_hex32(exp_line[w]) +
                            " got=" + dv::fmt_hex32(out.fetch_line[w]));
                }
            }
            if (out.instr_out != exp_instr) {
                add_err("instr_out exp=" + dv::fmt_hex32(exp_instr) + " got=" + dv::fmt_hex32(out.instr_out));
            }

            int hit_way = -1;
            for (uint32_t w = 0; w < L1I_WAYS; ++w) {
                if (valid[w][idx] && tag[w][idx] == ptag) { hit_way = static_cast<int>(w); break; }
            }

            if (hit_way >= 0 && !in.inv_during_stall) {
                cnt_hits++;
                cov.hit("cache/hit_0c");
                if (((in.pc >> 12) & 0xFFFFFU) != (in.pa_ppn & 0xFFFFFU)) cov.hit("vipt/alias_hit");
                int exp_lat = 1 + in.tlb_wait_cycles;
                if (out.ar_count != 0 || out.r_beats != 0 || out.miss_pulses != 0)
                    add_err("Unexpected AR/R/miss_pulse on golden hit");
                if (lat != exp_lat)
                    add_err("Hit lat exp=" + std::to_string(exp_lat) + " got=" + std::to_string(lat));
                for (uint32_t w = 0; w < 4; ++w) {
                    if (out.fetch_line[w] != line_data[hit_way][idx][w])
                        add_err("Golden SRAM mismatch word " + std::to_string(w));
                }
            } else {
                cnt_misses++;
                cov.hit("cache/miss_refill");
                int exp_ar  = out.saw_inv_on_alloc ? 2 : 1;
                int exp_lat = 8 + (exp_ar - 1) * 7 + in.tlb_wait_cycles + out.ar_wait_cycles + out.r_wait_cycles + in.inv_launch_delay;
                if (out.ar_count != exp_ar)
                    add_err("Miss ar_cnt exp=" + std::to_string(exp_ar) + " got=" + std::to_string(out.ar_count));
                if (out.ar_addr != line_pa)
                    add_err("Miss ar_addr exp=" + dv::fmt_hex32(line_pa) + " got=" + dv::fmt_hex32(out.ar_addr));
                if (out.r_beats != exp_ar * 4)
                    add_err("Miss r_beats exp=" + std::to_string(exp_ar * 4) + " got=" + std::to_string(out.r_beats));
                if (out.miss_pulses != exp_ar)
                    add_err("Miss perf_miss_pulse exp=" + std::to_string(exp_ar) + " got=" + std::to_string(out.miss_pulses));
                if (lat != exp_lat)
                    add_err("Miss lat exp=" + std::to_string(exp_lat) + " got=" + std::to_string(lat));
                if (valid[target_way][idx]) cov.hit("cache/eviction");
                valid[target_way][idx]     = true;
                tag[target_way][idx]       = ptag;
                line_data[target_way][idx] = exp_line;
                target_way ^= 1U;
            }

            if (ok) {
                uint32_t quad = idx >> 5;
                if (!seen_set_quad[quad]) { seen_set_quad[quad] = true; cov.hit("cache/set_upper_quadrants"); }
                if (!seen_word_off[word_off]) { seen_word_off[word_off] = true; cov.hit("cache/fetch_line_all_words"); }
            }
        }

        // Synchronous FENCE.I on completion cycle invalidates AFTER combinational compare
        if (in.inv_on_complete) {
            invalidate_all();
            cnt_invs++;
            cov.hit("cache/fence_i_inv");
        }

        if (ok) {
            pass++;
            std::string tag_str = in.page_fault ? "PAGE_FAULT"
                                : out.saw_rresp_err ? "BUS_FAULT"
                                : (out.ar_count == 0 ? "HIT" : "MISS_REFILL");
            trace.log_row(cyc, false, "", fmt_cols(seq_id, false, pc_s, pa_s, ins_s),
                          tag_str + " (" + std::to_string(lat) + "c) -> PASS");
        } else {
            fail++;
            std::cerr << "[FAIL] cyc=" << cyc << " seq=" << seq_id
                      << " PC=" << pc_s << " PA=" << pa_s << ": " << err_detail << "\n";
            trace.log_row(cyc, false, "", fmt_cols(seq_id, false, pc_s, pa_s, ins_s),
                          "FAIL [" + err_detail + "]");
        }
    }
};

// ----------------------------------------------------------------------------
// 4. Passive Pin-Level Input Monitor (const VL1I_Cache_dv* ONLY)
// ----------------------------------------------------------------------------
class L1I_InMonitor {
public:
    bool     in_tx            = false;
    bool     tlb_resolved     = false;
    bool     in_refill_stall  = false;
    bool     expect_alloc_cyc = false;
    uint64_t mon_seq_id       = 0;
    L1I_InTx cur_tx{};

    void on_reset() {
        in_tx = false; tlb_resolved = false; in_refill_stall = false; expect_alloc_cyc = false;
    }

    void sample_before_posedge(const VL1I_Cache_dv* dut, uint64_t cyc, L1I_Checker& chk) {
        if (dut->reset) {
            on_reset();
            chk.on_reset(cyc);
            return;
        }

        bool inv_now = (dut->cache_inv_all != 0);
        if (!dut->cpu_req_valid) {
            if (in_tx) chk.record_protocol_error(cyc, mon_seq_id, "cpu_req_valid dropped mid-transaction");
            in_tx = false; tlb_resolved = false; in_refill_stall = false; expect_alloc_cyc = false;
            chk.on_idle(cyc, inv_now);
            return;
        }

        if (!in_tx) {
            in_tx            = true;
            tlb_resolved     = false;
            in_refill_stall  = false;
            expect_alloc_cyc = false;
            mon_seq_id++;
            cur_tx                  = L1I_InTx{};
            cur_tx.seq_id           = mon_seq_id;
            cur_tx.start_cycle      = cyc;
            cur_tx.pc               = dut->cpu_pc;
            cur_tx.pa_ppn           = dut->cpu_pa_ppn & 0xFFFFFU;
        } else if (dut->cpu_pc != cur_tx.pc) {
            chk.record_protocol_error(cyc, mon_seq_id, "cpu_pc changed while stalled");
        }

        if (!tlb_resolved) {
            if (dut->cpu_page_fault || dut->cpu_tlb_hit) {
                tlb_resolved      = true;
                cur_tx.page_fault = (dut->cpu_page_fault != 0);
                cur_tx.tlb_hit    = (dut->cpu_tlb_hit != 0);
                cur_tx.pa_ppn     = dut->cpu_pa_ppn & 0xFFFFFU;
            } else {
                cur_tx.tlb_wait_cycles++;
                if (inv_now) {
                    cur_tx.inv_during_stall = true;
                    chk.on_stall_inv(cyc, mon_seq_id, false);
                }
                return;
            }
        } else if (in_refill_stall) {
            if ((dut->cpu_pa_ppn & 0xFFFFFU) != cur_tx.pa_ppn ||
                (dut->cpu_page_fault != 0) != cur_tx.page_fault ||
                (dut->cpu_tlb_hit != 0) != cur_tx.tlb_hit) {
                chk.record_protocol_error(cyc, mon_seq_id, "TLB inputs changed during refill stall");
            }
        }

        bool is_alloc_cyc = expect_alloc_cyc;
        expect_alloc_cyc  = (dut->m_axi_rvalid && dut->m_axi_rready && dut->m_axi_rlast);

        if (dut->cpu_stall) {
            if (inv_now) {
                cur_tx.inv_during_stall = true;
                if (!in_refill_stall && !cur_tx.page_fault) cur_tx.inv_launch_delay++;
                chk.on_stall_inv(cyc, mon_seq_id, is_alloc_cyc);
            }
            if (dut->perf_miss_pulse) in_refill_stall = true;
            if (is_alloc_cyc)         in_refill_stall = false; // Next cycle is COMPARE
            return;
        }

        // Transaction completes on this cycle
        cur_tx.inv_on_complete = inv_now;
        chk.write_input(cur_tx);
        in_tx = false; tlb_resolved = false; in_refill_stall = false; expect_alloc_cyc = false;
    }
};

// ----------------------------------------------------------------------------
// 5. Passive Pin-Level Output & AXI4 Monitor (const VL1I_Cache_dv* ONLY)
// ----------------------------------------------------------------------------
class L1I_OutMonitor {
public:
    bool                 in_tx            = false;
    bool                 expect_alloc_cyc = false;
    uint64_t             mon_seq_id       = 0;
    L1I_OutTx            cur_out{};
    Axi4StabilityMonitor axi_mon;

    static bool fetch_line_is_zero(const VL1I_Cache_dv* dut) {
        return (dut->cpu_fetch_line[0] == 0U && dut->cpu_fetch_line[1] == 0U &&
                dut->cpu_fetch_line[2] == 0U && dut->cpu_fetch_line[3] == 0U);
    }

    void on_reset() {
        in_tx = false; expect_alloc_cyc = false; axi_mon.reset();
    }

    void sample_before_posedge(const VL1I_Cache_dv* dut, uint64_t cyc, L1I_Checker& chk) {
        if (dut->reset) {
            on_reset();
            return;
        }

        // AXI4 AR channel stability & mutual exclusion checks
        std::string aerr = axi_mon.check_ar(dut->m_axi_arvalid, dut->m_axi_arready, dut->m_axi_araddr,
                                            dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst);
        if (!aerr.empty()) chk.record_protocol_error(cyc, mon_seq_id, aerr);
        if (dut->m_axi_arvalid && dut->m_axi_rready)
            chk.record_protocol_error(cyc, mon_seq_id, "ARVALID and RREADY asserted simultaneously");
        if (dut->cache_inv_all && dut->perf_miss_pulse)
            chk.record_protocol_error(cyc, mon_seq_id, "perf_miss_pulse asserted during cache_inv_all");

        if (!dut->cpu_req_valid) {
            if (dut->cpu_stall || dut->perf_miss_pulse || dut->cpu_bus_fault ||
                dut->m_axi_arvalid || dut->m_axi_rready ||
                dut->cpu_instr_out != 0 || !fetch_line_is_zero(dut)) {
                chk.record_protocol_error(cyc, 0, "Non-zero activity/output while cpu_req_valid=0");
            }
            in_tx = false; expect_alloc_cyc = false;
            return;
        }

        if (!in_tx) {
            in_tx            = true;
            expect_alloc_cyc = false;
            mon_seq_id++;
            cur_out        = L1I_OutTx{};
            cur_out.seq_id = mon_seq_id;
        }

        // TLB miss stall invariant
        if (!dut->cpu_tlb_hit && !dut->cpu_page_fault) {
            if (!dut->cpu_stall || dut->m_axi_arvalid || dut->m_axi_rready ||
                dut->perf_miss_pulse || dut->cpu_bus_fault ||
                dut->cpu_instr_out != 0 || !fetch_line_is_zero(dut)) {
                chk.record_protocol_error(cyc, mon_seq_id, "TLB miss stall invariant violated");
            }
            return;
        }

        if (dut->perf_miss_pulse) cur_out.miss_pulses++;

        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            cur_out.ar_count++;
            cur_out.ar_addr = dut->m_axi_araddr;
            if (dut->m_axi_arlen != 3 || dut->m_axi_arsize != 2 || dut->m_axi_arburst != 1 ||
                (dut->m_axi_araddr & 0xFU) != 0) {
                chk.record_protocol_error(cyc, mon_seq_id, "Invalid AXI4 AR burst attributes/alignment");
            }
            chk.cov.hit("axi/ar_burst");
        }
        if (dut->m_axi_arvalid && !dut->m_axi_arready) {
            cur_out.ar_wait_cycles++;
            chk.cov.hit("axi/ar_wait");
        }
        if (dut->m_axi_rready && !dut->m_axi_rvalid) {
            cur_out.r_wait_cycles++;
            chk.cov.hit("axi/r_wait");
        }

        bool is_alloc_cyc = expect_alloc_cyc;
        expect_alloc_cyc  = false;
        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            cur_out.r_beats++;
            if (dut->m_axi_rresp != 0) cur_out.saw_rresp_err = true;
            if (dut->m_axi_rlast) expect_alloc_cyc = true;
        }
        if (is_alloc_cyc && dut->cache_inv_all) cur_out.saw_inv_on_alloc = true;

        if (dut->cpu_stall) {
            if (dut->cpu_bus_fault || dut->cpu_instr_out != 0 || !fetch_line_is_zero(dut)) {
                chk.record_protocol_error(cyc, mon_seq_id, "Non-zero fault/data output while cpu_stall=1");
            }
            return;
        }

        // Capture completion outputs
        cur_out.complete_cycle = cyc;
        for (int w = 0; w < 4; ++w) cur_out.fetch_line[w] = dut->cpu_fetch_line[w];
        cur_out.instr_out = dut->cpu_instr_out;
        cur_out.bus_fault = (dut->cpu_bus_fault != 0);
        chk.write_output(cur_out);
        in_tx = false; expect_alloc_cyc = false;
    }
};

// ----------------------------------------------------------------------------
// 6. Driver (Drives CPU/TLB/Control Pins + AXI4 Read-Only Slave BFM)
// ----------------------------------------------------------------------------
class L1I_Driver {
public:
    Axi4ReadSlave32 axi;
    uint64_t        next_seq_id = 1;

    explicit L1I_Driver(uint32_t seed) : axi(seed) {}

    template <typename TickFn>
    void apply_reset(VL1I_Cache_dv* dut, int cycles, uint32_t next_pc, TickFn&& tick_fn) {
        axi.reset();
        dut->reset          = 1;
        dut->cpu_req_valid  = 0;
        dut->cpu_pc         = 0;
        dut->cpu_next_pc    = next_pc;
        dut->cpu_pa_ppn     = 0;
        dut->cpu_tlb_hit    = 1;
        dut->cpu_page_fault = 0;
        dut->cache_inv_all  = 0;
        for (int i = 0; i < cycles; ++i) tick_fn(true);
        dut->reset = 0;
    }

    template <typename TickFn>
    void drive_tx(VL1I_Cache_dv* dut, const L1I_Stim& st, uint32_t next_pc,
                  TickFn&& tick_fn, L1I_Checker& chk, uint64_t& cyc_ref) {
        if (st.reset_cycles > 0) {
            apply_reset(dut, st.reset_cycles, next_pc, tick_fn);
            return;
        }

        uint64_t seq_id = st.req_valid ? next_seq_id++ : 0;
        axi.arm(st.axi);
        axi.idle_rresp_noise = st.idle_rresp_noise;
        axi.clear_faults();
        if (st.fault_resp != 0) {
            axi.inject_rd_fault(st.fault_resp, st.fault_beat, 0, 0, true);
        }

        int  tlb_rem        = st.tlb_wait;
        bool first_cyc      = true;
        bool inv_sent       = false;
        bool alloc_next_cyc = false;
        bool was_stalled    = false;
        int  guard          = 0;

        do {
            dut->cpu_req_valid = st.req_valid;
            dut->cpu_pc        = st.pc;
            dut->cache_inv_all = (first_cyc ? st.inv_all : 0);
            if (st.inv_on_alloc && !inv_sent && alloc_next_cyc) {
                dut->cache_inv_all = 1;
                inv_sent           = true;
            }
            if (tlb_rem > 0) {
                dut->cpu_tlb_hit    = 0;
                dut->cpu_page_fault = 0;
                dut->cpu_pa_ppn     = (0xDEAD0U ^ static_cast<uint32_t>(tlb_rem & 0xFU)) & 0xFFFFFU;
                tlb_rem--;
            } else if (st.page_fault) {
                dut->cpu_tlb_hit    = st.tlb_hit_on_fault;
                dut->cpu_page_fault = 1;
                dut->cpu_pa_ppn     = st.pa_ppn & 0xFFFFFU;
            } else {
                dut->cpu_tlb_hit    = 1;
                dut->cpu_page_fault = 0;
                dut->cpu_pa_ppn     = st.pa_ppn & 0xFFFFFU;
            }

            // Lookahead cpu_next_pc: hold st.pc while stalled, advance to next_pc on completing cycle
            dut->cpu_next_pc = st.pc;
            axi.drive_outputs(dut, false);
            dut->eval();
            was_stalled = (dut->cpu_stall != 0);
            if (!was_stalled) dut->cpu_next_pc = next_pc;

            // Track local R-last handshake so Driver knows when ALLOCATE occurs (zero Monitor coupling)
            bool saw_rlast = (dut->m_axi_rvalid && dut->m_axi_rready && dut->m_axi_rlast);
            tick_fn(false);
            alloc_next_cyc = saw_rlast;
            first_cyc      = false;

            if (++guard > 250) {
                chk.record_protocol_error(cyc_ref, seq_id, "Watchdog timeout (" + st.desc + ")");
                break;
            }
        } while (st.req_valid && was_stalled);
    }
};

// ----------------------------------------------------------------------------
// 7. Top-Level Simulation Entry Point
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "verif/Fetch/L1I_Cache/L1I_Cache.trace");
    dv::SimContext<VL1I_Cache_dv> sim(opt.vcd_trace, "L1I_Cache_waveform.vcd");

    L1I_Generator  gen;
    L1I_Driver     drv(opt.seed);
    L1I_InMonitor  in_mon;
    L1I_OutMonitor out_mon;
    L1I_Checker    chk(opt.trace_file_path, opt.seed);

    gen.generate(opt.seed, opt.len);

    auto tick = [&](bool in_rst) {
        drv.axi.drive_outputs(sim.dut.get(), in_rst);
        sim.dut->eval();
        // Passive pin-level monitors observe DUT before rising clock edge
        in_mon.sample_before_posedge(sim.dut.get(), sim.cycle, chk);
        out_mon.sample_before_posedge(sim.dut.get(), sim.cycle, chk);
        if (!in_rst) drv.axi.step_before_posedge(sim.dut.get());
        sim.tick();
    };

    // Initial reset with lookahead pre-load of first instruction PC
    uint32_t first_pc = (!gen.q.empty() && gen.q.front().req_valid) ? gen.q.front().pc : 0U;
    drv.apply_reset(sim.dut.get(), 3, first_pc, tick);

    // Execute stimulus queue
    while (!gen.q.empty()) {
        L1I_Stim st = gen.q.front();
        gen.q.pop();
        uint32_t next_pc = (!gen.q.empty() && gen.q.front().req_valid) ? gen.q.front().pc : st.pc;
        drv.drive_tx(sim.dut.get(), st, next_pc, tick, chk, sim.cycle);
    }

    std::string extra = "Hits=" + std::to_string(chk.cnt_hits) +
                        " Misses=" + std::to_string(chk.cnt_misses) +
                        " BusFaults=" + std::to_string(chk.cnt_bus_faults) +
                        " PageFaults=" + std::to_string(chk.cnt_page_faults) +
                        " Invs=" + std::to_string(chk.cnt_invs) +
                        " ARs=" + std::to_string(chk.cnt_ar_bursts);
    chk.trace.log_footer(opt.seed, sim.cycle, chk.total, chk.pass, chk.fail, extra);
    chk.cov.write_json(opt.cov_out_path, "L1I_Cache", opt.seed, sim.cycle, chk.total, chk.pass, chk.fail);
    dv::print_dv_summary("L1I_Cache", opt.seed, sim.cycle, chk.total, chk.pass, chk.fail, opt.trace_file_path, {
        {"Cache Hits / Misses", std::to_string(chk.cnt_hits) + " / " + std::to_string(chk.cnt_misses)},
        {"Bus / Page Faults",   std::to_string(chk.cnt_bus_faults) + " / " + std::to_string(chk.cnt_page_faults)},
        {"FENCE.I / AXI ARs",   std::to_string(chk.cnt_invs) + " / " + std::to_string(chk.cnt_ar_bursts)},
        {"Coverage Bins",       std::to_string(chk.cov.covered_bins()) + " / " + std::to_string(chk.cov.total_bins())}
    });
    return (chk.fail == 0 && chk.total > 0) ? 0 : 1;
}
