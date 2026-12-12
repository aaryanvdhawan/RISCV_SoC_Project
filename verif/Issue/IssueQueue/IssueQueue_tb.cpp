// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: IssueQueue (Issue)
// Location: verif/Issue/IssueQueue/IssueQueue_tb.cpp
// Derived strictly from RTL Documentation:
//   docs/rtl_docs_db/Issue/IssueQueue.json
//
// Architecture:
//   1. IssueQueue_Generator  : Directed suites + corner cases + seeded
//                              constrained-random & negative/GIGO sequences
//   2. IssueQueue_Driver     : Drives DUT inputs and assigns monotonic seq_id
//   3. IssueQueue_InMonitor  : Passive pin-level input observer (const VDut*)
//   4. IssueQueue_OutMonitor : Passive pin-level output observer (const VDut*)
//   5. IssueQueue_Checker    : Independent spec-derived Golden Reference Model
//                              + black-box functional coverage collector
// ============================================================================

#include "VIssueQueue_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

namespace {

// Documented Default Parameters (docs/rtl_docs_db/Issue/IssueQueue.json)
constexpr int DEPTH      = 20;
constexpr int DISPATCH_W = 4;
constexpr int ISSUE_W    = 5;
constexpr int NUM_WAKEUP = 9;
constexpr int TAG_W      = 7;
constexpr int PAYLOAD_W  = 32;

constexpr uint8_t  TAG_MASK   = (1U << TAG_W) - 1U;  // 0x7F
constexpr uint8_t  ROB_MASK   = 0x3FU;               // 6-bit
constexpr uint8_t  PORT_MASK  = (1U << ISSUE_W) - 1U;// 0x1F
constexpr uint8_t  BMASK_MASK = 0x0FU;               // 4-bit
constexpr uint8_t  CLASS_MASK = 0x03U;               // 2-bit
constexpr uint8_t  DISP_MASK  = (1U << DISPATCH_W) - 1U; // 0x0F
constexpr uint16_t WAKE_MASK  = (1U << NUM_WAKEUP) - 1U; // 0x1FF

// ----------------------------------------------------------------------------
// Unpacked Lane / Port Helper Structs
// ----------------------------------------------------------------------------
struct DispLane {
    bool     valid      = false;
    uint8_t  rob_idx    = 0;
    uint8_t  prd        = 0;
    bool     rd_we      = false;
    bool     rd_is_fp   = false;
    uint8_t  src1_tag   = 0;
    bool     src1_is_fp = false;
    bool     src1_rdy   = true;
    uint8_t  src2_tag   = 0;
    bool     src2_is_fp = false;
    bool     src2_rdy   = true;
    uint8_t  src3_tag   = 0;
    bool     src3_rdy   = true;
    uint8_t  port_mask  = PORT_MASK;
    uint8_t  fu_class   = 0;
    uint8_t  bmask      = 0;
    uint32_t payload    = 0;
};

struct WakeupPort {
    bool    valid = false;
    bool    is_fp = false;
    uint8_t tag   = 0;
};

struct IssPort {
    bool     valid      = false;
    uint8_t  rob_idx    = 0;
    uint8_t  prd        = 0;
    bool     rd_we      = false;
    bool     rd_is_fp   = false;
    uint8_t  src1_tag   = 0;
    bool     src1_is_fp = false;
    uint8_t  src2_tag   = 0;
    bool     src2_is_fp = false;
    uint8_t  src3_tag   = 0;
    uint8_t  fu_class   = 0;
    uint8_t  bmask      = 0;
    uint32_t payload    = 0;

    bool operator==(const IssPort& o) const {
        return valid == o.valid &&
               rob_idx == o.rob_idx &&
               prd == o.prd &&
               rd_we == o.rd_we &&
               rd_is_fp == o.rd_is_fp &&
               src1_tag == o.src1_tag &&
               src1_is_fp == o.src1_is_fp &&
               src2_tag == o.src2_tag &&
               src2_is_fp == o.src2_is_fp &&
               src3_tag == o.src3_tag &&
               fu_class == o.fu_class &&
               bmask == o.bmask &&
               payload == o.payload;
    }
};

// ----------------------------------------------------------------------------
// Input & Output Cycle Transactions
// ----------------------------------------------------------------------------
struct IssueQueue_InTx {
    uint64_t      seq_id      = 0;
    uint64_t      start_cycle = 0;
    dv::NegPolicy neg_policy  = dv::NegPolicy::NORMAL;
    std::string   desc;

    bool    reset              = false;
    bool    flush_all          = false;
    bool    br_resolve_valid   = false;
    bool    br_resolve_mispred = false;
    uint8_t br_resolve_ckpt_id = 0;

    std::array<uint8_t, 4>             fu_avail_cnt{7, 7, 7, 7};
    std::array<WakeupPort, NUM_WAKEUP> wakeup{};
    std::array<DispLane, DISPATCH_W>   disp{};

    uint8_t disp_valid_mask() const {
        uint8_t m = 0;
        for (int k = 0; k < DISPATCH_W; ++k) {
            if (disp[k].valid) m |= static_cast<uint8_t>(1U << k);
        }
        return m;
    }

    uint16_t wakeup_valid_mask() const {
        uint16_t m = 0;
        for (int w = 0; w < NUM_WAKEUP; ++w) {
            if (wakeup[w].valid) m |= static_cast<uint16_t>(1U << w);
        }
        return m;
    }

    uint16_t pack_fu_avail() const {
        uint16_t v = 0;
        for (int c = 0; c < 4; ++c) {
            v |= static_cast<uint16_t>((fu_avail_cnt[c] & 0x7U) << (c * 3));
        }
        return v;
    }
};

struct IssueQueue_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;

    bool    disp_ready = false;
    uint8_t iq_count   = 0;
    bool    iq_empty   = false;
    bool    iq_full    = false;

    std::array<IssPort, ISSUE_W> iss{};

    uint8_t iss_valid_mask() const {
        uint8_t m = 0;
        for (int p = 0; p < ISSUE_W; ++p) {
            if (iss[p].valid) m |= static_cast<uint8_t>(1U << p);
        }
        return m;
    }
};

// Helper to construct a clean default cycle tx
IssueQueue_InTx make_idle_tx(const std::string& desc = "idle",
                             std::array<uint8_t, 4> fu = {7, 7, 7, 7}) {
    IssueQueue_InTx tx;
    tx.desc         = desc;
    tx.fu_avail_cnt = fu;
    return tx;
}

IssueQueue_InTx make_reset_tx(const std::string& desc = "reset") {
    IssueQueue_InTx tx;
    tx.reset        = true;
    tx.desc         = desc;
    tx.fu_avail_cnt = {0, 0, 0, 0};
    return tx;
}

DispLane make_op(uint8_t rob,
                 uint8_t prd,
                 bool rd_we,
                 bool rd_fp,
                 uint8_t s1_tag, bool s1_fp, bool s1_rdy,
                 uint8_t s2_tag, bool s2_fp, bool s2_rdy,
                 uint8_t s3_tag, bool s3_rdy,
                 uint8_t port_mask,
                 uint8_t fu_class,
                 uint8_t bmask,
                 uint32_t payload) {
    DispLane l;
    l.valid      = true;
    l.rob_idx    = rob & ROB_MASK;
    l.prd        = prd & TAG_MASK;
    l.rd_we      = rd_we;
    l.rd_is_fp   = rd_fp;
    l.src1_tag   = s1_tag & TAG_MASK;
    l.src1_is_fp = s1_fp;
    l.src1_rdy   = s1_rdy;
    l.src2_tag   = s2_tag & TAG_MASK;
    l.src2_is_fp = s2_fp;
    l.src2_rdy   = s2_rdy;
    l.src3_tag   = s3_tag & TAG_MASK;
    l.src3_rdy   = s3_rdy;
    l.port_mask  = port_mask & PORT_MASK;
    l.fu_class   = fu_class & CLASS_MASK;
    l.bmask      = bmask & BMASK_MASK;
    l.payload    = payload;
    return l;
}

// ============================================================================
// 1. GENERATOR: Directed Test Suites + Corner Cases + Weighted Random Stress
// ============================================================================
class IssueQueue_Generator {
public:
    std::queue<IssueQueue_InTx> tx_queue;
    uint32_t                    next_uid = 1;

    void push(const IssueQueue_InTx& tx) { tx_queue.push(tx); }

    void push_flush(const std::string& desc = "cleanup_flush") {
        auto tx      = make_idle_tx(desc, {7, 7, 7, 7});
        tx.flush_all = true;
        push(tx);
        push(make_idle_tx("post_flush_idle"));
    }

    // ------------------------------------------------------------------------
    // Directed Suite A: Basic Dispatch, Sparse Lanes & Bit-Exact Payload Check
    // ------------------------------------------------------------------------
    void gen_directed_basic_and_payload() {
        // Initial reset (3 cycles)
        for (int i = 0; i < 3; ++i) push(make_reset_tx("init_reset"));
        push(make_idle_tx("post_reset_idle"));

        // 1-lane dispatch with extreme bit patterns
        {
            auto tx = make_idle_tx("dir_1lane_extremes");
            tx.disp[0] = make_op(0x3F, 0x7F, true, true,
                                 0x7F, true, true,
                                 0x00, false, true,
                                 0x55, true,
                                 0x1F, 3, 0xF, 0xDEADBEEFU);
            push(tx);
            push(make_idle_tx("dir_1lane_issue"));
        }

        // 4-lane full dispatch with complementary bit patterns, issue all 4
        {
            auto tx = make_idle_tx("dir_4lane_payloads");
            tx.disp[0] = make_op(0x00, 0x00, false, false, 0x00, false, true, 0x7F, true,  true, 0x00, true, 0x1F, 0, 0x0, 0x00000000U);
            tx.disp[1] = make_op(0x15, 0x2A, true,  false, 0x2A, false, true, 0x55, false, true, 0x2A, true, 0x1F, 1, 0x5, 0xFFFFFFFFU);
            tx.disp[2] = make_op(0x2A, 0x55, false, true,  0x55, true,  true, 0x2A, true,  true, 0x55, true, 0x1F, 2, 0xA, 0xA5A55A5AU);
            tx.disp[3] = make_op(0x3F, 0x7F, true,  true,  0x7F, true,  true, 0x01, false, true, 0x7F, true, 0x1F, 3, 0xF, 0x5A5AA5A5U);
            push(tx);
            push(make_idle_tx("dir_4lane_issue"));
        }

        // Sparse disp_valid masks (0b1010, 0b0101, 0b1000, 0b0100, 0b0010, 0b0000)
        const uint8_t sparse_masks[] = {0xA, 0x5, 0x8, 0x4, 0x2, 0x9, 0x6, 0xC, 0x3, 0x0};
        for (uint8_t m : sparse_masks) {
            auto tx = make_idle_tx("dir_sparse_disp");
            for (int k = 0; k < DISPATCH_W; ++k) {
                // Put non-zero data even on invalid lanes to confirm invalid lanes are ignored
                tx.disp[k] = make_op(static_cast<uint8_t>((m * 4 + k) & 0x3F),
                                     static_cast<uint8_t>((0x10 + k) & 0x7F),
                                     (k & 1) != 0, (k & 2) != 0,
                                     static_cast<uint8_t>(k + 1), false, true,
                                     static_cast<uint8_t>(k + 5), true, true,
                                     static_cast<uint8_t>(k + 9), true,
                                     0x1F, static_cast<uint8_t>(k), 0x0,
                                     0x10000000U | (static_cast<uint32_t>(m) << 8) | k);
                tx.disp[k].valid = ((m >> k) & 1U) != 0;
            }
            push(tx);
            push(make_idle_tx("dir_sparse_issue"));
        }
    }

    // ------------------------------------------------------------------------
    // Directed Suite B: 3-Source Domain-Qualified Wakeup, Same-Cycle Bypass,
    //                   Dispatch Snooping, Persistence, & All 9 CDB Ports
    // ------------------------------------------------------------------------
    void gen_directed_wakeup_and_domains() {
        // Test every wakeup port w = 0..8, plus domain mismatch rejection on src1, src2, src3
        {
            // Entry 0: waiting on src1 (INT, tag 0x11)
            // Entry 1: waiting on src1 (FP,  tag 0x11) -> same tag, opposite domain!
            // Entry 2: waiting on src2 (INT, tag 0x22)
            // Entry 3: waiting on src2 (FP,  tag 0x22)
            auto tx = make_idle_tx("dir_domain_disp_s1s2");
            tx.disp[0] = make_op(1, 10, true, false, 0x11, false, false, 0, false, true,  0, true, 0x1F, 0, 0, 0xB001);
            tx.disp[1] = make_op(2, 11, true, true,  0x11, true,  false, 0, false, true,  0, true, 0x1F, 0, 0, 0xB002);
            tx.disp[2] = make_op(3, 12, true, false, 0,    false, true,  0x22, false, false, 0, true, 0x1F, 0, 0, 0xB003);
            tx.disp[3] = make_op(4, 13, true, true,  0,    false, true,  0x22, true,  false, 0, true, 0x1F, 0, 0, 0xB004);
            push(tx);

            // Cycle 1: Broadcast matching tags with wakeup_valid = 0 -> NONE should wake up!
            auto w0 = make_idle_tx("dir_wakeup_invalid_gated");
            w0.wakeup[0] = {false, false, 0x11};
            w0.wakeup[1] = {false, true,  0x11};
            w0.wakeup[2] = {false, false, 0x22};
            w0.wakeup[3] = {false, true,  0x22};
            push(w0);

            // Cycle 2: Wakeup FP 0x11 on port 0 and INT 0x22 on port 8 -> ONLY entries 1 & 2 issue same-cycle!
            auto w1 = make_idle_tx("dir_wakeup_domain_split_1");
            w1.wakeup[0] = {true, true,  0x11};
            w1.wakeup[8] = {true, false, 0x22};
            push(w1);

            // Cycle 3: Wakeup INT 0x11 on port 4 and FP 0x22 on port 7 -> remaining entries 0 & 3 issue!
            auto w2 = make_idle_tx("dir_wakeup_domain_split_2");
            w2.wakeup[4] = {true, false, 0x11};
            w2.wakeup[7] = {true, true,  0x22};
            push(w2);
        }

        // Test src3 (always FP!), tag 0x00 and tag 0x7F boundaries, and all 3 sources waking on same cycle
        {
            auto tx = make_idle_tx("dir_src3_and_3src_disp");
            // Entry 0: src3 unready (tag 0x33, always FP)
            tx.disp[0] = make_op(5, 14, true, true,  0, false, true,  0, false, true,  0x33, false, 0x1F, 0, 0, 0xB005);
            // Entry 1: all 3 sources unready (src1=INT 0x00, src2=FP 0x7F, src3=FP 0x00)
            tx.disp[1] = make_op(6, 15, true, true,  0x00, false, false, 0x7F, true, false, 0x00, false, 0x1F, 1, 0, 0xB006);
            // Entry 2: waiting on src1 (INT 0x44) and src2 (INT 0x44) — same tag on both sources!
            tx.disp[2] = make_op(7, 16, true, false, 0x44, false, false, 0x44, false, false, 0, true, 0x1F, 2, 0, 0xB007);
            push(tx);

            // Cycle 1: Broadcast INT 0x33 -> MUST NOT wake up Entry 0's src3 (always FP!)
            auto w_bad = make_idle_tx("dir_src3_int_mismatch");
            w_bad.wakeup[1] = {true, false, 0x33};
            push(w_bad);

            // Cycle 2: Broadcast FP 0x33 on port 2 -> wakes Entry 0 same-cycle!
            // Also wake ONLY src1 (INT 0x00) of Entry 1 (tests wakeup persistence while src2/src3 still unready)
            auto w_p1 = make_idle_tx("dir_src3_fp_match_and_partial");
            w_p1.wakeup[2] = {true, true,  0x33};
            w_p1.wakeup[3] = {true, false, 0x00};
            push(w_p1);

            // Cycle 3: Idle (wakeup=0), Entry 1's src1 must stay latched ready, still waiting on src2 & src3
            push(make_idle_tx("dir_wakeup_persist_wait"));

            // Cycle 4: Broadcast FP 0x7F on port 5 and FP 0x00 on port 6, plus INT 0x44 on port 1 -> Entries 1 & 2 issue!
            auto w_p2 = make_idle_tx("dir_wakeup_remaining_ports");
            w_p2.wakeup[5] = {true, true,  0x7F};
            w_p2.wakeup[6] = {true, true,  0x00};
            w_p2.wakeup[1] = {true, false, 0x44};
            push(w_p2);
        }

        // Dispatch-cycle wakeup snooping (all 3 sources + domain mismatch non-snoop)
        {
            auto tx = make_idle_tx("dir_disp_snoop");
            // Lane 0: all 3 sources unready, all 3 match same-cycle wakeup -> must latch rdy=1 and issue NEXT cycle!
            tx.disp[0] = make_op(8, 20, true, true, 0x12, false, false, 0x34, true, false, 0x56, false, 0x1F, 0, 0, 0xB010);
            // Lane 1: src1 (FP 0x12) has opposite domain of INT 0x12 wakeup -> must NOT latch rdy=1!
            tx.disp[1] = make_op(9, 21, true, true, 0x12, true,  false, 0x34, true, true,  0x56, true,  0x1F, 0, 0, 0xB011);
            // Lane 2: src3 (FP 0x12) vs INT 0x12 wakeup -> must NOT latch rdy=1!
            tx.disp[2] = make_op(10, 22, true, true, 0, false, true, 0, false, true, 0x12, false, 0x1F, 0, 0, 0xB012);
            tx.wakeup[0] = {true, false, 0x12};
            tx.wakeup[4] = {true, true,  0x34};
            tx.wakeup[8] = {true, true,  0x56};
            push(tx);

            // Next cycle with wakeup_valid = 0: ONLY Lane 0 should issue! Lanes 1 & 2 must remain resident!
            push(make_idle_tx("dir_disp_snoop_verify"));

            // Now wake FP 0x12 -> Lanes 1 & 2 both issue same-cycle!
            auto w = make_idle_tx("dir_disp_snoop_cleanup");
            w.wakeup[3] = {true, true, 0x12};
            push(w);
        }
    }

    // ------------------------------------------------------------------------
    // Directed Suite C: Age-Matrix Oldest-First & Non-Compacting Slot Inversion
    // ------------------------------------------------------------------------
    void gen_directed_age_and_slot_inversion() {
        // Step 1: Dispatch A0..A3 (ready, FU class 0) into slots 0..3 while fu_avail=0
        {
            auto tx = make_idle_tx("dir_age_disp_A", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(static_cast<uint8_t>(k), static_cast<uint8_t>(10 + k),
                                     true, false, 0, false, true, 0, false, true, 0, true,
                                     0x1F, 0, 0, 0xA000U + k);
            }
            push(tx);
        }
        // Step 2: Dispatch B0..B3 (unready on tag 0x50, FU class 1) into slots 4..7
        {
            auto tx = make_idle_tx("dir_age_disp_B", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(static_cast<uint8_t>(4 + k), static_cast<uint8_t>(20 + k),
                                     true, false, 0x50, false, false, 0, false, true, 0, true,
                                     0x1F, 1, 0, 0xB000U + k);
            }
            push(tx);
        }
        // Step 3: Free A0..A3 by allowing class 0 (slots 0..3 become free; B0..B3 stay in slots 4..7)
        // Verify A0, A1, A2, A3 issue on ports 0, 1, 2, 3 in exact lane order!
        push(make_idle_tx("dir_age_issue_A", {7, 0, 0, 0}));

        // Step 4: Dispatch younger C0..C3 (ready, FU class 1) -> claim lowest-indexed free slots 0..3!
        // Now C0..C3 live in slots 0..3 while OLDER B0..B3 live in slots 4..7!
        {
            auto tx = make_idle_tx("dir_age_disp_C_inverted", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(static_cast<uint8_t>(8 + k), static_cast<uint8_t>(30 + k),
                                     true, false, 0, false, true, 0, false, true, 0, true,
                                     0x1F, 1, 0, 0xC000U + k);
            }
            push(tx);
        }

        // Step 5: Wake B0..B3 and allow 1 FU of class 1 per cycle -> MUST issue B0, B1, B2, B3, then C0, C1, C2, C3!
        {
            auto w = make_idle_tx("dir_age_wake_B_issue1", {0, 1, 0, 0});
            w.wakeup[0] = {true, false, 0x50};
            push(w);
            for (int i = 0; i < 7; ++i) {
                push(make_idle_tx("dir_age_drain_1by1", {0, 1, 0, 0}));
            }
        }

        // Step 6: 5-wide simultaneous issue test (ports 0..4 all active in 1 cycle)
        {
            auto t1 = make_idle_tx("dir_5wide_disp1", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                t1.disp[k] = make_op(static_cast<uint8_t>(20 + k), static_cast<uint8_t>(40 + k),
                                     true, false, 0, false, true, 0, false, true, 0, true,
                                     0x1F, 2, 0, 0x5000U + k);
            }
            push(t1);
            auto t2 = make_idle_tx("dir_5wide_disp2", {0, 0, 0, 0});
            t2.disp[0] = make_op(24, 44, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 2, 0, 0x5004U);
            t2.disp[1] = make_op(25, 45, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 2, 0, 0x5005U);
            push(t2);
            // Issue 5 at once (oldest 5: 0x5000..0x5004 on ports 0..4), then remaining 1 (0x5005 on port 0)
            push(make_idle_tx("dir_5wide_issue_5", {7, 7, 5, 7}));
            push(make_idle_tx("dir_5wide_issue_1", {7, 7, 5, 7}));
        }
    }

    // ------------------------------------------------------------------------
    // Directed Suite D: Port-Mask Filtering & FU Availability Contention
    // ------------------------------------------------------------------------
    void gen_directed_port_mask_and_fu_avail() {
        // Test 1: Port-mask filtering & reverse-port assignment
        // Op0 (oldest): port 4 only (0x10)
        // Op1:          port 2 only (0x04)
        // Op2:          port 0 only (0x01)
        // Op3 (young):  ports 1 & 3 (0x0A) -> should take port 1 (not port 3!)
        {
            auto tx = make_idle_tx("dir_pmask_disp", {0, 0, 0, 0});
            tx.disp[0] = make_op(1, 1, true, false, 0, false, true, 0, false, true, 0, true, 0x10, 0, 0, 0xD000);
            tx.disp[1] = make_op(2, 2, true, false, 0, false, true, 0, false, true, 0, true, 0x04, 0, 0, 0xD001);
            tx.disp[2] = make_op(3, 3, true, false, 0, false, true, 0, false, true, 0, true, 0x01, 0, 0, 0xD002);
            tx.disp[3] = make_op(4, 4, true, false, 0, false, true, 0, false, true, 0, true, 0x0A, 0, 0, 0xD003);
            push(tx);
            push(make_idle_tx("dir_pmask_issue", {7, 7, 7, 7}));
        }

        // Test 2: Sequential port-order resource contention (p=0 runs before p=1!)
        // Op0 (oldest): port 1 only (0x02), fu_class = 3
        // Op1 (younger): port 0 only (0x01), fu_class = 3
        // With fu_avail[3] = 1: port 0 runs first, picks Op1, decrements rem_avail[3] to 0 -> Op0 waits!
        {
            auto tx = make_idle_tx("dir_fu_port_order_disp", {0, 0, 0, 0});
            tx.disp[0] = make_op(10, 10, true, false, 0, false, true, 0, false, true, 0, true, 0x02, 3, 0, 0xD100);
            tx.disp[1] = make_op(11, 11, true, false, 0, false, true, 0, false, true, 0, true, 0x01, 3, 0, 0xD101);
            push(tx);
            push(make_idle_tx("dir_fu_port_order_c1", {7, 7, 7, 1}));
            push(make_idle_tx("dir_fu_port_order_c2", {7, 7, 7, 1}));
        }

        // Test 3: All 4 FU classes throttled independently (avail = {0, 1, 2, 3})
        {
            for (int c = 0; c < 4; ++c) {
                auto tx = make_idle_tx("dir_fu_4class_disp", {0, 0, 0, 0});
                for (int k = 0; k < 4; ++k) {
                    tx.disp[k] = make_op(static_cast<uint8_t>(c * 4 + k), static_cast<uint8_t>(c * 8 + k),
                                         true, false, 0, false, true, 0, false, true, 0, true,
                                         0x1F, static_cast<uint8_t>(c), 0, 0xD200U + c * 16 + k);
                }
                push(tx);
            }
            push(make_idle_tx("dir_fu_4class_t1", {0, 1, 2, 3})); // class1:1, class2:2, class3:2 (5 ports total!)
            push(make_idle_tx("dir_fu_4class_t2", {2, 2, 2, 2}));
            push(make_idle_tx("dir_fu_4class_t3", {6, 6, 6, 6}));
            push(make_idle_tx("dir_fu_4class_t4", {7, 7, 7, 7}));
        }
    }

    // ------------------------------------------------------------------------
    // Directed Suite E: Capacity Walk (0..20), disp_ready Boundary (16 vs 17),
    //                   Registered-Only Backpressure & Same-Cycle Disp+Issue
    // ------------------------------------------------------------------------
    void gen_directed_capacity_and_backpressure() {
        // Fill IQ to 16 (4 x 4) -> disp_ready MUST stay 1 at count=16
        for (int b = 0; b < 4; ++b) {
            auto tx = make_idle_tx("dir_cap_fill_to_16", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(static_cast<uint8_t>(b * 4 + k), static_cast<uint8_t>(b * 4 + k),
                                     true, false, 0, false, true, 0, false, true, 0, true,
                                     0x1F, 0, 0, 0xE000U + b * 4 + k);
            }
            push(tx);
        }

        // At iq_count=16 (disp_ready=1): Simultaneous issue 5 AND dispatch 4!
        // Must allocate into the 4 free slots (not freed slots); next count = 16 - 5 + 4 = 15!
        {
            auto tx = make_idle_tx("dir_cap_simul_5iss_4disp", {7, 7, 7, 7});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(static_cast<uint8_t>(20 + k), static_cast<uint8_t>(20 + k),
                                     true, false, 0, false, true, 0, false, true, 0, true,
                                     0x1F, 0, 0, 0xE100U + k);
            }
            push(tx);
        }

        // Currently at 15 -> dispatch 1 lane to hit 16, then 4 lanes to hit 20 (iq_full=1, disp_ready=0!)
        {
            auto tx1 = make_idle_tx("dir_cap_to_16", {0, 0, 0, 0});
            tx1.disp[0] = make_op(30, 30, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xE200U);
            push(tx1);

            auto tx4 = make_idle_tx("dir_cap_16_to_20_full", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx4.disp[k] = make_op(static_cast<uint8_t>(31 + k), static_cast<uint8_t>(31 + k),
                                      true, false, 0, false, true, 0, false, true, 0, true,
                                      0x1F, 0, 0, 0xE201U + k);
            }
            push(tx4);
        }

        // At iq_count=20 (iq_full=1, disp_ready=0): attempt dispatch while fu_avail=0 (MUST BE BLOCKED!)
        {
            auto tx = make_idle_tx("dir_cap_full_blocked_noiss", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(60, 60, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xBAD000U + k);
            }
            push(tx);
        }

        // At iq_count=20 (disp_ready=0): issue 2 ops (count -> 18) while ALSO driving disp_valid=0xF!
        // Because disp_ready is registered-only, dispatch MUST STILL BE BLOCKED on this cycle!
        {
            auto tx = make_idle_tx("dir_cap_reg_only_blocked_at_20", {2, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx.disp[k] = make_op(61, 61, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xBAD100U + k);
            }
            push(tx);
        }

        // Now at iq_count=18 (disp_ready=0): issue 1 op (count -> 17) while driving disp_valid=0xF -> STILL BLOCKED!
        {
            auto tx = make_idle_tx("dir_cap_reg_only_blocked_at_18", {1, 0, 0, 0});
            tx.disp[0] = make_op(62, 62, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xBAD200U);
            push(tx);
        }

        // Now at iq_count=17 (disp_ready=0): issue 5 ops (count -> 12) while driving disp_valid=0xF -> STILL BLOCKED!
        {
            auto tx = make_idle_tx("dir_cap_reg_only_blocked_at_17", {5, 0, 0, 0});
            tx.disp[0] = make_op(63, 63, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xBAD300U);
            push(tx);
        }

        // Also hit count=19 explicitly: currently 12 -> dispatch 4 (16) -> dispatch 3 (19, disp_ready=0, iq_full=0)
        {
            auto tx4 = make_idle_tx("dir_cap_12_to_16", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                tx4.disp[k] = make_op(static_cast<uint8_t>(40 + k), static_cast<uint8_t>(40 + k),
                                      true, false, 0, false, true, 0, false, true, 0, true,
                                      0x1F, 0, 0, 0xE300U + k);
            }
            push(tx4);

            auto tx3 = make_idle_tx("dir_cap_16_to_19", {0, 0, 0, 0});
            for (int k = 0; k < 3; ++k) {
                tx3.disp[k] = make_op(static_cast<uint8_t>(44 + k), static_cast<uint8_t>(44 + k),
                                      true, false, 0, false, true, 0, false, true, 0, true,
                                      0x1F, 0, 0, 0xE310U + k);
            }
            push(tx3);

            // At count=19 (disp_ready=0, iq_full=0): blocked dispatch check
            auto tx_blk = make_idle_tx("dir_cap_19_blocked", {0, 0, 0, 0});
            tx_blk.disp[0] = make_op(63, 63, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xBAD400U);
            push(tx_blk);
        }

        // Drain all 19 entries (4 cycles of 5-wide issue)
        for (int i = 0; i < 4; ++i) push(make_idle_tx("dir_cap_drain", {7, 7, 7, 7}));
    }

    // ------------------------------------------------------------------------
    // Directed Suite F: 4-Bit Branch Checkpoint Squash/Clear & Full Flush
    // ------------------------------------------------------------------------
    void gen_directed_branch_and_flush() {
        // Test correct branch resolution (mispred=0) on all 4 ckpt IDs 0..3:
        // Verify bit clear on (a) same-cycle issued ops, (b) surviving resident ops,
        // and (c) newly dispatched ops on the same cycle!
        for (uint8_t ckpt = 0; ckpt < 4; ++ckpt) {
            const uint8_t bit = static_cast<uint8_t>(1U << ckpt);
            // Dispatch 2 ops: Op0 (ready, bmask=0xF) will issue next cycle; Op1 (unready, bmask=0xF) will stay resident
            auto t1 = make_idle_tx("dir_br_clr_disp", {0, 0, 0, 0});
            t1.disp[0] = make_op(1, 1, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0xF, 0xF000U + ckpt);
            t1.disp[1] = make_op(2, 2, true, false, 0x60, false, false, 0, false, true, 0, true, 0x1F, 0, 0xF, 0xF010U + ckpt);
            push(t1);

            // Resolve correct on ckpt while:
            //   - Op0 issues (iss_bmask must be 0xF & ~bit!)
            //   - Op1 survives (resident bmask must clear bit!)
            //   - Op2 dispatches with disp_bmask = 0xF (latched bmask must clear bit!)
            auto t2 = make_idle_tx("dir_br_clr_resolve", {7, 7, 7, 7});
            t2.br_resolve_valid   = true;
            t2.br_resolve_mispred = false;
            t2.br_resolve_ckpt_id = ckpt;
            t2.disp[0] = make_op(3, 3, true, false, 0x60, false, false, 0, false, true, 0, true, 0x1F, 0, 0xF, 0xF020U + ckpt);
            push(t2);

            // Now fire MISPRED on the SAME ckpt! Neither Op1 nor Op2 should be squashed (bit was cleared)!
            // Also wake tag 0x60 -> both Op1 and Op2 issue with bmask = (0xF & ~bit)!
            auto t3 = make_idle_tx("dir_br_clr_verify_not_squashed", {7, 7, 7, 7});
            t3.br_resolve_valid   = true;
            t3.br_resolve_mispred = true;
            t3.br_resolve_ckpt_id = ckpt;
            t3.wakeup[0]          = {true, false, 0x60};
            push(t3);
            (void)bit;
        }

        // Test branch mispredict squash on all 4 ckpt IDs 0..3:
        // Verify: (a) matching resident ops are masked from same-cycle issue & cleared,
        //         (b) non-matching resident ops STILL issue on the same cycle,
        //         (c) incoming dispatch is SUPPRESSED on mispredict cycle!
        for (uint8_t ckpt = 0; ckpt < 4; ++ckpt) {
            const uint8_t bit = static_cast<uint8_t>(1U << ckpt);
            const uint8_t other = static_cast<uint8_t>(0xFU ^ bit);
            auto t1 = make_idle_tx("dir_br_misp_disp", {0, 0, 0, 0});
            // Op0 (oldest, bmask=bit): ready, MUST be squashed & blocked from issuing!
            t1.disp[0] = make_op(10, 10, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, bit, 0xF100U + ckpt);
            // Op1 (bmask=other): ready, MUST survive and issue on mispredict cycle!
            t1.disp[1] = make_op(11, 11, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, other, 0xF110U + ckpt);
            // Op2 (bmask=0xF): unready, MUST be squashed!
            t1.disp[2] = make_op(12, 12, true, false, 0x61, false, false, 0, false, true, 0, true, 0x1F, 0, 0xF, 0xF120U + ckpt);
            // Op3 (bmask=other): unready, MUST survive!
            t1.disp[3] = make_op(13, 13, true, false, 0x61, false, false, 0, false, true, 0, true, 0x1F, 0, other, 0xF130U + ckpt);
            push(t1);

            // Mispredict on ckpt while also attempting dispatch (must be suppressed!)
            auto t2 = make_idle_tx("dir_br_misp_squash", {7, 7, 7, 7});
            t2.br_resolve_valid   = true;
            t2.br_resolve_mispred = true;
            t2.br_resolve_ckpt_id = ckpt;
            t2.disp[0] = make_op(50, 50, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0x0, 0xBAD500U + ckpt);
            push(t2);

            // Wake tag 0x61 -> ONLY Op3 should still exist and issue!
            auto t3 = make_idle_tx("dir_br_misp_survivor_issue", {7, 7, 7, 7});
            t3.wakeup[2] = {true, false, 0x61};
            push(t3);
        }

        // Simultaneous wakeup + mispredict on same cycle: squashed entry MUST NOT issue!
        {
            auto t1 = make_idle_tx("dir_misp_vs_wakeup_disp", {0, 0, 0, 0});
            t1.disp[0] = make_op(14, 14, true, false, 0x65, false, false, 0, false, true, 0, true, 0x1F, 0, 0x8, 0xF150U);
            t1.disp[1] = make_op(15, 15, true, false, 0x65, false, false, 0, false, true, 0, true, 0x1F, 0, 0x7, 0xF151U);
            push(t1);
            // Both Op0 (bmask=0x8) and Op1 (bmask=0x7) wake on INT 0x65, while ckpt 3 mispredicts:
            // Op0 MUST be squashed; Op1 MUST wake and issue same-cycle!
            auto t2 = make_idle_tx("dir_misp_beats_wakeup", {7, 7, 7, 7});
            t2.br_resolve_valid   = true;
            t2.br_resolve_mispred = true;
            t2.br_resolve_ckpt_id = 3;
            t2.wakeup[0]          = {true, false, 0x65};
            t2.wakeup[8]          = {true, false, 0x65}; // duplicate tag on 2 CDB ports
            push(t2);
            push(make_idle_tx("dir_misp_vs_wakeup_empty", {7, 7, 7, 7}));
        }

        // Test full flush_all: blocks same-cycle ready issue, suppresses dispatch, clears all state
        {
            auto t1 = make_idle_tx("dir_flush_prep", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                t1.disp[k] = make_op(static_cast<uint8_t>(20 + k), static_cast<uint8_t>(20 + k),
                                     true, false, 0, false, true, 0, false, true, 0, true,
                                     0x1F, static_cast<uint8_t>(k), 0xF, 0xF200U + k);
            }
            push(t1);

            auto t2 = make_idle_tx("dir_flush_fire", {7, 7, 7, 7});
            t2.flush_all          = true;
            t2.br_resolve_valid   = true;
            t2.br_resolve_mispred = false;
            t2.br_resolve_ckpt_id = 1;
            t2.wakeup[0]          = {true, false, 0x11};
            t2.disp[0] = make_op(55, 55, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0, 0xBAD600U);
            push(t2);

            // Next cycle must be completely empty
            push(make_idle_tx("dir_flush_verify_empty", {7, 7, 7, 7}));
        }
    }

    // ------------------------------------------------------------------------
    // Directed Suite G: Negative / GIGO & Mid-Flight Reset Recovery
    // ------------------------------------------------------------------------
    void gen_directed_negative_and_gigo() {
        // 1. br_resolve_valid=0 with br_resolve_mispred=1 -> MUST NOT squash, clear bmask, or block dispatch!
        {
            auto t1 = make_idle_tx("dir_neg_br_invalid_disp", {0, 0, 0, 0});
            t1.disp[0] = make_op(1, 1, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0xF, 0x9001U);
            push(t1);

            auto t2 = make_idle_tx("dir_neg_br_invalid_mispred", {7, 7, 7, 7});
            t2.neg_policy         = dv::NegPolicy::DOC_ERROR;
            t2.br_resolve_valid   = false;
            t2.br_resolve_mispred = true;
            t2.br_resolve_ckpt_id = 2;
            t2.disp[0] = make_op(2, 2, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0xF, 0x9002U);
            push(t2);

            // Op1 (0x9002) must have been accepted and must issue with bmask=0xF intact!
            push(make_idle_tx("dir_neg_br_invalid_verify", {7, 7, 7, 7}));
        }

        // 2. Unissuable entry with disp_port_mask == 0: holds slot without blocking other entries,
        //    then removed cleanly by branch mispredict
        {
            auto t1 = make_idle_tx("dir_neg_pmask0_disp", {0, 0, 0, 0});
            t1.neg_policy = dv::NegPolicy::DOC_ERROR;
            t1.disp[0] = make_op(3, 3, true, false, 0, false, true, 0, false, true, 0, true, 0x00, 0, 0x4, 0x9010U);
            t1.disp[1] = make_op(4, 4, true, false, 0, false, true, 0, false, true, 0, true, 0x1F, 0, 0x0, 0x9011U);
            push(t1);

            // Next cycle: Op1 issues, Op0 (port_mask=0) stays stuck in IQ
            push(make_idle_tx("dir_neg_pmask0_stuck", {7, 7, 7, 7}));
            push(make_idle_tx("dir_neg_pmask0_still_stuck", {7, 7, 7, 7}));

            // Mispredict ckpt 2 squashes Op0 cleanly
            auto t_sq = make_idle_tx("dir_neg_pmask0_squash", {7, 7, 7, 7});
            t_sq.br_resolve_valid   = true;
            t_sq.br_resolve_mispred = true;
            t_sq.br_resolve_ckpt_id = 2;
            push(t_sq);
            push(make_idle_tx("dir_neg_pmask0_empty", {7, 7, 7, 7}));
        }

        // 3. Mid-flight synchronous reset while IQ is populated
        {
            auto t1 = make_idle_tx("dir_mid_reset_fill", {0, 0, 0, 0});
            for (int k = 0; k < 4; ++k) {
                t1.disp[k] = make_op(static_cast<uint8_t>(10 + k), static_cast<uint8_t>(10 + k),
                                     true, false, 0x70, false, false, 0, false, true, 0, true,
                                     0x1F, 0, 0xF, 0x9100U + k);
            }
            push(t1);
            push(make_reset_tx("dir_mid_reset_assert"));
            push(make_idle_tx("dir_mid_reset_verify_empty", {7, 7, 7, 7}));
        }
    }

    // ------------------------------------------------------------------------
    // Weighted Constrained-Random & Negative/GIGO Stress Phase
    // ------------------------------------------------------------------------
    enum class RandCat {
        NORMAL_MIX,
        HEAVY_BURST_DISP,
        WAKEUP_STORM,
        FU_THROTTLE_STRESS,
        BRANCH_RESOLVE_CLEAR,
        BRANCH_MISPRED_SQUASH,
        FULL_FLUSH,
        IDLE_BUBBLE,
        NEG_GIGO,
        MID_RESET
    };

    void gen_random_stress(dv::DvRng& rng, uint64_t num_cycles) {
        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::NORMAL_MIX,            40)
              .add(RandCat::HEAVY_BURST_DISP,      16)
              .add(RandCat::WAKEUP_STORM,          12)
              .add(RandCat::FU_THROTTLE_STRESS,    10)
              .add(RandCat::BRANCH_RESOLVE_CLEAR,   8)
              .add(RandCat::BRANCH_MISPRED_SQUASH,  6)
              .add(RandCat::FULL_FLUSH,             2)
              .add(RandCat::IDLE_BUBBLE,            3)
              .add(RandCat::NEG_GIGO,               2)
              .add(RandCat::MID_RESET,              1);

        // Use a compact tag pool (0..15 plus boundary tags 0x7E, 0x7F) so wakeups hit frequently
        static constexpr std::array<uint8_t, 18> TAG_POOL = {
            0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
            0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
            0x7E, 0x7F
        };

        auto rand_port_mask = [&](bool allow_zero) -> uint8_t {
            if (allow_zero && rng.chance(15)) return 0x00;
            int style = rng.range_int(0, 9);
            if (style < 4) return PORT_MASK;                                   // any port
            if (style < 7) return static_cast<uint8_t>(1U << rng.range_int(0, ISSUE_W - 1)); // single port
            uint8_t m = static_cast<uint8_t>(rng.range_u32(1, PORT_MASK));
            return m;
        };

        auto make_rand_lane = [&](bool valid, bool allow_pmask0) -> DispLane {
            DispLane l;
            l.valid      = valid;
            l.rob_idx    = static_cast<uint8_t>(rng.range_u32(0, ROB_MASK));
            l.prd        = rng.pick_one(TAG_POOL);
            l.rd_we      = rng.chance(75);
            l.rd_is_fp   = rng.chance(40);
            l.src1_tag   = rng.pick_one(TAG_POOL);
            l.src1_is_fp = rng.chance(45);
            l.src1_rdy   = rng.chance(55);
            l.src2_tag   = rng.pick_one(TAG_POOL);
            l.src2_is_fp = rng.chance(45);
            l.src2_rdy   = rng.chance(60);
            l.src3_tag   = rng.pick_one(TAG_POOL);
            l.src3_rdy   = rng.chance(70);
            l.port_mask  = rand_port_mask(allow_pmask0);
            l.fu_class   = static_cast<uint8_t>(rng.range_u32(0, 3));
            l.bmask      = rng.chance(30) ? 0x0 : static_cast<uint8_t>(rng.range_u32(0, 15));
            l.payload    = (rng.chance(20)) ? rng.pick_one(dv::INT32_CORNERS)
                                            : ((next_uid++ << 12) ^ (rng.u32() & 0xFFFU));
            return l;
        };

        auto fill_wakeups = [&](IssueQueue_InTx& tx, int active_prob) {
            for (int w = 0; w < NUM_WAKEUP; ++w) {
                tx.wakeup[w].valid = rng.chance(active_prob);
                tx.wakeup[w].is_fp = rng.chance(50);
                tx.wakeup[w].tag   = rng.pick_one(TAG_POOL);
            }
        };

        for (uint64_t cyc = 0; cyc < num_cycles; ++cyc) {
            RandCat cat = picker.pick(rng);
            IssueQueue_InTx tx;

            if (cat == RandCat::MID_RESET) {
                tx = make_reset_tx("rand_mid_reset");
                push(tx);
                continue;
            }

            if (cat == RandCat::IDLE_BUBBLE) {
                tx = make_idle_tx("rand_idle_bubble", {7, 7, 7, 7});
                push(tx);
                continue;
            }

            // Default FU availability
            for (int c = 0; c < 4; ++c) {
                tx.fu_avail_cnt[c] = static_cast<uint8_t>(rng.chance(60) ? rng.range_u32(2, 7) : rng.range_u32(0, 2));
            }

            switch (cat) {
                case RandCat::NORMAL_MIX: {
                    tx.desc = "rand_normal_mix";
                    uint8_t dmask = static_cast<uint8_t>(rng.range_u32(0, DISP_MASK));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(((dmask >> k) & 1U) != 0, false);
                    }
                    fill_wakeups(tx, 35);
                    break;
                }
                case RandCat::HEAVY_BURST_DISP: {
                    tx.desc = "rand_heavy_burst";
                    // Restrict FU availability to push occupancy toward 16..20
                    for (int c = 0; c < 4; ++c) tx.fu_avail_cnt[c] = static_cast<uint8_t>(rng.range_u32(0, 1));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(rng.chance(85), false);
                    }
                    fill_wakeups(tx, 20);
                    break;
                }
                case RandCat::WAKEUP_STORM: {
                    tx.desc = "rand_wakeup_storm";
                    for (int c = 0; c < 4; ++c) tx.fu_avail_cnt[c] = static_cast<uint8_t>(rng.range_u32(3, 7));
                    uint8_t dmask = static_cast<uint8_t>(rng.range_u32(0, DISP_MASK));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(((dmask >> k) & 1U) != 0, false);
                    }
                    fill_wakeups(tx, 85);
                    break;
                }
                case RandCat::FU_THROTTLE_STRESS: {
                    tx.desc = "rand_fu_throttle";
                    for (int c = 0; c < 4; ++c) tx.fu_avail_cnt[c] = static_cast<uint8_t>(rng.range_u32(0, 2));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(rng.chance(60), false);
                    }
                    fill_wakeups(tx, 50);
                    break;
                }
                case RandCat::BRANCH_RESOLVE_CLEAR: {
                    tx.desc = "rand_br_clear";
                    tx.br_resolve_valid   = true;
                    tx.br_resolve_mispred = false;
                    tx.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(rng.chance(65), false);
                    }
                    fill_wakeups(tx, 45);
                    break;
                }
                case RandCat::BRANCH_MISPRED_SQUASH: {
                    tx.desc = "rand_br_mispred";
                    tx.br_resolve_valid   = true;
                    tx.br_resolve_mispred = true;
                    tx.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
                    // Also drive disp_valid non-zero to verify mispred suppresses dispatch
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(rng.chance(70), false);
                    }
                    fill_wakeups(tx, 45);
                    break;
                }
                case RandCat::FULL_FLUSH: {
                    tx.desc = "rand_full_flush";
                    tx.flush_all          = true;
                    tx.br_resolve_valid   = rng.chance(50);
                    tx.br_resolve_mispred = rng.chance(50);
                    tx.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(rng.chance(75), false);
                    }
                    fill_wakeups(tx, 50);
                    break;
                }
                case RandCat::NEG_GIGO: {
                    tx.desc       = "rand_neg_gigo";
                    tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                    // Test br_resolve_valid=0 with mispred=1, wakeup_valid=0 with tags, or port_mask=0
                    tx.br_resolve_valid   = false;
                    tx.br_resolve_mispred = true;
                    tx.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
                    for (int k = 0; k < DISPATCH_W; ++k) {
                        tx.disp[k] = make_rand_lane(rng.chance(50), true);
                    }
                    fill_wakeups(tx, 0);
                    break;
                }
                default:
                    break;
            }
            push(tx);
        }

        // Final cleanup flush + verify empty
        push_flush("final_drain_flush");
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(450, 850, len_override);

        gen_directed_basic_and_payload();
        gen_directed_wakeup_and_domains();
        gen_directed_age_and_slot_inversion();
        gen_directed_port_mask_and_fu_avail();
        gen_directed_capacity_and_backpressure();
        gen_directed_branch_and_flush();
        gen_directed_negative_and_gigo();
        gen_random_stress(rng, rand_len);
    }

    bool has_next() const { return !tx_queue.empty(); }

    IssueQueue_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Assigns Monotonic seq_id & Drives All DUT Input Pins
// ============================================================================
class IssueQueue_Driver {
public:
    uint64_t next_seq_id = 1;

    IssueQueue_InTx drive(VIssueQueue_dv* dut, IssueQueue_InTx tx) {
        tx.seq_id = tx.reset ? 0 : next_seq_id++;

        dut->reset              = tx.reset ? 1 : 0;
        dut->flush_all          = tx.flush_all ? 1 : 0;
        dut->br_resolve_valid   = tx.br_resolve_valid ? 1 : 0;
        dut->br_resolve_mispred = tx.br_resolve_mispred ? 1 : 0;
        dut->br_resolve_ckpt_id = tx.br_resolve_ckpt_id & 0x3U;
        dut->fu_avail_cnt       = tx.pack_fu_avail();

        uint16_t w_val = 0;
        uint16_t w_fp  = 0;
        uint64_t w_tag = 0;
        for (int w = 0; w < NUM_WAKEUP; ++w) {
            if (tx.wakeup[w].valid) w_val |= static_cast<uint16_t>(1U << w);
            if (tx.wakeup[w].is_fp) w_fp  |= static_cast<uint16_t>(1U << w);
            w_tag |= static_cast<uint64_t>(tx.wakeup[w].tag & TAG_MASK) << (w * TAG_W);
        }
        dut->wakeup_valid = w_val;
        dut->wakeup_is_fp = w_fp;
        dut->wakeup_tag   = w_tag;

        uint8_t  d_val   = 0;
        uint32_t d_rob   = 0;
        uint32_t d_prd   = 0;
        uint8_t  d_we    = 0;
        uint8_t  d_rdfp  = 0;
        uint32_t d_s1t   = 0;
        uint8_t  d_s1fp  = 0;
        uint8_t  d_s1rdy = 0;
        uint32_t d_s2t   = 0;
        uint8_t  d_s2fp  = 0;
        uint8_t  d_s2rdy = 0;
        uint32_t d_s3t   = 0;
        uint8_t  d_s3rdy = 0;
        uint32_t d_pmask = 0;
        uint8_t  d_fuc   = 0;
        uint16_t d_bmask = 0;

        for (int k = 0; k < DISPATCH_W; ++k) {
            const auto& l = tx.disp[k];
            if (l.valid)      d_val   |= static_cast<uint8_t>(1U << k);
            d_rob   |= static_cast<uint32_t>(l.rob_idx & ROB_MASK) << (k * 6);
            d_prd   |= static_cast<uint32_t>(l.prd & TAG_MASK)     << (k * TAG_W);
            if (l.rd_we)      d_we    |= static_cast<uint8_t>(1U << k);
            if (l.rd_is_fp)   d_rdfp  |= static_cast<uint8_t>(1U << k);
            d_s1t   |= static_cast<uint32_t>(l.src1_tag & TAG_MASK) << (k * TAG_W);
            if (l.src1_is_fp) d_s1fp  |= static_cast<uint8_t>(1U << k);
            if (l.src1_rdy)   d_s1rdy |= static_cast<uint8_t>(1U << k);
            d_s2t   |= static_cast<uint32_t>(l.src2_tag & TAG_MASK) << (k * TAG_W);
            if (l.src2_is_fp) d_s2fp  |= static_cast<uint8_t>(1U << k);
            if (l.src2_rdy)   d_s2rdy |= static_cast<uint8_t>(1U << k);
            d_s3t   |= static_cast<uint32_t>(l.src3_tag & TAG_MASK) << (k * TAG_W);
            if (l.src3_rdy)   d_s3rdy |= static_cast<uint8_t>(1U << k);
            d_pmask |= static_cast<uint32_t>(l.port_mask & PORT_MASK) << (k * ISSUE_W);
            d_fuc   |= static_cast<uint8_t>((l.fu_class & CLASS_MASK) << (k * 2));
            d_bmask |= static_cast<uint16_t>((l.bmask & BMASK_MASK) << (k * 4));
            dut->disp_payload[k] = l.payload;
        }

        dut->disp_valid      = d_val;
        dut->disp_rob_idx    = d_rob;
        dut->disp_prd        = d_prd;
        dut->disp_rd_we      = d_we;
        dut->disp_rd_is_fp   = d_rdfp;
        dut->disp_src1_tag   = d_s1t;
        dut->disp_src1_is_fp = d_s1fp;
        dut->disp_src1_rdy   = d_s1rdy;
        dut->disp_src2_tag   = d_s2t;
        dut->disp_src2_is_fp = d_s2fp;
        dut->disp_src2_rdy   = d_s2rdy;
        dut->disp_src3_tag   = d_s3t;
        dut->disp_src3_rdy   = d_s3rdy;
        dut->disp_port_mask  = d_pmask;
        dut->disp_fu_class   = d_fuc;
        dut->disp_bmask      = d_bmask;

        return tx;
    }
};

// ============================================================================
// 3. PASSIVE PIN-LEVEL INPUT MONITOR (Strictly const VIssueQueue_dv* ONLY)
// ============================================================================
class IssueQueue_InMonitor {
public:
    const VIssueQueue_dv* dut;
    uint64_t              mon_seq_id = 0;

    explicit IssueQueue_InMonitor(const VIssueQueue_dv* d) : dut(d) {}

    IssueQueue_InTx sample(uint64_t cycle_num) {
        IssueQueue_InTx in;
        in.start_cycle        = cycle_num;
        in.reset              = (dut->reset & 1U) != 0;
        in.flush_all          = (dut->flush_all & 1U) != 0;
        in.br_resolve_valid   = (dut->br_resolve_valid & 1U) != 0;
        in.br_resolve_mispred = (dut->br_resolve_mispred & 1U) != 0;
        in.br_resolve_ckpt_id = static_cast<uint8_t>(dut->br_resolve_ckpt_id & 0x3U);

        for (int c = 0; c < 4; ++c) {
            in.fu_avail_cnt[c] = static_cast<uint8_t>((dut->fu_avail_cnt >> (c * 3)) & 0x7U);
        }

        for (int w = 0; w < NUM_WAKEUP; ++w) {
            in.wakeup[w].valid = ((dut->wakeup_valid >> w) & 1U) != 0;
            in.wakeup[w].is_fp = ((dut->wakeup_is_fp >> w) & 1U) != 0;
            in.wakeup[w].tag   = static_cast<uint8_t>((dut->wakeup_tag >> (w * TAG_W)) & TAG_MASK);
        }

        for (int k = 0; k < DISPATCH_W; ++k) {
            auto& l = in.disp[k];
            l.valid      = ((dut->disp_valid >> k) & 1U) != 0;
            l.rob_idx    = static_cast<uint8_t>((dut->disp_rob_idx >> (k * 6)) & ROB_MASK);
            l.prd        = static_cast<uint8_t>((dut->disp_prd >> (k * TAG_W)) & TAG_MASK);
            l.rd_we      = ((dut->disp_rd_we >> k) & 1U) != 0;
            l.rd_is_fp   = ((dut->disp_rd_is_fp >> k) & 1U) != 0;
            l.src1_tag   = static_cast<uint8_t>((dut->disp_src1_tag >> (k * TAG_W)) & TAG_MASK);
            l.src1_is_fp = ((dut->disp_src1_is_fp >> k) & 1U) != 0;
            l.src1_rdy   = ((dut->disp_src1_rdy >> k) & 1U) != 0;
            l.src2_tag   = static_cast<uint8_t>((dut->disp_src2_tag >> (k * TAG_W)) & TAG_MASK);
            l.src2_is_fp = ((dut->disp_src2_is_fp >> k) & 1U) != 0;
            l.src2_rdy   = ((dut->disp_src2_rdy >> k) & 1U) != 0;
            l.src3_tag   = static_cast<uint8_t>((dut->disp_src3_tag >> (k * TAG_W)) & TAG_MASK);
            l.src3_rdy   = ((dut->disp_src3_rdy >> k) & 1U) != 0;
            l.port_mask  = static_cast<uint8_t>((dut->disp_port_mask >> (k * ISSUE_W)) & PORT_MASK);
            l.fu_class   = static_cast<uint8_t>((dut->disp_fu_class >> (k * 2)) & CLASS_MASK);
            l.bmask      = static_cast<uint8_t>((dut->disp_bmask >> (k * 4)) & BMASK_MASK);
            l.payload    = dut->disp_payload[k];
        }

        if (in.reset) {
            in.seq_id = 0;
        } else {
            mon_seq_id++;
            in.seq_id = mon_seq_id;
        }
        return in;
    }
};

// ============================================================================
// 4. PASSIVE PIN-LEVEL OUTPUT MONITOR (Strictly const VIssueQueue_dv* ONLY)
// ============================================================================
class IssueQueue_OutMonitor {
public:
    const VIssueQueue_dv* dut;

    explicit IssueQueue_OutMonitor(const VIssueQueue_dv* d) : dut(d) {}

    IssueQueue_OutTx sample(uint64_t seq_id, uint64_t cycle_num) {
        IssueQueue_OutTx out;
        out.seq_id         = seq_id;
        out.complete_cycle = cycle_num;
        out.latency_cycles = (seq_id > 0) ? 1 : 0;

        out.disp_ready = (dut->disp_ready & 1U) != 0;
        out.iq_count   = static_cast<uint8_t>(dut->iq_count & 0x3FU);
        out.iq_empty   = (dut->iq_empty & 1U) != 0;
        out.iq_full    = (dut->iq_full & 1U) != 0;

        for (int p = 0; p < ISSUE_W; ++p) {
            auto& ip = out.iss[p];
            ip.valid      = ((dut->iss_valid >> p) & 1U) != 0;
            ip.rob_idx    = static_cast<uint8_t>((dut->iss_rob_idx >> (p * 6)) & ROB_MASK);
            ip.prd        = static_cast<uint8_t>((dut->iss_prd >> (p * TAG_W)) & TAG_MASK);
            ip.rd_we      = ((dut->iss_rd_we >> p) & 1U) != 0;
            ip.rd_is_fp   = ((dut->iss_rd_is_fp >> p) & 1U) != 0;
            ip.src1_tag   = static_cast<uint8_t>((dut->iss_src1_tag >> (p * TAG_W)) & TAG_MASK);
            ip.src1_is_fp = ((dut->iss_src1_is_fp >> p) & 1U) != 0;
            ip.src2_tag   = static_cast<uint8_t>((dut->iss_src2_tag >> (p * TAG_W)) & TAG_MASK);
            ip.src2_is_fp = ((dut->iss_src2_is_fp >> p) & 1U) != 0;
            ip.src3_tag   = static_cast<uint8_t>((dut->iss_src3_tag >> (p * TAG_W)) & TAG_MASK);
            ip.fu_class   = static_cast<uint8_t>((dut->iss_fu_class >> (p * 2)) & CLASS_MASK);
            ip.bmask      = static_cast<uint8_t>((dut->iss_bmask >> (p * 4)) & BMASK_MASK);
            ip.payload    = dut->iss_payload[p];
        }
        return out;
    }
};

// ============================================================================
// 5. CHECKER / SCOREBOARD: Independent Spec-Derived Golden Reference Model
// ============================================================================
class IssueQueue_Checker {
public:
    struct GoldenEntry {
        bool     valid      = false;
        uint8_t  rob_idx    = 0;
        uint8_t  prd        = 0;
        bool     rd_we      = false;
        bool     rd_is_fp   = false;
        uint8_t  src1_tag   = 0;
        bool     src1_is_fp = false;
        bool     src1_rdy   = false;
        uint8_t  src2_tag   = 0;
        bool     src2_is_fp = false;
        bool     src2_rdy   = false;
        uint8_t  src3_tag   = 0;
        bool     src3_rdy   = false;
        uint8_t  port_mask  = 0;
        uint8_t  fu_class   = 0;
        uint8_t  bmask      = 0;
        uint32_t payload    = 0;
        // Metadata for black-box coverage tracking
        uint64_t birth_cycle = 0;
        int      disp_lane   = 0;
    };

    std::array<GoldenEntry, DEPTH>                 entries{};
    std::array<std::array<bool, DEPTH>, DEPTH>     age_q{};  // age_q[i][j] == true iff i strictly older than j
    bool                                           seen_post_reset = false;

    dv::CoverageCollector cov;
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int max_err_print = 20;

    IssueQueue_Checker() { init_coverage_bins(); }

    void init_coverage_bins() {
        cov.define("reset/initial", 1);
        cov.define("reset/mid_flight", 1);
        cov.define("dispatch/lanes_1", 1);
        cov.define("dispatch/lanes_2", 1);
        cov.define("dispatch/lanes_3", 1);
        cov.define("dispatch/lanes_4", 1);
        cov.define("dispatch/sparse_mask", 1);
        cov.define("dispatch/backpressure_blocked", 1);
        cov.define("dispatch/same_cycle_with_issue", 1);
        cov.define("dispatch/suppressed_by_mispred", 1);
        cov.define("dispatch/suppressed_by_flush", 1);
        cov.define("capacity/empty", 1);
        cov.define("capacity/ready_threshold_16", 1);
        cov.define("capacity/blocked_17_to_19", 1);
        cov.define("capacity/full_20", 1);
        cov.define("wakeup/src1_int", 1);
        cov.define("wakeup/src1_fp", 1);
        cov.define("wakeup/src2_int", 1);
        cov.define("wakeup/src2_fp", 1);
        cov.define("wakeup/src3_fp", 1);
        cov.define("wakeup/domain_mismatch_rejected", 1);
        cov.define("wakeup/invalid_port_rejected", 1);
        cov.define("wakeup/same_cycle_issue", 1);
        cov.define("wakeup/dispatch_snoop", 1);
        cov.define("wakeup/latched_persist", 1);
        for (int w = 0; w < NUM_WAKEUP; ++w) {
            cov.define("wakeup/port_" + std::to_string(w), 1);
        }
        for (int p = 0; p < ISSUE_W; ++p) {
            cov.define("issue/port_" + std::to_string(p), 1);
        }
        cov.define("issue/multi_5_wide", 1);
        cov.define("issue/oldest_first_slot_inverted", 1);
        cov.define("issue/same_cycle_lane_order", 1);
        cov.define("issue/port_mask_filtered", 1);
        cov.define("issue/port_mask_zero_unissuable", 1);
        for (int c = 0; c < 4; ++c) {
            cov.define("fu_class/class_" + std::to_string(c), 1);
        }
        cov.define("fu_avail/zero_blocked", 1);
        cov.define("fu_avail/partial_throttled", 1);
        cov.define("fu_avail/port_order_contention", 1);
        for (int b = 0; b < 4; ++b) {
            cov.define("branch/resolve_clear_ckpt_" + std::to_string(b), 1);
            cov.define("branch/mispred_squash_ckpt_" + std::to_string(b), 1);
        }
        cov.define("branch/resolve_clear_on_issue", 1);
        cov.define("branch/resolve_clear_on_dispatch", 1);
        cov.define("branch/resolve_clear_on_resident", 1);
        cov.define("branch/mispred_partial_with_survivor_issue", 1);
        cov.define("branch/mispred_ignored_when_invalid", 1);
        cov.define("flush/flush_all_nonempty", 1);
        cov.define("flush/flush_all_blocks_issue_and_disp", 1);
    }

    void reset_state() {
        for (int i = 0; i < DEPTH; ++i) {
            entries[i] = GoldenEntry{};
            for (int j = 0; j < DEPTH; ++j) age_q[i][j] = false;
        }
    }

    uint8_t current_count() const {
        uint8_t c = 0;
        for (int i = 0; i < DEPTH; ++i) {
            if (entries[i].valid) c++;
        }
        return c;
    }

    static bool check_wakeup_hit(const std::array<WakeupPort, NUM_WAKEUP>& wakeups,
                                 uint8_t tag,
                                 bool is_fp,
                                 int* hit_port_out = nullptr,
                                 bool* domain_mismatch_out = nullptr,
                                 bool* invalid_match_out = nullptr) {
        bool hit = false;
        for (int w = 0; w < NUM_WAKEUP; ++w) {
            if (wakeups[w].tag == tag) {
                if (!wakeups[w].valid) {
                    if (invalid_match_out) *invalid_match_out = true;
                } else if (wakeups[w].is_fp != is_fp) {
                    if (domain_mismatch_out) *domain_mismatch_out = true;
                } else {
                    if (!hit && hit_port_out) *hit_port_out = w;
                    hit = true;
                }
            }
        }
        return hit;
    }

    void on_reset() {
        if (!seen_post_reset) {
            cov.hit("reset/initial");
        } else if (current_count() > 0) {
            cov.hit("reset/mid_flight");
        }
        reset_state();
    }

    // Evaluate combinational outputs from (GoldenState, InTx), compare against OutTx,
    // record coverage, and advance GoldenState to next cycle.
    std::string evaluate_and_step(const IssueQueue_InTx& in, const IssueQueue_OutTx& out) {
        if (in.reset) {
            on_reset();
            return "RESET";
        }
        seen_post_reset = true;

        // 1. Registered status outputs
        IssueQueue_OutTx exp;
        exp.iq_count   = current_count();
        exp.iq_empty   = (exp.iq_count == 0);
        exp.iq_full    = (exp.iq_count == DEPTH);
        exp.disp_ready = ((DEPTH - static_cast<int>(exp.iq_count)) >= DISPATCH_W);

        // Capacity coverage
        if (exp.iq_count == 0) cov.hit("capacity/empty");
        if (exp.iq_count == DEPTH - DISPATCH_W) cov.hit("capacity/ready_threshold_16");
        if (exp.iq_count > DEPTH - DISPATCH_W && exp.iq_count < DEPTH) cov.hit("capacity/blocked_17_to_19");
        if (exp.iq_count == DEPTH) cov.hit("capacity/full_20");

        // 2. Branch squash / clear masks
        const bool br_mispred = in.br_resolve_valid && in.br_resolve_mispred;
        const bool br_clear   = in.br_resolve_valid && !in.br_resolve_mispred;
        const uint8_t ckpt_bit = static_cast<uint8_t>(1U << (in.br_resolve_ckpt_id & 0x3U));

        if (!in.br_resolve_valid && in.br_resolve_mispred) {
            cov.hit("branch/mispred_ignored_when_invalid");
        }

        std::array<bool, DEPTH> entry_squashed{};
        bool any_squashed = false;
        for (int i = 0; i < DEPTH; ++i) {
            if (entries[i].valid && br_mispred && ((entries[i].bmask & ckpt_bit) != 0)) {
                entry_squashed[i] = true;
                any_squashed      = true;
            }
        }
        if (any_squashed) {
            cov.hit("branch/mispred_squash_ckpt_" + std::to_string(in.br_resolve_ckpt_id));
        }

        // 3. Domain-qualified 3-source wakeup on resident entries
        std::array<bool, DEPTH> s1_eff{}, s2_eff{}, s3_eff{};
        std::array<bool, DEPTH> woke_this_cycle{};
        for (int i = 0; i < DEPTH; ++i) {
            if (!entries[i].valid) continue;
            int wp = -1;
            bool dm = false, im = false;
            bool h1 = check_wakeup_hit(in.wakeup, entries[i].src1_tag, entries[i].src1_is_fp, &wp, &dm, &im);
            if (!entries[i].src1_rdy) {
                if (h1) {
                    cov.hit(entries[i].src1_is_fp ? "wakeup/src1_fp" : "wakeup/src1_int");
                    if (wp >= 0) cov.hit("wakeup/port_" + std::to_string(wp));
                    woke_this_cycle[i] = true;
                } else {
                    if (dm) cov.hit("wakeup/domain_mismatch_rejected");
                    if (im) cov.hit("wakeup/invalid_port_rejected");
                }
            }
            wp = -1; dm = false; im = false;
            bool h2 = check_wakeup_hit(in.wakeup, entries[i].src2_tag, entries[i].src2_is_fp, &wp, &dm, &im);
            if (!entries[i].src2_rdy) {
                if (h2) {
                    cov.hit(entries[i].src2_is_fp ? "wakeup/src2_fp" : "wakeup/src2_int");
                    if (wp >= 0) cov.hit("wakeup/port_" + std::to_string(wp));
                    woke_this_cycle[i] = true;
                } else {
                    if (dm) cov.hit("wakeup/domain_mismatch_rejected");
                    if (im) cov.hit("wakeup/invalid_port_rejected");
                }
            }
            wp = -1; dm = false; im = false;
            bool h3 = check_wakeup_hit(in.wakeup, entries[i].src3_tag, true /* src3 always FP */, &wp, &dm, &im);
            if (!entries[i].src3_rdy) {
                if (h3) {
                    cov.hit("wakeup/src3_fp");
                    if (wp >= 0) cov.hit("wakeup/port_" + std::to_string(wp));
                    woke_this_cycle[i] = true;
                } else {
                    if (dm) cov.hit("wakeup/domain_mismatch_rejected");
                    if (im) cov.hit("wakeup/invalid_port_rejected");
                }
            }
            s1_eff[i] = entries[i].src1_rdy || h1;
            s2_eff[i] = entries[i].src2_rdy || h2;
            s3_eff[i] = entries[i].src3_rdy || h3;
        }

        // Check flush blocking ready ops
        bool any_ready_resident = false;
        for (int i = 0; i < DEPTH; ++i) {
            if (entries[i].valid && s1_eff[i] && s2_eff[i] && s3_eff[i]) {
                any_ready_resident = true;
                if (entries[i].port_mask == 0) cov.hit("issue/port_mask_zero_unissuable");
            }
        }
        if (in.flush_all && exp.iq_count > 0) cov.hit("flush/flush_all_nonempty");
        if (in.flush_all && any_ready_resident && in.disp_valid_mask() != 0) {
            cov.hit("flush/flush_all_blocks_issue_and_disp");
        }

        // 4. Age-Matrix Oldest-First Multi-Port Issue Selection (p = 0 .. ISSUE_W-1)
        std::array<uint8_t, 4> rem_avail = in.fu_avail_cnt;
        std::array<bool, DEPTH> picked{};
        std::array<int, ISSUE_W> picked_slot{-1, -1, -1, -1, -1};
        int issued_count = 0;

        for (int p = 0; p < ISSUE_W; ++p) {
            std::array<bool, DEPTH> elig{};
            int elig_cnt = 0;
            for (int i = 0; i < DEPTH; ++i) {
                bool base_rdy = !in.flush_all && entries[i].valid && !entry_squashed[i] && !picked[i] &&
                                s1_eff[i] && s2_eff[i] && s3_eff[i];
                if (base_rdy) {
                    bool p_ok = ((entries[i].port_mask >> p) & 1U) != 0;
                    bool f_ok = (rem_avail[entries[i].fu_class] != 0);
                    if (!p_ok && entries[i].port_mask != 0) cov.hit("issue/port_mask_filtered");
                    if (p_ok && !f_ok) {
                        if (in.fu_avail_cnt[entries[i].fu_class] == 0) {
                            cov.hit("fu_avail/zero_blocked");
                        } else {
                            cov.hit("fu_avail/partial_throttled");
                            // Check if a younger entry already consumed this class on an earlier port
                            for (int prev_p = 0; prev_p < p; ++prev_p) {
                                int ps = picked_slot[prev_p];
                                if (ps >= 0 && entries[ps].fu_class == entries[i].fu_class && age_q[i][ps]) {
                                    cov.hit("fu_avail/port_order_contention");
                                }
                            }
                        }
                    }
                    if (p_ok && f_ok) {
                        elig[i] = true;
                        elig_cnt++;
                    }
                }
            }

            // Pick unique oldest eligible entry: (elig & older_than[i]) == 0
            int chosen = -1;
            for (int i = 0; i < DEPTH; ++i) {
                if (!elig[i]) continue;
                bool any_older = false;
                for (int j = 0; j < DEPTH; ++j) {
                    if (elig[j] && age_q[j][i]) {
                        any_older = true;
                        break;
                    }
                }
                if (!any_older) {
                    chosen = i;
                    break;
                }
            }

            if (chosen >= 0) {
                picked[chosen] = true;
                picked_slot[p] = chosen;
                rem_avail[entries[chosen].fu_class]--;
                issued_count++;

                // Coverage for age ordering / slot inversion / wakeup / branch clear
                cov.hit("issue/port_" + std::to_string(p));
                cov.hit("fu_class/class_" + std::to_string(entries[chosen].fu_class));
                if (woke_this_cycle[chosen]) cov.hit("wakeup/same_cycle_issue");
                for (int j = 0; j < DEPTH; ++j) {
                    if (j != chosen && elig[j]) {
                        if (chosen > j) cov.hit("issue/oldest_first_slot_inverted");
                        if (entries[chosen].birth_cycle == entries[j].birth_cycle &&
                            entries[chosen].disp_lane < entries[j].disp_lane) {
                            cov.hit("issue/same_cycle_lane_order");
                        }
                    }
                }

                uint8_t out_bmask = entries[chosen].bmask;
                if (br_clear) {
                    if ((out_bmask & ckpt_bit) != 0) cov.hit("branch/resolve_clear_on_issue");
                    out_bmask = static_cast<uint8_t>(out_bmask & ~ckpt_bit);
                }

                auto& ip      = exp.iss[p];
                ip.valid      = true;
                ip.rob_idx    = entries[chosen].rob_idx;
                ip.prd        = entries[chosen].prd;
                ip.rd_we      = entries[chosen].rd_we;
                ip.rd_is_fp   = entries[chosen].rd_is_fp;
                ip.src1_tag   = entries[chosen].src1_tag;
                ip.src1_is_fp = entries[chosen].src1_is_fp;
                ip.src2_tag   = entries[chosen].src2_tag;
                ip.src2_is_fp = entries[chosen].src2_is_fp;
                ip.src3_tag   = entries[chosen].src3_tag;
                ip.fu_class   = entries[chosen].fu_class;
                ip.bmask      = out_bmask;
                ip.payload    = entries[chosen].payload;
            } else {
                // Spec: Unselected issue ports drive all outputs to 0.
                exp.iss[p] = IssPort{};
            }
        }

        if (issued_count == ISSUE_W) cov.hit("issue/multi_5_wide");
        if (any_squashed && issued_count > 0) cov.hit("branch/mispred_partial_with_survivor_issue");

        // 5. Compare Expected vs Actual DUT Outputs (Bit-Exact!)
        total_checked++;
        std::ostringstream diff;
        bool ok = true;

        if (out.disp_ready != exp.disp_ready) {
            ok = false;
            diff << " disp_ready(exp=" << exp.disp_ready << " got=" << out.disp_ready << ")";
        }
        if (out.iq_count != exp.iq_count) {
            ok = false;
            diff << " iq_count(exp=" << int(exp.iq_count) << " got=" << int(out.iq_count) << ")";
        }
        if (out.iq_empty != exp.iq_empty) {
            ok = false;
            diff << " iq_empty(exp=" << exp.iq_empty << " got=" << out.iq_empty << ")";
        }
        if (out.iq_full != exp.iq_full) {
            ok = false;
            diff << " iq_full(exp=" << exp.iq_full << " got=" << out.iq_full << ")";
        }

        for (int p = 0; p < ISSUE_W; ++p) {
            if (!(out.iss[p] == exp.iss[p])) {
                ok = false;
                const auto& e = exp.iss[p];
                const auto& g = out.iss[p];
                diff << " port" << p << "[";
                if (g.valid != e.valid)           diff << "v:" << e.valid << "/" << g.valid << " ";
                if (g.rob_idx != e.rob_idx)       diff << "rob:" << int(e.rob_idx) << "/" << int(g.rob_idx) << " ";
                if (g.prd != e.prd)               diff << "prd:" << int(e.prd) << "/" << int(g.prd) << " ";
                if (g.rd_we != e.rd_we)           diff << "we:" << e.rd_we << "/" << g.rd_we << " ";
                if (g.rd_is_fp != e.rd_is_fp)     diff << "rdfp:" << e.rd_is_fp << "/" << g.rd_is_fp << " ";
                if (g.src1_tag != e.src1_tag)     diff << "s1t:" << int(e.src1_tag) << "/" << int(g.src1_tag) << " ";
                if (g.src1_is_fp != e.src1_is_fp) diff << "s1fp:" << e.src1_is_fp << "/" << g.src1_is_fp << " ";
                if (g.src2_tag != e.src2_tag)     diff << "s2t:" << int(e.src2_tag) << "/" << int(g.src2_tag) << " ";
                if (g.src2_is_fp != e.src2_is_fp) diff << "s2fp:" << e.src2_is_fp << "/" << g.src2_is_fp << " ";
                if (g.src3_tag != e.src3_tag)     diff << "s3t:" << int(e.src3_tag) << "/" << int(g.src3_tag) << " ";
                if (g.fu_class != e.fu_class)     diff << "fuc:" << int(e.fu_class) << "/" << int(g.fu_class) << " ";
                if (g.bmask != e.bmask)           diff << "bm:" << dv::fmt_hex8(e.bmask) << "/" << dv::fmt_hex8(g.bmask) << " ";
                if (g.payload != e.payload)       diff << "pay:" << dv::fmt_hex32(e.payload) << "/" << dv::fmt_hex32(g.payload) << " ";
                diff << "]";
            }
        }

        // 6. Advance Registered Golden State (Rising Clock Edge Model)
        if (in.flush_all) {
            if (in.disp_valid_mask() != 0 && exp.disp_ready) cov.hit("dispatch/suppressed_by_flush");
            reset_state();
        } else {
            // Track which slots are currently occupied (BEFORE freeing issued/squashed slots!)
            // Spec: "Each valid incoming lane k claims the lowest-indexed free slot in valid_q
            //        (not reusing slots being freed on the same cycle)."
            std::array<bool, DEPTH> pre_valid{};
            for (int i = 0; i < DEPTH; ++i) pre_valid[i] = entries[i].valid;

            // Update surviving resident entries & clear issued/squashed entries
            std::array<bool, DEPTH> surviving{};
            for (int i = 0; i < DEPTH; ++i) {
                if (!entries[i].valid) continue;
                if (picked[i] || entry_squashed[i]) {
                    entries[i].valid = false;
                } else {
                    surviving[i] = true;
                    if (woke_this_cycle[i]) cov.hit("wakeup/latched_persist");
                    entries[i].src1_rdy = s1_eff[i];
                    entries[i].src2_rdy = s2_eff[i];
                    entries[i].src3_rdy = s3_eff[i];
                    if (br_clear) {
                        if ((entries[i].bmask & ckpt_bit) != 0) cov.hit("branch/resolve_clear_on_resident");
                        entries[i].bmask = static_cast<uint8_t>(entries[i].bmask & ~ckpt_bit);
                    }
                }
            }

            if (br_clear) {
                cov.hit("branch/resolve_clear_ckpt_" + std::to_string(in.br_resolve_ckpt_id));
            }

            // Dispatch allocation
            const uint8_t dmask = in.disp_valid_mask();
            const bool do_disp  = (dmask != 0) && exp.disp_ready && !br_mispred;

            if (dmask != 0 && !exp.disp_ready) cov.hit("dispatch/backpressure_blocked");
            if (dmask != 0 && exp.disp_ready && br_mispred) cov.hit("dispatch/suppressed_by_mispred");

            if (do_disp) {
                std::array<int, DISPATCH_W> alloc_slot{-1, -1, -1, -1};
                std::array<bool, DEPTH> claimed = pre_valid;
                int disp_cnt = 0;
                bool saw_gap = false;
                bool saw_zero_before_one = false;
                bool saw_zero = false;

                for (int k = 0; k < DISPATCH_W; ++k) {
                    if (!in.disp[k].valid) {
                        saw_zero = true;
                        continue;
                    }
                    if (saw_zero) saw_zero_before_one = true;
                    disp_cnt++;
                    int slot = -1;
                    for (int s = 0; s < DEPTH; ++s) {
                        if (!claimed[s]) {
                            slot = s;
                            claimed[s] = true;
                            break;
                        }
                    }
                    alloc_slot[k] = slot;
                }
                saw_gap = saw_zero_before_one;

                if (disp_cnt == 1) cov.hit("dispatch/lanes_1");
                if (disp_cnt == 2) cov.hit("dispatch/lanes_2");
                if (disp_cnt == 3) cov.hit("dispatch/lanes_3");
                if (disp_cnt == 4) cov.hit("dispatch/lanes_4");
                if (saw_gap)       cov.hit("dispatch/sparse_mask");
                if (issued_count > 0) cov.hit("dispatch/same_cycle_with_issue");

                // Write newly dispatched entries & update age matrix
                for (int k = 0; k < DISPATCH_W; ++k) {
                    int s = alloc_slot[k];
                    if (s < 0) continue;
                    const auto& l = in.disp[k];

                    bool dh1 = check_wakeup_hit(in.wakeup, l.src1_tag, l.src1_is_fp);
                    bool dh2 = check_wakeup_hit(in.wakeup, l.src2_tag, l.src2_is_fp);
                    bool dh3 = check_wakeup_hit(in.wakeup, l.src3_tag, true /* src3 always FP */);
                    if ((!l.src1_rdy && dh1) || (!l.src2_rdy && dh2) || (!l.src3_rdy && dh3)) {
                        cov.hit("wakeup/dispatch_snoop");
                    }

                    uint8_t new_bmask = l.bmask;
                    if (br_clear) {
                        if ((new_bmask & ckpt_bit) != 0) cov.hit("branch/resolve_clear_on_dispatch");
                        new_bmask = static_cast<uint8_t>(new_bmask & ~ckpt_bit);
                    }

                    GoldenEntry e;
                    e.valid       = true;
                    e.rob_idx     = l.rob_idx;
                    e.prd         = l.prd;
                    e.rd_we       = l.rd_we;
                    e.rd_is_fp    = l.rd_is_fp;
                    e.src1_tag    = l.src1_tag;
                    e.src1_is_fp  = l.src1_is_fp;
                    e.src1_rdy    = l.src1_rdy || dh1;
                    e.src2_tag    = l.src2_tag;
                    e.src2_is_fp  = l.src2_is_fp;
                    e.src2_rdy    = l.src2_rdy || dh2;
                    e.src3_tag    = l.src3_tag;
                    e.src3_rdy    = l.src3_rdy || dh3;
                    e.port_mask   = l.port_mask;
                    e.fu_class    = l.fu_class;
                    e.bmask       = new_bmask;
                    e.payload     = l.payload;
                    e.birth_cycle = in.start_cycle;
                    e.disp_lane   = k;
                    entries[s]    = e;

                    // Spec age matrix update:
                    //   - Every surviving resident entry j sets age_q[j][s] <= 1
                    //   - New slot clears its own row age_q[s][*] <= 0
                    for (int j = 0; j < DEPTH; ++j) {
                        age_q[s][j] = false;
                        if (surviving[j]) {
                            age_q[j][s] = true;
                        }
                    }
                }

                // Among same-cycle dispatched lanes a < b:
                //   age_q[slot_a][slot_b] <= 1 and age_q[slot_b][slot_a] <= 0
                for (int a = 0; a < DISPATCH_W; ++a) {
                    if (alloc_slot[a] < 0) continue;
                    for (int b = a + 1; b < DISPATCH_W; ++b) {
                        if (alloc_slot[b] < 0) continue;
                        age_q[alloc_slot[a]][alloc_slot[b]] = true;
                        age_q[alloc_slot[b]][alloc_slot[a]] = false;
                    }
                }
            }
        }

        if (ok) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        if (fail_count <= max_err_print) {
            std::cerr << "[FAIL] Cycle=" << in.start_cycle
                      << " SEQ#" << in.seq_id
                      << " disp_v=0x" << std::hex << int(in.disp_valid_mask())
                      << " wake_v=0x" << int(in.wakeup_valid_mask())
                      << " fu=0x" << int(in.pack_fu_avail())
                      << " fl=" << in.flush_all
                      << " br(v=" << in.br_resolve_valid
                      << ",m=" << in.br_resolve_mispred
                      << ",id=" << int(in.br_resolve_ckpt_id) << ")"
                      << std::dec << " | Mismatch:" << diff.str() << "\n";
        }
        return "FAIL [" + diff.str() + "]";
    }
};

// Format trace row columns (strictly aligned with header widths)
std::string fmt_trace_cols(const IssueQueue_InTx& in, const IssueQueue_OutTx& out) {
    std::string ctl = "  -  ";
    if (in.flush_all) {
        ctl = " FL  ";
    } else if (in.br_resolve_valid) {
        ctl = in.br_resolve_mispred
                  ? (" M" + std::to_string(in.br_resolve_ckpt_id) + "  ")
                  : (" C" + std::to_string(in.br_resolve_ckpt_id) + "  ");
    }
    std::ostringstream oss;
    oss << dv::fmt_seq_id(in.seq_id, in.reset) << "| "
        << std::setw(2) << std::setfill(' ') << int(out.iq_count) << " "
        << (out.disp_ready ? 'R' : 'B') << (out.iq_empty ? 'E' : (out.iq_full ? 'F' : '.')) << " | "
        << "0x" << std::hex << std::uppercase << std::setw(1) << int(in.disp_valid_mask()) << "  | "
        << "0x" << std::setw(3) << std::setfill('0') << int(in.wakeup_valid_mask()) << " | "
        << "0x" << std::setw(3) << std::setfill('0') << int(in.pack_fu_avail()) << " |"
        << ctl << "| "
        << "0x" << std::setw(2) << std::setfill('0') << int(out.iss_valid_mask()) << " |";
    return oss.str();
}

}  // namespace

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../IssueQueue.trace");
    dv::SimContext<VIssueQueue_dv> sim(opt.vcd_trace, "IssueQueue_waveform.vcd");

    IssueQueue_Generator  gen;
    gen.generate(opt.seed, opt.len);
    IssueQueue_Driver     drv;
    IssueQueue_InMonitor  in_mon(sim.dut.get());
    IssueQueue_OutMonitor out_mon(sim.dut.get());
    IssueQueue_Checker    chk;
    dv::CycleTraceLogger  log;

    // Exact column-width header & separator alignment:
    //  Cycle (12) | SeqID (10) | IQSt (7) | Disp (6) | Wake (7) | FUAv (7) | Ctl (5) | IssV (6) | Event & Verdict
    const std::string hdr =
        "   Cycle    |  SeqID   | IQSt  | Disp | Wake  | FUAv  | Ctl | IssV | Event & Verdict";
    const std::string sep =
        "------------+----------+-------+------+-------+-------+-----+------+-------------------------------";
    if (!log.open(opt.trace_file_path, "IssueQueue", opt.seed, hdr, sep, 102, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    while (gen.has_next()) {
        IssueQueue_InTx tx = gen.next();

        // 1. Drive DUT inputs on falling edge & settle combinational paths
        IssueQueue_InTx driven = drv.drive(sim.dut.get(), tx);
        sim.tick_negedge_only();

        // 2. Passive pin-level monitoring (const VIssueQueue_dv* ONLY)
        IssueQueue_InTx  in_obs  = in_mon.sample(sim.cycle);
        IssueQueue_OutTx out_obs = out_mon.sample(in_obs.seq_id, sim.cycle);

        // 3. Golden checking & next-state step
        std::string verdict = chk.evaluate_and_step(in_obs, out_obs);

        // 4. Cycle-collapsed trace logging
        if (log.is_open()) {
            const bool is_reset = in_obs.reset;
            const bool is_idle  = !is_reset && (out_obs.iq_count == 0) && (in_obs.disp_valid_mask() == 0) &&
                                  (in_obs.wakeup_valid_mask() == 0) && !in_obs.flush_all &&
                                  !in_obs.br_resolve_valid && (out_obs.iss_valid_mask() == 0) &&
                                  !dv::CycleTraceLogger::is_fail_verdict(verdict);
            const bool collapsible = is_reset || is_idle;
            const std::string key  = is_reset ? "RESET" : "IDLE";
            const std::string ev   = is_reset ? "RESET"
                                   : is_idle  ? "IDLE -> PASS"
                                              : (driven.desc + " -> " + verdict);
            log.log_row(sim.cycle, collapsible, key, fmt_trace_cols(in_obs, out_obs), ev);
        }

        // 5. Rising clock edge latches DUT registers
        sim.tick_posedge_only();
    }

    std::ostringstream cov_str;
    cov_str << chk.cov.covered_bins() << "/" << chk.cov.total_bins() << " bins";

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "Coverage=" + cov_str.str());

    if (!opt.cov_out_path.empty()) {
        chk.cov.write_json(opt.cov_out_path, "IssueQueue", opt.seed, sim.cycle,
                           chk.total_checked, chk.pass_count, chk.fail_count);
    }

    dv::print_dv_summary(
        "IssueQueue",
        opt.seed,
        sim.cycle,
        chk.total_checked,
        chk.pass_count,
        chk.fail_count,
        "verif/Issue/IssueQueue/IssueQueue.trace",
        {{"Functional Coverage", cov_str.str()}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
