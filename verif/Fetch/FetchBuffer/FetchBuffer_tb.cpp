// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: FetchBuffer (Fetch)
// Location: verif/Fetch/FetchBuffer/FetchBuffer_tb.cpp
// Generated strictly from RTL Documentation (docs/rtl_docs_db/Fetch/FetchBuffer.json)
//
// Layered Architecture:
//   1. FetchBuffer_Generator  : Directed + Boundary + GIGO + Weighted Random
//   2. FetchBuffer_Driver     : Drives DUT pins & assigns monotonic seq_id
//   3. FetchBuffer_InMonitor  : Passive const VFetchBuffer_dv* input observer
//   4. FetchBuffer_OutMonitor : Passive const VFetchBuffer_dv* output observer
//   5. FetchBuffer_Checker    : Independent 16-entry circular FIFO golden model
// ============================================================================

#include "VFetchBuffer_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr uint32_t FB_DEPTH      = 16;
constexpr uint32_t FB_ENQ_THRESH = FB_DEPTH - 4;  // 12

inline uint32_t popcount4(uint8_t mask) {
    uint32_t c = 0;
    for (int i = 0; i < 4; ++i) {
        if ((mask >> i) & 1U) c++;
    }
    return c;
}

inline const char* br_type_name(uint8_t t) {
    switch (t & 3U) {
        case 0: return "COND";
        case 1: return "JAL";
        case 2: return "CALL";
        case 3: return "RET";
        default: return "UNK";
    }
}

// ============================================================================
// Transaction Structs
// ============================================================================
struct FetchBuffer_InTx {
    uint64_t                seq_id             = 0;
    uint64_t                cycle              = 0;
    dv::NegPolicy           neg_policy         = dv::NegPolicy::NORMAL;
    std::string             desc;

    uint8_t                 reset              = 0;
    uint8_t                 flush              = 0;
    uint8_t                 enq_valid          = 0;
    uint8_t                 enq_mask           = 0;
    uint32_t                enq_pc_base        = 0;
    std::array<uint32_t, 4> enq_fetch_line     = {0, 0, 0, 0};
    uint8_t                 enq_pred_taken     = 0;
    uint8_t                 enq_pred_br_offset = 0;
    uint8_t                 enq_pred_br_type   = 0;
    uint32_t                enq_pred_target    = 0;
    uint16_t                enq_ghr            = 0;
    uint8_t                 enq_ras_tos        = 0;
    uint8_t                 enq_ras_cnt        = 0;
    uint8_t                 enq_exc_valid      = 0;
    uint8_t                 enq_exc_cause      = 0;
    uint8_t                 deq_ready_cnt      = 0;

    bool is_active() const {
        return (reset != 0) || (flush != 0) || (enq_valid != 0) || (deq_ready_cnt != 0);
    }
};

struct FetchBuffer_OutTx {
    uint64_t                seq_id           = 0;
    uint64_t                cycle            = 0;
    uint8_t                 enq_ready        = 0;
    uint8_t                 deq_valid        = 0;
    std::array<uint32_t, 4> deq_pc           = {0, 0, 0, 0};
    std::array<uint32_t, 4> deq_instr        = {0, 0, 0, 0};
    uint8_t                 deq_pred_taken   = 0;
    uint8_t                 deq_pred_br_type = 0;
    std::array<uint32_t, 4> deq_pred_target  = {0, 0, 0, 0};
    uint64_t                deq_ghr          = 0;
    uint16_t                deq_ras_tos      = 0;
    uint16_t                deq_ras_cnt      = 0;
    uint8_t                 deq_exc_valid    = 0;
    uint16_t                deq_exc_cause    = 0;
    uint8_t                 fb_count         = 0;
    uint8_t                 fb_empty         = 0;
    uint8_t                 fb_full          = 0;
};

struct GoldenEntry {
    uint32_t pc           = 0;
    uint32_t instr        = 0;
    uint8_t  pred_taken   = 0;
    uint8_t  pred_br_type = 0;
    uint32_t pred_target  = 0;
    uint16_t ghr          = 0;
    uint8_t  ras_tos      = 0;
    uint8_t  ras_cnt      = 0;
    uint8_t  exc_valid    = 0;
    uint8_t  exc_cause    = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Boundary + Negative/GIGO + Weighted Random Bank
// ============================================================================
class FetchBuffer_Generator {
public:
    std::queue<FetchBuffer_InTx> tx_queue;
    uint32_t                     next_tag = 1;

    FetchBuffer_InTx make_pkt(uint32_t pc_base,
                              uint8_t mask,
                              uint8_t deq_cnt,
                              bool pred_taken = false,
                              uint8_t br_off = 0,
                              uint8_t br_type = 0,
                              uint32_t pred_target = 0,
                              uint16_t ghr = 0,
                              uint8_t ras_tos = 0,
                              uint8_t ras_cnt = 0,
                              bool exc_valid = false,
                              uint8_t exc_cause = 0,
                              const std::string& desc = "",
                              dv::NegPolicy pol = dv::NegPolicy::NORMAL) {
        FetchBuffer_InTx tx;
        tx.neg_policy         = pol;
        tx.desc               = desc;
        tx.enq_valid          = 1;
        tx.enq_mask           = mask & 0xFU;
        tx.enq_pc_base        = pc_base;
        for (uint32_t s = 0; s < 4; ++s) {
            tx.enq_fetch_line[s] = (next_tag << 8) | (s << 4) | (mask & 0xFU);
        }
        next_tag++;
        tx.enq_pred_taken     = pred_taken ? 1 : 0;
        tx.enq_pred_br_offset = br_off & 0x3U;
        tx.enq_pred_br_type   = br_type & 0x3U;
        tx.enq_pred_target    = pred_target;
        tx.enq_ghr            = ghr & 0x3FFU;
        tx.enq_ras_tos        = ras_tos & 0x7U;
        tx.enq_ras_cnt        = ras_cnt & 0xFU;
        tx.enq_exc_valid      = exc_valid ? 1 : 0;
        tx.enq_exc_cause      = exc_cause & 0xFU;
        tx.deq_ready_cnt      = deq_cnt & 0x7U;
        return tx;
    }

    FetchBuffer_InTx make_deq(uint8_t cnt, const std::string& desc = "DEQ",
                              dv::NegPolicy pol = dv::NegPolicy::NORMAL) {
        FetchBuffer_InTx tx;
        tx.neg_policy    = pol;
        tx.desc          = desc;
        tx.deq_ready_cnt = cnt & 0x7U;
        return tx;
    }

    FetchBuffer_InTx make_idle(dv::DvRng& rng, const std::string& desc = "IDLE") {
        FetchBuffer_InTx tx;
        tx.desc               = desc;
        tx.enq_valid          = 0;
        tx.deq_ready_cnt      = 0;
        // Drive non-zero noise on ignored payload pins to verify no phantom writes
        tx.enq_mask           = static_cast<uint8_t>(rng.range_u32(0, 15));
        tx.enq_pc_base        = rng.u32();
        for (int s = 0; s < 4; ++s) tx.enq_fetch_line[s] = rng.u32();
        tx.enq_pred_taken     = static_cast<uint8_t>(rng.range_u32(0, 1));
        tx.enq_pred_br_offset = static_cast<uint8_t>(rng.range_u32(0, 3));
        tx.enq_pred_br_type   = static_cast<uint8_t>(rng.range_u32(0, 3));
        tx.enq_pred_target    = rng.u32();
        tx.enq_ghr            = static_cast<uint16_t>(rng.range_u32(0, 0x3FF));
        tx.enq_ras_tos        = static_cast<uint8_t>(rng.range_u32(0, 7));
        tx.enq_ras_cnt        = static_cast<uint8_t>(rng.range_u32(0, 15));
        tx.enq_exc_valid      = static_cast<uint8_t>(rng.range_u32(0, 1));
        tx.enq_exc_cause      = static_cast<uint8_t>(rng.range_u32(0, 15));
        return tx;
    }

    void push_drain(int cycles = 5, uint8_t cnt = 4, const std::string& desc = "DRAIN") {
        for (int i = 0; i < cycles; ++i) {
            tx_queue.push(make_deq(cnt, desc));
        }
    }

    FetchBuffer_InTx make_random_pkt(dv::DvRng& rng, uint8_t deq_cnt, bool allow_corner) {
        uint8_t mask = static_cast<uint8_t>(rng.range_u32(0, 15));
        if (rng.chance(65) && mask == 0) mask = static_cast<uint8_t>(rng.range_u32(1, 15));
        uint32_t pc_base = allow_corner && rng.chance(25)
                               ? (rng.chance(40) ? (0xFFFFFFF0U | rng.range_u32(0, 15))
                                                 : rng.pick_one(dv::INT32_CORNERS))
                               : ((rng.u32() & 0xFFFFFFF0U) | (rng.chance(30) ? rng.range_u32(1, 15) : 0U));
        bool pred_taken  = rng.chance(45);
        uint8_t br_off   = static_cast<uint8_t>(rng.range_u32(0, 3));
        uint8_t br_type  = static_cast<uint8_t>(rng.range_u32(0, 3));
        uint32_t target  = allow_corner && rng.chance(25)
                               ? rng.pick_one(dv::INT32_CORNERS)
                               : (rng.u32() & 0xFFFFFFFCU);
        uint16_t ghr     = static_cast<uint16_t>(rng.range_u32(0, 0x3FF));
        uint8_t ras_tos  = static_cast<uint8_t>(rng.range_u32(0, 7));
        uint8_t ras_cnt  = static_cast<uint8_t>(rng.range_u32(0, 15));
        bool exc_valid   = rng.chance(15);
        uint8_t exc_cause = exc_valid
                                ? (rng.chance(45) ? 1U : (rng.chance(80) ? 12U : static_cast<uint8_t>(rng.range_u32(0, 15))))
                                : (rng.chance(40) ? static_cast<uint8_t>(rng.range_u32(1, 15)) : 0U);
        auto tx = make_pkt(pc_base, mask, deq_cnt, pred_taken, br_off, br_type, target,
                           ghr, ras_tos, ras_cnt, exc_valid, exc_cause, "RAND_PKT");
        for (int s = 0; s < 4; ++s) {
            tx.enq_fetch_line[s] = allow_corner && rng.chance(20) ? rng.pick_one(dv::INT32_CORNERS) : rng.u32();
        }
        return tx;
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // --------------------------------------------------------------------
        // Phase 1A: All 16 enq_mask patterns + unaligned pc_base[3:0] ignored
        // --------------------------------------------------------------------
        for (uint8_t m = 0; m < 16; ++m) {
            // Deliberately set non-zero low nibble on enq_pc_base to verify bits [3:0] ignored
            uint32_t pc = 0x80000000U + (static_cast<uint32_t>(m) << 4) + (m & 0xFU);
            bool taken  = (m & 1U) != 0;
            tx_queue.push(make_pkt(pc, m, 0, taken, m & 3U, m & 3U,
                                   0x90000000U + (static_cast<uint32_t>(m) << 4),
                                   static_cast<uint16_t>((m * 0x45U) & 0x3FFU),
                                   m & 7U, m & 0xFU, false, 0xCU,
                                   "DIR_MASK_" + dv::fmt_hex8(m)));
            // Drain one-by-one or 2-by-2 to exercise invalid lane zeroing at count=3,2,1,0
            tx_queue.push(make_deq(1, "DIR_DEQ1"));
            tx_queue.push(make_deq(4, "DIR_DEQ_CLAMP"));
        }

        // --------------------------------------------------------------------
        // Phase 1B: Branch prediction attachment (all 4 slots x all 4 types),
        //           not-taken with non-zero br_type/target, masked-out branch,
        //           and 32-bit PC fall-through wrap (0xFFFFFFFC + 4 == 0).
        // --------------------------------------------------------------------
        for (uint8_t off = 0; off < 4; ++off) {
            for (uint8_t bt = 0; bt < 4; ++bt) {
                tx_queue.push(make_pkt(0x10001000U + ((off * 4U + bt) << 4) + 0xBU,
                                       0xFU, 0, true, off, bt,
                                       0x20000000U | (static_cast<uint32_t>(off) << 8) | (bt << 2),
                                       0x3FFU, 7, 15, false, 0,
                                       "DIR_BR_TAKEN"));
                tx_queue.push(make_deq(4, "DIR_BR_DRAIN"));
            }
        }
        // Not-taken with non-zero br_type and target
        tx_queue.push(make_pkt(0x10002000U, 0xFU, 0, false, 2, 3, 0xDEADBEEFU,
                               0x2AAU, 5, 10, false, 0, "DIR_BR_NOT_TAKEN"));
        // Predicted branch on masked-out slot (slot 2 masked out in mask 0xB = 1011)
        tx_queue.push(make_pkt(0x10002010U, 0xBU, 0, true, 2, 2, 0xCAFEBABEU,
                               0x155U, 3, 6, false, 0, "DIR_BR_MASKED_OUT"));
        // 32-bit wrap-around fall-through PC: 0xFFFFFFFC + 4 == 0x00000000
        tx_queue.push(make_pkt(0xFFFFFFF7U, 0xFU, 0, false, 0, 0, 0x12345678U,
                               0x001U, 1, 1, false, 0, "DIR_PC_WRAP32"));
        push_drain(4, 4, "DIR_BR_DRAIN_ALL");

        // --------------------------------------------------------------------
        // Phase 1C: Exception propagation & exc_valid=0 cause suppression
        // --------------------------------------------------------------------
        tx_queue.push(make_pkt(0x30000000U, 0xFU, 0, false, 0, 0, 0, 0x123U, 2, 4, true, 1,
                               "DIR_EXC_ACCESS_FAULT"));
        tx_queue.push(make_pkt(0x30000010U, 0xFU, 0, true, 1, 1, 0x30001000U, 0x246U, 4, 8, true, 12,
                               "DIR_EXC_PAGE_FAULT"));
        tx_queue.push(make_pkt(0x30000020U, 0xFU, 0, false, 0, 0, 0, 0x3FFU, 7, 15, false, 12,
                               "DIR_EXC_SUPPRESSED"));
        tx_queue.push(make_pkt(0x30000030U, 0x5U, 0, false, 0, 0, 0, 0x000U, 0, 0, true, 15,
                               "DIR_EXC_CAUSE15"));
        push_drain(5, 4, "DIR_EXC_DRAIN");

        // --------------------------------------------------------------------
        // Phase 1D: Exact Occupancy Threshold Sweep (0..16), Backpressure,
        //           Loop-Free enq_ready (no combinational bypass from deq_ready_cnt)
        // --------------------------------------------------------------------
        // Test occupancy 13, 14, 15, 16 rejection
        for (uint8_t target_occ : {13U, 14U, 15U, 16U}) {
            // Fill to 12 (3 x 4)
            tx_queue.push(make_pkt(0x40000000U, 0xFU, 0, false, 0, 0, 0, 0x10U, 1, 1, false, 0, "DIR_FILL_4"));
            tx_queue.push(make_pkt(0x40000010U, 0xFU, 0, false, 0, 0, 0, 0x11U, 2, 2, false, 0, "DIR_FILL_8"));
            tx_queue.push(make_pkt(0x40000020U, 0xFU, 0, false, 0, 0, 0, 0x12U, 3, 3, false, 0, "DIR_FILL_12"));
            // Push delta = target_occ - 12 (1, 2, 3, or 4 entries) while enq_ready==1
            uint8_t delta = static_cast<uint8_t>(target_occ - 12U);
            uint8_t m = static_cast<uint8_t>((1U << delta) - 1U);
            tx_queue.push(make_pkt(0x40000030U, m, 0, false, 0, 0, 0, 0x13U, 4, 4, false, 0,
                                   "DIR_FILL_TO_" + std::to_string(target_occ)));
            // Now count == target_occ (13..16), enq_ready MUST be 0: attempt enqueue with deq=0 (rejected)
            tx_queue.push(make_pkt(0x40000040U, 0xFU, 0, true, 0, 1, 0x44440000U, 0x99U, 5, 5, false, 0,
                                   "DIR_BP_REJECT_OCC" + std::to_string(target_occ),
                                   dv::NegPolicy::DOC_ERROR));
            // Attempt enqueue WITH deq_ready_cnt=4 while enq_ready==0:
            // Verifies enq_ready is registered-only (no comb dependency on deq_ready_cnt)
            tx_queue.push(make_pkt(0x40000050U, 0xFU, 4, false, 0, 0, 0, 0xAAU, 6, 6, false, 0,
                                   "DIR_BP_NO_COMB_LOOP", dv::NegPolicy::DOC_ERROR));
            // Idle 2 cycles to verify retention
            tx_queue.push(make_idle(rng, "DIR_IDLE_HOLD"));
            tx_queue.push(make_idle(rng, "DIR_IDLE_HOLD"));
            push_drain(4, 4, "DIR_BP_DRAIN");
        }

        // --------------------------------------------------------------------
        // Phase 1E: Simultaneous Enq+Deq at Empty (no bypass), at Thresh=12,
        //           and Multi-Wrap Circular Buffer Stress
        // --------------------------------------------------------------------
        // Simultaneous enq+deq when count==0 -> act_deq must be 0!
        tx_queue.push(make_pkt(0x50000000U, 0xFU, 4, false, 0, 0, 0, 0x55U, 2, 7, false, 0,
                               "DIR_SIMUL_EMPTY_NO_BYPASS"));
        // Reach count == 12
        tx_queue.push(make_pkt(0x50000010U, 0xFU, 0, false, 0, 0, 0, 0x56U, 3, 8, false, 0, "DIR_THRESH_8"));
        tx_queue.push(make_pkt(0x50000020U, 0xFU, 0, false, 0, 0, 0, 0x57U, 4, 9, false, 0, "DIR_THRESH_12"));
        // 10 consecutive cycles of +4 / -4 at count==12 (wraps 16-entry buffer 2.5x)
        for (uint32_t i = 0; i < 10; ++i) {
            tx_queue.push(make_pkt(0x50000100U + (i << 4), 0xFU, 4,
                                   (i % 2 == 0), i & 3U, i & 3U, 0x55000000U + (i << 4),
                                   static_cast<uint16_t>(i & 0x3FFU), i & 7U, i & 0xFU, false, 0,
                                   "DIR_STEADY_12_WRAP"));
        }
        // Unaligned +3 / -2 wrap stress across 20 cycles
        push_drain(4, 4, "DIR_PRE_UNALIGNED_DRAIN");
        for (uint32_t i = 0; i < 20; ++i) {
            uint8_t masks[4] = {0x7U, 0xBU, 0xDU, 0xEU};
            tx_queue.push(make_pkt(0x51000000U + (i << 4), masks[i & 3U], 2,
                                   (i % 3 == 0), i & 3U, (i + 1) & 3U, 0x52000000U + (i << 2),
                                   static_cast<uint16_t>((i * 17U) & 0x3FFU), i & 7U, i & 0xFU,
                                   false, 0, "DIR_UNALIGNED_WRAP"));
        }
        push_drain(5, 4, "DIR_POST_WRAP_DRAIN");

        // --------------------------------------------------------------------
        // Phase 1F: Clamping & Negative/GIGO deq_ready_cnt in {5, 6, 7}
        // --------------------------------------------------------------------
        tx_queue.push(make_pkt(0x60000000U, 0xFU, 0, false, 0, 0, 0, 0x11U, 1, 1, false, 0, "DIR_GIGO_FILL1"));
        tx_queue.push(make_pkt(0x60000010U, 0xFU, 0, false, 0, 0, 0, 0x22U, 2, 2, false, 0, "DIR_GIGO_FILL2"));
        tx_queue.push(make_pkt(0x60000020U, 0xFU, 0, false, 0, 0, 0, 0x33U, 3, 3, false, 0, "DIR_GIGO_FILL3"));
        // count=12: deq_ready_cnt=5 -> clamps to 4 (count=8)
        tx_queue.push(make_deq(5, "DIR_GIGO_DEQ5", dv::NegPolicy::DOC_ERROR));
        // count=8: deq_ready_cnt=6 -> clamps to 4 (count=4)
        tx_queue.push(make_deq(6, "DIR_GIGO_DEQ6", dv::NegPolicy::DOC_ERROR));
        // count=4: pop 2 -> count=2, then deq_ready_cnt=7 -> clamps to 2 (count=0)
        tx_queue.push(make_deq(2, "DIR_DEQ2"));
        tx_queue.push(make_deq(7, "DIR_GIGO_DEQ7_CLAMP2", dv::NegPolicy::DOC_ERROR));
        // count=0: deq_ready_cnt=7 -> clamps to 0
        tx_queue.push(make_deq(7, "DIR_GIGO_DEQ7_EMPTY", dv::NegPolicy::DOC_ERROR));

        // --------------------------------------------------------------------
        // Phase 1G: Synchronous Flush & Mid-Flight Reset (with concurrent Enq/Deq)
        // --------------------------------------------------------------------
        // Fill to FULL (16) and flush with concurrent enq_valid=1 & deq_ready_cnt=4
        for (uint32_t i = 0; i < 4; ++i) {
            tx_queue.push(make_pkt(0x70000000U + (i << 4), 0xFU, 0, false, 0, 0, 0,
                                   0x3AAU, 5, 11, false, 0, "DIR_PRE_FLUSH_FULL"));
        }
        {
            auto tx = make_pkt(0x700000F0U, 0xFU, 4, true, 0, 0, 0x77770000U,
                               0x1FFU, 7, 15, true, 12, "DIR_FLUSH_AT_FULL");
            tx.flush = 1;
            tx_queue.push(tx);
        }
        // Flush while empty with concurrent enqueue (must stay empty)
        {
            auto tx = make_pkt(0x70000100U, 0xFU, 2, false, 0, 0, 0,
                               0x0AAU, 2, 3, false, 0, "DIR_FLUSH_AT_EMPTY");
            tx.flush = 1;
            tx_queue.push(tx);
        }
        // Partial fill -> mid-flight synchronous reset with concurrent enq & deq
        tx_queue.push(make_pkt(0x71000000U, 0xFU, 0, false, 0, 0, 0, 0x055U, 1, 2, false, 0, "DIR_PRE_RST1"));
        tx_queue.push(make_pkt(0x71000010U, 0x7U, 0, false, 0, 0, 0, 0x066U, 2, 3, false, 0, "DIR_PRE_RST2"));
        {
            auto tx = make_pkt(0x71000020U, 0xFU, 3, true, 1, 2, 0x72000000U,
                               0x077U, 3, 4, false, 0, "DIR_MID_RESET_CONFLICT");
            tx.reset = 1;
            tx_queue.push(tx);
        }
        // Simultaneous reset=1 & flush=1 with concurrent enq
        tx_queue.push(make_pkt(0x72000000U, 0xFU, 0, false, 0, 0, 0, 0x088U, 4, 5, false, 0, "DIR_PRE_RST_FLUSH"));
        {
            auto tx = make_pkt(0x72000010U, 0xFU, 4, false, 0, 0, 0, 0x099U, 5, 6, false, 0, "DIR_RST_AND_FLUSH");
            tx.reset = 1;
            tx.flush = 1;
            tx_queue.push(tx);
        }

        // --------------------------------------------------------------------
        // Phase 2: Weighted Constrained-Random & GIGO Stress Bank
        // --------------------------------------------------------------------
        enum class Cat {
            NORMAL_SIMUL,
            BURST_FILL,
            BURST_DRAIN,
            FLUSH_CONFLICT,
            MID_RESET,
            GIGO_CLAMP,
            IDLE_BUBBLE
        };

        dv::WeightedPicker<Cat> picker;
        picker.add(Cat::NORMAL_SIMUL,   42)
              .add(Cat::BURST_FILL,     18)
              .add(Cat::BURST_DRAIN,    14)
              .add(Cat::GIGO_CLAMP,     10)
              .add(Cat::FLUSH_CONFLICT,  6)
              .add(Cat::IDLE_BUBBLE,     7)
              .add(Cat::MID_RESET,       3);

        uint64_t rand_len = rng.pick_test_length(400, 750, len_override);
        for (uint64_t i = 0; i < rand_len; ++i) {
            Cat c = picker.pick(rng);
            switch (c) {
                case Cat::NORMAL_SIMUL: {
                    bool do_enq    = rng.chance(75);
                    uint8_t deq_c  = static_cast<uint8_t>(rng.range_u32(0, 4));
                    if (do_enq) {
                        tx_queue.push(make_random_pkt(rng, deq_c, true));
                    } else if (deq_c > 0) {
                        tx_queue.push(make_deq(deq_c, "RAND_DEQ"));
                    } else {
                        tx_queue.push(make_idle(rng, "RAND_IDLE"));
                    }
                    break;
                }
                case Cat::BURST_FILL: {
                    int burst = rng.range_int(2, 5);
                    for (int b = 0; b < burst; ++b) {
                        uint8_t deq_c = rng.chance(20) ? 1U : 0U;
                        auto tx = make_random_pkt(rng, deq_c, false);
                        tx.enq_mask = rng.chance(70) ? 0xFU : static_cast<uint8_t>(rng.range_u32(1, 15));
                        tx.desc = "RAND_BURST_FILL";
                        tx_queue.push(tx);
                    }
                    break;
                }
                case Cat::BURST_DRAIN: {
                    int burst = rng.range_int(2, 5);
                    for (int b = 0; b < burst; ++b) {
                        tx_queue.push(make_deq(static_cast<uint8_t>(rng.range_u32(1, 4)), "RAND_BURST_DRAIN"));
                    }
                    break;
                }
                case Cat::FLUSH_CONFLICT: {
                    auto tx = make_random_pkt(rng, static_cast<uint8_t>(rng.range_u32(0, 7)), true);
                    tx.enq_valid = rng.chance(75) ? 1U : 0U;
                    tx.flush     = 1;
                    tx.desc      = "RAND_FLUSH";
                    tx_queue.push(tx);
                    break;
                }
                case Cat::MID_RESET: {
                    auto tx = make_random_pkt(rng, static_cast<uint8_t>(rng.range_u32(0, 7)), true);
                    tx.enq_valid = rng.chance(75) ? 1U : 0U;
                    tx.reset     = 1;
                    tx.flush     = rng.chance(30) ? 1U : 0U;
                    tx.desc      = "RAND_RESET";
                    tx_queue.push(tx);
                    break;
                }
                case Cat::GIGO_CLAMP: {
                    uint8_t gigo_deq = static_cast<uint8_t>(rng.range_u32(5, 7));
                    if (rng.chance(60)) {
                        auto tx = make_random_pkt(rng, gigo_deq, true);
                        tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                        tx.desc = "RAND_GIGO_CLAMP";
                        tx_queue.push(tx);
                    } else {
                        tx_queue.push(make_deq(gigo_deq, "RAND_GIGO_DEQ_CLAMP", dv::NegPolicy::DOC_ERROR));
                    }
                    break;
                }
                case Cat::IDLE_BUBBLE: {
                    int idle_n = rng.range_int(1, 4);
                    for (int k = 0; k < idle_n; ++k) {
                        tx_queue.push(make_idle(rng, "RAND_IDLE"));
                    }
                    break;
                }
            }
        }

        // Final drain to verify every remaining entry in the FIFO
        push_drain(6, 4, "FINAL_DRAIN");
    }

    bool has_next() const { return !tx_queue.empty(); }

    FetchBuffer_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Assigns seq_id & Drives DUT Input Pins
// ============================================================================
class FetchBuffer_Driver {
public:
    uint64_t next_seq_id = 1;

    static void drive_pins(VFetchBuffer_dv* dut, const FetchBuffer_InTx& tx) {
        dut->reset              = tx.reset & 1U;
        dut->flush              = tx.flush & 1U;
        dut->enq_valid          = tx.enq_valid & 1U;
        dut->enq_mask           = tx.enq_mask & 0xFU;
        dut->enq_pc_base        = tx.enq_pc_base;
        for (int s = 0; s < 4; ++s) {
            dut->enq_fetch_line[s] = tx.enq_fetch_line[s];
        }
        dut->enq_pred_taken     = tx.enq_pred_taken & 1U;
        dut->enq_pred_br_offset = tx.enq_pred_br_offset & 0x3U;
        dut->enq_pred_br_type   = tx.enq_pred_br_type & 0x3U;
        dut->enq_pred_target    = tx.enq_pred_target;
        dut->enq_ghr            = tx.enq_ghr & 0x3FFU;
        dut->enq_ras_tos        = tx.enq_ras_tos & 0x7U;
        dut->enq_ras_cnt        = tx.enq_ras_cnt & 0xFU;
        dut->enq_exc_valid      = tx.enq_exc_valid & 1U;
        dut->enq_exc_cause      = tx.enq_exc_cause & 0xFU;
        dut->deq_ready_cnt      = tx.deq_ready_cnt & 0x7U;
    }

    FetchBuffer_InTx drive_tx(VFetchBuffer_dv* dut, FetchBuffer_InTx tx, uint64_t cycle) {
        tx.cycle = cycle;
        if (tx.is_active()) {
            tx.seq_id = next_seq_id++;
        } else {
            tx.seq_id = 0;
        }
        drive_pins(dut, tx);
        return tx;
    }

    static void drive_initial_reset(VFetchBuffer_dv* dut, uint32_t noise_val) {
        FetchBuffer_InTx rst;
        rst.reset              = 1;
        rst.flush              = 0;
        rst.enq_valid          = 1;
        rst.enq_mask           = 0xFU;
        rst.enq_pc_base        = noise_val;
        for (int s = 0; s < 4; ++s) rst.enq_fetch_line[s] = noise_val ^ (0x11111111U * (s + 1));
        rst.enq_pred_taken     = 1;
        rst.enq_pred_br_offset = 3;
        rst.enq_pred_br_type   = 2;
        rst.enq_pred_target    = noise_val ^ 0xAAAA5555U;
        rst.enq_ghr            = 0x3FFU;
        rst.enq_ras_tos        = 7;
        rst.enq_ras_cnt        = 15;
        rst.enq_exc_valid      = 1;
        rst.enq_exc_cause      = 12;
        rst.deq_ready_cnt      = 4;
        drive_pins(dut, rst);
    }
};

// ============================================================================
// 3. PASSIVE INPUT & OUTPUT MONITORS (Strictly const VFetchBuffer_dv* ONLY)
// ============================================================================
class FetchBuffer_InMonitor {
public:
    const VFetchBuffer_dv* dut;
    uint64_t               mon_seq_id      = 1;
    bool                   seen_post_reset = false;

    explicit FetchBuffer_InMonitor(const VFetchBuffer_dv* d) : dut(d) {}

    FetchBuffer_InTx sample(uint64_t cycle) {
        FetchBuffer_InTx tx;
        tx.cycle              = cycle;
        tx.reset              = dut->reset & 1U;
        tx.flush              = dut->flush & 1U;
        tx.enq_valid          = dut->enq_valid & 1U;
        tx.enq_mask           = dut->enq_mask & 0xFU;
        tx.enq_pc_base        = dut->enq_pc_base;
        for (int s = 0; s < 4; ++s) {
            tx.enq_fetch_line[s] = dut->enq_fetch_line[s];
        }
        tx.enq_pred_taken     = dut->enq_pred_taken & 1U;
        tx.enq_pred_br_offset = dut->enq_pred_br_offset & 0x3U;
        tx.enq_pred_br_type   = dut->enq_pred_br_type & 0x3U;
        tx.enq_pred_target    = dut->enq_pred_target;
        tx.enq_ghr            = dut->enq_ghr & 0x3FFU;
        tx.enq_ras_tos        = dut->enq_ras_tos & 0x7U;
        tx.enq_ras_cnt        = dut->enq_ras_cnt & 0xFU;
        tx.enq_exc_valid      = dut->enq_exc_valid & 1U;
        tx.enq_exc_cause      = dut->enq_exc_cause & 0xFU;
        tx.deq_ready_cnt      = dut->deq_ready_cnt & 0x7U;

        if (!seen_post_reset) {
            if (tx.reset) {
                tx.seq_id = 0;  // Initial power-on reset phase
                return tx;
            }
            seen_post_reset = true;
        }

        if (tx.is_active()) {
            tx.seq_id = mon_seq_id++;
        } else {
            tx.seq_id = 0;
        }
        return tx;
    }
};

class FetchBuffer_OutMonitor {
public:
    const VFetchBuffer_dv* dut;

    explicit FetchBuffer_OutMonitor(const VFetchBuffer_dv* d) : dut(d) {}

    FetchBuffer_OutTx sample(uint64_t cycle, uint64_t seq_id) const {
        FetchBuffer_OutTx out;
        out.seq_id           = seq_id;
        out.cycle            = cycle;
        out.enq_ready        = dut->enq_ready & 1U;
        out.deq_valid        = dut->deq_valid & 0xFU;
        for (int k = 0; k < 4; ++k) {
            out.deq_pc[k]          = dut->deq_pc[k];
            out.deq_instr[k]       = dut->deq_instr[k];
            out.deq_pred_target[k] = dut->deq_pred_target[k];
        }
        out.deq_pred_taken   = dut->deq_pred_taken & 0xFU;
        out.deq_pred_br_type = dut->deq_pred_br_type & 0xFFU;
        out.deq_ghr          = dut->deq_ghr & 0xFFFFFFFFFFULL;
        out.deq_ras_tos      = dut->deq_ras_tos & 0xFFFU;
        out.deq_ras_cnt      = dut->deq_ras_cnt & 0xFFFFU;
        out.deq_exc_valid    = dut->deq_exc_valid & 0xFU;
        out.deq_exc_cause    = dut->deq_exc_cause & 0xFFFFU;
        out.fb_count         = dut->fb_count & 0x1FU;
        out.fb_empty         = dut->fb_empty & 1U;
        out.fb_full          = dut->fb_full & 1U;
        return out;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived 16-Entry Circular FIFO)
// ============================================================================
class FetchBuffer_Checker {
public:
    std::array<GoldenEntry, FB_DEPTH> mem{};
    uint32_t                          head_q  = 0;
    uint32_t                          tail_q  = 0;
    uint32_t                          count_q = 0;
    bool                              initialized = false;

    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int max_err_logs  = 20;

    dv::CoverageCollector cov;

    FetchBuffer_Checker() {
        for (int m = 0; m < 16; ++m) cov.define("enq_mask/" + dv::fmt_hex8(static_cast<uint8_t>(m)), 1);
        for (int s = 0; s < 4; ++s) cov.define("pred_taken_slot/" + std::to_string(s), 1);
        for (int b = 0; b < 4; ++b) cov.define("pred_br_type/" + std::string(br_type_name(static_cast<uint8_t>(b))), 1);
        cov.define("pred_taken_masked_out", 1);
        cov.define("pred_not_taken", 1);
        cov.define("pc_base_unaligned_ignored", 1);
        cov.define("pc_fallthrough_wrap32", 1);
        cov.define("exc_access_fault", 1);
        cov.define("exc_page_fault", 1);
        cov.define("exc_cause_suppressed", 1);
        for (uint32_t o = 0; o <= FB_DEPTH; ++o) cov.define("occupancy/" + std::to_string(o), 1);
        cov.define("enq_backpressure_reject", 1);
        cov.define("enq_backpressure_with_deq", 1);
        for (int d = 0; d <= 4; ++d) cov.define("deq_cnt/" + std::to_string(d), 1);
        cov.define("deq_clamp_over_count", 1);
        cov.define("deq_clamp_over_4_gigo", 1);
        cov.define("simul_enq_deq", 1);
        cov.define("simul_enq_deq_at_empty", 1);
        cov.define("simul_enq_deq_at_thresh", 1);
        cov.define("ptr_wrap_enq", 1);
        cov.define("ptr_wrap_deq", 1);
        cov.define("flush_nonempty_with_enq_deq", 1);
        cov.define("flush_full", 1);
        cov.define("flush_empty_with_enq", 1);
        cov.define("mid_reset_nonempty", 1);
        cov.define("idle_retention", 1);
    }

    // Compute expected combinational outputs strictly from registered state
    FetchBuffer_OutTx expected_outputs() const {
        FetchBuffer_OutTx exp;
        exp.fb_count  = static_cast<uint8_t>(count_q);
        exp.fb_empty  = (count_q == 0) ? 1U : 0U;
        exp.fb_full   = (count_q == FB_DEPTH) ? 1U : 0U;
        exp.enq_ready = (count_q <= FB_ENQ_THRESH) ? 1U : 0U;

        exp.deq_valid        = 0;
        exp.deq_pred_taken   = 0;
        exp.deq_pred_br_type = 0;
        exp.deq_ghr          = 0;
        exp.deq_ras_tos      = 0;
        exp.deq_ras_cnt      = 0;
        exp.deq_exc_valid    = 0;
        exp.deq_exc_cause    = 0;

        for (uint32_t k = 0; k < 4; ++k) {
            if (count_q > k) {
                const GoldenEntry& e = mem[(head_q + k) % FB_DEPTH];
                exp.deq_valid        |= static_cast<uint8_t>(1U << k);
                exp.deq_pc[k]         = e.pc;
                exp.deq_instr[k]      = e.instr;
                exp.deq_pred_taken   |= static_cast<uint8_t>((e.pred_taken & 1U) << k);
                exp.deq_pred_br_type |= static_cast<uint8_t>((e.pred_br_type & 3U) << (2 * k));
                exp.deq_pred_target[k]= e.pred_target;
                exp.deq_ghr          |= (static_cast<uint64_t>(e.ghr & 0x3FFU) << (10 * k));
                exp.deq_ras_tos      |= static_cast<uint16_t>((e.ras_tos & 7U) << (3 * k));
                exp.deq_ras_cnt      |= static_cast<uint16_t>((e.ras_cnt & 0xFU) << (4 * k));
                exp.deq_exc_valid    |= static_cast<uint8_t>((e.exc_valid & 1U) << k);
                exp.deq_exc_cause    |= static_cast<uint16_t>((e.exc_cause & 0xFU) << (4 * k));
            } else {
                // Invalid lanes MUST output all zeros across every deq_* payload slice
                exp.deq_pc[k]          = 0;
                exp.deq_instr[k]       = 0;
                exp.deq_pred_target[k] = 0;
            }
        }
        return exp;
    }

    static std::string diff_outputs(const FetchBuffer_OutTx& exp, const FetchBuffer_OutTx& got) {
        std::ostringstream oss;
        auto add_sep = [&]() { if (oss.tellp() > 0) oss << "; "; };

        if (got.fb_count != exp.fb_count) {
            add_sep(); oss << "fb_count(exp=" << int(exp.fb_count) << " got=" << int(got.fb_count) << ")";
        }
        if (got.fb_empty != exp.fb_empty) {
            add_sep(); oss << "fb_empty(exp=" << int(exp.fb_empty) << " got=" << int(got.fb_empty) << ")";
        }
        if (got.fb_full != exp.fb_full) {
            add_sep(); oss << "fb_full(exp=" << int(exp.fb_full) << " got=" << int(got.fb_full) << ")";
        }
        if (got.enq_ready != exp.enq_ready) {
            add_sep(); oss << "enq_ready(exp=" << int(exp.enq_ready) << " got=" << int(got.enq_ready) << ")";
        }
        if (got.deq_valid != exp.deq_valid) {
            add_sep(); oss << "deq_valid(exp=" << dv::fmt_hex8(exp.deq_valid) << " got=" << dv::fmt_hex8(got.deq_valid) << ")";
        }
        for (int k = 0; k < 4; ++k) {
            if (got.deq_pc[k] != exp.deq_pc[k]) {
                add_sep(); oss << "deq_pc[" << k << "](exp=" << dv::fmt_hex32(exp.deq_pc[k]) << " got=" << dv::fmt_hex32(got.deq_pc[k]) << ")";
            }
            if (got.deq_instr[k] != exp.deq_instr[k]) {
                add_sep(); oss << "deq_instr[" << k << "](exp=" << dv::fmt_hex32(exp.deq_instr[k]) << " got=" << dv::fmt_hex32(got.deq_instr[k]) << ")";
            }
            if (got.deq_pred_target[k] != exp.deq_pred_target[k]) {
                add_sep(); oss << "deq_pred_target[" << k << "](exp=" << dv::fmt_hex32(exp.deq_pred_target[k]) << " got=" << dv::fmt_hex32(got.deq_pred_target[k]) << ")";
            }
        }
        if (got.deq_pred_taken != exp.deq_pred_taken) {
            add_sep(); oss << "deq_pred_taken(exp=" << dv::fmt_hex8(exp.deq_pred_taken) << " got=" << dv::fmt_hex8(got.deq_pred_taken) << ")";
        }
        if (got.deq_pred_br_type != exp.deq_pred_br_type) {
            add_sep(); oss << "deq_pred_br_type(exp=" << dv::fmt_hex8(exp.deq_pred_br_type) << " got=" << dv::fmt_hex8(got.deq_pred_br_type) << ")";
        }
        if (got.deq_ghr != exp.deq_ghr) {
            add_sep(); oss << "deq_ghr(exp=" << dv::fmt_hex(exp.deq_ghr, 10) << " got=" << dv::fmt_hex(got.deq_ghr, 10) << ")";
        }
        if (got.deq_ras_tos != exp.deq_ras_tos) {
            add_sep(); oss << "deq_ras_tos(exp=" << dv::fmt_hex(exp.deq_ras_tos, 3) << " got=" << dv::fmt_hex(got.deq_ras_tos, 3) << ")";
        }
        if (got.deq_ras_cnt != exp.deq_ras_cnt) {
            add_sep(); oss << "deq_ras_cnt(exp=" << dv::fmt_hex16(exp.deq_ras_cnt) << " got=" << dv::fmt_hex16(got.deq_ras_cnt) << ")";
        }
        if (got.deq_exc_valid != exp.deq_exc_valid) {
            add_sep(); oss << "deq_exc_valid(exp=" << dv::fmt_hex8(exp.deq_exc_valid) << " got=" << dv::fmt_hex8(got.deq_exc_valid) << ")";
        }
        if (got.deq_exc_cause != exp.deq_exc_cause) {
            add_sep(); oss << "deq_exc_cause(exp=" << dv::fmt_hex16(exp.deq_exc_cause) << " got=" << dv::fmt_hex16(got.deq_exc_cause) << ")";
        }
        return oss.str();
    }

    // Check pre-edge outputs (verifies outputs depend ONLY on registered state,
    // with zero combinational leak from flush, reset, enq_valid, or deq_ready_cnt)
    std::string check_pre_edge(const FetchBuffer_InTx& in_tx, const FetchBuffer_OutTx& pre_out) {
        if (!initialized) return "";
        FetchBuffer_OutTx exp = expected_outputs();
        std::string diff = diff_outputs(exp, pre_out);
        if (!diff.empty()) {
            return "PRE-EDGE COMB-LEAK: " + diff +
                   " [rst=" + std::to_string(in_tx.reset) +
                   " fl=" + std::to_string(in_tx.flush) +
                   " deq_rc=" + std::to_string(in_tx.deq_ready_cnt) + "]";
        }
        return "";
    }

    // Step golden state for rising clock edge on observed inputs & check post-edge outputs
    std::string step_and_check(const FetchBuffer_InTx& in_tx,
                               const FetchBuffer_OutTx& pre_out,
                               const FetchBuffer_OutTx& post_out,
                               bool is_initial_reset) {
        std::string pre_err = is_initial_reset ? "" : check_pre_edge(in_tx, pre_out);

        uint32_t pre_count     = count_q;
        bool     pre_enq_ready = (count_q <= FB_ENQ_THRESH);

        // Record coverage & advance golden circular FIFO model
        if (in_tx.reset || in_tx.flush) {
            if (!is_initial_reset) {
                if (in_tx.reset && pre_count > 0) cov.hit("mid_reset_nonempty");
                if (in_tx.flush && !in_tx.reset) {
                    if (pre_count == FB_DEPTH) cov.hit("flush_full");
                    if (pre_count > 0 && in_tx.enq_valid && in_tx.deq_ready_cnt > 0)
                        cov.hit("flush_nonempty_with_enq_deq");
                    if (pre_count == 0 && in_tx.enq_valid)
                        cov.hit("flush_empty_with_enq");
                }
            }
            head_q      = 0;
            tail_q      = 0;
            count_q     = 0;
            initialized = true;
        } else {
            // Normal operation
            uint32_t act_enq_cnt = 0;
            uint32_t act_deq_cnt = std::min<uint32_t>(
                std::min<uint32_t>(in_tx.deq_ready_cnt, 4U), pre_count);

            if (in_tx.enq_valid) {
                if (pre_enq_ready) {
                    cov.hit("enq_mask/" + dv::fmt_hex8(in_tx.enq_mask));
                    if ((in_tx.enq_pc_base & 0xFU) != 0 && in_tx.enq_mask != 0) {
                        cov.hit("pc_base_unaligned_ignored");
                    }
                    if (in_tx.enq_pred_taken) {
                        if (((in_tx.enq_mask >> in_tx.enq_pred_br_offset) & 1U) == 0 && in_tx.enq_mask != 0) {
                            cov.hit("pred_taken_masked_out");
                        }
                    } else if (in_tx.enq_mask != 0) {
                        cov.hit("pred_not_taken");
                    }

                    uint32_t slot_off = 0;
                    for (uint32_t s = 0; s < 4; ++s) {
                        if ((in_tx.enq_mask >> s) & 1U) {
                            uint32_t idx     = (tail_q + slot_off) % FB_DEPTH;
                            uint32_t slot_pc = (in_tx.enq_pc_base & 0xFFFFFFF0U) | (s << 2);
                            bool is_pred_br  = (in_tx.enq_pred_taken != 0) && (s == in_tx.enq_pred_br_offset);

                            GoldenEntry e;
                            e.pc           = slot_pc;
                            e.instr        = in_tx.enq_fetch_line[s];
                            e.pred_taken   = is_pred_br ? 1U : 0U;
                            e.pred_br_type = is_pred_br ? (in_tx.enq_pred_br_type & 3U) : 0U;
                            e.pred_target  = is_pred_br ? in_tx.enq_pred_target : (slot_pc + 4U);
                            e.ghr          = in_tx.enq_ghr & 0x3FFU;
                            e.ras_tos      = in_tx.enq_ras_tos & 7U;
                            e.ras_cnt      = in_tx.enq_ras_cnt & 0xFU;
                            e.exc_valid    = in_tx.enq_exc_valid & 1U;
                            e.exc_cause    = e.exc_valid ? (in_tx.enq_exc_cause & 0xFU) : 0U;

                            mem[idx] = e;
                            slot_off++;

                            if (is_pred_br) {
                                cov.hit("pred_taken_slot/" + std::to_string(s));
                                cov.hit("pred_br_type/" + std::string(br_type_name(e.pred_br_type)));
                            } else if (slot_pc == 0xFFFFFFFCU) {
                                cov.hit("pc_fallthrough_wrap32");
                            }
                            if (e.exc_valid) {
                                if (e.exc_cause == 1)  cov.hit("exc_access_fault");
                                if (e.exc_cause == 12) cov.hit("exc_page_fault");
                            } else if (in_tx.enq_exc_cause != 0) {
                                cov.hit("exc_cause_suppressed");
                            }
                        }
                    }
                    act_enq_cnt = slot_off;
                    if (tail_q + act_enq_cnt >= FB_DEPTH && act_enq_cnt > 0) {
                        cov.hit("ptr_wrap_enq");
                    }
                    tail_q = (tail_q + act_enq_cnt) % FB_DEPTH;
                } else {
                    cov.hit("enq_backpressure_reject");
                    if (in_tx.deq_ready_cnt > 0) cov.hit("enq_backpressure_with_deq");
                }
            }

            // Dequeue clamping & pointer update
            if (in_tx.deq_ready_cnt >= 5) {
                cov.hit("deq_clamp_over_4_gigo");
            } else if (in_tx.deq_ready_cnt > pre_count) {
                cov.hit("deq_clamp_over_count");
            }
            cov.hit("deq_cnt/" + std::to_string(act_deq_cnt));

            if (head_q + act_deq_cnt >= FB_DEPTH && act_deq_cnt > 0) {
                cov.hit("ptr_wrap_deq");
            }
            head_q  = (head_q + act_deq_cnt) % FB_DEPTH;
            count_q = pre_count + act_enq_cnt - act_deq_cnt;

            if (act_enq_cnt > 0 && act_deq_cnt > 0) cov.hit("simul_enq_deq");
            if (pre_count == 0 && act_enq_cnt > 0 && in_tx.deq_ready_cnt > 0) cov.hit("simul_enq_deq_at_empty");
            if (pre_count == FB_ENQ_THRESH && act_enq_cnt == 4 && act_deq_cnt > 0) cov.hit("simul_enq_deq_at_thresh");
            if (!in_tx.is_active() && pre_count > 0) cov.hit("idle_retention");
        }

        cov.hit("occupancy/" + std::to_string(count_q));

        FetchBuffer_OutTx exp_post = expected_outputs();
        std::string post_err       = diff_outputs(exp_post, post_out);

        if (is_initial_reset) {
            // Still verify reset leaves DUT cleanly cleared
            if (!post_err.empty()) {
                fail_count++;
                if (fail_count <= max_err_logs) {
                    std::cerr << "[FAIL] Initial Reset cycle=" << in_tx.cycle << " | " << post_err << "\n";
                }
                return "FAIL [RESET: " + post_err + "]";
            }
            return "RESET_OK";
        }

        total_checked++;
        if (pre_err.empty() && post_err.empty()) {
            pass_count++;
            return "PASS";
        }

        fail_count++;
        std::string combined = pre_err;
        if (!post_err.empty()) {
            if (!combined.empty()) combined += " | ";
            combined += "POST-EDGE: " + post_err;
        }
        if (fail_count <= max_err_logs) {
            std::cerr << "[FAIL] seq_id=" << in_tx.seq_id
                      << " cycle=" << in_tx.cycle
                      << " (rst=" << int(in_tx.reset)
                      << " fl=" << int(in_tx.flush)
                      << " enq_v=" << int(in_tx.enq_valid)
                      << " mask=" << dv::fmt_hex8(in_tx.enq_mask)
                      << " pc=" << dv::fmt_hex32(in_tx.enq_pc_base)
                      << " deq_rc=" << int(in_tx.deq_ready_cnt)
                      << ") | " << combined << "\n";
        }
        return "FAIL [" + combined + "]";
    }
};

// Format aligned trace columns matching header:
//   Cycle    |  SeqID   | R/F | EnqVM |   EnqPC    | DReq |  Cnt   | R/EF | DV  | Event & Verdict
std::string fmt_trace_cols(const FetchBuffer_InTx& in_tx,
                           uint32_t pre_cnt,
                           const FetchBuffer_OutTx& post_out,
                           bool is_init_rst) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(in_tx.seq_id, is_init_rst) << "|";
    oss << " " << int(in_tx.reset) << "/" << int(in_tx.flush) << " |";
    if (in_tx.enq_valid && !is_init_rst) {
        std::ostringstream vm;
        vm << "1:0x" << std::hex << std::uppercase << int(in_tx.enq_mask);
        oss << " " << vm.str() << " |";
        oss << " " << dv::fmt_hex32(in_tx.enq_pc_base) << " |";
    } else {
        oss << "   -   |";
        oss << "     -      |";
    }
    if (in_tx.deq_ready_cnt > 0 && !is_init_rst) {
        oss << "  " << int(in_tx.deq_ready_cnt) << "   |";
    } else {
        oss << "  -   |";
    }
    {
        std::ostringstream c;
        c << std::setw(2) << pre_cnt << "->" << std::setw(2) << int(post_out.fb_count);
        oss << " " << c.str() << " |";
    }
    oss << " " << int(post_out.enq_ready) << "/" << int(post_out.fb_empty) << int(post_out.fb_full) << " |";
    {
        std::ostringstream dv_s;
        dv_s << "0x" << std::hex << std::uppercase << int(post_out.deq_valid);
        oss << " " << dv_s.str() << " |";
    }
    return oss.str();
}

}  // namespace

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../FetchBuffer.trace");
    dv::SimContext<VFetchBuffer_dv> sim(opt.vcd_trace, "FetchBuffer_waveform.vcd");

    FetchBuffer_Generator  gen;
    gen.generate(opt.seed, opt.len);
    FetchBuffer_Driver     drv;
    FetchBuffer_InMonitor  in_mon(sim.dut.get());
    FetchBuffer_OutMonitor out_mon(sim.dut.get());
    FetchBuffer_Checker    chk;
    dv::CycleTraceLogger   log;

    const std::string hdr =
        "   Cycle    |  SeqID   | R/F | EnqVM |   EnqPC    | DReq |  Cnt   | R/EF | DV  | Event & Verdict";
    const std::string sep =
        "------------+----------+-----+-------+------------+------+--------+------+-----+---------------------------";
    if (!log.open(opt.trace_file_path, "FetchBuffer", opt.seed, hdr, sep, 112, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    // ------------------------------------------------------------------------
    // 1. Power-on Synchronous Reset (3 cycles, driving non-zero noise on inputs)
    // ------------------------------------------------------------------------
    for (int r = 0; r < 3; ++r) {
        uint64_t cyc = sim.cycle;
        FetchBuffer_Driver::drive_initial_reset(sim.dut.get(), 0xA5A50000U + static_cast<uint32_t>(r));
        sim.eval();

        FetchBuffer_InTx  in_tx   = in_mon.sample(cyc);
        FetchBuffer_OutTx pre_out = out_mon.sample(cyc, in_tx.seq_id);
        uint32_t          pre_cnt = chk.count_q;

        sim.tick();

        FetchBuffer_OutTx post_out = out_mon.sample(sim.cycle, in_tx.seq_id);
        std::string verdict        = chk.step_and_check(in_tx, pre_out, post_out, true);
        bool is_fail               = verdict.rfind("FAIL", 0) == 0;
        log.log_row(cyc, !is_fail, "INIT_RST",
                    fmt_trace_cols(in_tx, pre_cnt, post_out, true),
                    is_fail ? verdict : "DUT Reset asserted");
    }

    // ------------------------------------------------------------------------
    // 2. Main Stimulus Execution Loop
    // ------------------------------------------------------------------------
    while (gen.has_next()) {
        uint64_t cyc = sim.cycle;
        FetchBuffer_InTx stim = gen.next();
        drv.drive_tx(sim.dut.get(), stim, cyc);
        sim.eval();

        // Passive InMonitor observes DUT pins ONLY (decoupled from Driver)
        FetchBuffer_InTx  obs_in  = in_mon.sample(cyc);
        FetchBuffer_OutTx pre_out = out_mon.sample(cyc, obs_in.seq_id);
        uint32_t          pre_cnt = chk.count_q;

        sim.tick();

        // Passive OutMonitor observes post-edge DUT output pins ONLY
        FetchBuffer_OutTx post_out = out_mon.sample(sim.cycle, obs_in.seq_id);
        std::string verdict        = chk.step_and_check(obs_in, pre_out, post_out, false);
        bool is_fail               = dv::CycleTraceLogger::is_fail_verdict(verdict);
        bool is_idle               = !obs_in.is_active();

        std::string cols = fmt_trace_cols(obs_in, pre_cnt, post_out, false);
        if (is_idle && !is_fail) {
            log.log_row(cyc, true, "IDLE_" + std::to_string(post_out.fb_count), cols, "IDLE (hold)");
        } else {
            std::string ev;
            if (obs_in.reset)      ev = "RESET -> " + verdict;
            else if (obs_in.flush) ev = "FLUSH -> " + verdict;
            else if (obs_in.enq_valid && obs_in.deq_ready_cnt > 0) ev = "ENQ+DEQ -> " + verdict;
            else if (obs_in.enq_valid) ev = (pre_out.enq_ready ? "ENQ -> " : "ENQ(BP) -> ") + verdict;
            else if (obs_in.deq_ready_cnt > 0) ev = "DEQ -> " + verdict;
            else ev = "IDLE -> " + verdict;
            log.log_row(cyc, false, "", cols, ev);
        }
    }

    std::string cov_summary = "Cov=" + std::to_string(chk.cov.covered_bins()) + "/" +
                              std::to_string(chk.cov.total_bins()) + " bins";
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, cov_summary);

    chk.cov.write_json(opt.cov_out_path, "FetchBuffer", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    std::vector<std::pair<std::string, std::string>> extra = {
        {"Coverage Bins", std::to_string(chk.cov.covered_bins()) + " / " + std::to_string(chk.cov.total_bins())}
    };
    dv::print_dv_summary("FetchBuffer", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Fetch/FetchBuffer/FetchBuffer.trace", extra);

    if (chk.cov.covered_bins() < chk.cov.total_bins()) {
        std::cout << "[COV-INFO] Uncovered bins:\n";
        for (const auto& kv : chk.cov.bins) {
            if (kv.second.hits < kv.second.goal) {
                std::cout << "  - " << kv.first << " (hits=" << kv.second.hits << ", goal=" << kv.second.goal << ")\n";
            }
        }
    }

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
