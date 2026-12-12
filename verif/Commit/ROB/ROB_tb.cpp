// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: ROB (Commit)
// Location: verif/Commit/ROB/ROB_tb.cpp
// Generated strictly from RTL Documentation (docs/rtl_docs_db/Commit/ROB.json)
//
// Architecture:
//   1. ROB_Generator  : Directed + Corner + Negative/GIGO + Seeded Random Bank
//   2. ROB_Driver     : Pops stimulus, assigns seq_id, drives DUT input pins
//   3. ROB_InMonitor  : Passive pin-level input observer (const VROB_dv* ONLY)
//   4. ROB_OutMonitor : Passive pin-level output observer (const VROB_dv* ONLY)
//   5. ROB_Checker    : Independent spec-derived Golden Reference Model +
//                       CoverageCollector + CycleTraceLogger
// ============================================================================

#include "VROB_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr int      kRobDepth   = 64;
constexpr uint8_t  kIdxMask    = 0x3FU;
constexpr uint8_t  kAllocTh    = 60;

inline uint8_t popcount4(uint8_t mask) {
    uint8_t c = 0;
    for (int i = 0; i < 4; ++i) c += ((mask >> i) & 1U);
    return c;
}

inline uint8_t get_bits_u32(uint32_t v, int shift, uint32_t mask) {
    return static_cast<uint8_t>((v >> shift) & mask);
}

inline uint8_t get_bits_u16(uint16_t v, int shift, uint16_t mask) {
    return static_cast<uint8_t>((v >> shift) & mask);
}

inline uint8_t get_bits_u8(uint8_t v, int shift, uint8_t mask) {
    return static_cast<uint8_t>((v >> shift) & mask);
}

struct ROB_InTx {
    uint64_t      seq_id      = 0;
    uint64_t      start_cycle = 0;
    dv::NegPolicy neg_policy  = dv::NegPolicy::NORMAL;
    std::string   desc;

    uint8_t   reset                 = 0;
    uint8_t   alloc_valid           = 0;
    VlWide<4> alloc_pc              = {};
    uint8_t   alloc_rd_we           = 0;
    uint8_t   alloc_rd_is_fp        = 0;
    uint32_t  alloc_rd_arch         = 0;
    uint32_t  alloc_prd_new         = 0;
    uint32_t  alloc_prd_old         = 0;
    uint8_t   alloc_is_store        = 0;
    uint8_t   alloc_is_branch       = 0;
    uint8_t   alloc_ckpt_id         = 0;
    uint8_t   alloc_is_serial       = 0;
    uint8_t   alloc_exc_valid       = 0;
    uint16_t  alloc_exc_cause       = 0;
    VlWide<4> alloc_exc_tval        = {};
    uint8_t   wb_alu_valid          = 0;
    uint32_t  wb_alu_rob_idx        = 0;
    uint8_t   wb_br_mispred         = 0;
    uint32_t  wb_br_target          = 0;
    uint8_t   wb_br_exc_valid       = 0;
    uint32_t  wb_br_exc_tval        = 0;
    uint8_t   wb_muldiv_valid       = 0;
    uint8_t   wb_muldiv_rob_idx     = 0;
    uint8_t   wb_fp_valid           = 0;
    uint16_t  wb_fp_rob_idx         = 0;
    uint16_t  wb_fp_fflags          = 0;
    uint8_t   wb_lsu_valid          = 0;
    uint8_t   wb_lsu_rob_idx        = 0;
    uint8_t   wb_lsu_exc_valid      = 0;
    uint8_t   wb_lsu_exc_cause      = 0;
    uint32_t  wb_lsu_exc_tval       = 0;
    uint8_t   wb_lsu_replay         = 0;
    uint8_t   head_serial_done      = 0;
    uint8_t   head_serial_flush     = 0;
    uint8_t   head_serial_exc_valid = 0;
    uint8_t   head_serial_exc_cause = 0;
    uint32_t  head_serial_exc_tval  = 0;
    uint8_t   irq_pending           = 0;
    uint8_t   irq_cause             = 0;

    bool has_input_event() const {
        return (alloc_valid != 0) || (wb_alu_valid != 0) || (wb_muldiv_valid != 0) ||
               (wb_fp_valid != 0) || (wb_lsu_valid != 0) || (head_serial_done != 0) ||
               (head_serial_flush != 0) || (head_serial_exc_valid != 0) || (irq_pending != 0);
    }
};

struct ROB_OutTx {
    uint64_t  seq_id             = 0;
    uint64_t  complete_cycle     = 0;
    uint64_t  latency_cycles     = 1;

    uint8_t   alloc_ready        = 0;
    uint32_t  alloc_rob_idx      = 0;
    uint8_t   comm_valid         = 0;
    uint8_t   comm_count         = 0;
    uint32_t  comm_rob_idx       = 0;
    VlWide<4> comm_pc            = {};
    uint8_t   comm_rd_we         = 0;
    uint8_t   comm_rd_is_fp      = 0;
    uint32_t  comm_rd_arch       = 0;
    uint32_t  comm_prd_new       = 0;
    uint32_t  comm_prd_old       = 0;
    uint8_t   comm_is_store      = 0;
    uint8_t   comm_is_branch     = 0;
    uint8_t   comm_fflags        = 0;
    uint8_t   rob_head_idx       = 0;
    uint8_t   rob_head_valid     = 0;
    uint8_t   rob_head_ready     = 0;
    uint8_t   rob_head_is_serial = 0;
    uint32_t  rob_head_pc        = 0;
    uint8_t   trap_flush_valid   = 0;
    uint8_t   trap_is_irq        = 0;
    uint32_t  trap_pc            = 0;
    uint8_t   trap_cause         = 0;
    uint32_t  trap_tval          = 0;
    uint8_t   replay_flush_valid = 0;
    uint32_t  replay_pc          = 0;
    uint8_t   serial_flush_valid = 0;
    uint8_t   br_flush_valid     = 0;
    uint8_t   br_flush_rob_idx   = 0;
    uint32_t  br_flush_target    = 0;
    uint8_t   br_flush_ckpt_id   = 0;
    uint8_t   rob_count          = 0;
    uint8_t   rob_empty          = 0;
    uint8_t   rob_full           = 0;

    bool has_output_event() const {
        return (comm_valid != 0) || (trap_flush_valid != 0) ||
               (replay_flush_valid != 0) || (serial_flush_valid != 0) ||
               (br_flush_valid != 0);
    }
};

// Helper struct for packing an allocation lane cleanly in Generator
struct AllocLaneCfg {
    bool     valid     = false;
    uint32_t pc        = 0;
    bool     rd_we     = false;
    bool     rd_is_fp  = false;
    uint8_t  rd_arch   = 0;
    uint8_t  prd_new   = 0;
    uint8_t  prd_old   = 0;
    bool     is_store  = false;
    bool     is_branch = false;
    uint8_t  ckpt_id   = 0;
    bool     is_serial = false;
    bool     exc_valid = false;
    uint8_t  exc_cause = 0;
    uint32_t exc_tval  = 0;
};

static void pack_alloc_lanes(ROB_InTx& tx, const std::array<AllocLaneCfg, 4>& lanes) {
    tx.alloc_valid     = 0;
    tx.alloc_rd_we     = 0;
    tx.alloc_rd_is_fp  = 0;
    tx.alloc_rd_arch   = 0;
    tx.alloc_prd_new   = 0;
    tx.alloc_prd_old   = 0;
    tx.alloc_is_store  = 0;
    tx.alloc_is_branch = 0;
    tx.alloc_ckpt_id   = 0;
    tx.alloc_is_serial = 0;
    tx.alloc_exc_valid = 0;
    tx.alloc_exc_cause = 0;
    for (int k = 0; k < 4; ++k) {
        const auto& l = lanes[static_cast<size_t>(k)];
        if (l.valid)     tx.alloc_valid     |= static_cast<uint8_t>(1U << k);
        if (l.rd_we)     tx.alloc_rd_we     |= static_cast<uint8_t>(1U << k);
        if (l.rd_is_fp)  tx.alloc_rd_is_fp  |= static_cast<uint8_t>(1U << k);
        if (l.is_store)  tx.alloc_is_store  |= static_cast<uint8_t>(1U << k);
        if (l.is_branch) tx.alloc_is_branch |= static_cast<uint8_t>(1U << k);
        if (l.is_serial) tx.alloc_is_serial |= static_cast<uint8_t>(1U << k);
        if (l.exc_valid) tx.alloc_exc_valid |= static_cast<uint8_t>(1U << k);
        tx.alloc_pc[k]       = l.pc;
        tx.alloc_exc_tval[k] = l.exc_tval;
        tx.alloc_rd_arch   |= (static_cast<uint32_t>(l.rd_arch & 0x1FU) << (k * 5));
        tx.alloc_prd_new   |= (static_cast<uint32_t>(l.prd_new & 0x7FU) << (k * 7));
        tx.alloc_prd_old   |= (static_cast<uint32_t>(l.prd_old & 0x7FU) << (k * 7));
        tx.alloc_ckpt_id   |= static_cast<uint8_t>((l.ckpt_id & 0x3U) << (k * 2));
        tx.alloc_exc_cause |= static_cast<uint16_t>(static_cast<uint16_t>(l.exc_cause & 0xFU) << (k * 4));
    }
}

static void set_wb_alu(ROB_InTx& tx, int port, uint8_t idx) {
    tx.wb_alu_valid |= static_cast<uint8_t>(1U << port);
    tx.wb_alu_rob_idx &= ~(0x3FU << (port * 6));
    tx.wb_alu_rob_idx |= (static_cast<uint32_t>(idx & kIdxMask) << (port * 6));
}

static void set_wb_fp(ROB_InTx& tx, int port, uint8_t idx, uint8_t fflags) {
    tx.wb_fp_valid |= static_cast<uint8_t>(1U << port);
    tx.wb_fp_rob_idx &= static_cast<uint16_t>(~(0x3FU << (port * 6)));
    tx.wb_fp_rob_idx |= static_cast<uint16_t>(static_cast<uint16_t>(idx & kIdxMask) << (port * 6));
    tx.wb_fp_fflags &= static_cast<uint16_t>(~(0x1FU << (port * 5)));
    tx.wb_fp_fflags |= static_cast<uint16_t>(static_cast<uint16_t>(fflags & 0x1FU) << (port * 5));
}

// ============================================================================
// Spec-Derived ROB Golden Model (used independently by ROB_Checker, and a
// lightweight separate stimulus-planner copy inside ROB_Generator)
// ============================================================================
struct RobEntry {
    bool     valid     = false;
    bool     ready     = false;
    uint32_t pc        = 0;
    uint8_t  rd_we     = 0;
    uint8_t  rd_is_fp  = 0;
    uint8_t  rd_arch   = 0;
    uint8_t  prd_new   = 0;
    uint8_t  prd_old   = 0;
    uint8_t  is_store  = 0;
    uint8_t  is_branch = 0;
    uint8_t  ckpt_id   = 0;
    uint8_t  is_serial = 0;
    uint8_t  exc_valid = 0;
    uint8_t  exc_cause = 0;
    uint32_t exc_tval  = 0;
    uint8_t  fflags    = 0;
    uint8_t  replay    = 0;
};

struct RobCombResult {
    ROB_OutTx out{};
    bool      full_flush = false;
    bool      do_alloc   = false;
    uint8_t   alloc_cnt  = 0;
    uint8_t   wb_br_idx  = 0;
    bool      wb_br_live = false;
    std::array<uint8_t, 4> alloc_slot{};
    std::array<uint8_t, 4> cm_idx{};
};

class RobGoldenState {
public:
    uint8_t head_q  = 0;
    uint8_t tail_q  = 0;
    uint8_t count_q = 0;
    std::array<RobEntry, kRobDepth> mem{};

    void reset_state() {
        head_q  = 0;
        tail_q  = 0;
        count_q = 0;
        for (auto& e : mem) {
            e.valid = false;
            e.ready = false;
        }
    }

    RobCombResult eval_comb(const ROB_InTx& in) const {
        RobCombResult r{};
        ROB_OutTx& o = r.out;

        // Registered status & head outputs
        o.rob_count          = count_q;
        o.rob_empty          = (count_q == 0) ? 1 : 0;
        o.rob_full           = (count_q == kRobDepth) ? 1 : 0;
        o.alloc_ready        = (count_q <= kAllocTh) ? 1 : 0;
        o.rob_head_idx       = head_q;
        o.rob_head_valid     = mem[head_q].valid ? 1 : 0;
        o.rob_head_ready     = mem[head_q].ready ? 1 : 0;
        o.rob_head_is_serial = mem[head_q].is_serial;
        o.rob_head_pc        = mem[head_q].pc;

        // 4-wide prefix popcount compaction for alloc_rob_idx
        uint8_t offset = 0;
        o.alloc_rob_idx = 0;
        for (int k = 0; k < 4; ++k) {
            uint8_t idx = static_cast<uint8_t>((tail_q + offset) & kIdxMask);
            r.alloc_slot[static_cast<size_t>(k)] = idx;
            o.alloc_rob_idx |= (static_cast<uint32_t>(idx) << (k * 6));
            if ((in.alloc_valid >> k) & 1U) offset++;
        }
        r.alloc_cnt = offset;

        // Commit indices
        for (int k = 0; k < 4; ++k) {
            r.cm_idx[static_cast<size_t>(k)] = static_cast<uint8_t>((head_q + k) & kIdxMask);
        }

        // Strict head priority when mem_valid[head_q]
        const RobEntry& h = mem[head_q];
        o.trap_flush_valid   = 0;
        o.trap_is_irq        = 0;
        o.trap_pc            = h.pc;
        o.trap_cause         = 0;
        o.trap_tval          = 0;
        o.replay_flush_valid = 0;
        o.replay_pc          = h.pc;
        o.serial_flush_valid = 0;
        o.comm_valid         = 0;
        o.comm_count         = 0;
        o.comm_fflags        = 0;

        if (h.valid) {
            const bool head_sync_exc =
                (h.ready && (h.exc_valid != 0)) ||
                ((h.is_serial != 0) && (in.head_serial_done != 0) && (in.head_serial_exc_valid != 0));
            const bool head_replay = h.ready && (h.replay != 0);

            if (in.irq_pending != 0) {
                // (1) Async IRQ
                o.trap_flush_valid = 1;
                o.trap_is_irq      = 1;
                o.trap_pc          = h.pc;
                o.trap_cause       = in.irq_cause & 0xFU;
                o.trap_tval        = 0;
            } else if (head_sync_exc) {
                // (2) Sync Exception
                o.trap_flush_valid = 1;
                o.trap_is_irq      = 0;
                o.trap_pc          = h.pc;
                if (h.exc_valid != 0) {
                    o.trap_cause = h.exc_cause & 0xFU;
                    o.trap_tval  = h.exc_tval;
                } else {
                    o.trap_cause = in.head_serial_exc_cause & 0xFU;
                    o.trap_tval  = in.head_serial_exc_tval;
                }
            } else if (head_replay) {
                // (3) Memory-Order Replay
                o.replay_flush_valid = 1;
                o.replay_pc          = h.pc;
            } else {
                // (4) Commit
                bool lane0 = (h.is_serial != 0) ? (in.head_serial_done != 0) : h.ready;
                if (lane0) {
                    o.comm_valid |= 1U;
                    if (h.is_serial != 0) {
                        o.serial_flush_valid = (in.head_serial_flush != 0) ? 1 : 0;
                    } else {
                        for (int k = 1; k < 4; ++k) {
                            const RobEntry& ek = mem[r.cm_idx[static_cast<size_t>(k)]];
                            bool prev = ((o.comm_valid >> (k - 1)) & 1U) != 0;
                            if (prev && ek.valid && ek.ready &&
                                (ek.is_serial == 0) && (ek.exc_valid == 0) && (ek.replay == 0)) {
                                o.comm_valid |= static_cast<uint8_t>(1U << k);
                            }
                        }
                    }
                }
            }
        }

        o.comm_count = popcount4(o.comm_valid);
        o.comm_rob_idx   = 0;
        o.comm_rd_we     = 0;
        o.comm_rd_is_fp  = 0;
        o.comm_rd_arch   = 0;
        o.comm_prd_new   = 0;
        o.comm_prd_old   = 0;
        o.comm_is_store  = 0;
        o.comm_is_branch = 0;
        o.comm_fflags    = 0;
        for (int k = 0; k < 4; ++k) {
            uint8_t idx = r.cm_idx[static_cast<size_t>(k)];
            const RobEntry& ek = mem[idx];
            o.comm_rob_idx   |= (static_cast<uint32_t>(idx) << (k * 6));
            o.comm_pc[k]      = ek.pc;
            o.comm_rd_we     |= static_cast<uint8_t>((ek.rd_we & 1U) << k);
            o.comm_rd_is_fp  |= static_cast<uint8_t>((ek.rd_is_fp & 1U) << k);
            o.comm_rd_arch   |= (static_cast<uint32_t>(ek.rd_arch & 0x1FU) << (k * 5));
            o.comm_prd_new   |= (static_cast<uint32_t>(ek.prd_new & 0x7FU) << (k * 7));
            o.comm_prd_old   |= (static_cast<uint32_t>(ek.prd_old & 0x7FU) << (k * 7));
            o.comm_is_store  |= static_cast<uint8_t>((ek.is_store & 1U) << k);
            o.comm_is_branch |= static_cast<uint8_t>((ek.is_branch & 1U) << k);
            if (((o.comm_valid >> k) & 1U) && (ek.rd_is_fp != 0)) {
                o.comm_fflags |= (ek.fflags & 0x1FU);
            }
        }

        r.full_flush = (o.trap_flush_valid != 0) ||
                       (o.replay_flush_valid != 0) ||
                       (o.serial_flush_valid != 0);

        // ALU Port 3 branch mispredict flush
        r.wb_br_idx  = get_bits_u32(in.wb_alu_rob_idx, 3 * 6, kIdxMask);
        r.wb_br_live = (((in.wb_alu_valid >> 3) & 1U) != 0) &&
                       mem[r.wb_br_idx].valid && !mem[r.wb_br_idx].ready;
        o.br_flush_valid   = (!r.full_flush && r.wb_br_live &&
                              (in.wb_br_mispred != 0) && (in.wb_br_exc_valid == 0)) ? 1 : 0;
        o.br_flush_rob_idx = r.wb_br_idx;
        o.br_flush_target  = in.wb_br_target;
        o.br_flush_ckpt_id = mem[r.wb_br_idx].ckpt_id & 0x3U;

        r.do_alloc = (in.alloc_valid != 0) && (o.alloc_ready != 0) &&
                     !r.full_flush && (o.br_flush_valid == 0);
        return r;
    }

    void step_posedge(const ROB_InTx& in, const RobCombResult& r) {
        if (in.reset != 0 || r.full_flush) {
            reset_state();
            return;
        }

        // Snapshot pre-posedge valid/ready for WB live checks
        std::array<bool, kRobDepth> pre_valid{};
        std::array<bool, kRobDepth> pre_ready{};
        for (int i = 0; i < kRobDepth; ++i) {
            pre_valid[static_cast<size_t>(i)] = mem[static_cast<size_t>(i)].valid;
            pre_ready[static_cast<size_t>(i)] = mem[static_cast<size_t>(i)].ready;
        }

        // 1. Writeback completions (guarded by pre_valid && !pre_ready)
        for (int p = 0; p < 5; ++p) {
            if ((in.wb_alu_valid >> p) & 1U) {
                uint8_t idx = get_bits_u32(in.wb_alu_rob_idx, p * 6, kIdxMask);
                if (pre_valid[idx] && !pre_ready[idx]) {
                    mem[idx].ready = true;
                    if (p == 3 && (in.wb_br_exc_valid != 0)) {
                        mem[idx].exc_valid = 1;
                        mem[idx].exc_cause = 0;
                        mem[idx].exc_tval  = in.wb_br_exc_tval;
                    }
                }
            }
        }
        if (in.wb_muldiv_valid != 0) {
            uint8_t idx = in.wb_muldiv_rob_idx & kIdxMask;
            if (pre_valid[idx] && !pre_ready[idx]) {
                mem[idx].ready = true;
            }
        }
        for (int p = 0; p < 2; ++p) {
            if ((in.wb_fp_valid >> p) & 1U) {
                uint8_t idx = get_bits_u16(in.wb_fp_rob_idx, p * 6, kIdxMask);
                if (pre_valid[idx] && !pre_ready[idx]) {
                    mem[idx].ready  = true;
                    mem[idx].fflags = get_bits_u16(in.wb_fp_fflags, p * 5, 0x1FU);
                }
            }
        }
        if (in.wb_lsu_valid != 0) {
            uint8_t idx = in.wb_lsu_rob_idx & kIdxMask;
            if (pre_valid[idx] && !pre_ready[idx]) {
                mem[idx].ready = true;
                if (in.wb_lsu_exc_valid != 0) {
                    mem[idx].exc_valid = 1;
                    mem[idx].exc_cause = in.wb_lsu_exc_cause & 0xFU;
                    mem[idx].exc_tval  = in.wb_lsu_exc_tval;
                }
                mem[idx].replay = in.wb_lsu_replay & 1U;
            }
        }

        // 2. Commit clears retiring lanes
        for (int k = 0; k < 4; ++k) {
            if ((r.out.comm_valid >> k) & 1U) {
                uint8_t idx = r.cm_idx[static_cast<size_t>(k)];
                mem[idx].valid = false;
                mem[idx].ready = false;
            }
        }
        uint8_t old_head  = head_q;
        uint8_t head_next = static_cast<uint8_t>((head_q + r.out.comm_count) & kIdxMask);
        head_q = head_next;

        // 3. Branch mispredict rollback OR normal allocation
        if (r.out.br_flush_valid != 0) {
            uint8_t br_age = static_cast<uint8_t>((r.wb_br_idx - old_head) & kIdxMask);
            for (int i = 0; i < kRobDepth; ++i) {
                uint8_t age = static_cast<uint8_t>((static_cast<uint8_t>(i) - old_head) & kIdxMask);
                if (age > br_age) {
                    mem[static_cast<size_t>(i)].valid = false;
                    mem[static_cast<size_t>(i)].ready = false;
                }
            }
            tail_q  = static_cast<uint8_t>((r.wb_br_idx + 1U) & kIdxMask);
            count_q = static_cast<uint8_t>(((r.wb_br_idx - head_next) & kIdxMask) + 1U);
        } else {
            if (r.do_alloc) {
                for (int k = 0; k < 4; ++k) {
                    if ((in.alloc_valid >> k) & 1U) {
                        uint8_t slot = r.alloc_slot[static_cast<size_t>(k)];
                        RobEntry& e  = mem[slot];
                        e.valid      = true;
                        e.exc_valid  = (in.alloc_exc_valid >> k) & 1U;
                        e.ready      = (e.exc_valid != 0);
                        e.pc         = in.alloc_pc[k];
                        e.rd_we      = (in.alloc_rd_we >> k) & 1U;
                        e.rd_is_fp   = (in.alloc_rd_is_fp >> k) & 1U;
                        e.rd_arch    = get_bits_u32(in.alloc_rd_arch, k * 5, 0x1FU);
                        e.prd_new    = get_bits_u32(in.alloc_prd_new, k * 7, 0x7FU);
                        e.prd_old    = get_bits_u32(in.alloc_prd_old, k * 7, 0x7FU);
                        e.is_store   = (in.alloc_is_store >> k) & 1U;
                        e.is_branch  = (in.alloc_is_branch >> k) & 1U;
                        e.ckpt_id    = get_bits_u8(in.alloc_ckpt_id, k * 2, 0x3U);
                        e.is_serial  = (in.alloc_is_serial >> k) & 1U;
                        e.exc_cause  = get_bits_u16(in.alloc_exc_cause, k * 4, 0xFU);
                        e.exc_tval   = in.alloc_exc_tval[k];
                        e.fflags     = 0;
                        e.replay     = 0;
                    }
                }
                tail_q  = static_cast<uint8_t>((tail_q + r.alloc_cnt) & kIdxMask);
                count_q = static_cast<uint8_t>(count_q + r.alloc_cnt - r.out.comm_count);
            } else {
                count_q = static_cast<uint8_t>(count_q - r.out.comm_count);
            }
        }
    }
};

// ============================================================================
// 1. GENERATOR: Directed + Corner Cases + Negative/GIGO + Seeded Random Stress
//    Uses its own internal stimulus-planning state (never shared with Checker)
// ============================================================================
class ROB_Generator {
public:
    std::queue<ROB_InTx> tx_queue;

private:
    RobGoldenState plan{};
    uint32_t       next_pc = 0x80000000U;

    uint32_t alloc_pc_val(dv::DvRng& rng) {
        if (rng.chance(15)) return rng.pick_one(dv::INT32_CORNERS) & ~3U;
        uint32_t p = next_pc;
        next_pc += 4U;
        return p;
    }

    AllocLaneCfg make_lane(dv::DvRng& rng, bool valid,
                           bool is_fp = false, bool is_branch = false,
                           bool is_store = false, bool is_serial = false,
                           bool exc_valid = false) {
        AllocLaneCfg l{};
        l.valid     = valid;
        l.pc        = alloc_pc_val(rng);
        l.rd_we     = valid && !is_store && !is_branch && rng.chance(80);
        l.rd_is_fp  = is_fp;
        l.rd_arch   = static_cast<uint8_t>(rng.range_u32(0, 31));
        l.prd_new   = static_cast<uint8_t>(rng.range_u32(0, 127));
        l.prd_old   = static_cast<uint8_t>(rng.range_u32(0, 127));
        l.is_store  = is_store;
        l.is_branch = is_branch;
        l.ckpt_id   = static_cast<uint8_t>(rng.range_u32(0, 3));
        l.is_serial = is_serial;
        l.exc_valid = exc_valid;
        l.exc_cause = static_cast<uint8_t>(rng.range_u32(0, 15));
        l.exc_tval  = rng.chance(30) ? rng.pick_one(dv::INT32_CORNERS) : rng.u32();
        return l;
    }

    RobCombResult emit(const ROB_InTx& tx) {
        tx_queue.push(tx);
        RobCombResult r = plan.eval_comb(tx);
        plan.step_posedge(tx, r);
        return r;
    }

    void emit_reset(int cycles, const std::string& desc) {
        for (int i = 0; i < cycles; ++i) {
            ROB_InTx tx{};
            tx.reset = 1;
            tx.desc  = desc;
            emit(tx);
        }
    }

    void emit_idle(int cycles, const std::string& desc = "IDLE") {
        for (int i = 0; i < cycles; ++i) {
            ROB_InTx tx{};
            tx.desc = desc;
            emit(tx);
        }
    }

    std::vector<uint8_t> list_unready_nonserial() const {
        std::vector<uint8_t> out;
        for (int off = 0; off < plan.count_q; ++off) {
            uint8_t idx = static_cast<uint8_t>((plan.head_q + off) & kIdxMask);
            if (plan.mem[idx].valid && !plan.mem[idx].ready && (plan.mem[idx].is_serial == 0)) {
                out.push_back(idx);
            }
        }
        return out;
    }

    std::vector<uint8_t> list_ready() const {
        std::vector<uint8_t> out;
        for (int off = 0; off < plan.count_q; ++off) {
            uint8_t idx = static_cast<uint8_t>((plan.head_q + off) & kIdxMask);
            if (plan.mem[idx].valid && plan.mem[idx].ready) {
                out.push_back(idx);
            }
        }
        return out;
    }

    std::vector<uint8_t> list_invalid() const {
        std::vector<uint8_t> out;
        for (int i = 0; i < kRobDepth; ++i) {
            if (!plan.mem[static_cast<size_t>(i)].valid) {
                out.push_back(static_cast<uint8_t>(i));
            }
        }
        return out;
    }

    void drain_all(int max_cycles = 40) {
        for (int c = 0; c < max_cycles && plan.count_q > 0; ++c) {
            ROB_InTx tx{};
            tx.desc = "DRAIN";
            auto unready = list_unready_nonserial();
            int p = 0;
            for (uint8_t idx : unready) {
                if (p < 5) {
                    set_wb_alu(tx, p++, idx);
                } else if (p == 5) {
                    tx.wb_muldiv_valid   = 1;
                    tx.wb_muldiv_rob_idx = idx;
                    p++;
                } else if (p < 8) {
                    set_wb_fp(tx, p - 6, idx, 0);
                    p++;
                } else if (p == 8) {
                    tx.wb_lsu_valid   = 1;
                    tx.wb_lsu_rob_idx = idx;
                    p++;
                } else {
                    break;
                }
            }
            if (plan.mem[plan.head_q].valid && (plan.mem[plan.head_q].is_serial != 0)) {
                tx.head_serial_done = 1;
            }
            emit(tx);
        }
    }

public:
    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(1200, 1800, len_override);

        // --------------------------------------------------------------------
        // T1: Reset & Empty Idle (+ IRQ while ROB is empty must be ignored)
        // --------------------------------------------------------------------
        emit_reset(3, "T1_INIT_RESET");
        {
            ROB_InTx tx{};
            tx.irq_pending = 1;
            tx.irq_cause   = 11;  // MEIP
            tx.desc        = "T1_IRQ_WHEN_EMPTY";
            emit(tx);
        }
        emit_idle(2, "T1_EMPTY_IDLE");

        // --------------------------------------------------------------------
        // T2: All 16 Allocation Masks (0x0..0xF) + Compaction + Metadata Round-Trip
        // --------------------------------------------------------------------
        for (uint8_t mask = 0; mask < 16; ++mask) {
            ROB_InTx tx{};
            tx.desc = "T2_ALLOC_MASK_" + std::to_string(mask);
            std::array<AllocLaneCfg, 4> lanes{};
            for (int k = 0; k < 4; ++k) {
                bool v = ((mask >> k) & 1U) != 0;
                lanes[static_cast<size_t>(k)] = make_lane(
                    rng, v,
                    /*is_fp=*/(k == 1),
                    /*is_branch=*/(k == 2),
                    /*is_store=*/(k == 3));
            }
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        drain_all();

        // --------------------------------------------------------------------
        // T3: Capacity Boundaries (60, 61, 62, 63, 64), Registered Backpressure,
        //     and Circular Wrap-Around Across 63 -> 0
        // --------------------------------------------------------------------
        // Advance head/tail near 62 so wrap-around occurs during fill & commit
        for (int i = 0; i < 15; ++i) {
            ROB_InTx tx{};
            tx.desc = "T3_PRE_WRAP_ADV";
            std::array<AllocLaneCfg, 4> lanes{};
            for (int k = 0; k < 4; ++k) lanes[static_cast<size_t>(k)] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
            drain_all();
        }
        // Now head_q=tail_q=60 (wraps across 63->0 immediately!)
        for (int extra = 1; extra <= 4; ++extra) {
            // Fill to exactly 60 entries (15 x 4-wide)
            for (int i = 0; i < 15; ++i) {
                ROB_InTx tx{};
                tx.desc = "T3_FILL_TO_60";
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) lanes[static_cast<size_t>(k)] = make_lane(rng, true);
                pack_alloc_lanes(tx, lanes);
                emit(tx);
            }
            // Now count_q == 60 (alloc_ready == 1): allocate `extra` entries -> 61..64
            {
                ROB_InTx tx{};
                tx.desc = "T3_PUSH_COUNT_" + std::to_string(60 + extra);
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) {
                    lanes[static_cast<size_t>(k)] = make_lane(rng, k < extra);
                }
                pack_alloc_lanes(tx, lanes);
                emit(tx);
            }
            // Attempt allocation while alloc_ready == 0 (count_q == 61..64), AND complete 4 head entries
            {
                ROB_InTx tx{};
                tx.desc       = "T3_BACKPRESSURE_REJECT_" + std::to_string(60 + extra);
                tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) lanes[static_cast<size_t>(k)] = make_lane(rng, true);
                pack_alloc_lanes(tx, lanes);
                for (int k = 0; k < 4; ++k) {
                    set_wb_alu(tx, k, static_cast<uint8_t>((plan.head_q + k) & kIdxMask));
                }
                emit(tx);
            }
            // Simultaneous commit of 4 entries while alloc_ready is STILL 0 (registered-only!)
            {
                ROB_InTx tx{};
                tx.desc       = "T3_REG_ONLY_BACKPRESSURE_WITH_COMMIT";
                tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) lanes[static_cast<size_t>(k)] = make_lane(rng, true);
                pack_alloc_lanes(tx, lanes);
                emit(tx);
            }
            drain_all(60);
        }

        // --------------------------------------------------------------------
        // T4: All 9 Writeback Ports Concurrently & Out-of-Order Completion
        // --------------------------------------------------------------------
        // Allocate 12 entries (3 cycles x 4)
        uint8_t base_idx = plan.tail_q;
        for (int b = 0; b < 3; ++b) {
            ROB_InTx tx{};
            tx.desc = "T4_ALLOC_12";
            std::array<AllocLaneCfg, 4> lanes{};
            for (int k = 0; k < 4; ++k) {
                lanes[static_cast<size_t>(k)] = make_lane(rng, true, /*is_fp=*/(b == 1 && k < 2));
            }
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        // Fire all 9 WB ports simultaneously on indices base+3..base+11 (leaving base+0..2 unready!)
        {
            ROB_InTx tx{};
            tx.desc = "T4_ALL_9_WB_CONCURRENT_OOO";
            for (int p = 0; p < 5; ++p) {
                set_wb_alu(tx, p, static_cast<uint8_t>((base_idx + 3 + p) & kIdxMask));
            }
            tx.wb_muldiv_valid   = 1;
            tx.wb_muldiv_rob_idx = static_cast<uint8_t>((base_idx + 8) & kIdxMask);
            set_wb_fp(tx, 0, static_cast<uint8_t>((base_idx + 9) & kIdxMask), 0x15U);
            set_wb_fp(tx, 1, static_cast<uint8_t>((base_idx + 10) & kIdxMask), 0x0AU);
            tx.wb_lsu_valid   = 1;
            tx.wb_lsu_rob_idx = static_cast<uint8_t>((base_idx + 11) & kIdxMask);
            emit(tx);
        }
        // Verify head stalls for 1 cycle, then complete base+0 only -> commits 1 lane
        emit_idle(1, "T4_HEAD_STALL");
        {
            ROB_InTx tx{};
            tx.desc = "T4_COMPLETE_BASE0";
            set_wb_alu(tx, 0, base_idx);
            emit(tx);
        }
        // Complete base+1 and base+2 -> base+0 commits this cycle, next cycle base+1..4 commit 4-wide!
        {
            ROB_InTx tx{};
            tx.desc = "T4_COMPLETE_BASE1_2";
            set_wb_alu(tx, 1, static_cast<uint8_t>((base_idx + 1) & kIdxMask));
            set_wb_alu(tx, 2, static_cast<uint8_t>((base_idx + 2) & kIdxMask));
            emit(tx);
        }
        drain_all();

        // --------------------------------------------------------------------
        // T5: FP comm_fflags Accumulation (FP-only gating + 4-wide OR)
        // --------------------------------------------------------------------
        uint8_t fp_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T5_ALLOC_4_FP_AND_INT_MIX";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, /*is_fp=*/true);   // NV (0x10)
            lanes[1] = make_lane(rng, true, /*is_fp=*/false);  // INT-dest completed on FP port (0x08 -> must NOT OR!)
            lanes[2] = make_lane(rng, true, /*is_fp=*/true);   // OF|NX (0x05)
            lanes[3] = make_lane(rng, true, /*is_fp=*/true);   // UF (0x02)
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        // Complete lanes 2, 3 first (stalled behind lane 0 -> fflags must not leak)
        {
            ROB_InTx tx{};
            tx.desc = "T5_WB_FP_2_3";
            set_wb_fp(tx, 0, static_cast<uint8_t>((fp_base + 2) & kIdxMask), 0x05U);
            set_wb_fp(tx, 1, static_cast<uint8_t>((fp_base + 3) & kIdxMask), 0x02U);
            emit(tx);
        }
        // Complete lanes 0, 1 (lane 1 has rd_is_fp=0 with fflags=0x08 -> excluded!)
        {
            ROB_InTx tx{};
            tx.desc = "T5_WB_FP_0_1_MIX";
            set_wb_fp(tx, 0, static_cast<uint8_t>((fp_base + 0) & kIdxMask), 0x10U);
            set_wb_fp(tx, 1, static_cast<uint8_t>((fp_base + 1) & kIdxMask), 0x08U);
            emit(tx);
        }
        emit_idle(2, "T5_COMMIT_FFLAGS");

        // --------------------------------------------------------------------
        // T6: Frontend/Decode Exception (alloc_exc_valid) Behind Normal Ops
        // --------------------------------------------------------------------
        uint8_t fe_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T6_ALLOC_WITH_FE_EXC_LANE2";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true);
            lanes[2] = make_lane(rng, true, false, false, false, false, /*exc_valid=*/true);
            lanes[2].exc_cause = 2;  // Illegal instruction
            lanes[2].exc_tval  = 0xDEADBEEFU;
            lanes[3] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        // Complete lanes 0, 1, 3 (lane 2 is already ready from alloc_exc_valid!)
        {
            ROB_InTx tx{};
            tx.desc = "T6_WB_0_1_3";
            set_wb_alu(tx, 0, static_cast<uint8_t>((fe_base + 0) & kIdxMask));
            set_wb_alu(tx, 1, static_cast<uint8_t>((fe_base + 1) & kIdxMask));
            set_wb_alu(tx, 2, static_cast<uint8_t>((fe_base + 3) & kIdxMask));
            emit(tx);
        }
        // Next cycle: lanes 0,1 commit (stopping before lane 2!); cycle after: lane 2 traps & flushes!
        emit_idle(3, "T6_COMMIT_THEN_TRAP");

        // --------------------------------------------------------------------
        // T7: ALU3 Misaligned Branch Exc, LSU Exc, LSU Replay, and LSU Exc+Replay
        // --------------------------------------------------------------------
        // 7a: ALU3 wb_br_exc_valid=1 WITH wb_br_mispred=1 (must NOT br_flush; must trap cause=0!)
        uint8_t br_exc_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T7A_ALLOC_BR_EXC";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, false, /*is_branch=*/true);
            lanes[1] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc            = "T7A_ALU3_BR_EXC_AND_MISPRED";
            set_wb_alu(tx, 3, br_exc_base);
            tx.wb_br_mispred   = 1;
            tx.wb_br_target    = 0x80000102U;
            tx.wb_br_exc_valid = 1;
            tx.wb_br_exc_tval  = 0x80000102U;
            emit(tx);
        }
        emit_idle(2, "T7A_BR_EXC_TRAP");

        // 7b: LSU Memory Fault behind 1 normal op
        uint8_t lsu_exc_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T7B_ALLOC_LSU_EXC";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true);
            lanes[2] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc             = "T7B_WB_LSU_EXC";
            set_wb_alu(tx, 0, lsu_exc_base);
            tx.wb_lsu_valid     = 1;
            tx.wb_lsu_rob_idx   = static_cast<uint8_t>((lsu_exc_base + 1) & kIdxMask);
            tx.wb_lsu_exc_valid = 1;
            tx.wb_lsu_exc_cause = 13;  // Load page fault
            tx.wb_lsu_exc_tval  = 0xCAFEBABEU;
            emit(tx);
        }
        emit_idle(3, "T7B_COMMIT0_TRAP1");

        // 7c: LSU Memory-Order Replay behind 1 normal op
        uint8_t lsu_rep_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T7C_ALLOC_LSU_REPLAY";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true);
            lanes[2] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc           = "T7C_WB_LSU_REPLAY";
            set_wb_alu(tx, 0, lsu_rep_base);
            set_wb_alu(tx, 1, static_cast<uint8_t>((lsu_rep_base + 2) & kIdxMask));
            tx.wb_lsu_valid   = 1;
            tx.wb_lsu_rob_idx = static_cast<uint8_t>((lsu_rep_base + 1) & kIdxMask);
            tx.wb_lsu_replay  = 1;
            emit(tx);
        }
        // Simultaneous alloc on the replay_flush cycle (must be suppressed!)
        emit_idle(1, "T7C_COMMIT0");
        {
            ROB_InTx tx{};
            tx.desc = "T7C_REPLAY_SUPPRESSES_ALLOC_AND_BR";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        emit_idle(1, "T7C_POST_REPLAY");

        // 7d: LSU BOTH exc_valid=1 AND replay=1 (Sync Exc must beat Replay)
        uint8_t lsu_both_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T7D_ALLOC_LSU_EXC_AND_REPLAY";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc             = "T7D_WB_LSU_BOTH";
            tx.wb_lsu_valid     = 1;
            tx.wb_lsu_rob_idx   = lsu_both_base;
            tx.wb_lsu_exc_valid = 1;
            tx.wb_lsu_exc_cause = 5;  // Load access fault
            tx.wb_lsu_exc_tval  = 0x12345678U;
            tx.wb_lsu_replay    = 1;
            emit(tx);
        }
        emit_idle(2, "T7D_EXC_BEATS_REPLAY");

        // --------------------------------------------------------------------
        // T8: Serialized Head Operations (normal, flush, exc, FE-exc precedence)
        // --------------------------------------------------------------------
        // 8a: Serial op behind 1 normal op; stall while done=0; commit alone (done=1, flush=0)
        uint8_t ser_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T8A_ALLOC_SERIAL_NORMAL";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true, false, false, false, /*is_serial=*/true);
            lanes[2] = make_lane(rng, true);
            lanes[3] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc = "T8A_WB_NONSERIAL";
            set_wb_alu(tx, 0, ser_base);
            set_wb_alu(tx, 1, static_cast<uint8_t>((ser_base + 2) & kIdxMask));
            set_wb_alu(tx, 2, static_cast<uint8_t>((ser_base + 3) & kIdxMask));
            emit(tx);
        }
        emit_idle(1, "T8A_COMMIT_LANE0_STOP_BEFORE_SERIAL");
        // Now serial is at head; drive exc_valid=1 & flush=1 while done=0 (must stall!)
        {
            ROB_InTx tx{};
            tx.desc                  = "T8A_SERIAL_STALL_DONE0";
            tx.head_serial_done      = 0;
            tx.head_serial_flush     = 1;
            tx.head_serial_exc_valid = 1;
            tx.head_serial_exc_cause = 11;
            tx.head_serial_exc_tval  = 0xAAAABBBBU;
            emit(tx);
        }
        // Complete serial without flush -> ONLY lane 0 commits, lanes 1..2 stay and retire next cycle!
        {
            ROB_InTx tx{};
            tx.desc             = "T8A_SERIAL_COMMIT_ALONE";
            tx.head_serial_done = 1;
            emit(tx);
        }
        emit_idle(2, "T8A_YOUNGER_COMMIT");

        // 8b: Serial op with head_serial_flush=1 (commits lane 0 + flushes ROB + suppresses alloc & br_flush)
        uint8_t serf_base = plan.tail_q;
        {
            ROB_InTx tx{};
            tx.desc = "T8B_ALLOC_SERIAL_FLUSH";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, false, false, false, /*is_serial=*/true);
            lanes[1] = make_lane(rng, true, false, /*is_branch=*/true);
            lanes[2] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc              = "T8B_SERIAL_FLUSH_VS_ALLOC_AND_BR";
            tx.head_serial_done  = 1;
            tx.head_serial_flush = 1;
            // Concurrent alloc (must be suppressed) + ALU3 mispredict on lane 1 (br_flush must be 0!)
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            set_wb_alu(tx, 3, static_cast<uint8_t>((serf_base + 1) & kIdxMask));
            tx.wb_br_mispred = 1;
            tx.wb_br_target  = 0x80004444U;
            emit(tx);
        }
        emit_idle(1, "T8B_POST_SERIAL_FLUSH");

        // 8c: Serial op with head_serial_done=1 & head_serial_exc_valid=1 (even with head_serial_flush=1)
        {
            ROB_InTx tx{};
            tx.desc = "T8C_ALLOC_SERIAL_EXC";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, false, false, false, /*is_serial=*/true);
            lanes[1] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc                  = "T8C_SERIAL_EXC_BEATS_FLUSH";
            tx.head_serial_done      = 1;
            tx.head_serial_flush     = 1;
            tx.head_serial_exc_valid = 1;
            tx.head_serial_exc_cause = 8;  // ECALL from U-mode
            tx.head_serial_exc_tval  = 0x00000073U;
            emit(tx);
        }
        emit_idle(1, "T8C_POST_SERIAL_EXC");

        // 8d: Serial op with BOTH alloc_exc_valid=1 AND head_serial_exc_valid=1 (stored mem_exc wins!)
        {
            ROB_InTx tx{};
            tx.desc = "T8D_ALLOC_SERIAL_WITH_FE_EXC";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, false, false, false, /*is_serial=*/true, /*exc_valid=*/true);
            lanes[0].exc_cause = 12;  // Instruction page fault
            lanes[0].exc_tval  = 0xF00DF00DU;
            pack_alloc_lanes(tx, lanes);
            emit(tx);
        }
        {
            ROB_InTx tx{};
            tx.desc                  = "T8D_STORED_EXC_BEATS_SERIAL_EXC";
            tx.head_serial_done      = 1;
            tx.head_serial_exc_valid = 1;
            tx.head_serial_exc_cause = 2;
            tx.head_serial_exc_tval  = 0x11111111U;
            emit(tx);
        }
        emit_idle(1, "T8D_POST_FE_EXC");

        // --------------------------------------------------------------------
        // T9: Async IRQ Priority Over Unready, Sync Exc, Replay, Serial & BR Flush
        // --------------------------------------------------------------------
        // 9a: IRQ over unready entry + simultaneous ALU3 br_mispred + alloc
        {
            uint8_t base = plan.tail_q;
            ROB_InTx tx{};
            tx.desc = "T9A_ALLOC_FOR_IRQ_UNREADY";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true, false, /*is_branch=*/true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);

            ROB_InTx tx2{};
            tx2.desc          = "T9A_IRQ_BEATS_UNREADY_AND_BR";
            tx2.irq_pending   = 1;
            tx2.irq_cause     = 7;  // MTIP
            set_wb_alu(tx2, 3, static_cast<uint8_t>((base + 1) & kIdxMask));
            tx2.wb_br_mispred = 1;
            tx2.wb_br_target  = 0x80008888U;
            std::array<AllocLaneCfg, 4> l2{};
            l2[0] = make_lane(rng, true);
            pack_alloc_lanes(tx2, l2);
            emit(tx2);
            emit_idle(1, "T9A_POST_IRQ");
        }
        // 9b: IRQ over Sync Exception (alloc_exc_valid=1)
        {
            ROB_InTx tx{};
            tx.desc = "T9B_ALLOC_EXC_FOR_IRQ";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, false, false, false, false, /*exc_valid=*/true);
            lanes[0].exc_cause = 3;
            lanes[0].exc_tval  = 0xBAD00001U;
            pack_alloc_lanes(tx, lanes);
            emit(tx);

            ROB_InTx tx2{};
            tx2.desc        = "T9B_IRQ_BEATS_SYNC_EXC";
            tx2.irq_pending = 1;
            tx2.irq_cause   = 11;  // MEIP
            emit(tx2);
            emit_idle(1, "T9B_POST_IRQ");
        }
        // 9c: IRQ over Replay
        {
            uint8_t base = plan.tail_q;
            ROB_InTx tx{};
            tx.desc = "T9C_ALLOC_REPLAY_FOR_IRQ";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);

            ROB_InTx wb{};
            wb.desc           = "T9C_WB_REPLAY";
            wb.wb_lsu_valid   = 1;
            wb.wb_lsu_rob_idx = base;
            wb.wb_lsu_replay  = 1;
            emit(wb);

            ROB_InTx tx2{};
            tx2.desc        = "T9C_IRQ_BEATS_REPLAY";
            tx2.irq_pending = 1;
            tx2.irq_cause   = 3;  // MSIP
            emit(tx2);
            emit_idle(1, "T9C_POST_IRQ");
        }

        // --------------------------------------------------------------------
        // T10: 1-Cycle Branch Mispredict Tail Rollback Corner Cases
        // --------------------------------------------------------------------
        // 10a: Branch at head_q (count rolls back to 1)
        {
            uint8_t base = plan.tail_q;
            ROB_InTx tx{};
            tx.desc = "T10A_ALLOC_BR_AT_HEAD";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true, false, /*is_branch=*/true);
            lanes[0].ckpt_id = 3;
            lanes[1] = make_lane(rng, true);
            lanes[2] = make_lane(rng, true);
            lanes[3] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);

            ROB_InTx tx2{};
            tx2.desc          = "T10A_BR_FLUSH_AT_HEAD";
            set_wb_alu(tx2, 3, base);
            tx2.wb_br_mispred = 1;
            tx2.wb_br_target  = 0x8000A000U;
            // Concurrent younger WB (must be squashed!) + alloc (must be suppressed!)
            set_wb_alu(tx2, 0, static_cast<uint8_t>((base + 2) & kIdxMask));
            std::array<AllocLaneCfg, 4> l2{};
            l2[0] = make_lane(rng, true);
            pack_alloc_lanes(tx2, l2);
            emit(tx2);
            // Next cycle: branch itself commits (count 1 -> 0)!
            emit_idle(2, "T10A_BR_COMMITS");
        }
        // 10b: Simultaneous older commits (2 lanes) + older WB retained + younger WB squashed + wrap-around!
        // Advance pointers to 62
        for (int i = 0; i < 15; ++i) {
            ROB_InTx tx{};
            tx.desc = "T10B_ADV";
            std::array<AllocLaneCfg, 4> lanes{};
            for (int k = 0; k < 4; ++k) lanes[static_cast<size_t>(k)] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
            drain_all();
        }
        {
            ROB_InTx tx{};
            tx.desc = "T10B_ADV_2";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
            drain_all();
        }
        // Now head_q=tail_q=62; allocate 8 entries spanning 62,63,0,1,2,3,4,5
        {
            uint8_t base = plan.tail_q;  // 62
            for (int b = 0; b < 2; ++b) {
                ROB_InTx tx{};
                tx.desc = "T10B_ALLOC_WRAP_8";
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) {
                    lanes[static_cast<size_t>(k)] = make_lane(
                        rng, true, /*is_fp=*/(b == 0 && k == 3), /*is_branch=*/(b == 1 && k == 0));
                    if (b == 1 && k == 0) lanes[static_cast<size_t>(k)].ckpt_id = 2;
                }
                pack_alloc_lanes(tx, lanes);
                emit(tx);
            }
            // Complete base+0 (62) and base+1 (63) so they commit on the next cycle
            {
                ROB_InTx tx{};
                tx.desc = "T10B_WB_62_63";
                set_wb_alu(tx, 0, static_cast<uint8_t>((base + 0) & kIdxMask));
                set_wb_alu(tx, 1, static_cast<uint8_t>((base + 1) & kIdxMask));
                emit(tx);
            }
            // Same cycle: 62 & 63 commit (head_next=0), base+3 (1, FP) completes (RETAINED!),
            // base+4 (2, branch) mispredicts, base+6 (4) completes (SQUASHED!)
            {
                ROB_InTx tx{};
                tx.desc          = "T10B_BR_WRAP_WITH_COMMIT_AND_WB";
                set_wb_fp(tx, 0, static_cast<uint8_t>((base + 3) & kIdxMask), 0x09U);
                set_wb_alu(tx, 3, static_cast<uint8_t>((base + 4) & kIdxMask));
                tx.wb_br_mispred = 1;
                tx.wb_br_target  = 0x8000B004U;
                set_wb_alu(tx, 0, static_cast<uint8_t>((base + 6) & kIdxMask));
                emit(tx);
            }
            // Complete base+2 (0) -> then 0, 1 (with fflags=0x09), 2 all commit cleanly!
            {
                ROB_InTx tx{};
                tx.desc = "T10B_WB_0_AFTER_ROLLBACK";
                set_wb_alu(tx, 0, static_cast<uint8_t>((base + 2) & kIdxMask));
                emit(tx);
            }
            drain_all();
        }
        // 10c: Branch mispredict when ROB is FULL (count_q == 64), at youngest slot (age 63 -> count stays 64!)
        {
            uint8_t start_tail = plan.tail_q;
            for (int i = 0; i < 16; ++i) {
                ROB_InTx tx{};
                tx.desc = "T10C_FILL_FULL_64";
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) {
                    lanes[static_cast<size_t>(k)] = make_lane(rng, true, false, /*is_branch=*/(i == 15 && k == 3));
                }
                pack_alloc_lanes(tx, lanes);
                emit(tx);
            }
            // Branch at youngest slot (start_tail + 63) & 63 -> count stays 64!
            {
                ROB_InTx tx{};
                tx.desc          = "T10C_BR_FLUSH_FULL64_YOUNGEST";
                set_wb_alu(tx, 3, static_cast<uint8_t>((start_tail + 63) & kIdxMask));
                tx.wb_br_mispred = 1;
                tx.wb_br_target  = 0x8000C000U;
                emit(tx);
            }
            // Now branch at age 31 -> count rolls back from 64 to 32!
            {
                ROB_InTx tx{};
                tx.desc          = "T10C_BR_FLUSH_FULL64_MID";
                set_wb_alu(tx, 3, static_cast<uint8_t>((start_tail + 31) & kIdxMask));
                tx.wb_br_mispred = 1;
                tx.wb_br_target  = 0x8000C080U;
                emit(tx);
            }
            drain_all(64);
        }
        // 10d: 4-wide commit + simultaneous br_flush on head_q+4 (head_next == wb_br_idx -> count_q=1)
        //      and all 4 ckpt_id values (0..3) + sparse alloc wrap-around across 63->0
        {
            for (uint8_t ckpt = 0; ckpt < 4; ++ckpt) {
                uint8_t base = plan.tail_q;
                for (int b = 0; b < 2; ++b) {
                    ROB_InTx tx{};
                    tx.desc = "T10D_ALLOC_CKPT_" + std::to_string(ckpt);
                    std::array<AllocLaneCfg, 4> lanes{};
                    for (int k = 0; k < 4; ++k) {
                        lanes[static_cast<size_t>(k)] = make_lane(rng, true, false, (b == 1 && k == 0));
                        if (b == 1 && k == 0) lanes[static_cast<size_t>(k)].ckpt_id = ckpt;
                    }
                    pack_alloc_lanes(tx, lanes);
                    emit(tx);
                }
                // Complete oldest 4 entries (base+0..3)
                {
                    ROB_InTx wb{};
                    wb.desc = "T10D_WB_OLDEST_4";
                    for (int k = 0; k < 4; ++k) {
                        set_wb_alu(wb, k, static_cast<uint8_t>((base + k) & kIdxMask));
                    }
                    emit(wb);
                }
                // Same cycle: 4-wide commit (comm_count=4) + ALU3 mispredict on base+4 (head_next==wb_br_idx -> count=1!)
                // + younger WB on ALU4 targeting base+6 (squashed!)
                {
                    ROB_InTx br{};
                    br.desc          = "T10D_COMMIT4_AND_BR_FLUSH_TO_1";
                    set_wb_alu(br, 3, static_cast<uint8_t>((base + 4) & kIdxMask));
                    br.wb_br_mispred = 1;
                    br.wb_br_target  = 0x8000D000U + (ckpt * 16U);
                    set_wb_alu(br, 4, static_cast<uint8_t>((base + 6) & kIdxMask));
                    emit(br);
                }
                emit_idle(2, "T10D_BR_RETIRES");
            }
        }
        // 10e: Sparse alloc wrap-around across 63->0 (tail_q == 62, mask == 0b1011)
        {
            while (plan.tail_q != 62) {
                ROB_InTx tx{};
                tx.desc = "T10E_ALIGN_TAIL_62";
                std::array<AllocLaneCfg, 4> lanes{};
                lanes[0] = make_lane(rng, true);
                pack_alloc_lanes(tx, lanes);
                emit(tx);
                drain_all();
            }
            ROB_InTx tx{};
            tx.desc = "T10E_SPARSE_WRAP_1011";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);
            lanes[1] = make_lane(rng, true);
            lanes[2] = make_lane(rng, false);
            lanes[3] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);
            drain_all();
        }

        // --------------------------------------------------------------------
        // T11: Negative / GIGO Robustness (Stale WB, Duplicate WB, Mid-Flight Reset)
        // --------------------------------------------------------------------
        {
            uint8_t base = plan.tail_q;
            ROB_InTx tx{};
            tx.desc = "T11_ALLOC_FOR_DUP_STALE_WB";
            std::array<AllocLaneCfg, 4> lanes{};
            lanes[0] = make_lane(rng, true);                       // Keep unready so lanes 1..3 stay in ROB
            lanes[1] = make_lane(rng, true, /*is_fp=*/true);       // Will complete on FP0
            lanes[2] = make_lane(rng, true, false, /*is_br=*/true);// Will complete on ALU3 (no mispred)
            lanes[3] = make_lane(rng, true);                       // Will complete on LSU (clean)
            pack_alloc_lanes(tx, lanes);
            emit(tx);

            // First (valid) completions of lanes 1, 2, 3
            {
                ROB_InTx wb1{};
                wb1.desc = "T11_FIRST_VALID_WB";
                set_wb_fp(wb1, 0, static_cast<uint8_t>((base + 1) & kIdxMask), 0x11U);
                set_wb_alu(wb1, 3, static_cast<uint8_t>((base + 2) & kIdxMask));
                wb1.wb_lsu_valid   = 1;
                wb1.wb_lsu_rob_idx = static_cast<uint8_t>((base + 3) & kIdxMask);
                emit(wb1);
            }
            // Duplicate WB on ALREADY-READY lanes 1, 2, 3 + Stale WB on INVALID slot base+10!
            {
                ROB_InTx dup{};
                dup.desc             = "T11_DUP_AND_STALE_WB_GUARD";
                dup.neg_policy       = dv::NegPolicy::DOC_ERROR;
                // Duplicate FP with different fflags (must NOT overwrite 0x11!)
                set_wb_fp(dup, 1, static_cast<uint8_t>((base + 1) & kIdxMask), 0x0EU);
                // Duplicate ALU3 with mispred=1 (must NOT fire br_flush_valid!)
                set_wb_alu(dup, 3, static_cast<uint8_t>((base + 2) & kIdxMask));
                dup.wb_br_mispred    = 1;
                dup.wb_br_target     = 0xDEADC0DEU;
                // Duplicate LSU with exc=1 & replay=1 (must NOT overwrite!)
                dup.wb_lsu_valid     = 1;
                dup.wb_lsu_rob_idx   = static_cast<uint8_t>((base + 3) & kIdxMask);
                dup.wb_lsu_exc_valid = 1;
                dup.wb_lsu_exc_cause = 7;
                dup.wb_lsu_exc_tval  = 0xBAD0BEEFU;
                dup.wb_lsu_replay    = 1;
                // Stale ALU0 & MULDIV on invalid slots
                set_wb_alu(dup, 0, static_cast<uint8_t>((base + 10) & kIdxMask));
                dup.wb_muldiv_valid   = 1;
                dup.wb_muldiv_rob_idx = static_cast<uint8_t>((base + 11) & kIdxMask);
                emit(dup);
            }
            // Stale ALU3 mispredict on invalid slot (must NOT fire br_flush_valid!)
            {
                ROB_InTx stale_br{};
                stale_br.desc          = "T11_STALE_ALU3_MISPRED";
                stale_br.neg_policy    = dv::NegPolicy::DOC_ERROR;
                set_wb_alu(stale_br, 3, static_cast<uint8_t>((base + 12) & kIdxMask));
                stale_br.wb_br_mispred = 1;
                stale_br.wb_br_target  = 0xBAD00004U;
                emit(stale_br);
            }
            // Complete lane 0 -> lanes 0..3 all commit cleanly with fflags=0x11 and zero traps/replays!
            {
                ROB_InTx fin{};
                fin.desc = "T11_COMPLETE_LANE0";
                set_wb_alu(fin, 0, base);
                emit(fin);
            }
            drain_all();
        }

        // Mid-flight synchronous reset with populated ROB + active inputs
        {
            ROB_InTx tx{};
            tx.desc = "T11_PRE_MID_RESET_FILL";
            std::array<AllocLaneCfg, 4> lanes{};
            for (int k = 0; k < 4; ++k) lanes[static_cast<size_t>(k)] = make_lane(rng, true);
            pack_alloc_lanes(tx, lanes);
            emit(tx);

            ROB_InTx rst{};
            rst.reset       = 1;
            rst.alloc_valid = 0xFU;
            rst.irq_pending = 1;
            rst.desc        = "T11_MID_FLIGHT_RESET";
            emit(rst);
            emit_idle(2, "T11_POST_MID_RESET");
        }

        // --------------------------------------------------------------------
        // T12: Seeded Constrained-Random & Adversarial Stress Phase
        // --------------------------------------------------------------------
        enum class RandAction { NORMAL_CYCLE, BACKPRESSURE_BURST, SERIAL_EVENT, IRQ_INJECT, IDLE_BUBBLE, MID_RESET };
        dv::WeightedPicker<RandAction> picker;
        picker.add(RandAction::NORMAL_CYCLE,       78)
              .add(RandAction::BACKPRESSURE_BURST,  8)
              .add(RandAction::SERIAL_EVENT,        7)
              .add(RandAction::IRQ_INJECT,          3)
              .add(RandAction::IDLE_BUBBLE,         3)
              .add(RandAction::MID_RESET,           1);

        for (uint64_t step = 0; step < rand_len; ++step) {
            RandAction act = picker.pick(rng);
            if (act == RandAction::IDLE_BUBBLE) {
                emit_idle(1, "RAND_IDLE");
                continue;
            }
            if (act == RandAction::MID_RESET) {
                emit_reset(1, "RAND_MID_RESET");
                continue;
            }

            ROB_InTx tx{};
            tx.desc = "RAND_" + std::to_string(step);

            // 1. Allocation generation
            bool want_alloc = (act == RandAction::BACKPRESSURE_BURST) ? true : rng.chance(72);
            if (want_alloc) {
                uint8_t mask = (act == RandAction::BACKPRESSURE_BURST)
                                   ? static_cast<uint8_t>(rng.range_u32(1, 15))
                                   : static_cast<uint8_t>(rng.range_u32(1, 15));
                std::array<AllocLaneCfg, 4> lanes{};
                for (int k = 0; k < 4; ++k) {
                    bool v = ((mask >> k) & 1U) != 0;
                    if (!v) continue;
                    bool is_serial = (act == RandAction::SERIAL_EVENT && k == 0) || rng.chance(6);
                    bool is_fp     = !is_serial && rng.chance(25);
                    bool is_branch = !is_serial && !is_fp && rng.chance(22);
                    bool is_store  = !is_serial && !is_fp && !is_branch && rng.chance(18);
                    bool exc_v     = rng.chance(3);
                    lanes[static_cast<size_t>(k)] = make_lane(
                        rng, true, is_fp, is_branch, is_store, is_serial, exc_v);
                }
                pack_alloc_lanes(tx, lanes);
                if (plan.count_q > kAllocTh) {
                    tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                }
            }

            // 2. Writeback completions across 9 ports (distinct valid unready indices + occasional stale/dup)
            auto unready = list_unready_nonserial();
            auto ready   = list_ready();
            auto invalid = list_invalid();

            // Shuffle unready deterministically using rng
            for (size_t i = unready.size(); i > 1; --i) {
                size_t j = static_cast<size_t>(rng.range_u32(0, static_cast<uint32_t>(i - 1)));
                std::swap(unready[i - 1], unready[j]);
            }
            size_t u_pos = 0;
            auto pick_wb_target = [&](bool allow_gigo, uint8_t& out_idx) -> bool {
                if (allow_gigo && rng.chance(8)) {
                    if (!ready.empty() && rng.chance(50)) {
                        out_idx = rng.pick_one(ready);
                        return true;
                    }
                    if (!invalid.empty()) {
                        out_idx = rng.pick_one(invalid);
                        return true;
                    }
                }
                if (u_pos < unready.size()) {
                    out_idx = unready[u_pos++];
                    return true;
                }
                return false;
            };

            // ALU0..ALU4
            for (int p = 0; p < 5; ++p) {
                if (rng.chance(48)) {
                    uint8_t idx = 0;
                    if (pick_wb_target(true, idx)) {
                        set_wb_alu(tx, p, idx);
                        if (p == 3) {
                            if (rng.chance(18)) {
                                tx.wb_br_mispred = 1;
                                tx.wb_br_target  = alloc_pc_val(rng);
                            }
                            if (rng.chance(5)) {
                                tx.wb_br_exc_valid = 1;
                                tx.wb_br_exc_tval  = (rng.u32() & ~3U) | 2U;
                            }
                        }
                    }
                }
            }
            // RV32M
            if (rng.chance(30)) {
                uint8_t idx = 0;
                if (pick_wb_target(true, idx)) {
                    tx.wb_muldiv_valid   = 1;
                    tx.wb_muldiv_rob_idx = idx;
                }
            }
            // FP0..FP1
            for (int p = 0; p < 2; ++p) {
                if (rng.chance(38)) {
                    uint8_t idx = 0;
                    if (pick_wb_target(true, idx)) {
                        uint8_t ff = static_cast<uint8_t>(rng.range_u32(0, 31));
                        set_wb_fp(tx, p, idx, ff);
                    }
                }
            }
            // LSU
            if (rng.chance(40)) {
                uint8_t idx = 0;
                if (pick_wb_target(true, idx)) {
                    tx.wb_lsu_valid   = 1;
                    tx.wb_lsu_rob_idx = idx;
                    if (rng.chance(7)) {
                        tx.wb_lsu_exc_valid = 1;
                        tx.wb_lsu_exc_cause = static_cast<uint8_t>(rng.range_u32(0, 15));
                        tx.wb_lsu_exc_tval  = rng.u32();
                    }
                    if (rng.chance(8)) {
                        tx.wb_lsu_replay = 1;
                    }
                }
            }

            // 3. Head serialized controls
            if (plan.mem[plan.head_q].valid && (plan.mem[plan.head_q].is_serial != 0)) {
                if (rng.chance(65)) {
                    tx.head_serial_done = 1;
                    if (rng.chance(35)) tx.head_serial_flush = 1;
                    if (rng.chance(20)) {
                        tx.head_serial_exc_valid = 1;
                        tx.head_serial_exc_cause = static_cast<uint8_t>(rng.range_u32(0, 15));
                        tx.head_serial_exc_tval  = rng.u32();
                    }
                } else {
                    // Drive flush/exc while done=0 to verify gating
                    tx.head_serial_flush     = rng.chance(50) ? 1 : 0;
                    tx.head_serial_exc_valid = rng.chance(50) ? 1 : 0;
                }
            }

            // 4. Async IRQ
            if (act == RandAction::IRQ_INJECT) {
                tx.irq_pending = 1;
                static constexpr std::array<uint8_t, 6> kIrqCauses = {1, 3, 5, 7, 9, 11};
                tx.irq_cause = rng.pick_one(kIrqCauses);
            }

            emit(tx);
        }

        // Final drain so every surviving entry commits cleanly
        drain_all(64);
        emit_idle(2, "FINAL_IDLE");
    }

    bool has_next() const { return !tx_queue.empty(); }
    ROB_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Drives DUT input ports and assigns seq_id
// ============================================================================
class ROB_Driver {
public:
    uint64_t next_seq_id = 1;

    void drive(VROB_dv* dut, ROB_InTx& tx) {
        if (tx.reset == 0) {
            tx.seq_id = next_seq_id++;
        } else {
            tx.seq_id = 0;
        }
        dut->reset                 = tx.reset & 1U;
        dut->alloc_valid           = tx.alloc_valid & 0xFU;
        for (int k = 0; k < 4; ++k) {
            dut->alloc_pc[k]       = tx.alloc_pc[k];
            dut->alloc_exc_tval[k] = tx.alloc_exc_tval[k];
        }
        dut->alloc_rd_we           = tx.alloc_rd_we & 0xFU;
        dut->alloc_rd_is_fp        = tx.alloc_rd_is_fp & 0xFU;
        dut->alloc_rd_arch         = tx.alloc_rd_arch & 0xFFFFFU;
        dut->alloc_prd_new         = tx.alloc_prd_new & 0xFFFFFFFU;
        dut->alloc_prd_old         = tx.alloc_prd_old & 0xFFFFFFFU;
        dut->alloc_is_store        = tx.alloc_is_store & 0xFU;
        dut->alloc_is_branch       = tx.alloc_is_branch & 0xFU;
        dut->alloc_ckpt_id         = tx.alloc_ckpt_id;
        dut->alloc_is_serial       = tx.alloc_is_serial & 0xFU;
        dut->alloc_exc_valid       = tx.alloc_exc_valid & 0xFU;
        dut->alloc_exc_cause       = tx.alloc_exc_cause;
        dut->wb_alu_valid          = tx.wb_alu_valid & 0x1FU;
        dut->wb_alu_rob_idx        = tx.wb_alu_rob_idx & 0x3FFFFFFFU;
        dut->wb_br_mispred         = tx.wb_br_mispred & 1U;
        dut->wb_br_target          = tx.wb_br_target;
        dut->wb_br_exc_valid       = tx.wb_br_exc_valid & 1U;
        dut->wb_br_exc_tval        = tx.wb_br_exc_tval;
        dut->wb_muldiv_valid       = tx.wb_muldiv_valid & 1U;
        dut->wb_muldiv_rob_idx     = tx.wb_muldiv_rob_idx & kIdxMask;
        dut->wb_fp_valid           = tx.wb_fp_valid & 0x3U;
        dut->wb_fp_rob_idx         = tx.wb_fp_rob_idx & 0xFFFU;
        dut->wb_fp_fflags          = tx.wb_fp_fflags & 0x3FFU;
        dut->wb_lsu_valid          = tx.wb_lsu_valid & 1U;
        dut->wb_lsu_rob_idx        = tx.wb_lsu_rob_idx & kIdxMask;
        dut->wb_lsu_exc_valid      = tx.wb_lsu_exc_valid & 1U;
        dut->wb_lsu_exc_cause      = tx.wb_lsu_exc_cause & 0xFU;
        dut->wb_lsu_exc_tval       = tx.wb_lsu_exc_tval;
        dut->wb_lsu_replay         = tx.wb_lsu_replay & 1U;
        dut->head_serial_done      = tx.head_serial_done & 1U;
        dut->head_serial_flush     = tx.head_serial_flush & 1U;
        dut->head_serial_exc_valid = tx.head_serial_exc_valid & 1U;
        dut->head_serial_exc_cause = tx.head_serial_exc_cause & 0xFU;
        dut->head_serial_exc_tval  = tx.head_serial_exc_tval;
        dut->irq_pending           = tx.irq_pending & 1U;
        dut->irq_cause             = tx.irq_cause & 0xFU;
    }
};

// ============================================================================
// 3. PASSIVE PIN-LEVEL MONITORS (Strictly const VROB_dv* ONLY)
// ============================================================================
class ROB_InMonitor {
public:
    const VROB_dv* dut;
    uint64_t       mon_seq_id = 0;

    explicit ROB_InMonitor(const VROB_dv* d) : dut(d) {}

    ROB_InTx sample(uint64_t cycle_num) {
        ROB_InTx tx{};
        tx.start_cycle           = cycle_num;
        tx.reset                 = dut->reset & 1U;
        tx.alloc_valid           = dut->alloc_valid & 0xFU;
        for (int k = 0; k < 4; ++k) {
            tx.alloc_pc[k]       = dut->alloc_pc[k];
            tx.alloc_exc_tval[k] = dut->alloc_exc_tval[k];
        }
        tx.alloc_rd_we           = dut->alloc_rd_we & 0xFU;
        tx.alloc_rd_is_fp        = dut->alloc_rd_is_fp & 0xFU;
        tx.alloc_rd_arch         = dut->alloc_rd_arch & 0xFFFFFU;
        tx.alloc_prd_new         = dut->alloc_prd_new & 0xFFFFFFFU;
        tx.alloc_prd_old         = dut->alloc_prd_old & 0xFFFFFFFU;
        tx.alloc_is_store        = dut->alloc_is_store & 0xFU;
        tx.alloc_is_branch       = dut->alloc_is_branch & 0xFU;
        tx.alloc_ckpt_id         = dut->alloc_ckpt_id;
        tx.alloc_is_serial       = dut->alloc_is_serial & 0xFU;
        tx.alloc_exc_valid       = dut->alloc_exc_valid & 0xFU;
        tx.alloc_exc_cause       = dut->alloc_exc_cause;
        tx.wb_alu_valid          = dut->wb_alu_valid & 0x1FU;
        tx.wb_alu_rob_idx        = dut->wb_alu_rob_idx & 0x3FFFFFFFU;
        tx.wb_br_mispred         = dut->wb_br_mispred & 1U;
        tx.wb_br_target          = dut->wb_br_target;
        tx.wb_br_exc_valid       = dut->wb_br_exc_valid & 1U;
        tx.wb_br_exc_tval        = dut->wb_br_exc_tval;
        tx.wb_muldiv_valid       = dut->wb_muldiv_valid & 1U;
        tx.wb_muldiv_rob_idx     = dut->wb_muldiv_rob_idx & kIdxMask;
        tx.wb_fp_valid           = dut->wb_fp_valid & 0x3U;
        tx.wb_fp_rob_idx         = dut->wb_fp_rob_idx & 0xFFFU;
        tx.wb_fp_fflags          = dut->wb_fp_fflags & 0x3FFU;
        tx.wb_lsu_valid          = dut->wb_lsu_valid & 1U;
        tx.wb_lsu_rob_idx        = dut->wb_lsu_rob_idx & kIdxMask;
        tx.wb_lsu_exc_valid      = dut->wb_lsu_exc_valid & 1U;
        tx.wb_lsu_exc_cause      = dut->wb_lsu_exc_cause & 0xFU;
        tx.wb_lsu_exc_tval       = dut->wb_lsu_exc_tval;
        tx.wb_lsu_replay         = dut->wb_lsu_replay & 1U;
        tx.head_serial_done      = dut->head_serial_done & 1U;
        tx.head_serial_flush     = dut->head_serial_flush & 1U;
        tx.head_serial_exc_valid = dut->head_serial_exc_valid & 1U;
        tx.head_serial_exc_cause = dut->head_serial_exc_cause & 0xFU;
        tx.head_serial_exc_tval  = dut->head_serial_exc_tval;
        tx.irq_pending           = dut->irq_pending & 1U;
        tx.irq_cause             = dut->irq_cause & 0xFU;

        if (tx.reset == 0) {
            tx.seq_id = ++mon_seq_id;
        } else {
            tx.seq_id = 0;
        }
        return tx;
    }
};

class ROB_OutMonitor {
public:
    const VROB_dv* dut;

    explicit ROB_OutMonitor(const VROB_dv* d) : dut(d) {}

    ROB_OutTx sample(uint64_t cycle_num, uint64_t seq_id) const {
        ROB_OutTx out{};
        out.seq_id             = seq_id;
        out.complete_cycle     = cycle_num;
        out.latency_cycles     = (seq_id > 0) ? 1 : 0;
        out.alloc_ready        = dut->alloc_ready & 1U;
        out.alloc_rob_idx      = dut->alloc_rob_idx & 0xFFFFFFU;
        out.comm_valid         = dut->comm_valid & 0xFU;
        out.comm_count         = dut->comm_count & 0x7U;
        out.comm_rob_idx       = dut->comm_rob_idx & 0xFFFFFFU;
        for (int k = 0; k < 4; ++k) {
            out.comm_pc[k]     = dut->comm_pc[k];
        }
        out.comm_rd_we         = dut->comm_rd_we & 0xFU;
        out.comm_rd_is_fp      = dut->comm_rd_is_fp & 0xFU;
        out.comm_rd_arch       = dut->comm_rd_arch & 0xFFFFFU;
        out.comm_prd_new       = dut->comm_prd_new & 0xFFFFFFFU;
        out.comm_prd_old       = dut->comm_prd_old & 0xFFFFFFFU;
        out.comm_is_store      = dut->comm_is_store & 0xFU;
        out.comm_is_branch     = dut->comm_is_branch & 0xFU;
        out.comm_fflags        = dut->comm_fflags & 0x1FU;
        out.rob_head_idx       = dut->rob_head_idx & kIdxMask;
        out.rob_head_valid     = dut->rob_head_valid & 1U;
        out.rob_head_ready     = dut->rob_head_ready & 1U;
        out.rob_head_is_serial = dut->rob_head_is_serial & 1U;
        out.rob_head_pc        = dut->rob_head_pc;
        out.trap_flush_valid   = dut->trap_flush_valid & 1U;
        out.trap_is_irq        = dut->trap_is_irq & 1U;
        out.trap_pc            = dut->trap_pc;
        out.trap_cause         = dut->trap_cause & 0xFU;
        out.trap_tval          = dut->trap_tval;
        out.replay_flush_valid = dut->replay_flush_valid & 1U;
        out.replay_pc          = dut->replay_pc;
        out.serial_flush_valid = dut->serial_flush_valid & 1U;
        out.br_flush_valid     = dut->br_flush_valid & 1U;
        out.br_flush_rob_idx   = dut->br_flush_rob_idx & kIdxMask;
        out.br_flush_target    = dut->br_flush_target;
        out.br_flush_ckpt_id   = dut->br_flush_ckpt_id & 0x3U;
        out.rob_count          = dut->rob_count & 0x7FU;
        out.rob_empty          = dut->rob_empty & 1U;
        out.rob_full           = dut->rob_full & 1U;
        return out;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD: Independent Golden Reference Model & Coverage
// ============================================================================
class ROB_Checker {
public:
    RobGoldenState       golden{};
    dv::CoverageCollector cov{};
    std::map<uint64_t, ROB_InTx> pending_in;

    bool has_been_reset = false;
    int  reset_streak   = 0;
    int  total_checked  = 0;
    int  pass_count     = 0;
    int  fail_count     = 0;
    int  fail_prints    = 0;

    ROB_Checker() {
        // Pre-register black-box functional coverage bins
        for (int m = 1; m <= 15; ++m) cov.define("alloc_mask/" + std::to_string(m), 1);
        cov.define("alloc/backpressure_61_63", 1);
        cov.define("alloc/full_64", 1);
        cov.define("alloc/wrap_around", 1);
        cov.define("alloc/suppressed_by_full_flush", 1);
        cov.define("alloc/suppressed_by_br_flush", 1);
        for (int p = 0; p < 5; ++p) cov.define("wb/alu_" + std::to_string(p), 1);
        cov.define("wb/muldiv", 1);
        cov.define("wb/fp_0", 1);
        cov.define("wb/fp_1", 1);
        cov.define("wb/lsu", 1);
        cov.define("wb/all_9_concurrent", 1);
        cov.define("wb/stale_ignored", 1);
        cov.define("wb/duplicate_ignored", 1);
        for (int c = 0; c <= 4; ++c) cov.define("commit/count_" + std::to_string(c), 1);
        cov.define("commit/wrap_around", 1);
        cov.define("commit/fflags_nonzero_or", 1);
        cov.define("commit/fflags_int_excluded", 1);
        cov.define("serial/stall_done0", 1);
        cov.define("serial/commit_alone", 1);
        cov.define("serial/commit_with_flush", 1);
        cov.define("serial/head_exc", 1);
        cov.define("trap/irq_at_head", 1);
        cov.define("trap/irq_ignored_empty", 1);
        cov.define("trap/fe_alloc_exc", 1);
        cov.define("trap/br_misaligned_exc", 1);
        cov.define("trap/lsu_exc", 1);
        cov.define("trap/irq_beats_sync_exc", 1);
        cov.define("trap/exc_beats_replay", 1);
        cov.define("replay/lsu_replay_flush", 1);
        cov.define("br_flush/normal", 1);
        cov.define("br_flush/at_head", 1);
        cov.define("br_flush/at_full_64", 1);
        cov.define("br_flush/with_concurrent_commit", 1);
        cov.define("br_flush/suppressed_by_full_flush", 1);
        cov.define("br_flush/suppressed_by_br_exc", 1);
        cov.define("reset/mid_flight", 1);
    }

    void write_input(const ROB_InTx& in_tx) {
        if (in_tx.reset == 0) {
            pending_in[in_tx.seq_id] = in_tx;
        }
    }

    std::string check_and_step(const ROB_InTx& in_tx, const ROB_OutTx& got, uint64_t cycle_num) {
        if (in_tx.reset != 0) {
            if (has_been_reset && golden.count_q > 0) {
                cov.hit("reset/mid_flight");
            }
            // If reset has already been held >= 1 posedge, verify empty reset state
            std::string verdict = "RESET";
            if (reset_streak >= 1) {
                std::ostringstream err;
                if (got.rob_count != 0)      err << "rob_count=" << int(got.rob_count) << "!=0 ";
                if (got.rob_empty != 1)      err << "rob_empty=" << int(got.rob_empty) << "!=1 ";
                if (got.rob_full != 0)       err << "rob_full=" << int(got.rob_full) << "!=0 ";
                if (got.alloc_ready != 1)    err << "alloc_ready=" << int(got.alloc_ready) << "!=1 ";
                if (got.rob_head_idx != 0)   err << "rob_head_idx=" << int(got.rob_head_idx) << "!=0 ";
                if (got.rob_head_valid != 0) err << "rob_head_valid=" << int(got.rob_head_valid) << "!=0 ";
                if (got.rob_head_ready != 0) err << "rob_head_ready=" << int(got.rob_head_ready) << "!=0 ";
                if (!err.str().empty()) {
                    fail_count++;
                    verdict = "FAIL [RESET: " + err.str() + "]";
                    if (fail_prints++ < 25) {
                        std::cerr << "[FAIL] Cycle " << cycle_num << " RESET state mismatch: " << err.str() << "\n";
                    }
                }
            }
            golden.reset_state();
            pending_in.clear();
            has_been_reset = true;
            reset_streak++;
            return verdict;
        }

        reset_streak = 0;
        auto it = pending_in.find(got.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Cycle " << cycle_num
                      << ": Unrecorded seq_id=" << got.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const ROB_InTx in = it->second;
        pending_in.erase(it);

        RobCombResult exp_r = golden.eval_comb(in);
        const ROB_OutTx& exp = exp_r.out;

        total_checked++;
        std::ostringstream diff;

        auto chk_u32 = [&](const char* name, uint32_t e, uint32_t g) {
            if (e != g) {
                diff << name << "(exp=" << dv::fmt_hex32(e) << " got=" << dv::fmt_hex32(g) << ") ";
            }
        };
        auto chk_u8 = [&](const char* name, uint8_t e, uint8_t g) {
            if (e != g) {
                diff << name << "(exp=" << int(e) << " got=" << int(g) << ") ";
            }
        };

        // 1. Occupancy, backpressure & head status
        chk_u8("rob_count",      exp.rob_count,      got.rob_count);
        chk_u8("rob_empty",      exp.rob_empty,      got.rob_empty);
        chk_u8("rob_full",       exp.rob_full,       got.rob_full);
        chk_u8("alloc_ready",    exp.alloc_ready,    got.alloc_ready);
        chk_u8("rob_head_idx",   exp.rob_head_idx,   got.rob_head_idx);
        chk_u8("rob_head_valid", exp.rob_head_valid, got.rob_head_valid);
        chk_u8("rob_head_ready", exp.rob_head_ready, got.rob_head_ready);
        if (exp.rob_head_valid != 0) {
            chk_u8 ("rob_head_is_serial", exp.rob_head_is_serial, got.rob_head_is_serial);
            chk_u32("rob_head_pc",        exp.rob_head_pc,        got.rob_head_pc);
        }

        // 2. Allocation ROB indices for every requested lane
        for (int k = 0; k < 4; ++k) {
            if ((in.alloc_valid >> k) & 1U) {
                uint8_t e_idx = get_bits_u32(exp.alloc_rob_idx, k * 6, kIdxMask);
                uint8_t g_idx = get_bits_u32(got.alloc_rob_idx, k * 6, kIdxMask);
                if (e_idx != g_idx) {
                    diff << "alloc_rob_idx[" << k << "](exp=" << int(e_idx)
                         << " got=" << int(g_idx) << ") ";
                }
            }
        }

        // 3. Commit outputs
        chk_u8("comm_valid",  exp.comm_valid,  got.comm_valid);
        chk_u8("comm_count",  exp.comm_count,  got.comm_count);
        chk_u8("comm_fflags", exp.comm_fflags, got.comm_fflags);
        for (int k = 0; k < 4; ++k) {
            if ((exp.comm_valid >> k) & 1U) {
                uint8_t e_ridx = get_bits_u32(exp.comm_rob_idx, k * 6, kIdxMask);
                uint8_t g_ridx = get_bits_u32(got.comm_rob_idx, k * 6, kIdxMask);
                if (e_ridx != g_ridx) diff << "comm_rob_idx[" << k << "](exp=" << int(e_ridx) << " got=" << int(g_ridx) << ") ";
                if (exp.comm_pc[k] != got.comm_pc[k]) {
                    diff << "comm_pc[" << k << "](exp=" << dv::fmt_hex32(exp.comm_pc[k])
                         << " got=" << dv::fmt_hex32(got.comm_pc[k]) << ") ";
                }
                uint8_t e_we = (exp.comm_rd_we >> k) & 1U,     g_we = (got.comm_rd_we >> k) & 1U;
                uint8_t e_fp = (exp.comm_rd_is_fp >> k) & 1U,  g_fp = (got.comm_rd_is_fp >> k) & 1U;
                uint8_t e_st = (exp.comm_is_store >> k) & 1U,  g_st = (got.comm_is_store >> k) & 1U;
                uint8_t e_br = (exp.comm_is_branch >> k) & 1U, g_br = (got.comm_is_branch >> k) & 1U;
                uint8_t e_ar = get_bits_u32(exp.comm_rd_arch, k * 5, 0x1FU);
                uint8_t g_ar = get_bits_u32(got.comm_rd_arch, k * 5, 0x1FU);
                uint8_t e_pn = get_bits_u32(exp.comm_prd_new, k * 7, 0x7FU);
                uint8_t g_pn = get_bits_u32(got.comm_prd_new, k * 7, 0x7FU);
                uint8_t e_po = get_bits_u32(exp.comm_prd_old, k * 7, 0x7FU);
                uint8_t g_po = get_bits_u32(got.comm_prd_old, k * 7, 0x7FU);
                if (e_we != g_we) diff << "comm_rd_we[" << k << "](exp=" << int(e_we) << " got=" << int(g_we) << ") ";
                if (e_fp != g_fp) diff << "comm_rd_is_fp[" << k << "](exp=" << int(e_fp) << " got=" << int(g_fp) << ") ";
                if (e_ar != g_ar) diff << "comm_rd_arch[" << k << "](exp=" << int(e_ar) << " got=" << int(g_ar) << ") ";
                if (e_pn != g_pn) diff << "comm_prd_new[" << k << "](exp=" << int(e_pn) << " got=" << int(g_pn) << ") ";
                if (e_po != g_po) diff << "comm_prd_old[" << k << "](exp=" << int(e_po) << " got=" << int(g_po) << ") ";
                if (e_st != g_st) diff << "comm_is_store[" << k << "](exp=" << int(e_st) << " got=" << int(g_st) << ") ";
                if (e_br != g_br) diff << "comm_is_branch[" << k << "](exp=" << int(e_br) << " got=" << int(g_br) << ") ";
            }
        }

        // 4. Trap / Replay / Serial Flush / Branch Flush outputs
        chk_u8("trap_flush_valid", exp.trap_flush_valid, got.trap_flush_valid);
        if (exp.trap_flush_valid != 0) {
            chk_u8 ("trap_is_irq", exp.trap_is_irq, got.trap_is_irq);
            chk_u32("trap_pc",     exp.trap_pc,     got.trap_pc);
            chk_u8 ("trap_cause",  exp.trap_cause,  got.trap_cause);
            chk_u32("trap_tval",   exp.trap_tval,   got.trap_tval);
        }
        chk_u8("replay_flush_valid", exp.replay_flush_valid, got.replay_flush_valid);
        if (exp.replay_flush_valid != 0) {
            chk_u32("replay_pc", exp.replay_pc, got.replay_pc);
        }
        chk_u8("serial_flush_valid", exp.serial_flush_valid, got.serial_flush_valid);
        chk_u8("br_flush_valid",     exp.br_flush_valid,     got.br_flush_valid);
        if (exp.br_flush_valid != 0) {
            chk_u8 ("br_flush_rob_idx", exp.br_flush_rob_idx, got.br_flush_rob_idx);
            chk_u32("br_flush_target",  exp.br_flush_target,  got.br_flush_target);
            chk_u8 ("br_flush_ckpt_id", exp.br_flush_ckpt_id, got.br_flush_ckpt_id);
        }

        // Record black-box coverage from observed transaction
        record_coverage(in, exp_r);

        // Advance golden sequential state for posedge clk
        golden.step_posedge(in, exp_r);

        if (diff.str().empty()) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        if (fail_prints++ < 25) {
            std::cerr << "[FAIL] Cycle " << cycle_num << " SEQ#" << got.seq_id
                      << " | " << diff.str() << "\n";
        }
        return "FAIL [" + diff.str() + "]";
    }

private:
    void record_coverage(const ROB_InTx& in, const RobCombResult& r) {
        const ROB_OutTx& o = r.out;
        if (in.alloc_valid != 0) {
            cov.hit("alloc_mask/" + std::to_string(in.alloc_valid));
            if (r.do_alloc && (golden.tail_q + r.alloc_cnt > kRobDepth)) cov.hit("alloc/wrap_around");
            if (r.full_flush && o.alloc_ready) cov.hit("alloc/suppressed_by_full_flush");
            if (o.br_flush_valid && o.alloc_ready) cov.hit("alloc/suppressed_by_br_flush");
        }
        if (golden.count_q >= 61 && golden.count_q <= 63) cov.hit("alloc/backpressure_61_63");
        if (golden.count_q == kRobDepth) cov.hit("alloc/full_64");

        int live_wb_ports = 0;
        for (int p = 0; p < 5; ++p) {
            if ((in.wb_alu_valid >> p) & 1U) {
                uint8_t idx = get_bits_u32(in.wb_alu_rob_idx, p * 6, kIdxMask);
                if (!golden.mem[idx].valid) cov.hit("wb/stale_ignored");
                else if (golden.mem[idx].ready) cov.hit("wb/duplicate_ignored");
                else { cov.hit("wb/alu_" + std::to_string(p)); live_wb_ports++; }
            }
        }
        if (in.wb_muldiv_valid) {
            uint8_t idx = in.wb_muldiv_rob_idx & kIdxMask;
            if (!golden.mem[idx].valid) cov.hit("wb/stale_ignored");
            else if (golden.mem[idx].ready) cov.hit("wb/duplicate_ignored");
            else { cov.hit("wb/muldiv"); live_wb_ports++; }
        }
        for (int p = 0; p < 2; ++p) {
            if ((in.wb_fp_valid >> p) & 1U) {
                uint8_t idx = get_bits_u16(in.wb_fp_rob_idx, p * 6, kIdxMask);
                if (!golden.mem[idx].valid) cov.hit("wb/stale_ignored");
                else if (golden.mem[idx].ready) cov.hit("wb/duplicate_ignored");
                else { cov.hit("wb/fp_" + std::to_string(p)); live_wb_ports++; }
            }
        }
        if (in.wb_lsu_valid) {
            uint8_t idx = in.wb_lsu_rob_idx & kIdxMask;
            if (!golden.mem[idx].valid) cov.hit("wb/stale_ignored");
            else if (golden.mem[idx].ready) cov.hit("wb/duplicate_ignored");
            else { cov.hit("wb/lsu"); live_wb_ports++; }
        }
        if (live_wb_ports == 9) cov.hit("wb/all_9_concurrent");

        cov.hit("commit/count_" + std::to_string(o.comm_count));
        if (o.comm_count > 1 && (golden.head_q + o.comm_count > kRobDepth)) cov.hit("commit/wrap_around");
        if (o.comm_fflags != 0) cov.hit("commit/fflags_nonzero_or");
        for (int k = 0; k < 4; ++k) {
            if (((o.comm_valid >> k) & 1U) &&
                (golden.mem[r.cm_idx[static_cast<size_t>(k)]].rd_is_fp == 0) &&
                (golden.mem[r.cm_idx[static_cast<size_t>(k)]].fflags != 0)) {
                cov.hit("commit/fflags_int_excluded");
            }
        }

        const RobEntry& h = golden.mem[golden.head_q];
        if (in.irq_pending && !h.valid) cov.hit("trap/irq_ignored_empty");
        if (h.valid) {
            if (h.is_serial && !in.head_serial_done && !in.irq_pending) cov.hit("serial/stall_done0");
            if (h.is_serial && o.comm_valid == 1 && !o.serial_flush_valid) cov.hit("serial/commit_alone");
            if (o.serial_flush_valid) cov.hit("serial/commit_with_flush");
            if (o.trap_flush_valid && o.trap_is_irq) {
                cov.hit("trap/irq_at_head");
                if (h.ready && h.exc_valid) cov.hit("trap/irq_beats_sync_exc");
            }
            if (o.trap_flush_valid && !o.trap_is_irq) {
                if (h.exc_valid) {
                    if (h.replay) cov.hit("trap/exc_beats_replay");
                    if (h.exc_cause == 0) cov.hit("trap/br_misaligned_exc");
                    else if (h.exc_cause == 13 || h.exc_cause == 5) cov.hit("trap/lsu_exc");
                    else cov.hit("trap/fe_alloc_exc");
                } else if (h.is_serial && in.head_serial_done && in.head_serial_exc_valid) {
                    cov.hit("serial/head_exc");
                }
            }
            if (o.replay_flush_valid) cov.hit("replay/lsu_replay_flush");
        }

        if (r.wb_br_live && in.wb_br_mispred && in.wb_br_exc_valid) {
            cov.hit("br_flush/suppressed_by_br_exc");
        }
        if (r.wb_br_live && in.wb_br_mispred && !in.wb_br_exc_valid && r.full_flush) {
            cov.hit("br_flush/suppressed_by_full_flush");
        }
        if (o.br_flush_valid) {
            cov.hit("br_flush/normal");
            if (r.wb_br_idx == golden.head_q) cov.hit("br_flush/at_head");
            if (golden.count_q == kRobDepth) cov.hit("br_flush/at_full_64");
            if (o.comm_count > 0) cov.hit("br_flush/with_concurrent_commit");
        }
    }
};

// Format concise aligned trace columns (strictly from passive monitor outputs)
static std::string fmt_trace_cols(const ROB_InTx& in, const ROB_OutTx& out) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(out.seq_id, in.reset != 0) << "|"
        << " " << std::setw(2) << int(out.rob_head_idx)
        << "/" << std::setw(2) << int(out.rob_count) << " |"
        << " " << std::hex << std::uppercase << int(in.alloc_valid & 0xFU)
        << "/" << int(out.alloc_ready & 1U) << std::dec << " |"
        << " " << std::hex << std::uppercase << std::setw(2) << std::setfill('0')
        << int(in.wb_alu_valid & 0x1FU) << ","
        << int(in.wb_muldiv_valid & 1U) << ","
        << int(in.wb_fp_valid & 0x3U) << ","
        << int(in.wb_lsu_valid & 1U) << std::dec << std::setfill(' ') << " |"
        << " " << std::hex << std::uppercase << int(out.comm_valid & 0xFU)
        << "(" << int(out.comm_count & 7U) << ") "
        << std::setw(2) << std::setfill('0') << int(out.comm_fflags & 0x1FU)
        << std::dec << std::setfill(' ') << " |"
        << " " << (out.trap_flush_valid ? (out.trap_is_irq ? "IRQ" : "EXC") :
                   out.replay_flush_valid ? "REP" :
                   out.serial_flush_valid ? "SER" :
                   out.br_flush_valid ? "BR " : " - ") << " |";
    return oss.str();
}

static std::string fmt_monitor_event(const ROB_InTx& in, const ROB_OutTx& out, const std::string& verdict) {
    std::ostringstream ev;
    bool first = true;
    auto add = [&](const std::string& s) {
        if (!first) ev << " ";
        ev << s;
        first = false;
    };
    if (in.alloc_valid != 0) add(out.alloc_ready ? "ALLOC" : "ALLOC-STALL");
    if (in.wb_alu_valid || in.wb_muldiv_valid || in.wb_fp_valid || in.wb_lsu_valid) add("WB");
    if (out.comm_count > 0) add("COMMIT(" + std::to_string(out.comm_count) + ")");
    if (out.trap_flush_valid) add(out.trap_is_irq ? "TRAP-IRQ" : "TRAP-EXC");
    if (out.replay_flush_valid) add("REPLAY-FLUSH");
    if (out.serial_flush_valid) add("SERIAL-FLUSH");
    if (out.br_flush_valid) add("BR-FLUSH");
    if (first) add("ACTIVE");
    ev << " -> " << verdict;
    return ev.str();
}

}  // namespace

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../ROB.trace");
    dv::SimContext<VROB_dv> sim(opt.vcd_trace, "ROB_waveform.vcd");

    ROB_Generator  gen;
    gen.generate(opt.seed, opt.len);
    ROB_Driver     drv;
    ROB_InMonitor  in_mon(sim.dut.get());
    ROB_OutMonitor out_mon(sim.dut.get());
    ROB_Checker    chk;
    dv::CycleTraceLogger log;

    const std::string hdr =
        "   Cycle    |  SeqID   | Hd/Ct | A/R | WB:A,M,FL| Cm(n) ff| Fls | Event & Verdict";
    const std::string sep =
        "------------+----------+-------+-----+----------+---------+-----+------------------------------";
    if (!log.open(opt.trace_file_path, "ROB", opt.seed, hdr, sep, 108, 10)) {
        std::cerr << "[ERROR] Could not open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    sim.dut->clk = 0;

    while (gen.has_next()) {
        ROB_InTx drv_tx = gen.next();
        drv.drive(sim.dut.get(), drv_tx);

        // Settle combinational logic with clk=0 before rising edge
        sim.dut->clk = 0;
        sim.eval();

        // Passive monitors observe ONLY const VROB_dv* pins
        ROB_InTx  mon_in  = in_mon.sample(sim.cycle);
        chk.write_input(mon_in);
        ROB_OutTx mon_out = out_mon.sample(sim.cycle, mon_in.seq_id);
        std::string verdict = chk.check_and_step(mon_in, mon_out, sim.cycle);

        const bool is_reset = (mon_in.reset != 0);
        const bool is_fail  = dv::CycleTraceLogger::is_fail_verdict(verdict) && !is_reset;
        const bool is_quiet = !is_reset && !is_fail &&
                              !mon_in.has_input_event() && !mon_out.has_output_event();
        std::string cols = fmt_trace_cols(mon_in, mon_out);
        if (is_reset) {
            log.log_row(sim.cycle, !is_fail, "RESET", cols, verdict);
        } else if (is_quiet) {
            log.log_row(sim.cycle, true, "IDLE:" + std::to_string(mon_out.rob_head_idx) + ":" + std::to_string(mon_out.rob_count),
                        cols, "IDLE -> PASS");
        } else {
            log.log_row(sim.cycle, false, "", cols, fmt_monitor_event(mon_in, mon_out, verdict));
        }

        // Clock rising edge (clk=0 -> dump -> clk=1 -> eval -> dump -> cycle++)
        sim.tick();
    }

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "Cov=" + std::to_string(chk.cov.covered_bins()) + "/" +
                       std::to_string(chk.cov.total_bins()));

    chk.cov.write_json(opt.cov_out_path, "ROB", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "ROB", opt.seed, sim.cycle, chk.total_checked,
        chk.pass_count, chk.fail_count,
        "verif/Commit/ROB/ROB.trace",
        {{"Coverage Bins", std::to_string(chk.cov.covered_bins()) + " / " +
                           std::to_string(chk.cov.total_bins())}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
