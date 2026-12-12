// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: PRF_FP (Execute)
// Location: verif/Execute/PRF_FP/PRF_FP_tb.cpp
// Generated strictly from RTL Documentation (docs/rtl_docs_db/Execute/PRF_FP.json)
//
// Architecture:
//   1. PRF_FP_Generator  : Directed suites + corner tables + negative tests +
//                          seeded weighted constrained-random traffic (DvRng)
//   2. PRF_FP_Driver     : Pops stimulus, assigns seq_id, packs DUT pins
//   3. PRF_FP_InMonitor  : Strictly passive (`const VPRF_FP_dv*` only)
//   4. PRF_FP_OutMonitor : Strictly passive (`const VPRF_FP_dv*` only)
//   5. PRF_FP_Checker    : Independent 64x64 golden RF + same-cycle bypass +
//                          highest-port-index collision model + CoverageCollector
// ============================================================================
// Documented C++ Port Map:
//   dut->clk    [INPUT ] CData (uint8_t, 1-bit)       - System clock
//   dut->reset  [INPUT ] CData (uint8_t, 1-bit)       - Synchronous active-high reset (clears p0..p63 to 0)
//   dut->raddr  [INPUT ] QData (uint64_t, 36-bit)     - 6 x 6-bit physical FP register read addresses
//   dut->rdata  [OUTPUT] VlWide<12> (384-bit, 12xu32) - 6 x 64-bit read data (with same-cycle WB bypass)
//   dut->we     [INPUT ] CData (uint8_t, 3-bit)       - 3 x 1-bit write enables
//   dut->waddr  [INPUT ] IData (uint32_t, 18-bit)     - 3 x 6-bit physical FP register write addresses
//   dut->wdata  [INPUT ] VlWide<6> (192-bit, 6xu32)   - 3 x 64-bit write data
// ============================================================================

#include "VPRF_FP_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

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

constexpr int      kEntries       = 64;
constexpr int      kNumReadPorts  = 6;
constexpr int      kNumWritePorts = 3;
constexpr int      kTagBits       = 6;
constexpr uint64_t kTagMask       = (1ULL << kTagBits) - 1ULL;

// ----------------------------------------------------------------------------
// Port Packing / Unpacking Helpers
// ----------------------------------------------------------------------------
uint64_t pack_raddr(const std::array<uint8_t, kNumReadPorts>& raddr) {
    uint64_t packed = 0;
    for (int r = 0; r < kNumReadPorts; ++r) {
        packed |= (static_cast<uint64_t>(raddr[r]) & kTagMask) << (r * kTagBits);
    }
    return packed;
}

std::array<uint8_t, kNumReadPorts> unpack_raddr(uint64_t packed) {
    std::array<uint8_t, kNumReadPorts> raddr{};
    for (int r = 0; r < kNumReadPorts; ++r) {
        raddr[r] = static_cast<uint8_t>((packed >> (r * kTagBits)) & kTagMask);
    }
    return raddr;
}

uint32_t pack_waddr(const std::array<uint8_t, kNumWritePorts>& waddr) {
    uint32_t packed = 0;
    for (int w = 0; w < kNumWritePorts; ++w) {
        packed |= (static_cast<uint32_t>(waddr[w]) & static_cast<uint32_t>(kTagMask)) << (w * kTagBits);
    }
    return packed;
}

std::array<uint8_t, kNumWritePorts> unpack_waddr(uint32_t packed) {
    std::array<uint8_t, kNumWritePorts> waddr{};
    for (int w = 0; w < kNumWritePorts; ++w) {
        waddr[w] = static_cast<uint8_t>((packed >> (w * kTagBits)) & static_cast<uint32_t>(kTagMask));
    }
    return waddr;
}

void pack_wdata(const std::array<uint64_t, kNumWritePorts>& wdata, VlWide<6>& out) {
    for (int w = 0; w < kNumWritePorts; ++w) {
        out[2 * w]     = static_cast<uint32_t>(wdata[w] & 0xFFFFFFFFULL);
        out[2 * w + 1] = static_cast<uint32_t>(wdata[w] >> 32);
    }
}

std::array<uint64_t, kNumWritePorts> unpack_wdata(const VlWide<6>& in) {
    std::array<uint64_t, kNumWritePorts> wdata{};
    for (int w = 0; w < kNumWritePorts; ++w) {
        wdata[w] = (static_cast<uint64_t>(in[2 * w + 1]) << 32) | static_cast<uint64_t>(in[2 * w]);
    }
    return wdata;
}

std::array<uint64_t, kNumReadPorts> unpack_rdata(const VlWide<12>& in) {
    std::array<uint64_t, kNumReadPorts> rdata{};
    for (int r = 0; r < kNumReadPorts; ++r) {
        rdata[r] = (static_cast<uint64_t>(in[2 * r + 1]) << 32) | static_cast<uint64_t>(in[2 * r]);
    }
    return rdata;
}

// ----------------------------------------------------------------------------
// Trace Column Formatting Helpers (Strictly Width-Matched)
// ----------------------------------------------------------------------------
std::string fmt_seq11(uint64_t seq_id, bool is_reset) {
    if (is_reset) return "   RESET   ";
    if (seq_id == 0) return "   IDLE    ";
    std::ostringstream oss;
    oss << " SEQ#" << std::setw(5) << std::setfill('0') << seq_id << " ";
    return oss.str();
}

std::string fmt_bin3(uint8_t v) {
    std::string s = " ";
    for (int b = 2; b >= 0; --b) s.push_back(((v >> b) & 1U) ? '1' : '0');
    s.push_back(' ');
    return s;
}

std::string fmt_waddr_col(uint8_t we, const std::array<uint8_t, kNumWritePorts>& waddr) {
    std::ostringstream oss;
    oss << " ";
    for (int w = kNumWritePorts - 1; w >= 0; --w) {
        if ((we >> w) & 1U) {
            oss << std::setw(2) << std::setfill('0') << static_cast<int>(waddr[w]);
        } else {
            oss << "--";
        }
        if (w > 0) oss << ",";
    }
    oss << " ";
    return oss.str();
}

std::string fmt_raddr_col(const std::array<uint8_t, kNumReadPorts>& raddr, bool is_reset) {
    if (is_reset) return " --,--,--,--,--,-- ";
    std::ostringstream oss;
    oss << " ";
    for (int r = kNumReadPorts - 1; r >= 0; --r) {
        oss << std::setw(2) << std::setfill('0') << static_cast<int>(raddr[r]);
        if (r > 0) oss << ",";
    }
    oss << " ";
    return oss.str();
}

std::string fmt_byp_col(uint8_t byp_mask, bool is_reset) {
    if (is_reset) return " ------ ";
    std::string s = " ";
    for (int r = kNumReadPorts - 1; r >= 0; --r) {
        s.push_back(((byp_mask >> r) & 1U) ? '1' : '0');
    }
    s.push_back(' ');
    return s;
}

}  // namespace

// ============================================================================
// Transaction Structs
// ============================================================================
struct PRF_FP_InTx {
    uint64_t                            seq_id      = 0;
    uint64_t                            start_cycle = 0;
    dv::NegPolicy                       neg_policy  = dv::NegPolicy::NORMAL;
    std::string                         desc;
    bool                                reset       = false;
    uint8_t                             we          = 0;
    std::array<uint8_t, kNumWritePorts> waddr{};
    std::array<uint64_t, kNumWritePorts> wdata{};
    std::array<uint8_t, kNumReadPorts>  raddr{};
};

struct PRF_FP_OutTx {
    uint64_t                            seq_id         = 0;
    uint64_t                            complete_cycle = 0;
    uint64_t                            latency_cycles = 1;
    std::array<uint64_t, kNumReadPorts> rdata{};
};

// ============================================================================
// 1. GENERATOR: Directed Suites + Corners + Negative + Weighted Random
// ============================================================================
class PRF_FP_Generator {
public:
    std::queue<PRF_FP_InTx> tx_queue;

    static PRF_FP_InTx make_reset_tx(uint8_t we = 0,
                                     std::array<uint8_t, kNumWritePorts> waddr = {0, 0, 0},
                                     std::array<uint64_t, kNumWritePorts> wdata = {0, 0, 0},
                                     const std::string& desc = "SYNC_RESET") {
        PRF_FP_InTx tx{};
        tx.reset = true;
        tx.we    = we & 0x7U;
        tx.waddr = waddr;
        tx.wdata = wdata;
        tx.raddr = {0, 1, 2, 3, 4, 5};
        tx.desc  = desc;
        return tx;
    }

    static PRF_FP_InTx make_read_block_tx(uint8_t base_reg, const std::string& desc) {
        PRF_FP_InTx tx{};
        tx.reset = false;
        tx.we    = 0;
        for (int r = 0; r < kNumReadPorts; ++r) {
            tx.raddr[r] = static_cast<uint8_t>((base_reg + r) % kEntries);
        }
        tx.desc = desc;
        return tx;
    }

    void push_read_all_64(const std::string& tag) {
        for (int base = 0; base < kEntries; base += kNumReadPorts) {
            tx_queue.push(make_read_block_tx(static_cast<uint8_t>(base), tag));
        }
    }

    static uint64_t pick_fp_payload(dv::DvRng& rng) {
        int kind = rng.range_int(0, 3);
        if (kind == 0) {
            return rng.pick_one(dv::FP64_CORNERS);
        } else if (kind == 1) {
            return dv::nan_box_f32(rng.pick_one(dv::FP32_CORNERS));
        } else if (kind == 2) {
            // Walking-bit / alternating patterns
            uint32_t bit = rng.range_u32(0, 63);
            return rng.chance(50) ? (1ULL << bit) : ~(1ULL << bit);
        }
        return rng.u64();
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(450, 750, len_override);

        // --------------------------------------------------------------------
        // Phase 1: Initial Synchronous Reset (3 cycles) + Verify All 64 Regs = 0
        // --------------------------------------------------------------------
        for (int i = 0; i < 3; ++i) {
            tx_queue.push(make_reset_tx(0, {0, 0, 0}, {0, 0, 0}, "INIT_RESET"));
        }
        push_read_all_64("POST_INIT_RESET_CHK");

        // --------------------------------------------------------------------
        // Phase 2: Writable p0 Verification via All 3 Write Ports (f0 != x0)
        // --------------------------------------------------------------------
        const std::array<uint64_t, 3> p0_vals = {
            0x3FF0000000000000ULL,  // +1.0 (FP64)
            0xFFFFFFFFBF800000ULL,  // NaN-boxed -1.0 (FP32)
            0xFFF8000000000001ULL   // Negative payload qNaN (FP64)
        };
        for (int w = 0; w < kNumWritePorts; ++w) {
            PRF_FP_InTx wr{};
            wr.we       = static_cast<uint8_t>(1U << w);
            wr.waddr[w] = 0;
            wr.wdata[w] = p0_vals[w];
            wr.raddr    = {0, 0, 0, 0, 0, 0};  // Broadcast bypass check on p0
            wr.desc     = "P0_WR_BYP_W" + std::to_string(w);
            tx_queue.push(wr);

            PRF_FP_InTx rd{};
            rd.we    = 0;
            rd.raddr = {0, 0, 1, 2, 62, 63};
            rd.desc  = "P0_PERSIST_W" + std::to_string(w);
            tx_queue.push(rd);
        }

        // --------------------------------------------------------------------
        // Phase 3: Full 64-Entry Write & Readback (Walking-1 + Unique 64-bit IDs)
        // --------------------------------------------------------------------
        for (int base = 0; base < kEntries; base += kNumWritePorts) {
            PRF_FP_InTx wr{};
            wr.we = 0;
            for (int w = 0; w < kNumWritePorts; ++w) {
                int idx = base + w;
                if (idx < kEntries) {
                    wr.we |= static_cast<uint8_t>(1U << w);
                    wr.waddr[w] = static_cast<uint8_t>(idx);
                    wr.wdata[w] = (1ULL << idx);  // Exact walking-1 across all 64 bits
                }
            }
            // Read previously written regs + current bypass regs
            for (int r = 0; r < kNumReadPorts; ++r) {
                wr.raddr[r] = static_cast<uint8_t>((base + r) % kEntries);
            }
            wr.desc = "WALK1_FILL_3W";
            tx_queue.push(wr);
        }
        push_read_all_64("WALK1_VERIFY_6R");

        // Walking-0 + FP64_CORNERS / NaN-boxed FP32 sweep across all 64 entries
        for (int base = 0; base < kEntries; base += kNumWritePorts) {
            PRF_FP_InTx wr{};
            wr.we = 0;
            for (int w = 0; w < kNumWritePorts; ++w) {
                int idx = base + w;
                if (idx < kEntries) {
                    wr.we |= static_cast<uint8_t>(1U << w);
                    wr.waddr[w] = static_cast<uint8_t>(idx);
                    if (idx < static_cast<int>(dv::FP64_CORNERS.size())) {
                        wr.wdata[w] = dv::FP64_CORNERS[static_cast<size_t>(idx)];
                    } else if (idx < static_cast<int>(dv::FP64_CORNERS.size() + dv::FP32_CORNERS.size())) {
                        size_t f32_idx = static_cast<size_t>(idx) - dv::FP64_CORNERS.size();
                        wr.wdata[w] = dv::nan_box_f32(dv::FP32_CORNERS[f32_idx]);
                    } else {
                        wr.wdata[w] = ~(1ULL << idx);
                    }
                }
            }
            for (int r = 0; r < kNumReadPorts; ++r) {
                wr.raddr[r] = static_cast<uint8_t>((kEntries - 1 - (base + r) % kEntries));
            }
            wr.desc = "CORNER_FILL_3W";
            tx_queue.push(wr);
        }
        push_read_all_64("CORNER_VERIFY_6R");

        // --------------------------------------------------------------------
        // Phase 4: Exhaustive 6R x 3W Same-Cycle Bypass Matrix (18 pairs)
        // --------------------------------------------------------------------
        for (int w = 0; w < kNumWritePorts; ++w) {
            for (int r = 0; r < kNumReadPorts; ++r) {
                uint8_t target = static_cast<uint8_t>((w * 17 + r * 7) % kEntries);
                uint64_t new_val = 0xA5A5000000000000ULL ^ (static_cast<uint64_t>(w) << 40) ^
                                   (static_cast<uint64_t>(r) << 32) ^ (0x12345678ULL + static_cast<uint64_t>(target));
                PRF_FP_InTx byp{};
                byp.we       = static_cast<uint8_t>(1U << w);
                byp.waddr[w] = target;
                byp.wdata[w] = new_val;
                // Set disabled write ports to different addresses with poison data
                for (int ow = 0; ow < kNumWritePorts; ++ow) {
                    if (ow != w) {
                        byp.waddr[ow] = target;  // Same address, but we[ow]=0 -> MUST NOT bypass/write!
                        byp.wdata[ow] = 0xDEADBEEFCAFEBABEULL ^ static_cast<uint64_t>(ow);
                    }
                }
                for (int orp = 0; orp < kNumReadPorts; ++orp) {
                    byp.raddr[orp] = (orp == r) ? target : static_cast<uint8_t>((target + orp + 1) % kEntries);
                }
                byp.desc = "BYP_R" + std::to_string(r) + "_W" + std::to_string(w);
                tx_queue.push(byp);

                // Next cycle readback (we=0) to confirm synchronous commit
                PRF_FP_InTx chk{};
                chk.we = 0;
                for (int orp = 0; orp < kNumReadPorts; ++orp) {
                    chk.raddr[orp] = static_cast<uint8_t>((target + orp) % kEntries);
                }
                chk.desc = "BYP_COMMIT_CHK";
                tx_queue.push(chk);
            }
        }

        // --------------------------------------------------------------------
        // Phase 5: Broadcast Bypass (Each Write Port -> All 6 Read Ports)
        // --------------------------------------------------------------------
        const std::array<uint8_t, 3> bcast_regs = {0, 31, 63};
        for (int w = 0; w < kNumWritePorts; ++w) {
            PRF_FP_InTx tx{};
            tx.we       = static_cast<uint8_t>(1U << w);
            tx.waddr[w] = bcast_regs[w];
            tx.wdata[w] = 0x55AA00FF00FFAA55ULL ^ (static_cast<uint64_t>(w + 1) * 0x0101010101010101ULL);
            tx.raddr.fill(bcast_regs[w]);
            tx.desc = "BCAST_BYP_W" + std::to_string(w);
            tx_queue.push(tx);
        }

        // --------------------------------------------------------------------
        // Phase 6: Write-Write Collision Priority Matrix (Highest Port Index Wins)
        // --------------------------------------------------------------------
        struct CollCase {
            uint8_t     we;
            uint8_t     target;
            std::string name;
        };
        const std::vector<CollCase> coll_cases = {
            {0x3U, 0,  "COLL_W0_W1_P0"},   // w1 wins on p0
            {0x3U, 27, "COLL_W0_W1_P27"},  // w1 wins on p27
            {0x5U, 0,  "COLL_W0_W2_P0"},   // w2 wins on p0
            {0x5U, 63, "COLL_W0_W2_P63"},  // w2 wins on p63
            {0x6U, 15, "COLL_W1_W2_P15"},  // w2 wins on p15
            {0x6U, 63, "COLL_W1_W2_P63"},  // w2 wins on p63
            {0x7U, 0,  "COLL_ALL3_P0"},    // w2 wins on p0
            {0x7U, 42, "COLL_ALL3_P42"},   // w2 wins on p42
            {0x7U, 63, "COLL_ALL3_P63"}    // w2 wins on p63
        };
        for (size_t i = 0; i < coll_cases.size(); ++i) {
            const auto& cc = coll_cases[i];
            PRF_FP_InTx tx{};
            tx.we    = cc.we;
            tx.waddr = {cc.target, cc.target, cc.target};
            tx.wdata = {
                0x1111000000000000ULL | (static_cast<uint64_t>(i) << 8) | 0x01ULL,
                0x2222000000000000ULL | (static_cast<uint64_t>(i) << 8) | 0x02ULL,
                0x3333000000000000ULL | (static_cast<uint64_t>(i) << 8) | 0x03ULL
            };
            tx.raddr = {cc.target, cc.target, static_cast<uint8_t>((cc.target + 1) % kEntries),
                        cc.target, static_cast<uint8_t>((cc.target + 63) % kEntries), cc.target};
            tx.desc  = cc.name;
            tx_queue.push(tx);

            // Next cycle readback with we=0 to verify winning write committed to reg_mem
            PRF_FP_InTx rd{};
            rd.we    = 0;
            rd.raddr = {cc.target, static_cast<uint8_t>((cc.target + 1) % kEntries),
                        static_cast<uint8_t>((cc.target + 63) % kEntries), cc.target, 0, 63};
            rd.desc  = cc.name + "_COMMIT";
            tx_queue.push(rd);
        }

        // --------------------------------------------------------------------
        // Phase 7: Negative / Disabled-Write Non-Bypass & Non-Mutation Tests
        // --------------------------------------------------------------------
        for (int iter = 0; iter < 4; ++iter) {
            PRF_FP_InTx neg{};
            neg.neg_policy = dv::NegPolicy::DOC_ERROR;
            neg.we         = 0x0U;  // All write ports disabled
            neg.waddr      = {0, 31, 63};
            neg.wdata      = {0xBAD0000000000001ULL, 0xBAD0000000000002ULL, 0xBAD0000000000003ULL};
            neg.raddr      = {0, 31, 63, 0, 31, 63};
            neg.desc       = "NEG_WE0_POISON";
            tx_queue.push(neg);
        }
        // Partial we with disabled higher port targeting SAME address as active lower port
        {
            PRF_FP_InTx neg{};
            neg.neg_policy = dv::NegPolicy::DOC_ERROR;
            neg.we         = 0x1U;  // Only w0 enabled; w1 & w2 disabled with same addr!
            neg.waddr      = {19, 19, 19};
            neg.wdata      = {0xCAFE000000000019ULL, 0xDEAD111111111111ULL, 0xDEAD222222222222ULL};
            neg.raddr      = {19, 19, 19, 0, 19, 63};
            neg.desc       = "NEG_DIS_W1W2_NO_OVR";
            tx_queue.push(neg);

            PRF_FP_InTx chk{};
            chk.we    = 0;
            chk.raddr = {19, 19, 0, 19, 31, 63};
            chk.desc  = "NEG_DIS_W1W2_COMMIT";
            tx_queue.push(chk);
        }
        {
            PRF_FP_InTx neg{};
            neg.neg_policy = dv::NegPolicy::DOC_ERROR;
            neg.we         = 0x2U;  // Only w1 enabled; w2 disabled with same addr!
            neg.waddr      = {20, 20, 20};
            neg.wdata      = {0xDEAD000000000000ULL, 0xBEEF000000000020ULL, 0xDEAD333333333333ULL};
            neg.raddr      = {20, 20, 20, 19, 20, 63};
            neg.desc       = "NEG_DIS_W2_NO_OVR";
            tx_queue.push(neg);

            PRF_FP_InTx chk{};
            chk.we    = 0;
            chk.raddr = {20, 19, 20, 0, 31, 63};
            chk.desc  = "NEG_DIS_W2_COMMIT";
            tx_queue.push(chk);
        }

        // --------------------------------------------------------------------
        // Phase 8: Mid-Simulation Synchronous Reset Priority Over Active Writes
        // --------------------------------------------------------------------
        tx_queue.push(make_reset_tx(
            0x7U, {0, 31, 63},
            {0xFFFF111111111111ULL, 0xFFFF222222222222ULL, 0xFFFF333333333333ULL},
            "MID_RESET_WITH_WE7"));
        push_read_all_64("POST_MID_RESET_CHK");

        // --------------------------------------------------------------------
        // Phase 9: Seeded Weighted Constrained-Random & Contention Stress
        // --------------------------------------------------------------------
        enum class RandCat {
            FULL_3W_6R,
            HOTSET_CONTENTION,
            EXPLICIT_COLLISION,
            READ_ONLY_POISON_WE0,
            SINGLE_WR_BCAST,
            MID_RESET_SPIKE
        };

        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::FULL_3W_6R,            40)
              .add(RandCat::HOTSET_CONTENTION,     25)
              .add(RandCat::EXPLICIT_COLLISION,    15)
              .add(RandCat::READ_ONLY_POISON_WE0,  10)
              .add(RandCat::SINGLE_WR_BCAST,        8)
              .add(RandCat::MID_RESET_SPIKE,        2);

        const std::array<uint8_t, 4> hot_regs = {0, 1, 31, 63};

        for (uint64_t step = 0; step < rand_len; ++step) {
            RandCat cat = picker.pick(rng);
            PRF_FP_InTx tx{};

            switch (cat) {
                case RandCat::FULL_3W_6R: {
                    tx.we = static_cast<uint8_t>(rng.range_u32(1, 7));
                    for (int w = 0; w < kNumWritePorts; ++w) {
                        tx.waddr[w] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                        tx.wdata[w] = pick_fp_payload(rng);
                    }
                    for (int r = 0; r < kNumReadPorts; ++r) {
                        // 35% chance to read one of the write addresses (bypass), else random
                        if (rng.chance(35)) {
                            tx.raddr[r] = tx.waddr[rng.range_u32(0, kNumWritePorts - 1)];
                        } else {
                            tx.raddr[r] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                        }
                    }
                    tx.desc = "RAND_3W_6R";
                    tx_queue.push(tx);
                    break;
                }
                case RandCat::HOTSET_CONTENTION: {
                    tx.we = static_cast<uint8_t>(rng.range_u32(0, 7));
                    for (int w = 0; w < kNumWritePorts; ++w) {
                        tx.waddr[w] = rng.pick_one(hot_regs);
                        tx.wdata[w] = pick_fp_payload(rng);
                    }
                    for (int r = 0; r < kNumReadPorts; ++r) {
                        tx.raddr[r] = rng.pick_one(hot_regs);
                    }
                    tx.desc = "RAND_HOTSET";
                    tx_queue.push(tx);
                    break;
                }
                case RandCat::EXPLICIT_COLLISION: {
                    static constexpr std::array<uint8_t, 4> coll_masks = {0x3U, 0x5U, 0x6U, 0x7U};
                    tx.we = rng.pick_one(coll_masks);
                    uint8_t target = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    for (int w = 0; w < kNumWritePorts; ++w) {
                        tx.waddr[w] = target;
                        tx.wdata[w] = pick_fp_payload(rng);
                    }
                    for (int r = 0; r < kNumReadPorts; ++r) {
                        tx.raddr[r] = rng.chance(60) ? target : static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    }
                    tx.desc = "RAND_COLLISION";
                    tx_queue.push(tx);
                    break;
                }
                case RandCat::READ_ONLY_POISON_WE0: {
                    tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                    tx.we         = 0x0U;
                    for (int w = 0; w < kNumWritePorts; ++w) {
                        tx.waddr[w] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                        tx.wdata[w] = pick_fp_payload(rng);
                    }
                    for (int r = 0; r < kNumReadPorts; ++r) {
                        tx.raddr[r] = (r < kNumWritePorts)
                                          ? tx.waddr[r]
                                          : static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    }
                    tx.desc = "RAND_WE0_POISON";
                    tx_queue.push(tx);
                    break;
                }
                case RandCat::SINGLE_WR_BCAST: {
                    int w          = rng.range_int(0, kNumWritePorts - 1);
                    uint8_t target = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    tx.we          = static_cast<uint8_t>(1U << w);
                    for (int ow = 0; ow < kNumWritePorts; ++ow) {
                        tx.waddr[ow] = target;
                        tx.wdata[ow] = pick_fp_payload(rng);
                    }
                    tx.raddr.fill(target);
                    tx.desc = "RAND_BCAST_BYP";
                    tx_queue.push(tx);
                    break;
                }
                case RandCat::MID_RESET_SPIKE: {
                    uint8_t we_poison = static_cast<uint8_t>(rng.range_u32(0, 7));
                    std::array<uint8_t, kNumWritePorts> wa = {
                        static_cast<uint8_t>(rng.range_u32(0, kEntries - 1)),
                        static_cast<uint8_t>(rng.range_u32(0, kEntries - 1)),
                        static_cast<uint8_t>(rng.range_u32(0, kEntries - 1))
                    };
                    std::array<uint64_t, kNumWritePorts> wd = {
                        pick_fp_payload(rng), pick_fp_payload(rng), pick_fp_payload(rng)
                    };
                    int rst_cycles = rng.range_int(1, 2);
                    for (int rc = 0; rc < rst_cycles; ++rc) {
                        tx_queue.push(make_reset_tx(we_poison, wa, wd, "RAND_MID_RESET"));
                    }
                    // Immediately read back the poisoned addresses + boundary regs
                    PRF_FP_InTx chk{};
                    chk.we    = 0;
                    chk.raddr = {wa[0], wa[1], wa[2], 0, 31, 63};
                    chk.desc  = "POST_RAND_RESET_CHK";
                    tx_queue.push(chk);
                    break;
                }
            }
        }

        // Final full 64-register integrity check
        push_read_all_64("FINAL_STATE_VERIFY");
    }

    bool has_next() const { return !tx_queue.empty(); }

    PRF_FP_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Assigns seq_id and Drives DUT Input Pins
// ============================================================================
class PRF_FP_Driver {
public:
    uint64_t next_seq_id = 1;

    void drive(VPRF_FP_dv* dut, const PRF_FP_InTx& tx) {
        if (!tx.reset) {
            next_seq_id++;
        }
        dut->reset = tx.reset ? 1U : 0U;
        dut->we    = tx.we & 0x7U;
        dut->waddr = pack_waddr(tx.waddr);
        pack_wdata(tx.wdata, dut->wdata);
        dut->raddr = pack_raddr(tx.raddr);
    }
};

// ============================================================================
// 3. CHECKER / SCOREBOARD (Independent Spec-Derived Golden Model + Coverage)
// ============================================================================
class PRF_FP_Checker {
public:
    std::array<uint64_t, kEntries>  reg_mem{};
    std::map<uint64_t, PRF_FP_InTx> pending_in;
    std::array<uint64_t, kNumReadPorts> last_expected_rdata{};

    dv::CoverageCollector cov;
    uint64_t              written_reg_mask = 0;
    uint64_t              read_reg_mask    = 0;
    uint64_t              bit_one_seen     = 0;
    uint64_t              bit_zero_seen    = 0;
    bool                  seen_any_non_reset = false;

    int total_checked    = 0;
    int pass_count       = 0;
    int fail_count       = 0;
    int post_edge_checks = 0;

    PRF_FP_Checker() {
        reg_mem.fill(0ULL);
        define_coverage_bins();
    }

    void define_coverage_bins() {
        cov.define("reset/initial_reset", 1);
        cov.define("reset/mid_sim_reset_with_active_we", 1);
        cov.define("reg/p0_write_and_read", 1);
        cov.define("reg/p63_write_and_read", 1);
        cov.define("reg/all_64_entries_written", 1);
        cov.define("reg/all_64_entries_read", 1);
        for (int m = 0; m < 8; ++m) {
            cov.define("we_mask/" + std::to_string(m), 1);
        }
        for (int r = 0; r < kNumReadPorts; ++r) {
            for (int w = 0; w < kNumWritePorts; ++w) {
                cov.define("bypass/r" + std::to_string(r) + "_from_w" + std::to_string(w), 1);
            }
        }
        cov.define("bypass/broadcast_all_6r", 1);
        cov.define("bypass/non_bypass_read", 1);
        cov.define("bypass/disabled_we_no_bypass", 1);
        cov.define("collision/w0_vs_w1_w1_wins", 1);
        cov.define("collision/w0_vs_w2_w2_wins", 1);
        cov.define("collision/w1_vs_w2_w2_wins", 1);
        cov.define("collision/w0_w1_w2_w2_wins", 1);
        cov.define("collision/disabled_higher_port_no_override", 1);
        cov.define("bandwidth/full_3w_6r_distinct", 1);
        cov.define("data/full_64bit_ones_and_zeros", 1);
    }

    void write_input(const PRF_FP_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    uint8_t compute_expected(const PRF_FP_InTx& in_tx,
                             std::array<uint64_t, kNumReadPorts>& exp_rdata,
                             std::array<int, kNumReadPorts>& byp_src) const {
        uint8_t byp_mask = 0;
        for (int r = 0; r < kNumReadPorts; ++r) {
            uint8_t ra = in_tx.raddr[r];
            uint64_t val = (ra < kEntries) ? reg_mem[ra] : 0ULL;
            int winning_w = -1;
            // Spec: combinational reads check all 3 active write ports; highest matching w wins
            for (int w = 0; w < kNumWritePorts; ++w) {
                if (((in_tx.we >> w) & 1U) && (in_tx.waddr[w] < kEntries) && (in_tx.waddr[w] == ra)) {
                    val       = in_tx.wdata[w];
                    winning_w = w;
                }
            }
            exp_rdata[r] = val;
            byp_src[r]   = winning_w;
            if (winning_w >= 0) {
                byp_mask |= static_cast<uint8_t>(1U << r);
            }
        }
        return byp_mask;
    }

    void record_coverage(const PRF_FP_InTx& in_tx,
                         const std::array<int, kNumReadPorts>& byp_src,
                         const std::array<uint64_t, kNumReadPorts>& exp_rdata) {
        cov.hit("we_mask/" + std::to_string(in_tx.we & 0x7U));

        // Write port coverage & collision classification
        bool active[kNumWritePorts] = {
            ((in_tx.we >> 0) & 1U) != 0,
            ((in_tx.we >> 1) & 1U) != 0,
            ((in_tx.we >> 2) & 1U) != 0
        };
        for (int w = 0; w < kNumWritePorts; ++w) {
            if (active[w] && in_tx.waddr[w] < kEntries) {
                written_reg_mask |= (1ULL << in_tx.waddr[w]);
            }
        }
        if (written_reg_mask == ~0ULL) cov.hit("reg/all_64_entries_written");

        // Distinct 3W concurrent bandwidth
        if (active[0] && active[1] && active[2] &&
            in_tx.waddr[0] != in_tx.waddr[1] &&
            in_tx.waddr[0] != in_tx.waddr[2] &&
            in_tx.waddr[1] != in_tx.waddr[2]) {
            cov.hit("bandwidth/full_3w_6r_distinct");
        }

        // Write-write collision bins
        bool c01 = active[0] && active[1] && (in_tx.waddr[0] == in_tx.waddr[1]);
        bool c02 = active[0] && active[2] && (in_tx.waddr[0] == in_tx.waddr[2]);
        bool c12 = active[1] && active[2] && (in_tx.waddr[1] == in_tx.waddr[2]);
        if (c01 && c02 && c12) {
            cov.hit("collision/w0_w1_w2_w2_wins");
        } else {
            if (c01) cov.hit("collision/w0_vs_w1_w1_wins");
            if (c02) cov.hit("collision/w0_vs_w2_w2_wins");
            if (c12) cov.hit("collision/w1_vs_w2_w2_wins");
        }

        // Disabled higher write port targeting same address as active lower write port
        for (int low_w = 0; low_w < kNumWritePorts; ++low_w) {
            if (!active[low_w]) continue;
            for (int hi_w = low_w + 1; hi_w < kNumWritePorts; ++hi_w) {
                if (!active[hi_w] && in_tx.waddr[hi_w] == in_tx.waddr[low_w]) {
                    cov.hit("collision/disabled_higher_port_no_override");
                }
            }
        }

        // Read & bypass coverage
        int byp_count = 0;
        for (int r = 0; r < kNumReadPorts; ++r) {
            uint8_t ra = in_tx.raddr[r];
            if (ra < kEntries) {
                read_reg_mask |= (1ULL << ra);
                if (ra == 0 && (written_reg_mask & 1ULL) && exp_rdata[r] != 0ULL) {
                    cov.hit("reg/p0_write_and_read");
                }
                if (ra == 63 && ((written_reg_mask >> 63) & 1ULL) && exp_rdata[r] != 0ULL) {
                    cov.hit("reg/p63_write_and_read");
                }
            }
            bit_one_seen  |= exp_rdata[r];
            bit_zero_seen |= ~exp_rdata[r];

            if (byp_src[r] >= 0) {
                byp_count++;
                cov.hit("bypass/r" + std::to_string(r) + "_from_w" + std::to_string(byp_src[r]));
            } else {
                cov.hit("bypass/non_bypass_read");
                for (int w = 0; w < kNumWritePorts; ++w) {
                    if (!active[w] && in_tx.waddr[w] == ra) {
                        cov.hit("bypass/disabled_we_no_bypass");
                    }
                }
            }
        }
        if (byp_count == kNumReadPorts) cov.hit("bypass/broadcast_all_6r");
        if (read_reg_mask == ~0ULL) cov.hit("reg/all_64_entries_read");
        if (bit_one_seen == ~0ULL && bit_zero_seen == ~0ULL) {
            cov.hit("data/full_64bit_ones_and_zeros");
        }
    }

    std::string write_output(const PRF_FP_OutTx& out_tx, uint8_t& out_byp_mask) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Cycle " << out_tx.complete_cycle
                      << ": Unexpected output for unrecorded seq_id=" << out_tx.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const PRF_FP_InTx in_tx = it->second;
        pending_in.erase(it);
        total_checked++;
        seen_any_non_reset = true;

        std::array<uint64_t, kNumReadPorts> exp_rdata{};
        std::array<int, kNumReadPorts>      byp_src{};
        out_byp_mask = compute_expected(in_tx, exp_rdata, byp_src);
        last_expected_rdata = exp_rdata;

        bool ok = true;
        std::ostringstream err_oss;
        for (int r = 0; r < kNumReadPorts; ++r) {
            if (out_tx.rdata[r] != exp_rdata[r]) {
                if (!ok) err_oss << "; ";
                ok = false;
                err_oss << "r" << r << "(p" << static_cast<int>(in_tx.raddr[r])
                        << ",byp=" << byp_src[r]
                        << ") exp=" << dv::fmt_hex64(exp_rdata[r])
                        << " got=" << dv::fmt_hex64(out_tx.rdata[r]);
            }
        }

        record_coverage(in_tx, byp_src, exp_rdata);

        if (ok) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        std::cerr << "[CHECKER-FAIL] Cycle " << out_tx.complete_cycle
                  << " SEQ#" << out_tx.seq_id
                  << " (" << err_oss.str() << ")\n";
        return "FAIL [" + err_oss.str() + "]";
    }

    // Verify combinational outputs remain glitch-free & consistent right after posedge clk
    void check_post_posedge(const PRF_FP_InTx& in_tx,
                            const PRF_FP_OutTx& post_out,
                            uint64_t cycle_num) {
        if (in_tx.reset) return;
        post_edge_checks++;
        for (int r = 0; r < kNumReadPorts; ++r) {
            if (post_out.rdata[r] != last_expected_rdata[r]) {
                fail_count++;
                std::cerr << "[CHECKER-POSTEDGE-FAIL] Cycle " << cycle_num
                          << " SEQ#" << in_tx.seq_id
                          << " r" << r << "(p" << static_cast<int>(in_tx.raddr[r])
                          << ") exp=" << dv::fmt_hex64(last_expected_rdata[r])
                          << " post_got=" << dv::fmt_hex64(post_out.rdata[r]) << "\n";
            }
        }
    }

    // Commit synchronous state update on rising clock edge (purely from observed pins)
    void commit_posedge(const PRF_FP_InTx& in_tx) {
        if (in_tx.reset) {
            reg_mem.fill(0ULL);
            pending_in.clear();
            if (!seen_any_non_reset) {
                cov.hit("reset/initial_reset");
            } else if (in_tx.we != 0) {
                cov.hit("reset/mid_sim_reset_with_active_we");
            }
            return;
        }
        // Spec: on each non-reset rising edge, active write ports w=0..2 write reg_mem;
        // ascending order ensures highest port index w wins on same-cycle collision.
        for (int w = 0; w < kNumWritePorts; ++w) {
            if (((in_tx.we >> w) & 1U) && (in_tx.waddr[w] < kEntries)) {
                reg_mem[in_tx.waddr[w]] = in_tx.wdata[w];
            }
        }
    }
};

// ============================================================================
// 4. PASSIVE PIN-LEVEL INPUT & OUTPUT MONITORS (`const VPRF_FP_dv*` ONLY)
// ============================================================================
class PRF_FP_InMonitor {
public:
    const VPRF_FP_dv* dut;
    uint64_t          mon_seq_id = 0;

    explicit PRF_FP_InMonitor(const VPRF_FP_dv* d) : dut(d) {}

    PRF_FP_InTx sample(uint64_t cycle_num, PRF_FP_Checker& checker) {
        PRF_FP_InTx in_tx{};
        in_tx.start_cycle = cycle_num;
        in_tx.reset       = (dut->reset != 0);
        in_tx.we          = static_cast<uint8_t>(dut->we & 0x7U);
        in_tx.waddr       = unpack_waddr(dut->waddr);
        in_tx.wdata       = unpack_wdata(dut->wdata);
        in_tx.raddr       = unpack_raddr(dut->raddr);

        if (!in_tx.reset) {
            in_tx.seq_id = ++mon_seq_id;
            checker.write_input(in_tx);
        } else {
            in_tx.seq_id = 0;
        }
        return in_tx;
    }
};

class PRF_FP_OutMonitor {
public:
    const VPRF_FP_dv* dut;

    explicit PRF_FP_OutMonitor(const VPRF_FP_dv* d) : dut(d) {}

    PRF_FP_OutTx sample_pre_edge(const PRF_FP_InTx& in_tx,
                                 uint64_t cycle_num,
                                 PRF_FP_Checker& checker,
                                 uint8_t& byp_mask,
                                 std::string& verdict) {
        PRF_FP_OutTx out_tx{};
        out_tx.seq_id         = in_tx.seq_id;
        out_tx.complete_cycle = cycle_num;
        out_tx.latency_cycles = in_tx.reset ? 0 : 1;
        out_tx.rdata          = unpack_rdata(dut->rdata);

        byp_mask = 0;
        if (in_tx.reset) {
            verdict = "RESET";
            return out_tx;
        }
        verdict = checker.write_output(out_tx, byp_mask);
        return out_tx;
    }

    void sample_post_edge(const PRF_FP_InTx& in_tx,
                          uint64_t cycle_num,
                          PRF_FP_Checker& checker) {
        PRF_FP_OutTx post_tx{};
        post_tx.seq_id         = in_tx.seq_id;
        post_tx.complete_cycle = cycle_num;
        post_tx.rdata          = unpack_rdata(dut->rdata);
        checker.check_post_posedge(in_tx, post_tx, cycle_num);
        checker.commit_posedge(in_tx);
    }
};

// ============================================================================
// Main Simulation Harness
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../PRF_FP.trace");
    dv::SimContext<VPRF_FP_dv> sim(opt.vcd_trace, "PRF_FP_waveform.vcd");

    PRF_FP_Generator  gen;
    gen.generate(opt.seed, opt.len);

    PRF_FP_Driver     drv;
    PRF_FP_InMonitor  in_mon(sim.dut.get());
    PRF_FP_OutMonitor out_mon(sim.dut.get());
    PRF_FP_Checker    chk;
    dv::CycleTraceLogger log;

    // Exact column widths:
    //   Cycle(12) | SeqID(11) | WE(5) | WAddr[2:0](10) | RAddr[5:0](19) | Byp[5:0](8) | Event & Verdict
    const std::string hdr =
        "   Cycle    |   SeqID   | WE  |WAddr[2:0]|    RAddr[5:0]     |Byp[5:0]| Event & Verdict";
    const std::string sep =
        "------------+-----------+-----+----------+-------------------+--------+---------------------------------";
    if (!log.open(opt.trace_file_path, "PRF_FP", opt.seed, hdr, sep, 106, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    while (gen.has_next()) {
        const uint64_t cyc = sim.cycle;

        // 1. Driver places cycle stimulus on DUT pins before rising clock edge
        drv.drive(sim.dut.get(), gen.next());

        // 2. Falling edge eval (combinational read + same-cycle bypass settles BEFORE posedge)
        sim.tick_negedge_only();

        // 3. Passive Input & Output Monitors observe DUT pins strictly via `const VPRF_FP_dv*`
        PRF_FP_InTx in_obs = in_mon.sample(cyc, chk);
        uint8_t     byp_mask = 0;
        std::string verdict;
        (void)out_mon.sample_pre_edge(in_obs, cyc, chk, byp_mask, verdict);

        // 4. Cycle-collapsed I/O trace logging (derived purely from passive pin observations)
        if (log.is_open()) {
            std::string cols = fmt_seq11(in_obs.seq_id, in_obs.reset) + "|" +
                               fmt_bin3(in_obs.we) + "|" +
                               fmt_waddr_col(in_obs.we, in_obs.waddr) + "|" +
                               fmt_raddr_col(in_obs.raddr, in_obs.reset) + "|" +
                               fmt_byp_col(byp_mask, in_obs.reset) + "|";
            if (in_obs.reset) {
                std::string key = "RST_WE" + std::to_string(in_obs.we);
                std::string ev  = (in_obs.we != 0) ? "DUT Sync Reset (active WE masked)"
                                                   : "DUT Sync Reset asserted";
                log.log_row(cyc, true, key, cols, ev);
            } else {
                int active_w = ((in_obs.we >> 0) & 1U) + ((in_obs.we >> 1) & 1U) + ((in_obs.we >> 2) & 1U);
                int byp_cnt  = 0;
                for (int r = 0; r < kNumReadPorts; ++r) byp_cnt += ((byp_mask >> r) & 1U);
                bool coll = (((in_obs.we & 0x3U) == 0x3U) && (in_obs.waddr[0] == in_obs.waddr[1])) ||
                            (((in_obs.we & 0x5U) == 0x5U) && (in_obs.waddr[0] == in_obs.waddr[2])) ||
                            (((in_obs.we & 0x6U) == 0x6U) && (in_obs.waddr[1] == in_obs.waddr[2]));
                std::ostringstream ev_oss;
                if (active_w == 0) {
                    ev_oss << "READ_6R";
                } else {
                    ev_oss << active_w << "W_6R";
                    if (coll) ev_oss << " [COLL]";
                    if (byp_cnt > 0) ev_oss << " [BYP=" << byp_cnt << "]";
                }
                ev_oss << " -> " << dv::CycleTraceLogger::strip_pass_details(verdict);
                log.log_row(cyc, false, "", cols, ev_oss.str());
            }
        }

        // 5. Rising clock edge commits synchronous writes or synchronous reset
        sim.tick_posedge_only();

        // 6. Post-edge passive output consistency check + golden synchronous state commit
        out_mon.sample_post_edge(in_obs, cyc, chk);
    }

    std::string cov_summary = std::to_string(chk.cov.covered_bins()) + "/" +
                              std::to_string(chk.cov.total_bins()) + " bins covered";
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "Coverage=" + cov_summary);

    if (!chk.cov.write_json(opt.cov_out_path, "PRF_FP", opt.seed, sim.cycle,
                            chk.total_checked, chk.pass_count, chk.fail_count)) {
        std::cerr << "[ERROR] Failed to write coverage JSON: " << opt.cov_out_path << "\n";
        return 1;
    }

    dv::print_dv_summary(
        "PRF_FP", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
        "verif/Execute/PRF_FP/PRF_FP.trace",
        {{"Post-Edge Checks", std::to_string(chk.post_edge_checks)},
         {"Functional Coverage", cov_summary}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
