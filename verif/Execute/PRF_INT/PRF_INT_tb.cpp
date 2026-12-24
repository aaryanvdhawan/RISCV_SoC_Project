// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: PRF_INT (Execute)
// Location: verif/Execute/PRF_INT/PRF_INT_tb.cpp
// Generated strictly from RTL Documentation (docs/rtl_docs_db/Execute/PRF_INT.json)
//
// Architecture (Strictly Decoupled Black-Box DV):
//   1. PRF_INT_Generator : Directed, boundary, bypass-matrix, write-collision,
//                          mid-run reset, DOC_ERROR, & seeded constrained-random
//   2. PRF_INT_Driver    : Drives DUT input pins with monotonic seq_id
//   3. PRF_INT_Monitor   : Passive pin-level observer (const VPRF_INT_dv* ONLY)
//                          via dv::SingleCycleMonitor + PRF_INT_PinAdapter
//   4. PRF_INT_Checker   : Independent golden 96x32 register file + combinational
//                          8W->12R bypass model + black-box functional coverage
// ============================================================================
// Documented C++ Port Map:
//   dut->clk    [INPUT ] CData (uint8_t, 1-bit)           - System clock
//   dut->reset  [INPUT ] CData (uint8_t, 1-bit)           - Sync active-high reset
//   dut->raddr  [INPUT ] VlWide<3>  (84-bit, 12x 7-bit)   - Read addresses
//   dut->rdata  [OUTPUT] VlWide<12> (384-bit, 12x 32-bit) - Read data (+ bypass)
//   dut->we     [INPUT ] CData (uint8_t, 8-bit)           - Write enables
//   dut->waddr  [INPUT ] QData (uint64_t, 56-bit, 8x 7b)  - Write addresses
//   dut->wdata  [INPUT ] VlWide<8>  (256-bit, 8x 32-bit)  - Write data
// ============================================================================

#include "VPRF_INT_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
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
#include <utility>
#include <vector>

namespace {

constexpr int      kEntries       = 96;
constexpr int      kNumReadPorts  = 12;
constexpr int      kNumWritePorts = 8;
constexpr int      kBankBStart    = kNumReadPorts / 2;  // 6 (ports 0..5 bank_a, 6..11 bank_b)
constexpr int      kTagW          = 7;
constexpr uint8_t  kTagMask       = 0x7FU;
constexpr uint8_t  kWeMask        = 0xFFU;

// ----------------------------------------------------------------------------
// Packed Pin Helpers (raddr: 12x7b in VlWide<3>, waddr: 8x7b in QData, etc.)
// ----------------------------------------------------------------------------
VlWide<3> pack_raddr(const std::array<uint8_t, kNumReadPorts>& addrs) {
    VlWide<3> w{};
    w[0] = 0;
    w[1] = 0;
    w[2] = 0;
    for (int r = 0; r < kNumReadPorts; ++r) {
        const uint32_t v      = static_cast<uint32_t>(addrs[r] & kTagMask);
        const int      bit    = r * kTagW;
        const int      word   = bit / 32;
        const int      shift  = bit % 32;
        w[word] |= (v << shift);
        if (shift + kTagW > 32) {
            w[word + 1] |= (v >> (32 - shift));
        }
    }
    return w;
}

std::array<uint8_t, kNumReadPorts> unpack_raddr(const VlWide<3>& w) {
    std::array<uint8_t, kNumReadPorts> addrs{};
    for (int r = 0; r < kNumReadPorts; ++r) {
        const int bit   = r * kTagW;
        const int word  = bit / 32;
        const int shift = bit % 32;
        uint32_t  v     = w[word] >> shift;
        if (shift + kTagW > 32) {
            v |= (w[word + 1] << (32 - shift));
        }
        addrs[r] = static_cast<uint8_t>(v & kTagMask);
    }
    return addrs;
}

uint64_t pack_waddr(const std::array<uint8_t, kNumWritePorts>& addrs) {
    uint64_t packed = 0;
    for (int wp = 0; wp < kNumWritePorts; ++wp) {
        packed |= (static_cast<uint64_t>(addrs[wp] & kTagMask) << (wp * kTagW));
    }
    return packed;
}

std::array<uint8_t, kNumWritePorts> unpack_waddr(uint64_t packed) {
    std::array<uint8_t, kNumWritePorts> addrs{};
    for (int wp = 0; wp < kNumWritePorts; ++wp) {
        addrs[wp] = static_cast<uint8_t>((packed >> (wp * kTagW)) & kTagMask);
    }
    return addrs;
}

VlWide<8> pack_wdata(const std::array<uint32_t, kNumWritePorts>& data) {
    VlWide<8> w{};
    for (int wp = 0; wp < kNumWritePorts; ++wp) {
        w[wp] = data[wp];
    }
    return w;
}

std::array<uint32_t, kNumWritePorts> unpack_wdata(const VlWide<8>& w) {
    std::array<uint32_t, kNumWritePorts> data{};
    for (int wp = 0; wp < kNumWritePorts; ++wp) {
        data[wp] = w[wp];
    }
    return data;
}

std::array<uint32_t, kNumReadPorts> unpack_rdata(const VlWide<12>& w) {
    std::array<uint32_t, kNumReadPorts> data{};
    for (int r = 0; r < kNumReadPorts; ++r) {
        data[r] = w[r];
    }
    return data;
}

std::string fmt_reg_col(uint8_t addr, bool active) {
    if (!active) return "    -     ";
    std::ostringstream oss;
    oss << "   p" << std::setw(3) << std::setfill('0') << static_cast<unsigned>(addr) << "   ";
    return oss.str();
}

std::string fmt_byp_col(int count, bool active) {
    if (!active) return "  -  ";
    std::ostringstream oss;
    oss << " " << std::setw(3) << std::setfill(' ') << count << " ";
    return oss.str();
}

}  // namespace

// ============================================================================
// Transaction Structs
// ============================================================================
struct PRF_INT_InTx {
    uint64_t                            seq_id      = 0;
    uint64_t                            start_cycle = 0;
    bool                                reset       = false;
    dv::NegPolicy                       neg_policy  = dv::NegPolicy::NORMAL;
    std::array<uint8_t, kNumReadPorts>  raddr{};
    uint8_t                             we          = 0;
    std::array<uint8_t, kNumWritePorts> waddr{};
    std::array<uint32_t, kNumWritePorts> wdata{};
    std::string                         desc;
};

struct PRF_INT_OutTx {
    uint64_t                            seq_id         = 0;
    uint64_t                            complete_cycle = 0;
    uint64_t                            latency_cycles = 0;
    std::array<uint32_t, kNumReadPorts> rdata{};
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + Bypass Matrix + Collision + Reset + Random
// ============================================================================
class PRF_INT_Generator {
public:
    std::queue<PRF_INT_InTx> tx_queue;

    void push_reset(int cycles, uint8_t we_during_rst = 0,
                    const std::array<uint8_t, kNumWritePorts>& wa = {},
                    const std::array<uint32_t, kNumWritePorts>& wd = {},
                    const std::string& label = "SYNC_RESET") {
        for (int i = 0; i < cycles; ++i) {
            PRF_INT_InTx tx{};
            tx.reset = true;
            tx.we    = we_during_rst & kWeMask;
            tx.waddr = wa;
            tx.wdata = wd;
            for (int r = 0; r < kNumReadPorts; ++r) {
                tx.raddr[r] = static_cast<uint8_t>((r + i) % kEntries);
            }
            tx.desc = label;
            tx_queue.push(tx);
        }
    }

    // Sweep-read all 96 registers (p0..p95) simultaneously on bank_a (0..5) and bank_b (6..11)
    void push_full_bank_sweep(const std::string& label) {
        for (int base = 0; base < kEntries; base += kBankBStart) {
            PRF_INT_InTx tx{};
            tx.we   = 0;
            tx.desc = label;
            for (int i = 0; i < kBankBStart; ++i) {
                uint8_t reg         = static_cast<uint8_t>((base + i) % kEntries);
                tx.raddr[i]         = reg;  // bank_a port
                tx.raddr[i + 6]     = reg;  // bank_b port
            }
            tx_queue.push(tx);
        }
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        const uint64_t rand_len = rng.pick_test_length(350, 650, len_override);

        // --------------------------------------------------------------------
        // Phase 1: Initial synchronous reset & full bank_a/bank_b zero sweep
        // --------------------------------------------------------------------
        push_reset(3, 0, {}, {}, "INIT_RESET");
        push_full_bank_sweep("POST_INIT_RST_SWEEP");

        // --------------------------------------------------------------------
        // Phase 2: Populate ALL p1..p95 using all 8 write ports + full readback
        // --------------------------------------------------------------------
        for (int base = 1; base < kEntries; base += kNumWritePorts) {
            PRF_INT_InTx tx{};
            tx.desc = "POPULATE_ALL_REGS";
            for (int w = 0; w < kNumWritePorts; ++w) {
                int reg = base + w;
                if (reg < kEntries) {
                    tx.we |= static_cast<uint8_t>(1U << w);
                    tx.waddr[w] = static_cast<uint8_t>(reg);
                    tx.wdata[w] = 0xA5000000U | (static_cast<uint32_t>(reg) << 12) |
                                  (static_cast<uint32_t>(w) << 8) |
                                  static_cast<uint32_t>(reg ^ 0xFF);
                }
            }
            // Read both newly written (bypass) and previously written regs on both banks
            for (int i = 0; i < kBankBStart; ++i) {
                uint8_t ra     = static_cast<uint8_t>((base + i) < kEntries ? (base + i) : 0);
                tx.raddr[i]    = ra;
                tx.raddr[i + 6] = static_cast<uint8_t>((base > 1) ? ((base - 1 + i) % kEntries) : ra);
            }
            tx_queue.push(tx);
        }
        push_full_bank_sweep("VERIFY_ALL_REGS_BOTH_BANKS");

        // Write INT32_CORNERS into boundary & interior registers across all 8 write ports
        for (size_t idx = 0; idx < dv::INT32_CORNERS.size(); idx += kNumWritePorts) {
            PRF_INT_InTx tx{};
            tx.desc = "CORNER_DATA_WRITE";
            for (int w = 0; w < kNumWritePorts; ++w) {
                size_t ci = idx + static_cast<size_t>(w);
                if (ci < dv::INT32_CORNERS.size()) {
                    tx.we |= static_cast<uint8_t>(1U << w);
                    // Include p1, p80 (upper SMT range), and p95 (max valid) explicitly among corner targets
                    uint8_t reg = (ci == 0) ? 1
                                : (ci == dv::INT32_CORNERS.size() - 1) ? static_cast<uint8_t>(kEntries - 1)
                                : (ci == dv::INT32_CORNERS.size() - 2) ? 80
                                : static_cast<uint8_t>(10 + ci);
                    tx.waddr[w] = reg;
                    tx.wdata[w] = dv::INT32_CORNERS[ci];
                }
            }
            for (int i = 0; i < kBankBStart; ++i) {
                tx.raddr[i]     = tx.waddr[i % kNumWritePorts];
                tx.raddr[i + 6] = tx.waddr[(i + 1) % kNumWritePorts];
            }
            tx_queue.push(tx);
        }
        push_full_bank_sweep("VERIFY_CORNER_DATA");

        // --------------------------------------------------------------------
        // Phase 3: Hardwired Zero (p0) & Out-of-Range (>= 96) DOC_ERROR Tests
        // --------------------------------------------------------------------
        // 3a. Attempt to write p0 on ALL 8 write ports simultaneously while reading p0 on ALL 12 ports
        {
            PRF_INT_InTx tx{};
            tx.neg_policy = dv::NegPolicy::DOC_ERROR;
            tx.we         = kWeMask;
            tx.desc       = "DOC_ERR_WRITE_BYP_P0";
            for (int w = 0; w < kNumWritePorts; ++w) {
                tx.waddr[w] = 0;
                tx.wdata[w] = 0xDEAD0001U + static_cast<uint32_t>(w);
            }
            for (int r = 0; r < kNumReadPorts; ++r) {
                tx.raddr[r] = 0;
            }
            tx_queue.push(tx);

            // Follow-up read of p0 with we=0
            PRF_INT_InTx rd{};
            rd.we   = 0;
            rd.desc = "VERIFY_P0_STILL_ZERO";
            rd.raddr.fill(0);
            tx_queue.push(rd);
        }

        // 3b. Sweep ALL out-of-range addresses 96..127 with simultaneous writes + same-cycle reads
        //     on BOTH bank_a and bank_b (verifies OOR reads return 0 AND OOR writes do NOT bypass or corrupt p1..p95)
        for (int base = kEntries; base < 128; base += kBankBStart) {
            PRF_INT_InTx tx{};
            tx.neg_policy = dv::NegPolicy::DOC_ERROR;
            tx.desc       = "DOC_ERR_OOR_WRITE_READ";
            for (int w = 0; w < kNumWritePorts; ++w) {
                int oa = base + w;
                if (oa > 127) oa = 127;
                tx.we |= static_cast<uint8_t>(1U << w);
                tx.waddr[w] = static_cast<uint8_t>(oa);
                tx.wdata[w] = 0xBAD00000U | static_cast<uint32_t>(oa << 8) | static_cast<uint32_t>(w);
            }
            for (int i = 0; i < kBankBStart; ++i) {
                uint8_t oa      = static_cast<uint8_t>((base + i <= 127) ? (base + i) : 127);
                tx.raddr[i]     = oa;
                tx.raddr[i + 6] = oa;
            }
            tx_queue.push(tx);
        }

        // Exact boundary juxtaposition: p80 & p95 (valid) right next to p96 (invalid) and p127 (max 7-bit)
        {
            PRF_INT_InTx tx{};
            tx.neg_policy = dv::NegPolicy::DOC_ERROR;
            tx.desc       = "DOC_ERR_BOUNDARY_95_96_127";
            tx.we         = 0xCFU;  // w0, w1, w2, w3, w6, w7 active
            tx.waddr[0]   = 95;
            tx.wdata[0]   = 0x95959595U;
            tx.waddr[1]   = 96;
            tx.wdata[1]   = 0x96969696U;
            tx.waddr[2]   = 127;
            tx.wdata[2]   = 0x7F7F7F7FU;
            tx.waddr[3]   = 80;
            tx.wdata[3]   = 0x80808080U;
            tx.waddr[6]   = 0;
            tx.wdata[6]   = 0x00DEAD06U;
            tx.waddr[7]   = 96;
            tx.wdata[7]   = 0x96969607U;
            const std::array<uint8_t, 6> probe = {0, 80, 95, 96, 97, 127};
            for (int i = 0; i < 6; ++i) {
                tx.raddr[i]     = probe[i];
                tx.raddr[i + 6] = probe[i];
            }
            tx_queue.push(tx);
        }
        // Confirm OOR writes caused ZERO corruption/wrap-around anywhere in p1..p95
        push_full_bank_sweep("VERIFY_NO_OOR_CORRUPTION");

        // --------------------------------------------------------------------
        // Phase 4: Exhaustive 8W x 12R Same-Cycle Bypass & we=0 Suppression
        // --------------------------------------------------------------------
        const std::array<uint8_t, kNumWritePorts> byp_targets = {1, 20, 40, 60, 79, 80, 90, 95};
        for (int w = 0; w < kNumWritePorts; ++w) {
            const uint8_t target = byp_targets[w];
            // Step A: Write known OLD value
            {
                PRF_INT_InTx tx{};
                tx.we       = static_cast<uint8_t>(1U << w);
                tx.waddr[w] = target;
                tx.wdata[w] = 0x11110000U | static_cast<uint32_t>(w);
                tx.raddr.fill(target);
                tx.desc = "BYP_MATRIX_SEED_OLD";
                tx_queue.push(tx);
            }
            // Step B: Drive NEW value on port w with we[w]==0 -> MUST NOT bypass on any of 12 ports!
            {
                PRF_INT_InTx tx{};
                tx.we       = 0;
                tx.waddr[w] = target;
                tx.wdata[w] = 0xEEEEE000U | static_cast<uint32_t>(w);
                tx.raddr.fill(target);
                tx.desc = "NO_BYPASS_WHEN_WE0";
                tx_queue.push(tx);
            }
            // Step C: Drive NEW value on port w with we[w]==1 -> ALL 12 read ports MUST bypass!
            {
                PRF_INT_InTx tx{};
                tx.we       = static_cast<uint8_t>(1U << w);
                tx.waddr[w] = target;
                tx.wdata[w] = 0x22220000U | (static_cast<uint32_t>(w) << 4) | 0xAU;
                tx.raddr.fill(target);
                tx.desc = "BYP_MATRIX_ACTIVE_8x12";
                tx_queue.push(tx);
            }
            // Step D: Next cycle readback with we=0 -> verify committed to BOTH bank_a & bank_b
            {
                PRF_INT_InTx tx{};
                tx.we = 0;
                tx.raddr.fill(target);
                tx.desc = "BYP_MATRIX_COMMIT_VERIFY";
                tx_queue.push(tx);
            }
        }

        // --------------------------------------------------------------------
        // Phase 5: Exhaustive Write-Port Collision Priority (All 28 pairs + 8-way)
        // --------------------------------------------------------------------
        for (int lo = 0; lo < kNumWritePorts; ++lo) {
            for (int hi = lo + 1; hi < kNumWritePorts; ++hi) {
                const uint8_t target = static_cast<uint8_t>(30 + ((lo * 8 + hi) % 65));

                // 5a. Both lo and hi enabled -> hi MUST win in bypass AND storage
                {
                    PRF_INT_InTx tx{};
                    tx.we        = static_cast<uint8_t>((1U << lo) | (1U << hi));
                    tx.waddr[lo] = target;
                    tx.wdata[lo] = 0x10000000U | (static_cast<uint32_t>(lo) << 8) | target;
                    tx.waddr[hi] = target;
                    tx.wdata[hi] = 0x90000000U | (static_cast<uint32_t>(hi) << 8) | target;
                    tx.raddr.fill(target);
                    tx.desc = "WCOLL_PAIR_HI_WINS";
                    tx_queue.push(tx);

                    PRF_INT_InTx rd{};
                    rd.we = 0;
                    rd.raddr.fill(target);
                    rd.desc = "WCOLL_PAIR_COMMIT_VERIFY";
                    tx_queue.push(rd);
                }

                // 5b. lo enabled, hi DISABLED with same waddr -> lo MUST win (hi must not shadow)
                {
                    PRF_INT_InTx tx{};
                    tx.we        = static_cast<uint8_t>(1U << lo);
                    tx.waddr[lo] = target;
                    tx.wdata[lo] = 0x55000000U | (static_cast<uint32_t>(lo) << 8) | target;
                    tx.waddr[hi] = target;
                    tx.wdata[hi] = 0xFA110000U | (static_cast<uint32_t>(hi) << 8) | target;
                    tx.raddr.fill(target);
                    tx.desc = "WCOLL_DISABLED_HI_NO_MASK";
                    tx_queue.push(tx);

                    PRF_INT_InTx rd{};
                    rd.we = 0;
                    rd.raddr.fill(target);
                    rd.desc = "WCOLL_DISABLED_HI_COMMIT";
                    tx_queue.push(rd);
                }
            }
        }

        // 5c. All 8 write ports colliding on p95 (max valid) -> port 7 wins
        {
            PRF_INT_InTx tx{};
            tx.we   = kWeMask;
            tx.desc = "WCOLL_ALL8_ON_P95";
            for (int w = 0; w < kNumWritePorts; ++w) {
                tx.waddr[w] = static_cast<uint8_t>(kEntries - 1);
                tx.wdata[w] = 0x88000000U | static_cast<uint32_t>(w * 0x1111U);
            }
            tx.raddr.fill(static_cast<uint8_t>(kEntries - 1));
            tx_queue.push(tx);

            PRF_INT_InTx rd{};
            rd.we = 0;
            rd.raddr.fill(static_cast<uint8_t>(kEntries - 1));
            rd.desc = "WCOLL_ALL8_COMMIT_VERIFY";
            tx_queue.push(rd);
        }

        // 5d. Multi-group collision + back-to-back overwrite chain on p85 across all 8 write ports
        {
            PRF_INT_InTx tx{};
            tx.we   = kWeMask;
            tx.desc = "WCOLL_TWO_GROUPS";
            // Group A: w0, w2, w4, w6 -> p20 (w6 wins)
            tx.waddr[0] = 20; tx.wdata[0] = 0xA0000000U;
            tx.waddr[2] = 20; tx.wdata[2] = 0xA2000000U;
            tx.waddr[4] = 20; tx.wdata[4] = 0xA4000000U;
            tx.waddr[6] = 20; tx.wdata[6] = 0xA6000000U;
            // Group B: w1, w3, w5, w7 -> p85 (w7 wins)
            tx.waddr[1] = 85; tx.wdata[1] = 0xB1000000U;
            tx.waddr[3] = 85; tx.wdata[3] = 0xB3000000U;
            tx.waddr[5] = 85; tx.wdata[5] = 0xB5000000U;
            tx.waddr[7] = 85; tx.wdata[7] = 0xB7000000U;
            for (int i = 0; i < 6; ++i) {
                tx.raddr[i]     = (i % 2 == 0) ? 20 : 85;
                tx.raddr[i + 6] = (i % 2 == 0) ? 85 : 20;
            }
            tx_queue.push(tx);

            // Back-to-back overwrite chain on p85 over 8 consecutive cycles (w0..w7)
            for (uint32_t step = 0; step < static_cast<uint32_t>(kNumWritePorts); ++step) {
                PRF_INT_InTx b2b{};
                int wp        = static_cast<int>(step % kNumWritePorts);
                b2b.we        = static_cast<uint8_t>(1U << wp);
                b2b.waddr[wp] = 85;
                b2b.wdata[wp] = 0xC0000000U | (step << 16) | 0x85U;
                b2b.raddr.fill(85);
                b2b.desc = "B2B_OVERWRITE_CHAIN";
                tx_queue.push(b2b);
            }
            PRF_INT_InTx rd{};
            rd.we = 0;
            rd.raddr.fill(85);
            rd.desc = "B2B_CHAIN_COMMIT_VERIFY";
            tx_queue.push(rd);
        }

        // --------------------------------------------------------------------
        // Phase 6: Mid-Run 1-Cycle Synchronous Reset (with active writes on all 8 ports!)
        // --------------------------------------------------------------------
        {
            std::array<uint8_t, kNumWritePorts>  wa = {1, 2, 20, 40, 60, 80, 94, 95};
            std::array<uint32_t, kNumWritePorts> wd = {
                0xCAFE0001U, 0xCAFE0002U, 0xCAFE0020U, 0xCAFE0040U,
                0xCAFE0060U, 0xCAFE0080U, 0xCAFE0094U, 0xCAFE0095U
            };
            push_reset(1, kWeMask, wa, wd, "MID_RUN_1C_RST_WITH_WE");
            push_full_bank_sweep("POST_MID_RST_ZERO_SWEEP");
        }

        // --------------------------------------------------------------------
        // Phase 7: Seeded Weighted Constrained-Random & Stress Sequence
        // --------------------------------------------------------------------
        enum class RandCat {
            FULL_MIX,
            BYPASS_HEAVY,
            COLLISION_HEAVY,
            DOC_ERROR_OOR_P0,
            IDLE_READ_SYNC,
            MID_RESET
        };

        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::FULL_MIX, 35)
              .add(RandCat::BYPASS_HEAVY, 25)
              .add(RandCat::COLLISION_HEAVY, 20)
              .add(RandCat::DOC_ERROR_OOR_P0, 12)
              .add(RandCat::IDLE_READ_SYNC, 5)
              .add(RandCat::MID_RESET, 3);

        auto pick_data = [&]() -> uint32_t {
            if (rng.chance(30)) return rng.pick_one(dv::INT32_CORNERS);
            return rng.u32();
        };

        for (uint64_t step = 0; step < rand_len; ++step) {
            const RandCat cat = picker.pick(rng);
            if (cat == RandCat::MID_RESET) {
                int rcyc = rng.range_int(1, 2);
                std::array<uint8_t, kNumWritePorts>  wa{};
                std::array<uint32_t, kNumWritePorts> wd{};
                uint8_t we_rst = rng.chance(50) ? static_cast<uint8_t>(rng.range_u32(1, kWeMask)) : 0;
                for (int w = 0; w < kNumWritePorts; ++w) {
                    wa[w] = static_cast<uint8_t>(rng.range_u32(0, 127));
                    wd[w] = pick_data();
                }
                push_reset(rcyc, we_rst, wa, wd, "RAND_MID_RESET");
                continue;
            }

            PRF_INT_InTx tx{};
            if (cat == RandCat::FULL_MIX) {
                tx.desc = "RAND_FULL_MIX";
                tx.we   = static_cast<uint8_t>(rng.range_u32(0, kWeMask));
                for (int w = 0; w < kNumWritePorts; ++w) {
                    tx.waddr[w] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    tx.wdata[w] = pick_data();
                }
                for (int r = 0; r < kNumReadPorts; ++r) {
                    if (r >= kBankBStart && rng.chance(40)) {
                        tx.raddr[r] = tx.raddr[r - kBankBStart];  // bank symmetry probe
                    } else {
                        tx.raddr[r] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    }
                }
            } else if (cat == RandCat::BYPASS_HEAVY) {
                tx.desc = "RAND_BYPASS_HEAVY";
                tx.we   = static_cast<uint8_t>(rng.range_u32(1, kWeMask));
                std::vector<uint8_t> active_waddrs;
                for (int w = 0; w < kNumWritePorts; ++w) {
                    tx.waddr[w] = static_cast<uint8_t>(rng.range_u32(1, kEntries - 1));
                    tx.wdata[w] = pick_data();
                    if ((tx.we >> w) & 1U) active_waddrs.push_back(tx.waddr[w]);
                }
                for (int r = 0; r < kNumReadPorts; ++r) {
                    if (!active_waddrs.empty() && rng.chance(65)) {
                        tx.raddr[r] = rng.pick_one(active_waddrs);
                    } else {
                        tx.raddr[r] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    }
                }
            } else if (cat == RandCat::COLLISION_HEAVY) {
                tx.desc = "RAND_COLLISION_HEAVY";
                const int hot_n = rng.range_int(1, 3);
                std::vector<uint8_t> hot_regs;
                for (int h = 0; h < hot_n; ++h) {
                    hot_regs.push_back(static_cast<uint8_t>(rng.range_u32(1, kEntries - 1)));
                }
                tx.we = static_cast<uint8_t>(rng.range_u32(1, kWeMask));
                for (int w = 0; w < kNumWritePorts; ++w) {
                    tx.waddr[w] = rng.pick_one(hot_regs);
                    tx.wdata[w] = pick_data();
                }
                for (int r = 0; r < kNumReadPorts; ++r) {
                    tx.raddr[r] = rng.chance(80) ? rng.pick_one(hot_regs)
                                                 : static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                }
            } else if (cat == RandCat::DOC_ERROR_OOR_P0) {
                tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                tx.desc       = "RAND_DOC_ERR_OOR_P0";
                tx.we         = static_cast<uint8_t>(rng.range_u32(1, kWeMask));
                std::vector<uint8_t> bad_addrs;
                for (int w = 0; w < kNumWritePorts; ++w) {
                    if (rng.chance(60)) {
                        tx.waddr[w] = rng.chance(30) ? 0
                                                     : static_cast<uint8_t>(rng.range_u32(kEntries, 127));
                        bad_addrs.push_back(tx.waddr[w]);
                    } else {
                        tx.waddr[w] = static_cast<uint8_t>(rng.range_u32(1, kEntries - 1));
                    }
                    tx.wdata[w] = pick_data();
                }
                for (int r = 0; r < kNumReadPorts; ++r) {
                    if (!bad_addrs.empty() && rng.chance(55)) {
                        tx.raddr[r] = rng.pick_one(bad_addrs);
                    } else if (rng.chance(35)) {
                        tx.raddr[r] = static_cast<uint8_t>(rng.range_u32(kEntries, 127));
                    } else {
                        tx.raddr[r] = static_cast<uint8_t>(rng.range_u32(0, kEntries - 1));
                    }
                }
            } else {  // IDLE_READ_SYNC
                tx.desc = "RAND_IDLE_BANK_SYNC";
                tx.we   = 0;
                for (int w = 0; w < kNumWritePorts; ++w) {
                    tx.waddr[w] = static_cast<uint8_t>(rng.range_u32(0, 127));
                    tx.wdata[w] = pick_data();  // Non-zero wdata while we=0 must never leak!
                }
                for (int i = 0; i < kBankBStart; ++i) {
                    uint8_t ra      = static_cast<uint8_t>(rng.range_u32(0, 127));
                    tx.raddr[i]     = ra;
                    tx.raddr[i + 6] = ra;
                }
            }
            tx_queue.push(tx);
        }

        // Final full bank_a vs bank_b consistency sweep across all p0..p95
        push_full_bank_sweep("FINAL_FULL_BANK_SWEEP");
    }

    bool has_next() const { return !tx_queue.empty(); }

    PRF_INT_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Assigns monotonic seq_id and drives DUT input pins
// ============================================================================
class PRF_INT_Driver {
public:
    VPRF_INT_dv* dut;
    uint64_t     next_seq_id = 1;

    explicit PRF_INT_Driver(VPRF_INT_dv* d) : dut(d) {}

    PRF_INT_InTx drive(PRF_INT_InTx tx) {
        if (!tx.reset) {
            tx.seq_id = next_seq_id++;
        } else {
            tx.seq_id = 0;
        }
        dut->reset = tx.reset ? 1U : 0U;
        dut->raddr = pack_raddr(tx.raddr);
        dut->we    = tx.we & kWeMask;
        dut->waddr = pack_waddr(tx.waddr);
        dut->wdata = pack_wdata(tx.wdata);
        return tx;
    }
};

// ============================================================================
// 3. CHECKER / SCOREBOARD: Independent Spec-Derived Golden Model & Coverage
// ============================================================================
class PRF_INT_Checker {
public:
    std::array<uint32_t, kEntries>   golden_regs{};
    std::map<uint64_t, PRF_INT_InTx> pending_in;
    dv::CoverageCollector            cov;
    int                              total_checked = 0;
    int                              pass_count    = 0;
    int                              fail_count    = 0;
    int                              last_bypass_hits = 0;
    bool                             saw_initial_reset = false;
    bool                             saw_any_write     = false;

    std::array<bool, kEntries> seen_reg_write{};
    std::array<bool, kEntries> seen_reg_read_a{};
    std::array<bool, kEntries> seen_reg_read_b{};

    PRF_INT_Checker() {
        golden_regs.fill(0);
        seen_reg_write.fill(false);
        seen_reg_read_a.fill(false);
        seen_reg_read_b.fill(false);
        register_coverage_bins();
    }

    void register_coverage_bins() {
        cov.define("reset/initial", 1);
        cov.define("reset/mid_run", 1);
        cov.define("reset/with_active_we", 1);
        cov.define("storage/all_95_regs_written", 1);
        cov.define("storage/all_96_regs_read_bank_a", 1);
        cov.define("storage/all_96_regs_read_bank_b", 1);
        cov.define("bank_sync/same_addr_both_banks", 1);
        cov.define("bypass/no_bypass_when_we0", 1);
        cov.define("wcoll/all_8_ports", 1);
        cov.define("wcoll/disabled_hi_vs_enabled_lo", 1);
        cov.define("doc_err/write_p0_ignored", 1);
        cov.define("doc_err/bypass_p0_blocked", 1);
        cov.define("doc_err/read_oor_96", 1);
        cov.define("doc_err/read_oor_127", 1);
        cov.define("doc_err/read_oor_bank_a", 1);
        cov.define("doc_err/read_oor_bank_b", 1);
        cov.define("doc_err/write_oor_ignored", 1);
        cov.define("doc_err/bypass_oor_blocked", 1);
        cov.define("data/zero", 1);
        cov.define("data/all_ones", 1);
        cov.define("data/msb_set", 1);
        cov.define("data/lsb_only", 1);

        for (int w = 0; w < kNumWritePorts; ++w) {
            cov.define("we_port/w" + std::to_string(w), 1);
            for (int r = 0; r < kNumReadPorts; ++r) {
                cov.define("bypass_wx_rx/w" + std::to_string(w) + "__r" + std::to_string(r), 1);
            }
            for (int hi = w + 1; hi < kNumWritePorts; ++hi) {
                cov.define("wcoll/w" + std::to_string(w) + "_vs_w" + std::to_string(hi), 1);
            }
        }
    }

    void write_input(const PRF_INT_InTx& in_tx) { pending_in[in_tx.seq_id] = in_tx; }

    void on_reset_with_pins(const PRF_INT_InTx& in_tx) {
        pending_in.clear();
        golden_regs.fill(0);
        if (!saw_any_write) {
            saw_initial_reset = true;
            cov.hit("reset/initial");
        } else {
            cov.hit("reset/mid_run");
        }
        if (in_tx.we != 0) {
            cov.hit("reset/with_active_we");
        }
    }

    void on_reset() {
        pending_in.clear();
        golden_regs.fill(0);
    }

    std::string check_idle(const PRF_INT_InTx&, const PRF_INT_OutTx&, uint64_t) { return ""; }

    std::string write_output(const PRF_INT_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id="
                      << out_tx.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const PRF_INT_InTx in_tx = it->second;
        pending_in.erase(it);
        total_checked++;

        // --------------------------------------------------------------------
        // Step 1: Compute golden combinational rdata[0..11] from pre-posedge
        //         golden_regs + same-cycle 8-port bypass (highest w wins)
        // --------------------------------------------------------------------
        std::array<uint32_t, kNumReadPorts> exp_rdata{};
        int bypass_hits = 0;

        for (int r = 0; r < kNumReadPorts; ++r) {
            const uint8_t ra = in_tx.raddr[r];

            if (ra == 0) {
                exp_rdata[r] = 0U;
                for (int w = 0; w < kNumWritePorts; ++w) {
                    if (((in_tx.we >> w) & 1U) && in_tx.waddr[w] == 0) {
                        cov.hit("doc_err/bypass_p0_blocked");
                    }
                }
            } else if (ra >= kEntries) {
                exp_rdata[r] = 0U;
                if (ra == kEntries) cov.hit("doc_err/read_oor_96");
                if (ra == 127) cov.hit("doc_err/read_oor_127");
                if (r < kBankBStart) cov.hit("doc_err/read_oor_bank_a");
                else                 cov.hit("doc_err/read_oor_bank_b");
                for (int w = 0; w < kNumWritePorts; ++w) {
                    if (((in_tx.we >> w) & 1U) && in_tx.waddr[w] == ra) {
                        cov.hit("doc_err/bypass_oor_blocked");
                    }
                }
            } else {
                uint32_t val          = golden_regs[ra];
                int      winning_w    = -1;
                bool     disabled_hit = false;
                for (int w = 0; w < kNumWritePorts; ++w) {
                    if (in_tx.waddr[w] == ra) {
                        if ((in_tx.we >> w) & 1U) {
                            val       = in_tx.wdata[w];
                            winning_w = w;
                        } else {
                            disabled_hit = true;
                        }
                    }
                }
                exp_rdata[r] = val;
                if (winning_w >= 0) {
                    bypass_hits++;
                    cov.cross("bypass_wx_rx", "w" + std::to_string(winning_w),
                              "r" + std::to_string(r));
                } else if (disabled_hit) {
                    cov.hit("bypass/no_bypass_when_we0");
                }
            }

            if (ra < kEntries) {
                if (r < kBankBStart) seen_reg_read_a[ra] = true;
                else                 seen_reg_read_b[ra] = true;
            }
        }
        last_bypass_hits = bypass_hits;

        // Track bank-symmetry coverage (same address read simultaneously on bank_a & bank_b)
        for (int a = 0; a < kBankBStart; ++a) {
            for (int b = kBankBStart; b < kNumReadPorts; ++b) {
                if (in_tx.raddr[a] == in_tx.raddr[b] && in_tx.raddr[a] < kEntries) {
                    cov.hit("bank_sync/same_addr_both_banks");
                }
            }
        }

        // --------------------------------------------------------------------
        // Step 2: Compare all 12 read ports observed by passive OutMonitor
        // --------------------------------------------------------------------
        bool ok = true;
        std::ostringstream mismatch;
        for (int r = 0; r < kNumReadPorts; ++r) {
            if (out_tx.rdata[r] != exp_rdata[r]) {
                if (!ok) mismatch << "; ";
                ok = false;
                mismatch << "r" << r << "(p" << static_cast<unsigned>(in_tx.raddr[r])
                         << "):exp=" << dv::fmt_hex32(exp_rdata[r])
                         << " got=" << dv::fmt_hex32(out_tx.rdata[r]);
            }
        }

        // --------------------------------------------------------------------
        // Step 3: Record write-port, collision, & data coverage, then apply
        //         synchronous rising-edge write update to golden_regs
        // --------------------------------------------------------------------
        // Collision coverage across active/inactive write ports
        for (int lo = 0; lo < kNumWritePorts; ++lo) {
            if (!((in_tx.we >> lo) & 1U)) continue;
            const uint8_t wa_lo = in_tx.waddr[lo];
            if (wa_lo == 0 || wa_lo >= kEntries) continue;
            for (int hi = lo + 1; hi < kNumWritePorts; ++hi) {
                if (in_tx.waddr[hi] != wa_lo) continue;
                if ((in_tx.we >> hi) & 1U) {
                    cov.hit("wcoll/w" + std::to_string(lo) + "_vs_w" + std::to_string(hi));
                } else {
                    cov.hit("wcoll/disabled_hi_vs_enabled_lo");
                }
            }
        }
        if (in_tx.we == kWeMask) {
            bool all_same = (in_tx.waddr[0] >= 1 && in_tx.waddr[0] < kEntries);
            for (int w = 1; w < kNumWritePorts && all_same; ++w) {
                if (in_tx.waddr[w] != in_tx.waddr[0]) all_same = false;
            }
            if (all_same) cov.hit("wcoll/all_8_ports");
        }

        // Apply synchronous writes in ascending port order (highest w wins)
        for (int w = 0; w < kNumWritePorts; ++w) {
            if (!((in_tx.we >> w) & 1U)) continue;
            const uint8_t  wa = in_tx.waddr[w];
            const uint32_t wd = in_tx.wdata[w];
            if (wa == 0) {
                cov.hit("doc_err/write_p0_ignored");
            } else if (wa >= kEntries) {
                cov.hit("doc_err/write_oor_ignored");
            } else {
                golden_regs[wa]    = wd;
                seen_reg_write[wa] = true;
                saw_any_write      = true;
                cov.hit("we_port/w" + std::to_string(w));
                if (wd == 0x00000000U) cov.hit("data/zero");
                if (wd == 0xFFFFFFFFU) cov.hit("data/all_ones");
                if ((wd & 0x80000000U) != 0U) cov.hit("data/msb_set");
                if (wd == 0x00000001U) cov.hit("data/lsb_only");
            }
        }
        golden_regs[0] = 0U;  // Hardwired zero invariant

        if (ok) {
            pass_count++;
            return "PASS";
        }

        fail_count++;
        std::cerr << "[FAIL] Cycle " << out_tx.complete_cycle
                  << " SEQ#" << out_tx.seq_id
                  << " we=" << dv::fmt_hex8(in_tx.we)
                  << " | " << mismatch.str() << "\n";
        return "FAIL [" + mismatch.str() + "]";
    }

    void finalize_aggregate_coverage() {
        bool all_w = true;
        for (int i = 1; i < kEntries; ++i) {
            if (!seen_reg_write[i]) all_w = false;
        }
        if (all_w) cov.hit("storage/all_95_regs_written");

        bool all_ra = true, all_rb = true;
        for (int i = 0; i < kEntries; ++i) {
            if (!seen_reg_read_a[i]) all_ra = false;
            if (!seen_reg_read_b[i]) all_rb = false;
        }
        if (all_ra) cov.hit("storage/all_96_regs_read_bank_a");
        if (all_rb) cov.hit("storage/all_96_regs_read_bank_b");
    }
};

// ============================================================================
// 4. PASSIVE PIN ADAPTER (Strictly const VPRF_INT_dv* ONLY — zero Driver ref)
// ============================================================================
struct PRF_INT_PinAdapter {
    static bool is_reset(const VPRF_INT_dv* d) { return d->reset != 0; }

    // PRF_INT performs 12 combinational reads (plus 0..8 sync writes) every non-reset cycle
    static bool is_req_active(const VPRF_INT_dv* d) { return d->reset == 0; }

    static PRF_INT_InTx sample_in(const VPRF_INT_dv* d) {
        PRF_INT_InTx tx{};
        tx.reset = (d->reset != 0);
        tx.raddr = unpack_raddr(d->raddr);
        tx.we    = static_cast<uint8_t>(d->we & kWeMask);
        tx.waddr = unpack_waddr(d->waddr);
        tx.wdata = unpack_wdata(d->wdata);
        return tx;
    }

    static PRF_INT_OutTx sample_out(const VPRF_INT_dv* d) {
        PRF_INT_OutTx tx{};
        tx.rdata = unpack_rdata(d->rdata);
        return tx;
    }
};

using PRF_INT_Monitor =
    dv::SingleCycleMonitor<VPRF_INT_dv, PRF_INT_InTx, PRF_INT_OutTx, PRF_INT_PinAdapter>;

// ============================================================================
// Main Simulation Entry Point
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../PRF_INT.trace");
    dv::SimContext<VPRF_INT_dv> sim(opt.vcd_trace, "PRF_INT_waveform.vcd");

    PRF_INT_Generator gen;
    gen.generate(opt.seed, opt.len);
    PRF_INT_Driver    drv(sim.dut.get());
    PRF_INT_Monitor   mon(sim.dut.get());
    PRF_INT_Checker   chk;
    dv::CycleTraceLogger log;

    const std::string hdr =
        "   Cycle    |  SeqID   |  WE  | Byp |  R0(A)   | R0(A) Data |  R6(B)   | R6(B) Data | Event & Verdict";
    const std::string sep =
        "------------+----------+------+-----+----------+------------+----------+------------+------------------------------------";
    if (!log.open(opt.trace_file_path, "PRF_INT", opt.seed, hdr, sep, 124, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    // Main cycle-by-cycle loop:
    //   1. Driver sets DUT input pins for this cycle.
    //   2. Evaluate combinational paths BEFORE rising clock edge (clk = 0):
    //      verifies same-cycle bypass genuinely occurs combinationally before posedge!
    //   3. Passive monitor samples input & output pins (const VPRF_INT_dv* ONLY)
    //      and invokes independent Checker.
    //   4. Rising clock edge (clk = 1) commits synchronous reset / 8-port writes.
    while (gen.has_next()) {
        PRF_INT_InTx tx_to_drive = gen.next();
        drv.drive(tx_to_drive);

        // Combinational setup phase (clk = 0)
        sim.tick_negedge_only();

        // Passive pin-level observation (decoupled from Driver)
        PRF_INT_InTx  in_obs{};
        PRF_INT_OutTx out_obs{};
        std::string   verdict;
        mon.sample(sim.cycle, chk, in_obs, out_obs, verdict);
        if (in_obs.reset) {
            chk.on_reset_with_pins(in_obs);
        }

        // Cycle-collapsed aligned trace logging
        if (log.is_open()) {
            std::ostringstream cols;
            if (in_obs.reset) {
                cols << dv::fmt_seq_id(0, true) << "|"
                     << " " << dv::fmt_hex8(in_obs.we) << " |"
                     << fmt_byp_col(0, false) << "|"
                     << fmt_reg_col(0, false) << "|"
                     << "     -      |"
                     << fmt_reg_col(0, false) << "|"
                     << "     -      |";
                std::string rst_key = "RST_" + std::to_string(in_obs.we);
                std::string rst_evt = (in_obs.we != 0)
                                          ? "SYNC RESET asserted (we!=0 suppressed)"
                                          : "SYNC RESET asserted";
                log.log_row(sim.cycle, true, rst_key, cols.str(), rst_evt);
            } else {
                cols << dv::fmt_seq_id(in_obs.seq_id, false) << "|"
                     << " " << dv::fmt_hex8(in_obs.we) << " |"
                     << fmt_byp_col(chk.last_bypass_hits, true) << "|"
                     << fmt_reg_col(in_obs.raddr[0], true) << "|"
                     << " " << dv::fmt_hex32(out_obs.rdata[0]) << " |"
                     << fmt_reg_col(in_obs.raddr[kBankBStart], true) << "|"
                     << " " << dv::fmt_hex32(out_obs.rdata[kBankBStart]) << " |";
                log.log_row(sim.cycle, false, "", cols.str(), verdict);
            }
        }

        // Synchronous rising clock edge (clk = 1)
        sim.tick_posedge_only();
    }

    chk.finalize_aggregate_coverage();

    const std::string cov_summary =
        "Cov=" + std::to_string(chk.cov.covered_bins()) + "/" +
        std::to_string(chk.cov.total_bins()) + " bins";
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   cov_summary);

    chk.cov.write_json(opt.cov_out_path, "PRF_INT", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary("PRF_INT", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Execute/PRF_INT/PRF_INT.trace",
                         {{"Coverage Bins", cov_summary}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
