// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: CLINT_AXI (Top_Level)
// Location: verif/Top_Level/CLINT_AXI/CLINT_AXI_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Top_Level/CLINT_AXI.json)
//
// Architecture:
//   1. CLINT_AXI_Generator : Directed + Corner + Weighted Constrained-Random + GIGO
//   2. CLINT_AXI_Driver    : Drives AXI4 & reset pins, assigns seq_id
//   3. CLINT_AXI_InMonitor : Passive pin-level observer (const VCLINT_AXI_dv* only)
//   4. CLINT_AXI_OutMonitor: Passive pin-level observer (const VCLINT_AXI_dv* only)
//   5. CLINT_AXI_Checker   : Independent Golden Reference Model & Scoreboard
//   6. dv::CycleTraceLogger: Cycle-collapsed aligned .trace logger
// ============================================================================

#include "VCLINT_AXI_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

// ----------------------------------------------------------------------------
// CLINT Register Map Constants (from docs/rtl_docs_db/Top_Level/CLINT_AXI.json)
// ----------------------------------------------------------------------------
static constexpr uint32_t CLINT_BASE_ADDR    = 0x02000000U;
static constexpr uint32_t OFF_MSIP           = 0x0000U;
static constexpr uint32_t OFF_MTIMECMP_LO    = 0x4000U;
static constexpr uint32_t OFF_MTIMECMP_HI    = 0x4004U;
static constexpr uint32_t OFF_MTIME_LO       = 0xBFF8U;
static constexpr uint32_t OFF_MTIME_HI       = 0xBFFCU;
static constexpr uint64_t MTIMECMP_RESET_VAL = 0xFFFFFFFFFFFFFFFFULL;

// ----------------------------------------------------------------------------
// Transaction Types
// ----------------------------------------------------------------------------
enum class ClintOp : uint8_t {
    READ      = 0,
    WRITE     = 1,
    IDLE_WAIT = 2,
    RESET     = 3
};

struct CLINT_AXI_Stimulus {
    ClintOp               op         = ClintOp::READ;
    dv::NegPolicy         neg_policy = dv::NegPolicy::NORMAL;
    uint32_t              addr       = CLINT_BASE_ADDR;
    uint8_t               len        = 0;       // beats = len + 1
    uint8_t               size       = 2;       // 3'b010 = 4B
    uint8_t               burst      = 1;       // 2'b01 = INCR
    std::vector<uint32_t> wdata;
    std::vector<uint8_t>  wstrb;
    uint32_t              idle_cycles = 1;
    bool                  inject_backpressure = false;
    uint32_t              bp_mask     = 0;      // Bitmask for rready/bready/wvalid stalls
    std::string           desc;
};

struct CLINT_AXI_InTx {
    uint64_t              seq_id      = 0;
    uint64_t              start_cycle = 0;
    bool                  is_write    = false;
    uint32_t              addr        = 0;
    uint8_t               len         = 0;
    uint8_t               size        = 0;
    uint8_t               burst       = 0;
    std::vector<uint32_t> wdata;
    std::vector<uint8_t>  wstrb;
    dv::NegPolicy         neg_policy  = dv::NegPolicy::NORMAL;
};

struct CLINT_AXI_OutTx {
    uint64_t              seq_id         = 0;
    uint64_t              complete_cycle = 0;
    bool                  is_write       = false;
    std::vector<uint32_t> rdata;
    std::vector<uint8_t>  rresp;
    std::vector<uint8_t>  rlast;
    uint8_t               bresp          = 0;
    uint8_t               msip_irq       = 0;
    uint8_t               mtip_irq       = 0;
    uint64_t              mtime_out      = 0;
};

// ----------------------------------------------------------------------------
// 1. GENERATOR: Directed + Corner + Weighted Constrained-Random + GIGO
// ----------------------------------------------------------------------------
class CLINT_AXI_Generator {
public:
    std::queue<CLINT_AXI_Stimulus> tx_queue;

    void push_read(uint32_t offset, uint8_t len = 0, const std::string& desc = "READ",
                   dv::NegPolicy pol = dv::NegPolicy::NORMAL, bool bp = false, uint32_t bp_mask = 0) {
        CLINT_AXI_Stimulus s;
        s.op = ClintOp::READ;
        s.neg_policy = pol;
        s.addr = CLINT_BASE_ADDR + (offset & 0xFFFFU);
        s.len = len;
        s.size = 2;
        s.burst = 1;
        s.inject_backpressure = bp;
        s.bp_mask = bp_mask;
        s.desc = desc;
        tx_queue.push(s);
    }

    void push_write(uint32_t offset, const std::vector<uint32_t>& data, const std::vector<uint8_t>& strb,
                    const std::string& desc = "WRITE", dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                    bool bp = false, uint32_t bp_mask = 0) {
        CLINT_AXI_Stimulus s;
        s.op = ClintOp::WRITE;
        s.neg_policy = pol;
        s.addr = CLINT_BASE_ADDR + (offset & 0xFFFFU);
        s.len = static_cast<uint8_t>(data.size() - 1);
        s.size = 2;
        s.burst = 1;
        s.wdata = data;
        s.wstrb = strb;
        s.inject_backpressure = bp;
        s.bp_mask = bp_mask;
        s.desc = desc;
        tx_queue.push(s);
    }

    void push_idle(uint32_t cycles, const std::string& desc = "IDLE_WAIT") {
        CLINT_AXI_Stimulus s;
        s.op = ClintOp::IDLE_WAIT;
        s.idle_cycles = cycles;
        s.desc = desc;
        tx_queue.push(s);
    }

    void push_reset(uint32_t cycles, const std::string& desc = "SYNC_RESET") {
        CLINT_AXI_Stimulus s;
        s.op = ClintOp::RESET;
        s.idle_cycles = cycles;
        s.desc = desc;
        tx_queue.push(s);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(120, 240, len_override);

        // --- Phase 1: Directed Reset & Initial Register Values ---
        push_reset(3, "Initial Sync Reset");
        push_read(OFF_MSIP, 0, "Dir: Read msip post-reset");
        push_read(OFF_MTIMECMP_LO, 1, "Dir: 2-beat INCR read mtimecmp post-reset");
        push_read(OFF_MTIME_LO, 1, "Dir: 2-beat INCR read mtime post-reset");

        // --- Phase 2: Directed MSIP Tests (bit 0, upper bits ignored, wstrb masking) ---
        push_write(OFF_MSIP, {0x00000001U}, {0xFU}, "Dir: Write msip=1");
        push_read(OFF_MSIP, 0, "Dir: Read msip (expect 1)");
        push_write(OFF_MSIP, {0xFFFFFFFEU}, {0xFU}, "Dir: Write msip=0xFFFFFFFE (bit0=0)");
        push_read(OFF_MSIP, 0, "Dir: Read msip (expect 0)");
        push_write(OFF_MSIP, {0xFFFFFFFFU}, {0xEU}, "Dir: Write msip with wstrb=0xE (byte0 masked)");
        push_read(OFF_MSIP, 0, "Dir: Read msip (expect 0, byte0 masked)");
        push_write(OFF_MSIP, {0xFFFFFFFFU}, {0x1U}, "Dir: Write msip=1 with wstrb=0x1");
        push_read(OFF_MSIP, 0, "Dir: Read msip (expect 1)");
        push_write(OFF_MSIP, {0x00000000U}, {0x0U}, "Dir: Write msip=0 with wstrb=0x0 (ignored)");
        push_read(OFF_MSIP, 0, "Dir: Read msip (expect 1, wstrb=0 ignored)");
        push_write(OFF_MSIP, {0x00000000U}, {0xFU}, "Dir: Clear msip=0");

        // --- Phase 3: Directed MTIMECMP & MTIME Interrupt Threshold + 64-bit Carry ---
        // Set mtime = 0x0000_0000_FFFF_FFFA, mtimecmp = 0x0000_0001_0000_0002
        push_write(OFF_MTIME_LO, {0xFFFFFFFAU, 0x00000000U}, {0xFU, 0xFU}, "Dir: 2-beat write mtime near 32b rollover");
        push_write(OFF_MTIMECMP_LO, {0x00000002U, 0x00000001U}, {0xFU, 0xFU}, "Dir: 2-beat write mtimecmp across 32b boundary");
        push_idle(12, "Dir: Free-run mtime across 32b rollover & mtip_irq trigger");
        push_read(OFF_MTIME_LO, 1, "Dir: 2-beat read mtime post-rollover");
        // Clear mtip_irq by raising mtimecmp
        push_write(OFF_MTIMECMP_HI, {0xFFFFFFFFU}, {0xFU}, "Dir: Raise mtimecmp_hi to clear mtip_irq");
        push_write(OFF_MTIMECMP_LO, {0xFFFFFFFFU}, {0xFU}, "Dir: Restore mtimecmp_lo");

        // --- Phase 4: Directed Partial-Byte wstrb on mtimecmp & mtime ---
        push_write(OFF_MTIMECMP_LO, {0x12345678U}, {0x5U}, "Dir: Partial wstrb=0x5 on mtimecmp_lo");
        push_read(OFF_MTIMECMP_LO, 0, "Dir: Read mtimecmp_lo after wstrb=0x5");
        push_write(OFF_MTIME_LO, {0x00000010U}, {0x1U}, "Dir: Partial wstrb=0x1 on mtime_lo");
        push_read(OFF_MTIME_LO, 0, "Dir: Read mtime_lo after partial write");

        // --- Phase 5: Directed Unmapped Offsets (RAZ/WI with OKAY) & Backpressure ---
        push_write(0x0004U, {0xDEADBEEFU}, {0xFU}, "Dir: Write unmapped +0x0004 (WI)", dv::NegPolicy::DOC_ERROR);
        push_read(0x0004U, 0, "Dir: Read unmapped +0x0004 (RAZ)", dv::NegPolicy::DOC_ERROR);
        push_read(0x4008U, 3, "Dir: 4-beat INCR read unmapped +0x4008", dv::NegPolicy::DOC_ERROR, true, 0x5U);
        push_write(OFF_MTIMECMP_LO, {0xCAFEBABEU, 0x00000000U}, {0xFU, 0xFU},
                   "Dir: 2-beat write mtimecmp with AXI backpressure", dv::NegPolicy::NORMAL, true, 0xAU);
        push_read(OFF_MTIMECMP_LO, 1, "Dir: 2-beat read mtimecmp with rready stalls", dv::NegPolicy::NORMAL, true, 0x3U);

        // --- Phase 6: Weighted Constrained-Random + Corner + Negative/GIGO Bank ---
        enum class RandCat {
            REG_READ,
            REG_WRITE,
            BURST_READ,
            BURST_WRITE,
            UNMAPPED_RW,
            WSTRB_ZERO,
            IDLE_BUBBLE,
            MID_RESET
        };
        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::REG_READ,    22)
              .add(RandCat::REG_WRITE,   22)
              .add(RandCat::BURST_READ,  14)
              .add(RandCat::BURST_WRITE, 14)
              .add(RandCat::UNMAPPED_RW, 10)
              .add(RandCat::WSTRB_ZERO,   6)
              .add(RandCat::IDLE_BUBBLE,  9)
              .add(RandCat::MID_RESET,    3);

        static const std::array<uint32_t, 5> VALID_OFFSETS = {
            OFF_MSIP, OFF_MTIMECMP_LO, OFF_MTIMECMP_HI, OFF_MTIME_LO, OFF_MTIME_HI
        };

        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat cat = picker.pick(rng);
            bool bp = rng.chance(30);
            uint32_t bp_mask = rng.u32();

            switch (cat) {
                case RandCat::REG_READ: {
                    uint32_t off = rng.pick_one(VALID_OFFSETS);
                    push_read(off, 0, "Rand: Single read", dv::NegPolicy::NORMAL, bp, bp_mask);
                    break;
                }
                case RandCat::REG_WRITE: {
                    uint32_t off = rng.pick_one(VALID_OFFSETS);
                    uint32_t val = rng.chance(35) ? rng.pick_one(dv::INT32_CORNERS) : rng.u32();
                    uint8_t strb = static_cast<uint8_t>(rng.range_u32(1, 15));
                    push_write(off, {val}, {strb}, "Rand: Single write", dv::NegPolicy::NORMAL, bp, bp_mask);
                    break;
                }
                case RandCat::BURST_READ: {
                    uint32_t base = rng.chance(50) ? OFF_MTIMECMP_LO : OFF_MTIME_LO;
                    uint8_t len = static_cast<uint8_t>(rng.range_u32(1, 3));
                    push_read(base, len, "Rand: INCR burst read", dv::NegPolicy::NORMAL, bp, bp_mask);
                    break;
                }
                case RandCat::BURST_WRITE: {
                    uint32_t base = rng.chance(50) ? OFF_MTIMECMP_LO : OFF_MTIME_LO;
                    uint8_t len = static_cast<uint8_t>(rng.range_u32(1, 2));
                    std::vector<uint32_t> wd(len + 1);
                    std::vector<uint8_t> ws(len + 1);
                    for (uint8_t b = 0; b <= len; ++b) {
                        wd[b] = rng.chance(30) ? rng.pick_one(dv::INT32_CORNERS) : rng.u32();
                        ws[b] = static_cast<uint8_t>(rng.range_u32(0, 15));
                    }
                    push_write(base, wd, ws, "Rand: INCR burst write", dv::NegPolicy::NORMAL, bp, bp_mask);
                    break;
                }
                case RandCat::UNMAPPED_RW: {
                    uint32_t off = (rng.range_u32(0, 0x3FFFU) << 2);
                    // Avoid mapped offsets if hit by chance
                    if (off == OFF_MSIP || off == OFF_MTIMECMP_LO || off == OFF_MTIMECMP_HI ||
                        off == OFF_MTIME_LO || off == OFF_MTIME_HI) {
                        off = 0x1234U;
                    }
                    if (rng.chance(50)) {
                        push_read(off, 0, "Rand: Unmapped read (RAZ)", dv::NegPolicy::DOC_ERROR, bp, bp_mask);
                    } else {
                        push_write(off, {rng.u32()}, {0xFU}, "Rand: Unmapped write (WI)", dv::NegPolicy::DOC_ERROR, bp, bp_mask);
                    }
                    break;
                }
                case RandCat::WSTRB_ZERO: {
                    uint32_t off = rng.pick_one(VALID_OFFSETS);
                    push_write(off, {rng.u32()}, {0x0U}, "Rand: wstrb=0 write (ignored)", dv::NegPolicy::DOC_ERROR, bp, bp_mask);
                    break;
                }
                case RandCat::IDLE_BUBBLE: {
                    push_idle(rng.range_u32(1, 8), "Rand: Idle mtime free-run");
                    break;
                }
                case RandCat::MID_RESET: {
                    push_reset(rng.range_u32(1, 3), "Rand: Mid-test sync reset");
                    break;
                }
            }
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    CLINT_AXI_Stimulus next() {
        auto s = tx_queue.front();
        tx_queue.pop();
        return s;
    }
};

// ----------------------------------------------------------------------------
// 2. CHECKER / SCOREBOARD (Independent Golden Reference Model from Spec)
// ----------------------------------------------------------------------------
class CLINT_AXI_Checker {
public:
    // Golden architectural state (reset values per CLINT_AXI.json)
    uint8_t  gold_msip     = 0;
    uint64_t gold_mtime    = 0;
    uint64_t gold_mtimecmp = MTIMECMP_RESET_VAL;

    std::map<uint64_t, CLINT_AXI_InTx> pending_in;
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;

    static uint32_t apply_wstrb(uint32_t old_val, uint32_t wdata, uint8_t wstrb) {
        uint32_t res = old_val;
        for (int b = 0; b < 4; ++b) {
            if ((wstrb >> b) & 1U) {
                uint32_t mask = 0xFFU << (b * 8);
                res = (res & ~mask) | (wdata & mask);
            }
        }
        return res;
    }

    uint32_t golden_read_word(uint32_t addr) const {
        uint32_t off = addr & 0xFFFCU;
        switch (off) {
            case OFF_MSIP:        return static_cast<uint32_t>(gold_msip & 1U);
            case OFF_MTIMECMP_LO: return static_cast<uint32_t>(gold_mtimecmp & 0xFFFFFFFFULL);
            case OFF_MTIMECMP_HI: return static_cast<uint32_t>(gold_mtimecmp >> 32);
            case OFF_MTIME_LO:    return static_cast<uint32_t>(gold_mtime & 0xFFFFFFFFULL);
            case OFF_MTIME_HI:    return static_cast<uint32_t>(gold_mtime >> 32);
            default:              return 0U;  // RAZ
        }
    }

    void step_cycle(bool reset,
                    bool write_beat_fire,
                    uint32_t write_addr,
                    uint32_t write_data,
                    uint8_t write_strb) {
        if (reset) {
            gold_msip     = 0;
            gold_mtime    = 0;
            gold_mtimecmp = MTIMECMP_RESET_VAL;
            return;
        }

        // Spec: "mtime_q increments by 1 every non-reset clock cycle;
        // an AXI write to 0xBFF8/0xBFFC overrides the written bytes of mtime_q on that cycle."
        gold_mtime += 1ULL;

        if (write_beat_fire && (write_strb & 0xFU) != 0) {
            uint32_t off = write_addr & 0xFFFCU;
            switch (off) {
                case OFF_MSIP:
                    if (write_strb & 0x1U) {
                        gold_msip = static_cast<uint8_t>(write_data & 0x1U);
                    }
                    break;
                case OFF_MTIMECMP_LO: {
                    uint32_t lo = apply_wstrb(static_cast<uint32_t>(gold_mtimecmp & 0xFFFFFFFFULL),
                                              write_data, write_strb);
                    gold_mtimecmp = (gold_mtimecmp & 0xFFFFFFFF00000000ULL) | static_cast<uint64_t>(lo);
                    break;
                }
                case OFF_MTIMECMP_HI: {
                    uint32_t hi = apply_wstrb(static_cast<uint32_t>(gold_mtimecmp >> 32),
                                              write_data, write_strb);
                    gold_mtimecmp = (gold_mtimecmp & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(hi) << 32);
                    break;
                }
                case OFF_MTIME_LO: {
                    uint32_t lo = apply_wstrb(static_cast<uint32_t>(gold_mtime & 0xFFFFFFFFULL),
                                              write_data, write_strb);
                    gold_mtime = (gold_mtime & 0xFFFFFFFF00000000ULL) | static_cast<uint64_t>(lo);
                    break;
                }
                case OFF_MTIME_HI: {
                    uint32_t hi = apply_wstrb(static_cast<uint32_t>(gold_mtime >> 32),
                                              write_data, write_strb);
                    gold_mtime = (gold_mtime & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(hi) << 32);
                    break;
                }
                default:
                    // Unmapped offsets: WI (Write Ignored)
                    break;
            }
        }
    }

    std::string check_continuous_outputs(uint64_t cycle,
                                         uint8_t dut_msip_irq,
                                         uint8_t dut_mtip_irq,
                                         uint64_t dut_mtime_out) {
        uint8_t exp_msip = gold_msip & 1U;
        uint8_t exp_mtip = (gold_mtime >= gold_mtimecmp) ? 1U : 0U;
        if (dut_msip_irq != exp_msip || dut_mtip_irq != exp_mtip || dut_mtime_out != gold_mtime) {
            fail_count++;
            total_checked++;
            std::ostringstream oss;
            oss << "FAIL [Cycle " << cycle << " Continuous Outputs: "
                << "exp(msip=" << (int)exp_msip << ", mtip=" << (int)exp_mtip
                << ", mtime=" << dv::fmt_hex64(gold_mtime) << ") != "
                << "got(msip=" << (int)dut_msip_irq << ", mtip=" << (int)dut_mtip_irq
                << ", mtime=" << dv::fmt_hex64(dut_mtime_out) << ")]";
            return oss.str();
        }
        return "";
    }

    void write_input(const CLINT_AXI_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    void on_reset() {
        pending_in.clear();
    }

    std::string check_read_beat(uint64_t seq_id,
                                uint8_t beat_idx,
                                uint32_t beat_addr,
                                uint32_t dut_rdata,
                                uint8_t dut_rresp,
                                uint8_t dut_rlast,
                                uint8_t expected_rlast) {
        total_checked++;
        uint32_t exp_rdata = golden_read_word(beat_addr);
        bool ok = (dut_rdata == exp_rdata) && (dut_rresp == 0) && (dut_rlast == expected_rlast);
        if (ok) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [SEQ#" << std::setw(4) << std::setfill('0') << seq_id
            << " RBEAT#" << (int)beat_idx
            << " addr=" << dv::fmt_hex32(beat_addr)
            << " exp_rdata=" << dv::fmt_hex32(exp_rdata)
            << " got_rdata=" << dv::fmt_hex32(dut_rdata)
            << " exp_rresp=0 got_rresp=" << (int)dut_rresp
            << " exp_rlast=" << (int)expected_rlast << " got_rlast=" << (int)dut_rlast << "]";
        return oss.str();
    }

    std::string write_output(const CLINT_AXI_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            total_checked++;
            return "FAIL [Unknown SeqID]";
        }
        const auto in_tx = it->second;
        pending_in.erase(it);

        if (in_tx.is_write) {
            total_checked++;
            if (out_tx.bresp == 0) {
                pass_count++;
                return "PASS";
            }
            fail_count++;
            std::ostringstream oss;
            oss << "FAIL [Write BRESP exp=0 got=" << (int)out_tx.bresp << "]";
            return oss.str();
        }
        // Read beats already checked individually; confirm beat count matches
        total_checked++;
        if (out_tx.rdata.size() == static_cast<size_t>(in_tx.len) + 1U) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        return "FAIL [Read beat count mismatch]";
    }
};

// ----------------------------------------------------------------------------
// 3. PASSIVE PIN-LEVEL MONITORS (Strictly const VCLINT_AXI_dv* ONLY)
// ----------------------------------------------------------------------------
class CLINT_AXI_InMonitor {
public:
    uint64_t next_seq_id = 1;

    // Active read/write channel tracking solely from DUT pins
    bool     r_active    = false;
    uint64_t r_seq_id    = 0;
    uint32_t r_cur_addr  = 0;
    uint8_t  r_len       = 0;
    uint8_t  r_beat      = 0;

    bool     w_active    = false;
    uint64_t w_seq_id    = 0;
    uint32_t w_cur_addr  = 0;
    uint8_t  w_len       = 0;
    uint8_t  w_beat      = 0;
    CLINT_AXI_InTx w_tx_buf{};

    // Snapshot of last cycle's write beat for Checker's golden mtime/reg update
    bool     last_w_fire = false;
    uint32_t last_w_addr = 0;
    uint32_t last_w_data = 0;
    uint8_t  last_w_strb = 0;

    void on_reset(CLINT_AXI_Checker& chk) {
        r_active = false;
        w_active = false;
        last_w_fire = false;
        chk.on_reset();
    }

    void sample_pre_edge(const VCLINT_AXI_dv* dut, uint64_t cycle, CLINT_AXI_Checker& chk) {
        last_w_fire = false;

        if (dut->reset) {
            on_reset(chk);
            return;
        }

        // Read Address handshake
        if (dut->bus_arvalid && dut->bus_arready) {
            CLINT_AXI_InTx tx;
            tx.seq_id      = next_seq_id++;
            tx.start_cycle = cycle;
            tx.is_write    = false;
            tx.addr        = dut->bus_araddr;
            tx.len         = dut->bus_arlen;
            tx.size        = dut->bus_arsize;
            tx.burst       = dut->bus_arburst;
            chk.write_input(tx);

            r_active   = true;
            r_seq_id   = tx.seq_id;
            r_cur_addr = dut->bus_araddr;
            r_len      = dut->bus_arlen;
            r_beat     = 0;
        }

        // Write Address handshake
        if (dut->bus_awvalid && dut->bus_awready) {
            w_tx_buf = CLINT_AXI_InTx{};
            w_tx_buf.seq_id      = next_seq_id++;
            w_tx_buf.start_cycle = cycle;
            w_tx_buf.is_write    = true;
            w_tx_buf.addr        = dut->bus_awaddr;
            w_tx_buf.len         = dut->bus_awlen;
            w_tx_buf.size        = dut->bus_awsize;
            w_tx_buf.burst       = dut->bus_awburst;

            w_active   = true;
            w_seq_id   = w_tx_buf.seq_id;
            w_cur_addr = dut->bus_awaddr;
            w_len      = dut->bus_awlen;
            w_beat     = 0;
        }

        // Write Data handshake
        if (w_active && dut->bus_wvalid && dut->bus_wready) {
            last_w_fire = true;
            last_w_addr = w_cur_addr;
            last_w_data = dut->bus_wdata;
            last_w_strb = dut->bus_wstrb & 0xFU;

            w_tx_buf.wdata.push_back(dut->bus_wdata);
            w_tx_buf.wstrb.push_back(dut->bus_wstrb & 0xFU);

            if (dut->bus_wlast) {
                chk.write_input(w_tx_buf);
            } else {
                w_cur_addr += 4U;
                w_beat++;
            }
        }
    }
};

class CLINT_AXI_OutMonitor {
public:
    CLINT_AXI_OutTx r_out_buf{};
    std::string     last_event_verdict;
    bool            had_event_this_cycle = false;
    uint64_t        active_seq_id        = 0;
    std::string     bus_op_str           = "-";
    std::string     addr_str             = "-";
    std::string     data_str             = "-";

    void sample_pre_edge(const VCLINT_AXI_dv* dut,
                         uint64_t cycle,
                         CLINT_AXI_InMonitor& in_mon,
                         CLINT_AXI_Checker& chk,
                         dv::CoverageCollector& cov) {
        had_event_this_cycle = false;
        last_event_verdict.clear();
        active_seq_id = 0;
        bus_op_str    = "-";
        addr_str      = "-";
        data_str      = "-";

        if (dut->reset) {
            r_out_buf = CLINT_AXI_OutTx{};
            return;
        }

        // Read Data handshake (combinational rdata/rlast/rresp valid before posedge)
        if (in_mon.r_active && dut->bus_rvalid && dut->bus_rready) {
            if (in_mon.r_beat == 0) {
                r_out_buf = CLINT_AXI_OutTx{};
                r_out_buf.seq_id   = in_mon.r_seq_id;
                r_out_buf.is_write = false;
            }
            uint8_t exp_rlast = (in_mon.r_beat == in_mon.r_len) ? 1U : 0U;
            std::string beat_v = chk.check_read_beat(
                in_mon.r_seq_id, in_mon.r_beat, in_mon.r_cur_addr,
                dut->bus_rdata, dut->bus_rresp & 0x3U, dut->bus_rlast & 0x1U, exp_rlast);

            r_out_buf.rdata.push_back(dut->bus_rdata);
            r_out_buf.rresp.push_back(dut->bus_rresp & 0x3U);
            r_out_buf.rlast.push_back(dut->bus_rlast & 0x1U);

            cov.hit("axi_read_beat");
            if (in_mon.r_len > 0) cov.hit("axi_read_burst");

            active_seq_id = in_mon.r_seq_id;
            bus_op_str    = "R_BEAT";
            addr_str      = dv::fmt_hex32(in_mon.r_cur_addr);
            data_str      = dv::fmt_hex32(dut->bus_rdata);
            had_event_this_cycle = true;

            if (dut->bus_rlast) {
                r_out_buf.complete_cycle = cycle;
                std::string tx_v = chk.write_output(r_out_buf);
                last_event_verdict = (beat_v == "PASS") ? tx_v : beat_v;
                in_mon.r_active = false;
            } else {
                last_event_verdict = beat_v;
                in_mon.r_cur_addr += 4U;
                in_mon.r_beat++;
            }
        }

        // Write Response handshake
        if (in_mon.w_active && dut->bus_bvalid && dut->bus_bready) {
            CLINT_AXI_OutTx w_out;
            w_out.seq_id         = in_mon.w_seq_id;
            w_out.complete_cycle = cycle;
            w_out.is_write       = true;
            w_out.bresp          = dut->bus_bresp & 0x3U;

            cov.hit("axi_write_resp");
            if (in_mon.w_len > 0) cov.hit("axi_write_burst");

            last_event_verdict   = chk.write_output(w_out);
            active_seq_id        = in_mon.w_seq_id;
            bus_op_str           = "B_RESP";
            addr_str             = dv::fmt_hex32(in_mon.w_tx_buf.addr);
            data_str             = dv::fmt_hex32(in_mon.w_tx_buf.wdata.empty() ? 0U : in_mon.w_tx_buf.wdata[0]);
            had_event_this_cycle = true;
            in_mon.w_active      = false;
        }
    }

    void sample_post_edge(const VCLINT_AXI_dv* dut,
                          uint64_t cycle,
                          const CLINT_AXI_InMonitor& in_mon,
                          CLINT_AXI_Checker& chk,
                          dv::CoverageCollector& cov,
                          dv::CycleTraceLogger& logger) {
        // Step Checker golden model for this rising edge
        chk.step_cycle(dut->reset != 0,
                       in_mon.last_w_fire,
                       in_mon.last_w_addr,
                       in_mon.last_w_data,
                       in_mon.last_w_strb);

        std::string cont_v = chk.check_continuous_outputs(
            cycle, dut->msip_irq & 1U, dut->mtip_irq & 1U, dut->mtime_out);

        if (dut->msip_irq) cov.hit("msip_irq_high");
        if (dut->mtip_irq) cov.hit("mtip_irq_high");

        std::string verdict = !cont_v.empty() ? cont_v
                            : (had_event_this_cycle ? last_event_verdict : "OK");
        bool is_fail = dv::CycleTraceLogger::is_fail_verdict(verdict);

        std::ostringstream cols;
        if (dut->reset) {
            cols << "   RESET  |     -    |     -      |         -          | "
                 << (int)(dut->msip_irq & 1U) << " | " << (int)(dut->mtip_irq & 1U)
                 << " | " << dv::fmt_hex64(dut->mtime_out) << " |";
            logger.log_row(cycle, !is_fail, "RESET", cols.str(),
                           is_fail ? verdict : "DUT Reset asserted");
            return;
        }

        std::string seq_s = (active_seq_id > 0) ? dv::fmt_seq_id(active_seq_id, false) : "   IDLE  ";
        cols << " " << std::setw(8) << std::left << seq_s
             << " | " << std::setw(8) << std::left << bus_op_str
             << " | " << std::setw(10) << std::left << addr_str
             << " | " << std::setw(18) << std::left << data_str
             << " | " << (int)(dut->msip_irq & 1U)
             << " | " << (int)(dut->mtip_irq & 1U)
             << " | " << dv::fmt_hex64(dut->mtime_out) << " |";

        bool collapsible = !had_event_this_cycle && !is_fail;
        std::string collapse_key = collapsible ? ("IDLE_" + std::to_string(dut->msip_irq) + "_" + std::to_string(dut->mtip_irq)) : "";
        std::string ev_str = is_fail ? verdict
                           : (had_event_this_cycle ? dv::CycleTraceLogger::strip_pass_details(verdict)
                                                   : "mtime_q++");
        logger.log_row(cycle, collapsible, collapse_key, cols.str(), ev_str);
    }
};

// ----------------------------------------------------------------------------
// 4. DRIVER: Drives DUT Input Pins & Executes One Clock Edge per Step
// ----------------------------------------------------------------------------
class CLINT_AXI_Driver {
public:
    static void clear_bus_inputs(VCLINT_AXI_dv* dut) {
        dut->bus_araddr  = 0;
        dut->bus_arlen   = 0;
        dut->bus_arsize  = 2;
        dut->bus_arburst = 1;
        dut->bus_arvalid = 0;
        dut->bus_rready  = 0;
        dut->bus_awaddr  = 0;
        dut->bus_awlen   = 0;
        dut->bus_awsize  = 2;
        dut->bus_awburst = 1;
        dut->bus_awvalid = 0;
        dut->bus_wdata   = 0;
        dut->bus_wstrb   = 0;
        dut->bus_wlast   = 0;
        dut->bus_wvalid  = 0;
        dut->bus_bready  = 0;
    }

    template <typename StepFn>
    void drive_stimulus(VCLINT_AXI_dv* dut, const CLINT_AXI_Stimulus& stim, StepFn&& step_cycle) {
        clear_bus_inputs(dut);

        if (stim.op == ClintOp::RESET) {
            dut->reset = 1;
            for (uint32_t c = 0; c < stim.idle_cycles; ++c) {
                step_cycle();
            }
            dut->reset = 0;
            return;
        }

        dut->reset = 0;

        if (stim.op == ClintOp::IDLE_WAIT) {
            for (uint32_t c = 0; c < stim.idle_cycles; ++c) {
                step_cycle();
            }
            return;
        }

        if (stim.op == ClintOp::READ) {
            // AR phase
            dut->bus_araddr  = stim.addr;
            dut->bus_arlen   = stim.len;
            dut->bus_arsize  = stim.size;
            dut->bus_arburst = stim.burst;
            dut->bus_arvalid = 1;
            do {
                step_cycle();
            } while (!ar_accepted_last);
            dut->bus_arvalid = 0;

            // R phase
            uint8_t beats = 0;
            uint32_t bp_idx = 0;
            while (beats <= stim.len) {
                bool stall = stim.inject_backpressure && (((stim.bp_mask >> (bp_idx & 31U)) & 1U) != 0) && (bp_idx < 6);
                dut->bus_rready = stall ? 0 : 1;
                bp_idx++;
                step_cycle();
                if (r_accepted_last) {
                    beats++;
                }
            }
            dut->bus_rready = 0;
            return;
        }

        if (stim.op == ClintOp::WRITE) {
            // AW phase
            dut->bus_awaddr  = stim.addr;
            dut->bus_awlen   = stim.len;
            dut->bus_awsize  = stim.size;
            dut->bus_awburst = stim.burst;
            dut->bus_awvalid = 1;
            do {
                step_cycle();
            } while (!aw_accepted_last);
            dut->bus_awvalid = 0;

            // W phase
            uint8_t beat = 0;
            uint32_t bp_idx = 0;
            while (beat <= stim.len) {
                bool stall = stim.inject_backpressure && (((stim.bp_mask >> (bp_idx & 31U)) & 1U) != 0) && (bp_idx < 6);
                dut->bus_wdata  = stim.wdata[beat];
                dut->bus_wstrb  = stim.wstrb[beat];
                dut->bus_wlast  = (beat == stim.len) ? 1 : 0;
                dut->bus_wvalid = stall ? 0 : 1;
                bp_idx++;
                step_cycle();
                if (w_accepted_last) {
                    beat++;
                }
            }
            dut->bus_wvalid = 0;
            dut->bus_wlast  = 0;

            // B phase
            bp_idx = 0;
            while (true) {
                bool stall = stim.inject_backpressure && (((stim.bp_mask >> (bp_idx & 31U)) & 1U) != 0) && (bp_idx < 4);
                dut->bus_bready = stall ? 0 : 1;
                bp_idx++;
                step_cycle();
                if (b_accepted_last) break;
            }
            dut->bus_bready = 0;
        }
    }

    // Updated by main loop from pre-edge pin state (mirrors AXI handshake completion)
    bool ar_accepted_last = false;
    bool r_accepted_last  = false;
    bool aw_accepted_last = false;
    bool w_accepted_last  = false;
    bool b_accepted_last  = false;
};

// ----------------------------------------------------------------------------
// Main Simulation Entry Point
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    dv::DvCliOptions opt = dv::parse_dv_cli(argc, argv, "verif/Top_Level/CLINT_AXI/CLINT_AXI.trace");
    dv::SimContext<VCLINT_AXI_dv> sim(opt.vcd_trace, "CLINT_AXI_waveform.vcd");

    dv::CycleTraceLogger logger;
    const std::string col_hdr =
        "    Cycle   |  SeqID   |  BusOp   |    Addr    |        Data        | M | T |     mtime_out      | Event & Verdict";
    const std::string col_sep =
        "------------+----------+----------+------------+--------------------+---+---+--------------------+--------------------------------";
    logger.open(opt.trace_file_path, "CLINT_AXI", opt.seed, col_hdr, col_sep, 128, 10);

    CLINT_AXI_Generator  gen;
    CLINT_AXI_Driver     drv;
    CLINT_AXI_InMonitor  in_mon;
    CLINT_AXI_OutMonitor out_mon;
    CLINT_AXI_Checker    chk;

    dv::CoverageCollector cov;
    for (const auto* b : {"axi_read_beat", "axi_read_burst", "axi_write_resp",
                          "axi_write_burst", "msip_irq_high", "mtip_irq_high"}) {
        cov.define(b);
    }

    gen.generate(opt.seed, opt.len);

    auto step_one_cycle = [&]() {
        uint64_t cur_cyc = sim.cycle;
        sim.tick_negedge_only();

        // Record pre-edge handshakes for Driver loop control
        drv.ar_accepted_last = (sim.dut->bus_arvalid && sim.dut->bus_arready);
        drv.r_accepted_last  = (sim.dut->bus_rvalid  && sim.dut->bus_rready);
        drv.aw_accepted_last = (sim.dut->bus_awvalid && sim.dut->bus_awready);
        drv.w_accepted_last  = (sim.dut->bus_wvalid  && sim.dut->bus_wready);
        drv.b_accepted_last  = (sim.dut->bus_bvalid  && sim.dut->bus_bready);

        in_mon.sample_pre_edge(sim.dut.get(), cur_cyc, chk);
        out_mon.sample_pre_edge(sim.dut.get(), cur_cyc, in_mon, chk, cov);

        sim.tick_posedge_only();
        out_mon.sample_post_edge(sim.dut.get(), cur_cyc, in_mon, chk, cov, logger);
    };

    while (gen.has_next()) {
        CLINT_AXI_Stimulus stim = gen.next();
        drv.drive_stimulus(sim.dut.get(), stim, step_one_cycle);
    }

    // Drain a few idle cycles at the end
    CLINT_AXI_Stimulus drain;
    drain.op = ClintOp::IDLE_WAIT;
    drain.idle_cycles = 4;
    drv.drive_stimulus(sim.dut.get(), drain, step_one_cycle);

    logger.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    if (!opt.cov_out_path.empty()) {
        cov.write_json(opt.cov_out_path, "CLINT_AXI", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    }

    dv::print_dv_summary("CLINT_AXI", opt.seed, sim.cycle,
                         chk.total_checked, chk.pass_count, chk.fail_count,
                         opt.trace_file_path);
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
