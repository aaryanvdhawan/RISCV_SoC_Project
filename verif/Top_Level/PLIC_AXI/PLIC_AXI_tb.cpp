// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: PLIC_AXI (Top_Level)
// Location: verif/Top_Level/PLIC_AXI/PLIC_AXI_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Top_Level/PLIC_AXI.json)
//
// Architecture:
//   1. PLIC_AXI_Generator : Directed + Corner + Weighted Constrained-Random + GIGO
//   2. PLIC_AXI_Driver    : Assigns seq_id, drives AXI4 & irq_src pins
//   3. PLIC_AXI_InMonitor / PLIC_AXI_OutMonitor : Passive const VPLIC_AXI_dv* observers
//   4. PLIC_AXI_Checker   : Independent Golden Reference Model & Scoreboard
//   5. CycleTraceLogger   : Cycle-collapsed aligned .trace output
//   6. CoverageCollector  : Black-box functional coverage bins (--cov-out)
// ============================================================================

#include "VPLIC_AXI_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

static constexpr int NUM_SOURCES = 8;
static constexpr uint32_t PLIC_BASE = 0x0C000000U;

// ============================================================================
// 1. Stimulus Command & Transaction Definitions
// ============================================================================
enum class StimKind : uint8_t {
    RESET,
    WRITE,
    READ,
    SET_IRQ,
    WAIT
};

struct PLIC_Stimulus {
    uint64_t            seq_id      = 0;
    StimKind            kind        = StimKind::WAIT;
    dv::NegPolicy       neg_policy  = dv::NegPolicy::NORMAL;
    std::string         desc;
    uint32_t            addr        = 0;
    uint8_t             len         = 0;     // AXI4 arlen/awlen (beats - 1)
    std::vector<uint32_t> wdata;
    std::vector<uint8_t>  wstrb;
    uint8_t             irq_src     = 0;
    uint32_t            cycles      = 1;
    uint32_t            r_wait      = 0;     // rready deassert cycles per beat
    uint32_t            w_delay     = 0;     // wvalid delay after aw
    uint32_t            b_wait      = 0;     // bready deassert cycles
};

// Passive Monitor Observation Structures
struct PLIC_InObs {
    uint64_t cycle      = 0;
    uint8_t  reset      = 0;
    uint8_t  irq_src    = 0;
    bool     ar_fire    = false;
    uint32_t araddr     = 0;
    uint8_t  arlen      = 0;
    bool     r_fire     = false;
    bool     rvalid     = false;
    bool     rready     = false;
    bool     aw_fire    = false;
    uint32_t awaddr     = 0;
    uint8_t  awlen      = 0;
    bool     w_fire     = false;
    uint32_t wdata      = 0;
    uint8_t  wstrb      = 0;
    bool     wlast      = false;
    bool     b_fire     = false;
    bool     bvalid     = false;
    bool     bready     = false;
};

struct PLIC_OutObs {
    uint64_t cycle      = 0;
    uint8_t  arready    = 0;
    uint8_t  rvalid     = 0;
    uint32_t rdata      = 0;
    uint8_t  rresp      = 0;
    uint8_t  rlast      = 0;
    uint8_t  awready    = 0;
    uint8_t  wready     = 0;
    uint8_t  bvalid     = 0;
    uint8_t  bresp      = 0;
    uint8_t  meip_irq   = 0;
    uint8_t  seip_irq   = 0;
};

// ============================================================================
// 2. Generator (Directed + Corner + Weighted Constrained-Random + GIGO)
// ============================================================================
class PLIC_AXI_Generator {
public:
    std::queue<PLIC_Stimulus> queue;

    void push_write(uint32_t offset, uint32_t data, uint8_t strb = 0xF,
                    dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                    const std::string& desc = "WR",
                    uint32_t w_delay = 0, uint32_t b_wait = 0) {
        PLIC_Stimulus s;
        s.kind       = StimKind::WRITE;
        s.neg_policy = pol;
        s.desc       = desc;
        s.addr       = PLIC_BASE | (offset & 0x00FFFFFFU);
        s.len        = 0;
        s.wdata      = {data};
        s.wstrb      = {strb};
        s.w_delay    = w_delay;
        s.b_wait     = b_wait;
        queue.push(s);
    }

    void push_write_burst(uint32_t offset, const std::vector<uint32_t>& data,
                          const std::vector<uint8_t>& strb,
                          const std::string& desc = "WR_BURST") {
        PLIC_Stimulus s;
        s.kind  = StimKind::WRITE;
        s.desc  = desc;
        s.addr  = PLIC_BASE | (offset & 0x00FFFFFFU);
        s.len   = static_cast<uint8_t>(data.size() - 1);
        s.wdata = data;
        s.wstrb = strb;
        queue.push(s);
    }

    void push_read(uint32_t offset, dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                   const std::string& desc = "RD", uint32_t r_wait = 0) {
        PLIC_Stimulus s;
        s.kind       = StimKind::READ;
        s.neg_policy = pol;
        s.desc       = desc;
        s.addr       = PLIC_BASE | (offset & 0x00FFFFFFU);
        s.len        = 0;
        s.r_wait     = r_wait;
        queue.push(s);
    }

    void push_read_burst(uint32_t offset, uint8_t beats,
                         const std::string& desc = "RD_BURST", uint32_t r_wait = 0) {
        PLIC_Stimulus s;
        s.kind   = StimKind::READ;
        s.desc   = desc;
        s.addr   = PLIC_BASE | (offset & 0x00FFFFFFU);
        s.len    = static_cast<uint8_t>(beats - 1);
        s.r_wait = r_wait;
        queue.push(s);
    }

    void push_irq(uint8_t irq_mask, uint32_t cycles = 2, const std::string& desc = "IRQ") {
        PLIC_Stimulus s;
        s.kind    = StimKind::SET_IRQ;
        s.irq_src = irq_mask;
        s.cycles  = cycles;
        s.desc    = desc;
        queue.push(s);
    }

    void push_reset(uint32_t cycles = 3, const std::string& desc = "MID_RST") {
        PLIC_Stimulus s;
        s.kind   = StimKind::RESET;
        s.cycles = cycles;
        s.desc   = desc;
        queue.push(s);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // --- Directed Test 1: Post-reset defaults ---
        for (int i = 1; i <= NUM_SOURCES; ++i) {
            push_read(0x000004U * i, dv::NegPolicy::NORMAL, "RST_PRIO");
        }
        push_read(0x001000U, dv::NegPolicy::NORMAL, "RST_PEND");
        push_read(0x002000U, dv::NegPolicy::NORMAL, "RST_EN0");
        push_read(0x002080U, dv::NegPolicy::NORMAL, "RST_EN1");
        push_read(0x200000U, dv::NegPolicy::NORMAL, "RST_THR0");
        push_read(0x201000U, dv::NegPolicy::NORMAL, "RST_THR1");
        push_read(0x200004U, dv::NegPolicy::NORMAL, "RST_CLAIM0");
        push_read(0x201004U, dv::NegPolicy::NORMAL, "RST_CLAIM1");

        // --- Directed Test 2: Priority & Enable & Threshold R/W + Masking ---
        for (int i = 1; i <= NUM_SOURCES; ++i) {
            push_write(0x000004U * i, static_cast<uint32_t>(i & 7), 0xF, dv::NegPolicy::NORMAL, "DIR_WR_PRIO");
        }
        // Burst read all 8 priorities back
        push_read_burst(0x000004U, 8, "DIR_RD_PRIO_BURST", 1);

        // Burst write priorities 1..4
        push_write_burst(0x000004U, {0xF, 0x2, 0x7, 0x0}, {0xF, 0xF, 0xF, 0xF}, "DIR_WR_PRIO_BURST");
        push_read_burst(0x000004U, 4, "DIR_CHK_PRIO_BURST");

        // --- Directed Test 3: Priority Arbitration, Tie-Break, & Threshold Boundary ---
        // Set sources 1..4 all priority 5, enable on ctx0, threshold=5 (must NOT fire), then threshold=4 (lowest ID=1 wins)
        for (int i = 1; i <= 4; ++i) {
            push_write(0x000004U * i, 5, 0xF, dv::NegPolicy::NORMAL, "TIE_PRIO");
        }
        push_write(0x002000U, 0x1E, 0xF, dv::NegPolicy::NORMAL, "TIE_EN0");   // bits 4:1
        push_write(0x002080U, 0x18, 0xF, dv::NegPolicy::NORMAL, "CTX1_EN1");  // bits 4:3
        push_write(0x200000U, 5, 0xF, dv::NegPolicy::NORMAL, "THR0_EQ");
        push_write(0x201000U, 2, 0xF, dv::NegPolicy::NORMAL, "THR1_LO");

        // Assert irq_src for sources 2, 3, 4 (bits 1,2,3 -> 0x0E)
        push_irq(0x0E, 2, "LAT_234");
        // Drop irq_src -> pending must remain latched!
        push_irq(0x00, 2, "DROP_IRQ");
        push_read(0x001000U, dv::NegPolicy::NORMAL, "CHK_PEND_LAT");

        // Lower ctx0 threshold to 4 -> source 2 should win tie-break (lowest ID among 2,3,4)
        push_write(0x200000U, 4, 0xF, dv::NegPolicy::NORMAL, "THR0_LT");
        push_read(0x200004U, dv::NegPolicy::NORMAL, "CLAIM0_TIE_2", 2); // backpressure rready=0 for 2c
        // Claim ctx1 -> source 3 should win (enabled: 3,4; 2 is disabled for ctx1; 3 < 4)
        push_read(0x201004U, dv::NegPolicy::NORMAL, "CLAIM1_TIE_3");

        // Re-assert irq_src 2 & 3 while in-flight -> must NOT re-latch pending
        push_irq(0x06, 2, "INFLIGHT_NO_RELATCH");
        push_read(0x001000U, dv::NegPolicy::NORMAL, "CHK_PEND_INFLIGHT");

        // Complete source 2 -> since irq_src[2] is still 1, it should re-latch pending!
        push_write(0x200004U, 2, 0xF, dv::NegPolicy::NORMAL, "COMPLETE_2", 1, 2);
        push_irq(0x06, 2, "WAIT_RELATCH");
        push_read(0x200004U, dv::NegPolicy::NORMAL, "CLAIM0_RELATCH_2");
        // Complete source 3 and source 2 with irq_src=0
        push_irq(0x00, 1, "CLR_IRQ");
        push_write(0x201004U, 3, 0xF, dv::NegPolicy::NORMAL, "COMPLETE_3");
        push_write(0x200004U, 2, 0xF, dv::NegPolicy::NORMAL, "COMPLETE_2_FIN");
        // Claim remaining source 4
        push_read(0x200004U, dv::NegPolicy::NORMAL, "CLAIM0_4");
        push_write(0x200004U, 4, 0xF, dv::NegPolicy::NORMAL, "COMPLETE_4");

        // --- Directed Test 4: Negative / GIGO & Robustness ---
        // Write to RO pending register
        push_write(0x001000U, 0xFF, 0xF, dv::NegPolicy::DOC_ERROR, "RO_PEND_WR");
        push_read(0x001000U, dv::NegPolicy::NORMAL, "RO_PEND_CHK");
        // Write with wstrb=0
        push_write(0x000004U, 0x7, 0x0, dv::NegPolicy::DOC_ERROR, "WSTRB0_PRIO");
        push_read(0x000004U, dv::NegPolicy::NORMAL, "WSTRB0_CHK");
        // Complete with invalid ID 0 and ID 15
        push_write(0x200004U, 0x0, 0xF, dv::NegPolicy::PURE_GIGO, "GIGO_COMP_0");
        push_write(0x200004U, 0xF, 0xF, dv::NegPolicy::PURE_GIGO, "GIGO_COMP_15");
        // Unmapped address read/write
        push_write(0x300000U, 0xDEAD, 0xF, dv::NegPolicy::PURE_GIGO, "GIGO_UNMAP_WR");
        push_read(0x300000U, dv::NegPolicy::PURE_GIGO, "GIGO_UNMAP_RD");

        // --- Weighted Constrained-Random Bank ---
        uint64_t rand_len = rng.pick_test_length(120, 260, len_override);
        enum class RandOp { WR_PRIO, WR_EN, WR_THR, SET_IRQ, RD_REG, CLAIM, COMPLETE, BURST, GIGO, RST };
        dv::WeightedPicker<RandOp> picker;
        picker.add(RandOp::WR_PRIO, 15)
              .add(RandOp::WR_EN,   12)
              .add(RandOp::WR_THR,  10)
              .add(RandOp::SET_IRQ, 20)
              .add(RandOp::RD_REG,  12)
              .add(RandOp::CLAIM,   14)
              .add(RandOp::COMPLETE,10)
              .add(RandOp::BURST,    4)
              .add(RandOp::GIGO,     2)
              .add(RandOp::RST,      1);

        for (uint64_t k = 0; k < rand_len; ++k) {
            RandOp op = picker.pick(rng);
            uint32_t r_wait  = rng.chance(25) ? rng.range_u32(1, 3) : 0;
            uint32_t w_delay = rng.chance(20) ? rng.range_u32(1, 2) : 0;
            uint32_t b_wait  = rng.chance(20) ? rng.range_u32(1, 2) : 0;

            switch (op) {
                case RandOp::WR_PRIO: {
                    uint32_t id = rng.range_u32(1, NUM_SOURCES);
                    uint32_t pr = rng.range_u32(0, 7);
                    push_write(0x000004U * id, pr, 0xF, dv::NegPolicy::NORMAL, "RND_PRIO", w_delay, b_wait);
                    break;
                }
                case RandOp::WR_EN: {
                    uint32_t ctx = rng.range_u32(0, 1);
                    uint32_t off = (ctx == 0) ? 0x002000U : 0x002080U;
                    uint32_t en  = rng.u32() & 0x1FEU;
                    push_write(off, en, 0xF, dv::NegPolicy::NORMAL, "RND_EN", w_delay, b_wait);
                    break;
                }
                case RandOp::WR_THR: {
                    uint32_t ctx = rng.range_u32(0, 1);
                    uint32_t off = (ctx == 0) ? 0x200000U : 0x201000U;
                    uint32_t th  = rng.range_u32(0, 7);
                    push_write(off, th, 0xF, dv::NegPolicy::NORMAL, "RND_THR", w_delay, b_wait);
                    break;
                }
                case RandOp::SET_IRQ: {
                    uint8_t mask = static_cast<uint8_t>(rng.u32() & 0xFFU);
                    uint32_t cyc = rng.range_u32(1, 3);
                    push_irq(mask, cyc, "RND_IRQ");
                    break;
                }
                case RandOp::RD_REG: {
                    uint32_t choice = rng.range_u32(0, 5);
                    uint32_t off = 0x001000U;
                    if (choice == 0) off = 0x000004U * rng.range_u32(1, NUM_SOURCES);
                    else if (choice == 1) off = 0x001000U;
                    else if (choice == 2) off = 0x002000U;
                    else if (choice == 3) off = 0x002080U;
                    else if (choice == 4) off = 0x200000U;
                    else off = 0x201000U;
                    push_read(off, dv::NegPolicy::NORMAL, "RND_RD", r_wait);
                    break;
                }
                case RandOp::CLAIM: {
                    uint32_t ctx = rng.range_u32(0, 1);
                    push_read(ctx == 0 ? 0x200004U : 0x201004U, dv::NegPolicy::NORMAL, "RND_CLAIM", r_wait);
                    break;
                }
                case RandOp::COMPLETE: {
                    uint32_t ctx = rng.range_u32(0, 1);
                    uint32_t id  = rng.range_u32(1, NUM_SOURCES);
                    push_write(ctx == 0 ? 0x200004U : 0x201004U, id, 0xF, dv::NegPolicy::NORMAL, "RND_COMP", w_delay, b_wait);
                    break;
                }
                case RandOp::BURST: {
                    uint8_t beats = static_cast<uint8_t>(rng.range_u32(2, 4));
                    uint32_t start_id = rng.range_u32(1, NUM_SOURCES - beats + 1);
                    if (rng.chance(50)) {
                        std::vector<uint32_t> wd(beats);
                        std::vector<uint8_t>  ws(beats, 0xF);
                        for (uint8_t b = 0; b < beats; ++b) wd[b] = rng.range_u32(0, 7);
                        push_write_burst(0x000004U * start_id, wd, ws, "RND_WR_BURST");
                    } else {
                        push_read_burst(0x000004U * start_id, beats, "RND_RD_BURST", r_wait);
                    }
                    break;
                }
                case RandOp::GIGO: {
                    uint32_t off = rng.chance(50) ? 0x300000U : 0x000000U;
                    if (rng.chance(50)) {
                        push_write(off, rng.u32(), 0xF, dv::NegPolicy::PURE_GIGO, "RND_GIGO_WR");
                    } else {
                        push_read(off, dv::NegPolicy::PURE_GIGO, "RND_GIGO_RD");
                    }
                    break;
                }
                case RandOp::RST: {
                    push_reset(2, "RND_MID_RST");
                    break;
                }
            }
        }
    }

    bool has_next() const { return !queue.empty(); }
    PLIC_Stimulus next() {
        auto s = queue.front();
        queue.pop();
        return s;
    }
};

// ============================================================================
// 3. Passive Pin-Level Monitors (const VPLIC_AXI_dv* ONLY)
// ============================================================================
class PLIC_AXI_InMonitor {
public:
    const VPLIC_AXI_dv* dut;
    explicit PLIC_AXI_InMonitor(const VPLIC_AXI_dv* d) : dut(d) {}

    PLIC_InObs sample(uint64_t cycle) const {
        PLIC_InObs obs;
        obs.cycle   = cycle;
        obs.reset   = dut->reset & 1U;
        obs.irq_src = dut->irq_src;
        obs.ar_fire = (dut->bus_arvalid != 0) && (dut->bus_arready != 0);
        obs.araddr  = dut->bus_araddr;
        obs.arlen   = dut->bus_arlen;
        obs.rvalid  = (dut->bus_rvalid != 0);
        obs.rready  = (dut->bus_rready != 0);
        obs.r_fire  = obs.rvalid && obs.rready;
        obs.aw_fire = (dut->bus_awvalid != 0) && (dut->bus_awready != 0);
        obs.awaddr  = dut->bus_awaddr;
        obs.awlen   = dut->bus_awlen;
        obs.w_fire  = (dut->bus_wvalid != 0) && (dut->bus_wready != 0);
        obs.wdata   = dut->bus_wdata;
        obs.wstrb   = dut->bus_wstrb & 0xFU;
        obs.wlast   = (dut->bus_wlast != 0);
        obs.bvalid  = (dut->bus_bvalid != 0);
        obs.bready  = (dut->bus_bready != 0);
        obs.b_fire  = obs.bvalid && obs.bready;
        return obs;
    }
};

class PLIC_AXI_OutMonitor {
public:
    const VPLIC_AXI_dv* dut;
    bool     prev_rvalid = false;
    uint32_t prev_rdata  = 0;
    uint8_t  prev_rresp  = 0;
    uint8_t  prev_rlast  = 0;
    bool     prev_bvalid = false;
    uint8_t  prev_bresp  = 0;

    explicit PLIC_AXI_OutMonitor(const VPLIC_AXI_dv* d) : dut(d) {}

    void on_reset() {
        prev_rvalid = false;
        prev_bvalid = false;
    }

    PLIC_OutObs sample(uint64_t cycle) const {
        PLIC_OutObs obs;
        obs.cycle    = cycle;
        obs.arready  = dut->bus_arready & 1U;
        obs.rvalid   = dut->bus_rvalid & 1U;
        obs.rdata    = dut->bus_rdata;
        obs.rresp    = dut->bus_rresp & 3U;
        obs.rlast    = dut->bus_rlast & 1U;
        obs.awready  = dut->bus_awready & 1U;
        obs.wready   = dut->bus_wready & 1U;
        obs.bvalid   = dut->bus_bvalid & 1U;
        obs.bresp    = dut->bus_bresp & 3U;
        obs.meip_irq = dut->meip_irq & 1U;
        obs.seip_irq = dut->seip_irq & 1U;
        return obs;
    }

    std::string check_stability(const PLIC_InObs& in, const PLIC_OutObs& out) {
        if (in.reset) {
            on_reset();
            return "";
        }
        if (prev_rvalid) {
            if (!out.rvalid || out.rdata != prev_rdata || out.rresp != prev_rresp || out.rlast != prev_rlast) {
                return "FAIL [AXI4 R-channel stability violation while rready=0]";
            }
        }
        if (prev_bvalid) {
            if (!out.bvalid || out.bresp != prev_bresp) {
                return "FAIL [AXI4 B-channel stability violation while bready=0]";
            }
        }
        prev_rvalid = (out.rvalid && !in.rready);
        prev_rdata  = out.rdata;
        prev_rresp  = out.rresp;
        prev_rlast  = out.rlast;
        prev_bvalid = (out.bvalid && !in.bready);
        prev_bresp  = out.bresp;
        return "";
    }
};

// ============================================================================
// 4. Independent Golden Reference Model & Checker
// ============================================================================
class PLIC_AXI_Checker {
public:
    // Golden PLIC Architectural State
    std::array<uint8_t, NUM_SOURCES + 1> priority{};
    std::array<std::array<bool, NUM_SOURCES + 1>, 2> enable{};
    std::array<uint8_t, 2> threshold{};
    std::array<bool, NUM_SOURCES + 1> pending{};
    std::array<bool, NUM_SOURCES + 1> in_flight{};

    // AXI4 Read Channel Tracking
    bool     r_active  = false;
    uint32_t r_addr    = 0;
    uint8_t  r_len     = 0;
    uint8_t  r_beat    = 0;
    uint32_t r_exp_data = 0;
    bool     r_mapped  = true;

    // AXI4 Write Channel Tracking
    bool     w_active  = false;
    uint32_t w_addr    = 0;
    bool     b_active  = false;

    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    dv::CoverageCollector cov;

    PLIC_AXI_Checker() {
        cov.define("reg/priority_wr", 8);
        cov.define("reg/enable_ctx0_wr", 2);
        cov.define("reg/enable_ctx1_wr", 2);
        cov.define("reg/threshold_ctx0_wr", 2);
        cov.define("reg/threshold_ctx1_wr", 2);
        cov.define("irq/meip_asserted", 2);
        cov.define("irq/seip_asserted", 2);
        cov.define("irq/claim_ctx0", 2);
        cov.define("irq/claim_ctx1", 2);
        cov.define("irq/complete_ctx0", 2);
        cov.define("irq/complete_ctx1", 2);
        cov.define("axi/read_burst", 2);
        cov.define("axi/write_burst", 2);
        cov.define("axi/r_backpressure", 2);
        cov.define("axi/b_backpressure", 2);
        cov.define("reset/mid_flight", 1);
        reset_golden();
    }

    void reset_golden() {
        priority.fill(0);
        enable[0].fill(false);
        enable[1].fill(false);
        threshold.fill(0);
        pending.fill(false);
        in_flight.fill(false);
        r_active = false;
        w_active = false;
        b_active = false;
    }

    uint32_t best_id(int ctx) const {
        uint8_t  best_p = threshold[ctx];
        uint32_t winner = 0;
        for (int i = 1; i <= NUM_SOURCES; ++i) {
            if (pending[i] && enable[ctx][i] && priority[i] > best_p) {
                best_p = priority[i];
                winner = static_cast<uint32_t>(i);
            }
        }
        return winner;
    }

    std::pair<uint32_t, bool> read_reg(uint32_t addr) const {
        uint32_t off = addr & 0x00FFFFFFU;
        if (off >= 0x000004U && off <= 0x000020U && (off & 3U) == 0) {
            uint32_t id = off >> 2;
            return {priority[id] & 7U, true};
        }
        if (off == 0x001000U) {
            uint32_t val = 0;
            for (int i = 1; i <= NUM_SOURCES; ++i) {
                if (pending[i]) val |= (1U << i);
            }
            return {val, true};
        }
        if (off == 0x002000U || off == 0x002080U) {
            int ctx = (off == 0x002080U) ? 1 : 0;
            uint32_t val = 0;
            for (int i = 1; i <= NUM_SOURCES; ++i) {
                if (enable[ctx][i]) val |= (1U << i);
            }
            return {val, true};
        }
        if (off == 0x200000U) return {threshold[0] & 7U, true};
        if (off == 0x201000U) return {threshold[1] & 7U, true};
        if (off == 0x200004U) return {best_id(0), true};
        if (off == 0x201004U) return {best_id(1), true};
        return {0U, false};
    }

    void write_reg(uint32_t addr, uint32_t data, uint8_t wstrb) {
        if (wstrb == 0) return;
        uint32_t off = addr & 0x00FFFFFFU;
        if (off >= 0x000004U && off <= 0x000020U && (off & 3U) == 0) {
            uint32_t id = off >> 2;
            priority[id] = static_cast<uint8_t>(data & 7U);
            cov.hit("reg/priority_wr");
        } else if (off == 0x002000U || off == 0x002080U) {
            int ctx = (off == 0x002080U) ? 1 : 0;
            for (int i = 1; i <= NUM_SOURCES; ++i) {
                enable[ctx][i] = ((data >> i) & 1U) != 0;
            }
            cov.hit(ctx == 0 ? "reg/enable_ctx0_wr" : "reg/enable_ctx1_wr");
        } else if (off == 0x200000U) {
            threshold[0] = static_cast<uint8_t>(data & 7U);
            cov.hit("reg/threshold_ctx0_wr");
        } else if (off == 0x201000U) {
            threshold[1] = static_cast<uint8_t>(data & 7U);
            cov.hit("reg/threshold_ctx1_wr");
        } else if (off == 0x200004U || off == 0x201004U) {
            int ctx = (off == 0x201004U) ? 1 : 0;
            if (data >= 1 && data <= NUM_SOURCES) {
                in_flight[data] = false;
                cov.hit(ctx == 0 ? "irq/complete_ctx0" : "irq/complete_ctx1");
            }
        }
    }

    // Check combinational & registered outputs BEFORE rising clock edge, then step golden state
    std::string evaluate_and_step(const PLIC_InObs& in, const PLIC_OutObs& out,
                                  const std::string& stab_err, dv::NegPolicy active_pol) {
        if (!stab_err.empty()) {
            total_checked++;
            fail_count++;
            return stab_err;
        }

        if (in.reset) {
            if (r_active || w_active || b_active) cov.hit("reset/mid_flight");
            reset_golden();
            return "RESET";
        }

        std::string verdict;

        // 1. Check meip_irq / seip_irq every non-reset cycle
        uint8_t exp_meip = (best_id(0) != 0) ? 1 : 0;
        uint8_t exp_seip = (best_id(1) != 0) ? 1 : 0;
        if (exp_meip) cov.hit("irq/meip_asserted");
        if (exp_seip) cov.hit("irq/seip_asserted");

        if (out.meip_irq != exp_meip || out.seip_irq != exp_seip) {
            total_checked++;
            fail_count++;
            std::ostringstream oss;
            oss << "FAIL [IRQ mismatch: exp meip=" << (int)exp_meip
                << " seip=" << (int)exp_seip
                << " got meip=" << (int)out.meip_irq
                << " seip=" << (int)out.seip_irq << "]";
            verdict = oss.str();
        }

        // 2. Check Read Data Beat when r_fire
        if (in.r_fire && verdict.empty()) {
            total_checked++;
            uint8_t exp_rlast = (r_beat == r_len) ? 1 : 0;
            if (out.rresp != 0 || out.rlast != exp_rlast) {
                fail_count++;
                std::ostringstream oss;
                oss << "FAIL [R-beat proto: exp rresp=0 rlast=" << (int)exp_rlast
                    << " got rresp=" << (int)out.rresp << " rlast=" << (int)out.rlast << "]";
                verdict = oss.str();
            } else if (r_mapped && active_pol != dv::NegPolicy::PURE_GIGO && out.rdata != r_exp_data) {
                fail_count++;
                std::ostringstream oss;
                oss << "FAIL [RDATA mismatch at " << dv::fmt_hex32(r_addr)
                    << ": exp=" << dv::fmt_hex32(r_exp_data)
                    << " got=" << dv::fmt_hex32(out.rdata) << "]";
                verdict = oss.str();
            } else {
                pass_count++;
                verdict = (active_pol == dv::NegPolicy::PURE_GIGO) ? "GIGO-SAFE -> PASS" : "PASS";
            }
        }
        if (out.rvalid && !in.rready) cov.hit("axi/r_backpressure");
        if (out.bvalid && !in.bready) cov.hit("axi/b_backpressure");

        // 3. Check Write Response Beat when b_fire
        if (in.b_fire && verdict.empty()) {
            total_checked++;
            if (out.bresp != 0) {
                fail_count++;
                std::ostringstream oss;
                oss << "FAIL [BRESP mismatch: exp=0 got=" << (int)out.bresp << "]";
                verdict = oss.str();
            } else {
                pass_count++;
                verdict = (active_pol == dv::NegPolicy::PURE_GIGO) ? "GIGO-SAFE -> PASS" : "PASS";
            }
        }

        // 4. Advance Golden State for the upcoming posedge clk
        // Gateway: irq_src[i] && !in_flight[i] -> pending[i] = 1
        for (int i = 1; i <= NUM_SOURCES; ++i) {
            bool irq_i = ((in.irq_src >> (i - 1)) & 1U) != 0;
            if (irq_i && !in_flight[i]) {
                pending[i] = true;
            }
        }

        // Write channel FSM
        if (!w_active && !b_active && in.aw_fire) {
            w_active = true;
            w_addr   = in.awaddr;
            if (in.awlen > 0) cov.hit("axi/write_burst");
        } else if (w_active && in.w_fire) {
            write_reg(w_addr, in.wdata, in.wstrb);
            if (in.wlast) {
                w_active = false;
                b_active = true;
            } else {
                w_addr += 4;
            }
        } else if (b_active && in.b_fire) {
            b_active = false;
        }

        // Read channel FSM
        if (!r_active && in.ar_fire) {
            r_active = true;
            r_addr   = in.araddr;
            r_len    = in.arlen;
            r_beat   = 0;
            auto rd  = read_reg(r_addr);
            r_exp_data = rd.first;
            r_mapped   = rd.second;
            if (in.arlen > 0) cov.hit("axi/read_burst");
        } else if (r_active && in.r_fire) {
            uint32_t off = r_addr & 0x00FFFFFFU;
            if ((off == 0x200004U || off == 0x201004U) && r_exp_data >= 1 && r_exp_data <= NUM_SOURCES) {
                pending[r_exp_data]   = false;
                in_flight[r_exp_data] = true;
                cov.hit(off == 0x200004U ? "irq/claim_ctx0" : "irq/claim_ctx1");
            }
            if (r_beat == r_len) {
                r_active = false;
            } else {
                r_beat++;
                r_addr += 4;
                auto rd = read_reg(r_addr);
                r_exp_data = rd.first;
                r_mapped   = rd.second;
            }
        }

        return verdict;
    }
};

// ============================================================================
// 5. Driver + Simulation Loop
// ============================================================================
static std::string fmt_trace_cols(uint64_t seq_id, bool is_rst, uint8_t irq_src,
                                  const std::string& bus_op, uint32_t addr,
                                  const std::string& data_str, uint8_t meip, uint8_t seip) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(seq_id, is_rst) << "|"
        << " " << dv::fmt_hex8(irq_src) << " |"
        << " " << std::setw(8) << std::left << bus_op << std::right << " |"
        << " " << (addr ? dv::fmt_hex32(addr) : "    -     ") << " |"
        << " " << std::setw(10) << data_str << " |"
        << " " << (int)meip << "/" << (int)seip << " |";
    return oss.str();
}

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../PLIC_AXI.trace");
    dv::SimContext<VPLIC_AXI_dv> sim(opt.vcd_trace, "PLIC_AXI_waveform.vcd");

    PLIC_AXI_Generator gen;
    gen.generate(opt.seed, opt.len);

    PLIC_AXI_InMonitor  in_mon(sim.dut.get());
    PLIC_AXI_OutMonitor out_mon(sim.dut.get());
    PLIC_AXI_Checker    chk;
    dv::CycleTraceLogger log;

    const std::string hdr =
        "   Cycle    |  SeqID   | IRQ  |  Bus Op  |  Address   | Data (Hex) | M/S | Event & Verdict";
    const std::string sep =
        "------------+----------+------+----------+------------+------------+-----+---------------------------";
    if (!log.open(opt.trace_file_path, "PLIC_AXI", opt.seed, hdr, sep, 108, 10)) return 1;

    auto* dut = sim.dut.get();
    auto clear_bus_inputs = [&]() {
        dut->bus_araddr  = 0;
        dut->bus_arlen   = 0;
        dut->bus_arsize  = 2; // 4B
        dut->bus_arburst = 1; // INCR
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
    };

    clear_bus_inputs();
    dut->reset   = 1;
    dut->irq_src = 0;

    auto step_cycle = [&](uint64_t seq_id, dv::NegPolicy pol, const std::string& note) {
        dut->clk = 0;
        dut->eval();

        auto in_obs   = in_mon.sample(sim.cycle);
        auto out_obs  = out_mon.sample(sim.cycle);
        auto stab_err = out_mon.check_stability(in_obs, out_obs);
        std::string verdict = chk.evaluate_and_step(in_obs, out_obs, stab_err, pol);

        bool is_rst = (in_obs.reset != 0);
        std::string bus_op = "-";
        uint32_t addr = 0;
        std::string data_str = "-";
        bool collapsible = false;
        std::string ckey;
        std::string evt = note;

        if (is_rst) {
            collapsible = true;
            ckey = "RST";
            evt = "DUT Reset asserted";
        } else if (in_obs.ar_fire) {
            bus_op = "AR"; addr = in_obs.araddr;
            evt = "AR Handshake";
        } else if (in_obs.r_fire) {
            bus_op = "R"; data_str = dv::fmt_hex32(out_obs.rdata);
            evt = "R Beat -> " + verdict;
        } else if (in_obs.aw_fire) {
            bus_op = "AW"; addr = in_obs.awaddr;
            evt = "AW Handshake";
        } else if (in_obs.w_fire) {
            bus_op = "W"; data_str = dv::fmt_hex32(in_obs.wdata);
            evt = "W Beat";
        } else if (in_obs.b_fire) {
            bus_op = "B";
            evt = "B Resp -> " + verdict;
        } else if (!verdict.empty()) {
            evt = verdict;
        } else {
            collapsible = true;
            ckey = "IDLE_" + std::to_string(seq_id) + "_" + std::to_string(in_obs.irq_src)
                 + "_" + std::to_string(out_obs.meip_irq) + std::to_string(out_obs.seip_irq);
            evt = note.empty() ? "IDLE" : note;
        }

        if (dv::CycleTraceLogger::is_fail_verdict(verdict)) collapsible = false;

        std::string cols = fmt_trace_cols(seq_id, is_rst, in_obs.irq_src, bus_op, addr, data_str,
                                          out_obs.meip_irq, out_obs.seip_irq);
        log.log_row(sim.cycle, collapsible, ckey, cols, evt);

        sim.tick();
    };

    // Initial synchronous reset (3 cycles)
    for (int i = 0; i < 3; ++i) {
        step_cycle(0, dv::NegPolicy::NORMAL, "INIT_RESET");
    }
    dut->reset = 0;

    // Driver Loop
    uint64_t next_seq_id = 1;
    while (gen.has_next()) {
        PLIC_Stimulus stim = gen.next();
        stim.seq_id = next_seq_id++;

        if (stim.kind == StimKind::RESET) {
            clear_bus_inputs();
            dut->reset   = 1;
            dut->irq_src = 0;
            for (uint32_t c = 0; c < stim.cycles; ++c) {
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
            }
            dut->reset = 0;
        } else if (stim.kind == StimKind::SET_IRQ) {
            dut->irq_src = stim.irq_src;
            for (uint32_t c = 0; c < stim.cycles; ++c) {
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
            }
        } else if (stim.kind == StimKind::WAIT) {
            for (uint32_t c = 0; c < stim.cycles; ++c) {
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
            }
        } else if (stim.kind == StimKind::READ) {
            // 1. AR phase
            dut->bus_araddr  = stim.addr;
            dut->bus_arlen   = stim.len;
            dut->bus_arsize  = 2;
            dut->bus_arburst = 1;
            dut->bus_arvalid = 1;
            dut->bus_rready  = 0;
            int guard = 0;
            while (guard++ < 32) {
                dut->clk = 0; dut->eval();
                bool fired = (dut->bus_arvalid && dut->bus_arready);
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
                if (fired) break;
            }
            dut->bus_arvalid = 0;

            // 2. R phase (all beats)
            uint32_t beats = static_cast<uint32_t>(stim.len) + 1;
            for (uint32_t b = 0; b < beats; ++b) {
                for (uint32_t w = 0; w < stim.r_wait; ++w) {
                    dut->bus_rready = 0;
                    step_cycle(stim.seq_id, stim.neg_policy, stim.desc + "_RWAIT");
                }
                dut->bus_rready = 1;
                guard = 0;
                while (guard++ < 32) {
                    dut->clk = 0; dut->eval();
                    bool fired = (dut->bus_rvalid && dut->bus_rready);
                    step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
                    if (fired) break;
                }
            }
            dut->bus_rready = 0;
        } else if (stim.kind == StimKind::WRITE) {
            // 1. AW phase
            dut->bus_awaddr  = stim.addr;
            dut->bus_awlen   = stim.len;
            dut->bus_awsize  = 2;
            dut->bus_awburst = 1;
            dut->bus_awvalid = 1;
            int guard = 0;
            while (guard++ < 32) {
                dut->clk = 0; dut->eval();
                bool fired = (dut->bus_awvalid && dut->bus_awready);
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
                if (fired) break;
            }
            dut->bus_awvalid = 0;

            // Optional delay before W
            for (uint32_t d = 0; d < stim.w_delay; ++d) {
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc + "_WDELAY");
            }

            // 2. W phase
            uint32_t beats = static_cast<uint32_t>(stim.len) + 1;
            for (uint32_t b = 0; b < beats; ++b) {
                dut->bus_wdata  = stim.wdata[b];
                dut->bus_wstrb  = stim.wstrb[b];
                dut->bus_wlast  = (b + 1 == beats) ? 1 : 0;
                dut->bus_wvalid = 1;
                guard = 0;
                while (guard++ < 32) {
                    dut->clk = 0; dut->eval();
                    bool fired = (dut->bus_wvalid && dut->bus_wready);
                    step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
                    if (fired) break;
                }
            }
            dut->bus_wvalid = 0;
            dut->bus_wlast  = 0;

            // 3. B phase
            for (uint32_t w = 0; w < stim.b_wait; ++w) {
                dut->bus_bready = 0;
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc + "_BWAIT");
            }
            dut->bus_bready = 1;
            guard = 0;
            while (guard++ < 32) {
                dut->clk = 0; dut->eval();
                bool fired = (dut->bus_bvalid && dut->bus_bready);
                step_cycle(stim.seq_id, stim.neg_policy, stim.desc);
                if (fired) break;
            }
            dut->bus_bready = 0;
        }
    }

    // Trailing idle cycle to verify final IRQ state
    step_cycle(0, dv::NegPolicy::NORMAL, "FINAL_IDLE");

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "PLIC_AXI", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("PLIC_AXI", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Top_Level/PLIC_AXI/PLIC_AXI.trace");
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
