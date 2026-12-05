// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: Timer_AXI (Top_Level)
// Location: verif/Top_Level/Timer_AXI/Timer_AXI_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Top_Level/Timer_AXI.json)
//
// Architecture:
//   1. Timer_AXI_Generator  : Directed, corner-case, collision, AXI burst/stall,
//                             and seeded constrained-random stimulus bank
//   2. Timer_AXI_Driver     : Assigns seq_id, drives flattened AXI4 master pins
//                             and synchronous reset with configurable backpressure
//   3. Timer_AXI_InMonitor  : Passive pin-level observer (const VTimer_AXI_dv* only)
//      Timer_AXI_OutMonitor : Passive pin-level observer (const VTimer_AXI_dv* only)
//   4. Timer_AXI_Checker    : Independent cycle-accurate Golden Reference Model
//                             + protocol stability & coverage collector
// ============================================================================

#include "VTimer_AXI_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

// ----------------------------------------------------------------------------
// Documented Register Offsets & Bit Masks (docs/rtl_docs_db/Top_Level/Timer_AXI.json)
// ----------------------------------------------------------------------------
namespace timer_spec {

static constexpr uint32_t BASE_ADDR      = 0x10020000U;
static constexpr uint32_t OFF_CTRL       = 0x00U;
static constexpr uint32_t OFF_PRESCALER  = 0x04U;
static constexpr uint32_t OFF_COUNT      = 0x08U;
static constexpr uint32_t OFF_COMPARE    = 0x0CU;
static constexpr uint32_t OFF_STATUS     = 0x10U;
static constexpr uint32_t OFF_PWM_DUTY   = 0x14U;

static constexpr uint32_t CTRL_EN_BIT    = (1U << 0);
static constexpr uint32_t CTRL_AR_BIT    = (1U << 1);
static constexpr uint32_t CTRL_IRQ_BIT   = (1U << 2);
static constexpr uint32_t CTRL_PWM_BIT   = (1U << 3);
static constexpr uint32_t CTRL_MASK      = 0x0FU;

static constexpr uint32_t COMPARE_RESET  = 0xFFFFFFFFU;

static constexpr uint8_t  AXI_RESP_OKAY  = 0x0U;
static constexpr uint8_t  AXI_BURST_INCR = 0x1U;
static constexpr uint8_t  AXI_SIZE_4B    = 0x2U;

inline uint32_t apply_wstrb(uint32_t cur, uint32_t wdata, uint8_t wstrb) {
    uint32_t res = cur;
    for (int b = 0; b < 4; ++b) {
        if ((wstrb >> b) & 1U) {
            uint32_t mask = 0xFFU << (b * 8);
            res = (res & ~mask) | (wdata & mask);
        }
    }
    return res;
}

}  // namespace timer_spec

// ----------------------------------------------------------------------------
// Stimulus Operation & Monitor Transaction Structs
// ----------------------------------------------------------------------------
enum class TimerOpKind : uint8_t {
    RESET,          // Synchronous reset for `wait_cycles` cycles
    IDLE,           // No AXI traffic for `wait_cycles` cycles (let timer tick)
    AXI_READ,       // Single or INCR burst read (arlen + 1 beats)
    AXI_WRITE,      // Single or INCR burst write (wbeats.size() beats)
    AXI_CONCURRENT  // Launch Read and Write simultaneously on the same cycle
};

struct WriteBeat {
    uint32_t wdata = 0;
    uint8_t  wstrb = 0xFU;
    uint8_t  wdelay = 0;  // Idle cycles before asserting wvalid for this beat
};

struct TimerOp {
    TimerOpKind   kind        = TimerOpKind::IDLE;
    dv::NegPolicy neg_policy  = dv::NegPolicy::NORMAL;
    std::string   desc;

    // Reset / Idle
    uint32_t wait_cycles      = 1;

    // Read channel params
    uint32_t araddr           = timer_spec::BASE_ADDR;
    uint8_t  arlen            = 0;
    uint8_t  rready_delay     = 0;  // Cycles to deassert rready per beat

    // Write channel params
    uint32_t awaddr           = timer_spec::BASE_ADDR;
    std::vector<WriteBeat> wbeats;
    uint8_t  bready_delay     = 0;  // Cycles to deassert bready in W_RESP
};

// Passive Input Monitor sample (captured strictly from const VTimer_AXI_dv*)
struct Timer_AXI_InTx {
    uint64_t cycle        = 0;
    uint64_t seq_id       = 0;
    uint8_t  reset        = 0;
    uint32_t bus_araddr   = 0;
    uint8_t  bus_arlen    = 0;
    uint8_t  bus_arsize   = 0;
    uint8_t  bus_arburst  = 0;
    uint8_t  bus_arvalid  = 0;
    uint8_t  bus_rready   = 0;
    uint32_t bus_awaddr   = 0;
    uint8_t  bus_awlen    = 0;
    uint8_t  bus_awsize   = 0;
    uint8_t  bus_awburst  = 0;
    uint8_t  bus_awvalid  = 0;
    uint32_t bus_wdata    = 0;
    uint8_t  bus_wstrb    = 0;
    uint8_t  bus_wlast    = 0;
    uint8_t  bus_wvalid   = 0;
    uint8_t  bus_bready   = 0;
};

// Passive Output Monitor sample (captured strictly from const VTimer_AXI_dv*)
struct Timer_AXI_OutTx {
    uint64_t cycle        = 0;
    uint64_t seq_id       = 0;
    uint8_t  bus_arready  = 0;
    uint32_t bus_rdata    = 0;
    uint8_t  bus_rresp    = 0;
    uint8_t  bus_rlast    = 0;
    uint8_t  bus_rvalid   = 0;
    uint8_t  bus_awready  = 0;
    uint8_t  bus_wready   = 0;
    uint8_t  bus_bresp    = 0;
    uint8_t  bus_bvalid   = 0;
    uint8_t  pwm_out      = 0;
    uint8_t  timer_irq    = 0;
};

// ----------------------------------------------------------------------------
// 1. GENERATOR: Directed + Corner + Collision + AXI Burst + Seeded Random
// ----------------------------------------------------------------------------
class Timer_AXI_Generator {
public:
    std::queue<TimerOp> op_queue;

    void push_reset(uint32_t cycles, const std::string& desc = "RESET") {
        TimerOp op;
        op.kind = TimerOpKind::RESET;
        op.wait_cycles = cycles;
        op.desc = desc;
        op_queue.push(op);
    }

    void push_idle(uint32_t cycles, const std::string& desc = "IDLE") {
        TimerOp op;
        op.kind = TimerOpKind::IDLE;
        op.wait_cycles = cycles;
        op.desc = desc;
        op_queue.push(op);
    }

    void push_read(uint32_t addr, uint8_t arlen = 0, uint8_t rready_delay = 0,
                   const std::string& desc = "RD",
                   dv::NegPolicy pol = dv::NegPolicy::NORMAL) {
        TimerOp op;
        op.kind = TimerOpKind::AXI_READ;
        op.araddr = addr;
        op.arlen = arlen;
        op.rready_delay = rready_delay;
        op.desc = desc;
        op.neg_policy = pol;
        op_queue.push(op);
    }

    void push_write(uint32_t addr, uint32_t wdata, uint8_t wstrb = 0xFU,
                    uint8_t wdelay = 0, uint8_t bready_delay = 0,
                    const std::string& desc = "WR",
                    dv::NegPolicy pol = dv::NegPolicy::NORMAL) {
        TimerOp op;
        op.kind = TimerOpKind::AXI_WRITE;
        op.awaddr = addr;
        op.wbeats.push_back(WriteBeat{wdata, wstrb, wdelay});
        op.bready_delay = bready_delay;
        op.desc = desc;
        op.neg_policy = pol;
        op_queue.push(op);
    }

    void push_write_burst(uint32_t addr, const std::vector<WriteBeat>& beats,
                          uint8_t bready_delay = 0, const std::string& desc = "WR_BURST") {
        TimerOp op;
        op.kind = TimerOpKind::AXI_WRITE;
        op.awaddr = addr;
        op.wbeats = beats;
        op.bready_delay = bready_delay;
        op.desc = desc;
        op_queue.push(op);
    }

    void push_concurrent(uint32_t araddr, uint8_t arlen, uint8_t rdelay,
                         uint32_t awaddr, const std::vector<WriteBeat>& beats, uint8_t bdelay,
                         const std::string& desc = "CONCUR_RW") {
        TimerOp op;
        op.kind = TimerOpKind::AXI_CONCURRENT;
        op.araddr = araddr;
        op.arlen = arlen;
        op.rready_delay = rdelay;
        op.awaddr = awaddr;
        op.wbeats = beats;
        op.bready_delay = bdelay;
        op.desc = desc;
        op_queue.push(op);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        using namespace timer_spec;
        dv::DvRng rng(seed);

        // --------------------------------------------------------------------
        // Phase 1: Initial Reset & Post-Reset Register Default Verification
        // --------------------------------------------------------------------
        push_reset(3, "INIT_RESET");
        // Single burst read across all 6 registers + 2 unmapped RAZ offsets
        push_read(BASE_ADDR + OFF_CTRL, 7, 0, "RST_BURST_RD_ALL");

        // --------------------------------------------------------------------
        // Phase 2: Register RW, Upper-Bit Masking, Byte-Strobes & Zero-Strobe
        // --------------------------------------------------------------------
        // Write all 1s to CTRL (only bits [3:0] writable; keep en=0 so timer doesn't run yet)
        push_write(BASE_ADDR + OFF_CTRL, 0xFFFFFFFEU, 0xFU, 0, 0, "CTRL_MASK_WR");
        push_read(BASE_ADDR + OFF_CTRL, 0, 0, "CTRL_MASK_RD");
        // Write CTRL with wstrb[0]=0 (0xE) -> must NOT modify CTRL
        push_write(BASE_ADDR + OFF_CTRL, 0x00000001U, 0xEU, 0, 0, "CTRL_WSTRB_NO_B0");
        push_read(BASE_ADDR + OFF_CTRL, 0, 0, "CTRL_WSTRB_CHK");
        // Clear CTRL
        push_write(BASE_ADDR + OFF_CTRL, 0x00000000U, 0x1U, 0, 0, "CTRL_CLR");

        // Byte-strobe tests on PRESCALER, COUNT, COMPARE, PWM_DUTY
        const uint32_t rw_regs[4] = {OFF_PRESCALER, OFF_COUNT, OFF_COMPARE, OFF_PWM_DUTY};
        for (uint32_t off : rw_regs) {
            push_write(BASE_ADDR + off, 0x11223344U, 0xFU, 0, 0, "REG_FULL_WR");
            push_write(BASE_ADDR + off, 0xAABBCCDDU, 0x1U, 0, 0, "REG_B0_WR");
            push_write(BASE_ADDR + off, 0x55667788U, 0x2U, 0, 0, "REG_B1_WR");
            push_write(BASE_ADDR + off, 0x99887766U, 0x4U, 0, 0, "REG_B2_WR");
            push_write(BASE_ADDR + off, 0xDEAD0000U, 0x8U, 0, 0, "REG_B3_WR");
            // Zero-strobe write must be completely ignored
            push_write(BASE_ADDR + off, 0x00000000U, 0x0U, 0, 0, "REG_ZERO_STRB",
                       dv::NegPolicy::DOC_ERROR);
            push_read(BASE_ADDR + off, 0, 0, "REG_STRB_RD");
        }

        // Unmapped RAZ / WI offsets & address aliasing check
        push_write(BASE_ADDR + 0x18U, 0xCAFEBABEU, 0xFU, 0, 0, "UNMAPPED_WI_18",
                   dv::NegPolicy::DOC_ERROR);
        push_read(BASE_ADDR + 0x18U, 0, 0, "UNMAPPED_RAZ_18", dv::NegPolicy::DOC_ERROR);
        push_write(BASE_ADDR + 0xFFFCU, 0x12345678U, 0xFU, 0, 0, "UNMAPPED_WI_FFFC",
                   dv::NegPolicy::DOC_ERROR);
        push_read(BASE_ADDR + 0xFFFCU, 0, 0, "UNMAPPED_RAZ_FFFC", dv::NegPolicy::DOC_ERROR);

        // --------------------------------------------------------------------
        // Phase 3: One-Shot Mode, Prescaler, Match Flag & IRQ Gating
        // --------------------------------------------------------------------
        push_reset(2, "P3_RESET");
        // Prescaler=1 (tick every 2 cycles), COMPARE=4, COUNT=0, en=1, auto_reload=0, irq_en=1
        push_write_burst(BASE_ADDR + OFF_PRESCALER, {
            WriteBeat{1U, 0xFU, 0},  // PRESCALER = 1
            WriteBeat{0U, 0xFU, 0},  // COUNT     = 0
            WriteBeat{4U, 0xFU, 0},  // COMPARE   = 4
        }, 0, "ONESHOT_SETUP_BURST");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_IRQ_BIT, 0x1U, 0, 0, "ONESHOT_START");
        // Wait 14 cycles -> ticks at cycles 2,4,6,8,10 (match on 5th tick when count==4)
        push_idle(14, "ONESHOT_RUN");
        push_read(BASE_ADDR + OFF_CTRL, 4, 0, "ONESHOT_VERIFY_ALL");

        // Test IRQ gating: toggle irq_en off and on while match_flag==1
        push_write(BASE_ADDR + OFF_CTRL, 0x0U, 0x1U, 0, 0, "IRQ_MASK_OFF");
        push_idle(1, "IRQ_MASK_HOLD");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_IRQ_BIT, 0x1U, 0, 0, "IRQ_MASK_ON");
        push_idle(1, "IRQ_UNMASK_HOLD");

        // W1C negative tests on STATUS:
        // 1) wstrb=0 -> must NOT clear
        push_write(BASE_ADDR + OFF_STATUS, 0x1U, 0x0U, 0, 0, "W1C_ZERO_STRB",
                   dv::NegPolicy::DOC_ERROR);
        // 2) wstrb=0xE (byte 0 not strobed) -> must NOT clear
        push_write(BASE_ADDR + OFF_STATUS, 0x1U, 0xEU, 0, 0, "W1C_NO_B0");
        // 3) wdata[0]=0 -> must NOT clear
        push_write(BASE_ADDR + OFF_STATUS, 0xFFFFFFFEU, 0xFU, 0, 0, "W1C_DATA0");
        push_read(BASE_ADDR + OFF_STATUS, 0, 0, "W1C_STILL_SET");
        // 4) wdata[0]=1, wstrb[0]=1 -> clears match_flag & deasserts timer_irq
        push_write(BASE_ADDR + OFF_STATUS, 0x1U, 0x1U, 0, 0, "W1C_CLEAR");
        push_read(BASE_ADDR + OFF_STATUS, 0, 0, "W1C_CLEARED_RD");

        // Edge case: COUNT > COMPARE in one-shot mode (immediate match on first tick)
        push_write(BASE_ADDR + OFF_PRESCALER, 0U, 0xFU, 0, 0, "GT_PRESC_0");
        push_write(BASE_ADDR + OFF_COMPARE, 5U, 0xFU, 0, 0, "GT_CMP_5");
        push_write(BASE_ADDR + OFF_COUNT, 10U, 0xFU, 0, 0, "GT_CNT_10");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_IRQ_BIT, 0x1U, 0, 0, "GT_ONESHOT_EN");
        push_idle(3, "GT_ONESHOT_RUN");
        push_read(BASE_ADDR + OFF_STATUS, 0, 0, "GT_STATUS_RD");
        push_write(BASE_ADDR + OFF_STATUS, 0x1U, 0x1U, 0, 0, "GT_STATUS_CLR");

        // Edge case: COUNT == 0 and COMPARE == 0
        push_write(BASE_ADDR + OFF_COMPARE, 0U, 0xFU, 0, 0, "Z_CMP_0");
        push_write(BASE_ADDR + OFF_COUNT, 0U, 0xFU, 0, 0, "Z_CNT_0");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_IRQ_BIT, 0x1U, 0, 0, "Z_ONESHOT_EN");
        push_idle(2, "Z_ONESHOT_RUN");
        push_write(BASE_ADDR + OFF_STATUS, 0x1U, 0x1U, 0, 0, "Z_STATUS_CLR");

        // --------------------------------------------------------------------
        // Phase 4: Auto-Reload Mode & PWM Duty-Cycle Sweep
        // --------------------------------------------------------------------
        push_reset(2, "P4_RESET");
        // PRESCALER=0 (every cycle), COMPARE=7, PWM_DUTY=3, auto_reload=1, pwm_en=1, en=1
        push_write(BASE_ADDR + OFF_PRESCALER, 0U, 0xFU, 0, 0, "PWM_PRESC_0");
        push_write(BASE_ADDR + OFF_COMPARE, 7U, 0xFU, 0, 0, "PWM_CMP_7");
        push_write(BASE_ADDR + OFF_PWM_DUTY, 3U, 0xFU, 0, 0, "PWM_DUTY_3");
        push_write(BASE_ADDR + OFF_CTRL,
                   CTRL_EN_BIT | CTRL_AR_BIT | CTRL_IRQ_BIT | CTRL_PWM_BIT,
                   0x1U, 0, 0, "PWM_AR_START");
        // Run for 20 cycles (>2 full auto-reload periods)
        push_idle(20, "PWM_AR_SWEEP");
        // 0% duty cycle
        push_write(BASE_ADDR + OFF_PWM_DUTY, 0U, 0xFU, 0, 0, "PWM_DUTY_0");
        push_idle(8, "PWM_0PCT");
        // 100% duty cycle (PWM_DUTY > COMPARE)
        push_write(BASE_ADDR + OFF_PWM_DUTY, 100U, 0xFU, 0, 0, "PWM_DUTY_100");
        push_idle(8, "PWM_100PCT");
        // Disable pwm_en while en=1 -> pwm_out must drop to 0 immediately
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_AR_BIT, 0x1U, 0, 0, "PWM_DISABLE");
        push_idle(4, "PWM_OFF_RUN");
        // Disable en while pwm_en=1 -> pwm_out must stay 0 and count must hold
        push_write(BASE_ADDR + OFF_CTRL, CTRL_PWM_BIT, 0x1U, 0, 0, "EN_DISABLE_PWM_ON");
        push_idle(5, "CNT_HOLD_CHK");
        push_read(BASE_ADDR + OFF_COUNT, 0, 0, "CNT_HOLD_RD");

        // --------------------------------------------------------------------
        // Phase 5: Prescaler Write Clearing presc_cnt_q & Zero-Strobe Prescaler
        // --------------------------------------------------------------------
        push_reset(2, "P5_RESET");
        push_write(BASE_ADDR + OFF_PRESCALER, 5U, 0xFU, 0, 0, "PRESC_5");
        push_write(BASE_ADDR + OFF_COMPARE, 100U, 0xFU, 0, 0, "PRESC_CMP_100");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT, 0x1U, 0, 0, "PRESC_START");
        push_idle(3, "PRESC_PARTIAL_3C");
        // Writing PRESCALER with wstrb!=0 clears presc_cnt_q=0
        push_write(BASE_ADDR + OFF_PRESCALER, 5U, 0x1U, 0, 0, "PRESC_REWRITE_CLR");
        push_idle(3, "PRESC_AFTER_CLR");
        // Writing PRESCALER with wstrb==0 must NOT clear presc_cnt_q
        push_write(BASE_ADDR + OFF_PRESCALER, 99U, 0x0U, 0, 0, "PRESC_ZSTRB_NO_CLR",
                   dv::NegPolicy::DOC_ERROR);
        push_idle(6, "PRESC_TICK_CHECK");
        push_read(BASE_ADDR + OFF_COUNT, 0, 0, "PRESC_CNT_RD");

        // --------------------------------------------------------------------
        // Phase 6: Same-Cycle Collision / Precedence Corner Cases
        // --------------------------------------------------------------------
        // 6a. Same-cycle Match Tick + W1C to STATUS (Match MUST win -> status_match_q == 1)
        push_reset(2, "P6A_RESET");
        push_write(BASE_ADDR + OFF_PRESCALER, 0U, 0xFU, 0, 0, "COL_PRESC_0");
        push_write(BASE_ADDR + OFF_COMPARE, 2U, 0xFU, 0, 0, "COL_CMP_2");
        push_write(BASE_ADDR + OFF_COUNT, 0U, 0xFU, 0, 0, "COL_CNT_0");
        // Enable auto-reload + irq
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_AR_BIT | CTRL_IRQ_BIT,
                   0x1U, 0, 0, "COL_AR_EN");
        // Let it match once so status_match_q=1, then align W1C with next match!
        // With PRESC=0, CMP=2: period is 3 cycles (0->1->2->0).
        // Issue W1C writes at consecutive offsets to guarantee exact same-cycle hit:
        for (int k = 0; k < 4; ++k) {
            push_write(BASE_ADDR + OFF_STATUS, 0x1U, 0x1U, static_cast<uint8_t>(k), 0,
                       "COL_W1C_SWEEP");
        }
        push_read(BASE_ADDR + OFF_STATUS, 0, 0, "COL_STATUS_RD");

        // 6b. Same-cycle Tick + AXI write to COUNT (AXI write MUST override tick)
        push_write(BASE_ADDR + OFF_COUNT, 0x00001234U, 0xFU, 0, 0, "COL_CNT_OVR");
        push_read(BASE_ADDR + OFF_COUNT, 0, 0, "COL_CNT_OVR_RD");

        // 6c. Same-cycle One-Shot Match + AXI write to CTRL keeping en=1
        push_write(BASE_ADDR + OFF_CTRL, 0x0U, 0x1U, 0, 0, "COL_STOP");
        push_write(BASE_ADDR + OFF_PRESCALER, 0U, 0xFU, 0, 0, "COL_OS_PRESC");
        push_write(BASE_ADDR + OFF_COMPARE, 2U, 0xFU, 0, 0, "COL_OS_CMP");
        push_write(BASE_ADDR + OFF_COUNT, 0U, 0xFU, 0, 0, "COL_OS_CNT");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT, 0x1U, 0, 0, "COL_OS_START");
        // Write CTRL with en=1 right as count reaches 2 (W_DATA handshake on cycle +2)
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_AR_BIT, 0x1U, 0, 0, "COL_CTRL_OVR");
        push_read(BASE_ADDR + OFF_CTRL, 0, 0, "COL_CTRL_OVR_RD");

        // 6d. 32-bit Boundary (COUNT=0xFFFFFFFE, COMPARE=0xFFFFFFFF)
        push_write(BASE_ADDR + OFF_CTRL, 0x0U, 0x1U, 0, 0, "MAX_STOP");
        push_write(BASE_ADDR + OFF_PRESCALER, 0U, 0xFU, 0, 0, "MAX_PRESC_0");
        push_write(BASE_ADDR + OFF_COMPARE, 0xFFFFFFFFU, 0xFU, 0, 0, "MAX_CMP_FF");
        push_write(BASE_ADDR + OFF_COUNT, 0xFFFFFFFEU, 0xFU, 0, 0, "MAX_CNT_FE");
        push_write(BASE_ADDR + OFF_CTRL, CTRL_EN_BIT | CTRL_AR_BIT | CTRL_IRQ_BIT,
                   0x1U, 0, 0, "MAX_START");
        push_idle(4, "MAX_ROLLOVER");
        push_read(BASE_ADDR + OFF_COUNT, 0, 0, "MAX_CNT_RD");

        // --------------------------------------------------------------------
        // Phase 7: AXI4 Concurrency, Bursts & Backpressure Stress
        // --------------------------------------------------------------------
        push_concurrent(
            BASE_ADDR + OFF_CTRL, 5, 2,  // 6-beat read with 2-cycle rready stalls
            BASE_ADDR + OFF_PRESCALER,
            {WriteBeat{2U, 0xFU, 1}, WriteBeat{1U, 0xFU, 2}, WriteBeat{10U, 0xFU, 0}},
            2,  // 2-cycle bready stall
            "AXI_CONCUR_STALL_BURST");
        push_idle(10, "AXI_POST_CONCUR");

        // --------------------------------------------------------------------
        // Phase 8: Seeded Constrained-Random & Negative/GIGO Transaction Bank
        // --------------------------------------------------------------------
        enum class RandCat : uint8_t {
            SINGLE_WR,
            SINGLE_RD,
            BURST_WR,
            BURST_RD,
            CONCUR_RW,
            IDLE_TICK,
            ZERO_STRB_WR,
            UNMAPPED_RW,
            MID_RESET
        };

        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::SINGLE_WR,    24)
              .add(RandCat::SINGLE_RD,    20)
              .add(RandCat::BURST_WR,     10)
              .add(RandCat::BURST_RD,     10)
              .add(RandCat::CONCUR_RW,    10)
              .add(RandCat::IDLE_TICK,    14)
              .add(RandCat::ZERO_STRB_WR,  5)
              .add(RandCat::UNMAPPED_RW,   5)
              .add(RandCat::MID_RESET,     2);

        const uint32_t valid_offs[6] = {
            OFF_CTRL, OFF_PRESCALER, OFF_COUNT, OFF_COMPARE, OFF_STATUS, OFF_PWM_DUTY
        };

        auto pick_reg_data = [&](uint32_t off) -> uint32_t {
            if (off == OFF_CTRL) {
                return rng.chance(25) ? rng.u32() : (rng.u32() & 0xFU);
            }
            if (off == OFF_PRESCALER) {
                return rng.chance(80) ? rng.range_u32(0, 5) : rng.pick_one(dv::INT32_CORNERS);
            }
            if (off == OFF_COMPARE) {
                return rng.chance(75) ? rng.range_u32(0, 12) : rng.pick_one(dv::INT32_CORNERS);
            }
            if (off == OFF_PWM_DUTY) {
                return rng.chance(75) ? rng.range_u32(0, 14) : rng.pick_one(dv::INT32_CORNERS);
            }
            if (off == OFF_COUNT) {
                return rng.chance(75) ? rng.range_u32(0, 10) : rng.pick_one(dv::INT32_CORNERS);
            }
            // STATUS
            return rng.chance(60) ? 1U : rng.u32();
        };

        auto pick_wstrb = [&]() -> uint8_t {
            if (rng.chance(60)) return 0xFU;
            return static_cast<uint8_t>(rng.range_u32(1, 14));
        };

        uint64_t rand_len = rng.pick_test_length(160, 280, len_override);
        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat cat = picker.pick(rng);
            uint32_t addr_hi = rng.chance(85) ? BASE_ADDR : (rng.u32() & 0xFFFF0000U);
            uint8_t  rdelay  = rng.chance(70) ? 0 : static_cast<uint8_t>(rng.range_u32(1, 3));
            uint8_t  bdelay  = rng.chance(70) ? 0 : static_cast<uint8_t>(rng.range_u32(1, 3));
            uint8_t  wdelay  = rng.chance(70) ? 0 : static_cast<uint8_t>(rng.range_u32(1, 2));

            switch (cat) {
                case RandCat::SINGLE_WR: {
                    uint32_t off = valid_offs[rng.range_u32(0, 5)];
                    uint32_t data = pick_reg_data(off);
                    uint8_t  strb = pick_wstrb();
                    push_write(addr_hi | off, data, strb, wdelay, bdelay, "RAND_WR");
                    break;
                }
                case RandCat::SINGLE_RD: {
                    uint32_t off = valid_offs[rng.range_u32(0, 5)];
                    push_read(addr_hi | off, 0, rdelay, "RAND_RD");
                    break;
                }
                case RandCat::BURST_WR: {
                    uint32_t start_idx = rng.range_u32(0, 4);
                    uint32_t nbeats = rng.range_u32(2, 6);
                    std::vector<WriteBeat> beats;
                    for (uint32_t b = 0; b < nbeats; ++b) {
                        uint32_t off = (start_idx + b) * 4U;
                        uint32_t data = (off <= OFF_PWM_DUTY) ? pick_reg_data(off) : rng.u32();
                        uint8_t  strb = rng.chance(15) ? 0x0U : pick_wstrb();
                        uint8_t  wd   = rng.chance(75) ? 0 : static_cast<uint8_t>(rng.range_u32(1, 2));
                        beats.push_back(WriteBeat{data, strb, wd});
                    }
                    push_write_burst(addr_hi | (start_idx * 4U), beats, bdelay, "RAND_WR_BURST");
                    break;
                }
                case RandCat::BURST_RD: {
                    uint32_t start_off = rng.range_u32(0, 7) * 4U;
                    uint8_t  arlen = static_cast<uint8_t>(rng.range_u32(1, 7));
                    push_read(addr_hi | start_off, arlen, rdelay, "RAND_RD_BURST");
                    break;
                }
                case RandCat::CONCUR_RW: {
                    uint32_t r_off = valid_offs[rng.range_u32(0, 5)];
                    uint8_t  arlen = static_cast<uint8_t>(rng.range_u32(0, 3));
                    uint32_t w_off = valid_offs[rng.range_u32(0, 5)];
                    uint32_t nw = rng.range_u32(1, 3);
                    std::vector<WriteBeat> beats;
                    for (uint32_t b = 0; b < nw; ++b) {
                        uint32_t cur_off = w_off + b * 4U;
                        uint32_t data = (cur_off <= OFF_PWM_DUTY) ? pick_reg_data(cur_off) : rng.u32();
                        beats.push_back(WriteBeat{data, pick_wstrb(), 0});
                    }
                    push_concurrent(addr_hi | r_off, arlen, rdelay,
                                    addr_hi | w_off, beats, bdelay, "RAND_CONCUR");
                    break;
                }
                case RandCat::IDLE_TICK: {
                    push_idle(rng.range_u32(1, 12), "RAND_IDLE");
                    break;
                }
                case RandCat::ZERO_STRB_WR: {
                    uint32_t off = valid_offs[rng.range_u32(0, 5)];
                    push_write(addr_hi | off, rng.u32(), 0x0U, wdelay, bdelay,
                               "RAND_ZSTRB", dv::NegPolicy::DOC_ERROR);
                    break;
                }
                case RandCat::UNMAPPED_RW: {
                    uint32_t unmap_off = (rng.range_u32(6, 0x3FFF) << 2);
                    if (rng.chance(50)) {
                        push_write(addr_hi | unmap_off, rng.u32(), pick_wstrb(), wdelay, bdelay,
                                   "RAND_UNMAP_WR", dv::NegPolicy::DOC_ERROR);
                    } else {
                        push_read(addr_hi | unmap_off, static_cast<uint8_t>(rng.range_u32(0, 2)),
                                  rdelay, "RAND_UNMAP_RD", dv::NegPolicy::DOC_ERROR);
                    }
                    break;
                }
                case RandCat::MID_RESET: {
                    push_reset(rng.range_u32(1, 3), "RAND_MID_RESET");
                    push_read(BASE_ADDR + OFF_CTRL, 5, 0, "POST_MID_RST_RD");
                    break;
                }
            }
        }
    }

    bool has_next() const { return !op_queue.empty(); }
    TimerOp next() {
        TimerOp op = op_queue.front();
        op_queue.pop();
        return op;
    }
};

// ----------------------------------------------------------------------------
// 2. DRIVER: Drives Physical AXI4 Master & Reset Pins, Assigns seq_id
// ----------------------------------------------------------------------------
class Timer_AXI_Driver {
public:
    uint64_t next_seq_id = 1;
    uint64_t active_seq  = 0;

    bool    has_op      = false;
    TimerOp cur_op;
    uint32_t wait_rem   = 0;

    // Read channel driver state
    enum class RdDrv : uint8_t { DONE, SEND_AR, RECV_R };
    RdDrv   rd_state      = RdDrv::DONE;
    uint8_t rd_beat_idx   = 0;
    uint8_t rd_delay_rem  = 0;

    // Write channel driver state
    enum class WrDrv : uint8_t { DONE, SEND_AW, SEND_W, RECV_B };
    WrDrv   wr_state      = WrDrv::DONE;
    size_t  wr_beat_idx   = 0;
    uint8_t wr_wdelay_rem = 0;
    uint8_t wr_bdelay_rem = 0;

    void clear_bus_inputs(VTimer_AXI_dv* dut) {
        dut->reset       = 0;
        dut->bus_araddr  = 0;
        dut->bus_arlen   = 0;
        dut->bus_arsize  = timer_spec::AXI_SIZE_4B;
        dut->bus_arburst = timer_spec::AXI_BURST_INCR;
        dut->bus_arvalid = 0;
        dut->bus_rready  = 0;
        dut->bus_awaddr  = 0;
        dut->bus_awlen   = 0;
        dut->bus_awsize  = timer_spec::AXI_SIZE_4B;
        dut->bus_awburst = timer_spec::AXI_BURST_INCR;
        dut->bus_awvalid = 0;
        dut->bus_wdata   = 0;
        dut->bus_wstrb   = 0;
        dut->bus_wlast   = 0;
        dut->bus_wvalid  = 0;
        dut->bus_bready  = 0;
    }

    bool done(const Timer_AXI_Generator& gen) const {
        return !has_op && !gen.has_next();
    }

    void start_next_op(Timer_AXI_Generator& gen) {
        if (has_op || !gen.has_next()) return;
        cur_op     = gen.next();
        has_op     = true;
        active_seq = next_seq_id++;

        rd_state = RdDrv::DONE;
        wr_state = WrDrv::DONE;
        wait_rem = 0;

        if (cur_op.kind == TimerOpKind::RESET || cur_op.kind == TimerOpKind::IDLE) {
            wait_rem = std::max<uint32_t>(1U, cur_op.wait_cycles);
        }
        if (cur_op.kind == TimerOpKind::AXI_READ || cur_op.kind == TimerOpKind::AXI_CONCURRENT) {
            rd_state     = RdDrv::SEND_AR;
            rd_beat_idx  = 0;
            rd_delay_rem = cur_op.rready_delay;
        }
        if (cur_op.kind == TimerOpKind::AXI_WRITE || cur_op.kind == TimerOpKind::AXI_CONCURRENT) {
            if (!cur_op.wbeats.empty()) {
                wr_state      = WrDrv::SEND_AW;
                wr_beat_idx   = 0;
                wr_wdelay_rem = cur_op.wbeats[0].wdelay;
                wr_bdelay_rem = cur_op.bready_delay;
            }
        }
    }

    void drive(VTimer_AXI_dv* dut, Timer_AXI_Generator& gen) {
        start_next_op(gen);
        clear_bus_inputs(dut);
        if (!has_op) return;

        if (cur_op.kind == TimerOpKind::RESET) {
            dut->reset = 1;
            return;
        }
        if (cur_op.kind == TimerOpKind::IDLE) {
            return;
        }

        // Drive Read Channel
        if (rd_state == RdDrv::SEND_AR) {
            dut->bus_araddr  = cur_op.araddr;
            dut->bus_arlen   = cur_op.arlen;
            dut->bus_arsize  = timer_spec::AXI_SIZE_4B;
            dut->bus_arburst = timer_spec::AXI_BURST_INCR;
            dut->bus_arvalid = 1;
        } else if (rd_state == RdDrv::RECV_R) {
            dut->bus_rready = (rd_delay_rem == 0) ? 1 : 0;
        }

        // Drive Write Channel
        if (wr_state == WrDrv::SEND_AW) {
            dut->bus_awaddr  = cur_op.awaddr;
            dut->bus_awlen   = static_cast<uint8_t>(cur_op.wbeats.size() - 1);
            dut->bus_awsize  = timer_spec::AXI_SIZE_4B;
            dut->bus_awburst = timer_spec::AXI_BURST_INCR;
            dut->bus_awvalid = 1;
        } else if (wr_state == WrDrv::SEND_W) {
            const auto& beat = cur_op.wbeats[wr_beat_idx];
            if (wr_wdelay_rem == 0) {
                dut->bus_wdata  = beat.wdata;
                dut->bus_wstrb  = beat.wstrb;
                dut->bus_wlast  = (wr_beat_idx + 1 == cur_op.wbeats.size()) ? 1 : 0;
                dut->bus_wvalid = 1;
            }
        } else if (wr_state == WrDrv::RECV_B) {
            dut->bus_bready = (wr_bdelay_rem == 0) ? 1 : 0;
        }
    }

    // Call right BEFORE sim.tick() after eval(), observing the handshakes about to clock
    void advance_on_posedge(const VTimer_AXI_dv* dut) {
        if (!has_op) return;

        if (cur_op.kind == TimerOpKind::RESET || cur_op.kind == TimerOpKind::IDLE) {
            if (wait_rem > 0) wait_rem--;
            if (wait_rem == 0) has_op = false;
            return;
        }

        // Read Channel progression
        if (rd_state == RdDrv::SEND_AR) {
            if (dut->bus_arvalid && dut->bus_arready) {
                rd_state = RdDrv::RECV_R;
                rd_delay_rem = cur_op.rready_delay;
            }
        } else if (rd_state == RdDrv::RECV_R) {
            if (dut->bus_rvalid && dut->bus_rready) {
                if (dut->bus_rlast || rd_beat_idx >= cur_op.arlen) {
                    rd_state = RdDrv::DONE;
                } else {
                    rd_beat_idx++;
                    rd_delay_rem = cur_op.rready_delay;
                }
            } else if (dut->bus_rvalid && rd_delay_rem > 0) {
                rd_delay_rem--;
            }
        }

        // Write Channel progression
        if (wr_state == WrDrv::SEND_AW) {
            if (dut->bus_awvalid && dut->bus_awready) {
                wr_state = WrDrv::SEND_W;
                wr_wdelay_rem = cur_op.wbeats[0].wdelay;
            }
        } else if (wr_state == WrDrv::SEND_W) {
            if (wr_wdelay_rem > 0) {
                wr_wdelay_rem--;
            } else if (dut->bus_wvalid && dut->bus_wready) {
                if (wr_beat_idx + 1 >= cur_op.wbeats.size()) {
                    wr_state = WrDrv::RECV_B;
                    wr_bdelay_rem = cur_op.bready_delay;
                } else {
                    wr_beat_idx++;
                    wr_wdelay_rem = cur_op.wbeats[wr_beat_idx].wdelay;
                }
            }
        } else if (wr_state == WrDrv::RECV_B) {
            if (dut->bus_bvalid && dut->bus_bready) {
                wr_state = WrDrv::DONE;
            } else if (dut->bus_bvalid && wr_bdelay_rem > 0) {
                wr_bdelay_rem--;
            }
        }

        if (rd_state == RdDrv::DONE && wr_state == WrDrv::DONE) {
            has_op = false;
        }
    }
};

// ----------------------------------------------------------------------------
// 3a. PASSIVE INPUT MONITOR (Strictly const VTimer_AXI_dv* ONLY)
// ----------------------------------------------------------------------------
class Timer_AXI_InMonitor {
public:
    const VTimer_AXI_dv* dut;
    uint64_t mon_seq_id = 0;

    // Master AXI stability tracking
    bool     prev_ar_stall = false;
    uint32_t prev_araddr   = 0;
    uint8_t  prev_arlen    = 0;
    bool     prev_aw_stall = false;
    uint32_t prev_awaddr   = 0;
    uint8_t  prev_awlen    = 0;
    bool     prev_w_stall  = false;
    uint32_t prev_wdata    = 0;
    uint8_t  prev_wstrb    = 0;
    uint8_t  prev_wlast    = 0;
    int      proto_errors  = 0;

    explicit Timer_AXI_InMonitor(const VTimer_AXI_dv* d) : dut(d) {}

    Timer_AXI_InTx sample(uint64_t cycle) {
        Timer_AXI_InTx tx;
        tx.cycle       = cycle;
        tx.reset       = dut->reset & 1U;
        tx.bus_araddr  = dut->bus_araddr;
        tx.bus_arlen   = dut->bus_arlen;
        tx.bus_arsize  = dut->bus_arsize & 0x7U;
        tx.bus_arburst = dut->bus_arburst & 0x3U;
        tx.bus_arvalid = dut->bus_arvalid & 1U;
        tx.bus_rready  = dut->bus_rready & 1U;
        tx.bus_awaddr  = dut->bus_awaddr;
        tx.bus_awlen   = dut->bus_awlen;
        tx.bus_awsize  = dut->bus_awsize & 0x7U;
        tx.bus_awburst = dut->bus_awburst & 0x3U;
        tx.bus_awvalid = dut->bus_awvalid & 1U;
        tx.bus_wdata   = dut->bus_wdata;
        tx.bus_wstrb   = dut->bus_wstrb & 0xFU;
        tx.bus_wlast   = dut->bus_wlast & 1U;
        tx.bus_wvalid  = dut->bus_wvalid & 1U;
        tx.bus_bready  = dut->bus_bready & 1U;

        if (tx.reset) {
            prev_ar_stall = prev_aw_stall = prev_w_stall = false;
            tx.seq_id = 0;
            return tx;
        }

        // Verify AXI master pin stability while valid && !ready
        if (prev_ar_stall && (!tx.bus_arvalid || tx.bus_araddr != prev_araddr || tx.bus_arlen != prev_arlen)) {
            proto_errors++;
            std::cerr << "[INMON-PROTO] Cycle " << cycle << ": AR payload changed while stalled!\n";
        }
        if (prev_aw_stall && (!tx.bus_awvalid || tx.bus_awaddr != prev_awaddr || tx.bus_awlen != prev_awlen)) {
            proto_errors++;
            std::cerr << "[INMON-PROTO] Cycle " << cycle << ": AW payload changed while stalled!\n";
        }
        if (prev_w_stall && (!tx.bus_wvalid || tx.bus_wdata != prev_wdata || tx.bus_wstrb != prev_wstrb || tx.bus_wlast != prev_wlast)) {
            proto_errors++;
            std::cerr << "[INMON-PROTO] Cycle " << cycle << ": W payload changed while stalled!\n";
        }

        bool ar_hs = tx.bus_arvalid && (dut->bus_arready & 1U);
        bool aw_hs = tx.bus_awvalid && (dut->bus_awready & 1U);
        if (ar_hs || aw_hs) {
            mon_seq_id++;
        }
        tx.seq_id = mon_seq_id;

        prev_ar_stall = tx.bus_arvalid && !(dut->bus_arready & 1U);
        prev_araddr   = tx.bus_araddr;
        prev_arlen    = tx.bus_arlen;

        prev_aw_stall = tx.bus_awvalid && !(dut->bus_awready & 1U);
        prev_awaddr   = tx.bus_awaddr;
        prev_awlen    = tx.bus_awlen;

        prev_w_stall  = tx.bus_wvalid && !(dut->bus_wready & 1U);
        prev_wdata    = tx.bus_wdata;
        prev_wstrb    = tx.bus_wstrb;
        prev_wlast    = tx.bus_wlast;

        return tx;
    }
};

// ----------------------------------------------------------------------------
// 3b. PASSIVE OUTPUT MONITOR (Strictly const VTimer_AXI_dv* ONLY)
// ----------------------------------------------------------------------------
class Timer_AXI_OutMonitor {
public:
    const VTimer_AXI_dv* dut;

    // Slave AXI stability tracking (valid must remain high until ready)
    bool    prev_r_stall = false;
    uint8_t prev_rresp   = 0;
    uint8_t prev_rlast   = 0;
    bool    prev_b_stall = false;
    uint8_t prev_bresp   = 0;
    int     proto_errors = 0;

    explicit Timer_AXI_OutMonitor(const VTimer_AXI_dv* d) : dut(d) {}

    Timer_AXI_OutTx sample(uint64_t cycle, uint64_t mon_seq_id) {
        Timer_AXI_OutTx tx;
        tx.cycle       = cycle;
        tx.seq_id      = mon_seq_id;
        tx.bus_arready = dut->bus_arready & 1U;
        tx.bus_rdata   = dut->bus_rdata;
        tx.bus_rresp   = dut->bus_rresp & 0x3U;
        tx.bus_rlast   = dut->bus_rlast & 1U;
        tx.bus_rvalid  = dut->bus_rvalid & 1U;
        tx.bus_awready = dut->bus_awready & 1U;
        tx.bus_wready  = dut->bus_wready & 1U;
        tx.bus_bresp   = dut->bus_bresp & 0x3U;
        tx.bus_bvalid  = dut->bus_bvalid & 1U;
        tx.pwm_out     = dut->pwm_out & 1U;
        tx.timer_irq   = dut->timer_irq & 1U;

        if (dut->reset & 1U) {
            prev_r_stall = prev_b_stall = false;
            return tx;
        }

        if (prev_r_stall && (!tx.bus_rvalid || tx.bus_rresp != prev_rresp || tx.bus_rlast != prev_rlast)) {
            proto_errors++;
            std::cerr << "[OUTMON-PROTO] Cycle " << cycle << ": RVALID/RRESP/RLAST dropped while RREADY=0!\n";
        }
        if (prev_b_stall && (!tx.bus_bvalid || tx.bus_bresp != prev_bresp)) {
            proto_errors++;
            std::cerr << "[OUTMON-PROTO] Cycle " << cycle << ": BVALID/BRESP dropped while BREADY=0!\n";
        }

        prev_r_stall = tx.bus_rvalid && !(dut->bus_rready & 1U);
        prev_rresp   = tx.bus_rresp;
        prev_rlast   = tx.bus_rlast;

        prev_b_stall = tx.bus_bvalid && !(dut->bus_bready & 1U);
        prev_bresp   = tx.bus_bresp;

        return tx;
    }
};

// ----------------------------------------------------------------------------
// 4. CHECKER / SCOREBOARD (Independent Cycle-Accurate Golden Reference Model)
// ----------------------------------------------------------------------------
class Timer_AXI_Checker {
public:
    enum class RState : uint8_t { R_IDLE = 0, R_DATA = 1 };
    enum class WState : uint8_t { W_IDLE = 0, W_DATA = 1, W_RESP = 2 };

    // Golden Architectural State (per docs/rtl_docs_db/Top_Level/Timer_AXI.json)
    bool     initialized    = false;
    uint8_t  ctrl_q         = 0;
    uint32_t prescaler_q    = 0;
    uint32_t presc_cnt_q    = 0;
    uint32_t count_q        = 0;
    uint32_t compare_q      = timer_spec::COMPARE_RESET;
    uint8_t  status_match_q = 0;
    uint32_t pwm_duty_q     = 0;

    RState   r_state_q      = RState::R_IDLE;
    uint32_t r_addr_q       = 0;
    uint8_t  r_len_q        = 0;
    uint8_t  r_beat_q       = 0;

    WState   w_state_q      = WState::W_IDLE;
    uint32_t w_addr_q       = 0;

    // Scoreboard metrics
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int max_fail_logs = 20;

    // Previous outputs for edge detection in trace
    uint8_t prev_pwm = 0;
    uint8_t prev_irq = 0;

    dv::CoverageCollector cov;

    Timer_AXI_Checker() {
        // Pre-register black-box functional coverage bins
        cov.define("reset/initial", 1);
        cov.define("reset/mid_flight", 1);
        cov.define("reg_rd/CTRL", 1);
        cov.define("reg_rd/PRESCALER", 1);
        cov.define("reg_rd/COUNT", 1);
        cov.define("reg_rd/COMPARE", 1);
        cov.define("reg_rd/STATUS", 1);
        cov.define("reg_rd/PWM_DUTY", 1);
        cov.define("reg_rd/UNMAPPED_RAZ", 1);
        cov.define("reg_wr/CTRL", 1);
        cov.define("reg_wr/PRESCALER", 1);
        cov.define("reg_wr/COUNT", 1);
        cov.define("reg_wr/COMPARE", 1);
        cov.define("reg_wr/STATUS_W1C", 1);
        cov.define("reg_wr/PWM_DUTY", 1);
        cov.define("reg_wr/UNMAPPED_WI", 1);
        cov.define("wstrb/zero_filtered", 1);
        cov.define("wstrb/partial", 1);
        cov.define("wstrb/full", 1);
        cov.define("timer/tick_presc0", 1);
        cov.define("timer/tick_presc_gt0", 1);
        cov.define("timer/match_oneshot", 1);
        cov.define("timer/match_autoreload", 1);
        cov.define("timer/presc_wr_clears_cnt", 1);
        cov.define("collision/match_vs_w1c", 1);
        cov.define("collision/tick_vs_count_wr", 1);
        cov.define("collision/oneshot_vs_ctrl_wr", 1);
        cov.define("irq/asserted", 1);
        cov.define("irq/masked", 1);
        cov.define("pwm/high", 1);
        cov.define("pwm/low_while_en", 1);
        cov.define("axi/burst_read", 1);
        cov.define("axi/burst_write", 1);
        cov.define("axi/concurrent_rw", 1);
        cov.define("axi/rready_backpressure", 1);
        cov.define("axi/bready_backpressure", 1);
    }

    void reset_model() {
        initialized    = true;
        ctrl_q         = 0;
        prescaler_q    = 0;
        presc_cnt_q    = 0;
        count_q        = 0;
        compare_q      = timer_spec::COMPARE_RESET;
        status_match_q = 0;
        pwm_duty_q     = 0;
        r_state_q      = RState::R_IDLE;
        r_addr_q       = 0;
        r_len_q        = 0;
        r_beat_q       = 0;
        w_state_q      = WState::W_IDLE;
        w_addr_q       = 0;
    }

    uint32_t expected_rdata() const {
        uint32_t word_off = (r_addr_q >> 2) & 0x3FFFU;
        switch (word_off) {
            case 0: return static_cast<uint32_t>(ctrl_q & 0xFU);
            case 1: return prescaler_q;
            case 2: return count_q;
            case 3: return compare_q;
            case 4: return static_cast<uint32_t>(status_match_q & 1U);
            case 5: return pwm_duty_q;
            default: return 0U;
        }
    }

    uint8_t expected_pwm_out() const {
        bool pwm_en = (ctrl_q & timer_spec::CTRL_PWM_BIT) != 0;
        bool en     = (ctrl_q & timer_spec::CTRL_EN_BIT) != 0;
        return (pwm_en && en && (count_q < pwm_duty_q)) ? 1U : 0U;
    }

    uint8_t expected_timer_irq() const {
        bool irq_en = (ctrl_q & timer_spec::CTRL_IRQ_BIT) != 0;
        return ((status_match_q & 1U) && irq_en) ? 1U : 0U;
    }

    static std::string reg_name(uint32_t word_off) {
        switch (word_off) {
            case 0: return "CTRL";
            case 1: return "PRESCALER";
            case 2: return "COUNT";
            case 3: return "COMPARE";
            case 4: return "STATUS";
            case 5: return "PWM_DUTY";
            default: return "UNMAPPED";
        }
    }

    // Check current cycle outputs against Golden Model and log to CycleTraceLogger
    void check_and_step(const Timer_AXI_InTx& in_tx,
                        const Timer_AXI_OutTx& out_tx,
                        dv::CycleTraceLogger& log,
                        uint32_t seed) {
        // Compute expected outputs before posedge
        uint8_t  exp_arready = (r_state_q == RState::R_IDLE) ? 1U : 0U;
        uint8_t  exp_rvalid  = (r_state_q == RState::R_DATA) ? 1U : 0U;
        uint8_t  exp_rresp   = timer_spec::AXI_RESP_OKAY;
        uint8_t  exp_rlast   = (r_beat_q == r_len_q) ? 1U : 0U;
        uint32_t exp_rdata   = expected_rdata();
        uint8_t  exp_awready = (w_state_q == WState::W_IDLE) ? 1U : 0U;
        uint8_t  exp_wready  = (w_state_q == WState::W_DATA) ? 1U : 0U;
        uint8_t  exp_bvalid  = (w_state_q == WState::W_RESP) ? 1U : 0U;
        uint8_t  exp_bresp   = timer_spec::AXI_RESP_OKAY;
        uint8_t  exp_pwm     = expected_pwm_out();
        uint8_t  exp_irq     = expected_timer_irq();

        bool ar_hs = in_tx.bus_arvalid && out_tx.bus_arready;
        bool r_hs  = out_tx.bus_rvalid && in_tx.bus_rready;
        bool aw_hs = in_tx.bus_awvalid && out_tx.bus_awready;
        bool w_hs  = in_tx.bus_wvalid  && out_tx.bus_wready;
        bool b_hs  = out_tx.bus_bvalid && in_tx.bus_bready;

        std::string fail_msg;

        if (initialized && !in_tx.reset) {
            // Check all always-defined outputs
            std::ostringstream err;
            if (out_tx.bus_arready != exp_arready)
                err << "arready[exp=" << (int)exp_arready << " got=" << (int)out_tx.bus_arready << "] ";
            if (out_tx.bus_rvalid != exp_rvalid)
                err << "rvalid[exp=" << (int)exp_rvalid << " got=" << (int)out_tx.bus_rvalid << "] ";
            if (exp_rvalid) {
                if (out_tx.bus_rresp != exp_rresp)
                    err << "rresp[exp=" << (int)exp_rresp << " got=" << (int)out_tx.bus_rresp << "] ";
                if (out_tx.bus_rlast != exp_rlast)
                    err << "rlast[exp=" << (int)exp_rlast << " got=" << (int)out_tx.bus_rlast << "] ";
                if (out_tx.bus_rdata != exp_rdata)
                    err << "rdata[exp=" << dv::fmt_hex32(exp_rdata) << " got=" << dv::fmt_hex32(out_tx.bus_rdata) << "] ";
            }
            if (out_tx.bus_awready != exp_awready)
                err << "awready[exp=" << (int)exp_awready << " got=" << (int)out_tx.bus_awready << "] ";
            if (out_tx.bus_wready != exp_wready)
                err << "wready[exp=" << (int)exp_wready << " got=" << (int)out_tx.bus_wready << "] ";
            if (out_tx.bus_bvalid != exp_bvalid)
                err << "bvalid[exp=" << (int)exp_bvalid << " got=" << (int)out_tx.bus_bvalid << "] ";
            if (exp_bvalid && out_tx.bus_bresp != exp_bresp)
                err << "bresp[exp=" << (int)exp_bresp << " got=" << (int)out_tx.bus_bresp << "] ";
            if (out_tx.pwm_out != exp_pwm)
                err << "pwm_out[exp=" << (int)exp_pwm << " got=" << (int)out_tx.pwm_out << "] ";
            if (out_tx.timer_irq != exp_irq)
                err << "timer_irq[exp=" << (int)exp_irq << " got=" << (int)out_tx.timer_irq << "] ";

            fail_msg = err.str();

            // Count every verified event/beat/tick as a checked sequence
            bool is_check_event = r_hs || b_hs || !fail_msg.empty() ||
                                  (out_tx.pwm_out != prev_pwm) || (out_tx.timer_irq != prev_irq);
            if (is_check_event) {
                total_checked++;
                if (fail_msg.empty()) {
                    pass_count++;
                } else {
                    fail_count++;
                    if (fail_count <= max_fail_logs) {
                        std::cerr << "[FAIL] Seed=" << dv::fmt_hex32(seed)
                                  << " Cycle=" << in_tx.cycle
                                  << " SeqID=" << in_tx.seq_id
                                  << " | " << fail_msg
                                  << " (Golden: CTRL=" << dv::fmt_hex8(ctrl_q)
                                  << " PRESC=" << dv::fmt_hex32(prescaler_q)
                                  << " PCNT=" << presc_cnt_q
                                  << " CNT=" << dv::fmt_hex32(count_q)
                                  << " CMP=" << dv::fmt_hex32(compare_q)
                                  << " STAT=" << (int)status_match_q
                                  << " DUTY=" << dv::fmt_hex32(pwm_duty_q) << ")\n";
                    }
                }
            }

            // Functional coverage sampling (strictly black-box + spec state)
            if (exp_pwm) cov.hit("pwm/high");
            else if ((ctrl_q & timer_spec::CTRL_EN_BIT) && (ctrl_q & timer_spec::CTRL_PWM_BIT))
                cov.hit("pwm/low_while_en");

            if (exp_irq) cov.hit("irq/asserted");
            else if (status_match_q && !(ctrl_q & timer_spec::CTRL_IRQ_BIT))
                cov.hit("irq/masked");

            if (exp_rvalid && !in_tx.bus_rready) cov.hit("axi/rready_backpressure");
            if (exp_bvalid && !in_tx.bus_bready) cov.hit("axi/bready_backpressure");
            if ((r_state_q == RState::R_DATA || ar_hs) && (w_state_q != WState::W_IDLE || aw_hs))
                cov.hit("axi/concurrent_rw");

            if (r_hs) {
                uint32_t rw = (r_addr_q >> 2) & 0x3FFFU;
                if (rw <= 5) cov.hit("reg_rd/" + reg_name(rw));
                else         cov.hit("reg_rd/UNMAPPED_RAZ");
                if (r_len_q > 0 && exp_rlast) cov.hit("axi/burst_read");
            }
        }

        // Log row to cycle-collapsed trace
        if (log.is_open()) {
            std::ostringstream cols;
            cols << dv::fmt_seq_id(in_tx.seq_id, in_tx.reset != 0) << "|";
            if (ar_hs)      cols << " " << dv::fmt_hex32(in_tx.bus_araddr) << " |";
            else if (aw_hs) cols << " " << dv::fmt_hex32(in_tx.bus_awaddr) << " |";
            else if (r_hs)  cols << " " << dv::fmt_hex32(r_addr_q) << " |";
            else if (w_hs)  cols << " " << dv::fmt_hex32(w_addr_q) << " |";
            else            cols << "     -      |";

            if (w_hs)       cols << " " << dv::fmt_hex32(in_tx.bus_wdata) << " |";
            else            cols << "     -      |";

            if (r_hs)       cols << " " << dv::fmt_hex32(out_tx.bus_rdata) << " |";
            else            cols << "     -      |";

            cols << " " << (int)out_tx.pwm_out << " | " << (int)out_tx.timer_irq << " |";

            std::ostringstream ev;
            bool collapsible = false;
            std::string key;

            if (in_tx.reset) {
                collapsible = true;
                key = "RESET";
                ev << "DUT Reset asserted";
            } else if (!fail_msg.empty()) {
                collapsible = false;
                ev << "FAIL: " << fail_msg;
            } else if (ar_hs || r_hs || aw_hs || w_hs || b_hs ||
                       out_tx.pwm_out != prev_pwm || out_tx.timer_irq != prev_irq) {
                collapsible = false;
                if (ar_hs) ev << "AR(len=" << (int)in_tx.bus_arlen << ") ";
                if (r_hs)  ev << "R(" << reg_name((r_addr_q >> 2) & 0x3FFFU)
                              << (out_tx.bus_rlast ? ",LAST" : "") << ")->PASS ";
                if (aw_hs) ev << "AW(len=" << (int)in_tx.bus_awlen << ") ";
                if (w_hs)  ev << "W(" << reg_name((w_addr_q >> 2) & 0x3FFFU)
                              << ",strb=" << dv::fmt_hex8(in_tx.bus_wstrb)
                              << (in_tx.bus_wlast ? ",LAST" : "") << ") ";
                if (b_hs)  ev << "B(OKAY)->PASS ";
                if (out_tx.pwm_out != prev_pwm) ev << "PWM->" << (int)out_tx.pwm_out << " ";
                if (out_tx.timer_irq != prev_irq) ev << "IRQ->" << (int)out_tx.timer_irq << " ";
            } else {
                collapsible = true;
                key = std::string("IDLE_") + std::to_string(out_tx.pwm_out) + "_" + std::to_string(out_tx.timer_irq);
                ev << "IDLE/RUN";
            }
            log.log_row(in_tx.cycle, collapsible, key, cols.str(), ev.str());
        }

        prev_pwm = out_tx.pwm_out;
        prev_irq = out_tx.timer_irq;

        // --------------------------------------------------------------------
        // Step Golden Reference Model across Rising Clock Edge
        // --------------------------------------------------------------------
        if (in_tx.reset) {
            if (!initialized) cov.hit("reset/initial");
            else              cov.hit("reset/mid_flight");
            reset_model();
            return;
        }
        if (!initialized) return;

        // 1. Timer prescaler & counter next-state
        uint8_t  ctrl_n         = ctrl_q;
        uint32_t prescaler_n    = prescaler_q;
        uint32_t presc_cnt_n    = presc_cnt_q;
        uint32_t count_n        = count_q;
        uint32_t compare_n      = compare_q;
        uint8_t  status_match_n = status_match_q;
        uint32_t pwm_duty_n     = pwm_duty_q;

        bool timer_tick    = false;
        bool match_fired   = false;
        bool oneshot_clear = false;

        if ((ctrl_q & timer_spec::CTRL_EN_BIT) == 0) {
            presc_cnt_n = 0;
        } else {
            if (presc_cnt_q >= prescaler_q) {
                presc_cnt_n = 0;
                timer_tick  = true;
                if (prescaler_q == 0) cov.hit("timer/tick_presc0");
                else                  cov.hit("timer/tick_presc_gt0");

                if (count_q >= compare_q) {
                    match_fired    = true;
                    status_match_n = 1U;
                    if (ctrl_q & timer_spec::CTRL_AR_BIT) {
                        count_n = 0;
                        cov.hit("timer/match_autoreload");
                    } else {
                        ctrl_n &= static_cast<uint8_t>(~timer_spec::CTRL_EN_BIT);
                        oneshot_clear = true;
                        cov.hit("timer/match_oneshot");
                    }
                } else {
                    count_n = count_q + 1U;
                }
            } else {
                presc_cnt_n = presc_cnt_q + 1U;
            }
        }

        // 2. AXI4 Write Channel FSM & Register Updates (override tick on CTRL/COUNT)
        WState   w_state_n = w_state_q;
        uint32_t w_addr_n  = w_addr_q;

        switch (w_state_q) {
            case WState::W_IDLE:
                if (in_tx.bus_awvalid) {
                    w_addr_n  = in_tx.bus_awaddr;
                    w_state_n = WState::W_DATA;
                }
                break;
            case WState::W_DATA:
                if (in_tx.bus_wvalid) {
                    uint32_t ww = (w_addr_q >> 2) & 0x3FFFU;
                    if (in_tx.bus_wstrb == 0) {
                        cov.hit("wstrb/zero_filtered");
                    } else {
                        if (in_tx.bus_wstrb == 0xFU) cov.hit("wstrb/full");
                        else                         cov.hit("wstrb/partial");

                        switch (ww) {
                            case 0:  // CTRL
                                cov.hit("reg_wr/CTRL");
                                if (in_tx.bus_wstrb & 1U) {
                                    if (oneshot_clear) cov.hit("collision/oneshot_vs_ctrl_wr");
                                    ctrl_n = static_cast<uint8_t>(in_tx.bus_wdata & timer_spec::CTRL_MASK);
                                }
                                break;
                            case 1:  // PRESCALER (also clears presc_cnt_q)
                                cov.hit("reg_wr/PRESCALER");
                                if (presc_cnt_q > 0) cov.hit("timer/presc_wr_clears_cnt");
                                prescaler_n = timer_spec::apply_wstrb(prescaler_q, in_tx.bus_wdata, in_tx.bus_wstrb);
                                presc_cnt_n = 0;
                                break;
                            case 2:  // COUNT
                                cov.hit("reg_wr/COUNT");
                                if (timer_tick) cov.hit("collision/tick_vs_count_wr");
                                count_n = timer_spec::apply_wstrb(count_q, in_tx.bus_wdata, in_tx.bus_wstrb);
                                break;
                            case 3:  // COMPARE
                                cov.hit("reg_wr/COMPARE");
                                compare_n = timer_spec::apply_wstrb(compare_q, in_tx.bus_wdata, in_tx.bus_wstrb);
                                break;
                            case 4:  // STATUS (W1C bit 0; match_fired takes precedence!)
                                if ((in_tx.bus_wstrb & 1U) && (in_tx.bus_wdata & 1U)) {
                                    cov.hit("reg_wr/STATUS_W1C");
                                    if (match_fired) {
                                        cov.hit("collision/match_vs_w1c");
                                        status_match_n = 1U;
                                    } else {
                                        status_match_n = 0U;
                                    }
                                }
                                break;
                            case 5:  // PWM_DUTY
                                cov.hit("reg_wr/PWM_DUTY");
                                pwm_duty_n = timer_spec::apply_wstrb(pwm_duty_q, in_tx.bus_wdata, in_tx.bus_wstrb);
                                break;
                            default:
                                cov.hit("reg_wr/UNMAPPED_WI");
                                break;
                        }
                    }

                    if (in_tx.bus_wlast) {
                        w_state_n = WState::W_RESP;
                    } else {
                        cov.hit("axi/burst_write");
                        w_addr_n = w_addr_q + 4U;
                    }
                }
                break;
            case WState::W_RESP:
                if (in_tx.bus_bready) {
                    w_state_n = WState::W_IDLE;
                }
                break;
        }

        // 3. AXI4 Read Channel FSM
        RState   r_state_n = r_state_q;
        uint32_t r_addr_n  = r_addr_q;
        uint8_t  r_len_n   = r_len_q;
        uint8_t  r_beat_n  = r_beat_q;

        switch (r_state_q) {
            case RState::R_IDLE:
                if (in_tx.bus_arvalid) {
                    r_addr_n  = in_tx.bus_araddr;
                    r_len_n   = in_tx.bus_arlen;
                    r_beat_n  = 0;
                    r_state_n = RState::R_DATA;
                }
                break;
            case RState::R_DATA:
                if (in_tx.bus_rready) {
                    if (r_beat_q == r_len_q) {
                        r_state_n = RState::R_IDLE;
                    } else {
                        r_beat_n = static_cast<uint8_t>(r_beat_q + 1U);
                        r_addr_n = r_addr_q + 4U;
                    }
                }
                break;
        }

        // Commit next state
        ctrl_q         = ctrl_n;
        prescaler_q    = prescaler_n;
        presc_cnt_q    = presc_cnt_n;
        count_q        = count_n;
        compare_q      = compare_n;
        status_match_q = status_match_n;
        pwm_duty_q     = pwm_duty_n;
        w_state_q      = w_state_n;
        w_addr_q       = w_addr_n;
        r_state_q      = r_state_n;
        r_addr_q       = r_addr_n;
        r_len_q        = r_len_n;
        r_beat_q       = r_beat_n;
    }
};

// ----------------------------------------------------------------------------
// Main Simulation Entry Point
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../Timer_AXI.trace");
    dv::SimContext<VTimer_AXI_dv> sim(opt.vcd_trace, "Timer_AXI_waveform.vcd");

    Timer_AXI_Generator  gen;
    gen.generate(opt.seed, opt.len);
    Timer_AXI_Driver     drv;
    Timer_AXI_InMonitor  in_mon(sim.dut.get());
    Timer_AXI_OutMonitor out_mon(sim.dut.get());
    Timer_AXI_Checker    chk;
    dv::CycleTraceLogger log;

    const std::string hdr =
        "   Cycle    |  SeqID   |    Addr    |   WData    |   RData    | P | I | Event & Verdict";
    const std::string sep =
        "------------+----------+------------+------------+------------+---+---+-------------------------------------";
    if (!log.open(opt.trace_file_path, "Timer_AXI", opt.seed, hdr, sep, 112)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    const uint64_t MAX_CYCLES = 200000;
    while (!drv.done(gen) && sim.cycle < MAX_CYCLES) {
        drv.drive(sim.dut.get(), gen);
        sim.eval();

        auto in_tx  = in_mon.sample(sim.cycle);
        auto out_tx = out_mon.sample(sim.cycle, in_tx.seq_id);

        chk.check_and_step(in_tx, out_tx, log, opt.seed);
        drv.advance_on_posedge(sim.dut.get());

        sim.tick();
    }

    if (sim.cycle >= MAX_CYCLES) {
        std::cerr << "[TIMEOUT] Simulation exceeded " << MAX_CYCLES << " cycles (possible AXI deadlock)!\n";
        chk.fail_count++;
    }
    if (in_mon.proto_errors > 0 || out_mon.proto_errors > 0) {
        chk.fail_count += (in_mon.proto_errors + out_mon.proto_errors);
    }

    std::ostringstream cov_str;
    cov_str << chk.cov.covered_bins() << "/" << chk.cov.total_bins() << " bins ("
            << std::fixed << std::setprecision(1)
            << (chk.cov.total_bins() ? (100.0 * chk.cov.covered_bins() / chk.cov.total_bins()) : 0.0)
            << "%)";

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "Cov=" + cov_str.str());

    chk.cov.write_json(opt.cov_out_path, "Timer_AXI", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "Timer_AXI", opt.seed, sim.cycle, chk.total_checked,
        chk.pass_count, chk.fail_count,
        "verif/Top_Level/Timer_AXI/Timer_AXI.trace",
        {{"Functional Coverage", cov_str.str()},
         {"Protocol Errors", std::to_string(in_mon.proto_errors + out_mon.proto_errors)}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
