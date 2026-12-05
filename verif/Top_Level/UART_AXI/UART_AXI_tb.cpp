// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: UART_AXI (Top_Level)
// Location: verif/Top_Level/UART_AXI/UART_AXI_tb.cpp
// Derived strictly from RTL Documentation:
//   docs/rtl_docs_db/Top_Level/UART_AXI.json
//
// Architecture:
//   1. UART_AXI_Generator  : Directed + Corner + Negative/GIGO + Seeded Random
//   2. UART_AXI_Driver     : Concurrent AXI4 Read/Write + Serial RX + Reset driver
//                            with monotonically increasing seq_id
//   3. UART_AXI_InMonitor  : Strictly passive (const VUART_AXI_dv*) input sampler
//                            + AXI4 master stability checker
//   4. UART_AXI_OutMonitor : Strictly passive (const VUART_AXI_dv*) output sampler
//                            + AXI4 slave stability checker + 8N1 TX sniffer
//   5. UART_AXI_Checker    : Spec-derived cycle-accurate Golden Reference Model
//                            checking every output pin every cycle + coverage
// ============================================================================

#include "VUART_AXI_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

// ----------------------------------------------------------------------------
// Documented Register Map Constants (64 KB window: 0x1000_0000 - 0x1000_FFFF)
// ----------------------------------------------------------------------------
constexpr uint32_t UART_BASE      = 0x10000000U;
constexpr uint32_t REG_TXDATA     = 0x00U;  // word 0
constexpr uint32_t REG_RXDATA     = 0x04U;  // word 1
constexpr uint32_t REG_STATUS     = 0x08U;  // word 2
constexpr uint32_t REG_BAUD_DIV   = 0x0CU;  // word 3
constexpr uint32_t REG_CTRL       = 0x10U;  // word 4

constexpr uint16_t RESET_BAUD_DIV = 867U;
constexpr int      FIFO_DEPTH     = 16;

constexpr uint8_t CTRL_TX_EN      = 1U << 0;
constexpr uint8_t CTRL_RX_EN      = 1U << 1;
constexpr uint8_t CTRL_TX_IRQ_EN  = 1U << 2;
constexpr uint8_t CTRL_RX_IRQ_EN  = 1U << 3;
constexpr uint8_t CTRL_LOOPBACK   = 1U << 4;

constexpr uint8_t ST_TX_FULL      = 1U << 0;
constexpr uint8_t ST_TX_EMPTY     = 1U << 1;
constexpr uint8_t ST_RX_VALID     = 1U << 2;
constexpr uint8_t ST_RX_FULL      = 1U << 3;
constexpr uint8_t ST_TX_BUSY      = 1U << 4;
constexpr uint8_t ST_RX_OVERRUN   = 1U << 5;

enum class TxState : uint8_t { TX_IDLE = 0, TX_START = 1, TX_DATA = 2, TX_STOP = 3 };
enum class RxState : uint8_t { RX_IDLE = 0, RX_START = 1, RX_DATA = 2, RX_STOP = 3 };
enum class RState  : uint8_t { R_IDLE = 0, R_DATA = 1 };
enum class WState  : uint8_t { W_IDLE = 0, W_DATA = 1, W_RESP = 2 };

// ----------------------------------------------------------------------------
// Pin-Level Sample Structs (Sampled Exclusively by Passive Monitors)
// ----------------------------------------------------------------------------
struct UART_AXI_InSample {
    uint64_t cycle       = 0;
    uint8_t  reset       = 0;
    uint32_t bus_araddr  = 0;
    uint8_t  bus_arlen   = 0;
    uint8_t  bus_arsize  = 0;
    uint8_t  bus_arburst = 0;
    uint8_t  bus_arvalid = 0;
    uint8_t  bus_rready  = 0;
    uint32_t bus_awaddr  = 0;
    uint8_t  bus_awlen   = 0;
    uint8_t  bus_awsize  = 0;
    uint8_t  bus_awburst = 0;
    uint8_t  bus_awvalid = 0;
    uint32_t bus_wdata   = 0;
    uint8_t  bus_wstrb   = 0;
    uint8_t  bus_wlast   = 0;
    uint8_t  bus_wvalid  = 0;
    uint8_t  bus_bready  = 0;
    uint8_t  uart_rx     = 1;
};

struct UART_AXI_OutSample {
    uint64_t cycle       = 0;
    uint8_t  bus_arready = 0;
    uint32_t bus_rdata   = 0;
    uint8_t  bus_rresp   = 0;
    uint8_t  bus_rlast   = 0;
    uint8_t  bus_rvalid  = 0;
    uint8_t  bus_awready = 0;
    uint8_t  bus_wready  = 0;
    uint8_t  bus_bresp   = 0;
    uint8_t  bus_bvalid  = 0;
    uint8_t  uart_tx     = 1;
    uint8_t  uart_irq    = 0;
};

// ----------------------------------------------------------------------------
// High-Level Stimulus Commands Produced by Generator, Consumed by Driver
// ----------------------------------------------------------------------------
enum class CmdKind : uint8_t {
    RESET,
    AXI_READ,       // Single or INCR burst read
    AXI_WRITE,      // Single or INCR burst write
    AXI_SIMUL_RW,   // Concurrent AXI read + write issued on the same cycle
    RX_FRAME,       // Queue an external 8N1 frame on uart_rx (normal, bad stop, or glitch)
    WAIT_CYCLES     // Idle / wait for serial framing to progress
};

struct AxiWriteBeat {
    uint32_t data  = 0;
    uint8_t  strb  = 0xF;
    int      delay = 0;  // wvalid bubble cycles before presenting beat
};

struct UART_Cmd {
    CmdKind                  kind        = CmdKind::WAIT_CYCLES;
    uint64_t                 seq_id      = 0;  // Assigned by Driver
    dv::NegPolicy            neg_policy  = dv::NegPolicy::NORMAL;
    std::string              desc;

    // Reset / Wait
    int                      cycles      = 1;

    // AXI Read fields
    uint32_t                 araddr      = UART_BASE;
    uint8_t                  arlen       = 0;
    uint8_t                  arsize      = 2;  // 4B
    uint8_t                  arburst     = 1;  // INCR
    std::vector<int>         rready_wait;      // Stall cycles per read beat

    // AXI Write fields
    uint32_t                 awaddr      = UART_BASE;
    uint8_t                  awsize      = 2;
    uint8_t                  awburst     = 1;
    std::vector<AxiWriteBeat> wbeats;
    int                      bready_wait = 0;

    // External Serial RX frame fields
    uint8_t                  rx_byte     = 0;
    uint16_t                 rx_baud_div = 3;
    bool                     rx_bad_stop = false;
    bool                     rx_glitch   = false;
    int                      glitch_len  = 1;  // Low pulse cycles for false start glitch
    bool                     rx_blocking = true;  // Wait for frame to finish before next cmd
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + Negative/GIGO + Seeded Constrained-Random
// ============================================================================
class UART_AXI_Generator {
public:
    std::deque<UART_Cmd> cmds;

    static UART_Cmd make_reset(int cycles, const std::string& desc) {
        UART_Cmd c;
        c.kind   = CmdKind::RESET;
        c.cycles = cycles;
        c.desc   = desc;
        return c;
    }

    static UART_Cmd make_wait(int cycles, const std::string& desc = "Wait") {
        UART_Cmd c;
        c.kind   = CmdKind::WAIT_CYCLES;
        c.cycles = cycles;
        c.desc   = desc;
        return c;
    }

    static UART_Cmd make_read(uint32_t offset, uint8_t arlen = 0,
                              std::vector<int> rwait = {},
                              dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                              const std::string& desc = "") {
        UART_Cmd c;
        c.kind        = CmdKind::AXI_READ;
        c.araddr      = UART_BASE + offset;
        c.arlen       = arlen;
        c.rready_wait = std::move(rwait);
        c.neg_policy  = pol;
        c.desc        = desc.empty() ? ("RD +" + dv::fmt_hex16(static_cast<uint16_t>(offset))) : desc;
        return c;
    }

    static UART_Cmd make_write(uint32_t offset, uint32_t data, uint8_t strb = 0xF,
                               int wdelay = 0, int bwait = 0,
                               dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                               const std::string& desc = "") {
        UART_Cmd c;
        c.kind        = CmdKind::AXI_WRITE;
        c.awaddr      = UART_BASE + offset;
        c.wbeats      = {AxiWriteBeat{data, strb, wdelay}};
        c.bready_wait = bwait;
        c.neg_policy  = pol;
        c.desc        = desc.empty() ? ("WR +" + dv::fmt_hex16(static_cast<uint16_t>(offset))) : desc;
        return c;
    }

    static UART_Cmd make_write_burst(uint32_t offset, std::vector<AxiWriteBeat> beats,
                                     int bwait = 0, const std::string& desc = "WR_BURST") {
        UART_Cmd c;
        c.kind        = CmdKind::AXI_WRITE;
        c.awaddr      = UART_BASE + offset;
        c.wbeats      = std::move(beats);
        c.bready_wait = bwait;
        c.desc        = desc;
        return c;
    }

    static UART_Cmd make_rx_frame(uint8_t byte_val, uint16_t baud_div,
                                  bool bad_stop = false, bool blocking = true,
                                  const std::string& desc = "") {
        UART_Cmd c;
        c.kind        = CmdKind::RX_FRAME;
        c.rx_byte     = byte_val;
        c.rx_baud_div = baud_div;
        c.rx_bad_stop = bad_stop;
        c.rx_glitch   = false;
        c.rx_blocking = blocking;
        c.neg_policy  = bad_stop ? dv::NegPolicy::DOC_ERROR : dv::NegPolicy::NORMAL;
        c.desc        = desc.empty() ? ("RX_FRAME " + dv::fmt_hex8(byte_val)) : desc;
        return c;
    }

    static UART_Cmd make_rx_glitch(int pulse_cycles, uint16_t baud_div,
                                   const std::string& desc = "RX_GLITCH") {
        UART_Cmd c;
        c.kind        = CmdKind::RX_FRAME;
        c.rx_baud_div = baud_div;
        c.rx_glitch   = true;
        c.glitch_len  = pulse_cycles;
        c.rx_blocking = true;
        c.neg_policy  = dv::NegPolicy::DOC_ERROR;
        c.desc        = desc;
        return c;
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // --------------------------------------------------------------------
        // Phase 1: Initial Reset & Default Register Verification
        // --------------------------------------------------------------------
        cmds.push_back(make_reset(4, "Initial Sync Reset"));
        cmds.push_back(make_read(REG_TXDATA,   0, {}, dv::NegPolicy::NORMAL, "Reset RD TXDATA"));
        cmds.push_back(make_read(REG_RXDATA,   0, {}, dv::NegPolicy::NORMAL, "Reset RD RXDATA"));
        cmds.push_back(make_read(REG_STATUS,   0, {}, dv::NegPolicy::NORMAL, "Reset RD STATUS"));
        cmds.push_back(make_read(REG_BAUD_DIV, 0, {}, dv::NegPolicy::NORMAL, "Reset RD BAUD_DIV"));
        cmds.push_back(make_read(REG_CTRL,     0, {}, dv::NegPolicy::NORMAL, "Reset RD CTRL"));

        // --------------------------------------------------------------------
        // Phase 2: Register RW, Byte Strobes, Zero-Strobe & Unmapped RAZ/WI
        // --------------------------------------------------------------------
        // Zero-strobe writes must have zero side effects
        cmds.push_back(make_write(REG_BAUD_DIV, 0x12345678U, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "Zero-strb BAUD_DIV"));
        cmds.push_back(make_read(REG_BAUD_DIV, 0, {}, dv::NegPolicy::NORMAL, "Verify BAUD_DIV unchanged"));
        cmds.push_back(make_write(REG_CTRL, 0x1FU, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "Zero-strb CTRL"));
        cmds.push_back(make_read(REG_CTRL, 0, {}, dv::NegPolicy::NORMAL, "Verify CTRL unchanged"));
        cmds.push_back(make_write(REG_TXDATA, 0xAAU, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "Zero-strb TXDATA"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify TX still empty"));

        // Byte-strobed BAUD_DIV writes (wstrb[0], wstrb[1], wstrb[3:2])
        cmds.push_back(make_write(REG_BAUD_DIV, 0xFFFF00A5U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV strb=0x1"));
        cmds.push_back(make_read(REG_BAUD_DIV));
        cmds.push_back(make_write(REG_BAUD_DIV, 0xFFFF5A00U, 0x2, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV strb=0x2"));
        cmds.push_back(make_read(REG_BAUD_DIV));
        cmds.push_back(make_write(REG_BAUD_DIV, 0xBEEF1234U, 0xC, 0, 0, dv::NegPolicy::DOC_ERROR, "BAUD_DIV strb=0xC ignored"));
        cmds.push_back(make_read(REG_BAUD_DIV));
        cmds.push_back(make_write(REG_BAUD_DIV, 0x12340003U, 0x3, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV=3 strb=0x3"));
        cmds.push_back(make_read(REG_BAUD_DIV));

        // CTRL masking & non-byte0 strobe ignored
        cmds.push_back(make_write(REG_CTRL, 0xFFFFFFE0U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "CTRL upper bits masked"));
        cmds.push_back(make_read(REG_CTRL));
        cmds.push_back(make_write(REG_CTRL, 0x0000FF1FU, 0x2, 0, 0, dv::NegPolicy::DOC_ERROR, "CTRL strb=0x2 ignored"));
        cmds.push_back(make_read(REG_CTRL));

        // Write to RXDATA ignored, unmapped offsets RAZ/WI
        cmds.push_back(make_write(REG_RXDATA, 0xDEADBEEFU, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "WR RXDATA ignored"));
        cmds.push_back(make_read(REG_RXDATA));
        cmds.push_back(make_write(0x14U, 0xCAFEBABEU, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "WR unmapped +0x14"));
        cmds.push_back(make_read(0x14U, 0, {}, dv::NegPolicy::DOC_ERROR, "RD unmapped +0x14"));
        cmds.push_back(make_write(0xFFFCU, 0x11223344U, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "WR unmapped +0xFFFC"));
        cmds.push_back(make_read(0xFFFCU, 0, {}, dv::NegPolicy::DOC_ERROR, "RD unmapped +0xFFFC"));

        // --------------------------------------------------------------------
        // Phase 3: TX FIFO Full/Overflow & 8N1 Serialization (baud_div=0, 1, 3)
        // --------------------------------------------------------------------
        // Fill TX FIFO to depth 16 with tx_en=0, then attempt 17th push (dropped)
        cmds.push_back(make_write(REG_CTRL, 0x00U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Disable TX/RX"));
        cmds.push_back(make_write(REG_BAUD_DIV, 0x0001U, 0x3, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV=1"));
        const std::array<uint8_t, 16> tx_corner_bytes = {
            0x00, 0xFF, 0x55, 0xAA, 0x01, 0x80, 0x0F, 0xF0,
            0x7F, 0xFE, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC
        };
        for (int i = 0; i < FIFO_DEPTH; ++i) {
            cmds.push_back(make_write(REG_TXDATA, tx_corner_bytes[i], 0x1, 0, 0,
                                      dv::NegPolicy::NORMAL, "TX FIFO fill #" + std::to_string(i)));
        }
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify tx_full=1"));
        cmds.push_back(make_read(REG_TXDATA, 0, {}, dv::NegPolicy::NORMAL, "Verify TXDATA[31]=1"));
        // 17th push while full -> dropped
        cmds.push_back(make_write(REG_TXDATA, 0xEEU, 0x1, 0, 0, dv::NegPolicy::DOC_ERROR, "TX FIFO full drop"));
        // Enable TX and let all 16 bytes transmit (16 * 10 bits * 2 cycles = 320 cycles + margin)
        cmds.push_back(make_write(REG_CTRL, CTRL_TX_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Enable TX"));
        cmds.push_back(make_wait(20, "TX mid-flight"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify tx_busy=1"));
        cmds.push_back(make_wait(340, "Drain 16 TX bytes"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify TX drained"));

        // Test baud_div = 0 (1 cycle/bit)
        cmds.push_back(make_write(REG_BAUD_DIV, 0x0000U, 0x3, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV=0"));
        cmds.push_back(make_write(REG_TXDATA, 0xA5U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "TX 0xA5 @ div=0"));
        cmds.push_back(make_write(REG_TXDATA, 0x5AU, 0x1, 0, 0, dv::NegPolicy::NORMAL, "TX 0x5A @ div=0"));
        cmds.push_back(make_wait(30, "Drain div=0 TX"));

        // --------------------------------------------------------------------
        // Phase 4: External RX Path, Glitch Rejection, Framing Error, Overrun+W1C
        // --------------------------------------------------------------------
        cmds.push_back(make_write(REG_BAUD_DIV, 0x0003U, 0x3, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV=3 for RX"));
        // rx_en = 0 -> frame must be ignored
        cmds.push_back(make_write(REG_CTRL, 0x00U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "RX disabled"));
        cmds.push_back(make_rx_frame(0x42U, 3, false, true, "RX ignored (rx_en=0)"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify RX still empty"));

        // Enable RX
        cmds.push_back(make_write(REG_CTRL, CTRL_RX_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Enable RX"));
        // False start glitch (1 cycle low pulse < midpoint when baud_div=3)
        cmds.push_back(make_rx_glitch(1, 3, "False start glitch (1c)"));
        cmds.push_back(make_wait(10, "Post-glitch settle"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify glitch rejected"));

        // Framing error (stop bit = 0) -> byte not pushed
        cmds.push_back(make_rx_frame(0x99U, 3, true, true, "RX bad stop bit"));
        cmds.push_back(make_wait(10, "Post-framing-err settle"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify bad-stop dropped"));

        // Receive valid bytes at baud_div=0 as well
        cmds.push_back(make_write(REG_BAUD_DIV, 0x0000U, 0x3, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV=0 for RX"));
        cmds.push_back(make_rx_frame(0x3CU, 0, false, true, "RX 0x3C @ div=0"));
        cmds.push_back(make_rx_frame(0xC3U, 0, false, true, "RX 0xC3 @ div=0"));
        cmds.push_back(make_wait(6, "RX sync flush"));
        cmds.push_back(make_read(REG_RXDATA, 0, {}, dv::NegPolicy::NORMAL, "Pop RX 0x3C"));
        cmds.push_back(make_read(REG_RXDATA, 0, {}, dv::NegPolicy::NORMAL, "Pop RX 0xC3"));
        cmds.push_back(make_read(REG_RXDATA, 0, {}, dv::NegPolicy::NORMAL, "Pop RX empty"));

        // Fill RX FIFO to 16 entries + trigger overrun on 17th byte, then test W1C
        cmds.push_back(make_write(REG_BAUD_DIV, 0x0001U, 0x3, 0, 0, dv::NegPolicy::NORMAL, "BAUD_DIV=1 for RX full"));
        for (int i = 0; i < FIFO_DEPTH; ++i) {
            cmds.push_back(make_rx_frame(static_cast<uint8_t>(0xA0U + i), 1, false, true,
                                         "RX fill #" + std::to_string(i)));
        }
        cmds.push_back(make_wait(6, "RX full settle"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify rx_full=1"));
        // 17th byte -> sets rx_overrun=1
        cmds.push_back(make_rx_frame(0xFFU, 1, false, true, "RX 17th byte -> overrun"));
        cmds.push_back(make_wait(6, "RX overrun settle"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify rx_overrun=1"));
        // Non-W1C writes should NOT clear rx_overrun
        cmds.push_back(make_write(REG_STATUS, 0x00U, 0x1, 0, 0, dv::NegPolicy::DOC_ERROR, "STATUS WR 0 (no clear)"));
        cmds.push_back(make_read(REG_STATUS));
        cmds.push_back(make_write(REG_STATUS, 0x20U, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "STATUS W1C strb=0"));
        cmds.push_back(make_read(REG_STATUS));
        // Actual W1C clears rx_overrun
        cmds.push_back(make_write(REG_STATUS, 0x20U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "STATUS W1C clear overrun"));
        cmds.push_back(make_read(REG_STATUS, 0, {}, dv::NegPolicy::NORMAL, "Verify rx_overrun=0"));
        // Drain all 16 preserved bytes
        for (int i = 0; i < FIFO_DEPTH; ++i) {
            cmds.push_back(make_read(REG_RXDATA, 0, {}, dv::NegPolicy::NORMAL, "Drain RX #" + std::to_string(i)));
        }

        // --------------------------------------------------------------------
        // Phase 5: Internal Loopback (CTRL.loopback=1) at baud_div=0 & 2
        // --------------------------------------------------------------------
        for (uint16_t div : {uint16_t(0), uint16_t(2)}) {
            cmds.push_back(make_write(REG_BAUD_DIV, div, 0x3, 0, 0, dv::NegPolicy::NORMAL,
                                      "Loopback BAUD_DIV=" + std::to_string(div)));
            cmds.push_back(make_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK, 0x1, 0, 0,
                                      dv::NegPolicy::NORMAL, "Enable Loopback"));
            // Drive external uart_rx low glitch concurrently to prove uart_rx is ignored in loopback
            cmds.push_back(make_rx_frame(0x00U, div, true, false, "Ignored ext RX during loopback"));
            cmds.push_back(make_write(REG_TXDATA, 0x5AU, 0x1));
            cmds.push_back(make_write(REG_TXDATA, 0xA5U, 0x1));
            cmds.push_back(make_write(REG_TXDATA, 0x00U, 0x1));
            cmds.push_back(make_write(REG_TXDATA, 0xFFU, 0x1));
            cmds.push_back(make_wait(4 * 10 * (div + 1) + 20, "Wait loopback frames"));
            for (int i = 0; i < 4; ++i) {
                cmds.push_back(make_read(REG_RXDATA, 0, {}, dv::NegPolicy::NORMAL, "Loopback RD RXDATA"));
            }
        }

        // --------------------------------------------------------------------
        // Phase 6: Interrupt Matrix (tx_irq_en x rx_irq_en x FIFO states)
        // --------------------------------------------------------------------
        cmds.push_back(make_write(REG_BAUD_DIV, 0x0001U, 0x3));
        // TX empty, RX empty -> test all 4 IRQ enable combinations
        cmds.push_back(make_write(REG_CTRL, 0x00U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "IRQ: none"));
        cmds.push_back(make_write(REG_CTRL, CTRL_TX_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "IRQ: tx_en & tx_empty=1"));
        cmds.push_back(make_write(REG_CTRL, CTRL_RX_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "IRQ: rx_en & rx_empty=1"));
        cmds.push_back(make_write(REG_CTRL, CTRL_TX_IRQ_EN | CTRL_RX_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "IRQ: both"));
        // Push 1 byte into TX FIFO (tx_en=0) -> tx_empty=0 -> tx_irq drops
        cmds.push_back(make_write(REG_TXDATA, 0x77U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "IRQ: tx_empty->0"));
        // Enable TX+RX loopback + both IRQs -> TX empties (tx_irq=1), RX receives (rx_irq=1)
        cmds.push_back(make_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK | CTRL_RX_IRQ_EN, 0x1, 0, 0,
                                  dv::NegPolicy::NORMAL, "IRQ: loopback rx_irq_en"));
        cmds.push_back(make_wait(35, "Wait loopback IRQ"));
        cmds.push_back(make_read(REG_RXDATA, 0, {}, dv::NegPolicy::NORMAL, "Pop RX -> rx_irq clears"));

        // --------------------------------------------------------------------
        // Phase 7: AXI4 INCR Bursts, Backpressure, & Concurrent R+W
        // --------------------------------------------------------------------
        // 5-beat INCR read burst across +0x00..+0x10 with rready backpressure
        cmds.push_back(make_read(REG_TXDATA, 4, {0, 2, 1, 0, 3}, dv::NegPolicy::NORMAL, "5-beat INCR RD burst"));
        // 2-beat INCR write burst to BAUD_DIV (+0x0C) and CTRL (+0x10) with wvalid/bready stalls
        cmds.push_back(make_write_burst(
            REG_BAUD_DIV,
            {AxiWriteBeat{0x0002U, 0x3, 2}, AxiWriteBeat{CTRL_TX_EN | CTRL_RX_EN, 0x1, 1}},
            3, "2-beat INCR WR burst"));
        cmds.push_back(make_read(REG_BAUD_DIV, 1, {1, 0}, dv::NegPolicy::NORMAL, "Verify burst WR"));

        // Simultaneous AXI Read + Write on the exact same cycle
        {
            UART_Cmd sim_rw;
            sim_rw.kind        = CmdKind::AXI_SIMUL_RW;
            sim_rw.araddr      = UART_BASE + REG_STATUS;
            sim_rw.arlen       = 1;  // 2-beat read: STATUS, BAUD_DIV
            sim_rw.rready_wait = {1, 0};
            sim_rw.awaddr      = UART_BASE + REG_TXDATA;
            sim_rw.wbeats      = {AxiWriteBeat{0x55U, 0x1, 0}};
            sim_rw.bready_wait = 2;
            sim_rw.desc        = "Concurrent AXI R+W";
            cmds.push_back(sim_rw);
        }
        cmds.push_back(make_wait(40, "Drain concurrent TX"));

        // --------------------------------------------------------------------
        // Phase 8: Seeded Constrained-Random Full-Duplex Stress + Mid-Flight Reset
        // --------------------------------------------------------------------
        const uint64_t rand_len = rng.pick_test_length(80, 140, len_override);
        enum class RandOp { WR_TX, RD_RX, RD_STATUS, WR_BAUD, WR_CTRL, BURST_RD, SIMUL_RW, RX_INJECT, RX_ERR, UNMAPPED, WAIT };
        dv::WeightedPicker<RandOp> picker;
        picker.add(RandOp::WR_TX,     20)
              .add(RandOp::RD_RX,     18)
              .add(RandOp::RD_STATUS, 12)
              .add(RandOp::WR_BAUD,    6)
              .add(RandOp::WR_CTRL,   10)
              .add(RandOp::BURST_RD,   6)
              .add(RandOp::SIMUL_RW,   8)
              .add(RandOp::RX_INJECT, 12)
              .add(RandOp::RX_ERR,     4)
              .add(RandOp::UNMAPPED,   5)
              .add(RandOp::WAIT,       8);

        const std::array<uint16_t, 6> baud_pool = {0, 1, 2, 3, 5, 7};
        uint16_t tracked_baud = 2;
        bool     mid_reset_done = false;

        for (uint64_t i = 0; i < rand_len; ++i) {
            if (!mid_reset_done && i == rand_len / 2) {
                mid_reset_done = true;
                cmds.push_back(make_reset(3, "Mid-flight Sync Reset"));
                tracked_baud = RESET_BAUD_DIV;
                cmds.push_back(make_read(REG_BAUD_DIV, 0, {}, dv::NegPolicy::NORMAL, "Post-mid-reset BAUD_DIV"));
                cmds.push_back(make_read(REG_STATUS,   0, {}, dv::NegPolicy::NORMAL, "Post-mid-reset STATUS"));
                tracked_baud = rng.pick_one(baud_pool);
                cmds.push_back(make_write(REG_BAUD_DIV, tracked_baud, 0x3, 0, 0, dv::NegPolicy::NORMAL, "Restore fast BAUD_DIV"));
                cmds.push_back(make_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | (rng.chance(40) ? CTRL_LOOPBACK : 0), 0x1));
                continue;
            }

            switch (picker.pick(rng)) {
                case RandOp::WR_TX: {
                    uint8_t byte_v = static_cast<uint8_t>(rng.u32() & 0xFFU);
                    uint8_t strb   = rng.chance(15) ? static_cast<uint8_t>(rng.range_u32(0, 15)) : 0x1;
                    cmds.push_back(make_write(REG_TXDATA, byte_v, strb,
                                              rng.range_int(0, 2), rng.range_int(0, 2),
                                              (strb & 1U) ? dv::NegPolicy::NORMAL : dv::NegPolicy::DOC_ERROR,
                                              "Rand WR TXDATA"));
                    break;
                }
                case RandOp::RD_RX:
                    cmds.push_back(make_read(REG_RXDATA, 0, {rng.range_int(0, 2)},
                                             dv::NegPolicy::NORMAL, "Rand RD RXDATA"));
                    break;
                case RandOp::RD_STATUS:
                    if (rng.chance(30)) {
                        cmds.push_back(make_write(REG_STATUS, rng.chance(70) ? 0x20U : 0x00U,
                                                  rng.chance(85) ? 0x1 : 0x0, 0, 0,
                                                  dv::NegPolicy::NORMAL, "Rand WR STATUS W1C"));
                    } else {
                        cmds.push_back(make_read(REG_STATUS, 0, {rng.range_int(0, 2)},
                                                 dv::NegPolicy::NORMAL, "Rand RD STATUS"));
                    }
                    break;
                case RandOp::WR_BAUD: {
                    uint16_t b = rng.pick_one(baud_pool);
                    uint8_t strb = rng.chance(80) ? 0x3 : static_cast<uint8_t>(rng.range_u32(0, 15));
                    if ((strb & 0x3) == 0x3) tracked_baud = b;
                    else if (strb & 0x1) tracked_baud = static_cast<uint16_t>((tracked_baud & 0xFF00U) | (b & 0x00FFU));
                    else if (strb & 0x2) tracked_baud = static_cast<uint16_t>((tracked_baud & 0x00FFU) | (b & 0xFF00U));
                    cmds.push_back(make_write(REG_BAUD_DIV, b, strb, rng.range_int(0, 1), rng.range_int(0, 1),
                                              dv::NegPolicy::NORMAL, "Rand WR BAUD_DIV"));
                    break;
                }
                case RandOp::WR_CTRL: {
                    uint8_t ctrl = static_cast<uint8_t>(rng.range_u32(0, 0x3F));
                    uint8_t strb = rng.chance(85) ? 0x1 : 0x0;
                    cmds.push_back(make_write(REG_CTRL, ctrl, strb, 0, rng.range_int(0, 2),
                                              dv::NegPolicy::NORMAL, "Rand WR CTRL"));
                    break;
                }
                case RandOp::BURST_RD: {
                    uint8_t len = static_cast<uint8_t>(rng.range_u32(1, 5));
                    std::vector<int> rw;
                    for (int k = 0; k <= len; ++k) rw.push_back(rng.range_int(0, 2));
                    uint32_t off = rng.range_u32(0, 6) * 4U;
                    cmds.push_back(make_read(off, len, rw, dv::NegPolicy::NORMAL, "Rand Burst RD"));
                    break;
                }
                case RandOp::SIMUL_RW: {
                    UART_Cmd sim_rw;
                    sim_rw.kind        = CmdKind::AXI_SIMUL_RW;
                    sim_rw.araddr      = UART_BASE + (rng.range_u32(0, 5) * 4U);
                    sim_rw.arlen       = static_cast<uint8_t>(rng.range_u32(0, 2));
                    for (int k = 0; k <= sim_rw.arlen; ++k) sim_rw.rready_wait.push_back(rng.range_int(0, 2));
                    uint32_t woff      = rng.chance(60) ? REG_TXDATA : (rng.range_u32(0, 5) * 4U);
                    sim_rw.awaddr      = UART_BASE + woff;
                    uint32_t wdata     = (woff == REG_BAUD_DIV) ? rng.pick_one(baud_pool) : rng.u32();
                    if (woff == REG_BAUD_DIV) tracked_baud = static_cast<uint16_t>(wdata);
                    sim_rw.wbeats      = {AxiWriteBeat{wdata, 0x3, rng.range_int(0, 1)}};
                    sim_rw.bready_wait = rng.range_int(0, 2);
                    sim_rw.desc        = "Rand Simul R+W";
                    cmds.push_back(sim_rw);
                    break;
                }
                case RandOp::RX_INJECT: {
                    uint8_t byte_v = static_cast<uint8_t>(rng.u32() & 0xFFU);
                    uint16_t bd = (tracked_baud <= 8) ? tracked_baud : 2;
                    cmds.push_back(make_rx_frame(byte_v, bd, false, rng.chance(40), "Rand RX Frame"));
                    break;
                }
                case RandOp::RX_ERR: {
                    uint16_t bd = (tracked_baud <= 8) ? tracked_baud : 3;
                    if (bd >= 2 && rng.chance(50)) {
                        cmds.push_back(make_rx_glitch(1, bd, "Rand RX Glitch"));
                    } else {
                        cmds.push_back(make_rx_frame(static_cast<uint8_t>(rng.u32() & 0xFFU), bd, true, false,
                                                     "Rand RX BadStop"));
                    }
                    break;
                }
                case RandOp::UNMAPPED: {
                    uint32_t off = rng.range_u32(5, 64) * 4U;
                    if (rng.chance(50)) {
                        cmds.push_back(make_write(off, rng.u32(), static_cast<uint8_t>(rng.range_u32(0, 15)),
                                                  0, 0, dv::NegPolicy::DOC_ERROR, "Rand WR Unmapped"));
                    } else {
                        cmds.push_back(make_read(off, 0, {}, dv::NegPolicy::DOC_ERROR, "Rand RD Unmapped"));
                    }
                    break;
                }
                case RandOp::WAIT:
                    cmds.push_back(make_wait(rng.range_int(5, 35), "Rand Wait"));
                    break;
            }
        }
        cmds.push_back(make_wait(20, "Final Drain"));
    }

    bool empty() const { return cmds.empty(); }
    UART_Cmd pop() {
        UART_Cmd c = std::move(cmds.front());
        cmds.pop_front();
        return c;
    }
};

// ============================================================================
// 2. DRIVER: Drives DUT Input Pins per AXI4 + 8N1 Serial Protocol with seq_id
// ============================================================================
class UART_AXI_Driver {
public:
    uint64_t next_seq_id = 1;

    // Active command states
    int reset_rem = 0;
    int wait_rem  = 0;

    // AXI Read Channel Driver FSM
    struct RdDrv {
        bool             active      = false;
        uint64_t         seq_id      = 0;
        bool             ar_sent     = false;
        uint32_t         araddr      = 0;
        uint8_t          arlen       = 0;
        uint8_t          arsize      = 2;
        uint8_t          arburst     = 1;
        uint8_t          beat_idx    = 0;
        int              rwait_rem   = 0;
        std::vector<int> rready_wait;
    } rd;

    // AXI Write Channel Driver FSM
    struct WrDrv {
        bool                      active      = false;
        uint64_t                  seq_id      = 0;
        bool                      aw_sent     = false;
        bool                      w_done      = false;
        uint32_t                  awaddr      = 0;
        uint8_t                   awsize      = 2;
        uint8_t                   awburst     = 1;
        size_t                    w_idx       = 0;
        int                       wdelay_rem  = 0;
        int                       bwait_rem   = 0;
        std::vector<AxiWriteBeat> wbeats;
    } wr;

    // External Serial RX Pin Driver (8N1 bit-banger)
    struct RxSerialDrv {
        bool                 active    = false;
        bool                 blocking  = false;
        uint64_t             seq_id    = 0;
        std::vector<uint8_t> bit_seq;  // Per-cycle uart_rx pin values
        size_t               idx       = 0;
    } rx_ser;

    void init_pins(VUART_AXI_dv* dut) {
        dut->reset       = 1;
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
        dut->uart_rx     = 1;
    }

    bool busy_for_next_cmd() const {
        if (reset_rem > 0 || wait_rem > 0) return true;
        if (rd.active || wr.active) return true;
        if (rx_ser.active && rx_ser.blocking) return true;
        return false;
    }

    bool all_idle() const {
        return reset_rem == 0 && wait_rem == 0 && !rd.active && !wr.active && !rx_ser.active;
    }

    void start_cmd(UART_Cmd cmd) {
        cmd.seq_id = next_seq_id++;
        switch (cmd.kind) {
            case CmdKind::RESET:
                reset_rem = cmd.cycles;
                // Abort any ongoing background serial RX on reset
                rx_ser = RxSerialDrv{};
                break;
            case CmdKind::WAIT_CYCLES:
                wait_rem = cmd.cycles;
                break;
            case CmdKind::AXI_READ:
                start_rd(cmd);
                break;
            case CmdKind::AXI_WRITE:
                start_wr(cmd);
                break;
            case CmdKind::AXI_SIMUL_RW:
                start_rd(cmd);
                start_wr(cmd);
                break;
            case CmdKind::RX_FRAME:
                if (!rx_ser.active) {
                    start_rx(cmd);
                }
                break;
        }
    }

    // Drive combinational inputs for the current cycle (called while clk == 0)
    void drive_pins(VUART_AXI_dv* dut) {
        if (reset_rem > 0) {
            init_pins(dut);
            dut->reset = 1;
            return;
        }
        dut->reset = 0;

        // Read channel
        if (rd.active) {
            if (!rd.ar_sent) {
                dut->bus_araddr  = rd.araddr;
                dut->bus_arlen   = rd.arlen;
                dut->bus_arsize  = rd.arsize;
                dut->bus_arburst = rd.arburst;
                dut->bus_arvalid = 1;
                dut->bus_rready  = 0;
            } else {
                dut->bus_arvalid = 0;
                dut->bus_rready  = (rd.rwait_rem == 0) ? 1 : 0;
            }
        } else {
            dut->bus_arvalid = 0;
            dut->bus_rready  = 0;
        }

        // Write channel
        if (wr.active) {
            if (!wr.aw_sent) {
                dut->bus_awaddr  = wr.awaddr;
                dut->bus_awlen   = static_cast<uint8_t>(wr.wbeats.size() - 1);
                dut->bus_awsize  = wr.awsize;
                dut->bus_awburst = wr.awburst;
                dut->bus_awvalid = 1;
                dut->bus_wvalid  = 0;
                dut->bus_bready  = 0;
            } else if (!wr.w_done) {
                dut->bus_awvalid = 0;
                dut->bus_bready  = 0;
                if (wr.wdelay_rem == 0) {
                    const auto& b = wr.wbeats[wr.w_idx];
                    dut->bus_wdata  = b.data;
                    dut->bus_wstrb  = b.strb & 0xFU;
                    dut->bus_wlast  = (wr.w_idx + 1 == wr.wbeats.size()) ? 1 : 0;
                    dut->bus_wvalid = 1;
                } else {
                    dut->bus_wvalid = 0;
                    dut->bus_wlast  = 0;
                }
            } else {
                dut->bus_awvalid = 0;
                dut->bus_wvalid  = 0;
                dut->bus_wlast   = 0;
                dut->bus_bready  = (wr.bwait_rem == 0) ? 1 : 0;
            }
        } else {
            dut->bus_awvalid = 0;
            dut->bus_wvalid  = 0;
            dut->bus_wlast   = 0;
            dut->bus_bready  = 0;
        }

        // External serial RX pin
        if (rx_ser.active && rx_ser.idx < rx_ser.bit_seq.size()) {
            dut->uart_rx = rx_ser.bit_seq[rx_ser.idx];
        } else {
            dut->uart_rx = 1;
        }
    }

    // Advance driver state on the rising clock edge based on DUT handshakes
    void on_posedge(const VUART_AXI_dv* dut) {
        if (reset_rem > 0) {
            reset_rem--;
            return;
        }
        if (wait_rem > 0) {
            wait_rem--;
        }

        // Advance Read Driver
        if (rd.active) {
            if (!rd.ar_sent) {
                if (dut->bus_arvalid && dut->bus_arready) {
                    rd.ar_sent   = true;
                    rd.beat_idx  = 0;
                    rd.rwait_rem = (!rd.rready_wait.empty()) ? rd.rready_wait[0] : 0;
                }
            } else {
                if (dut->bus_rvalid && dut->bus_rready) {
                    if (dut->bus_rlast || rd.beat_idx == rd.arlen) {
                        rd.active = false;
                    } else {
                        rd.beat_idx++;
                        rd.rwait_rem = (rd.beat_idx < rd.rready_wait.size()) ? rd.rready_wait[rd.beat_idx] : 0;
                    }
                } else if (rd.rwait_rem > 0) {
                    rd.rwait_rem--;
                }
            }
        }

        // Advance Write Driver
        if (wr.active) {
            if (!wr.aw_sent) {
                if (dut->bus_awvalid && dut->bus_awready) {
                    wr.aw_sent    = true;
                    wr.w_idx      = 0;
                    wr.wdelay_rem = wr.wbeats[0].delay;
                }
            } else if (!wr.w_done) {
                if (dut->bus_wvalid && dut->bus_wready) {
                    if (wr.w_idx + 1 == wr.wbeats.size()) {
                        wr.w_done = true;
                    } else {
                        wr.w_idx++;
                        wr.wdelay_rem = wr.wbeats[wr.w_idx].delay;
                    }
                } else if (wr.wdelay_rem > 0) {
                    wr.wdelay_rem--;
                }
            } else {
                if (dut->bus_bvalid && dut->bus_bready) {
                    wr.active = false;
                } else if (wr.bwait_rem > 0) {
                    wr.bwait_rem--;
                }
            }
        }

        // Advance Serial RX Driver
        if (rx_ser.active) {
            rx_ser.idx++;
            if (rx_ser.idx >= rx_ser.bit_seq.size()) {
                rx_ser.active = false;
            }
        }
    }

private:
    void start_rd(const UART_Cmd& cmd) {
        rd             = RdDrv{};
        rd.active      = true;
        rd.seq_id      = cmd.seq_id;
        rd.araddr      = cmd.araddr;
        rd.arlen       = cmd.arlen;
        rd.arsize      = cmd.arsize;
        rd.arburst     = cmd.arburst;
        rd.rready_wait = cmd.rready_wait;
    }

    void start_wr(const UART_Cmd& cmd) {
        wr             = WrDrv{};
        wr.active      = true;
        wr.seq_id      = cmd.seq_id;
        wr.awaddr      = cmd.awaddr;
        wr.awsize      = cmd.awsize;
        wr.awburst     = cmd.awburst;
        wr.wbeats      = cmd.wbeats;
        wr.bwait_rem   = cmd.bready_wait;
    }

    void start_rx(const UART_Cmd& cmd) {
        rx_ser          = RxSerialDrv{};
        rx_ser.active   = true;
        rx_ser.blocking = cmd.rx_blocking;
        rx_ser.seq_id   = cmd.seq_id;
        int bit_cyc     = static_cast<int>(cmd.rx_baud_div) + 1;

        if (cmd.rx_glitch) {
            for (int c = 0; c < cmd.glitch_len; ++c) rx_ser.bit_seq.push_back(0);
            for (int c = 0; c < bit_cyc + 2; ++c) rx_ser.bit_seq.push_back(1);
            return;
        }

        // Start bit (0)
        for (int c = 0; c < bit_cyc; ++c) rx_ser.bit_seq.push_back(0);
        // 8 data bits LSB-first
        for (int b = 0; b < 8; ++b) {
            uint8_t bit_v = (cmd.rx_byte >> b) & 1U;
            for (int c = 0; c < bit_cyc; ++c) rx_ser.bit_seq.push_back(bit_v);
        }
        // Stop bit (1 for valid, 0 for framing error)
        uint8_t stop_v = cmd.rx_bad_stop ? 0 : 1;
        for (int c = 0; c < bit_cyc; ++c) rx_ser.bit_seq.push_back(stop_v);
        // Inter-frame idle high (at least 1 bit period + 2 cycles for 2-FF sync)
        for (int c = 0; c < bit_cyc + 2; ++c) rx_ser.bit_seq.push_back(1);
    }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Strictly const VUART_AXI_dv* ONLY)
// ============================================================================
class UART_AXI_InMonitor {
public:
    const VUART_AXI_dv* dut;
    uint64_t            mon_seq_id = 0;

    // AXI4 master stability tracking
    bool     ar_held = false;
    uint32_t ar_addr_hold = 0;
    uint8_t  ar_len_hold  = 0;

    bool     aw_held = false;
    uint32_t aw_addr_hold = 0;
    uint8_t  aw_len_hold  = 0;

    bool     w_held = false;
    uint32_t w_data_hold = 0;
    uint8_t  w_strb_hold = 0;
    uint8_t  w_last_hold = 0;

    explicit UART_AXI_InMonitor(const VUART_AXI_dv* d) : dut(d) {}

    UART_AXI_InSample sample(uint64_t cycle, std::string& proto_err) {
        UART_AXI_InSample s;
        s.cycle       = cycle;
        s.reset       = dut->reset & 1U;
        s.bus_araddr  = dut->bus_araddr;
        s.bus_arlen   = dut->bus_arlen;
        s.bus_arsize  = dut->bus_arsize & 7U;
        s.bus_arburst = dut->bus_arburst & 3U;
        s.bus_arvalid = dut->bus_arvalid & 1U;
        s.bus_rready  = dut->bus_rready & 1U;
        s.bus_awaddr  = dut->bus_awaddr;
        s.bus_awlen   = dut->bus_awlen;
        s.bus_awsize  = dut->bus_awsize & 7U;
        s.bus_awburst = dut->bus_awburst & 3U;
        s.bus_awvalid = dut->bus_awvalid & 1U;
        s.bus_wdata   = dut->bus_wdata;
        s.bus_wstrb   = dut->bus_wstrb & 0xFU;
        s.bus_wlast   = dut->bus_wlast & 1U;
        s.bus_wvalid  = dut->bus_wvalid & 1U;
        s.bus_bready  = dut->bus_bready & 1U;
        s.uart_rx     = dut->uart_rx & 1U;

        if (s.reset) {
            ar_held = aw_held = w_held = false;
            return s;
        }

        // Check AR stability while stalled
        if (ar_held) {
            if (!s.bus_arvalid || s.bus_araddr != ar_addr_hold || s.bus_arlen != ar_len_hold) {
                proto_err = "Master AR payload changed while arvalid && !arready";
            }
        }
        ar_held = (s.bus_arvalid && !(dut->bus_arready & 1U));
        if (ar_held) { ar_addr_hold = s.bus_araddr; ar_len_hold = s.bus_arlen; }

        // Check AW stability while stalled
        if (aw_held) {
            if (!s.bus_awvalid || s.bus_awaddr != aw_addr_hold || s.bus_awlen != aw_len_hold) {
                proto_err = "Master AW payload changed while awvalid && !awready";
            }
        }
        aw_held = (s.bus_awvalid && !(dut->bus_awready & 1U));
        if (aw_held) { aw_addr_hold = s.bus_awaddr; aw_len_hold = s.bus_awlen; }

        // Check W stability while stalled
        if (w_held) {
            if (!s.bus_wvalid || s.bus_wdata != w_data_hold || s.bus_wstrb != w_strb_hold || s.bus_wlast != w_last_hold) {
                proto_err = "Master W payload changed while wvalid && !wready";
            }
        }
        w_held = (s.bus_wvalid && !(dut->bus_wready & 1U));
        if (w_held) { w_data_hold = s.bus_wdata; w_strb_hold = s.bus_wstrb; w_last_hold = s.bus_wlast; }

        if ((s.bus_arvalid && (dut->bus_arready & 1U)) || (s.bus_awvalid && (dut->bus_awready & 1U))) {
            mon_seq_id++;
        }
        return s;
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Strictly const VUART_AXI_dv* ONLY)
// ============================================================================
class UART_AXI_OutMonitor {
public:
    const VUART_AXI_dv* dut;

    // AXI4 slave stability tracking
    bool     r_held = false;
    uint32_t r_data_hold = 0;
    uint8_t  r_resp_hold = 0;
    uint8_t  r_last_hold = 0;

    bool     b_held = false;
    uint8_t  b_resp_hold = 0;

    explicit UART_AXI_OutMonitor(const VUART_AXI_dv* d) : dut(d) {}

    UART_AXI_OutSample sample(uint64_t cycle, std::string& proto_err) {
        UART_AXI_OutSample s;
        s.cycle       = cycle;
        s.bus_arready = dut->bus_arready & 1U;
        s.bus_rdata   = dut->bus_rdata;
        s.bus_rresp   = dut->bus_rresp & 3U;
        s.bus_rlast   = dut->bus_rlast & 1U;
        s.bus_rvalid  = dut->bus_rvalid & 1U;
        s.bus_awready = dut->bus_awready & 1U;
        s.bus_wready  = dut->bus_wready & 1U;
        s.bus_bresp   = dut->bus_bresp & 3U;
        s.bus_bvalid  = dut->bus_bvalid & 1U;
        s.uart_tx     = dut->uart_tx & 1U;
        s.uart_irq    = dut->uart_irq & 1U;

        if (dut->reset & 1U) {
            r_held = b_held = false;
            return s;
        }

        if (r_held) {
            if (!s.bus_rvalid || s.bus_rdata != r_data_hold || s.bus_rresp != r_resp_hold || s.bus_rlast != r_last_hold) {
                proto_err = "Slave R payload changed while rvalid && !rready";
            }
        }
        r_held = (s.bus_rvalid && !(dut->bus_rready & 1U));
        if (r_held) { r_data_hold = s.bus_rdata; r_resp_hold = s.bus_rresp; r_last_hold = s.bus_rlast; }

        if (b_held) {
            if (!s.bus_bvalid || s.bus_bresp != b_resp_hold) {
                proto_err = "Slave B payload changed while bvalid && !bready";
            }
        }
        b_held = (s.bus_bvalid && !(dut->bus_bready & 1U));
        if (b_held) { b_resp_hold = s.bus_bresp; }

        return s;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD: Spec-Derived Cycle-Accurate Golden Reference Model
// ============================================================================
class UART_AXI_Checker {
public:
    // Golden Architectural State (per docs/rtl_docs_db/Top_Level/UART_AXI.json)
    bool     initialized  = false;

    // FIFOs (5-bit pointers with MSB wrap bit)
    std::array<uint8_t, FIFO_DEPTH> tx_fifo{};
    uint8_t tx_wr_ptr = 0;
    uint8_t tx_rd_ptr = 0;

    std::array<uint8_t, FIFO_DEPTH> rx_fifo{};
    uint8_t rx_wr_ptr = 0;
    uint8_t rx_rd_ptr = 0;

    // Registers
    uint16_t baud_div_q   = RESET_BAUD_DIV;
    uint8_t  ctrl_q       = 0;
    bool     rx_overrun_q = false;

    // 2-FF RX synchronizer
    uint8_t  rx_sync1_q   = 1;
    uint8_t  rx_sync2_q   = 1;

    // TX FSM
    TxState  tx_state     = TxState::TX_IDLE;
    uint16_t tx_clk_cnt_q = 0;
    uint8_t  tx_bit_cnt_q = 0;
    uint8_t  tx_shift_q   = 0;

    // RX FSM
    RxState  rx_state     = RxState::RX_IDLE;
    uint16_t rx_clk_cnt_q = 0;
    uint8_t  rx_bit_cnt_q = 0;
    uint8_t  rx_shift_q   = 0;

    // AXI4 Read FSM
    RState   r_state      = RState::R_IDLE;
    uint32_t r_addr_q     = 0;
    uint8_t  r_len_q      = 0;
    uint8_t  r_beat_q     = 0;
    uint32_t r_rdata_q    = 0;

    // AXI4 Write FSM
    WState   w_state      = WState::W_IDLE;
    uint32_t w_addr_q     = 0;

    // Metrics
    int total_checked     = 0;
    int pass_count        = 0;
    int fail_count        = 0;
    int cycle_pin_checks  = 0;
    int tx_bytes_sent     = 0;
    int rx_bytes_rcvd     = 0;
    int axi_r_beats       = 0;
    int axi_w_resps       = 0;

    dv::CoverageCollector cov;

    UART_AXI_Checker() {
        // Pre-register functional coverage bins
        cov.define("reset/sync_reset", 2);
        cov.define("axi/read_txdata", 1);
        cov.define("axi/read_rxdata_valid", 1);
        cov.define("axi/read_rxdata_empty", 1);
        cov.define("axi/read_status", 1);
        cov.define("axi/read_baud_div", 1);
        cov.define("axi/read_ctrl", 1);
        cov.define("axi/read_unmapped", 1);
        cov.define("axi/read_burst", 1);
        cov.define("axi/read_backpressure", 1);
        cov.define("axi/write_txdata_push", 1);
        cov.define("axi/write_txdata_full_drop", 1);
        cov.define("axi/write_rxdata_ignored", 1);
        cov.define("axi/write_status_w1c_clear", 1);
        cov.define("axi/write_baud_strb_lo", 1);
        cov.define("axi/write_baud_strb_hi", 1);
        cov.define("axi/write_baud_strb_both", 1);
        cov.define("axi/write_ctrl", 1);
        cov.define("axi/write_zero_strb", 1);
        cov.define("axi/write_unmapped", 1);
        cov.define("axi/write_burst", 1);
        cov.define("axi/write_bready_stall", 1);
        cov.define("axi/simultaneous_rw", 1);
        cov.define("tx/frame_complete", 16);
        cov.define("tx/baud_div_zero", 1);
        cov.define("tx/fifo_full", 1);
        cov.define("rx/frame_complete", 16);
        cov.define("rx/baud_div_zero", 1);
        cov.define("rx/false_start_glitch", 1);
        cov.define("rx/framing_error_drop", 1);
        cov.define("rx/fifo_full", 1);
        cov.define("rx/overrun_set", 1);
        cov.define("loopback/frame_received", 4);
        cov.define("irq/tx_irq_assert", 1);
        cov.define("irq/rx_irq_assert", 1);
        cov.define("irq/deassert", 1);
    }

    // Combinational FIFO & Status Helpers
    bool tx_empty() const { return tx_wr_ptr == tx_rd_ptr; }
    bool tx_full()  const { return ((tx_wr_ptr ^ tx_rd_ptr) & 0x1FU) == FIFO_DEPTH; }
    bool rx_empty() const { return rx_wr_ptr == rx_rd_ptr; }
    bool rx_full()  const { return ((rx_wr_ptr ^ rx_rd_ptr) & 0x1FU) == FIFO_DEPTH; }
    bool tx_busy()  const { return tx_state != TxState::TX_IDLE; }

    bool ctrl_tx_en()     const { return (ctrl_q & CTRL_TX_EN) != 0; }
    bool ctrl_rx_en()     const { return (ctrl_q & CTRL_RX_EN) != 0; }
    bool ctrl_tx_irq_en() const { return (ctrl_q & CTRL_TX_IRQ_EN) != 0; }
    bool ctrl_rx_irq_en() const { return (ctrl_q & CTRL_RX_IRQ_EN) != 0; }
    bool ctrl_loopback()  const { return (ctrl_q & CTRL_LOOPBACK) != 0; }

    uint8_t exp_uart_tx() const {
        switch (tx_state) {
            case TxState::TX_IDLE:  return 1;
            case TxState::TX_START: return 0;
            case TxState::TX_DATA:  return tx_shift_q & 1U;
            case TxState::TX_STOP:  return 1;
        }
        return 1;
    }

    uint8_t exp_uart_irq() const {
        return ((ctrl_tx_irq_en() && tx_empty()) || (ctrl_rx_irq_en() && !rx_empty())) ? 1 : 0;
    }

    static uint32_t read_reg_from_state(uint32_t addr,
                                        bool t_full, bool t_empty,
                                        bool r_empty, bool r_full,
                                        bool t_busy, bool r_overrun,
                                        uint8_t rx_front,
                                        uint16_t baud, uint8_t ctrl) {
        uint32_t word_off = (addr >> 2) & 0x3FFFU;
        switch (word_off) {
            case 0:  // +0x00 TXDATA
                return t_full ? 0x80000000U : 0x00000000U;
            case 1:  // +0x04 RXDATA
                return r_empty ? 0x80000000U : static_cast<uint32_t>(rx_front);
            case 2: {  // +0x08 STATUS
                uint32_t st = 0;
                if (t_full)    st |= ST_TX_FULL;
                if (t_empty)   st |= ST_TX_EMPTY;
                if (!r_empty)  st |= ST_RX_VALID;
                if (r_full)    st |= ST_RX_FULL;
                if (t_busy)    st |= ST_TX_BUSY;
                if (r_overrun) st |= ST_RX_OVERRUN;
                return st;
            }
            case 3:  // +0x0C BAUD_DIV
                return static_cast<uint32_t>(baud);
            case 4:  // +0x10 CTRL
                return static_cast<uint32_t>(ctrl & 0x1FU);
            default:
                return 0x00000000U;
        }
    }

    uint32_t exp_rdata() const {
        return r_rdata_q;
    }

    // Compare ALL DUT outputs against Golden Model BEFORE the clock rising edge
    bool check_outputs(const UART_AXI_InSample& in, const UART_AXI_OutSample& out,
                       uint64_t seq_id, const std::string& proto_err, std::string& event_out) {
        if (!initialized) return true;

        std::ostringstream errs;
        if (!proto_err.empty()) {
            errs << "PROTO[" << proto_err << "] ";
        }

        const uint8_t exp_arready = (r_state == RState::R_IDLE) ? 1 : 0;
        const uint8_t exp_rvalid  = (r_state == RState::R_DATA) ? 1 : 0;
        const uint8_t exp_rlast   = (r_state == RState::R_DATA && r_beat_q == r_len_q) ? 1 : 0;
        const uint8_t exp_awready = (w_state == WState::W_IDLE) ? 1 : 0;
        const uint8_t exp_wready  = (w_state == WState::W_DATA) ? 1 : 0;
        const uint8_t exp_bvalid  = (w_state == WState::W_RESP) ? 1 : 0;
        const uint8_t exp_tx      = exp_uart_tx();
        const uint8_t exp_irq     = exp_uart_irq();

        if (out.bus_arready != exp_arready) errs << "arready(exp=" << int(exp_arready) << " got=" << int(out.bus_arready) << ") ";
        if (out.bus_rvalid  != exp_rvalid)  errs << "rvalid(exp="  << int(exp_rvalid)  << " got=" << int(out.bus_rvalid)  << ") ";
        if (exp_rvalid) {
            const uint32_t erd = exp_rdata();
            if (out.bus_rdata != erd)       errs << "rdata(exp=" << dv::fmt_hex32(erd) << " got=" << dv::fmt_hex32(out.bus_rdata) << ") ";
            if (out.bus_rresp != 0)         errs << "rresp(exp=0 got=" << int(out.bus_rresp) << ") ";
            if (out.bus_rlast != exp_rlast) errs << "rlast(exp=" << int(exp_rlast) << " got=" << int(out.bus_rlast) << ") ";
        }
        if (out.bus_awready != exp_awready) errs << "awready(exp=" << int(exp_awready) << " got=" << int(out.bus_awready) << ") ";
        if (out.bus_wready  != exp_wready)  errs << "wready(exp="  << int(exp_wready)  << " got=" << int(out.bus_wready)  << ") ";
        if (out.bus_bvalid  != exp_bvalid)  errs << "bvalid(exp="  << int(exp_bvalid)  << " got=" << int(out.bus_bvalid)  << ") ";
        if (exp_bvalid && out.bus_bresp != 0) {
            errs << "bresp(exp=0 got=" << int(out.bus_bresp) << ") ";
        }
        if (out.uart_tx  != exp_tx)  errs << "uart_tx(exp="  << int(exp_tx)  << " got=" << int(out.uart_tx)  << ") ";
        if (out.uart_irq != exp_irq) errs << "uart_irq(exp=" << int(exp_irq) << " got=" << int(out.uart_irq) << ") ";

        cycle_pin_checks++;

        // Coverage for IRQ
        if (exp_irq) {
            if (ctrl_tx_irq_en() && tx_empty())  cov.hit("irq/tx_irq_assert");
            if (ctrl_rx_irq_en() && !rx_empty()) cov.hit("irq/rx_irq_assert");
        } else {
            cov.hit("irq/deassert");
        }

        // Coverage for AXI backpressure & simultaneous R+W
        if (exp_rvalid && !in.bus_rready) cov.hit("axi/read_backpressure");
        if (exp_bvalid && !in.bus_bready) cov.hit("axi/write_bready_stall");
        if (r_state == RState::R_DATA && (w_state == WState::W_DATA || w_state == WState::W_RESP)) {
            cov.hit("axi/simultaneous_rw");
        }

        const std::string err_str = errs.str();
        if (!err_str.empty()) {
            total_checked++;
            fail_count++;
            event_out = "FAIL [" + err_str + "]";
            if (fail_count <= 20) {
                std::cerr << "[FAIL] cycle=" << out.cycle << " seq_id=" << seq_id
                          << " " << err_str << "\n";
            }
            return false;
        }

        // Count transaction-level verified events
        bool r_hs = (exp_rvalid && in.bus_rready);
        bool b_hs = (exp_bvalid && in.bus_bready);
        if (r_hs) {
            axi_r_beats++;
            total_checked++;
            pass_count++;
            uint32_t word_off = (r_addr_q >> 2) & 0x3FFFU;
            if (word_off == 0) cov.hit("axi/read_txdata");
            else if (word_off == 1) cov.hit(rx_empty() ? "axi/read_rxdata_empty" : "axi/read_rxdata_valid");
            else if (word_off == 2) cov.hit("axi/read_status");
            else if (word_off == 3) cov.hit("axi/read_baud_div");
            else if (word_off == 4) cov.hit("axi/read_ctrl");
            else cov.hit("axi/read_unmapped");
            if (r_len_q > 0 && exp_rlast) cov.hit("axi/read_burst");
        }
        if (b_hs) {
            axi_w_resps++;
            total_checked++;
            pass_count++;
        }
        return true;
    }

    // Advance Golden Reference Model by one rising clock edge using sampled inputs
    void step_posedge(const UART_AXI_InSample& in, std::string& extra_event) {
        if (in.reset) {
            initialized  = true;
            tx_wr_ptr    = 0;
            tx_rd_ptr    = 0;
            rx_wr_ptr    = 0;
            rx_rd_ptr    = 0;
            baud_div_q   = RESET_BAUD_DIV;
            ctrl_q       = 0;
            rx_overrun_q = false;
            rx_sync1_q   = 1;
            rx_sync2_q   = 1;
            tx_state     = TxState::TX_IDLE;
            tx_clk_cnt_q = 0;
            tx_bit_cnt_q = 0;
            tx_shift_q   = 0;
            rx_state     = RxState::RX_IDLE;
            rx_clk_cnt_q = 0;
            rx_bit_cnt_q = 0;
            rx_shift_q   = 0;
            r_state      = RState::R_IDLE;
            r_addr_q     = 0;
            r_len_q      = 0;
            r_beat_q     = 0;
            r_rdata_q    = 0;
            w_state      = WState::W_IDLE;
            w_addr_q     = 0;
            cov.hit("reset/sync_reset");
            return;
        }

        // Snapshot pre-edge state for true synchronous non-blocking semantics
        const bool     pre_tx_empty   = tx_empty();
        const bool     pre_tx_full    = tx_full();
        const bool     pre_rx_empty   = rx_empty();
        const bool     pre_rx_full    = rx_full();
        const bool     pre_tx_busy    = tx_busy();
        const bool     pre_rx_overrun = rx_overrun_q;
        const uint8_t  pre_rx_front   = rx_fifo[rx_rd_ptr & (FIFO_DEPTH - 1)];
        const uint8_t  pre_uart_tx    = exp_uart_tx();
        const uint16_t pre_baud       = baud_div_q;
        const uint8_t  pre_ctrl       = ctrl_q;
        const uint8_t  pre_sync1      = rx_sync1_q;
        const uint8_t  pre_sync2      = rx_sync2_q;

        // 1. 2-FF RX synchronizer
        uint8_t rx_line_in = ((pre_ctrl & CTRL_LOOPBACK) != 0) ? pre_uart_tx : (in.uart_rx & 1U);
        rx_sync1_q = rx_line_in;
        rx_sync2_q = pre_sync1;

        // 2. TX FSM
        switch (tx_state) {
            case TxState::TX_IDLE:
                if (((pre_ctrl & CTRL_TX_EN) != 0) && !pre_tx_empty) {
                    tx_shift_q   = tx_fifo[tx_rd_ptr & (FIFO_DEPTH - 1)];
                    tx_rd_ptr    = (tx_rd_ptr + 1) & 0x1FU;
                    tx_clk_cnt_q = pre_baud;
                    tx_bit_cnt_q = 0;
                    tx_state     = TxState::TX_START;
                }
                break;
            case TxState::TX_START:
                if (tx_clk_cnt_q == 0) {
                    tx_clk_cnt_q = pre_baud;
                    tx_state     = TxState::TX_DATA;
                } else {
                    tx_clk_cnt_q--;
                }
                break;
            case TxState::TX_DATA:
                if (tx_clk_cnt_q == 0) {
                    tx_shift_q   = static_cast<uint8_t>(tx_shift_q >> 1);
                    tx_clk_cnt_q = pre_baud;
                    if (tx_bit_cnt_q == 7) {
                        tx_state = TxState::TX_STOP;
                    } else {
                        tx_bit_cnt_q++;
                    }
                } else {
                    tx_clk_cnt_q--;
                }
                break;
            case TxState::TX_STOP:
                if (tx_clk_cnt_q == 0) {
                    tx_state = TxState::TX_IDLE;
                    tx_bytes_sent++;
                    total_checked++;
                    pass_count++;
                    cov.hit("tx/frame_complete");
                    if (pre_baud == 0) cov.hit("tx/baud_div_zero");
                    extra_event += " TX_DONE";
                } else {
                    tx_clk_cnt_q--;
                }
                break;
        }

        // 3. RX FSM
        bool rx_set_overrun = false;
        switch (rx_state) {
            case RxState::RX_IDLE:
                if (((pre_ctrl & CTRL_RX_EN) != 0) && (pre_sync2 == 0)) {
                    rx_bit_cnt_q = 0;
                    if (pre_baud == 0) {
                        rx_clk_cnt_q = 0;
                        rx_state     = RxState::RX_DATA;
                    } else {
                        rx_clk_cnt_q = static_cast<uint16_t>(pre_baud >> 1);
                        rx_state     = RxState::RX_START;
                    }
                }
                break;
            case RxState::RX_START:
                if (rx_clk_cnt_q == 0) {
                    if (pre_sync2 == 0) {
                        rx_clk_cnt_q = pre_baud;
                        rx_state     = RxState::RX_DATA;
                    } else {
                        rx_state = RxState::RX_IDLE;
                        cov.hit("rx/false_start_glitch");
                        extra_event += " RX_GLITCH_REJ";
                    }
                } else {
                    rx_clk_cnt_q--;
                }
                break;
            case RxState::RX_DATA:
                if (rx_clk_cnt_q == 0) {
                    rx_shift_q   = static_cast<uint8_t>((pre_sync2 << 7) | (rx_shift_q >> 1));
                    rx_clk_cnt_q = pre_baud;
                    if (rx_bit_cnt_q == 7) {
                        rx_state = RxState::RX_STOP;
                    } else {
                        rx_bit_cnt_q++;
                    }
                } else {
                    rx_clk_cnt_q--;
                }
                break;
            case RxState::RX_STOP:
                if (rx_clk_cnt_q == 0) {
                    if (pre_sync2 == 1) {
                        if (!pre_rx_full) {
                            rx_fifo[rx_wr_ptr & (FIFO_DEPTH - 1)] = rx_shift_q;
                            rx_wr_ptr = (rx_wr_ptr + 1) & 0x1FU;
                            rx_bytes_rcvd++;
                            total_checked++;
                            pass_count++;
                            cov.hit("rx/frame_complete");
                            if (pre_baud == 0) cov.hit("rx/baud_div_zero");
                            if ((pre_ctrl & CTRL_LOOPBACK) != 0) cov.hit("loopback/frame_received");
                            if (rx_full()) cov.hit("rx/fifo_full");
                            extra_event += " RX_PUSH(" + dv::fmt_hex8(rx_shift_q) + ")";
                        } else {
                            rx_set_overrun = true;
                            cov.hit("rx/overrun_set");
                            extra_event += " RX_OVERRUN";
                        }
                    } else {
                        cov.hit("rx/framing_error_drop");
                        extra_event += " RX_FRM_ERR";
                    }
                    rx_state = RxState::RX_IDLE;
                } else {
                    rx_clk_cnt_q--;
                }
                break;
        }

        // 4. AXI4 Read Channel FSM
        if (r_state == RState::R_IDLE) {
            if (in.bus_arvalid) {
                r_addr_q  = in.bus_araddr;
                r_len_q   = in.bus_arlen;
                r_beat_q  = 0;
                r_rdata_q = read_reg_from_state(in.bus_araddr,
                                                pre_tx_full, pre_tx_empty,
                                                pre_rx_empty, pre_rx_full,
                                                pre_tx_busy, pre_rx_overrun,
                                                pre_rx_front, pre_baud, pre_ctrl);
                r_state   = RState::R_DATA;
            }
        } else {  // R_DATA
            if (in.bus_rready) {
                uint32_t word_off = (r_addr_q >> 2) & 0x3FFFU;
                if (word_off == 1 && !pre_rx_empty) {
                    rx_rd_ptr = (rx_rd_ptr + 1) & 0x1FU;
                }
                if (r_beat_q == r_len_q) {
                    r_state = RState::R_IDLE;
                } else {
                    uint32_t next_addr = r_addr_q + 4U;
                    r_beat_q++;
                    r_addr_q  = next_addr;
                    r_rdata_q = read_reg_from_state(next_addr,
                                                    pre_tx_full, pre_tx_empty,
                                                    pre_rx_empty, pre_rx_full,
                                                    pre_tx_busy, pre_rx_overrun,
                                                    pre_rx_front, pre_baud, pre_ctrl);
                }
            }
        }

        // 5. AXI4 Write Channel FSM
        bool w1c_clear_overrun = false;
        if (w_state == WState::W_IDLE) {
            if (in.bus_awvalid) {
                w_addr_q = in.bus_awaddr;
                w_state  = WState::W_DATA;
            }
        } else if (w_state == WState::W_DATA) {
            if (in.bus_wvalid) {
                if (in.bus_wstrb == 0) {
                    cov.hit("axi/write_zero_strb");
                } else {
                    uint32_t word_off = (w_addr_q >> 2) & 0x3FFFU;
                    switch (word_off) {
                        case 0:  // TXDATA
                            if (in.bus_wstrb & 0x1U) {
                                if (!pre_tx_full) {
                                    tx_fifo[tx_wr_ptr & (FIFO_DEPTH - 1)] = static_cast<uint8_t>(in.bus_wdata & 0xFFU);
                                    tx_wr_ptr = (tx_wr_ptr + 1) & 0x1FU;
                                    cov.hit("axi/write_txdata_push");
                                    if (tx_full()) cov.hit("tx/fifo_full");
                                } else {
                                    cov.hit("axi/write_txdata_full_drop");
                                }
                            }
                            break;
                        case 1:  // RXDATA (write ignored)
                            cov.hit("axi/write_rxdata_ignored");
                            break;
                        case 2:  // STATUS (W1C bit 5)
                            if ((in.bus_wstrb & 0x1U) && ((in.bus_wdata & ST_RX_OVERRUN) != 0)) {
                                w1c_clear_overrun = true;
                                if (rx_overrun_q) cov.hit("axi/write_status_w1c_clear");
                            }
                            break;
                        case 3:  // BAUD_DIV (byte-strobed [15:0])
                            if ((in.bus_wstrb & 0x3U) == 0x3U) {
                                baud_div_q = static_cast<uint16_t>(in.bus_wdata & 0xFFFFU);
                                cov.hit("axi/write_baud_strb_both");
                            } else if (in.bus_wstrb & 0x1U) {
                                baud_div_q = static_cast<uint16_t>((baud_div_q & 0xFF00U) | (in.bus_wdata & 0x00FFU));
                                cov.hit("axi/write_baud_strb_lo");
                            } else if (in.bus_wstrb & 0x2U) {
                                baud_div_q = static_cast<uint16_t>((baud_div_q & 0x00FFU) | (in.bus_wdata & 0xFF00U));
                                cov.hit("axi/write_baud_strb_hi");
                            }
                            break;
                        case 4:  // CTRL ([4:0], wstrb[0])
                            if (in.bus_wstrb & 0x1U) {
                                ctrl_q = static_cast<uint8_t>(in.bus_wdata & 0x1FU);
                                cov.hit("axi/write_ctrl");
                            }
                            break;
                        default:
                            cov.hit("axi/write_unmapped");
                            break;
                    }
                }
                if (in.bus_wlast) {
                    w_state = WState::W_RESP;
                } else {
                    cov.hit("axi/write_burst");
                    w_addr_q += 4U;
                }
            }
        } else {  // W_RESP
            if (in.bus_bready) {
                w_state = WState::W_IDLE;
            }
        }

        // Apply rx_overrun_q updates
        if (w1c_clear_overrun) rx_overrun_q = false;
        if (rx_set_overrun)    rx_overrun_q = true;
    }
};

}  // namespace

// ============================================================================
// MAIN SIMULATION LOOP
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../UART_AXI.trace");
    dv::SimContext<VUART_AXI_dv> sim(opt.vcd_trace, "UART_AXI_waveform.vcd");

    UART_AXI_Generator  gen;
    gen.generate(opt.seed, opt.len);

    UART_AXI_Driver     drv;
    UART_AXI_InMonitor  in_mon(sim.dut.get());
    UART_AXI_OutMonitor out_mon(sim.dut.get());
    UART_AXI_Checker    chk;
    dv::CycleTraceLogger log;

    // Strictly aligned columns:
    //  Cycle (12) | SeqID (10) | AXI_RD (16) | AXI_WR (16) | TX/RX/IRQ (11) | Event & Verdict
    const std::string hdr =
        "   Cycle    |  SeqID   |     AXI RD     |     AXI WR     | TX RX IRQ | Event & Verdict";
    const std::string sep =
        "------------+----------+----------------+----------------+-----------+----------------------------------";
    if (!log.open(opt.trace_file_path, "UART_AXI", opt.seed, hdr, sep, 108, 10)) {
        std::cerr << "[ERROR] Unable to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    drv.init_pins(sim.dut.get());
    sim.tick_negedge_only();

    constexpr uint64_t MAX_CYCLES = 200000;
    uint8_t prev_irq = 0;

    while (sim.cycle < MAX_CYCLES) {
        if (!drv.busy_for_next_cmd() && !gen.empty()) {
            drv.start_cmd(gen.pop());
        }
        if (gen.empty() && drv.all_idle()) {
            break;
        }

        // 1. Driver drives DUT input pins (while clk == 0)
        drv.drive_pins(sim.dut.get());
        sim.eval();

        // 2. Passive Monitors sample DUT pins (strictly const VUART_AXI_dv*)
        std::string in_err, out_err;
        auto in_s  = in_mon.sample(sim.cycle, in_err);
        auto out_s = out_mon.sample(sim.cycle, out_err);
        std::string proto_err = in_err.empty() ? out_err : (in_err + "; " + out_err);

        // 3. Checker verifies all DUT outputs against Golden Reference Model
        std::string fail_msg;
        bool ok = chk.check_outputs(in_s, out_s, in_mon.mon_seq_id, proto_err, fail_msg);

        // 4. Advance Golden Model on this rising edge
        std::string extra_ev;
        chk.step_posedge(in_s, extra_ev);

        // 5. Log cycle-collapsed trace
        if (log.is_open()) {
            bool ar_hs = (in_s.bus_arvalid && out_s.bus_arready);
            bool r_hs  = (out_s.bus_rvalid && in_s.bus_rready);
            bool aw_hs = (in_s.bus_awvalid && out_s.bus_awready);
            bool w_hs  = (in_s.bus_wvalid && out_s.bus_wready);
            bool b_hs  = (out_s.bus_bvalid && in_s.bus_bready);
            bool irq_chg = (out_s.uart_irq != prev_irq);
            prev_irq = out_s.uart_irq;

            bool is_event = !ok || ar_hs || r_hs || aw_hs || w_hs || b_hs || irq_chg || !extra_ev.empty();

            std::ostringstream rd_col, wr_col, pin_col;
            if (ar_hs)      rd_col << " AR " << dv::fmt_hex32(in_s.bus_araddr) << " ";
            else if (r_hs)  rd_col << " R  " << dv::fmt_hex32(out_s.bus_rdata) << " ";
            else            rd_col << "       -        ";

            if (aw_hs)      wr_col << " AW " << dv::fmt_hex32(in_s.bus_awaddr) << " ";
            else if (w_hs)  wr_col << " W  " << dv::fmt_hex32(in_s.bus_wdata) << " ";
            else if (b_hs)  wr_col << " B  OKAY        ";
            else            wr_col << "       -        ";

            pin_col << "  " << int(out_s.uart_tx) << "  " << int(in_s.uart_rx)
                    << "   " << int(out_s.uart_irq) << "  ";

            std::string cols = dv::fmt_seq_id(in_mon.mon_seq_id, in_s.reset != 0)
                             + "|" + rd_col.str() + "|" + wr_col.str() + "|" + pin_col.str() + "|";

            if (in_s.reset) {
                log.log_row(sim.cycle, true, "RESET", cols, "RESET asserted");
            } else if (!is_event) {
                std::string key = std::string("IDLE_") + std::to_string(out_s.uart_tx)
                                + std::to_string(in_s.uart_rx) + std::to_string(out_s.uart_irq);
                log.log_row(sim.cycle, true, key, cols, "IDLE/WAIT");
            } else {
                std::ostringstream ev;
                if (!ok) {
                    ev << fail_msg;
                } else {
                    if (ar_hs) ev << "AR(len=" << int(in_s.bus_arlen) << ") ";
                    if (r_hs)  ev << "R(" << (out_s.bus_rlast ? "LAST" : "BEAT") << ") ";
                    if (aw_hs) ev << "AW(len=" << int(in_s.bus_awlen) << ") ";
                    if (w_hs)  ev << "W(strb=" << std::hex << int(in_s.bus_wstrb) << std::dec << ") ";
                    if (b_hs)  ev << "B(OKAY) ";
                    if (irq_chg) ev << "IRQ->" << int(out_s.uart_irq) << " ";
                    if (!extra_ev.empty()) ev << extra_ev << " ";
                    ev << "-> PASS";
                }
                log.log_row(sim.cycle, false, "", cols, ev.str());
            }
        }

        // 6. Advance Driver & DUT on rising edge, then return to clk == 0
        drv.on_posedge(sim.dut.get());
        sim.tick_posedge_only();
        sim.tick_negedge_only();
    }

    if (!gen.empty() || !drv.all_idle()) {
        chk.fail_count++;
        std::cerr << "[FAIL] Simulation timed out after " << sim.cycle << " cycles!\n";
    }

    std::ostringstream extra_sum;
    extra_sum << "PinChecks=" << chk.cycle_pin_checks
              << " AXI_R=" << chk.axi_r_beats
              << " AXI_W=" << chk.axi_w_resps
              << " TX=" << chk.tx_bytes_sent
              << " RX=" << chk.rx_bytes_rcvd
              << " Cov=" << chk.cov.covered_bins() << "/" << chk.cov.total_bins();

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, extra_sum.str());

    chk.cov.write_json(opt.cov_out_path, "UART_AXI", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "UART_AXI", opt.seed, sim.cycle, chk.total_checked,
        chk.pass_count, chk.fail_count,
        "verif/Top_Level/UART_AXI/UART_AXI.trace",
        {
            {"Cycle Pin Checks", std::to_string(chk.cycle_pin_checks)},
            {"AXI R Beats / W Resps", std::to_string(chk.axi_r_beats) + " / " + std::to_string(chk.axi_w_resps)},
            {"TX / RX Bytes Verified", std::to_string(chk.tx_bytes_sent) + " / " + std::to_string(chk.rx_bytes_rcvd)},
            {"Functional Coverage", std::to_string(chk.cov.covered_bins()) + "/" + std::to_string(chk.cov.total_bins()) + " bins"}
        });

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
