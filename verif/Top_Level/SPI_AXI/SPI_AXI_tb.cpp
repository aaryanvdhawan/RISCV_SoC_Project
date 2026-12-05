// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: SPI_AXI (Top_Level)
// Location: verif/Top_Level/SPI_AXI/SPI_AXI_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Top_Level/SPI_AXI.json)
//
// Architecture:
//   1. SPI_AXI_Generator  : Directed + corner + weighted constrained-random stimulus
//   2. SPI_AXI_Driver     : Drives AXI4 slave + SPI MISO + reset pins with seq_id
//   3. SPI_AXI_InMonitor  : Passive pin-level observer (const VSPI_AXI_dv* ONLY)
//   4. SPI_AXI_OutMonitor : Passive pin-level observer (const VSPI_AXI_dv* ONLY)
//   5. SPI_AXI_Checker    : Independent cycle-accurate golden reference model
//                           + functional coverage collector + cycle-collapsed trace
// ============================================================================

#include "VSPI_AXI_dv.h"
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

// Documented Register Map (base 0x1003_0000, word offset addr[15:2])
constexpr uint32_t SPI_BASE_ADDR = 0x10030000U;
constexpr uint32_t REG_TXDATA    = 0x00U;  // RW [7:0] wstrb[0]
constexpr uint32_t REG_RXDATA    = 0x04U;  // RO [7:0], read clears rx_valid
constexpr uint32_t REG_STATUS    = 0x08U;  // RO {29'h0, rx_valid, !busy, busy}
constexpr uint32_t REG_CTRL      = 0x0CU;  // RW [3:0] wstrb[0]: cpol, cpha, irq_en, loopback
constexpr uint32_t REG_CLKDIV    = 0x10U;  // RW [15:0] wstrb[1:0], reset 16'd1
constexpr uint32_t REG_CS        = 0x14U;  // RW [0] wstrb[0], reset 0 (spi_cs_n = ~cs_q)

constexpr uint8_t CTRL_CPOL     = 1U << 0;
constexpr uint8_t CTRL_CPHA     = 1U << 1;
constexpr uint8_t CTRL_IRQ_EN   = 1U << 2;
constexpr uint8_t CTRL_LOOPBACK = 1U << 3;

constexpr uint32_t STATUS_BUSY     = 1U << 0;
constexpr uint32_t STATUS_TX_EMPTY = 1U << 1;
constexpr uint32_t STATUS_RX_VALID = 1U << 2;

static inline uint32_t reg_word_offset(uint32_t addr) {
    return (addr >> 2) & 0x3FFFU;
}

static std::string reg_name(uint32_t addr) {
    switch (reg_word_offset(addr)) {
        case 0:  return "TXDATA";
        case 1:  return "RXDATA";
        case 2:  return "STATUS";
        case 3:  return "CTRL  ";
        case 4:  return "CLKDIV";
        case 5:  return "CS    ";
        default: return "UNMAP ";
    }
}

// ============================================================================
// Stimulus Command Types (Generator -> Driver)
// ============================================================================
enum class CmdKind : uint8_t {
    RESET_PULSE,
    AXI_WRITE,
    AXI_READ,
    AXI_CONCURRENT_RW,
    SPI_TRANSFER_WAIT,         // Wait for SPI_RUN completion while virtual SPI slave drives MISO
    SIMUL_DONE_AND_RXREAD,     // Start SPI transfer and time RXDATA read on exact spi_done cycle
    IDLE_CYCLES
};

struct WriteBeat {
    uint32_t wdata = 0;
    uint8_t  wstrb = 0xF;
    int      wvalid_delay = 0;
};

struct SPI_AXI_Cmd {
    uint64_t      seq_id     = 0;  // Assigned by Driver
    CmdKind       kind       = CmdKind::IDLE_CYCLES;
    dv::NegPolicy neg_policy = dv::NegPolicy::NORMAL;
    std::string   desc;

    // Write parameters
    uint32_t               awaddr       = SPI_BASE_ADDR;
    std::vector<WriteBeat> wbeats;
    int                    bready_delay = 0;

    // Read parameters
    uint32_t araddr       = SPI_BASE_ADDR;
    uint8_t  arlen        = 0;
    int      rready_delay = 0;

    // SPI slave / wait parameters
    uint8_t  slave_tx_byte = 0x00;
    uint8_t  spi_mode      = 0;     // {cpha, cpol} = ctrl[1:0]
    bool     fixed_miso    = false; // If true, hold spi_miso = fixed_miso_val
    uint8_t  fixed_miso_val = 0;
    int      cycles        = 1;     // For RESET_PULSE / IDLE_CYCLES / extra wait
    uint16_t clkdiv_hint   = 1;     // Used by SIMUL_DONE_AND_RXREAD
    uint8_t  tx_byte_hint  = 0;     // Used by SIMUL_DONE_AND_RXREAD
};

// ============================================================================
// Passive Pin Samples (Observed Strictly via const VSPI_AXI_dv*)
// ============================================================================
struct SPI_AXI_InSample {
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
    uint8_t  spi_miso    = 0;
};

struct SPI_AXI_OutSample {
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
    uint8_t  spi_sclk    = 0;
    uint8_t  spi_mosi    = 0;
    uint8_t  spi_cs_n    = 0;
    uint8_t  spi_irq     = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + Weighted Constrained-Random Stimulus
// ============================================================================
class SPI_AXI_Generator {
public:
    std::queue<SPI_AXI_Cmd> cmd_queue;

    void push_reset(int cycles, const std::string& desc) {
        SPI_AXI_Cmd c;
        c.kind   = CmdKind::RESET_PULSE;
        c.cycles = cycles;
        c.desc   = desc;
        cmd_queue.push(c);
    }

    void push_write(uint32_t offset, uint32_t wdata, uint8_t wstrb = 0xF,
                    int wvalid_delay = 0, int bready_delay = 0,
                    dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                    const std::string& desc = "") {
        SPI_AXI_Cmd c;
        c.kind         = CmdKind::AXI_WRITE;
        c.neg_policy   = pol;
        c.awaddr       = SPI_BASE_ADDR + offset;
        c.wbeats       = {WriteBeat{wdata, wstrb, wvalid_delay}};
        c.bready_delay = bready_delay;
        c.desc         = desc;
        cmd_queue.push(c);
    }

    void push_burst_write(uint32_t offset, const std::vector<WriteBeat>& beats,
                          int bready_delay = 0, const std::string& desc = "") {
        SPI_AXI_Cmd c;
        c.kind         = CmdKind::AXI_WRITE;
        c.awaddr       = SPI_BASE_ADDR + offset;
        c.wbeats       = beats;
        c.bready_delay = bready_delay;
        c.desc         = desc;
        cmd_queue.push(c);
    }

    void push_read(uint32_t offset, uint8_t arlen = 0, int rready_delay = 0,
                   dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                   const std::string& desc = "") {
        SPI_AXI_Cmd c;
        c.kind         = CmdKind::AXI_READ;
        c.neg_policy   = pol;
        c.araddr       = SPI_BASE_ADDR + offset;
        c.arlen        = arlen;
        c.rready_delay = rready_delay;
        c.desc         = desc;
        cmd_queue.push(c);
    }

    void push_wait_transfer(uint8_t slave_tx, uint8_t spi_mode,
                            bool fixed_miso = false, uint8_t fixed_val = 0,
                            const std::string& desc = "") {
        SPI_AXI_Cmd c;
        c.kind           = CmdKind::SPI_TRANSFER_WAIT;
        c.slave_tx_byte  = slave_tx;
        c.spi_mode       = spi_mode;
        c.fixed_miso     = fixed_miso;
        c.fixed_miso_val = fixed_val;
        c.desc           = desc;
        cmd_queue.push(c);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(90, 180, len_override);

        // --------------------------------------------------------------------
        // Phase 1: Reset & Default Register Readback
        // --------------------------------------------------------------------
        push_reset(4, "Initial reset");
        push_read(REG_TXDATA, 0, 0, dv::NegPolicy::NORMAL, "Reset read TXDATA");
        push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "Reset read RXDATA");
        push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "Reset read STATUS");
        push_read(REG_CTRL,   0, 0, dv::NegPolicy::NORMAL, "Reset read CTRL");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Reset read CLKDIV (exp 1)");
        push_read(REG_CS,     0, 0, dv::NegPolicy::NORMAL, "Reset read CS (exp 0)");

        // --------------------------------------------------------------------
        // Phase 2: Register Map RW, Partial/Zero Strobes, Reserved Bits, RAZ/WI
        // --------------------------------------------------------------------
        // CS toggle
        push_write(REG_CS, 0xFFFFFF01U, 0xF, 0, 0, dv::NegPolicy::NORMAL, "CS assert (mask upper)");
        push_read(REG_CS, 0, 0, dv::NegPolicy::NORMAL, "Read CS=1");
        push_write(REG_CS, 0x00000000U, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "CS zero-wstrb ignored");
        push_read(REG_CS, 0, 0, dv::NegPolicy::NORMAL, "Read CS still 1");
        push_write(REG_CS, 0x00000000U, 0xE, 0, 0, dv::NegPolicy::DOC_ERROR, "CS wstrb[0]=0 ignored");
        push_read(REG_CS, 0, 0, dv::NegPolicy::NORMAL, "Read CS still 1");
        push_write(REG_CS, 0x00000000U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "CS deassert");
        push_read(REG_CS, 0, 0, dv::NegPolicy::NORMAL, "Read CS=0");

        // CLKDIV byte-strobe & upper-bit masking
        push_write(REG_CLKDIV, 0xDEAD1234U, 0xF, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV full write");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Read CLKDIV=0x1234");
        push_write(REG_CLKDIV, 0x00000056U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV low-byte only");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Read CLKDIV=0x1256");
        push_write(REG_CLKDIV, 0x0000AB00U, 0x2, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV high-byte only");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Read CLKDIV=0xAB56");
        push_write(REG_CLKDIV, 0xBEEF0000U, 0xC, 0, 0, dv::NegPolicy::DOC_ERROR, "CLKDIV upper-only wstrb ignored");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Read CLKDIV unchanged");
        push_write(REG_CLKDIV, 0x00000000U, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "CLKDIV zero-wstrb ignored");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Read CLKDIV unchanged");

        // CTRL masking & zero-strobe
        push_write(REG_CTRL, 0xFFFFFFFFU, 0xF, 0, 0, dv::NegPolicy::NORMAL, "CTRL all-ones masked to 0xF");
        push_read(REG_CTRL, 0, 0, dv::NegPolicy::NORMAL, "Read CTRL=0xF");
        push_write(REG_CTRL, 0x00000000U, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "CTRL zero-wstrb ignored");
        push_write(REG_CTRL, 0x00000000U, 0xE, 0, 0, dv::NegPolicy::DOC_ERROR, "CTRL wstrb[0]=0 ignored");
        push_read(REG_CTRL, 0, 0, dv::NegPolicy::NORMAL, "Read CTRL still 0xF");
        push_write(REG_CTRL, 0x00000000U, 0x1, 0, 0, dv::NegPolicy::NORMAL, "CTRL clear");

        // RO registers & unmapped offsets (RAZ/WI)
        push_write(REG_RXDATA, 0xA5A5A5A5U, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "Write RO RXDATA ignored");
        push_write(REG_STATUS, 0xFFFFFFFFU, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "Write RO STATUS ignored");
        push_write(0x18U, 0xCAFEBABEU, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "Write unmapped +0x18");
        push_read(0x18U, 0, 0, dv::NegPolicy::DOC_ERROR, "Read unmapped +0x18 RAZ");
        push_write(0xFFFCU, 0x12345678U, 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "Write unmapped +0xFFFC");
        push_read(0xFFFCU, 0, 0, dv::NegPolicy::DOC_ERROR, "Read unmapped +0xFFFC RAZ");

        // Zero-strobe / wstrb[0]=0 on TXDATA must NOT start a transfer
        push_write(REG_TXDATA, 0x000000A5U, 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "TXDATA zero-wstrb no-op");
        push_write(REG_TXDATA, 0x123456A5U, 0xE, 0, 0, dv::NegPolicy::DOC_ERROR, "TXDATA wstrb[0]=0 no-op");
        push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "STATUS still idle after no-op TXDATA");

        // --------------------------------------------------------------------
        // Phase 3: All 4 SPI Modes (0..3) External Full-Duplex + Loopback
        // --------------------------------------------------------------------
        static constexpr std::array<uint8_t, 6> DATA_CORNERS = {
            0x00, 0xFF, 0xAA, 0x55, 0x81, 0x42
        };

        for (uint8_t mode = 0; mode < 4; ++mode) {
            // Test external MISO with CLKDIV = 0 (fastest) and CLKDIV = 2
            uint16_t div = (mode & 1) ? 2 : 0;
            push_write(REG_CLKDIV, div, 0x3, 0, 0, dv::NegPolicy::NORMAL, "Set CLKDIV");
            push_write(REG_CTRL, mode | CTRL_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL,
                       "Set SPI Mode " + std::to_string(mode) + " IRQ_EN=1");
            push_write(REG_CS, 1, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Assert CS");

            uint8_t tx_b = DATA_CORNERS[mode];
            uint8_t rx_b = DATA_CORNERS[(mode + 2) % DATA_CORNERS.size()];
            push_write(REG_TXDATA, tx_b, 0x1, 0, 0, dv::NegPolicy::NORMAL,
                       "Start Mode " + std::to_string(mode) + " ext transfer");
            push_wait_transfer(rx_b, mode, false, 0, "Wait ext transfer Mode " + std::to_string(mode));
            push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "Check STATUS rx_valid=1");
            push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "Read RXDATA (clears rx_valid & irq)");
            push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "Check STATUS rx_valid=0");
            push_read(REG_TXDATA, 0, 0, dv::NegPolicy::NORMAL, "Readback TXDATA");

            // Test internal loopback (MISO pin held at opposite/1/0 to prove it's ignored)
            push_write(REG_CTRL, mode | CTRL_LOOPBACK, 0x1, 0, 0, dv::NegPolicy::NORMAL,
                       "Set SPI Mode " + std::to_string(mode) + " Loopback=1 IRQ_EN=0");
            uint8_t lb_tx = static_cast<uint8_t>(0xA5U ^ (mode * 0x33U));
            push_write(REG_TXDATA, lb_tx, 0x1, 0, 0, dv::NegPolicy::NORMAL,
                       "Start Mode " + std::to_string(mode) + " loopback");
            push_wait_transfer(0x00, mode, true, (mode & 1), "Wait loopback (miso ignored)");
            push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "Read loopback RXDATA");
            push_write(REG_CS, 0, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Deassert CS");
        }

        // Test all corner data bytes (0x00, 0xFF, 0xAA, 0x55, 0x81, 0x42) with CLKDIV=1
        push_write(REG_CLKDIV, 1, 0x3, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV=1 for corners");
        push_write(REG_CTRL, CTRL_LOOPBACK | CTRL_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Mode 0 LB+IRQ");
        for (uint8_t b : DATA_CORNERS) {
            push_write(REG_TXDATA, b, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Corner TX byte");
            push_wait_transfer(0xFF, 0, true, 1, "Wait corner loopback");
            push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "Read corner RXDATA");
        }

        // Larger CLKDIV test (CLKDIV = 15)
        push_write(REG_CLKDIV, 15, 0x3, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV=15");
        push_write(REG_CTRL, 0x03 | CTRL_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Mode 3 ext");
        push_write(REG_TXDATA, 0x5A, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Start CLKDIV=15 transfer");
        push_wait_transfer(0xC3, 3, false, 0, "Wait CLKDIV=15 transfer");
        push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "Read CLKDIV=15 RXDATA");

        // --------------------------------------------------------------------
        // Phase 4: TXDATA Write While Busy (Must Be Ignored)
        // --------------------------------------------------------------------
        push_write(REG_CLKDIV, 3, 0x3, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV=3 for busy-write test");
        push_write(REG_CTRL, CTRL_LOOPBACK | CTRL_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Mode 0 LB");
        push_write(REG_TXDATA, 0x3C, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Start busy-write transfer (0x3C)");
        push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "STATUS busy=1");
        push_write(REG_TXDATA, 0xEE, 0x1, 0, 0, dv::NegPolicy::DOC_ERROR, "Write TXDATA while busy (ignored)");
        push_read(REG_TXDATA, 0, 0, dv::NegPolicy::NORMAL, "TXDATA still 0x3C");
        push_wait_transfer(0x00, 0, true, 0, "Wait 0x3C finish");
        push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "RXDATA is 0x3C");

        // --------------------------------------------------------------------
        // Phase 5: Simultaneous spi_done and RXDATA Read (Priority Test)
        // --------------------------------------------------------------------
        // First transfer to set rx_valid=1 with known byte 0x77
        push_write(REG_CLKDIV, 1, 0x3, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV=1 for simul-done test");
        push_write(REG_CTRL, CTRL_LOOPBACK | CTRL_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Mode 0 LB+IRQ");
        push_write(REG_TXDATA, 0x77, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Prime rx_valid=1 with 0x77");
        push_wait_transfer(0x00, 0, true, 0, "Wait 0x77 finish");
        // Do NOT read RXDATA yet; now launch 0x99 and read RXDATA on exact spi_done cycle
        {
            SPI_AXI_Cmd c;
            c.kind         = CmdKind::SIMUL_DONE_AND_RXREAD;
            c.clkdiv_hint  = 1;
            c.tx_byte_hint = 0x99;
            c.desc         = "Simultaneous spi_done (0x99) & RXDATA read (0x77)";
            cmd_queue.push(c);
        }
        // Verify rx_valid stayed 1 and RXDATA now holds 0x99
        push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "STATUS rx_valid still 1 after simul");
        push_read(REG_RXDATA, 0, 0, dv::NegPolicy::NORMAL, "Read 2nd byte 0x99");
        push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "STATUS rx_valid now 0");

        // --------------------------------------------------------------------
        // Phase 6: AXI4 Burst Writes, Burst Reads, Backpressure & Concurrent RW
        // --------------------------------------------------------------------
        push_burst_write(REG_CTRL, {
            WriteBeat{0x0000000EU, 0x1, 1},  // CTRL = Mode 2, IRQ_EN=1, LB=1
            WriteBeat{0x00000002U, 0x3, 2},  // CLKDIV = 2
            WriteBeat{0x00000001U, 0x1, 0},  // CS = 1
        }, 2, "3-beat INCR burst write CTRL..CS with delays");

        // Run a transfer so RXDATA is valid, then burst-read all 8 words (+0x00..+0x1C)
        push_write(REG_TXDATA, 0xD4, 0x1, 0, 1, dv::NegPolicy::NORMAL, "Transfer 0xD4 before burst read");
        push_wait_transfer(0x00, 2, true, 0, "Wait 0xD4 finish");
        push_read(REG_TXDATA, 7, 2, dv::NegPolicy::NORMAL, "8-beat INCR burst read +0x00..+0x1C w/ rready delay");

        // Concurrent AXI Read + Write (independent FSMs)
        {
            SPI_AXI_Cmd c;
            c.kind         = CmdKind::AXI_CONCURRENT_RW;
            c.awaddr       = SPI_BASE_ADDR + REG_CLKDIV;
            c.wbeats       = {WriteBeat{0x00000004U, 0x3, 1}};
            c.bready_delay = 1;
            c.araddr       = SPI_BASE_ADDR + REG_CTRL;
            c.arlen        = 2;
            c.rready_delay = 1;
            c.desc         = "Concurrent AXI Write(CLKDIV) + Burst Read(CTRL..CS)";
            cmd_queue.push(c);
        }

        // --------------------------------------------------------------------
        // Phase 7: Mid-Flight Reset During SPI_RUN
        // --------------------------------------------------------------------
        push_write(REG_CLKDIV, 4, 0x3, 0, 0, dv::NegPolicy::NORMAL, "CLKDIV=4 before mid-flight reset");
        push_write(REG_CTRL, CTRL_CPOL | CTRL_IRQ_EN, 0x1, 0, 0, dv::NegPolicy::NORMAL, "CPOL=1 before reset");
        push_write(REG_CS, 1, 0x1, 0, 0, dv::NegPolicy::NORMAL, "CS=1 before reset");
        push_write(REG_TXDATA, 0xAB, 0x1, 0, 0, dv::NegPolicy::NORMAL, "Start transfer to abort via reset");
        {
            SPI_AXI_Cmd idle;
            idle.kind   = CmdKind::IDLE_CYCLES;
            idle.cycles = 10;
            idle.desc   = "Run 10 cycles mid-transfer";
            cmd_queue.push(idle);
        }
        push_reset(3, "Mid-flight reset during SPI_RUN");
        push_read(REG_STATUS, 0, 0, dv::NegPolicy::NORMAL, "Post-reset STATUS");
        push_read(REG_CTRL,   0, 0, dv::NegPolicy::NORMAL, "Post-reset CTRL=0");
        push_read(REG_CLKDIV, 0, 0, dv::NegPolicy::NORMAL, "Post-reset CLKDIV=1");
        push_read(REG_CS,     0, 0, dv::NegPolicy::NORMAL, "Post-reset CS=0");

        // --------------------------------------------------------------------
        // Phase 8: Weighted Constrained-Random Stress Bank
        // --------------------------------------------------------------------
        enum class RandCat {
            SPI_XFER,
            REG_CFG,
            REG_READ,
            BURST_RW,
            CONCURRENT_RW,
            NEG_DOC_ERROR,
            MID_RESET
        };

        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::SPI_XFER,      35)
              .add(RandCat::REG_CFG,       20)
              .add(RandCat::REG_READ,      15)
              .add(RandCat::BURST_RW,      10)
              .add(RandCat::CONCURRENT_RW,  8)
              .add(RandCat::NEG_DOC_ERROR, 10)
              .add(RandCat::MID_RESET,      2);

        uint8_t  cur_mode = 0;
        bool     cur_lb   = false;
        uint16_t cur_div  = 1;

        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat cat = picker.pick(rng);
            switch (cat) {
                case RandCat::SPI_XFER: {
                    uint8_t tx_b = rng.chance(25)
                        ? rng.pick_one(DATA_CORNERS)
                        : static_cast<uint8_t>(rng.u32() & 0xFFU);
                    uint8_t slv_b = rng.chance(25)
                        ? rng.pick_one(DATA_CORNERS)
                        : static_cast<uint8_t>(rng.u32() & 0xFFU);
                    int wd = rng.range_int(0, 2);
                    int bd = rng.range_int(0, 2);
                    push_write(REG_TXDATA, (rng.u32() & 0xFFFFFF00U) | tx_b, 0x1, wd, bd,
                               dv::NegPolicy::NORMAL, "Rand SPI TX");
                    // Optionally poke TXDATA while busy (20% chance)
                    if (rng.chance(20)) {
                        push_write(REG_TXDATA, rng.u32(), 0xF, 0, 0,
                                   dv::NegPolicy::DOC_ERROR, "Rand TXDATA while busy");
                    }
                    push_wait_transfer(slv_b, cur_mode, cur_lb, static_cast<uint8_t>(rng.u32() & 1U),
                                       "Rand wait SPI");
                    if (rng.chance(85)) {
                        push_read(REG_RXDATA, 0, rng.range_int(0, 2),
                                  dv::NegPolicy::NORMAL, "Rand read RXDATA");
                    }
                    break;
                }
                case RandCat::REG_CFG: {
                    int which = rng.range_int(0, 2);
                    if (which == 0) {
                        uint8_t ctrl = static_cast<uint8_t>(rng.u32() & 0x0FU);
                        cur_mode = ctrl & 0x3U;
                        cur_lb   = (ctrl & CTRL_LOOPBACK) != 0;
                        push_write(REG_CTRL, (rng.u32() & 0xFFFFFFF0U) | ctrl, 0x1,
                                   rng.range_int(0, 2), rng.range_int(0, 2),
                                   dv::NegPolicy::NORMAL, "Rand CTRL");
                    } else if (which == 1) {
                        // Keep random CLKDIV reasonable (0..12) so simulation stays fast
                        cur_div = static_cast<uint16_t>(rng.range_u32(0, 12));
                        uint8_t strb = static_cast<uint8_t>(rng.range_u32(1, 3));
                        push_write(REG_CLKDIV, (rng.u32() & 0xFFFF0000U) | cur_div, strb,
                                   rng.range_int(0, 2), rng.range_int(0, 2),
                                   dv::NegPolicy::NORMAL, "Rand CLKDIV");
                    } else {
                        uint32_t cs = rng.u32() & 1U;
                        push_write(REG_CS, (rng.u32() & 0xFFFFFFFEU) | cs, 0x1,
                                   rng.range_int(0, 2), rng.range_int(0, 2),
                                   dv::NegPolicy::NORMAL, "Rand CS");
                    }
                    break;
                }
                case RandCat::REG_READ: {
                    uint32_t off = rng.range_u32(0, 6) * 4U;
                    push_read(off, 0, rng.range_int(0, 3),
                              off >= 0x18U ? dv::NegPolicy::DOC_ERROR : dv::NegPolicy::NORMAL,
                              "Rand Reg Read");
                    break;
                }
                case RandCat::BURST_RW: {
                    if (rng.chance(50)) {
                        uint8_t blen = static_cast<uint8_t>(rng.range_u32(1, 6));
                        uint32_t off = rng.range_u32(0, 3) * 4U;
                        push_read(off, blen, rng.range_int(0, 2),
                                  dv::NegPolicy::NORMAL, "Rand Burst Read");
                    } else {
                        uint8_t ctrl = static_cast<uint8_t>(rng.u32() & 0x0FU);
                        cur_mode = ctrl & 0x3U;
                        cur_lb   = (ctrl & CTRL_LOOPBACK) != 0;
                        cur_div  = static_cast<uint16_t>(rng.range_u32(0, 8));
                        push_burst_write(REG_CTRL, {
                            WriteBeat{ctrl, 0x1, rng.range_int(0, 2)},
                            WriteBeat{cur_div, 0x3, rng.range_int(0, 2)},
                            WriteBeat{rng.u32() & 1U, 0x1, rng.range_int(0, 2)}
                        }, rng.range_int(0, 2), "Rand Burst Write");
                    }
                    break;
                }
                case RandCat::CONCURRENT_RW: {
                    SPI_AXI_Cmd c;
                    c.kind         = CmdKind::AXI_CONCURRENT_RW;
                    c.awaddr       = SPI_BASE_ADDR + REG_CS;
                    c.wbeats       = {WriteBeat{rng.u32() & 1U, 0x1, rng.range_int(0, 2)}};
                    c.bready_delay = rng.range_int(0, 2);
                    c.araddr       = SPI_BASE_ADDR + (rng.range_u32(0, 5) * 4U);
                    c.arlen        = static_cast<uint8_t>(rng.range_u32(0, 3));
                    c.rready_delay = rng.range_int(0, 2);
                    c.desc         = "Rand Concurrent RW";
                    cmd_queue.push(c);
                    break;
                }
                case RandCat::NEG_DOC_ERROR: {
                    int sub = rng.range_int(0, 3);
                    if (sub == 0) {
                        uint32_t off = rng.range_u32(0, 5) * 4U;
                        push_write(off, rng.u32(), 0x0, 0, 0, dv::NegPolicy::DOC_ERROR, "Rand zero-wstrb");
                    } else if (sub == 1) {
                        uint32_t off = rng.chance(50) ? REG_RXDATA : REG_STATUS;
                        push_write(off, rng.u32(), 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "Rand RO write");
                    } else if (sub == 2) {
                        uint32_t off = (rng.range_u32(6, 0x3FFFU)) * 4U;
                        push_write(off, rng.u32(), 0xF, 0, 0, dv::NegPolicy::DOC_ERROR, "Rand unmapped W");
                        push_read(off, 0, 0, dv::NegPolicy::DOC_ERROR, "Rand unmapped R");
                    } else {
                        push_write(REG_TXDATA, rng.u32(), 0xE, 0, 0, dv::NegPolicy::DOC_ERROR, "Rand TXDATA wstrb=0xE");
                    }
                    break;
                }
                case RandCat::MID_RESET: {
                    push_reset(rng.range_int(1, 3), "Rand Reset");
                    cur_mode = 0;
                    cur_lb   = false;
                    cur_div  = 1;
                    break;
                }
            }
        }
    }

    bool has_next() const { return !cmd_queue.empty(); }
    SPI_AXI_Cmd next() {
        auto c = cmd_queue.front();
        cmd_queue.pop();
        return c;
    }
};

// ============================================================================
// 2. PASSIVE MONITORS (Strictly const VSPI_AXI_dv* ONLY)
// ============================================================================
class SPI_AXI_InMonitor {
public:
    const VSPI_AXI_dv* dut;

    explicit SPI_AXI_InMonitor(const VSPI_AXI_dv* d) : dut(d) {}

    SPI_AXI_InSample sample(uint64_t cycle) const {
        SPI_AXI_InSample s;
        s.cycle       = cycle;
        s.reset       = dut->reset & 1U;
        s.bus_araddr  = dut->bus_araddr;
        s.bus_arlen   = dut->bus_arlen;
        s.bus_arsize  = dut->bus_arsize & 0x7U;
        s.bus_arburst = dut->bus_arburst & 0x3U;
        s.bus_arvalid = dut->bus_arvalid & 1U;
        s.bus_rready  = dut->bus_rready & 1U;
        s.bus_awaddr  = dut->bus_awaddr;
        s.bus_awlen   = dut->bus_awlen;
        s.bus_awsize  = dut->bus_awsize & 0x7U;
        s.bus_awburst = dut->bus_awburst & 0x3U;
        s.bus_awvalid = dut->bus_awvalid & 1U;
        s.bus_wdata   = dut->bus_wdata;
        s.bus_wstrb   = dut->bus_wstrb & 0xFU;
        s.bus_wlast   = dut->bus_wlast & 1U;
        s.bus_wvalid  = dut->bus_wvalid & 1U;
        s.bus_bready  = dut->bus_bready & 1U;
        s.spi_miso    = dut->spi_miso & 1U;
        return s;
    }
};

class SPI_AXI_OutMonitor {
public:
    const VSPI_AXI_dv* dut;

    explicit SPI_AXI_OutMonitor(const VSPI_AXI_dv* d) : dut(d) {}

    SPI_AXI_OutSample sample(uint64_t cycle) const {
        SPI_AXI_OutSample s;
        s.cycle       = cycle;
        s.bus_arready = dut->bus_arready & 1U;
        s.bus_rdata   = dut->bus_rdata;
        s.bus_rresp   = dut->bus_rresp & 0x3U;
        s.bus_rlast   = dut->bus_rlast & 1U;
        s.bus_rvalid  = dut->bus_rvalid & 1U;
        s.bus_awready = dut->bus_awready & 1U;
        s.bus_wready  = dut->bus_wready & 1U;
        s.bus_bresp   = dut->bus_bresp & 0x3U;
        s.bus_bvalid  = dut->bus_bvalid & 1U;
        s.spi_sclk    = dut->spi_sclk & 1U;
        s.spi_mosi    = dut->spi_mosi & 1U;
        s.spi_cs_n    = dut->spi_cs_n & 1U;
        s.spi_irq     = dut->spi_irq & 1U;
        return s;
    }
};

// ============================================================================
// 3. CHECKER / SCOREBOARD (Independent Spec-Derived Cycle-Accurate Model)
// ============================================================================
class SPI_AXI_Checker {
public:
    enum class SpiState : uint8_t { SPI_IDLE = 0, SPI_RUN = 1 };
    enum class RState   : uint8_t { R_IDLE = 0, R_DATA = 1 };
    enum class WState   : uint8_t { W_IDLE = 0, W_DATA = 1, W_RESP = 2 };

    // Golden architectural state (strictly from docs/rtl_docs_db/Top_Level/SPI_AXI.json)
    SpiState spi_state    = SpiState::SPI_IDLE;
    RState   r_state      = RState::R_IDLE;
    WState   w_state      = WState::W_IDLE;

    uint8_t  tx_data_q    = 0;
    uint8_t  tx_shift_q   = 0;
    uint8_t  rx_shift_q   = 0;
    uint8_t  rx_data_q    = 0;
    bool     rx_valid_q   = false;
    uint8_t  ctrl_q       = 0;
    uint16_t clkdiv_q     = 1;
    uint8_t  cs_q         = 0;
    uint8_t  bit_cnt_q    = 0;
    uint8_t  half_phase_q = 0;
    uint8_t  sclk_q       = 0;
    uint16_t div_cnt_q    = 0;

    uint32_t r_addr_q     = 0;
    uint8_t  r_len_q      = 0;
    uint8_t  r_beat_q     = 0;
    uint32_t w_addr_q     = 0;

    // Metrics & tracking
    bool     has_been_reset = false;
    uint64_t mon_seq_id     = 0;
    uint64_t spi_start_cyc  = 0;
    uint32_t spi_run_cycles = 0;
    uint16_t spi_run_clkdiv = 0;

    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int cycle_checks  = 0;

    dv::CoverageCollector cov;

    SPI_AXI_Checker() {
        // Pre-register black-box functional coverage bins
        cov.define("spi/mode0", 2);
        cov.define("spi/mode1", 2);
        cov.define("spi/mode2", 2);
        cov.define("spi/mode3", 2);
        cov.define("spi/loopback_on", 4);
        cov.define("spi/loopback_off", 4);
        cov.define("spi/clkdiv_0", 1);
        cov.define("spi/clkdiv_1_default", 1);
        cov.define("spi/clkdiv_small", 2);
        cov.define("spi/clkdiv_large", 1);
        cov.define("spi/data_00", 1);
        cov.define("spi/data_ff", 1);
        cov.define("spi/data_aa", 1);
        cov.define("spi/data_55", 1);
        cov.define("spi/cs_assert", 2);
        cov.define("spi/cs_deassert", 2);
        cov.define("spi/irq_assert", 2);
        cov.define("spi/irq_masked_by_en", 1);
        cov.define("spi/irq_clear_on_rxread", 2);
        cov.define("corner/tx_write_while_busy_ignored", 1);
        cov.define("corner/simultaneous_spi_done_and_rxread", 1);
        cov.define("corner/mid_flight_reset_spi_run", 1);
        cov.define("axi/reg_txdata_rw", 2);
        cov.define("axi/reg_rxdata_r", 2);
        cov.define("axi/reg_status_r", 2);
        cov.define("axi/reg_ctrl_rw", 2);
        cov.define("axi/reg_clkdiv_rw", 2);
        cov.define("axi/reg_cs_rw", 2);
        cov.define("axi/burst_read", 1);
        cov.define("axi/burst_write", 1);
        cov.define("axi/concurrent_rw", 1);
        cov.define("axi/backpressure_rready", 1);
        cov.define("axi/backpressure_bready", 1);
        cov.define("axi/wvalid_delay", 1);
        cov.define("neg/zero_wstrb_ignored", 2);
        cov.define("neg/partial_wstrb_clkdiv", 2);
        cov.define("neg/ro_reg_write_ignored", 2);
        cov.define("neg/unmapped_raz_wi", 2);
        cov.define("neg/reserved_bits_masked", 2);
    }

    uint32_t expected_rdata(uint32_t addr) const {
        switch (reg_word_offset(addr)) {
            case 0: return static_cast<uint32_t>(tx_data_q);
            case 1: return static_cast<uint32_t>(rx_data_q);
            case 2: {
                uint32_t busy = (spi_state == SpiState::SPI_RUN) ? 1U : 0U;
                uint32_t tx_empty = busy ? 0U : 1U;
                uint32_t rxv = rx_valid_q ? 1U : 0U;
                return (rxv << 2) | (tx_empty << 1) | busy;
            }
            case 3: return static_cast<uint32_t>(ctrl_q & 0x0FU);
            case 4: return static_cast<uint32_t>(clkdiv_q);
            case 5: return static_cast<uint32_t>(cs_q & 1U);
            default: return 0U;
        }
    }

    void reset_model() {
        spi_state    = SpiState::SPI_IDLE;
        r_state      = RState::R_IDLE;
        w_state      = WState::W_IDLE;
        tx_data_q    = 0;
        tx_shift_q   = 0;
        rx_shift_q   = 0;
        rx_data_q    = 0;
        rx_valid_q   = false;
        ctrl_q       = 0;
        clkdiv_q     = 1;
        cs_q         = 0;
        bit_cnt_q    = 0;
        half_phase_q = 0;
        sclk_q       = 0;
        div_cnt_q    = 0;
        r_addr_q     = 0;
        r_len_q      = 0;
        r_beat_q     = 0;
        w_addr_q     = 0;
        spi_run_cycles = 0;
    }

    // Evaluate outputs BEFORE rising clock edge, then advance golden state for the rising edge.
    void check_and_step(const SPI_AXI_InSample& in,
                        const SPI_AXI_OutSample& out,
                        dv::CycleTraceLogger& log,
                        uint64_t driver_seq_id) {
        if (in.reset) {
            if (spi_state == SpiState::SPI_RUN) {
                cov.hit("corner/mid_flight_reset_spi_run");
            }
            bool was_reset = has_been_reset;
            reset_model();
            has_been_reset = true;
            std::ostringstream cols;
            cols << dv::fmt_seq_id(0, true) << "| "
                 << "      -      |      -     | "
                 << static_cast<int>(out.spi_sclk) << " "
                 << static_cast<int>(out.spi_mosi) << " "
                 << static_cast<int>(in.spi_miso) << " "
                 << static_cast<int>(out.spi_cs_n) << " "
                 << static_cast<int>(out.spi_irq) << " |";
            log.log_row(in.cycle, true, "RESET", cols.str(), "DUT Reset asserted");
            if (!was_reset) {
                total_checked++;
                pass_count++;
            }
            return;
        }

        if (!has_been_reset) return;

        // --------------------------------------------------------------------
        // 1. Pre-edge combinational/registered output verification
        // --------------------------------------------------------------------
        cycle_checks++;
        uint8_t  exp_arready = (r_state == RState::R_IDLE) ? 1U : 0U;
        uint8_t  exp_rvalid  = (r_state == RState::R_DATA) ? 1U : 0U;
        uint8_t  exp_rresp   = 0U;
        uint8_t  exp_rlast   = (r_state == RState::R_DATA && r_beat_q == r_len_q) ? 1U : 0U;
        uint32_t exp_rdata   = expected_rdata(r_addr_q);

        uint8_t  exp_awready = (w_state == WState::W_IDLE) ? 1U : 0U;
        uint8_t  exp_wready  = (w_state == WState::W_DATA) ? 1U : 0U;
        uint8_t  exp_bvalid  = (w_state == WState::W_RESP) ? 1U : 0U;
        uint8_t  exp_bresp   = 0U;

        uint8_t  exp_sclk    = (spi_state == SpiState::SPI_IDLE) ? (ctrl_q & 1U) : (sclk_q & 1U);
        uint8_t  exp_mosi    = (tx_shift_q >> 7) & 1U;
        uint8_t  exp_cs_n    = (~cs_q) & 1U;
        uint8_t  exp_irq     = (((ctrl_q & CTRL_IRQ_EN) != 0) && rx_valid_q) ? 1U : 0U;

        std::ostringstream err;
        if (out.bus_arready != exp_arready)
            err << "arready(exp=" << (int)exp_arready << " got=" << (int)out.bus_arready << ") ";
        if (out.bus_rvalid != exp_rvalid)
            err << "rvalid(exp=" << (int)exp_rvalid << " got=" << (int)out.bus_rvalid << ") ";
        if (exp_rvalid) {
            if (out.bus_rresp != exp_rresp)
                err << "rresp(exp=" << (int)exp_rresp << " got=" << (int)out.bus_rresp << ") ";
            if (out.bus_rlast != exp_rlast)
                err << "rlast(exp=" << (int)exp_rlast << " got=" << (int)out.bus_rlast << ") ";
            if (out.bus_rdata != exp_rdata)
                err << "rdata@" << reg_name(r_addr_q) << "(exp=" << dv::fmt_hex32(exp_rdata)
                    << " got=" << dv::fmt_hex32(out.bus_rdata) << ") ";
        }
        if (out.bus_awready != exp_awready)
            err << "awready(exp=" << (int)exp_awready << " got=" << (int)out.bus_awready << ") ";
        if (out.bus_wready != exp_wready)
            err << "wready(exp=" << (int)exp_wready << " got=" << (int)out.bus_wready << ") ";
        if (out.bus_bvalid != exp_bvalid)
            err << "bvalid(exp=" << (int)exp_bvalid << " got=" << (int)out.bus_bvalid << ") ";
        if (exp_bvalid && out.bus_bresp != exp_bresp)
            err << "bresp(exp=" << (int)exp_bresp << " got=" << (int)out.bus_bresp << ") ";

        if (out.spi_sclk != exp_sclk)
            err << "spi_sclk(exp=" << (int)exp_sclk << " got=" << (int)out.spi_sclk << ") ";
        if (spi_state == SpiState::SPI_RUN && out.spi_mosi != exp_mosi)
            err << "spi_mosi(exp=" << (int)exp_mosi << " got=" << (int)out.spi_mosi << ") ";
        if (out.spi_cs_n != exp_cs_n)
            err << "spi_cs_n(exp=" << (int)exp_cs_n << " got=" << (int)out.spi_cs_n << ") ";
        if (out.spi_irq != exp_irq)
            err << "spi_irq(exp=" << (int)exp_irq << " got=" << (int)out.spi_irq << ") ";

        bool cycle_ok = err.str().empty();
        if (!cycle_ok) {
            total_checked++;
            fail_count++;
            std::cerr << "[FAIL] cyc=" << in.cycle << " seq_id=" << driver_seq_id
                      << " " << err.str() << "\n";
        }

        // Track coverage on pins
        if (exp_irq) cov.hit("spi/irq_assert");
        if (rx_valid_q && ((ctrl_q & CTRL_IRQ_EN) == 0)) cov.hit("spi/irq_masked_by_en");
        if (exp_cs_n == 0) cov.hit("spi/cs_assert"); else cov.hit("spi/cs_deassert");

        // --------------------------------------------------------------------
        // 2. Detect Handshakes & Compute Next Golden State
        // --------------------------------------------------------------------
        bool ar_hs = (r_state == RState::R_IDLE) && in.bus_arvalid;
        bool r_hs  = (r_state == RState::R_DATA) && in.bus_rready;
        bool aw_hs = (w_state == WState::W_IDLE) && in.bus_awvalid;
        bool w_hs  = (w_state == WState::W_DATA) && in.bus_wvalid;
        bool b_hs  = (w_state == WState::W_RESP) && in.bus_bready;

        if (r_state == RState::R_DATA && !in.bus_rready) cov.hit("axi/backpressure_rready");
        if (w_state == WState::W_RESP && !in.bus_bready) cov.hit("axi/backpressure_bready");
        if (w_state == WState::W_DATA && !in.bus_wvalid) cov.hit("axi/wvalid_delay");
        if ((r_state == RState::R_DATA || ar_hs) && (w_state != WState::W_IDLE || aw_hs)) {
            cov.hit("axi/concurrent_rw");
        }

        bool spi_done = (spi_state == SpiState::SPI_RUN) &&
                        (div_cnt_q == 0) && (half_phase_q == 1) && (bit_cnt_q == 7);
        bool rx_read_hs = r_hs && (reg_word_offset(r_addr_q) == 1);

        if (spi_done && rx_read_hs) {
            cov.hit("corner/simultaneous_spi_done_and_rxread");
        }

        // Trace formatting helper
        std::ostringstream evt;
        bool is_event = !cycle_ok;
        std::string axi_col = "      -      ";
        std::string dat_col = "     -    ";

        if (ar_hs) {
            is_event = true;
            axi_col = "AR " + reg_name(in.bus_araddr) + " L=" + std::to_string(in.bus_arlen);
            if (axi_col.size() < 13) axi_col.append(13 - axi_col.size(), ' ');
            evt << "AR(" << reg_name(in.bus_araddr) << ",len=" << (int)in.bus_arlen << ") ";
            if (in.bus_arlen > 0) cov.hit("axi/burst_read");
        }
        if (r_hs) {
            is_event = true;
            mon_seq_id++;
            if (cycle_ok) { total_checked++; pass_count++; }
            uint32_t woff = reg_word_offset(r_addr_q);
            if (woff == 0) cov.hit("axi/reg_txdata_rw");
            else if (woff == 1) {
                cov.hit("axi/reg_rxdata_r");
                if (rx_valid_q && !spi_done) cov.hit("spi/irq_clear_on_rxread");
            }
            else if (woff == 2) cov.hit("axi/reg_status_r");
            else if (woff == 3) cov.hit("axi/reg_ctrl_rw");
            else if (woff == 4) cov.hit("axi/reg_clkdiv_rw");
            else if (woff == 5) cov.hit("axi/reg_cs_rw");
            else cov.hit("neg/unmapped_raz_wi");

            axi_col = "R  " + reg_name(r_addr_q) + (exp_rlast ? " LT " : "    ");
            dat_col = dv::fmt_hex32(out.bus_rdata);
            evt << "R(" << reg_name(r_addr_q) << (exp_rlast ? ",LAST" : "") << ") ";
        }
        if (aw_hs) {
            is_event = true;
            axi_col = "AW " + reg_name(in.bus_awaddr) + " L=" + std::to_string(in.bus_awlen);
            if (axi_col.size() < 13) axi_col.append(13 - axi_col.size(), ' ');
            evt << "AW(" << reg_name(in.bus_awaddr) << ",len=" << (int)in.bus_awlen << ") ";
            if (in.bus_awlen > 0) cov.hit("axi/burst_write");
        }
        if (w_hs) {
            is_event = true;
            axi_col = "W  " + reg_name(w_addr_q) + (in.bus_wlast ? " LT " : "    ");
            dat_col = dv::fmt_hex32(in.bus_wdata);
            evt << "W(" << reg_name(w_addr_q) << ",strb=" << std::hex << (int)in.bus_wstrb << std::dec << ") ";
        }
        if (b_hs) {
            is_event = true;
            mon_seq_id++;
            if (cycle_ok) { total_checked++; pass_count++; }
            axi_col = "B  OKAY      ";
            evt << "B(OKAY) ";
        }

        // Next state copies
        SpiState n_spi_state    = spi_state;
        uint8_t  n_tx_data_q    = tx_data_q;
        uint8_t  n_tx_shift_q   = tx_shift_q;
        uint8_t  n_rx_shift_q   = rx_shift_q;
        uint8_t  n_rx_data_q    = rx_data_q;
        bool     n_rx_valid_q   = rx_valid_q;
        uint8_t  n_ctrl_q       = ctrl_q;
        uint16_t n_clkdiv_q     = clkdiv_q;
        uint8_t  n_cs_q         = cs_q;
        uint8_t  n_bit_cnt_q    = bit_cnt_q;
        uint8_t  n_half_phase_q = half_phase_q;
        uint8_t  n_sclk_q       = sclk_q;
        uint16_t n_div_cnt_q    = div_cnt_q;

        // Clear rx_valid on RXDATA read (may be overridden by spi_done below)
        if (rx_read_hs) {
            n_rx_valid_q = false;
        }

        // SPI FSM update
        bool tx_start = false;
        if (spi_state == SpiState::SPI_IDLE) {
            n_sclk_q = ctrl_q & 1U;
            if (w_hs && (reg_word_offset(w_addr_q) == 0) && ((in.bus_wstrb & 1U) != 0)) {
                tx_start       = true;
                n_spi_state    = SpiState::SPI_RUN;
                n_tx_data_q    = static_cast<uint8_t>(in.bus_wdata & 0xFFU);
                n_tx_shift_q   = n_tx_data_q;
                n_rx_shift_q   = 0;
                n_bit_cnt_q    = 0;
                n_half_phase_q = 0;
                n_sclk_q       = ctrl_q & 1U;
                n_div_cnt_q    = clkdiv_q;
                spi_start_cyc  = in.cycle + 1;
                spi_run_cycles = 0;
                spi_run_clkdiv = clkdiv_q;

                // Coverage for SPI transfer launch
                uint8_t mode = ctrl_q & 0x3U;
                cov.hit("spi/mode" + std::to_string(mode));
                cov.hit((ctrl_q & CTRL_LOOPBACK) ? "spi/loopback_on" : "spi/loopback_off");
                if (clkdiv_q == 0) cov.hit("spi/clkdiv_0");
                else if (clkdiv_q == 1) cov.hit("spi/clkdiv_1_default");
                else if (clkdiv_q <= 12) cov.hit("spi/clkdiv_small");
                else cov.hit("spi/clkdiv_large");
                if (n_tx_data_q == 0x00) cov.hit("spi/data_00");
                else if (n_tx_data_q == 0xFF) cov.hit("spi/data_ff");
                else if (n_tx_data_q == 0xAA) cov.hit("spi/data_aa");
                else if (n_tx_data_q == 0x55) cov.hit("spi/data_55");

                evt << "SPI_LAUNCH(tx=" << dv::fmt_hex8(n_tx_data_q)
                    << ",m" << (int)mode << ",div=" << clkdiv_q << ") ";
            }
        } else {
            // SPI_RUN
            spi_run_cycles++;
            if (div_cnt_q != 0) {
                n_div_cnt_q = static_cast<uint16_t>(div_cnt_q - 1U);
            } else {
                n_div_cnt_q = clkdiv_q;
                uint8_t cpol = ctrl_q & 1U;
                uint8_t cpha = (ctrl_q >> 1) & 1U;
                uint8_t miso_in = ((ctrl_q & CTRL_LOOPBACK) != 0) ? ((tx_shift_q >> 7) & 1U) : (in.spi_miso & 1U);

                if (half_phase_q == 0) {
                    n_sclk_q = cpol ^ 1U;
                    if (cpha == 0) {
                        n_rx_shift_q = static_cast<uint8_t>((rx_shift_q << 1) | miso_in);
                    }
                    n_half_phase_q = 1;
                } else {
                    n_sclk_q = cpol;
                    uint8_t sampled_rx = rx_shift_q;
                    if (cpha == 1) {
                        sampled_rx = static_cast<uint8_t>((rx_shift_q << 1) | miso_in);
                        n_rx_shift_q = sampled_rx;
                    }
                    if (bit_cnt_q < 7) {
                        n_tx_shift_q   = static_cast<uint8_t>(tx_shift_q << 1);
                        n_bit_cnt_q    = static_cast<uint8_t>(bit_cnt_q + 1U);
                        n_half_phase_q = 0;
                    } else {
                        // Bit 7 complete -> spi_done
                        n_rx_data_q    = sampled_rx;
                        n_rx_valid_q   = true;  // Takes priority over same-cycle RXDATA read
                        n_spi_state    = SpiState::SPI_IDLE;
                        n_half_phase_q = 0;

                        uint32_t exp_dur = 16U * (static_cast<uint32_t>(spi_run_clkdiv) + 1U);
                        is_event = true;
                        mon_seq_id++;
                        if (cycle_ok && spi_run_cycles == exp_dur) {
                            total_checked++;
                            pass_count++;
                        } else if (spi_run_cycles != exp_dur) {
                            total_checked++;
                            fail_count++;
                            err << "spi_dur(exp=" << exp_dur << " got=" << spi_run_cycles << ") ";
                            cycle_ok = false;
                        }
                        evt << "SPI_DONE(rx=" << dv::fmt_hex8(n_rx_data_q)
                            << "," << spi_run_cycles << "c) ";
                    }
                }
            }
        }

        // Register writes (other than TXDATA launch handled above)
        if (w_hs) {
            uint32_t woff = reg_word_offset(w_addr_q);
            if (in.bus_wstrb == 0) {
                cov.hit("neg/zero_wstrb_ignored");
            } else {
                switch (woff) {
                    case 0:  // TXDATA
                        cov.hit("axi/reg_txdata_rw");
                        if (!tx_start && spi_state == SpiState::SPI_RUN && (in.bus_wstrb & 1U)) {
                            cov.hit("corner/tx_write_while_busy_ignored");
                        }
                        if ((in.bus_wdata & 0xFFFFFF00U) != 0) cov.hit("neg/reserved_bits_masked");
                        break;
                    case 1:  // RXDATA (RO)
                    case 2:  // STATUS (RO)
                        cov.hit("neg/ro_reg_write_ignored");
                        break;
                    case 3:  // CTRL
                        cov.hit("axi/reg_ctrl_rw");
                        if (in.bus_wstrb & 1U) {
                            n_ctrl_q = static_cast<uint8_t>(in.bus_wdata & 0x0FU);
                            if (n_spi_state == SpiState::SPI_IDLE) {
                                n_sclk_q = n_ctrl_q & 1U;
                            }
                            if ((in.bus_wdata & 0xFFFFFFF0U) != 0) cov.hit("neg/reserved_bits_masked");
                        }
                        break;
                    case 4:  // CLKDIV
                        cov.hit("axi/reg_clkdiv_rw");
                        if (in.bus_wstrb & 1U) {
                            n_clkdiv_q = static_cast<uint16_t>((n_clkdiv_q & 0xFF00U) | (in.bus_wdata & 0xFFU));
                        }
                        if (in.bus_wstrb & 2U) {
                            n_clkdiv_q = static_cast<uint16_t>((n_clkdiv_q & 0x00FFU) | (in.bus_wdata & 0xFF00U));
                        }
                        if ((in.bus_wstrb & 0x3U) == 1U || (in.bus_wstrb & 0x3U) == 2U) {
                            cov.hit("neg/partial_wstrb_clkdiv");
                        }
                        if ((in.bus_wdata & 0xFFFF0000U) != 0) cov.hit("neg/reserved_bits_masked");
                        break;
                    case 5:  // CS
                        cov.hit("axi/reg_cs_rw");
                        if (in.bus_wstrb & 1U) {
                            n_cs_q = static_cast<uint8_t>(in.bus_wdata & 1U);
                            if ((in.bus_wdata & 0xFFFFFFFEU) != 0) cov.hit("neg/reserved_bits_masked");
                        }
                        break;
                    default:
                        cov.hit("neg/unmapped_raz_wi");
                        break;
                }
            }
        }

        // AXI Read FSM next state
        RState   n_r_state = r_state;
        uint32_t n_r_addr  = r_addr_q;
        uint8_t  n_r_len   = r_len_q;
        uint8_t  n_r_beat  = r_beat_q;
        if (r_state == RState::R_IDLE) {
            if (ar_hs) {
                n_r_state = RState::R_DATA;
                n_r_addr  = in.bus_araddr;
                n_r_len   = in.bus_arlen;
                n_r_beat  = 0;
            }
        } else {
            if (r_hs) {
                if (r_beat_q == r_len_q) {
                    n_r_state = RState::R_IDLE;
                } else {
                    n_r_beat = static_cast<uint8_t>(r_beat_q + 1U);
                    n_r_addr = r_addr_q + 4U;
                }
            }
        }

        // AXI Write FSM next state
        WState   n_w_state = w_state;
        uint32_t n_w_addr  = w_addr_q;
        if (w_state == WState::W_IDLE) {
            if (aw_hs) {
                n_w_state = WState::W_DATA;
                n_w_addr  = in.bus_awaddr;
            }
        } else if (w_state == WState::W_DATA) {
            if (w_hs) {
                if (in.bus_wlast) {
                    n_w_state = WState::W_RESP;
                } else {
                    n_w_addr = w_addr_q + 4U;
                }
            }
        } else {
            if (b_hs) {
                n_w_state = WState::W_IDLE;
            }
        }

        // Log trace row (cycle-collapsed for idle/running non-event cycles)
        std::ostringstream cols;
        cols << dv::fmt_seq_id(driver_seq_id, false) << "| "
             << axi_col << "| "
             << dat_col << " | "
             << static_cast<int>(out.spi_sclk) << " "
             << static_cast<int>(out.spi_mosi) << " "
             << static_cast<int>(in.spi_miso) << " "
             << static_cast<int>(out.spi_cs_n) << " "
             << static_cast<int>(out.spi_irq) << " |";

        if (is_event) {
            std::string ev_str = evt.str();
            ev_str += cycle_ok ? "PASS" : ("FAIL [" + err.str() + "]");
            log.log_row(in.cycle, false, "", cols.str(), ev_str);
        } else if (spi_state == SpiState::SPI_RUN) {
            std::string key = "SPI_RUN_" + std::to_string(driver_seq_id) + "_" +
                              std::to_string(out.spi_sclk) + "_" + std::to_string(out.spi_mosi);
            log.log_row(in.cycle, true, key, cols.str(), "SPI_RUN shifting");
        } else {
            log.log_row(in.cycle, true, "IDLE", cols.str(), "IDLE");
        }

        // Commit next golden state
        spi_state    = n_spi_state;
        tx_data_q    = n_tx_data_q;
        tx_shift_q   = n_tx_shift_q;
        rx_shift_q   = n_rx_shift_q;
        rx_data_q    = n_rx_data_q;
        rx_valid_q   = n_rx_valid_q;
        ctrl_q       = n_ctrl_q;
        clkdiv_q     = n_clkdiv_q;
        cs_q         = n_cs_q;
        bit_cnt_q    = n_bit_cnt_q;
        half_phase_q = n_half_phase_q;
        sclk_q       = n_sclk_q;
        div_cnt_q    = n_div_cnt_q;
        r_state      = n_r_state;
        r_addr_q     = n_r_addr;
        r_len_q      = n_r_len;
        r_beat_q     = n_r_beat;
        w_state      = n_w_state;
        w_addr_q     = n_w_addr;
    }
};

// ============================================================================
// 4. DRIVER: Drives DUT Input Pins with Monotonic SeqID & Virtual SPI Slave
// ============================================================================
class SPI_AXI_Driver {
public:
    VSPI_AXI_dv*        dut;
    SPI_AXI_InMonitor&  in_mon;
    SPI_AXI_OutMonitor& out_mon;
    SPI_AXI_Checker&    chk;
    dv::CycleTraceLogger& log;
    dv::SimContext<VSPI_AXI_dv>& sim;

    uint64_t next_seq_id = 1;

    SPI_AXI_Driver(dv::SimContext<VSPI_AXI_dv>& s,
                   SPI_AXI_InMonitor& im,
                   SPI_AXI_OutMonitor& om,
                   SPI_AXI_Checker& c,
                   dv::CycleTraceLogger& l)
        : dut(s.dut.get()), in_mon(im), out_mon(om), chk(c), log(l), sim(s) {
        clear_bus_inputs();
        dut->reset    = 0;
        dut->spi_miso = 0;
    }

    void clear_bus_inputs() {
        dut->bus_araddr  = 0;
        dut->bus_arlen   = 0;
        dut->bus_arsize  = 2;  // 4 bytes
        dut->bus_arburst = 1;  // INCR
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

    // One full cycle: evaluate combinational outputs, sample passive monitors, check, then posedge clk
    void step_cycle(uint64_t active_seq_id) {
        dut->clk = 0;
        dut->eval();
        if (sim.tfp) sim.tfp->dump(sim.sim_time++);

        auto in_s  = in_mon.sample(sim.cycle);
        auto out_s = out_mon.sample(sim.cycle);
        chk.check_and_step(in_s, out_s, log, active_seq_id);

        dut->clk = 1;
        dut->eval();
        if (sim.tfp) sim.tfp->dump(sim.sim_time++);
        sim.cycle++;
    }

    void run_reset(uint64_t seq_id, int cycles) {
        clear_bus_inputs();
        dut->reset = 1;
        for (int i = 0; i < cycles; ++i) {
            step_cycle(seq_id);
        }
        dut->reset = 0;
        step_cycle(0);
    }

    void run_axi_write(const SPI_AXI_Cmd& cmd) {
        if (cmd.wbeats.empty()) return;
        // AW phase
        dut->bus_awaddr  = cmd.awaddr;
        dut->bus_awlen   = static_cast<uint8_t>(cmd.wbeats.size() - 1U);
        dut->bus_awsize  = 2;
        dut->bus_awburst = 1;
        dut->bus_awvalid = 1;

        int guard = 0;
        while (true) {
            dut->clk = 0;
            dut->eval();
            bool aw_ok = (dut->bus_awready != 0);
            step_cycle(cmd.seq_id);
            if (aw_ok) break;
            if (++guard > 1000) break;
        }
        dut->bus_awvalid = 0;

        // W phase
        for (size_t i = 0; i < cmd.wbeats.size(); ++i) {
            const auto& b = cmd.wbeats[i];
            for (int d = 0; d < b.wvalid_delay; ++d) {
                dut->bus_wvalid = 0;
                step_cycle(cmd.seq_id);
            }
            dut->bus_wdata  = b.wdata;
            dut->bus_wstrb  = b.wstrb & 0xFU;
            dut->bus_wlast  = (i + 1 == cmd.wbeats.size()) ? 1U : 0U;
            dut->bus_wvalid = 1;

            guard = 0;
            while (true) {
                dut->clk = 0;
                dut->eval();
                bool w_ok = (dut->bus_wready != 0);
                step_cycle(cmd.seq_id);
                if (w_ok) break;
                if (++guard > 1000) break;
            }
            dut->bus_wvalid = 0;
            dut->bus_wlast  = 0;
        }

        // B phase
        for (int d = 0; d < cmd.bready_delay; ++d) {
            dut->bus_bready = 0;
            step_cycle(cmd.seq_id);
        }
        dut->bus_bready = 1;
        guard = 0;
        while (true) {
            dut->clk = 0;
            dut->eval();
            bool b_ok = (dut->bus_bvalid != 0);
            step_cycle(cmd.seq_id);
            if (b_ok) break;
            if (++guard > 1000) break;
        }
        dut->bus_bready = 0;
    }

    uint32_t run_axi_read(const SPI_AXI_Cmd& cmd) {
        uint32_t last_rdata = 0;
        // AR phase
        dut->bus_araddr  = cmd.araddr;
        dut->bus_arlen   = cmd.arlen;
        dut->bus_arsize  = 2;
        dut->bus_arburst = 1;
        dut->bus_arvalid = 1;

        int guard = 0;
        while (true) {
            dut->clk = 0;
            dut->eval();
            bool ar_ok = (dut->bus_arready != 0);
            step_cycle(cmd.seq_id);
            if (ar_ok) break;
            if (++guard > 1000) break;
        }
        dut->bus_arvalid = 0;

        // R phase
        for (int beat = 0; beat <= static_cast<int>(cmd.arlen); ++beat) {
            for (int d = 0; d < cmd.rready_delay; ++d) {
                dut->bus_rready = 0;
                step_cycle(cmd.seq_id);
            }
            dut->bus_rready = 1;
            guard = 0;
            while (true) {
                dut->clk = 0;
                dut->eval();
                bool r_ok = (dut->bus_rvalid != 0);
                if (r_ok) last_rdata = dut->bus_rdata;
                step_cycle(cmd.seq_id);
                if (r_ok) break;
                if (++guard > 1000) break;
            }
            dut->bus_rready = 0;
        }
        return last_rdata;
    }

    void run_concurrent_rw(const SPI_AXI_Cmd& cmd) {
        // Launch AR and AW simultaneously and drive both channels to completion
        bool aw_done = false, w_done = false, b_done = false;
        bool ar_done = false, r_done = false;
        size_t w_idx = 0;
        int w_wait = cmd.wbeats.empty() ? 0 : cmd.wbeats[0].wvalid_delay;
        int b_wait = cmd.bready_delay;
        int r_beat = 0;
        int r_wait = cmd.rready_delay;

        dut->bus_awaddr  = cmd.awaddr;
        dut->bus_awlen   = cmd.wbeats.empty() ? 0 : static_cast<uint8_t>(cmd.wbeats.size() - 1U);
        dut->bus_awsize  = 2;
        dut->bus_awburst = 1;

        dut->bus_araddr  = cmd.araddr;
        dut->bus_arlen   = cmd.arlen;
        dut->bus_arsize  = 2;
        dut->bus_arburst = 1;

        int guard = 0;
        while (!(b_done && r_done) && ++guard < 2000) {
            dut->bus_awvalid = aw_done ? 0 : 1;
            dut->bus_arvalid = ar_done ? 0 : 1;

            if (aw_done && !w_done) {
                if (w_wait > 0) {
                    dut->bus_wvalid = 0;
                    w_wait--;
                } else {
                    dut->bus_wdata  = cmd.wbeats[w_idx].wdata;
                    dut->bus_wstrb  = cmd.wbeats[w_idx].wstrb & 0xFU;
                    dut->bus_wlast  = (w_idx + 1 == cmd.wbeats.size()) ? 1U : 0U;
                    dut->bus_wvalid = 1;
                }
            } else {
                dut->bus_wvalid = 0;
                dut->bus_wlast  = 0;
            }

            if (w_done && !b_done) {
                if (b_wait > 0) {
                    dut->bus_bready = 0;
                    b_wait--;
                } else {
                    dut->bus_bready = 1;
                }
            } else {
                dut->bus_bready = 0;
            }

            if (ar_done && !r_done) {
                if (r_wait > 0) {
                    dut->bus_rready = 0;
                    r_wait--;
                } else {
                    dut->bus_rready = 1;
                }
            } else {
                dut->bus_rready = 0;
            }

            dut->clk = 0;
            dut->eval();
            bool aw_hs = dut->bus_awvalid && dut->bus_awready;
            bool w_hs  = dut->bus_wvalid  && dut->bus_wready;
            bool b_hs  = dut->bus_bvalid  && dut->bus_bready;
            bool ar_hs = dut->bus_arvalid && dut->bus_arready;
            bool r_hs  = dut->bus_rvalid  && dut->bus_rready;

            step_cycle(cmd.seq_id);

            if (aw_hs) aw_done = true;
            if (w_hs) {
                w_idx++;
                if (w_idx >= cmd.wbeats.size()) {
                    w_done = true;
                } else {
                    w_wait = cmd.wbeats[w_idx].wvalid_delay;
                }
            }
            if (b_hs) b_done = true;
            if (ar_hs) ar_done = true;
            if (r_hs) {
                if (r_beat == static_cast<int>(cmd.arlen)) {
                    r_done = true;
                } else {
                    r_beat++;
                    r_wait = cmd.rready_delay;
                }
            }
        }
        clear_bus_inputs();
    }

    // Virtual SPI Slave responder: drives spi_miso according to SPI mode and observed spi_sclk
    void run_wait_transfer(const SPI_AXI_Cmd& cmd) {
        uint8_t cpol = cmd.spi_mode & 1U;
        uint8_t cpha = (cmd.spi_mode >> 1) & 1U;
        int bit_idx = 7;

        dut->clk = 0;
        dut->eval();
        uint8_t prev_sclk = dut->spi_sclk & 1U;
        int edges_seen = (prev_sclk != cpol) ? 1 : 0;

        // Initial MISO bit
        if (cmd.fixed_miso) {
            dut->spi_miso = cmd.fixed_miso_val & 1U;
        } else if (cpha == 0) {
            dut->spi_miso = (cmd.slave_tx_byte >> 7) & 1U;
        } else {
            if (edges_seen == 1) {
                dut->spi_miso = (cmd.slave_tx_byte >> 7) & 1U;
                bit_idx = 6;
            } else {
                dut->spi_miso = 0;
            }
        }

        // Track SCLK edges until transfer finishes (16 edges total, or idle timeout if edges happened during B phase)
        int no_edge_cycles = 0;
        int guard = 0;
        while (edges_seen < 16 && ++guard < 2000) {
            step_cycle(cmd.seq_id);
            dut->clk = 0;
            dut->eval();
            uint8_t cur_sclk = dut->spi_sclk & 1U;
            if (cur_sclk != prev_sclk) {
                bool leading_edge = (prev_sclk == cpol && cur_sclk == (cpol ^ 1U));
                bool trailing_edge = (prev_sclk == (cpol ^ 1U) && cur_sclk == cpol);
                edges_seen++;
                no_edge_cycles = 0;
                if (!cmd.fixed_miso) {
                    if (cpha == 0 && trailing_edge) {
                        if (bit_idx > 0) bit_idx--;
                        dut->spi_miso = (cmd.slave_tx_byte >> bit_idx) & 1U;
                    } else if (cpha == 1 && leading_edge) {
                        dut->spi_miso = (cmd.slave_tx_byte >> bit_idx) & 1U;
                        if (bit_idx > 0) bit_idx--;
                    }
                }
                prev_sclk = cur_sclk;
            } else {
                no_edge_cycles++;
                // If SCLK returned to idle polarity and stayed quiet for >32 cycles, transfer is already done
                if (cur_sclk == cpol && no_edge_cycles > 32) break;
            }
        }
        // Extra settle cycle
        step_cycle(cmd.seq_id);
    }

    // Directed test: start transfer and perform RXDATA read handshake on exact spi_done cycle
    void run_simul_done_and_rxread(const SPI_AXI_Cmd& cmd) {
        // 1. Write TXDATA via AW + W, and note exact cycle W handshake happens
        dut->bus_awaddr  = SPI_BASE_ADDR + REG_TXDATA;
        dut->bus_awlen   = 0;
        dut->bus_awsize  = 2;
        dut->bus_awburst = 1;
        dut->bus_awvalid = 1;
        step_cycle(cmd.seq_id);
        dut->bus_awvalid = 0;

        dut->bus_wdata  = cmd.tx_byte_hint;
        dut->bus_wstrb  = 0x1;
        dut->bus_wlast  = 1;
        dut->bus_wvalid = 1;
        step_cycle(cmd.seq_id);  // Transfer enters SPI_RUN on this rising edge!
        dut->bus_wvalid = 0;
        dut->bus_wlast  = 0;

        // Complete B handshake on cycle 1 of SPI_RUN
        dut->bus_bready = 1;
        step_cycle(cmd.seq_id);  // Cycle 1 of SPI_RUN
        dut->bus_bready = 0;

        uint32_t total_run_cycles = 16U * (static_cast<uint32_t>(cmd.clkdiv_hint) + 1U);
        // We already consumed 1 cycle of SPI_RUN (the B handshake cycle).
        // spi_done occurs on cycle `total_run_cycles` of SPI_RUN.
        // We want AR handshake on cycle `total_run_cycles - 1`, so R_DATA (`rvalid && rready`)
        // executes on cycle `total_run_cycles` (the EXACT spi_done cycle)!
        for (uint32_t c = 2; c < total_run_cycles - 1; ++c) {
            step_cycle(cmd.seq_id);
        }

        // Cycle total_run_cycles - 1: AR handshake to RXDATA (+0x04)
        dut->bus_araddr  = SPI_BASE_ADDR + REG_RXDATA;
        dut->bus_arlen   = 0;
        dut->bus_arsize  = 2;
        dut->bus_arburst = 1;
        dut->bus_arvalid = 1;
        step_cycle(cmd.seq_id);
        dut->bus_arvalid = 0;

        // Cycle total_run_cycles: R handshake to RXDATA simultaneously with spi_done!
        dut->bus_rready = 1;
        step_cycle(cmd.seq_id);
        dut->bus_rready = 0;
    }

    void execute(SPI_AXI_Cmd cmd) {
        cmd.seq_id = next_seq_id++;
        switch (cmd.kind) {
            case CmdKind::RESET_PULSE:
                run_reset(cmd.seq_id, cmd.cycles);
                break;
            case CmdKind::AXI_WRITE:
                run_axi_write(cmd);
                break;
            case CmdKind::AXI_READ:
                (void)run_axi_read(cmd);
                break;
            case CmdKind::AXI_CONCURRENT_RW:
                run_concurrent_rw(cmd);
                break;
            case CmdKind::SPI_TRANSFER_WAIT:
                run_wait_transfer(cmd);
                break;
            case CmdKind::SIMUL_DONE_AND_RXREAD:
                run_simul_done_and_rxread(cmd);
                break;
            case CmdKind::IDLE_CYCLES:
                for (int i = 0; i < cmd.cycles; ++i) {
                    step_cycle(cmd.seq_id);
                }
                break;
        }
    }
};

}  // namespace

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../SPI_AXI.trace");
    dv::SimContext<VSPI_AXI_dv> sim(opt.vcd_trace, "SPI_AXI_waveform.vcd");

    SPI_AXI_Generator   gen;
    gen.generate(opt.seed, opt.len);

    SPI_AXI_InMonitor   in_mon(sim.dut.get());
    SPI_AXI_OutMonitor  out_mon(sim.dut.get());
    SPI_AXI_Checker     chk;
    dv::CycleTraceLogger log;

    // Strictly column-aligned header and separator
    const std::string hdr =
        "   Cycle    |  SeqID   |   AXI Event  |   Data     | S M I C Q | Event & Verdict";
    const std::string sep =
        "------------+----------+--------------+------------+-----------+----------------------------------------";
    if (!log.open(opt.trace_file_path, "SPI_AXI", opt.seed, hdr, sep, 108, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    SPI_AXI_Driver drv(sim, in_mon, out_mon, chk, log);

    while (gen.has_next()) {
        drv.execute(gen.next());
    }
    // Drain a few idle cycles at the end
    for (int i = 0; i < 4; ++i) {
        drv.step_cycle(0);
    }

    std::ostringstream cov_str;
    cov_str << chk.cov.covered_bins() << "/" << chk.cov.total_bins() << " bins";

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "CycleChecks=" + std::to_string(chk.cycle_checks) + " | Cov=" + cov_str.str());

    if (!opt.cov_out_path.empty()) {
        chk.cov.write_json(opt.cov_out_path, "SPI_AXI", opt.seed, sim.cycle,
                           chk.total_checked, chk.pass_count, chk.fail_count);
    }

    dv::print_dv_summary(
        "SPI_AXI", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
        "verif/Top_Level/SPI_AXI/SPI_AXI.trace",
        {
            {"Cycle-Accurate Checks", std::to_string(chk.cycle_checks)},
            {"Functional Coverage",   cov_str.str()},
        });

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
