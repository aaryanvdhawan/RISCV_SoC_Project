// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L2_Cache (Memory)
// Location: verif/Memory/L2_Cache/L2_Cache_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Memory/L2_Cache.json)
//
// Architecture:
//   1. L2_Cache_Generator  : Directed + corner + weighted constrained-random
//                            + DOC_ERROR (DRAM refill faults) + PURE_GIGO
//   2. L2_Cache_Driver     : Drives core-side s_axi_* / snoop_inval_* & reset
//                            + independent 32-bit DRAM responder on m_axi_*
//   3. L2_Cache_InMonitor  : Passive pin observer (const VL2_Cache_dv* ONLY)
//      L2_Cache_OutMonitor : Passive pin observer (const VL2_Cache_dv* ONLY)
//   4. L2_Cache_Checker    : Independent architectural memory + protocol +
//                            microarchitectural assertion scoreboard
// ============================================================================

#include "VL2_Cache_dv.h"
#include "axi4_dv.hpp"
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

// ----------------------------------------------------------------------------
// Helper: Line & Address Slicing (per L2_Cache spec: tag[31:12], set[11:4], bank[3])
// ----------------------------------------------------------------------------
static constexpr uint32_t L2_LINE_MASK = 0xFFFFFFF0U;

static inline uint32_t make_l2_addr(uint32_t tag, uint8_t set, uint8_t bank, uint8_t byte_off = 0) {
    return ((tag & 0xFFFFFU) << 12) |
           (static_cast<uint32_t>(set) << 4) |
           (static_cast<uint32_t>(bank & 1U) << 3) |
           static_cast<uint32_t>(byte_off & 7U);
}

static inline uint32_t addr_tag(uint32_t a)  { return (a >> 12) & 0xFFFFFU; }
static inline uint8_t  addr_set(uint32_t a)  { return static_cast<uint8_t>((a >> 4) & 0xFFU); }
static inline uint8_t  addr_bank(uint32_t a) { return static_cast<uint8_t>((a >> 3) & 1U); }

// ----------------------------------------------------------------------------
// Stimulus & Transaction Definitions
// ----------------------------------------------------------------------------
enum class StimKind : uint8_t {
    READ      = 0,
    WRITE     = 1,
    SNOOP     = 2,
    IDLE      = 3,
    RESET     = 4,
    ARB_TEST  = 5
};

enum class DirectedCheck : uint8_t {
    NONE                 = 0,
    EXPECT_HIT           = 1,
    EXPECT_MISS          = 2,
    EXPECT_NO_DRAM_AR    = 3,  // Full-line write-miss optimization
    EXPECT_FAULT_RRESP   = 4,  // DOC_ERROR: demand read fault
    EXPECT_FAULT_BRESP   = 5,  // DOC_ERROR: partial write-miss fault
    EXPECT_SNOOP_CLEAN   = 6,  // Snoop clean hit/miss -> no VB writeback
    EXPECT_SNOOP_DIRTY   = 7,  // Snoop dirty hit -> VB writeback occurs
    EXPECT_PREFETCH_ALLOC = 8, // Idle window should observe OBL prefetch allocation
    EXPECT_PREFETCH_CLAMP = 9  // Idle window after set=0xFF must NOT prefetch next page
};

struct DramFaultSpec {
    bool    active     = false;
    uint32_t line_addr = 0;
    uint8_t rresp      = 0;  // 2 = SLVERR, 3 = DECERR
    uint8_t fault_beat = 0;  // 0..3
};

struct L2StimItem {
    StimKind          kind         = StimKind::READ;
    dv::NegPolicy     neg_policy   = dv::NegPolicy::NORMAL;
    DirectedCheck     dir_check    = DirectedCheck::NONE;
    dv::axi4::AxiMode axi_mode     = dv::axi4::AXI_FAST;
    std::string       desc;

    uint32_t addr       = 0;
    uint8_t  len        = 0;       // 0 = 1 beat (64b), 1 = 2 beats (128b)
    uint64_t wdata[2]   = {0, 0};
    uint8_t  wstrb[2]   = {0, 0};
    uint32_t idle_cycles = 0;
    bool     core_bp    = false;   // Enable random rready/bready/wvalid stalls

    // Arbitration test flags
    bool     arb_snoop  = false;
    bool     arb_ar     = false;
    bool     arb_aw     = false;

    // Optional DRAM fault to arm before issuing this stimulus
    DramFaultSpec dram_fault{};

    // Expected fault code or target address for directed checks
    uint8_t  expected_resp = 0;
    uint32_t check_addr    = 0;
};

struct L2_Cache_InTx {
    uint64_t      seq_id      = 0;
    uint64_t      start_cycle = 0;
    StimKind      kind        = StimKind::READ;
    uint32_t      addr        = 0;
    uint8_t       len         = 0;
    uint64_t      wr_bank0    = 0;
    uint64_t      wr_bank1    = 0;
    uint8_t       strb_bank0  = 0;
    uint8_t       strb_bank1  = 0;
    bool          arb_snoop   = false;
    bool          arb_ar      = false;
    bool          arb_aw      = false;
};

struct L2_Cache_OutTx {
    uint64_t seq_id           = 0;
    uint64_t complete_cycle   = 0;
    uint64_t latency_cycles   = 0;
    StimKind kind             = StimKind::READ;
    uint64_t rdata[2]         = {0, 0};
    uint8_t  rbeats           = 0;
    uint8_t  resp             = 0;
    int      hit_pulses       = 0;
    int      miss_pulses      = 0;
    int      dram_ar_count    = 0;
    uint32_t dram_ar_addr     = 0;
    uint8_t  dram_rresp       = 0;
};

// ----------------------------------------------------------------------------
// 32-Bit DRAM-Side AXI4 Slave Responder (with Fault Injection + Wait Modes)
// ----------------------------------------------------------------------------
class L2DramSlave32 {
public:
    dv::axi4::Axi4SparseMemory mem;
    std::mt19937               rng;

    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };
    enum WrState { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };

    RdState  rd_state        = RD_IDLE;
    uint32_t rd_addr         = 0;
    uint8_t  rd_beat         = 0;
    uint8_t  rd_len          = 0;
    int      rd_delay        = 0;
    uint8_t  rd_fault_resp   = 0;
    uint8_t  rd_fault_beat   = 0;

    WrState           wr_state        = WR_IDLE;
    dv::axi4::AxiMode wr_latched_mode = dv::axi4::AXI_FAST;
    uint32_t          wr_addr         = 0;
    uint8_t           wr_beat         = 0;
    uint8_t           wr_len          = 0;
    int               wr_delay        = 0;
    int               aw_wait_cnt     = 0;
    int               w_wait_cnt      = 0;

    std::map<uint32_t, DramFaultSpec> armed_faults;

    explicit L2DramSlave32(uint32_t seed)
        : mem(dv::axi4::Axi4SparseMemory::hash_default_byte),
          rng(seed ^ 0x3C6EF372U) {}

    void arm_fault(const DramFaultSpec& fs) {
        if (fs.active) {
            armed_faults[fs.line_addr & L2_LINE_MASK] = fs;
        }
    }

    void clear_faults() { armed_faults.clear(); }

    bool write_busy() const { return wr_state != WR_IDLE; }
    bool busy() const { return (rd_state != RD_IDLE) || (wr_state != WR_IDLE); }

    void reset_fsm() {
        rd_state = RD_IDLE;
        wr_state = WR_IDLE;
        wr_latched_mode = dv::axi4::AXI_FAST;
        rd_delay = wr_delay = aw_wait_cnt = w_wait_cnt = 0;
        rd_fault_resp = 0;
        rd_fault_beat = 0;
    }

    void drive_reset_outputs(VL2_Cache_dv* dut) {
        dut->m_axi_awready = 0;
        dut->m_axi_wready  = 0;
        dut->m_axi_bresp   = 0;
        dut->m_axi_bvalid  = 0;
        dut->m_axi_arready = 0;
        dut->m_axi_rdata   = 0;
        dut->m_axi_rresp   = 0;
        dut->m_axi_rlast   = 0;
        dut->m_axi_rvalid  = 0;
        reset_fsm();
    }

    void drive_outputs(VL2_Cache_dv* dut, dv::axi4::AxiMode mode) {
        bool rd_bp = (mode == dv::axi4::AXI_RAND_BP);
        // Read channel (AR/R)
        if (rd_state == RD_IDLE) {
            dut->m_axi_arready = (!rd_bp || (rng() % 2 == 0)) ? 1 : 0;
            dut->m_axi_rvalid  = 0;
            dut->m_axi_rdata   = 0;
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = 0;
        } else if (rd_state == RD_WAIT) {
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 0;
            dut->m_axi_rdata   = 0;
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = 0;
        } else {
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 1;
            dut->m_axi_rdata   = mem.read_u32(rd_addr + static_cast<uint32_t>(rd_beat) * 4U);
            dut->m_axi_rresp   = (rd_fault_resp != 0 && rd_beat == rd_fault_beat) ? rd_fault_resp : 0;
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Write channel (AW/W/B — independent of AR/R)
        if (wr_state == WR_IDLE) {
            if (mode == dv::axi4::AXI_FAST)         dut->m_axi_awready = 1;
            else if (mode == dv::axi4::AXI_SLOW_WR) dut->m_axi_awready = (aw_wait_cnt >= 4) ? 1 : 0;
            else                                    dut->m_axi_awready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_wready = 0;
            dut->m_axi_bvalid = 0;
            dut->m_axi_bresp  = 0;
        } else if (wr_state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (wr_latched_mode == dv::axi4::AXI_FAST)         dut->m_axi_wready = 1;
            else if (wr_latched_mode == dv::axi4::AXI_SLOW_WR) dut->m_axi_wready = (w_wait_cnt >= 3) ? 1 : 0;
            else                                               dut->m_axi_wready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_bvalid = 0;
            dut->m_axi_bresp  = 0;
        } else if (wr_state == WR_BWAIT) {
            dut->m_axi_awready = 0;
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 0;
            dut->m_axi_bresp   = 0;
        } else {
            dut->m_axi_awready = 0;
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 1;
            dut->m_axi_bresp   = 0;
        }
    }

    void step_before_posedge(const VL2_Cache_dv* dut, dv::axi4::AxiMode mode) {
        bool rd_bp = (mode == dv::axi4::AXI_RAND_BP);
        // 1. Read channel
        if (rd_state == RD_IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                rd_addr = dut->m_axi_araddr;
                rd_len  = dut->m_axi_arlen;
                rd_beat = 0;
                rd_fault_resp = 0;
                rd_fault_beat = 0;
                auto it = armed_faults.find(rd_addr & L2_LINE_MASK);
                if (it != armed_faults.end()) {
                    rd_fault_resp = it->second.rresp;
                    rd_fault_beat = it->second.fault_beat;
                    armed_faults.erase(it);  // one-shot fault
                }
                rd_delay = rd_bp ? static_cast<int>(rng() % 3) : 0;
                rd_state = (rd_delay > 0) ? RD_WAIT : RD_BURST;
            }
        } else if (rd_state == RD_WAIT) {
            if (--rd_delay <= 0) rd_state = RD_BURST;
        } else if (rd_state == RD_BURST) {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (rd_beat >= rd_len) {
                    rd_state = RD_IDLE;
                    rd_fault_resp = 0;
                } else {
                    rd_beat++;
                    rd_delay = rd_bp ? static_cast<int>(rng() % 3) : 0;
                    if (rd_delay > 0) rd_state = RD_WAIT;
                }
            }
        }

        // 2. Write channel
        if (wr_state == WR_IDLE) {
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                wr_addr = dut->m_axi_awaddr;
                wr_len  = dut->m_axi_awlen;
                wr_beat = 0;
                aw_wait_cnt = 0;
                w_wait_cnt  = 0;
                wr_latched_mode = mode;
                wr_state = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (wr_state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                uint32_t beat_addr = wr_addr + static_cast<uint32_t>(wr_beat) * 4U;
                mem.write_u32(beat_addr, static_cast<uint8_t>(dut->m_axi_wstrb & 0xFU),
                              static_cast<uint32_t>(dut->m_axi_wdata));
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || wr_beat >= wr_len) {
                    if (wr_latched_mode == dv::axi4::AXI_SLOW_WR)      wr_delay = 6;
                    else if (wr_latched_mode == dv::axi4::AXI_RAND_BP) wr_delay = static_cast<int>(rng() % 4);
                    else                                               wr_delay = 0;
                    wr_state = (wr_delay > 0) ? WR_BWAIT : WR_RESP;
                } else {
                    wr_beat++;
                }
            } else if (dut->m_axi_wvalid && !dut->m_axi_wready) {
                w_wait_cnt++;
            }
        } else if (wr_state == WR_BWAIT) {
            if (--wr_delay <= 0) wr_state = WR_RESP;
        } else if (wr_state == WR_RESP) {
            if (dut->m_axi_bvalid && dut->m_axi_bready) {
                wr_state = WR_IDLE;
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 1. GENERATOR: Directed + Corner + Negative/GIGO + Weighted Constrained-Random
// ----------------------------------------------------------------------------
class L2_Cache_Generator {
public:
    std::queue<L2StimItem> stim_queue;

    void push_read(uint32_t addr, uint8_t len, const std::string& desc,
                   DirectedCheck dc = DirectedCheck::NONE,
                   dv::axi4::AxiMode mode = dv::axi4::AXI_FAST,
                   bool core_bp = false,
                   DramFaultSpec fault = {},
                   dv::NegPolicy neg = dv::NegPolicy::NORMAL) {
        L2StimItem it;
        it.kind          = StimKind::READ;
        it.neg_policy    = neg;
        it.dir_check     = dc;
        it.axi_mode      = mode;
        it.desc          = desc;
        it.addr          = addr;
        it.len           = len;
        it.core_bp       = core_bp;
        it.dram_fault    = fault;
        it.expected_resp = fault.active ? fault.rresp : 0;
        stim_queue.push(it);
    }

    void push_write(uint32_t addr, uint8_t len, uint64_t d0, uint8_t s0,
                    uint64_t d1, uint8_t s1, const std::string& desc,
                    DirectedCheck dc = DirectedCheck::NONE,
                    dv::axi4::AxiMode mode = dv::axi4::AXI_FAST,
                    bool core_bp = false,
                    DramFaultSpec fault = {},
                    dv::NegPolicy neg = dv::NegPolicy::NORMAL) {
        L2StimItem it;
        it.kind          = StimKind::WRITE;
        it.neg_policy    = neg;
        it.dir_check     = dc;
        it.axi_mode      = mode;
        it.desc          = desc;
        it.addr          = addr;
        it.len           = len;
        it.wdata[0]      = d0;
        it.wstrb[0]      = s0;
        it.wdata[1]      = d1;
        it.wstrb[1]      = s1;
        it.core_bp       = core_bp;
        it.dram_fault    = fault;
        it.expected_resp = fault.active ? fault.rresp : 0;
        stim_queue.push(it);
    }

    void push_snoop(uint32_t addr, const std::string& desc,
                    DirectedCheck dc = DirectedCheck::NONE,
                    dv::axi4::AxiMode mode = dv::axi4::AXI_FAST) {
        L2StimItem it;
        it.kind      = StimKind::SNOOP;
        it.dir_check = dc;
        it.axi_mode  = mode;
        it.desc      = desc;
        it.addr      = addr;
        stim_queue.push(it);
    }

    void push_idle(uint32_t cycles, const std::string& desc,
                   DirectedCheck dc = DirectedCheck::NONE,
                   uint32_t check_addr = 0,
                   dv::axi4::AxiMode mode = dv::axi4::AXI_FAST,
                   DramFaultSpec fault = {}) {
        L2StimItem it;
        it.kind        = StimKind::IDLE;
        it.dir_check   = dc;
        it.axi_mode    = mode;
        it.desc        = desc;
        it.idle_cycles = cycles;
        it.check_addr  = check_addr;
        it.dram_fault  = fault;
        stim_queue.push(it);
    }

    void push_reset(const std::string& desc) {
        L2StimItem it;
        it.kind = StimKind::RESET;
        it.desc = desc;
        stim_queue.push(it);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // ====================================================================
        // PHASE 1: Directed Cold Reads, Bank-Wrap 2-Beat Reads & Read Hits
        // ====================================================================
        uint32_t a1 = make_l2_addr(0x80001, 0x02, 0);
        push_read(a1, 0, "P1_COLD_RD_1B_B0", DirectedCheck::EXPECT_MISS);
        push_read(a1 | 8U, 0, "P1_HIT_RD_1B_B1", DirectedCheck::EXPECT_HIT);
        push_read(a1, 1, "P1_HIT_RD_2B_B0_B1", DirectedCheck::EXPECT_HIT);
        push_read(a1 | 8U, 1, "P1_HIT_RD_2B_B1_B0_WRAP", DirectedCheck::EXPECT_HIT,
                  dv::axi4::AXI_FAST, true);

        // Cold 2-beat read starting at bank 1 (wrap)
        uint32_t a2 = make_l2_addr(0x80002, 0x05, 1);
        push_read(a2, 1, "P1_COLD_RD_2B_WRAP", DirectedCheck::EXPECT_MISS,
                  dv::axi4::AXI_RAND_BP, true);
        push_read(a2 & ~8U, 1, "P1_HIT_RD_2B_NORM", DirectedCheck::EXPECT_HIT);

        // ====================================================================
        // PHASE 2: Directed Partial Write Misses, Write Hits & Zero-Strobe GIGO
        // ====================================================================
        uint32_t w1 = make_l2_addr(0x80010, 0x10, 0);
        push_write(w1, 0, 0x1122334455667788ULL, 0x0F, 0, 0,
                   "P2_PARTIAL_WR_MISS_1B_B0", DirectedCheck::EXPECT_MISS);
        push_read(w1, 1, "P2_RD_AFTER_PARTIAL_WR", DirectedCheck::EXPECT_HIT);

        // Write hit to bank 1 with alternating byte strobes
        push_write(w1 | 8U, 0, 0xAABBCCDDEEFF0011ULL, 0xAA, 0, 0,
                   "P2_WR_HIT_1B_B1_ALT", DirectedCheck::EXPECT_HIT);
        push_read(w1, 1, "P2_RD_AFTER_WR_HIT_ALT", DirectedCheck::EXPECT_HIT);

        // Partial 2-beat write miss starting at bank 1 (wrap)
        uint32_t w2 = make_l2_addr(0x80011, 0x12, 1);
        push_write(w2, 1, 0xDEADBEEFCAFEBABEULL, 0x55, 0x0123456789ABCDEFULL, 0xF0,
                   "P2_PARTIAL_WR_MISS_2B_WRAP", DirectedCheck::EXPECT_MISS,
                   dv::axi4::AXI_FAST, true);
        push_read(w2 & ~8U, 1, "P2_RD_AFTER_2B_WRAP_WR", DirectedCheck::EXPECT_HIT);

        // Zero-strobe write hit & write miss (PURE_GIGO / edge corner)
        push_write(w2, 0, 0xFFFFFFFFFFFFFFFFULL, 0x00, 0, 0,
                   "P2_ZERO_STRB_WR_HIT", DirectedCheck::EXPECT_HIT,
                   dv::axi4::AXI_FAST, false, {}, dv::NegPolicy::PURE_GIGO);
        push_read(w2 & ~8U, 1, "P2_RD_VERIFY_ZERO_STRB_HIT", DirectedCheck::EXPECT_HIT);

        uint32_t w_zmiss = make_l2_addr(0x80012, 0x14, 0);
        push_write(w_zmiss, 0, 0xFFFFFFFFFFFFFFFFULL, 0x00, 0, 0,
                   "P2_ZERO_STRB_WR_MISS", DirectedCheck::EXPECT_MISS,
                   dv::axi4::AXI_FAST, false, {}, dv::NegPolicy::PURE_GIGO);
        push_read(w_zmiss, 1, "P2_RD_VERIFY_ZERO_STRB_MISS", DirectedCheck::EXPECT_HIT);

        // Unaligned low address bits [2:0] != 0 (PURE_GIGO / corner)
        push_read(w1 | 0x5U, 0, "P2_UNALIGNED_LOW_BITS_RD", DirectedCheck::EXPECT_HIT,
                  dv::axi4::AXI_FAST, false, {}, dv::NegPolicy::PURE_GIGO);

        // ====================================================================
        // PHASE 3: Full-Line Write-Miss Optimization (No DRAM AR Refill!)
        // ====================================================================
        // Use sets far from prior prefetches so lines are guaranteed cold
        uint32_t fl1 = make_l2_addr(0x80020, 0x30, 0);
        push_write(fl1, 1, 0xCAFE0001CAFE0002ULL, 0xFF, 0xBEEF0003BEEF0004ULL, 0xFF,
                   "P3_FULL_LINE_WR_MISS_B0", DirectedCheck::EXPECT_NO_DRAM_AR);
        push_read(fl1, 1, "P3_RD_AFTER_FULL_LINE_B0", DirectedCheck::EXPECT_HIT);

        uint32_t fl2 = make_l2_addr(0x80021, 0x35, 1);
        push_write(fl2, 1, 0xFACE1111FACE2222ULL, 0xFF, 0x123456789ABCDEF0ULL, 0xFF,
                   "P3_FULL_LINE_WR_MISS_B1_WRAP", DirectedCheck::EXPECT_NO_DRAM_AR);
        push_read(fl2 & ~8U, 1, "P3_RD_AFTER_FULL_LINE_B1", DirectedCheck::EXPECT_HIT);

        // ====================================================================
        // PHASE 4: 4-Way Set Associativity & Tree-PLRU Dirty/Clean Evictions
        // ====================================================================
        const uint8_t plru_set = 0x40;
        uint32_t t0 = make_l2_addr(0x81000, plru_set, 0);
        uint32_t t1 = make_l2_addr(0x81001, plru_set, 0);
        uint32_t t2 = make_l2_addr(0x81002, plru_set, 0);
        uint32_t t3 = make_l2_addr(0x81003, plru_set, 0);
        uint32_t t4 = make_l2_addr(0x81004, plru_set, 0);
        uint32_t t5 = make_l2_addr(0x81005, plru_set, 0);

        // Fill 4 ways: t0 dirty, t1 clean, t2 dirty, t3 clean
        push_write(t0, 1, 0xAAAA0000AAAA0001ULL, 0xFF, 0xAAAA0002AAAA0003ULL, 0xFF,
                   "P4_FILL_W0_DIRTY", DirectedCheck::EXPECT_NO_DRAM_AR);
        push_read(t1, 1, "P4_FILL_W1_CLEAN", DirectedCheck::EXPECT_MISS);
        push_write(t2, 1, 0xCCCC0000CCCC0001ULL, 0xFF, 0xCCCC0002CCCC0003ULL, 0xFF,
                   "P4_FILL_W2_DIRTY", DirectedCheck::EXPECT_NO_DRAM_AR);
        push_read(t3, 1, "P4_FILL_W3_CLEAN", DirectedCheck::EXPECT_MISS);

        // All 4 ways must hit
        push_read(t0, 1, "P4_HIT_W0", DirectedCheck::EXPECT_HIT);
        push_read(t1, 1, "P4_HIT_W1", DirectedCheck::EXPECT_HIT);
        push_read(t2, 1, "P4_HIT_W2", DirectedCheck::EXPECT_HIT);
        push_read(t3, 1, "P4_HIT_W3", DirectedCheck::EXPECT_HIT);

        // 5th & 6th tags force evictions (including dirty writebacks)
        push_read(t4, 1, "P4_EVICT_1", DirectedCheck::EXPECT_MISS);
        push_read(t5, 1, "P4_EVICT_2", DirectedCheck::EXPECT_MISS);

        // Re-read all 4 original tags to confirm dirty data survived eviction
        push_read(t0, 1, "P4_RECHECK_T0");
        push_read(t1, 1, "P4_RECHECK_T1");
        push_read(t2, 1, "P4_RECHECK_T2");
        push_read(t3, 1, "P4_RECHECK_T3");

        // ====================================================================
        // PHASE 5: Decoupled Victim Buffer + Same-Address Coherency Guard
        //          (Under AXI_SLOW_WR so VB stays occupied during next misses)
        // ====================================================================
        const uint8_t vb_set = 0x50;
        uint32_t v0 = make_l2_addr(0x82000, vb_set, 0);
        uint32_t v1 = make_l2_addr(0x82001, vb_set, 0);
        uint32_t v2 = make_l2_addr(0x82002, vb_set, 0);
        uint32_t v3 = make_l2_addr(0x82003, vb_set, 0);
        uint32_t v4 = make_l2_addr(0x82004, vb_set, 0);
        uint32_t v5 = make_l2_addr(0x82005, vb_set, 0);

        // Fill all 4 ways as DIRTY
        push_write(v0, 1, 0xD000000000000001ULL, 0xFF, 0xD000000000000002ULL, 0xFF, "P5_VB_DIRTY_0");
        push_write(v1, 1, 0xD111111111111111ULL, 0xFF, 0xD111111111111112ULL, 0xFF, "P5_VB_DIRTY_1");
        push_write(v2, 1, 0xD222222222222221ULL, 0xFF, 0xD222222222222222ULL, 0xFF, "P5_VB_DIRTY_2");
        push_write(v3, 1, 0xD333333333333331ULL, 0xFF, 0xD333333333333332ULL, 0xFF, "P5_VB_DIRTY_3");

        // Under AXI_SLOW_WR: evict v0 (PLRU victim) into VB, concurrently refill v4!
        push_read(v4, 1, "P5_EVICT_V0_INTO_SLOW_VB", DirectedCheck::EXPECT_MISS, dv::axi4::AXI_SLOW_WR);
        // Immediately read v0 back while VB is STILL draining v0 -> tests vb_addr_conflict guard!
        push_read(v0, 1, "P5_COHERENCY_GUARD_READ_V0", DirectedCheck::NONE, dv::axi4::AXI_SLOW_WR);
        // Back-to-back dirty eviction while VB may still be draining -> tests !vb_valid wait!
        push_write(v5, 1, 0xD555555555555551ULL, 0xFF, 0xD555555555555552ULL, 0xFF,
                   "P5_BACK_TO_BACK_DIRTY_EVICT", DirectedCheck::NONE, dv::axi4::AXI_SLOW_WR);
        push_read(v1, 1, "P5_VERIFY_V1_POST_VB", DirectedCheck::NONE, dv::axi4::AXI_SLOW_WR);
        push_read(v2, 1, "P5_VERIFY_V2_POST_VB", DirectedCheck::NONE, dv::axi4::AXI_SLOW_WR);
        push_read(v3, 1, "P5_VERIFY_V3_POST_VB", DirectedCheck::NONE, dv::axi4::AXI_SLOW_WR);

        // ====================================================================
        // PHASE 6: Hardware OBL Tagged Prefetcher + 4 KB Page Boundary Clamp
        // ====================================================================
        // Drain any prior pending prefetch / VB
        push_idle(40, "P6_DRAIN_IDLE");

        uint32_t pf_base = make_l2_addr(0x83000, 0x60, 0);
        uint32_t pf_n1   = make_l2_addr(0x83000, 0x61, 0);
        uint32_t pf_n2   = make_l2_addr(0x83000, 0x62, 0);

        // Demand miss to set 0x60 -> enqueues OBL prefetch for set 0x61
        push_read(pf_base, 1, "P6_OBL_TRIGGER_MISS_60", DirectedCheck::EXPECT_MISS);
        // Idle window allows OBL prefetch of 0x61 to launch and allocate
        push_idle(25, "P6_OBL_WAIT_ALLOC_61", DirectedCheck::EXPECT_PREFETCH_ALLOC, pf_n1);
        // Demand read to 0x61 MUST HIT (prefetched!) and enqueue chain prefetch for 0x62
        push_read(pf_n1, 1, "P6_OBL_HIT_61_CHAIN_62", DirectedCheck::EXPECT_HIT);
        push_idle(25, "P6_OBL_WAIT_ALLOC_62", DirectedCheck::EXPECT_PREFETCH_ALLOC, pf_n2);
        // Demand read to 0x62 MUST HIT
        push_read(pf_n2, 1, "P6_OBL_HIT_62", DirectedCheck::EXPECT_HIT);

        // 4 KB Page Boundary Clamp: demand miss at set = 0xFF MUST NOT prefetch next page set 0x00!
        push_idle(30, "P6_DRAIN_BEFORE_CLAMP");
        uint32_t pg_end  = make_l2_addr(0x83010, 0xFF, 0);
        uint32_t pg_next = make_l2_addr(0x83011, 0x00, 0);
        push_read(pg_end, 1, "P6_PAGE_END_SET_FF_MISS", DirectedCheck::EXPECT_MISS);
        push_idle(25, "P6_VERIFY_4KB_CLAMP_NO_PF", DirectedCheck::EXPECT_PREFETCH_CLAMP, pg_next);
        // Confirm pg_next is still a MISS (was not prefetched)
        push_read(pg_next, 1, "P6_CONFIRM_NEXT_PAGE_MISS", DirectedCheck::EXPECT_MISS);

        // Prefetch encountering a DRAM fault must silently drop without corrupting cache
        push_idle(25, "P6_DRAIN_BEFORE_PF_FAULT");
        uint32_t pff0 = make_l2_addr(0x83020, 0x70, 0);
        uint32_t pff1 = make_l2_addr(0x83020, 0x71, 0);
        push_read(pff0, 1, "P6_PF_FAULT_TRIGGER", DirectedCheck::EXPECT_MISS);
        push_idle(25, "P6_PF_FAULT_DROP_SILENT", DirectedCheck::NONE, 0, dv::axi4::AXI_FAST,
                  DramFaultSpec{true, pff1, 2, 1});
        // Subsequent demand read to pff1 must MISS (prefetch was not allocated) and succeed
        push_read(pff1, 1, "P6_PF_FAULT_VERIFY_NOT_ALLOC", DirectedCheck::EXPECT_MISS);

        // ====================================================================
        // PHASE 7: Phase 5 Snoop Invalidation & S_IDLE Priority Arbitration
        // ====================================================================
        push_idle(25, "P7_DRAIN_IDLE");
        // 7a. Snoop hit on CLEAN line -> invalidates without DRAM WB
        uint32_t sn_clean = make_l2_addr(0x84000, 0x80, 0);
        push_read(sn_clean, 1, "P7_LOAD_CLEAN_LINE", DirectedCheck::EXPECT_MISS);
        push_snoop(sn_clean, "P7_SNOOP_CLEAN_HIT", DirectedCheck::EXPECT_SNOOP_CLEAN);
        push_read(sn_clean, 1, "P7_RD_AFTER_CLEAN_SNOOP_MISS", DirectedCheck::EXPECT_MISS);

        // 7b. Snoop hit on DIRTY line -> invalidates & flushes via VB; immediate read under SLOW_WR
        uint32_t sn_dirty = make_l2_addr(0x84001, 0x84, 0);
        push_write(sn_dirty, 1, 0x5A005A0011223344ULL, 0xFF, 0x5A005A0055667788ULL, 0xFF,
                   "P7_LOAD_DIRTY_LINE", DirectedCheck::EXPECT_NO_DRAM_AR);
        push_snoop(sn_dirty, "P7_SNOOP_DIRTY_HIT", DirectedCheck::EXPECT_SNOOP_DIRTY, dv::axi4::AXI_SLOW_WR);
        push_read(sn_dirty, 1, "P7_RD_AFTER_DIRTY_SNOOP_COH", DirectedCheck::EXPECT_MISS, dv::axi4::AXI_SLOW_WR);

        // 7c. Snoop MISS -> no-op, no WB
        uint32_t sn_miss = make_l2_addr(0x84099, 0x88, 0);
        push_snoop(sn_miss, "P7_SNOOP_MISS", DirectedCheck::EXPECT_SNOOP_CLEAN);

        // 7d. S_IDLE Priority Arbitration: snoop > AR > AW
        push_idle(30, "P7_DRAIN_FOR_ARB");
        {
            L2StimItem arb1;
            arb1.kind      = StimKind::ARB_TEST;
            arb1.desc      = "P7_ARB_SNOOP_GT_AR_AW";
            arb1.addr      = make_l2_addr(0x84010, 0x8C, 0);
            arb1.arb_snoop = true;
            arb1.arb_ar    = true;
            arb1.arb_aw    = true;
            stim_queue.push(arb1);
        }
        {
            L2StimItem arb2;
            arb2.kind      = StimKind::ARB_TEST;
            arb2.desc      = "P7_ARB_AR_GT_AW";
            arb2.addr      = make_l2_addr(0x84011, 0x8E, 0);
            arb2.arb_snoop = false;
            arb2.arb_ar    = true;
            arb2.arb_aw    = true;
            stim_queue.push(arb2);
        }

        // ====================================================================
        // PHASE 8: DRAM Refill Bus Faults (DOC_ERROR: SLVERR & DECERR)
        // ====================================================================
        push_idle(25, "P8_DRAIN_IDLE");
        // Test faults on beats 0, 1, 2, 3 for reads (SLVERR=2 and DECERR=3)
        for (uint8_t b = 0; b < 4; ++b) {
            uint32_t fa = make_l2_addr(0x85000 + b, static_cast<uint8_t>(0x90 + b * 2), 0);
            uint8_t err_code = (b % 2 == 0) ? 2 : 3;
            push_read(fa, 1, "P8_RD_FAULT_BEAT" + std::to_string(b),
                      DirectedCheck::EXPECT_FAULT_RRESP, dv::axi4::AXI_FAST, false,
                      DramFaultSpec{true, fa, err_code, b}, dv::NegPolicy::DOC_ERROR);
            // Retry same address: MUST MISS (fault suppressed allocation) and return OKAY data
            push_read(fa, 1, "P8_RD_FAULT_RECOVERY" + std::to_string(b),
                      DirectedCheck::EXPECT_MISS);
        }

        // Partial write-miss refill fault (SLVERR & DECERR) -> bresp propagates, no allocation, no mem mutation
        uint32_t fw1 = make_l2_addr(0x85010, 0xA0, 0);
        push_write(fw1, 0, 0xBAD0BAD0BAD0BAD0ULL, 0x0F, 0, 0,
                   "P8_PARTIAL_WR_FAULT_SLVERR", DirectedCheck::EXPECT_FAULT_BRESP,
                   dv::axi4::AXI_FAST, false,
                   DramFaultSpec{true, fw1, 2, 2}, dv::NegPolicy::DOC_ERROR);
        push_read(fw1, 1, "P8_VERIFY_WR_FAULT_NO_MUTATION", DirectedCheck::EXPECT_MISS);

        uint32_t fw2 = make_l2_addr(0x85011, 0xA4, 1);
        push_write(fw2, 1, 0xDEADDEADDEADDEADULL, 0x55, 0xBEEFBEEFBEEFBEEFULL, 0x0F,
                   "P8_PARTIAL_WR_FAULT_DECERR", DirectedCheck::EXPECT_FAULT_BRESP,
                   dv::axi4::AXI_RAND_BP, true,
                   DramFaultSpec{true, fw2, 3, 3}, dv::NegPolicy::DOC_ERROR);
        push_read(fw2 & ~8U, 1, "P8_VERIFY_WR_DECERR_NO_MUTATION", DirectedCheck::EXPECT_MISS);

        // ====================================================================
        // PHASE 9: Mid-Flight Reset Recovery
        // ====================================================================
        push_idle(30, "P9_DRAIN_BEFORE_RESET");
        push_reset("P9_MID_SIM_RESET");
        // After reset, previously cached line a1 must MISS
        push_read(a1, 1, "P9_POST_RESET_COLD_MISS", DirectedCheck::EXPECT_MISS);

        // ====================================================================
        // PHASE 10: Seeded Constrained-Random Stress Bank
        // ====================================================================
        uint64_t rand_len = rng.pick_test_length(140, 260, len_override);

        enum class RandCat : uint8_t {
            HOT_SET_RD,
            HOT_SET_WR_PARTIAL,
            HOT_SET_WR_FULL,
            STREAM_RD,
            PAGE_BOUNDARY_RD,
            SNOOP_OP,
            DRAM_FAULT_RD,
            DRAM_FAULT_WR,
            ZERO_STRB_GIGO,
            IDLE_BUBBLE
        };

        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::HOT_SET_RD,         28)
              .add(RandCat::HOT_SET_WR_PARTIAL, 22)
              .add(RandCat::HOT_SET_WR_FULL,    14)
              .add(RandCat::STREAM_RD,          12)
              .add(RandCat::PAGE_BOUNDARY_RD,    4)
              .add(RandCat::SNOOP_OP,            7)
              .add(RandCat::DRAM_FAULT_RD,       3)
              .add(RandCat::DRAM_FAULT_WR,       2)
              .add(RandCat::ZERO_STRB_GIGO,      3)
              .add(RandCat::IDLE_BUBBLE,         5);

        // Focused hot sets (6 tags x 4 sets) guarantee dense 4-way evictions & VB conflicts
        const std::array<uint8_t, 4>  hot_sets = {0x10, 0x11, 0x7F, 0xFE};
        const std::array<uint32_t, 6> hot_tags = {0x90000, 0x90001, 0x90002, 0x90003, 0x90004, 0x90005};
        uint32_t stream_addr = make_l2_addr(0x91000, 0xF8, 0);

        auto pick_mode = [&]() -> dv::axi4::AxiMode {
            int r = rng.range_int(0, 99);
            if (r < 40) return dv::axi4::AXI_FAST;
            if (r < 70) return dv::axi4::AXI_SLOW_WR;
            return dv::axi4::AXI_RAND_BP;
        };

        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat cat = picker.pick(rng);
            dv::axi4::AxiMode mode = pick_mode();
            bool cbp = rng.chance(35);

            uint32_t h_tag  = rng.pick_one(hot_tags);
            uint8_t  h_set  = rng.pick_one(hot_sets);
            uint8_t  h_bank = static_cast<uint8_t>(rng.range_u32(0, 1));
            uint32_t h_addr = make_l2_addr(h_tag, h_set, h_bank);

            switch (cat) {
                case RandCat::HOT_SET_RD: {
                    uint8_t len = static_cast<uint8_t>(rng.range_u32(0, 1));
                    push_read(h_addr, len, "R_HOT_RD", DirectedCheck::NONE, mode, cbp);
                    break;
                }
                case RandCat::HOT_SET_WR_PARTIAL: {
                    uint8_t len = static_cast<uint8_t>(rng.range_u32(0, 1));
                    uint8_t s0  = static_cast<uint8_t>(rng.range_u32(1, 0xFE));
                    uint8_t s1  = (len == 1) ? static_cast<uint8_t>(rng.range_u32(1, 0xFE)) : 0;
                    push_write(h_addr, len, rng.u64(), s0, rng.u64(), s1,
                               "R_HOT_WR_PART", DirectedCheck::NONE, mode, cbp);
                    break;
                }
                case RandCat::HOT_SET_WR_FULL: {
                    push_write(h_addr, 1, rng.u64(), 0xFF, rng.u64(), 0xFF,
                               "R_HOT_WR_FULL", DirectedCheck::NONE, mode, cbp);
                    break;
                }
                case RandCat::STREAM_RD: {
                    uint8_t len = static_cast<uint8_t>(rng.range_u32(0, 1));
                    push_read(stream_addr, len, "R_STREAM_RD", DirectedCheck::NONE, mode, cbp);
                    stream_addr += 16U;
                    break;
                }
                case RandCat::PAGE_BOUNDARY_RD: {
                    uint32_t pa = make_l2_addr(0x92000 + rng.range_u32(0, 3),
                                               rng.chance(50) ? 0xFF : 0x00, h_bank);
                    push_read(pa, 1, "R_PAGE_BND_RD", DirectedCheck::NONE, mode, cbp);
                    break;
                }
                case RandCat::SNOOP_OP: {
                    push_snoop(h_addr & L2_LINE_MASK, "R_SNOOP", DirectedCheck::NONE, mode);
                    break;
                }
                case RandCat::DRAM_FAULT_RD: {
                    // Use cold/unique address to guarantee DRAM refill triggers fault
                    uint32_t fa = make_l2_addr(0x95000 + static_cast<uint32_t>(i),
                                               static_cast<uint8_t>(rng.range_u32(0, 255)), h_bank);
                    uint8_t ec = rng.chance(50) ? 2 : 3;
                    uint8_t fb = static_cast<uint8_t>(rng.range_u32(0, 3));
                    push_read(fa, static_cast<uint8_t>(rng.range_u32(0, 1)), "R_FAULT_RD",
                              DirectedCheck::NONE, mode, cbp,
                              DramFaultSpec{true, fa, ec, fb}, dv::NegPolicy::DOC_ERROR);
                    break;
                }
                case RandCat::DRAM_FAULT_WR: {
                    uint32_t fa = make_l2_addr(0x96000 + static_cast<uint32_t>(i),
                                               static_cast<uint8_t>(rng.range_u32(0, 255)), h_bank);
                    uint8_t ec = rng.chance(50) ? 2 : 3;
                    uint8_t fb = static_cast<uint8_t>(rng.range_u32(0, 3));
                    push_write(fa, 0, rng.u64(), 0x0F, 0, 0, "R_FAULT_WR",
                               DirectedCheck::NONE, mode, cbp,
                               DramFaultSpec{true, fa, ec, fb}, dv::NegPolicy::DOC_ERROR);
                    break;
                }
                case RandCat::ZERO_STRB_GIGO: {
                    push_write(h_addr | rng.range_u32(0, 7), 0, rng.u64(), 0x00, 0, 0,
                               "R_ZERO_STRB_GIGO", DirectedCheck::NONE, mode, cbp,
                               {}, dv::NegPolicy::PURE_GIGO);
                    break;
                }
                case RandCat::IDLE_BUBBLE: {
                    push_idle(rng.range_u32(4, 24), "R_IDLE_BUBBLE", DirectedCheck::NONE, 0, mode);
                    break;
                }
            }
        }

        // Final sweep: read back all hot-set lines to verify zero silent data loss
        push_idle(30, "FINAL_DRAIN");
        for (uint8_t s : hot_sets) {
            for (uint32_t t : hot_tags) {
                push_read(make_l2_addr(t, s, 0), 1, "FINAL_VERIFY_HOT");
            }
        }
    }

    bool has_next() const { return !stim_queue.empty(); }
    L2StimItem next() {
        auto it = stim_queue.front();
        stim_queue.pop();
        return it;
    }
};

// ----------------------------------------------------------------------------
// 4. CHECKER / SCOREBOARD (Architectural Memory + Protocol + Directed Checks)
// ----------------------------------------------------------------------------
class L2_Cache_Checker {
public:
    dv::axi4::Axi4SparseMemory gold_mem;
    dv::CoverageCollector      cov;

    std::map<uint64_t, L2_Cache_InTx> pending_in;

    // Directed metadata attached to the currently active core stimulus (optional)
    L2StimItem active_meta{};
    bool       has_active_meta = false;

    // Idle window monitoring for OBL prefetch directed checks
    bool     idle_window_active     = false;
    bool     idle_saw_pf_alloc      = false;
    bool     idle_saw_forbidden_ar  = false;
    uint32_t idle_check_addr        = 0;
    DirectedCheck idle_dir_check    = DirectedCheck::NONE;

    // Snoop writeback tracking
    int      vb_writebacks_total    = 0;
    int      vb_writebacks_in_tx    = 0;
    int      prefetch_alloc_total   = 0;
    int      protocol_errors        = 0;

    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;

    L2_Cache_Checker() : gold_mem(dv::axi4::Axi4SparseMemory::hash_default_byte) {
        // Pre-register black-box functional coverage bins
        cov.define("read/1beat_bank0", 2);
        cov.define("read/1beat_bank1", 2);
        cov.define("read/2beat_norm", 2);
        cov.define("read/2beat_wrap", 2);
        cov.define("read/hit", 5);
        cov.define("read/miss", 5);
        cov.define("write/1beat_partial", 2);
        cov.define("write/2beat_partial", 2);
        cov.define("write/full_line_miss_opt", 2);
        cov.define("write/hit", 5);
        cov.define("write/miss", 5);
        cov.define("write/zero_strobe_gigo", 2);
        cov.define("vb/dirty_writeback", 4);
        cov.define("obl/prefetch_alloc", 2);
        cov.define("obl/page_boundary_clamp", 1);
        cov.define("snoop/clean_or_miss", 2);
        cov.define("snoop/dirty_flush", 1);
        cov.define("arb/snoop_gt_ar_aw", 1);
        cov.define("arb/ar_gt_aw", 1);
        cov.define("fault/read_slverr", 1);
        cov.define("fault/read_decerr", 1);
        cov.define("fault/write_slverr", 1);
        cov.define("fault/write_decerr", 1);
        cov.define("reset/mid_sim_recovery", 1);
    }

    void set_active_meta(const L2StimItem& meta) {
        active_meta     = meta;
        has_active_meta = true;
        vb_writebacks_in_tx = 0;
    }

    void begin_idle_window(DirectedCheck dc, uint32_t check_addr) {
        idle_window_active    = true;
        idle_dir_check        = dc;
        idle_check_addr       = check_addr & L2_LINE_MASK;
        idle_saw_pf_alloc     = false;
        idle_saw_forbidden_ar = false;
    }

    std::string end_idle_window(const std::string& desc) {
        if (!idle_window_active) return "";
        idle_window_active = false;
        if (idle_dir_check == DirectedCheck::EXPECT_PREFETCH_ALLOC) {
            total_checked++;
            if (idle_saw_pf_alloc) {
                pass_count++;
                cov.hit("obl/prefetch_alloc");
                return "PASS (OBL prefetch allocated)";
            }
            fail_count++;
            std::cerr << "[FAIL] " << desc << ": expected OBL prefetch allocation for "
                      << dv::fmt_hex32(idle_check_addr) << " but perf_l2_prefetch_pulse did not fire\n";
            return "FAIL [Expected OBL prefetch alloc]";
        }
        if (idle_dir_check == DirectedCheck::EXPECT_PREFETCH_CLAMP) {
            total_checked++;
            if (!idle_saw_forbidden_ar) {
                pass_count++;
                cov.hit("obl/page_boundary_clamp");
                return "PASS (4KB boundary clamped)";
            }
            fail_count++;
            std::cerr << "[FAIL] " << desc << ": OBL prefetcher crossed 4KB page boundary to "
                      << dv::fmt_hex32(idle_check_addr) << "\n";
            return "FAIL [OBL crossed 4KB boundary]";
        }
        return "";
    }

    void record_protocol_error(uint64_t cycle, const std::string& msg) {
        protocol_errors++;
        fail_count++;
        total_checked++;
        std::cerr << "[PROTOCOL-FAIL] cyc=" << cycle << " : " << msg << "\n";
    }

    void on_reset(const dv::axi4::Axi4SparseMemory& dram_snapshot) {
        pending_in.clear();
        has_active_meta = false;
        // After reset, L2 valid/dirty state is discarded, so architectural truth
        // resets to whatever is currently committed in external DRAM!
        gold_mem.mem = dram_snapshot.mem;
    }

    void on_dram_refill_ar(uint32_t addr) {
        if (idle_window_active && idle_dir_check == DirectedCheck::EXPECT_PREFETCH_CLAMP) {
            if ((addr & L2_LINE_MASK) == idle_check_addr) {
                idle_saw_forbidden_ar = true;
            }
        }
    }

    void on_prefetch_pulse() {
        prefetch_alloc_total++;
        cov.hit("obl/prefetch_alloc");
        if (idle_window_active) {
            idle_saw_pf_alloc = true;
        }
    }

    void on_dram_writeback(uint64_t cycle, uint32_t line_addr, uint64_t lo64, uint64_t hi64) {
        vb_writebacks_total++;
        vb_writebacks_in_tx++;
        cov.hit("vb/dirty_writeback");

        uint32_t base = line_addr & L2_LINE_MASK;
        uint64_t exp_lo = gold_mem.read_u64(base);
        uint64_t exp_hi = gold_mem.read_u64(base + 8U);
        if (lo64 != exp_lo || hi64 != exp_hi) {
            fail_count++;
            total_checked++;
            std::cerr << "[FAIL] cyc=" << cycle << " VB DRAM writeback data mismatch at "
                      << dv::fmt_hex32(base)
                      << " exp_lo=" << dv::fmt_hex64(exp_lo) << " got_lo=" << dv::fmt_hex64(lo64)
                      << " exp_hi=" << dv::fmt_hex64(exp_hi) << " got_hi=" << dv::fmt_hex64(hi64) << "\n";
        }
    }

    void write_input(const L2_Cache_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    std::string write_output(const L2_Cache_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            total_checked++;
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id=" << out_tx.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const L2_Cache_InTx in_tx = it->second;
        pending_in.erase(it);
        total_checked++;

        bool ok = true;
        std::ostringstream err;

        uint32_t line_addr  = in_tx.addr & L2_LINE_MASK;
        uint8_t  start_bank = addr_bank(in_tx.addr);
        uint8_t  exp_beats  = (in_tx.len & 1U) ? 2 : 1;

        if (in_tx.kind == StimKind::READ) {
            // Coverage
            if (exp_beats == 1) cov.hit(start_bank == 0 ? "read/1beat_bank0" : "read/1beat_bank1");
            else                cov.hit(start_bank == 0 ? "read/2beat_norm"  : "read/2beat_wrap");

            // Check perf pulses: mutually exclusive, exactly 1 total per demand read
            if (out_tx.hit_pulses + out_tx.miss_pulses != 1) {
                ok = false;
                err << "perf pulses=" << out_tx.hit_pulses << "h/" << out_tx.miss_pulses << "m (exp 1 total); ";
            }
            if (out_tx.hit_pulses == 1)  cov.hit("read/hit");
            if (out_tx.miss_pulses == 1) cov.hit("read/miss");

            // Check beat count
            if (out_tx.rbeats != exp_beats) {
                ok = false;
                err << "rbeats=" << static_cast<int>(out_tx.rbeats)
                    << " exp=" << static_cast<int>(exp_beats) << "; ";
            }

            // Expected response: OKAY (0) unless DRAM refill faulted
            uint8_t exp_resp = out_tx.dram_rresp;
            if (has_active_meta && active_meta.dir_check == DirectedCheck::EXPECT_FAULT_RRESP) {
                exp_resp = active_meta.expected_resp;
            }
            if (out_tx.resp != exp_resp) {
                ok = false;
                err << "rresp=" << static_cast<int>(out_tx.resp)
                    << " exp=" << static_cast<int>(exp_resp) << "; ";
            }

            if (exp_resp == 2) cov.hit("fault/read_slverr");
            if (exp_resp == 3) cov.hit("fault/read_decerr");

            // Check read data when response is OKAY
            if (exp_resp == 0) {
                for (uint8_t b = 0; b < exp_beats; ++b) {
                    uint8_t  bank = start_bank ^ b;
                    uint64_t exp_d = gold_mem.read_u64(line_addr + static_cast<uint32_t>(bank) * 8U);
                    if (out_tx.rdata[b] != exp_d) {
                        ok = false;
                        err << "beat" << static_cast<int>(b)
                            << " exp=" << dv::fmt_hex64(exp_d)
                            << " got=" << dv::fmt_hex64(out_tx.rdata[b]) << "; ";
                    }
                }
            }

            // Directed hit/miss checks
            if (has_active_meta) {
                if (active_meta.dir_check == DirectedCheck::EXPECT_HIT && out_tx.hit_pulses != 1) {
                    ok = false;
                    err << "expected HIT but got MISS; ";
                } else if (active_meta.dir_check == DirectedCheck::EXPECT_MISS && out_tx.miss_pulses != 1) {
                    ok = false;
                    err << "expected MISS but got HIT; ";
                }
            }

        } else if (in_tx.kind == StimKind::WRITE) {
            bool is_full_line = (in_tx.strb_bank0 == 0xFF && in_tx.strb_bank1 == 0xFF);
            bool is_zero_strb = (in_tx.strb_bank0 == 0x00 && in_tx.strb_bank1 == 0x00);

            if (is_zero_strb)        cov.hit("write/zero_strobe_gigo");
            else if (is_full_line)   cov.hit("write/full_line_miss_opt");
            else if (exp_beats == 1) cov.hit("write/1beat_partial");
            else                     cov.hit("write/2beat_partial");

            if (out_tx.hit_pulses + out_tx.miss_pulses != 1) {
                ok = false;
                err << "perf pulses=" << out_tx.hit_pulses << "h/" << out_tx.miss_pulses << "m (exp 1 total); ";
            }
            if (out_tx.hit_pulses == 1)  cov.hit("write/hit");
            if (out_tx.miss_pulses == 1) cov.hit("write/miss");

            uint8_t exp_resp = out_tx.dram_rresp;
            if (has_active_meta && active_meta.dir_check == DirectedCheck::EXPECT_FAULT_BRESP) {
                exp_resp = active_meta.expected_resp;
            }
            if (out_tx.resp != exp_resp) {
                ok = false;
                err << "bresp=" << static_cast<int>(out_tx.resp)
                    << " exp=" << static_cast<int>(exp_resp) << "; ";
            }

            if (exp_resp == 2) cov.hit("fault/write_slverr");
            if (exp_resp == 3) cov.hit("fault/write_decerr");

            // Directed full-line write-miss optimization check
            if (has_active_meta && active_meta.dir_check == DirectedCheck::EXPECT_NO_DRAM_AR) {
                if (out_tx.dram_ar_count != 0) {
                    ok = false;
                    err << "full-line write miss issued unexpected DRAM AR refill; ";
                }
            }
            if (has_active_meta) {
                if (active_meta.dir_check == DirectedCheck::EXPECT_HIT && out_tx.hit_pulses != 1) {
                    ok = false;
                    err << "expected write HIT but got MISS; ";
                } else if (active_meta.dir_check == DirectedCheck::EXPECT_MISS && out_tx.miss_pulses != 1) {
                    ok = false;
                    err << "expected write MISS but got HIT; ";
                }
            }

            // Commit to golden architectural memory ONLY if write succeeded (OKAY)
            if (exp_resp == 0 && out_tx.resp == 0) {
                gold_mem.write_u64(line_addr,      in_tx.strb_bank0, in_tx.wr_bank0);
                gold_mem.write_u64(line_addr + 8U, in_tx.strb_bank1, in_tx.wr_bank1);
            }

        } else if (in_tx.kind == StimKind::SNOOP) {
            if (has_active_meta && active_meta.dir_check == DirectedCheck::EXPECT_SNOOP_CLEAN) {
                cov.hit("snoop/clean_or_miss");
            } else if (has_active_meta && active_meta.dir_check == DirectedCheck::EXPECT_SNOOP_DIRTY) {
                cov.hit("snoop/dirty_flush");
            }
        }

        if (ok) {
            pass_count++;
            if (has_active_meta && active_meta.neg_policy == dv::NegPolicy::PURE_GIGO) {
                return "GIGO-SAFE -> PASS";
            }
            return "PASS";
        }
        fail_count++;
        std::cerr << "[FAIL] SEQ#" << in_tx.seq_id
                  << " (" << (has_active_meta ? active_meta.desc : "TX") << ") "
                  << "addr=" << dv::fmt_hex32(in_tx.addr) << " : " << err.str() << "\n";
        return "FAIL [" + err.str() + "]";
    }
};

// ----------------------------------------------------------------------------
// 3a. PASSIVE INPUT MONITOR (const VL2_Cache_dv* ONLY — zero Driver coupling)
// ----------------------------------------------------------------------------
class L2_Cache_InMonitor {
public:
    const VL2_Cache_dv* dut;
    uint64_t            next_seq_id = 1;

    // In-progress write burst capture (AW accepted, collecting W beats)
    bool     aw_active   = false;
    uint32_t aw_addr     = 0;
    uint8_t  aw_len      = 0;
    uint8_t  aw_beat     = 0;
    uint64_t aw_start_c  = 0;
    uint64_t wr_bank0    = 0;
    uint64_t wr_bank1    = 0;
    uint8_t  strb_bank0  = 0;
    uint8_t  strb_bank1  = 0;

    // Input channel stability trackers
    dv::axi4::Axi4StabilityMonitor s_stab;

    // Last event for trace logging
    bool     launched_this_cycle = false;
    uint64_t active_seq_id       = 0;
    L2_Cache_InTx last_in_tx{};

    explicit L2_Cache_InMonitor(const VL2_Cache_dv* d) : dut(d) {}

    void on_reset() {
        aw_active = false;
        active_seq_id = 0;
        launched_this_cycle = false;
        s_stab.reset();
    }

    // Observe input pins + handshakes on current cycle before posedge
    void sample(uint64_t cycle, L2_Cache_Checker& chk, bool& out_snoop_accepted) {
        launched_this_cycle = false;
        out_snoop_accepted  = false;

        if (dut->reset) {
            on_reset();
            return;
        }

        // Check S_IDLE arbitration priority directly on pins
        if (dut->snoop_inval_valid && dut->snoop_inval_ready) {
            if (dut->s_axi_arvalid && dut->s_axi_arready) {
                chk.record_protocol_error(cycle, "ARREADY asserted simultaneously with SNOOP accept");
            }
            if (dut->s_axi_awvalid && dut->s_axi_awready) {
                chk.record_protocol_error(cycle, "AWREADY asserted simultaneously with SNOOP accept");
            }
            if (dut->s_axi_arvalid && dut->s_axi_awvalid) {
                chk.cov.hit("arb/snoop_gt_ar_aw");
            }
        } else if (dut->s_axi_arvalid && dut->s_axi_arready) {
            if (dut->s_axi_awvalid && dut->s_axi_awready) {
                chk.record_protocol_error(cycle, "AWREADY asserted simultaneously with AR accept");
            }
            if (dut->s_axi_awvalid) {
                chk.cov.hit("arb/ar_gt_aw");
            }
        }

        // 1. Snoop accept
        if (dut->snoop_inval_valid && dut->snoop_inval_ready) {
            L2_Cache_InTx tx;
            tx.seq_id      = next_seq_id++;
            tx.start_cycle = cycle;
            tx.kind        = StimKind::SNOOP;
            tx.addr        = dut->snoop_inval_addr;
            chk.write_input(tx);
            last_in_tx          = tx;
            active_seq_id       = tx.seq_id;
            launched_this_cycle = true;
            out_snoop_accepted  = true;
            return;
        }

        // 2. AR accept
        if (dut->s_axi_arvalid && dut->s_axi_arready) {
            L2_Cache_InTx tx;
            tx.seq_id      = next_seq_id++;
            tx.start_cycle = cycle;
            tx.kind        = StimKind::READ;
            tx.addr        = dut->s_axi_araddr;
            tx.len         = dut->s_axi_arlen;
            chk.write_input(tx);
            last_in_tx          = tx;
            active_seq_id       = tx.seq_id;
            launched_this_cycle = true;
            return;
        }

        // 3. AW accept -> start capturing W beats
        if (dut->s_axi_awvalid && dut->s_axi_awready) {
            aw_active  = true;
            aw_addr    = dut->s_axi_awaddr;
            aw_len     = dut->s_axi_awlen;
            aw_beat    = 0;
            aw_start_c = cycle;
            wr_bank0   = 0;
            wr_bank1   = 0;
            strb_bank0 = 0;
            strb_bank1 = 0;
        }

        // 4. W beat accept
        if (aw_active && dut->s_axi_wvalid && dut->s_axi_wready) {
            uint8_t bank = addr_bank(aw_addr) ^ (aw_beat & 1U);
            if (bank == 0) {
                wr_bank0   = dut->s_axi_wdata;
                strb_bank0 = dut->s_axi_wstrb;
            } else {
                wr_bank1   = dut->s_axi_wdata;
                strb_bank1 = dut->s_axi_wstrb;
            }
            aw_beat++;
            if (dut->s_axi_wlast) {
                aw_active = false;
                L2_Cache_InTx tx;
                tx.seq_id      = next_seq_id++;
                tx.start_cycle = aw_start_c;
                tx.kind        = StimKind::WRITE;
                tx.addr        = aw_addr;
                tx.len         = aw_len;
                tx.wr_bank0    = wr_bank0;
                tx.wr_bank1    = wr_bank1;
                tx.strb_bank0  = strb_bank0;
                tx.strb_bank1  = strb_bank1;
                chk.write_input(tx);
                last_in_tx          = tx;
                active_seq_id       = tx.seq_id;
                launched_this_cycle = true;
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 3b. PASSIVE OUTPUT MONITOR (const VL2_Cache_dv* ONLY — zero Driver coupling)
// ----------------------------------------------------------------------------
class L2_Cache_OutMonitor {
public:
    const VL2_Cache_dv* dut;

    // Active core transaction tracking (purely from observed pins)
    bool     tx_active      = false;
    uint64_t tx_seq_id      = 0;
    uint64_t tx_start_cycle = 0;
    StimKind tx_kind        = StimKind::READ;

    uint64_t rdata_cap[2]   = {0, 0};
    uint8_t  rbeat_cnt      = 0;
    uint8_t  latched_rresp  = 0;
    int      hit_pulses     = 0;
    int      miss_pulses    = 0;
    int      dram_ar_cnt    = 0;
    uint32_t dram_ar_addr   = 0;
    uint8_t  dram_rresp     = 0;

    // Master AXI4 protocol & payload trackers
    dv::axi4::Axi4StabilityMonitor m_stab;
    bool     m_rd_active    = false;
    uint32_t m_rd_addr      = 0;
    uint8_t  m_rd_rresp     = 0;
    bool     m_wr_active    = false;
    uint32_t m_wr_addr      = 0;
    uint8_t  m_wr_beat      = 0;
    uint32_t m_wr_words[4]  = {0, 0, 0, 0};

    // Slave output stability trackers (R and B)
    bool     prev_sr        = false;
    uint64_t prev_sr_data   = 0;
    uint8_t  prev_sr_resp   = 0;
    uint8_t  prev_sr_last   = 0;
    bool     prev_sb        = false;
    uint8_t  prev_sb_resp   = 0;

    // Cycle summary flags for trace logger
    bool        completed_this_cycle = false;
    std::string last_verdict;
    std::string last_bus_note;
    L2_Cache_OutTx last_out_tx{};

    explicit L2_Cache_OutMonitor(const VL2_Cache_dv* d) : dut(d) {}

    void on_reset() {
        tx_active = false;
        m_rd_active = false;
        m_wr_active = false;
        prev_sr = false;
        prev_sb = false;
        m_stab.reset();
        completed_this_cycle = false;
        last_verdict.clear();
        last_bus_note.clear();
    }

    void notify_launch(const L2_Cache_InTx& in_tx) {
        tx_active      = true;
        tx_seq_id      = in_tx.seq_id;
        tx_start_cycle = in_tx.start_cycle;
        tx_kind        = in_tx.kind;
        rbeat_cnt      = 0;
        rdata_cap[0]   = 0;
        rdata_cap[1]   = 0;
        latched_rresp  = 0;
        hit_pulses     = 0;
        miss_pulses    = 0;
        dram_ar_cnt    = 0;
        dram_ar_addr   = 0;
        dram_rresp     = 0;
    }

    void sample(uint64_t cycle, L2_Cache_Checker& chk) {
        completed_this_cycle = false;
        last_verdict.clear();
        last_bus_note.clear();

        if (dut->reset) {
            on_reset();
            return;
        }

        // 1. Sample performance counters FIRST (may coincide with completion beat)
        if (dut->perf_l2_hit_pulse) {
            if (tx_active) hit_pulses++;
        }
        if (dut->perf_l2_miss_pulse) {
            if (tx_active) miss_pulses++;
        }
        if (dut->perf_l2_prefetch_pulse) {
            chk.on_prefetch_pulse();
            last_bus_note += "PF_ALLOC ";
        }

        // 2. Check Master AXI4 channel stability & protocol invariants
        {
            std::string e_ar = m_stab.check_ar(dut->m_axi_arvalid, dut->m_axi_arready,
                                               dut->m_axi_araddr, dut->m_axi_arlen,
                                               dut->m_axi_arsize, dut->m_axi_arburst);
            if (!e_ar.empty()) chk.record_protocol_error(cycle, "M_AXI " + e_ar);

            std::string e_aw = m_stab.check_aw(dut->m_axi_awvalid, dut->m_axi_awready,
                                               dut->m_axi_awaddr);
            if (!e_aw.empty()) chk.record_protocol_error(cycle, "M_AXI " + e_aw);

            std::string e_w = m_stab.check_w(dut->m_axi_wvalid, dut->m_axi_wready,
                                             dut->m_axi_wdata, dut->m_axi_wstrb,
                                             dut->m_axi_wlast);
            if (!e_w.empty()) chk.record_protocol_error(cycle, "M_AXI " + e_w);
        }

        // 3. Observe M_AXI AR handshake
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            if ((dut->m_axi_araddr & 0xFU) != 0)
                chk.record_protocol_error(cycle, "m_axi_araddr not 16B-aligned: " + dv::fmt_hex32(dut->m_axi_araddr));
            if (dut->m_axi_arlen != 3)
                chk.record_protocol_error(cycle, "m_axi_arlen != 3 (32b DRAM 4-beat)");
            if (dut->m_axi_arsize != 2)
                chk.record_protocol_error(cycle, "m_axi_arsize != 3'b010");
            if (dut->m_axi_arburst != 1)
                chk.record_protocol_error(cycle, "m_axi_arburst != 2'b01 INCR");

            m_rd_active = true;
            m_rd_addr   = dut->m_axi_araddr;
            m_rd_rresp  = 0;
            chk.on_dram_refill_ar(dut->m_axi_araddr);
            if (tx_active) {
                dram_ar_cnt++;
                dram_ar_addr = dut->m_axi_araddr;
            }
            last_bus_note += "M_AR(" + dv::fmt_hex32(dut->m_axi_araddr) + ") ";
        }

        // 4. Observe M_AXI R beats
        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            if (dut->m_axi_rresp != 0 && m_rd_rresp == 0) {
                m_rd_rresp = dut->m_axi_rresp & 0x3U;
            }
            if (dut->m_axi_rlast) {
                m_rd_active = false;
                if (tx_active && m_rd_rresp != 0) {
                    dram_rresp = m_rd_rresp;
                }
                last_bus_note += m_rd_rresp ? "M_RLAST(ERR) " : "M_RLAST ";
            }
        }

        // 5. Observe M_AXI AW / W / B (Victim Buffer writeback)
        if (dut->m_axi_awvalid && dut->m_axi_awready) {
            if ((dut->m_axi_awaddr & 0xFU) != 0)
                chk.record_protocol_error(cycle, "m_axi_awaddr not 16B-aligned: " + dv::fmt_hex32(dut->m_axi_awaddr));
            if (dut->m_axi_awlen != 3)
                chk.record_protocol_error(cycle, "m_axi_awlen != 3");
            if (dut->m_axi_awsize != 2)
                chk.record_protocol_error(cycle, "m_axi_awsize != 3'b010");
            if (dut->m_axi_awburst != 1)
                chk.record_protocol_error(cycle, "m_axi_awburst != 2'b01 INCR");

            m_wr_active = true;
            m_wr_addr   = dut->m_axi_awaddr;
            m_wr_beat   = 0;
            last_bus_note += "M_AW(" + dv::fmt_hex32(dut->m_axi_awaddr) + ") ";
        }

        if (m_wr_active && dut->m_axi_wvalid && dut->m_axi_wready) {
            if ((dut->m_axi_wstrb & 0xFU) != 0xFU) {
                chk.record_protocol_error(cycle, "m_axi_wstrb != 4'hF on dirty victim writeback");
            }
            bool exp_last = (m_wr_beat == 3);
            if ((dut->m_axi_wlast != 0) != exp_last) {
                chk.record_protocol_error(cycle, "m_axi_wlast mismatch on beat " + std::to_string(m_wr_beat));
            }
            if (m_wr_beat < 4) {
                m_wr_words[m_wr_beat] = dut->m_axi_wdata;
            }
            m_wr_beat++;
            if (dut->m_axi_wlast) {
                m_wr_active = false;
                uint64_t lo64 = static_cast<uint64_t>(m_wr_words[0]) |
                                (static_cast<uint64_t>(m_wr_words[1]) << 32);
                uint64_t hi64 = static_cast<uint64_t>(m_wr_words[2]) |
                                (static_cast<uint64_t>(m_wr_words[3]) << 32);
                chk.on_dram_writeback(cycle, m_wr_addr, lo64, hi64);
                last_bus_note += "M_WLAST ";
            }
        }

        if (dut->m_axi_bvalid && dut->m_axi_bready) {
            last_bus_note += "M_B ";
        }

        // 6. Check S_AXI R & B output stability while stalled
        if (dut->s_axi_rvalid) {
            if (prev_sr && (dut->s_axi_rdata != prev_sr_data ||
                            dut->s_axi_rresp != prev_sr_resp ||
                            dut->s_axi_rlast != prev_sr_last)) {
                chk.record_protocol_error(cycle, "S_AXI R payload changed while RVALID waited for RREADY");
            }
            prev_sr      = !dut->s_axi_rready;
            prev_sr_data = dut->s_axi_rdata;
            prev_sr_resp = dut->s_axi_rresp;
            prev_sr_last = dut->s_axi_rlast;
        } else {
            if (prev_sr) chk.record_protocol_error(cycle, "S_AXI RVALID deasserted before RREADY");
            prev_sr = false;
        }

        if (dut->s_axi_bvalid) {
            if (prev_sb && dut->s_axi_bresp != prev_sb_resp) {
                chk.record_protocol_error(cycle, "S_AXI BRESP changed while BVALID waited for BREADY");
            }
            prev_sb      = !dut->s_axi_bready;
            prev_sb_resp = dut->s_axi_bresp;
        } else {
            if (prev_sb) chk.record_protocol_error(cycle, "S_AXI BVALID deasserted before BREADY");
            prev_sb = false;
        }

        // 7. Detect core-side transaction completion
        if (tx_active && tx_kind == StimKind::READ) {
            if (dut->s_axi_rvalid && dut->s_axi_rready) {
                if (rbeat_cnt < 2) {
                    rdata_cap[rbeat_cnt] = dut->s_axi_rdata;
                }
                if (dut->s_axi_rresp != 0 && latched_rresp == 0) {
                    latched_rresp = dut->s_axi_rresp & 0x3U;
                }
                rbeat_cnt++;
                if (dut->s_axi_rlast) {
                    L2_Cache_OutTx out;
                    out.seq_id         = tx_seq_id;
                    out.complete_cycle = cycle;
                    out.latency_cycles = cycle - tx_start_cycle + 1;
                    out.kind           = StimKind::READ;
                    out.rdata[0]       = rdata_cap[0];
                    out.rdata[1]       = rdata_cap[1];
                    out.rbeats         = rbeat_cnt;
                    out.resp           = latched_rresp;
                    out.hit_pulses     = hit_pulses;
                    out.miss_pulses    = miss_pulses;
                    out.dram_ar_count  = dram_ar_cnt;
                    out.dram_ar_addr   = dram_ar_addr;
                    out.dram_rresp     = dram_rresp;

                    last_verdict         = chk.write_output(out);
                    last_out_tx          = out;
                    completed_this_cycle = true;
                    tx_active            = false;
                }
            }
        } else if (tx_active && tx_kind == StimKind::WRITE) {
            if (dut->s_axi_bvalid && dut->s_axi_bready) {
                L2_Cache_OutTx out;
                out.seq_id         = tx_seq_id;
                out.complete_cycle = cycle;
                out.latency_cycles = cycle - tx_start_cycle + 1;
                out.kind           = StimKind::WRITE;
                out.resp           = dut->s_axi_bresp & 0x3U;
                out.hit_pulses     = hit_pulses;
                out.miss_pulses    = miss_pulses;
                out.dram_ar_count  = dram_ar_cnt;
                out.dram_ar_addr   = dram_ar_addr;
                out.dram_rresp     = dram_rresp;

                last_verdict         = chk.write_output(out);
                last_out_tx          = out;
                completed_this_cycle = true;
                tx_active            = false;
            }
        } else if (tx_active && tx_kind == StimKind::SNOOP) {
            if (cycle > tx_start_cycle && dut->snoop_inval_ready) {
                L2_Cache_OutTx out;
                out.seq_id         = tx_seq_id;
                out.complete_cycle = cycle;
                out.latency_cycles = cycle - tx_start_cycle;
                out.kind           = StimKind::SNOOP;
                out.resp           = 0;

                last_verdict         = chk.write_output(out);
                last_out_tx          = out;
                completed_this_cycle = true;
                tx_active            = false;
            }
        }
    }
};

// ----------------------------------------------------------------------------
// Trace Column Formatter (Strict Column Width Alignment)
// ----------------------------------------------------------------------------
static std::string fmt_trace_cols(uint64_t seq_id, bool is_reset,
                                  const std::string& op_str,
                                  const std::string& addr_str,
                                  const std::string& data_str) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(seq_id, is_reset) << "|"
        << " " << std::left << std::setw(6) << op_str << " |"
        << " " << std::setw(10) << addr_str << " |"
        << " " << std::setw(18) << data_str << " |";
    return oss.str();
}

// ----------------------------------------------------------------------------
// 2. DRIVER + MAIN SIMULATION LOOP
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L2_Cache.trace");
    dv::SimContext<VL2_Cache_dv> sim(opt.vcd_trace, "L2_Cache_waveform.vcd");

    L2_Cache_Generator  gen;
    gen.generate(opt.seed, opt.len);

    L2DramSlave32       dram(opt.seed);
    L2_Cache_InMonitor  in_mon(sim.dut.get());
    L2_Cache_OutMonitor out_mon(sim.dut.get());
    L2_Cache_Checker    chk;
    dv::CycleTraceLogger log;
    dv::DvRng           drv_rng(opt.seed ^ 0x9E3779B9U);

    const std::string hdr =
        "   Cycle    |  SeqID   |   Op   |    Addr    |     Data (64b)     | Event & Verdict";
    const std::string sep =
        "------------+----------+--------+------------+--------------------+----------------------------------";
    if (!log.open(opt.trace_file_path, "L2_Cache", opt.seed, hdr, sep, 108, 10)) return 1;

    VL2_Cache_dv* dut = sim.dut.get();

    auto clear_core_inputs = [&]() {
        dut->s_axi_araddr      = 0;
        dut->s_axi_arlen       = 0;
        dut->s_axi_arvalid     = 0;
        dut->s_axi_rready      = 0;
        dut->s_axi_awaddr      = 0;
        dut->s_axi_awlen       = 0;
        dut->s_axi_awvalid     = 0;
        dut->s_axi_wdata       = 0;
        dut->s_axi_wstrb       = 0;
        dut->s_axi_wlast       = 0;
        dut->s_axi_wvalid      = 0;
        dut->s_axi_bready      = 0;
        dut->snoop_inval_valid = 0;
        dut->snoop_inval_addr  = 0;
    };

    // Helper: run one complete clock cycle with passive monitors + DRAM responder
    auto step_cycle = [&](dv::axi4::AxiMode mode, bool is_reset_cyc, const std::string& note = "") {
        if (is_reset_cyc) {
            dram.drive_reset_outputs(dut);
        } else {
            dram.drive_outputs(dut, mode);
        }
        sim.eval();

        bool snoop_acc = false;
        in_mon.sample(sim.cycle, chk, snoop_acc);
        if (in_mon.launched_this_cycle) {
            out_mon.notify_launch(in_mon.last_in_tx);
        }
        out_mon.sample(sim.cycle, chk);

        // Log cycle to cycle-collapsed trace
        if (is_reset_cyc) {
            std::string cols = fmt_trace_cols(0, true, "RST", "-", "-");
            log.log_row(sim.cycle, true, "RESET", cols, "DUT Reset asserted");
        } else {
            bool has_event = in_mon.launched_this_cycle ||
                             out_mon.completed_this_cycle ||
                             !out_mon.last_bus_note.empty() ||
                             !note.empty();
            uint64_t sid = out_mon.completed_this_cycle ? out_mon.last_out_tx.seq_id
                         : (out_mon.tx_active ? out_mon.tx_seq_id : 0);
            if (has_event) {
                std::string op_s = "-";
                std::string ad_s = "-";
                std::string dt_s = "-";
                std::ostringstream ev;

                if (in_mon.launched_this_cycle) {
                    const auto& t = in_mon.last_in_tx;
                    op_s = (t.kind == StimKind::READ)  ? "READ"  :
                           (t.kind == StimKind::WRITE) ? "WRITE" : "SNOOP";
                    ad_s = dv::fmt_hex32(t.addr);
                    if (t.kind == StimKind::WRITE) {
                        dt_s = dv::fmt_hex64(addr_bank(t.addr) == 0 ? t.wr_bank0 : t.wr_bank1);
                    }
                    ev << "LAUNCH ";
                }
                if (out_mon.completed_this_cycle) {
                    const auto& o = out_mon.last_out_tx;
                    op_s = (o.kind == StimKind::READ)  ? "READ"  :
                           (o.kind == StimKind::WRITE) ? "WRITE" : "SNOOP";
                    if (o.kind == StimKind::READ) dt_s = dv::fmt_hex64(o.rdata[0]);
                    ev << "COMPLETE (" << o.latency_cycles << "c) -> "
                       << dv::CycleTraceLogger::strip_pass_details(out_mon.last_verdict) << " ";
                }
                if (!out_mon.last_bus_note.empty()) ev << out_mon.last_bus_note;
                if (!note.empty()) ev << note;

                std::string cols = fmt_trace_cols(sid, false, op_s, ad_s, dt_s);
                log.log_row(sim.cycle, false, "", cols, ev.str());
            } else {
                std::string key  = (sid == 0) ? "IDLE" : ("STALL_" + std::to_string(sid));
                std::string cols = fmt_trace_cols(sid, false, "-", "-", "-");
                log.log_row(sim.cycle, true, key, cols, (sid == 0) ? "IDLE" : "BUSY");
            }
        }

        if (!is_reset_cyc) {
            dram.step_before_posedge(dut, mode);
        }
        sim.tick();
    };

    // Initial synchronous reset (4 cycles)
    clear_core_inputs();
    dut->reset = 1;
    for (int i = 0; i < 4; ++i) {
        step_cycle(dv::axi4::AXI_FAST, true);
    }
    dut->reset = 0;
    chk.on_reset(dram.mem);

    // Watchdog limit per transaction
    constexpr uint64_t TX_TIMEOUT_CYCLES = 2000;

    // Main stimulus driver loop
    while (gen.has_next()) {
        L2StimItem item = gen.next();

        if (item.dram_fault.active) {
            dram.arm_fault(item.dram_fault);
        }

        if (item.kind == StimKind::RESET) {
            // Drain any in-flight DRAM writeback before asserting reset so DRAM snapshot is clean
            uint64_t w = 0;
            while (dram.busy() && w++ < 200) {
                clear_core_inputs();
                step_cycle(dv::axi4::AXI_FAST, false);
            }
            clear_core_inputs();
            dut->reset = 1;
            for (int i = 0; i < 4; ++i) {
                step_cycle(dv::axi4::AXI_FAST, true);
            }
            dut->reset = 0;
            chk.on_reset(dram.mem);
            chk.cov.hit("reset/mid_sim_recovery");
            continue;
        }

        if (item.kind == StimKind::IDLE) {
            clear_core_inputs();
            chk.begin_idle_window(item.dir_check, item.check_addr);
            for (uint32_t c = 0; c < item.idle_cycles; ++c) {
                step_cycle(item.axi_mode, false);
            }
            std::string res = chk.end_idle_window(item.desc);
            if (!res.empty()) {
                std::string cols = fmt_trace_cols(0, false, "IDLE", dv::fmt_hex32(item.check_addr), "-");
                log.log_row(sim.cycle, false, "", cols, item.desc + " -> " + res);
            }
            continue;
        }

        chk.set_active_meta(item);
        uint64_t start_c = sim.cycle;

        if (item.kind == StimKind::READ) {
            // Drive AR channel until handshake
            clear_core_inputs();
            dut->s_axi_araddr  = item.addr;
            dut->s_axi_arlen   = item.len;
            dut->s_axi_arvalid = 1;
            bool ar_done = false;
            while (!ar_done) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for s_axi_arready on " + item.desc);
                    break;
                }
                step_cycle(item.axi_mode, false);
                if (in_mon.launched_this_cycle) ar_done = true;
            }
            dut->s_axi_arvalid = 0;
            dut->s_axi_araddr  = 0;
            dut->s_axi_arlen   = 0;

            // Receive R beats until completion
            while (out_mon.tx_active) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for s_axi_rlast on " + item.desc);
                    break;
                }
                dut->s_axi_rready = (!item.core_bp || drv_rng.chance(60)) ? 1 : 0;
                step_cycle(item.axi_mode, false);
            }
            dut->s_axi_rready = 0;

        } else if (item.kind == StimKind::WRITE) {
            // Drive AW channel until handshake
            clear_core_inputs();
            dut->s_axi_awaddr  = item.addr;
            dut->s_axi_awlen   = item.len;
            dut->s_axi_awvalid = 1;
            bool aw_done = false;
            while (!aw_done) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for s_axi_awready on " + item.desc);
                    break;
                }
                step_cycle(item.axi_mode, false);
                if (in_mon.aw_active) aw_done = true;
            }
            dut->s_axi_awvalid = 0;
            dut->s_axi_awaddr  = 0;
            dut->s_axi_awlen   = 0;

            // Drive 1 or 2 W beats
            uint8_t total_beats = (item.len & 1U) ? 2 : 1;
            uint8_t b = 0;
            while (b < total_beats) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for s_axi_wready on " + item.desc);
                    break;
                }
                bool send_now = (!item.core_bp || drv_rng.chance(65));
                if (send_now) {
                    dut->s_axi_wvalid = 1;
                    dut->s_axi_wdata  = item.wdata[b];
                    dut->s_axi_wstrb  = item.wstrb[b];
                    dut->s_axi_wlast  = (b + 1 == total_beats) ? 1 : 0;
                } else {
                    dut->s_axi_wvalid = 0;
                }
                uint8_t prev_beat = in_mon.aw_beat;
                step_cycle(item.axi_mode, false);
                if (send_now && (in_mon.aw_beat > prev_beat || in_mon.launched_this_cycle)) {
                    b++;
                }
            }
            dut->s_axi_wvalid = 0;
            dut->s_axi_wdata  = 0;
            dut->s_axi_wstrb  = 0;
            dut->s_axi_wlast  = 0;

            // Wait for B response
            while (out_mon.tx_active) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for s_axi_bvalid on " + item.desc);
                    break;
                }
                dut->s_axi_bready = (!item.core_bp || drv_rng.chance(60)) ? 1 : 0;
                step_cycle(item.axi_mode, false);
            }
            dut->s_axi_bready = 0;

        } else if (item.kind == StimKind::SNOOP) {
            clear_core_inputs();
            dut->snoop_inval_valid = 1;
            dut->snoop_inval_addr  = item.addr;
            bool sn_done = false;
            while (!sn_done) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for snoop_inval_ready on " + item.desc);
                    break;
                }
                step_cycle(item.axi_mode, false);
                if (in_mon.launched_this_cycle) sn_done = true;
            }
            dut->snoop_inval_valid = 0;
            dut->snoop_inval_addr  = 0;

            while (out_mon.tx_active) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT waiting for snoop completion on " + item.desc);
                    break;
                }
                step_cycle(item.axi_mode, false);
            }

            // Check directed snoop writeback expectation after draining VB if dirty
            if (item.dir_check == DirectedCheck::EXPECT_SNOOP_CLEAN) {
                if (chk.vb_writebacks_in_tx != 0) {
                    chk.record_protocol_error(sim.cycle, item.desc + ": clean/miss snoop triggered unexpected VB writeback");
                }
            }

        } else if (item.kind == StimKind::ARB_TEST) {
            // Assert multiple valid channels simultaneously in S_IDLE and verify strict priority
            clear_core_inputs();
            dut->snoop_inval_valid = item.arb_snoop ? 1 : 0;
            dut->snoop_inval_addr  = item.addr;
            dut->s_axi_arvalid     = item.arb_ar ? 1 : 0;
            dut->s_axi_araddr      = item.addr;
            dut->s_axi_arlen       = 0;
            dut->s_axi_awvalid     = item.arb_aw ? 1 : 0;
            dut->s_axi_awaddr      = item.addr;
            dut->s_axi_awlen       = 0;

            bool accepted = false;
            StimKind winner = StimKind::IDLE;
            while (!accepted) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT in ARB_TEST " + item.desc);
                    break;
                }
                step_cycle(item.axi_mode, false);
                if (in_mon.launched_this_cycle) {
                    accepted = true;
                    winner   = in_mon.last_in_tx.kind;
                }
            }
            clear_core_inputs();

            // Verify expected winner
            StimKind exp_winner = item.arb_snoop ? StimKind::SNOOP : StimKind::READ;
            if (winner != exp_winner) {
                chk.record_protocol_error(sim.cycle, item.desc + ": wrong arbitration winner");
            }

            // Complete the winning transaction cleanly
            while (out_mon.tx_active) {
                if (sim.cycle - start_c > TX_TIMEOUT_CYCLES) {
                    chk.record_protocol_error(sim.cycle, "TIMEOUT finishing ARB_TEST winner");
                    break;
                }
                dut->s_axi_rready = 1;
                dut->s_axi_bready = 1;
                step_cycle(item.axi_mode, false);
            }
            clear_core_inputs();
        }
    }

    // Drain any remaining background Victim Buffer / Prefetch activity
    clear_core_inputs();
    for (int i = 0; i < 40; ++i) {
        step_cycle(dv::axi4::AXI_FAST, false);
    }

    std::ostringstream extra;
    extra << "VB_WB=" << chk.vb_writebacks_total
          << " PF_ALLOC=" << chk.prefetch_alloc_total
          << " PROTO_ERR=" << chk.protocol_errors
          << " COV=" << chk.cov.covered_bins() << "/" << chk.cov.total_bins();

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, extra.str());
    chk.cov.write_json(opt.cov_out_path, "L2_Cache", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "L2_Cache", opt.seed, sim.cycle, chk.total_checked,
        chk.pass_count, chk.fail_count,
        "verif/Memory/L2_Cache/L2_Cache.trace",
        {
            {"VB Dirty Writebacks", std::to_string(chk.vb_writebacks_total)},
            {"OBL Prefetch Allocs", std::to_string(chk.prefetch_alloc_total)},
            {"Protocol Errors",     std::to_string(chk.protocol_errors)},
            {"Functional Coverage", std::to_string(chk.cov.covered_bins()) + "/" + std::to_string(chk.cov.total_bins()) + " bins"}
        });

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
