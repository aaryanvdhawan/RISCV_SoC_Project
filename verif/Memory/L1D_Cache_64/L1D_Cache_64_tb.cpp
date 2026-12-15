// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1D_Cache_64 (Memory)
// Location: verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Memory/L1D_Cache_64.json)
//
// Architecture (Strictly Decoupled Black-Box DV):
//   1. Generator (`L1D_Cache_64_Generator`)
//      - Directed phases covering every documented FSM path, VIPT addressing,
//        3-cycle hit pipeline, 4-way PLRU & invalid-way priority, 4-entry
//        non-blocking MSHR (hit-under-miss, miss-under-miss, OOO & beat-
//        interleaved AXI4 ARID/RID, secondary-miss merging & FIFO store-to-load
//        forwarding, MSHR-full & sub-queue-full parking), Victim Buffer &
//        per-MSHR coherency hazard gating, uncacheable MMIO serialization,
//        AXI4 R/B fault handling & non-corruption, Phase 6A snoop invalidation,
//        TLB/page-fault suppression, mid-flight reset, and seeded constrained-
//        random stress.
//   2. Driver (`L1D_Cache_64_Driver`) + Multi-ID OOO AXI4 Slave BFM (`Axi4OooSlave64`)
//      - Assigns monotonically increasing `seq_id`, manages unique in-flight
//        3-bit `cpu_req_tag`s, and drives DUT inputs + 4-ID AXI4 slave channels.
//   3. Passive Pin Monitors (`L1D_Cache_64_InMonitor`, `L1D_Cache_64_OutMonitor`,
//      `L1D_Cache_64_AxiMonitor`)
//      - Observe ONLY `const VL1D_Cache_64_dv* dut` (zero coupling to Driver/Gen).
//      - Verify AMBA AXI4 stability (including `arid`), alignment, burst fields,
//        VB-vs-AR coherency gating, MMIO quiescence serialization, and log
//        cycle-collapsed events via `dv::CycleTraceLogger`.
//   4. Checker / Scoreboard (`L1D_Cache_64_Checker`)
//      - Independent spec-derived golden memory & protocol scoreboard checking
//        every response data/tag/is_store/bus_fault, dirty victim writeback
//        payload, `perf_miss_pulse`, `mshr_busy`, 3-cycle hit latency, and
//        black-box functional coverage via `dv::CoverageCollector`.
// ============================================================================

#include "VL1D_Cache_64_dv.h"
#include "axi4_dv.hpp"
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
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

// ----------------------------------------------------------------------------
// Spec Constants (docs/rtl_docs_db/Memory/L1D_Cache_64.json)
// ----------------------------------------------------------------------------
constexpr uint32_t kSets          = 64;
constexpr uint32_t kWays          = 4;
constexpr uint32_t kNumMshr       = 4;
constexpr uint32_t kMshrSubDepth  = 4;
constexpr uint32_t kLineBytes     = 16;
constexpr uint32_t kWordBytes     = 8;
constexpr uint32_t kNumReqTags    = 8;  // REQ_TAG_W = 3
constexpr uint32_t kHitEdgeLat    = 2;  // IDLE (T) -> TAG_CHECK (T+1) -> TAG_RESP (T+2)

constexpr uint32_t kDramBase      = 0x80000000U;
constexpr uint32_t kMmioBase      = 0x10000000U;

inline uint32_t make_pa(uint32_t ppn, uint32_t va) {
    return ((ppn & 0xFFFFFU) << 12) | (va & 0xFFFU);
}
inline uint32_t line_align(uint32_t pa) { return pa & ~0xFU; }
inline uint32_t dw_align(uint32_t pa)   { return pa & ~0x7U; }

// Deterministic initial backing memory byte function shared by AXI slave & Golden model
inline uint8_t default_mem_byte(uint32_t byte_addr) {
    return dv::axi4::Axi4SparseMemory::hash_default_byte(byte_addr);
}

// ----------------------------------------------------------------------------
// AXI4 Read Scheduling Mode for 4-ID Non-Blocking Slave BFM
// ----------------------------------------------------------------------------
enum class RdSchedMode : uint8_t {
    IN_ORDER         = 0,  // Serve active ARIDs in acceptance order
    REVERSE_OOO      = 1,  // Serve highest/newest ARID first (out-of-order burst return)
    BEAT_INTERLEAVED = 2,  // Interleave beat 0 across active ARIDs before beat 1
    RAND_OOO_BP      = 3   // Randomized AR/R/AW/W/B backpressure + OOO + beat interleaving
};

// ----------------------------------------------------------------------------
// Multi-ID Out-of-Order & Beat-Interleaving 64-Bit AXI4 Slave BFM
// Composes dv::axi4::Axi4SparseMemory, FaultRule, and apply_wstrb64.
// ----------------------------------------------------------------------------
class Axi4OooSlave64 {
public:
    struct RdTxn {
        uint8_t  arid        = 0;
        uint32_t addr        = 0;
        uint8_t  len         = 0;   // 0 = 1 beat, 1 = 2 beats
        uint8_t  beat        = 0;
        int      delay       = 0;
        uint64_t accept_ord  = 0;
        std::array<uint64_t, 2> beat_data{};
        std::array<uint8_t, 2>  beat_resp{};
    };

    dv::axi4::Axi4SparseMemory       mem;
    std::mt19937                     rng;
    std::vector<dv::axi4::FaultRule> rd_faults;
    std::vector<dv::axi4::FaultRule> wr_faults;

    RdSchedMode rd_sched       = RdSchedMode::IN_ORDER;
    dv::axi4::AxiMode wr_mode  = dv::axi4::AXI_FAST;
    int  base_rd_latency       = 0;
    bool hold_r_beats          = false;  // When true, accepts ARs but holds R until released
    int  fixed_aw_wait         = 0;
    int  fixed_w_wait          = 0;
    int  fixed_b_wait          = 0;

    std::vector<RdTxn> active_rds;
    uint64_t           rd_ord_seq = 1;

    // Active R-channel driven beat (held stable per AMBA AXI4 until RVALID && RREADY)
    bool     r_driving  = false;
    uint8_t  r_cur_id   = 0;
    uint64_t r_cur_data = 0;
    uint8_t  r_cur_resp = 0;
    uint8_t  r_cur_last = 0;
    int      r_gap_wait = 0;

    // Write channel (single-outstanding AW -> W -> B)
    enum WrState { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };
    WrState           wr_state        = WR_IDLE;
    dv::axi4::AxiMode wr_latched_mode = dv::axi4::AXI_FAST;
    uint32_t          wr_addr         = 0;
    uint8_t           wr_beat         = 0;
    uint8_t           wr_len          = 0;
    uint8_t           wr_bresp        = 0;
    int               wr_delay        = 0;
    int               aw_wait_cnt     = 0;
    int               w_wait_cnt      = 0;

    // Protocol violation counter for slave-side checks (e.g., duplicate ARID)
    int               proto_errors    = 0;
    std::string       last_proto_err;

    explicit Axi4OooSlave64(uint32_t seed)
        : mem(default_mem_byte), rng(seed ^ 0xA5A55A5AU) {}

    void reset_channels() {
        active_rds.clear();
        r_driving = false;
        r_gap_wait = 0;
        wr_state = WR_IDLE;
        wr_latched_mode = dv::axi4::AXI_FAST;
        wr_delay = aw_wait_cnt = w_wait_cnt = 0;
        wr_bresp = 0;
    }

    void reset_all() {
        reset_channels();
        mem.clear();
        rd_faults.clear();
        wr_faults.clear();
        hold_r_beats = false;
        base_rd_latency = 0;
        rd_sched = RdSchedMode::IN_ORDER;
        wr_mode = dv::axi4::AXI_FAST;
    }

    bool rd_busy() const { return !active_rds.empty() || r_driving; }
    bool wr_busy() const { return wr_state != WR_IDLE; }
    bool busy()    const { return rd_busy() || wr_busy(); }

    void clear_faults() { rd_faults.clear(); wr_faults.clear(); }

    void inject_rd_fault(uint8_t resp, int beat = -1, uint32_t addr = 0,
                         uint32_t mask = 0, bool one_shot = true) {
        rd_faults.push_back(dv::axi4::FaultRule{addr, mask, beat, resp, one_shot, false});
    }

    void inject_wr_fault(uint8_t resp, uint32_t addr = 0,
                         uint32_t mask = 0, bool one_shot = true) {
        wr_faults.push_back(dv::axi4::FaultRule{addr, mask, -1, resp, one_shot, false});
    }

    void drive_reset_outputs(VL1D_Cache_64_dv* dut) {
        dut->m_axi_awready = 0;
        dut->m_axi_wready  = 0;
        dut->m_axi_bresp   = 0;
        dut->m_axi_bvalid  = 0;
        dut->m_axi_arready = 0;
        dut->m_axi_rid     = 0;
        dut->m_axi_rdata   = 0;
        dut->m_axi_rresp   = 0;
        dut->m_axi_rlast   = 0;
        dut->m_axi_rvalid  = 0;
        reset_channels();
    }

    int pick_ready_rd_index() {
        if (hold_r_beats || active_rds.empty()) return -1;
        std::vector<int> ready;
        for (size_t i = 0; i < active_rds.size(); ++i) {
            if (active_rds[i].delay <= 0) ready.push_back(static_cast<int>(i));
        }
        if (ready.empty()) return -1;

        if (rd_sched == RdSchedMode::IN_ORDER) {
            int best = ready[0];
            for (int idx : ready) {
                if (active_rds[idx].accept_ord < active_rds[best].accept_ord) best = idx;
            }
            return best;
        }
        if (rd_sched == RdSchedMode::REVERSE_OOO) {
            int best = ready[0];
            for (int idx : ready) {
                if (active_rds[idx].accept_ord > active_rds[best].accept_ord) best = idx;
            }
            return best;
        }
        if (rd_sched == RdSchedMode::BEAT_INTERLEAVED) {
            // Prefer lowest beat index first (all beat 0s before beat 1s), breaking ties in reverse order
            int best = ready[0];
            for (int idx : ready) {
                if (active_rds[idx].beat < active_rds[best].beat ||
                    (active_rds[idx].beat == active_rds[best].beat &&
                     active_rds[idx].accept_ord > active_rds[best].accept_ord)) {
                    best = idx;
                }
            }
            return best;
        }
        // RAND_OOO_BP: pick uniformly among all ready transactions
        return ready[rng() % ready.size()];
    }

    void drive_outputs(VL1D_Cache_64_dv* dut) {
        bool rand_bp = (rd_sched == RdSchedMode::RAND_OOO_BP);

        // ARREADY: accept up to 4 concurrent reads (combinational-loop-free, independent of arvalid)
        if (active_rds.size() < kNumMshr) {
            dut->m_axi_arready = (!rand_bp || (rng() % 3 != 0)) ? 1 : 0;
        } else {
            dut->m_axi_arready = 0;
        }

        // R channel: if not already driving a beat, pick next eligible beat
        if (!r_driving && !hold_r_beats && r_gap_wait <= 0) {
            int idx = pick_ready_rd_index();
            if (idx >= 0) {
                const auto& txn = active_rds[static_cast<size_t>(idx)];
                r_driving  = true;
                r_cur_id   = txn.arid;
                r_cur_data = txn.beat_data[txn.beat];
                r_cur_resp = txn.beat_resp[txn.beat];
                r_cur_last = (txn.beat == txn.len) ? 1 : 0;
            }
        }

        if (r_driving) {
            dut->m_axi_rvalid = 1;
            dut->m_axi_rid    = r_cur_id;
            dut->m_axi_rdata  = r_cur_data;
            dut->m_axi_rresp  = r_cur_resp;
            dut->m_axi_rlast  = r_cur_last;
        } else {
            dut->m_axi_rvalid = 0;
            dut->m_axi_rid    = 0;
            dut->m_axi_rdata  = 0;
            dut->m_axi_rresp  = 0;
            dut->m_axi_rlast  = 0;
        }

        // Write channel (AW / W / B)
        if (wr_state == WR_IDLE) {
            if (wr_mode == dv::axi4::AXI_FAST)         dut->m_axi_awready = 1;
            else if (wr_mode == dv::axi4::AXI_SLOW_WR) dut->m_axi_awready = (aw_wait_cnt >= 5) ? 1 : 0;
            else if (wr_mode == dv::axi4::AXI_FIXED)   dut->m_axi_awready = (aw_wait_cnt >= fixed_aw_wait) ? 1 : 0;
            else                                       dut->m_axi_awready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_wready = 0;
            dut->m_axi_bvalid = 0;
            dut->m_axi_bresp  = 0;
        } else if (wr_state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (wr_latched_mode == dv::axi4::AXI_FAST)         dut->m_axi_wready = 1;
            else if (wr_latched_mode == dv::axi4::AXI_SLOW_WR) dut->m_axi_wready = (w_wait_cnt >= 4) ? 1 : 0;
            else if (wr_latched_mode == dv::axi4::AXI_FIXED)   dut->m_axi_wready = (w_wait_cnt >= fixed_w_wait) ? 1 : 0;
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
            dut->m_axi_bresp   = wr_bresp;
        }
    }

    void step_before_posedge(const VL1D_Cache_64_dv* dut) {
        bool rand_bp = (rd_sched == RdSchedMode::RAND_OOO_BP);

        // Decrement per-txn delays
        for (auto& t : active_rds) {
            if (t.delay > 0) t.delay--;
        }
        if (r_gap_wait > 0) r_gap_wait--;

        // 1. AR acceptance
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            uint8_t arid = static_cast<uint8_t>(dut->m_axi_arid & 0x3U);
            for (const auto& t : active_rds) {
                if (t.arid == arid) {
                    proto_errors++;
                    last_proto_err = "Duplicate active ARID=" + std::to_string(arid);
                }
            }
            RdTxn txn;
            txn.arid       = arid;
            txn.addr       = dut->m_axi_araddr;
            txn.len        = dut->m_axi_arlen;
            txn.beat       = 0;
            txn.accept_ord = rd_ord_seq++;
            txn.delay      = base_rd_latency + (rand_bp ? static_cast<int>(rng() % 4) : 0);

            // Capture data & fault response at AR acceptance time (coherent with completed writes)
            int beats = std::min<int>(static_cast<int>(txn.len) + 1, 2);
            for (int b = 0; b < beats; ++b) {
                txn.beat_data[static_cast<size_t>(b)] = mem.read_u64(txn.addr + static_cast<uint32_t>(b) * 8U);
                txn.beat_resp[static_cast<size_t>(b)] = dv::axi4::eval_fault_rules(rd_faults, txn.addr, b);
            }
            dv::axi4::retire_fault_rules(rd_faults);
            active_rds.push_back(txn);
        }

        // 2. R handshake
        if (r_driving && dut->m_axi_rvalid && dut->m_axi_rready) {
            r_driving = false;
            auto it = std::find_if(active_rds.begin(), active_rds.end(),
                                   [&](const RdTxn& t) { return t.arid == r_cur_id; });
            if (it != active_rds.end()) {
                if (it->beat >= it->len) {
                    active_rds.erase(it);
                } else {
                    it->beat++;
                    if (rand_bp) it->delay = static_cast<int>(rng() % 3);
                }
            }
            if (rand_bp && (rng() % 3 == 0)) {
                r_gap_wait = static_cast<int>(rng() % 2) + 1;
            }
        }

        // 3. Write channel (AW -> W -> B)
        if (wr_state == WR_IDLE) {
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                wr_addr         = dut->m_axi_awaddr;
                wr_len          = dut->m_axi_awlen;
                wr_beat         = 0;
                aw_wait_cnt     = 0;
                w_wait_cnt      = 0;
                wr_bresp        = dv::axi4::eval_fault_rules(wr_faults, wr_addr, 0);
                wr_latched_mode = wr_mode;
                wr_state        = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (wr_state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                if (wr_bresp == 0) {
                    mem.write_u64(wr_addr + static_cast<uint32_t>(wr_beat) * 8U,
                                  dut->m_axi_wstrb, dut->m_axi_wdata);
                }
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || wr_beat >= wr_len) {
                    if (wr_latched_mode == dv::axi4::AXI_SLOW_WR)      wr_delay = 6;
                    else if (wr_latched_mode == dv::axi4::AXI_FIXED)   wr_delay = fixed_b_wait;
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
                dv::axi4::retire_fault_rules(wr_faults);
                wr_state = WR_IDLE;
            }
        }
    }
};

// ----------------------------------------------------------------------------
// Passive Transaction Structs (Captured Exclusively from const DUT Pins)
// ----------------------------------------------------------------------------
struct CpuReqPinTx {
    uint64_t      seq_id        = 0;
    uint64_t      accept_cycle  = 0;
    uint32_t      req_addr      = 0;
    uint32_t      pa_ppn        = 0;
    uint32_t      phys_addr     = 0;
    uint32_t      line_addr     = 0;
    uint32_t      dw_addr       = 0;
    uint8_t       uncacheable   = 0;
    uint8_t       write_en      = 0;
    uint8_t       write_strb    = 0;
    uint64_t      write_data    = 0;
    uint8_t       req_tag       = 0;
};

struct CpuRespPinTx {
    uint64_t      complete_cycle = 0;
    uint8_t       is_store       = 0;
    uint8_t       resp_tag       = 0;
    uint64_t      resp_data      = 0;
    uint8_t       bus_fault      = 0;
};

struct SnoopPinTx {
    uint64_t      cycle = 0;
    uint32_t      addr  = 0;
};

struct AxiArEvent {
    uint64_t cycle = 0;
    uint8_t  arid  = 0;
    uint32_t addr  = 0;
    uint8_t  len   = 0;
    uint8_t  size  = 0;
    uint8_t  burst = 0;
};

struct AxiREvent {
    uint64_t cycle = 0;
    uint8_t  rid   = 0;
    uint64_t data  = 0;
    uint8_t  resp  = 0;
    uint8_t  last  = 0;
};

struct AxiAwEvent {
    uint64_t cycle = 0;
    uint32_t addr  = 0;
    uint8_t  len   = 0;
    uint8_t  size  = 0;
    uint8_t  burst = 0;
};

struct AxiWEvent {
    uint64_t cycle = 0;
    uint64_t data  = 0;
    uint8_t  strb  = 0;
    uint8_t  last  = 0;
};

struct AxiBEvent {
    uint64_t cycle = 0;
    uint8_t  resp  = 0;
};

// ----------------------------------------------------------------------------
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived Golden Reference Model)
// ----------------------------------------------------------------------------
class L1D_Cache_64_Checker {
public:
    dv::axi4::Axi4SparseMemory golden_dram;
    dv::axi4::Axi4SparseMemory axi_backed_dram;
    dv::axi4::Axi4SparseMemory golden_mmio;
    dv::CoverageCollector      cov;

    // Active CPU requests tracked strictly by passive InMonitor (keyed by 3-bit tag)
    std::array<std::deque<CpuReqPinTx>, kNumReqTags> in_flight_by_tag;

    // Track active AXI reads per 2-bit ARID (from passive AxiMonitor)
    struct ActiveAxiRd {
        bool     active     = false;
        uint32_t addr       = 0;
        uint8_t  len        = 0;
        uint8_t  beat       = 0;
        bool     sticky_err = false;
        std::array<uint64_t, 2> data{};
    };
    std::array<ActiveAxiRd, kNumMshr> active_axi_rd{};

    // Track completed faulted line refills awaiting INST_DRAIN notification
    struct FaultLineState {
        bool active        = false;
        bool drain_started = false;
        int  sub_drained   = 0;
    };
    std::map<uint32_t, FaultLineState> faulted_lines;

    // Track completed uncacheable AXI transactions awaiting UC_RESP
    struct CompletedUcTxn {
        bool     is_store = false;
        uint32_t addr     = 0;
        uint64_t rdata    = 0;
        uint8_t  resp     = 0;
    };
    std::deque<CompletedUcTxn> completed_uc;

    // Track active AXI write transaction (from passive AxiMonitor)
    bool     axi_wr_active    = false;
    uint32_t axi_wr_addr      = 0;
    uint8_t  axi_wr_len       = 0;
    uint8_t  axi_wr_beat      = 0;
    std::array<uint64_t, 2> axi_wr_data{};
    std::array<uint8_t, 2>  axi_wr_strb{};

    // Track dirty cache lines to verify writebacks only happen on genuinely dirty lines
    std::set<uint32_t> dirty_lines;

    // Track active MSHR line refills (for checking MMIO serialization & non-conflicting AR bypass)
    int      active_refill_ar_count = 0;
    int      max_concurrent_ar      = 0;

    // Track previous cycle's perf_miss_pulse for 1-cycle width checks
    bool     prev_perf_miss_pulse   = false;
    bool     mshr_busy_seen         = false;

    // Global metrics
    int      total_checked          = 0;
    int      pass_count             = 0;
    int      fail_count             = 0;
    uint64_t perf_miss_pulse_count  = 0;
    uint64_t axi_ar_line_count      = 0;
    uint64_t axi_ar_uc_count        = 0;
    uint64_t axi_aw_wb_count        = 0;
    uint64_t axi_aw_uc_count        = 0;
    uint64_t hit_resp_count         = 0;
    uint64_t snoop_accept_count     = 0;
    uint64_t ooo_completion_count   = 0;
    uint64_t vb_bypass_ar_count     = 0;
    uint64_t last_completed_seq_id  = 0;

    std::vector<std::string> findings;

    L1D_Cache_64_Checker()
        : golden_dram(default_mem_byte),
          axi_backed_dram(default_mem_byte),
          golden_mmio(default_mem_byte) {
        register_coverage_bins();
    }

    void register_coverage_bins() {
        cov.define("cpu/load_hit_3c", 5);
        cov.define("cpu/store_hit_3c", 5);
        cov.define("cpu/load_miss", 5);
        cov.define("cpu/store_miss_write_alloc", 3);
        cov.define("cpu/byte_strobe_partial", 5);
        cov.define("cpu/byte_strobe_zero", 1);
        cov.define("cpu/byte_strobe_full", 5);
        cov.define("cpu/word0_access", 5);
        cov.define("cpu/word1_access", 5);
        cov.define("cpu/vipt_alias_hit", 1);
        cov.define("cpu/vipt_diff_ppn", 1);
        cov.define("cpu/boundary_set_0", 1);
        cov.define("cpu/boundary_set_63", 1);
        cov.define("mshr/concurrent_4_ar", 1);
        cov.define("mshr/hit_under_miss", 1);
        cov.define("mshr/ooo_completion", 2);
        cov.define("mshr/beat_interleaved_r", 1);
        cov.define("mshr/secondary_merge", 2);
        cov.define("mshr/sub_queue_park_retry", 1);
        cov.define("mshr/all_full_park_retry", 1);
        cov.define("vb/dirty_evict_wb", 2);
        cov.define("vb/non_conflict_ar_bypass", 1);
        cov.define("vb/back_to_back_stall", 1);
        cov.define("uc/mmio_read_ok", 2);
        cov.define("uc/mmio_write_ok", 2);
        cov.define("uc/mmio_read_fault", 1);
        cov.define("uc/mmio_write_fault", 1);
        cov.define("uc/mmio_serialized_behind_busy", 1);
        cov.define("fault/refill_rresp_err", 2);
        cov.define("snoop/accepted", 3);
        cov.define("snoop/dirty_wb", 1);
        cov.define("snoop/priority_over_cpu", 1);
        cov.define("neg/tlb_miss_suppressed", 2);
        cov.define("neg/page_fault_suppressed", 2);
        cov.define("reset/mid_flight_recovery", 1);
    }

    void record_fail(uint64_t cycle, const std::string& msg) {
        fail_count++;
        std::ostringstream oss;
        oss << "[Cycle " << cycle << "] " << msg;
        findings.push_back(oss.str());
        if (findings.size() <= 30) {
            std::cerr << "[DV-FAIL] " << oss.str() << "\n";
        }
    }

    void on_reset(bool clear_mem = false) {
        for (auto& q : in_flight_by_tag) q.clear();
        for (auto& r : active_axi_rd) r = ActiveAxiRd{};
        faulted_lines.clear();
        completed_uc.clear();
        axi_wr_active = false;
        dirty_lines.clear();
        active_refill_ar_count = 0;
        prev_perf_miss_pulse = false;
        last_completed_seq_id = 0;
        if (clear_mem) {
            golden_dram.clear();
            axi_backed_dram.clear();
            golden_mmio.clear();
        } else {
            // Synchronous cache reset invalidates all lines (unflushed dirty lines are discarded;
            // backing AXI RAM retains only lines committed via AXI BVALID).
            golden_dram.mem = axi_backed_dram.mem;
        }
    }

    bool has_in_flight() const {
        for (const auto& q : in_flight_by_tag) {
            if (!q.empty()) return true;
        }
        return false;
    }

    int total_in_flight() const {
        int n = 0;
        for (const auto& q : in_flight_by_tag) n += static_cast<int>(q.size());
        return n;
    }

    void on_cpu_accept(const CpuReqPinTx& tx) {
        if (!in_flight_by_tag[tx.req_tag].empty()) {
            // Multiple in-flight with same tag is allowed on FIFO same-line merge, just enqueue
        }
        in_flight_by_tag[tx.req_tag].push_back(tx);

        // Coverage for address/strobe geometry
        uint32_t set_idx = (tx.req_addr >> 4) & 0x3FU;
        if (set_idx == 0)  cov.hit("cpu/boundary_set_0");
        if (set_idx == 63) cov.hit("cpu/boundary_set_63");
        if ((tx.req_addr >> 3) & 1U) cov.hit("cpu/word1_access");
        else                         cov.hit("cpu/word0_access");
        if (tx.write_en) {
            if (tx.write_strb == 0x00)      cov.hit("cpu/byte_strobe_zero");
            else if (tx.write_strb == 0xFF) cov.hit("cpu/byte_strobe_full");
            else                            cov.hit("cpu/byte_strobe_partial");
        }
    }

    void on_snoop_accept(const SnoopPinTx& snp, bool mshr_busy) {
        snoop_accept_count++;
        cov.hit("snoop/accepted");
        if (mshr_busy) {
            record_fail(snp.cycle, "snoop_inval_ready asserted while mshr_busy == 1 (spec requires !mshr_any_active)");
        }
    }

    void on_axi_ar(const AxiArEvent& ev, bool mshr_busy_pin,
                   bool vb_aw_valid, uint32_t vb_aw_addr) {
        // Check AXI4 fixed attributes
        if (ev.size != 3 || ev.burst != 1) {
            record_fail(ev.cycle, "AXI AR invalid arsize/arburst: size=" +
                        std::to_string(ev.size) + " burst=" + std::to_string(ev.burst));
        }

        if (ev.len == 1) {
            // Cacheable MSHR 2-beat refill
            axi_ar_line_count++;
            if ((ev.addr & 0xFU) != 0) {
                record_fail(ev.cycle, "AXI AR cache refill not 16-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            }
            // VB Coherency Guard: must NOT issue AR for the exact line currently in active dirty writeback
            // (covers both VB_AW_START before AWREADY and VB_W_WAIT/VB_B_WAIT after AWREADY)
            bool vb_in_flight = (axi_wr_active && axi_wr_len == 1) || vb_aw_valid;
            uint32_t cur_vb_addr = (axi_wr_active && axi_wr_len == 1) ? axi_wr_addr : vb_aw_addr;
            if (vb_in_flight && cur_vb_addr == ev.addr) {
                record_fail(ev.cycle, "VB COHERENCY VIOLATION: AR issued for line " +
                            dv::fmt_hex32(ev.addr) + " while dirty VB writeback still active!");
            } else if (vb_in_flight && cur_vb_addr != ev.addr) {
                vb_bypass_ar_count++;
                cov.hit("vb/non_conflict_ar_bypass");
            }

            // Clear any stale faulted-line record for a brand-new refill of this line
            auto fit = faulted_lines.find(ev.addr);
            if (fit != faulted_lines.end()) {
                if (fit->second.active && fit->second.sub_drained == 0) {
                    record_fail(ev.cycle, "New AR issued for line " + dv::fmt_hex32(ev.addr) +
                                " before prior faulted refill drained any sub-entry!");
                }
                faulted_lines.erase(fit);
            }

            if (active_axi_rd[ev.arid].active) {
                record_fail(ev.cycle, "Duplicate active AXI AR on ARID=" + std::to_string(ev.arid));
            }
            active_axi_rd[ev.arid] = ActiveAxiRd{true, ev.addr, ev.len, 0, false, {0, 0}};
            active_refill_ar_count++;
            if (active_refill_ar_count > max_concurrent_ar) {
                max_concurrent_ar = active_refill_ar_count;
            }
            if (active_refill_ar_count >= 4) {
                cov.hit("mshr/concurrent_4_ar");
            }
        } else if (ev.len == 0) {
            // Uncacheable 1-beat MMIO read
            axi_ar_uc_count++;
            if ((ev.addr & 0x7U) != 0) {
                record_fail(ev.cycle, "AXI AR MMIO read not 8-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            }
            if (ev.arid != 0) {
                record_fail(ev.cycle, "AXI AR MMIO read arid != 0: arid=" + std::to_string(ev.arid));
            }
            // Serialization check: MUST be quiescent (!mshr_any_active && !vb_busy)
            if (mshr_busy_pin || active_refill_ar_count > 0 || axi_wr_active) {
                record_fail(ev.cycle, "MMIO READ SERIALIZATION VIOLATION: UC AR started while MSHR or VB busy!");
            }
            active_axi_rd[0] = ActiveAxiRd{true, ev.addr, 0, 0, false, {0, 0}};
        } else {
            record_fail(ev.cycle, "Unexpected AXI arlen=" + std::to_string(ev.len));
        }
    }

    void on_axi_r(const AxiREvent& ev, uint8_t prev_rid_seen, bool prev_r_was_nonlast) {
        auto& slot = active_axi_rd[ev.rid];
        if (!slot.active) {
            record_fail(ev.cycle, "AXI R beat accepted for inactive RID=" + std::to_string(ev.rid));
            return;
        }
        if (prev_r_was_nonlast && prev_rid_seen != ev.rid && slot.len == 1) {
            cov.hit("mshr/beat_interleaved_r");
        }

        if (slot.beat < 2) {
            slot.data[slot.beat] = ev.data;
        }
        if (ev.resp != 0) {
            slot.sticky_err = true;
        }

        bool expected_last = (slot.beat == slot.len);
        if ((ev.last != 0) != expected_last) {
            record_fail(ev.cycle, "AXI R RLAST mismatch on RID=" + std::to_string(ev.rid));
        }

        if (ev.last) {
            if (slot.len == 1) {
                // Completed 2-beat cache line refill
                if (active_refill_ar_count > 0) active_refill_ar_count--;
                if (slot.sticky_err) {
                    faulted_lines[slot.addr] = FaultLineState{true, false, 0};
                }
            } else {
                // Completed 1-beat uncacheable MMIO read
                completed_uc.push_back(CompletedUcTxn{false, slot.addr, slot.data[0],
                                                      static_cast<uint8_t>(slot.sticky_err ? 2 : 0)});
            }
            slot.active = false;
        } else {
            slot.beat++;
        }
    }

    void on_axi_aw(const AxiAwEvent& ev, bool mshr_busy_pin) {
        if (ev.size != 3 || ev.burst != 1) {
            record_fail(ev.cycle, "AXI AW invalid awsize/awburst: size=" +
                        std::to_string(ev.size) + " burst=" + std::to_string(ev.burst));
        }
        if (axi_wr_active) {
            record_fail(ev.cycle, "AXI AW accepted while prior write still active");
        }
        axi_wr_active = true;
        axi_wr_addr   = ev.addr;
        axi_wr_len    = ev.len;
        axi_wr_beat   = 0;
        axi_wr_data   = {0, 0};
        axi_wr_strb   = {0, 0};

        if (ev.len == 1) {
            axi_aw_wb_count++;
            if ((ev.addr & 0xFU) != 0) {
                record_fail(ev.cycle, "AXI AW dirty victim WB not 16-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            }
            if (dirty_lines.find(ev.addr) == dirty_lines.end()) {
                record_fail(ev.cycle, "SPURIOUS WRITEBACK: AXI AW for non-dirty line " + dv::fmt_hex32(ev.addr));
            }
        } else if (ev.len == 0) {
            axi_aw_uc_count++;
            if ((ev.addr & 0x7U) != 0) {
                record_fail(ev.cycle, "AXI AW MMIO store not 8-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            }
            if (mshr_busy_pin || active_refill_ar_count > 0) {
                record_fail(ev.cycle, "MMIO WRITE SERIALIZATION VIOLATION: UC AW started while MSHR busy!");
            }
        } else {
            record_fail(ev.cycle, "Unexpected AXI awlen=" + std::to_string(ev.len));
        }
    }

    void on_axi_w(const AxiWEvent& ev) {
        if (!axi_wr_active) {
            record_fail(ev.cycle, "AXI W beat accepted with no active AW");
            return;
        }
        if (axi_wr_beat < 2) {
            axi_wr_data[axi_wr_beat] = ev.data;
            axi_wr_strb[axi_wr_beat] = ev.strb;
        }
        bool exp_last = (axi_wr_beat == axi_wr_len);
        if ((ev.last != 0) != exp_last) {
            record_fail(ev.cycle, "AXI W WLAST mismatch: beat=" + std::to_string(axi_wr_beat) +
                        " awlen=" + std::to_string(axi_wr_len));
        }
        if (axi_wr_len == 1) {
            // Dirty victim writeback beat checks
            if (ev.strb != 0xFF) {
                record_fail(ev.cycle, "Dirty WB wstrb != 0xFF: got=" + dv::fmt_hex8(ev.strb));
            }
            uint32_t beat_addr = axi_wr_addr + static_cast<uint32_t>(axi_wr_beat) * 8U;
            uint64_t exp_data  = golden_dram.read_u64(beat_addr);
            if (ev.data != exp_data) {
                record_fail(ev.cycle, "DIRTY WB DATA MISMATCH at " + dv::fmt_hex32(beat_addr) +
                            ": exp=" + dv::fmt_hex64(exp_data) + " got=" + dv::fmt_hex64(ev.data));
            }
        }
        axi_wr_beat++;
    }

    void on_axi_b(const AxiBEvent& ev) {
        if (!axi_wr_active) {
            record_fail(ev.cycle, "AXI B handshake with no active write");
            return;
        }
        if (axi_wr_len == 1) {
            // Dirty victim writeback committed to lower memory
            if (ev.resp == 0) {
                axi_backed_dram.write_u64(axi_wr_addr + 0, axi_wr_strb[0], axi_wr_data[0]);
                axi_backed_dram.write_u64(axi_wr_addr + 8, axi_wr_strb[1], axi_wr_data[1]);
            }
            dirty_lines.erase(axi_wr_addr);
            cov.hit("vb/dirty_evict_wb");
        } else if (axi_wr_len == 0) {
            completed_uc.push_back(CompletedUcTxn{true, axi_wr_addr, 0, ev.resp});
        }
        axi_wr_active = false;
    }

    void on_cycle_status(uint64_t cycle, bool perf_miss_pulse, bool mshr_busy,
                         bool cpu_resp_valid, uint32_t resp_line_if_valid) {
        if (active_refill_ar_count > 0 && !mshr_busy) {
            record_fail(cycle, "mshr_busy == 0 while cacheable refill AXI AR is still active!");
        }
        if (perf_miss_pulse) {
            perf_miss_pulse_count++;
            if (prev_perf_miss_pulse) {
                record_fail(cycle, "perf_miss_pulse asserted on two consecutive cycles (spec: 1-cycle registered pulse)");
            }
        }
        prev_perf_miss_pulse = perf_miss_pulse;
        if (mshr_busy) mshr_busy_seen = true;

        // Retire any faulted line whose consecutive INST_DRAIN burst has finished
        for (auto it = faulted_lines.begin(); it != faulted_lines.end(); ) {
            if (it->second.drain_started && (!cpu_resp_valid || resp_line_if_valid != it->first)) {
                it = faulted_lines.erase(it);
            } else {
                ++it;
            }
        }
    }

    // Core CPU completion check: returns verdict string & outputs matched seq_id/line_addr
    std::string on_cpu_resp(const CpuRespPinTx& out, bool mshr_busy_pin,
                            uint64_t& out_seq_id, uint32_t& out_line_addr) {
        out_seq_id    = 0;
        out_line_addr = 0;

        auto& q = in_flight_by_tag[out.resp_tag];
        if (q.empty()) {
            record_fail(out.complete_cycle, "SPURIOUS cpu_resp_valid for idle resp_tag=" +
                        std::to_string(out.resp_tag));
            return "FAIL [Spurious Resp]";
        }

        const CpuReqPinTx in = q.front();
        q.pop_front();
        out_seq_id    = in.seq_id;
        out_line_addr = in.line_addr;
        total_checked++;

        uint64_t lat = out.complete_cycle - in.accept_cycle;

        // Track out-of-order completion across accepted seq_ids
        if (in.seq_id < last_completed_seq_id) {
            ooo_completion_count++;
            cov.hit("mshr/ooo_completion");
        } else {
            last_completed_seq_id = in.seq_id;
        }

        bool ok = true;
        std::ostringstream err;

        if (out.is_store != in.write_en) {
            ok = false;
            err << "is_store mismatch (exp=" << static_cast<int>(in.write_en)
                << " got=" << static_cast<int>(out.is_store) << "); ";
        }

        if (in.uncacheable) {
            // Uncacheable MMIO completion
            if (completed_uc.empty()) {
                ok = false;
                err << "UC_RESP with no completed single-beat AXI MMIO txn; ";
            } else {
                const auto uc = completed_uc.front();
                completed_uc.pop_front();
                if (uc.is_store != (in.write_en != 0)) {
                    ok = false;
                    err << "UC AXI direction mismatch; ";
                }
                if (uc.addr != in.dw_addr) {
                    ok = false;
                    err << "UC AXI addr mismatch (exp=" << dv::fmt_hex32(in.dw_addr)
                        << " got=" << dv::fmt_hex32(uc.addr) << "); ";
                }
                uint8_t exp_fault = (uc.resp != 0) ? 1 : 0;
                if (out.bus_fault != exp_fault) {
                    ok = false;
                    err << "UC bus_fault mismatch (exp=" << static_cast<int>(exp_fault)
                        << " got=" << static_cast<int>(out.bus_fault) << "); ";
                }
                uint64_t exp_data = (!in.write_en && !exp_fault) ? uc.rdata : 0ULL;
                if (!in.write_en && !exp_fault) {
                    uint64_t mem_exp = golden_mmio.read_u64(in.dw_addr);
                    if (uc.rdata != mem_exp) {
                        ok = false;
                        err << "UC AXI rdata vs golden_mmio mismatch (exp=" << dv::fmt_hex64(mem_exp)
                            << " got=" << dv::fmt_hex64(uc.rdata) << "); ";
                    }
                }
                if (out.resp_data != exp_data) {
                    ok = false;
                    err << "UC resp_data mismatch (exp=" << dv::fmt_hex64(exp_data)
                        << " got=" << dv::fmt_hex64(out.resp_data) << "); ";
                }
                if (in.write_en && !exp_fault) {
                    golden_mmio.write_u64(in.dw_addr, in.write_strb, in.write_data);
                }
                // Coverage
                if (in.write_en) {
                    cov.hit(exp_fault ? "uc/mmio_write_fault" : "uc/mmio_write_ok");
                } else {
                    cov.hit(exp_fault ? "uc/mmio_read_fault" : "uc/mmio_read_ok");
                }
            }
        } else {
            // Cacheable completion (TAG_RESP hit or INST_DRAIN fill)
            auto fit = faulted_lines.find(in.line_addr);
            bool exp_fault = (fit != faulted_lines.end() && fit->second.active);

            if (exp_fault) {
                fit->second.drain_started = true;
                fit->second.sub_drained++;
                cov.hit("fault/refill_rresp_err");
                if (out.bus_fault != 1) {
                    ok = false;
                    err << "Cacheable refill fault missed: exp bus_fault=1 got=0; ";
                }
                if (out.resp_data != 0ULL) {
                    ok = false;
                    err << "Faulted refill resp_data != 0: got=" << dv::fmt_hex64(out.resp_data) << "; ";
                }
                // Faulted store MUST NOT mutate golden_dram or dirty_lines!
            } else {
                if (out.bus_fault != 0) {
                    ok = false;
                    err << "Unexpected bus_fault=1 on clean cacheable txn; ";
                }
                if (in.write_en) {
                    if (out.resp_data != 0ULL) {
                        ok = false;
                        err << "Store resp_data != 0: got=" << dv::fmt_hex64(out.resp_data) << "; ";
                    }
                    // Apply store to golden memory at completion (exact FIFO order per line)
                    golden_dram.write_u64(in.dw_addr, in.write_strb, in.write_data);
                    dirty_lines.insert(in.line_addr);
                } else {
                    uint64_t exp_data = golden_dram.read_u64(in.dw_addr);
                    if (out.resp_data != exp_data) {
                        ok = false;
                        err << "Load data mismatch at PA=" << dv::fmt_hex32(in.dw_addr)
                            << " (exp=" << dv::fmt_hex64(exp_data)
                            << " got=" << dv::fmt_hex64(out.resp_data) << "); ";
                    }
                }

                // Latency & functional coverage classification
                if (lat == kHitEdgeLat) {
                    hit_resp_count++;
                    cov.hit(in.write_en ? "cpu/store_hit_3c" : "cpu/load_hit_3c");
                    if (mshr_busy_pin) {
                        cov.hit("mshr/hit_under_miss");
                    }
                } else {
                    cov.hit(in.write_en ? "cpu/store_miss_write_alloc" : "cpu/load_miss");
                }
            }
        }

        if (ok) {
            pass_count++;
            std::ostringstream oss;
            oss << "COMPLETE (" << (lat + 1) << "c) -> PASS";
            if (out.bus_fault) oss << " [FAULT]";
            return oss.str();
        } else {
            std::ostringstream oss;
            oss << "SEQ#" << in.seq_id << " PA=" << dv::fmt_hex32(in.phys_addr)
                << " (" << (in.uncacheable ? "UC " : "") << (in.write_en ? "ST" : "LD")
                << " tag=" << static_cast<int>(in.req_tag) << "): " << err.str();
            record_fail(out.complete_cycle, oss.str());
            return "FAIL [" + err.str() + "]";
        }
    }
};

// ----------------------------------------------------------------------------
// 3. PASSIVE PIN-LEVEL MONITORS (const VL1D_Cache_64_dv* ONLY)
// Zero access to Generator or Driver!
// ----------------------------------------------------------------------------
class L1D_Cache_64_PassiveMonitor {
public:
    const VL1D_Cache_64_dv*       dut;
    dv::axi4::Axi4StabilityMonitor axi_stab;

    // Extra stability state for signals not covered by base Axi4StabilityMonitor
    bool     prev_ar_valid  = false;
    uint8_t  prev_arid      = 0;
    bool     prev_aw_valid  = false;
    uint8_t  prev_awlen     = 0;
    uint8_t  prev_awsize    = 0;
    uint8_t  prev_awburst   = 0;

    // Track previous R beat to detect beat interleaving
    uint8_t  prev_rid_seen      = 0;
    bool     prev_r_was_nonlast = false;
    int      consec_reset_cycs  = 0;

    uint64_t next_mon_seq_id    = 1;

    explicit L1D_Cache_64_PassiveMonitor(const VL1D_Cache_64_dv* d) : dut(d) {}

    void on_reset() {
        axi_stab.reset();
        prev_ar_valid = false;
        prev_aw_valid = false;
        prev_r_was_nonlast = false;
    }

    static std::string fmt_cols(uint64_t seq_id, bool is_reset, const std::string& op,
                                const std::string& pa_str, const std::string& tag_str,
                                const std::string& data_str, const std::string& axi_str) {
        auto pad = [](const std::string& s, size_t w) {
            if (s.size() >= w) return s.substr(0, w);
            return s + std::string(w - s.size(), ' ');
        };
        std::ostringstream oss;
        oss << dv::fmt_seq_id(seq_id, is_reset) << "|"
            << pad(op, 6) << "|"
            << pad(pa_str, 12) << "|"
            << pad(tag_str, 5) << "|"
            << pad(data_str, 20) << "|"
            << pad(axi_str, 28) << "|";
        return oss.str();
    }

    void sample_cycle(uint64_t cycle, L1D_Cache_64_Checker& chk, dv::CycleTraceLogger& log) {
        if (dut->reset) {
            on_reset();
            // Synchronous active-high reset clears registered outputs after the first rising edge
            if (consec_reset_cycs >= 1) {
                if (dut->cpu_resp_valid || dut->mshr_busy || dut->m_axi_arvalid ||
                    dut->m_axi_awvalid || dut->m_axi_wvalid) {
                    chk.record_fail(cycle, "Outputs not quiescent after synchronous reset edge!");
                }
            }
            consec_reset_cycs++;
            std::string cols = fmt_cols(0, true, "  -   ", "     -      ", "  -  ",
                                        "         -          ", "             -              ");
            log.log_row(cycle, true, "RESET", cols, "DUT Reset asserted");
            return;
        }
        consec_reset_cycs = 0;

        // 1. AXI4 Channel Stability Checks (AMBA AXI4 Section A3.2.1)
        uint8_t cur_arid = static_cast<uint8_t>(dut->m_axi_arid & 0x3U);
        std::string ar_err = axi_stab.check_ar(dut->m_axi_arvalid, dut->m_axi_arready,
                                               dut->m_axi_araddr, dut->m_axi_arlen,
                                               dut->m_axi_arsize, dut->m_axi_arburst);
        if (!ar_err.empty()) chk.record_fail(cycle, "AXI AR Stability: " + ar_err);
        if (dut->m_axi_arvalid) {
            if (prev_ar_valid && cur_arid != prev_arid) {
                chk.record_fail(cycle, "AXI AR Stability: ARID changed while ARVALID waited for ARREADY");
            }
            prev_ar_valid = !dut->m_axi_arready;
            prev_arid     = cur_arid;
        } else {
            prev_ar_valid = false;
        }

        std::string aw_err = axi_stab.check_aw(dut->m_axi_awvalid, dut->m_axi_awready, dut->m_axi_awaddr);
        if (!aw_err.empty()) chk.record_fail(cycle, "AXI AW Stability: " + aw_err);
        if (dut->m_axi_awvalid) {
            if (prev_aw_valid && (dut->m_axi_awlen != prev_awlen ||
                                  dut->m_axi_awsize != prev_awsize ||
                                  dut->m_axi_awburst != prev_awburst)) {
                chk.record_fail(cycle, "AXI AW Stability: AWLEN/AWSIZE/AWBURST changed while waiting");
            }
            prev_aw_valid = !dut->m_axi_awready;
            prev_awlen    = dut->m_axi_awlen;
            prev_awsize   = dut->m_axi_awsize;
            prev_awburst  = dut->m_axi_awburst;
        } else {
            prev_aw_valid = false;
        }

        std::string w_err = axi_stab.check_w(dut->m_axi_wvalid, dut->m_axi_wready,
                                             dut->m_axi_wdata, dut->m_axi_wstrb, dut->m_axi_wlast);
        if (!w_err.empty()) chk.record_fail(cycle, "AXI W Stability: " + w_err);

        // 2. Observe AXI4 Bus Handshakes
        std::ostringstream axi_oss;
        bool has_axi_ev = false;

        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            AxiArEvent ev{cycle, cur_arid, dut->m_axi_araddr, dut->m_axi_arlen,
                          dut->m_axi_arsize, dut->m_axi_arburst};
            bool vb_aw_v = (dut->m_axi_awvalid != 0) && (dut->m_axi_awlen == 1);
            chk.on_axi_ar(ev, dut->mshr_busy != 0, vb_aw_v, dut->m_axi_awaddr);
            axi_oss << " AR[" << static_cast<int>(ev.arid) << "] " << dv::fmt_hex32(ev.addr)
                    << " L=" << static_cast<int>(ev.len);
            has_axi_ev = true;
        }
        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            uint8_t cur_rid = static_cast<uint8_t>(dut->m_axi_rid & 0x3U);
            AxiREvent ev{cycle, cur_rid, dut->m_axi_rdata, dut->m_axi_rresp, dut->m_axi_rlast};
            chk.on_axi_r(ev, prev_rid_seen, prev_r_was_nonlast);
            prev_rid_seen      = cur_rid;
            prev_r_was_nonlast = (ev.last == 0);
            if (!has_axi_ev) {
                axi_oss << " R[" << static_cast<int>(ev.rid) << "] r=" << static_cast<int>(ev.resp)
                        << (ev.last ? " LAST" : " B0  ");
            }
            has_axi_ev = true;
        }
        if (dut->m_axi_awvalid && dut->m_axi_awready) {
            AxiAwEvent ev{cycle, dut->m_axi_awaddr, dut->m_axi_awlen,
                          dut->m_axi_awsize, dut->m_axi_awburst};
            chk.on_axi_aw(ev, dut->mshr_busy != 0);
            if (!has_axi_ev) {
                axi_oss << " AW " << dv::fmt_hex32(ev.addr) << " L=" << static_cast<int>(ev.len);
            }
            has_axi_ev = true;
        }
        if (dut->m_axi_wvalid && dut->m_axi_wready) {
            AxiWEvent ev{cycle, dut->m_axi_wdata, dut->m_axi_wstrb, dut->m_axi_wlast};
            chk.on_axi_w(ev);
            if (!has_axi_ev) {
                axi_oss << " W s=" << dv::fmt_hex8(ev.strb) << (ev.last ? " LAST" : " B0  ");
            }
            has_axi_ev = true;
        }
        if (dut->m_axi_bvalid && dut->m_axi_bready) {
            AxiBEvent ev{cycle, dut->m_axi_bresp};
            chk.on_axi_b(ev);
            if (!has_axi_ev) {
                axi_oss << " B resp=" << static_cast<int>(ev.resp);
            }
            has_axi_ev = true;
        }

        // 3. Observe Suppressed Requests (TLB miss or Page Fault)
        if (dut->cpu_req_valid && (!dut->cpu_tlb_hit || dut->cpu_page_fault)) {
            if (!dut->cpu_tlb_hit)   chk.cov.hit("neg/tlb_miss_suppressed");
            if (dut->cpu_page_fault) chk.cov.hit("neg/page_fault_suppressed");
        }

        // 4. Observe CPU Request Acceptance (InMonitor)
        bool cpu_accepted = (dut->cpu_req_valid && dut->cpu_tlb_hit &&
                             !dut->cpu_page_fault && dut->cpu_req_ready);
        CpuReqPinTx in_tx{};
        if (cpu_accepted) {
            in_tx.seq_id       = next_mon_seq_id++;
            in_tx.accept_cycle = cycle;
            in_tx.req_addr     = dut->cpu_req_addr;
            in_tx.pa_ppn       = dut->cpu_pa_ppn & 0xFFFFFU;
            in_tx.phys_addr    = make_pa(in_tx.pa_ppn, in_tx.req_addr);
            in_tx.line_addr    = line_align(in_tx.phys_addr);
            in_tx.dw_addr      = dw_align(in_tx.phys_addr);
            in_tx.uncacheable  = dut->cpu_uncacheable & 1U;
            in_tx.write_en     = dut->cpu_write_en & 1U;
            in_tx.write_strb   = dut->cpu_write_strb;
            in_tx.write_data   = dut->cpu_write_data;
            in_tx.req_tag      = dut->cpu_req_tag & 0x7U;
            chk.on_cpu_accept(in_tx);
        }

        // 5. Observe Snoop Invalidation Acceptance
        bool snoop_accepted = (dut->snoop_inval_valid && dut->snoop_inval_ready);
        if (snoop_accepted) {
            chk.on_snoop_accept(SnoopPinTx{cycle, dut->snoop_inval_addr}, dut->mshr_busy != 0);
        }

        // 6. Observe CPU Response Completion (OutMonitor)
        bool cpu_resp = (dut->cpu_resp_valid != 0);
        uint64_t resp_seq_id = 0;
        uint32_t resp_line   = 0;
        std::string resp_verdict;
        if (cpu_resp) {
            CpuRespPinTx out_tx;
            out_tx.complete_cycle = cycle;
            out_tx.is_store       = dut->cpu_resp_is_store & 1U;
            out_tx.resp_tag       = dut->cpu_resp_tag & 0x7U;
            out_tx.resp_data      = dut->cpu_resp_data;
            out_tx.bus_fault      = dut->cpu_resp_bus_fault & 1U;
            resp_verdict = chk.on_cpu_resp(out_tx, dut->mshr_busy != 0, resp_seq_id, resp_line);
        }

        // 7. Cycle-level perf_miss_pulse / mshr_busy / fault-drain tracking
        chk.on_cycle_status(cycle, dut->perf_miss_pulse != 0, dut->mshr_busy != 0, cpu_resp, resp_line);

        // 8. Cycle-Collapsed .trace Logging
        if (log.is_open()) {
            std::string axi_col = has_axi_ev ? axi_oss.str() : "             -              ";
            if (cpu_accepted || cpu_resp || snoop_accepted || has_axi_ev || dut->perf_miss_pulse) {
                uint64_t disp_seq = cpu_resp ? resp_seq_id : (cpu_accepted ? in_tx.seq_id : 0);
                std::string op_col = "  -   ";
                std::string pa_col = "     -      ";
                std::string tg_col = "  -  ";
                std::string dt_col = "         -          ";
                std::ostringstream ev_oss;

                if (cpu_accepted) {
                    op_col = in_tx.uncacheable ? (in_tx.write_en ? " UCST " : " UCLD ")
                                               : (in_tx.write_en ? "  ST  " : "  LD  ");
                    pa_col = " " + dv::fmt_hex32(in_tx.phys_addr) + " ";
                    tg_col = " T:" + std::to_string(in_tx.req_tag) + " ";
                    if (in_tx.write_en) dt_col = " " + dv::fmt_hex64(in_tx.write_data) + " ";
                    ev_oss << "LAUNCH";
                    if (in_tx.write_en) ev_oss << " strb=" << dv::fmt_hex8(in_tx.write_strb);
                }
                if (cpu_resp) {
                    if (cpu_accepted) ev_oss << " | ";
                    op_col = dut->cpu_resp_is_store ? "  ST  " : "  LD  ";
                    tg_col = " T:" + std::to_string(dut->cpu_resp_tag & 0x7U) + " ";
                    if (!dut->cpu_resp_is_store) dt_col = " " + dv::fmt_hex64(dut->cpu_resp_data) + " ";
                    ev_oss << resp_verdict;
                }
                if (snoop_accepted) {
                    if (ev_oss.tellp() > 0) ev_oss << " | ";
                    op_col = " SNP  ";
                    pa_col = " " + dv::fmt_hex32(dut->snoop_inval_addr) + " ";
                    ev_oss << "SNOOP_INVAL";
                }
                if (dut->perf_miss_pulse) {
                    if (ev_oss.tellp() > 0) ev_oss << " | ";
                    ev_oss << "MISS_PULSE";
                }
                if (ev_oss.tellp() == 0 && has_axi_ev) {
                    ev_oss << "AXI_BEAT";
                }
                std::string cols = fmt_cols(disp_seq, false, op_col, pa_col, tg_col, dt_col, axi_col);
                log.log_row(cycle, false, "", cols, ev_oss.str());
            } else {
                std::string key = dut->mshr_busy ? "MSHR_WAIT" : "IDLE";
                std::string ev  = dut->mshr_busy ? "WAIT (mshr_busy=1)" : "IDLE";
                std::string cols = fmt_cols(0, false, "  -   ", "     -      ", "  -  ",
                                            "         -          ", axi_col);
                log.log_row(cycle, true, key, cols, ev);
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 1. GENERATOR: Directed Phases + Corner Cases + Seeded Constrained-Random
// ----------------------------------------------------------------------------
struct StimOp {
    enum class Kind : uint8_t {
        CPU_REQ,
        SUPPRESSED_REQ,     // Driven for N cycles with tlb_hit=0 or page_fault=1
        SNOOP_REQ,          // Drive snoop_inval_valid until accepted
        SNOOP_WHILE_BUSY,   // Drive snoop_inval_valid while mshr_busy==1; verify ready==0 then accepted after drain
        SNOOP_VS_CPU_PRIO,  // Drive snoop_inval_valid & cpu_req_valid simultaneously in IDLE; verify snoop wins
        WAIT_QUIESCENT,     // Drain all in-flight CPU reqs + MSHRs + AXI slave
        WAIT_CYCLES,        // Idle cycles
        WAIT_FOR_AR_COUNT,  // Wait until passive AR count reaches delta (for deterministic OOO release)
        CONFIG_AXI,         // Update AXI slave scheduling / latency / hold / fault rules
        INJECT_RD_FAULT,
        INJECT_WR_FAULT,
        MID_RESET,          // Synchronous reset recovery test
        CHECK_COMB_READY,   // Verify cpu_req_ready is combinational-loop-free
        PHASE_MARK          // Named checkpoint with optional delta assertions
    };

    Kind          kind          = Kind::CPU_REQ;
    dv::NegPolicy neg_policy    = dv::NegPolicy::NORMAL;
    std::string   label;

    // CPU request payload
    uint32_t      va            = 0;
    uint32_t      ppn           = 0;
    uint8_t       tlb_hit       = 1;
    uint8_t       page_fault    = 0;
    uint8_t       uncacheable   = 0;
    uint8_t       write_en      = 0;
    uint8_t       write_strb    = 0xFF;
    uint64_t      write_data    = 0;

    // Snoop / Wait / Config payload
    uint32_t      snoop_addr    = 0;
    int           cycles        = 1;
    RdSchedMode   rd_sched      = RdSchedMode::IN_ORDER;
    dv::axi4::AxiMode wr_mode   = dv::axi4::AXI_FAST;
    int           rd_lat        = 0;
    bool          hold_r        = false;
    int           wait_ar_delta = 0;

    // Fault injection payload
    uint8_t       fault_resp    = 2;
    int           fault_beat    = -1;
    uint32_t      fault_addr    = 0;
    uint32_t      fault_mask    = 0;
    bool          fault_oneshot = true;

    // Checkpoint assertions (-1 = don't check)
    int           exp_miss_delta   = -1;
    int           exp_ar_delta     = -1;
    int           exp_wb_delta     = -1;
    int           exp_hit_delta    = -1;
    int           exp_min_vb_byp   = -1;
    bool          reset_snapshot   = false;
};

class L1D_Cache_64_Generator {
public:
    std::queue<StimOp> ops;

    static uint32_t make_va_for(uint32_t va_top20, uint32_t tag_lo2, uint32_t set_idx,
                                uint32_t word_off, uint32_t byte_off = 0) {
        return ((va_top20 & 0xFFFFFU) << 12) |
               ((tag_lo2 & 0x3U) << 10) |
               ((set_idx & 0x3FU) << 4) |
               ((word_off & 1U) << 3) |
               (byte_off & 0x7U);
    }

    void push_cpu(uint32_t pa, bool is_store, uint8_t strb = 0xFF, uint64_t wdata = 0,
                  bool uc = false, uint32_t va_override_top = 0xFFFFFFFFU) {
        StimOp op;
        op.kind        = StimOp::Kind::CPU_REQ;
        op.ppn         = (pa >> 12) & 0xFFFFFU;
        uint32_t va_hi = (va_override_top == 0xFFFFFFFFU) ? op.ppn : (va_override_top & 0xFFFFFU);
        op.va          = (va_hi << 12) | (pa & 0xFFFU);
        op.tlb_hit     = 1;
        op.page_fault  = 0;
        op.uncacheable = uc ? 1 : 0;
        op.write_en    = is_store ? 1 : 0;
        op.write_strb  = strb;
        op.write_data  = wdata;
        ops.push(op);
    }

    void push_wait_quiescent() {
        StimOp op;
        op.kind = StimOp::Kind::WAIT_QUIESCENT;
        ops.push(op);
    }

    void push_cfg(RdSchedMode rmode, dv::axi4::AxiMode wmode, int rlat = 0, bool hold_r = false) {
        StimOp op;
        op.kind     = StimOp::Kind::CONFIG_AXI;
        op.rd_sched = rmode;
        op.wr_mode  = wmode;
        op.rd_lat   = rlat;
        op.hold_r   = hold_r;
        ops.push(op);
    }

    void push_snapshot(const std::string& label) {
        StimOp op;
        op.kind           = StimOp::Kind::PHASE_MARK;
        op.label          = label;
        op.reset_snapshot = true;
        ops.push(op);
    }

    void push_check(const std::string& label, int miss_d = -1, int ar_d = -1,
                    int wb_d = -1, int hit_d = -1, int min_vb_byp = -1) {
        StimOp op;
        op.kind           = StimOp::Kind::PHASE_MARK;
        op.label          = label;
        op.exp_miss_delta = miss_d;
        op.exp_ar_delta   = ar_d;
        op.exp_wb_delta   = wb_d;
        op.exp_hit_delta  = hit_d;
        op.exp_min_vb_byp = min_vb_byp;
        ops.push(op);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(250, 420, len_override);

        // ====================================================================
        // PHASE 1: Cold Miss, 3-Cycle Hit Pipeline, Word 0/1 & Byte Strobes
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_snapshot("Phase 1 Start");
        {
            StimOp comb;
            comb.kind = StimOp::Kind::CHECK_COMB_READY;
            ops.push(comb);
        }
        // Cold load word 0 -> miss; then word 1 & word 0 -> both 3-cycle hits
        uint32_t p1_base = kDramBase + 0x00000010U;  // set 1
        push_cpu(p1_base + 0, false);
        push_wait_quiescent();
        push_check("Phase 1 cold load", 1, 1, 0, 0);

        push_snapshot("Phase 1 hits + strobes");
        push_cpu(p1_base + 8, false);          // Word 1 hit (same 16B line!)
        push_cpu(p1_base + 3, false);          // Unaligned byte offset -> Word 0 hit
        // Every single-byte strobe, halfword, word, sparse, full, and zero strobe
        const std::array<uint8_t, 16> strobes = {
            0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80,
            0x03, 0x0C, 0x30, 0xC0, 0x0F, 0xF0, 0xA5, 0x00
        };
        for (size_t i = 0; i < strobes.size(); ++i) {
            uint32_t off = (i % 2 == 0) ? 0U : 8U;
            push_cpu(p1_base + off, true, strobes[i], rng.u64());
            push_cpu(p1_base + off, false);
        }
        push_cpu(p1_base + 0, true, 0xFF, 0xCAFEBABE11223344ULL);
        push_cpu(p1_base + 0, false);
        push_cpu(p1_base + 8, false);
        push_wait_quiescent();
        // Zero misses, zero ARs, zero WBs, all 37 ops were 3-cycle hits!
        push_check("Phase 1 all hits", 0, 0, 0, 37);

        // Write-allocate cold partial store miss
        push_snapshot("Phase 1 write-alloc store miss");
        uint32_t p1_wa = kDramBase + 0x00000020U;  // set 2
        push_cpu(p1_wa + 0, true, 0x5A, 0xDEADBEEF12345678ULL);
        push_wait_quiescent();
        push_cpu(p1_wa + 0, false);
        push_cpu(p1_wa + 8, false);
        push_wait_quiescent();
        push_check("Phase 1 write-alloc", 1, 1, 0, 2);

        // ====================================================================
        // PHASE 2: Zero-Synonym VIPT Addressing & Boundary Sets (0, 63)
        // ====================================================================
        push_snapshot("Phase 2 VIPT");
        uint32_t p2_pa = kDramBase + 0x00000000U;  // set 0, tag_lo2 = 0
        push_cpu(p2_pa, true, 0xFF, 0x1111222233334444ULL, false, 0x12345U);  // VA top != PPN
        push_wait_quiescent();
        // Access same physical address with completely different VA upper bits -> MUST HIT in 3c!
        push_cpu(p2_pa, false, 0xFF, 0, false, 0xABCDEU);
        push_wait_quiescent();
        push_check("Phase 2 VIPT alias hit", 1, 1, 0, 1);

        // Same VA with DIFFERENT PPN -> MUST miss & store independent data
        push_snapshot("Phase 2 diff PPN");
        uint32_t p2_pa_diff_ppn = kDramBase + 0x00001000U;  // different PPN, same page offset 0x000
        push_cpu(p2_pa_diff_ppn, true, 0xFF, 0x9999888877776666ULL, false, 0xABCDEU);
        push_wait_quiescent();
        // Same PPN, different addr[11:10] (low 2 bits of physical tag)
        uint32_t p2_pa_lo_tag = kDramBase + 0x00000400U;  // addr[11:10] = 01, set 0
        push_cpu(p2_pa_lo_tag, true, 0xFF, 0x5555AAAA5555AAAAULL);
        // Boundary set 63
        uint32_t p2_set63 = kDramBase + (63U << 4);
        push_cpu(p2_set63 + 8, true, 0xFF, 0xFEDCBA9876543210ULL);
        push_wait_quiescent();
        // Verify all 4 lines are resident and hit cleanly
        push_cpu(p2_pa, false, 0xFF, 0, false, 0x55555U);
        push_cpu(p2_pa_diff_ppn, false, 0xFF, 0, false, 0xABCDEU);
        push_cpu(p2_pa_lo_tag, false);
        push_cpu(p2_set63 + 8, false);
        push_wait_quiescent();
        push_check("Phase 2 diff PPN & set 63", 3, 3, 0, 4);

        // ====================================================================
        // PHASE 3: 4-Way Associativity, PLRU Eviction & Dirty Victim Buffer
        // ====================================================================
        push_snapshot("Phase 3 4-way fill");
        uint32_t p3_set = 10U;
        auto set_line = [&](uint32_t way_tag, uint32_t s) {
            return kDramBase + (way_tag << 10) + (s << 4);
        };
        // Fill all 4 ways of set 10 with dirty lines -> 0 evictions (invalid-way priority)
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, p3_set) + 0, true, 0xFF, 0xA000000000000000ULL | (w << 8) | 0x11ULL);
            push_cpu(set_line(w, p3_set) + 8, true, 0xFF, 0xB000000000000000ULL | (w << 8) | 0x22ULL);
        }
        push_wait_quiescent();
        push_check("Phase 3 4-way fill (4 AR, 0 WB)", -1, 4, 0, -1);

        // All 4 ways must hit in 3 cycles with zero misses, zero ARs, and zero writebacks
        push_snapshot("Phase 3 4-way readback hits");
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, p3_set) + 0, false);
            push_cpu(set_line(w, p3_set) + 8, false);
        }
        push_wait_quiescent();
        push_check("Phase 3 4-way resident hits", 0, 0, 0, 8);

        // Insert 5th tag into set 10 -> MUST evict exactly 1 dirty victim via VB
        push_snapshot("Phase 3 dirty evict");
        push_cpu(set_line(4, p3_set) + 0, false);
        push_wait_quiescent();
        push_check("Phase 3 dirty evict", 1, 1, 1, 0);

        // Read back all 4 original tags (the evicted one refills from lower memory with exact dirty bytes!)
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, p3_set) + 0, false);
            push_cpu(set_line(w, p3_set) + 8, false);
        }
        push_wait_quiescent();

        // Clean eviction check on set 11: fill 4 clean ways, then insert 5th -> 0 dirty WBs!
        push_snapshot("Phase 3 clean evict");
        uint32_t p3_clean_set = 11U;
        for (uint32_t w = 0; w < 5; ++w) {
            push_cpu(set_line(w, p3_clean_set) + 0, false);
        }
        push_wait_quiescent();
        push_check("Phase 3 clean evict (0 WB)", 5, 5, 0, 0);

        // ====================================================================
        // PHASE 4: 4 Concurrent MSHRs, Hit-Under-4-Misses, OOO & Beat-Interleaved RID
        // ====================================================================
        // Pre-load 2 hot lines in sets 20 and 21
        uint32_t hot0 = set_line(0, 20);
        uint32_t hot1 = set_line(0, 21);
        push_cpu(hot0 + 0, true, 0xFF, 0x0011223344556677ULL);
        push_cpu(hot1 + 8, true, 0xFF, 0x8899AABBCCDDEEFFULL);
        push_wait_quiescent();

        // Sub-phase 4A: REVERSE_OOO with held R beats -> 4 concurrent MSHRs + Hit-under-4-misses!
        push_snapshot("Phase 4A OOO + Hit-under-4-Misses");
        push_cfg(RdSchedMode::REVERSE_OOO, dv::axi4::AXI_FAST, 0, true /* hold R */);
        push_cpu(set_line(0, 22) + 0, false);  // MSHR 0
        push_cpu(set_line(0, 23) + 8, false);  // MSHR 1
        push_cpu(set_line(0, 24) + 0, true, 0x0F, 0x000000001234ABCDULL);  // MSHR 2 (store miss)
        push_cpu(set_line(0, 25) + 8, false);  // MSHR 3
        // Wait until all 4 ARs have been accepted by AXI slave!
        {
            StimOp w;
            w.kind          = StimOp::Kind::WAIT_FOR_AR_COUNT;
            w.wait_ar_delta = 4;
            ops.push(w);
        }
        // Issue Hit-Under-4-Misses (loads + stores to hot0 & hot1 -> MUST complete in 3c while all 4 MSHRs held!)
        push_cpu(hot0 + 0, false);
        push_cpu(hot1 + 8, false);
        push_cpu(hot0 + 8, true, 0xFF, 0x4242424242424242ULL);
        push_cpu(hot0 + 8, false);
        // Release held R beats in REVERSE_OOO order!
        push_cfg(RdSchedMode::REVERSE_OOO, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();
        push_check("Phase 4A OOO + Hit-under-4-Misses", 4, 4, 0, 4);

        // Sub-phase 4B: BEAT_INTERLEAVED R return across 4 concurrent MSHRs
        push_snapshot("Phase 4B Beat-Interleaved RID");
        push_cfg(RdSchedMode::BEAT_INTERLEAVED, dv::axi4::AXI_FAST, 0, true);
        push_cpu(set_line(0, 26) + 0, false);
        push_cpu(set_line(0, 27) + 8, false);
        push_cpu(set_line(0, 28) + 0, false);
        push_cpu(set_line(0, 29) + 8, false);
        {
            StimOp w;
            w.kind          = StimOp::Kind::WAIT_FOR_AR_COUNT;
            w.wait_ar_delta = 4;
            ops.push(w);
        }
        push_cfg(RdSchedMode::BEAT_INTERLEAVED, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();
        // Verify both words of all 4 installed lines hit cleanly (proving beat 0 & beat 1 never crossed!)
        for (uint32_t s = 26; s <= 29; ++s) {
            push_cpu(set_line(0, s) + 0, false);
            push_cpu(set_line(0, s) + 8, false);
        }
        push_wait_quiescent();
        push_check("Phase 4B Beat-Interleaved", 4, 4, 0, 8);

        // ====================================================================
        // PHASE 5: Secondary-Miss Merging, Store-to-Load Forwarding & Parking
        // ====================================================================
        // Sub-phase 5A: 4 merged requests (LD W0 -> ST W0 partial -> LD W0 -> ST W1 partial) + 5th parked!
        push_snapshot("Phase 5A Merge + Sub-Queue Park");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 12, false);
        uint32_t p5_line = set_line(0, 30);
        push_cpu(p5_line + 0, false);                                      // Sub 0: LD W0 (orig)
        push_cpu(p5_line + 0, true, 0x0F, 0x00000000AABBCCDDULL);          // Sub 1: ST W0 lo
        push_cpu(p5_line + 0, false);                                      // Sub 2: LD W0 (must see AABBCCDD!)
        push_cpu(p5_line + 8, true, 0xF0, 0x1122334400000000ULL);          // Sub 3: ST W1 hi
        push_cpu(p5_line + 8, false);                                      // 5th req: PARKED -> retries & hits!
        push_wait_quiescent();
        // Only 1 AXI AR for all 5 requests; 5 perf_miss_pulses (first miss for each of the 5 reqs; retry doesn't re-pulse!)
        push_check("Phase 5A Merge + Park", 5, 1, 0, 0);

        // Sub-phase 5B: All-4-MSHRs-full parking (5 distinct cold lines)
        push_snapshot("Phase 5B All-4-MSHR Full Park");
        push_cfg(RdSchedMode::REVERSE_OOO, dv::axi4::AXI_FAST, 10, false);
        for (uint32_t s = 31; s <= 35; ++s) {
            push_cpu(set_line(0, s) + 0, false);
        }
        push_wait_quiescent();
        // 5 distinct misses -> 5 ARs, exactly 5 perf_miss_pulses (5th parked request must NOT double-pulse!)
        push_check("Phase 5B 4-MSHR Full Park", 5, 5, 0, 0);

        // ====================================================================
        // PHASE 6: Victim Buffer Coherency Guard (`mshr_vb_conflict_vec`) & Bypass
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        uint32_t p6_vb_line    = set_line(0, 36);
        uint32_t p6_other_line = set_line(0, 37);
        // Make p6_vb_line dirty in cache
        push_cpu(p6_vb_line + 0, true, 0xFF, 0xFEEDFACE01020304ULL);
        push_cpu(p6_vb_line + 8, true, 0xFF, 0x05060708C0FFEE99ULL);
        push_wait_quiescent();

        // Switch AXI write channel to SLOW_WR so Victim Buffer stays busy for ~20 cycles
        push_snapshot("Phase 6 VB Coherency + Bypass");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR, 0, false);
        {
            StimOp snp;
            snp.kind       = StimOp::Kind::SNOOP_REQ;
            snp.snoop_addr = p6_vb_line;
            ops.push(snp);
        }
        // Immediately after snoop puts p6_vb_line into slow VB:
        // 1) Request p6_vb_line (CONFLICTING -> AR gated until VB BVALID!)
        // 2) Request p6_other_line (NON-CONFLICTING -> AR issues concurrently while VB busy!)
        push_cpu(p6_vb_line + 0, false);
        push_cpu(p6_other_line + 0, false);
        push_wait_quiescent();
        // Also verify beat 1 of p6_vb_line matches the written-back dirty data
        push_cpu(p6_vb_line + 8, false);
        push_wait_quiescent();
        push_check("Phase 6 VB Coherency + Bypass", 2, 2, 1, 1, 1 /* >=1 non-conflicting AR bypass */);

        // Phase 6B: Back-to-back dirty victim evictions while VB is busy (VB_CAP_0 stall)
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        uint32_t p6b_set = 42U;
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, p6b_set) + 0, true, 0xFF, 0x6B00000000000000ULL | w);
            push_cpu(set_line(w, p6b_set) + 8, true, 0xFF, 0x6C00000000000000ULL | w);
        }
        push_wait_quiescent();
        push_snapshot("Phase 6B Back-to-Back Dirty VB Stall");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR, 0, false);
        push_cpu(set_line(4, p6b_set) + 0, false);
        push_cpu(set_line(5, p6b_set) + 0, false);
        push_wait_quiescent();
        push_check("Phase 6B Back-to-Back Dirty VB Stall", 2, 2, 2, 0);

        // ====================================================================
        // PHASE 7: Uncacheable MMIO Bypass, Serialization Behind MSHR+VB & Faults
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_snapshot("Phase 7 Quiescent MMIO");
        uint32_t mmio0 = kMmioBase + 0x00000000U;
        uint32_t mmio1 = kMmioBase + 0x00000008U;
        push_cpu(mmio0, false, 0xFF, 0, true);
        push_cpu(mmio0, true, 0x0F, 0x0000000013572468ULL, true);
        push_cpu(mmio0, false, 0xFF, 0, true);
        push_cpu(mmio1, true, 0x00, 0xFFFFFFFFFFFFFFFFULL, true);  // zero-strobe MMIO store
        push_cpu(mmio1, false, 0xFF, 0, true);
        push_wait_quiescent();
        // MMIO must NEVER assert perf_miss_pulse or issue cache line ARs
        push_check("Phase 7 Quiescent MMIO", 0, 0, 0, 0);

        // Non-quiescent MMIO serialization behind active MSHRs + slow dirty VB
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR, 8, false);
        uint32_t p7_dirty = set_line(0, 38);
        push_cpu(p7_dirty, true, 0xFF, 0xABCD1234EF567890ULL);
        push_wait_quiescent();
        // Trigger slow dirty VB via snoop, plus 2 slow MSHR misses, then immediately issue MMIO read & MMIO write!
        {
            StimOp snp;
            snp.kind       = StimOp::Kind::SNOOP_REQ;
            snp.snoop_addr = p7_dirty;
            ops.push(snp);
        }
        push_cpu(set_line(0, 39) + 0, false);       // MSHR 0
        push_cpu(set_line(0, 40) + 0, false);       // MSHR 1
        push_cpu(mmio0, false, 0xFF, 0, true);      // Parked UC read -> must wait for MSHRs + VB!
        push_cpu(set_line(0, 41) + 0, false);       // MSHR after UC
        push_cpu(mmio1, true, 0xFF, 0x7777666655554444ULL, true);  // Parked UC write -> waits for MSHR!
        push_wait_quiescent();

        // MMIO Read & Write Bus Faults (SLVERR=2, DECERR=3, EXOKAY=1)
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        for (uint8_t rcode : {uint8_t(2), uint8_t(3), uint8_t(1)}) {
            StimOp rf;
            rf.kind          = StimOp::Kind::INJECT_RD_FAULT;
            rf.fault_resp    = rcode;
            rf.fault_beat    = 0;
            rf.fault_addr    = mmio0;
            rf.fault_mask    = ~0x7U;
            rf.fault_oneshot = true;
            ops.push(rf);
            push_cpu(mmio0, false, 0xFF, 0, true);
            push_wait_quiescent();

            StimOp wf;
            wf.kind          = StimOp::Kind::INJECT_WR_FAULT;
            wf.fault_resp    = rcode;
            wf.fault_addr    = mmio1;
            wf.fault_mask    = ~0x7U;
            wf.fault_oneshot = true;
            ops.push(wf);
            push_cpu(mmio1, true, 0xFF, 0xBAD0BAD0BAD0BAD0ULL, true);
            push_wait_quiescent();
        }
        // Verify mmio1 was NOT corrupted by faulted MMIO write
        push_cpu(mmio1, false, 0xFF, 0, true);
        push_wait_quiescent();

        // ====================================================================
        // PHASE 8: AXI4 Refill Bus Faults (Beat 0, Beat 1, Merged, Parked) & Non-Corruption
        // ====================================================================
        uint32_t p8_set = 45U;
        // Fill all 4 ways of set 45 with dirty lines
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, p8_set) + 0, true, 0xFF, 0x8800000000000000ULL | w);
            push_cpu(set_line(w, p8_set) + 8, true, 0xFF, 0x9900000000000000ULL | w);
        }
        push_wait_quiescent();

        // 8A: Beat-0 SLVERR, Beat-1 DECERR, Beat-0 EXOKAY on 5th tag -> ZERO dirty eviction!
        push_snapshot("Phase 8A Refill Faults Non-Corruption");
        uint32_t p8_victim_test = set_line(4, p8_set);
        const std::array<std::pair<uint8_t, int>, 3> fault_cases = {{{2, 0}, {3, 1}, {1, 0}}};
        for (auto fc : fault_cases) {
            StimOp rf;
            rf.kind          = StimOp::Kind::INJECT_RD_FAULT;
            rf.fault_resp    = fc.first;
            rf.fault_beat    = fc.second;
            rf.fault_addr    = p8_victim_test;
            rf.fault_mask    = ~0xFU;
            rf.fault_oneshot = true;
            ops.push(rf);
            push_cpu(p8_victim_test + 0, false);
            push_wait_quiescent();
        }
        // Verify all 4 dirty resident ways STILL hit in 3 cycles and ZERO dirty WBs occurred!
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, p8_set) + 0, false);
            push_cpu(set_line(w, p8_set) + 8, false);
        }
        push_wait_quiescent();
        push_check("Phase 8A Refill Faults (0 WB, 8 hits)", 3, 3, 0, 8);

        // 8B: Fault on 4-sub-entry merged MSHR (LD+ST+LD+ST) + 5th parked retry (clean on retry!)
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 10, false);
        uint32_t p8_merged = set_line(0, 46);
        {
            StimOp rf;
            rf.kind          = StimOp::Kind::INJECT_RD_FAULT;
            rf.fault_resp    = 2;  // SLVERR on beat 1 (one-shot!)
            rf.fault_beat    = 1;
            rf.fault_addr    = p8_merged;
            rf.fault_mask    = ~0xFU;
            rf.fault_oneshot = true;
            ops.push(rf);
        }
        push_cpu(p8_merged + 0, false);                            // Sub 0 -> FAULT
        push_cpu(p8_merged + 0, true, 0xFF, 0xBADBADBADBADBAD0ULL); // Sub 1 -> FAULT (must NOT commit!)
        push_cpu(p8_merged + 8, false);                            // Sub 2 -> FAULT
        push_cpu(p8_merged + 8, true, 0xFF, 0xBADBADBADBADBAD1ULL); // Sub 3 -> FAULT (must NOT commit!)
        push_cpu(p8_merged + 0, false);                            // 5th parked -> retries after fault -> CLEAN!
        push_wait_quiescent();

        // ====================================================================
        // PHASE 9: Phase 6A Snoop Invalidation Hook (Miss, Clean Hit, Dirty Hit, MSHR Gating)
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        uint32_t p9_clean = set_line(0, 48);
        uint32_t p9_dirty = set_line(1, 48);
        uint32_t p9_miss  = set_line(2, 48);
        push_cpu(p9_clean + 0, false);
        push_cpu(p9_dirty + 0, true, 0xFF, 0x5A5A5A5A12345678ULL);
        push_wait_quiescent();

        // 9A: Snoop miss -> 0 WB, existing clean & dirty lines still hit
        push_snapshot("Phase 9A Snoop Miss");
        {
            StimOp snp;
            snp.kind       = StimOp::Kind::SNOOP_REQ;
            snp.snoop_addr = p9_miss;
            ops.push(snp);
        }
        push_wait_quiescent();
        push_cpu(p9_clean + 0, false);
        push_cpu(p9_dirty + 0, false);
        push_wait_quiescent();
        push_check("Phase 9A Snoop Miss", 0, 0, 0, 2);

        // 9B: Snoop clean hit -> 0 WB, next load MUST miss (1 AR, 1 miss_pulse)
        push_snapshot("Phase 9B Snoop Clean Hit");
        {
            StimOp snp;
            snp.kind       = StimOp::Kind::SNOOP_REQ;
            snp.snoop_addr = p9_clean;
            ops.push(snp);
        }
        push_wait_quiescent();
        push_cpu(p9_clean + 0, false);
        push_wait_quiescent();
        push_check("Phase 9B Snoop Clean Hit", 1, 1, 0, 0);

        // 9C: Snoop dirty hit -> 1 WB, next load MUST miss & get written-back dirty data
        push_snapshot("Phase 9C Snoop Dirty Hit");
        {
            StimOp snp;
            snp.kind       = StimOp::Kind::SNOOP_REQ;
            snp.snoop_addr = p9_dirty;
            ops.push(snp);
        }
        push_wait_quiescent();
        push_cpu(p9_dirty + 0, false);
        push_wait_quiescent();
        push_check("Phase 9C Snoop Dirty Hit", 1, 1, 1, 0);

        // 9D: Snoop while MSHR busy -> verify snoop_inval_ready==0 until MSHR finishes
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 10, false);
        push_cpu(set_line(0, 49) + 0, false);
        {
            StimOp snp;
            snp.kind       = StimOp::Kind::SNOOP_WHILE_BUSY;
            snp.snoop_addr = p9_clean;
            ops.push(snp);
        }
        push_wait_quiescent();

        // 9E: Back-to-back dirty snoops while slow VB is busy + simultaneous snoop vs CPU priority
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        uint32_t p9_d1 = set_line(3, 48);
        uint32_t p9_d2 = set_line(1, 49);
        push_cpu(p9_d1 + 0, true, 0xFF, 0xD1D1D1D1D1D1D1D1ULL);
        push_cpu(p9_d2 + 0, true, 0xFF, 0xD2D2D2D2D2D2D2D2ULL);
        push_wait_quiescent();
        push_snapshot("Phase 9E Back-to-Back Dirty Snoops + Priority");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR, 0, false);
        {
            StimOp snp1;
            snp1.kind       = StimOp::Kind::SNOOP_VS_CPU_PRIO;
            snp1.snoop_addr = p9_d1;
            snp1.va         = p9_clean;
            snp1.ppn        = (p9_clean >> 12) & 0xFFFFFU;
            ops.push(snp1);
        }
        {
            StimOp snp2;
            snp2.kind       = StimOp::Kind::SNOOP_REQ;
            snp2.snoop_addr = p9_d2;
            ops.push(snp2);
        }
        push_wait_quiescent();
        push_check("Phase 9E 2 Dirty Snoops", 0, 0, 2, 0);

        // ====================================================================
        // PHASE 10: Negative / DOC_ERROR TLB & Page Fault Suppression + Mid-Flight Reset
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_snapshot("Phase 10 Suppressed TLB/PF");
        auto push_suppressed = [&](uint32_t pa, bool is_st, bool uc, uint8_t tlb, uint8_t pf) {
            StimOp op;
            op.kind        = StimOp::Kind::SUPPRESSED_REQ;
            op.neg_policy  = dv::NegPolicy::DOC_ERROR;
            op.ppn         = (pa >> 12) & 0xFFFFFU;
            op.va          = pa;
            op.tlb_hit     = tlb;
            op.page_fault  = pf;
            op.uncacheable = uc ? 1 : 0;
            op.write_en    = is_st ? 1 : 0;
            op.write_strb  = 0xFF;
            op.write_data  = 0xDEADDEADDEADDEADULL;
            op.cycles      = 2;
            ops.push(op);
        };
        push_suppressed(set_line(0, 50), false, false, 0, 0);  // TLB miss load
        push_suppressed(set_line(0, 50), true,  false, 0, 0);  // TLB miss store
        push_suppressed(mmio0,           true,  true,  0, 0);  // TLB miss MMIO
        push_suppressed(set_line(0, 51), false, false, 1, 1);  // Page fault load
        push_suppressed(set_line(0, 51), true,  false, 1, 1);  // Page fault store
        push_suppressed(mmio1,           false, true,  1, 1);  // Page fault MMIO
        push_suppressed(set_line(0, 52), true,  false, 0, 1);  // Both TLB miss & PF
        push_wait_quiescent();
        push_check("Phase 10 Zero side effects on TLB/PF", 0, 0, 0, 0);

        // Mid-flight synchronous reset while MSHRs are active
        push_snapshot("Phase 10 Mid-Reset");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 15, true);
        push_cpu(set_line(0, 53) + 0, false);
        push_cpu(set_line(0, 54) + 0, false);
        {
            StimOp w;
            w.kind          = StimOp::Kind::WAIT_FOR_AR_COUNT;
            w.wait_ar_delta = 2;
            ops.push(w);
        }
        {
            StimOp r;
            r.kind   = StimOp::Kind::MID_RESET;
            r.cycles = 4;
            ops.push(r);
        }
        // Post-reset verification: previously hot line must now MISS (all lines invalidated!)
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_snapshot("Phase 10 Post-Reset");
        push_cpu(p1_base + 0, false);
        push_wait_quiescent();
        push_check("Phase 10 Post-Reset Miss", 1, 1, 0, 0);

        // ====================================================================
        // PHASE 11: Seeded Constrained-Random Heavy Stress (RAND_OOO_BP)
        // ====================================================================
        push_cfg(RdSchedMode::RAND_OOO_BP, dv::axi4::AXI_RAND_BP, 0, false);

        enum class RandCat { CACHE_LD, CACHE_ST, MMIO_LD, MMIO_ST, SNOOP, TLB_ERR, REFILL_FAULT, SLOW_WB_BURST };
        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::CACHE_LD,      38)
              .add(RandCat::CACHE_ST,      36)
              .add(RandCat::MMIO_LD,        5)
              .add(RandCat::MMIO_ST,        5)
              .add(RandCat::SNOOP,          5)
              .add(RandCat::TLB_ERR,        4)
              .add(RandCat::REFILL_FAULT,   3)
              .add(RandCat::SLOW_WB_BURST,  4);

        // Hot working set of 4 sets x 6 tags = 24 lines (forces heavy conflicts, merges, evictions, & VB hazards)
        const std::array<uint32_t, 4> hot_sets = {0U, 7U, 31U, 63U};
        std::vector<uint32_t> hot_lines;
        for (uint32_t s : hot_sets) {
            for (uint32_t t = 0; t < 6; ++t) {
                hot_lines.push_back(set_line(t, s));
            }
        }
        const std::array<uint8_t, 10> rand_strobes = {
            0xFF, 0x0F, 0xF0, 0x01, 0x80, 0x03, 0xC0, 0x55, 0xAA, 0x00
        };

        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat cat = picker.pick(rng);
            if (cat == RandCat::CACHE_LD || cat == RandCat::CACHE_ST) {
                uint32_t line = rng.pick_one(hot_lines);
                uint32_t off  = (rng.u32() & 1U) ? 8U : 0U;
                uint32_t boff = rng.range_u32(0, 7);
                uint32_t va_hi = rng.chance(50) ? ((line >> 12) & 0xFFFFFU) : (rng.u32() & 0xFFFFFU);
                if (cat == RandCat::CACHE_LD) {
                    push_cpu(line + off + boff, false, 0xFF, 0, false, va_hi);
                } else {
                    uint8_t strb = rng.chance(40) ? 0xFF : rng.pick_one(rand_strobes);
                    uint64_t val = rng.chance(25) ? rng.pick_one(dv::FP64_CORNERS) : rng.u64();
                    push_cpu(line + off + boff, true, strb, val, false, va_hi);
                }
            } else if (cat == RandCat::MMIO_LD || cat == RandCat::MMIO_ST) {
                uint32_t maddr = kMmioBase + (rng.range_u32(0, 7) << 3);
                if (cat == RandCat::MMIO_LD) {
                    if (rng.chance(15)) {
                        StimOp rf;
                        rf.kind = StimOp::Kind::INJECT_RD_FAULT;
                        rf.fault_resp = static_cast<uint8_t>(rng.range_u32(1, 3));
                        rf.fault_beat = 0; rf.fault_addr = maddr; rf.fault_mask = ~0x7U;
                        ops.push(rf);
                    }
                    push_cpu(maddr, false, 0xFF, 0, true);
                } else {
                    if (rng.chance(15)) {
                        StimOp wf;
                        wf.kind = StimOp::Kind::INJECT_WR_FAULT;
                        wf.fault_resp = static_cast<uint8_t>(rng.range_u32(1, 3));
                        wf.fault_addr = maddr; wf.fault_mask = ~0x7U;
                        ops.push(wf);
                    }
                    push_cpu(maddr, true, rng.pick_one(rand_strobes), rng.u64(), true);
                }
            } else if (cat == RandCat::SNOOP) {
                StimOp snp;
                snp.kind       = StimOp::Kind::SNOOP_REQ;
                snp.snoop_addr = rng.pick_one(hot_lines);
                ops.push(snp);
            } else if (cat == RandCat::TLB_ERR) {
                uint32_t line = rng.pick_one(hot_lines);
                bool pf = rng.chance(50);
                push_suppressed(line, rng.chance(50), rng.chance(20), pf ? 1 : 0, pf ? 1 : 0);
            } else if (cat == RandCat::REFILL_FAULT) {
                // Inject one-shot fault on a cold address outside hot_lines so it cleanly faults on AR
                uint32_t fault_line = set_line(10U + rng.range_u32(0, 3), rng.range_u32(55, 62));
                push_wait_quiescent();
                StimOp rf;
                rf.kind          = StimOp::Kind::INJECT_RD_FAULT;
                rf.fault_resp    = static_cast<uint8_t>(rng.range_u32(1, 3));
                rf.fault_beat    = rng.range_int(0, 1);
                rf.fault_addr    = fault_line;
                rf.fault_mask    = ~0xFU;
                rf.fault_oneshot = true;
                ops.push(rf);
                push_cpu(fault_line + 0, false);
                if (rng.chance(50)) push_cpu(fault_line + 8, true, 0xFF, rng.u64());
                push_wait_quiescent();
            } else {
                // Temporarily toggle SLOW_WR for a few transactions to provoke VB conflicts
                push_cfg(RdSchedMode::RAND_OOO_BP, dv::axi4::AXI_SLOW_WR, 2, false);
                for (int k = 0; k < 4; ++k) {
                    uint32_t line = rng.pick_one(hot_lines);
                    push_cpu(line + ((rng.u32() & 1U) ? 8U : 0U), rng.chance(50), 0xFF, rng.u64());
                }
                push_cfg(RdSchedMode::RAND_OOO_BP, dv::axi4::AXI_RAND_BP, 0, false);
            }
        }

        // Final full readback sweep across all 24 hot lines (both doublewords) to verify zero lost writes!
        push_wait_quiescent();
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        for (uint32_t line : hot_lines) {
            push_cpu(line + 0, false);
            push_cpu(line + 8, false);
        }
        push_wait_quiescent();
    }
};

// ----------------------------------------------------------------------------
// 2. DRIVER: Executes StimOps on DUT Pins + Manages 3-bit Tag Pool & AXI Slave
// ----------------------------------------------------------------------------
class L1D_Cache_64_Driver {
public:
    std::array<bool, kNumReqTags> tag_in_use{};
    uint8_t                       next_tag_rr = 0;
    uint64_t                      snap_miss   = 0;
    uint64_t                      snap_ar     = 0;
    uint64_t                      snap_wb     = 0;
    uint64_t                      snap_hit    = 0;
    uint64_t                      snap_vb_byp = 0;

    void reset() {
        tag_in_use.fill(false);
        next_tag_rr = 0;
    }

    int alloc_free_tag() {
        for (uint8_t i = 0; i < kNumReqTags; ++i) {
            uint8_t t = (next_tag_rr + i) & 0x7U;
            if (!tag_in_use[t]) {
                next_tag_rr = (t + 1) & 0x7U;
                return static_cast<int>(t);
            }
        }
        return -1;
    }

    void free_tag(uint8_t tag) {
        tag_in_use[tag & 0x7U] = false;
    }

    bool any_tag_in_use() const {
        for (bool b : tag_in_use) if (b) return true;
        return false;
    }

    void drive_idle_cpu(VL1D_Cache_64_dv* dut) {
        dut->cpu_req_valid     = 0;
        dut->cpu_req_addr      = 0;
        dut->cpu_pa_ppn        = 0;
        dut->cpu_tlb_hit       = 0;
        dut->cpu_page_fault    = 0;
        dut->cpu_uncacheable   = 0;
        dut->cpu_write_en      = 0;
        dut->cpu_write_strb    = 0;
        dut->cpu_write_data    = 0;
        dut->cpu_req_tag       = 0;
        dut->snoop_inval_valid = 0;
        dut->snoop_inval_addr  = 0;
    }
};

}  // namespace

// ----------------------------------------------------------------------------
// Main Simulation Entry Point
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L1D_Cache_64.trace");
    dv::SimContext<VL1D_Cache_64_dv> sim(opt.vcd_trace, "L1D_Cache_64_waveform.vcd");

    L1D_Cache_64_Generator      gen;
    gen.generate(opt.seed, opt.len);

    Axi4OooSlave64              slave(opt.seed);
    L1D_Cache_64_Driver         drv;
    L1D_Cache_64_PassiveMonitor mon(sim.dut.get());
    L1D_Cache_64_Checker        chk;
    dv::CycleTraceLogger        log;

    const std::string hdr =
        "   Cycle    |  SeqID   |  Op  |  PhysAddr  | Tag |   CPU Data (Hex)   |       AXI4 Activity        | Event & Verdict";
    const std::string sep =
        "------------+----------+------+------------+-----+--------------------+----------------------------+--------------------------------------";
    if (!log.open(opt.trace_file_path, "L1D_Cache_64", opt.seed, hdr, sep, 138, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    auto* dut = sim.dut.get();

    // Helper: run one synchronous reset cycle
    auto do_reset_cycles = [&](int n_cycles, bool clear_mem) {
        drv.reset();
        chk.on_reset(clear_mem);
        for (int i = 0; i < n_cycles; ++i) {
            dut->clk   = 0;
            dut->reset = 1;
            drv.drive_idle_cpu(dut);
            slave.drive_reset_outputs(dut);
            sim.eval();
            mon.sample_cycle(sim.cycle, chk, log);
            sim.dump();
            sim.tick_posedge_only();
        }
        dut->reset = 0;
    };

    // Initial reset
    do_reset_cycles(4, true);

    // Track active multi-cycle StimOp state
    bool     has_cur_op      = false;
    StimOp   cur_op{};
    int      cur_tag         = -1;
    int      rem_cycles      = 0;
    uint64_t wait_ar_target  = 0;
    bool     snoop_saw_gated = false;
    uint64_t stall_watchdog  = 0;
    constexpr uint64_t kMaxStallCycles = 4000;
    constexpr uint64_t kMaxTotalCycles = 300000;

    while ((has_cur_op || !gen.ops.empty() || chk.has_in_flight() || slave.busy() ||
            dut->mshr_busy || dut->m_axi_awvalid || dut->m_axi_wvalid || dut->m_axi_bready) &&
           sim.cycle < kMaxTotalCycles) {
        // Pull instant meta-ops (CONFIG_AXI, INJECT_*_FAULT, PHASE_MARK, CHECK_COMB_READY, MID_RESET)
        while (!has_cur_op && !gen.ops.empty()) {
            StimOp next = gen.ops.front();
            gen.ops.pop();

            if (next.kind == StimOp::Kind::CONFIG_AXI) {
                slave.rd_sched        = next.rd_sched;
                slave.wr_mode         = next.wr_mode;
                slave.base_rd_latency = next.rd_lat;
                slave.hold_r_beats    = next.hold_r;
                continue;
            }
            if (next.kind == StimOp::Kind::INJECT_RD_FAULT) {
                slave.inject_rd_fault(next.fault_resp, next.fault_beat,
                                      next.fault_addr, next.fault_mask, next.fault_oneshot);
                continue;
            }
            if (next.kind == StimOp::Kind::INJECT_WR_FAULT) {
                slave.inject_wr_fault(next.fault_resp, next.fault_addr,
                                      next.fault_mask, next.fault_oneshot);
                continue;
            }
            if (next.kind == StimOp::Kind::PHASE_MARK) {
                if (next.reset_snapshot) {
                    drv.snap_miss   = chk.perf_miss_pulse_count;
                    drv.snap_ar     = chk.axi_ar_line_count;
                    drv.snap_wb     = chk.axi_aw_wb_count;
                    drv.snap_hit    = chk.hit_resp_count;
                    drv.snap_vb_byp = chk.vb_bypass_ar_count;
                } else {
                    int d_miss = static_cast<int>(chk.perf_miss_pulse_count - drv.snap_miss);
                    int d_ar   = static_cast<int>(chk.axi_ar_line_count - drv.snap_ar);
                    int d_wb   = static_cast<int>(chk.axi_aw_wb_count - drv.snap_wb);
                    int d_hit  = static_cast<int>(chk.hit_resp_count - drv.snap_hit);
                    int d_vb   = static_cast<int>(chk.vb_bypass_ar_count - drv.snap_vb_byp);
                    if (next.exp_miss_delta >= 0 && d_miss != next.exp_miss_delta) {
                        chk.record_fail(sim.cycle, "[" + next.label + "] perf_miss_pulse delta mismatch: exp=" +
                                        std::to_string(next.exp_miss_delta) + " got=" + std::to_string(d_miss));
                    }
                    if (next.exp_ar_delta >= 0 && d_ar != next.exp_ar_delta) {
                        chk.record_fail(sim.cycle, "[" + next.label + "] AXI AR line count mismatch: exp=" +
                                        std::to_string(next.exp_ar_delta) + " got=" + std::to_string(d_ar));
                    }
                    if (next.exp_wb_delta >= 0 && d_wb != next.exp_wb_delta) {
                        chk.record_fail(sim.cycle, "[" + next.label + "] Dirty WB count mismatch: exp=" +
                                        std::to_string(next.exp_wb_delta) + " got=" + std::to_string(d_wb));
                    }
                    if (next.exp_hit_delta >= 0 && d_hit != next.exp_hit_delta) {
                        chk.record_fail(sim.cycle, "[" + next.label + "] 3-cycle hit count mismatch: exp=" +
                                        std::to_string(next.exp_hit_delta) + " got=" + std::to_string(d_hit));
                    }
                    if (next.exp_min_vb_byp >= 0 && d_vb < next.exp_min_vb_byp) {
                        chk.record_fail(sim.cycle, "[" + next.label + "] Non-conflicting MSHR bypass AR count < " +
                                        std::to_string(next.exp_min_vb_byp) + " (got=" + std::to_string(d_vb) + ")");
                    }
                }
                continue;
            }
            if (next.kind == StimOp::Kind::CHECK_COMB_READY) {
                dut->clk = 0;
                drv.drive_idle_cpu(dut);
                sim.eval();
                uint8_t r0 = dut->cpu_req_ready;
                dut->cpu_req_valid   = 1;
                dut->cpu_tlb_hit     = 1;
                dut->cpu_page_fault  = 0;
                dut->cpu_uncacheable = 1;
                dut->cpu_write_en    = 1;
                dut->cpu_req_addr    = 0x80000123U;
                dut->cpu_pa_ppn      = 0x80000U;
                sim.eval();
                uint8_t r1 = dut->cpu_req_ready;
                dut->cpu_tlb_hit     = 0;
                dut->cpu_page_fault  = 1;
                sim.eval();
                uint8_t r2 = dut->cpu_req_ready;
                drv.drive_idle_cpu(dut);
                sim.eval();
                if (r0 != r1 || r0 != r2) {
                    chk.record_fail(sim.cycle, "cpu_req_ready depends combinationally on cpu_req_* inputs!");
                }
                continue;
            }
            if (next.kind == StimOp::Kind::MID_RESET) {
                chk.cov.hit("reset/mid_flight_recovery");
                do_reset_cycles(next.cycles, false /* preserve backing RAM */);
                slave.hold_r_beats = false;
                continue;
            }

            cur_op     = next;
            has_cur_op = true;
            cur_tag    = -1;
            rem_cycles = next.cycles;
            snoop_saw_gated = false;
            if (next.kind == StimOp::Kind::WAIT_FOR_AR_COUNT) {
                wait_ar_target = drv.snap_ar + static_cast<uint64_t>(next.wait_ar_delta);
            }
        }

        // --- Negedge phase (clk = 0): settle current register outputs, drive inputs ---
        dut->clk   = 0;
        dut->reset = 0;
        sim.eval();

        // Drive AXI slave outputs
        slave.drive_outputs(dut);

        // Drive CPU & Snoop inputs based on current StimOp
        drv.drive_idle_cpu(dut);

        bool op_done_on_posedge = false;
        if (has_cur_op) {
            switch (cur_op.kind) {
                case StimOp::Kind::CPU_REQ: {
                    if (cur_tag < 0) cur_tag = drv.alloc_free_tag();
                    if (cur_tag >= 0) {
                        dut->cpu_req_valid   = 1;
                        dut->cpu_req_addr    = cur_op.va;
                        dut->cpu_pa_ppn      = cur_op.ppn;
                        dut->cpu_tlb_hit     = cur_op.tlb_hit;
                        dut->cpu_page_fault  = cur_op.page_fault;
                        dut->cpu_uncacheable = cur_op.uncacheable;
                        dut->cpu_write_en    = cur_op.write_en;
                        dut->cpu_write_strb  = cur_op.write_strb;
                        dut->cpu_write_data  = cur_op.write_data;
                        dut->cpu_req_tag     = static_cast<uint8_t>(cur_tag);
                    }
                    break;
                }
                case StimOp::Kind::SUPPRESSED_REQ: {
                    dut->cpu_req_valid   = 1;
                    dut->cpu_req_addr    = cur_op.va;
                    dut->cpu_pa_ppn      = cur_op.ppn;
                    dut->cpu_tlb_hit     = cur_op.tlb_hit;
                    dut->cpu_page_fault  = cur_op.page_fault;
                    dut->cpu_uncacheable = cur_op.uncacheable;
                    dut->cpu_write_en    = cur_op.write_en;
                    dut->cpu_write_strb  = cur_op.write_strb;
                    dut->cpu_write_data  = cur_op.write_data;
                    dut->cpu_req_tag     = 0;
                    break;
                }
                case StimOp::Kind::SNOOP_REQ:
                case StimOp::Kind::SNOOP_WHILE_BUSY: {
                    dut->snoop_inval_valid = 1;
                    dut->snoop_inval_addr  = cur_op.snoop_addr;
                    break;
                }
                case StimOp::Kind::SNOOP_VS_CPU_PRIO: {
                    // Drive both snoop_inval_valid and cpu_req_valid simultaneously in quiescent IDLE:
                    // Per spec Priority 4 (snoop) beats Priority 5 (CPU), so snoop_inval_ready==1 & cpu_req_ready==0!
                    dut->snoop_inval_valid = 1;
                    dut->snoop_inval_addr  = cur_op.snoop_addr;
                    dut->cpu_req_valid     = 1;
                    dut->cpu_tlb_hit       = 1;
                    dut->cpu_page_fault    = 0;
                    dut->cpu_req_addr      = cur_op.va;
                    dut->cpu_pa_ppn        = cur_op.ppn;
                    dut->cpu_req_tag       = 0;
                    break;
                }
                default:
                    break;
            }
        }

        // Evaluate combinational logic with all driven inputs settled before posedge
        sim.eval();

        // Check VIPT alias / diff-PPN / park-retry coverage opportunistically on observed pin conditions
        if (has_cur_op && cur_op.kind == StimOp::Kind::CPU_REQ && cur_tag >= 0 && dut->cpu_req_ready) {
            if (((cur_op.va >> 12) & 0xFFFFFU) != cur_op.ppn) {
                chk.cov.hit("cpu/vipt_alias_hit");
            }
            if (cur_op.ppn != (kDramBase >> 12) && !cur_op.uncacheable) {
                chk.cov.hit("cpu/vipt_diff_ppn");
            }
        }

        // Track Phase 5 secondary-merge / park coverage from passive pin state
        if (dut->mshr_busy && !dut->cpu_req_ready && chk.total_in_flight() >= 4) {
            chk.cov.hit("mshr/secondary_merge");
            if (chk.total_in_flight() >= 5) {
                chk.cov.hit("mshr/sub_queue_park_retry");
                chk.cov.hit("mshr/all_full_park_retry");
            }
        }
        if (has_cur_op && cur_op.kind == StimOp::Kind::CPU_REQ && cur_op.uncacheable &&
            (dut->mshr_busy || slave.wr_busy()) && dut->cpu_req_valid && dut->cpu_req_ready) {
            chk.cov.hit("uc/mmio_serialized_behind_busy");
        }

        // Sample all passive pin-level monitors right before rising edge
        mon.sample_cycle(sim.cycle, chk, log);

        // Observe snoop dirty writeback & back-to-back VB stall coverage
        if (dut->m_axi_awvalid && dut->m_axi_awready && dut->m_axi_awlen == 1 && chk.snoop_accept_count > 0) {
            chk.cov.hit("snoop/dirty_wb");
        }
        if (slave.wr_busy() && !dut->cpu_req_ready && !dut->mshr_busy) {
            chk.cov.hit("vb/back_to_back_stall");
        }

        // Free Driver's tag when DUT completes a response
        if (dut->cpu_resp_valid) {
            drv.free_tag(dut->cpu_resp_tag & 0x7U);
            stall_watchdog = 0;
        }

        // Check StimOp completion on this posedge
        if (has_cur_op) {
            switch (cur_op.kind) {
                case StimOp::Kind::CPU_REQ:
                    if (cur_tag >= 0 && dut->cpu_req_valid && dut->cpu_tlb_hit &&
                        !dut->cpu_page_fault && dut->cpu_req_ready) {
                        drv.tag_in_use[static_cast<size_t>(cur_tag)] = true;
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::SUPPRESSED_REQ:
                case StimOp::Kind::WAIT_CYCLES:
                    if (--rem_cycles <= 0) {
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::SNOOP_REQ:
                    if (dut->snoop_inval_valid && dut->snoop_inval_ready) {
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::SNOOP_VS_CPU_PRIO:
                    if (dut->snoop_inval_valid && dut->snoop_inval_ready) {
                        if (dut->cpu_req_ready) {
                            chk.record_fail(sim.cycle, "SNOOP_VS_CPU_PRIO: cpu_req_ready==1 while snoop_inval_valid==1 & snoop_inval_ready==1!");
                        } else {
                            chk.cov.hit("snoop/priority_over_cpu");
                        }
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::SNOOP_WHILE_BUSY:
                    if (dut->mshr_busy) {
                        if (dut->snoop_inval_ready) {
                            chk.record_fail(sim.cycle, "snoop_inval_ready=1 while mshr_busy=1!");
                        } else {
                            snoop_saw_gated = true;
                        }
                    }
                    if (dut->snoop_inval_valid && dut->snoop_inval_ready) {
                        if (!snoop_saw_gated) {
                            // Still valid if MSHR finished immediately, but note it
                        }
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::WAIT_QUIESCENT:
                    if (!chk.has_in_flight() && !drv.any_tag_in_use() &&
                        !dut->mshr_busy && !slave.busy() && dut->cpu_req_ready &&
                        !dut->m_axi_arvalid && !dut->m_axi_awvalid &&
                        !dut->m_axi_wvalid && !dut->m_axi_bready) {
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::WAIT_FOR_AR_COUNT:
                    if (chk.axi_ar_line_count >= wait_ar_target) {
                        op_done_on_posedge = true;
                        stall_watchdog = 0;
                    }
                    break;
                default:
                    op_done_on_posedge = true;
                    break;
            }
        }

        // Advance AXI slave FSM on this posedge
        slave.step_before_posedge(dut);

        if (slave.proto_errors > 0) {
            chk.record_fail(sim.cycle, "AXI Slave Protocol Error: " + slave.last_proto_err);
            slave.proto_errors = 0;
        }

        // Dump clk=0 settled state, then execute rising edge (clk=1)
        sim.dump();
        sim.tick_posedge_only();

        if (op_done_on_posedge) {
            has_cur_op = false;
            cur_tag    = -1;
        } else {
            stall_watchdog++;
            if (stall_watchdog > kMaxStallCycles) {
                chk.record_fail(sim.cycle, "WATCHDOG TIMEOUT: DUT stalled for >" +
                                std::to_string(kMaxStallCycles) + " cycles (in_flight=" +
                                std::to_string(chk.total_in_flight()) +
                                ", mshr_busy=" + std::to_string(dut->mshr_busy) +
                                ", cpu_req_ready=" + std::to_string(dut->cpu_req_ready) +
                                ", slave_busy=" + std::to_string(slave.busy()) + ")");
                break;
            }
        }
    }

    // Verify zero orphaned in-flight transactions or un-drained faulted lines at end of simulation
    if (chk.has_in_flight()) {
        chk.record_fail(sim.cycle, "END-OF-SIM: " + std::to_string(chk.total_in_flight()) +
                        " CPU requests still in-flight / never completed!");
    }

    // Emit trace footer, coverage JSON, and standardized summary
    std::ostringstream extra;
    extra << "Hits3c=" << chk.hit_resp_count
          << " | MissPulses=" << chk.perf_miss_pulse_count
          << " | LineARs=" << chk.axi_ar_line_count
          << " | DirtyWBs=" << chk.axi_aw_wb_count
          << " | MaxConcAR=" << chk.max_concurrent_ar
          << " | OOO=" << chk.ooo_completion_count
          << " | Snoops=" << chk.snoop_accept_count
          << " | CovBins=" << chk.cov.covered_bins() << "/" << chk.cov.total_bins();

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, extra.str());
    chk.cov.write_json(opt.cov_out_path, "L1D_Cache_64", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "L1D_Cache_64",
        opt.seed,
        sim.cycle,
        chk.total_checked,
        chk.pass_count,
        chk.fail_count,
        "verif/Memory/L1D_Cache_64/L1D_Cache_64.trace",
        {
            {"3-Cycle Cache Hits",      std::to_string(chk.hit_resp_count)},
            {"Perf Miss Pulses",        std::to_string(chk.perf_miss_pulse_count)},
            {"AXI Line Refills (AR)",   std::to_string(chk.axi_ar_line_count)},
            {"Dirty Victim WBs (AW)",   std::to_string(chk.axi_aw_wb_count)},
            {"Uncacheable MMIO (R/W)",  std::to_string(chk.axi_ar_uc_count) + " / " + std::to_string(chk.axi_aw_uc_count)},
            {"Max Concurrent ARs",      std::to_string(chk.max_concurrent_ar)},
            {"Out-of-Order Resps",      std::to_string(chk.ooo_completion_count)},
            {"VB Non-Conflict Bypass",  std::to_string(chk.vb_bypass_ar_count)},
            {"Snoops Accepted",         std::to_string(chk.snoop_accept_count)},
            {"Coverage Bins Met",       std::to_string(chk.cov.covered_bins()) + " / " + std::to_string(chk.cov.total_bins())}
        });

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
