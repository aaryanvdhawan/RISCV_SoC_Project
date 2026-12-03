// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1D_Cache_64 (Memory)
// Location: verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Memory/L1D_Cache_64.json
//   - docs/RTL_Documentation.pdf
//
// Architecture:
//   1. L1D_Cache_64_Generator  : Directed, victim-buffer, coherency & seeded random ops
//   2. L1D_Cache_64_Driver     : Assigns Sequence ID (seq_id), drives CPU & AXI4 RAM
//   3. L1D_Cache_64_InMonitor  : Passive pin-level observer of CPU inputs -> Checker & .trace
//   4. L1D_Cache_64_OutMonitor : Passive pin-level observer of CPU/AXI outputs -> Checker & .trace
//   5. L1D_Cache_64_Checker    : Byte-accurate golden memory, latency, AXI4 & coherency checker
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VL1D_Cache_64_dv.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// ============================================================================
// Helper: Deterministic Initial Backing Memory Pattern
// ============================================================================
static uint8_t default_mem_byte(uint32_t byte_addr) {
    uint32_t h = byte_addr ^ (byte_addr >> 7) ^ (byte_addr >> 13);
    return static_cast<uint8_t>((h * 0x5DU + 0xA3U) & 0xFFU);
}

// ============================================================================
// AXI4 Responder Backpressure Profile
// ============================================================================
enum AxiMode : uint8_t {
    AXI_FAST    = 0,  // 0 wait states on all 5 AXI4 channels (AR/R/AW/W/B)
    AXI_SLOW_WR = 1,  // 0 wait states on AR/R; slow AW/W/B (~15c) to stress decoupled VB
    AXI_RAND_BP = 2   // Randomized wait states across all 5 AXI4 channels
};

// ============================================================================
// Transaction Definitions (Keyed by Sequence ID `seq_id`)
// ============================================================================
struct L1D_InTx {
    uint64_t    seq_id = 0;         // Assigned by Driver / InMonitor when issued
    uint64_t    start_cycle = 0;    // Cycle when request was first driven
    uint8_t     req_valid = 0;
    uint8_t     write_en = 0;       // 0 = Load, 1 = Store
    uint32_t    addr = 0;           // 32-bit byte address
    uint8_t     write_strb = 0;     // 8-bit byte lane mask
    uint64_t    write_data = 0;     // 64-bit store data
    AxiMode     axi_mode = AXI_FAST;
    std::string tag;                // Human-readable test description
};

struct L1D_OutTx {
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint64_t read_data = 0;
    uint8_t  stall = 0;
    bool     saw_axi_ar = false;
    bool     saw_ar_wait = false;
    bool     saw_r_wait = false;
    bool     saw_vb_started = false;
    bool     vb_busy_at_launch = false;
    bool     completed_during_vb = false;
};

// ============================================================================
// 1. GENERATOR: Directed, Victim-Buffer, Coherency & Seeded Random Ops
// ============================================================================
class L1D_Cache_64_Generator {
public:
    std::queue<L1D_InTx> stimulus_queue;

    void push_load(uint32_t addr, const std::string& tag, AxiMode mode = AXI_FAST) {
        L1D_InTx tx;
        tx.req_valid  = 1;
        tx.write_en   = 0;
        tx.addr       = addr;
        tx.write_strb = 0;
        tx.write_data = 0;
        tx.axi_mode   = mode;
        tx.tag        = tag;
        stimulus_queue.push(tx);
    }

    void push_store(uint32_t addr, uint8_t strb, uint64_t data,
                    const std::string& tag, AxiMode mode = AXI_FAST) {
        L1D_InTx tx;
        tx.req_valid  = 1;
        tx.write_en   = 1;
        tx.addr       = addr;
        tx.write_strb = strb;
        tx.write_data = data;
        tx.axi_mode   = mode;
        tx.tag        = tag;
        stimulus_queue.push(tx);
    }

    void push_idle(const std::string& tag = "Idle bubble", AxiMode mode = AXI_FAST) {
        L1D_InTx tx;
        tx.req_valid = 0;
        tx.axi_mode  = mode;
        tx.tag       = tag;
        stimulus_queue.push(tx);
    }

    void generate_all(uint32_t seed) {
        // --- A. Cold Read Miss & Back-to-Back Synchronous Load Hits (Set 0) ---
        push_load(0x80000000U, "Cold Read Miss: Set 0, Way 0, Word 0 (7c)");
        push_load(0x80000000U, "Warm Read Hit:  Set 0, Word 0 (2c sync hit)");
        push_load(0x80000008U, "Warm Read Hit:  Set 0, Word 1 in same 16B line (2c)");
        push_load(0x80000000U, "Back-to-Back Read Hit: Set 0, Word 0 (READ_RESP->IDLE->READ_RESP)");

        // --- B. Byte, Halfword, Word, and Doubleword Store Hits + Turnaround Readback ---
        push_store(0x80000000U, 0xFFU, 0x1122334455667788ULL, "Store Hit SD (strb=0xFF, 1c) @ 0x80000000");
        push_load(0x80000000U,  "Store->Load Hit Turnaround after SD @ 0x80000000");

        push_store(0x80000000U, 0x01U, 0x00000000000000AAULL, "Load->Store Hit Turnaround SB byte 0 (strb=0x01)");
        push_store(0x80000000U, 0x80U, 0xBB00000000000000ULL, "Back-to-Back Store Hit SB byte 7 (strb=0x80)");
        push_load(0x80000000U,  "Readback after SB byte 0 & byte 7");

        push_store(0x80000000U, 0x0CU, 0x00000000DEAD0000ULL, "Store Hit SH bytes 2..3 (strb=0x0C)");
        push_store(0x80000000U, 0xF0U, 0xCAFEBABE00000000ULL, "Store Hit SW upper word (strb=0xF0)");
        push_store(0x80000000U, 0x00U, 0xFFFFFFFFFFFFFFFFULL, "Store Hit zero strobe (strb=0x00, no-op mask)");
        push_load(0x80000000U,  "Readback after SH, SW & zero-strb @ 0x80000000");

        push_store(0x80000008U, 0x0FU, 0x0000000012345678ULL, "Store Hit SW lower word @ 0x80000008 (Word 1)");
        push_load(0x80000008U,  "Readback Word 1 @ 0x80000008");

        push_idle("Inter-phase idle bubble");

        // --- C. Cold Write Miss (Write-Allocate + Partial Byte Strobe) ---
        push_store(0x80000100U, 0x0FU, 0xAAAAAAAA55AA55AAULL, "Cold Write Miss (Write-Allocate, strb=0x0F, 6c)");
        push_load(0x80000100U,  "Readback Write-Allocated line Word 0 @ 0x80000100");
        push_load(0x80000108U,  "Readback Write-Allocated line Word 1 @ 0x80000108");

        // --- D. 4-Way PLRU Fill, Overlapped Dirty Eviction (9c/10c @ 0-Wait), & Re-Read (Set 5) ---
        // SETS=64, Line=16B -> Set stride = 64 * 16 = 0x400 (1024 bytes).
        const uint32_t set5_base = 0x80000050U;
        for (uint32_t way = 0; way < 4; ++way) {
            uint32_t addr_w0 = set5_base + way * 0x400U;
            uint32_t addr_w1 = addr_w0 + 8U;
            uint64_t pat0 = 0xA000000000000000ULL | (uint64_t(way) << 32) | 0x1111U;
            uint64_t pat1 = 0xB000000000000000ULL | (uint64_t(way) << 32) | 0x2222U;
            std::ostringstream oss0, oss1;
            oss0 << "Set 5 Fill & Dirty Way " << way << " W0 (@0x" << std::hex << addr_w0 << ")";
            oss1 << "Set 5 Dirty Way " << way << " W1 (@0x" << std::hex << addr_w1 << ")";
            push_store(addr_w0, 0xFFU, pat0, oss0.str(), AXI_FAST);
            push_store(addr_w1, 0xFFU, pat1, oss1.str(), AXI_FAST);
        }

        // 5th conflicting tag via STORE (9c dirty store miss with overlapped VB+AR)
        // 6th conflicting tag via LOAD  (10c dirty load miss with overlapped VB+AR)
        push_store(set5_base + 4 * 0x400U, 0xFFU, 0xC000000400009999ULL,
                   "Set 5 Tag #4 STORE (Dirty VB Capture + Overlapped AR/AW, 9c)", AXI_FAST);
        push_load(set5_base + 5 * 0x400U,
                  "Set 5 Tag #5 LOAD  (Dirty VB Capture + Overlapped AR/AW, 10c)", AXI_FAST);

        // Re-read all 6 conflicting tags in Set 5 (verifies dirty lines reached AXI RAM)
        for (uint32_t t = 0; t < 6; ++t) {
            uint32_t addr_w0 = set5_base + t * 0x400U;
            uint32_t addr_w1 = addr_w0 + 8U;
            std::ostringstream oss0, oss1;
            oss0 << "Set 5 Verify Tag #" << t << " W0 (@0x" << std::hex << addr_w0 << ")";
            oss1 << "Set 5 Verify Tag #" << t << " W1 (@0x" << std::hex << addr_w1 << ")";
            push_load(addr_w0, oss0.str(), AXI_FAST);
            push_load(addr_w1, oss1.str(), AXI_FAST);
        }

        // --- E. Decoupled Background Victim Drain + Concurrent CPU Hits (dcache_stall=0) ---
        // Set 6 (0x60): fill & dirty 4 ways fast, then evict with slow AXI write channel (fast AR/R)
        // so the dirty miss completes in 10c while AW/W/B continues draining in the background,
        // and immediately issue Store Hits (1c) and Load Hits (2c) during AW/W/B drain!
        const uint32_t set6_base = 0x80000060U;
        for (uint32_t way = 0; way < 4; ++way) {
            uint32_t addr_w0 = set6_base + way * 0x400U;
            uint32_t addr_w1 = addr_w0 + 8U;
            push_store(addr_w0, 0xFFU, 0x5600000000000000ULL | (uint64_t(way) << 16) | 0x0001ULL,
                       "Set 6 Fill Dirty W0", AXI_FAST);
            push_store(addr_w1, 0xFFU, 0x5600000000000000ULL | (uint64_t(way) << 16) | 0x0002ULL,
                       "Set 6 Fill Dirty W1", AXI_FAST);
        }
        // Evict Way 0 into victim buffer with AXI_SLOW_WR (AR/R still 0-wait -> 10c!)
        push_load(set6_base + 4 * 0x400U,
                  "Set 6 Tag #4 LOAD (Dirty Miss, Slow VB Drain, 10c Decoupled)", AXI_SLOW_WR);
        // Concurrent CPU Hits while AW/W/B drains in background
        push_store(set6_base + 4 * 0x400U, 0xFFU, 0x1111222233334444ULL,
                   "Concurrent Store Hit (1c) during background VB drain", AXI_SLOW_WR);
        push_load(set6_base + 4 * 0x400U,
                  "Concurrent Load Hit  (2c) during background VB drain", AXI_SLOW_WR);
        push_store(set6_base + 4 * 0x400U + 8U, 0xF0U, 0xFEEDFACE00000000ULL,
                   "Concurrent Store Hit W1 (1c) during background VB drain", AXI_SLOW_WR);
        push_load(set6_base + 4 * 0x400U + 8U,
                  "Concurrent Load Hit  W1 (2c) during background VB drain", AXI_SLOW_WR);
        push_load(0x80000000U,
                  "Concurrent Load Hit Set 0 (2c) during background VB drain", AXI_SLOW_WR);
        // Verify all 5 tags in Set 6 (including slow-drained dirty Tag 0)
        for (uint32_t t = 0; t < 5; ++t) {
            push_load(set6_base + t * 0x400U,      "Set 6 Verify Tag W0", AXI_FAST);
            push_load(set6_base + t * 0x400U + 8U, "Set 6 Verify Tag W1", AXI_FAST);
        }

        // --- F. Victim Buffer Full Stall (Back-to-Back Dirty Misses Waiting in VB_CAP_0) ---
        // Set 7 (0x70): fill & dirty 4 ways fast, then trigger 3 consecutive dirty misses with AXI_SLOW_WR
        // so misses #2 and #3 stall in VB_CAP_0 until prior dirty victim finishes B handshake.
        const uint32_t set7_base = 0x80000070U;
        for (uint32_t way = 0; way < 4; ++way) {
            uint32_t addr_w0 = set7_base + way * 0x400U;
            uint32_t addr_w1 = addr_w0 + 8U;
            push_store(addr_w0, 0xFFU, 0x5700000000000000ULL | (uint64_t(way) << 16) | 0xAAA0ULL,
                       "Set 7 Fill Dirty W0", AXI_FAST);
            push_store(addr_w1, 0xFFU, 0x5700000000000000ULL | (uint64_t(way) << 16) | 0xBBB0ULL,
                       "Set 7 Fill Dirty W1", AXI_FAST);
        }
        push_store(set7_base + 4 * 0x400U, 0xFFU, 0x570400000000CAFEULL,
                   "Set 7 Tag #4 Dirty Store Miss #1 (fills VB, slow drain)", AXI_SLOW_WR);
        push_load(set7_base + 5 * 0x400U,
                  "Set 7 Tag #5 Dirty Load Miss #2 (must wait in VB_CAP_0)", AXI_SLOW_WR);
        push_store(set7_base + 6 * 0x400U, 0xFFU, 0x570600000000BABEULL,
                   "Set 7 Tag #6 Dirty Store Miss #3 (must wait in VB_CAP_0)", AXI_SLOW_WR);
        // Verify all 7 tags in Set 7 (ensuring every queued dirty victim committed intact)
        for (uint32_t t = 0; t < 7; ++t) {
            push_load(set7_base + t * 0x400U,      "Set 7 Verify Tag W0", AXI_FAST);
            push_load(set7_base + t * 0x400U + 8U, "Set 7 Verify Tag W1", AXI_FAST);
        }

        // --- G. Same-Address Victim Buffer Coherency Guard (`vb_addr_conflict`) ---
        // Subtest G1: Load re-fetch of exact line currently draining in victim buffer!
        // Set 8 (0x80): Way 0 (Tag 0) is DIRTY; Ways 1..3 (Tags 1..3) are CLEAN.
        // Tag 4 LOAD misses, evicts dirty Tag 0 into VB (slow drain), and allocates Tag 4 (CLEAN).
        // Immediate LOAD to Tag 0 misses, picks a CLEAN victim -> enters AXI_AR_START while
        // vb_state != VB_IDLE and vb_addr == 0x80000080 -> MUST stall m_axi_arvalid until B completes!
        const uint32_t set8_base = 0x80000080U;
        push_store(set8_base + 0 * 0x400U,      0xFFU, 0xD1A1C0DE00008001ULL, "Set 8 Tag 0 Dirty W0", AXI_FAST);
        push_store(set8_base + 0 * 0x400U + 8U, 0xFFU, 0xD1A2C0DE00008002ULL, "Set 8 Tag 0 Dirty W1", AXI_FAST);
        push_load(set8_base + 1 * 0x400U, "Set 8 Tag 1 Clean Fill", AXI_FAST);
        push_load(set8_base + 2 * 0x400U, "Set 8 Tag 2 Clean Fill", AXI_FAST);
        push_load(set8_base + 3 * 0x400U, "Set 8 Tag 3 Clean Fill", AXI_FAST);
        // Evict dirty Tag 0 into VB with slow AW/W/B drain; Tag 4 finishes AR/R quickly (10c)
        push_load(set8_base + 4 * 0x400U,
                  "Set 8 Tag 4 LOAD (Evicts Dirty Tag 0 into Slow VB)", AXI_SLOW_WR);
        // Immediately re-fetch Tag 0 (exact vb_addr!) -> triggers vb_addr_conflict in AXI_AR_START
        push_load(set8_base + 0 * 0x400U,
                  "Set 8 Tag 0 LOAD Re-Fetch (vb_addr_conflict Coherency Hazard!)", AXI_SLOW_WR);
        push_load(set8_base + 0 * 0x400U + 8U,
                  "Set 8 Tag 0 W1 Verify after vb_addr_conflict", AXI_FAST);

        // Subtest G2: Partial-strobe Store (Write-Allocate) re-fetch of exact in-flight victim!
        const uint32_t set9_base = 0x80000090U;
        push_store(set9_base + 0 * 0x400U,      0xFFU, 0xE2B1C0DE11119001ULL, "Set 9 Tag 0 Dirty W0", AXI_FAST);
        push_store(set9_base + 0 * 0x400U + 8U, 0xFFU, 0xE2B2C0DE22229002ULL, "Set 9 Tag 0 Dirty W1", AXI_FAST);
        push_load(set9_base + 1 * 0x400U, "Set 9 Tag 1 Clean Fill", AXI_FAST);
        push_load(set9_base + 2 * 0x400U, "Set 9 Tag 2 Clean Fill", AXI_FAST);
        push_load(set9_base + 3 * 0x400U, "Set 9 Tag 3 Clean Fill", AXI_FAST);
        push_load(set9_base + 4 * 0x400U,
                  "Set 9 Tag 4 LOAD (Evicts Dirty Tag 0 into Slow VB)", AXI_SLOW_WR);
        push_store(set9_base + 0 * 0x400U, 0x0FU, 0xFFFFFFFFDEADBEEFULL,
                   "Set 9 Tag 0 Partial STORE Re-Fetch (vb_addr_conflict Write-Alloc!)", AXI_SLOW_WR);
        push_load(set9_base + 0 * 0x400U,
                  "Set 9 Tag 0 W0 Verify merged dirty+store bytes", AXI_FAST);
        push_load(set9_base + 0 * 0x400U + 8U,
                  "Set 9 Tag 0 W1 Verify preserved dirty bytes", AXI_FAST);

        // --- H. Set Boundary Check (Set 63 = 0x3F0) ---
        push_store(0x800003F0U, 0xFFU, 0xFEEDC0DE12345678ULL, "Set 63 (Max Index) Store W0", AXI_FAST);
        push_store(0x800003F8U, 0xFFU, 0x87654321CAFEBABEULL, "Set 63 (Max Index) Store W1", AXI_FAST);
        push_load(0x800003F0U,  "Set 63 Readback W0", AXI_FAST);
        push_load(0x800003F8U,  "Set 63 Readback W1", AXI_FAST);

        // --- I. Seeded Constrained-Random Load/Store Stress (FAST + SLOW_WR + RAND_BP) ---
        // Constrain addresses to 4 target sets (10, 20, 30, 40) x 6 competing tags so random
        // traffic exercises hits, clean refills, overlapped dirty evictions, VB full stalls,
        // concurrent hits during VB drain, and random vb_addr_conflict hazards.
        std::mt19937 rng(seed);
        const uint32_t rand_sets[4] = {10, 20, 30, 40};
        const uint8_t  valid_strbs[8] = {0x01U, 0x02U, 0x03U, 0x0CU, 0x0FU, 0xF0U, 0xFFU, 0x5AU};

        for (int i = 0; i < 160; ++i) {
            uint32_t s = rand_sets[rng() % 4];
            uint32_t tag_idx = rng() % 6;
            uint32_t word_sel = (rng() % 2) * 8U;
            uint32_t addr = 0x80000000U + (tag_idx * 0x400U) + (s * 16U) + word_sel;
            bool is_store = (rng() % 2 == 1);

            AxiMode mode = AXI_FAST;
            if (i >= 40 && i < 80) {
                mode = AXI_SLOW_WR;
            } else if (i >= 80) {
                mode = AXI_RAND_BP;
            }

            if (is_store) {
                uint8_t strb = valid_strbs[rng() % 8];
                uint64_t wdata = (uint64_t(rng()) << 32) | uint64_t(rng());
                std::ostringstream oss;
                oss << "Random[" << i << "] STORE set=" << s << " tag=" << tag_idx
                    << " strb=0x" << std::hex << int(strb);
                push_store(addr, strb, wdata, oss.str(), mode);
            } else {
                std::ostringstream oss;
                oss << "Random[" << i << "] LOAD  set=" << s << " tag=" << tag_idx;
                push_load(addr, oss.str(), mode);
            }

            if (i % 23 == 0) {
                push_idle("Random inter-request idle cycle", mode);
            }
        }
    }

    bool has_next() const { return !stimulus_queue.empty(); }
    L1D_InTx next() {
        L1D_InTx tx = stimulus_queue.front();
        stimulus_queue.pop();
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD: Golden Memory, Latency, AXI4 & Coherency Checker
// ============================================================================
class L1D_Cache_64_Checker {
public:
    std::map<uint32_t, uint8_t> golden_mem;
    std::map<uint64_t, L1D_InTx> active_tx;

    int total_checked = 0;
    int load_checked  = 0;
    int store_checked = 0;
    int load_hits     = 0;
    int store_hits    = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int axi_ar_bursts = 0;
    int axi_aw_bursts = 0;
    int axi_b_resps   = 0;

    // Victim-buffer & concurrency coverage counters
    int axi_overlap_cycles   = 0;
    int hits_during_vb_drain = 0;
    int vb_full_stalls       = 0;
    int vb_conflict_resolved = 0;

    // Pin-level AXI4 protocol & victim-buffer state trackers
    int      axi_w_beat_idx    = 0;
    bool     vb_in_flight      = false;
    bool     vb_aw_done        = false;
    uint32_t vb_in_flight_addr = 0;

    bool     prev_arvalid = false;
    uint32_t prev_araddr  = 0;
    bool     prev_awvalid = false;
    uint32_t prev_awaddr  = 0;
    bool     prev_wvalid  = false;
    uint64_t prev_wdata   = 0;
    uint8_t  prev_wstrb   = 0;
    uint8_t  prev_wlast   = 0;

    uint64_t conflict_pending_seq  = 0;
    uint32_t conflict_pending_addr = 0;

    uint8_t read_golden_byte(uint32_t byte_addr) const {
        auto it = golden_mem.find(byte_addr);
        if (it != golden_mem.end()) return it->second;
        return default_mem_byte(byte_addr);
    }

    uint64_t read_golden_word64(uint32_t addr) const {
        uint32_t base = addr & ~0x7U;
        uint64_t word = 0;
        for (int b = 0; b < 8; ++b) {
            word |= (uint64_t(read_golden_byte(base + b)) << (b * 8));
        }
        return word;
    }

    void write_golden_word64(uint32_t addr, uint8_t strb, uint64_t data) {
        uint32_t base = addr & ~0x7U;
        for (int b = 0; b < 8; ++b) {
            if ((strb >> b) & 1U) {
                golden_mem[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFULL);
            }
        }
    }

    void write_input(const L1D_InTx& in_tx) {
        active_tx[in_tx.seq_id] = in_tx;
    }

    // Check AXI4, CPU output & victim-buffer coherency invariants on every cycle.
    // Returns true if a new background victim writeback (VB_AW_START) began on this cycle.
    bool check_cycle_invariants(const VL1D_Cache_64_dv* dut, const L1D_InTx& in_s, uint64_t cycle) {
        if (dut->reset) {
            axi_w_beat_idx = 0;
            vb_in_flight = false;
            vb_aw_done = false;
            vb_in_flight_addr = 0;
            prev_arvalid = false;
            prev_awvalid = false;
            prev_wvalid = false;
            conflict_pending_seq = 0;
            return false;
        }

        bool vb_started_now = false;

        // 1. Track 1-entry victim buffer writeback lifecycle from AWVALID..B handshake
        if (dut->m_axi_awvalid) {
            if ((dut->m_axi_awaddr & 0xFU) != 0 || dut->m_axi_awlen != 1 ||
                dut->m_axi_awsize != 3 || dut->m_axi_awburst != 1) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle << ": Invalid AW burst params "
                          << "(addr=0x" << std::hex << dut->m_axi_awaddr << std::dec
                          << " len=" << int(dut->m_axi_awlen)
                          << " size=" << int(dut->m_axi_awsize)
                          << " burst=" << int(dut->m_axi_awburst) << ")\n";
            }
            if (vb_aw_done) {
                fail_count++;
                std::cerr << "[VB-PROTOCOL-FAIL] Cycle " << cycle
                          << ": m_axi_awvalid re-asserted before previous writeback B handshake!\n";
            }
            if (!vb_in_flight) {
                vb_in_flight = true;
                vb_in_flight_addr = dut->m_axi_awaddr;
                vb_started_now = true;
            }
            if (prev_awvalid && dut->m_axi_awaddr != prev_awaddr) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                          << ": m_axi_awaddr changed while m_axi_awvalid waited for m_axi_awready!\n";
            }
        } else if (prev_awvalid) {
            fail_count++;
            std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                      << ": m_axi_awvalid deasserted before m_axi_awready handshake!\n";
        }

        // 2. Spec: cpu_read_data driven from sram_dout[hit_way_reg] in READ_RESP (zero in other states).
        if (dut->dcache_stall || !dut->cpu_req_valid || dut->cpu_write_en) {
            if (dut->cpu_read_data != 0) {
                fail_count++;
                std::cerr << "[CPU-PROTOCOL-FAIL] Cycle " << cycle
                          << ": cpu_read_data non-zero outside READ_RESP (got=0x"
                          << std::hex << dut->cpu_read_data << std::dec
                          << " stall=" << int(dut->dcache_stall)
                          << " req_valid=" << int(dut->cpu_req_valid)
                          << " write_en=" << int(dut->cpu_write_en) << ")\n";
            }
        }

        // 3. Spec: dcache_stall MUST be asserted (1) in demand-refill AXI states (AXI_AR_START, AXI_R_WAIT).
        //    Note: Background victim writeback (AW/W/B) is decoupled and may drain while dcache_stall == 0!
        if ((dut->m_axi_arvalid || dut->m_axi_rready) && !dut->dcache_stall) {
            fail_count++;
            std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                      << ": dcache_stall deasserted while AXI4 demand read refill (AR/R) is active!\n";
        }

        // 4. AXI4 AR burst parameters & stability
        if (dut->m_axi_arvalid) {
            if ((dut->m_axi_araddr & 0xFU) != 0 || dut->m_axi_arlen != 1 ||
                dut->m_axi_arsize != 3 || dut->m_axi_arburst != 1) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle << ": Invalid AR burst params "
                          << "(addr=0x" << std::hex << dut->m_axi_araddr << std::dec
                          << " len=" << int(dut->m_axi_arlen)
                          << " size=" << int(dut->m_axi_arsize)
                          << " burst=" << int(dut->m_axi_arburst) << ")\n";
            }
            if (prev_arvalid && dut->m_axi_araddr != prev_araddr) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                          << ": m_axi_araddr changed while m_axi_arvalid waited for m_axi_arready!\n";
            }
        } else if (prev_arvalid) {
            fail_count++;
            std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                      << ": m_axi_arvalid deasserted before m_axi_arready handshake!\n";
        }

        // 5. Spec: Same-address victim buffer coherency guard (`vb_addr_conflict`)
        //    m_axi_arvalid MUST remain low whenever vb_state != VB_IDLE and vb_addr == m_axi_araddr
        //    until m_axi_bvalid completes!
        if (vb_in_flight && dut->m_axi_arvalid && dut->m_axi_araddr == vb_in_flight_addr) {
            fail_count++;
            std::cerr << "[AXI-COHERENCY-FAIL] Cycle " << cycle
                      << ": m_axi_arvalid asserted for line 0x" << std::hex << dut->m_axi_araddr
                      << std::dec << " while dirty victim writeback to same line is still in flight!\n";
        }

        // Track vb_addr_conflict stall and subsequent post-B resolution for coverage
        if (vb_in_flight && in_s.req_valid && dut->dcache_stall &&
            ((in_s.addr & ~0xFU) == vb_in_flight_addr) &&
            !dut->m_axi_arvalid && !dut->m_axi_rready) {
            conflict_pending_seq  = in_s.seq_id;
            conflict_pending_addr = vb_in_flight_addr;
        }
        if (!vb_in_flight && dut->m_axi_arvalid && dut->m_axi_arready &&
            conflict_pending_seq != 0 && in_s.seq_id == conflict_pending_seq &&
            dut->m_axi_araddr == conflict_pending_addr) {
            vb_conflict_resolved++;
            conflict_pending_seq = 0;
        }

        // 6. AXI4 W channel parameters & stability
        if (dut->m_axi_wvalid) {
            if (dut->m_axi_wstrb != 0xFFU) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                          << ": Invalid m_axi_wstrb (exp=0xFF got=0x"
                          << std::hex << int(dut->m_axi_wstrb) << std::dec << ")\n";
            }
            uint8_t exp_wlast = (axi_w_beat_idx == 1) ? 1 : 0;
            if (dut->m_axi_wlast != exp_wlast) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                          << ": Invalid m_axi_wlast on beat " << axi_w_beat_idx
                          << " (exp=" << int(exp_wlast) << " got=" << int(dut->m_axi_wlast) << ")\n";
            }
            if (prev_wvalid && (dut->m_axi_wdata != prev_wdata ||
                                dut->m_axi_wstrb != prev_wstrb ||
                                dut->m_axi_wlast != prev_wlast)) {
                fail_count++;
                std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                          << ": AXI W payload changed while m_axi_wvalid waited for m_axi_wready!\n";
            }
        } else if (prev_wvalid) {
            fail_count++;
            std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cycle
                      << ": m_axi_wvalid deasserted before m_axi_wready handshake!\n";
        }

        // 7. Track concurrent overlap coverage
        bool axi_wr_active = dut->m_axi_awvalid || dut->m_axi_wvalid || dut->m_axi_bready;
        bool axi_rd_active = dut->m_axi_arvalid || dut->m_axi_rready;
        if (axi_wr_active && axi_rd_active) {
            axi_overlap_cycles++;
        }

        // 8. Advance pin-level AXI state trackers for next clock edge
        prev_arvalid = (dut->m_axi_arvalid && !dut->m_axi_arready);
        prev_araddr  = dut->m_axi_araddr;
        prev_awvalid = (dut->m_axi_awvalid && !dut->m_axi_awready);
        prev_awaddr  = dut->m_axi_awaddr;
        prev_wvalid  = (dut->m_axi_wvalid  && !dut->m_axi_wready);
        prev_wdata   = dut->m_axi_wdata;
        prev_wstrb   = dut->m_axi_wstrb;
        prev_wlast   = dut->m_axi_wlast;

        if (dut->m_axi_awvalid && dut->m_axi_awready) {
            axi_w_beat_idx = 0;
            vb_aw_done = true;
        }
        if (dut->m_axi_wvalid && dut->m_axi_wready) {
            axi_w_beat_idx = (axi_w_beat_idx == 1) ? 0 : (axi_w_beat_idx + 1);
        }
        if (dut->m_axi_bvalid && dut->m_axi_bready) {
            vb_in_flight = false;
            vb_aw_done = false;
            vb_in_flight_addr = 0;
            axi_b_resps++;
        }

        return vb_started_now;
    }

    std::string write_output(const L1D_OutTx& out_tx) {
        auto it = active_tx.find(out_tx.seq_id);
        if (it == active_tx.end()) {
            fail_count++;
            std::cerr << "[CHECKER-FAIL] Unknown completed seq_id=" << out_tx.seq_id << "\n";
            return "FAIL(Unknown SeqID)";
        }

        const L1D_InTx& in_tx = it->second;
        total_checked++;

        // Every cache miss MUST issue an AXI4 AR refill; hits never issue AR.
        bool is_hit = !out_tx.saw_axi_ar;
        bool is_dirty_miss = out_tx.saw_axi_ar && out_tx.saw_vb_started;
        bool zero_rd_wait  = !out_tx.saw_ar_wait && !out_tx.saw_r_wait;

        if (is_hit && out_tx.completed_during_vb) {
            hits_during_vb_drain++;
        }
        if (is_dirty_miss && out_tx.vb_busy_at_launch) {
            vb_full_stalls++;
        }

        std::string path_str;
        if (is_dirty_miss) {
            path_str = out_tx.vb_busy_at_launch
                       ? ("DIRTY_VB_WAIT+REFILL(" + std::to_string(out_tx.latency_cycles) + "c)")
                       : ("DIRTY_VB+REFILL(" + std::to_string(out_tx.latency_cycles) + "c)");
        } else if (out_tx.saw_axi_ar) {
            path_str = "CLEAN_MISS(" + std::to_string(out_tx.latency_cycles) + "c)";
        } else {
            path_str = out_tx.completed_during_vb
                       ? ("HIT_DURING_VB(" + std::to_string(out_tx.latency_cycles) + "c)")
                       : ("HIT(" + std::to_string(out_tx.latency_cycles) + "c)");
        }

        // Verify documented latencies (Parallel Tag+Data SRAM lookup: IDLE -> TAG_CHECK):
        // - Store hit: 2c (IDLE -> TAG_CHECK, even during background VB drain)
        // - Load hit:  2c (IDLE -> TAG_CHECK, even during background VB drain)
        // - Clean miss (idle VB at launch, 0 AR/R wait states): 8c store / 8c load
        // - Dirty miss (idle VB at launch, 0 AR/R wait states): 11c store / 11c load
        //   (decoupled from AW/W/B wait states!)
        bool lat_ok = true;
        uint64_t exp_lat = 0;
        if (is_hit) {
            exp_lat = 2;
            if (out_tx.latency_cycles != exp_lat) lat_ok = false;
        } else if (!out_tx.vb_busy_at_launch && zero_rd_wait) {
            if (is_dirty_miss) {
                exp_lat = 11;
            } else {
                exp_lat = 8;
            }
            if (out_tx.latency_cycles != exp_lat) lat_ok = false;
        }

        std::ostringstream verdict;
        if (in_tx.write_en) {
            store_checked++;
            if (is_hit) store_hits++;
            write_golden_word64(in_tx.addr, in_tx.write_strb, in_tx.write_data);
            if (lat_ok) {
                pass_count++;
                verdict << "STORE COMPLETE [" << path_str << "] -> PASS";
            } else {
                fail_count++;
                verdict << "STORE COMPLETE [" << path_str << "] -> FAIL [exp_lat=" << exp_lat
                        << "c got_lat=" << out_tx.latency_cycles << "c]";
                std::cerr << "[CHECKER-FAIL] SeqID#" << in_tx.seq_id << " (" << in_tx.tag << "): "
                          << verdict.str() << "\n";
            }
        } else {
            load_checked++;
            if (is_hit) load_hits++;
            uint64_t exp_data = read_golden_word64(in_tx.addr);
            if (out_tx.read_data == exp_data && lat_ok) {
                pass_count++;
                verdict << "LOAD COMPLETE  [" << path_str << "] -> PASS";
            } else {
                fail_count++;
                verdict << "LOAD COMPLETE  [" << path_str << "] -> FAIL [exp=0x"
                        << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << exp_data
                        << " got=0x" << std::setw(16) << out_tx.read_data << std::dec << std::nouppercase;
                if (!lat_ok) {
                    verdict << " exp_lat=" << exp_lat << "c got_lat=" << out_tx.latency_cycles << "c";
                }
                verdict << "]";
                std::cerr << "[CHECKER-FAIL] SeqID#" << in_tx.seq_id << " (" << in_tx.tag << "): "
                          << verdict.str() << "\n";
            }
        }

        active_tx.erase(it);
        return verdict.str();
    }
};

// ============================================================================
// 2. DRIVER: CPU Request Driver (with `seq_id`) + AXI4 Backing RAM Responder
// ============================================================================
class L1D_Cache_64_Driver {
public:
    VL1D_Cache_64_dv* dut;
    uint64_t next_seq_id = 1;
    bool tx_in_flight = false;
    L1D_InTx current_tx;

    // AXI4 Backing Memory (byte-indexed sparse map; falls back to default_mem_byte)
    std::map<uint32_t, uint8_t> axi_ram;
    std::mt19937 axi_rng;

    // AXI4 Read Channel Slave Responder State
    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };
    RdState  rd_state = RD_IDLE;
    uint32_t rd_addr  = 0;
    uint8_t  rd_beat  = 0;
    uint8_t  rd_len   = 0;
    int      rd_delay = 0;

    // AXI4 Write Channel Slave Responder State (independent of Read Channel)
    enum WrState { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };
    WrState  wr_state = WR_IDLE;
    AxiMode  wr_latched_mode = AXI_FAST;
    uint32_t wr_addr  = 0;
    uint8_t  wr_beat  = 0;
    uint8_t  wr_len   = 0;
    int      wr_delay = 0;
    int      aw_wait_cnt = 0;
    int      w_wait_cnt  = 0;

    L1D_Cache_64_Driver(VL1D_Cache_64_dv* d, uint32_t seed)
        : dut(d), axi_rng(seed ^ 0xA5A55A5AU) {}

    bool axi_busy() const {
        return (rd_state != RD_IDLE) || (wr_state != WR_IDLE);
    }

    uint8_t ram_read_byte(uint32_t addr) const {
        auto it = axi_ram.find(addr);
        if (it != axi_ram.end()) return it->second;
        return default_mem_byte(addr);
    }

    uint64_t ram_read_word64(uint32_t addr) const {
        uint32_t base = addr & ~0x7U;
        uint64_t w = 0;
        for (int b = 0; b < 8; ++b) {
            w |= (uint64_t(ram_read_byte(base + b)) << (b * 8));
        }
        return w;
    }

    void ram_write_word64(uint32_t addr, uint8_t strb, uint64_t data) {
        uint32_t base = addr & ~0x7U;
        for (int b = 0; b < 8; ++b) {
            if ((strb >> b) & 1U) {
                axi_ram[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFULL);
            }
        }
    }

    void drive_reset() {
        dut->reset          = 1;
        dut->cpu_req_addr   = 0;
        dut->cpu_req_valid  = 0;
        dut->cpu_write_en   = 0;
        dut->cpu_write_strb = 0;
        dut->cpu_write_data = 0;

        dut->m_axi_awready  = 0;
        dut->m_axi_wready   = 0;
        dut->m_axi_bresp    = 0;
        dut->m_axi_bvalid   = 0;
        dut->m_axi_arready  = 0;
        dut->m_axi_rdata    = 0;
        dut->m_axi_rresp    = 0;
        dut->m_axi_rlast    = 0;
        dut->m_axi_rvalid   = 0;

        tx_in_flight = false;
        current_tx = L1D_InTx{};
        rd_state = RD_IDLE;
        wr_state = WR_IDLE;
        wr_latched_mode = AXI_FAST;
        rd_delay = 0;
        wr_delay = 0;
        aw_wait_cnt = 0;
        w_wait_cnt = 0;
    }

    void drive_cpu_inputs(L1D_Cache_64_Generator& gen, uint64_t cycle_num) {
        dut->reset = 0;

        if (!tx_in_flight) {
            if (!gen.has_next()) {
                dut->cpu_req_addr   = 0;
                dut->cpu_req_valid  = 0;
                dut->cpu_write_en   = 0;
                dut->cpu_write_strb = 0;
                dut->cpu_write_data = 0;
                current_tx = L1D_InTx{};
                current_tx.axi_mode = AXI_FAST;
            } else {
                current_tx = gen.next();
                current_tx.start_cycle = cycle_num;
                if (current_tx.req_valid) {
                    current_tx.seq_id = next_seq_id++;
                    tx_in_flight = true;
                } else {
                    current_tx.seq_id = 0;
                    tx_in_flight = false;
                }
            }
        }

        // Drive (and hold during dcache_stall) CPU request signals
        dut->cpu_req_addr   = current_tx.addr;
        dut->cpu_req_valid  = current_tx.req_valid;
        dut->cpu_write_en   = current_tx.write_en;
        dut->cpu_write_strb = current_tx.write_strb;
        dut->cpu_write_data = current_tx.write_data;

        AxiMode mode = current_tx.axi_mode;
        bool rd_bp = (mode == AXI_RAND_BP);

        // Drive AXI4 Read Channel responder outputs
        if (rd_state == RD_IDLE) {
            dut->m_axi_arready = (!rd_bp || (axi_rng() % 2 == 0)) ? 1 : 0;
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
        } else { // RD_BURST
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 1;
            dut->m_axi_rdata   = ram_read_word64(rd_addr + uint32_t(rd_beat) * 8U);
            dut->m_axi_rresp   = 0; // OKAY
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Drive AXI4 Write Channel responder outputs (independent of Read Channel)
        if (wr_state == WR_IDLE) {
            if (mode == AXI_FAST) {
                dut->m_axi_awready = 1;
            } else if (mode == AXI_SLOW_WR) {
                dut->m_axi_awready = (aw_wait_cnt >= 3) ? 1 : 0;
            } else {
                dut->m_axi_awready = (axi_rng() % 2 == 0) ? 1 : 0;
            }
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 0;
            dut->m_axi_bresp   = 0;
        } else if (wr_state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (wr_latched_mode == AXI_FAST) {
                dut->m_axi_wready = 1;
            } else if (wr_latched_mode == AXI_SLOW_WR) {
                dut->m_axi_wready = (w_wait_cnt >= 2) ? 1 : 0;
            } else {
                dut->m_axi_wready = (axi_rng() % 2 == 0) ? 1 : 0;
            }
            dut->m_axi_bvalid  = 0;
            dut->m_axi_bresp   = 0;
        } else if (wr_state == WR_BWAIT) {
            dut->m_axi_awready = 0;
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 0;
            dut->m_axi_bresp   = 0;
        } else { // WR_RESP
            dut->m_axi_awready = 0;
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 1;
            dut->m_axi_bresp   = 0; // OKAY
        }
    }

    // Advance AXI4 Slave Responder state & CPU in-flight tracker just before posedge clk
    void update_before_posedge() {
        if (dut->reset) return;
        AxiMode mode = current_tx.axi_mode;
        bool rd_bp = (mode == AXI_RAND_BP);

        // 1. AXI Read Channel state transitions
        if (rd_state == RD_IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                rd_addr  = dut->m_axi_araddr;
                rd_len   = dut->m_axi_arlen;
                rd_beat  = 0;
                rd_delay = rd_bp ? int(axi_rng() % 2) : 0;
                rd_state = (rd_delay > 0) ? RD_WAIT : RD_BURST;
            }
        } else if (rd_state == RD_WAIT) {
            if (--rd_delay <= 0) {
                rd_state = RD_BURST;
            }
        } else if (rd_state == RD_BURST) {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (rd_beat >= rd_len) {
                    rd_state = RD_IDLE;
                } else {
                    rd_beat++;
                    rd_delay = rd_bp ? int(axi_rng() % 2) : 0;
                    if (rd_delay > 0) rd_state = RD_WAIT;
                }
            }
        }

        // 2. AXI Write Channel state transitions
        if (wr_state == WR_IDLE) {
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                wr_addr         = dut->m_axi_awaddr;
                wr_len          = dut->m_axi_awlen;
                wr_beat         = 0;
                aw_wait_cnt     = 0;
                w_wait_cnt      = 0;
                wr_latched_mode = mode;
                wr_state        = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (wr_state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                ram_write_word64(wr_addr + uint32_t(wr_beat) * 8U,
                                 dut->m_axi_wstrb,
                                 dut->m_axi_wdata);
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || wr_beat >= wr_len) {
                    if (wr_latched_mode == AXI_SLOW_WR) {
                        wr_delay = 4;
                    } else if (wr_latched_mode == AXI_RAND_BP) {
                        wr_delay = int(axi_rng() % 3);
                    } else {
                        wr_delay = 0;
                    }
                    wr_state = (wr_delay > 0) ? WR_BWAIT : WR_RESP;
                } else {
                    wr_beat++;
                }
            } else if (dut->m_axi_wvalid && !dut->m_axi_wready) {
                w_wait_cnt++;
            }
        } else if (wr_state == WR_BWAIT) {
            if (--wr_delay <= 0) {
                wr_state = WR_RESP;
            }
        } else if (wr_state == WR_RESP) {
            if (dut->m_axi_bvalid && dut->m_axi_bready) {
                wr_state = WR_IDLE;
            }
        }

        // 3. CPU Request completion check (when dcache_stall == 0)
        if (tx_in_flight && dut->cpu_req_valid && !dut->dcache_stall) {
            tx_in_flight = false;
        }
    }
};

// ============================================================================
// 3. PASSIVE INPUT & OUTPUT MONITORS (Observe ONLY `const VL1D_Cache_64_dv*`)
// ============================================================================
class L1D_Cache_64_InMonitor {
public:
    const VL1D_Cache_64_dv* dut;
    uint64_t mon_seq_id = 0;
    bool in_flight = false;
    bool new_launch_this_cycle = false;
    L1D_InTx latched_tx;

    explicit L1D_Cache_64_InMonitor(const VL1D_Cache_64_dv* d) : dut(d) {}

    L1D_InTx sample(uint64_t cycle_num, L1D_Cache_64_Checker& checker) {
        new_launch_this_cycle = false;

        L1D_InTx s;
        s.req_valid  = dut->cpu_req_valid;
        s.write_en   = dut->cpu_write_en;
        s.addr       = dut->cpu_req_addr;
        s.write_strb = dut->cpu_write_strb;
        s.write_data = dut->cpu_write_data;

        if (dut->reset) {
            in_flight = false;
            s.seq_id = 0;
            s.start_cycle = cycle_num;
            return s;
        }

        if (!in_flight) {
            if (dut->cpu_req_valid) {
                mon_seq_id++;
                in_flight = true;
                new_launch_this_cycle = true;
                s.seq_id = mon_seq_id;
                s.start_cycle = cycle_num;
                s.tag = s.write_en ? "STORE" : "LOAD";
                latched_tx = s;
                checker.write_input(s);
            } else {
                s.seq_id = 0;
                s.start_cycle = cycle_num;
            }
        } else {
            s.seq_id = latched_tx.seq_id;
            s.start_cycle = latched_tx.start_cycle;
            s.tag = latched_tx.tag;

            // Verify pin-stability rule while dcache_stall is asserted
            if (s.req_valid != latched_tx.req_valid || s.write_en != latched_tx.write_en ||
                s.addr != latched_tx.addr || s.write_strb != latched_tx.write_strb ||
                s.write_data != latched_tx.write_data) {
                checker.fail_count++;
                std::cerr << "[INMON-PROTOCOL-FAIL] Cycle " << cycle_num
                          << ": CPU request pins changed while SEQ#" << s.seq_id
                          << " was stalled in flight!\n";
            }
        }
        return s;
    }

    void on_cycle_end() {
        if (!dut->reset && in_flight && dut->cpu_req_valid && !dut->dcache_stall) {
            in_flight = false;
        }
    }
};

class L1D_Cache_64_OutMonitor {
public:
    const VL1D_Cache_64_dv* dut;
    bool mon_saw_axi_ar     = false;
    bool mon_saw_ar_wait    = false;
    bool mon_saw_r_wait     = false;
    bool mon_saw_vb_started = false;
    bool mon_vb_busy_launch = false;

    explicit L1D_Cache_64_OutMonitor(const VL1D_Cache_64_dv* d) : dut(d) {}

    L1D_OutTx sample(const L1D_InTx& in_s, bool new_launch,
                     uint64_t cycle, L1D_Cache_64_Checker& checker, std::string& verdict) {
        if (dut->reset || new_launch) {
            mon_saw_axi_ar     = false;
            mon_saw_ar_wait    = false;
            mon_saw_r_wait     = false;
            mon_saw_vb_started = false;
            mon_vb_busy_launch = (!dut->reset) && (checker.vb_in_flight || dut->m_axi_awvalid);
        }

        // Snapshot whether background VB was active during this cycle (before B clears it)
        bool vb_active_this_cycle = (!dut->reset) && (checker.vb_in_flight || dut->m_axi_awvalid);

        if (!dut->reset) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                mon_saw_axi_ar = true;
                checker.axi_ar_bursts++;
            } else if (dut->m_axi_arvalid && !dut->m_axi_arready) {
                mon_saw_ar_wait = true;
            }
            if (dut->m_axi_rready && !dut->m_axi_rvalid) {
                mon_saw_r_wait = true;
            }
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                checker.axi_aw_bursts++;
            }
        }

        bool vb_started_now = checker.check_cycle_invariants(dut, in_s, cycle);
        if (vb_started_now && in_s.req_valid) {
            mon_saw_vb_started = true;
        }

        L1D_OutTx out;
        out.seq_id              = in_s.seq_id;
        out.complete_cycle      = cycle;
        out.latency_cycles      = (in_s.seq_id > 0) ? (cycle - in_s.start_cycle + 1) : 0;
        out.read_data           = dut->cpu_read_data;
        out.stall               = dut->dcache_stall;
        out.saw_axi_ar          = mon_saw_axi_ar;
        out.saw_ar_wait         = mon_saw_ar_wait;
        out.saw_r_wait          = mon_saw_r_wait;
        out.saw_vb_started      = mon_saw_vb_started;
        out.vb_busy_at_launch   = mon_vb_busy_launch;
        out.completed_during_vb = vb_active_this_cycle;

        verdict.clear();
        if (!dut->reset && dut->cpu_req_valid && !out.stall) {
            verdict = checker.write_output(out);
            mon_saw_axi_ar     = false;
            mon_saw_ar_wait    = false;
            mon_saw_r_wait     = false;
            mon_saw_vb_started = false;
            mon_vb_busy_launch = false;
        }
        return out;
    }
};

// ============================================================================
// Trace Logger: Cycle-Collapsed CPU + Independent AXI4 Write (VB) & Read (Refill)
// ============================================================================
class TraceLogger {
public:
    std::ofstream ofs;

    struct PendingRun {
        bool active = false;
        uint64_t start_cycle = 0;
        uint64_t end_cycle = 0;
        std::string key;
        std::string cols;
        std::string base_event;
    } pending;

    static std::string fmt_cycle(uint64_t s, uint64_t e) {
        std::string txt = (s == e) ? std::to_string(s) : (std::to_string(s) + ".." + std::to_string(e));
        std::ostringstream oss;
        oss << std::setw(9) << std::setfill(' ') << txt;
        return oss.str();
    }

    static std::string fmt_hex32(uint32_t v) {
        std::ostringstream oss;
        oss << "0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << v;
        return oss.str();
    }

    static std::string fmt_hex64(uint64_t v) {
        std::ostringstream oss;
        oss << "0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << v;
        return oss.str();
    }

    static std::string fmt_hex8(uint8_t v) {
        std::ostringstream oss;
        oss << "0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << int(v);
        return oss.str();
    }

    void flush_pending() {
        if (!pending.active || !ofs.is_open()) return;
        uint64_t count = pending.end_cycle - pending.start_cycle + 1;
        ofs << " " << fmt_cycle(pending.start_cycle, pending.end_cycle) << " |"
            << pending.cols << " " << pending.base_event;
        if (count > 1) {
            ofs << " (" << count << "c)";
        }
        ofs << "\n";
        pending.active = false;
    }

    bool open(const std::string& path, uint32_t seed) {
        ofs.open(path, std::ios::out | std::ios::trunc);
        if (!ofs.is_open()) return false;

        ofs << "==============================================================================================================================================================================================\n";
        ofs << " L1D_Cache_64 CYCLE-COLLAPSED I/O & SEQUENCE TRACE LOG (Black-Box DV) | Test Seed: 0x"
            << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "==============================================================================================================================================================================================\n";
        ofs << "   Cycle   |  SeqID   |  Op   |  CPU Addr  | Strb |     CPU WData      ||     CPU RData      |     AXI4 Write (VB)     |   AXI4 Read (Refill)    | Event & Verdict\n";
        ofs << "-----------+----------+-------+------------+------+--------------------++--------------------+-------------------------+-------------------------+----------------------------------------\n";
        return true;
    }

    static std::string format_axi_write(const VL1D_Cache_64_dv* dut, bool& has_wr_beat) {
        has_wr_beat = false;
        if (dut->reset) return "-";
        std::ostringstream oss;
        if (dut->m_axi_awvalid && dut->m_axi_awready) {
            has_wr_beat = true;
            oss << "AW[0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << dut->m_axi_awaddr << "]";
        } else if (dut->m_axi_wvalid && dut->m_axi_wready) {
            has_wr_beat = true;
            oss << "W[0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << dut->m_axi_wdata
                << (dut->m_axi_wlast ? ",L]" : "]");
        } else if (dut->m_axi_bvalid && dut->m_axi_bready) {
            has_wr_beat = true;
            oss << "B[OKAY]";
        } else if (dut->m_axi_awvalid) {
            oss << "AW_WAIT";
        } else if (dut->m_axi_wvalid) {
            oss << "W_WAIT";
        } else if (dut->m_axi_bready) {
            oss << "B_WAIT";
        } else {
            oss << "-";
        }
        return oss.str();
    }

    static std::string format_axi_read(const VL1D_Cache_64_dv* dut, bool& has_rd_beat) {
        has_rd_beat = false;
        if (dut->reset) return "-";
        std::ostringstream oss;
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            has_rd_beat = true;
            oss << "AR[0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << dut->m_axi_araddr << "]";
        } else if (dut->m_axi_rvalid && dut->m_axi_rready) {
            has_rd_beat = true;
            oss << "R[0x" << std::hex << std::uppercase << std::setw(16) << std::setfill('0') << dut->m_axi_rdata
                << (dut->m_axi_rlast ? ",L]" : "]");
        } else if (dut->m_axi_arvalid) {
            oss << "AR_WAIT";
        } else if (dut->m_axi_rready) {
            oss << "R_WAIT";
        } else if (dut->dcache_stall) {
            oss << "SRAM/FSM";
        } else {
            oss << "-";
        }
        return oss.str();
    }

    void log_cycle(uint64_t cycle, const VL1D_Cache_64_dv* dut, bool new_launch,
                   const L1D_InTx& in_tx, const L1D_OutTx& out_tx, const std::string& verdict) {
        if (!ofs.is_open()) return;

        bool rst = dut->reset != 0;
        std::string seq_str;
        if (rst) {
            seq_str = "  RESET   ";
        } else if (in_tx.seq_id == 0) {
            seq_str = "   IDLE   ";
        } else {
            std::ostringstream ss;
            ss << " SEQ#" << std::setw(4) << std::setfill('0') << in_tx.seq_id << " ";
            seq_str = ss.str();
        }

        bool active = (!rst && in_tx.req_valid);
        const char* op_str = active ? (in_tx.write_en ? "STORE" : "LOAD ") : "IDLE ";

        const std::string dash18 = "        -         ";
        std::string col_addr = active ? fmt_hex32(in_tx.addr) : "    -     ";
        std::string col_strb = (active && in_tx.write_en) ? fmt_hex8(in_tx.write_strb) : " -  ";
        std::string col_wdat = (active && in_tx.write_en) ? fmt_hex64(in_tx.write_data) : dash18;
        std::string col_rdat = (active && !in_tx.write_en && !out_tx.stall) ? fmt_hex64(out_tx.read_data) : dash18;

        bool has_wr_beat = false;
        bool has_rd_beat = false;
        std::string axi_w_str = format_axi_write(dut, has_wr_beat);
        std::string axi_r_str = format_axi_read(dut, has_rd_beat);
        bool has_bus_beat = has_wr_beat || has_rd_beat;

        std::ostringstream cols_ss;
        cols_ss << seq_str << "| " << op_str << " | " << col_addr << " | " << col_strb << " | "
                << col_wdat << " || " << col_rdat << " | "
                << std::left << std::setw(23) << std::setfill(' ') << axi_w_str << " | "
                << std::left << std::setw(23) << std::setfill(' ') << axi_r_str << std::right << " |";
        std::string cols = cols_ss.str();

        bool is_fail = (verdict.find("FAIL") != std::string::npos);
        bool collapsible = false;
        std::string collapse_key;
        std::string event_str;

        if (rst && !is_fail) {
            collapsible = true;
            collapse_key = "RESET";
            event_str = "DUT Reset asserted";
        } else if (!active && !has_bus_beat && !is_fail) {
            collapsible = true;
            collapse_key = "IDLE:" + axi_w_str;
            event_str = (axi_w_str == "-") ? "Idle bubble" : "Idle (background VB drain)";
        } else if (active && out_tx.stall && !new_launch && !has_bus_beat && !is_fail) {
            collapsible = true;
            collapse_key = "STALL#" + std::to_string(in_tx.seq_id) + ":" + axi_w_str + ":" + axi_r_str;
            event_str = "STALL";
        } else {
            if (!active) {
                event_str = "Background VB bus beat";
            } else if (!out_tx.stall) {
                event_str = verdict;
            } else if (new_launch) {
                event_str = "LAUNCH (" + in_tx.tag + ") -> STALL";
            } else {
                event_str = "STALL (cyc " + std::to_string(out_tx.latency_cycles) + ")";
            }
        }

        if (collapsible) {
            if (pending.active && pending.key == collapse_key && pending.end_cycle + 1 == cycle) {
                pending.end_cycle = cycle;
                return;
            }
            flush_pending();
            pending.active = true;
            pending.start_cycle = cycle;
            pending.end_cycle = cycle;
            pending.key = collapse_key;
            pending.cols = cols;
            pending.base_event = event_str;
            return;
        }

        flush_pending();
        ofs << " " << fmt_cycle(cycle, cycle) << " |" << cols << " " << event_str << "\n";
    }

    void log_footer(const L1D_Cache_64_Checker& chk, uint64_t total_cycles, uint32_t seed) {
        if (!ofs.is_open()) return;
        flush_pending();
        ofs << "==============================================================================================================================================================================================\n";
        ofs << " TRACE SUMMARY: Seed=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase
            << " | Cycles=" << total_cycles
            << " | Seq=" << chk.total_checked
            << " (Ld=" << chk.load_checked << ", St=" << chk.store_checked << ")"
            << " | Hits(Ld/St)=" << chk.load_hits << "/" << chk.store_hits
            << " | AR=" << chk.axi_ar_bursts
            << " | AW=" << chk.axi_aw_bursts
            << " | OverlapCyc=" << chk.axi_overlap_cycles
            << " | HitsDuringVB=" << chk.hits_during_vb_drain
            << " | VBFullStalls=" << chk.vb_full_stalls
            << " | VBConflicts=" << chk.vb_conflict_resolved
            << " | Pass=" << chk.pass_count
            << " | Fail=" << chk.fail_count << "\n";
        ofs << "==============================================================================================================================================================================================\n";
        ofs.flush();
    }
};

// ============================================================================
// Top-Level Simulation Runner
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    bool vcd_trace = false;
    bool seed_provided = false;
    uint32_t seed = 0;
    std::string trace_file_path = "../L1D_Cache_64.trace";

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--trace" || arg == "--vcd") {
            vcd_trace = true;
        } else if (arg == "--trace-file" && i + 1 < argc) {
            trace_file_path = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
            seed_provided = true;
        }
    }

    if (!seed_provided) {
        std::random_device rd;
        seed = rd();
        if (seed == 0) seed = 1;
    }

    VL1D_Cache_64_dv* dut = new VL1D_Cache_64_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("L1D_Cache_64_waveform.vcd");
    }

    L1D_Cache_64_Generator  generator;
    L1D_Cache_64_Driver     driver(dut, seed);
    L1D_Cache_64_InMonitor  in_mon(dut);
    L1D_Cache_64_OutMonitor out_mon(dut);
    L1D_Cache_64_Checker    checker;
    TraceLogger             trace_log;

    if (!trace_log.open(trace_file_path, seed)) {
        std::cerr << "[ERROR] Could not open trace output file: " << trace_file_path << "\n";
        return 1;
    }

    generator.generate_all(seed);

    uint64_t sim_time = 0;
    uint64_t cycle = 0;

    auto posedge_clk = [&]() {
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
    };

    // 1. Reset sequence (3 cycles)
    for (int r = 0; r < 3; ++r) {
        driver.drive_reset();
        dut->eval();
        std::string verdict;
        L1D_InTx  in_s  = in_mon.sample(cycle, checker);
        L1D_OutTx out_s = out_mon.sample(in_s, false, cycle, checker, verdict);
        trace_log.log_cycle(cycle, dut, false, in_s, out_s, verdict);
        in_mon.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    // 2. Main stimulus & cycle-by-cycle monitoring loop (also drain any trailing background VB)
    const uint64_t max_cycles = 40000;
    while ((generator.has_next() || driver.tx_in_flight || driver.axi_busy() ||
            checker.vb_in_flight || dut->m_axi_awvalid || dut->m_axi_wvalid || dut->m_axi_bready) &&
           cycle < max_cycles) {
        driver.drive_cpu_inputs(generator, cycle);
        dut->eval();

        std::string verdict;
        L1D_InTx  in_s  = in_mon.sample(cycle, checker);
        L1D_OutTx out_s = out_mon.sample(in_s, in_mon.new_launch_this_cycle, cycle, checker, verdict);

        trace_log.log_cycle(cycle, dut, in_mon.new_launch_this_cycle, in_s, out_s, verdict);

        in_mon.on_cycle_end();
        driver.update_before_posedge();
        posedge_clk();
        cycle++;
    }

    if (cycle >= max_cycles) {
        std::cerr << "[TIMEOUT] Simulation hit max_cycles=" << max_cycles
                  << " while waiting for L1D_Cache_64 completion!\n";
        checker.fail_count++;
    }

    // Verify all dirty evictions received their B response and key VB features were exercised
    if (checker.axi_aw_bursts != checker.axi_b_resps) {
        std::cerr << "[AXI-PROTOCOL-FAIL] Unmatched AXI AW bursts (" << checker.axi_aw_bursts
                  << ") vs B responses (" << checker.axi_b_resps << ")!\n";
        checker.fail_count++;
    }
    if (checker.axi_overlap_cycles == 0) {
        std::cerr << "[COVERAGE-FAIL] Expected overlapped AXI AR/R + AW/W/B cycles, observed 0!\n";
        checker.fail_count++;
    }
    if (checker.hits_during_vb_drain == 0) {
        std::cerr << "[COVERAGE-FAIL] Expected CPU hits during background VB drain, observed 0!\n";
        checker.fail_count++;
    }
    if (checker.vb_full_stalls == 0) {
        std::cerr << "[COVERAGE-FAIL] Expected VB_CAP_0 full-buffer stalls, observed 0!\n";
        checker.fail_count++;
    }
    if (checker.vb_conflict_resolved == 0) {
        std::cerr << "[COVERAGE-FAIL] Expected vb_addr_conflict coherency stalls resolved, observed 0!\n";
        checker.fail_count++;
    }

    trace_log.log_footer(checker, cycle, seed);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " L1D_Cache_64 Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed               : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Total Simulation Cycles : " << cycle << "\n";
    std::cout << " Sequences Verified      : " << checker.total_checked
              << " (Loads: " << checker.load_checked << ", Stores: " << checker.store_checked << ")\n";
    std::cout << " Cache Hits (Ld / St)    : " << checker.load_hits << " / " << checker.store_hits << "\n";
    std::cout << " AXI4 Line Refills (AR)  : " << checker.axi_ar_bursts << "\n";
    std::cout << " AXI4 Dirty Evicts (AW/B): " << checker.axi_aw_bursts << " / " << checker.axi_b_resps << "\n";
    std::cout << " Overlapped AR+AW Cycles : " << checker.axi_overlap_cycles << "\n";
    std::cout << " Hits During VB Drain    : " << checker.hits_during_vb_drain << "\n";
    std::cout << " VB_CAP_0 Full Stalls    : " << checker.vb_full_stalls << "\n";
    std::cout << " VB Coherency Conflicts  : " << checker.vb_conflict_resolved << "\n";
    std::cout << " Passed                  : " << checker.pass_count << "\n";
    std::cout << " Failed                  : " << checker.fail_count << "\n";
    std::cout << " Trace File              : verif/Memory/L1D_Cache_64/L1D_Cache_64.trace\n";
    std::cout << "========================================================\n";

    return (checker.fail_count == 0 && checker.total_checked > 0) ? 0 : 1;
}
