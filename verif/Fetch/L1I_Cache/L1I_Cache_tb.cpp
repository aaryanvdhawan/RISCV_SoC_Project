// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1I_Cache (Fetch)
// Location: verif/Fetch/L1I_Cache/L1I_Cache_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Fetch/L1I_Cache.json
//   - docs/RTL_Documentation.pdf
//
// Architecture:
//   1. L1I_Cache_Generator  : Directed, 2-way eviction, boundary, reset & seeded random fetches
//   2. L1I_Cache_Driver     : Assigns Sequence ID (seq_id), drives CPU PC/NextPC & AXI4 ROM/RAM
//   3. L1I_Cache_InMonitor  : Passive pin-level observer (const VL1I_Cache_dv*) -> Checker & .trace
//   4. L1I_Cache_OutMonitor : Passive pin-level observer (const VL1I_Cache_dv*) -> Checker & .trace
//   5. L1I_Cache_Checker    : Spec-derived 2-way 32-set toggle-replacement golden reference model
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VL1I_Cache_dv.h"

#include <array>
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
// Helper: Deterministic Backing Instruction Memory Word (4-byte aligned)
// ============================================================================
static uint32_t backing_instr_word(uint32_t byte_addr) {
    uint32_t aligned = byte_addr & 0xFFFFFFFCU;
    // Deterministic, non-zero 32-bit instruction pattern unique per word address
    uint32_t x = aligned ^ 0xA5C35A3CU;
    x ^= (x >> 16);
    x *= 0x7FEB352DU;
    x ^= (x >> 15);
    x *= 0x846CA68BU;
    x ^= (x >> 16);
    if (x == 0U) x = 0x00000013U; // Never zero so miss-output 0x0 is always distinguishable
    return x;
}

static std::string fmt_hex32(uint32_t v) {
    std::ostringstream oss;
    oss << "0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << v;
    return oss.str();
}

// ============================================================================
// Transaction Definitions (Keyed by Sequence ID `seq_id`)
// ============================================================================
struct L1I_Stimulus {
    uint8_t     req_valid   = 0;
    uint32_t    pc          = 0;
    bool        do_reset    = false; // Assert reset for 3 cycles
    bool        axi_bp_en   = false; // Enable randomized AXI4 AR/R wait states
    uint8_t     fixed_ar_w  = 0;     // Optional deterministic AR wait cycles
    uint8_t     fixed_r_w   = 0;     // Optional deterministic R wait cycles per beat
    std::string tag;
};

struct L1I_InTx {
    uint64_t    seq_id      = 0;
    uint64_t    start_cycle = 0;
    uint8_t     req_valid   = 0;
    uint32_t    cpu_pc      = 0;
    uint32_t    cpu_next_pc = 0;
};

struct L1I_OutTx {
    uint64_t    seq_id         = 0;
    uint64_t    complete_cycle = 0;
    uint64_t    latency_cycles = 0;
    uint32_t    cpu_instr_out  = 0;
    uint8_t     cpu_stall      = 0;
    bool        saw_axi_ar     = false;
    uint32_t    axi_araddr     = 0;
    int         axi_ar_count   = 0;
    int         axi_r_beats    = 0;
    uint64_t    ar_wait_cycles = 0;
    uint64_t    r_wait_cycles  = 0;
    std::array<uint32_t, 4> axi_r_words{0, 0, 0, 0};
    std::string protocol_err;
};

// ============================================================================
// 1. GENERATOR: Directed, Associativity, Toggle-Eviction, Reset & Random Ops
// ============================================================================
class L1I_Cache_Generator {
public:
    std::deque<L1I_Stimulus> stimulus_queue;

    void push_fetch(uint32_t pc, const std::string& tag, bool axi_bp = false,
                    uint8_t fixed_ar_w = 0, uint8_t fixed_r_w = 0) {
        L1I_Stimulus s;
        s.req_valid  = 1;
        s.pc         = pc;
        s.axi_bp_en  = axi_bp;
        s.fixed_ar_w = fixed_ar_w;
        s.fixed_r_w  = fixed_r_w;
        s.tag        = tag;
        stimulus_queue.push_back(s);
    }

    void push_idle(uint32_t pc, const std::string& tag = "Idle bubble") {
        L1I_Stimulus s;
        s.req_valid = 0;
        s.pc        = pc;
        s.tag       = tag;
        stimulus_queue.push_back(s);
    }

    void push_reset(const std::string& tag = "Mid-sim reset") {
        L1I_Stimulus s;
        s.req_valid = 0;
        s.pc        = 0;
        s.do_reset  = true;
        s.tag       = tag;
        stimulus_queue.push_back(s);
    }

    void generate_all(uint32_t seed) {
        // --------------------------------------------------------------------
        // Phase A: Cold Misses on All 4 Word Offsets + 0-Cycle Sequential Hits
        // --------------------------------------------------------------------
        // Set 0, Way 0: miss on word 0, then 0-cycle hits on words 1, 2, 3, 0
        push_fetch(0x80000000U, "Cold Miss Set0 W0 (off=0)");
        push_fetch(0x80000004U, "0-Cycle Hit Set0 W0 (off=1)");
        push_fetch(0x80000008U, "0-Cycle Hit Set0 W0 (off=2)");
        push_fetch(0x8000000CU, "0-Cycle Hit Set0 W0 (off=3)");
        push_fetch(0x80000000U, "0-Cycle Hit Set0 W0 (off=0 repeat)");

        // Cold misses starting at word offsets 1, 2, 3 (Sets 1, 2, 3) to verify
        // 16-byte aligned ARADDR and ALLOCATE lookahead bypass for every word offset.
        push_fetch(0x80000014U, "Cold Miss Set1 (off=1, aligned AR)");
        push_fetch(0x80000018U, "0-Cycle Hit Set1 (off=2)");
        push_fetch(0x8000001CU, "0-Cycle Hit Set1 (off=3)");
        push_fetch(0x80000010U, "0-Cycle Hit Set1 (off=0)");

        push_fetch(0x80000028U, "Cold Miss Set2 (off=2, aligned AR)");
        push_fetch(0x8000002CU, "0-Cycle Hit Set2 (off=3)");
        push_fetch(0x80000020U, "0-Cycle Hit Set2 (off=0)");
        push_fetch(0x80000024U, "0-Cycle Hit Set2 (off=1)");

        push_fetch(0x8000003CU, "Cold Miss Set3 (off=3, aligned AR)");
        push_fetch(0x80000030U, "0-Cycle Hit Set3 (off=0)");
        push_fetch(0x80000034U, "0-Cycle Hit Set3 (off=1)");
        push_fetch(0x80000038U, "0-Cycle Hit Set3 (off=2)");

        // Non-zero low offset bits [1:0] (spec slices word select as offset[3:2])
        push_fetch(0x80000006U, "0-Cycle Hit Set0 (off[3:2]=1, off[1:0]=2)");

        // --------------------------------------------------------------------
        // Phase B: 2-Way Set Associativity & Toggle Replacement (Set 5 = 0x50)
        // SETS=32, Line=16B -> Set stride = 32 * 16 = 0x200 bytes.
        // --------------------------------------------------------------------
        const uint32_t set5_t0 = 0x80000050U; // Tag 0x400000
        const uint32_t set5_t1 = 0x80000250U; // Tag 0x400001
        const uint32_t set5_t2 = 0x80000450U; // Tag 0x400002

        push_fetch(set5_t0,      "Set5 Fill WayA (Tag0)");
        push_fetch(set5_t1,      "Set5 Fill WayB (Tag1)");
        // Alternate hits across both ways and all 4 word offsets
        push_fetch(set5_t0 + 4,  "Set5 2-Way Hit Tag0 W1");
        push_fetch(set5_t1 + 8,  "Set5 2-Way Hit Tag1 W2");
        push_fetch(set5_t0 + 12, "Set5 2-Way Hit Tag0 W3");
        push_fetch(set5_t1 + 0,  "Set5 2-Way Hit Tag1 W0");
        // 3rd conflicting tag evicts WayA (Tag0)
        push_fetch(set5_t2 + 4,  "Set5 Conflict Tag2 (Evicts Tag0)");
        push_fetch(set5_t1 + 12, "Set5 Verify Tag1 Still Resident (Hit)");
        push_fetch(set5_t2 + 0,  "Set5 Verify Tag2 Resident (Hit)");
        // Re-fetching evicted Tag0 must miss and evict Tag1
        push_fetch(set5_t0 + 8,  "Set5 Re-Fetch Evicted Tag0 (Miss -> Evicts Tag1)");
        push_fetch(set5_t2 + 12, "Set5 Verify Tag2 Still Resident (Hit)");
        push_fetch(set5_t1 + 4,  "Set5 Re-Fetch Evicted Tag1 (Miss -> Evicts Tag2)");

        // --------------------------------------------------------------------
        // Phase C: Global `target_way` Toggle Interaction Across Distinct Sets
        // --------------------------------------------------------------------
        const uint32_t set6_t0 = 0x80000060U;
        const uint32_t set6_t1 = 0x80000260U;
        const uint32_t set6_t2 = 0x80000460U;
        const uint32_t set7_t0 = 0x80000070U;

        push_fetch(set6_t0, "Set6 Fill First Way (Tag0)");
        push_fetch(set6_t1, "Set6 Fill Second Way (Tag1)");
        // Miss in Set 7 toggles global target_way once
        push_fetch(set7_t0, "Set7 Miss (Toggles global target_way)");
        // Now a 3rd tag in Set 6 evicts Tag1 instead of Tag0!
        push_fetch(set6_t2, "Set6 Conflict Tag2 (Global toggle evicts Tag1)");
        push_fetch(set6_t0, "Set6 Verify Tag0 Still Resident (Hit)");
        push_fetch(set6_t1, "Set6 Verify Tag1 Was Evicted (Miss)");

        // --------------------------------------------------------------------
        // Phase D: Set Index & Tag Boundaries (Set 0, Set 31, Tag 0, Tag Max)
        // --------------------------------------------------------------------
        push_fetch(0x00000000U, "Boundary: Min Addr (Tag=0, Set=0, Off=0)");
        push_fetch(0x0000000CU, "Boundary: Hit Min Tag Set=0 Off=3");
        push_fetch(0xFFFFFE00U, "Boundary: Max Tag (0x7FFFFF), Set=0, Off=0");
        push_fetch(0xFFFFFE04U, "Boundary: Hit Max Tag Set=0 Off=1");
        push_fetch(0x000001F0U, "Boundary: Min Tag, Max Set=31, Off=0");
        push_fetch(0x000001FCU, "Boundary: Hit Min Tag, Max Set=31, Off=3");
        push_fetch(0xFFFFFFF0U, "Boundary: Max Tag, Max Set=31, Off=0");
        push_fetch(0xFFFFFFFCU, "Boundary: Hit Max Tag, Max Set=31, Off=3");
        // Verify both ways of Set 31 remain simultaneously cached
        push_fetch(0x000001F4U, "Boundary: 2-Way Hit Set=31 Min Tag");
        push_fetch(0xFFFFFFF8U, "Boundary: 2-Way Hit Set=31 Max Tag");

        // --------------------------------------------------------------------
        // Phase E: Idle Bubbles (cpu_req_valid = 0) & Lookahead Pre-Read
        // --------------------------------------------------------------------
        // Uncached PCs during idle must NOT stall or launch AXI AR bursts
        push_idle(0x40000080U, "Idle with uncached PC #1 (must not stall/refill)");
        push_idle(0x40000090U, "Idle with uncached PC #2 (must not stall/refill)");
        // Immediately follow idle with a cached hit (verifies pre-read during idle COMPARE)
        push_fetch(0xFFFFFFF0U, "Post-Idle 0-Cycle Hit (Set31 Max Tag)");
        push_fetch(0x00000004U, "Non-Seq Jump 0-Cycle Hit (Set0 Min Tag)");
        push_idle(0x400000A0U,  "Idle before Cold Miss");
        push_fetch(0x40000080U, "Verify PC #1 from Idle was NOT refilled (Cold Miss)");

        // --------------------------------------------------------------------
        // Phase F: Directed AXI4 Backpressure (Slow ARREADY & Stalled RVALID)
        // --------------------------------------------------------------------
        push_fetch(0x800000B0U, "AXI4 BP: AR wait=3c, R wait=0c", false, 3, 0);
        push_fetch(0x800000B4U, "Post-BP 0-Cycle Hit (off=1)");
        push_fetch(0x800000C8U, "AXI4 BP: AR wait=0c, R wait=2c/beat", false, 0, 2);
        push_fetch(0x800000CCU, "Post-BP 0-Cycle Hit (off=3)");
        push_fetch(0x800000DCU, "AXI4 BP: AR wait=4c, R wait=3c/beat", false, 4, 3);
        push_fetch(0x800000D0U, "Post-BP 0-Cycle Hit (off=0)");

        // --------------------------------------------------------------------
        // Phase G: Mid-Simulation Reset Invalidation
        // --------------------------------------------------------------------
        push_fetch(0x800000D4U, "Pre-Reset Hot Hit (Set13)");
        push_reset("Mid-sim reset (clears all valid bits)");
        // Re-fetch previously hot lines: MUST miss and refill after reset!
        push_fetch(0x800000D4U, "Post-Reset Re-Fetch (MUST Miss & Refill)");
        push_fetch(0x800000D8U, "Post-Reset 0-Cycle Hit (off=2)");
        push_fetch(0xFFFFFFF0U, "Post-Reset Re-Fetch Set31 (MUST Miss & Refill)");

        // --------------------------------------------------------------------
        // Phase H: Seeded Constrained-Random Instruction Fetch Stress
        // --------------------------------------------------------------------
        std::mt19937 rng(seed);
        const uint32_t hot_sets[4] = {0, 7, 15, 31};
        uint32_t cur_pc = 0x80001000U;

        for (int i = 0; i < 240; ++i) {
            uint32_t mode = rng() % 100;
            bool use_bp = (i >= 80); // First 80 random ops 0-wait AXI, next 160 with random AXI BP

            if (mode < 45) {
                // Sequential instruction fetch (PC + 4) — exercises 0-cycle hits and line crossings
                cur_pc = (cur_pc + 4U) & 0xFFFFFFFCU;
                // Keep within a moderate window so hits/evictions happen frequently
                if ((cur_pc & 0xFFFU) >= 0x600U) {
                    uint32_t s = hot_sets[rng() % 4];
                    uint32_t t = rng() % 4;
                    cur_pc = 0x80000000U + (t * 0x200U) + (s * 16U);
                }
                std::ostringstream oss;
                oss << "Rand[" << i << "] SEQ pc=" << fmt_hex32(cur_pc);
                push_fetch(cur_pc, oss.str(), use_bp);
            } else if (mode < 90) {
                // Constrained-random jump across 4 hot sets x 4 tags (frequent 2-way hits & evictions)
                uint32_t s = hot_sets[rng() % 4];
                uint32_t t = rng() % 4;
                uint32_t w = (rng() % 4) * 4U;
                cur_pc = 0x80000000U + (t * 0x200U) + (s * 16U) + w;
                std::ostringstream oss;
                oss << "Rand[" << i << "] JMP set=" << s << " tag=" << t << " off=" << (w >> 2);
                push_fetch(cur_pc, oss.str(), use_bp);
            } else {
                // Random idle bubble with arbitrary PC
                uint32_t idle_pc = (rng() & 0xFFFFFFFCU);
                std::ostringstream oss;
                oss << "Rand[" << i << "] IDLE pc=" << fmt_hex32(idle_pc);
                push_idle(idle_pc, oss.str());
            }
        }
    }

    bool has_next() const { return !stimulus_queue.empty(); }

    uint32_t peek_next_pc() const {
        if (stimulus_queue.empty()) return 0;
        return stimulus_queue.front().pc;
    }

    L1I_Stimulus next() {
        L1I_Stimulus s = stimulus_queue.front();
        stimulus_queue.pop_front();
        return s;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD: Spec-Derived 2-Way Toggle Cache Golden Reference
// ============================================================================
class L1I_Cache_Checker {
public:
    static constexpr int NUM_SETS = 32;
    static constexpr int NUM_WAYS = 2;

    bool     valid[NUM_WAYS][NUM_SETS]{};
    uint32_t tags[NUM_WAYS][NUM_SETS]{};
    int      target_way = 0;

    std::map<uint64_t, L1I_InTx> pending_in;

    int total_checked    = 0;
    int hit_count        = 0;
    int miss_count       = 0;
    int axi_ar_bursts    = 0;
    int pass_count       = 0;
    int fail_count       = 0;
    int protocol_errors  = 0;

    struct FailureRecord {
        uint64_t    seq_id = 0;
        uint64_t    cycle = 0;
        uint32_t    pc = 0;
        std::string reason;
    };
    std::vector<FailureRecord> failures;

    L1I_Cache_Checker() { reset_model(); }

    void reset_model() {
        for (int w = 0; w < NUM_WAYS; ++w) {
            for (int s = 0; s < NUM_SETS; ++s) {
                valid[w][s] = false;
                tags[w][s]  = 0;
            }
        }
        target_way = 0;
        pending_in.clear();
    }

    void record_protocol_error(uint64_t seq_id, uint64_t cycle, uint32_t pc, const std::string& msg) {
        protocol_errors++;
        fail_count++;
        failures.push_back({seq_id, cycle, pc, msg});
        std::cerr << "[FAIL] Cycle=" << cycle << " SEQ#" << seq_id
                  << " PC=" << fmt_hex32(pc) << " : " << msg << "\n";
    }

    void write_input(const L1I_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    bool lookup_hit(uint32_t pc) const {
        uint32_t tag   = (pc >> 9) & 0x7FFFFFU;
        uint32_t index = (pc >> 4) & 0x1FU;
        for (int w = 0; w < NUM_WAYS; ++w) {
            if (valid[w][index] && tags[w][index] == tag) {
                return true;
            }
        }
        return false;
    }

    void allocate_line(uint32_t pc) {
        uint32_t tag   = (pc >> 9) & 0x7FFFFFU;
        uint32_t index = (pc >> 4) & 0x1FU;
        valid[target_way][index] = true;
        tags[target_way][index]  = tag;
        target_way ^= 1;
    }

    std::string write_output(const L1I_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            std::string err = "FAIL [Unexpected output for unrecorded seq_id]";
            record_protocol_error(out_tx.seq_id, out_tx.complete_cycle, 0, err);
            return err;
        }
        const L1I_InTx in_tx = it->second;
        pending_in.erase(it);

        total_checked++;
        const uint32_t pc         = in_tx.cpu_pc;
        const uint32_t exp_instr  = backing_instr_word(pc);
        const uint32_t exp_araddr = pc & 0xFFFFFFF0U;
        const bool     exp_hit    = lookup_hit(pc);

        if (out_tx.saw_axi_ar) {
            axi_ar_bursts += out_tx.axi_ar_count;
        }

        std::vector<std::string> errs;

        if (!out_tx.protocol_err.empty()) {
            errs.push_back(out_tx.protocol_err);
        }

        // 1. Functional instruction word check
        if (out_tx.cpu_instr_out != exp_instr) {
            std::ostringstream oss;
            oss << "instr mismatch exp=" << fmt_hex32(exp_instr)
                << " got=" << fmt_hex32(out_tx.cpu_instr_out);
            errs.push_back(oss.str());
        }

        // 2. Hit / Miss & Exact Latency & AXI4 Refill check
        if (exp_hit) {
            hit_count++;
            if (out_tx.saw_axi_ar) {
                errs.push_back("expected 0-cycle HIT but observed AXI4 AR refill");
            }
            if (out_tx.latency_cycles != 1) {
                std::ostringstream oss;
                oss << "HIT latency exp=1c got=" << out_tx.latency_cycles << "c";
                errs.push_back(oss.str());
            }
        } else {
            miss_count++;
            if (!out_tx.saw_axi_ar || out_tx.axi_ar_count != 1) {
                std::ostringstream oss;
                oss << "expected 1 AXI4 AR refill on MISS, got ar_count=" << out_tx.axi_ar_count;
                errs.push_back(oss.str());
            } else {
                if (out_tx.axi_araddr != exp_araddr) {
                    std::ostringstream oss;
                    oss << "ARADDR mismatch exp=" << fmt_hex32(exp_araddr)
                        << " got=" << fmt_hex32(out_tx.axi_araddr);
                    errs.push_back(oss.str());
                }
                if (out_tx.axi_r_beats != 4) {
                    std::ostringstream oss;
                    oss << "AXI R beats exp=4 got=" << out_tx.axi_r_beats;
                    errs.push_back(oss.str());
                }
            }
            // Spec FSM miss latency:
            // 1(COMPARE miss) + (1 + W_ar)(AXI_AR_REQ) + (4 + W_r)(AXI_R_WAIT)
            // + 1(ALLOCATE) + 1(COMPARE hit) = 8 + W_ar + W_r cycles
            uint64_t exp_lat = 8ULL + out_tx.ar_wait_cycles + out_tx.r_wait_cycles;
            if (out_tx.latency_cycles != exp_lat) {
                std::ostringstream oss;
                oss << "MISS latency exp=" << exp_lat << "c (8+arW=" << out_tx.ar_wait_cycles
                    << "+rW=" << out_tx.r_wait_cycles << ") got=" << out_tx.latency_cycles << "c";
                errs.push_back(oss.str());
            }
            // Update golden cache model on miss allocation
            allocate_line(pc);
        }

        if (errs.empty()) {
            pass_count++;
            std::ostringstream ok;
            if (exp_hit) {
                ok << "HIT -> PASS (1c)";
            } else {
                ok << "MISS REFILL COMPLETE (" << out_tx.latency_cycles << "c) -> PASS";
            }
            return ok.str();
        } else {
            fail_count++;
            std::ostringstream bad;
            bad << "FAIL [";
            for (size_t i = 0; i < errs.size(); ++i) {
                if (i > 0) bad << "; ";
                bad << errs[i];
            }
            bad << "]";
            failures.push_back({out_tx.seq_id, out_tx.complete_cycle, pc, bad.str()});
            std::cerr << "[FAIL] Cycle=" << out_tx.complete_cycle
                      << " SEQ#" << out_tx.seq_id
                      << " PC=" << fmt_hex32(pc) << " : " << bad.str() << "\n";
            return bad.str();
        }
    }
};

// ============================================================================
// 2. DRIVER: Drives CPU Fetch Pins & AXI4 Read-Only Instruction Memory Slave
// ============================================================================
class L1I_Cache_Driver {
public:
    VL1I_Cache_dv* dut;
    std::mt19937   axi_rng;

    uint64_t     next_seq_id  = 1;
    bool         tx_in_flight = false;
    L1I_Stimulus cur_stim;
    int          reset_rem    = 0;

    // AXI4 Read Responder state
    enum class AxiState { IDLE, SEND_R };
    AxiState axi_state      = AxiState::IDLE;
    uint32_t axi_burst_addr = 0;
    uint8_t  axi_burst_len  = 3;
    uint8_t  axi_beat_idx   = 0;
    int      ar_wait_cnt    = 0;
    int      r_wait_cnt     = 0;

    L1I_Cache_Driver(VL1I_Cache_dv* d, uint32_t seed) : dut(d), axi_rng(seed ^ 0x9E3779B9U) {}

    void reset_axi_slave() {
        axi_state      = AxiState::IDLE;
        axi_burst_addr = 0;
        axi_burst_len  = 3;
        axi_beat_idx   = 0;
        ar_wait_cnt    = 0;
        r_wait_cnt     = 0;
        dut->m_axi_arready = 0;
        dut->m_axi_rvalid  = 0;
        dut->m_axi_rdata   = 0;
        dut->m_axi_rresp   = 0;
        dut->m_axi_rlast   = 0;
    }

    void drive_reset(uint32_t lookahead_pc) {
        dut->reset         = 1;
        dut->cpu_req_valid = 0;
        dut->cpu_pc        = 0;
        dut->cpu_next_pc   = lookahead_pc;
        tx_in_flight       = false;
        reset_axi_slave();
    }

    void arm_axi_wait_for_stim(const L1I_Stimulus& s) {
        if (s.fixed_ar_w > 0) {
            ar_wait_cnt = s.fixed_ar_w;
        } else if (s.axi_bp_en) {
            ar_wait_cnt = static_cast<int>(axi_rng() % 4U);
        } else {
            ar_wait_cnt = 0;
        }
    }

    int next_r_wait_for_stim(const L1I_Stimulus& s) {
        if (s.fixed_r_w > 0) return s.fixed_r_w;
        if (s.axi_bp_en)     return static_cast<int>(axi_rng() % 3U);
        return 0;
    }

    void drive_axi_outputs() {
        if (dut->reset) {
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 0;
            dut->m_axi_rdata   = 0;
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = 0;
            return;
        }

        if (axi_state == AxiState::IDLE) {
            dut->m_axi_arready = (ar_wait_cnt == 0) ? 1 : 0;
            dut->m_axi_rvalid  = 0;
            dut->m_axi_rdata   = 0;
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = 0;
        } else { // AxiState::SEND_R
            dut->m_axi_arready = 0;
            if (r_wait_cnt == 0) {
                uint32_t beat_addr = axi_burst_addr + (static_cast<uint32_t>(axi_beat_idx) << 2);
                dut->m_axi_rvalid  = 1;
                dut->m_axi_rdata   = backing_instr_word(beat_addr);
                dut->m_axi_rresp   = 0; // OKAY
                dut->m_axi_rlast   = (axi_beat_idx == axi_burst_len) ? 1 : 0;
            } else {
                dut->m_axi_rvalid  = 0;
                dut->m_axi_rdata   = 0;
                dut->m_axi_rresp   = 0;
                dut->m_axi_rlast   = 0;
            }
        }
    }

    void drive_cycle(L1I_Cache_Generator& gen) {
        // Handle multi-cycle mid-simulation reset
        if (reset_rem > 0) {
            drive_reset(gen.peek_next_pc());
            dut->eval();
            return;
        }

        if (!tx_in_flight) {
            if (gen.has_next()) {
                cur_stim = gen.next();
                if (cur_stim.do_reset) {
                    reset_rem = 3;
                    drive_reset(gen.peek_next_pc());
                    dut->eval();
                    return;
                }
                dut->reset         = 0;
                dut->cpu_pc        = cur_stim.pc;
                dut->cpu_req_valid = cur_stim.req_valid;
                if (cur_stim.req_valid) {
                    tx_in_flight = true;
                    next_seq_id++;
                    arm_axi_wait_for_stim(cur_stim);
                }
            } else {
                dut->reset         = 0;
                dut->cpu_pc        = 0;
                dut->cpu_req_valid = 0;
            }
        } else {
            // Hold CPU inputs stable while stalled
            dut->reset         = 0;
            dut->cpu_pc        = cur_stim.pc;
            dut->cpu_req_valid = 1;
        }

        drive_axi_outputs();
        dut->eval();

        // Drive lookahead `cpu_next_pc` per spec:
        //   - When stalled (cpu_stall == 1), hold `cpu_next_pc == cpu_pc` across the miss refill
        //     (including ALLOCATE).
        //   - When not stalled (cpu_stall == 0), present the upcoming cycle's PC for synchronous
        //     SRAM and tag/valid shadow pre-read.
        if (dut->cpu_stall) {
            dut->cpu_next_pc = dut->cpu_pc;
        } else {
            dut->cpu_next_pc = gen.peek_next_pc();
        }
        dut->eval();
    }

    void update_before_posedge() {
        if (reset_rem > 0) {
            reset_rem--;
            return;
        }

        // Update AXI4 slave state on posedge handshake
        if (axi_state == AxiState::IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                axi_burst_addr = dut->m_axi_araddr;
                axi_burst_len  = dut->m_axi_arlen;
                axi_beat_idx   = 0;
                axi_state      = AxiState::SEND_R;
                r_wait_cnt     = next_r_wait_for_stim(cur_stim);
            } else if (dut->m_axi_arvalid && ar_wait_cnt > 0) {
                ar_wait_cnt--;
            }
        } else { // AxiState::SEND_R
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (axi_beat_idx == axi_burst_len) {
                    axi_state   = AxiState::IDLE;
                    ar_wait_cnt = 0;
                } else {
                    axi_beat_idx++;
                    r_wait_cnt = next_r_wait_for_stim(cur_stim);
                }
            } else if (r_wait_cnt > 0) {
                r_wait_cnt--;
            }
        }

        // Retire CPU transaction when cpu_stall == 0
        if (tx_in_flight && !dut->cpu_stall) {
            tx_in_flight = false;
        }
    }

    bool busy() const { return tx_in_flight || (reset_rem > 0); }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Observes ONLY `const VL1I_Cache_dv* dut`)
// ============================================================================
class L1I_Cache_InMonitor {
public:
    const VL1I_Cache_dv* dut;

    uint64_t mon_seq_id            = 0;
    bool     prev_stalled          = false;
    bool     new_launch_this_cycle = false;
    L1I_InTx active_tx;

    explicit L1I_Cache_InMonitor(const VL1I_Cache_dv* d) : dut(d) {}

    L1I_InTx sample(uint64_t cycle, L1I_Cache_Checker& checker) {
        new_launch_this_cycle = false;

        if (dut->reset) {
            prev_stalled          = false;
            active_tx             = L1I_InTx{};
            active_tx.cpu_next_pc = dut->cpu_next_pc;
            checker.reset_model();
            return active_tx;
        }

        if (dut->cpu_req_valid) {
            if (!prev_stalled) {
                mon_seq_id++;
                active_tx.seq_id      = mon_seq_id;
                active_tx.start_cycle = cycle;
                active_tx.req_valid   = 1;
                active_tx.cpu_pc      = dut->cpu_pc;
                active_tx.cpu_next_pc = dut->cpu_next_pc;
                new_launch_this_cycle = true;
                checker.write_input(active_tx);
            } else {
                // Pin-level stability check during stall
                if (dut->cpu_pc != active_tx.cpu_pc) {
                    checker.record_protocol_error(
                        active_tx.seq_id, cycle, dut->cpu_pc,
                        "InMonitor: cpu_pc changed while cpu_stall was asserted");
                }
                active_tx.cpu_next_pc = dut->cpu_next_pc;
            }
            return active_tx;
        } else {
            if (prev_stalled) {
                checker.record_protocol_error(
                    active_tx.seq_id, cycle, active_tx.cpu_pc,
                    "InMonitor: cpu_req_valid deasserted while cpu_stall was active");
            }
            L1I_InTx idle_tx;
            idle_tx.seq_id      = 0;
            idle_tx.start_cycle = cycle;
            idle_tx.req_valid   = 0;
            idle_tx.cpu_pc      = dut->cpu_pc;
            idle_tx.cpu_next_pc = dut->cpu_next_pc;
            return idle_tx;
        }
    }

    void on_cycle_end() {
        if (dut->reset) {
            prev_stalled = false;
        } else {
            prev_stalled = (dut->cpu_req_valid != 0) && (dut->cpu_stall != 0);
        }
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Observes ONLY `const VL1I_Cache_dv* dut`)
// ============================================================================
class L1I_Cache_OutMonitor {
public:
    const VL1I_Cache_dv* dut;

    // Per-transaction AXI tracking
    bool     tx_saw_ar     = false;
    uint32_t tx_araddr     = 0;
    int      tx_ar_count   = 0;
    int      tx_r_beats    = 0;
    uint64_t tx_ar_waits   = 0;
    uint64_t tx_r_waits    = 0;
    std::array<uint32_t, 4> tx_r_words{0, 0, 0, 0};
    std::string tx_proto_err;

    // AXI4 AR channel stability tracker
    bool     prev_ar_pending = false;
    uint32_t prev_araddr     = 0;
    uint8_t  prev_arlen      = 0;
    uint8_t  prev_arsize     = 0;
    uint8_t  prev_arburst    = 0;

    explicit L1I_Cache_OutMonitor(const VL1I_Cache_dv* d) : dut(d) {}

    void reset_tx_accum() {
        tx_saw_ar   = false;
        tx_araddr   = 0;
        tx_ar_count = 0;
        tx_r_beats  = 0;
        tx_ar_waits = 0;
        tx_r_waits  = 0;
        tx_r_words  = {0, 0, 0, 0};
        tx_proto_err.clear();
    }

    void append_err(const std::string& e) {
        if (!tx_proto_err.empty()) tx_proto_err += "; ";
        tx_proto_err += e;
    }

    L1I_OutTx sample(const L1I_InTx& in_tx, bool new_launch, uint64_t cycle,
                     L1I_Cache_Checker& checker, std::string& verdict) {
        L1I_OutTx out;
        out.seq_id         = in_tx.seq_id;
        out.complete_cycle = cycle;
        out.latency_cycles = in_tx.req_valid ? (cycle - in_tx.start_cycle + 1) : 0;
        out.cpu_instr_out  = dut->cpu_instr_out;
        out.cpu_stall      = dut->cpu_stall;
        verdict.clear();

        if (dut->reset) {
            reset_tx_accum();
            prev_ar_pending = false;
            return out;
        }

        if (new_launch) {
            reset_tx_accum();
            // Spec COMPARE state: selects sram_dout[way] for cpu_instr_out (32'b0 on miss)
            if (dut->cpu_stall && dut->cpu_instr_out != 0U) {
                std::ostringstream oss;
                oss << "miss cycle cpu_instr_out exp=0x00000000 got=" << fmt_hex32(dut->cpu_instr_out);
                append_err(oss.str());
            }
        }

        // Idle cycle protocol checks (cpu_req_valid == 0)
        if (!in_tx.req_valid) {
            if (dut->cpu_stall != 0) {
                checker.record_protocol_error(0, cycle, dut->cpu_pc,
                                              "cpu_stall asserted while cpu_req_valid == 0");
                verdict = "FAIL [cpu_stall=1 during idle]";
            }
            if (dut->m_axi_arvalid || dut->m_axi_rready) {
                checker.record_protocol_error(0, cycle, dut->cpu_pc,
                                              "AXI4 activity observed while cpu_req_valid == 0");
                verdict = "FAIL [spurious AXI4 during idle]";
            }
            prev_ar_pending = false;
            return out;
        }

        // AXI4 AR / R mutual exclusion (distinct FSM states AXI_AR_REQ vs AXI_R_WAIT)
        if (dut->m_axi_arvalid && dut->m_axi_rready) {
            append_err("m_axi_arvalid and m_axi_rready asserted simultaneously");
        }

        // AXI4 AR channel stability & constant field verification
        if (prev_ar_pending) {
            if (!dut->m_axi_arvalid) {
                append_err("AXI4 violation: m_axi_arvalid dropped before m_axi_arready");
            } else if (dut->m_axi_araddr != prev_araddr ||
                       dut->m_axi_arlen != prev_arlen ||
                       dut->m_axi_arsize != prev_arsize ||
                       dut->m_axi_arburst != prev_arburst) {
                append_err("AXI4 violation: AR channel payload changed while waiting for arready");
            }
        }

        if (dut->m_axi_arvalid) {
            if ((dut->m_axi_araddr & 0xFU) != 0U) {
                append_err("m_axi_araddr not 16-byte aligned: " + fmt_hex32(dut->m_axi_araddr));
            }
            if (dut->m_axi_arlen != 3U) {
                append_err("m_axi_arlen exp=3 got=" + std::to_string(int(dut->m_axi_arlen)));
            }
            if (dut->m_axi_arsize != 2U) {
                append_err("m_axi_arsize exp=2 got=" + std::to_string(int(dut->m_axi_arsize)));
            }
            if (dut->m_axi_arburst != 1U) {
                append_err("m_axi_arburst exp=1 got=" + std::to_string(int(dut->m_axi_arburst)));
            }

            if (dut->m_axi_arready) {
                tx_saw_ar       = true;
                tx_araddr       = dut->m_axi_araddr;
                tx_ar_count++;
                prev_ar_pending = false;
            } else {
                tx_ar_waits++;
                prev_ar_pending = true;
                prev_araddr     = dut->m_axi_araddr;
                prev_arlen      = dut->m_axi_arlen;
                prev_arsize     = dut->m_axi_arsize;
                prev_arburst    = dut->m_axi_arburst;
            }
        } else {
            prev_ar_pending = false;
        }

        // AXI4 R channel observation
        if (dut->m_axi_rready) {
            if (dut->m_axi_rvalid) {
                if (tx_r_beats < 4) {
                    tx_r_words[tx_r_beats] = dut->m_axi_rdata;
                }
                tx_r_beats++;
            } else {
                tx_r_waits++;
            }
        }

        // Completion detection: cpu_req_valid == 1 && cpu_stall == 0
        if (!dut->cpu_stall) {
            out.saw_axi_ar     = tx_saw_ar;
            out.axi_araddr     = tx_araddr;
            out.axi_ar_count   = tx_ar_count;
            out.axi_r_beats    = tx_r_beats;
            out.ar_wait_cycles = tx_ar_waits;
            out.r_wait_cycles  = tx_r_waits;
            out.axi_r_words    = tx_r_words;
            out.protocol_err   = tx_proto_err;

            verdict = checker.write_output(out);
            reset_tx_accum();
        }
        return out;
    }
};

// ============================================================================
// Trace Logger: Cycle-Collapsed, Strictly Column-Aligned `L1I_Cache.trace`
// ============================================================================
class TraceLogger {
public:
    std::ofstream ofs;

    struct PendingRun {
        bool        active      = false;
        uint64_t    start_cycle = 0;
        uint64_t    end_cycle   = 0;
        std::string key;
        std::string cols;
        std::string base_event;
    } pending;

    static std::string fmt_cycle(uint64_t s, uint64_t e) {
        std::string txt = (s == e) ? std::to_string(s)
                                   : (std::to_string(s) + ".." + std::to_string(e));
        std::ostringstream oss;
        oss << std::setw(9) << std::setfill(' ') << txt;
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

        ofs << "============================================================================================================================================\n";
        ofs << " L1I_Cache CYCLE-COLLAPSED I/O & SEQUENCE TRACE LOG (Black-Box DV) | Test Seed: 0x"
            << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "============================================================================================================================================\n";
        // Exact column widths:
        //   Cycle(11) | SeqID(10) | Op(7) | CPU PC(12) | Next PC(12) || InstrOut(12) | AXI4 Activity(20) | Event & Verdict
        ofs << "   Cycle   |  SeqID   |  Op   |   CPU PC   |  Next PC   ||  InstrOut  |   AXI4 Activity    | Event & Verdict\n";
        ofs << "-----------+----------+-------+------------+------------++------------+--------------------+----------------------------------------\n";
        return true;
    }

    static std::string format_axi_activity(const VL1I_Cache_dv* dut, bool& has_bus_beat) {
        has_bus_beat = false;
        if (dut->reset) return "-";
        std::ostringstream oss;
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            has_bus_beat = true;
            oss << "AR[" << fmt_hex32(dut->m_axi_araddr) << ",L=" << int(dut->m_axi_arlen) << "]";
        } else if (dut->m_axi_rvalid && dut->m_axi_rready) {
            has_bus_beat = true;
            oss << "R[" << fmt_hex32(dut->m_axi_rdata) << (dut->m_axi_rlast ? ",LAST]" : "]");
        } else if (dut->m_axi_arvalid) {
            oss << "AR_WAIT";
        } else if (dut->m_axi_rready) {
            oss << "R_WAIT";
        } else if (dut->cpu_stall) {
            oss << "FSM/ALLOC";
        } else {
            oss << "-";
        }
        return oss.str();
    }

    void log_cycle(uint64_t cycle, const VL1I_Cache_dv* dut, bool new_launch,
                   const L1I_InTx& in_tx, const L1I_OutTx& out_tx, const std::string& verdict) {
        if (!ofs.is_open()) return;

        bool rst    = (dut->reset != 0);
        bool active = (!rst && in_tx.req_valid != 0);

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

        const char* op_str = rst ? "RESET" : (active ? "FETCH" : "IDLE ");
        const std::string dash10 = "    -     ";
        std::string col_pc    = rst ? dash10 : fmt_hex32(in_tx.cpu_pc);
        std::string col_npc   = fmt_hex32(in_tx.cpu_next_pc);
        std::string col_instr = (active && !out_tx.cpu_stall) ? fmt_hex32(out_tx.cpu_instr_out) : dash10;

        bool has_bus_beat = false;
        std::string axi_str = format_axi_activity(dut, has_bus_beat);

        std::ostringstream cols_ss;
        cols_ss << seq_str << "| " << op_str << " | " << col_pc << " | " << col_npc
                << " || " << col_instr << " | "
                << std::left << std::setw(18) << std::setfill(' ') << axi_str << std::right << " |";
        std::string cols = cols_ss.str();

        bool is_fail = (verdict.find("FAIL") != std::string::npos);
        bool collapsible = false;
        std::string collapse_key;
        std::string event_str;

        if (rst && !is_fail) {
            collapsible  = true;
            collapse_key = "RESET:" + col_npc;
            event_str    = "DUT Reset asserted";
        } else if (!active && !has_bus_beat && !is_fail) {
            collapsible  = true;
            collapse_key = "IDLE:" + col_pc + ":" + col_npc;
            event_str    = "Idle bubble";
        } else if (active && out_tx.cpu_stall && !new_launch && !has_bus_beat && !is_fail) {
            collapsible  = true;
            collapse_key = "STALL#" + std::to_string(in_tx.seq_id) + ":" + axi_str;
            event_str    = "STALL";
        } else {
            if (!out_tx.cpu_stall) {
                event_str = verdict;
            } else if (new_launch) {
                event_str = "LAUNCH MISS -> STALL";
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
            pending.active      = true;
            pending.start_cycle = cycle;
            pending.end_cycle   = cycle;
            pending.key         = collapse_key;
            pending.cols        = cols;
            pending.base_event  = event_str;
            return;
        }

        flush_pending();
        ofs << " " << fmt_cycle(cycle, cycle) << " |" << cols << " " << event_str << "\n";
    }

    void log_footer(const L1I_Cache_Checker& chk, uint64_t total_cycles, uint32_t seed) {
        if (!ofs.is_open()) return;
        flush_pending();
        ofs << "============================================================================================================================================\n";
        ofs << " TRACE SUMMARY: Seed=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase
            << " | Total Cycles=" << total_cycles
            << " | Seq Verified=" << chk.total_checked
            << " | Hits=" << chk.hit_count
            << " | Misses=" << chk.miss_count
            << " | AXI AR Refills=" << chk.axi_ar_bursts
            << " | Passed=" << chk.pass_count
            << " | Failed=" << chk.fail_count << "\n";
        ofs << "============================================================================================================================================\n";
        ofs.flush();
    }
};

// ============================================================================
// Top-Level Simulation Runner
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    bool        vcd_trace       = false;
    bool        seed_provided   = false;
    uint32_t    seed            = 0;
    std::string trace_file_path = "../L1I_Cache.trace";

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--trace" || arg == "--vcd") {
            vcd_trace = true;
        } else if (arg == "--trace-file" && i + 1 < argc) {
            trace_file_path = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            seed          = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
            seed_provided = true;
        }
    }

    if (!seed_provided) {
        std::random_device rd;
        seed = rd();
        if (seed == 0) seed = 1;
    }

    VL1I_Cache_dv* dut = new VL1I_Cache_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("L1I_Cache_waveform.vcd");
    }

    L1I_Cache_Generator  generator;
    L1I_Cache_Driver     driver(dut, seed);
    L1I_Cache_InMonitor  in_mon(dut);
    L1I_Cache_OutMonitor out_mon(dut);
    L1I_Cache_Checker    checker;
    TraceLogger          trace_log;

    if (!trace_log.open(trace_file_path, seed)) {
        std::cerr << "[ERROR] Could not open trace output file: " << trace_file_path << "\n";
        return 1;
    }

    generator.generate_all(seed);

    uint64_t sim_time = 0;
    uint64_t cycle    = 0;

    auto posedge_clk = [&]() {
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
    };

    // 1. Initial Reset Sequence (3 cycles, pre-presenting first fetch PC on cpu_next_pc)
    for (int r = 0; r < 3; ++r) {
        driver.drive_reset(generator.peek_next_pc());
        dut->eval();
        std::string verdict;
        L1I_InTx  in_s  = in_mon.sample(cycle, checker);
        L1I_OutTx out_s = out_mon.sample(in_s, false, cycle, checker, verdict);
        trace_log.log_cycle(cycle, dut, false, in_s, out_s, verdict);
        in_mon.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    // 2. Main Stimulus & Passive Pin-Level Monitoring Loop
    const uint64_t max_cycles = 20000;
    while ((generator.has_next() || driver.busy()) && cycle < max_cycles) {
        driver.drive_cycle(generator);

        std::string verdict;
        L1I_InTx  in_s  = in_mon.sample(cycle, checker);
        L1I_OutTx out_s = out_mon.sample(in_s, in_mon.new_launch_this_cycle, cycle, checker, verdict);

        trace_log.log_cycle(cycle, dut, in_mon.new_launch_this_cycle, in_s, out_s, verdict);

        in_mon.on_cycle_end();
        driver.update_before_posedge();
        posedge_clk();
        cycle++;
    }

    if (cycle >= max_cycles) {
        std::cerr << "[TIMEOUT] Simulation hit max_cycles=" << max_cycles
                  << " while waiting for L1I_Cache completion!\n";
        checker.fail_count++;
    }

    trace_log.log_footer(checker, cycle, seed);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " L1I_Cache Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed               : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Total Simulation Cycles : " << cycle << "\n";
    std::cout << " Sequences Verified      : " << checker.total_checked << "\n";
    std::cout << " Cache Hits / Misses     : " << checker.hit_count << " / " << checker.miss_count << "\n";
    std::cout << " AXI4 Line Refills (AR)  : " << checker.axi_ar_bursts << "\n";
    std::cout << " Passed                  : " << checker.pass_count << "\n";
    std::cout << " Failed                  : " << checker.fail_count << "\n";
    std::cout << " Trace File              : verif/Fetch/L1I_Cache/L1I_Cache.trace\n";
    std::cout << "========================================================\n";

    return (checker.fail_count == 0 && checker.total_checked > 0) ? 0 : 1;
}
