// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: RV32M (Execute)
// Location: verif/Execute/RV32M/RV32M_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/RV32M.json
//   - docs/rtl_docs_db/Execute/SRT_Radix4_Divider.json
//
// Architecture:
//   1. RV32M_Generator  : Generates directed, corner-case, and random RV32M ops
//   2. RV32M_Driver     : Assigns Sequence ID (seq_id) & drives DUT inputs
//   3. RV32M_InMonitor  : Samples driven inputs cycle-by-cycle -> RV32M.trace & Checker
//   4. RV32M_OutMonitor : Samples DUT outputs cycle-by-cycle  -> RV32M.trace & Checker
//   5. RV32M_Checker    : Golden reference model verifying DUT outputs per seq_id
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VRV32M_dv.h"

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

// Documented funct3 encodings for RV32M
enum RV32M_Op : uint8_t {
    OP_MUL    = 0b000,
    OP_MULH   = 0b001,
    OP_MULHSU = 0b010,
    OP_MULHU  = 0b011,
    OP_DIV    = 0b100,
    OP_DIVU   = 0b101,
    OP_REM    = 0b110,
    OP_REMU   = 0b111
};

static const char* op_mnemonic(uint8_t funct3, uint8_t start) {
    if (!start) return "IDLE  ";
    switch (funct3 & 0x7) {
        case OP_MUL:    return "MUL   ";
        case OP_MULH:   return "MULH  ";
        case OP_MULHSU: return "MULHSU";
        case OP_MULHU:  return "MULHU ";
        case OP_DIV:    return "DIV   ";
        case OP_DIVU:   return "DIVU  ";
        case OP_REM:    return "REM   ";
        case OP_REMU:   return "REMU  ";
        default:        return "UNKN  ";
    }
}

// ============================================================================
// Transaction Definitions (Keyed by Sequence ID `seq_id`)
// ============================================================================
struct RV32M_InTx {
    uint64_t seq_id = 0;       // Assigned by Driver when issued to DUT
    uint64_t start_cycle = 0;  // Cycle when instruction was first driven
    uint8_t  start = 0;
    uint8_t  funct3 = 0;
    uint32_t rs1 = 0;
    uint32_t rs2 = 0;
    std::string tag;           // Description of the test vector
};

struct RV32M_OutTx {
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0; // Total cycles held in EX until valid==1
    uint32_t result = 0;
    uint8_t  busy = 0;
    uint8_t  valid = 0;
};

// ============================================================================
// 1. GENERATOR: Produces Directed, Corner-Case, and Random Stimulus Sequence
// ============================================================================
class RV32M_Generator {
public:
    std::queue<RV32M_InTx> stimulus_queue;

    void push_op(uint8_t funct3, uint32_t rs1, uint32_t rs2, const std::string& tag) {
        RV32M_InTx tx;
        tx.start  = 1;
        tx.funct3 = funct3 & 0x7;
        tx.rs1    = rs1;
        tx.rs2    = rs2;
        tx.tag    = tag;
        stimulus_queue.push(tx);
    }

    void push_idle(const std::string& tag = "Idle bubble") {
        RV32M_InTx tx;
        tx.start  = 0;
        tx.funct3 = 0;
        tx.rs1    = 0;
        tx.rs2    = 0;
        tx.tag    = tag;
        stimulus_queue.push(tx);
    }

    void generate_all(uint32_t seed = 0x20261114) {
        // --- A. Directed Basic Sanity Tests (All 8 RV32M Instructions) ---
        push_op(OP_MUL,    12, 15,                 "Directed: MUL basic (12 * 15 = 180)");
        push_op(OP_MUL,    0xFFFFFFF6U, 15,        "Directed: MUL negative (-10 * 15 = -150)");
        push_op(OP_MULH,   0x40000000U, 4,         "Directed: MULH signed high word");
        push_op(OP_MULH,   0xFFFFFFFEU, 0xFFFFFFFCU, "Directed: MULH (-2 * -4 = +8 -> hi=0)");
        push_op(OP_MULHSU, 0xFFFFFFFFU, 2,         "Directed: MULHSU (-1 * 2 = -2 -> hi=0xFFFFFFFF)");
        push_op(OP_MULHU,  0x80000000U, 2,         "Directed: MULHU (0x80000000 * 2 -> hi=1)");

        push_idle("Inter-op idle cycle");

        push_op(OP_DIV,    100, 7,                 "Directed: DIV (+100 / +7 = +14)");
        push_op(OP_DIV,    0xFFFFFF9CU, 7,         "Directed: DIV (-100 / +7 = -14)");
        push_op(OP_DIV,    100, 0xFFFFFFF9U,       "Directed: DIV (+100 / -7 = -14)");
        push_op(OP_DIV,    0xFFFFFF9CU, 0xFFFFFFF9U, "Directed: DIV (-100 / -7 = +14)");
        push_op(OP_DIVU,   0x80000000U, 2,         "Directed: DIVU (0x80000000 / 2 = 0x40000000)");
        push_op(OP_REM,    100, 7,                 "Directed: REM (+100 % +7 = +2)");
        push_op(OP_REM,    0xFFFFFF9CU, 7,         "Directed: REM (-100 % +7 = -2)");
        push_op(OP_REM,    100, 0xFFFFFFF9U,       "Directed: REM (+100 % -7 = +2)");
        push_op(OP_REM,    0xFFFFFF9CU, 0xFFFFFFF9U, "Directed: REM (-100 % -7 = -2)");
        push_op(OP_REMU,   0x80000003U, 4,         "Directed: REMU (0x80000003 % 4 = 3)");

        // --- B. Documented Corner & Boundary Cases ---
        // 1. Divide-by-zero (documented 1-cycle hardware bypass in SRT_Radix4_Divider)
        push_op(OP_DIV,    0x12345678U, 0,         "Corner: DIV by zero (+dividend)");
        push_op(OP_DIV,    0x87654321U, 0,         "Corner: DIV by zero (-dividend)");
        push_op(OP_DIVU,   0xCAFEBABEU, 0,         "Corner: DIVU by zero");
        push_op(OP_REM,    0x12345678U, 0,         "Corner: REM by zero (+dividend)");
        push_op(OP_REM,    0x87654321U, 0,         "Corner: REM by zero (-dividend)");
        push_op(OP_REMU,   0xCAFEBABEU, 0,         "Corner: REMU by zero");

        // 2. Signed Division Overflow (INT32_MIN / -1 and INT32_MIN % -1)
        push_op(OP_DIV,    0x80000000U, 0xFFFFFFFFU, "Corner: DIV signed overflow (INT32_MIN / -1)");
        push_op(OP_REM,    0x80000000U, 0xFFFFFFFFU, "Corner: REM signed overflow (INT32_MIN % -1)");

        // 3. Extremes (0, 1, -1, INT32_MIN, INT32_MAX, UINT32_MAX)
        const uint32_t corners[] = {0U, 1U, 0xFFFFFFFFU, 0x7FFFFFFFU, 0x80000000U};
        for (uint8_t op = 0; op < 8; ++op) {
            for (uint32_t a : corners) {
                for (uint32_t b : {1U, 0xFFFFFFFFU, 0x7FFFFFFFU, 0x80000000U}) {
                    std::ostringstream oss;
                    oss << "Boundary: " << op_mnemonic(op, 1) << " rs1=0x" << std::hex << a << " rs2=0x" << b;
                    push_op(op, a, b, oss.str());
                }
            }
        }

        // --- C. Constrained-Random Sequence ---
        std::mt19937 rng(seed);
        std::uniform_int_distribution<uint32_t> val_dist(0, 0xFFFFFFFFU);
        std::uniform_int_distribution<int> op_dist(0, 7);

        for (int i = 0; i < 64; ++i) {
            uint8_t op = static_cast<uint8_t>(op_dist(rng));
            uint32_t a = val_dist(rng);
            uint32_t b = val_dist(rng);
            std::ostringstream oss;
            oss << "Random[" << i << "] " << op_mnemonic(op, 1);
            push_op(op, a, b, oss.str());
            if (i % 11 == 0) {
                push_idle("Random inter-instruction idle bubble");
            }
        }
    }

    bool has_next() const { return !stimulus_queue.empty(); }
    RV32M_InTx next() {
        RV32M_InTx tx = stimulus_queue.front();
        stimulus_queue.pop();
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD: Golden Reference Model (Strictly from Documentation)
// ============================================================================
class RV32M_Checker {
public:
    std::map<uint64_t, RV32M_InTx> active_transactions;
    int total_checked = 0;
    int pass_count = 0;
    int fail_count = 0;

    struct GoldenExpected {
        uint32_t result;
        uint64_t expected_latency; // In cycles (1 for MUL*, 1 for div-by-zero after clock, 18 for normal DIV/REM)
    };

    static GoldenExpected compute_golden(const RV32M_InTx& tx) {
        GoldenExpected g{0, 1};
        uint32_t a_u = tx.rs1;
        uint32_t b_u = tx.rs2;
        int32_t  a_s = static_cast<int32_t>(tx.rs1);
        int32_t  b_s = static_cast<int32_t>(tx.rs2);

        switch (tx.funct3 & 0x7) {
            case OP_MUL: {
                int64_t prod = static_cast<int64_t>(a_s) * static_cast<int64_t>(b_s);
                g.result = static_cast<uint32_t>(prod & 0xFFFFFFFFULL);
                g.expected_latency = 1;
                break;
            }
            case OP_MULH: {
                int64_t prod = static_cast<int64_t>(a_s) * static_cast<int64_t>(b_s);
                g.result = static_cast<uint32_t>((static_cast<uint64_t>(prod) >> 32) & 0xFFFFFFFFULL);
                g.expected_latency = 1;
                break;
            }
            case OP_MULHSU: {
                int64_t prod = static_cast<int64_t>(a_s) * static_cast<int64_t>(static_cast<uint64_t>(b_u));
                g.result = static_cast<uint32_t>((static_cast<uint64_t>(prod) >> 32) & 0xFFFFFFFFULL);
                g.expected_latency = 1;
                break;
            }
            case OP_MULHU: {
                uint64_t prod = static_cast<uint64_t>(a_u) * static_cast<uint64_t>(b_u);
                g.result = static_cast<uint32_t>((prod >> 32) & 0xFFFFFFFFULL);
                g.expected_latency = 1;
                break;
            }
            case OP_DIV: {
                if (b_u == 0) {
                    g.result = 0xFFFFFFFFU;
                    g.expected_latency = 2; // IDLE launch cycle + 1 clock edge bypass
                } else if (a_u == 0x80000000U && b_u == 0xFFFFFFFFU) {
                    g.result = 0x80000000U;
                    g.expected_latency = 19; // IDLE + 16 DIVIDING + FINISH
                } else {
                    g.result = static_cast<uint32_t>(a_s / b_s);
                    g.expected_latency = 19;
                }
                break;
            }
            case OP_DIVU: {
                if (b_u == 0) {
                    g.result = 0xFFFFFFFFU;
                    g.expected_latency = 2;
                } else {
                    g.result = a_u / b_u;
                    g.expected_latency = 19;
                }
                break;
            }
            case OP_REM: {
                if (b_u == 0) {
                    g.result = a_u;
                    g.expected_latency = 2;
                } else if (a_u == 0x80000000U && b_u == 0xFFFFFFFFU) {
                    g.result = 0U;
                    g.expected_latency = 19;
                } else {
                    g.result = static_cast<uint32_t>(a_s % b_s);
                    g.expected_latency = 19;
                }
                break;
            }
            case OP_REMU: {
                if (b_u == 0) {
                    g.result = a_u;
                    g.expected_latency = 2;
                } else {
                    g.result = a_u % b_u;
                    g.expected_latency = 19;
                }
                break;
            }
        }
        return g;
    }

    void write_input(const RV32M_InTx& in_tx) {
        active_transactions[in_tx.seq_id] = in_tx;
    }

    std::string write_output(const RV32M_OutTx& out_tx) {
        auto it = active_transactions.find(out_tx.seq_id);
        if (it == active_transactions.end()) {
            fail_count++;
            std::cerr << "[CHECKER-FAIL] Output observed for unknown seq_id=" << out_tx.seq_id << "\n";
            return "FAIL(Unknown SeqID)";
        }

        const RV32M_InTx& in_tx = it->second;
        GoldenExpected exp = compute_golden(in_tx);
        total_checked++;

        bool res_ok  = (out_tx.result == exp.result);
        bool busy_ok = (out_tx.busy == 0); // Documented: busy must be 0 when valid is 1
        bool lat_ok  = (out_tx.latency_cycles == exp.expected_latency);

        std::ostringstream verdict;
        if (res_ok && busy_ok && lat_ok) {
            pass_count++;
            verdict << "PASS [exp=0x" << std::hex << std::setw(8) << std::setfill('0') << exp.result
                    << ", lat=" << std::dec << out_tx.latency_cycles << "c]";
        } else {
            fail_count++;
            verdict << "FAIL [exp=0x" << std::hex << std::setw(8) << std::setfill('0') << exp.result
                    << " got=0x" << std::setw(8) << out_tx.result
                    << ", exp_lat=" << std::dec << exp.expected_latency << "c got_lat=" << out_tx.latency_cycles << "c"
                    << ", busy=" << int(out_tx.busy) << "]";
            std::cerr << "[CHECKER-FAIL] SeqID#" << in_tx.seq_id << " (" << in_tx.tag << "): "
                      << verdict.str() << "\n";
        }

        active_transactions.erase(it);
        return verdict.str();
    }
};

// ============================================================================
// 2. DRIVER: Assigns Sequence IDs (`seq_id`) & Drives DUT Input Pins
// ============================================================================
class RV32M_Driver {
public:
    VRV32M_dv* dut;
    uint64_t next_seq_id = 1;
    bool tx_in_flight = false;
    RV32M_InTx current_tx;
    bool new_launch_this_cycle = false;

    explicit RV32M_Driver(VRV32M_dv* d) : dut(d) {}

    void drive_reset() {
        dut->reset  = 1;
        dut->start  = 0;
        dut->funct3 = 0;
        dut->rs1    = 0;
        dut->rs2    = 0;
        tx_in_flight = false;
        new_launch_this_cycle = false;
        current_tx = RV32M_InTx{};
    }

    // Drive next instruction if DUT is not stalled from a previous multi-cycle op
    bool drive_cycle(RV32M_Generator& gen, uint64_t cycle_num) {
        dut->reset = 0;
        new_launch_this_cycle = false;

        if (!tx_in_flight) {
            if (!gen.has_next()) {
                dut->start  = 0;
                dut->funct3 = 0;
                dut->rs1    = 0;
                dut->rs2    = 0;
                current_tx = RV32M_InTx{};
                return false;
            }
            current_tx = gen.next();
            current_tx.start_cycle = cycle_num;
            if (current_tx.start) {
                current_tx.seq_id = next_seq_id++;
                tx_in_flight = true;
                new_launch_this_cycle = true;
            } else {
                current_tx.seq_id = 0; // Idle cycle
                tx_in_flight = false;
            }
        }

        // Apply inputs to DUT pins (held stable across stall cycles when tx_in_flight is true)
        dut->start  = current_tx.start;
        dut->funct3 = current_tx.funct3;
        dut->rs1    = current_tx.rs1;
        dut->rs2    = current_tx.rs2;
        return true;
    }

    // Called at end of cycle after monitors sample outputs
    void on_cycle_end() {
        if (tx_in_flight && dut->valid && !dut->busy) {
            tx_in_flight = false;
        }
    }
};

// ============================================================================
// 3. PASSIVE INPUT & OUTPUT MONITORS (Observe ONLY DUT Pins)
// ============================================================================
class RV32M_InMonitor {
public:
    const VRV32M_dv* dut;
    uint64_t mon_seq_id = 0;
    bool in_flight = false;
    bool new_launch_this_cycle = false;
    RV32M_InTx latched_tx;

    explicit RV32M_InMonitor(const VRV32M_dv* d) : dut(d) {}

    RV32M_InTx sample(uint64_t cycle_num, RV32M_Checker& checker) {
        new_launch_this_cycle = false;

        RV32M_InTx sampled;
        sampled.start  = dut->start;
        sampled.funct3 = dut->funct3;
        sampled.rs1    = dut->rs1;
        sampled.rs2    = dut->rs2;

        if (dut->reset) {
            in_flight = false;
            sampled.seq_id = 0;
            sampled.start_cycle = cycle_num;
            return sampled;
        }

        if (!in_flight) {
            if (dut->start) {
                mon_seq_id++;
                in_flight = true;
                new_launch_this_cycle = true;
                sampled.seq_id = mon_seq_id;
                sampled.start_cycle = cycle_num;
                sampled.tag = op_mnemonic(sampled.funct3, sampled.start);
                latched_tx = sampled;
                checker.write_input(sampled);
            } else {
                sampled.seq_id = 0;
                sampled.start_cycle = cycle_num;
            }
        } else {
            sampled.seq_id = latched_tx.seq_id;
            sampled.start_cycle = latched_tx.start_cycle;
            sampled.tag = latched_tx.tag;

            // Verify pin-stability rule while stalled
            if (sampled.start != latched_tx.start || sampled.funct3 != latched_tx.funct3 ||
                sampled.rs1 != latched_tx.rs1 || sampled.rs2 != latched_tx.rs2) {
                checker.fail_count++;
                std::cerr << "[INMON-PROTOCOL-FAIL] Cycle " << cycle_num
                          << ": Input pins changed while instruction SEQ#" << sampled.seq_id
                          << " was stalled in flight!\n";
            }
        }
        return sampled;
    }

    void on_cycle_end() {
        if (!dut->reset && in_flight && dut->valid && !dut->busy) {
            in_flight = false;
        }
    }
};

class RV32M_OutMonitor {
public:
    const VRV32M_dv* dut;
    explicit RV32M_OutMonitor(const VRV32M_dv* d) : dut(d) {}

    RV32M_OutTx sample(const RV32M_InTx& in_sampled, uint64_t cycle_num,
                       RV32M_Checker& checker, std::string& out_verdict) {
        RV32M_OutTx out;
        out.seq_id         = in_sampled.seq_id;
        out.complete_cycle = cycle_num;
        out.latency_cycles = (in_sampled.seq_id > 0) ? (cycle_num - in_sampled.start_cycle + 1) : 0;
        out.result         = dut->result;
        out.busy           = dut->busy;
        out.valid          = dut->valid;

        out_verdict.clear();
        if (!dut->reset && dut->start && out.valid) {
            out_verdict = checker.write_output(out);
        }
        return out;
    }
};

// ============================================================================
// Trace Logger: Writes Cycle-Collapsed I/O Table to `RV32M.trace`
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

    static std::string strip_pass_details(const std::string& verdict) {
        if (verdict.rfind("PASS", 0) == 0) return "PASS";
        return verdict;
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

        ofs << "=====================================================================================================\n";
        ofs << " RV32M CYCLE-COLLAPSED I/O & SEQUENCE TRACE LOG (Black-Box DV) | Test Seed: 0x"
            << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "=====================================================================================================\n";
        ofs << "   Cycle   |  SeqID   |   Op   |  rs1 (Hex) |  rs2 (Hex) || result (Hex) | Event & Verdict\n";
        ofs << "-----------+----------+--------+------------+------------++--------------+---------------------------\n";
        return true;
    }

    void log_cycle(uint64_t cycle, bool rst, bool new_launch,
                   const RV32M_InTx& in_tx, const RV32M_OutTx& out_tx,
                   const std::string& verdict) {
        if (!ofs.is_open()) return;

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

        bool active = (!rst && in_tx.start);
        std::string col_rs1 = active ? fmt_hex32(in_tx.rs1) : "    -     ";
        std::string col_rs2 = active ? fmt_hex32(in_tx.rs2) : "    -     ";
        std::string col_res = (active && out_tx.valid) ? (" " + fmt_hex32(out_tx.result) + " ") : "     -      ";

        std::ostringstream cols_ss;
        cols_ss << seq_str << "| " << op_mnemonic(in_tx.funct3, active ? 1 : 0)
                << " | " << col_rs1 << " | " << col_rs2 << " || " << col_res << " |";
        std::string cols = cols_ss.str();

        bool is_fail = (!verdict.empty() && verdict.rfind("PASS", 0) != 0);
        bool collapsible = false;
        std::string collapse_key;
        std::string event_str;

        if (rst && !is_fail) {
            collapsible = true;
            collapse_key = "RESET";
            event_str = "DUT Reset asserted";
        } else if (!active && !is_fail) {
            collapsible = true;
            collapse_key = "IDLE";
            event_str = "Idle bubble";
        } else if (active && !out_tx.valid && !new_launch && !is_fail) {
            collapsible = true;
            collapse_key = "STALL#" + std::to_string(in_tx.seq_id);
            event_str = "STALLED (busy=" + std::to_string(int(out_tx.busy)) + ")";
        } else {
            std::string short_v = strip_pass_details(verdict);
            if (out_tx.valid) {
                if (new_launch) {
                    event_str = short_v + " (1c)";
                } else {
                    event_str = "COMPLETE (" + std::to_string(out_tx.latency_cycles) + "c) -> " + short_v;
                }
            } else {
                event_str = "LAUNCH -> STALL (busy=" + std::to_string(int(out_tx.busy)) + ")";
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

    void log_footer(const RV32M_Checker& chk, uint64_t total_cycles, uint32_t seed) {
        if (!ofs.is_open()) return;
        flush_pending();
        ofs << "=====================================================================================================\n";
        ofs << " TRACE SUMMARY: Seed=0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase
            << " | Total Cycles=" << total_cycles
            << " | Instructions Verified=" << chk.total_checked
            << " | Passed=" << chk.pass_count
            << " | Failed=" << chk.fail_count << "\n";
        ofs << "=====================================================================================================\n";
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
    std::string trace_file_path = "../RV32M.trace";

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--trace") {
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

    VRV32M_dv* dut = new VRV32M_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("RV32M_waveform.vcd");
    }

    RV32M_Generator  generator;
    RV32M_Driver     driver(dut);
    RV32M_InMonitor  in_mon(dut);
    RV32M_OutMonitor out_mon(dut);
    RV32M_Checker    checker;
    TraceLogger      trace_log;

    if (!trace_log.open(trace_file_path, seed)) {
        std::cerr << "[ERROR] Could not open trace output file: " << trace_file_path << "\n";
        return 1;
    }

    generator.generate_all(seed);

    uint64_t sim_time = 0;
    uint64_t cycle = 0;

    auto step_Combinational = [&]() {
        dut->eval();
    };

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
        step_Combinational();
        std::string verdict;
        RV32M_InTx  in_s  = in_mon.sample(cycle, checker);
        RV32M_OutTx out_s = out_mon.sample(in_s, cycle, checker, verdict);
        trace_log.log_cycle(cycle, true, false, in_s, out_s, verdict);
        in_mon.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    // 2. Main stimulus & monitoring loop
    const uint64_t max_cycles = 10000;
    while ((generator.has_next() || driver.tx_in_flight) && cycle < max_cycles) {
        driver.drive_cycle(generator, cycle);
        step_Combinational();

        std::string verdict;
        RV32M_InTx  in_s  = in_mon.sample(cycle, checker);
        RV32M_OutTx out_s = out_mon.sample(in_s, cycle, checker, verdict);

        trace_log.log_cycle(cycle, false, in_mon.new_launch_this_cycle, in_s, out_s, verdict);

        in_mon.on_cycle_end();
        driver.on_cycle_end();
        posedge_clk();
        cycle++;
    }

    if (cycle >= max_cycles) {
        std::cerr << "[TIMEOUT] Simulation hit max_cycles=" << max_cycles
                  << " while waiting for DUT completion!\n";
        checker.fail_count++;
    }

    trace_log.log_footer(checker, cycle, seed);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    std::cout << "========================================================\n";
    std::cout << " RV32M Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed               : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Total Simulation Cycles : " << cycle << "\n";
    std::cout << " Sequences Verified      : " << checker.total_checked << "\n";
    std::cout << " Passed                  : " << checker.pass_count << "\n";
    std::cout << " Failed                  : " << checker.fail_count << "\n";
    std::cout << " Trace File              : verif/Execute/RV32M/RV32M.trace\n";
    std::cout << "========================================================\n";

    return (checker.fail_count == 0 && checker.total_checked > 0) ? 0 : 1;
}
