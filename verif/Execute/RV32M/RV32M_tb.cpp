// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: RV32M (Execute)
// Location: verif/Execute/RV32M/RV32M_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/RV32M.json
//   - docs/rtl_docs_db/Execute/SRT_Radix4_Divider.json
// ============================================================================

#include "VRV32M_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

enum RV32M_Op : uint8_t {
    OP_MUL = 0, OP_MULH = 1, OP_MULHSU = 2, OP_MULHU = 3,
    OP_DIV = 4, OP_DIVU = 5, OP_REM    = 6, OP_REMU  = 7
};

static const char* op_mnemonic(uint8_t funct3, uint8_t start) {
    if (!start) return "IDLE  ";
    static constexpr const char* NAMES[8] = {
        "MUL   ", "MULH  ", "MULHSU", "MULHU ",
        "DIV   ", "DIVU  ", "REM   ", "REMU  "
    };
    return NAMES[funct3 & 0x7];
}

struct RV32M_InTx {
    uint64_t    seq_id      = 0;
    uint64_t    start_cycle = 0;
    uint8_t     start       = 0;
    uint8_t     funct3      = 0;
    uint32_t    rs1         = 0;
    uint32_t    rs2         = 0;
    std::string tag;
};

struct RV32M_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    uint32_t result         = 0;
    uint8_t  busy           = 0;
    uint8_t  valid          = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Corner Tables + Weighted Constrained-Random Bank
// ============================================================================
class RV32M_Generator {
public:
    std::queue<RV32M_InTx> q;

    void push_op(uint8_t funct3, uint32_t rs1, uint32_t rs2, const std::string& tag = "") {
        RV32M_InTx tx;
        tx.start  = 1;
        tx.funct3 = funct3 & 0x7;
        tx.rs1    = rs1;
        tx.rs2    = rs2;
        tx.tag    = tag.empty() ? op_mnemonic(tx.funct3, 1) : tag;
        q.push(tx);
    }

    void push_idle(const std::string& tag = "Idle bubble") {
        RV32M_InTx tx;
        tx.tag = tag;
        q.push(tx);
    }

    void generate_all(uint32_t seed, uint64_t len_override = 0) {
        // A. Directed sanity, B2B unit handoffs, div-by-zero & signed overflow
        struct Vec { uint8_t op; uint32_t a, b; const char* tag; };
        static constexpr Vec DIRECTED[] = {
            {OP_MUL,    12,          15,          "MUL basic"},
            {OP_MUL,    0xFFFFFFF6U, 15,          "MUL neg"},
            {OP_MULH,   0x40000000U, 4,           "MULH signed hi"},
            {OP_MULH,   0xFFFFFFFEU, 0xFFFFFFFCU, "MULH neg*neg"},
            {OP_MULHSU, 0xFFFFFFFFU, 2,           "MULHSU -1*2"},
            {OP_MULHU,  0x80000000U, 2,           "MULHU unsigned hi"},
            {OP_DIV,    100,         7,           "DIV +/+"},
            {OP_DIV,    0xFFFFFF9CU, 7,           "DIV -/+"},
            {OP_DIV,    100,         0xFFFFFFF9U, "DIV +/-"},
            {OP_DIV,    0xFFFFFF9CU, 0xFFFFFFF9U, "DIV -/-"},
            {OP_DIVU,   0x80000000U, 2,           "DIVU basic"},
            {OP_REM,    100,         7,           "REM +/+"},
            {OP_REM,    0xFFFFFF9CU, 7,           "REM -/+"},
            {OP_REM,    100,         0xFFFFFFF9U, "REM +/-"},
            {OP_REM,    0xFFFFFF9CU, 0xFFFFFFF9U, "REM -/-"},
            {OP_REMU,   0x80000003U, 4,           "REMU basic"},
            // B2B unit-switching & pipeline handoffs
            {OP_MUL,    0x12345678U, 0x9ABCDEF0U, "B2B MUL->MULH"},
            {OP_MULH,   0x12345678U, 0x9ABCDEF0U, "B2B MULH->MULHSU"},
            {OP_MULHSU, 0x80001234U, 0xFFFFFFFFU, "B2B MULHSU->MULHU"},
            {OP_MULHU,  0xFFFFFFFFU, 0xFFFFFFFFU, "B2B MULHU->DIV"},
            {OP_DIV,    0x76543210U, 0x00001234U, "B2B DIV->MUL"},
            {OP_MUL,    0xDEADBEEFU, 0xCAFEBABEU, "B2B MUL->DIV/0"},
            {OP_DIVU,   0x55AA55AAU, 0U,          "B2B DIV/0->MULH"},
            {OP_MULH,   0x80000000U, 0x80000000U, "B2B MULH->REM"},
            {OP_REM,    0x80000001U, 0x00000013U, "B2B REM->MULHSU"},
            {OP_MULHSU, 0x80000000U, 0x80000000U, "B2B MULHSU->IDLE"},
            // Div-by-zero bypass (2c) & signed overflow (INT32_MIN / -1)
            {OP_DIV,    0x12345678U, 0,           "DIV/0 +"},
            {OP_DIV,    0x87654321U, 0,           "DIV/0 -"},
            {OP_DIVU,   0xCAFEBABEU, 0,           "DIVU/0"},
            {OP_REM,    0x12345678U, 0,           "REM/0 +"},
            {OP_REM,    0x87654321U, 0,           "REM/0 -"},
            {OP_REMU,   0xCAFEBABEU, 0,           "REMU/0"},
            {OP_DIV,    0x80000000U, 0xFFFFFFFFU, "DIV overflow"},
            {OP_REM,    0x80000000U, 0xFFFFFFFFU, "REM overflow"},
        };
        for (size_t i = 0; i < sizeof(DIRECTED) / sizeof(DIRECTED[0]); ++i) {
            if (i == 6 || i == 26) push_idle();
            push_op(DIRECTED[i].op, DIRECTED[i].a, DIRECTED[i].b, DIRECTED[i].tag);
        }

        // B. 17x17->33x33 multiplier half-word & 32-bit extreme corners
        static constexpr uint32_t MUL_B[] = {0x0000FFFFU, 0x00008000U, 0x80008000U, 0xFFFF0000U, 0xFFFFFFFFU};
        for (uint8_t op = OP_MUL; op <= OP_MULHU; ++op) {
            for (uint32_t a : dv::INT32_CORNERS) {
                for (uint32_t b : MUL_B) push_op(op, a, b, "MulCorner");
            }
        }
        static constexpr uint32_t DIV_B[] = {1U, 0xFFFFFFFFU, 0x7FFFFFFFU, 0x80000000U};
        static constexpr uint32_t EXTR[]  = {0U, 1U, 0xFFFFFFFFU, 0x7FFFFFFFU, 0x80000000U};
        for (uint8_t op = OP_DIV; op <= OP_REMU; ++op) {
            for (uint32_t a : EXTR) {
                for (uint32_t b : DIV_B) push_op(op, a, b, "DivCorner");
            }
        }

        // C. Seeded random-length weighted constrained-random bank
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(96, 224, len_override);
        enum Cat { RAND_FULL, RAND_CORNER, RAND_HALFWORD, RAND_DIV0, RAND_IDLE };
        dv::WeightedPicker<Cat> picker;
        picker.add(RAND_FULL, 55).add(RAND_CORNER, 18).add(RAND_HALFWORD, 12).add(RAND_DIV0, 8).add(RAND_IDLE, 7);

        for (uint64_t i = 0; i < rand_len; ++i) {
            Cat c = picker.pick(rng);
            if (c == RAND_IDLE) {
                push_idle();
                continue;
            }
            uint8_t op = static_cast<uint8_t>(rng.range_u32(0, 7));
            uint32_t a = rng.u32();
            uint32_t b = rng.u32();
            if (c == RAND_CORNER) {
                a = rng.pick_one(dv::INT32_CORNERS);
                b = rng.pick_one(dv::INT32_CORNERS);
            } else if (c == RAND_HALFWORD) {
                a &= 0x0001FFFFU;
                b &= 0xFFFF8000U;
            } else if (c == RAND_DIV0) {
                op = static_cast<uint8_t>(rng.range_u32(OP_DIV, OP_REMU));
                b  = 0U;
            }
            push_op(op, a, b, "Rand");
        }
    }

    bool has_next() const { return !q.empty(); }
    RV32M_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. CHECKER / SCOREBOARD: Golden Reference Model (Strictly from Spec)
// ============================================================================
class RV32M_Checker {
public:
    std::map<uint64_t, RV32M_InTx> active;
    dv::CoverageCollector          cov;
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;

    RV32M_Checker() {
        for (const char* op : {"MUL", "MULH", "MULHSU", "MULHU", "DIV", "DIVU", "REM", "REMU"})
            cov.define(std::string("op/") + op, 10);
        cov.define("corner/div_by_zero", 5);
        cov.define("corner/signed_overflow", 2);
        cov.define("corner/mid_op_reset", 2);
    }

    struct Golden { uint32_t result; uint64_t latency; };

    static Golden compute_golden(const RV32M_InTx& tx) {
        uint32_t au = tx.rs1, bu = tx.rs2;
        int32_t  as = static_cast<int32_t>(au), bs = static_cast<int32_t>(bu);
        switch (tx.funct3 & 0x7) {
            case OP_MUL:    return {static_cast<uint32_t>(static_cast<int64_t>(as) * bs), 2};
            case OP_MULH:   return {static_cast<uint32_t>(static_cast<uint64_t>(static_cast<int64_t>(as) * bs) >> 32), 2};
            case OP_MULHSU: return {static_cast<uint32_t>(static_cast<uint64_t>(static_cast<int64_t>(as) * static_cast<int64_t>(uint64_t(bu))) >> 32), 2};
            case OP_MULHU:  return {static_cast<uint32_t>((uint64_t(au) * uint64_t(bu)) >> 32), 2};
            case OP_DIV:
                if (bu == 0) return {0xFFFFFFFFU, 2};
                if (au == 0x80000000U && bu == 0xFFFFFFFFU) return {0x80000000U, 19};
                return {static_cast<uint32_t>(as / bs), 19};
            case OP_DIVU:
                if (bu == 0) return {0xFFFFFFFFU, 2};
                return {au / bu, 19};
            case OP_REM:
                if (bu == 0) return {au, 2};
                if (au == 0x80000000U && bu == 0xFFFFFFFFU) return {0U, 19};
                return {static_cast<uint32_t>(as % bs), 19};
            case OP_REMU:
                if (bu == 0) return {au, 2};
                return {au % bu, 19};
        }
        return {0, 2};
    }

    void write_input(const RV32M_InTx& tx) { active[tx.seq_id] = tx; }
    void on_reset() {
        if (!active.empty()) cov.hit("corner/mid_op_reset");
        active.clear();
    }

    std::string check_handshake(const RV32M_InTx& in_tx, const RV32M_OutTx& out_tx,
                                bool rst, uint64_t cycle_num) {
        if (rst) return "";
        if (!in_tx.start && in_tx.seq_id == 0) {
            if (out_tx.busy != 0 || out_tx.valid != 0) {
                fail_count++;
                std::ostringstream oss;
                oss << "FAIL [IDLE protocol: exp busy=0 valid=0, got busy="
                    << int(out_tx.busy) << " valid=" << int(out_tx.valid) << "]";
                std::cerr << "[PROTOCOL-FAIL] Cycle " << cycle_num << ": " << oss.str() << "\n";
                return oss.str();
            }
            return "";
        }
        if (in_tx.start && !out_tx.valid && out_tx.busy != 1) {
            fail_count++;
            std::ostringstream oss;
            oss << "FAIL [STALL protocol: exp busy=1 while valid=0 on SEQ#" << in_tx.seq_id
                << ", got busy=" << int(out_tx.busy) << "]";
            std::cerr << "[PROTOCOL-FAIL] Cycle " << cycle_num << ": " << oss.str() << "\n";
            return oss.str();
        }
        return "";
    }

    std::string write_output(const RV32M_OutTx& out_tx) {
        auto it = active.find(out_tx.seq_id);
        if (it == active.end()) {
            fail_count++;
            std::cerr << "[CHECKER-FAIL] Unknown seq_id=" << out_tx.seq_id << "\n";
            return "FAIL(Unknown SeqID)";
        }
        const auto in_tx = it->second;
        active.erase(it);

        Golden exp = compute_golden(in_tx);
        total_checked++;
        {
            static constexpr const char* OPN[8] = {"MUL", "MULH", "MULHSU", "MULHU", "DIV", "DIVU", "REM", "REMU"};
            uint8_t f3 = in_tx.funct3 & 0x7;
            cov.hit(std::string("op/") + OPN[f3]);
            if (f3 >= OP_DIV && in_tx.rs2 == 0) cov.hit("corner/div_by_zero");
            if ((f3 == OP_DIV || f3 == OP_REM) && in_tx.rs1 == 0x80000000U && in_tx.rs2 == 0xFFFFFFFFU)
                cov.hit("corner/signed_overflow");
        }
        bool ok = (out_tx.result == exp.result) && (out_tx.busy == 0) && (out_tx.latency_cycles == exp.latency);
        if (ok) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        std::ostringstream v;
        v << "FAIL [exp=" << dv::fmt_hex32(exp.result) << " got=" << dv::fmt_hex32(out_tx.result)
          << ", exp_lat=" << exp.latency << "c got_lat=" << out_tx.latency_cycles << "c"
          << ", busy=" << int(out_tx.busy) << "]";
        std::cerr << "[CHECKER-FAIL] SeqID#" << in_tx.seq_id << " (" << in_tx.tag << "): " << v.str() << "\n";
        return v.str();
    }
};

// ============================================================================
// 3. DRIVER & PASSIVE MONITOR PIN ADAPTER
// ============================================================================
class RV32M_Driver {
public:
    VRV32M_dv* dut;
    uint64_t   next_seq_id  = 1;
    bool       tx_in_flight = false;
    RV32M_InTx current_tx{};

    explicit RV32M_Driver(VRV32M_dv* d) : dut(d) {}

    void apply_pins(uint8_t rst) {
        dut->reset  = rst;
        dut->start  = rst ? 0 : current_tx.start;
        dut->funct3 = rst ? 0 : current_tx.funct3;
        dut->rs1    = rst ? 0 : current_tx.rs1;
        dut->rs2    = rst ? 0 : current_tx.rs2;
    }

    void drive_reset() {
        tx_in_flight = false;
        current_tx   = RV32M_InTx{};
        apply_pins(1);
    }

    void drive_idle() {
        tx_in_flight = false;
        current_tx   = RV32M_InTx{};
        apply_pins(0);
    }

    void drive_direct_op(uint8_t funct3, uint32_t rs1, uint32_t rs2, uint64_t cycle_num) {
        if (!tx_in_flight) {
            current_tx = {next_seq_id++, cycle_num, 1, static_cast<uint8_t>(funct3 & 0x7), rs1, rs2, "Direct"};
            tx_in_flight = true;
        }
        apply_pins(0);
    }

    void drive_cycle(RV32M_Generator& gen, uint64_t cycle_num) {
        if (!tx_in_flight) {
            if (!gen.has_next()) {
                current_tx = RV32M_InTx{};
            } else {
                current_tx             = gen.next();
                current_tx.start_cycle = cycle_num;
                if (current_tx.start) {
                    current_tx.seq_id = next_seq_id++;
                    tx_in_flight      = true;
                }
            }
        }
        apply_pins(0);
    }

    void on_cycle_end() {
        if (tx_in_flight && dut->valid && !dut->busy) tx_in_flight = false;
    }
};

struct RV32M_PinAdapter {
    static bool is_reset(const VRV32M_dv* d)      { return d->reset != 0; }
    static bool is_req_active(const VRV32M_dv* d) { return d->start != 0; }
    static bool is_complete(const VRV32M_dv* d)   { return d->start != 0 && d->valid != 0; }

    static RV32M_InTx sample_in(const VRV32M_dv* d) {
        RV32M_InTx tx;
        tx.start  = d->start;
        tx.funct3 = d->funct3;
        tx.rs1    = d->rs1;
        tx.rs2    = d->rs2;
        tx.tag    = op_mnemonic(tx.funct3, tx.start);
        return tx;
    }

    static RV32M_OutTx sample_out(const VRV32M_dv* d) {
        RV32M_OutTx out;
        out.result = d->result;
        out.busy   = d->busy;
        out.valid  = d->valid;
        return out;
    }

    static bool inputs_equal(const RV32M_InTx& a, const RV32M_InTx& b) {
        return a.start == b.start && a.funct3 == b.funct3 && a.rs1 == b.rs1 && a.rs2 == b.rs2;
    }
};

using RV32M_Monitor = dv::GenericHandshakeMonitor<VRV32M_dv, RV32M_InTx, RV32M_OutTx, RV32M_PinAdapter>;

static void log_rv32m_cycle(dv::CycleTraceLogger& log, uint64_t cycle, bool rst, bool new_launch,
                            const RV32M_InTx& in_tx, const RV32M_OutTx& out_tx, const std::string& verdict) {
    if (!log.is_open()) return;
    bool active = (!rst && in_tx.start);
    std::ostringstream cols;
    cols << dv::fmt_seq_id(in_tx.seq_id, rst)
         << "| " << op_mnemonic(in_tx.funct3, active ? 1 : 0)
         << " | " << (active ? dv::fmt_hex32(in_tx.rs1) : "    -     ")
         << " | " << (active ? dv::fmt_hex32(in_tx.rs2) : "    -     ")
         << " || " << ((active && out_tx.valid) ? (" " + dv::fmt_hex32(out_tx.result) + " ") : "     -      ")
         << " |";

    bool is_fail = dv::CycleTraceLogger::is_fail_verdict(verdict);
    if (rst && !is_fail) {
        log.log_row(cycle, true, "RESET", cols.str(), "DUT Reset asserted");
    } else if (!active && !is_fail) {
        log.log_row(cycle, true, "IDLE", cols.str(), "Idle bubble");
    } else if (active && !out_tx.valid && !new_launch && !is_fail) {
        log.log_row(cycle, true, "STALL#" + std::to_string(in_tx.seq_id), cols.str(),
                    "STALLED (busy=" + std::to_string(int(out_tx.busy)) + ")");
    } else {
        std::string sv = dv::CycleTraceLogger::strip_pass_details(verdict);
        std::string ev;
        if (is_fail && !out_tx.valid)      ev = sv;
        else if (out_tx.valid && new_launch) ev = sv + " (1c)";
        else if (out_tx.valid)             ev = "COMPLETE (" + std::to_string(out_tx.latency_cycles) + "c) -> " + sv;
        else                               ev = "LAUNCH -> STALL (busy=" + std::to_string(int(out_tx.busy)) + ")";
        log.log_row(cycle, false, "", cols.str(), ev);
    }
}

// ============================================================================
// Top-Level Simulation Runner
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../RV32M.trace");
    dv::SimContext<VRV32M_dv> sim(opt.vcd_trace, "RV32M_waveform.vcd");

    RV32M_Generator generator;
    RV32M_Driver    driver(sim.dut.get());
    RV32M_Monitor   monitor(sim.dut.get());
    RV32M_Checker   checker;
    dv::CycleTraceLogger trace_log;

    const std::string header = "   Cycle    |  SeqID   |   Op   |  rs1 (Hex) |  rs2 (Hex) || result (Hex) | Event & Verdict";
    const std::string sep    = "------------+----------+--------+------------+------------++--------------+---------------------------";
    if (!trace_log.open(opt.trace_file_path, "RV32M", opt.seed, header, sep, 102)) {
        std::cerr << "[ERROR] Could not open trace output file: " << opt.trace_file_path << "\n";
        return 1;
    }

    generator.generate_all(opt.seed, opt.len);

    auto sample_and_clock = [&](bool is_reset) {
        sim.eval();
        std::string verdict;
        auto in_s  = monitor.sample_input(sim.cycle, checker);
        auto out_s = monitor.sample_output(in_s, sim.cycle, checker, verdict);
        log_rv32m_cycle(trace_log, sim.cycle, is_reset, monitor.new_launch_this_cycle, in_s, out_s, verdict);
        monitor.on_cycle_end();
        driver.on_cycle_end();
        sim.tick();
    };

    // 1. Reset sequence (3 cycles)
    for (int r = 0; r < 3; ++r) {
        driver.drive_reset();
        sample_and_clock(true);
    }

    // 2. Main stimulus & monitoring loop
    constexpr uint64_t MAX_CYCLES = 50000;
    while ((generator.has_next() || driver.tx_in_flight) && sim.cycle < MAX_CYCLES) {
        driver.drive_cycle(generator, sim.cycle);
        sample_and_clock(false);
    }

    // 3. Mid-Operation Synchronous Reset Recovery Tests (MULH + DIV)
    auto drain = [&]() {
        while ((generator.has_next() || driver.tx_in_flight) && sim.cycle < MAX_CYCLES) {
            driver.drive_cycle(generator, sim.cycle);
            sample_and_clock(false);
        }
    };
    if (sim.cycle < MAX_CYCLES) {
        driver.drive_direct_op(OP_MULH, 0x80000000U, 0x7FFFFFFFU, sim.cycle);
        sample_and_clock(false);
        driver.drive_reset(); sample_and_clock(true);
        driver.drive_idle();  sample_and_clock(false);
        generator.push_op(OP_MUL,  0x00012345U, 0x0000ABCDU, "PostReset MUL");
        generator.push_op(OP_MULH, 0x80000000U, 0x7FFFFFFFU, "PostReset MULH");
        drain();

        for (int c = 0; c < 4 && sim.cycle < MAX_CYCLES; ++c) {
            driver.drive_direct_op(OP_DIV, 0x12345678U, 0x00000017U, sim.cycle);
            sample_and_clock(false);
        }
        driver.drive_reset(); sample_and_clock(true);
        driver.drive_idle();  sample_and_clock(false);
        generator.push_op(OP_DIV,   0x12345678U, 0x00000017U, "PostReset DIV");
        generator.push_op(OP_MULHU, 0xFFFF0000U, 0xFFFF0000U, "PostReset MULHU");
        drain();
    }

    if (sim.cycle >= MAX_CYCLES) {
        std::cerr << "[TIMEOUT] Simulation hit max_cycles=" << MAX_CYCLES << "\n";
        checker.fail_count++;
    }

    trace_log.log_footer(opt.seed, sim.cycle, checker.total_checked, checker.pass_count, checker.fail_count);
    checker.cov.write_json(opt.cov_out_path, "RV32M", opt.seed, sim.cycle,
                           checker.total_checked, checker.pass_count, checker.fail_count);
    dv::print_dv_summary("RV32M", opt.seed, sim.cycle, checker.total_checked,
                         checker.pass_count, checker.fail_count, "verif/Execute/RV32M/RV32M.trace");
    return (checker.fail_count == 0 && checker.total_checked > 0) ? 0 : 1;
}
