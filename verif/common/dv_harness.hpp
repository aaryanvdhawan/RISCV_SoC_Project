// ============================================================================
// verif/common/dv_harness.hpp
// Shared Black-Box Verilator CLI, RAII Simulation Context, & Formatting Utils
//
// Guardrail: Strictly specification-derived, depends only on C++17 stdlib and
// Verilator headers (<verilated.h>, <verilated_vcd_c.h>).
// ============================================================================
#ifndef VERIF_COMMON_DV_HARNESS_HPP
#define VERIF_COMMON_DV_HARNESS_HPP

#include <verilated.h>
#include <verilated_vcd_c.h>

#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace dv {

// ----------------------------------------------------------------------------
// CLI Options & Parser (Compatible with dv_manager.py run / regress)
// ----------------------------------------------------------------------------
struct DvCliOptions {
    uint32_t    seed            = 0;
    bool        seed_provided   = false;
    uint64_t    len             = 0;     // 0 => seed-derived random test length
    bool        vcd_trace       = false;
    std::string trace_file_path;
    std::string cov_out_path;            // Optional per-seed coverage JSON output
};

inline DvCliOptions parse_dv_cli(int argc, char** argv, const std::string& default_trace_path) {
    Verilated::commandArgs(argc, argv);

    DvCliOptions opt;
    opt.trace_file_path = default_trace_path;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--trace" || arg == "--vcd") {
            opt.vcd_trace = true;
        } else if (arg == "--trace-file" && i + 1 < argc) {
            opt.trace_file_path = argv[++i];
        } else if (arg == "--no-trace-file") {
            opt.trace_file_path.clear();
        } else if (arg == "--cov-out" && i + 1 < argc) {
            opt.cov_out_path = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            opt.seed = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
            opt.seed_provided = true;
        } else if (arg == "--len" && i + 1 < argc) {
            opt.len = static_cast<uint64_t>(std::stoull(argv[++i], nullptr, 0));
        }
    }

    if (!opt.seed_provided) {
        std::random_device rd;
        opt.seed = rd();
        if (opt.seed == 0) opt.seed = 1;
    }

    return opt;
}

// ----------------------------------------------------------------------------
// RAII Verilator Simulation Context
// ----------------------------------------------------------------------------
template <typename VDut>
class SimContext {
public:
    std::unique_ptr<VDut>          dut;
    std::unique_ptr<VerilatedVcdC> tfp;
    uint64_t                       sim_time = 0;
    uint64_t                       cycle    = 0;

    explicit SimContext(bool enable_vcd = false, const std::string& vcd_filename = "waveform.vcd")
        : dut(std::make_unique<VDut>()) {
        if (enable_vcd) {
            Verilated::traceEverOn(true);
            tfp = std::make_unique<VerilatedVcdC>();
            dut->trace(tfp.get(), 99);
            tfp->open(vcd_filename.c_str());
        }
    }

    ~SimContext() { close(); }

    SimContext(const SimContext&) = delete;
    SimContext& operator=(const SimContext&) = delete;

    void eval() { dut->eval(); }

    void dump() {
        if (tfp) tfp->dump(sim_time++);
    }

    // Standard rising-edge clock tick (clk=0 -> eval/dump -> clk=1 -> eval/dump)
    void tick() {
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        cycle++;
    }

    // Half-cycle helper for testbenches that drive inputs on falling edge
    void tick_posedge_only() {
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
        cycle++;
    }

    void tick_negedge_only() {
        dut->clk = 0;
        dut->eval();
        if (tfp) tfp->dump(sim_time++);
    }

    void close() {
        if (tfp) {
            tfp->close();
            tfp.reset();
        }
    }
};

// ----------------------------------------------------------------------------
// Reusable Round-Robin Tag / Transaction-ID Pool (MSHR / ROB / AXI IDs)
// ----------------------------------------------------------------------------
template <size_t N>
class TagPool {
    static_assert(N > 0 && N <= 256, "TagPool<N> requires 1 <= N <= 256");

public:
    std::array<bool, N> in_use{};
    size_t              next_rr = 0;

    void reset() {
        in_use.fill(false);
        next_rr = 0;
    }

    // Allocate the next free tag in round-robin order, or -1 if full.
    // Pass reserve=false to pick a tag while driving valid and call mark_used() on handshake.
    int alloc(bool reserve = true) {
        for (size_t i = 0; i < N; ++i) {
            size_t t = (next_rr + i) % N;
            if (!in_use[t]) {
                next_rr = (t + 1) % N;
                if (reserve) in_use[t] = true;
                return static_cast<int>(t);
            }
        }
        return -1;
    }

    void mark_used(size_t tag) {
        if (tag < N) in_use[tag] = true;
    }

    void free(size_t tag) {
        if (tag < N) in_use[tag] = false;
    }

    bool is_used(size_t tag) const { return (tag < N) ? in_use[tag] : false; }

    bool any_in_use() const {
        for (bool b : in_use) {
            if (b) return true;
        }
        return false;
    }

    size_t count_in_use() const {
        size_t n = 0;
        for (bool b : in_use) {
            if (b) ++n;
        }
        return n;
    }

    size_t count_free() const { return N - count_in_use(); }
};

// ----------------------------------------------------------------------------
// Formatting Utilities
// ----------------------------------------------------------------------------
inline std::string fmt_hex(uint64_t v, int hex_digits) {
    std::ostringstream oss;
    oss << "0x" << std::hex << std::uppercase << std::setw(hex_digits) << std::setfill('0') << v;
    return oss.str();
}

inline std::string fmt_hex8(uint8_t v)   { return fmt_hex(v, 2); }
inline std::string fmt_hex16(uint16_t v) { return fmt_hex(v, 4); }
inline std::string fmt_hex32(uint32_t v) { return fmt_hex(v, 8); }
inline std::string fmt_hex64(uint64_t v) { return fmt_hex(v, 16); }

inline std::string fmt_seq_id(uint64_t seq_id, bool is_reset) {
    if (is_reset) return "  RESET   ";
    if (seq_id == 0) return "   IDLE   ";
    std::ostringstream oss;
    oss << " SEQ#" << std::setw(4) << std::setfill('0') << seq_id << " ";
    return oss.str();
}

// ----------------------------------------------------------------------------
// Standardized Summary Banner (Parsed by dv_manager.py:parse_sim_metrics)
// ----------------------------------------------------------------------------
inline void print_dv_summary(
    const std::string& module_name,
    uint32_t seed,
    uint64_t total_cycles,
    int sequences_verified,
    int passed,
    int failed,
    const std::string& trace_path = "",
    const std::vector<std::pair<std::string, std::string>>& extra_lines = {}) {
    std::cout << "========================================================\n";
    std::cout << " " << module_name << " Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed               : " << fmt_hex32(seed) << " (" << seed << ")\n";
    std::cout << " Total Simulation Cycles : " << total_cycles << "\n";
    std::cout << " Sequences Verified      : " << sequences_verified << "\n";
    std::cout << " Passed                  : " << passed << "\n";
    std::cout << " Failed                  : " << failed << "\n";
    for (const auto& kv : extra_lines) {
        std::cout << " " << std::left << std::setw(24) << kv.first << ": " << kv.second << "\n";
    }
    if (!trace_path.empty() && trace_path != "/dev/null") {
        std::cout << " Trace File              : " << trace_path << "\n";
    }
    std::cout << "========================================================\n";
}

}  // namespace dv

#endif  // VERIF_COMMON_DV_HARNESS_HPP
