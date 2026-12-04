// ============================================================================
// verif/common/trace_logger.hpp
// Shared Cycle-Collapsed I/O Trace Logger for Black-Box Verilator Testbenches
//
// Preserves all active event cycles (LAUNCH, COMPLETE, bus handshakes, FAIL)
// individually while collapsing consecutive identical RESET/IDLE/STALL cycles
// into a single range row (e.g., `11..27 | ... | STALLED (17c)`).
// ============================================================================
#ifndef VERIF_COMMON_TRACE_LOGGER_HPP
#define VERIF_COMMON_TRACE_LOGGER_HPP

#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

#include "dv_harness.hpp"

namespace dv {

class CycleTraceLogger {
public:
    std::ofstream ofs;
    int           cycle_width  = 10;
    int           banner_width = 102;

    struct PendingRun {
        bool        active      = false;
        uint64_t    start_cycle = 0;
        uint64_t    end_cycle   = 0;
        std::string key;
        std::string cols;
        std::string base_event;
    } pending;

    bool is_open() const { return ofs.is_open(); }

    std::string fmt_cycle(uint64_t s, uint64_t e) const {
        std::string txt = (s == e) ? std::to_string(s) : (std::to_string(s) + ".." + std::to_string(e));
        std::ostringstream oss;
        oss << std::setw(cycle_width) << std::setfill(' ') << txt;
        return oss.str();
    }

    static std::string strip_pass_details(const std::string& verdict) {
        if (verdict.rfind("PASS", 0) == 0) return "PASS";
        if (verdict.rfind("GIGO-SAFE", 0) == 0) return "GIGO-SAFE -> PASS";
        return verdict;
    }

    static bool is_fail_verdict(const std::string& verdict) {
        if (verdict.empty()) return false;
        if (verdict.rfind("PASS", 0) == 0) return false;
        if (verdict.rfind("GIGO-SAFE", 0) == 0) return false;
        return true;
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

    bool open(const std::string& path,
              const std::string& module_name,
              uint32_t seed,
              const std::string& col_header,
              const std::string& col_sep,
              int width = 102,
              int cyc_w = 10) {
        banner_width = width;
        cycle_width  = cyc_w;
        pending      = PendingRun{};

        // Skip file I/O cleanly when disabled (--no-trace-file or /dev/null)
        if (path.empty() || path == "/dev/null") {
            return true;
        }

        ofs.open(path, std::ios::out | std::ios::trunc);
        if (!ofs.is_open()) return false;

        std::string bar(static_cast<size_t>(banner_width), '=');
        ofs << bar << "\n";
        ofs << " " << module_name << " CYCLE-COLLAPSED I/O & SEQUENCE TRACE LOG (Black-Box DV) | Test Seed: "
            << fmt_hex32(seed) << " (" << seed << ")\n";
        ofs << bar << "\n";
        ofs << col_header << "\n";
        ofs << col_sep << "\n";
        return true;
    }

    void log_row(uint64_t cycle,
                 bool collapsible,
                 const std::string& collapse_key,
                 const std::string& cols,
                 const std::string& event_str) {
        if (!ofs.is_open()) return;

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

    void log_footer(uint32_t seed,
                    uint64_t total_cycles,
                    int sequences_verified,
                    int passed,
                    int failed,
                    const std::string& extra_summary = "") {
        if (!ofs.is_open()) return;
        flush_pending();
        std::string bar(static_cast<size_t>(banner_width), '=');
        ofs << bar << "\n";
        ofs << " TRACE SUMMARY: Seed=" << fmt_hex32(seed)
            << " | Total Cycles=" << total_cycles
            << " | Sequences Verified=" << sequences_verified
            << " | Passed=" << passed
            << " | Failed=" << failed;
        if (!extra_summary.empty()) {
            ofs << " | " << extra_summary;
        }
        ofs << "\n" << bar << "\n";
        ofs.flush();
    }
};

}  // namespace dv

#endif  // VERIF_COMMON_TRACE_LOGGER_HPP
