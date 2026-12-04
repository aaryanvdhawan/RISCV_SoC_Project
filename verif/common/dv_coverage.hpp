// ============================================================================
// verif/common/dv_coverage.hpp
// Lightweight Black-Box Functional Coverage & Persistent Event Counter
//
// Strictly black-box: called only from Monitors/Checkers on observed I/O
// transactions and protocol events. Emits per-seed JSON for aggregation into
// `verif/coverage_db.json` and `verif/README.md` by `dv_manager.py`.
// ============================================================================
#ifndef VERIF_COMMON_DV_COVERAGE_HPP
#define VERIF_COMMON_DV_COVERAGE_HPP

#include <cstdint>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>

#include "dv_harness.hpp"

namespace dv {

class CoverageCollector {
public:
    struct Bin {
        uint64_t hits = 0;
        uint64_t goal = 1;
    };

    std::map<std::string, Bin> bins;

    // Pre-register a named event bin with a target goal (ensures 0-hit holes are visible)
    void define(const std::string& name, uint64_t goal = 1) {
        auto it = bins.find(name);
        if (it == bins.end()) {
            bins[name] = Bin{0, goal > 0 ? goal : 1};
        } else if (goal > it->second.goal) {
            it->second.goal = goal;
        }
    }

    // Record one or more hits on an event bin (auto-creates bin with goal=1 if not pre-defined)
    void hit(const std::string& name, uint64_t count = 1) {
        auto it = bins.find(name);
        if (it == bins.end()) {
            bins[name] = Bin{count, 1};
        } else {
            it->second.hits += count;
        }
    }

    // Record a 2-way cross-coverage event (e.g. "op_x_rm", "FDIV.D", "RDN")
    void cross(const std::string& group, const std::string& a, const std::string& b, uint64_t count = 1) {
        hit(group + "/" + a + "__" + b, count);
    }

    size_t total_bins() const { return bins.size(); }

    size_t covered_bins() const {
        size_t n = 0;
        for (const auto& kv : bins) {
            if (kv.second.hits >= kv.second.goal) n++;
        }
        return n;
    }

    size_t hit_bins() const {
        size_t n = 0;
        for (const auto& kv : bins) {
            if (kv.second.hits > 0) n++;
        }
        return n;
    }

    static std::string json_escape(const std::string& s) {
        std::string out;
        out.reserve(s.size());
        for (char c : s) {
            if (c == '\\' || c == '"') { out.push_back('\\'); out.push_back(c); }
            else if (c == '\n') out += "\\n";
            else out.push_back(c);
        }
        return out;
    }

    // Emit per-seed coverage JSON if `path` is non-empty
    bool write_json(const std::string& path,
                    const std::string& module_name,
                    uint32_t seed,
                    uint64_t cycles,
                    int sequences_verified,
                    int passed,
                    int failed) const {
        if (path.empty() || path == "/dev/null") return true;
        std::ofstream ofs(path, std::ios::out | std::ios::trunc);
        if (!ofs.is_open()) return false;

        ofs << "{\n";
        ofs << "  \"module\": \"" << json_escape(module_name) << "\",\n";
        ofs << "  \"seed\": \"" << fmt_hex32(seed) << "\",\n";
        ofs << "  \"cycles\": " << cycles << ",\n";
        ofs << "  \"sequences\": " << sequences_verified << ",\n";
        ofs << "  \"passed\": " << passed << ",\n";
        ofs << "  \"failed\": " << failed << ",\n";
        ofs << "  \"bins\": {\n";
        size_t idx = 0;
        for (const auto& kv : bins) {
            ofs << "    \"" << json_escape(kv.first) << "\": {\"hits\": "
                << kv.second.hits << ", \"goal\": " << kv.second.goal << "}";
            if (++idx < bins.size()) ofs << ",";
            ofs << "\n";
        }
        ofs << "  }\n";
        ofs << "}\n";
        ofs.flush();
        return true;
    }
};

}  // namespace dv

#endif  // VERIF_COMMON_DV_COVERAGE_HPP
