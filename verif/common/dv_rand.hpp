// ============================================================================
// verif/common/dv_rand.hpp
// Seeded Constrained-Random Generator, Weighted Transaction Bank & Corner Pools
//
// Supports:
//   - Seed-driven random test length (`pick_test_length`) with `--len` override
//   - `WeightedPicker<T>` for weighted stimulus categories (normal, corner,
//     negative/GIGO, idle bubbles, mid-flight reset)
//   - `NegPolicy` tag for Negative / Garbage-In, Garbage-Out (GIGO) policy
//   - Reusable `INT32_CORNERS`, `FP32_CORNERS`, `FP64_CORNERS` pools
// ============================================================================
#ifndef VERIF_COMMON_DV_RAND_HPP
#define VERIF_COMMON_DV_RAND_HPP

#include <array>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

namespace dv {

// ----------------------------------------------------------------------------
// Negative / GIGO Verification Policy Tag
//   NORMAL    : Valid spec-defined transaction (exact data + timing check)
//   DOC_ERROR : Spec-defined negative/illegal input with documented error pin
//               or fallback (assert error/fallback + state preservation)
//   PURE_GIGO : Undocumented/reserved encoding with don't-care output data
//               (assert safety invariants only: no hang, clean recovery)
// ----------------------------------------------------------------------------
enum class NegPolicy : uint8_t {
    NORMAL    = 0,
    DOC_ERROR = 1,
    PURE_GIGO = 2
};

// ----------------------------------------------------------------------------
// Seeded Constrained-Random Wrapper
// ----------------------------------------------------------------------------
class DvRng {
public:
    std::mt19937 rng;

    explicit DvRng(uint32_t seed) : rng(seed) {}

    uint64_t pick_test_length(uint64_t min_len, uint64_t max_len, uint64_t cli_override = 0) {
        if (cli_override > 0) return cli_override;
        if (min_len >= max_len) return min_len;
        std::uniform_int_distribution<uint64_t> dist(min_len, max_len);
        return dist(rng);
    }

    uint32_t u32() { return rng(); }

    uint64_t u64() {
        return (static_cast<uint64_t>(rng()) << 32) | static_cast<uint64_t>(rng());
    }

    uint32_t range_u32(uint32_t lo, uint32_t hi) {
        std::uniform_int_distribution<uint32_t> dist(lo, hi);
        return dist(rng);
    }

    int range_int(int lo, int hi) {
        std::uniform_int_distribution<int> dist(lo, hi);
        return dist(rng);
    }

    bool chance(int percent) {
        if (percent <= 0) return false;
        if (percent >= 100) return true;
        return range_int(0, 99) < percent;
    }

    template <typename T, size_t N>
    const T& pick_one(const std::array<T, N>& pool) {
        return pool[static_cast<size_t>(range_u32(0, static_cast<uint32_t>(N - 1)))];
    }

    template <typename T>
    const T& pick_one(const std::vector<T>& pool) {
        return pool[static_cast<size_t>(range_u32(0, static_cast<uint32_t>(pool.size() - 1)))];
    }
};

// ----------------------------------------------------------------------------
// Weighted Transaction Category Picker
// ----------------------------------------------------------------------------
template <typename T>
class WeightedPicker {
public:
    struct Entry {
        T        value;
        uint32_t cumulative_weight;
    };

    std::vector<Entry> entries;
    uint32_t           total_weight = 0;

    WeightedPicker& add(T value, uint32_t weight) {
        if (weight == 0) return *this;
        total_weight += weight;
        entries.push_back(Entry{std::move(value), total_weight});
        return *this;
    }

    T pick(DvRng& rng) const {
        if (entries.empty()) return T{};
        uint32_t r = rng.range_u32(1, total_weight);
        for (const auto& e : entries) {
            if (r <= e.cumulative_weight) return e.value;
        }
        return entries.back().value;
    }
};

// ----------------------------------------------------------------------------
// Reusable Architectural Corner Pools
// ----------------------------------------------------------------------------
inline constexpr std::array<uint32_t, 16> INT32_CORNERS = {
    0x00000000U, 0x00000001U, 0x00000002U, 0xFFFFFFFFU,
    0x7FFFFFFFU, 0x80000000U, 0x80000001U, 0x0000FFFFU,
    0x00008000U, 0x00010000U, 0xFFFF0000U, 0x80008000U,
    0x7FFF8000U, 0x80007FFFU, 0xFFFF8000U, 0x0001FFFFU
};

inline constexpr std::array<uint32_t, 24> FP32_CORNERS = {
    0x00000000U,  // +0.0
    0x80000000U,  // -0.0
    0x3F800000U,  // +1.0
    0xBF800000U,  // -1.0
    0x40000000U,  // +2.0
    0xC0000000U,  // -2.0
    0x3F000000U,  // +0.5
    0xBF000000U,  // -0.5
    0x7F800000U,  // +Inf
    0xFF800000U,  // -Inf
    0x7FC00000U,  // Canonical qNaN
    0xFFC00001U,  // Negative payload qNaN
    0x7F800001U,  // sNaN
    0xFF800001U,  // Negative sNaN
    0x7F7FFFFFU,  // +Max finite
    0xFF7FFFFFU,  // -Max finite
    0x00800000U,  // +Min normal
    0x80800000U,  // -Min normal
    0x007FFFFFU,  // +Max subnormal
    0x00000001U,  // +Min subnormal
    0x80000001U,  // -Min subnormal
    0x4B000000U,  // 2^23 (exact integer boundary)
    0x4F000000U,  // 2^31 (INT32_MAX+1 boundary)
    0xCF000000U   // -2^31 (INT32_MIN)
};

inline constexpr std::array<uint64_t, 26> FP64_CORNERS = {
    0x0000000000000000ULL,  // +0.0
    0x8000000000000000ULL,  // -0.0
    0x3FF0000000000000ULL,  // +1.0
    0xBFF0000000000000ULL,  // -1.0
    0x4000000000000000ULL,  // +2.0
    0xC000000000000000ULL,  // -2.0
    0x3FE0000000000000ULL,  // +0.5
    0xBFE0000000000000ULL,  // -0.5
    0x7FF0000000000000ULL,  // +Inf
    0xFFF0000000000000ULL,  // -Inf
    0x7FF8000000000000ULL,  // Canonical qNaN
    0xFFF8000000000001ULL,  // Negative payload qNaN
    0x7FF0000000000001ULL,  // sNaN
    0xFFF0000000000001ULL,  // Negative sNaN
    0x7FEFFFFFFFFFFFFFULL,  // +Max finite
    0xFFEFFFFFFFFFFFFFULL,  // -Max finite
    0x0010000000000000ULL,  // +Min normal
    0x8010000000000000ULL,  // -Min normal
    0x000FFFFFFFFFFFFFULL,  // +Max subnormal
    0x0000000000000001ULL,  // +Min subnormal
    0x8000000000000001ULL,  // -Min subnormal
    0x41E0000000000000ULL,  // +2^31
    0xC1E0000000000000ULL,  // -2^31
    // Non-NaN-boxed 64-bit patterns (upper 32 bits != 0xFFFFFFFF) for RV32FD SP tests
    0x000000003F800000ULL,
    0x12345678BF800000ULL,
    0xFFFFFFFE40000000ULL
};

inline uint64_t nan_box_f32(uint32_t f32_bits) {
    return 0xFFFFFFFF00000000ULL | static_cast<uint64_t>(f32_bits);
}

}  // namespace dv

#endif  // VERIF_COMMON_DV_RAND_HPP
