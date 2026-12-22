// ============================================================================
// verif/common/axi4_dv.hpp (v3)
// Shared AXI4 Sparse Memory, Byte-Strobe Helpers, Fault-Injecting Responders
// (Axi4ReadSlave32, Axi4Slave32, Axi4Slave64, Multi-ID Axi4OooSlave64),
// Multi-ID Pipelined Bus Functional Masters (Axi4Master32, Axi4Master64),
// & Passive AXI4 Channel Stability Monitor (with optional ID & AW burst checks).
//
// Strictly specification-derived (AMBA AXI4 & docs/rtl_docs_db/).
// 100% backward-compatible with v2 testbenches and RISCV_SoC_sim.cpp.
// ============================================================================
#ifndef VERIF_COMMON_AXI4_DV_HPP
#define VERIF_COMMON_AXI4_DV_HPP

#include <algorithm>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "dv_harness.hpp"

namespace dv {
namespace axi4 {

// ----------------------------------------------------------------------------
// SFINAE Port-Detection Traits (Support both ID-less and Multi-ID DUT Wrappers)
// ----------------------------------------------------------------------------
namespace detail {
template <typename T, typename = void> struct has_m_axi_arid : std::false_type {};
template <typename T> struct has_m_axi_arid<T, std::void_t<decltype(std::declval<T*>()->m_axi_arid)>> : std::true_type {};

template <typename T, typename = void> struct has_m_axi_rid : std::false_type {};
template <typename T> struct has_m_axi_rid<T, std::void_t<decltype(std::declval<T*>()->m_axi_rid)>> : std::true_type {};

template <typename T, typename = void> struct has_m_axi_awid : std::false_type {};
template <typename T> struct has_m_axi_awid<T, std::void_t<decltype(std::declval<T*>()->m_axi_awid)>> : std::true_type {};

template <typename T, typename = void> struct has_m_axi_bid : std::false_type {};
template <typename T> struct has_m_axi_bid<T, std::void_t<decltype(std::declval<T*>()->m_axi_bid)>> : std::true_type {};

template <typename T, typename = void> struct has_s_axi_size : std::false_type {};
template <typename T> struct has_s_axi_size<T, std::void_t<decltype(std::declval<T*>()->s_axi_arsize)>> : std::true_type {};

template <typename T, typename = void> struct has_s_axi_arid : std::false_type {};
template <typename T> struct has_s_axi_arid<T, std::void_t<decltype(std::declval<T*>()->s_axi_arid)>> : std::true_type {};

template <typename T, typename = void> struct has_s_axi_rid : std::false_type {};
template <typename T> struct has_s_axi_rid<T, std::void_t<decltype(std::declval<T*>()->s_axi_rid)>> : std::true_type {};

template <typename T, typename = void> struct has_s_axi_awid : std::false_type {};
template <typename T> struct has_s_axi_awid<T, std::void_t<decltype(std::declval<T*>()->s_axi_awid)>> : std::true_type {};

template <typename T, typename = void> struct has_s_axi_bid : std::false_type {};
template <typename T> struct has_s_axi_bid<T, std::void_t<decltype(std::declval<T*>()->s_axi_bid)>> : std::true_type {};
}  // namespace detail

// ----------------------------------------------------------------------------
// Shared Byte-Strobe Merge Helpers
// ----------------------------------------------------------------------------
inline uint32_t apply_wstrb32(uint32_t old_val, uint32_t new_val, uint8_t strb) {
    uint32_t res = old_val;
    for (int b = 0; b < 4; ++b) {
        if ((strb >> b) & 1U) {
            uint32_t mask = 0xFFU << (b * 8);
            res = (res & ~mask) | (new_val & mask);
        }
    }
    return res;
}

inline uint64_t apply_wstrb64(uint64_t old_val, uint64_t new_val, uint8_t strb) {
    uint64_t res = old_val;
    for (int b = 0; b < 8; ++b) {
        if ((strb >> b) & 1U) {
            uint64_t mask = 0xFFULL << (b * 8);
            res = (res & ~mask) | (new_val & mask);
        }
    }
    return res;
}

// ----------------------------------------------------------------------------
// AXI4 Backpressure / Wait-State Profile, OOO Read Schedule & Fault Injection
// ----------------------------------------------------------------------------
enum AxiMode : uint8_t {
    AXI_FAST    = 0,  // 0 wait states on all channels
    AXI_SLOW_WR = 1,  // 0 wait states on AR/R; slow AW/W/B to stress write buffers
    AXI_RAND_BP = 2,  // Randomized wait states across channels
    AXI_FIXED   = 3   // Deterministic fixed wait cycles
};

enum class RdSchedMode : uint8_t {
    IN_ORDER         = 0,  // Serve active ARIDs in acceptance order
    REVERSE_OOO      = 1,  // Serve newest active ARID first (out-of-order burst return)
    BEAT_INTERLEAVED = 2,  // Interleave lowest beat index across active ARIDs (reverse tie-break)
    RAND_OOO_BP      = 3   // Randomized AR/R backpressure + OOO + beat interleaving
};

struct Axi4WaitProfile {
    AxiMode mode          = AXI_FAST;
    uint8_t fixed_ar_wait = 0;
    uint8_t fixed_r_wait  = 0;
    uint8_t fixed_aw_wait = 0;
    uint8_t fixed_w_wait  = 0;
    uint8_t fixed_b_wait  = 0;
};

// Fault-injection rule for Axi4ReadSlave32 / Axi4Slave32 / Axi4Slave64 / Axi4OooSlave64.
// beat < 0 matches all beats in a burst; mask=0 matches any address.
struct FaultRule {
    uint32_t addr     = 0;
    uint32_t mask     = 0;     // 0 = wildcard any address; e.g. ~0xFU = line match
    int      beat     = -1;    // -1 = any beat; >= 0 = exact beat index
    uint8_t  resp     = 2;     // 1=EXOKAY, 2=SLVERR, 3=DECERR
    bool     one_shot = true;  // Consume rule once burst completes
    bool     matched  = false; // Internal latch when triggered during a burst
};

inline uint8_t eval_fault_rules(std::vector<FaultRule>& rules, uint32_t burst_addr, int beat_idx) {
    uint8_t resp = 0;
    for (auto& r : rules) {
        if ((burst_addr & r.mask) == (r.addr & r.mask)) {
            if (r.beat < 0 || r.beat == beat_idx) {
                resp      = r.resp;
                r.matched = true;
                break;
            }
        }
    }
    return resp;
}

inline void retire_fault_rules(std::vector<FaultRule>& rules) {
    std::vector<FaultRule> keep;
    keep.reserve(rules.size());
    for (auto& r : rules) {
        if (!(r.one_shot && r.matched)) {
            r.matched = false;
            keep.push_back(r);
        }
    }
    rules.swap(keep);
}

// ----------------------------------------------------------------------------
// Sparse Byte-Addressed Backing Memory (32b & 64b access + .hex/.bin loader)
// ----------------------------------------------------------------------------
class Axi4SparseMemory {
public:
    using DefaultByteFn = std::function<uint8_t(uint32_t)>;

    std::map<uint32_t, uint8_t> mem;
    DefaultByteFn               default_byte_fn;

    explicit Axi4SparseMemory(DefaultByteFn fn = nullptr) : default_byte_fn(std::move(fn)) {}

    static uint8_t hash_default_byte(uint32_t byte_addr) {
        uint32_t h = byte_addr ^ (byte_addr >> 7) ^ (byte_addr >> 13);
        return static_cast<uint8_t>((h * 0x5DU + 0xA3U) & 0xFFU);
    }

    static uint32_t hash_instr_word(uint32_t byte_addr) {
        uint32_t x = (byte_addr & 0xFFFFFFFCU) ^ 0xA5C35A3CU;
        x ^= (x >> 16);
        x *= 0x7FEB352DU;
        x ^= (x >> 15);
        x *= 0x846CA68BU;
        x ^= (x >> 16);
        return (x == 0U) ? 0x00000013U : x;
    }

    void clear() { mem.clear(); }

    uint8_t read_byte(uint32_t addr) const {
        auto it = mem.find(addr);
        if (it != mem.end()) return it->second;
        return default_byte_fn ? default_byte_fn(addr) : 0U;
    }

    void write_byte(uint32_t addr, uint8_t val) { mem[addr] = val; }

    uint32_t read_u32(uint32_t addr) const {
        uint32_t base = addr & ~0x3U;
        uint32_t w = 0;
        for (int b = 0; b < 4; ++b)
            w |= static_cast<uint32_t>(read_byte(base + b)) << (b * 8);
        return w;
    }

    void write_u32(uint32_t addr, uint8_t strb, uint32_t data) {
        uint32_t base = addr & ~0x3U;
        for (int b = 0; b < 4; ++b)
            if ((strb >> b) & 1U) mem[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFU);
    }

    uint64_t read_u64(uint32_t addr) const {
        uint32_t base = addr & ~0x7U;
        uint64_t w = 0;
        for (int b = 0; b < 8; ++b)
            w |= static_cast<uint64_t>(read_byte(base + b)) << (b * 8);
        return w;
    }

    void write_u64(uint32_t addr, uint8_t strb, uint64_t data) {
        uint32_t base = addr & ~0x7U;
        for (int b = 0; b < 8; ++b)
            if ((strb >> b) & 1U) mem[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFULL);
    }

    bool load_hex_words32(const std::string& path, uint32_t base_addr = 0x80000000U) {
        std::ifstream ifs(path);
        if (!ifs.is_open()) return false;
        uint32_t cur_addr = base_addr;
        std::string tok;
        while (ifs >> tok) {
            if (tok.rfind("//", 0) == 0) {
                std::string rest;
                std::getline(ifs, rest);
                continue;
            }
            if (tok[0] == '@') {
                uint32_t word_off = static_cast<uint32_t>(std::stoul(tok.substr(1), nullptr, 16));
                cur_addr = base_addr + (word_off << 2);
                continue;
            }
            uint32_t word = static_cast<uint32_t>(std::stoul(tok, nullptr, 16));
            write_u32(cur_addr, 0xFU, word);
            cur_addr += 4;
        }
        return true;
    }

    bool load_bin(const std::string& path, uint32_t base_addr = 0x80000000U) {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs.is_open()) return false;
        uint32_t cur_addr = base_addr;
        char byte_val = 0;
        while (ifs.get(byte_val)) mem[cur_addr++] = static_cast<uint8_t>(byte_val);
        return true;
    }
};

// ----------------------------------------------------------------------------
// Shared AXI4 Slave Write Channel FSM (AW -> W -> BWAIT -> B)
// Reused by Axi4Slave32, Axi4Slave64, and Axi4OooSlave64 (supports optional AWID/BID).
// ----------------------------------------------------------------------------
template <typename DataT, uint32_t BeatBytes>
class Axi4WriteChannel {
public:
    enum State { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };

    State    state        = WR_IDLE;
    AxiMode  latched_mode = AXI_FAST;
    uint32_t addr         = 0;
    uint8_t  beat         = 0;
    uint8_t  len          = 0;
    uint8_t  bresp        = 0;
    uint8_t  awid         = 0;
    int      b_delay      = 0;
    int      aw_wait_cnt  = 0;
    int      w_wait_cnt   = 0;

    // Configurable wait thresholds for AXI_SLOW_WR / AXI_FIXED / AXI_RAND_BP
    int      slow_aw_wait  = 3;
    int      slow_w_wait   = 2;
    int      slow_b_wait   = 4;
    int      fixed_aw_wait = 0;
    int      fixed_w_wait  = 0;
    int      fixed_b_wait  = 0;
    int      rand_b_mod    = 3;

    bool busy() const { return state != WR_IDLE; }

    void reset() {
        state        = WR_IDLE;
        latched_mode = AXI_FAST;
        addr         = 0;
        beat         = 0;
        len          = 0;
        bresp        = 0;
        awid         = 0;
        b_delay      = 0;
        aw_wait_cnt  = 0;
        w_wait_cnt   = 0;
    }

    template <typename VDut>
    void drive_reset_outputs(VDut* dut) {
        dut->m_axi_awready = 0;
        dut->m_axi_wready  = 0;
        dut->m_axi_bresp   = 0;
        dut->m_axi_bvalid  = 0;
        if constexpr (detail::has_m_axi_bid<VDut>::value) {
            dut->m_axi_bid = 0;
        }
        reset();
    }

    template <typename VDut>
    void drive_outputs(VDut* dut, AxiMode mode, std::mt19937& rng) {
        if (state == WR_IDLE) {
            if (mode == AXI_FAST)         dut->m_axi_awready = 1;
            else if (mode == AXI_SLOW_WR) dut->m_axi_awready = (aw_wait_cnt >= slow_aw_wait) ? 1 : 0;
            else if (mode == AXI_FIXED)   dut->m_axi_awready = (aw_wait_cnt >= fixed_aw_wait) ? 1 : 0;
            else                          dut->m_axi_awready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_wready = 0;
            dut->m_axi_bvalid = 0;
            dut->m_axi_bresp  = 0;
            if constexpr (detail::has_m_axi_bid<VDut>::value) {
                dut->m_axi_bid = 0;
            }
        } else if (state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (latched_mode == AXI_FAST)         dut->m_axi_wready = 1;
            else if (latched_mode == AXI_SLOW_WR) dut->m_axi_wready = (w_wait_cnt >= slow_w_wait) ? 1 : 0;
            else if (latched_mode == AXI_FIXED)   dut->m_axi_wready = (w_wait_cnt >= fixed_w_wait) ? 1 : 0;
            else                                  dut->m_axi_wready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_bvalid = 0;
            dut->m_axi_bresp  = 0;
            if constexpr (detail::has_m_axi_bid<VDut>::value) {
                dut->m_axi_bid = 0;
            }
        } else if (state == WR_BWAIT) {
            dut->m_axi_awready = 0;
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 0;
            dut->m_axi_bresp   = 0;
            if constexpr (detail::has_m_axi_bid<VDut>::value) {
                dut->m_axi_bid = 0;
            }
        } else {
            dut->m_axi_awready = 0;
            dut->m_axi_wready  = 0;
            dut->m_axi_bvalid  = 1;
            dut->m_axi_bresp   = bresp;
            if constexpr (detail::has_m_axi_bid<VDut>::value) {
                dut->m_axi_bid = awid;
            }
        }
    }

    template <typename VDut, typename WriteCb = std::function<void(uint32_t, uint8_t, DataT)>>
    void step_before_posedge(const VDut* dut, AxiMode mode, Axi4SparseMemory& mem,
                             std::vector<FaultRule>& wr_faults, std::mt19937& rng,
                             const WriteCb& on_write_cb = WriteCb{}) {
        if (state == WR_IDLE) {
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                addr         = dut->m_axi_awaddr;
                len          = dut->m_axi_awlen;
                beat         = 0;
                aw_wait_cnt  = 0;
                w_wait_cnt   = 0;
                bresp        = eval_fault_rules(wr_faults, addr, 0);
                latched_mode = mode;
                if constexpr (detail::has_m_axi_awid<VDut>::value) {
                    awid = static_cast<uint8_t>(dut->m_axi_awid);
                } else {
                    awid = 0;
                }
                state = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                uint32_t beat_addr = addr + static_cast<uint32_t>(beat) * BeatBytes;
                DataT    wdata     = static_cast<DataT>(dut->m_axi_wdata);
                uint8_t  wstrb     = static_cast<uint8_t>(dut->m_axi_wstrb);
                if (bresp == 0) {
                    if constexpr (BeatBytes == 4) {
                        mem.write_u32(beat_addr, wstrb, static_cast<uint32_t>(wdata));
                    } else {
                        mem.write_u64(beat_addr, wstrb, static_cast<uint64_t>(wdata));
                    }
                    if (on_write_cb) on_write_cb(beat_addr, wstrb, wdata);
                }
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || beat >= len) {
                    if (latched_mode == AXI_SLOW_WR)      b_delay = slow_b_wait;
                    else if (latched_mode == AXI_FIXED)   b_delay = fixed_b_wait;
                    else if (latched_mode == AXI_RAND_BP) b_delay = static_cast<int>(rng() % static_cast<unsigned>(rand_b_mod));
                    else                                  b_delay = 0;
                    state = (b_delay > 0) ? WR_BWAIT : WR_RESP;
                } else {
                    beat++;
                }
            } else if (dut->m_axi_wvalid && !dut->m_axi_wready) {
                w_wait_cnt++;
            }
        } else if (state == WR_BWAIT) {
            if (--b_delay <= 0) state = WR_RESP;
        } else if (state == WR_RESP) {
            if (dut->m_axi_bvalid && dut->m_axi_bready) {
                retire_fault_rules(wr_faults);
                state = WR_IDLE;
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 32-Bit Read-Only AXI4 Slave Responder (L1I_Cache, Sv32_PTW, BootROM)
// Supports configurable wait states, per-beat fault injection, & idle rresp noise.
// ----------------------------------------------------------------------------
class Axi4ReadSlave32 {
public:
    enum class State { IDLE, SEND_R };
    State        state      = State::IDLE;
    uint32_t     burst_addr = 0;
    uint8_t      burst_len  = 0;
    uint8_t      beat_idx   = 0;
    uint8_t      ar_wait    = 0;
    uint8_t      r_wait     = 0;
    uint8_t      idle_rresp_noise = 0;
    std::mt19937 rng;

    Axi4WaitProfile                   profile{};
    std::vector<FaultRule>            rd_faults;
    std::function<uint32_t(uint32_t)> read_word_fn;

    explicit Axi4ReadSlave32(uint32_t seed, std::function<uint32_t(uint32_t)> fn = Axi4SparseMemory::hash_instr_word)
        : rng(seed ^ 0x5A3C96E1U), read_word_fn(std::move(fn)) {}

    void reset() {
        state = State::IDLE;
        burst_addr = 0; burst_len = 0; beat_idx = 0;
        ar_wait = 0; r_wait = 0;
    }

    void clear_faults() { rd_faults.clear(); }
    void inject_rd_fault(uint8_t resp, int beat = -1, uint32_t addr = 0, uint32_t mask = 0, bool one_shot = true) {
        rd_faults.push_back(FaultRule{addr, mask, beat, resp, one_shot, false});
    }

    void arm(const Axi4WaitProfile& p) {
        profile = p;
        if (p.mode == AXI_FIXED)         ar_wait = p.fixed_ar_wait;
        else if (p.mode == AXI_RAND_BP)  ar_wait = static_cast<uint8_t>(rng() % 4U);
        else                             ar_wait = 0;
    }

    uint8_t next_r_wait() {
        if (profile.mode == AXI_FIXED)   return profile.fixed_r_wait;
        if (profile.mode == AXI_RAND_BP) return static_cast<uint8_t>(rng() % 3U);
        return 0;
    }

    template <typename VDut>
    void drive_outputs(VDut* dut, bool in_reset) {
        if (in_reset) {
            dut->m_axi_arready = 0; dut->m_axi_rvalid = 0;
            dut->m_axi_rdata   = 0; dut->m_axi_rresp  = 0; dut->m_axi_rlast = 0;
            return;
        }
        if (state == State::IDLE) {
            dut->m_axi_arready = (ar_wait == 0) ? 1 : 0;
            dut->m_axi_rvalid  = 0; dut->m_axi_rdata = 0;
            dut->m_axi_rresp   = idle_rresp_noise;
            dut->m_axi_rlast   = 0;
        } else {
            dut->m_axi_arready = 0;
            if (r_wait == 0) {
                uint32_t beat_addr = burst_addr + (static_cast<uint32_t>(beat_idx) << 2);
                dut->m_axi_rvalid  = 1;
                dut->m_axi_rdata   = read_word_fn(beat_addr);
                dut->m_axi_rresp   = eval_fault_rules(rd_faults, burst_addr, beat_idx);
                dut->m_axi_rlast   = (beat_idx == burst_len) ? 1 : 0;
            } else {
                dut->m_axi_rvalid  = 0; dut->m_axi_rdata = 0;
                dut->m_axi_rresp   = idle_rresp_noise;
                dut->m_axi_rlast   = 0;
            }
        }
    }

    template <typename VDut>
    void step_before_posedge(const VDut* dut) {
        if (state == State::IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                burst_addr = dut->m_axi_araddr;
                burst_len  = dut->m_axi_arlen;
                beat_idx   = 0;
                state      = State::SEND_R;
                r_wait     = next_r_wait();
            } else if (dut->m_axi_arvalid && ar_wait > 0) {
                ar_wait--;
            }
        } else {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (beat_idx == burst_len) {
                    retire_fault_rules(rd_faults);
                    state   = State::IDLE;
                    ar_wait = (profile.mode == AXI_FIXED)   ? profile.fixed_ar_wait
                            : (profile.mode == AXI_RAND_BP) ? static_cast<uint8_t>(rng() % 4U) : 0;
                } else {
                    beat_idx++;
                    r_wait = next_r_wait();
                }
            } else if (r_wait > 0) {
                r_wait--;
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 64-Bit Single-Outstanding Read-Write AXI4 Slave Responder
// Supports AXI_FAST/SLOW_WR/RAND_BP/FIXED wait states & per-beat R/B faults.
// ----------------------------------------------------------------------------
class Axi4Slave64 {
public:
    Axi4SparseMemory              mem;
    std::mt19937                  rng;
    std::vector<FaultRule>        rd_faults;
    std::vector<FaultRule>        wr_faults;
    Axi4WriteChannel<uint64_t, 8> wr_ch;

    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };

    RdState  rd_state = RD_IDLE;
    uint32_t rd_addr = 0;
    uint8_t  rd_beat = 0, rd_len = 0;
    int      rd_delay = 0;
    int      read_latency_cycles = 0;
    int      fixed_aw_wait = 0, fixed_ar_wait = 0, fixed_r_wait = 0;

    explicit Axi4Slave64(uint32_t seed, Axi4SparseMemory::DefaultByteFn fn = Axi4SparseMemory::hash_default_byte)
        : mem(std::move(fn)), rng(seed ^ 0xA5A55A5AU) {}

    bool rd_busy() const { return rd_state != RD_IDLE; }
    bool wr_busy() const { return wr_ch.busy(); }
    bool busy()    const { return rd_busy() || wr_busy(); }

    void clear_faults() { rd_faults.clear(); wr_faults.clear(); }
    void inject_rd_fault(uint8_t resp, int beat = -1, uint32_t addr = 0, uint32_t mask = 0, bool one_shot = true) {
        rd_faults.push_back(FaultRule{addr, mask, beat, resp, one_shot, false});
    }
    void inject_wr_fault(uint8_t resp, uint32_t addr = 0, uint32_t mask = 0, bool one_shot = true) {
        wr_faults.push_back(FaultRule{addr, mask, -1, resp, one_shot, false});
    }

    void reset() {
        rd_state = RD_IDLE;
        rd_delay = 0;
        wr_ch.reset();
    }

    template <typename VDut>
    void drive_reset_outputs(VDut* dut) {
        wr_ch.drive_reset_outputs(dut);
        dut->m_axi_arready = 0; dut->m_axi_rdata  = 0;
        dut->m_axi_rresp   = 0; dut->m_axi_rlast  = 0; dut->m_axi_rvalid = 0;
        if constexpr (detail::has_m_axi_rid<VDut>::value) dut->m_axi_rid = 0;
        rd_state = RD_IDLE;
        rd_delay = 0;
    }

    template <typename VDut>
    void drive_outputs(VDut* dut, AxiMode mode) {
        bool rd_bp = (mode == AXI_RAND_BP);
        // Read channel
        if (rd_state == RD_IDLE) {
            dut->m_axi_arready = (!rd_bp || (rng() % 2 == 0)) ? 1 : 0;
            dut->m_axi_rvalid  = 0; dut->m_axi_rdata = 0; dut->m_axi_rresp = 0; dut->m_axi_rlast = 0;
        } else if (rd_state == RD_WAIT) {
            dut->m_axi_arready = 0; dut->m_axi_rvalid = 0; dut->m_axi_rdata = 0; dut->m_axi_rresp = 0; dut->m_axi_rlast = 0;
        } else {
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 1;
            dut->m_axi_rdata   = mem.read_u64(rd_addr + static_cast<uint32_t>(rd_beat) * 8U);
            dut->m_axi_rresp   = eval_fault_rules(rd_faults, rd_addr, rd_beat);
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Write channel
        wr_ch.fixed_aw_wait = fixed_aw_wait;
        wr_ch.drive_outputs(dut, mode, rng);
    }

    template <typename VDut>
    void step_before_posedge(const VDut* dut, AxiMode mode) {
        bool rd_bp = (mode == AXI_RAND_BP);
        // 1. Read channel
        if (rd_state == RD_IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                rd_addr  = dut->m_axi_araddr;
                rd_len   = dut->m_axi_arlen;
                rd_beat  = 0;
                rd_delay = read_latency_cycles + (mode == AXI_FIXED ? fixed_r_wait : (rd_bp ? static_cast<int>(rng() % 2) : 0));
                rd_state = (rd_delay > 0) ? RD_WAIT : RD_BURST;
            }
        } else if (rd_state == RD_WAIT) {
            if (--rd_delay <= 0) rd_state = RD_BURST;
        } else if (rd_state == RD_BURST) {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (rd_beat >= rd_len) {
                    retire_fault_rules(rd_faults);
                    rd_state = RD_IDLE;
                } else {
                    rd_beat++;
                    rd_delay = (mode == AXI_FIXED) ? fixed_r_wait : (rd_bp ? static_cast<int>(rng() % 2) : 0);
                    if (rd_delay > 0) rd_state = RD_WAIT;
                }
            }
        }

        // 2. Write channel
        wr_ch.step_before_posedge(dut, mode, mem, wr_faults, rng);
    }
};

// ----------------------------------------------------------------------------
// 64-Bit Multi-ID Out-of-Order & Beat-Interleaving AXI4 Slave Responder (v3)
// For non-blocking caches (L1D_Cache_64, future L2/L3 Directory, GPU DMA).
// Composes Axi4SparseMemory, FaultRule, & shared Axi4WriteChannel.
// ----------------------------------------------------------------------------
class Axi4OooSlave64 {
public:
    struct RdTxn {
        uint8_t               arid       = 0;
        uint32_t              addr       = 0;
        uint8_t               len        = 0;
        uint8_t               beat       = 0;
        int                   delay      = 0;
        uint64_t              accept_ord = 0;
        std::vector<uint64_t> beat_data;
        std::vector<uint8_t>  beat_resp;
    };

    Axi4SparseMemory                                 mem;
    std::mt19937                                     rng;
    std::vector<FaultRule>                           rd_faults;
    std::vector<FaultRule>                           wr_faults;
    Axi4WriteChannel<uint64_t, 8>                    wr_ch;
    std::function<void(uint32_t, uint8_t, uint64_t)> on_write_cb;

    RdSchedMode rd_sched        = RdSchedMode::IN_ORDER;
    AxiMode     wr_mode         = AXI_FAST;
    size_t      max_outstanding = 4;
    uint8_t     id_mask         = 0xFFU;
    int         base_rd_latency = 0;
    bool        hold_r_beats    = false;  // When true, accepts ARs but holds R until released
    int         fixed_aw_wait   = 0;
    int         fixed_w_wait    = 0;
    int         fixed_b_wait    = 0;

    std::vector<RdTxn> active_rds;
    uint64_t           rd_ord_seq = 1;

    // Active R-channel driven beat (held stable per AMBA AXI4 Section A3.2.1 until RVALID && RREADY)
    bool     r_driving  = false;
    uint8_t  r_cur_id   = 0;
    uint64_t r_cur_data = 0;
    uint8_t  r_cur_resp = 0;
    uint8_t  r_cur_last = 0;
    int      r_gap_wait = 0;

    // Slave-side protocol violation reporting (e.g., duplicate active ARID)
    int         proto_errors = 0;
    std::string last_proto_err;

    explicit Axi4OooSlave64(uint32_t seed,
                            Axi4SparseMemory::DefaultByteFn fn = Axi4SparseMemory::hash_default_byte,
                            size_t max_out = 4)
        : mem(std::move(fn)), rng(seed ^ 0xA5A55A5AU), max_outstanding(max_out) {
        wr_ch.slow_aw_wait = 5;
        wr_ch.slow_w_wait  = 4;
        wr_ch.slow_b_wait  = 6;
        wr_ch.rand_b_mod   = 4;
    }

    void reset_channels() {
        active_rds.clear();
        r_driving  = false;
        r_gap_wait = 0;
        wr_ch.reset();
    }

    void reset_all() {
        reset_channels();
        mem.clear();
        rd_faults.clear();
        wr_faults.clear();
        hold_r_beats    = false;
        base_rd_latency = 0;
        rd_sched        = RdSchedMode::IN_ORDER;
        wr_mode         = AXI_FAST;
    }

    bool rd_busy() const { return !active_rds.empty() || r_driving; }
    bool wr_busy() const { return wr_ch.busy(); }
    bool busy()    const { return rd_busy() || wr_busy(); }

    void clear_faults() { rd_faults.clear(); wr_faults.clear(); }

    void inject_rd_fault(uint8_t resp, int beat = -1, uint32_t addr = 0,
                         uint32_t mask = 0, bool one_shot = true) {
        rd_faults.push_back(FaultRule{addr, mask, beat, resp, one_shot, false});
    }

    void inject_wr_fault(uint8_t resp, uint32_t addr = 0,
                         uint32_t mask = 0, bool one_shot = true) {
        wr_faults.push_back(FaultRule{addr, mask, -1, resp, one_shot, false});
    }

    template <typename VDut>
    void drive_reset_outputs(VDut* dut) {
        wr_ch.drive_reset_outputs(dut);
        dut->m_axi_arready = 0;
        dut->m_axi_rdata   = 0;
        dut->m_axi_rresp   = 0;
        dut->m_axi_rlast   = 0;
        dut->m_axi_rvalid  = 0;
        if constexpr (detail::has_m_axi_rid<VDut>::value) {
            dut->m_axi_rid = 0;
        }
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
        return ready[rng() % ready.size()];
    }

    template <typename VDut>
    void drive_outputs(VDut* dut) {
        bool rand_bp = (rd_sched == RdSchedMode::RAND_OOO_BP);

        // ARREADY: combinational-loop-free, up to max_outstanding concurrent reads
        if (active_rds.size() < max_outstanding) {
            dut->m_axi_arready = (!rand_bp || (rng() % 3 != 0)) ? 1 : 0;
        } else {
            dut->m_axi_arready = 0;
        }

        // R channel: pick next eligible beat when not holding an active R beat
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
            if constexpr (detail::has_m_axi_rid<VDut>::value) dut->m_axi_rid = r_cur_id;
            dut->m_axi_rdata  = r_cur_data;
            dut->m_axi_rresp  = r_cur_resp;
            dut->m_axi_rlast  = r_cur_last;
        } else {
            dut->m_axi_rvalid = 0;
            if constexpr (detail::has_m_axi_rid<VDut>::value) dut->m_axi_rid = 0;
            dut->m_axi_rdata  = 0;
            dut->m_axi_rresp  = 0;
            dut->m_axi_rlast  = 0;
        }

        // Write channel (shared Axi4WriteChannel FSM)
        wr_ch.fixed_aw_wait = fixed_aw_wait;
        wr_ch.fixed_w_wait  = fixed_w_wait;
        wr_ch.fixed_b_wait  = fixed_b_wait;
        wr_ch.drive_outputs(dut, wr_mode, rng);
    }

    template <typename VDut>
    void step_before_posedge(const VDut* dut) {
        bool rand_bp = (rd_sched == RdSchedMode::RAND_OOO_BP);

        for (auto& t : active_rds) {
            if (t.delay > 0) t.delay--;
        }
        if (r_gap_wait > 0) r_gap_wait--;

        // 1. AR acceptance
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            uint8_t arid = 0;
            if constexpr (detail::has_m_axi_arid<VDut>::value) {
                arid = static_cast<uint8_t>(dut->m_axi_arid) & id_mask;
                for (const auto& t : active_rds) {
                    if (t.arid == arid) {
                        proto_errors++;
                        last_proto_err = "Duplicate active ARID=" + std::to_string(arid);
                    }
                }
            }
            RdTxn txn;
            txn.arid       = arid;
            txn.addr       = dut->m_axi_araddr;
            txn.len        = dut->m_axi_arlen;
            txn.beat       = 0;
            txn.accept_ord = rd_ord_seq++;
            txn.delay      = base_rd_latency + (rand_bp ? static_cast<int>(rng() % 4) : 0);

            int beats = static_cast<int>(txn.len) + 1;
            txn.beat_data.resize(static_cast<size_t>(beats));
            txn.beat_resp.resize(static_cast<size_t>(beats));
            for (int b = 0; b < beats; ++b) {
                txn.beat_data[static_cast<size_t>(b)] = mem.read_u64(txn.addr + static_cast<uint32_t>(b) * 8U);
                txn.beat_resp[static_cast<size_t>(b)] = eval_fault_rules(rd_faults, txn.addr, b);
            }
            retire_fault_rules(rd_faults);
            active_rds.push_back(std::move(txn));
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

        // 3. Write channel (shared Axi4WriteChannel FSM)
        wr_ch.step_before_posedge(dut, wr_mode, mem, wr_faults, rng, on_write_cb);
    }
};

// ----------------------------------------------------------------------------
// 32-Bit Read-Write AXI4 Slave Responder (RISCV_SoC_Top, L2_Cache DRAM side)
// Supports AXI_FAST/SLOW_WR/RAND_BP, write callback, and per-beat R/B faults.
// ----------------------------------------------------------------------------
class Axi4Slave32 {
public:
    Axi4SparseMemory                                 mem;
    std::mt19937                                     rng;
    std::function<void(uint32_t, uint8_t, uint32_t)> on_write_cb;
    std::vector<FaultRule>                           rd_faults;
    std::vector<FaultRule>                           wr_faults;
    Axi4WriteChannel<uint32_t, 4>                    wr_ch;

    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };

    RdState  rd_state = RD_IDLE;
    uint32_t rd_addr = 0;
    uint8_t  rd_beat = 0, rd_len = 0;
    int      rd_delay = 0;
    int      read_latency_cycles = 0;

    explicit Axi4Slave32(uint32_t seed, Axi4SparseMemory::DefaultByteFn fn = nullptr)
        : mem(std::move(fn)), rng(seed ^ 0x3C6EF372U) {}

    bool rd_busy() const { return rd_state != RD_IDLE; }
    bool wr_busy() const { return wr_ch.busy(); }
    bool busy()    const { return rd_busy() || wr_busy(); }

    void clear_faults() { rd_faults.clear(); wr_faults.clear(); }
    void inject_rd_fault(uint8_t resp, int beat = -1, uint32_t addr = 0, uint32_t mask = 0, bool one_shot = true) {
        rd_faults.push_back(FaultRule{addr, mask, beat, resp, one_shot, false});
    }
    void inject_wr_fault(uint8_t resp, uint32_t addr = 0, uint32_t mask = 0, bool one_shot = true) {
        wr_faults.push_back(FaultRule{addr, mask, -1, resp, one_shot, false});
    }

    void reset() {
        rd_state = RD_IDLE;
        rd_delay = 0;
        wr_ch.reset();
    }

    template <typename VDut>
    void drive_reset_outputs(VDut* dut) {
        wr_ch.drive_reset_outputs(dut);
        dut->m_axi_arready = 0; dut->m_axi_rdata  = 0;
        dut->m_axi_rresp   = 0; dut->m_axi_rlast  = 0; dut->m_axi_rvalid = 0;
        if constexpr (detail::has_m_axi_rid<VDut>::value) dut->m_axi_rid = 0;
        rd_state = RD_IDLE;
        rd_delay = 0;
    }

    template <typename VDut>
    void drive_outputs(VDut* dut, AxiMode mode) {
        bool rd_bp = (mode == AXI_RAND_BP);
        // Read channel
        if (rd_state == RD_IDLE) {
            dut->m_axi_arready = (!rd_bp || (rng() % 2 == 0)) ? 1 : 0;
            dut->m_axi_rvalid  = 0; dut->m_axi_rdata = 0; dut->m_axi_rresp = 0; dut->m_axi_rlast = 0;
        } else if (rd_state == RD_WAIT) {
            dut->m_axi_arready = 0; dut->m_axi_rvalid = 0; dut->m_axi_rdata = 0; dut->m_axi_rresp = 0; dut->m_axi_rlast = 0;
        } else {
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 1;
            dut->m_axi_rdata   = mem.read_u32(rd_addr + static_cast<uint32_t>(rd_beat) * 4U);
            dut->m_axi_rresp   = eval_fault_rules(rd_faults, rd_addr, rd_beat);
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Write channel
        wr_ch.drive_outputs(dut, mode, rng);
    }

    template <typename VDut>
    void step_before_posedge(const VDut* dut, AxiMode mode) {
        bool rd_bp = (mode == AXI_RAND_BP);
        // 1. Read channel
        if (rd_state == RD_IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                rd_addr  = dut->m_axi_araddr;
                rd_len   = dut->m_axi_arlen;
                rd_beat  = 0;
                rd_delay = read_latency_cycles + (rd_bp ? static_cast<int>(rng() % 2) : 0);
                rd_state = (rd_delay > 0) ? RD_WAIT : RD_BURST;
            }
        } else if (rd_state == RD_WAIT) {
            if (--rd_delay <= 0) rd_state = RD_BURST;
        } else if (rd_state == RD_BURST) {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (rd_beat >= rd_len) {
                    retire_fault_rules(rd_faults);
                    rd_state = RD_IDLE;
                } else {
                    rd_beat++;
                    rd_delay = rd_bp ? static_cast<int>(rng() % 2) : 0;
                    if (rd_delay > 0) rd_state = RD_WAIT;
                }
            }
        }

        // 2. Write channel
        wr_ch.step_before_posedge(dut, mode, mem, wr_faults, rng, on_write_cb);
    }
};

// ----------------------------------------------------------------------------
// Parameterized AXI4 Master BFM (32-bit or 64-bit) for DUTs with s_axi_* ports
// v3: Optional ARID/RID & AWID/BID, multi-outstanding read pipelining via
//     queue_read() + pop_completed_read(), & deterministic rready/bready stalls.
// ----------------------------------------------------------------------------
template <typename DataT, uint8_t BeatSizeCode>
class Axi4MasterBFM {
public:
    struct RdReq {
        uint32_t addr               = 0;
        uint8_t  len                = 0;     // 0 = 1 beat, 1 = 2 beats, ...
        uint8_t  burst              = 1;     // INCR
        bool     rand_rready        = false;
        uint8_t  id                 = 0;     // Optional s_axi_arid (v3)
        int      force_rready_stall = 0;     // Deterministic s_axi_rready=0 hold cycles (v3)
    };
    struct WrReq {
        uint32_t             addr               = 0;
        std::vector<DataT>   data;
        std::vector<uint8_t> strb;
        uint8_t              burst              = 1;
        bool                 rand_wvalid        = false;
        bool                 rand_bready        = false;
        uint8_t              id                 = 0;     // Optional s_axi_awid (v3)
        int                  force_bready_stall = 0;     // Deterministic s_axi_bready=0 hold cycles (v3)
    };
    struct RdResp {
        std::vector<DataT>   data;
        std::vector<uint8_t> resp;
        bool                 done = false;
        uint8_t              id   = 0;
    };
    struct WrResp {
        uint8_t resp = 0;
        bool    done = false;
        uint8_t id   = 0;
    };

    struct InFlightRd {
        RdReq  req{};
        RdResp accum{};
    };

    enum class RdSt { IDLE, AR, R };
    enum class WrSt { IDLE, AW, W, B };

    RdSt                                    rd_st = RdSt::IDLE;
    RdReq                                   cur_rd{};
    RdResp                                  last_rd{};
    uint8_t                                 rd_beat = 0;
    std::deque<RdReq>                       ar_queue;
    std::map<uint8_t, std::deque<InFlightRd>> inflight_rds;
    std::deque<RdResp>                      completed_rds;
    int                                     rready_stall_rem = 0;

    WrSt         wr_st = WrSt::IDLE;
    WrReq        cur_wr{};
    WrResp       last_wr{};
    uint8_t      wr_beat = 0;
    int          bready_stall_rem = 0;

    std::mt19937 rng;

    explicit Axi4MasterBFM(uint32_t seed = 0x12345678U) : rng(seed ^ 0x9E3779B9U) {}

    void reset() {
        rd_st = RdSt::IDLE; wr_st = WrSt::IDLE;
        last_rd = RdResp{}; last_wr = WrResp{};
        ar_queue.clear();
        inflight_rds.clear();
        completed_rds.clear();
        rd_beat = 0; wr_beat = 0;
        rready_stall_rem = 0;
        bready_stall_rem = 0;
    }

    size_t active_rd_count() const {
        size_t n = ar_queue.size();
        for (const auto& kv : inflight_rds) n += kv.second.size();
        return n;
    }

    bool rd_busy() const { return active_rd_count() > 0; }
    bool wr_busy() const { return wr_st != WrSt::IDLE; }
    bool busy()    const { return rd_busy() || wr_busy(); }

    bool has_completed_read() const { return !completed_rds.empty(); }
    RdResp pop_completed_read() {
        RdResp r = std::move(completed_rds.front());
        completed_rds.pop_front();
        return r;
    }

    void update_rd_state() {
        if (!ar_queue.empty()) {
            rd_st  = RdSt::AR;
            cur_rd = ar_queue.front();
        } else if (!inflight_rds.empty()) {
            rd_st = RdSt::R;
        } else {
            rd_st = RdSt::IDLE;
        }
    }

    // Pipelined multi-ID read enqueue (allows concurrent outstanding ARs)
    void queue_read(const RdReq& req) {
        ar_queue.push_back(req);
        update_rd_state();
    }

    // Single-outstanding read starter (100% compatible with v2 callers)
    void start_read(const RdReq& req) {
        last_rd = RdResp{};
        rd_beat = 0;
        queue_read(req);
    }

    void start_write(const WrReq& req) {
        cur_wr           = req;
        last_wr          = WrResp{};
        wr_beat          = 0;
        bready_stall_rem = req.force_bready_stall;
        wr_st            = WrSt::AW;
    }

    template <typename VDut>
    void drive_outputs(VDut* dut, bool in_reset) {
        if (in_reset) {
            dut->s_axi_arvalid = 0; dut->s_axi_araddr = 0; dut->s_axi_arlen = 0; dut->s_axi_rready = 0;
            dut->s_axi_awvalid = 0; dut->s_axi_awaddr = 0; dut->s_axi_awlen = 0;
            dut->s_axi_wvalid  = 0; dut->s_axi_wdata  = 0; dut->s_axi_wstrb = 0; dut->s_axi_wlast = 0;
            dut->s_axi_bready  = 0;
            if constexpr (detail::has_s_axi_size<VDut>::value) {
                dut->s_axi_arsize = BeatSizeCode; dut->s_axi_arburst = 1;
                dut->s_axi_awsize = BeatSizeCode; dut->s_axi_awburst = 1;
            }
            if constexpr (detail::has_s_axi_arid<VDut>::value) dut->s_axi_arid = 0;
            if constexpr (detail::has_s_axi_awid<VDut>::value) dut->s_axi_awid = 0;
            rready_stall_rem = 0;
            bready_stall_rem = 0;
            return;
        }

        // AR channel (supports pipelining ARs while earlier reads are awaiting R beats)
        if (!ar_queue.empty()) {
            const auto& ar = ar_queue.front();
            dut->s_axi_arvalid = 1;
            dut->s_axi_araddr  = ar.addr;
            dut->s_axi_arlen   = ar.len;
            if constexpr (detail::has_s_axi_size<VDut>::value) {
                dut->s_axi_arsize  = BeatSizeCode;
                dut->s_axi_arburst = ar.burst;
            }
            if constexpr (detail::has_s_axi_arid<VDut>::value) {
                dut->s_axi_arid = ar.id;
            }
        } else {
            dut->s_axi_arvalid = 0;
            dut->s_axi_araddr  = 0;
            dut->s_axi_arlen   = 0;
            if constexpr (detail::has_s_axi_size<VDut>::value) {
                dut->s_axi_arsize  = BeatSizeCode;
                dut->s_axi_arburst = 1;
            }
            if constexpr (detail::has_s_axi_arid<VDut>::value) {
                dut->s_axi_arid = 0;
            }
        }

        // RREADY channel
        if (!inflight_rds.empty()) {
            if (rready_stall_rem > 0) {
                dut->s_axi_rready = 0;
            } else {
                bool any_rand = false;
                for (const auto& kv : inflight_rds) {
                    if (!kv.second.empty() && kv.second.front().req.rand_rready) {
                        any_rand = true;
                        break;
                    }
                }
                dut->s_axi_rready = (!any_rand || (rng() % 2 == 0)) ? 1 : 0;
            }
        } else {
            dut->s_axi_rready = 0;
        }

        // Write channels
        dut->s_axi_awvalid = (wr_st == WrSt::AW) ? 1 : 0;
        dut->s_axi_awaddr  = (wr_st == WrSt::AW) ? cur_wr.addr : 0;
        dut->s_axi_awlen   = (wr_st == WrSt::AW && !cur_wr.data.empty())
                             ? static_cast<uint8_t>(cur_wr.data.size() - 1) : 0;
        if constexpr (detail::has_s_axi_size<VDut>::value) {
            dut->s_axi_awsize  = BeatSizeCode;
            dut->s_axi_awburst = cur_wr.burst;
        }
        if constexpr (detail::has_s_axi_awid<VDut>::value) {
            dut->s_axi_awid = (wr_st == WrSt::AW) ? cur_wr.id : 0;
        }

        if (wr_st == WrSt::W && wr_beat < cur_wr.data.size()) {
            bool wv = (!cur_wr.rand_wvalid || (rng() % 2 == 0));
            dut->s_axi_wvalid = wv ? 1 : 0;
            dut->s_axi_wdata  = cur_wr.data[wr_beat];
            dut->s_axi_wstrb  = (wr_beat < cur_wr.strb.size())
                                ? cur_wr.strb[wr_beat]
                                : static_cast<uint8_t>((1U << (1U << BeatSizeCode)) - 1U);
            dut->s_axi_wlast  = (wr_beat + 1 == cur_wr.data.size()) ? 1 : 0;
        } else {
            dut->s_axi_wvalid = 0; dut->s_axi_wdata = 0; dut->s_axi_wstrb = 0; dut->s_axi_wlast = 0;
        }

        if (wr_st == WrSt::B) {
            if (bready_stall_rem > 0) dut->s_axi_bready = 0;
            else                      dut->s_axi_bready = (!cur_wr.rand_bready || (rng() % 2 == 0)) ? 1 : 0;
        } else {
            dut->s_axi_bready = 0;
        }
    }

    template <typename VDut>
    void step_before_posedge(const VDut* dut) {
        // Decrement deterministic stall counters while waiting in R / B
        if (!inflight_rds.empty() && rready_stall_rem > 0) rready_stall_rem--;
        if (wr_st == WrSt::B && bready_stall_rem > 0)      bready_stall_rem--;

        // 1. AR acceptance
        if (!ar_queue.empty() && dut->s_axi_arvalid && dut->s_axi_arready) {
            RdReq req = ar_queue.front();
            ar_queue.pop_front();
            uint8_t key = 0;
            if constexpr (detail::has_s_axi_rid<VDut>::value) key = req.id;
            InFlightRd fl;
            fl.req      = req;
            fl.accum.id = req.id;
            inflight_rds[key].push_back(std::move(fl));
            if (req.force_rready_stall > rready_stall_rem) {
                rready_stall_rem = req.force_rready_stall;
            }
            rd_beat = 0;
        }

        // 2. R beat acceptance (supports multi-ID OOO & beat-interleaved returns)
        if (!inflight_rds.empty() && dut->s_axi_rvalid && dut->s_axi_rready) {
            uint8_t rid = 0;
            if constexpr (detail::has_s_axi_rid<VDut>::value) {
                rid = static_cast<uint8_t>(dut->s_axi_rid);
            }
            auto it = inflight_rds.find(rid);
            if (it == inflight_rds.end() || it->second.empty()) {
                // Fallback to first active entry if DUT omits/masks RID
                it = inflight_rds.begin();
            }
            if (it != inflight_rds.end() && !it->second.empty()) {
                auto& fl = it->second.front();
                fl.accum.data.push_back(static_cast<DataT>(dut->s_axi_rdata));
                fl.accum.resp.push_back(static_cast<uint8_t>(dut->s_axi_rresp));
                bool is_last = (dut->s_axi_rlast != 0) ||
                               (fl.accum.data.size() > static_cast<size_t>(fl.req.len));
                if (is_last) {
                    fl.accum.done = true;
                    last_rd       = fl.accum;
                    completed_rds.push_back(std::move(fl.accum));
                    it->second.pop_front();
                    if (it->second.empty()) inflight_rds.erase(it);
                    rd_beat = 0;
                } else {
                    rd_beat = static_cast<uint8_t>(fl.accum.data.size());
                }
            }
        }
        update_rd_state();

        // 3. Write handshake tracking
        if (wr_st == WrSt::AW) {
            if (dut->s_axi_awvalid && dut->s_axi_awready) {
                wr_beat = 0;
                wr_st   = WrSt::W;
            }
        } else if (wr_st == WrSt::W) {
            if (dut->s_axi_wvalid && dut->s_axi_wready) {
                if (dut->s_axi_wlast || wr_beat + 1 >= cur_wr.data.size()) {
                    wr_st = WrSt::B;
                } else {
                    wr_beat++;
                }
            }
        } else if (wr_st == WrSt::B) {
            if (dut->s_axi_bvalid && dut->s_axi_bready) {
                last_wr.resp = static_cast<uint8_t>(dut->s_axi_bresp);
                if constexpr (detail::has_s_axi_bid<VDut>::value) {
                    last_wr.id = static_cast<uint8_t>(dut->s_axi_bid);
                } else {
                    last_wr.id = cur_wr.id;
                }
                last_wr.done = true;
                wr_st        = WrSt::IDLE;
            }
        }
    }
};

using Axi4Master32 = Axi4MasterBFM<uint32_t, 2>;
using Axi4Master64 = Axi4MasterBFM<uint64_t, 3>;

// ----------------------------------------------------------------------------
// Passive AXI4 Channel Stability Protocol Checker (AR / AW / W / R / B)
// v3: Optional defaulted ID & AW burst parameters (100% backward-compatible).
// ----------------------------------------------------------------------------
struct Axi4StabilityMonitor {
    bool     prev_ar = false, prev_aw = false, prev_w = false, prev_r = false, prev_b = false;
    uint32_t ar_addr = 0, aw_addr = 0;
    uint8_t  ar_len  = 0, ar_size = 0, ar_burst = 0, ar_id = 0;
    uint8_t  aw_len  = 0, aw_size = 0, aw_burst = 0, aw_id = 0;
    uint64_t w_data  = 0, r_data  = 0;
    uint8_t  w_strb  = 0, w_last  = 0;
    uint8_t  r_resp  = 0, r_last  = 0, r_id = 0;
    uint8_t  b_resp  = 0, b_id    = 0;

    void reset() { prev_ar = prev_aw = prev_w = prev_r = prev_b = false; }

    std::string check_ar(bool arvalid, bool arready, uint32_t addr, uint8_t len,
                         uint8_t size, uint8_t burst, uint8_t arid = 0) {
        std::string err;
        if (arvalid) {
            if (prev_ar && (addr != ar_addr || len != ar_len || size != ar_size ||
                            burst != ar_burst || arid != ar_id))
                err = "AR payload/ARID changed while ARVALID waited for ARREADY";
            if (!arready) {
                prev_ar = true; ar_addr = addr; ar_len = len;
                ar_size = size; ar_burst = burst; ar_id = arid;
            } else {
                prev_ar = false;
            }
        } else {
            if (prev_ar) err = "ARVALID deasserted before ARREADY handshake";
            prev_ar = false;
        }
        return err;
    }

    std::string check_aw(bool awvalid, bool awready, uint32_t addr,
                         uint8_t len = 0, uint8_t size = 0, uint8_t burst = 0, uint8_t awid = 0) {
        std::string err;
        if (awvalid) {
            if (prev_aw && (addr != aw_addr || len != aw_len || size != aw_size ||
                            burst != aw_burst || awid != aw_id))
                err = "AW payload/AWID changed while AWVALID waited for AWREADY";
            prev_aw  = !awready;
            aw_addr  = addr;
            aw_len   = len;
            aw_size  = size;
            aw_burst = burst;
            aw_id    = awid;
        } else {
            if (prev_aw) err = "AWVALID deasserted before AWREADY handshake";
            prev_aw = false;
        }
        return err;
    }

    std::string check_w(bool wvalid, bool wready, uint64_t data, uint8_t strb, uint8_t last) {
        std::string err;
        if (wvalid) {
            if (prev_w && (data != w_data || strb != w_strb || last != w_last))
                err = "W payload changed while WVALID waited for WREADY";
            prev_w = !wready;
            w_data = data; w_strb = strb; w_last = last;
        } else {
            if (prev_w) err = "WVALID deasserted before WREADY handshake";
            prev_w = false;
        }
        return err;
    }

    std::string check_r(bool rvalid, bool rready, uint64_t data, uint8_t resp,
                        uint8_t last, uint8_t rid = 0) {
        std::string err;
        if (rvalid) {
            if (prev_r && (data != r_data || resp != r_resp || last != r_last || rid != r_id))
                err = "R payload/RID changed while RVALID waited for RREADY";
            prev_r = !rready;
            r_data = data; r_resp = resp; r_last = last; r_id = rid;
        } else {
            if (prev_r) err = "RVALID deasserted before RREADY handshake";
            prev_r = false;
        }
        return err;
    }

    std::string check_b(bool bvalid, bool bready, uint8_t resp, uint8_t bid = 0) {
        std::string err;
        if (bvalid) {
            if (prev_b && (resp != b_resp || bid != b_id))
                err = "B payload/BID changed while BVALID waited for BREADY";
            prev_b = !bready;
            b_resp = resp;
            b_id   = bid;
        } else {
            if (prev_b) err = "BVALID deasserted before BREADY handshake";
            prev_b = false;
        }
        return err;
    }
};

}  // namespace axi4
}  // namespace dv

#endif  // VERIF_COMMON_AXI4_DV_HPP
