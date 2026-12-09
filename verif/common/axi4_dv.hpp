// ============================================================================
// verif/common/axi4_dv.hpp
// Shared AXI4 Sparse Memory, Configurable Wait-State Responders (32b RO & 64b RW),
// & Passive AXI4 Channel Stability / Protocol Monitor
//
// Strictly specification-derived (AMBA AXI4 & docs/rtl_docs_db/).
// ============================================================================
#ifndef VERIF_COMMON_AXI4_DV_HPP
#define VERIF_COMMON_AXI4_DV_HPP

#include <cstdint>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>

#include "dv_harness.hpp"

namespace dv {
namespace axi4 {

// ----------------------------------------------------------------------------
// AXI4 Backpressure / Wait-State Profile
// ----------------------------------------------------------------------------
enum AxiMode : uint8_t {
    AXI_FAST    = 0,  // 0 wait states on all channels
    AXI_SLOW_WR = 1,  // 0 wait states on AR/R; slow AW/W/B (~15c) to stress write buffers
    AXI_RAND_BP = 2,  // Randomized wait states across channels
    AXI_FIXED   = 3   // Deterministic fixed AR & R wait cycles
};

struct Axi4WaitProfile {
    AxiMode mode          = AXI_FAST;
    uint8_t fixed_ar_wait = 0;
    uint8_t fixed_r_wait  = 0;
};

// ----------------------------------------------------------------------------
// Sparse Byte-Addressed Backing Memory (32b & 64b access + .hex loader)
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
        for (int b = 0; b < 4; ++b) {
            w |= static_cast<uint32_t>(read_byte(base + b)) << (b * 8);
        }
        return w;
    }

    void write_u32(uint32_t addr, uint8_t strb, uint32_t data) {
        uint32_t base = addr & ~0x3U;
        for (int b = 0; b < 4; ++b) {
            if ((strb >> b) & 1U) mem[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFU);
        }
    }

    uint64_t read_u64(uint32_t addr) const {
        uint32_t base = addr & ~0x7U;
        uint64_t w = 0;
        for (int b = 0; b < 8; ++b) {
            w |= static_cast<uint64_t>(read_byte(base + b)) << (b * 8);
        }
        return w;
    }

    void write_u64(uint32_t addr, uint8_t strb, uint64_t data) {
        uint32_t base = addr & ~0x7U;
        for (int b = 0; b < 8; ++b) {
            if ((strb >> b) & 1U) mem[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFULL);
        }
    }

    // Load Verilog $readmemh-style .hex file (supports @addr directives & 32-bit words)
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

    // Load raw little-endian binary image into sparse memory
    bool load_bin(const std::string& path, uint32_t base_addr = 0x80000000U) {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs.is_open()) return false;
        uint32_t cur_addr = base_addr;
        char     byte_val = 0;
        while (ifs.get(byte_val)) {
            mem[cur_addr++] = static_cast<uint8_t>(byte_val);
        }
        return true;
    }
};

// ----------------------------------------------------------------------------
// 32-Bit Read-Only AXI4 Slave Responder (for L1I_Cache, BootROM, etc.)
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
    std::mt19937 rng;

    Axi4WaitProfile profile{};
    std::function<uint32_t(uint32_t)> read_word_fn;

    explicit Axi4ReadSlave32(uint32_t seed, std::function<uint32_t(uint32_t)> fn = Axi4SparseMemory::hash_instr_word)
        : rng(seed ^ 0x5A3C96E1U), read_word_fn(std::move(fn)) {}

    void reset() {
        state = State::IDLE;
        burst_addr = 0; burst_len = 0; beat_idx = 0;
        ar_wait = 0; r_wait = 0;
    }

    void arm(const Axi4WaitProfile& p) {
        profile = p;
        if (p.mode == AXI_FIXED)       ar_wait = p.fixed_ar_wait;
        else if (p.mode == AXI_RAND_BP) ar_wait = static_cast<uint8_t>(rng() % 4U);
        else                            ar_wait = 0;
    }

    uint8_t next_r_wait() {
        if (profile.mode == AXI_FIXED)   return profile.fixed_r_wait;
        if (profile.mode == AXI_RAND_BP) return static_cast<uint8_t>(rng() % 3U);
        return 0;
    }

    template <typename VDut>
    void drive_outputs(VDut* dut, bool in_reset) {
        if (in_reset) {
            dut->m_axi_arready = 0;
            dut->m_axi_rvalid  = 0;
            dut->m_axi_rdata   = 0;
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = 0;
            return;
        }
        if (state == State::IDLE) {
            dut->m_axi_arready = (ar_wait == 0) ? 1 : 0;
            dut->m_axi_rvalid  = 0;
            dut->m_axi_rdata   = 0;
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = 0;
        } else {
            dut->m_axi_arready = 0;
            if (r_wait == 0) {
                uint32_t beat_addr = burst_addr + (static_cast<uint32_t>(beat_idx) << 2);
                dut->m_axi_rvalid  = 1;
                dut->m_axi_rdata   = read_word_fn(beat_addr);
                dut->m_axi_rresp   = 0;
                dut->m_axi_rlast   = (beat_idx == burst_len) ? 1 : 0;
            } else {
                dut->m_axi_rvalid  = 0;
                dut->m_axi_rdata   = 0;
                dut->m_axi_rresp   = 0;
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
                    state   = State::IDLE;
                    ar_wait = 0;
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
// 64-Bit Read-Write AXI4 Slave Responder (Independent AR/R and AW/W/B Channels)
// ----------------------------------------------------------------------------
class Axi4Slave64 {
public:
    Axi4SparseMemory mem;
    std::mt19937     rng;

    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };
    enum WrState { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };

    RdState  rd_state        = RD_IDLE;
    uint32_t rd_addr         = 0;
    uint8_t  rd_beat         = 0, rd_len = 0;
    int      rd_delay        = 0;
    int      read_latency_cycles = 0; // Configurable first-beat DRAM read latency (AMAT benchmarks)

    WrState  wr_state        = WR_IDLE;
    AxiMode  wr_latched_mode = AXI_FAST;
    uint32_t wr_addr         = 0;
    uint8_t  wr_beat         = 0, wr_len = 0;
    int      wr_delay        = 0, aw_wait_cnt = 0, w_wait_cnt = 0;

    explicit Axi4Slave64(uint32_t seed, Axi4SparseMemory::DefaultByteFn fn = Axi4SparseMemory::hash_default_byte)
        : mem(std::move(fn)), rng(seed ^ 0xA5A55A5AU) {}

    bool busy() const { return (rd_state != RD_IDLE) || (wr_state != WR_IDLE); }

    void reset() {
        rd_state = RD_IDLE; wr_state = WR_IDLE; wr_latched_mode = AXI_FAST;
        rd_delay = wr_delay = aw_wait_cnt = w_wait_cnt = 0;
    }

    template <typename VDut>
    void drive_reset_outputs(VDut* dut) {
        dut->m_axi_awready = 0; dut->m_axi_wready = 0;
        dut->m_axi_bresp   = 0; dut->m_axi_bvalid = 0;
        dut->m_axi_arready = 0; dut->m_axi_rdata  = 0;
        dut->m_axi_rresp   = 0; dut->m_axi_rlast  = 0; dut->m_axi_rvalid = 0;
        reset();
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
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Write channel (independent of Read channel)
        if (wr_state == WR_IDLE) {
            if (mode == AXI_FAST)         dut->m_axi_awready = 1;
            else if (mode == AXI_SLOW_WR) dut->m_axi_awready = (aw_wait_cnt >= 3) ? 1 : 0;
            else                          dut->m_axi_awready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_wready = 0; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else if (wr_state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (wr_latched_mode == AXI_FAST)         dut->m_axi_wready = 1;
            else if (wr_latched_mode == AXI_SLOW_WR) dut->m_axi_wready = (w_wait_cnt >= 2) ? 1 : 0;
            else                                     dut->m_axi_wready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else if (wr_state == WR_BWAIT) {
            dut->m_axi_awready = 0; dut->m_axi_wready = 0; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else {
            dut->m_axi_awready = 0; dut->m_axi_wready = 0; dut->m_axi_bvalid = 1; dut->m_axi_bresp = 0;
        }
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
                if (rd_beat >= rd_len) rd_state = RD_IDLE;
                else {
                    rd_beat++;
                    rd_delay = rd_bp ? static_cast<int>(rng() % 2) : 0;
                    if (rd_delay > 0) rd_state = RD_WAIT;
                }
            }
        }

        // 2. Write channel
        if (wr_state == WR_IDLE) {
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                wr_addr = dut->m_axi_awaddr; wr_len = dut->m_axi_awlen; wr_beat = 0;
                aw_wait_cnt = 0; w_wait_cnt = 0;
                wr_latched_mode = mode; wr_state = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (wr_state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                mem.write_u64(wr_addr + static_cast<uint32_t>(wr_beat) * 8U,
                              dut->m_axi_wstrb, dut->m_axi_wdata);
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || wr_beat >= wr_len) {
                    if (wr_latched_mode == AXI_SLOW_WR)      wr_delay = 4;
                    else if (wr_latched_mode == AXI_RAND_BP) wr_delay = static_cast<int>(rng() % 3);
                    else                                     wr_delay = 0;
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
            if (dut->m_axi_bvalid && dut->m_axi_bready) wr_state = WR_IDLE;
        }
    }
};

// ----------------------------------------------------------------------------
// 32-Bit Read-Write AXI4 Slave Responder (for RISCV_SoC_Top System Simulation)
// ----------------------------------------------------------------------------
class Axi4Slave32 {
public:
    Axi4SparseMemory mem;
    std::mt19937     rng;
    std::function<void(uint32_t, uint8_t, uint32_t)> on_write_cb;

    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };
    enum WrState { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };

    RdState  rd_state        = RD_IDLE;
    uint32_t rd_addr         = 0;
    uint8_t  rd_beat         = 0, rd_len = 0;
    int      rd_delay        = 0;
    int      read_latency_cycles = 0; // Configurable first-beat DRAM read latency (AMAT benchmarks)

    WrState  wr_state        = WR_IDLE;
    AxiMode  wr_latched_mode = AXI_FAST;
    uint32_t wr_addr         = 0;
    uint8_t  wr_beat         = 0, wr_len = 0;
    int      wr_delay        = 0, aw_wait_cnt = 0, w_wait_cnt = 0;

    explicit Axi4Slave32(uint32_t seed, Axi4SparseMemory::DefaultByteFn fn = nullptr)
        : mem(std::move(fn)), rng(seed ^ 0x3C6EF372U) {}

    bool busy() const { return (rd_state != RD_IDLE) || (wr_state != WR_IDLE); }

    void reset() {
        rd_state = RD_IDLE; wr_state = WR_IDLE; wr_latched_mode = AXI_FAST;
        rd_delay = wr_delay = aw_wait_cnt = w_wait_cnt = 0;
    }

    template <typename VDut>
    void drive_reset_outputs(VDut* dut) {
        dut->m_axi_awready = 0; dut->m_axi_wready = 0;
        dut->m_axi_bresp   = 0; dut->m_axi_bvalid = 0;
        dut->m_axi_arready = 0; dut->m_axi_rdata  = 0;
        dut->m_axi_rresp   = 0; dut->m_axi_rlast  = 0; dut->m_axi_rvalid = 0;
        reset();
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
            dut->m_axi_rresp   = 0;
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Write channel
        if (wr_state == WR_IDLE) {
            if (mode == AXI_FAST)         dut->m_axi_awready = 1;
            else if (mode == AXI_SLOW_WR) dut->m_axi_awready = (aw_wait_cnt >= 3) ? 1 : 0;
            else                          dut->m_axi_awready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_wready = 0; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else if (wr_state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (wr_latched_mode == AXI_FAST)         dut->m_axi_wready = 1;
            else if (wr_latched_mode == AXI_SLOW_WR) dut->m_axi_wready = (w_wait_cnt >= 2) ? 1 : 0;
            else                                     dut->m_axi_wready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else if (wr_state == WR_BWAIT) {
            dut->m_axi_awready = 0; dut->m_axi_wready = 0; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else {
            dut->m_axi_awready = 0; dut->m_axi_wready = 0; dut->m_axi_bvalid = 1; dut->m_axi_bresp = 0;
        }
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
                if (rd_beat >= rd_len) rd_state = RD_IDLE;
                else {
                    rd_beat++;
                    rd_delay = rd_bp ? static_cast<int>(rng() % 2) : 0;
                    if (rd_delay > 0) rd_state = RD_WAIT;
                }
            }
        }

        // 2. Write channel
        if (wr_state == WR_IDLE) {
            if (dut->m_axi_awvalid && dut->m_axi_awready) {
                wr_addr = dut->m_axi_awaddr; wr_len = dut->m_axi_awlen; wr_beat = 0;
                aw_wait_cnt = 0; w_wait_cnt = 0;
                wr_latched_mode = mode; wr_state = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (wr_state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                uint32_t beat_addr = wr_addr + static_cast<uint32_t>(wr_beat) * 4U;
                uint32_t wdata     = static_cast<uint32_t>(dut->m_axi_wdata);
                uint8_t  wstrb     = static_cast<uint8_t>(dut->m_axi_wstrb);
                mem.write_u32(beat_addr, wstrb, wdata);
                if (on_write_cb) on_write_cb(beat_addr, wstrb, wdata);
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || wr_beat >= wr_len) {
                    if (wr_latched_mode == AXI_SLOW_WR)      wr_delay = 4;
                    else if (wr_latched_mode == AXI_RAND_BP) wr_delay = static_cast<int>(rng() % 3);
                    else                                     wr_delay = 0;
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
            if (dut->m_axi_bvalid && dut->m_axi_bready) wr_state = WR_IDLE;
        }
    }
};

// ----------------------------------------------------------------------------
// Passive AXI4 Channel Stability Protocol Checker (AR / AW / W valid-before-ready)
// ----------------------------------------------------------------------------
struct Axi4StabilityMonitor {
    bool     prev_ar = false, prev_aw = false, prev_w = false;
    uint32_t ar_addr = 0, aw_addr = 0;
    uint8_t  ar_len  = 0, ar_size = 0, ar_burst = 0;
    uint64_t w_data  = 0;
    uint8_t  w_strb  = 0, w_last = 0;

    void reset() { prev_ar = prev_aw = prev_w = false; }

    std::string check_ar(bool arvalid, bool arready, uint32_t addr, uint8_t len, uint8_t size, uint8_t burst) {
        std::string err;
        if (arvalid) {
            if (prev_ar && (addr != ar_addr || len != ar_len || size != ar_size || burst != ar_burst)) {
                err = "AR payload changed while ARVALID waited for ARREADY";
            }
            if (!arready) {
                prev_ar = true; ar_addr = addr; ar_len = len; ar_size = size; ar_burst = burst;
            } else {
                prev_ar = false;
            }
        } else {
            if (prev_ar) err = "ARVALID deasserted before ARREADY handshake";
            prev_ar = false;
        }
        return err;
    }

    std::string check_aw(bool awvalid, bool awready, uint32_t addr) {
        std::string err;
        if (awvalid) {
            if (prev_aw && addr != aw_addr) err = "AWADDR changed while AWVALID waited for AWREADY";
            prev_aw = !awready;
            aw_addr = addr;
        } else {
            if (prev_aw) err = "AWVALID deasserted before AWREADY handshake";
            prev_aw = false;
        }
        return err;
    }

    std::string check_w(bool wvalid, bool wready, uint64_t data, uint8_t strb, uint8_t last) {
        std::string err;
        if (wvalid) {
            if (prev_w && (data != w_data || strb != w_strb || last != w_last)) {
                err = "W payload changed while WVALID waited for WREADY";
            }
            prev_w = !wready;
            w_data = data; w_strb = strb; w_last = last;
        } else {
            if (prev_w) err = "WVALID deasserted before WREADY handshake";
            prev_w = false;
        }
        return err;
    }
};

}  // namespace axi4
}  // namespace dv

#endif  // VERIF_COMMON_AXI4_DV_HPP
