// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1D_Cache_64 (Memory)
// Location: verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Memory/L1D_Cache_64.json)
//
// Uses verif/common/ v3:
//   - dv::axi4::Axi4OooSlave64 (4-ID OOO/beat-interleaved AXI4 slave + write ch)
//   - dv::axi4::Axi4StabilityMonitor (AR+ARID, AW+len/size/burst, W, R, B)
//   - dv::TagPool<8> (round-robin 3-bit cpu_req_tag allocator)
//   - dv::SimContext, dv::DvRng, dv::WeightedPicker, dv::CoverageCollector,
//     dv::CycleTraceLogger
//
// Strictly Decoupled 4-Component Architecture:
//   1. Generator (`L1D_Cache_64_Generator`)      - 12 directed/corner/random phases
//   2. Driver (`L1D_Cache_64_Driver`)            - TagPool + pin driving + Axi4OooSlave64
//   3. Passive Monitor (`L1D_Cache_64_Monitor`)  - `const VL1D_Cache_64_dv*` ONLY
//   4. Checker (`L1D_Cache_64_Checker`)          - Golden memory, protocol & 53-bin cov
// ============================================================================

#include "VL1D_Cache_64_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

using dv::axi4::Axi4OooSlave64;
using dv::axi4::Axi4SparseMemory;
using dv::axi4::Axi4StabilityMonitor;
using dv::axi4::AxiMode;
using dv::axi4::RdSchedMode;

// ----------------------------------------------------------------------------
// Spec Constants (docs/rtl_docs_db/Memory/L1D_Cache_64.json)
// ----------------------------------------------------------------------------
constexpr uint32_t kNumMshr     = 4;
constexpr size_t   kNumReqTags  = 8;  // REQ_TAG_W = 3
constexpr uint32_t kHitEdgeLat  = 2;  // IDLE (T) -> TAG_CHECK (T+1) -> TAG_RESP (T+2)
constexpr uint32_t kDramBase    = 0x80000000U;
constexpr uint32_t kMmioBase    = 0x10000000U;

inline uint32_t make_pa(uint32_t ppn, uint32_t va) { return ((ppn & 0xFFFFFU) << 12) | (va & 0xFFFU); }
inline uint32_t line_align(uint32_t pa)            { return pa & ~0xFU; }
inline uint32_t dw_align(uint32_t pa)              { return pa & ~0x7U; }
inline uint32_t set_line(uint32_t way_tag, uint32_t s) { return kDramBase + (way_tag << 10) + (s << 4); }
inline uint8_t  default_mem_byte(uint32_t a)       { return Axi4SparseMemory::hash_default_byte(a); }

// ----------------------------------------------------------------------------
// Passive Transaction & Bus Event Structs (Captured Exclusively from const DUT)
// ----------------------------------------------------------------------------
struct CpuReqPinTx {
    uint64_t seq_id = 0, accept_cycle = 0;
    uint32_t req_addr = 0, pa_ppn = 0, phys_addr = 0, line_addr = 0, dw_addr = 0;
    uint8_t  uncacheable = 0, write_en = 0, write_strb = 0, req_tag = 0;
    uint64_t write_data = 0;
};

struct CpuRespPinTx {
    uint64_t complete_cycle = 0, resp_data = 0;
    uint8_t  is_store = 0, resp_tag = 0, bus_fault = 0;
};

struct AxiArEvent { uint64_t cycle = 0; uint8_t arid = 0; uint32_t addr = 0; uint8_t len = 0, size = 0, burst = 0; };
struct AxiREvent  { uint64_t cycle = 0; uint8_t rid = 0; uint64_t data = 0; uint8_t resp = 0, last = 0; };
struct AxiAwEvent { uint64_t cycle = 0; uint32_t addr = 0; uint8_t len = 0, size = 0, burst = 0; };
struct AxiWEvent  { uint64_t cycle = 0; uint64_t data = 0; uint8_t strb = 0, last = 0; };
struct AxiBEvent  { uint64_t cycle = 0; uint8_t resp = 0; };

struct PhaseCheckSpec {
    std::string label;
    int         exp_miss_delta  = -1;
    int         exp_ar_delta    = -1;
    int         exp_pf_ar_delta = -1;
    int         exp_wb_delta    = -1;
    int         exp_hit_delta   = -1;
    int         exp_min_vb_byp  = -1;
    uint32_t    require_ar_addr = 0xFFFFFFFFU;
    uint32_t    forbid_ar_addr  = 0xFFFFFFFFU;
    std::string cov_bin_on_pass;
};

// ----------------------------------------------------------------------------
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived Golden Reference Model)
// ----------------------------------------------------------------------------
class L1D_Cache_64_Checker {
public:
    Axi4SparseMemory      golden_dram;
    Axi4SparseMemory      axi_backed_dram;
    Axi4SparseMemory      golden_mmio;
    dv::CoverageCollector cov;

    std::array<std::deque<CpuReqPinTx>, kNumReqTags> in_flight_by_tag;

    struct ActiveAxiRd {
        bool     active = false;
        uint32_t addr   = 0;
        uint8_t  len = 0, beat = 0;
        bool     sticky_err = false;
        std::array<uint64_t, 2> data{};
    };
    std::array<ActiveAxiRd, kNumMshr> active_axi_rd{};

    struct FaultLineState { bool active = false, drain_started = false; int sub_drained = 0; };
    std::map<uint32_t, FaultLineState> faulted_lines;
    std::vector<uint32_t>              cycle_rlast_fault_lines;
    std::vector<uint32_t>              phase_ar_addrs;

    struct CompletedUcTxn { bool is_store = false; uint32_t addr = 0; uint64_t rdata = 0; uint8_t resp = 0; };
    std::deque<CompletedUcTxn> completed_uc;

    bool     axi_wr_active = false;
    uint32_t axi_wr_addr   = 0;
    uint8_t  axi_wr_len = 0, axi_wr_beat = 0;
    std::array<uint64_t, 2> axi_wr_data{};
    std::array<uint8_t, 2>  axi_wr_strb{};

    std::set<uint32_t> dirty_lines;
    int      active_refill_ar_count = 0;
    int      max_concurrent_ar      = 0;
    bool     prev_perf_miss_pulse   = false;
    bool     mshr_busy_seen         = false;

    // Phase snapshot baselines
    uint64_t snap_miss = 0, snap_ar = 0, snap_pf_ar = 0, snap_wb = 0, snap_hit = 0, snap_vb_byp = 0;

    // Global metrics
    int      total_checked = 0, pass_count = 0, fail_count = 0;
    uint64_t perf_miss_pulse_count = 0, axi_ar_line_count = 0, axi_ar_pf_count = 0;
    uint64_t axi_ar_uc_count = 0, axi_aw_wb_count = 0, axi_aw_uc_count = 0;
    uint64_t hit_resp_count = 0, snoop_accept_count = 0, ooo_completion_count = 0;
    uint64_t vb_bypass_ar_count = 0, last_completed_seq_id = 0;

    std::vector<std::string> findings;

    L1D_Cache_64_Checker()
        : golden_dram(default_mem_byte),
          axi_backed_dram(default_mem_byte),
          golden_mmio(default_mem_byte) {
        static constexpr std::pair<const char*, uint64_t> kBins[] = {
            {"cpu/load_hit_3c", 5},            {"cpu/store_hit_3c", 5},
            {"cpu/load_miss", 5},              {"cpu/store_miss_write_alloc", 3},
            {"cpu/byte_strobe_partial", 5},    {"cpu/byte_strobe_zero", 1},
            {"cpu/byte_strobe_full", 5},       {"cpu/word0_access", 5},
            {"cpu/word1_access", 5},           {"cpu/vipt_alias_hit", 1},
            {"cpu/vipt_diff_ppn", 1},          {"cpu/boundary_set_0", 1},
            {"cpu/boundary_set_63", 1},        {"mshr/concurrent_4_ar", 1},
            {"mshr/hit_under_miss", 1},        {"mshr/ooo_completion", 2},
            {"mshr/beat_interleaved_r", 1},    {"mshr/secondary_merge", 2},
            {"mshr/sub_queue_park_retry", 1},  {"mshr/all_full_park_retry", 1},
            {"mshr/miss_alloc_direct_drain", 1}, {"vb/dirty_evict_wb", 2},
            {"vb/non_conflict_ar_bypass", 1},  {"vb/back_to_back_stall", 1},
            {"uc/mmio_read_ok", 2},            {"uc/mmio_write_ok", 2},
            {"uc/mmio_read_fault", 1},         {"uc/mmio_write_fault", 1},
            {"uc/mmio_serialized_behind_busy", 1}, {"fault/refill_rresp_err", 2},
            {"snoop/accepted", 3},             {"snoop/dirty_wb", 1},
            {"snoop/priority_over_cpu", 1},    {"neg/tlb_miss_suppressed", 2},
            {"neg/page_fault_suppressed", 2},  {"reset/mid_flight_recovery", 1},
            {"pf/bg_prefetch_ar", 5},          {"pf/stride_non_seq_suppressed", 1},
            {"pf/stride_plus1_triggers_plus2", 1}, {"pf/tagged_plus2_chain", 2},
            {"pf/cross_1kb_same_page", 1},     {"pf/page_fe_clamped_to_ff", 2},
            {"pf/page_4kb_clamped", 3},        {"pf/demand_merge_promote", 1},
            {"pf/drop_already_cached", 1},     {"pf/drop_mshr_match", 1},
            {"pf/drop_vb_conflict", 1},        {"pf/mshr_reserve_for_demand", 1},
            {"pf/cancel_on_mmio", 1},          {"pf/cancel_on_snoop", 1},
            {"pf/prefetch_fault_silent_drop", 2}, {"pf/prefetch_dirty_evict", 1},
            {"pf/retry_no_prefetch", 1},
        };
        for (const auto& kv : kBins) cov.define(kv.first, kv.second);
    }

    void record_fail(uint64_t cycle, const std::string& msg) {
        fail_count++;
        std::ostringstream oss;
        oss << "[Cycle " << cycle << "] " << msg;
        findings.push_back(oss.str());
        if (findings.size() <= 30) std::cerr << "[DV-FAIL] " << oss.str() << "\n";
    }

    void on_reset(bool clear_mem = false) {
        for (auto& q : in_flight_by_tag) q.clear();
        for (auto& r : active_axi_rd) r = ActiveAxiRd{};
        faulted_lines.clear();
        cycle_rlast_fault_lines.clear();
        phase_ar_addrs.clear();
        completed_uc.clear();
        axi_wr_active          = false;
        dirty_lines.clear();
        active_refill_ar_count = 0;
        prev_perf_miss_pulse   = false;
        last_completed_seq_id  = 0;
        if (clear_mem) {
            golden_dram.clear();
            axi_backed_dram.clear();
            golden_mmio.clear();
        } else {
            golden_dram.mem = axi_backed_dram.mem;
        }
    }

    void take_snapshot() {
        snap_miss   = perf_miss_pulse_count;
        snap_ar     = axi_ar_line_count;
        snap_pf_ar  = axi_ar_pf_count;
        snap_wb     = axi_aw_wb_count;
        snap_hit    = hit_resp_count;
        snap_vb_byp = vb_bypass_ar_count;
        phase_ar_addrs.clear();
    }

    void verify_phase(uint64_t cycle, const PhaseCheckSpec& sp) {
        int d_miss  = static_cast<int>(perf_miss_pulse_count - snap_miss);
        int d_ar    = static_cast<int>(axi_ar_line_count - snap_ar);
        int d_pf_ar = static_cast<int>(axi_ar_pf_count - snap_pf_ar);
        int d_wb    = static_cast<int>(axi_aw_wb_count - snap_wb);
        int d_hit   = static_cast<int>(hit_resp_count - snap_hit);
        int d_vb    = static_cast<int>(vb_bypass_ar_count - snap_vb_byp);
        bool ok     = true;
        auto chk_eq = [&](int exp, int got, const char* what) {
            if (exp >= 0 && got != exp) {
                ok = false;
                record_fail(cycle, "[" + sp.label + "] " + what + " mismatch: exp=" +
                            std::to_string(exp) + " got=" + std::to_string(got));
            }
        };
        chk_eq(sp.exp_miss_delta,  d_miss,  "perf_miss_pulse delta");
        chk_eq(sp.exp_ar_delta,    d_ar,    "AXI AR line count");
        chk_eq(sp.exp_pf_ar_delta, d_pf_ar, "Background prefetch AR delta");
        chk_eq(sp.exp_wb_delta,    d_wb,    "Dirty WB count");
        chk_eq(sp.exp_hit_delta,   d_hit,   "3-cycle hit count");
        if (sp.exp_min_vb_byp >= 0 && d_vb < sp.exp_min_vb_byp) {
            ok = false;
            record_fail(cycle, "[" + sp.label + "] Non-conflicting MSHR bypass AR count < " +
                        std::to_string(sp.exp_min_vb_byp) + " (got=" + std::to_string(d_vb) + ")");
        }
        if (sp.require_ar_addr != 0xFFFFFFFFU &&
            std::find(phase_ar_addrs.begin(), phase_ar_addrs.end(), sp.require_ar_addr) == phase_ar_addrs.end()) {
            ok = false;
            record_fail(cycle, "[" + sp.label + "] Expected AXI AR addr " +
                        dv::fmt_hex32(sp.require_ar_addr) + " was never issued!");
        }
        if (sp.forbid_ar_addr != 0xFFFFFFFFU &&
            std::find(phase_ar_addrs.begin(), phase_ar_addrs.end(), sp.forbid_ar_addr) != phase_ar_addrs.end()) {
            ok = false;
            record_fail(cycle, "[" + sp.label + "] Forbidden AXI AR addr " +
                        dv::fmt_hex32(sp.forbid_ar_addr) + " was unexpectedly issued!");
        }
        if (ok && !sp.cov_bin_on_pass.empty()) cov.hit(sp.cov_bin_on_pass);
    }

    bool has_in_flight() const {
        for (const auto& q : in_flight_by_tag) if (!q.empty()) return true;
        return false;
    }

    int total_in_flight() const {
        int n = 0;
        for (const auto& q : in_flight_by_tag) n += static_cast<int>(q.size());
        return n;
    }

    bool has_in_flight_for_line(uint32_t line_addr) const {
        for (const auto& q : in_flight_by_tag)
            for (const auto& tx : q)
                if (!tx.uncacheable && tx.line_addr == line_addr) return true;
        return false;
    }

    void on_cpu_accept(const CpuReqPinTx& tx, bool mshr_busy_pin, bool vb_busy_pin) {
        in_flight_by_tag[tx.req_tag].push_back(tx);

        uint32_t set_idx = (tx.req_addr >> 4) & 0x3FU;
        if (set_idx == 0)  cov.hit("cpu/boundary_set_0");
        if (set_idx == 63) cov.hit("cpu/boundary_set_63");
        cov.hit(((tx.req_addr >> 3) & 1U) ? "cpu/word1_access" : "cpu/word0_access");
        if (tx.write_en) {
            if (tx.write_strb == 0x00)      cov.hit("cpu/byte_strobe_zero");
            else if (tx.write_strb == 0xFF) cov.hit("cpu/byte_strobe_full");
            else                            cov.hit("cpu/byte_strobe_partial");
        }
        if (((tx.req_addr >> 12) & 0xFFFFFU) != tx.pa_ppn) cov.hit("cpu/vipt_alias_hit");
        if (tx.pa_ppn != (kDramBase >> 12) && !tx.uncacheable) cov.hit("cpu/vipt_diff_ppn");
        if (tx.uncacheable && (mshr_busy_pin || vb_busy_pin)) cov.hit("uc/mmio_serialized_behind_busy");
    }

    void on_snoop_accept(uint64_t cycle, bool mshr_busy, bool cpu_req_contending, bool cpu_req_ready) {
        snoop_accept_count++;
        cov.hit("snoop/accepted");
        if (mshr_busy) {
            record_fail(cycle, "snoop_inval_ready asserted while mshr_busy == 1 (spec requires !mshr_any_active)");
        }
        if (cpu_req_contending) {
            if (cpu_req_ready) {
                record_fail(cycle, "cpu_req_ready==1 while snoop_inval_valid && snoop_inval_ready (snoop priority violation)");
            } else {
                cov.hit("snoop/priority_over_cpu");
            }
        }
    }

    void on_axi_ar(const AxiArEvent& ev, bool mshr_busy_pin, bool vb_aw_valid, uint32_t vb_aw_addr) {
        if (ev.size != 3 || ev.burst != 1) {
            record_fail(ev.cycle, "AXI AR invalid arsize/arburst: size=" +
                        std::to_string(ev.size) + " burst=" + std::to_string(ev.burst));
        }
        if (ev.len == 1) {
            axi_ar_line_count++;
            phase_ar_addrs.push_back(ev.addr);
            if (!has_in_flight_for_line(ev.addr)) {
                axi_ar_pf_count++;
                cov.hit("pf/bg_prefetch_ar");
            }
            if ((ev.addr & 0xFU) != 0) {
                record_fail(ev.cycle, "AXI AR cache refill not 16-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            }
            bool     vb_in_flight = (axi_wr_active && axi_wr_len == 1) || vb_aw_valid;
            uint32_t cur_vb_addr  = (axi_wr_active && axi_wr_len == 1) ? axi_wr_addr : vb_aw_addr;
            if (vb_in_flight && cur_vb_addr == ev.addr) {
                record_fail(ev.cycle, "VB COHERENCY VIOLATION: AR issued for line " +
                            dv::fmt_hex32(ev.addr) + " while dirty VB writeback still active!");
            } else if (vb_in_flight && cur_vb_addr != ev.addr) {
                vb_bypass_ar_count++;
                cov.hit("vb/non_conflict_ar_bypass");
            }
            auto fit = faulted_lines.find(ev.addr);
            if (fit != faulted_lines.end()) {
                if (fit->second.active && fit->second.sub_drained == 0) {
                    record_fail(ev.cycle, "New AR issued for line " + dv::fmt_hex32(ev.addr) +
                                " before prior faulted refill drained any sub-entry!");
                }
                faulted_lines.erase(fit);
            }
            if (active_axi_rd[ev.arid].active) {
                record_fail(ev.cycle, "Duplicate active AXI AR on ARID=" + std::to_string(ev.arid));
            }
            active_axi_rd[ev.arid] = ActiveAxiRd{true, ev.addr, ev.len, 0, false, {0, 0}};
            active_refill_ar_count++;
            if (active_refill_ar_count > max_concurrent_ar) max_concurrent_ar = active_refill_ar_count;
            if (active_refill_ar_count >= 4) cov.hit("mshr/concurrent_4_ar");
        } else if (ev.len == 0) {
            axi_ar_uc_count++;
            if ((ev.addr & 0x7U) != 0)
                record_fail(ev.cycle, "AXI AR MMIO read not 8-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            if (ev.arid != 0)
                record_fail(ev.cycle, "AXI AR MMIO read arid != 0: arid=" + std::to_string(ev.arid));
            if (mshr_busy_pin || active_refill_ar_count > 0 || axi_wr_active)
                record_fail(ev.cycle, "MMIO READ SERIALIZATION VIOLATION: UC AR started while MSHR or VB busy!");
            active_axi_rd[0] = ActiveAxiRd{true, ev.addr, 0, 0, false, {0, 0}};
        } else {
            record_fail(ev.cycle, "Unexpected AXI arlen=" + std::to_string(ev.len));
        }
    }

    void on_axi_r(const AxiREvent& ev, uint8_t prev_rid_seen, bool prev_r_was_nonlast) {
        auto& slot = active_axi_rd[ev.rid];
        if (!slot.active) {
            record_fail(ev.cycle, "AXI R beat accepted for inactive RID=" + std::to_string(ev.rid));
            return;
        }
        if (prev_r_was_nonlast && prev_rid_seen != ev.rid && slot.len == 1) cov.hit("mshr/beat_interleaved_r");
        if (slot.beat < 2) slot.data[slot.beat] = ev.data;
        if (ev.resp != 0) slot.sticky_err = true;
        if ((ev.last != 0) != (slot.beat == slot.len)) {
            record_fail(ev.cycle, "AXI R RLAST mismatch on RID=" + std::to_string(ev.rid));
        }
        if (ev.last) {
            if (slot.len == 1) {
                if (active_refill_ar_count > 0) active_refill_ar_count--;
                if (slot.sticky_err) cycle_rlast_fault_lines.push_back(slot.addr);
            } else {
                completed_uc.push_back(CompletedUcTxn{false, slot.addr, slot.data[0],
                                                      static_cast<uint8_t>(slot.sticky_err ? 2 : 0)});
            }
            slot.active = false;
        } else {
            slot.beat++;
        }
    }

    void on_axi_aw(const AxiAwEvent& ev, bool mshr_busy_pin) {
        if (ev.size != 3 || ev.burst != 1)
            record_fail(ev.cycle, "AXI AW invalid awsize/awburst: size=" +
                        std::to_string(ev.size) + " burst=" + std::to_string(ev.burst));
        if (axi_wr_active) record_fail(ev.cycle, "AXI AW accepted while prior write still active");
        axi_wr_active = true;
        axi_wr_addr   = ev.addr;
        axi_wr_len    = ev.len;
        axi_wr_beat   = 0;
        axi_wr_data   = {0, 0};
        axi_wr_strb   = {0, 0};
        if (ev.len == 1) {
            axi_aw_wb_count++;
            if (snoop_accept_count > 0) cov.hit("snoop/dirty_wb");
            if ((ev.addr & 0xFU) != 0)
                record_fail(ev.cycle, "AXI AW dirty victim WB not 16-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            if (dirty_lines.find(ev.addr) == dirty_lines.end())
                record_fail(ev.cycle, "SPURIOUS WRITEBACK: AXI AW for non-dirty line " + dv::fmt_hex32(ev.addr));
        } else if (ev.len == 0) {
            axi_aw_uc_count++;
            if ((ev.addr & 0x7U) != 0)
                record_fail(ev.cycle, "AXI AW MMIO store not 8-byte aligned: addr=" + dv::fmt_hex32(ev.addr));
            if (mshr_busy_pin || active_refill_ar_count > 0)
                record_fail(ev.cycle, "MMIO WRITE SERIALIZATION VIOLATION: UC AW started while MSHR busy!");
        } else {
            record_fail(ev.cycle, "Unexpected AXI awlen=" + std::to_string(ev.len));
        }
    }

    void on_axi_w(const AxiWEvent& ev) {
        if (!axi_wr_active) { record_fail(ev.cycle, "AXI W beat accepted with no active AW"); return; }
        if (axi_wr_beat < 2) { axi_wr_data[axi_wr_beat] = ev.data; axi_wr_strb[axi_wr_beat] = ev.strb; }
        if ((ev.last != 0) != (axi_wr_beat == axi_wr_len)) {
            record_fail(ev.cycle, "AXI W WLAST mismatch: beat=" + std::to_string(axi_wr_beat) +
                        " awlen=" + std::to_string(axi_wr_len));
        }
        if (axi_wr_len == 1) {
            if (ev.strb != 0xFF) record_fail(ev.cycle, "Dirty WB wstrb != 0xFF: got=" + dv::fmt_hex8(ev.strb));
            uint32_t beat_addr = axi_wr_addr + static_cast<uint32_t>(axi_wr_beat) * 8U;
            uint64_t exp_data  = golden_dram.read_u64(beat_addr);
            if (ev.data != exp_data) {
                record_fail(ev.cycle, "DIRTY WB DATA MISMATCH at " + dv::fmt_hex32(beat_addr) +
                            ": exp=" + dv::fmt_hex64(exp_data) + " got=" + dv::fmt_hex64(ev.data));
            }
        }
        axi_wr_beat++;
    }

    void on_axi_b(const AxiBEvent& ev) {
        if (!axi_wr_active) { record_fail(ev.cycle, "AXI B handshake with no active write"); return; }
        if (axi_wr_len == 1) {
            if (ev.resp == 0) {
                axi_backed_dram.write_u64(axi_wr_addr + 0, axi_wr_strb[0], axi_wr_data[0]);
                axi_backed_dram.write_u64(axi_wr_addr + 8, axi_wr_strb[1], axi_wr_data[1]);
            }
            dirty_lines.erase(axi_wr_addr);
            cov.hit("vb/dirty_evict_wb");
        } else if (axi_wr_len == 0) {
            completed_uc.push_back(CompletedUcTxn{true, axi_wr_addr, 0, ev.resp});
        }
        axi_wr_active = false;
    }

    void on_cycle_status(uint64_t cycle, bool perf_miss_pulse, bool mshr_busy,
                         bool cpu_req_ready, bool vb_busy_pin,
                         bool cpu_resp_valid, uint32_t resp_line_if_valid) {
        if (active_refill_ar_count > 0 && !mshr_busy)
            record_fail(cycle, "mshr_busy == 0 while cacheable refill AXI AR is still active!");
        if (perf_miss_pulse) {
            perf_miss_pulse_count++;
            if (prev_perf_miss_pulse)
                record_fail(cycle, "perf_miss_pulse asserted on two consecutive cycles (spec: 1-cycle registered pulse)");
        }
        if (prev_perf_miss_pulse && cpu_resp_valid) cov.hit("mshr/miss_alloc_direct_drain");
        prev_perf_miss_pulse = perf_miss_pulse;
        if (mshr_busy) mshr_busy_seen = true;

        // Passive pin-level secondary-merge / park / VB-stall coverage
        if (mshr_busy && !cpu_req_ready && total_in_flight() >= 4) {
            cov.hit("mshr/secondary_merge");
            if (total_in_flight() >= 5) {
                cov.hit("mshr/sub_queue_park_retry");
                cov.hit("mshr/all_full_park_retry");
            }
        }
        if (vb_busy_pin && !cpu_req_ready && !mshr_busy) cov.hit("vb/back_to_back_stall");

        for (uint32_t fline : cycle_rlast_fault_lines) {
            if (has_in_flight_for_line(fline)) faulted_lines[fline] = FaultLineState{true, false, 0};
            else                               cov.hit("pf/prefetch_fault_silent_drop");
        }
        cycle_rlast_fault_lines.clear();

        for (auto it = faulted_lines.begin(); it != faulted_lines.end(); ) {
            if (it->second.drain_started && (!cpu_resp_valid || resp_line_if_valid != it->first))
                it = faulted_lines.erase(it);
            else
                ++it;
        }
    }

    std::string on_cpu_resp(const CpuRespPinTx& out, bool mshr_busy_pin,
                            uint64_t& out_seq_id, uint32_t& out_line_addr) {
        out_seq_id = 0; out_line_addr = 0;
        auto& q = in_flight_by_tag[out.resp_tag];
        if (q.empty()) {
            record_fail(out.complete_cycle, "SPURIOUS cpu_resp_valid for idle resp_tag=" +
                        std::to_string(out.resp_tag));
            return "FAIL [Spurious Resp]";
        }
        const CpuReqPinTx in = q.front();
        q.pop_front();
        out_seq_id    = in.seq_id;
        out_line_addr = in.line_addr;
        total_checked++;

        uint64_t lat = out.complete_cycle - in.accept_cycle;
        if (in.seq_id < last_completed_seq_id) { ooo_completion_count++; cov.hit("mshr/ooo_completion"); }
        else                                   { last_completed_seq_id = in.seq_id; }

        bool ok = true;
        std::ostringstream err;
        if (out.is_store != in.write_en) {
            ok = false;
            err << "is_store mismatch (exp=" << int(in.write_en) << " got=" << int(out.is_store) << "); ";
        }

        if (in.uncacheable) {
            if (completed_uc.empty()) {
                ok = false; err << "UC_RESP with no completed single-beat AXI MMIO txn; ";
            } else {
                const auto uc = completed_uc.front();
                completed_uc.pop_front();
                if (uc.is_store != (in.write_en != 0)) { ok = false; err << "UC AXI direction mismatch; "; }
                if (uc.addr != in.dw_addr) {
                    ok = false;
                    err << "UC AXI addr mismatch (exp=" << dv::fmt_hex32(in.dw_addr)
                        << " got=" << dv::fmt_hex32(uc.addr) << "); ";
                }
                uint8_t exp_fault = (uc.resp != 0) ? 1 : 0;
                if (out.bus_fault != exp_fault) {
                    ok = false;
                    err << "UC bus_fault mismatch (exp=" << int(exp_fault) << " got=" << int(out.bus_fault) << "); ";
                }
                uint64_t exp_data = (!in.write_en && !exp_fault) ? uc.rdata : 0ULL;
                if (!in.write_en && !exp_fault) {
                    uint64_t mem_exp = golden_mmio.read_u64(in.dw_addr);
                    if (uc.rdata != mem_exp) {
                        ok = false;
                        err << "UC AXI rdata vs golden_mmio mismatch (exp=" << dv::fmt_hex64(mem_exp)
                            << " got=" << dv::fmt_hex64(uc.rdata) << "); ";
                    }
                }
                if (out.resp_data != exp_data) {
                    ok = false;
                    err << "UC resp_data mismatch (exp=" << dv::fmt_hex64(exp_data)
                        << " got=" << dv::fmt_hex64(out.resp_data) << "); ";
                }
                if (in.write_en && !exp_fault) golden_mmio.write_u64(in.dw_addr, in.write_strb, in.write_data);
                cov.hit(in.write_en ? (exp_fault ? "uc/mmio_write_fault" : "uc/mmio_write_ok")
                                    : (exp_fault ? "uc/mmio_read_fault"  : "uc/mmio_read_ok"));
            }
        } else {
            auto fit = faulted_lines.find(in.line_addr);
            bool exp_fault = (fit != faulted_lines.end() && fit->second.active);
            if (exp_fault) {
                fit->second.drain_started = true;
                fit->second.sub_drained++;
                cov.hit("fault/refill_rresp_err");
                if (out.bus_fault != 1) { ok = false; err << "Cacheable refill fault missed: exp bus_fault=1 got=0; "; }
                if (out.resp_data != 0ULL) {
                    ok = false; err << "Faulted refill resp_data != 0: got=" << dv::fmt_hex64(out.resp_data) << "; ";
                }
            } else {
                if (out.bus_fault != 0) { ok = false; err << "Unexpected bus_fault=1 on clean cacheable txn; "; }
                if (in.write_en) {
                    if (out.resp_data != 0ULL) {
                        ok = false; err << "Store resp_data != 0: got=" << dv::fmt_hex64(out.resp_data) << "; ";
                    }
                    golden_dram.write_u64(in.dw_addr, in.write_strb, in.write_data);
                    dirty_lines.insert(in.line_addr);
                } else {
                    uint64_t exp_data = golden_dram.read_u64(in.dw_addr);
                    if (out.resp_data != exp_data) {
                        ok = false;
                        err << "Load data mismatch at PA=" << dv::fmt_hex32(in.dw_addr)
                            << " (exp=" << dv::fmt_hex64(exp_data) << " got=" << dv::fmt_hex64(out.resp_data) << "); ";
                    }
                }
                if (lat == kHitEdgeLat) {
                    hit_resp_count++;
                    cov.hit(in.write_en ? "cpu/store_hit_3c" : "cpu/load_hit_3c");
                    if (mshr_busy_pin) cov.hit("mshr/hit_under_miss");
                } else {
                    cov.hit(in.write_en ? "cpu/store_miss_write_alloc" : "cpu/load_miss");
                }
            }
        }

        if (ok) {
            pass_count++;
            std::ostringstream oss;
            oss << "COMPLETE (" << (lat + 1) << "c) -> PASS" << (out.bus_fault ? " [FAULT]" : "");
            return oss.str();
        }
        std::ostringstream oss;
        oss << "SEQ#" << in.seq_id << " PA=" << dv::fmt_hex32(in.phys_addr)
            << " (" << (in.uncacheable ? "UC " : "") << (in.write_en ? "ST" : "LD")
            << " tag=" << int(in.req_tag) << "): " << err.str();
        record_fail(out.complete_cycle, oss.str());
        return "FAIL [" + err.str() + "]";
    }
};

// ----------------------------------------------------------------------------
// 3. PASSIVE PIN-LEVEL MONITOR (`const VL1D_Cache_64_dv*` ONLY)
// Zero coupling to Generator or Driver; uses v3 Axi4StabilityMonitor.
// ----------------------------------------------------------------------------
class L1D_Cache_64_PassiveMonitor {
public:
    const VL1D_Cache_64_dv* dut;
    Axi4StabilityMonitor    axi_stab;
    uint8_t                 prev_rid_seen      = 0;
    bool                    prev_r_was_nonlast = false;
    int                     consec_reset_cycs  = 0;
    bool                    seen_post_reset    = false;
    uint64_t                next_mon_seq_id    = 1;

    explicit L1D_Cache_64_PassiveMonitor(const VL1D_Cache_64_dv* d) : dut(d) {}

    static std::string trace_cols(uint64_t seq_id, bool is_rst, const char* op,
                                  const std::string& pa, const std::string& axi) {
        std::ostringstream oss;
        oss << dv::fmt_seq_id(seq_id, is_rst) << "| "
            << std::left << std::setw(4) << op << " | "
            << std::setw(10) << pa << " | "
            << std::setw(26) << axi << " |";
        return oss.str();
    }

    void sample_cycle(uint64_t cycle, L1D_Cache_64_Checker& chk, dv::CycleTraceLogger& log) {
        if (dut->reset) {
            if (seen_post_reset && consec_reset_cycs == 0 && chk.total_checked > 0) {
                chk.cov.hit("reset/mid_flight_recovery");
            }
            axi_stab.reset();
            prev_r_was_nonlast = false;
            if (consec_reset_cycs >= 1 &&
                (dut->cpu_resp_valid || dut->mshr_busy || dut->m_axi_arvalid ||
                 dut->m_axi_awvalid || dut->m_axi_wvalid)) {
                chk.record_fail(cycle, "Outputs not quiescent after synchronous reset edge!");
            }
            consec_reset_cycs++;
            if (log.is_open()) {
                log.log_row(cycle, true, "RESET", trace_cols(0, true, "-", "-", "-"), "DUT Reset asserted");
            }
            return;
        }
        consec_reset_cycs = 0;
        seen_post_reset   = true;

        // 1. AMBA AXI4 Section A3.2.1 Channel Stability (v3 covers ARID & AW len/size/burst natively)
        uint8_t cur_arid = static_cast<uint8_t>(dut->m_axi_arid & 0x3U);
        for (const auto& e : {
            axi_stab.check_ar(dut->m_axi_arvalid, dut->m_axi_arready, dut->m_axi_araddr,
                              dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst, cur_arid),
            axi_stab.check_aw(dut->m_axi_awvalid, dut->m_axi_awready, dut->m_axi_awaddr,
                              dut->m_axi_awlen, dut->m_axi_awsize, dut->m_axi_awburst),
            axi_stab.check_w(dut->m_axi_wvalid, dut->m_axi_wready,
                             dut->m_axi_wdata, dut->m_axi_wstrb, dut->m_axi_wlast)
        }) {
            if (!e.empty()) chk.record_fail(cycle, "AXI Stability: " + e);
        }

        // 2. Passive AXI4 Bus Handshakes
        std::ostringstream axi_oss;
        bool has_axi = false;
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            AxiArEvent ev{cycle, cur_arid, dut->m_axi_araddr, dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst};
            chk.on_axi_ar(ev, dut->mshr_busy != 0, dut->m_axi_awvalid && dut->m_axi_awlen == 1, dut->m_axi_awaddr);
            axi_oss << "AR[" << int(ev.arid) << "] " << dv::fmt_hex32(ev.addr) << " L=" << int(ev.len);
            has_axi = true;
        }
        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            uint8_t rid = static_cast<uint8_t>(dut->m_axi_rid & 0x3U);
            AxiREvent ev{cycle, rid, dut->m_axi_rdata, dut->m_axi_rresp, dut->m_axi_rlast};
            chk.on_axi_r(ev, prev_rid_seen, prev_r_was_nonlast);
            prev_rid_seen      = rid;
            prev_r_was_nonlast = (ev.last == 0);
            if (!has_axi) axi_oss << "R[" << int(rid) << "] r=" << int(ev.resp) << (ev.last ? " LAST" : " B0");
            has_axi = true;
        }
        if (dut->m_axi_awvalid && dut->m_axi_awready) {
            AxiAwEvent ev{cycle, dut->m_axi_awaddr, dut->m_axi_awlen, dut->m_axi_awsize, dut->m_axi_awburst};
            chk.on_axi_aw(ev, dut->mshr_busy != 0);
            if (!has_axi) axi_oss << "AW " << dv::fmt_hex32(ev.addr) << " L=" << int(ev.len);
            has_axi = true;
        }
        if (dut->m_axi_wvalid && dut->m_axi_wready) {
            AxiWEvent ev{cycle, dut->m_axi_wdata, dut->m_axi_wstrb, dut->m_axi_wlast};
            chk.on_axi_w(ev);
            if (!has_axi) axi_oss << "W s=" << dv::fmt_hex8(ev.strb) << (ev.last ? " LAST" : " B0");
            has_axi = true;
        }
        if (dut->m_axi_bvalid && dut->m_axi_bready) {
            chk.on_axi_b(AxiBEvent{cycle, dut->m_axi_bresp});
            if (!has_axi) axi_oss << "B r=" << int(dut->m_axi_bresp);
            has_axi = true;
        }

        // 3. Suppressed Requests (TLB miss / Page Fault)
        if (dut->cpu_req_valid && (!dut->cpu_tlb_hit || dut->cpu_page_fault)) {
            if (!dut->cpu_tlb_hit)   chk.cov.hit("neg/tlb_miss_suppressed");
            if (dut->cpu_page_fault) chk.cov.hit("neg/page_fault_suppressed");
        }

        // 4. CPU Request Acceptance (InMonitor)
        bool vb_busy_pin  = chk.axi_wr_active || (dut->m_axi_awvalid != 0);
        bool cpu_req_ok   = (dut->cpu_req_valid && dut->cpu_tlb_hit && !dut->cpu_page_fault);
        bool cpu_accepted = (cpu_req_ok && dut->cpu_req_ready);
        CpuReqPinTx in_tx{};
        if (cpu_accepted) {
            in_tx.seq_id       = next_mon_seq_id++;
            in_tx.accept_cycle = cycle;
            in_tx.req_addr     = dut->cpu_req_addr;
            in_tx.pa_ppn       = dut->cpu_pa_ppn & 0xFFFFFU;
            in_tx.phys_addr    = make_pa(in_tx.pa_ppn, in_tx.req_addr);
            in_tx.line_addr    = line_align(in_tx.phys_addr);
            in_tx.dw_addr      = dw_align(in_tx.phys_addr);
            in_tx.uncacheable  = dut->cpu_uncacheable & 1U;
            in_tx.write_en     = dut->cpu_write_en & 1U;
            in_tx.write_strb   = dut->cpu_write_strb;
            in_tx.write_data   = dut->cpu_write_data;
            in_tx.req_tag      = dut->cpu_req_tag & 0x7U;
            chk.on_cpu_accept(in_tx, dut->mshr_busy != 0, vb_busy_pin);
        }

        // 5. Snoop Invalidation Acceptance
        bool snoop_accepted = (dut->snoop_inval_valid && dut->snoop_inval_ready);
        if (snoop_accepted) {
            chk.on_snoop_accept(cycle, dut->mshr_busy != 0, cpu_req_ok, dut->cpu_req_ready != 0);
        }

        // 6. CPU Response Completion (OutMonitor)
        bool        cpu_resp     = (dut->cpu_resp_valid != 0);
        uint64_t    resp_seq_id  = 0;
        uint32_t    resp_line    = 0;
        std::string resp_verdict;
        if (cpu_resp) {
            CpuRespPinTx out_tx{cycle, dut->cpu_resp_data,
                                static_cast<uint8_t>(dut->cpu_resp_is_store & 1U),
                                static_cast<uint8_t>(dut->cpu_resp_tag & 0x7U),
                                static_cast<uint8_t>(dut->cpu_resp_bus_fault & 1U)};
            resp_verdict = chk.on_cpu_resp(out_tx, dut->mshr_busy != 0, resp_seq_id, resp_line);
        }

        // 7. Cycle-level Status & Passive Coverage
        chk.on_cycle_status(cycle, dut->perf_miss_pulse != 0, dut->mshr_busy != 0,
                            dut->cpu_req_ready != 0, vb_busy_pin, cpu_resp, resp_line);

        // 8. Concise Cycle-Collapsed .trace Logging
        if (log.is_open()) {
            std::string axi_s = has_axi ? axi_oss.str() : "-";
            if (cpu_accepted || cpu_resp || snoop_accepted || has_axi || dut->perf_miss_pulse) {
                uint64_t    dseq = cpu_resp ? resp_seq_id : (cpu_accepted ? in_tx.seq_id : 0);
                const char* op   = "-";
                std::string pa   = "-";
                std::ostringstream ev;
                if (cpu_accepted) {
                    op = in_tx.uncacheable ? (in_tx.write_en ? "UCST" : "UCLD") : (in_tx.write_en ? "ST" : "LD");
                    pa = dv::fmt_hex32(in_tx.phys_addr);
                    ev << "LAUNCH T" << int(in_tx.req_tag);
                    if (in_tx.write_en) ev << " s=" << dv::fmt_hex8(in_tx.write_strb);
                }
                if (cpu_resp) {
                    if (cpu_accepted) ev << " | ";
                    op = dut->cpu_resp_is_store ? "ST" : "LD";
                    ev << "T" << int(dut->cpu_resp_tag & 0x7U) << " " << resp_verdict;
                }
                if (snoop_accepted) {
                    if (ev.tellp() > 0) ev << " | ";
                    op = "SNP";
                    pa = dv::fmt_hex32(dut->snoop_inval_addr);
                    ev << "SNOOP_INVAL";
                }
                if (dut->perf_miss_pulse) { if (ev.tellp() > 0) ev << " | "; ev << "MISS_PULSE"; }
                if (ev.tellp() == 0) ev << "AXI_BEAT";
                log.log_row(cycle, false, "", trace_cols(dseq, false, op, pa, axi_s), ev.str());
            } else {
                const char* k = dut->mshr_busy ? "MSHR_WAIT" : "IDLE";
                log.log_row(cycle, true, k, trace_cols(0, false, "-", "-", axi_s),
                            dut->mshr_busy ? "WAIT (mshr_busy=1)" : "IDLE");
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 1. GENERATOR: 12 Directed/Corner Phases + Seeded Constrained-Random Stress
// ----------------------------------------------------------------------------
struct StimOp {
    enum class Kind : uint8_t {
        CPU_REQ, SUPPRESSED_REQ, SNOOP_REQ, SNOOP_WHILE_BUSY, SNOOP_VS_CPU_PRIO,
        WAIT_QUIESCENT, WAIT_CYCLES, WAIT_FOR_AR_COUNT, CONFIG_AXI,
        INJECT_RD_FAULT, INJECT_WR_FAULT, MID_RESET, CHECK_COMB_READY, PHASE_MARK
    } kind = Kind::CPU_REQ;

    dv::NegPolicy  neg_policy = dv::NegPolicy::NORMAL;
    uint32_t       va = 0, ppn = 0, snoop_addr = 0;
    uint8_t        tlb_hit = 1, page_fault = 0, uncacheable = 0, write_en = 0, write_strb = 0xFF;
    uint64_t       write_data = 0;
    int            cycles = 1, rd_lat = 0, wait_ar_delta = 0, fault_beat = -1;
    RdSchedMode    rd_sched = RdSchedMode::IN_ORDER;
    AxiMode        wr_mode  = dv::axi4::AXI_FAST;
    bool           hold_r = false, fault_oneshot = true, reset_snapshot = false;
    uint8_t        fault_resp = 2;
    uint32_t       fault_addr = 0, fault_mask = 0;
    PhaseCheckSpec chk_spec{};
};

class L1D_Cache_64_Generator {
public:
    std::queue<StimOp> ops;

    void push_cpu(uint32_t pa, bool is_store, uint8_t strb = 0xFF, uint64_t wdata = 0,
                  bool uc = false, uint32_t va_hi_override = 0xFFFFFFFFU) {
        StimOp op;
        op.kind        = StimOp::Kind::CPU_REQ;
        op.ppn         = (pa >> 12) & 0xFFFFFU;
        uint32_t va_hi = (va_hi_override == 0xFFFFFFFFU) ? op.ppn : (va_hi_override & 0xFFFFFU);
        op.va          = (va_hi << 12) | (pa & 0xFFFU);
        op.uncacheable = uc ? 1 : 0;
        op.write_en    = is_store ? 1 : 0;
        op.write_strb  = strb;
        op.write_data  = wdata;
        ops.push(op);
    }

    void push_suppressed(uint32_t pa, bool is_st, bool uc, uint8_t tlb, uint8_t pf, int cyc = 2) {
        StimOp op;
        op.kind = StimOp::Kind::SUPPRESSED_REQ; op.neg_policy = dv::NegPolicy::DOC_ERROR;
        op.ppn = (pa >> 12) & 0xFFFFFU; op.va = pa;
        op.tlb_hit = tlb; op.page_fault = pf; op.uncacheable = uc ? 1 : 0;
        op.write_en = is_st ? 1 : 0; op.write_data = 0xDEADDEADDEADDEADULL; op.cycles = cyc;
        ops.push(op);
    }

    void push_wait_quiescent()  { StimOp o; o.kind = StimOp::Kind::WAIT_QUIESCENT; ops.push(o); }
    void push_wait_cycles(int n){ StimOp o; o.kind = StimOp::Kind::WAIT_CYCLES; o.cycles = n; ops.push(o); }
    void push_wait_ar(int d)    { StimOp o; o.kind = StimOp::Kind::WAIT_FOR_AR_COUNT; o.wait_ar_delta = d; ops.push(o); }
    void push_snoop(uint32_t a) { StimOp o; o.kind = StimOp::Kind::SNOOP_REQ; o.snoop_addr = a; ops.push(o); }
    void push_snoop_busy(uint32_t a) { StimOp o; o.kind = StimOp::Kind::SNOOP_WHILE_BUSY; o.snoop_addr = a; ops.push(o); }
    void push_mid_reset(int c)  { StimOp o; o.kind = StimOp::Kind::MID_RESET; o.cycles = c; ops.push(o); }
    void push_comb_ready()      { StimOp o; o.kind = StimOp::Kind::CHECK_COMB_READY; ops.push(o); }

    void push_snoop_prio(uint32_t snp_a, uint32_t cpu_pa) {
        StimOp o; o.kind = StimOp::Kind::SNOOP_VS_CPU_PRIO;
        o.snoop_addr = snp_a; o.va = cpu_pa; o.ppn = (cpu_pa >> 12) & 0xFFFFFU;
        ops.push(o);
    }

    void push_cfg(RdSchedMode rm, AxiMode wm, int rlat = 0, bool hold_r = false) {
        StimOp o; o.kind = StimOp::Kind::CONFIG_AXI;
        o.rd_sched = rm; o.wr_mode = wm; o.rd_lat = rlat; o.hold_r = hold_r;
        ops.push(o);
    }

    void push_rd_fault(uint8_t resp, int beat, uint32_t addr, uint32_t mask = ~0xFU, bool one_shot = true) {
        StimOp o; o.kind = StimOp::Kind::INJECT_RD_FAULT;
        o.fault_resp = resp; o.fault_beat = beat; o.fault_addr = addr;
        o.fault_mask = mask; o.fault_oneshot = one_shot;
        ops.push(o);
    }

    void push_wr_fault(uint8_t resp, uint32_t addr, uint32_t mask = ~0x7U, bool one_shot = true) {
        StimOp o; o.kind = StimOp::Kind::INJECT_WR_FAULT;
        o.fault_resp = resp; o.fault_addr = addr; o.fault_mask = mask; o.fault_oneshot = one_shot;
        ops.push(o);
    }

    void push_snapshot(const std::string& label) {
        StimOp o; o.kind = StimOp::Kind::PHASE_MARK; o.chk_spec.label = label; o.reset_snapshot = true;
        ops.push(o);
    }

    void push_check(const std::string& label, int miss_d = -1, int ar_d = -1,
                    int wb_d = -1, int hit_d = -1, int min_vb_byp = -1, int pf_ar_d = -1,
                    uint32_t req_ar = 0xFFFFFFFFU, uint32_t forb_ar = 0xFFFFFFFFU,
                    const std::string& cov_bin = "") {
        StimOp o; o.kind = StimOp::Kind::PHASE_MARK;
        o.chk_spec = PhaseCheckSpec{label, miss_d, ar_d, pf_ar_d, wb_d, hit_d,
                                    min_vb_byp, req_ar, forb_ar, cov_bin};
        ops.push(o);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(250, 420, len_override);

        // ====================================================================
        // PHASE 1: Cold Miss, 3-Cycle Hit Pipeline, Word 0/1 & Byte Strobes
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        push_snapshot("Phase 1 Start");
        push_comb_ready();
        uint32_t p1_base = kDramBase + 0x10U;
        push_cpu(p1_base + 0, false);
        push_wait_quiescent();
        push_check("Phase 1 cold load (no stride pf)", 1, 1, 0, 0, -1, 0, 0xFFFFFFFFU, p1_base + 0x10U);

        push_snapshot("Phase 1 hits + strobes");
        push_cpu(p1_base + 8, false);
        push_cpu(p1_base + 3, false);
        for (size_t i = 0; i < 16; ++i) {
            static constexpr uint8_t kStrobes[16] = {
                0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80,
                0x03, 0x0C, 0x30, 0xC0, 0x0F, 0xF0, 0xA5, 0x00
            };
            uint32_t off = (i & 1U) ? 8U : 0U;
            push_cpu(p1_base + off, true, kStrobes[i], rng.u64());
            push_cpu(p1_base + off, false);
        }
        push_cpu(p1_base + 0, true, 0xFF, 0xCAFEBABE11223344ULL);
        push_cpu(p1_base + 0, false);
        push_cpu(p1_base + 8, false);
        push_wait_quiescent();
        push_check("Phase 1 all hits", 0, 0, 0, 37);

        push_snapshot("Phase 1 write-alloc store miss");
        uint32_t p1_wa = kDramBase + 0x40U;
        push_cpu(p1_wa + 0, true, 0x5A, 0xDEADBEEF12345678ULL);
        push_wait_quiescent();
        push_cpu(p1_wa + 0, false);
        push_cpu(p1_wa + 8, false);
        push_wait_quiescent();
        push_check("Phase 1 write-alloc", 1, 1, 0, 2, -1, 0, 0xFFFFFFFFU, p1_wa + 0x20U);

        // ====================================================================
        // PHASE 2: Zero-Synonym VIPT Addressing & Boundary Sets (0, 63)
        // ====================================================================
        push_snapshot("Phase 2 VIPT");
        uint32_t p2_pa = kDramBase;
        push_cpu(p2_pa, true, 0xFF, 0x1111222233334444ULL, false, 0x12345U);
        push_wait_quiescent();
        push_cpu(p2_pa, false, 0xFF, 0, false, 0xABCDEU);
        push_wait_quiescent();
        push_check("Phase 2 VIPT alias hit", 1, 1, 0, 1);

        push_snapshot("Phase 2 diff PPN");
        uint32_t p2_diff_ppn = kDramBase + 0x1000U;
        uint32_t p2_lo_tag   = kDramBase + 0x0400U;
        uint32_t p2_set63    = kDramBase + 0x0FF0U;
        push_cpu(p2_diff_ppn, true, 0xFF, 0x9999888877776666ULL, false, 0xABCDEU);
        push_wait_quiescent();
        push_cpu(p2_lo_tag, true, 0xFF, 0x5555AAAA5555AAAAULL);
        push_wait_quiescent();
        push_cpu(p2_set63 + 8, true, 0xFF, 0xFEDCBA9876543210ULL);
        push_wait_quiescent();
        push_cpu(p2_pa, false, 0xFF, 0, false, 0x55555U);
        push_cpu(p2_diff_ppn, false, 0xFF, 0, false, 0xABCDEU);
        push_cpu(p2_lo_tag, false);
        push_cpu(p2_set63 + 8, false);
        push_wait_quiescent();
        push_check("Phase 2 diff PPN & set 63", 3, 3, 0, 4, -1, 0);

        // ====================================================================
        // PHASE 3: 4-Way Associativity, PLRU Eviction & Dirty Victim Buffer
        // ====================================================================
        push_snapshot("Phase 3 4-way fill");
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, 10U) + 0, true, 0xFF, 0xA000000000000000ULL | (w << 8) | 0x11ULL);
            push_cpu(set_line(w, 10U) + 8, true, 0xFF, 0xB000000000000000ULL | (w << 8) | 0x22ULL);
        }
        push_wait_quiescent();
        push_check("Phase 3 4-way fill (0 WB)", -1, -1, 0, -1);

        push_snapshot("Phase 3 4-way readback hits");
        for (uint32_t w = 0; w < 4; ++w) { push_cpu(set_line(w, 10U) + 0, false); push_cpu(set_line(w, 10U) + 8, false); }
        push_wait_quiescent();
        push_check("Phase 3 4-way resident hits", 0, 0, 0, 8);

        push_snapshot("Phase 3 dirty evict");
        push_cpu(set_line(4, 10U) + 0, false);
        push_wait_quiescent();
        push_check("Phase 3 dirty evict", 1, 1, 1, 0, -1, 0);
        for (uint32_t w = 0; w < 4; ++w) { push_cpu(set_line(w, 10U) + 0, false); push_cpu(set_line(w, 10U) + 8, false); }
        push_wait_quiescent();

        push_snapshot("Phase 3 clean evict");
        for (uint32_t w = 0; w < 5; ++w) push_cpu(set_line(w, 13U) + 0, false);
        push_wait_quiescent();
        push_check("Phase 3 clean evict (0 WB)", 5, -1, 0, 0);

        // ====================================================================
        // PHASE 4: 4 Concurrent MSHRs, Hit-Under-4-Misses, OOO, Beat-Interleaved & Direct Drain
        // ====================================================================
        uint32_t hot0 = set_line(0, 16), hot1 = set_line(0, 18);
        push_cpu(hot0 + 0, true, 0xFF, 0x0011223344556677ULL);
        push_cpu(hot1 + 8, true, 0xFF, 0x8899AABBCCDDEEFFULL);
        push_wait_quiescent();

        // 4A: REVERSE_OOO + Hit-under-4-Misses
        push_snapshot("Phase 4A OOO + Hit-under-4-Misses");
        push_cfg(RdSchedMode::REVERSE_OOO, dv::axi4::AXI_FAST, 0, true);
        push_cpu(set_line(0, 20) + 0, false);
        push_cpu(set_line(0, 22) + 8, false);
        push_cpu(set_line(0, 24) + 0, true, 0x0F, 0x000000001234ABCDULL);
        push_cpu(set_line(0, 26) + 8, false);
        push_wait_ar(4);
        push_cpu(hot0 + 0, false);
        push_cpu(hot1 + 8, false);
        push_cpu(hot0 + 8, true, 0xFF, 0x4242424242424242ULL);
        push_cpu(hot0 + 8, false);
        push_cfg(RdSchedMode::REVERSE_OOO, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();
        push_check("Phase 4A OOO + Hit-under-4-Misses", 4, 4, 0, 4, -1, 0);

        // 4B: BEAT_INTERLEAVED RID
        push_snapshot("Phase 4B Beat-Interleaved RID");
        push_cfg(RdSchedMode::BEAT_INTERLEAVED, dv::axi4::AXI_FAST, 0, true);
        for (auto [s, off] : std::array<std::pair<uint32_t, uint32_t>, 4>{{{28, 0}, {30, 8}, {32, 0}, {34, 8}}}) {
            push_cpu(set_line(0, s) + off, false);
        }
        push_wait_ar(4);
        push_cfg(RdSchedMode::BEAT_INTERLEAVED, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();
        for (uint32_t s : {28U, 30U, 32U, 34U}) { push_cpu(set_line(0, s) + 0, false); push_cpu(set_line(0, s) + 8, false); }
        push_wait_quiescent();
        push_check("Phase 4B Beat-Interleaved", 4, 4, 0, 8, -1, 0);

        // 4C: MISS_ALLOC -> INST_DRAIN Direct Chaining
        push_snapshot("Phase 4C MISS_ALLOC->INST_DRAIN Chaining");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, true);
        push_cpu(set_line(0, 21) + 0, false);
        push_wait_ar(1);
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_cpu(set_line(0, 23) + 0, false);
        push_wait_quiescent();
        push_check("Phase 4C MISS_ALLOC->INST_DRAIN", 2, 2, 0, 0, -1, 0);

        // ====================================================================
        // PHASE 5: Secondary-Miss Merging, Store-to-Load Forwarding & Parking
        // ====================================================================
        push_snapshot("Phase 5A Merge + Sub-Queue Park");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 12, false);
        uint32_t p5_line = set_line(0, 36);
        push_cpu(p5_line + 0, false);
        push_cpu(p5_line + 0, true, 0x0F, 0x00000000AABBCCDDULL);
        push_cpu(p5_line + 0, false);
        push_cpu(p5_line + 8, true, 0xF0, 0x1122334400000000ULL);
        push_cpu(p5_line + 8, false);  // 5th parked -> retries
        push_wait_quiescent();
        push_check("Phase 5A Merge + Park", 5, 1, 0, 0, -1, 0);

        push_snapshot("Phase 5B All-4-MSHR Full Park");
        push_cfg(RdSchedMode::REVERSE_OOO, dv::axi4::AXI_FAST, 10, false);
        for (uint32_t s : {38U, 40U, 42U, 44U, 46U}) push_cpu(set_line(0, s) + 0, false);
        push_wait_quiescent();
        push_check("Phase 5B 4-MSHR Full Park", 5, 5, 0, 0, -1, 0);

        // ====================================================================
        // PHASE 6: Victim Buffer Coherency Guard & Non-Conflicting AR Bypass
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        uint32_t p6_vb = set_line(1, 36), p6_other = set_line(1, 39);
        push_cpu(p6_vb + 0, true, 0xFF, 0xFEEDFACE01020304ULL);
        push_cpu(p6_vb + 8, true, 0xFF, 0x05060708C0FFEE99ULL);
        push_wait_quiescent();

        push_snapshot("Phase 6 VB Coherency + Bypass");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR);
        push_snoop(p6_vb);
        push_cpu(p6_vb + 0, false);
        push_cpu(p6_other + 0, false);
        push_wait_quiescent();
        push_cpu(p6_vb + 8, false);
        push_wait_quiescent();
        push_check("Phase 6 VB Coherency + Bypass", 2, 2, 1, 1, 1, 0);

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, 48U) + 0, true, 0xFF, 0x6B00000000000000ULL | w);
            push_cpu(set_line(w, 48U) + 8, true, 0xFF, 0x6C00000000000000ULL | w);
        }
        push_wait_quiescent();
        push_snapshot("Phase 6B Back-to-Back Dirty VB Stall");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR);
        push_cpu(set_line(4, 48U) + 0, false);
        push_cpu(set_line(5, 48U) + 0, false);
        push_wait_quiescent();
        push_check("Phase 6B Back-to-Back Dirty VB Stall", 2, -1, 2, 0);

        // ====================================================================
        // PHASE 7: Uncacheable MMIO Bypass, Serialization Behind MSHR+VB & Faults
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        push_snapshot("Phase 7 Quiescent MMIO");
        uint32_t mmio0 = kMmioBase, mmio1 = kMmioBase + 8U;
        push_cpu(mmio0, false, 0xFF, 0, true);
        push_cpu(mmio0, true, 0x0F, 0x0000000013572468ULL, true);
        push_cpu(mmio0, false, 0xFF, 0, true);
        push_cpu(mmio1, true, 0x00, 0xFFFFFFFFFFFFFFFFULL, true);
        push_cpu(mmio1, false, 0xFF, 0, true);
        push_wait_quiescent();
        push_check("Phase 7 Quiescent MMIO", 0, 0, 0, 0);

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR, 8);
        uint32_t p7_dirty = set_line(1, 50);
        push_cpu(p7_dirty, true, 0xFF, 0xABCD1234EF567890ULL);
        push_wait_quiescent();
        push_snoop(p7_dirty);
        push_cpu(set_line(1, 52) + 0, false);
        push_cpu(set_line(1, 54) + 0, false);
        push_cpu(mmio0, false, 0xFF, 0, true);
        push_cpu(set_line(1, 56) + 0, false);
        push_cpu(mmio1, true, 0xFF, 0x7777666655554444ULL, true);
        push_wait_quiescent();

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        for (uint8_t rcode : {uint8_t(2), uint8_t(3), uint8_t(1)}) {
            push_rd_fault(rcode, 0, mmio0, ~0x7U);
            push_cpu(mmio0, false, 0xFF, 0, true);
            push_wait_quiescent();
            push_wr_fault(rcode, mmio1, ~0x7U);
            push_cpu(mmio1, true, 0xFF, 0xBAD0BAD0BAD0BAD0ULL, true);
            push_wait_quiescent();
        }
        push_cpu(mmio1, false, 0xFF, 0, true);
        push_wait_quiescent();

        // ====================================================================
        // PHASE 8: AXI4 Refill Bus Faults & Deferred-Eviction Non-Corruption
        // ====================================================================
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(set_line(w, 58U) + 0, true, 0xFF, 0x8800000000000000ULL | w);
            push_cpu(set_line(w, 58U) + 8, true, 0xFF, 0x9900000000000000ULL | w);
        }
        push_wait_quiescent();
        push_snapshot("Phase 8A Refill Faults Non-Corruption");
        uint32_t p8_v = set_line(4, 58U);
        for (auto [rc, bt] : std::array<std::pair<uint8_t, int>, 3>{{{2, 0}, {3, 1}, {1, 0}}}) {
            push_rd_fault(rc, bt, p8_v);
            push_cpu(p8_v + 0, false);
            push_wait_quiescent();
        }
        for (uint32_t w = 0; w < 4; ++w) { push_cpu(set_line(w, 58U) + 0, false); push_cpu(set_line(w, 58U) + 8, false); }
        push_wait_quiescent();
        push_check("Phase 8A Refill Faults (0 WB, 8 hits)", 3, 3, 0, 8, -1, 0);

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 10);
        uint32_t p8_m = set_line(1, 60);
        push_rd_fault(2, 1, p8_m);
        push_cpu(p8_m + 0, false);
        push_cpu(p8_m + 0, true, 0xFF, 0xBADBADBADBADBAD0ULL);
        push_cpu(p8_m + 8, false);
        push_cpu(p8_m + 8, true, 0xFF, 0xBADBADBADBADBAD1ULL);
        push_cpu(p8_m + 0, false);  // 5th parked -> retries cleanly
        push_wait_quiescent();

        // ====================================================================
        // PHASE 9: Phase 6A Snoop Invalidation Hook
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        uint32_t p9_clean = set_line(2, 0), p9_dirty = set_line(2, 2), p9_miss = set_line(2, 4);
        push_cpu(p9_clean + 0, false); push_wait_quiescent();
        push_cpu(p9_dirty + 0, true, 0xFF, 0x5A5A5A5A12345678ULL); push_wait_quiescent();

        push_snapshot("Phase 9A Snoop Miss");
        push_snoop(p9_miss); push_wait_quiescent();
        push_cpu(p9_clean + 0, false); push_cpu(p9_dirty + 0, false); push_wait_quiescent();
        push_check("Phase 9A Snoop Miss", 0, 0, 0, 2);

        push_snapshot("Phase 9B Snoop Clean Hit");
        push_snoop(p9_clean); push_wait_quiescent();
        push_cpu(p9_clean + 0, false); push_wait_quiescent();
        push_check("Phase 9B Snoop Clean Hit", 1, 1, 0, 0);

        push_snapshot("Phase 9C Snoop Dirty Hit");
        push_snoop(p9_dirty); push_wait_quiescent();
        push_cpu(p9_dirty + 0, false); push_wait_quiescent();
        push_check("Phase 9C Snoop Dirty Hit", 1, 1, 1, 0);

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 10);
        push_cpu(set_line(2, 6) + 0, false);
        push_snoop_busy(p9_clean);
        push_wait_quiescent();

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        uint32_t p9_d1 = set_line(2, 8), p9_d2 = set_line(2, 10);
        push_cpu(p9_d1 + 0, true, 0xFF, 0xD1D1D1D1D1D1D1D1ULL);
        push_cpu(p9_d2 + 0, true, 0xFF, 0xD2D2D2D2D2D2D2D2ULL);
        push_wait_quiescent();
        push_snapshot("Phase 9E Back-to-Back Dirty Snoops + Priority");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR);
        push_snoop_prio(p9_d1, p9_clean);
        push_snoop(p9_d2);
        push_wait_quiescent();
        push_check("Phase 9E 2 Dirty Snoops", 0, 0, 2, 0);

        // ====================================================================
        // PHASE 10: Negative / DOC_ERROR TLB & Page Fault Suppression + Mid-Reset
        // ====================================================================
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        push_snapshot("Phase 10 Suppressed TLB/PF");
        push_suppressed(set_line(2, 20), false, false, 0, 0);
        push_suppressed(set_line(2, 20), true,  false, 0, 0);
        push_suppressed(mmio0,           true,  true,  0, 0);
        push_suppressed(set_line(2, 22), false, false, 1, 1);
        push_suppressed(set_line(2, 22), true,  false, 1, 1);
        push_suppressed(mmio1,           false, true,  1, 1);
        push_suppressed(set_line(2, 24), true,  false, 0, 1);
        push_wait_quiescent();
        push_check("Phase 10 Zero side effects on TLB/PF", 0, 0, 0, 0);

        push_snapshot("Phase 10 Mid-Reset");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 15, true);
        push_cpu(set_line(2, 30) + 0, false);
        push_cpu(set_line(2, 32) + 0, false);
        push_wait_ar(2);
        push_mid_reset(4);

        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        push_snapshot("Phase 10 Post-Reset");
        push_cpu(p1_base + 0, false);
        push_wait_quiescent();
        push_check("Phase 10 Post-Reset Miss", 1, 1, 0, 0, -1, 0);

        // ====================================================================
        // PHASE 11: 4 KB Page-Clamped Stride-Gated +2 Hardware Prefetcher Suite
        // ====================================================================
        constexpr uint32_t kPf0  = kDramBase + 0x00100000U, kPf1  = kDramBase + 0x00104000U;
        constexpr uint32_t kPf2  = kDramBase + 0x00106000U, kPf3  = kDramBase + 0x00108000U;
        constexpr uint32_t kPf3b = kDramBase + 0x0010A000U, kPf3c = kDramBase + 0x0010C000U;
        constexpr uint32_t kPf3d = kDramBase + 0x0010E000U, kPf4  = kDramBase + 0x00110000U;
        constexpr uint32_t kPf5  = kDramBase + 0x00112000U, kPf6  = kDramBase + 0x00114000U;
        constexpr uint32_t kPf7  = kDramBase + 0x00116000U, kPf8  = kDramBase + 0x00118000U;
        constexpr uint32_t kPf9  = kDramBase + 0x00120000U;
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);

        // 11A.1: Non-sequential suppression (isolated, +2, -1, cross-4KB-page)
        push_snapshot("Phase 11A.1 Non-Seq Suppressed");
        for (uint32_t off : {0x000U, 0x020U, 0x010U, 0x0FF0U, 0x1000U}) { push_cpu(kPf0 + off, false); push_wait_quiescent(); }
        push_check("Phase 11A.1 Non-Seq Stride Suppressed", 5, 5, 0, 0, -1, 0,
                   0xFFFFFFFFU, kPf0 + 0x1020U, "pf/stride_non_seq_suppressed");

        // 11A.2: Confirmed +1 demand miss stride -> +2 prefetch (0x000, 0x010 -> 0x030, forbid 0x020)
        push_snapshot("Phase 11A.2a First Cold Miss");
        push_cpu(kPf1 + 0x000U, false); push_wait_quiescent();
        push_check("Phase 11A.2a First Cold Miss", 1, 1, 0, 0, -1, 0, 0xFFFFFFFFU, kPf1 + 0x020U);
        push_snapshot("Phase 11A.2b +1 Stride -> +2 Prefetch");
        push_cpu(kPf1 + 0x010U, false); push_wait_quiescent();
        push_check("Phase 11A.2b +1 Stride -> +2 Prefetch", 1, 2, 0, 0, -1, 1,
                   kPf1 + 0x030U, kPf1 + 0x020U, "pf/stride_plus1_triggers_plus2");

        // 11A.3-11A.4: Tagged load/store hit +2 chain & no re-trigger on 2nd hit
        push_snapshot("Phase 11A.3a Tagged Load Hit +2");
        push_cpu(kPf1 + 0x030U, false); push_wait_quiescent();
        push_check("Phase 11A.3a Tagged Load Hit +2", 0, 1, 0, 1, -1, 1,
                   kPf1 + 0x050U, kPf1 + 0x040U, "pf/tagged_plus2_chain");
        push_snapshot("Phase 11A.3b Tagged Store Hit +2");
        push_cpu(kPf1 + 0x050U, true, 0x55, 0x1122334455667788ULL); push_wait_quiescent();
        push_check("Phase 11A.3b Tagged Store Hit +2", 0, 1, 0, 1, -1, 1,
                   kPf1 + 0x070U, kPf1 + 0x060U, "pf/tagged_plus2_chain");
        push_snoop(kPf1 + 0x050U); push_snoop(kPf1 + 0x070U); push_wait_quiescent();
        push_snapshot("Phase 11A.4 Second Hit No Re-Trigger");
        push_cpu(kPf1 + 0x030U, false); push_wait_quiescent();
        push_check("Phase 11A.4 Second Hit No Re-Trigger", 0, 0, 0, 1, -1, 0, 0xFFFFFFFFU, kPf1 + 0x050U);
        push_cpu(kPf1 + 0x050U, false); push_wait_quiescent();

        // 11B.1-11B.6: Cross-1KB same-page +2 & 4 KB boundary clamps (0xFE->0xFF, 0xFF->none)
        push_cpu(kPf2 + 0x03D0U, false); push_wait_quiescent();
        push_snapshot("Phase 11B.1 Cross-1KB +2");
        push_cpu(kPf2 + 0x03E0U, false); push_wait_quiescent();
        push_check("Phase 11B.1 Cross-1KB +2", 1, 2, 0, 0, -1, 1, kPf2 + 0x0400U, 0xFFFFFFFFU, "pf/cross_1kb_same_page");
        push_snapshot("Phase 11B.1b Cross-1KB Hit");
        push_cpu(kPf2 + 0x0400U, false); push_wait_quiescent();
        push_check("Phase 11B.1b Cross-1KB Hit", 0, 1, 0, 1, -1, 1, kPf2 + 0x0420U);

        push_cpu(kPf3 + 0x0FD0U, false); push_wait_quiescent();
        push_snapshot("Phase 11B.2 0xFE->0xFF Clamp Miss");
        push_cpu(kPf3 + 0x0FE0U, false); push_wait_quiescent();
        push_check("Phase 11B.2 0xFE->0xFF Clamp Miss", 1, 2, 0, 0, -1, 1,
                   kPf3 + 0x0FF0U, kPf3 + 0x1000U, "pf/page_fe_clamped_to_ff");
        push_snapshot("Phase 11B.3 4KB Clamp Hit 0x0FF0");
        push_cpu(kPf3 + 0x0FF0U, false); push_wait_quiescent();
        push_check("Phase 11B.3 4KB Clamp Hit 0x0FF0", 0, 0, 0, 1, -1, 0,
                   0xFFFFFFFFU, kPf3 + 0x1000U, "pf/page_4kb_clamped");

        push_cpu(kPf3b + 0x0FE0U, false); push_wait_quiescent();
        push_snapshot("Phase 11B.4 4KB Clamp Stride Miss 0x0FF0");
        push_cpu(kPf3b + 0x0FF0U, false); push_wait_quiescent();
        push_check("Phase 11B.4 4KB Clamp Stride Miss", 1, 1, 0, 0, -1, 0,
                   0xFFFFFFFFU, kPf3b + 0x1000U, "pf/page_4kb_clamped");

        push_cpu(kPf3c + 0x0FB0U, false); push_wait_quiescent();
        push_cpu(kPf3c + 0x0FC0U, false); push_wait_quiescent();
        push_snapshot("Phase 11B.5 0xFE->0xFF Clamp Hit");
        push_cpu(kPf3c + 0x0FE0U, false); push_wait_quiescent();
        push_check("Phase 11B.5 0xFE->0xFF Clamp Hit", 0, 1, 0, 1, -1, 1,
                   kPf3c + 0x0FF0U, kPf3c + 0x1000U, "pf/page_fe_clamped_to_ff");

        push_cpu(kPf3d + 0x0FD0U, false); push_wait_quiescent();
        push_snapshot("Phase 11B.6 4KB Clamp Merge");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, true);
        push_cpu(kPf3d + 0x0FE0U, false);
        push_wait_ar(2);
        push_cpu(kPf3d + 0x0FF0U, false);
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();
        push_check("Phase 11B.6 4KB Clamp Merge", 2, 2, 0, 0, -1, 1,
                   kPf3d + 0x0FF0U, kPf3d + 0x1000U, "pf/page_4kb_clamped");

        // 11C: Demand merge & promotion into in-flight prefetch MSHR + last_miss update
        push_cpu(kPf4 + 0x000U, false); push_wait_quiescent();
        push_snapshot("Phase 11C Prefetch Merge & Promotion");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, true);
        push_cpu(kPf4 + 0x010U, false);
        push_wait_ar(2);
        push_cpu(kPf4 + 0x030U, false);
        push_cpu(kPf4 + 0x030U, true, 0x0F, 0x00000000C0DEFACEULL);
        push_wait_ar(3);
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();
        push_check("Phase 11C Prefetch Merge & Promotion", 3, 3, 0, 0, -1, 2,
                   kPf4 + 0x050U, kPf4 + 0x040U, "pf/demand_merge_promote");
        push_snoop(kPf4 + 0x050U); push_wait_quiescent();
        push_snapshot("Phase 11C.2 Promoted Line Prefetched=0");
        push_cpu(kPf4 + 0x030U, false); push_wait_quiescent();
        push_check("Phase 11C.2 Promoted Line Prefetched=0", 0, 0, 0, 1, -1, 0, 0xFFFFFFFFU, kPf4 + 0x050U);
        push_snapshot("Phase 11C.3 Promotion Updated last_miss");
        push_cpu(kPf4 + 0x040U, false); push_wait_quiescent();
        push_check("Phase 11C.3 Promotion Updated last_miss", 1, 2, 0, 0, -1, 1, kPf4 + 0x060U);

        // 11D: Redundant prefetch drops (cached, MSHR match, VB conflict)
        push_cpu(kPf5 + 0x030U, false); push_wait_quiescent();
        push_cpu(kPf5 + 0x000U, false); push_wait_quiescent();
        push_snapshot("Phase 11D.1 Drop Already Cached");
        push_cpu(kPf5 + 0x010U, false); push_wait_quiescent();
        push_check("Phase 11D.1 Drop Already Cached", 1, 1, 0, 0, -1, 0,
                   0xFFFFFFFFU, kPf5 + 0x030U, "pf/drop_already_cached");

        push_cpu(kPf5 + 0x0E0U, false); push_wait_quiescent();
        push_cpu(kPf5 + 0x0F0U, false); push_wait_quiescent();
        push_snapshot("Phase 11D.2 Drop MSHR Match");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, true);
        push_cpu(kPf5 + 0x130U, false);
        push_wait_ar(1);
        push_cpu(kPf5 + 0x110U, false);
        push_wait_cycles(12);
        push_check("Phase 11D.2 Drop MSHR Match", 1, 1, 0, 1, -1, 0, 0xFFFFFFFFU, 0xFFFFFFFFU, "pf/drop_mshr_match");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();

        push_cpu(kPf5 + 0x230U, true, 0xFF, 0x2302302302302302ULL); push_wait_quiescent();
        push_cpu(kPf5 + 0x200U, false); push_wait_quiescent();
        push_snapshot("Phase 11D.3 Drop VB Conflict");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_SLOW_WR);
        push_snoop(kPf5 + 0x230U);
        push_cpu(kPf5 + 0x210U, false);
        push_wait_quiescent();
        push_check("Phase 11D.3 Drop VB Conflict", 1, 1, 1, 0, -1, 0,
                   0xFFFFFFFFU, kPf5 + 0x230U, "pf/drop_vb_conflict");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        push_snapshot("Phase 11D.3b Confirm Dropped Line Not Cached");
        push_cpu(kPf5 + 0x230U, false); push_wait_quiescent();
        push_check("Phase 11D.3b Confirm Dropped Line Not Cached", 1, 1, 0, 0, -1, 0);

        // 11E: MSHR reservation (mshr_free_cnt >= 2 reserves >=1 MSHR for demand)
        push_snapshot("Phase 11E MSHR Reservation");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, true);
        push_cpu(kPf6 + 0x000U, false);
        push_cpu(kPf6 + 0x040U, false);
        push_cpu(kPf6 + 0x050U, false);
        push_wait_ar(3);
        push_wait_cycles(12);
        push_check("Phase 11E 4th MSHR Reserved", 3, 3, 0, 0, -1, 0,
                   0xFFFFFFFFU, kPf6 + 0x070U, "pf/mshr_reserve_for_demand");
        push_cpu(kPf6 + 0x080U, false);
        push_wait_ar(4);
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();

        // 11F: Prefetch cancellation on MMIO & snoop
        push_cpu(kPf7 + 0x000U, false); push_wait_quiescent();
        push_cpu(kPf7 + 0x010U, false); push_wait_quiescent();
        push_snapshot("Phase 11F.1 Cancel Prefetch on MMIO");
        push_cpu(kPf7 + 0x030U, false);
        push_cpu(mmio0, false, 0xFF, 0, true);
        push_wait_quiescent();
        push_check("Phase 11F.1 Cancel Prefetch on MMIO", 0, 0, 0, 1, -1, 0,
                   0xFFFFFFFFU, kPf7 + 0x050U, "pf/cancel_on_mmio");
        push_snapshot("Phase 11F.1b Verify 0x050 Missed");
        push_cpu(kPf7 + 0x050U, false); push_wait_quiescent();
        push_check("Phase 11F.1b Verify 0x050 Missed", 1, 1, 0, 0, -1, 0);

        push_cpu(kPf7 + 0x060U, false); push_wait_quiescent();
        push_snoop(kPf7 + 0x080U); push_wait_quiescent();
        push_snapshot("Phase 11F.2 Snoop Invalidated Prefetched Line");
        push_cpu(kPf7 + 0x080U, false); push_wait_quiescent();
        push_check("Phase 11F.2 Snoop Invalidated Prefetched Line", 1, 1, 0, 0, -1, 0);

        push_cpu(kPf7 + 0x090U, false); push_wait_quiescent();
        push_snapshot("Phase 11F.3 Cancel Prefetch on Snoop");
        push_cpu(kPf7 + 0x0B0U, false);
        push_wait_cycles(2);
        push_snoop(kPf7 + 0x0F0U);
        push_wait_quiescent();
        push_check("Phase 11F.3 Cancel Prefetch on Snoop", 0, 0, 0, 1, -1, 0,
                   0xFFFFFFFFU, kPf7 + 0x0D0U, "pf/cancel_on_snoop");

        // 11G: Unmerged prefetch AXI faults (silent drop, 0 evict) + promoted prefetch fault
        constexpr uint32_t pf_fault_set = 26U;
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(kPf8 + (w << 10) + (pf_fault_set << 4) + 0, true, 0xFF, 0x1160000000000000ULL | w);
            push_cpu(kPf8 + (w << 10) + (pf_fault_set << 4) + 8, true, 0xFF, 0x2260000000000000ULL | w);
        }
        push_wait_quiescent();
        uint32_t pf_ft = kPf8 + (4U << 10) + (pf_fault_set << 4);
        push_cpu(kPf8 + (4U << 10) + (23U << 4), false); push_wait_quiescent();
        push_snapshot("Phase 11G.1 Unmerged Prefetch SLVERR Beat 0");
        push_rd_fault(2, 0, pf_ft);
        push_cpu(kPf8 + (4U << 10) + (24U << 4), false); push_wait_quiescent();
        for (uint32_t w = 0; w < 4; ++w) push_cpu(kPf8 + (w << 10) + (pf_fault_set << 4) + 0, false);
        push_wait_quiescent();
        push_check("Phase 11G.1 Unmerged Prefetch SLVERR Beat 0", 1, 2, 0, 4, -1, 1, pf_ft);

        push_cpu(kPf8 + 0x130U, false); push_wait_quiescent();
        push_snapshot("Phase 11G.2 Unmerged Prefetch DECERR Beat 1");
        push_rd_fault(3, 1, kPf8 + 0x160U);
        push_cpu(kPf8 + 0x140U, false); push_wait_quiescent();
        push_check("Phase 11G.2 Unmerged Prefetch DECERR Beat 1", 1, 2, 0, 0, -1, 1, kPf8 + 0x160U);
        push_cpu(kPf8 + 0x160U, false); push_wait_quiescent();

        push_cpu(kPf8 + 0x200U, false); push_wait_quiescent();
        push_snapshot("Phase 11G.3 Promoted Prefetch Fault");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, true);
        push_rd_fault(2, 1, kPf8 + 0x230U);
        push_cpu(kPf8 + 0x210U, false);
        push_wait_ar(2);
        push_cpu(kPf8 + 0x230U, false);
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 0, false);
        push_wait_quiescent();

        // 11H: Clean unmerged prefetch evicting a dirty victim via VB
        constexpr uint32_t pf_ev_set = 29U;
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(kPf8 + (w << 10) + (pf_ev_set << 4) + 0, true, 0xFF, 0x1190000000000000ULL | w);
            push_cpu(kPf8 + (w << 10) + (pf_ev_set << 4) + 8, true, 0xFF, 0x2290000000000000ULL | w);
        }
        push_wait_quiescent();
        uint32_t pf_ev_targ = kPf8 + (5U << 10) + (pf_ev_set << 4);
        push_cpu(kPf8 + (5U << 10) + (26U << 4), false); push_wait_quiescent();
        push_snapshot("Phase 11H Clean Prefetch Evicts Dirty Victim");
        push_cpu(kPf8 + (5U << 10) + (27U << 4), false); push_wait_quiescent();
        push_check("Phase 11H Clean Prefetch Evicts Dirty Victim", 1, 2, 1, 0, -1, 1,
                   pf_ev_targ, 0xFFFFFFFFU, "pf/prefetch_dirty_evict");
        push_snapshot("Phase 11H.2 Verify Prefetched Line Hit");
        push_cpu(pf_ev_targ + 0, false); push_cpu(pf_ev_targ + 8, false); push_wait_quiescent();
        push_check("Phase 11H.2 Verify Prefetched Line Hit", 0, -1, 0, 2);
        for (uint32_t w = 0; w < 4; ++w) {
            push_cpu(kPf8 + (w << 10) + (pf_ev_set << 4) + 0, false);
            push_cpu(kPf8 + (w << 10) + (pf_ev_set << 4) + 8, false);
        }
        push_wait_quiescent();

        // 11I: Parked demand retry does NOT re-queue prefetch even on +1 stride
        push_snapshot("Phase 11I Parked Retry No Prefetch");
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST, 10);
        for (uint32_t off : {0x0FF0U, 0x1FF0U, 0x2FF0U, 0x04F0U, 0x0500U}) push_cpu(kPf9 + off, false);
        push_wait_quiescent();
        push_check("Phase 11I Parked Retry No Prefetch", 5, 5, 0, 0, -1, 0,
                   0xFFFFFFFFU, kPf9 + 0x0520U, "pf/retry_no_prefetch");

        // ====================================================================
        // PHASE 12: Seeded Constrained-Random Heavy Stress
        // ====================================================================
        push_cfg(RdSchedMode::RAND_OOO_BP, dv::axi4::AXI_RAND_BP);
        enum class RandCat { CACHE_LD, CACHE_ST, SEQ_STREAM, MMIO_LD, MMIO_ST, SNOOP, TLB_ERR, REFILL_FAULT, PF_FAULT, SLOW_WB };
        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::CACHE_LD, 32).add(RandCat::CACHE_ST, 32).add(RandCat::SEQ_STREAM, 10)
              .add(RandCat::MMIO_LD, 5).add(RandCat::MMIO_ST, 5).add(RandCat::SNOOP, 5)
              .add(RandCat::TLB_ERR, 4).add(RandCat::REFILL_FAULT, 2).add(RandCat::PF_FAULT, 2)
              .add(RandCat::SLOW_WB, 3);

        std::vector<uint32_t> hot_lines;
        for (uint32_t s : {0U, 7U, 31U, 63U})
            for (uint32_t t = 0; t < 6; ++t) hot_lines.push_back(set_line(t, s));
        const std::array<uint8_t, 10> rand_strobes = {0xFF, 0x0F, 0xF0, 0x01, 0x80, 0x03, 0xC0, 0x55, 0xAA, 0x00};

        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat cat = picker.pick(rng);
            if (cat == RandCat::CACHE_LD || cat == RandCat::CACHE_ST) {
                uint32_t line  = rng.pick_one(hot_lines);
                uint32_t off   = ((rng.u32() & 1U) ? 8U : 0U) + rng.range_u32(0, 7);
                uint32_t va_hi = rng.chance(50) ? ((line >> 12) & 0xFFFFFU) : (rng.u32() & 0xFFFFFU);
                if (cat == RandCat::CACHE_LD) {
                    push_cpu(line + off, false, 0xFF, 0, false, va_hi);
                } else {
                    uint8_t  strb = rng.chance(40) ? 0xFF : rng.pick_one(rand_strobes);
                    uint64_t val  = rng.chance(25) ? rng.pick_one(dv::FP64_CORNERS) : rng.u64();
                    push_cpu(line + off, true, strb, val, false, va_hi);
                }
            } else if (cat == RandCat::SEQ_STREAM) {
                uint32_t page = kDramBase + 0x00200000U + (rng.range_u32(0, 3) << 12);
                uint32_t off  = rng.chance(30) ? 0x0FC0U : (rng.range_u32(0, 238) << 4);
                int steps = rng.range_int(4, 7);
                for (int k = 0; k < steps; ++k) {
                    uint32_t a = page + off + static_cast<uint32_t>(k) * 16U + ((rng.u32() & 1U) ? 8U : 0U);
                    if (rng.chance(30)) push_cpu(a, true, rng.pick_one(rand_strobes), rng.u64());
                    else                push_cpu(a, false);
                }
            } else if (cat == RandCat::MMIO_LD || cat == RandCat::MMIO_ST) {
                uint32_t maddr = kMmioBase + (rng.range_u32(0, 7) << 3);
                if (cat == RandCat::MMIO_LD) {
                    if (rng.chance(15)) push_rd_fault(static_cast<uint8_t>(rng.range_u32(1, 3)), 0, maddr, ~0x7U);
                    push_cpu(maddr, false, 0xFF, 0, true);
                } else {
                    if (rng.chance(15)) push_wr_fault(static_cast<uint8_t>(rng.range_u32(1, 3)), maddr, ~0x7U);
                    push_cpu(maddr, true, rng.pick_one(rand_strobes), rng.u64(), true);
                }
            } else if (cat == RandCat::SNOOP) {
                push_snoop(rng.pick_one(hot_lines));
            } else if (cat == RandCat::TLB_ERR) {
                bool pf = rng.chance(50);
                push_suppressed(rng.pick_one(hot_lines), rng.chance(50), rng.chance(20), pf ? 1 : 0, pf ? 1 : 0);
            } else if (cat == RandCat::REFILL_FAULT) {
                uint32_t fl = set_line(10U + rng.range_u32(0, 3), rng.range_u32(55, 62));
                push_wait_quiescent(); push_snoop(fl); push_wait_quiescent();
                push_rd_fault(static_cast<uint8_t>(rng.range_u32(1, 3)), rng.range_int(0, 1), fl);
                push_cpu(fl + 0, false);
                if (rng.chance(50)) push_cpu(fl + 8, true, 0xFF, rng.u64());
                push_wait_quiescent();
            } else if (cat == RandCat::PF_FAULT) {
                uint32_t base = kDramBase + 0x00300000U + (rng.range_u32(0, 58) << 6);
                push_wait_quiescent();
                push_snoop(base); push_snoop(base + 0x10U); push_snoop(base + 0x30U);
                push_wait_quiescent();
                push_rd_fault(static_cast<uint8_t>(rng.range_u32(1, 3)), rng.range_int(0, 1), base + 0x30U);
                push_cpu(base, false); push_wait_quiescent();
                push_cpu(base + 0x10U, false); push_wait_quiescent();
            } else {
                push_cfg(RdSchedMode::RAND_OOO_BP, dv::axi4::AXI_SLOW_WR, 2);
                for (int k = 0; k < 4; ++k) {
                    push_cpu(rng.pick_one(hot_lines) + ((rng.u32() & 1U) ? 8U : 0U), rng.chance(50), 0xFF, rng.u64());
                }
                push_cfg(RdSchedMode::RAND_OOO_BP, dv::axi4::AXI_RAND_BP);
            }
        }

        // Final full readback sweep across all 24 hot lines (both doublewords)
        push_wait_quiescent();
        push_cfg(RdSchedMode::IN_ORDER, dv::axi4::AXI_FAST);
        for (uint32_t line : hot_lines) { push_cpu(line + 0, false); push_cpu(line + 8, false); }
        push_wait_quiescent();
    }
};

// ----------------------------------------------------------------------------
// 2. DRIVER: Pin-Level Stimulus Driver + v3 dv::TagPool<8>
// ----------------------------------------------------------------------------
class L1D_Cache_64_Driver {
public:
    dv::TagPool<kNumReqTags> tags;

    void reset() { tags.reset(); }

    void drive_idle_cpu(VL1D_Cache_64_dv* dut) {
        dut->cpu_req_valid = 0; dut->cpu_req_addr = 0; dut->cpu_pa_ppn = 0;
        dut->cpu_tlb_hit = 0; dut->cpu_page_fault = 0; dut->cpu_uncacheable = 0;
        dut->cpu_write_en = 0; dut->cpu_write_strb = 0; dut->cpu_write_data = 0;
        dut->cpu_req_tag = 0; dut->snoop_inval_valid = 0; dut->snoop_inval_addr = 0;
    }
};

}  // namespace

// ----------------------------------------------------------------------------
// Main Simulation Entry Point
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L1D_Cache_64.trace");
    dv::SimContext<VL1D_Cache_64_dv> sim(opt.vcd_trace, "L1D_Cache_64_waveform.vcd");

    L1D_Cache_64_Generator      gen;
    gen.generate(opt.seed, opt.len);

    Axi4OooSlave64              slave(opt.seed, default_mem_byte, kNumMshr);
    slave.id_mask = 0x3U;
    L1D_Cache_64_Driver         drv;
    L1D_Cache_64_PassiveMonitor mon(sim.dut.get());
    L1D_Cache_64_Checker        chk;
    dv::CycleTraceLogger        log;

    const std::string hdr =
        "   Cycle    |  SeqID   |  Op  |  PhysAddr  |       AXI4 Activity        | Event & Verdict";
    const std::string sep =
        "------------+----------+------+------------+----------------------------+--------------------------------------";
    if (!log.open(opt.trace_file_path, "L1D_Cache_64", opt.seed, hdr, sep, 118, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    auto* dut = sim.dut.get();
    auto do_reset_cycles = [&](int n_cycles, bool clear_mem) {
        drv.reset();
        chk.on_reset(clear_mem);
        for (int i = 0; i < n_cycles; ++i) {
            dut->clk = 0; dut->reset = 1;
            drv.drive_idle_cpu(dut);
            slave.drive_reset_outputs(dut);
            sim.eval();
            mon.sample_cycle(sim.cycle, chk, log);
            sim.dump();
            sim.tick_posedge_only();
        }
        dut->reset = 0;
    };

    do_reset_cycles(4, true);

    bool     has_cur_op = false;
    StimOp   cur_op{};
    int      cur_tag = -1, rem_cycles = 0, quiet_streak = 0;
    uint64_t wait_ar_target = 0, stall_watchdog = 0;
    constexpr uint64_t kMaxStallCycles = 4000, kMaxTotalCycles = 300000;

    while ((has_cur_op || !gen.ops.empty() || chk.has_in_flight() || slave.busy() ||
            dut->mshr_busy || dut->m_axi_awvalid || dut->m_axi_wvalid || dut->m_axi_bready) &&
           sim.cycle < kMaxTotalCycles) {
        while (!has_cur_op && !gen.ops.empty()) {
            StimOp next = gen.ops.front();
            gen.ops.pop();
            if (next.kind == StimOp::Kind::CONFIG_AXI) {
                slave.rd_sched = next.rd_sched; slave.wr_mode = next.wr_mode;
                slave.base_rd_latency = next.rd_lat; slave.hold_r_beats = next.hold_r;
                continue;
            }
            if (next.kind == StimOp::Kind::INJECT_RD_FAULT) {
                slave.inject_rd_fault(next.fault_resp, next.fault_beat, next.fault_addr, next.fault_mask, next.fault_oneshot);
                continue;
            }
            if (next.kind == StimOp::Kind::INJECT_WR_FAULT) {
                slave.inject_wr_fault(next.fault_resp, next.fault_addr, next.fault_mask, next.fault_oneshot);
                continue;
            }
            if (next.kind == StimOp::Kind::PHASE_MARK) {
                if (next.reset_snapshot) chk.take_snapshot();
                else                     chk.verify_phase(sim.cycle, next.chk_spec);
                continue;
            }
            if (next.kind == StimOp::Kind::CHECK_COMB_READY) {
                dut->clk = 0; drv.drive_idle_cpu(dut); sim.eval();
                uint8_t r0 = dut->cpu_req_ready;
                dut->cpu_req_valid = 1; dut->cpu_tlb_hit = 1; dut->cpu_page_fault = 0;
                dut->cpu_uncacheable = 1; dut->cpu_write_en = 1;
                dut->cpu_req_addr = 0x80000123U; dut->cpu_pa_ppn = 0x80000U;
                sim.eval();
                uint8_t r1 = dut->cpu_req_ready;
                dut->cpu_tlb_hit = 0; dut->cpu_page_fault = 1;
                sim.eval();
                uint8_t r2 = dut->cpu_req_ready;
                drv.drive_idle_cpu(dut); sim.eval();
                if (r0 != r1 || r0 != r2) chk.record_fail(sim.cycle, "cpu_req_ready depends combinationally on cpu_req_* inputs!");
                continue;
            }
            if (next.kind == StimOp::Kind::MID_RESET) {
                do_reset_cycles(next.cycles, false);
                slave.hold_r_beats = false;
                continue;
            }
            cur_op = next; has_cur_op = true; cur_tag = -1;
            rem_cycles = next.cycles; quiet_streak = 0;
            if (next.kind == StimOp::Kind::WAIT_FOR_AR_COUNT)
                wait_ar_target = chk.snap_ar + static_cast<uint64_t>(next.wait_ar_delta);
        }

        // Negedge phase: settle register outputs, drive AXI slave + CPU/snoop pins
        dut->clk = 0; dut->reset = 0;
        sim.eval();
        slave.drive_outputs(dut);
        drv.drive_idle_cpu(dut);

        bool op_done = false;
        if (has_cur_op) {
            switch (cur_op.kind) {
                case StimOp::Kind::CPU_REQ:
                    if (cur_tag < 0) cur_tag = drv.tags.alloc(false);
                    if (cur_tag >= 0) {
                        dut->cpu_req_valid = 1; dut->cpu_req_addr = cur_op.va; dut->cpu_pa_ppn = cur_op.ppn;
                        dut->cpu_tlb_hit = cur_op.tlb_hit; dut->cpu_page_fault = cur_op.page_fault;
                        dut->cpu_uncacheable = cur_op.uncacheable; dut->cpu_write_en = cur_op.write_en;
                        dut->cpu_write_strb = cur_op.write_strb; dut->cpu_write_data = cur_op.write_data;
                        dut->cpu_req_tag = static_cast<uint8_t>(cur_tag);
                    }
                    break;
                case StimOp::Kind::SUPPRESSED_REQ:
                    dut->cpu_req_valid = 1; dut->cpu_req_addr = cur_op.va; dut->cpu_pa_ppn = cur_op.ppn;
                    dut->cpu_tlb_hit = cur_op.tlb_hit; dut->cpu_page_fault = cur_op.page_fault;
                    dut->cpu_uncacheable = cur_op.uncacheable; dut->cpu_write_en = cur_op.write_en;
                    dut->cpu_write_strb = cur_op.write_strb; dut->cpu_write_data = cur_op.write_data;
                    break;
                case StimOp::Kind::SNOOP_REQ:
                case StimOp::Kind::SNOOP_WHILE_BUSY:
                    dut->snoop_inval_valid = 1; dut->snoop_inval_addr = cur_op.snoop_addr;
                    break;
                case StimOp::Kind::SNOOP_VS_CPU_PRIO:
                    dut->snoop_inval_valid = 1; dut->snoop_inval_addr = cur_op.snoop_addr;
                    dut->cpu_req_valid = 1; dut->cpu_tlb_hit = 1; dut->cpu_page_fault = 0;
                    dut->cpu_req_addr = cur_op.va; dut->cpu_pa_ppn = cur_op.ppn;
                    break;
                default: break;
            }
        }

        sim.eval();
        mon.sample_cycle(sim.cycle, chk, log);

        if (dut->cpu_resp_valid) {
            drv.tags.free(dut->cpu_resp_tag & 0x7U);
            stall_watchdog = 0;
        }

        if (has_cur_op) {
            switch (cur_op.kind) {
                case StimOp::Kind::CPU_REQ:
                    if (cur_tag >= 0 && dut->cpu_req_valid && dut->cpu_tlb_hit &&
                        !dut->cpu_page_fault && dut->cpu_req_ready) {
                        drv.tags.mark_used(static_cast<size_t>(cur_tag));
                        op_done = true; stall_watchdog = 0;
                    }
                    break;
                case StimOp::Kind::SUPPRESSED_REQ:
                case StimOp::Kind::WAIT_CYCLES:
                    if (--rem_cycles <= 0) { op_done = true; stall_watchdog = 0; }
                    break;
                case StimOp::Kind::SNOOP_REQ:
                case StimOp::Kind::SNOOP_VS_CPU_PRIO:
                    if (dut->snoop_inval_valid && dut->snoop_inval_ready) { op_done = true; stall_watchdog = 0; }
                    break;
                case StimOp::Kind::SNOOP_WHILE_BUSY:
                    if (dut->mshr_busy && dut->snoop_inval_ready)
                        chk.record_fail(sim.cycle, "snoop_inval_ready=1 while mshr_busy=1!");
                    if (dut->snoop_inval_valid && dut->snoop_inval_ready) { op_done = true; stall_watchdog = 0; }
                    break;
                case StimOp::Kind::WAIT_QUIESCENT:
                    if (!chk.has_in_flight() && !drv.tags.any_in_use() && !dut->mshr_busy &&
                        !slave.busy() && dut->cpu_req_ready && !dut->m_axi_arvalid &&
                        !dut->m_axi_awvalid && !dut->m_axi_wvalid && !dut->m_axi_bready) {
                        if (++quiet_streak >= 3) { op_done = true; stall_watchdog = 0; }
                    } else {
                        quiet_streak = 0;
                    }
                    break;
                case StimOp::Kind::WAIT_FOR_AR_COUNT:
                    if (chk.axi_ar_line_count >= wait_ar_target) { op_done = true; stall_watchdog = 0; }
                    break;
                default: op_done = true; break;
            }
        }

        slave.step_before_posedge(dut);
        if (slave.proto_errors > 0) {
            chk.record_fail(sim.cycle, "AXI Slave Protocol Error: " + slave.last_proto_err);
            slave.proto_errors = 0;
        }

        sim.dump();
        sim.tick_posedge_only();

        if (op_done) {
            has_cur_op = false; cur_tag = -1;
        } else if (++stall_watchdog > kMaxStallCycles) {
            chk.record_fail(sim.cycle, "WATCHDOG TIMEOUT: DUT stalled for >" +
                            std::to_string(kMaxStallCycles) + " cycles (in_flight=" +
                            std::to_string(chk.total_in_flight()) + ", mshr_busy=" +
                            std::to_string(dut->mshr_busy) + ", slave_busy=" + std::to_string(slave.busy()) + ")");
            break;
        }
    }

    if (chk.has_in_flight()) {
        chk.record_fail(sim.cycle, "END-OF-SIM: " + std::to_string(chk.total_in_flight()) +
                        " CPU requests still in-flight / never completed!");
    }

    std::ostringstream extra;
    extra << "Hits3c=" << chk.hit_resp_count << " | MissPulses=" << chk.perf_miss_pulse_count
          << " | LineARs=" << chk.axi_ar_line_count << " | PfARs=" << chk.axi_ar_pf_count
          << " | DirtyWBs=" << chk.axi_aw_wb_count << " | MaxConcAR=" << chk.max_concurrent_ar
          << " | OOO=" << chk.ooo_completion_count << " | Snoops=" << chk.snoop_accept_count
          << " | CovBins=" << chk.cov.covered_bins() << "/" << chk.cov.total_bins();

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, extra.str());
    chk.cov.write_json(opt.cov_out_path, "L1D_Cache_64", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "L1D_Cache_64", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
        "verif/Memory/L1D_Cache_64/L1D_Cache_64.trace",
        {
            {"3-Cycle Cache Hits",      std::to_string(chk.hit_resp_count)},
            {"Perf Miss Pulses",        std::to_string(chk.perf_miss_pulse_count)},
            {"AXI Line Refills (AR)",   std::to_string(chk.axi_ar_line_count)},
            {"Background Prefetch ARs", std::to_string(chk.axi_ar_pf_count)},
            {"Dirty Victim WBs (AW)",   std::to_string(chk.axi_aw_wb_count)},
            {"Uncacheable MMIO (R/W)",  std::to_string(chk.axi_ar_uc_count) + " / " + std::to_string(chk.axi_aw_uc_count)},
            {"Max Concurrent ARs",      std::to_string(chk.max_concurrent_ar)},
            {"Out-of-Order Resps",      std::to_string(chk.ooo_completion_count)},
            {"VB Non-Conflict Bypass",  std::to_string(chk.vb_bypass_ar_count)},
            {"Snoops Accepted",         std::to_string(chk.snoop_accept_count)},
            {"Coverage Bins Met",       std::to_string(chk.cov.covered_bins()) + " / " + std::to_string(chk.cov.total_bins())}
        });

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
