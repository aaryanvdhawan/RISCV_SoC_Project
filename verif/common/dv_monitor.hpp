// ============================================================================
// verif/common/dv_monitor.hpp
// Module-Agnostic Passive Pin-Level Monitors (`const VDut*` Only)
//
// Provides:
//   1. GenericHandshakeMonitor<VDut, InTx, OutTx, PinAdapter>
//      - For multi-cycle or stalling handshake blocks (RV32M, FPU, ACU_Core,
//        FMA_Core, DIV_SQRT_Core, L1I_Cache CPU side, L1D_Cache_64 CPU side).
//      - Tracks mon_seq_id, in_flight, start_cycle, latency_cycles.
//      - Verifies input pin stability across stalled cycles.
//   2. SingleCycleMonitor<VDut, InTx, OutTx, PinAdapter>
//      - Lightweight variant for 1-cycle non-stalling blocks (e.g., CSR_File).
//
// Strict Black-Box Isolation: Takes ONLY `const VDut* dut` (zero coupling to
// Driver or Generator).
// ============================================================================
#ifndef VERIF_COMMON_DV_MONITOR_HPP
#define VERIF_COMMON_DV_MONITOR_HPP

#include <cstdint>
#include <iostream>
#include <string>

namespace dv {

// ----------------------------------------------------------------------------
// 1. GenericHandshakeMonitor
//
// Required PinAdapter static interface:
//   static bool  is_reset(const VDut* dut);
//   static bool  is_req_active(const VDut* dut);
//   static bool  is_complete(const VDut* dut);
//   static InTx  sample_in(const VDut* dut);
//   static OutTx sample_out(const VDut* dut);
//   static bool  inputs_equal(const InTx& a, const InTx& b);
//
// Required InTx fields:  uint64_t seq_id, start_cycle;
// Required OutTx fields: uint64_t seq_id, complete_cycle, latency_cycles;
//
// Required Checker methods:
//   void        on_reset();
//   void        write_input(const InTx&);
//   std::string write_output(const OutTx&);
//   std::string check_handshake(const InTx&, const OutTx&, bool is_reset, uint64_t cycle_num);
//   int         fail_count;
// ----------------------------------------------------------------------------
template <typename VDut, typename InTx, typename OutTx, typename PinAdapter>
class GenericHandshakeMonitor {
public:
    const VDut* dut;
    uint64_t    mon_seq_id            = 0;
    bool        in_flight             = false;
    bool        new_launch_this_cycle = false;
    InTx        latched_tx{};

    explicit GenericHandshakeMonitor(const VDut* d) : dut(d) {}

    template <typename Checker>
    InTx sample_input(uint64_t cycle_num, Checker& checker) {
        new_launch_this_cycle = false;
        InTx sampled = PinAdapter::sample_in(dut);

        if (PinAdapter::is_reset(dut)) {
            if (in_flight) {
                in_flight = false;
                checker.on_reset();
            }
            sampled.seq_id      = 0;
            sampled.start_cycle = cycle_num;
            return sampled;
        }

        if (!in_flight) {
            if (PinAdapter::is_req_active(dut)) {
                mon_seq_id++;
                in_flight             = true;
                new_launch_this_cycle = true;
                sampled.seq_id        = mon_seq_id;
                sampled.start_cycle   = cycle_num;
                latched_tx            = sampled;
                checker.write_input(sampled);
            } else {
                sampled.seq_id      = 0;
                sampled.start_cycle = cycle_num;
            }
        } else {
            sampled.seq_id      = latched_tx.seq_id;
            sampled.start_cycle = latched_tx.start_cycle;

            if (!PinAdapter::inputs_equal(sampled, latched_tx)) {
                checker.fail_count++;
                std::cerr << "[INMON-PROTOCOL-FAIL] Cycle " << cycle_num
                          << ": Input pins changed while SEQ#" << sampled.seq_id
                          << " was stalled in flight!\n";
            }
        }
        return sampled;
    }

    template <typename Checker>
    OutTx sample_output(const InTx& in_sampled,
                        uint64_t cycle_num,
                        Checker& checker,
                        std::string& out_verdict) {
        OutTx out          = PinAdapter::sample_out(dut);
        out.seq_id         = in_sampled.seq_id;
        out.complete_cycle = cycle_num;
        out.latency_cycles = (in_sampled.seq_id > 0) ? (cycle_num - in_sampled.start_cycle + 1) : 0;

        out_verdict.clear();
        const bool rst = PinAdapter::is_reset(dut);
        if (!rst && in_flight && PinAdapter::is_complete(dut)) {
            out_verdict = checker.write_output(out);
        } else {
            out_verdict = checker.check_handshake(in_sampled, out, rst, cycle_num);
        }
        return out;
    }

    void on_cycle_end() {
        if (!PinAdapter::is_reset(dut) && in_flight && PinAdapter::is_complete(dut)) {
            in_flight = false;
        }
    }
};

// ----------------------------------------------------------------------------
// 2. SingleCycleMonitor
//
// Lightweight passive monitor for 1-cycle non-stalling blocks (e.g., CSR_File).
//
// Required PinAdapter static interface:
//   static bool  is_reset(const VDut* dut);
//   static bool  is_req_active(const VDut* dut);
//   static InTx  sample_in(const VDut* dut);
//   static OutTx sample_out(const VDut* dut);
// ----------------------------------------------------------------------------
template <typename VDut, typename InTx, typename OutTx, typename PinAdapter>
class SingleCycleMonitor {
public:
    const VDut* dut;
    uint64_t    mon_seq_id = 0;

    explicit SingleCycleMonitor(const VDut* d) : dut(d) {}

    template <typename Checker>
    void sample(uint64_t cycle_num,
                Checker& checker,
                InTx& in_out,
                OutTx& out_out,
                std::string& out_verdict) {
        in_out              = PinAdapter::sample_in(dut);
        out_out             = PinAdapter::sample_out(dut);
        in_out.start_cycle  = cycle_num;
        out_out.complete_cycle = cycle_num;
        out_verdict.clear();

        if (PinAdapter::is_reset(dut)) {
            in_out.seq_id          = 0;
            out_out.seq_id         = 0;
            out_out.latency_cycles = 0;
            checker.on_reset();
            return;
        }

        if (PinAdapter::is_req_active(dut)) {
            mon_seq_id++;
            in_out.seq_id          = mon_seq_id;
            out_out.seq_id         = mon_seq_id;
            out_out.latency_cycles = 1;
            checker.write_input(in_out);
            out_verdict = checker.write_output(out_out);
        } else {
            in_out.seq_id          = 0;
            out_out.seq_id         = 0;
            out_out.latency_cycles = 0;
            out_verdict = checker.check_idle(in_out, out_out, cycle_num);
        }
    }
};

}  // namespace dv

#endif  // VERIF_COMMON_DV_MONITOR_HPP
