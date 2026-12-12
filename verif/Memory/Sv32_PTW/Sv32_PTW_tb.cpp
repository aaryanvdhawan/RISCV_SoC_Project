// ============================================================================
// Lean Black-Box Verilator C++ Testbench: Sv32_PTW (Memory)
// Uses verif/common/ v2 (Axi4ReadSlave32 w/ FaultRule, Axi4StabilityMonitor,
// CycleTraceLogger, CoverageCollector, DvRng).
// ============================================================================
#include "VSv32_PTW_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <map>
#include <queue>
#include <string>

using namespace dv::axi4;

static constexpr uint8_t PRIV_U = 0, PRIV_S = 1, PRIV_M = 3;

static uint32_t mk_pte(uint32_t ppn22, bool d, bool a, bool g, bool u, bool x, bool w, bool r, bool v = true) {
    return ((ppn22 & 0x3FFFFFU) << 10) | (uint32_t(d) << 7) | (uint32_t(a) << 6) |
           (uint32_t(g) << 5) | (uint32_t(u) << 4) | (uint32_t(x) << 3) |
           (uint32_t(w) << 2) | (uint32_t(r) << 1) | uint32_t(v);
}

struct PtwStim {
    bool     itlb_miss = false, dtlb_miss = false, dtlb_is_store = false;
    uint32_t itlb_va = 0, dtlb_va = 0, satp = 0;
    uint8_t  priv_mode = PRIV_S, mstatus_sum = 0, mstatus_mxr = 0, mstatus_mprv = 0, mstatus_mpp = PRIV_S;
    uint32_t l1_pte = 0, l2_pte = 0;
    uint8_t  l1_rresp = 0, l2_rresp = 0;
    int      abort_cycle = -1; // >=0: assert abort at this cycle into walk
    bool     abort_is_sfence = false, abort_is_itlb = false;
    bool     mid_reset = false, mutate_mid = false;
    Axi4WaitProfile axi{};
    std::string desc;
};

struct PtwGolden {
    enum Kind { NONE, REFILL, PAGE_FAULT, ACCESS_FAULT, ABORTED } kind = NONE;
    bool     is_dtlb = false, super = false, g = false, r = false, w = false, x = false, u = false, a = false, d = false;
    uint32_t vpn = 0, asid = 0, ppn = 0, l1_addr = 0, l2_addr = 0;
    int      exp_axi_n = 0;
};

static PtwGolden eval_sv32_golden(bool is_dtlb, bool is_store, uint32_t va, uint32_t satp,
                                  uint8_t priv, uint8_t sum, uint8_t mxr, uint8_t mprv, uint8_t mpp,
                                  const std::map<uint32_t, std::pair<uint32_t, uint8_t>>& pt_mem) {
    PtwGolden g{};
    g.is_dtlb = is_dtlb;
    g.vpn     = (va >> 12) & 0xFFFFFU;
    g.asid    = (satp >> 22) & 0x1FFU;
    uint8_t eff_priv = (is_dtlb && priv == PRIV_M && mprv) ? mpp : priv;

    // 32-bit PA subset: satp.PPN[21:20] != 0 -> immediate Access Fault (0 AXI fetches)
    if (((satp >> 20) & 0x3U) != 0) { g.kind = PtwGolden::ACCESS_FAULT; g.exp_axi_n = 0; return g; }

    uint32_t vpn1 = (va >> 22) & 0x3FFU, vpn0 = (va >> 12) & 0x3FFU;
    g.l1_addr = ((satp & 0xFFFFFU) << 12) | (vpn1 << 2);
    g.exp_axi_n = 1;
    auto it1 = pt_mem.find(g.l1_addr);
    uint32_t pte1 = (it1 != pt_mem.end()) ? it1->second.first : 0U;
    uint8_t  rsp1 = (it1 != pt_mem.end()) ? it1->second.second : 0U;
    if (rsp1 != 0) { g.kind = PtwGolden::ACCESS_FAULT; return g; }

    auto check_leaf = [&](uint32_t pte, bool is_super) {
        bool V = pte & 1, R = (pte >> 1) & 1, W = (pte >> 2) & 1, X = (pte >> 3) & 1;
        bool U = (pte >> 4) & 1, G = (pte >> 5) & 1, A = (pte >> 6) & 1, D = (pte >> 7) & 1;
        if (!V || (W && !R)) { g.kind = PtwGolden::PAGE_FAULT; return; }
        if (is_super && (((pte >> 10) & 0x3FFU) != 0)) { g.kind = PtwGolden::PAGE_FAULT; return; }
        if (((pte >> 30) & 0x3U) != 0) { g.kind = PtwGolden::ACCESS_FAULT; return; }
        bool priv_ok = is_dtlb ? ((eff_priv == PRIV_U) ? U : (!U || sum))
                               : ((eff_priv == PRIV_U) ? U : !U);
        bool perm_ok = !is_dtlb ? (X && A && priv_ok)
                                : (is_store ? (W && A && D && priv_ok) : ((R || (mxr && X)) && A && priv_ok));
        if (!perm_ok) { g.kind = PtwGolden::PAGE_FAULT; return; }
        g.kind = PtwGolden::REFILL; g.super = is_super; g.ppn = (pte >> 10) & 0xFFFFFU;
        g.g = G; g.r = R; g.w = W; g.x = X; g.u = U; g.a = A; g.d = D;
    };

    bool v1 = pte1 & 1, r1 = (pte1 >> 1) & 1, w1 = (pte1 >> 2) & 1, x1 = (pte1 >> 3) & 1;
    if (!v1 || (w1 && !r1)) { g.kind = PtwGolden::PAGE_FAULT; return g; }
    if (r1 || x1) { check_leaf(pte1, true); return g; } // 4 MB superpage leaf at L1

    // Non-leaf L1 pointer: reserved D/A/U must be 0, PPN[21:20] must be 0
    if ((pte1 >> 4) & 0xFU) { g.kind = PtwGolden::PAGE_FAULT; return g; }
    if (((pte1 >> 30) & 0x3U) != 0) { g.kind = PtwGolden::ACCESS_FAULT; return g; }

    g.l2_addr = (((pte1 >> 10) & 0xFFFFFU) << 12) | (vpn0 << 2);
    g.exp_axi_n = 2;
    auto it2 = pt_mem.find(g.l2_addr);
    uint32_t pte2 = (it2 != pt_mem.end()) ? it2->second.first : 0U;
    uint8_t  rsp2 = (it2 != pt_mem.end()) ? it2->second.second : 0U;
    if (rsp2 != 0) { g.kind = PtwGolden::ACCESS_FAULT; return g; }

    bool v2 = pte2 & 1, r2 = (pte2 >> 1) & 1, w2 = (pte2 >> 2) & 1, x2 = (pte2 >> 3) & 1;
    if (!v2 || (!r2 && !x2)) { g.kind = PtwGolden::PAGE_FAULT; return g; } // Non-leaf at L2
    check_leaf(pte2, false);
    return g;
}

class PtwGenerator {
public:
    std::queue<PtwStim> q;
    static PtwStim base(bool d, bool st, uint32_t va, uint8_t priv = PRIV_S, uint32_t asid = 5) {
        PtwStim s; s.dtlb_miss = d; s.itlb_miss = !d; s.dtlb_is_store = st;
        s.dtlb_va = va; s.itlb_va = va; s.priv_mode = priv;
        s.satp = (1U << 31) | ((asid & 0x1FFU) << 22) | 0x80010U;
        s.l1_pte = mk_pte(0x80020U, 0,0,0,0, 0,0,0, 1); // L1 pointer
        s.l2_pte = mk_pte(0x80030U, 1,1,0, (priv == PRIV_U), 1,1,1, 1);
        return s;
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        // 1. Valid 4KB walks (I-TLB, D-TLB load/store, S & U mode)
        q.push(base(false, false, 0x00401000U, PRIV_S));
        q.push(base(true,  false, 0x00402000U, PRIV_S));
        q.push(base(true,  true,  0x00403000U, PRIV_S));
        q.push(base(false, false, 0x00404000U, PRIV_U));
        q.push(base(true,  true,  0x00405000U, PRIV_U));
        // 2. 4 MB Superpage valid & misaligned
        { auto s = base(true, false, 0x00801000U, PRIV_S); s.l1_pte = mk_pte(0x80400U, 1,1,1,0, 1,1,1, 1); q.push(s); }
        { auto s = base(true, false, 0x00C01000U, PRIV_S); s.l1_pte = mk_pte(0x80401U, 1,1,0,0, 1,1,1, 1); q.push(s); }
        // 3. SUM, MXR, MPRV
        { auto s = base(true, false, 0x01001000U, PRIV_S); s.mstatus_sum = 1; s.l2_pte = mk_pte(0x80031U, 1,1,0,1, 0,0,1, 1); q.push(s); }
        { auto s = base(false,false, 0x01002000U, PRIV_S); s.mstatus_sum = 1; s.l2_pte = mk_pte(0x80032U, 1,1,0,1, 1,0,1, 1); q.push(s); } // S exec U -> PF
        { auto s = base(true, false, 0x01003000U, PRIV_S); s.mstatus_mxr = 1; s.l2_pte = mk_pte(0x80033U, 1,1,0,0, 1,0,0, 1); q.push(s); }
        { auto s = base(true, false, 0x01004000U, PRIV_M); s.mstatus_mprv = 1; s.mstatus_mpp = PRIV_U; s.l2_pte = mk_pte(0x80034U, 1,1,0,1, 0,0,1, 1); q.push(s); }
        // 4. Svade A/D, V=0, W&!R, reserved L1 D/A/U, non-leaf at L2
        { auto s = base(true, true,  0x01401000U, PRIV_S); s.l2_pte = mk_pte(0x80035U, 0,1,0,0, 0,1,1, 1); q.push(s); } // D=0 store PF
        { auto s = base(false,false, 0x01402000U, PRIV_S); s.l2_pte = mk_pte(0x80036U, 0,0,0,0, 1,0,1, 1); q.push(s); } // A=0 fetch PF
        { auto s = base(true, false, 0x01403000U, PRIV_S); s.l1_pte = 0; q.push(s); }
        { auto s = base(true, false, 0x01404000U, PRIV_S); s.l1_pte = mk_pte(0x80020U, 0,1,0,0, 0,0,0, 1); q.push(s); } // non-leaf A=1
        { auto s = base(true, false, 0x01405000U, PRIV_S); s.l2_pte = mk_pte(0x80040U, 0,0,0,0, 0,0,0, 1); q.push(s); } // non-leaf at L2
        // 5. 32-bit PA subset & AXI rresp Access Faults
        { auto s = base(true, false, 0x01801000U, PRIV_S); s.satp |= (1U << 20); q.push(s); } // satp hi AF
        { auto s = base(false,false, 0x01802000U, PRIV_S); s.satp |= (2U << 20); q.push(s); }
        { auto s = base(true, false, 0x01803000U, PRIV_S); s.l1_pte = mk_pte(0x280020U, 0,0,0,0, 0,0,0, 1); q.push(s); }
        { auto s = base(false,false, 0x01804000U, PRIV_S); s.l2_rresp = 2; q.push(s); }
        { auto s = base(true, false, 0x01805000U, PRIV_S); s.l1_rresp = 3; q.push(s); }
        // 6. Arbitration (D > I), idle-ignored aborts, in-flight aborts, mid-flight mutate & reset
        { auto s = base(true, false, 0x01C01000U, PRIV_S); s.itlb_miss = true; s.itlb_va = 0x02000000U; q.push(s); }
        { auto s = base(false,false, 0x01C02000U, PRIV_S); s.abort_cycle = 0; s.abort_is_itlb = true; q.push(s); }
        { auto s = base(true, false, 0x01C03000U, PRIV_S); s.abort_cycle = 0; s.abort_is_sfence = true; q.push(s); }
        for (int ac : {1, 2, 4}) {
            auto s1 = base(false, false, 0x01C04000U + ac * 0x1000U, PRIV_S);
            s1.abort_cycle = ac; s1.abort_is_itlb = true; s1.axi = {AXI_FIXED, 1, 1}; q.push(s1);
            auto s2 = base(true, false, 0x01C08000U + ac * 0x1000U, PRIV_S);
            s2.abort_cycle = ac; s2.abort_is_sfence = true; s2.axi = {AXI_FIXED, 1, 1}; q.push(s2);
        }
        { auto s = base(true, false, 0x01C0D000U, PRIV_S); s.mutate_mid = true; q.push(s); }
        { auto s = base(true, false, 0x01C0E000U, PRIV_S); s.mid_reset = true; s.axi = {AXI_FIXED, 2, 2}; q.push(s); }

        // 7. Seeded constrained-random walks
        uint64_t n = rng.pick_test_length(120, 200, len_override);
        for (uint64_t i = 0; i < n; ++i) {
            bool d = (rng.u32() % 3 != 0);
            bool st = d && (rng.u32() % 2 == 0);
            uint8_t priv = (rng.u32() % 10 == 0) ? PRIV_M : ((rng.u32() % 2) ? PRIV_S : PRIV_U);
            uint32_t va = (rng.u32() & 0xFFFFF000U);
            auto s = base(d, st, va, priv, rng.u32() & 0x1FFU);
            if (d && (rng.u32() % 5 == 0)) { s.itlb_miss = true; s.itlb_va = rng.u32() & 0xFFFFF000U; }
            s.mstatus_sum  = rng.u32() & 1U;
            s.mstatus_mxr  = rng.u32() & 1U;
            s.mstatus_mprv = (priv == PRIV_M) ? 1 : (rng.u32() & 1U);
            s.mstatus_mpp  = (rng.u32() & 1U) ? PRIV_S : PRIV_U;
            s.axi.mode     = (rng.u32() % 2) ? AXI_RAND_BP : AXI_FAST;
            uint32_t kind = rng.u32() % 100U;
            if (kind < 40U) { // Valid 4KB
                bool u = (priv == PRIV_U) || (priv == PRIV_M && s.mstatus_mprv && s.mstatus_mpp == PRIV_U);
                s.l2_pte = mk_pte(0x80040U + (rng.u32() & 0xFFU), 1,1, rng.u32()&1, u, 1,1,1, 1);
            } else if (kind < 55U) { // Valid 4MB superpage
                bool u = (priv == PRIV_U) || (priv == PRIV_M && s.mstatus_mprv && s.mstatus_mpp == PRIV_U);
                s.l1_pte = mk_pte((0x80400U + ((rng.u32() & 0x1FU) << 10)), 1,1, rng.u32()&1, u, 1,1,1, 1);
            } else if (kind < 75U) { // Random PTEs (permissions/structural faults)
                s.l2_pte = mk_pte(0x80050U, rng.u32()&1, rng.u32()&1, rng.u32()&1, rng.u32()&1, rng.u32()&1, rng.u32()&1, rng.u32()&1, rng.u32()%5 != 0);
            } else if (kind < 85U) { // Access fault (PPN hi or rresp)
                if (rng.u32() % 3 == 0) s.satp |= (1U << 20);
                else if (rng.u32() % 2 == 0) s.l1_rresp = 2;
                else s.l2_rresp = 3;
            } else { // Abort
                s.abort_cycle = static_cast<int>(1 + (rng.u32() % 4));
                s.abort_is_sfence = d || (rng.u32() & 1U);
                s.abort_is_itlb   = !s.abort_is_sfence;
            }
            q.push(s);
        }
    }
};

class PtwMonitorChecker {
public:
    bool     in_walk = false, walk_is_dtlb = false, walk_is_store = false;
    bool     saw_sfence_abort = false, saw_itlb_abort = false;
    uint32_t w_va = 0, w_satp = 0;
    uint8_t  w_priv = 0, w_sum = 0, w_mxr = 0, w_mprv = 0, w_mpp = 0;
    bool     w_both_miss = false;
    int      axi_ar_cnt = 0;
    uint32_t ar_addrs[2]{};
    uint64_t seq_id = 0;
    int      total = 0, pass = 0, fail = 0;

    const std::map<uint32_t, std::pair<uint32_t, uint8_t>>* pt_mem = nullptr;
    Axi4StabilityMonitor axi_mon;
    dv::CoverageCollector cov;
    dv::CycleTraceLogger  trace;

    PtwMonitorChecker(const std::string& trace_path, uint32_t seed,
                      const std::map<uint32_t, std::pair<uint32_t, uint8_t>>* mem) : pt_mem(mem) {
        for (auto [n, g] : std::array<std::pair<const char*,uint64_t>,19>{{
            {"walk/itlb_4kb_refill",5},{"walk/dtlb_ld_4kb_refill",5},{"walk/dtlb_st_4kb_refill",5},
            {"walk/superpage_4mb_refill",3},{"priv/mode_s",10},{"priv/mode_u",5},{"priv/mprv_active",1},
            {"priv/sum_enabled",3},{"priv/mxr_enabled",3},{"fault/itlb_page_fault",3},{"fault/dtlb_page_fault",5},
            {"fault/itlb_access_fault",2},{"fault/dtlb_access_fault",3},{"fault/satp_hi_immediate_af",1},
            {"arb/dtlb_over_itlb",2},{"abort/idle_ignored",1},{"abort/itlb_aborted",2},
            {"abort/sfence_aborted",2},{"reset/mid_flight_reset",1}
        }}) cov.define(n, g);
        trace.open(trace_path, "Sv32_PTW", seed,
                   "   Cycle    |   SeqID    | Event",
                   "------------+------------+------------------------------------------------", 78, 10);
    }

    void fail_msg(uint64_t cyc, const std::string& m) {
        fail++;
        std::cerr << "[FAIL] cyc=" << cyc << " seq=" << seq_id << ": " << m << "\n";
        trace.log_row(cyc, false, "", dv::fmt_seq_id(seq_id, false) + " |", "FAIL: " + m);
    }

    void sample_before_posedge(const VSv32_PTW_dv* dut, uint64_t cyc) {
        if (dut->reset) {
            if (in_walk) cov.hit("reset/mid_flight_reset");
            in_walk = false; axi_mon.reset();
            trace.log_row(cyc, true, "RST", dv::fmt_seq_id(0, true) + " |", "RESET");
            return;
        }
        std::string aerr = axi_mon.check_ar(dut->m_axi_arvalid, dut->m_axi_arready, dut->m_axi_araddr,
                                            dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst);
        if (!aerr.empty()) fail_msg(cyc, aerr);
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            if (dut->m_axi_arlen != 0 || dut->m_axi_arsize != 2 || dut->m_axi_arburst != 1)
                fail_msg(cyc, "Bad PTW AXI4 AR attrs");
            if (axi_ar_cnt < 2) ar_addrs[axi_ar_cnt] = dut->m_axi_araddr;
            axi_ar_cnt++;
        }

        int resp_pulses = dut->itlb_refill_valid + dut->itlb_page_fault + dut->itlb_access_fault +
                          dut->dtlb_refill_valid + dut->dtlb_page_fault + dut->dtlb_access_fault;
        if (resp_pulses > 1) fail_msg(cyc, "Multiple PTW response pulses simultaneous");

        if (!in_walk && !dut->ptw_busy) {
            bool valid_d = dut->dtlb_miss && !dut->sfence_abort;
            bool valid_i = dut->itlb_miss && !dut->itlb_abort && !dut->sfence_abort;
            if ((dut->dtlb_miss && dut->sfence_abort) || (dut->itlb_miss && (dut->itlb_abort || dut->sfence_abort)))
                cov.hit("abort/idle_ignored");
            if (valid_d || valid_i) {
                in_walk = true; seq_id++; axi_ar_cnt = 0;
                saw_sfence_abort = false; saw_itlb_abort = false;
                w_both_miss   = (dut->dtlb_miss && dut->itlb_miss);
                walk_is_dtlb  = valid_d;
                walk_is_store = dut->dtlb_is_store;
                w_va   = valid_d ? dut->dtlb_va : dut->itlb_va;
                w_satp = dut->satp; w_priv = dut->priv_mode;
                w_sum  = dut->mstatus_sum; w_mxr = dut->mstatus_mxr;
                w_mprv = dut->mstatus_mprv; w_mpp = dut->mstatus_mpp;
            }
            return;
        }

        if (in_walk) {
            if (dut->sfence_abort) saw_sfence_abort = true;
            if (!walk_is_dtlb && dut->itlb_abort) saw_itlb_abort = true;

            if (resp_pulses == 1 || (!dut->ptw_busy && (saw_sfence_abort || saw_itlb_abort))) {
                total++;
                auto exp = eval_sv32_golden(walk_is_dtlb, walk_is_store, w_va, w_satp,
                                            w_priv, w_sum, w_mxr, w_mprv, w_mpp, *pt_mem);
                if (w_both_miss) cov.hit("arb/dtlb_over_itlb");
                if (w_priv == PRIV_S) cov.hit("priv/mode_s");
                if (w_priv == PRIV_U) cov.hit("priv/mode_u");
                if (w_priv == PRIV_M && w_mprv && walk_is_dtlb) cov.hit("priv/mprv_active");
                if (w_sum) cov.hit("priv/sum_enabled");
                if (w_mxr) cov.hit("priv/mxr_enabled");

                bool ok = true;
                if (resp_pulses == 0) {
                    // Clean abort completion
                    if (!saw_sfence_abort && !saw_itlb_abort) { fail_msg(cyc, "Walk ended with no response or abort"); ok = false; }
                    cov.hit(saw_sfence_abort ? "abort/sfence_aborted" : "abort/itlb_aborted");
                } else {
                    bool got_ref = walk_is_dtlb ? dut->dtlb_refill_valid : dut->itlb_refill_valid;
                    bool got_pf  = walk_is_dtlb ? dut->dtlb_page_fault   : dut->itlb_page_fault;
                    bool got_af  = walk_is_dtlb ? dut->dtlb_access_fault : dut->itlb_access_fault;
                    if (exp.kind == PtwGolden::REFILL) {
                        if (!got_ref || dut->refill_vpn != exp.vpn || dut->refill_asid != exp.asid ||
                            dut->refill_ppn != exp.ppn || dut->refill_superpage != exp.super ||
                            dut->refill_global != exp.g || dut->refill_r != exp.r || dut->refill_w != exp.w ||
                            dut->refill_x != exp.x || dut->refill_u != exp.u || dut->refill_a != exp.a || dut->refill_d != exp.d) {
                            fail_msg(cyc, "Refill payload mismatch"); ok = false;
                        }
                        if (exp.super) cov.hit("walk/superpage_4mb_refill");
                        else if (!walk_is_dtlb) cov.hit("walk/itlb_4kb_refill");
                        else cov.hit(walk_is_store ? "walk/dtlb_st_4kb_refill" : "walk/dtlb_ld_4kb_refill");
                    } else if (exp.kind == PtwGolden::PAGE_FAULT) {
                        if (!got_pf) { fail_msg(cyc, "Expected PAGE_FAULT"); ok = false; }
                        cov.hit(walk_is_dtlb ? "fault/dtlb_page_fault" : "fault/itlb_page_fault");
                    } else if (exp.kind == PtwGolden::ACCESS_FAULT) {
                        if (!got_af) { fail_msg(cyc, "Expected ACCESS_FAULT"); ok = false; }
                        cov.hit(walk_is_dtlb ? "fault/dtlb_access_fault" : "fault/itlb_access_fault");
                        if (exp.exp_axi_n == 0) cov.hit("fault/satp_hi_immediate_af");
                    }
                    if (axi_ar_cnt != exp.exp_axi_n || (exp.exp_axi_n >= 1 && ar_addrs[0] != exp.l1_addr) ||
                        (exp.exp_axi_n == 2 && ar_addrs[1] != exp.l2_addr)) {
                        fail_msg(cyc, "AXI AR count/addr mismatch"); ok = false;
                    }
                }
                if (ok) {
                    pass++;
                    trace.log_row(cyc, false, "", dv::fmt_seq_id(seq_id, false) + " |",
                                  (walk_is_dtlb ? "D " : "I ") + dv::fmt_hex32(w_va) + " PASS");
                }
                in_walk = false;
            }
        }
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "verif/Memory/Sv32_PTW/Sv32_PTW.trace");
    dv::SimContext<VSv32_PTW_dv> sim(opt.vcd_trace, "Sv32_PTW_waveform.vcd");
    PtwGenerator gen; gen.generate(opt.seed, opt.len);

    std::map<uint32_t, std::pair<uint32_t, uint8_t>> pt_mem;
    Axi4ReadSlave32 axi(opt.seed, [&](uint32_t addr) -> uint32_t {
        auto it = pt_mem.find(addr); return (it != pt_mem.end()) ? it->second.first : 0U;
    });
    PtwMonitorChecker mc(opt.trace_file_path, opt.seed, &pt_mem);

    auto clear_inputs = [&]() {
        sim.dut->itlb_miss = 0; sim.dut->dtlb_miss = 0; sim.dut->dtlb_is_store = 0;
        sim.dut->itlb_abort = 0; sim.dut->sfence_abort = 0;
    };
    auto tick = [&](bool in_rst) {
        axi.drive_outputs(sim.dut.get(), in_rst);
        sim.dut->eval();
        mc.sample_before_posedge(sim.dut.get(), sim.cycle);
        if (!in_rst) axi.step_before_posedge(sim.dut.get());
        sim.tick();
    };

    sim.dut->reset = 1; clear_inputs();
    for (int i = 0; i < 3; ++i) tick(true);
    sim.dut->reset = 0;

    while (!gen.q.empty()) {
        PtwStim st = gen.q.front(); gen.q.pop();
        pt_mem.clear(); axi.clear_faults(); axi.arm(st.axi);
        uint32_t va = st.dtlb_miss ? st.dtlb_va : st.itlb_va;
        uint32_t l1_addr = ((st.satp & 0xFFFFFU) << 12) | (((va >> 22) & 0x3FFU) << 2);
        uint32_t l2_addr = (((st.l1_pte >> 10) & 0xFFFFFU) << 12) | (((va >> 12) & 0x3FFU) << 2);
        pt_mem[l1_addr] = {st.l1_pte, st.l1_rresp};
        pt_mem[l2_addr] = {st.l2_pte, st.l2_rresp};
        if (st.l1_rresp) axi.inject_rd_fault(st.l1_rresp, 0, l1_addr, 0xFFFFFFFFU, true);
        if (st.l2_rresp) axi.inject_rd_fault(st.l2_rresp, 0, l2_addr, 0xFFFFFFFFU, true);

        sim.dut->itlb_miss = st.itlb_miss; sim.dut->itlb_va = st.itlb_va;
        sim.dut->dtlb_miss = st.dtlb_miss; sim.dut->dtlb_va = st.dtlb_va;
        sim.dut->dtlb_is_store = st.dtlb_is_store;
        sim.dut->satp = st.satp; sim.dut->priv_mode = st.priv_mode;
        sim.dut->mstatus_sum = st.mstatus_sum; sim.dut->mstatus_mxr = st.mstatus_mxr;
        sim.dut->mstatus_mprv = st.mstatus_mprv; sim.dut->mstatus_mpp = st.mstatus_mpp;
        sim.dut->itlb_abort   = (st.abort_cycle == 0 && st.abort_is_itlb) ? 1 : 0;
        sim.dut->sfence_abort = (st.abort_cycle == 0 && st.abort_is_sfence) ? 1 : 0;
        tick(false);
        clear_inputs();
        if (st.abort_cycle == 0) continue;

        for (int c = 1; c < 120 && (mc.in_walk || sim.dut->ptw_busy); ++c) {
            if (st.mid_reset && c == 2) {
                sim.dut->reset = 1; axi.reset(); tick(true); tick(true); sim.dut->reset = 0; break;
            }
            if (st.mutate_mid && c == 2) { sim.dut->satp ^= 0x12345U; sim.dut->dtlb_va ^= 0xF000U; }
            sim.dut->itlb_abort   = (st.abort_cycle == c && st.abort_is_itlb) ? 1 : 0;
            sim.dut->sfence_abort = (st.abort_cycle == c && st.abort_is_sfence) ? 1 : 0;
            tick(false);
        }
        clear_inputs();
        if (mc.in_walk) tick(false); // catch final abort-idle cycle if needed
    }

    mc.trace.log_footer(opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    mc.cov.write_json(opt.cov_out_path, "Sv32_PTW", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail);
    dv::print_dv_summary("Sv32_PTW", opt.seed, sim.cycle, mc.total, mc.pass, mc.fail, opt.trace_file_path);
    return (mc.fail == 0 && mc.total > 0) ? 0 : 1;
}
