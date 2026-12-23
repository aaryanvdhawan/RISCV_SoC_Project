// ============================================================================
// Black-Box Verilator C++ Testbench: Sv32_PTW (Memory, 2-Way SMT Hart-Tagged)
// Strictly derived from docs/rtl_docs_db/Memory/Sv32_PTW.json.
// Layered Architecture:
//   1. Sv32_PTW_Generator  (directed 2-way SMT & Sv32 vectors + seeded random)
//   2. Sv32_PTW_Driver     (drives DUT pins + Axi4ReadSlave32 PTE memory BFM)
//   3. Sv32_PTW_InMonitor / Sv32_PTW_OutMonitor (passive const VSv32_PTW_dv*)
//   4. Sv32_PTW_Checker    (independent Sv32 Svade + 32-bit PA golden model)
// ============================================================================
#include "VSv32_PTW_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

using namespace dv::axi4;

static constexpr uint8_t PRIV_U = 0;
static constexpr uint8_t PRIV_S = 1;
static constexpr uint8_t PRIV_M = 3;

static uint32_t mk_pte(uint32_t ppn22, bool d, bool a, bool g, bool u, bool x, bool w, bool r, bool v = true) {
    return ((ppn22 & 0x3FFFFFU) << 10) | (uint32_t(d) << 7) | (uint32_t(a) << 6) |
           (uint32_t(g) << 5) | (uint32_t(u) << 4) | (uint32_t(x) << 3) |
           (uint32_t(w) << 2) | (uint32_t(r) << 1) | uint32_t(v);
}

static uint64_t pack_satp_h(uint32_t s0, uint32_t s1) {
    return static_cast<uint64_t>(s0) | (static_cast<uint64_t>(s1) << 32);
}

static uint8_t pack_2b_h(uint8_t h0, uint8_t h1) {
    return static_cast<uint8_t>((h0 & 0x3U) | ((h1 & 0x3U) << 2));
}

static uint8_t pack_1b_h(uint8_t h0, uint8_t h1) {
    return static_cast<uint8_t>((h0 & 0x1U) | ((h1 & 0x1U) << 1));
}

static uint32_t unpack_satp_h(uint64_t satp_h, uint8_t h) {
    return static_cast<uint32_t>((satp_h >> (h ? 32 : 0)) & 0xFFFFFFFFULL);
}

static uint8_t unpack_2b_h(uint8_t v, uint8_t h) {
    return static_cast<uint8_t>((v >> (h ? 2 : 0)) & 0x3U);
}

static uint8_t unpack_1b_h(uint8_t v, uint8_t h) {
    return static_cast<uint8_t>((v >> (h ? 1 : 0)) & 0x1U);
}

// ----------------------------------------------------------------------------
// 1. Stimulus & Transaction Types
// ----------------------------------------------------------------------------
enum class AbortKind : uint8_t { NONE = 0, ITLB = 1, DTLB = 2, SFENCE = 3 };

struct HartCtx {
    uint32_t satp = 0;
    uint8_t  priv = PRIV_S;
    uint8_t  sum  = 0;
    uint8_t  mxr  = 0;
    uint8_t  mprv = 0;
    uint8_t  mpp  = PRIV_S;
};

struct PtwStim {
    bool     itlb_miss = false;
    uint8_t  itlb_hart = 0;
    uint32_t itlb_va   = 0;

    bool     dtlb_miss     = false;
    uint8_t  dtlb_hart     = 0;
    uint32_t dtlb_va       = 0;
    bool     dtlb_is_store = false;

    HartCtx  hctx[2]{};

    // Page table words for the winning walk (L1 & L2)
    uint32_t l1_pte   = 0;
    uint32_t l2_pte   = 0;
    uint8_t  l1_rresp = 0;
    uint8_t  l2_rresp = 0;

    // Matching abort schedule (cycle 0 = PTW_IDLE, >=1 = cycles after launch)
    int       abort_cycle = -1;
    AbortKind abort_kind  = AbortKind::NONE;
    uint8_t   abort_hart  = 0; // which hart bit to pulse for abort_kind

    // Nuisance aborts (non-matching: sibling hart or cross-TLB)
    uint8_t idle_itlb_abort   = 0;
    uint8_t idle_dtlb_abort   = 0;
    uint8_t idle_sfence_abort = 0;

    uint8_t inflight_itlb_abort   = 0;
    uint8_t inflight_dtlb_abort   = 0;
    uint8_t inflight_sfence_abort = 0;

    bool            mutate_mid       = false;
    bool            mid_reset        = false;
    int             mid_reset_cycle  = 2;
    bool            back_to_back     = false; // launch next walk with zero idle gap
    uint8_t         idle_rresp_noise = 0;
    Axi4WaitProfile axi{};
    std::string     desc;
};

struct PtwInTx {
    uint64_t seq_id        = 0;
    uint64_t launch_cycle  = 0;
    bool     walk_is_dtlb  = false;
    bool     walk_is_store = false;
    uint8_t  walk_hart     = 0;
    uint32_t va            = 0;
    uint32_t satp          = 0;
    uint8_t  priv          = 0;
    uint8_t  sum           = 0;
    uint8_t  mxr           = 0;
    uint8_t  mprv          = 0;
    uint8_t  mpp           = 0;

    bool     both_miss             = false;
    bool     dtlb_aborted_fallback = false;
    bool     saw_idle_sibling_abt  = false;
    bool     saw_sib_abort_inflight = false;
    bool     saw_cross_tlb_abort   = false;

    bool     saw_sfence_abort      = false;
    bool     saw_itlb_abort        = false;
    bool     saw_dtlb_abort        = false;
    bool     saw_abort_on_resp     = false;

    int      axi_r_cnt             = 0;
    uint32_t r_data[2]{};
    uint8_t  r_resp[2]{};

    bool has_matching_abort() const {
        return saw_sfence_abort || (walk_is_dtlb ? saw_dtlb_abort : saw_itlb_abort);
    }
};

struct PtwOutTx {
    uint64_t seq_id          = 0;
    uint64_t complete_cycle  = 0;
    bool     aborted         = false;
    bool     itlb_refill     = false;
    bool     itlb_pf         = false;
    bool     itlb_af         = false;
    bool     dtlb_refill     = false;
    bool     dtlb_pf         = false;
    bool     dtlb_af         = false;
    uint8_t  resp_hart       = 0;
    uint32_t refill_vpn      = 0;
    uint16_t refill_asid     = 0;
    uint32_t refill_ppn      = 0;
    bool     refill_super    = false;
    bool     refill_g        = false;
    bool     refill_r        = false;
    bool     refill_w        = false;
    bool     refill_x        = false;
    bool     refill_u        = false;
    bool     refill_a        = false;
    bool     refill_d        = false;
    int      axi_ar_cnt      = 0;
    uint32_t ar_addrs[2]{};
};

// ----------------------------------------------------------------------------
// 2. Spec-Derived Sv32 Golden Reference Model (Priv Spec v1.12 Svade + 32b PA)
// ----------------------------------------------------------------------------
struct PtwGolden {
    enum Kind { NONE, REFILL, PAGE_FAULT, ACCESS_FAULT } kind = NONE;
    bool     is_dtlb = false;
    uint8_t  hart    = 0;
    bool     super = false, g = false, r = false, w = false, x = false, u = false, a = false, d = false;
    uint32_t vpn = 0, asid = 0, ppn = 0;
    uint32_t l1_addr = 0, l2_addr = 0;
    int      exp_axi_n = 0;
};

static PtwGolden eval_sv32_golden(const PtwInTx& in) {
    PtwGolden g{};
    g.is_dtlb = in.walk_is_dtlb;
    g.hart    = in.walk_hart;
    g.vpn     = (in.va >> 12) & 0xFFFFFU;
    g.asid    = (in.satp >> 22) & 0x1FFU;

    uint8_t eff_priv = (in.walk_is_dtlb && in.priv == PRIV_M && in.mprv) ? in.mpp : in.priv;

    // 32-bit PA subset: sel_satp[21:20] != 0 -> immediate Access Fault (0 AXI fetches)
    if (((in.satp >> 20) & 0x3U) != 0) {
        g.kind      = PtwGolden::ACCESS_FAULT;
        g.exp_axi_n = 0;
        return g;
    }

    uint32_t vpn1 = (in.va >> 22) & 0x3FFU;
    uint32_t vpn0 = (in.va >> 12) & 0x3FFU;
    g.l1_addr     = ((in.satp & 0xFFFFFU) << 12) | (vpn1 << 2);
    g.exp_axi_n   = 1;

    if (in.axi_r_cnt < 1) {
        g.kind = PtwGolden::NONE;
        return g;
    }

    uint32_t pte1 = in.r_data[0];
    uint8_t  rsp1 = in.r_resp[0];
    if (rsp1 != 0) {
        g.kind = PtwGolden::ACCESS_FAULT;
        return g;
    }

    auto check_leaf = [&](uint32_t pte, bool is_super) {
        bool V = (pte >> 0) & 1U;
        bool R = (pte >> 1) & 1U;
        bool W = (pte >> 2) & 1U;
        bool X = (pte >> 3) & 1U;
        bool U = (pte >> 4) & 1U;
        bool G = (pte >> 5) & 1U;
        bool A = (pte >> 6) & 1U;
        bool D = (pte >> 7) & 1U;

        if (!V || (W && !R)) {
            g.kind = PtwGolden::PAGE_FAULT;
            return;
        }
        // 4 MB superpage alignment check: PPN[0] (pte[19:10]) must be 0
        if (is_super && (((pte >> 10) & 0x3FFU) != 0)) {
            g.kind = PtwGolden::PAGE_FAULT;
            return;
        }
        // 32-bit PA subset: PPN[21:20] (pte[31:30]) must be 0
        if (((pte >> 30) & 0x3U) != 0) {
            g.kind = PtwGolden::ACCESS_FAULT;
            return;
        }
        // Privilege & Svade permission check
        bool priv_ok = in.walk_is_dtlb
                           ? ((eff_priv == PRIV_U) ? U : (!U || (in.sum != 0)))
                           : ((eff_priv == PRIV_U) ? U : !U);
        bool perm_ok = !in.walk_is_dtlb
                           ? (X && A && priv_ok)
                           : (in.walk_is_store ? (W && A && D && priv_ok)
                                               : ((R || ((in.mxr != 0) && X)) && A && priv_ok));
        if (!perm_ok) {
            g.kind = PtwGolden::PAGE_FAULT;
            return;
        }
        g.kind  = PtwGolden::REFILL;
        g.super = is_super;
        g.ppn   = (pte >> 10) & 0xFFFFFU;
        g.g = G; g.r = R; g.w = W; g.x = X; g.u = U; g.a = A; g.d = D;
    };

    bool v1 = (pte1 >> 0) & 1U;
    bool r1 = (pte1 >> 1) & 1U;
    bool w1 = (pte1 >> 2) & 1U;
    bool x1 = (pte1 >> 3) & 1U;
    if (!v1 || (w1 && !r1)) {
        g.kind = PtwGolden::PAGE_FAULT;
        return g;
    }
    if (r1 || x1) {
        check_leaf(pte1, true);
        return g;
    }

    // Non-leaf L1 pointer: reserved D(7), A(6), U(4) must be 0; PPN[21:20] must be 0
    if ((pte1 & 0xD0U) != 0) {
        g.kind = PtwGolden::PAGE_FAULT;
        return g;
    }
    if (((pte1 >> 30) & 0x3U) != 0) {
        g.kind = PtwGolden::ACCESS_FAULT;
        return g;
    }

    g.l2_addr   = (((pte1 >> 10) & 0xFFFFFU) << 12) | (vpn0 << 2);
    g.exp_axi_n = 2;

    if (in.axi_r_cnt < 2) {
        g.kind = PtwGolden::NONE;
        return g;
    }

    uint32_t pte2 = in.r_data[1];
    uint8_t  rsp2 = in.r_resp[1];
    if (rsp2 != 0) {
        g.kind = PtwGolden::ACCESS_FAULT;
        return g;
    }

    bool v2 = (pte2 >> 0) & 1U;
    bool r2 = (pte2 >> 1) & 1U;
    bool w2 = (pte2 >> 2) & 1U;
    bool x2 = (pte2 >> 3) & 1U;
    if (!v2 || (!r2 && !x2) || (w2 && !r2)) {
        g.kind = PtwGolden::PAGE_FAULT;
        return g;
    }
    check_leaf(pte2, false);
    return g;
}

// ----------------------------------------------------------------------------
// 3. Generator (Directed 2-Way SMT / Sv32 Suite + Seeded Constrained-Random)
// ----------------------------------------------------------------------------
class Sv32_PTW_Generator {
public:
    std::queue<PtwStim> q;

    static PtwStim make_base(uint8_t h, bool is_dtlb, bool is_store, uint32_t va,
                             uint8_t priv = PRIV_S, uint32_t asid = 5, const std::string& desc = "") {
        PtwStim s{};
        s.dtlb_miss     = is_dtlb;
        s.dtlb_hart     = h;
        s.dtlb_va       = va;
        s.dtlb_is_store = is_store;
        s.itlb_miss     = !is_dtlb;
        s.itlb_hart     = h;
        s.itlb_va       = va;
        s.desc          = desc;

        uint32_t root_ppn = h ? 0x80110U : 0x80010U;
        uint32_t l2_ppn   = h ? 0x80120U : 0x80020U;
        uint32_t leaf_ppn = h ? 0x80130U : 0x80030U;

        s.hctx[h].satp = (1U << 31) | ((asid & 0x1FFU) << 22) | root_ppn;
        s.hctx[h].priv = priv;
        s.hctx[h].sum  = 0;
        s.hctx[h].mxr  = 0;
        s.hctx[h].mprv = 0;
        s.hctx[h].mpp  = PRIV_S;

        // Populate sibling hart with adversarial contrasting context by default
        uint8_t sib = h ^ 1U;
        s.hctx[sib].satp = (1U << 31) | (((asid ^ 0x155U) & 0x1FFU) << 22) | (3U << 20) | (sib ? 0x80510U : 0x80410U);
        s.hctx[sib].priv = (priv == PRIV_U) ? PRIV_S : PRIV_U;
        s.hctx[sib].sum  = 1;
        s.hctx[sib].mxr  = 1;
        s.hctx[sib].mprv = 1;
        s.hctx[sib].mpp  = (priv == PRIV_U) ? PRIV_S : PRIV_U;

        s.l1_pte = mk_pte(l2_ppn, false, false, false, false, false, false, false, true);
        s.l2_pte = mk_pte(leaf_ppn, true, true, false, (priv == PRIV_U), true, true, true, true);
        return s;
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // --- A. Valid 4 KB walks for BOTH harts (I-TLB, D-TLB load/store, S & U, G=0/1) ---
        for (uint8_t h = 0; h < 2; ++h) {
            uint32_t base_va = h ? 0x10400000U : 0x00400000U;
            q.push(make_base(h, false, false, base_va + 0x1000U, PRIV_S, 5 + h, "4KB I-TLB S"));
            q.push(make_base(h, true,  false, base_va + 0x2000U, PRIV_S, 6 + h, "4KB D-TLB LD S"));
            q.push(make_base(h, true,  true,  base_va + 0x3000U, PRIV_S, 7 + h, "4KB D-TLB ST S"));
            q.push(make_base(h, false, false, base_va + 0x4000U, PRIV_U, 8 + h, "4KB I-TLB U"));
            q.push(make_base(h, true,  true,  base_va + 0x5000U, PRIV_U, 9 + h, "4KB D-TLB ST U"));
            // D=0, A=1 valid for load and fetch
            {
                auto s = make_base(h, true, false, base_va + 0x6000U, PRIV_S, 10 + h, "4KB LD D=0 A=1 G=1");
                s.l2_pte = mk_pte(0x80230U + h, false, true, true, false, false, false, true, true);
                q.push(s);
            }
            {
                auto s = make_base(h, false, false, base_va + 0x7000U, PRIV_S, 11 + h, "4KB Fetch D=0 A=1");
                s.l2_pte = mk_pte(0x80232U + h, false, true, true, false, true, false, false, true);
                q.push(s);
            }
        }

        // --- B. 4 MB Superpage valid & misaligned for BOTH harts ---
        for (uint8_t h = 0; h < 2; ++h) {
            {
                auto s = make_base(h, true, false, (h ? 0x10805000U : 0x00805000U), PRIV_S, 20 + h, "4MB Superpage LD");
                s.l1_pte = mk_pte(0x80400U + (uint32_t(h) << 10), true, true, true, false, true, true, true, true);
                q.push(s);
            }
            {
                auto s = make_base(h, false, false, (h ? 0x10C09000U : 0x00C09000U), PRIV_U, 22 + h, "4MB Superpage Fetch U");
                s.l1_pte = mk_pte(0x80800U + (uint32_t(h) << 10), false, true, false, true, true, false, true, true);
                q.push(s);
            }
            {
                // Misaligned superpage (PPN[0] != 0)
                auto s = make_base(h, true, false, (h ? 0x11001000U : 0x01001000U), PRIV_S, 24 + h, "4MB Misaligned PF");
                s.l1_pte = mk_pte(0x80401U + (uint32_t(h) << 10), true, true, false, false, true, true, true, true);
                q.push(s);
            }
            {
                // 4MB Superpage store D=0 -> Svade PF
                auto s = make_base(h, true, true, (h ? 0x11401000U : 0x01401000U), PRIV_S, 25 + h, "4MB ST D=0 PF");
                s.l1_pte = mk_pte(0x80400U + (uint32_t(h) << 10), false, true, false, false, false, true, true, true);
                q.push(s);
            }
        }

        // --- C. Per-Hart Privilege & mstatus (SUM, MXR, MPRV/MPP) Isolation ---
        for (uint8_t h = 0; h < 2; ++h) {
            uint8_t sib = h ^ 1U;
            // SUM=1 allows S-mode data access to U=1 (sibling has SUM=0)
            {
                auto s = make_base(h, true, false, 0x02001000U + h * 0x10000U, PRIV_S, 30 + h, "SUM=1 S->U LD OK");
                s.hctx[h].sum = 1; s.hctx[sib].sum = 0;
                s.l2_pte = mk_pte(0x80040U + h, true, true, false, true, false, false, true, true);
                q.push(s);
            }
            // SUM=0 faults S-mode data access to U=1 (sibling has SUM=1!)
            {
                auto s = make_base(h, true, false, 0x02002000U + h * 0x10000U, PRIV_S, 30 + h, "SUM=0 S->U LD PF (sib SUM=1)");
                s.hctx[h].sum = 0; s.hctx[sib].sum = 1;
                s.l2_pte = mk_pte(0x80042U + h, true, true, false, true, false, false, true, true);
                q.push(s);
            }
            // SUM=1 NEVER allows S-mode instruction fetch on U=1
            {
                auto s = make_base(h, false, false, 0x02003000U + h * 0x10000U, PRIV_S, 30 + h, "SUM=1 S->U Fetch PF");
                s.hctx[h].sum = 1; s.hctx[sib].priv = PRIV_U;
                s.l2_pte = mk_pte(0x80044U + h, true, true, false, true, true, false, true, true);
                q.push(s);
            }
            // MXR=1 allows D-TLB load on X=1,R=0 (sibling has MXR=0)
            {
                auto s = make_base(h, true, false, 0x02004000U + h * 0x10000U, PRIV_S, 30 + h, "MXR=1 X-only LD OK");
                s.hctx[h].mxr = 1; s.hctx[sib].mxr = 0;
                s.l2_pte = mk_pte(0x80046U + h, true, true, false, false, true, false, false, true);
                q.push(s);
            }
            // MXR=0 faults D-TLB load on X=1,R=0 (sibling has MXR=1!)
            {
                auto s = make_base(h, true, false, 0x02005000U + h * 0x10000U, PRIV_S, 30 + h, "MXR=0 X-only LD PF (sib MXR=1)");
                s.hctx[h].mxr = 0; s.hctx[sib].mxr = 1;
                s.l2_pte = mk_pte(0x80048U + h, true, true, false, false, true, false, false, true);
                q.push(s);
            }
            // MXR=1 does NOT allow D-TLB store on X=1,R=0,W=0
            {
                auto s = make_base(h, true, true, 0x02006000U + h * 0x10000U, PRIV_S, 30 + h, "MXR=1 X-only ST PF");
                s.hctx[h].mxr = 1;
                s.l2_pte = mk_pte(0x8004AU + h, true, true, false, false, true, false, false, true);
                q.push(s);
            }
            // MPRV=1, MPP=U in M-mode applies to D-TLB (sibling has MPRV=0, MPP=S)
            {
                auto s = make_base(h, true, false, 0x02007000U + h * 0x10000U, PRIV_M, 30 + h, "MPRV=1 MPP=U D-TLB OK");
                s.hctx[h].mprv = 1; s.hctx[h].mpp = PRIV_U;
                s.hctx[sib].mprv = 0; s.hctx[sib].mpp = PRIV_S;
                s.l2_pte = mk_pte(0x8004CU + h, true, true, false, true, false, false, true, true);
                q.push(s);
            }
            // MPRV=1, MPP=U in M-mode faults U=0 page on D-TLB
            {
                auto s = make_base(h, true, false, 0x02008000U + h * 0x10000U, PRIV_M, 30 + h, "MPRV=1 MPP=U U=0 PF");
                s.hctx[h].mprv = 1; s.hctx[h].mpp = PRIV_U; s.hctx[h].sum = 1;
                s.l2_pte = mk_pte(0x8004EU + h, true, true, false, false, false, false, true, true);
                q.push(s);
            }
            // U-mode accessing U=0 -> PF even with SUM=1
            {
                auto s = make_base(h, true, false, 0x02009000U + h * 0x10000U, PRIV_U, 30 + h, "U-mode U=0 PF");
                s.hctx[h].sum = 1;
                s.l2_pte = mk_pte(0x80050U + h, true, true, false, false, true, true, true, true);
                q.push(s);
            }
        }

        // --- D. Svade A/D, Invalid V/W&!R, Non-Leaf Reserved D/A/U, Non-Leaf G=1, Non-Leaf at L2 ---
        { auto s = make_base(0, true,  true,  0x03001000U, PRIV_S, 40, "Svade D=0 ST PF"); s.l2_pte = mk_pte(0x80060U, 0,1,0,0, 0,1,1, 1); q.push(s); }
        { auto s = make_base(1, false, false, 0x03002000U, PRIV_S, 41, "Svade A=0 Fetch PF"); s.l2_pte = mk_pte(0x80061U, 0,0,0,0, 1,0,1, 1); q.push(s); }
        { auto s = make_base(0, true,  false, 0x03003000U, PRIV_S, 42, "L1 V=0 PF"); s.l1_pte = 0; q.push(s); }
        { auto s = make_base(1, true,  false, 0x03004000U, PRIV_S, 43, "L2 V=0 PF"); s.l2_pte = 0; q.push(s); }
        { auto s = make_base(0, true,  false, 0x03005000U, PRIV_S, 44, "L1 W=1 R=0 PF"); s.l1_pte = mk_pte(0x80400U, 1,1,0,0, 0,1,0, 1); q.push(s); }
        { auto s = make_base(1, true,  false, 0x03006000U, PRIV_S, 45, "L2 W=1 R=0 X=1 PF"); s.l2_pte = mk_pte(0x80062U, 1,1,0,0, 1,1,0, 1); q.push(s); }
        { auto s = make_base(0, true,  false, 0x03007000U, PRIV_S, 46, "L1 ptr D=1 PF"); s.l1_pte = mk_pte(0x80020U, 1,0,0,0, 0,0,0, 1); q.push(s); }
        { auto s = make_base(1, true,  false, 0x03008000U, PRIV_S, 47, "L1 ptr A=1 PF"); s.l1_pte = mk_pte(0x80120U, 0,1,0,0, 0,0,0, 1); q.push(s); }
        { auto s = make_base(0, false, false, 0x03009000U, PRIV_S, 48, "L1 ptr U=1 PF"); s.l1_pte = mk_pte(0x80020U, 0,0,0,1, 0,0,0, 1); q.push(s); }
        { auto s = make_base(1, true,  false, 0x0300A000U, PRIV_S, 49, "L1 ptr G=1 valid ptr"); s.l1_pte = mk_pte(0x80120U, 0,0,1,0, 0,0,0, 1); q.push(s); }
        { auto s = make_base(0, true,  false, 0x0300B000U, PRIV_S, 50, "L2 non-leaf PF"); s.l2_pte = mk_pte(0x80070U, 0,0,0,0, 0,0,0, 1); q.push(s); }

        // --- E. 32-Bit PA Subset & AXI rresp Access Faults (Both Harts) ---
        for (uint8_t h = 0; h < 2; ++h) {
            uint8_t sib = h ^ 1U;
            // Immediate AF on sel_satp[21:20]!=0 while sibling satp[21:20]==0
            {
                auto s = make_base(h, true, false, 0x04001000U + h * 0x10000U, PRIV_S, 60 + h, "satp[21:20]!=0 D-TLB AF");
                s.hctx[h].satp   |= (uint32_t(h + 1) << 20);
                s.hctx[sib].satp &= ~(3U << 20);
                q.push(s);
            }
            {
                auto s = make_base(h, false, false, 0x04002000U + h * 0x10000U, PRIV_S, 60 + h, "satp[21:20]!=0 I-TLB AF");
                s.hctx[h].satp   |= (3U << 20);
                s.hctx[sib].satp &= ~(3U << 20);
                q.push(s);
            }
            // L1 pointer PPN[21:20] != 0
            {
                auto s = make_base(h, true, false, 0x04003000U + h * 0x10000U, PRIV_S, 60 + h, "L1 ptr PPN[21:20]!=0 AF");
                s.l1_pte = mk_pte(0x180020U, 0,0,0,0, 0,0,0, 1);
                q.push(s);
            }
            // L1 superpage PPN[21:20] != 0
            {
                auto s = make_base(h, false, false, 0x04004000U + h * 0x10000U, PRIV_S, 60 + h, "L1 super PPN[21:20]!=0 AF");
                s.l1_pte = mk_pte(0x280400U, 1,1,0,0, 1,1,1, 1);
                q.push(s);
            }
            // L2 leaf PPN[21:20] != 0
            {
                auto s = make_base(h, true, false, 0x04005000U + h * 0x10000U, PRIV_S, 60 + h, "L2 leaf PPN[21:20]!=0 AF");
                s.l2_pte = mk_pte(0x380030U, 1,1,0,0, 1,1,1, 1);
                q.push(s);
            }
            // AXI rresp != OKAY (EXOKAY=1, SLVERR=2, DECERR=3) at L1 & L2
            {
                auto s = make_base(h, true, false, 0x04006000U + h * 0x10000U, PRIV_S, 60 + h, "L1 AXI SLVERR AF");
                s.l1_rresp = 2; q.push(s);
            }
            {
                auto s = make_base(h, false, false, 0x04007000U + h * 0x10000U, PRIV_S, 60 + h, "L2 AXI DECERR AF");
                s.l2_rresp = 3; q.push(s);
            }
            {
                auto s = make_base(h, true, false, 0x04008000U + h * 0x10000U, PRIV_S, 60 + h, "L1 AXI EXOKAY AF");
                s.l1_rresp = 1; q.push(s);
            }
            // Idle AXI rresp noise must NOT cause spurious AF
            {
                auto s = make_base(h, true, false, 0x04009000U + h * 0x10000U, PRIV_S, 60 + h, "Idle rresp noise OK");
                s.idle_rresp_noise = 3; s.axi = {AXI_FIXED, 2, 2};
                q.push(s);
            }
        }

        // --- F. 2-Way SMT Arbitration (D > I across same & different harts + Abort-Gated Fallback) ---
        for (uint8_t hd = 0; hd < 2; ++hd) {
            for (uint8_t hi = 0; hi < 2; ++hi) {
                auto s = make_base(hd, true, false, 0x05001000U + (hd * 2 + hi) * 0x1000U, PRIV_S, 70 + hd, "Arb D>I");
                s.itlb_miss = true; s.itlb_hart = hi; s.itlb_va = 0x06000000U + hi * 0x1000U;
                q.push(s);
            }
        }
        // Abort-gated fallback: D-TLB miss aborted by dtlb_abort[hd] or sfence_abort[hd] -> I-TLB on hi wins!
        for (uint8_t hi = 0; hi < 2; ++hi) {
            uint8_t hd = hi ^ 1U;
            {
                auto s = make_base(hi, false, false, 0x05010000U + hi * 0x1000U, PRIV_S, 75 + hi, "Arb D-aborted(dtlb) -> I wins");
                s.dtlb_miss = true; s.dtlb_hart = hd; s.dtlb_va = 0x06010000U;
                s.idle_dtlb_abort = static_cast<uint8_t>(1U << hd);
                q.push(s);
            }
            {
                auto s = make_base(hi, false, false, 0x05012000U + hi * 0x1000U, PRIV_S, 75 + hi, "Arb D-aborted(sfence) -> I wins");
                s.dtlb_miss = true; s.dtlb_hart = hd; s.dtlb_va = 0x06012000U;
                s.idle_sfence_abort = static_cast<uint8_t>(1U << hd);
                q.push(s);
            }
            // Same hart: dtlb_abort[hi] blocks D-TLB on hi, so I-TLB on SAME hart hi wins!
            {
                auto s = make_base(hi, false, false, 0x05014000U + hi * 0x1000U, PRIV_S, 75 + hi, "Arb same-hart dtlb_abort -> I wins");
                s.dtlb_miss = true; s.dtlb_hart = hi; s.dtlb_va = 0x06014000U;
                s.idle_dtlb_abort = static_cast<uint8_t>(1U << hi);
                q.push(s);
            }
        }

        // --- G. Idle-Ignored Aborts & Idle Non-Blocking Sibling/Cross-TLB Aborts ---
        for (uint8_t h = 0; h < 2; ++h) {
            uint8_t sib = h ^ 1U;
            // Idle ignored
            { auto s = make_base(h, false, false, 0x07001000U, PRIV_S, 80, "Idle I itlb_abort[h]"); s.abort_cycle = 0; s.abort_kind = AbortKind::ITLB; s.abort_hart = h; q.push(s); }
            { auto s = make_base(h, true,  false, 0x07002000U, PRIV_S, 80, "Idle D dtlb_abort[h]"); s.abort_cycle = 0; s.abort_kind = AbortKind::DTLB; s.abort_hart = h; q.push(s); }
            { auto s = make_base(h, true,  false, 0x07003000U, PRIV_S, 80, "Idle D sfence_abort[h]"); s.abort_cycle = 0; s.abort_kind = AbortKind::SFENCE; s.abort_hart = h; q.push(s); }
            { auto s = make_base(h, false, false, 0x07004000U, PRIV_S, 80, "Idle I sfence_abort[h]"); s.abort_cycle = 0; s.abort_kind = AbortKind::SFENCE; s.abort_hart = h; q.push(s); }
            // Idle non-blocking: sibling aborts + cross-TLB abort on same hart -> MUST STILL LAUNCH!
            {
                auto s = make_base(h, true, false, 0x07005000U + h * 0x1000U, PRIV_S, 81 + h, "Idle D launch w/ sib+itlb aborts");
                s.idle_sfence_abort = static_cast<uint8_t>(1U << sib);
                s.idle_dtlb_abort   = static_cast<uint8_t>(1U << sib);
                s.idle_itlb_abort   = 0x3U; // both harts!
                q.push(s);
            }
            {
                auto s = make_base(h, false, false, 0x07007000U + h * 0x1000U, PRIV_S, 81 + h, "Idle I launch w/ sib+dtlb aborts");
                s.idle_sfence_abort = static_cast<uint8_t>(1U << sib);
                s.idle_itlb_abort   = static_cast<uint8_t>(1U << sib);
                s.idle_dtlb_abort   = 0x3U; // both harts!
                q.push(s);
            }
        }

        // --- H. In-Flight Matching Aborts Across ALL FSM States (PTW_L1_AR .. PTW_RESP) ---
        // With AXI_FIXED(1,1): L1_AR=1..2, L1_R=3..4, CHECK_L1=5, L2_AR=6..7, L2_R=8..9, CHECK_L2=10, RESP=11
        for (int ac : {1, 3, 5, 6, 8, 10, 11}) {
            uint8_t h = static_cast<uint8_t>(ac & 1);
            {
                auto s = make_base(h, false, false, 0x08000000U + ac * 0x1000U, PRIV_S, 90, "Inflight I itlb_abort");
                s.abort_cycle = ac; s.abort_kind = AbortKind::ITLB; s.abort_hart = h;
                s.axi = {AXI_FIXED, 1, 1};
                q.push(s);
            }
            {
                auto s = make_base(h ^ 1U, true, false, 0x08020000U + ac * 0x1000U, PRIV_S, 91, "Inflight D dtlb_abort");
                s.abort_cycle = ac; s.abort_kind = AbortKind::DTLB; s.abort_hart = h ^ 1U;
                s.axi = {AXI_FIXED, 1, 1};
                q.push(s);
            }
            {
                auto s = make_base(h, (ac % 2 == 0), false, 0x08040000U + ac * 0x1000U, PRIV_S, 92, "Inflight sfence_abort");
                s.abort_cycle = ac; s.abort_kind = AbortKind::SFENCE; s.abort_hart = h;
                s.axi = {AXI_FIXED, 1, 1};
                q.push(s);
            }
        }
        // Same-cycle PTW_RESP abort suppression on immediate satp[21:20]!=0 Access Fault!
        for (uint8_t h = 0; h < 2; ++h) {
            auto s = make_base(h, true, false, 0x08080000U + h * 0x1000U, PRIV_S, 93, "Immediate AF PTW_RESP abort");
            s.hctx[h].satp |= (1U << 20);
            s.abort_cycle = 1; // cycle 1 is PTW_RESP for immediate AF!
            s.abort_kind  = (h == 0) ? AbortKind::DTLB : AbortKind::SFENCE;
            s.abort_hart  = h;
            q.push(s);
        }

        // --- I. Sibling-Hart & Cross-TLB In-Flight Abort Isolation (MUST NOT Abort!) ---
        for (uint8_t h = 0; h < 2; ++h) {
            uint8_t sib = h ^ 1U;
            // D-TLB walk for hart h: assert ALL sibling aborts + same-hart itlb_abort every cycle!
            {
                auto s = make_base(h, true, true, 0x09001000U + h * 0x1000U, PRIV_S, 100 + h, "D-TLB immune to sib+itlb aborts");
                s.inflight_sfence_abort = static_cast<uint8_t>(1U << sib);
                s.inflight_dtlb_abort   = static_cast<uint8_t>(1U << sib);
                s.inflight_itlb_abort   = 0x3U;
                s.axi = {AXI_FIXED, 1, 1};
                q.push(s);
            }
            // I-TLB walk for hart h: assert ALL sibling aborts + same-hart dtlb_abort every cycle!
            {
                auto s = make_base(h, false, false, 0x09003000U + h * 0x1000U, PRIV_S, 102 + h, "I-TLB immune to sib+dtlb aborts");
                s.inflight_sfence_abort = static_cast<uint8_t>(1U << sib);
                s.inflight_itlb_abort   = static_cast<uint8_t>(1U << sib);
                s.inflight_dtlb_abort   = 0x3U;
                s.axi = {AXI_FIXED, 1, 1};
                q.push(s);
            }
        }

        // --- J. Mid-Flight Input Mutation, Back-to-Back Hart Alternation & Mid-Flight Reset ---
        for (uint8_t h = 0; h < 2; ++h) {
            auto s = make_base(h, true, false, 0x0A001000U + h * 0x1000U, PRIV_S, 110 + h, "Mid-flight mutate");
            s.mutate_mid = true; s.axi = {AXI_FIXED, 1, 1};
            q.push(s);
        }
        for (int i = 0; i < 4; ++i) {
            uint8_t h = static_cast<uint8_t>(i & 1);
            auto s = make_base(h, (i % 2 == 0), (i == 2), 0x0A010000U + i * 0x1000U, PRIV_S, 115 + i, "Back-to-back SMT");
            s.back_to_back = true;
            q.push(s);
        }
        {
            auto s = make_base(0, true, false, 0x0A020000U, PRIV_S, 120, "Mid-reset L1 hart 0");
            s.mid_reset = true; s.mid_reset_cycle = 2; s.axi = {AXI_FIXED, 2, 2};
            q.push(s);
        }
        {
            auto s = make_base(1, false, false, 0x0A021000U, PRIV_U, 121, "Mid-reset L2 hart 1");
            s.mid_reset = true; s.mid_reset_cycle = 6; s.axi = {AXI_FIXED, 1, 1};
            q.push(s);
        }

        // --- K. Seeded Constrained-Random 2-Way SMT Walks ---
        uint64_t n = rng.pick_test_length(140, 220, len_override);
        for (uint64_t i = 0; i < n; ++i) {
            uint8_t h     = static_cast<uint8_t>(rng.u32() & 1U);
            uint8_t sib   = h ^ 1U;
            bool    is_d  = (rng.u32() % 3U != 0U);
            bool    is_st = is_d && ((rng.u32() & 1U) != 0U);
            uint8_t priv  = (rng.u32() % 10U == 0U) ? PRIV_M : ((rng.u32() & 1U) ? PRIV_S : PRIV_U);
            uint32_t va   = rng.u32() & 0xFFFFF000U;
            auto s = make_base(h, is_d, is_st, va, priv, rng.u32() & 0x1FFU, "Rand SMT");

            // Randomize active hart CSRs
            s.hctx[h].sum  = rng.u32() & 1U;
            s.hctx[h].mxr  = rng.u32() & 1U;
            s.hctx[h].mprv = (priv == PRIV_M) ? 1 : (rng.u32() & 1U);
            s.hctx[h].mpp  = (rng.u32() & 1U) ? PRIV_S : PRIV_U;

            // Randomize sibling hart CSRs independently (including occasional high satp PPN bits)
            s.hctx[sib].satp = (1U << 31) | ((rng.u32() & 0x1FFU) << 22) |
                               ((rng.u32() % 3 == 0 ? (rng.u32() & 3U) : 0U) << 20) |
                               (0x80500U + (rng.u32() & 0xFFU));
            s.hctx[sib].priv = (rng.u32() % 3 == 0) ? PRIV_M : ((rng.u32() & 1U) ? PRIV_S : PRIV_U);
            s.hctx[sib].sum  = rng.u32() & 1U;
            s.hctx[sib].mxr  = rng.u32() & 1U;
            s.hctx[sib].mprv = rng.u32() & 1U;
            s.hctx[sib].mpp  = (rng.u32() & 1U) ? PRIV_S : PRIV_U;

            // Occasional simultaneous D+I contention
            if (is_d && (rng.u32() % 4U == 0U)) {
                s.itlb_miss = true;
                s.itlb_hart = static_cast<uint8_t>(rng.u32() & 1U);
                s.itlb_va   = rng.u32() & 0xFFFFF000U;
            } else if (!is_d && (rng.u32() % 6U == 0U)) {
                // Abort-gated fallback: D-TLB miss present on sibling hart but aborted!
                s.dtlb_miss = true;
                s.dtlb_hart = sib;
                s.dtlb_va   = rng.u32() & 0xFFFFF000U;
                if (rng.u32() & 1U) s.idle_dtlb_abort   |= static_cast<uint8_t>(1U << sib);
                else                s.idle_sfence_abort |= static_cast<uint8_t>(1U << sib);
            }

            // Occasional sibling & cross-TLB nuisance aborts during walk
            if (rng.u32() % 3U == 0U) {
                if (rng.u32() & 1U) s.inflight_sfence_abort |= static_cast<uint8_t>(1U << sib);
                if (rng.u32() & 1U) s.inflight_itlb_abort   |= static_cast<uint8_t>(1U << sib);
                if (rng.u32() & 1U) s.inflight_dtlb_abort   |= static_cast<uint8_t>(1U << sib);
                if (rng.u32() & 1U) {
                    if (is_d) s.inflight_itlb_abort |= static_cast<uint8_t>(1U << h);
                    else      s.inflight_dtlb_abort |= static_cast<uint8_t>(1U << h);
                }
            }

            s.axi.mode         = (rng.u32() & 1U) ? AXI_RAND_BP : AXI_FAST;
            s.idle_rresp_noise = static_cast<uint8_t>(rng.u32() & 3U);
            s.mutate_mid       = (rng.u32() % 8U == 0U);
            s.back_to_back     = (rng.u32() % 3U == 0U);

            uint32_t kind = rng.u32() % 100U;
            uint8_t eff_p = (is_d && priv == PRIV_M && s.hctx[h].mprv) ? s.hctx[h].mpp : priv;
            bool u_ok = (eff_p == PRIV_U);

            if (kind < 35U) {
                // Valid 4 KB leaf
                s.l2_pte = mk_pte(0x80200U + (rng.u32() & 0xFFU), 1, 1, rng.u32() & 1U, u_ok, 1, 1, 1, 1);
            } else if (kind < 50U) {
                // Valid 4 MB superpage leaf
                s.l1_pte = mk_pte(0x80400U + ((rng.u32() & 0x1FU) << 10), 1, 1, rng.u32() & 1U, u_ok, 1, 1, 1, 1);
            } else if (kind < 70U) {
                // Random L1/L2 PTEs (permissions, A/D, structural faults)
                if (rng.u32() % 4U == 0U) {
                    s.l1_pte = mk_pte(0x80400U + (rng.u32() & 0x3U), rng.u32() & 1U, rng.u32() & 1U,
                                      rng.u32() & 1U, rng.u32() & 1U, rng.u32() & 1U, rng.u32() & 1U,
                                      rng.u32() & 1U, (rng.u32() % 5U) != 0U);
                } else {
                    s.l2_pte = mk_pte(0x80300U + (rng.u32() & 0x3FU), rng.u32() & 1U, rng.u32() & 1U,
                                      rng.u32() & 1U, rng.u32() & 1U, rng.u32() & 1U, rng.u32() & 1U,
                                      rng.u32() & 1U, (rng.u32() % 5U) != 0U);
                }
            } else if (kind < 82U) {
                // Access Faults (satp hi, PPN hi, or AXI rresp)
                uint32_t af_t = rng.u32() % 5U;
                if (af_t == 0)      s.hctx[h].satp |= ((1U + (rng.u32() % 3U)) << 20);
                else if (af_t == 1) s.l1_pte |= ((1U + (rng.u32() % 3U)) << 30);
                else if (af_t == 2) s.l2_pte |= ((1U + (rng.u32() % 3U)) << 30);
                else if (af_t == 3) s.l1_rresp = static_cast<uint8_t>(1U + (rng.u32() % 3U));
                else                s.l2_rresp = static_cast<uint8_t>(1U + (rng.u32() % 3U));
            } else {
                // Matching in-flight abort for hart h
                s.abort_cycle = static_cast<int>(1 + (rng.u32() % 9U));
                s.abort_hart  = h;
                if (rng.u32() & 1U) s.abort_kind = AbortKind::SFENCE;
                else                s.abort_kind = is_d ? AbortKind::DTLB : AbortKind::ITLB;
            }
            q.push(s);
        }
    }
};

// ----------------------------------------------------------------------------
// 4. Scoreboard / Checker
// ----------------------------------------------------------------------------
class Sv32_PTW_Checker {
public:
    int total = 0;
    int pass  = 0;
    int fail  = 0;

    dv::CoverageCollector cov;
    dv::CycleTraceLogger  trace;

    Sv32_PTW_Checker(const std::string& trace_path, uint32_t seed) {
        for (auto [n, g] : std::array<std::pair<const char*, uint64_t>, 31>{{
            {"walk/hart0_walk",             15},
            {"walk/hart1_walk",             15},
            {"walk/itlb_4kb_refill",         6},
            {"walk/dtlb_ld_4kb_refill",      6},
            {"walk/dtlb_st_4kb_refill",      6},
            {"walk/superpage_4mb_refill",    4},
            {"priv/mode_s",                 10},
            {"priv/mode_u",                  6},
            {"priv/mprv_active",             2},
            {"priv/sum_enabled",             4},
            {"priv/mxr_enabled",             4},
            {"fault/itlb_page_fault",        4},
            {"fault/dtlb_page_fault",        6},
            {"fault/itlb_access_fault",      3},
            {"fault/dtlb_access_fault",      4},
            {"fault/satp_hi_immediate_af",   2},
            {"arb/dtlb_over_itlb",           4},
            {"arb/dtlb_aborted_itlb_wins",   2},
            {"abort/idle_ignored",           2},
            {"abort/idle_sib_nonblocking",   2},
            {"abort/itlb_aborted",           3},
            {"abort/dtlb_aborted",           3},
            {"abort/sfence_aborted",         3},
            {"abort/resp_cycle_suppressed",  2},
            {"smt/sib_abort_isolated",       4},
            {"smt/cross_tlb_abort_isolated", 4},
            {"smt/hart0_to_hart1_switch",    5},
            {"smt/hart1_to_hart0_switch",    5},
            {"smt/back_to_back_launch",      2},
            {"axi/r_backpressure_completed", 5},
            {"reset/mid_flight_reset",       2}
        }}) {
            cov.define(n, g);
        }
        trace.open(trace_path, "Sv32_PTW", seed,
                   "   Cycle    |   SeqID   | H | T |     VA     | Event & Verdict",
                   "------------+-----------+---+---+------------+---------------------------------------",
                   93, 10);
    }

    void fail_msg(uint64_t cyc, uint64_t seq, uint8_t h, bool is_d, uint32_t va, const std::string& msg) {
        fail++;
        std::cerr << "[FAIL] cyc=" << cyc << " seq=" << seq
                  << " H" << int(h) << (is_d ? " D " : " I ")
                  << dv::fmt_hex32(va) << ": " << msg << "\n";
        std::ostringstream pfx;
        pfx << dv::fmt_seq_id(seq, false) << " | " << int(h) << " | "
            << (is_d ? "D" : "I") << " | " << dv::fmt_hex32(va) << " |";
        trace.log_row(cyc, false, "", pfx.str(), "FAIL: " + msg);
    }

    void check(const PtwInTx& in, const PtwOutTx& out, int last_walk_hart) {
        total++;
        auto exp = eval_sv32_golden(in);

        // Functional coverage from observed pin state
        cov.hit(in.walk_hart ? "walk/hart1_walk" : "walk/hart0_walk");
        if (last_walk_hart == 0 && in.walk_hart == 1) cov.hit("smt/hart0_to_hart1_switch");
        if (last_walk_hart == 1 && in.walk_hart == 0) cov.hit("smt/hart1_to_hart0_switch");
        if (in.both_miss && in.walk_is_dtlb)          cov.hit("arb/dtlb_over_itlb");
        if (in.dtlb_aborted_fallback)                 cov.hit("arb/dtlb_aborted_itlb_wins");
        if (in.saw_idle_sibling_abt)                  cov.hit("abort/idle_sib_nonblocking");
        if (in.priv == PRIV_S)                        cov.hit("priv/mode_s");
        if (in.priv == PRIV_U)                        cov.hit("priv/mode_u");
        if (in.priv == PRIV_M && in.mprv && in.walk_is_dtlb) cov.hit("priv/mprv_active");
        if (in.sum)                                   cov.hit("priv/sum_enabled");
        if (in.mxr)                                   cov.hit("priv/mxr_enabled");

        bool ok = true;
        std::string verdict;

        if (out.aborted) {
            // Walk ended back at PTW_IDLE without emitting any response pulse
            if (!in.has_matching_abort()) {
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                         "Walk returned to IDLE with no response pulse and no matching abort");
                ok = false;
            }
            if (out.axi_ar_cnt != in.axi_r_cnt) {
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                         "AXI4 abort violation: ar_cnt=" + std::to_string(out.axi_ar_cnt) +
                             " != r_cnt=" + std::to_string(in.axi_r_cnt));
                ok = false;
            }
            if (in.saw_sfence_abort) cov.hit("abort/sfence_aborted");
            else if (in.walk_is_dtlb && in.saw_dtlb_abort) cov.hit("abort/dtlb_aborted");
            else if (!in.walk_is_dtlb && in.saw_itlb_abort) cov.hit("abort/itlb_aborted");
            if (in.saw_abort_on_resp) cov.hit("abort/resp_cycle_suppressed");
            verdict = "ABORTED (" + std::to_string(out.complete_cycle - in.launch_cycle) + "c) -> PASS";
        } else {
            // Walk emitted a 1-cycle response pulse in PTW_RESP
            if (in.has_matching_abort()) {
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                         "Aborted walk illegally emitted response pulse");
                ok = false;
            }
            if (in.saw_sib_abort_inflight) cov.hit("smt/sib_abort_isolated");
            if (in.saw_cross_tlb_abort)    cov.hit("smt/cross_tlb_abort_isolated");

            // Hart tagging check
            if (out.resp_hart != in.walk_hart) {
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                         "resp_hart mismatch: exp=" + std::to_string(in.walk_hart) +
                             " got=" + std::to_string(out.resp_hart));
                ok = false;
            }

            // Ensure pulse matches requesting TLB (I vs D)
            bool wrong_tlb = in.walk_is_dtlb
                                 ? (out.itlb_refill || out.itlb_pf || out.itlb_af)
                                 : (out.dtlb_refill || out.dtlb_pf || out.dtlb_af);
            if (wrong_tlb) {
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                         "Response pulse emitted on wrong TLB port (I vs D)");
                ok = false;
            }

            bool got_ref = in.walk_is_dtlb ? out.dtlb_refill : out.itlb_refill;
            bool got_pf  = in.walk_is_dtlb ? out.dtlb_pf     : out.itlb_pf;
            bool got_af  = in.walk_is_dtlb ? out.dtlb_af     : out.itlb_af;

            if (exp.kind == PtwGolden::REFILL) {
                if (!got_ref || out.refill_vpn != exp.vpn || out.refill_asid != exp.asid ||
                    out.refill_ppn != exp.ppn || out.refill_super != exp.super ||
                    out.refill_g != exp.g || out.refill_r != exp.r || out.refill_w != exp.w ||
                    out.refill_x != exp.x || out.refill_u != exp.u || out.refill_a != exp.a ||
                    out.refill_d != exp.d) {
                    std::ostringstream oss;
                    oss << "Refill mismatch: got_ref=" << got_ref
                        << " vpn=" << dv::fmt_hex(out.refill_vpn, 5) << "/" << dv::fmt_hex(exp.vpn, 5)
                        << " asid=" << out.refill_asid << "/" << exp.asid
                        << " ppn=" << dv::fmt_hex(out.refill_ppn, 5) << "/" << dv::fmt_hex(exp.ppn, 5)
                        << " super=" << out.refill_super << "/" << exp.super
                        << " flags=" << out.refill_d << out.refill_a << out.refill_g << out.refill_u
                        << out.refill_x << out.refill_w << out.refill_r
                        << "/" << exp.d << exp.a << exp.g << exp.u << exp.x << exp.w << exp.r;
                    fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va, oss.str());
                    ok = false;
                }
                if (exp.super) cov.hit("walk/superpage_4mb_refill");
                else if (!in.walk_is_dtlb) cov.hit("walk/itlb_4kb_refill");
                else cov.hit(in.walk_is_store ? "walk/dtlb_st_4kb_refill" : "walk/dtlb_ld_4kb_refill");
                verdict = std::string(exp.super ? "REFILL_4M" : "REFILL_4K") +
                          " (" + std::to_string(out.complete_cycle - in.launch_cycle) + "c) -> PASS";
            } else if (exp.kind == PtwGolden::PAGE_FAULT) {
                if (!got_pf) {
                    fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                             "Expected PAGE_FAULT, got ref=" + std::to_string(got_ref) +
                                 " af=" + std::to_string(got_af));
                    ok = false;
                }
                cov.hit(in.walk_is_dtlb ? "fault/dtlb_page_fault" : "fault/itlb_page_fault");
                verdict = "PAGE_FAULT (" + std::to_string(out.complete_cycle - in.launch_cycle) + "c) -> PASS";
            } else if (exp.kind == PtwGolden::ACCESS_FAULT) {
                if (!got_af) {
                    fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                             "Expected ACCESS_FAULT, got ref=" + std::to_string(got_ref) +
                                 " pf=" + std::to_string(got_pf));
                    ok = false;
                }
                cov.hit(in.walk_is_dtlb ? "fault/dtlb_access_fault" : "fault/itlb_access_fault");
                if (exp.exp_axi_n == 0) cov.hit("fault/satp_hi_immediate_af");
                verdict = "ACCESS_FAULT (" + std::to_string(out.complete_cycle - in.launch_cycle) + "c) -> PASS";
            } else {
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va,
                         "Incomplete AXI R fetches before response (r_cnt=" + std::to_string(in.axi_r_cnt) + ")");
                ok = false;
            }

            // AXI4 fetch count and address verification
            if (out.axi_ar_cnt != exp.exp_axi_n || in.axi_r_cnt != exp.exp_axi_n ||
                (exp.exp_axi_n >= 1 && out.ar_addrs[0] != exp.l1_addr) ||
                (exp.exp_axi_n == 2 && out.ar_addrs[1] != exp.l2_addr)) {
                std::ostringstream oss;
                oss << "AXI AR/R mismatch: exp_n=" << exp.exp_axi_n
                    << " ar_cnt=" << out.axi_ar_cnt << " r_cnt=" << in.axi_r_cnt
                    << " ar0=" << dv::fmt_hex32(out.ar_addrs[0]) << "/" << dv::fmt_hex32(exp.l1_addr)
                    << " ar1=" << dv::fmt_hex32(out.ar_addrs[1]) << "/" << dv::fmt_hex32(exp.l2_addr);
                fail_msg(out.complete_cycle, in.seq_id, in.walk_hart, in.walk_is_dtlb, in.va, oss.str());
                ok = false;
            }
        }

        if (ok) {
            pass++;
            std::ostringstream pfx;
            pfx << dv::fmt_seq_id(in.seq_id, false) << " | " << int(in.walk_hart) << " | "
                << (in.walk_is_dtlb ? "D" : "I") << " | " << dv::fmt_hex32(in.va) << " |";
            trace.log_row(out.complete_cycle, false, "", pfx.str(), verdict);
        }
    }
};

// ----------------------------------------------------------------------------
// 5. Passive Pin-Level Monitors (InMonitor & OutMonitor: const VSv32_PTW_dv*)
// ----------------------------------------------------------------------------
class Sv32_PTW_InMonitor {
public:
    bool     in_walk             = false;
    uint64_t next_seq_id         = 1;
    uint64_t last_end_cycle      = 0;
    uint64_t last_r_hs_cycle     = 0;
    int      last_walk_hart      = -1;
    PtwInTx  cur_in{};

    void on_reset(Sv32_PTW_Checker& chk, uint64_t cyc) {
        if (in_walk) chk.cov.hit("reset/mid_flight_reset");
        in_walk = false;
        chk.trace.log_row(cyc, true, "RST",
                          dv::fmt_seq_id(0, true) + " | - | - |     -      |", "RESET");
    }

    // Observe in-flight abort inputs and AXI R beats for active walk
    void sample_inflight(const VSv32_PTW_dv* dut, uint64_t cyc, bool resp_or_check_phase) {
        if (!in_walk || cyc <= cur_in.launch_cycle) return;

        uint8_t h   = cur_in.walk_hart;
        uint8_t sib = h ^ 1U;
        uint8_t sf_h  = (dut->sfence_abort >> h) & 1U;
        uint8_t it_h  = (dut->itlb_abort   >> h) & 1U;
        uint8_t dt_h  = (dut->dtlb_abort   >> h) & 1U;
        uint8_t sf_s  = (dut->sfence_abort >> sib) & 1U;
        uint8_t it_s  = (dut->itlb_abort   >> sib) & 1U;
        uint8_t dt_s  = (dut->dtlb_abort   >> sib) & 1U;

        if (sf_s || it_s || dt_s) cur_in.saw_sib_abort_inflight = true;
        if (cur_in.walk_is_dtlb ? (it_h != 0) : (dt_h != 0)) cur_in.saw_cross_tlb_abort = true;

        bool match_now = sf_h || (cur_in.walk_is_dtlb ? (dt_h != 0) : (it_h != 0));
        if (match_now && resp_or_check_phase && !cur_in.has_matching_abort()) {
            cur_in.saw_abort_on_resp = true;
        }
        if (sf_h) cur_in.saw_sfence_abort = true;
        if (it_h) cur_in.saw_itlb_abort   = true;
        if (dt_h) cur_in.saw_dtlb_abort   = true;

        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            if (cur_in.axi_r_cnt < 2) {
                cur_in.r_data[cur_in.axi_r_cnt] = dut->m_axi_rdata;
                cur_in.r_resp[cur_in.axi_r_cnt] = dut->m_axi_rresp & 0x3U;
            }
            cur_in.axi_r_cnt++;
            last_r_hs_cycle = cyc;
        }
    }

    // Observe PTW_IDLE launch handshake strictly from DUT input pins
    bool sample_launch(const VSv32_PTW_dv* dut, uint64_t cyc, Sv32_PTW_Checker& chk) {
        if (in_walk || dut->ptw_busy) return false;

        uint8_t hd = dut->dtlb_hart & 1U;
        uint8_t hi = dut->itlb_hart & 1U;

        bool d_aborted = (((dut->dtlb_abort >> hd) & 1U) != 0) || (((dut->sfence_abort >> hd) & 1U) != 0);
        bool i_aborted = (((dut->itlb_abort >> hi) & 1U) != 0) || (((dut->sfence_abort >> hi) & 1U) != 0);

        bool req_take_dtlb = (dut->dtlb_miss != 0) && !d_aborted;
        bool req_take_itlb = !req_take_dtlb && (dut->itlb_miss != 0) && !i_aborted;

        if (!req_take_dtlb && !req_take_itlb) {
            if ((dut->dtlb_miss && d_aborted) || (dut->itlb_miss && i_aborted)) {
                chk.cov.hit("abort/idle_ignored");
            }
            return false;
        }

        cur_in = PtwInTx{};
        last_r_hs_cycle              = 0;
        cur_in.seq_id                = next_seq_id++;
        cur_in.launch_cycle          = cyc;
        cur_in.walk_is_dtlb          = req_take_dtlb;
        cur_in.walk_is_store         = (dut->dtlb_is_store != 0);
        cur_in.walk_hart             = req_take_dtlb ? hd : hi;
        cur_in.va                    = req_take_dtlb ? dut->dtlb_va : dut->itlb_va;
        cur_in.satp                  = unpack_satp_h(dut->satp_h, cur_in.walk_hart);
        cur_in.priv                  = unpack_2b_h(dut->priv_mode_h, cur_in.walk_hart);
        cur_in.sum                   = unpack_1b_h(dut->mstatus_sum_h, cur_in.walk_hart);
        cur_in.mxr                   = unpack_1b_h(dut->mstatus_mxr_h, cur_in.walk_hart);
        cur_in.mprv                  = unpack_1b_h(dut->mstatus_mprv_h, cur_in.walk_hart);
        cur_in.mpp                   = unpack_2b_h(dut->mstatus_mpp_h, cur_in.walk_hart);
        cur_in.both_miss             = (dut->dtlb_miss != 0) && (dut->itlb_miss != 0);
        cur_in.dtlb_aborted_fallback = req_take_itlb && (dut->dtlb_miss != 0) && d_aborted;

        uint8_t sib = cur_in.walk_hart ^ 1U;
        if (((dut->sfence_abort >> sib) & 1U) || ((dut->dtlb_abort >> sib) & 1U) ||
            ((dut->itlb_abort >> sib) & 1U) ||
            (req_take_dtlb ? ((dut->itlb_abort >> cur_in.walk_hart) & 1U)
                           : ((dut->dtlb_abort >> cur_in.walk_hart) & 1U))) {
            cur_in.saw_idle_sibling_abt = true;
        }

        if (last_end_cycle > 0 && cyc == last_end_cycle + 1) {
            chk.cov.hit("smt/back_to_back_launch");
        }

        in_walk = true;
        return true;
    }
};

class Sv32_PTW_OutMonitor {
public:
    Axi4StabilityMonitor axi_mon;
    int      axi_ar_cnt    = 0;
    uint32_t ar_addrs[2]{};
    bool     saw_r_wait    = false;

    void on_reset() {
        axi_mon.reset();
        axi_ar_cnt = 0;
        ar_addrs[0] = ar_addrs[1] = 0;
        saw_r_wait = false;
    }

    void start_walk() {
        axi_ar_cnt = 0;
        ar_addrs[0] = ar_addrs[1] = 0;
        saw_r_wait = false;
    }

    void sample_before_posedge(const VSv32_PTW_dv* dut, uint64_t cyc,
                               Sv32_PTW_InMonitor& in_mon, Sv32_PTW_Checker& chk) {
        if (dut->reset) {
            in_mon.on_reset(chk, cyc);
            on_reset();
            return;
        }

        // 1. Continuous AXI4 AR channel stability & fixed attributes check
        std::string aerr = axi_mon.check_ar(dut->m_axi_arvalid, dut->m_axi_arready, dut->m_axi_araddr,
                                            dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst);
        if (!aerr.empty()) {
            chk.fail_msg(cyc, in_mon.cur_in.seq_id, in_mon.cur_in.walk_hart,
                         in_mon.cur_in.walk_is_dtlb, in_mon.cur_in.va, aerr);
        }
        if (dut->m_axi_arvalid) {
            if (dut->m_axi_arlen != 0 || dut->m_axi_arsize != 2 || dut->m_axi_arburst != 1) {
                chk.fail_msg(cyc, in_mon.cur_in.seq_id, in_mon.cur_in.walk_hart,
                             in_mon.cur_in.walk_is_dtlb, in_mon.cur_in.va,
                             "Invalid AXI4 AR attrs (expected arlen=0, arsize=2, arburst=1)");
            }
            if (dut->m_axi_arready) {
                if (axi_ar_cnt < 2) ar_addrs[axi_ar_cnt] = dut->m_axi_araddr;
                axi_ar_cnt++;
            }
        }
        if (dut->m_axi_rready && !dut->m_axi_rvalid) {
            saw_r_wait = true;
        }

        // 2. Response pulse mutual exclusion
        int resp_pulses = int(dut->itlb_refill_valid != 0) + int(dut->itlb_page_fault != 0) +
                          int(dut->itlb_access_fault != 0) + int(dut->dtlb_refill_valid != 0) +
                          int(dut->dtlb_page_fault != 0)   + int(dut->dtlb_access_fault != 0);
        if (resp_pulses > 1) {
            chk.fail_msg(cyc, in_mon.cur_in.seq_id, in_mon.cur_in.walk_hart,
                         in_mon.cur_in.walk_is_dtlb, in_mon.cur_in.va,
                         "Multiple PTW response pulses asserted simultaneously");
        }

        // 3. Detect unexpected busy/response when idle
        if (!in_mon.in_walk) {
            if (dut->ptw_busy) {
                chk.fail_msg(cyc, 0, dut->ptw_active_hart & 1U, false, 0,
                             "Spurious ptw_busy=1 when no walk was launched");
            }
            if (resp_pulses > 0) {
                chk.fail_msg(cyc, 0, dut->resp_hart & 1U, false, 0,
                             "Spurious response pulse when no walk was active");
            }
            if (in_mon.sample_launch(dut, cyc, chk)) {
                start_walk();
            }
            return;
        }

        // 4. Active walk observation (cyc > launch_cycle)
        if (cyc > in_mon.cur_in.launch_cycle) {
            // PTW_RESP has ptw_busy=1, !arvalid, !rready, and is not the 1-cycle post-R PTW_CHECK state
            bool is_resp_phase = (dut->ptw_busy != 0) && !dut->m_axi_arvalid && !dut->m_axi_rready &&
                                 (cyc != in_mon.last_r_hs_cycle + 1);
            in_mon.sample_inflight(dut, cyc, is_resp_phase);

            if (dut->ptw_busy) {
                if ((dut->ptw_active_hart & 1U) != in_mon.cur_in.walk_hart) {
                    chk.fail_msg(cyc, in_mon.cur_in.seq_id, in_mon.cur_in.walk_hart,
                                 in_mon.cur_in.walk_is_dtlb, in_mon.cur_in.va,
                                 "ptw_active_hart mismatch while busy: exp=" +
                                     std::to_string(in_mon.cur_in.walk_hart) +
                                     " got=" + std::to_string(dut->ptw_active_hart & 1U));
                }
            }

            if (resp_pulses >= 1) {
                if (!dut->ptw_busy) {
                    chk.fail_msg(cyc, in_mon.cur_in.seq_id, in_mon.cur_in.walk_hart,
                                 in_mon.cur_in.walk_is_dtlb, in_mon.cur_in.va,
                                 "Response pulse emitted while ptw_busy=0");
                }
                PtwOutTx out{};
                out.seq_id         = in_mon.cur_in.seq_id;
                out.complete_cycle = cyc;
                out.aborted        = false;
                out.itlb_refill    = (dut->itlb_refill_valid != 0);
                out.itlb_pf        = (dut->itlb_page_fault != 0);
                out.itlb_af        = (dut->itlb_access_fault != 0);
                out.dtlb_refill    = (dut->dtlb_refill_valid != 0);
                out.dtlb_pf        = (dut->dtlb_page_fault != 0);
                out.dtlb_af        = (dut->dtlb_access_fault != 0);
                out.resp_hart      = dut->resp_hart & 1U;
                out.refill_vpn     = dut->refill_vpn & 0xFFFFFU;
                out.refill_asid    = dut->refill_asid & 0x1FFU;
                out.refill_ppn     = dut->refill_ppn & 0xFFFFFU;
                out.refill_super   = (dut->refill_superpage != 0);
                out.refill_g       = (dut->refill_global != 0);
                out.refill_r       = (dut->refill_r != 0);
                out.refill_w       = (dut->refill_w != 0);
                out.refill_x       = (dut->refill_x != 0);
                out.refill_u       = (dut->refill_u != 0);
                out.refill_a       = (dut->refill_a != 0);
                out.refill_d       = (dut->refill_d != 0);
                out.axi_ar_cnt     = axi_ar_cnt;
                out.ar_addrs[0]    = ar_addrs[0];
                out.ar_addrs[1]    = ar_addrs[1];

                if (saw_r_wait) chk.cov.hit("axi/r_backpressure_completed");
                chk.check(in_mon.cur_in, out, in_mon.last_walk_hart);
                in_mon.last_walk_hart = in_mon.cur_in.walk_hart;
                in_mon.last_end_cycle = cyc;
                in_mon.in_walk        = false;
            } else if (!dut->ptw_busy) {
                // Walk exited back to PTW_IDLE without emitting a response pulse (aborted or failed to start)
                PtwOutTx out{};
                out.seq_id         = in_mon.cur_in.seq_id;
                out.complete_cycle = cyc;
                out.aborted        = true;
                out.axi_ar_cnt     = axi_ar_cnt;
                out.ar_addrs[0]    = ar_addrs[0];
                out.ar_addrs[1]    = ar_addrs[1];

                chk.check(in_mon.cur_in, out, in_mon.last_walk_hart);
                in_mon.last_walk_hart = in_mon.cur_in.walk_hart;
                in_mon.last_end_cycle = cyc - 1;
                in_mon.in_walk        = false;

                // Allow immediate back-to-back launch on this PTW_IDLE cycle
                if (in_mon.sample_launch(dut, cyc, chk)) {
                    start_walk();
                }
            }
        }
    }
};

// ----------------------------------------------------------------------------
// 6. Driver (Drives DUT pins + Axi4ReadSlave32 Backing Memory)
// ----------------------------------------------------------------------------
class Sv32_PTW_Driver {
public:
    uint64_t drv_seq_id = 0;
    std::map<uint32_t, uint32_t> pt_mem;
    Axi4ReadSlave32 axi;

    explicit Sv32_PTW_Driver(uint32_t seed)
        : axi(seed, [this](uint32_t addr) -> uint32_t {
              auto it = pt_mem.find(addr);
              return (it != pt_mem.end()) ? it->second : 0U;
          }) {}

    static void clear_ctrl_inputs(VSv32_PTW_dv* dut) {
        dut->itlb_miss     = 0;
        dut->dtlb_miss     = 0;
        dut->dtlb_is_store = 0;
        dut->itlb_abort    = 0;
        dut->dtlb_abort    = 0;
        dut->sfence_abort  = 0;
    }

    static void drive_hctx(VSv32_PTW_dv* dut, const HartCtx hctx[2]) {
        dut->satp_h         = pack_satp_h(hctx[0].satp, hctx[1].satp);
        dut->priv_mode_h    = pack_2b_h(hctx[0].priv, hctx[1].priv);
        dut->mstatus_sum_h  = pack_1b_h(hctx[0].sum,  hctx[1].sum);
        dut->mstatus_mxr_h  = pack_1b_h(hctx[0].mxr,  hctx[1].mxr);
        dut->mstatus_mprv_h = pack_1b_h(hctx[0].mprv, hctx[1].mprv);
        dut->mstatus_mpp_h  = pack_2b_h(hctx[0].mpp,  hctx[1].mpp);
    }

    void prepare_pt_mem(const PtwStim& st) {
        pt_mem.clear();
        axi.clear_faults();
        axi.idle_rresp_noise = st.idle_rresp_noise;
        axi.arm(st.axi);

        // Determine which request will win arbitration to populate its PTE addresses
        uint8_t hd = st.dtlb_hart & 1U;
        uint8_t hi = st.itlb_hart & 1U;
        uint8_t idle_dt_abt = st.idle_dtlb_abort |
                              ((st.abort_cycle == 0 && st.abort_kind == AbortKind::DTLB) ? (1U << st.abort_hart) : 0U);
        uint8_t idle_sf_abt = st.idle_sfence_abort |
                              ((st.abort_cycle == 0 && st.abort_kind == AbortKind::SFENCE) ? (1U << st.abort_hart) : 0U);
        bool d_wins = st.dtlb_miss && !(((idle_dt_abt >> hd) & 1U) || ((idle_sf_abt >> hd) & 1U));

        uint8_t  win_h  = d_wins ? hd : hi;
        uint32_t win_va = d_wins ? st.dtlb_va : st.itlb_va;
        uint32_t satp   = st.hctx[win_h].satp;

        uint32_t l1_addr = ((satp & 0xFFFFFU) << 12) | (((win_va >> 22) & 0x3FFU) << 2);
        uint32_t l2_addr = (((st.l1_pte >> 10) & 0xFFFFFU) << 12) | (((win_va >> 12) & 0x3FFU) << 2);
        pt_mem[l1_addr]  = st.l1_pte;
        if (l2_addr != l1_addr) {
            pt_mem[l2_addr] = st.l2_pte;
        }
        if (st.l1_rresp != 0) axi.inject_rd_fault(st.l1_rresp, 0, l1_addr, 0xFFFFFFFFU, true);
        if (st.l2_rresp != 0) axi.inject_rd_fault(st.l2_rresp, 0, l2_addr, 0xFFFFFFFFU, true);
    }

    template <typename TickFn>
    void drive_transaction(VSv32_PTW_dv* dut, const PtwStim& st, TickFn&& tick) {
        drv_seq_id++;
        prepare_pt_mem(st);

        dut->itlb_miss     = st.itlb_miss ? 1 : 0;
        dut->itlb_hart     = st.itlb_hart & 1U;
        dut->itlb_va       = st.itlb_va;
        dut->dtlb_miss     = st.dtlb_miss ? 1 : 0;
        dut->dtlb_hart     = st.dtlb_hart & 1U;
        dut->dtlb_va       = st.dtlb_va;
        dut->dtlb_is_store = st.dtlb_is_store ? 1 : 0;
        drive_hctx(dut, st.hctx);

        uint8_t it_abt = st.idle_itlb_abort;
        uint8_t dt_abt = st.idle_dtlb_abort;
        uint8_t sf_abt = st.idle_sfence_abort;
        if (st.abort_cycle == 0) {
            uint8_t mask = static_cast<uint8_t>(1U << (st.abort_hart & 1U));
            if (st.abort_kind == AbortKind::ITLB)        it_abt |= mask;
            else if (st.abort_kind == AbortKind::DTLB)   dt_abt |= mask;
            else if (st.abort_kind == AbortKind::SFENCE) sf_abt |= mask;
        }
        dut->itlb_abort   = it_abt & 0x3U;
        dut->dtlb_abort   = dt_abt & 0x3U;
        dut->sfence_abort = sf_abt & 0x3U;

        tick(false);
        clear_ctrl_inputs(dut);

        if (!dut->ptw_busy) {
            // Idle-ignored abort: verify DUT remains idle on the next cycle
            tick(false);
            return;
        }

        // Drive in-flight cycles until DUT returns to PTW_IDLE (ptw_busy == 0)
        for (int c = 1; c < 150 && dut->ptw_busy; ++c) {
            if (st.mid_reset && c == st.mid_reset_cycle) {
                dut->reset = 1;
                clear_ctrl_inputs(dut);
                axi.reset();
                tick(true);
                tick(true);
                dut->reset = 0;
                return;
            }
            if (st.mutate_mid && c == 2) {
                // Mutate ALL context inputs for BOTH harts mid-walk to verify PTW_IDLE latching
                dut->satp_h         ^= 0x0031234500354321ULL;
                dut->priv_mode_h    ^= 0xFU;
                dut->mstatus_sum_h  ^= 0x3U;
                dut->mstatus_mxr_h  ^= 0x3U;
                dut->mstatus_mprv_h ^= 0x3U;
                dut->mstatus_mpp_h  ^= 0xFU;
                dut->dtlb_va        ^= 0xFFFFF000U;
                dut->itlb_va        ^= 0xFFFFF000U;
                dut->dtlb_hart      ^= 1U;
                dut->itlb_hart      ^= 1U;
                dut->dtlb_is_store  ^= 1U;
            }

            uint8_t inf_it = st.inflight_itlb_abort;
            uint8_t inf_dt = st.inflight_dtlb_abort;
            uint8_t inf_sf = st.inflight_sfence_abort;
            if (st.abort_cycle == c) {
                uint8_t mask = static_cast<uint8_t>(1U << (st.abort_hart & 1U));
                if (st.abort_kind == AbortKind::ITLB)        inf_it |= mask;
                else if (st.abort_kind == AbortKind::DTLB)   inf_dt |= mask;
                else if (st.abort_kind == AbortKind::SFENCE) inf_sf |= mask;
            }
            dut->itlb_abort   = inf_it & 0x3U;
            dut->dtlb_abort   = inf_dt & 0x3U;
            dut->sfence_abort = inf_sf & 0x3U;

            tick(false);
        }

        clear_ctrl_inputs(dut);
        // Optional idle gap when not testing back-to-back launches
        if (!st.back_to_back) {
            tick(false);
        }
    }
};

// ----------------------------------------------------------------------------
// 7. Main Simulation Harness
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "verif/Memory/Sv32_PTW/Sv32_PTW.trace");
    dv::SimContext<VSv32_PTW_dv> sim(opt.vcd_trace, "Sv32_PTW_waveform.vcd");

    Sv32_PTW_Generator gen;
    gen.generate(opt.seed, opt.len);

    Sv32_PTW_Driver     drv(opt.seed);
    Sv32_PTW_InMonitor  in_mon;
    Sv32_PTW_OutMonitor out_mon;
    Sv32_PTW_Checker    chk(opt.trace_file_path, opt.seed);

    auto tick = [&](bool in_rst) {
        drv.axi.drive_outputs(sim.dut.get(), in_rst);
        sim.dut->eval();
        out_mon.sample_before_posedge(sim.dut.get(), sim.cycle, in_mon, chk);
        if (!in_rst) drv.axi.step_before_posedge(sim.dut.get());
        sim.tick();
    };

    // Initial synchronous reset (3 cycles)
    sim.dut->reset = 1;
    Sv32_PTW_Driver::clear_ctrl_inputs(sim.dut.get());
    HartCtx zero_ctx[2]{};
    Sv32_PTW_Driver::drive_hctx(sim.dut.get(), zero_ctx);
    sim.dut->itlb_hart = 0; sim.dut->itlb_va = 0;
    sim.dut->dtlb_hart = 0; sim.dut->dtlb_va = 0;
    for (int i = 0; i < 3; ++i) tick(true);
    sim.dut->reset = 0;

    // Drain stimulus queue
    while (!gen.q.empty()) {
        PtwStim st = gen.q.front();
        gen.q.pop();
        drv.drive_transaction(sim.dut.get(), st, tick);
    }

    // Final settle cycle
    Sv32_PTW_Driver::clear_ctrl_inputs(sim.dut.get());
    tick(false);

    if (in_mon.in_walk) {
        chk.fail_msg(sim.cycle, in_mon.cur_in.seq_id, in_mon.cur_in.walk_hart,
                     in_mon.cur_in.walk_is_dtlb, in_mon.cur_in.va,
                     "Walk still in-flight at end of simulation (possible deadlock)");
    }

    chk.trace.log_footer(opt.seed, sim.cycle, chk.total, chk.pass, chk.fail);
    chk.cov.write_json(opt.cov_out_path, "Sv32_PTW", opt.seed, sim.cycle, chk.total, chk.pass, chk.fail);
    dv::print_dv_summary("Sv32_PTW", opt.seed, sim.cycle, chk.total, chk.pass, chk.fail, opt.trace_file_path);
    return (chk.fail == 0 && chk.total > 0) ? 0 : 1;
}
