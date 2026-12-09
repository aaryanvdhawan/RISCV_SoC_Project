// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: TLB (Memory)
// Location: verif/Memory/TLB/TLB_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Memory/TLB.json)
//
// Default Parameterization Verified:
//   ENTRIES = 16 (fully-associative, 15-bit binary Tree-PLRU)
//   IS_ITLB = 0  (Data TLB: R/W/X/U/A/D, SUM, MXR, MPRV/MPP)
//
// Architecture:
//   1. TLB_Generator  : Directed + Corner + Seeded Constrained-Random + GIGO
//   2. TLB_Driver     : Drives physical DUT input pins per cycle
//   3. TLB_InMonitor  : Passive const VTLB_dv* pin observer (reconstructs InTx)
//   4. TLB_OutMonitor : Passive const VTLB_dv* pin observer (captures OutTx)
//   5. TLB_Checker    : Spec-derived Sv32 D-TLB Golden Model + Tree-PLRU +
//                       4-mode SFENCE.VMA + Functional Coverage Collector
// ============================================================================

#include "VTLB_dv.h"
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
#include <vector>

namespace {

constexpr int      kEntries   = 16;
constexpr int      kPlruNodes = kEntries - 1;  // 15 internal binary tree nodes
constexpr bool     kIsItlb    = false;         // Default IS_ITLB = 1'b0 (D-TLB)
constexpr uint32_t kMask20    = 0x000FFFFFU;
constexpr uint16_t kMask9     = 0x01FFU;

inline uint32_t make_satp(bool sv32, uint16_t asid, uint32_t ppn = 0x80000U) {
    return (sv32 ? 0x80000000U : 0U) |
           ((static_cast<uint32_t>(asid & kMask9)) << 22) |
           (ppn & 0x003FFFFFU);
}

inline uint32_t make_va(uint32_t vpn1, uint32_t vpn0, uint32_t offset = 0) {
    return ((vpn1 & 0x3FFU) << 22) | ((vpn0 & 0x3FFU) << 12) | (offset & 0xFFFU);
}

inline uint32_t make_vpn(uint32_t vpn1, uint32_t vpn0) {
    return ((vpn1 & 0x3FFU) << 10) | (vpn0 & 0x3FFU);
}

}  // namespace

// ============================================================================
// Transaction Structs
// ============================================================================
struct TLB_Stim {
    bool          do_reset        = false;
    dv::NegPolicy neg_policy      = dv::NegPolicy::NORMAL;
    std::string   desc;

    uint8_t  req_valid        = 0;
    uint8_t  req_is_store     = 0;
    uint32_t req_va           = 0;
    uint32_t satp             = 0;
    uint8_t  priv_mode        = 3;
    uint8_t  mstatus_sum      = 0;
    uint8_t  mstatus_mxr      = 0;
    uint8_t  mstatus_mprv     = 0;
    uint8_t  mstatus_mpp      = 0;

    uint8_t  refill_valid     = 0;
    uint32_t refill_vpn       = 0;
    uint16_t refill_asid      = 0;
    uint32_t refill_ppn       = 0;
    uint8_t  refill_superpage = 0;
    uint8_t  refill_global    = 0;
    uint8_t  refill_r         = 0;
    uint8_t  refill_w         = 0;
    uint8_t  refill_x         = 0;
    uint8_t  refill_u         = 0;
    uint8_t  refill_a         = 0;
    uint8_t  refill_d         = 0;

    uint8_t  sfence_valid     = 0;
    uint8_t  sfence_rs1_zero  = 0;
    uint8_t  sfence_rs2_zero  = 0;
    uint32_t sfence_vaddr     = 0;
    uint16_t sfence_asid      = 0;
};

struct TLB_InTx {
    uint64_t seq_id = 0;
    uint64_t cycle  = 0;
    uint8_t  reset  = 0;

    uint8_t  req_valid        = 0;
    uint8_t  req_is_store     = 0;
    uint32_t req_va           = 0;
    uint32_t satp             = 0;
    uint8_t  priv_mode        = 0;
    uint8_t  mstatus_sum      = 0;
    uint8_t  mstatus_mxr      = 0;
    uint8_t  mstatus_mprv     = 0;
    uint8_t  mstatus_mpp      = 0;

    uint8_t  refill_valid     = 0;
    uint32_t refill_vpn       = 0;
    uint16_t refill_asid      = 0;
    uint32_t refill_ppn       = 0;
    uint8_t  refill_superpage = 0;
    uint8_t  refill_global    = 0;
    uint8_t  refill_r         = 0;
    uint8_t  refill_w         = 0;
    uint8_t  refill_x         = 0;
    uint8_t  refill_u         = 0;
    uint8_t  refill_a         = 0;
    uint8_t  refill_d         = 0;

    uint8_t  sfence_valid     = 0;
    uint8_t  sfence_rs1_zero  = 0;
    uint8_t  sfence_rs2_zero  = 0;
    uint32_t sfence_vaddr     = 0;
    uint16_t sfence_asid      = 0;
};

struct TLB_OutTx {
    uint64_t seq_id     = 0;
    uint64_t cycle      = 0;
    uint8_t  tlb_hit    = 0;
    uint8_t  tlb_miss   = 0;
    uint32_t pa_ppn     = 0;
    uint8_t  page_fault = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + Seeded Constrained-Random + Negative/GIGO
// ============================================================================
class TLB_Generator {
public:
    std::queue<TLB_Stim> q;

    void push_reset(int cycles = 2) {
        for (int i = 0; i < cycles; ++i) {
            TLB_Stim s;
            s.do_reset = true;
            s.desc     = "reset";
            q.push(s);
        }
    }

    void push_idle(const std::string& desc = "idle") {
        TLB_Stim s;
        s.req_valid = 0;
        s.satp      = make_satp(true, 1);
        s.priv_mode = 1;
        s.desc      = desc;
        q.push(s);
    }

    void push_lookup(uint32_t va, uint32_t satp, uint8_t priv, bool is_store,
                     bool sum = false, bool mxr = false, bool mprv = false,
                     uint8_t mpp = 0, const std::string& desc = "lookup") {
        TLB_Stim s;
        s.req_valid    = 1;
        s.req_is_store = is_store ? 1 : 0;
        s.req_va       = va;
        s.satp         = satp;
        s.priv_mode    = priv & 3U;
        s.mstatus_sum  = sum ? 1 : 0;
        s.mstatus_mxr  = mxr ? 1 : 0;
        s.mstatus_mprv = mprv ? 1 : 0;
        s.mstatus_mpp  = mpp & 3U;
        s.desc         = desc;
        q.push(s);
    }

    void push_refill(uint32_t vpn, uint16_t asid, uint32_t ppn,
                     bool superpage, bool global_pg,
                     bool r, bool w, bool x, bool u, bool a, bool d,
                     const std::string& desc = "refill") {
        TLB_Stim s;
        s.refill_valid     = 1;
        s.refill_vpn       = vpn & kMask20;
        s.refill_asid      = asid & kMask9;
        s.refill_ppn       = ppn & kMask20;
        s.refill_superpage = superpage ? 1 : 0;
        s.refill_global    = global_pg ? 1 : 0;
        s.refill_r         = r ? 1 : 0;
        s.refill_w         = w ? 1 : 0;
        s.refill_x         = x ? 1 : 0;
        s.refill_u         = u ? 1 : 0;
        s.refill_a         = a ? 1 : 0;
        s.refill_d         = d ? 1 : 0;
        s.desc             = desc;
        q.push(s);
    }

    void push_sfence(bool rs1_zero, bool rs2_zero, uint32_t vaddr, uint16_t asid,
                     const std::string& desc = "sfence") {
        TLB_Stim s;
        s.sfence_valid    = 1;
        s.sfence_rs1_zero = rs1_zero ? 1 : 0;
        s.sfence_rs2_zero = rs2_zero ? 1 : 0;
        s.sfence_vaddr    = vaddr;
        s.sfence_asid     = asid & kMask9;
        s.desc            = desc;
        q.push(s);
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);

        // --------------------------------------------------------------------
        // Phase 1: Reset, Idle & Empty-TLB Misses
        // --------------------------------------------------------------------
        push_reset(3);
        push_idle("post_reset_idle");
        push_lookup(make_va(0x001, 0x002, 0x123), make_satp(true, 1), 1, false, false, false, false, 0, "empty_s_load_miss");
        push_lookup(make_va(0x001, 0x002, 0x456), make_satp(true, 1), 0, true,  false, false, false, 0, "empty_u_store_miss");

        // --------------------------------------------------------------------
        // Phase 2: 0-Cycle Bare-Mode Bypass & MPRV/MPP Effective Privilege
        // --------------------------------------------------------------------
        // satp.MODE == 0 (Bare) across M, S, U
        push_lookup(0x12345678U, make_satp(false, 5), 3, false, false, false, false, 0, "bare_satp0_M");
        push_lookup(0x87654321U, make_satp(false, 5), 1, true,  false, false, false, 0, "bare_satp0_S");
        push_lookup(0xFFFFF000U, make_satp(false, 5), 0, false, false, false, false, 0, "bare_satp0_U");
        // satp.MODE == 1, M-mode without MPRV -> Bare
        push_lookup(0xABCD0123U, make_satp(true, 7),  3, false, false, false, false, 0, "bare_M_mprv0");
        // satp.MODE == 1, M-mode with MPRV=1, MPP=M -> Bare
        push_lookup(0xCAFEBABEU, make_satp(true, 7),  3, true,  false, false, true,  3, "bare_M_mprv1_mppM");
        // satp.MODE == 1, M-mode with MPRV=1, MPP=S -> Translated (miss on empty TLB)
        push_lookup(0x00401000U, make_satp(true, 7),  3, false, false, false, true,  1, "xlat_M_mprv1_mppS_miss");
        // satp.MODE == 1, M-mode with MPRV=1, MPP=U -> Translated (miss on empty TLB)
        push_lookup(0x00401000U, make_satp(true, 7),  3, false, false, false, true,  0, "xlat_M_mprv1_mppU_miss");
        // satp.MODE == 1, S-mode with MPRV=1, MPP=M -> MPRV ignored in S-mode! Still Translated (miss)
        push_lookup(0x00401000U, make_satp(true, 7),  1, false, false, false, true,  3, "xlat_S_mprv_ignored_miss");
        // satp.MODE == 1, U-mode with MPRV=1, MPP=M -> MPRV ignored in U-mode! Still Translated (miss)
        push_lookup(0x00401000U, make_satp(true, 7),  0, false, false, false, true,  3, "xlat_U_mprv_ignored_miss");

        // --------------------------------------------------------------------
        // Phase 3: 4 KB Page, ASID, Global, and 4 MB Superpage Lookup
        // --------------------------------------------------------------------
        push_refill(make_vpn(0x010, 0x020), 0x005, 0x80123, false, false, true, true, false, false, true, true, "refill_4k_nonglobal");
        push_lookup(make_va(0x010, 0x020, 0xABC), make_satp(true, 0x005), 1, false, false, false, false, 0, "hit_4k_asid_match");
        push_lookup(make_va(0x010, 0x020, 0x004), make_satp(true, 0x006), 1, false, false, false, false, 0, "miss_4k_asid_mismatch");
        push_lookup(make_va(0x010, 0x021, 0x000), make_satp(true, 0x005), 1, false, false, false, false, 0, "miss_4k_vpn0_mismatch");
        push_lookup(make_va(0x011, 0x020, 0x000), make_satp(true, 0x005), 1, false, false, false, false, 0, "miss_4k_vpn1_mismatch");

        // Global 4 KB entry matches any ASID
        push_refill(make_vpn(0x020, 0x030), 0x001, 0x90456, false, true, true, true, false, false, true, true, "refill_4k_global");
        push_lookup(make_va(0x020, 0x030, 0x000), make_satp(true, 0x001), 1, false, false, false, false, 0, "hit_4k_global_same_asid");
        push_lookup(make_va(0x020, 0x030, 0xFFF), make_satp(true, 0x1FF), 1, false, false, false, false, 0, "hit_4k_global_other_asid");

        // 4 MB Superpage: VPN[0] wildcarded, pa_ppn = {entry.ppn[19:10], req_va[21:12]}
        push_refill(make_vpn(0x030, 0x000), 0x00A, 0xABC00, true, false, true, true, false, false, true, true, "refill_4m_superpage");
        push_lookup(make_va(0x030, 0x000, 0x000), make_satp(true, 0x00A), 1, false, false, false, false, 0, "hit_4m_vpn0_000");
        push_lookup(make_va(0x030, 0x155, 0x777), make_satp(true, 0x00A), 1, true,  false, false, false, 0, "hit_4m_vpn0_155");
        push_lookup(make_va(0x030, 0x3FF, 0xFFF), make_satp(true, 0x00A), 1, false, false, false, false, 0, "hit_4m_vpn0_3FF");
        push_lookup(make_va(0x031, 0x000, 0x000), make_satp(true, 0x00A), 1, false, false, false, false, 0, "miss_4m_vpn1_diff");
        push_lookup(make_va(0x030, 0x155, 0x000), make_satp(true, 0x00B), 1, false, false, false, false, 0, "miss_4m_asid_diff");

        // --------------------------------------------------------------------
        // Phase 4: Exhaustive D-TLB Sv32 + Svade Permission & A/D Matrix
        // --------------------------------------------------------------------
        push_sfence(true, true, 0, 0, "sfence_all_pre_perm");
        struct PermEntry {
            uint32_t vpn0;
            bool r, w, x, u, a, d;
            const char* name;
        };
        const std::array<PermEntry, 12> perm_entries = {{
            {0x00, true,  false, false, false, true,  true,  "S_RO_AD"},
            {0x01, true,  true,  false, false, true,  true,  "S_RW_AD"},
            {0x02, false, false, true,  false, true,  true,  "S_XO_AD"},
            {0x03, true,  false, true,  false, true,  true,  "S_RX_AD"},
            {0x04, true,  true,  true,  false, true,  true,  "S_RWX_AD"},
            {0x05, false, false, false, false, true,  true,  "S_NONE_AD"},
            {0x06, true,  true,  false, true,  true,  true,  "U_RW_AD"},
            {0x07, false, false, true,  true,  true,  true,  "U_XO_AD"},
            {0x08, true,  true,  false, false, false, true,  "S_RW_A0D1"},
            {0x09, true,  true,  false, false, true,  false, "S_RW_A1D0"},
            {0x0A, true,  true,  false, true,  false, false, "U_RW_A0D0"},
            {0x0B, true,  true,  false, true,  true,  false, "U_RW_A1D0"},
        }};
        for (const auto& pe : perm_entries) {
            push_refill(make_vpn(0x100, pe.vpn0), 0x010, 0x40000U + pe.vpn0,
                        false, false, pe.r, pe.w, pe.x, pe.u, pe.a, pe.d,
                        std::string("refill_perm_") + pe.name);
        }
        // Sweep every entry across Load/Store, S/U/M+MPRV(S)/M+MPRV(U), SUM=0/1, MXR=0/1
        for (const auto& pe : perm_entries) {
            uint32_t va   = make_va(0x100, pe.vpn0, 0x008);
            uint32_t satp = make_satp(true, 0x010);
            for (int is_st = 0; is_st <= 1; ++is_st) {
                for (int sum = 0; sum <= 1; ++sum) {
                    for (int mxr = 0; mxr <= 1; ++mxr) {
                        // Direct S-mode and U-mode
                        push_lookup(va, satp, 1, is_st != 0, sum != 0, mxr != 0, false, 0, "perm_S");
                        push_lookup(va, satp, 0, is_st != 0, sum != 0, mxr != 0, false, 0, "perm_U");
                    }
                }
                // M-mode with MPRV=1 -> MPP=S and MPP=U
                push_lookup(va, satp, 3, is_st != 0, false, true,  true, 1, "perm_MPRV_S");
                push_lookup(va, satp, 3, is_st != 0, true,  false, true, 1, "perm_MPRV_S_SUM");
                push_lookup(va, satp, 3, is_st != 0, false, true,  true, 0, "perm_MPRV_U");
            }
        }

        // --------------------------------------------------------------------
        // Phase 5: Duplicate Overwrite & Invalid-First Allocation
        // --------------------------------------------------------------------
        push_sfence(true, true, 0, 0, "sfence_all_pre_dup");
        // Fill 16 entries (0..15)
        for (uint32_t i = 0; i < kEntries; ++i) {
            push_refill(make_vpn(0x200, i), 0x020, 0x50000U + i,
                        false, false, true, true, false, false, true, false, "fill_16_init");
        }
        // Duplicate overwrite of entry 5 (update PPN and set D=1)
        push_refill(make_vpn(0x200, 5), 0x020, 0x5FF05U,
                    false, false, true, true, false, false, true, true, "dup_overwrite_5");
        // Verify entry 5 has updated PPN and D=1 (store succeeds), AND all other 15 still hit!
        push_lookup(make_va(0x200, 5), make_satp(true, 0x020), 1, true, false, false, false, 0, "dup_check_5_store");
        for (uint32_t i = 0; i < kEntries; ++i) {
            if (i == 5) continue;
            push_lookup(make_va(0x200, i), make_satp(true, 0x020), 1, false, false, false, false, 0, "dup_check_survivor");
        }

        // Invalid-first allocation: invalidate entry 7 via selective SFENCE, then refill new entry
        push_sfence(false, false, make_va(0x200, 7), 0x020, "sfence_va_asid_7");
        push_lookup(make_va(0x200, 7), make_satp(true, 0x020), 1, false, false, false, false, 0, "check_7_invalidated");
        push_refill(make_vpn(0x201, 0), 0x020, 0x60000U,
                    false, false, true, true, false, false, true, true, "refill_into_invalid_7");
        // Verify all 15 other entries + new entry hit (no eviction occurred!)
        push_lookup(make_va(0x201, 0), make_satp(true, 0x020), 1, false, false, false, false, 0, "check_new_in_slot7");
        for (uint32_t i = 0; i < kEntries; ++i) {
            if (i == 7) continue;
            push_lookup(make_va(0x200, i), make_satp(true, 0x020), 1, false, false, false, false, 0, "check_no_evict_survivor");
        }

        // --------------------------------------------------------------------
        // Phase 6: Binary Tree-PLRU Replacement Verification
        // --------------------------------------------------------------------
        push_sfence(true, true, 0, 0, "sfence_all_pre_plru");
        // Fill entries 0..15 in order. After this, Tree-PLRU victim is slot 0.
        for (uint32_t i = 0; i < kEntries; ++i) {
            push_refill(make_vpn(0x300, i), 0x030, 0x70000U + i,
                        false, false, true, true, false, false, true, true, "plru_fill");
        }
        // Touch slot 0 via translated CAM hit -> PLRU now points away from 0 -> victim becomes slot 8!
        push_lookup(make_va(0x300, 0), make_satp(true, 0x030), 1, false, false, false, false, 0, "plru_touch_0");
        // Refill new entry -> should evict slot 8, keeping slot 0!
        push_refill(make_vpn(0x301, 0), 0x030, 0x71000U,
                    false, false, true, true, false, false, true, true, "plru_evict_1");
        // Probe all 16 original + 1 new entry
        push_lookup(make_va(0x301, 0), make_satp(true, 0x030), 1, false, false, false, false, 0, "plru_probe_new");
        for (uint32_t i = 0; i < kEntries; ++i) {
            push_lookup(make_va(0x300, i), make_satp(true, 0x030), 1, false, false, false, false, 0, "plru_probe_orig");
        }
        // Perform 8 more evictions with interleaved hits to exercise deep PLRU tree paths
        for (uint32_t k = 1; k <= 8; ++k) {
            push_lookup(make_va(0x300, (k * 3) % kEntries), make_satp(true, 0x030), 1, false, false, false, false, 0, "plru_interleaved_hit");
            push_refill(make_vpn(0x301, k), 0x030, 0x71000U + k,
                        false, false, true, true, false, false, true, true, "plru_evict_seq");
            push_lookup(make_va(0x301, k), make_satp(true, 0x030), 1, false, false, false, false, 0, "plru_probe_seq");
        }

        // --------------------------------------------------------------------
        // Phase 7: All 4 RISC-V SFENCE.VMA Modes + SFENCE-over-Refill Priority
        // --------------------------------------------------------------------
        push_sfence(true, true, 0, 0, "sfence_all_pre_modes");
        // Populate 6 distinct entries:
        // E0: 4KB, ASID=1, non-global, VPN=(0x040, 0x001)
        // E1: 4KB, ASID=1, GLOBAL,     VPN=(0x040, 0x002)
        // E2: 4KB, ASID=2, non-global, VPN=(0x040, 0x001)
        // E3: 4MB, ASID=1, non-global, VPN=(0x041, 0x000)
        // E4: 4MB, ASID=1, GLOBAL,     VPN=(0x042, 0x000)
        // E5: 4KB, ASID=2, non-global, VPN=(0x043, 0x005)
        auto populate_sfence_set = [&]() {
            push_sfence(true, true, 0, 0, "sfence_reset_set");
            push_refill(make_vpn(0x040, 0x001), 1, 0xA0000, false, false, true, true, false, false, true, true, "sf_E0");
            push_refill(make_vpn(0x040, 0x002), 1, 0xA0001, false, true,  true, true, false, false, true, true, "sf_E1_G");
            push_refill(make_vpn(0x040, 0x001), 2, 0xA0002, false, false, true, true, false, false, true, true, "sf_E2");
            push_refill(make_vpn(0x041, 0x000), 1, 0xA0400, true,  false, true, true, false, false, true, true, "sf_E3_SP");
            push_refill(make_vpn(0x042, 0x000), 1, 0xA0800, true,  true,  true, true, false, false, true, true, "sf_E4_SP_G");
            push_refill(make_vpn(0x043, 0x005), 2, 0xA0005, false, false, true, true, false, false, true, true, "sf_E5");
        };
        auto probe_sfence_set = [&](const std::string& tag) {
            push_lookup(make_va(0x040, 0x001), make_satp(true, 1), 1, false, false, false, false, 0, tag + "_E0");
            push_lookup(make_va(0x040, 0x002), make_satp(true, 9), 1, false, false, false, false, 0, tag + "_E1_G");
            push_lookup(make_va(0x040, 0x001), make_satp(true, 2), 1, false, false, false, false, 0, tag + "_E2");
            push_lookup(make_va(0x041, 0x123), make_satp(true, 1), 1, false, false, false, false, 0, tag + "_E3_SP");
            push_lookup(make_va(0x042, 0x234), make_satp(true, 9), 1, false, false, false, false, 0, tag + "_E4_SP_G");
            push_lookup(make_va(0x043, 0x005), make_satp(true, 2), 1, false, false, false, false, 0, tag + "_E5");
        };

        // Mode 1: rs1=0, rs2=0 -> flush ALL
        populate_sfence_set();
        push_sfence(true, true, 0, 0, "sfence_m1_all");
        probe_sfence_set("m1");

        // Mode 2: rs1=0, rs2!=0 (ASID=1) -> flush non-global ASID=1 (E0, E3); keep global (E1, E4) & ASID=2 (E2, E5)
        populate_sfence_set();
        push_sfence(true, false, 0, 1, "sfence_m2_asid1");
        probe_sfence_set("m2");

        // Mode 3: rs1!=0, rs2=0 -> flush ALL (incl. global!) matching VA
        // 3a: VA=(0x040, 0x001) flushes E0 and E2
        // 3b: VA=(0x040, 0x002) flushes global E1
        // 3c: VA=(0x042, 0x3AB) flushes global superpage E4 (different VPN[0]!)
        populate_sfence_set();
        push_sfence(false, true, make_va(0x040, 0x001), 0, "sfence_m3_va_4k");
        push_sfence(false, true, make_va(0x040, 0x002), 0, "sfence_m3_va_global");
        push_sfence(false, true, make_va(0x042, 0x3AB), 0, "sfence_m3_va_superpage");
        probe_sfence_set("m3");

        // Mode 4: rs1!=0, rs2!=0 -> flush non-global matching BOTH VA and ASID
        // 4a: VA=(0x040, 0x001), ASID=1 -> flushes E0 only (E2 has ASID=2 -> survives)
        // 4b: VA=(0x040, 0x002), ASID=1 -> E1 is GLOBAL -> survives!
        // 4c: VA=(0x041, 0x2FF), ASID=1 -> flushes non-global superpage E3!
        // 4d: VA=(0x042, 0x100), ASID=1 -> E4 is GLOBAL -> survives!
        populate_sfence_set();
        push_sfence(false, false, make_va(0x040, 0x001), 1, "sfence_m4_va_asid");
        push_sfence(false, false, make_va(0x040, 0x002), 1, "sfence_m4_global_survives");
        push_sfence(false, false, make_va(0x041, 0x2FF), 1, "sfence_m4_superpage");
        push_sfence(false, false, make_va(0x042, 0x100), 1, "sfence_m4_sp_global_survives");
        probe_sfence_set("m4");

        // Priority test: Simultaneous sfence_valid=1 and refill_valid=1
        // Spec: refill_valid is suppressed when sfence_valid is high on the same cycle!
        {
            TLB_Stim s;
            s.sfence_valid    = 1;
            s.sfence_rs1_zero = 1;
            s.sfence_rs2_zero = 1;
            s.refill_valid    = 1;
            s.refill_vpn      = make_vpn(0x055, 0x066);
            s.refill_asid     = 3;
            s.refill_ppn      = 0xB0055;
            s.refill_r        = 1;
            s.refill_a        = 1;
            s.desc            = "sfence_suppresses_refill";
            q.push(s);
            // Lookup must MISS because refill was suppressed
            push_lookup(make_va(0x055, 0x066), make_satp(true, 3), 1, false, false, false, false, 0, "check_refill_suppressed");
        }

        // Mid-stream synchronous reset test
        push_refill(make_vpn(0x077, 0x088), 4, 0xC0077, false, true, true, true, true, true, true, true, "pre_mid_reset_refill");
        push_lookup(make_va(0x077, 0x088), make_satp(true, 4), 1, false, false, false, false, 0, "pre_mid_reset_hit");
        push_reset(2);
        push_lookup(make_va(0x077, 0x088), make_satp(true, 4), 1, false, false, false, false, 0, "post_mid_reset_miss");

        // --------------------------------------------------------------------
        // Phase 8: Seeded Constrained-Random & Negative/GIGO Stress
        // --------------------------------------------------------------------
        enum class RandOp { LOOKUP_HOT, LOOKUP_RAND, LOOKUP_BARE, REFILL_4K, REFILL_4M, SFENCE, SF_PLUS_REF, IDLE, MID_RESET };
        dv::WeightedPicker<RandOp> picker;
        picker.add(RandOp::LOOKUP_HOT,  34)
              .add(RandOp::LOOKUP_RAND, 14)
              .add(RandOp::LOOKUP_BARE, 8)
              .add(RandOp::REFILL_4K,   20)
              .add(RandOp::REFILL_4M,   8)
              .add(RandOp::SFENCE,      8)
              .add(RandOp::SF_PLUS_REF, 3)
              .add(RandOp::IDLE,        4)
              .add(RandOp::MID_RESET,   1);

        // Maintain a small pool of active VPNs/ASIDs to get high hit/overwrite/eviction rate
        struct PoolEntry {
            uint32_t vpn1;
            uint32_t vpn0;
            uint16_t asid;
            bool     superpage;
        };
        std::vector<PoolEntry> pool;
        const std::array<uint16_t, 5> asid_pool = {0, 1, 2, 0x155, 0x1FF};
        const std::array<uint32_t, 12> vpn1_pool = {
            0x000, 0x001, 0x002, 0x003, 0x010, 0x020,
            0x080, 0x100, 0x200, 0x3FE, 0x3FF, 0x2AA
        };

        uint64_t rand_len = rng.pick_test_length(350, 700, len_override);
        for (uint64_t i = 0; i < rand_len; ++i) {
            RandOp op = picker.pick(rng);
            if (op == RandOp::LOOKUP_HOT && pool.empty()) op = RandOp::REFILL_4K;

            switch (op) {
                case RandOp::LOOKUP_HOT: {
                    const auto& pe = rng.pick_one(pool);
                    uint32_t vpn0  = pe.superpage ? (rng.u32() & 0x3FFU) : pe.vpn0;
                    uint16_t asid  = rng.chance(80) ? pe.asid : rng.pick_one(asid_pool);
                    uint8_t  priv  = rng.chance(45) ? 1 : (rng.chance(70) ? 0 : 3);
                    bool     mprv  = (priv == 3) ? true : rng.chance(25);
                    uint8_t  mpp   = rng.chance(50) ? 1 : 0;
                    push_lookup(make_va(pe.vpn1, vpn0, rng.u32() & 0xFFFU),
                                make_satp(true, asid), priv, rng.chance(45),
                                rng.chance(50), rng.chance(50), mprv, mpp, "rand_lookup_hot");
                    break;
                }
                case RandOp::LOOKUP_RAND: {
                    uint32_t vpn1 = rng.pick_one(vpn1_pool);
                    uint32_t vpn0 = rng.chance(50) ? (rng.u32() & 0xFU) : (rng.u32() & 0x3FFU);
                    uint16_t asid = rng.pick_one(asid_pool);
                    uint8_t  priv = rng.chance(50) ? 1 : 0;
                    push_lookup(make_va(vpn1, vpn0, rng.u32() & 0xFFFU),
                                make_satp(true, asid), priv, rng.chance(50),
                                rng.chance(50), rng.chance(50), rng.chance(30), rng.chance(50) ? 1 : 0,
                                "rand_lookup_miss");
                    break;
                }
                case RandOp::LOOKUP_BARE: {
                    bool    satp_mode = rng.chance(50);
                    uint8_t priv      = satp_mode ? 3 : (rng.chance(33) ? 3 : (rng.chance(50) ? 1 : 0));
                    bool    mprv      = satp_mode ? rng.chance(40) : rng.chance(50);
                    uint8_t mpp       = (satp_mode && mprv) ? 3 : (rng.chance(50) ? 1 : 0);
                    push_lookup(rng.u32(), make_satp(satp_mode, rng.pick_one(asid_pool)),
                                priv, rng.chance(50), rng.chance(50), rng.chance(50),
                                mprv, mpp, "rand_lookup_bare");
                    break;
                }
                case RandOp::REFILL_4K:
                case RandOp::REFILL_4M: {
                    bool     sp   = (op == RandOp::REFILL_4M);
                    uint32_t vpn1 = rng.pick_one(vpn1_pool);
                    uint32_t vpn0 = sp ? 0U : (rng.u32() & 0x1FU);
                    uint16_t asid = rng.pick_one(asid_pool);
                    bool     glob = rng.chance(25);
                    // Avoid creating ambiguous overlapping 4KB + 4MB entries for the same VPN1
                    // (RISC-V software must SFENCE before changing page size for a VA range)
                    bool size_conflict = false;
                    for (const auto& pe : pool) {
                        if (pe.vpn1 == vpn1 && pe.superpage != sp) {
                            size_conflict = true;
                            break;
                        }
                    }
                    if (size_conflict) {
                        sp   = !sp;
                        vpn0 = sp ? 0U : (rng.u32() & 0x1FU);
                    }
                    // Also avoid creating both a global and non-global entry for the same VPN
                    // without SFENCE (keeps CAM match strictly 1-hot per RISC-V Sv32 contract)
                    bool glob_conflict = false;
                    for (const auto& pe : pool) {
                        if (pe.vpn1 == vpn1 && (sp || pe.vpn0 == vpn0) && pe.asid != asid) {
                            glob_conflict = true;
                            break;
                        }
                    }
                    if (glob_conflict) glob = false;

                    uint32_t ppn = sp ? ((rng.u32() & 0x3FFU) << 10) : (rng.u32() & kMask20);
                    bool     r   = rng.chance(70);
                    bool     w   = r ? rng.chance(55) : rng.chance(15);  // Include R=0,W=1 negative PTE
                    bool     x   = rng.chance(40);
                    bool     u   = rng.chance(50);
                    bool     a   = rng.chance(85);
                    bool     d   = rng.chance(75);
                    push_refill(make_vpn(vpn1, vpn0), asid, ppn, sp, glob, r, w, x, u, a, d,
                                sp ? "rand_refill_4m" : "rand_refill_4k");
                    if (pool.size() < 48) {
                        pool.push_back(PoolEntry{vpn1, vpn0, asid, sp});
                    } else {
                        pool[rng.range_u32(0, static_cast<uint32_t>(pool.size() - 1))] =
                            PoolEntry{vpn1, vpn0, asid, sp};
                    }
                    break;
                }
                case RandOp::SFENCE: {
                    bool     rs1z  = rng.chance(45);
                    bool     rs2z  = rng.chance(45);
                    uint32_t vaddr = 0;
                    uint16_t asid  = rng.pick_one(asid_pool);
                    if (!pool.empty() && rng.chance(80)) {
                        const auto& pe = rng.pick_one(pool);
                        vaddr = make_va(pe.vpn1, pe.superpage ? (rng.u32() & 0x3FFU) : pe.vpn0, 0);
                        asid  = pe.asid;
                    } else {
                        vaddr = make_va(rng.pick_one(vpn1_pool), rng.u32() & 0x1FU, 0);
                    }
                    push_sfence(rs1z, rs2z, vaddr, asid, "rand_sfence");
                    if (rs1z && rs2z) pool.clear();
                    break;
                }
                case RandOp::SF_PLUS_REF: {
                    TLB_Stim s;
                    s.sfence_valid    = 1;
                    s.sfence_rs1_zero = rng.chance(50) ? 1 : 0;
                    s.sfence_rs2_zero = rng.chance(50) ? 1 : 0;
                    s.sfence_vaddr    = make_va(rng.pick_one(vpn1_pool), rng.u32() & 0x1FU, 0);
                    s.sfence_asid     = rng.pick_one(asid_pool);
                    s.refill_valid    = 1;
                    s.refill_vpn      = make_vpn(rng.pick_one(vpn1_pool), rng.u32() & 0x1FU);
                    s.refill_asid     = rng.pick_one(asid_pool);
                    s.refill_ppn      = rng.u32() & kMask20;
                    s.refill_r        = 1;
                    s.refill_a        = 1;
                    s.desc            = "rand_sf_plus_ref";
                    q.push(s);
                    if (s.sfence_rs1_zero && s.sfence_rs2_zero) pool.clear();
                    break;
                }
                case RandOp::IDLE: {
                    push_idle("rand_idle");
                    break;
                }
                case RandOp::MID_RESET: {
                    push_reset(1);
                    pool.clear();
                    break;
                }
            }
        }
    }

    bool     has_next() const { return !q.empty(); }
    TLB_Stim next() {
        auto s = q.front();
        q.pop();
        return s;
    }
};

// ============================================================================
// 2. DRIVER: Drives Physical DUT Input Pins
// ============================================================================
class TLB_Driver {
public:
    VTLB_dv* dut = nullptr;
    explicit TLB_Driver(VTLB_dv* d) : dut(d) {}

    void drive(const TLB_Stim& s) {
        dut->reset            = s.do_reset ? 1 : 0;
        dut->req_valid        = s.do_reset ? 0 : s.req_valid;
        dut->req_is_store     = s.req_is_store & 1U;
        dut->req_va           = s.req_va;
        dut->satp             = s.satp;
        dut->priv_mode        = s.priv_mode & 3U;
        dut->mstatus_sum      = s.mstatus_sum & 1U;
        dut->mstatus_mxr      = s.mstatus_mxr & 1U;
        dut->mstatus_mprv     = s.mstatus_mprv & 1U;
        dut->mstatus_mpp      = s.mstatus_mpp & 3U;

        dut->refill_valid     = s.do_reset ? 0 : s.refill_valid;
        dut->refill_vpn       = s.refill_vpn & kMask20;
        dut->refill_asid      = s.refill_asid & kMask9;
        dut->refill_ppn       = s.refill_ppn & kMask20;
        dut->refill_superpage = s.refill_superpage & 1U;
        dut->refill_global    = s.refill_global & 1U;
        dut->refill_r         = s.refill_r & 1U;
        dut->refill_w         = s.refill_w & 1U;
        dut->refill_x         = s.refill_x & 1U;
        dut->refill_u         = s.refill_u & 1U;
        dut->refill_a         = s.refill_a & 1U;
        dut->refill_d         = s.refill_d & 1U;

        dut->sfence_valid     = s.do_reset ? 0 : s.sfence_valid;
        dut->sfence_rs1_zero  = s.sfence_rs1_zero & 1U;
        dut->sfence_rs2_zero  = s.sfence_rs2_zero & 1U;
        dut->sfence_vaddr     = s.sfence_vaddr;
        dut->sfence_asid      = s.sfence_asid & kMask9;
    }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Strictly const VTLB_dv* ONLY)
// ============================================================================
class TLB_InMonitor {
public:
    const VTLB_dv* dut         = nullptr;
    uint64_t       next_seq_id = 1;

    explicit TLB_InMonitor(const VTLB_dv* d) : dut(d) {}

    TLB_InTx sample(uint64_t cycle) {
        TLB_InTx tx;
        tx.cycle            = cycle;
        tx.reset            = dut->reset & 1U;
        tx.req_valid        = dut->req_valid & 1U;
        tx.req_is_store     = dut->req_is_store & 1U;
        tx.req_va           = dut->req_va;
        tx.satp             = dut->satp;
        tx.priv_mode        = dut->priv_mode & 3U;
        tx.mstatus_sum      = dut->mstatus_sum & 1U;
        tx.mstatus_mxr      = dut->mstatus_mxr & 1U;
        tx.mstatus_mprv     = dut->mstatus_mprv & 1U;
        tx.mstatus_mpp      = dut->mstatus_mpp & 3U;

        tx.refill_valid     = dut->refill_valid & 1U;
        tx.refill_vpn       = dut->refill_vpn & kMask20;
        tx.refill_asid      = dut->refill_asid & kMask9;
        tx.refill_ppn       = dut->refill_ppn & kMask20;
        tx.refill_superpage = dut->refill_superpage & 1U;
        tx.refill_global    = dut->refill_global & 1U;
        tx.refill_r         = dut->refill_r & 1U;
        tx.refill_w         = dut->refill_w & 1U;
        tx.refill_x         = dut->refill_x & 1U;
        tx.refill_u         = dut->refill_u & 1U;
        tx.refill_a         = dut->refill_a & 1U;
        tx.refill_d         = dut->refill_d & 1U;

        tx.sfence_valid     = dut->sfence_valid & 1U;
        tx.sfence_rs1_zero  = dut->sfence_rs1_zero & 1U;
        tx.sfence_rs2_zero  = dut->sfence_rs2_zero & 1U;
        tx.sfence_vaddr     = dut->sfence_vaddr;
        tx.sfence_asid      = dut->sfence_asid & kMask9;

        bool active = !tx.reset && (tx.req_valid || tx.refill_valid || tx.sfence_valid);
        tx.seq_id   = active ? next_seq_id++ : 0;
        return tx;
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Strictly const VTLB_dv* ONLY)
// ============================================================================
class TLB_OutMonitor {
public:
    const VTLB_dv* dut = nullptr;
    explicit TLB_OutMonitor(const VTLB_dv* d) : dut(d) {}

    TLB_OutTx sample(uint64_t cycle, uint64_t seq_id) const {
        TLB_OutTx tx;
        tx.cycle      = cycle;
        tx.seq_id     = seq_id;
        tx.tlb_hit    = dut->tlb_hit & 1U;
        tx.tlb_miss   = dut->tlb_miss & 1U;
        tx.pa_ppn     = dut->pa_ppn & kMask20;
        tx.page_fault = dut->page_fault & 1U;
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived Sv32 D-TLB Golden Model)
// ============================================================================
class TLB_Checker {
public:
    struct GoldenEntry {
        bool     valid     = false;
        bool     global_pg = false;
        bool     superpage = false;
        uint16_t asid      = 0;
        uint32_t vpn       = 0;
        uint32_t ppn       = 0;
        bool     r         = false;
        bool     w         = false;
        bool     x         = false;
        bool     u         = false;
        bool     a         = false;
        bool     d         = false;
    };

    std::array<GoldenEntry, kEntries> entries{};
    std::array<uint8_t, kPlruNodes>   plru{};  // 0 = victim left, 1 = victim right

    TLB_InTx last_in{};
    bool     has_last_in = false;

    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int first_fails_printed = 0;

    dv::CoverageCollector cov;

    TLB_Checker() {
        cov.define("bare/satp_mode0", 2);
        cov.define("bare/m_mode_mprv0", 1);
        cov.define("bare/m_mode_mprv1_mppM", 1);
        cov.define("xlat/mprv_mppS", 2);
        cov.define("xlat/mprv_mppU", 2);
        cov.define("xlat/hit_4kb", 10);
        cov.define("xlat/hit_4mb_superpage", 5);
        cov.define("xlat/hit_global_other_asid", 2);
        cov.define("xlat/miss", 10);
        cov.define("perm/load_pass", 10);
        cov.define("perm/store_pass", 10);
        cov.define("perm/load_mxr_pass", 2);
        cov.define("perm/load_s_sum_pass", 2);
        cov.define("perm/fault_r_or_mxr", 2);
        cov.define("perm/fault_w", 2);
        cov.define("perm/fault_u_in_s_nosum", 2);
        cov.define("perm/fault_s_in_u", 2);
        cov.define("perm/fault_svade_a0", 2);
        cov.define("perm/fault_svade_d0_store", 2);
        cov.define("alloc/duplicate_overwrite", 2);
        cov.define("alloc/invalid_first", 16);
        cov.define("alloc/plru_evict", 5);
        cov.define("sfence/mode1_all", 2);
        cov.define("sfence/mode2_asid", 2);
        cov.define("sfence/mode3_va", 2);
        cov.define("sfence/mode4_va_asid", 2);
        cov.define("sfence/suppresses_refill", 2);
        cov.define("ctrl/idle_req_valid0", 2);
        cov.define("ctrl/mid_reset", 1);
    }

    // Binary Tree-PLRU helpers (16 entries -> 4 levels, 15 nodes)
    int plru_victim() const {
        int node = 0;
        int idx  = 0;
        for (int lvl = 0; lvl < 4; ++lvl) {
            uint8_t dir = plru[static_cast<size_t>(node)] & 1U;
            idx  = (idx << 1) | static_cast<int>(dir);
            node = (node << 1) + 1 + static_cast<int>(dir);
        }
        return idx;
    }

    void plru_touch(int idx) {
        int node = 0;
        for (int lvl = 0; lvl < 4; ++lvl) {
            int bit = (idx >> (3 - lvl)) & 1;
            // Point victim away from accessed branch
            plru[static_cast<size_t>(node)] = static_cast<uint8_t>(bit ^ 1);
            node = (node << 1) + 1 + bit;
        }
    }

    static bool va_matches_entry(const GoldenEntry& e, uint32_t va) {
        uint32_t va_vpn1 = (va >> 22) & 0x3FFU;
        uint32_t va_vpn0 = (va >> 12) & 0x3FFU;
        uint32_t e_vpn1  = (e.vpn >> 10) & 0x3FFU;
        uint32_t e_vpn0  = e.vpn & 0x3FFU;
        return (e_vpn1 == va_vpn1) && (e.superpage || (e_vpn0 == va_vpn0));
    }

    int find_cam_match(uint32_t va, uint16_t asid) const {
        for (int i = 0; i < kEntries; ++i) {
            const auto& e = entries[static_cast<size_t>(i)];
            if (e.valid && (e.global_pg || e.asid == asid) && va_matches_entry(e, va)) {
                return i;
            }
        }
        return -1;
    }

    int find_refill_dup(const TLB_InTx& in) const {
        uint32_t r_vpn1 = (in.refill_vpn >> 10) & 0x3FFU;
        uint32_t r_vpn0 = in.refill_vpn & 0x3FFU;
        for (int i = 0; i < kEntries; ++i) {
            const auto& e = entries[static_cast<size_t>(i)];
            if (!e.valid) continue;
            uint32_t e_vpn1 = (e.vpn >> 10) & 0x3FFU;
            uint32_t e_vpn0 = e.vpn & 0x3FFU;
            bool asid_match = e.global_pg || (in.refill_global != 0) || (e.asid == in.refill_asid);
            bool vpn_match  = (e_vpn1 == r_vpn1) &&
                              (e.superpage || (in.refill_superpage != 0) || (e_vpn0 == r_vpn0));
            if (asid_match && vpn_match) return i;
        }
        return -1;
    }

    void write_input(const TLB_InTx& in) {
        last_in     = in;
        has_last_in = true;
    }

    // Check combinational outputs BEFORE posedge clk
    std::string write_output(const TLB_OutTx& out) {
        if (!has_last_in) return "IDLE";
        const auto& in = last_in;

        if (in.reset) {
            return "RESET";
        }

        // Compute expected combinational outputs strictly per TLB.json
        uint8_t eff_priv = (!kIsItlb && in.priv_mode == 3 && in.mstatus_mprv)
                               ? in.mstatus_mpp
                               : in.priv_mode;
        bool satp_sv32 = ((in.satp >> 31) & 1U) != 0;
        bool bare_mode = (!satp_sv32) || (eff_priv == 3);

        uint8_t  exp_hit   = 0;
        uint8_t  exp_miss  = 0;
        uint8_t  exp_fault = 0;
        uint32_t exp_ppn   = 0;
        bool     check_ppn = false;

        if (in.req_valid) {
            if (bare_mode) {
                exp_hit   = 1;
                exp_miss  = 0;
                exp_fault = 0;
                exp_ppn   = (in.req_va >> 12) & kMask20;
                check_ppn = true;

                if (!satp_sv32) cov.hit("bare/satp_mode0");
                else if (in.priv_mode == 3 && !in.mstatus_mprv) cov.hit("bare/m_mode_mprv0");
                else if (in.priv_mode == 3 && in.mstatus_mprv && in.mstatus_mpp == 3) cov.hit("bare/m_mode_mprv1_mppM");
            } else {
                if (in.priv_mode == 3 && in.mstatus_mprv) {
                    if (in.mstatus_mpp == 1) cov.hit("xlat/mprv_mppS");
                    else if (in.mstatus_mpp == 0) cov.hit("xlat/mprv_mppU");
                }
                uint16_t satp_asid = static_cast<uint16_t>((in.satp >> 22) & kMask9);
                int      hit_idx   = find_cam_match(in.req_va, satp_asid);
                if (hit_idx >= 0) {
                    const auto& e = entries[static_cast<size_t>(hit_idx)];
                    exp_hit   = 1;
                    exp_miss  = 0;
                    exp_ppn   = e.superpage
                                    ? ((e.ppn & 0xFFC00U) | ((in.req_va >> 12) & 0x3FFU))
                                    : (e.ppn & kMask20);
                    check_ppn = true;

                    bool priv_ok = (eff_priv == 0) ? e.u : (!e.u || (in.mstatus_sum != 0));
                    bool perm_ok = false;
                    if (in.req_is_store) {
                        perm_ok = e.w && e.a && e.d && priv_ok;
                    } else {
                        perm_ok = (e.r || ((in.mstatus_mxr != 0) && e.x)) && e.a && priv_ok;
                    }
                    exp_fault = perm_ok ? 0 : 1;

                    // Functional coverage
                    if (e.superpage) cov.hit("xlat/hit_4mb_superpage");
                    else cov.hit("xlat/hit_4kb");
                    if (e.global_pg && e.asid != satp_asid) cov.hit("xlat/hit_global_other_asid");

                    if (perm_ok) {
                        if (in.req_is_store) cov.hit("perm/store_pass");
                        else {
                            cov.hit("perm/load_pass");
                            if (!e.r && in.mstatus_mxr && e.x) cov.hit("perm/load_mxr_pass");
                        }
                        if (eff_priv == 1 && e.u && in.mstatus_sum) cov.hit("perm/load_s_sum_pass");
                    } else {
                        if (!e.a) cov.hit("perm/fault_svade_a0");
                        if (in.req_is_store && !e.d) cov.hit("perm/fault_svade_d0_store");
                        if (in.req_is_store && !e.w) cov.hit("perm/fault_w");
                        if (!in.req_is_store && !e.r && !(in.mstatus_mxr && e.x)) cov.hit("perm/fault_r_or_mxr");
                        if (eff_priv == 1 && e.u && !in.mstatus_sum) cov.hit("perm/fault_u_in_s_nosum");
                        if (eff_priv == 0 && !e.u) cov.hit("perm/fault_s_in_u");
                    }
                } else {
                    exp_hit   = 0;
                    exp_miss  = 1;
                    exp_fault = 0;
                    cov.hit("xlat/miss");
                }
            }
        } else {
            exp_hit   = 0;
            exp_miss  = 0;
            exp_fault = 0;
            cov.hit("ctrl/idle_req_valid0");
        }

        // Only count checked sequences on active operations (or req_valid=0 idle checks)
        bool check_this = (in.seq_id != 0) || true;
        if (!check_this) return "IDLE";

        bool ok = (out.tlb_hit == exp_hit) &&
                  (out.tlb_miss == exp_miss) &&
                  (out.page_fault == exp_fault) &&
                  (!check_ppn || (out.pa_ppn == exp_ppn));

        if (in.seq_id != 0) {
            total_checked++;
            if (ok) {
                pass_count++;
                return "PASS";
            } else {
                fail_count++;
                std::ostringstream oss;
                oss << "FAIL [exp H=" << int(exp_hit) << " M=" << int(exp_miss)
                    << " F=" << int(exp_fault);
                if (check_ppn) oss << " PPN=" << dv::fmt_hex(exp_ppn, 5);
                oss << " | got H=" << int(out.tlb_hit) << " M=" << int(out.tlb_miss)
                    << " F=" << int(out.page_fault) << " PPN=" << dv::fmt_hex(out.pa_ppn, 5) << "]";
                if (first_fails_printed < 10) {
                    first_fails_printed++;
                    std::cerr << "[FAIL] cyc=" << out.cycle << " seq=" << out.seq_id
                              << " va=" << dv::fmt_hex32(in.req_va)
                              << " satp=" << dv::fmt_hex32(in.satp)
                              << " priv=" << int(in.priv_mode)
                              << " st=" << int(in.req_is_store)
                              << " sum=" << int(in.mstatus_sum)
                              << " mxr=" << int(in.mstatus_mxr)
                              << " mprv=" << int(in.mstatus_mprv)
                              << " mpp=" << int(in.mstatus_mpp)
                              << " -> " << oss.str() << "\n";
                }
                return oss.str();
            }
        } else {
            // Idle cycle check: verify tlb_hit=0, tlb_miss=0, page_fault=0
            if (!ok) {
                total_checked++;
                fail_count++;
                std::ostringstream oss;
                oss << "FAIL [IDLE expected H=0 M=0 F=0, got H=" << int(out.tlb_hit)
                    << " M=" << int(out.tlb_miss) << " F=" << int(out.page_fault) << "]";
                if (first_fails_printed < 10) {
                    first_fails_printed++;
                    std::cerr << "[FAIL] cyc=" << out.cycle << " IDLE -> " << oss.str() << "\n";
                }
                return oss.str();
            }
            return "IDLE";
        }
    }

    // Advance sequential Golden Model state at posedge clk
    void step_sequential() {
        if (!has_last_in) return;
        const auto& in = last_in;

        if (in.reset) {
            bool had_valid = false;
            for (const auto& e : entries) {
                if (e.valid) had_valid = true;
            }
            if (had_valid) cov.hit("ctrl/mid_reset");
            entries.fill(GoldenEntry{});
            plru.fill(0);
            return;
        }

        if (in.sfence_valid) {
            if (in.refill_valid) cov.hit("sfence/suppresses_refill");

            if (in.sfence_rs1_zero && in.sfence_rs2_zero) {
                cov.hit("sfence/mode1_all");
                for (auto& e : entries) e.valid = false;
            } else if (in.sfence_rs1_zero && !in.sfence_rs2_zero) {
                cov.hit("sfence/mode2_asid");
                for (auto& e : entries) {
                    if (e.valid && !e.global_pg && e.asid == in.sfence_asid) {
                        e.valid = false;
                    }
                }
            } else if (!in.sfence_rs1_zero && in.sfence_rs2_zero) {
                cov.hit("sfence/mode3_va");
                for (auto& e : entries) {
                    if (e.valid && va_matches_entry(e, in.sfence_vaddr)) {
                        e.valid = false;
                    }
                }
            } else {
                cov.hit("sfence/mode4_va_asid");
                for (auto& e : entries) {
                    if (e.valid && !e.global_pg &&
                        e.asid == in.sfence_asid &&
                        va_matches_entry(e, in.sfence_vaddr)) {
                        e.valid = false;
                    }
                }
            }
            return;
        }

        // Track translated CAM hit for PLRU update
        uint8_t eff_priv = (!kIsItlb && in.priv_mode == 3 && in.mstatus_mprv)
                               ? in.mstatus_mpp
                               : in.priv_mode;
        bool satp_sv32 = ((in.satp >> 31) & 1U) != 0;
        bool bare_mode = (!satp_sv32) || (eff_priv == 3);
        int  cam_hit_idx = -1;
        if (in.req_valid && !bare_mode) {
            uint16_t satp_asid = static_cast<uint16_t>((in.satp >> 22) & kMask9);
            cam_hit_idx = find_cam_match(in.req_va, satp_asid);
        }

        if (in.refill_valid) {
            // Priority: 1. existing matching entry, 2. lowest invalid index, 3. Tree-PLRU victim
            int target = find_refill_dup(in);
            if (target >= 0) {
                cov.hit("alloc/duplicate_overwrite");
            } else {
                for (int i = 0; i < kEntries; ++i) {
                    if (!entries[static_cast<size_t>(i)].valid) {
                        target = i;
                        cov.hit("alloc/invalid_first");
                        break;
                    }
                }
            }
            if (target < 0) {
                target = plru_victim();
                cov.hit("alloc/plru_evict");
            }

            auto& e     = entries[static_cast<size_t>(target)];
            e.valid     = true;
            e.global_pg = (in.refill_global != 0);
            e.superpage = (in.refill_superpage != 0);
            e.asid      = in.refill_asid & kMask9;
            e.vpn       = in.refill_vpn & kMask20;
            e.ppn       = in.refill_ppn & kMask20;
            e.r         = (in.refill_r != 0);
            e.w         = (in.refill_w != 0);
            e.x         = (in.refill_x != 0);
            e.u         = (in.refill_u != 0);
            e.a         = (in.refill_a != 0);
            e.d         = (in.refill_d != 0);
            plru_touch(target);
        } else if (cam_hit_idx >= 0) {
            plru_touch(cam_hit_idx);
        }
    }
};

// ============================================================================
// Trace Column Formatting Helper
// ============================================================================
static std::string format_trace_cols(const TLB_InTx& in, const TLB_OutTx& out) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(in.seq_id, in.reset != 0) << "|";

    std::string op_str = "   IDLE   ";
    if (in.reset) op_str = "  RESET   ";
    else if (in.sfence_valid && in.refill_valid) op_str = "  SF+REF  ";
    else if (in.sfence_valid) op_str = "  SFENCE  ";
    else if (in.refill_valid) op_str = "  REFILL  ";
    else if (in.req_valid) op_str = in.req_is_store ? "  STORE   " : "   LOAD   ";
    oss << op_str << "|";

    if (in.reset) {
        oss << "     -      |     -      |    -    |        -        |";
    } else if (in.sfence_valid) {
        oss << " " << dv::fmt_hex32(in.sfence_vaddr) << " | ASID="
            << dv::fmt_hex(in.sfence_asid, 3) << " | r1=" << int(in.sfence_rs1_zero)
            << "r2=" << int(in.sfence_rs2_zero) << " |        -        |";
    } else if (in.refill_valid) {
        oss << " V=" << dv::fmt_hex(in.refill_vpn, 5) << "  | P="
            << dv::fmt_hex(in.refill_ppn, 5) << "  | A=" << dv::fmt_hex(in.refill_asid, 3)
            << " | " << (in.refill_superpage ? "4M" : "4K")
            << (in.refill_global ? "G " : "- ")
            << (in.refill_r ? 'R' : '-') << (in.refill_w ? 'W' : '-')
            << (in.refill_x ? 'X' : '-') << (in.refill_u ? 'U' : '-')
            << (in.refill_a ? 'A' : '-') << (in.refill_d ? 'D' : '-') << "     |";
    } else if (in.req_valid) {
        const char* pnames[4] = {"U", "S", "?", "M"};
        oss << " " << dv::fmt_hex32(in.req_va) << " | " << dv::fmt_hex32(in.satp)
            << " | " << pnames[in.priv_mode & 3]
            << (in.mstatus_sum ? "S" : "-")
            << (in.mstatus_mxr ? "X" : "-")
            << (in.mstatus_mprv ? pnames[in.mstatus_mpp & 3] : "-")
            << "    | "
            << int(out.tlb_hit) << " " << int(out.tlb_miss) << " " << int(out.page_fault)
            << "  " << dv::fmt_hex(out.pa_ppn, 5) << "  |";
    } else {
        oss << "     -      |     -      |    -    | "
            << int(out.tlb_hit) << " " << int(out.tlb_miss) << " " << int(out.page_fault)
            << "     -     |";
    }
    return oss.str();
}

// ============================================================================
// Main Simulation Entry Point
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../TLB.trace");
    dv::SimContext<VTLB_dv> sim(opt.vcd_trace, "TLB_waveform.vcd");

    TLB_Generator  gen;
    gen.generate(opt.seed, opt.len);

    TLB_Driver     drv(sim.dut.get());
    TLB_InMonitor  in_mon(sim.dut.get());
    TLB_OutMonitor out_mon(sim.dut.get());
    TLB_Checker    chk;
    dv::CycleTraceLogger log;

    const std::string hdr =
        "   Cycle    |  SeqID   |    Op    |  VA / VPN  | SATP / PPN |  Mode   | H M F   PA_PPN  | Event & Verdict";
    const std::string sep =
        "------------+----------+----------+------------+------------+---------+-----------------+-------------------------";
    if (!log.open(opt.trace_file_path, "TLB", opt.seed, hdr, sep, 122, 10)) {
        return 1;
    }

    // Initialize clock low
    sim.dut->clk = 0;

    while (gen.has_next()) {
        TLB_Stim stim = gen.next();
        drv.drive(stim);

        // Evaluate combinational lookup before rising clock edge
        sim.eval();

        // Passive monitors observe DUT pins only
        TLB_InTx  in_tx  = in_mon.sample(sim.cycle);
        TLB_OutTx out_tx = out_mon.sample(sim.cycle, in_tx.seq_id);

        chk.write_input(in_tx);
        std::string verdict = chk.write_output(out_tx);

        // Cycle-collapsed logging
        bool is_fail     = dv::CycleTraceLogger::is_fail_verdict(verdict) && (verdict != "RESET") && (verdict != "IDLE");
        bool collapsible = (in_tx.reset != 0) || (in_tx.seq_id == 0 && !is_fail);
        std::string key  = in_tx.reset ? "RESET" : "IDLE";
        std::string cols = format_trace_cols(in_tx, out_tx);
        std::string ev   = is_fail ? verdict : (in_tx.reset ? "DUT Reset" : (in_tx.seq_id == 0 ? "IDLE" : (stim.desc + " -> " + verdict)));
        log.log_row(sim.cycle, collapsible, key, cols, ev);

        // Rising clock edge updates DUT sequential state & Golden Model state
        sim.tick();
        chk.step_sequential();
    }

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);

    chk.cov.write_json(opt.cov_out_path, "TLB", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    std::ostringstream cov_str;
    cov_str << chk.cov.covered_bins() << "/" << chk.cov.total_bins() << " bins hit";
    dv::print_dv_summary("TLB", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Memory/TLB/TLB.trace",
                         {{"Functional Coverage", cov_str.str()}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
