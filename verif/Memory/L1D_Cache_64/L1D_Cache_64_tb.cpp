// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: L1D_Cache_64 (Memory)
// Location: verif/Memory/L1D_Cache_64/L1D_Cache_64_tb.cpp
// Generated strictly from RTL Documentation:
//   - docs/rtl_docs_db/Memory/L1D_Cache_64.json
// ============================================================================

#include "VL1D_Cache_64_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

using namespace dv::axi4;

enum AxiFaultKind : uint8_t {
    FAULT_NONE   = 0,
    FAULT_R_B0   = 1,  // Fault on read beat 0 (or single-beat UC read)
    FAULT_R_B1   = 2,  // Fault on read beat 1 (cacheable 2-beat refill)
    FAULT_R_BOTH = 3,  // Fault on both read beats
    FAULT_B      = 4   // Fault on write B response (UC single-beat write)
};

static inline uint32_t make_pa(uint32_t va, uint32_t pa_ppn) {
    return ((pa_ppn & 0xFFFFFU) << 12) | (va & 0xFFFU);
}

static inline std::string fmt_hex20(uint32_t v) {
    std::ostringstream oss;
    oss << "0x" << std::uppercase << std::hex << std::setw(5) << std::setfill('0') << (v & 0xFFFFFU);
    return oss.str();
}

struct L1D_InTx {
    uint64_t     seq_id = 0, start_cycle = 0;
    uint8_t      req_valid = 0, uncacheable = 0, write_en = 0, write_strb = 0;
    uint32_t     addr = 0;
    uint64_t     write_data = 0;
    uint32_t     pa_ppn = 0;
    uint8_t      tlb_hit = 1, page_fault = 0;
    uint8_t      tlb_miss_cycles = 0;
    uint32_t     stale_ppn = 0xBAD00U;
    AxiMode      axi_mode = AXI_FAST;
    AxiFaultKind fault_kind = FAULT_NONE;
    uint8_t      fault_resp = 0;  // 2 = SLVERR, 3 = DECERR
    std::string  tag;
};

struct L1D_OutTx {
    uint64_t seq_id = 0, complete_cycle = 0, latency_cycles = 0;
    uint64_t tlb_wait_cycles = 0;
    uint64_t read_data = 0;
    uint8_t  stall = 0, bus_fault = 0;
    uint8_t  resolved_tlb_hit = 0, resolved_page_fault = 0;
    uint32_t resolved_pa_ppn = 0;
    bool     tlb_resolved = false;
    int      perf_miss_cnt = 0;
    bool     saw_axi_ar = false, saw_ar_wait = false, saw_r_wait = false;
    bool     saw_axi_uc_aw = false, saw_aw_wait = false, saw_w_wait = false, saw_b_wait = false;
    bool     saw_axi_err = false;
    bool     saw_vb_started = false, vb_busy_at_launch = false, completed_during_vb = false;
};

// ============================================================================
// 1. GENERATOR: Directed, VB, Coherency, Uncacheable MMIO, Bus Faults,
//               Zero-Synonym VIPT Tagging, TLB Miss/Page Fault & Random
// ============================================================================
class L1D_Cache_64_Generator {
public:
    std::queue<L1D_InTx> q;

    static L1D_InTx make_tx(uint8_t req_valid, uint8_t uc, uint8_t we, uint8_t strb,
                            uint32_t va, uint64_t wdata, uint32_t pa_ppn,
                            uint8_t tlb_hit, uint8_t pf, uint8_t tlb_wait,
                            AxiMode m, AxiFaultKind fk, uint8_t fresp, const std::string& tag) {
        L1D_InTx tx{};
        tx.req_valid       = req_valid;
        tx.uncacheable     = uc;
        tx.write_en        = we;
        tx.write_strb      = strb;
        tx.addr            = va;
        tx.write_data      = wdata;
        tx.pa_ppn          = pa_ppn & 0xFFFFFU;
        tx.tlb_hit         = tlb_hit;
        tx.page_fault      = pf;
        tx.tlb_miss_cycles = tlb_wait;
        tx.stale_ppn       = (pa_ppn ^ 0x5A5A5U) & 0xFFFFFU;
        tx.axi_mode        = m;
        tx.fault_kind      = fk;
        tx.fault_resp      = fresp;
        tx.tag             = tag;
        return tx;
    }

    void push_load(uint32_t addr, const std::string& tag = "LOAD", AxiMode m = AXI_FAST,
                   AxiFaultKind fk = FAULT_NONE, uint8_t fresp = 0) {
        q.push(make_tx(1, 0, 0, 0, addr, 0, addr >> 12, 1, 0, 0, m, fk, fresp, tag));
    }
    void push_store(uint32_t addr, uint8_t strb, uint64_t data, const std::string& tag = "STORE",
                    AxiMode m = AXI_FAST, AxiFaultKind fk = FAULT_NONE, uint8_t fresp = 0) {
        q.push(make_tx(1, 0, 1, strb, addr, data, addr >> 12, 1, 0, 0, m, fk, fresp, tag));
    }
    void push_uc_load(uint32_t addr, const std::string& tag = "UC_LD", AxiMode m = AXI_FAST,
                      AxiFaultKind fk = FAULT_NONE, uint8_t fresp = 0) {
        q.push(make_tx(1, 1, 0, 0, addr, 0, addr >> 12, 1, 0, 0, m, fk, fresp, tag));
    }
    void push_uc_store(uint32_t addr, uint8_t strb, uint64_t data, const std::string& tag = "UC_ST",
                       AxiMode m = AXI_FAST, AxiFaultKind fk = FAULT_NONE, uint8_t fresp = 0) {
        q.push(make_tx(1, 1, 1, strb, addr, data, addr >> 12, 1, 0, 0, m, fk, fresp, tag));
    }
    void push_vipt(uint8_t uc, uint8_t we, uint8_t strb, uint32_t va, uint64_t wdata,
                   uint32_t pa_ppn, uint8_t tlb_hit, uint8_t pf, uint8_t tlb_wait,
                   const std::string& tag, AxiMode m = AXI_FAST,
                   AxiFaultKind fk = FAULT_NONE, uint8_t fresp = 0) {
        q.push(make_tx(1, uc, we, strb, va, wdata, pa_ppn, tlb_hit, pf, tlb_wait, m, fk, fresp, tag));
    }
    void push_idle(AxiMode m = AXI_FAST) {
        q.push(make_tx(0, 0, 0, 0, 0, 0, 0, 1, 0, 0, m, FAULT_NONE, 0, "Idle"));
    }

    void generate_all(uint32_t seed, uint64_t len_override = 0) {
        // A. Cold read miss + warm/B2B hits
        push_load(0x80000000U); push_load(0x80000000U); push_load(0x80000008U); push_load(0x80000000U);

        // B. SB/SH/SW/SD/zero-strb store hits + turnaround readbacks
        push_store(0x80000000U, 0xFFU, 0x1122334455667788ULL); push_load(0x80000000U);
        push_store(0x80000000U, 0x01U, 0x00000000000000AAULL);
        push_store(0x80000000U, 0x80U, 0xBB00000000000000ULL); push_load(0x80000000U);
        push_store(0x80000000U, 0x0CU, 0x00000000DEAD0000ULL);
        push_store(0x80000000U, 0xF0U, 0xCAFEBABE00000000ULL);
        push_store(0x80000000U, 0x00U, 0xFFFFFFFFFFFFFFFFULL); push_load(0x80000000U);
        push_store(0x80000008U, 0x0FU, 0x0000000012345678ULL); push_load(0x80000008U);
        push_idle();

        // C. Cold write miss (write-allocate + partial strobe)
        push_store(0x80000100U, 0x0FU, 0xAAAAAAAA55AA55AAULL);
        push_load(0x80000100U); push_load(0x80000108U);

        // D. 4-Way PLRU fill, overlapped dirty eviction & verify (Set 5)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x80000050U + w * 0x400U;
            push_store(a,     0xFFU, 0xA000000000001111ULL | (uint64_t(w) << 32));
            push_store(a + 8, 0xFFU, 0xB000000000002222ULL | (uint64_t(w) << 32));
        }
        push_store(0x80000050U + 4 * 0x400U, 0xFFU, 0xC000000400009999ULL);
        push_load(0x80000050U + 5 * 0x400U);
        for (uint32_t t = 0; t < 6; ++t) {
            push_load(0x80000050U + t * 0x400U);
            push_load(0x80000050U + t * 0x400U + 8);
        }

        // E. Decoupled background victim drain + concurrent CPU hits (Set 6)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x80000060U + w * 0x400U;
            push_store(a,     0xFFU, 0x5600000000000001ULL | (uint64_t(w) << 16));
            push_store(a + 8, 0xFFU, 0x5600000000000002ULL | (uint64_t(w) << 16));
        }
        push_load(0x80000060U + 4 * 0x400U, "SlowVB", AXI_SLOW_WR);
        push_store(0x80000060U + 4 * 0x400U, 0xFFU, 0x1111222233334444ULL, "HitDuringVB", AXI_SLOW_WR);
        push_load(0x80000060U + 4 * 0x400U, "HitDuringVB", AXI_SLOW_WR);
        push_store(0x80000060U + 4 * 0x400U + 8, 0xF0U, 0xFEEDFACE00000000ULL, "HitDuringVB", AXI_SLOW_WR);
        push_load(0x80000060U + 4 * 0x400U + 8, "HitDuringVB", AXI_SLOW_WR);
        push_load(0x80000000U, "HitDuringVB Set0", AXI_SLOW_WR);
        for (uint32_t t = 0; t < 5; ++t) {
            push_load(0x80000060U + t * 0x400U); push_load(0x80000060U + t * 0x400U + 8);
        }

        // F. Victim buffer full stall (3 back-to-back dirty misses with AXI_SLOW_WR, Set 7)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x80000070U + w * 0x400U;
            push_store(a,     0xFFU, 0x570000000000AAA0ULL | (uint64_t(w) << 16));
            push_store(a + 8, 0xFFU, 0x570000000000BBB0ULL | (uint64_t(w) << 16));
        }
        push_store(0x80000070U + 4 * 0x400U, 0xFFU, 0x570400000000CAFEULL, "VBFull1", AXI_SLOW_WR);
        push_load(0x80000070U + 5 * 0x400U, "VBFull2", AXI_SLOW_WR);
        push_store(0x80000070U + 6 * 0x400U, 0xFFU, 0x570600000000BABEULL, "VBFull3", AXI_SLOW_WR);
        for (uint32_t t = 0; t < 7; ++t) {
            push_load(0x80000070U + t * 0x400U); push_load(0x80000070U + t * 0x400U + 8);
        }

        // G. Same-address victim buffer coherency guard (`vb_addr_conflict` on Load & Store)
        for (uint32_t base : {0x80000080U, 0x80000090U}) {
            push_store(base,     0xFFU, 0xD1A1C0DE00008001ULL);
            push_store(base + 8, 0xFFU, 0xD1A2C0DE00008002ULL);
            push_load(base + 1 * 0x400U); push_load(base + 2 * 0x400U); push_load(base + 3 * 0x400U);
            push_load(base + 4 * 0x400U, "EvictTag0Slow", AXI_SLOW_WR);
            if (base == 0x80000080U) push_load(base, "VBConflictLoad", AXI_SLOW_WR);
            else                     push_store(base, 0x0FU, 0xFFFFFFFFDEADBEEFULL, "VBConflictStore", AXI_SLOW_WR);
            push_load(base); push_load(base + 8);
        }

        // H. Max set index boundary (Set 63 = 0x3F0)
        push_store(0x800003F0U, 0xFFU, 0xFEEDC0DE12345678ULL);
        push_store(0x800003F8U, 0xFFU, 0x87654321CAFEBABEULL);
        push_load(0x800003F0U); push_load(0x800003F8U);

        // I. Uncacheable MMIO Bypass (Reads, Writes, Byte Strobes, Non-Allocation & VB Serialization)
        push_uc_load(0x10000000U, "UC_Read0");
        push_uc_load(0x10000008U, "UC_Read1");
        push_uc_load(0x10000004U, "UC_ReadUnalign");
        push_uc_store(0x10000000U, 0xFFU, 0x123456789ABCDEF0ULL, "UC_WriteFull");
        push_uc_load(0x10000000U, "UC_ReadBack0");
        push_uc_store(0x10000000U, 0x0FU, 0xFFFFFFFFDEADFACEULL, "UC_WriteLo");
        push_uc_store(0x10000000U, 0xF0U, 0xCAFEBABE00000000ULL, "UC_WriteHi");
        push_uc_store(0x10000004U, 0x01U, 0x000000000000005AULL, "UC_WriteByteUnalign");
        push_uc_store(0x10000000U, 0x00U, 0xFFFFFFFFFFFFFFFFULL, "UC_WriteZeroStrb");
        push_uc_load(0x10000000U, "UC_ReadBack1");
        push_uc_store(0x10000008U, 0x5AU, 0xA1B2C3D4E5F60718ULL, "UC_WriteMask5A");
        push_uc_load(0x10000008U, "UC_ReadBack2");

        // Non-allocation proof: UC store+load to 0x10000100, then cacheable load must MISS
        push_uc_store(0x10000100U, 0xFFU, 0x0102030405060708ULL, "UC_NoAllocSt");
        push_uc_load(0x10000100U, "UC_NoAllocLd");
        push_load(0x10000100U, "VerifyMissAfterUC");  // Must be a cacheable miss (9c, perf_miss=1)

        // UC Read and UC Write issued while Victim Buffer is draining (Set 11)
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x800000B0U + w * 0x400U;
            push_store(a, 0xFFU, 0x5B00000000000011ULL | (uint64_t(w) << 16));
        }
        push_load(0x800000B0U + 4 * 0x400U, "EvictForUCRead", AXI_SLOW_WR);
        push_uc_load(0x10000000U, "UC_ReadDuringVB", AXI_SLOW_WR);
        push_load(0x800000B0U + 5 * 0x400U, "EvictForUCWrite", AXI_SLOW_WR);
        push_uc_store(0x10000010U, 0xFFU, 0xBEEFCAFE12344321ULL, "UC_WriteDuringVB", AXI_SLOW_WR);
        push_uc_load(0x10000010U, "UC_ReadAfterVB");
        // Deterministic UC_AW_START overlapping stalled VB_AW_START (AW backpressure >= 10c)
        push_load(0x800000B0U + 6 * 0x400U, "EvictForUCAWOverlap", AXI_FIXED);
        push_uc_store(0x10000018U, 0xFFU, 0xCAFEBABE56788765ULL, "UC_WriteDuringVBAW", AXI_FIXED);
        push_uc_load(0x10000018U, "UC_ReadAfterVBAW");

        // J. AXI4 Bus Fault Propagation (`cpu_bus_fault`) — UC & Cacheable Refill Suppression
        // J1. Uncacheable Read SLVERR (2) & DECERR (3) + recovery
        push_uc_load(0x10000020U, "UC_RdSLVERR", AXI_FAST, FAULT_R_B0, 2);
        push_uc_load(0x10000020U, "UC_RdRecover1");
        push_uc_load(0x10000028U, "UC_RdDECERR", AXI_FAST, FAULT_R_B0, 3);
        push_uc_load(0x10000028U, "UC_RdRecover2");

        // J2. Uncacheable Write SLVERR (2) & DECERR (3) + recovery & non-corruption check
        push_uc_store(0x10000030U, 0xFFU, 0x1111111122222222ULL, "UC_WrInit");
        push_uc_store(0x10000030U, 0xFFU, 0xBAD0BAD0BAD0BAD0ULL, "UC_WrSLVERR", AXI_FAST, FAULT_B, 2);
        push_uc_load(0x10000030U, "UC_WrVerifyUnchanged1");
        push_uc_store(0x10000030U, 0x0FU, 0xDEADDEADDEADDEADULL, "UC_WrDECERR", AXI_FAST, FAULT_B, 3);
        push_uc_load(0x10000030U, "UC_WrVerifyUnchanged2");

        // J3. Cacheable clean load miss faults (beat 0 SLVERR, beat 1 DECERR, both beats SLVERR)
        //     + verify Tag/valid allocation was suppressed (subsequent load MUST MISS!)
        push_load(0x80005000U, "RefillErrB0", AXI_FAST, FAULT_R_B0, 2);
        push_load(0x80005000U, "RefillMissAfterErrB0");
        push_load(0x80005010U, "RefillErrB1", AXI_FAST, FAULT_R_B1, 3);
        push_load(0x80005010U, "RefillMissAfterErrB1");
        push_load(0x80005020U, "RefillErrBoth", AXI_FAST, FAULT_R_BOTH, 2);
        push_load(0x80005020U, "RefillMissAfterErrBoth");

        // J4. Cacheable clean store miss fault -> no allocation, store not committed
        push_store(0x80005030U, 0xFFU, 0xDEAD0000BEEF0000ULL, "StoreRefillErr", AXI_FAST, FAULT_R_B1, 2);
        push_load(0x80005030U, "StoreMissAfterErr");

        // J5. Cacheable dirty miss with refill fault (Set 12) -> dirty victim evicted, faulting line not allocated
        for (uint32_t w = 0; w < 4; ++w) {
            uint32_t a = 0x800000C0U + w * 0x400U;
            push_store(a,     0xFFU, 0x5C00000000001000ULL | (uint64_t(w) << 16));
            push_store(a + 8, 0xFFU, 0x5C00000000002000ULL | (uint64_t(w) << 16));
        }
        push_load(0x800000C0U + 4 * 0x400U, "DirtyRefillErr", AXI_FAST, FAULT_R_B1, 3);
        // Verify faulting line was not allocated (must miss on retry) and all 4 dirty lines are intact
        push_load(0x800000C0U + 4 * 0x400U, "DirtyRefillRetry");
        for (uint32_t w = 0; w < 4; ++w) {
            push_load(0x800000C0U + w * 0x400U);
            push_load(0x800000C0U + w * 0x400U + 8);
        }

        // J6. Cacheable clean valid victim + refill fault (Set 13) -> victim must be invalidated, never return corrupted data
        for (uint32_t w = 0; w < 4; ++w) {
            push_load(0x800000D0U + w * 0x400U, "CleanVictimFill");
        }
        push_load(0x800000D0U + 4 * 0x400U, "CleanVictimRefillErr", AXI_FAST, FAULT_R_B1, 2);
        for (uint32_t w = 0; w < 4; ++w) {
            push_load(0x800000D0U + w * 0x400U, "CleanVictimVerify");
            push_load(0x800000D0U + w * 0x400U + 8, "CleanVictimVerify");
        }

        // L. Zero-Synonym VIPT Physical Tagging, TLB Miss Stalling & Page Fault Suppression
        // L1. Non-identity VIPT translation + 4-way dirty eviction to physical address (Set 20 = 0x140)
        for (uint32_t w = 0; w < 4; ++w) {
            push_vipt(0, 1, 0xFFU, 0x00010140U, 0x9100000000001000ULL | (uint64_t(w) << 16),
                      0x80020U + w, 1, 0, 0, "VIPT_DirtyFill");
            push_vipt(0, 1, 0xFFU, 0x00010148U, 0x9200000000002000ULL | (uint64_t(w) << 16),
                      0x80020U + w, 1, 0, 0, "VIPT_DirtyFillHi");
        }
        // Evict one translated dirty line using a 5th PPN at the same VA
        push_vipt(0, 0, 0, 0x00010140U, 0, 0x80024U, 1, 0, 0, "VIPT_DirtyEvict");
        // Verify all 5 physical lines (including evicted dirty line written back to PA, not VA!)
        for (uint32_t w = 0; w < 5; ++w) {
            push_vipt(0, 0, 0, 0x00010140U, 0, 0x80020U + w, 1, 0, 0, "VIPT_VerifyLo");
            push_vipt(0, 0, 0, 0x00010148U, 0, 0x80020U + w, 1, 0, 0, "VIPT_VerifyHi");
        }

        // L2. Zero-Synonym VIPT Aliasing: Different VAs -> Same PA MUST HIT (Set 21 = 0x150)
        push_vipt(0, 1, 0xFFU, 0x10000150U, 0xCAFE12345678BEEFULL, 0x80030U, 1, 0, 0, "VIPT_AliasSt1");
        push_vipt(0, 0, 0,     0x20000150U, 0,                     0x80030U, 1, 0, 0, "VIPT_AliasLdHit");
        push_vipt(0, 1, 0x0FU, 0x30000150U, 0xFFFFFFFF11223344ULL, 0x80030U, 1, 0, 0, "VIPT_AliasStHit");
        push_vipt(0, 0, 0,     0x10000150U, 0,                     0x80030U, 1, 0, 0, "VIPT_AliasLdBack");
        // Verify va[11:10] are part of the 22-bit physical tag (same PPN, same Set 21, 4 distinct va[11:10])
        for (uint32_t qtr = 0; qtr < 4; ++qtr) {
            uint32_t va = 0x10000150U | (qtr << 10);
            push_vipt(0, 1, 0xFFU, va, 0x4400000000000000ULL | (uint64_t(qtr) << 8), 0x80031U, 1, 0, 0, "VIPT_Va11_10_St");
        }
        for (uint32_t qtr = 0; qtr < 4; ++qtr) {
            uint32_t va = 0x20000150U | (qtr << 10);  // Different VA page, same PPN + va[11:10] -> HIT!
            push_vipt(0, 0, 0, va, 0, 0x80031U, 1, 0, 0, "VIPT_Va11_10_Ld");
        }

        // L3. Same VA -> Different PPN MUST NOT falsely hit (Set 22 = 0x160)
        push_vipt(0, 1, 0xFFU, 0x40000160U, 0x1111222233334444ULL, 0x80040U, 1, 0, 0, "VIPT_DiffPA_St");
        push_vipt(0, 0, 0,     0x40000160U, 0,                     0x80041U, 1, 0, 0, "VIPT_DiffPA_Miss");
        push_vipt(0, 0, 0,     0x40000160U, 0,                     0x80040U, 1, 0, 0, "VIPT_DiffPA_Hit");

        // L4. Translated Uncacheable MMIO (Non-Identity PPN)
        push_vipt(1, 1, 0xFFU, 0xF0000040U, 0xAABBCCDDEEFF0011ULL, 0x10001U, 1, 0, 0, "VIPT_UC_St");
        push_vipt(1, 0, 0,     0xE0000040U, 0,                     0x10001U, 1, 0, 0, "VIPT_UC_LdAlias");
        push_vipt(1, 1, 0x0FU, 0xD0000040U, 0x0000000055667788ULL, 0x10001U, 1, 0, 0, "VIPT_UC_StPart");
        push_vipt(1, 0, 0,     0xF0000040U, 0,                     0x10001U, 1, 0, 0, "VIPT_UC_LdBack");

        // L5. TLB Miss Stalling (`!cpu_tlb_hit && !cpu_page_fault`) -> resolves to `cpu_tlb_hit=1`
        push_vipt(0, 0, 0,     0x50000170U, 0,                     0x80050U, 1, 0, 3, "TLBMiss_ColdLd");
        push_vipt(0, 0, 0,     0x50000170U, 0,                     0x80050U, 1, 0, 2, "TLBMiss_WarmLd");
        push_vipt(0, 1, 0xFFU, 0x50000170U, 0x7777666655554444ULL, 0x80050U, 1, 0, 4, "TLBMiss_WarmSt");
        push_vipt(0, 0, 0,     0x50000170U, 0,                     0x80050U, 1, 0, 0, "TLBMiss_VerifySt");
        push_vipt(1, 1, 0xFFU, 0xF0000048U, 0x13572468ACE0BDF1ULL, 0x10001U, 1, 0, 3, "TLBMiss_UC_St");
        push_vipt(1, 0, 0,     0xF0000048U, 0,                     0x10001U, 1, 0, 2, "TLBMiss_UC_Ld");
        // TLB miss while Victim Buffer is draining (Set 23 = 0x170)
        for (uint32_t w = 0; w < 4; ++w) {
            push_vipt(0, 1, 0xFFU, 0x50000180U, 0x8800000000000001ULL | (uint64_t(w) << 16),
                      0x80060U + w, 1, 0, 0, "TLBMissVB_Fill");
        }
        push_vipt(0, 0, 0, 0x50000180U, 0, 0x80064U, 1, 0, 0, "TLBMissVB_Evict", AXI_SLOW_WR);
        push_vipt(0, 0, 0, 0x50000170U, 0, 0x80050U, 1, 0, 3, "TLBMiss_DuringVB", AXI_SLOW_WR);

        // L6. Page Fault Suppression (`cpu_page_fault = 1`, immediate & delayed, tlb_hit=0 & tlb_hit=1)
        // Cold load page fault (tlb_hit=0, pf=1) -> must suppress allocation (next valid load must miss!)
        push_vipt(0, 0, 0,     0x60000190U, 0,                     0x80070U, 0, 1, 0, "PF_Imm_ColdLd");
        push_vipt(0, 0, 0,     0x60000190U, 0,                     0x80070U, 1, 0, 0, "PF_VerifyNoAlloc");
        // Permission fault on warm cached line (tlb_hit=1, pf=1) -> store must NOT overwrite cached line!
        push_vipt(0, 1, 0xFFU, 0x60000190U, 0xBAD0BAD0BAD0BAD0ULL, 0x80070U, 1, 1, 0, "PF_Perm_WarmSt");
        push_vipt(0, 0, 0,     0x60000190U, 0,                     0x80070U, 1, 0, 0, "PF_VerifyUnchanged");
        // Page fault on uncacheable MMIO store & load -> no AXI AW/AR, MMIO untouched
        push_vipt(1, 1, 0xFFU, 0xF0000048U, 0xDEADDEADDEADDEADULL, 0x10001U, 1, 1, 0, "PF_Perm_UC_St");
        push_vipt(1, 0, 0,     0xF0000048U, 0,                     0x10001U, 0, 1, 0, "PF_Imm_UC_Ld");
        push_vipt(1, 0, 0,     0xF0000048U, 0,                     0x10001U, 1, 0, 0, "PF_VerifyUCUnchanged");
        // Delayed page faults after PTW / TLB miss stall cycles
        push_vipt(0, 1, 0xFFU, 0x60000190U, 0xFEEDFACE00000000ULL, 0x80070U, 0, 1, 3, "PF_Delay_WarmSt");
        push_vipt(0, 0, 0,     0x60000190U, 0,                     0x80070U, 1, 0, 0, "PF_DelayVerifyUnchanged");
        push_vipt(1, 0, 0,     0xF0000048U, 0,                     0x10001U, 0, 1, 2, "PF_Delay_UC_Ld");

        // K. Seeded random-length weighted stress bank (Cacheable + Uncacheable + VIPT + TLB + Faults + BP)
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(160, 300, len_override);
        static constexpr uint32_t RSETS[4] = {10, 20, 30, 40};
        static constexpr uint8_t  STRBS[8] = {0x01U, 0x02U, 0x03U, 0x0CU, 0x0FU, 0xF0U, 0xFFU, 0x5AU};
        for (uint64_t i = 0; i < rand_len; ++i) {
            AxiMode mode = (i < 40) ? AXI_FAST : ((i < 85) ? AXI_SLOW_WR : AXI_RAND_BP);
            uint8_t tlb_wait = rng.chance(15) ? static_cast<uint8_t>(rng.range_u32(1, 4)) : 0;
            bool    pf       = rng.chance(8);
            uint8_t tlb_hit  = pf ? static_cast<uint8_t>(rng.chance(50) ? 1 : 0) : 1;
            uint32_t roll = rng.range_u32(0, 99);
            if (roll < 15) {
                // Uncacheable MMIO access in PA 0x10000200..0x1000027F (with optional VIPT VA remapping)
                uint32_t off   = (rng.range_u32(0, 15) * 8U) + rng.range_u32(0, 7);
                uint32_t va    = (rng.chance(40) ? 0xF0000000U : 0x10000000U) | 0x200U | off;
                uint32_t ppn   = 0x10000U;
                bool inject_err = !pf && rng.chance(15);
                uint8_t rcode = rng.chance(50) ? 2 : 3;
                if (rng.chance(50)) {
                    push_vipt(1, 1, STRBS[rng.range_u32(0, 7)], va, rng.u64(), ppn, tlb_hit, pf ? 1 : 0, tlb_wait,
                              "RandUCST", mode, inject_err ? FAULT_B : FAULT_NONE, inject_err ? rcode : 0);
                } else {
                    push_vipt(1, 0, 0, va, 0, ppn, tlb_hit, pf ? 1 : 0, tlb_wait,
                              "RandUCLD", mode, inject_err ? FAULT_R_B0 : FAULT_NONE, inject_err ? rcode : 0);
                }
            } else {
                // Cacheable access across 4 sets x 6 competing physical tags (with VIPT VA aliasing)
                uint32_t tag_sel = rng.range_u32(0, 5);
                uint32_t pa_off  = ((tag_sel & 3U) << 10) | (RSETS[rng.range_u32(0, 3)] * 16U) | (rng.range_u32(0, 1) * 8U);
                uint32_t pa_ppn  = 0x80000U + (tag_sel >> 2);
                uint32_t va_ppn  = rng.chance(40) ? (0x20000U + rng.range_u32(0, 3)) : pa_ppn;
                uint32_t va      = (va_ppn << 12) | pa_off;
                bool inject_err = !pf && rng.chance(4);
                AxiFaultKind fk = FAULT_NONE;
                uint8_t rcode = 0;
                if (inject_err) {
                    static constexpr AxiFaultKind FKS[3] = {FAULT_R_B0, FAULT_R_B1, FAULT_R_BOTH};
                    fk = FKS[rng.range_u32(0, 2)];
                    rcode = rng.chance(50) ? 2 : 3;
                }
                if (rng.chance(50))
                    push_vipt(0, 1, STRBS[rng.range_u32(0, 7)], va, rng.u64(), pa_ppn, tlb_hit, pf ? 1 : 0, tlb_wait,
                              "RandST", mode, fk, rcode);
                else
                    push_vipt(0, 0, 0, va, 0, pa_ppn, tlb_hit, pf ? 1 : 0, tlb_wait,
                              "RandLD", mode, fk, rcode);
            }
            if (i % 23 == 0) push_idle(mode);
        }
    }

    bool has_next() const { return !q.empty(); }
    L1D_InTx next() { auto tx = q.front(); q.pop(); return tx; }
};

// ============================================================================
// 2. FAULT-CAPABLE 64-BIT AXI4 SLAVE RESPONDER (Independent AR/R & AW/W/B)
// ============================================================================
class L1D_AxiSlave64 {
public:
    Axi4SparseMemory mem{Axi4SparseMemory::hash_default_byte};
    std::mt19937     rng;

    enum RdState { RD_IDLE, RD_WAIT, RD_BURST };
    enum WrState { WR_IDLE, WR_DATA, WR_BWAIT, WR_RESP };

    RdState      rd_state = RD_IDLE;
    uint32_t     rd_addr = 0;
    uint8_t      rd_beat = 0, rd_len = 0, rd_fault_resp = 0;
    AxiFaultKind rd_fault_kind = FAULT_NONE;
    int          rd_delay = 0;

    WrState      wr_state = WR_IDLE;
    AxiMode      wr_latched_mode = AXI_FAST;
    uint32_t     wr_addr = 0;
    uint8_t      wr_beat = 0, wr_len = 0, wr_fault_resp = 0;
    AxiFaultKind wr_fault_kind = FAULT_NONE;
    int          wr_delay = 0, aw_wait_cnt = 0, w_wait_cnt = 0;

    explicit L1D_AxiSlave64(uint32_t seed) : rng(seed ^ 0xA5A55A5AU) {}

    bool busy() const { return (rd_state != RD_IDLE) || (wr_state != WR_IDLE); }

    void reset() {
        rd_state = RD_IDLE; wr_state = WR_IDLE; wr_latched_mode = AXI_FAST;
        rd_delay = wr_delay = aw_wait_cnt = w_wait_cnt = 0;
        rd_fault_kind = wr_fault_kind = FAULT_NONE;
        rd_fault_resp = wr_fault_resp = 0;
    }

    void drive_reset_outputs(VL1D_Cache_64_dv* dut) {
        dut->m_axi_awready = 0; dut->m_axi_wready = 0;
        dut->m_axi_bresp   = 0; dut->m_axi_bvalid = 0;
        dut->m_axi_arready = 0; dut->m_axi_rdata  = 0;
        dut->m_axi_rresp   = 0; dut->m_axi_rlast  = 0; dut->m_axi_rvalid = 0;
        reset();
    }

    uint8_t cur_rresp() const {
        if (rd_fault_kind == FAULT_R_B0   && rd_beat == 0) return rd_fault_resp;
        if (rd_fault_kind == FAULT_R_B1   && rd_beat == 1) return rd_fault_resp;
        if (rd_fault_kind == FAULT_R_BOTH)                 return rd_fault_resp;
        return 0;
    }

    void drive_outputs(VL1D_Cache_64_dv* dut, AxiMode mode) {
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
            dut->m_axi_rresp   = cur_rresp();
            dut->m_axi_rlast   = (rd_beat == rd_len) ? 1 : 0;
        }

        // Write channel (independent of Read channel)
        if (wr_state == WR_IDLE) {
            if (mode == AXI_FAST)         dut->m_axi_awready = 1;
            else if (mode == AXI_SLOW_WR) dut->m_axi_awready = (aw_wait_cnt >= 3) ? 1 : 0;
            else if (mode == AXI_FIXED)   dut->m_axi_awready = (aw_wait_cnt >= 10) ? 1 : 0;
            else                          dut->m_axi_awready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_wready = 0; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else if (wr_state == WR_DATA) {
            dut->m_axi_awready = 0;
            if (wr_latched_mode == AXI_FAST)                                     dut->m_axi_wready = 1;
            else if (wr_latched_mode == AXI_SLOW_WR || wr_latched_mode == AXI_FIXED) dut->m_axi_wready = (w_wait_cnt >= 2) ? 1 : 0;
            else                                                                 dut->m_axi_wready = (rng() % 2 == 0) ? 1 : 0;
            dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else if (wr_state == WR_BWAIT) {
            dut->m_axi_awready = 0; dut->m_axi_wready = 0; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0;
        } else {
            dut->m_axi_awready = 0; dut->m_axi_wready = 0; dut->m_axi_bvalid = 1;
            dut->m_axi_bresp   = (wr_fault_kind == FAULT_B) ? wr_fault_resp : 0;
        }
    }

    void step_before_posedge(const VL1D_Cache_64_dv* dut, const L1D_InTx& tx) {
        bool rd_bp = (tx.axi_mode == AXI_RAND_BP);
        // 1. Read channel
        if (rd_state == RD_IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                rd_addr       = dut->m_axi_araddr;
                rd_len        = dut->m_axi_arlen;
                rd_beat       = 0;
                rd_fault_kind = tx.fault_kind;
                rd_fault_resp = tx.fault_resp;
                rd_delay      = rd_bp ? static_cast<int>(rng() % 2) : 0;
                rd_state      = (rd_delay > 0) ? RD_WAIT : RD_BURST;
            }
        } else if (rd_state == RD_WAIT) {
            if (--rd_delay <= 0) rd_state = RD_BURST;
        } else if (rd_state == RD_BURST) {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                if (rd_beat >= rd_len) {
                    rd_state = RD_IDLE;
                    rd_fault_kind = FAULT_NONE; rd_fault_resp = 0;
                } else {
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
                wr_latched_mode = tx.axi_mode;
                // Only inject B-response fault on single-beat UC writes (never corrupt VB dirty evictions)
                if (wr_len == 0 && tx.fault_kind == FAULT_B) {
                    wr_fault_kind = FAULT_B;
                    wr_fault_resp = tx.fault_resp;
                } else {
                    wr_fault_kind = FAULT_NONE;
                    wr_fault_resp = 0;
                }
                wr_state = WR_DATA;
            } else if (dut->m_axi_awvalid && !dut->m_axi_awready) {
                aw_wait_cnt++;
            } else {
                aw_wait_cnt = 0;
            }
        } else if (wr_state == WR_DATA) {
            if (dut->m_axi_wvalid && dut->m_axi_wready) {
                if (wr_fault_kind != FAULT_B) {
                    mem.write_u64(wr_addr + static_cast<uint32_t>(wr_beat) * 8U,
                                  dut->m_axi_wstrb, dut->m_axi_wdata);
                }
                w_wait_cnt = 0;
                if (dut->m_axi_wlast || wr_beat >= wr_len) {
                    if (wr_latched_mode == AXI_SLOW_WR || wr_latched_mode == AXI_FIXED) wr_delay = 4;
                    else if (wr_latched_mode == AXI_RAND_BP)                            wr_delay = static_cast<int>(rng() % 3);
                    else                                                                wr_delay = 0;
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
            if (dut->m_axi_bvalid && dut->m_axi_bready) {
                wr_state = WR_IDLE;
                wr_fault_kind = FAULT_NONE; wr_fault_resp = 0;
            }
        }
    }
};

// ============================================================================
// 3. CHECKER / SCOREBOARD (Golden Mem + AXI4 + VB + UC + Bus Faults + VIPT/TLB)
// ============================================================================
class L1D_Cache_64_Checker {
public:
    Axi4SparseMemory             golden_mem{Axi4SparseMemory::hash_default_byte};
    Axi4StabilityMonitor         axi_stab;
    std::map<uint64_t, L1D_InTx> active_tx;
    dv::CoverageCollector        cov;

    int total_checked = 0, load_checked = 0, store_checked = 0, load_hits = 0, store_hits = 0;
    int uc_loads = 0, uc_stores = 0, bus_faults = 0, perf_misses = 0;
    int page_faults = 0, tlb_stalled_tx = 0, vipt_non_id_tx = 0;
    int pass_count = 0, fail_count = 0, axi_ar = 0, axi_aw = 0, axi_b = 0;
    int axi_overlap = 0, hits_during_vb = 0, vb_full_stalls = 0, vb_conflicts = 0;

    L1D_Cache_64_Checker() {
        for (const char* b : {"cpu/load_hit", "cpu/load_miss", "cpu/store_hit", "cpu/store_miss",
                              "uc/read_ok", "uc/write_ok", "uc/read_fault", "uc/write_fault",
                              "uc/wait_vb_drain", "fault/refill_load", "fault/refill_store",
                              "vb/dirty_evict", "vb/hit_during_drain", "vb/full_stall", "vb/addr_conflict",
                              "axi/ar_burst", "axi/aw_burst", "axi/overlap_cycle",
                              "vipt/non_identity_hit", "vipt/non_identity_miss", "vipt/uc_translated",
                              "tlb/miss_stall", "tlb/page_fault_imm", "tlb/page_fault_perm",
                              "tlb/page_fault_delayed"})
            cov.define(b, 2);
    }

    int      axi_w_beat = 0;
    bool     vb_in_flight = false, vb_aw_done = false, uc_wr_in_flight = false, uc_wr_aw_done = false;
    uint32_t vb_addr = 0, conflict_addr = 0;
    uint64_t conflict_seq = 0;
    bool     expect_next_cacheable_miss = false;
    uint32_t expect_miss_line_addr = 0;

    void write_input(const L1D_InTx& tx) { active_tx[tx.seq_id] = tx; }
    void on_reset() { active_tx.clear(); }

    struct CycleObs {
        bool vb_started = false;
        bool axi_err_this_cycle = false;
        bool uc_aw_this_cycle = false;
    };

    CycleObs check_cycle_invariants(const VL1D_Cache_64_dv* d, const L1D_InTx& in_s,
                                    bool tlb_resolved, uint64_t resolve_cycle,
                                    uint32_t res_ppn, uint8_t res_pf, uint64_t cyc) {
        CycleObs obs{};
        if (d->reset) {
            axi_stab.reset();
            axi_w_beat = 0;
            vb_in_flight = vb_aw_done = uc_wr_in_flight = uc_wr_aw_done = false;
            vb_addr = 0; conflict_seq = 0;
            expect_next_cacheable_miss = false;
            return obs;
        }

        const uint32_t eff_pa = make_pa(in_s.addr, tlb_resolved ? res_ppn : in_s.pa_ppn);

        // 0. TLB-miss waiting invariants: while !cpu_tlb_hit && !cpu_page_fault, stay stalled in IDLE with no lookup/AXI
        if (in_s.req_valid && !tlb_resolved) {
            if (!d->dcache_stall) {
                fail_count++; std::cerr << "[TLB-FAIL] Cycle " << cyc << ": dcache_stall=0 during TLB miss!\n";
            }
            if (d->m_axi_arvalid || d->m_axi_rready || d->perf_miss_pulse || d->cpu_bus_fault || d->cpu_read_data != 0) {
                fail_count++; std::cerr << "[TLB-FAIL] Cycle " << cyc << ": Active lookup/AXI/fault during TLB miss!\n";
            }
        }

        // 1. AXI4 AW / AR / W stability via shared Axi4StabilityMonitor
        auto e_aw = axi_stab.check_aw(d->m_axi_awvalid, d->m_axi_awready, d->m_axi_awaddr);
        auto e_ar = axi_stab.check_ar(d->m_axi_arvalid, d->m_axi_arready, d->m_axi_araddr,
                                      d->m_axi_arlen, d->m_axi_arsize, d->m_axi_arburst);
        auto e_w  = axi_stab.check_w(d->m_axi_wvalid, d->m_axi_wready, d->m_axi_wdata, d->m_axi_wstrb, d->m_axi_wlast);
        for (const auto& e : {e_aw, e_ar, e_w}) {
            if (!e.empty()) { fail_count++; std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cyc << ": " << e << "\n"; }
        }

        // 2. AW channel: either 2-beat Victim Buffer (awlen=1) or 1-beat Uncacheable MMIO store (awlen=0)
        if (d->m_axi_awvalid) {
            if (d->m_axi_awlen == 1) {
                if ((d->m_axi_awaddr & 0xFU) || d->m_axi_awsize != 3 || d->m_axi_awburst != 1) {
                    fail_count++; std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cyc << ": Bad VB AW params\n";
                }
                if (vb_aw_done || uc_wr_in_flight) {
                    fail_count++; std::cerr << "[VB-FAIL] Cycle " << cyc << ": VB AW collision\n";
                }
                if (!vb_in_flight) { vb_in_flight = true; vb_addr = d->m_axi_awaddr; obs.vb_started = true; }
            } else if (d->m_axi_awlen == 0) {
                obs.uc_aw_this_cycle = true;
                if (!in_s.req_valid || !tlb_resolved || res_pf || !in_s.uncacheable || !in_s.write_en) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": UC AW without valid translated UC store\n";
                }
                if (d->m_axi_awaddr != (eff_pa & ~0x7U) || d->m_axi_awsize != 3 || d->m_axi_awburst != 1) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": Bad UC AW addr/params (got="
                                            << dv::fmt_hex32(d->m_axi_awaddr) << " exp=" << dv::fmt_hex32(eff_pa & ~0x7U) << ")\n";
                }
                if (vb_in_flight || uc_wr_aw_done) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": UC AW while VB busy!\n";
                }
                if (!d->dcache_stall) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": dcache_stall=0 during UC AW\n";
                }
                uc_wr_in_flight = true;
            } else {
                fail_count++; std::cerr << "[AXI-PROTOCOL-FAIL] Cycle " << cyc << ": Invalid AWLEN=" << int(d->m_axi_awlen) << "\n";
            }
        }

        // 3. CPU read data zero outside valid non-faulting load completion; bus_fault & perf_miss invariants
        if ((d->dcache_stall || !d->cpu_req_valid || d->cpu_write_en || d->cpu_bus_fault || d->cpu_page_fault) &&
            d->cpu_read_data != 0) {
            fail_count++; std::cerr << "[CPU-FAIL] Cycle " << cyc << ": cpu_read_data non-zero outside valid load resp\n";
        }
        if (d->cpu_bus_fault && (d->dcache_stall || !d->cpu_req_valid || d->cpu_page_fault)) {
            fail_count++; std::cerr << "[FAULT-FAIL] Cycle " << cyc << ": cpu_bus_fault asserted while stalled/idle/page_fault\n";
        }
        if (d->perf_miss_pulse && (!in_s.req_valid || !tlb_resolved || res_pf || in_s.uncacheable ||
                                   !d->dcache_stall || (cyc - resolve_cycle) != 2)) {
            fail_count++; std::cerr << "[PERF-FAIL] Cycle " << cyc << ": perf_miss_pulse illegal assertion (offset="
                                    << (cyc - resolve_cycle) << ")\n";
        }
        if ((d->m_axi_arvalid || d->m_axi_rready) && !d->dcache_stall) {
            fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": dcache_stall=0 during AR/R\n";
        }
        if (uc_wr_in_flight && (d->m_axi_wvalid || d->m_axi_bready) && !d->dcache_stall) {
            fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": dcache_stall=0 during UC W/B\n";
        }

        // 4. AR channel: either 2-beat Cacheable Refill (arlen=1) or 1-beat Uncacheable MMIO read (arlen=0)
        if (d->m_axi_arvalid) {
            if (d->m_axi_arlen == 1) {
                if (!in_s.req_valid || !tlb_resolved || res_pf || in_s.uncacheable) {
                    fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": 2-beat AR during non-cacheable/untranslated req\n";
                }
                if ((d->m_axi_araddr & 0xFU) || d->m_axi_araddr != (eff_pa & ~0xFU) ||
                    d->m_axi_arsize != 3 || d->m_axi_arburst != 1) {
                    fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": Bad Refill AR params (got="
                                            << dv::fmt_hex32(d->m_axi_araddr) << " exp=" << dv::fmt_hex32(eff_pa & ~0xFU) << ")\n";
                }
                if (vb_in_flight && d->m_axi_araddr == vb_addr) {
                    fail_count++; std::cerr << "[COHERENCY-FAIL] Cycle " << cyc << ": AR while VB draining same line!\n";
                }
            } else if (d->m_axi_arlen == 0) {
                if (!in_s.req_valid || !tlb_resolved || res_pf || !in_s.uncacheable || in_s.write_en) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": 1-beat AR without valid translated UC load\n";
                }
                if (d->m_axi_araddr != (eff_pa & ~0x7U) || d->m_axi_arsize != 3 || d->m_axi_arburst != 1) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": Bad UC AR addr/params (got="
                                            << dv::fmt_hex32(d->m_axi_araddr) << " exp=" << dv::fmt_hex32(eff_pa & ~0x7U) << ")\n";
                }
                if (vb_in_flight) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": UC AR issued while VB busy!\n";
                }
            } else {
                fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": Invalid ARLEN=" << int(d->m_axi_arlen) << "\n";
            }
        }
        if (vb_in_flight && in_s.req_valid && tlb_resolved && !res_pf && !in_s.uncacheable && d->dcache_stall &&
            ((eff_pa & ~0xFU) == vb_addr) && !d->m_axi_arvalid && !d->m_axi_rready) {
            conflict_seq = in_s.seq_id; conflict_addr = vb_addr;
        }
        if (!vb_in_flight && d->m_axi_arvalid && d->m_axi_arready &&
            conflict_seq != 0 && in_s.seq_id == conflict_seq && d->m_axi_araddr == conflict_addr) {
            vb_conflicts++; cov.hit("vb/addr_conflict"); conflict_seq = 0;
        }

        // 5. W params & overlap tracking
        if (d->m_axi_wvalid) {
            if (vb_in_flight) {
                if (d->m_axi_wstrb != 0xFFU || d->m_axi_wlast != (axi_w_beat == 1 ? 1 : 0)) {
                    fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": Bad VB W strb/last\n";
                }
            } else if (uc_wr_in_flight) {
                if (d->m_axi_wstrb != in_s.write_strb || d->m_axi_wdata != in_s.write_data || d->m_axi_wlast != 1) {
                    fail_count++; std::cerr << "[UC-FAIL] Cycle " << cyc << ": Bad UC W data/strb/last\n";
                }
            } else {
                fail_count++; std::cerr << "[AXI-FAIL] Cycle " << cyc << ": WVALID without active AW\n";
            }
        }
        if (vb_in_flight && (d->m_axi_awvalid || d->m_axi_wvalid || d->m_axi_bready) &&
            (d->m_axi_arvalid || d->m_axi_rready)) {
            axi_overlap++; cov.hit("axi/overlap_cycle");
        }

        // 6. Observe AXI4 R/B error responses passively from pins
        if (d->m_axi_rvalid && d->m_axi_rready && d->m_axi_rresp != 0) obs.axi_err_this_cycle = true;
        if (uc_wr_in_flight && d->m_axi_bvalid && d->m_axi_bready && d->m_axi_bresp != 0) obs.axi_err_this_cycle = true;

        // Advance pin-level AXI state
        if (d->m_axi_awvalid && d->m_axi_awready) {
            axi_w_beat = 0; axi_aw++; cov.hit("axi/aw_burst");
            if (vb_in_flight) vb_aw_done = true;
            if (uc_wr_in_flight) uc_wr_aw_done = true;
        }
        if (d->m_axi_arvalid && d->m_axi_arready) { axi_ar++; cov.hit("axi/ar_burst"); }
        if (d->m_axi_wvalid && d->m_axi_wready)   axi_w_beat = (axi_w_beat == 1) ? 0 : 1;
        if (d->m_axi_bvalid && d->m_axi_bready) {
            axi_b++;
            if (vb_in_flight) { vb_in_flight = vb_aw_done = false; vb_addr = 0; }
            else if (uc_wr_in_flight) { uc_wr_in_flight = uc_wr_aw_done = false; }
        }
        return obs;
    }

    std::string write_output(const L1D_OutTx& out) {
        auto it = active_tx.find(out.seq_id);
        if (it == active_tx.end()) { fail_count++; return "FAIL [Unknown SeqID]"; }
        const auto in_tx = it->second;
        active_tx.erase(it);
        total_checked++;
        perf_misses += out.perf_miss_cnt;

        if (!out.tlb_resolved) {
            fail_count++;
            std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " Completed without TLB hit or page fault!\n";
            return "FAIL [UNRESOLVED_TLB]";
        }

        if (out.tlb_wait_cycles > 0) {
            tlb_stalled_tx++;
            cov.hit("tlb/miss_stall");
        }

        const uint64_t eff_lat = out.latency_cycles - out.tlb_wait_cycles;

        // --- Branch 0: D-TLB / PTW Page Fault Suppression ---
        if (out.resolved_page_fault) {
            page_faults++;
            bool ok = true;
            std::ostringstream err;
            if (eff_lat != 1) { ok = false; err << "eff_lat exp=1 got=" << eff_lat << " "; }
            if (out.perf_miss_cnt != 0) { ok = false; err << "perf_miss=" << out.perf_miss_cnt << " "; }
            if (out.bus_fault != 0) { ok = false; err << "bus_fault=1 "; }
            if (out.read_data != 0) { ok = false; err << "rdata!=0 "; }
            if (out.saw_axi_ar || out.saw_axi_uc_aw || out.saw_vb_started) {
                ok = false; err << "axi_or_vb_launched ";
            }
            if (out.tlb_wait_cycles > 0) cov.hit("tlb/page_fault_delayed");
            else if (out.resolved_tlb_hit) cov.hit("tlb/page_fault_perm");
            else cov.hit("tlb/page_fault_imm");

            if (ok) {
                pass_count++;
                return "PAGE_FAULT (" + std::to_string(out.latency_cycles) + "c) -> PASS";
            }
            fail_count++;
            std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " PAGE_FAULT: " << err.str() << "\n";
            return "FAIL [PAGE_FAULT " + err.str() + "]";
        }

        const uint32_t pa = make_pa(in_tx.addr, out.resolved_pa_ppn);
        const bool is_non_identity = (out.resolved_pa_ppn != ((in_tx.addr >> 12) & 0xFFFFFU));
        if (is_non_identity) vipt_non_id_tx++;

        bool exp_fault = out.saw_axi_err;
        if (out.bus_fault) bus_faults++;

        // --- Branch 1: Uncacheable MMIO Bypass ---
        if (in_tx.uncacheable) {
            if (out.vb_busy_at_launch) cov.hit("uc/wait_vb_drain");
            if (is_non_identity) cov.hit("vipt/uc_translated");
            bool ok = true;
            std::ostringstream err;
            if (out.perf_miss_cnt != 0) { ok = false; err << "perf_miss=" << out.perf_miss_cnt << " "; }
            if (out.bus_fault != (exp_fault ? 1 : 0)) {
                ok = false; err << "fault exp=" << int(exp_fault) << " got=" << int(out.bus_fault) << " ";
            }
            if (in_tx.write_en) {
                uc_stores++;
                if (!out.saw_axi_uc_aw) { ok = false; err << "no_uc_aw "; }
                bool zero_wr = !out.saw_aw_wait && !out.saw_w_wait && !out.saw_b_wait;
                if (!out.vb_busy_at_launch && zero_wr && eff_lat != 5) {
                    ok = false; err << "eff_lat exp=5 got=" << eff_lat << " ";
                }
                if (out.read_data != 0) { ok = false; err << "rdata!=0 "; }
                if (!exp_fault) {
                    golden_mem.write_u64(pa, in_tx.write_strb, in_tx.write_data);
                    cov.hit("uc/write_ok");
                } else {
                    cov.hit("uc/write_fault");
                }
                if (ok) {
                    pass_count++;
                    return std::string(exp_fault ? "UC_ST FAULT (" : "UC_ST (") + std::to_string(out.latency_cycles) + "c) -> PASS";
                }
                fail_count++;
                std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " UC_ST: " << err.str() << "\n";
                return "FAIL [UC_ST " + err.str() + "]";
            } else {
                uc_loads++;
                if (!out.saw_axi_ar) { ok = false; err << "no_uc_ar "; }
                bool zero_rd = !out.saw_ar_wait && !out.saw_r_wait;
                if (!out.vb_busy_at_launch && zero_rd && eff_lat != 4) {
                    ok = false; err << "eff_lat exp=4 got=" << eff_lat << " ";
                }
                uint64_t exp_rd = exp_fault ? 0ULL : golden_mem.read_u64(pa);
                if (out.read_data != exp_rd) {
                    ok = false; err << "rdata exp=" << dv::fmt_hex64(exp_rd) << " got=" << dv::fmt_hex64(out.read_data) << " ";
                }
                cov.hit(exp_fault ? "uc/read_fault" : "uc/read_ok");
                if (ok) {
                    pass_count++;
                    return std::string(exp_fault ? "UC_LD FAULT (" : "UC_LD (") + std::to_string(out.latency_cycles) + "c) -> PASS";
                }
                fail_count++;
                std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " UC_LD: " << err.str() << "\n";
                return "FAIL [UC_LD " + err.str() + "]";
            }
        }

        // --- Branch 2: Cacheable Access ---
        bool is_hit   = !out.saw_axi_ar;
        bool is_dirty = out.saw_axi_ar && out.saw_vb_started;
        bool zero_rd  = !out.saw_ar_wait && !out.saw_r_wait;
        if (is_non_identity) cov.hit(is_hit ? "vipt/non_identity_hit" : "vipt/non_identity_miss");
        if (is_dirty) cov.hit("vb/dirty_evict");
        if (is_hit && out.completed_during_vb) { hits_during_vb++; cov.hit("vb/hit_during_drain"); }
        if (is_dirty && out.vb_busy_at_launch) { vb_full_stalls++; cov.hit("vb/full_stall"); }
        if (exp_fault) cov.hit(in_tx.write_en ? "fault/refill_store" : "fault/refill_load");
        else cov.hit(in_tx.write_en ? (is_hit ? "cpu/store_hit" : "cpu/store_miss")
                                    : (is_hit ? "cpu/load_hit"  : "cpu/load_miss"));

        // Verify allocation suppression if previous tx faulted on this exact physical line
        bool alloc_supp_ok = true;
        if (expect_next_cacheable_miss && ((pa & ~0xFU) == expect_miss_line_addr)) {
            if (is_hit) alloc_supp_ok = false;
            expect_next_cacheable_miss = false;
        } else {
            expect_next_cacheable_miss = false;
        }
        if (exp_fault) {
            expect_next_cacheable_miss = true;
            expect_miss_line_addr = (pa & ~0xFU);
        }

        int exp_perf = is_hit ? 0 : 1;
        bool perf_ok  = (out.perf_miss_cnt == exp_perf);
        bool fault_ok = (out.bus_fault == (exp_fault ? 1 : 0));

        bool lat_ok = true;
        uint64_t exp_lat = 0;
        if (is_hit) {
            exp_lat = 3;
            lat_ok = (eff_lat == 3);
        } else if (!out.vb_busy_at_launch && zero_rd) {
            if (exp_fault) exp_lat = is_dirty ? 9 : 6;
            else           exp_lat = is_dirty ? 12 : 9;
            lat_ok = (eff_lat == exp_lat);
        }

        if (in_tx.write_en) {
            store_checked++; if (is_hit) store_hits++;
            if (!exp_fault) golden_mem.write_u64(pa, in_tx.write_strb, in_tx.write_data);
            bool rd_ok = (out.read_data == 0);
            if (lat_ok && perf_ok && fault_ok && rd_ok && alloc_supp_ok) {
                pass_count++;
                return std::string(exp_fault ? "STORE FAULT (" : "STORE (") + std::to_string(out.latency_cycles) + "c) -> PASS";
            }
            fail_count++;
            std::ostringstream oss;
            oss << "FAIL [STORE eff_lat=" << eff_lat << "c(exp=" << exp_lat << ")"
                << " perf=" << out.perf_miss_cnt << "(exp=" << exp_perf << ")"
                << " flt=" << int(out.bus_fault) << "(exp=" << int(exp_fault) << ")"
                << (alloc_supp_ok ? "" : " ALLOC_NOT_SUPPRESSED") << "]";
            std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " " << oss.str() << "\n";
            return oss.str();
        }

        load_checked++; if (is_hit) load_hits++;
        uint64_t exp = exp_fault ? 0ULL : golden_mem.read_u64(pa);
        if (out.read_data == exp && lat_ok && perf_ok && fault_ok && alloc_supp_ok) {
            pass_count++;
            return std::string(exp_fault ? "LOAD FAULT (" : "LOAD (") + std::to_string(out.latency_cycles) + "c) -> PASS";
        }
        fail_count++;
        std::ostringstream oss;
        oss << "FAIL [LOAD exp=" << dv::fmt_hex64(exp) << " got=" << dv::fmt_hex64(out.read_data)
            << " eff_lat=" << eff_lat << "c(exp=" << exp_lat << ")"
            << " perf=" << out.perf_miss_cnt << "(exp=" << exp_perf << ")"
            << " flt=" << int(out.bus_fault) << "(exp=" << int(exp_fault) << ")"
            << (alloc_supp_ok ? "" : " ALLOC_NOT_SUPPRESSED") << "]";
        std::cerr << "[FAIL] SEQ#" << in_tx.seq_id << " " << oss.str() << "\n";
        return oss.str();
    }
};

// ============================================================================
// 4. DRIVER (CPU + D-TLB + Fault-Capable L1D_AxiSlave64) & PASSIVE PIN ADAPTER
// ============================================================================
class L1D_Cache_64_Driver {
public:
    VL1D_Cache_64_dv* dut;
    L1D_AxiSlave64    axi;
    bool              tx_in_flight = false;
    L1D_InTx          cur_tx{};

    L1D_Cache_64_Driver(VL1D_Cache_64_dv* d, uint32_t seed) : dut(d), axi(seed) {}

    void drive_reset() {
        dut->reset = 1;
        dut->cpu_req_addr = 0; dut->cpu_req_valid = 0; dut->cpu_uncacheable = 0;
        dut->cpu_write_en = 0; dut->cpu_write_strb = 0; dut->cpu_write_data = 0;
        dut->cpu_pa_ppn = 0; dut->cpu_tlb_hit = 0; dut->cpu_page_fault = 0;
        axi.drive_reset_outputs(dut);
        tx_in_flight = false; cur_tx = {};
    }

    void drive_cycle(L1D_Cache_64_Generator& gen, uint64_t cyc) {
        dut->reset = 0;
        if (!tx_in_flight) {
            if (!gen.has_next()) { cur_tx = {}; cur_tx.axi_mode = AXI_FAST; cur_tx.tlb_hit = 1; }
            else {
                cur_tx = gen.next(); cur_tx.start_cycle = cyc;
                tx_in_flight = (cur_tx.req_valid != 0);
            }
        }
        dut->cpu_req_addr    = cur_tx.addr;
        dut->cpu_req_valid   = cur_tx.req_valid;
        dut->cpu_uncacheable = cur_tx.uncacheable;
        dut->cpu_write_en    = cur_tx.write_en;
        dut->cpu_write_strb  = cur_tx.write_strb;
        dut->cpu_write_data  = cur_tx.write_data;
        if (cur_tx.req_valid) {
            const uint64_t elapsed = cyc - cur_tx.start_cycle;
            if (elapsed < cur_tx.tlb_miss_cycles) {
                dut->cpu_pa_ppn     = cur_tx.stale_ppn & 0xFFFFFU;
                dut->cpu_tlb_hit    = 0;
                dut->cpu_page_fault = 0;
            } else {
                dut->cpu_pa_ppn     = cur_tx.pa_ppn & 0xFFFFFU;
                dut->cpu_tlb_hit    = cur_tx.tlb_hit & 1U;
                dut->cpu_page_fault = cur_tx.page_fault & 1U;
            }
        } else {
            dut->cpu_pa_ppn     = 0;
            dut->cpu_tlb_hit    = 1;
            dut->cpu_page_fault = 0;
        }
        axi.drive_outputs(dut, cur_tx.axi_mode);
    }

    void update_before_posedge() {
        if (dut->reset) return;
        axi.step_before_posedge(dut, cur_tx);
        if (tx_in_flight && dut->cpu_req_valid && !dut->dcache_stall) tx_in_flight = false;
    }
};

struct L1D_PinAdapter {
    static bool is_reset(const VL1D_Cache_64_dv* d)      { return d->reset != 0; }
    static bool is_req_active(const VL1D_Cache_64_dv* d) { return d->cpu_req_valid != 0; }
    static bool is_complete(const VL1D_Cache_64_dv* d)   { return d->cpu_req_valid != 0 && !d->dcache_stall; }

    static L1D_InTx sample_in(const VL1D_Cache_64_dv* d) {
        L1D_InTx tx{};
        tx.req_valid   = d->cpu_req_valid;
        tx.uncacheable = d->cpu_uncacheable;
        tx.write_en    = d->cpu_write_en;
        tx.write_strb  = d->cpu_write_strb;
        tx.addr        = d->cpu_req_addr;
        tx.write_data  = d->cpu_write_data;
        tx.pa_ppn      = d->cpu_pa_ppn & 0xFFFFFU;
        tx.tlb_hit     = d->cpu_tlb_hit & 1U;
        tx.page_fault  = d->cpu_page_fault & 1U;
        return tx;
    }

    static L1D_OutTx sample_out(const VL1D_Cache_64_dv* d) {
        L1D_OutTx o;
        o.read_data = d->cpu_read_data;
        o.stall     = d->dcache_stall;
        o.bus_fault = d->cpu_bus_fault;
        return o;
    }

    // CPU request pins must remain stable across all stall cycles (including TLB miss cycles).
    // TLB output pins (pa_ppn, tlb_hit, page_fault) are checked for stability once resolved.
    static bool inputs_equal(const L1D_InTx& a, const L1D_InTx& b) {
        return a.req_valid == b.req_valid && a.uncacheable == b.uncacheable &&
               a.write_en == b.write_en && a.addr == b.addr &&
               a.write_strb == b.write_strb && a.write_data == b.write_data;
    }
};

int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../L1D_Cache_64.trace");
    dv::SimContext<VL1D_Cache_64_dv> sim(opt.vcd_trace, "L1D_Cache_64_waveform.vcd");

    L1D_Cache_64_Generator gen;
    gen.generate_all(opt.seed, opt.len);
    L1D_Cache_64_Driver    drv(sim.dut.get(), opt.seed);
    dv::GenericHandshakeMonitor<VL1D_Cache_64_dv, L1D_InTx, L1D_OutTx, L1D_PinAdapter> in_mon(sim.dut.get());
    L1D_Cache_64_Checker   chk;
    dv::CycleTraceLogger   log;

    const std::string hdr = "   Cycle    |  SeqID   |  Op   |   CPU VA   | PA PPN  | H/F | Strb |     CPU WData      ||     CPU RData      | Flt | Event & Verdict";
    const std::string sep = "------------+----------+-------+------------+---------+-----+------+--------------------++--------------------+-----+-------------------------";
    if (!log.open(opt.trace_file_path, "L1D_Cache_64", opt.seed, hdr, sep, 150)) return 1;

    // Per-transaction AXI/VB/perf/TLB flags tracked passively
    bool     tx_ar = false, tx_ar_w = false, tx_r_w = false;
    bool     tx_uc_aw = false, tx_aw_w = false, tx_w_w = false, tx_b_w = false;
    bool     tx_axi_err = false, tx_vb_st = false, tx_vb_launch = false;
    int      tx_perf_miss = 0;
    bool     tx_tlb_resolved = false;
    uint64_t tx_tlb_wait = 0, tx_resolve_cycle = 0;
    uint32_t tx_res_ppn = 0;
    uint8_t  tx_res_tlb_hit = 0, tx_res_pf = 0;

    auto step = [&](bool is_rst) {
        sim.eval();
        auto in_s = in_mon.sample_input(sim.cycle, chk);
        if (is_rst) {
            tx_ar = tx_ar_w = tx_r_w = tx_uc_aw = tx_aw_w = tx_w_w = tx_b_w = false;
            tx_axi_err = tx_vb_st = tx_vb_launch = false;
            tx_perf_miss = 0;
            tx_tlb_resolved = false; tx_tlb_wait = 0; tx_resolve_cycle = sim.cycle;
            tx_res_ppn = 0; tx_res_tlb_hit = 0; tx_res_pf = 0;
        } else if (in_mon.new_launch_this_cycle) {
            tx_ar = tx_ar_w = tx_r_w = tx_uc_aw = tx_aw_w = tx_w_w = tx_b_w = false;
            tx_axi_err = tx_vb_st = false;
            tx_vb_launch = chk.vb_in_flight;
            tx_perf_miss = 0;
            tx_tlb_resolved = false; tx_tlb_wait = 0; tx_resolve_cycle = sim.cycle;
            tx_res_ppn = 0; tx_res_tlb_hit = 0; tx_res_pf = 0;
        }

        // Passive pin-level D-TLB resolution & post-resolution stability check
        bool tlb_resolved_this_cycle = false;
        if (!is_rst && in_s.req_valid) {
            if (!tx_tlb_resolved) {
                if (in_s.tlb_hit || in_s.page_fault) {
                    tx_tlb_resolved         = true;
                    tlb_resolved_this_cycle = true;
                    tx_resolve_cycle        = sim.cycle;
                    tx_res_ppn              = in_s.pa_ppn;
                    tx_res_tlb_hit          = in_s.tlb_hit;
                    tx_res_pf               = in_s.page_fault;
                    tx_vb_launch            = chk.vb_in_flight;
                } else {
                    tx_tlb_wait++;
                }
            } else {
                if (in_s.pa_ppn != tx_res_ppn || in_s.tlb_hit != tx_res_tlb_hit || in_s.page_fault != tx_res_pf) {
                    chk.fail_count++;
                    std::cerr << "[INMON-TLB-FAIL] Cycle " << sim.cycle
                              << ": TLB pins changed after resolution while SEQ#" << in_s.seq_id << " stalled!\n";
                }
            }
        }

        auto obs = chk.check_cycle_invariants(sim.dut.get(), in_s, tx_tlb_resolved, tx_resolve_cycle,
                                              tx_res_ppn, tx_res_pf, sim.cycle);
        if (!is_rst && in_s.req_valid) {
            if (sim.dut->m_axi_arvalid) { tx_ar = true; if (!sim.dut->m_axi_arready) tx_ar_w = true; }
            if (sim.dut->m_axi_rready && !sim.dut->m_axi_rvalid) tx_r_w = true;
            if (obs.uc_aw_this_cycle) { tx_uc_aw = true; if (!sim.dut->m_axi_awready) tx_aw_w = true; }
            if (chk.uc_wr_in_flight && sim.dut->m_axi_wvalid && !sim.dut->m_axi_wready) tx_w_w = true;
            if (chk.uc_wr_in_flight && sim.dut->m_axi_bready && !sim.dut->m_axi_bvalid) tx_b_w = true;
            if (obs.axi_err_this_cycle) tx_axi_err = true;
            if (obs.vb_started) tx_vb_st = true;
            if (sim.dut->perf_miss_pulse) tx_perf_miss++;
        }

        std::string v;
        L1D_OutTx out_s = L1D_PinAdapter::sample_out(sim.dut.get());
        out_s.seq_id              = in_s.seq_id;
        out_s.complete_cycle      = sim.cycle;
        out_s.latency_cycles      = (in_s.seq_id > 0) ? (sim.cycle - in_s.start_cycle + 1) : 0;
        out_s.tlb_wait_cycles     = tx_tlb_wait;
        out_s.tlb_resolved        = tx_tlb_resolved;
        out_s.resolved_pa_ppn     = tx_res_ppn;
        out_s.resolved_tlb_hit    = tx_res_tlb_hit;
        out_s.resolved_page_fault = tx_res_pf;
        out_s.perf_miss_cnt       = tx_perf_miss;
        out_s.saw_axi_ar          = tx_ar; out_s.saw_ar_wait = tx_ar_w; out_s.saw_r_wait = tx_r_w;
        out_s.saw_axi_uc_aw       = tx_uc_aw; out_s.saw_aw_wait = tx_aw_w; out_s.saw_w_wait = tx_w_w; out_s.saw_b_wait = tx_b_w;
        out_s.saw_axi_err         = tx_axi_err;
        out_s.saw_vb_started      = tx_vb_st; out_s.vb_busy_at_launch = tx_vb_launch;
        out_s.completed_during_vb = chk.vb_in_flight;
        if (!is_rst && in_mon.in_flight && L1D_PinAdapter::is_complete(sim.dut.get())) {
            v = chk.write_output(out_s);
        }

        if (log.is_open()) {
            bool active = (!is_rst && in_s.req_valid);
            const std::string dash18 = "        -         ";
            std::string op_str = "IDLE ";
            if (active) {
                if (in_s.uncacheable) op_str = in_s.write_en ? "UC_ST" : "UC_LD";
                else                  op_str = in_s.write_en ? "STORE" : "LOAD ";
            }
            std::ostringstream cols;
            cols << dv::fmt_seq_id(in_s.seq_id, is_rst)
                 << "| " << op_str
                 << " | " << (active ? dv::fmt_hex32(in_s.addr) : "    -     ")
                 << " | " << (active ? fmt_hex20(in_s.pa_ppn) : "   -   ")
                 << " | " << (active ? (std::to_string(int(in_s.tlb_hit)) + "/" + std::to_string(int(in_s.page_fault))) : " - ")
                 << " | " << ((active && in_s.write_en) ? dv::fmt_hex8(in_s.write_strb) : " -  ")
                 << " | " << ((active && in_s.write_en) ? dv::fmt_hex64(in_s.write_data) : dash18)
                 << " || " << ((active && !in_s.write_en && !out_s.stall && !out_s.bus_fault && !in_s.page_fault) ? dv::fmt_hex64(out_s.read_data) : dash18)
                 << " |  " << (active && !out_s.stall ? std::to_string(int(out_s.bus_fault)) : "-") << "  |";
            bool is_fail = dv::CycleTraceLogger::is_fail_verdict(v);
            if (is_rst && !is_fail) log.log_row(sim.cycle, true, "RESET", cols.str(), "DUT Reset");
            else if (!active && !is_fail) log.log_row(sim.cycle, true, "IDLE", cols.str(), "Idle");
            else if (active && out_s.stall && !in_mon.new_launch_this_cycle && !tlb_resolved_this_cycle && !is_fail)
                log.log_row(sim.cycle, true,
                            (tx_tlb_resolved ? "STALL#" : "TLBMISS#") + std::to_string(in_s.seq_id),
                            cols.str(), tx_tlb_resolved ? "STALLED" : "TLB_MISS_WAIT");
            else {
                std::string ev = !v.empty() ? v : (tlb_resolved_this_cycle && !in_mon.new_launch_this_cycle ? "TLB_RESOLVED" : "LAUNCH");
                log.log_row(sim.cycle, false, "", cols.str(), ev);
            }
        }

        in_mon.on_cycle_end();
        drv.update_before_posedge();
        sim.tick();
    };

    for (int r = 0; r < 3; ++r) { drv.drive_reset(); step(true); }

    constexpr uint64_t MAX_CYCLES = 80000;
    while ((gen.has_next() || drv.tx_in_flight || drv.axi.busy() || chk.vb_in_flight) && sim.cycle < MAX_CYCLES) {
        drv.drive_cycle(gen, sim.cycle);
        step(false);
    }

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "L1D_Cache_64", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);
    dv::print_dv_summary("L1D_Cache_64", opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                         "verif/Memory/L1D_Cache_64/L1D_Cache_64.trace", {
                             {"Loads / Stores",   std::to_string(chk.load_checked) + " / " + std::to_string(chk.store_checked)},
                             {"UC Ld / St",       std::to_string(chk.uc_loads) + " / " + std::to_string(chk.uc_stores)},
                             {"Faults / Misses",  std::to_string(chk.bus_faults) + " / " + std::to_string(chk.perf_misses)},
                             {"PF / TLBWait/VIPT", std::to_string(chk.page_faults) + " / " + std::to_string(chk.tlb_stalled_tx) + " / " + std::to_string(chk.vipt_non_id_tx)},
                             {"AXI AR / AW / B",  std::to_string(chk.axi_ar) + " / " + std::to_string(chk.axi_aw) + " / " + std::to_string(chk.axi_b)},
                             {"Hits During VB",   std::to_string(chk.hits_during_vb)},
                             {"VB Full / Confl",  std::to_string(chk.vb_full_stalls) + " / " + std::to_string(chk.vb_conflicts)},
                         });
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
