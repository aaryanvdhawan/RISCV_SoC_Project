// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: Sv32_PTW (Memory)
// Location: verif/Memory/Sv32_PTW/Sv32_PTW_tb.cpp
// Derived strictly from RTL Documentation (docs/rtl_docs_db/Memory/Sv32_PTW.json)
//
// Architecture:
//   1. Sv32_PTW_Generator : Directed + Corner + Weighted Constrained-Random
//   2. Sv32_PTW_Driver    : Drives TLB miss, CSR, abort, and mid-flight mutation pins
//   3. PtwAxiResponder    : 32-bit Read-Only AXI4 PTE Memory Slave w/ wait profiles & rresp
//   4. Sv32_PTW_InMonitor / OutMonitor : Strictly passive (const VSv32_PTW_dv* ONLY)
//   5. Sv32_PTW_Checker   : Independent Sv32 Svade Golden Reference Model & Protocol Checker
// ============================================================================

#include "VSv32_PTW_dv.h"
#include "axi4_dv.hpp"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

// ============================================================================
// Sv32 Constants & PTE Helpers (RISC-V Priv Spec v1.12 Svade + 32-bit PA subset)
// ============================================================================
namespace sv32 {

constexpr uint8_t PRIV_U = 0;
constexpr uint8_t PRIV_S = 1;
constexpr uint8_t PRIV_M = 3;

constexpr uint8_t AXI_OKAY   = 0;
constexpr uint8_t AXI_EXOKAY = 1;
constexpr uint8_t AXI_SLVERR = 2;
constexpr uint8_t AXI_DECERR = 3;

constexpr uint32_t PTE_V = (1U << 0);
constexpr uint32_t PTE_R = (1U << 1);
constexpr uint32_t PTE_W = (1U << 2);
constexpr uint32_t PTE_X = (1U << 3);
constexpr uint32_t PTE_U = (1U << 4);
constexpr uint32_t PTE_G = (1U << 5);
constexpr uint32_t PTE_A = (1U << 6);
constexpr uint32_t PTE_D = (1U << 7);

inline uint32_t make_satp(uint8_t mode, uint16_t asid, uint32_t ppn22) {
    return (static_cast<uint32_t>(mode & 1U) << 31) |
           (static_cast<uint32_t>(asid & 0x1FFU) << 22) |
           (ppn22 & 0x3FFFFFU);
}

inline uint32_t make_pte(uint32_t ppn22, uint8_t flags, uint8_t rsw = 0) {
    return ((ppn22 & 0x3FFFFFU) << 10) |
           ((static_cast<uint32_t>(rsw) & 0x3U) << 8) |
           static_cast<uint32_t>(flags);
}

inline uint32_t l1_pte_addr(uint32_t root_ppn20, uint32_t va) {
    uint32_t vpn1 = (va >> 22) & 0x3FFU;
    return ((root_ppn20 & 0xFFFFFU) << 12) | (vpn1 << 2);
}

inline uint32_t l2_pte_addr(uint32_t l2_ppn20, uint32_t va) {
    uint32_t vpn0 = (va >> 12) & 0x3FFU;
    return ((l2_ppn20 & 0xFFFFFU) << 12) | (vpn0 << 2);
}

enum class RespKind : uint8_t {
    NONE         = 0,
    REFILL       = 1,
    PAGE_FAULT   = 2,
    ACCESS_FAULT = 3,
    ABORTED      = 4
};

inline const char* resp_name(RespKind r) {
    switch (r) {
        case RespKind::NONE:         return "NONE";
        case RespKind::REFILL:       return "REFILL";
        case RespKind::PAGE_FAULT:   return "PAGE_FAULT";
        case RespKind::ACCESS_FAULT: return "ACCESS_FAULT";
        case RespKind::ABORTED:      return "ABORTED";
    }
    return "?";
}

}  // namespace sv32

// ============================================================================
// Transaction Structs
// ============================================================================
enum class AbortPhase : uint8_t {
    NONE = 0,
    IDLE_IGNORE,   // Assert abort while in PTW_IDLE alongside miss
    L1_AR,         // Assert abort during PTW_L1_AR
    L1_R,          // Assert abort during PTW_L1_R
    L1_CHECK,      // Assert abort during PTW_CHECK_L1
    L2_AR,         // Assert abort during PTW_L2_AR
    L2_R,          // Assert abort during PTW_L2_R
    L2_CHECK       // Assert abort during PTW_CHECK_L2
};

struct PteMemEntry {
    uint32_t data  = 0;
    uint8_t  rresp = sv32::AXI_OKAY;
};

struct PtwScenario {
    std::string   desc;
    dv::NegPolicy neg_policy = dv::NegPolicy::NORMAL;

    // Launch inputs
    uint8_t  itlb_miss     = 0;
    uint32_t itlb_va       = 0;
    uint8_t  dtlb_miss     = 0;
    uint32_t dtlb_va       = 0;
    uint8_t  dtlb_is_store = 0;
    uint32_t satp          = 0;
    uint8_t  priv_mode     = sv32::PRIV_S;
    uint8_t  mstatus_sum   = 0;
    uint8_t  mstatus_mxr   = 0;
    uint8_t  mstatus_mprv  = 0;
    uint8_t  mstatus_mpp   = 0;

    // Backing PTE memory entries for this walk (physical byte addr -> {pte, rresp})
    std::vector<std::pair<uint32_t, PteMemEntry>> pte_writes;

    // AXI wait profile for L1 and L2 fetches
    uint8_t l1_ar_wait = 0;
    uint8_t l1_r_wait  = 0;
    uint8_t l2_ar_wait = 0;
    uint8_t l2_r_wait  = 0;

    // Abort injection
    AbortPhase abort_phase  = AbortPhase::NONE;
    bool       use_sfence   = false;  // true => sfence_abort, false => itlb_abort

    // Mid-flight input mutation (verify context latching in PTW_IDLE)
    bool mutate_mid_flight  = false;

    // Mid-flight synchronous reset test
    bool inject_reset_mid   = false;

    // Idle cycles to insert after this scenario finishes
    uint8_t post_idle_cycles = 0;
};

struct Sv32_PTW_InTx {
    uint64_t seq_id        = 0;
    uint64_t start_cycle   = 0;

    // Sampled at launch in PTW_IDLE
    uint8_t  itlb_miss     = 0;
    uint32_t itlb_va       = 0;
    uint8_t  itlb_abort    = 0;
    uint8_t  dtlb_miss     = 0;
    uint32_t dtlb_va       = 0;
    uint8_t  dtlb_is_store = 0;
    uint8_t  sfence_abort  = 0;
    uint32_t satp          = 0;
    uint8_t  priv_mode     = 0;
    uint8_t  mstatus_sum   = 0;
    uint8_t  mstatus_mxr   = 0;
    uint8_t  mstatus_mprv  = 0;
    uint8_t  mstatus_mpp   = 0;

    // Observed AXI beats during the walk (passively recorded by InMonitor)
    struct AxiBeat {
        uint32_t araddr  = 0;
        uint8_t  arlen   = 0;
        uint8_t  arsize  = 0;
        uint8_t  arburst = 0;
        uint32_t rdata   = 0;
        uint8_t  rresp   = 0;
        uint8_t  rlast   = 0;
        bool     r_done  = false;
    };
    std::vector<AxiBeat> axi_beats;

    // Observed abort assertions during active walk (before PTW_RESP)
    bool saw_sfence_abort = false;
    bool saw_itlb_abort   = false;
};

struct Sv32_PTW_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
    bool     aborted_return = false;  // ptw_busy fell to 0 with no response pulse

    uint8_t  itlb_refill_valid = 0;
    uint8_t  itlb_page_fault   = 0;
    uint8_t  itlb_access_fault = 0;
    uint8_t  dtlb_refill_valid = 0;
    uint8_t  dtlb_page_fault   = 0;
    uint8_t  dtlb_access_fault = 0;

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
};

// ============================================================================
// 1. AXI4 Read-Only 32-Bit PTE Slave Responder (with Configurable Wait & rresp)
// ============================================================================
class PtwAxiResponder {
public:
    enum class State { IDLE, SEND_R };
    State    state     = State::IDLE;
    uint32_t req_addr  = 0;
    uint8_t  ar_wait   = 0;
    uint8_t  r_wait    = 0;
    uint8_t  fetch_idx = 0;  // 0 = L1, 1 = L2

    uint8_t cfg_l1_ar_wait = 0;
    uint8_t cfg_l1_r_wait  = 0;
    uint8_t cfg_l2_ar_wait = 0;
    uint8_t cfg_l2_r_wait  = 0;

    std::map<uint32_t, PteMemEntry> mem;

    void reset() {
        state     = State::IDLE;
        req_addr  = 0;
        ar_wait   = 0;
        r_wait    = 0;
        fetch_idx = 0;
    }

    void configure_walk(const PtwScenario& sc) {
        for (const auto& kv : sc.pte_writes) {
            mem[kv.first & ~0x3U] = kv.second;
        }
        cfg_l1_ar_wait = sc.l1_ar_wait;
        cfg_l1_r_wait  = sc.l1_r_wait;
        cfg_l2_ar_wait = sc.l2_ar_wait;
        cfg_l2_r_wait  = sc.l2_r_wait;
        fetch_idx      = 0;
        ar_wait        = cfg_l1_ar_wait;
        r_wait         = 0;
        state          = State::IDLE;
    }

    PteMemEntry lookup(uint32_t addr) const {
        auto it = mem.find(addr & ~0x3U);
        if (it != mem.end()) return it->second;
        return PteMemEntry{0U, sv32::AXI_OKAY};  // Unmapped => V=0 PTE
    }

    void drive_outputs(VSv32_PTW_dv* dut, bool in_reset) {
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
                auto entry        = lookup(req_addr);
                dut->m_axi_rvalid = 1;
                dut->m_axi_rdata  = entry.data;
                dut->m_axi_rresp  = entry.rresp & 0x3U;
                dut->m_axi_rlast  = 1;
            } else {
                dut->m_axi_rvalid = 0;
                dut->m_axi_rdata  = 0;
                dut->m_axi_rresp  = 0;
                dut->m_axi_rlast  = 0;
            }
        }
    }

    void step_before_posedge(const VSv32_PTW_dv* dut, bool in_reset) {
        if (in_reset) {
            reset();
            return;
        }
        if (state == State::IDLE) {
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                req_addr = dut->m_axi_araddr;
                r_wait   = (fetch_idx == 0) ? cfg_l1_r_wait : cfg_l2_r_wait;
                state    = State::SEND_R;
            } else if (dut->m_axi_arvalid && ar_wait > 0) {
                ar_wait--;
            }
        } else {
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                state = State::IDLE;
                fetch_idx++;
                ar_wait = (fetch_idx == 1) ? cfg_l2_ar_wait : 0;
            } else if (r_wait > 0) {
                r_wait--;
            }
        }
    }
};

// ============================================================================
// 2. GENERATOR: Directed + Corner + Weighted Constrained-Random Suite
// ============================================================================
class Sv32_PTW_Generator {
public:
    std::queue<PtwScenario> q;

    // Helper to create a clean 2-level (4 KB) scenario
    static PtwScenario make_4kb(
        const std::string& desc,
        bool is_dtlb, bool is_store,
        uint32_t va, uint16_t asid,
        uint32_t root_ppn20, uint32_t l2_ppn20, uint32_t leaf_ppn20,
        uint8_t leaf_flags, uint8_t priv,
        uint8_t sum = 0, uint8_t mxr = 0, uint8_t mprv = 0, uint8_t mpp = 0,
        uint8_t l1_ar_w = 0, uint8_t l1_r_w = 0, uint8_t l2_ar_w = 0, uint8_t l2_r_w = 0) {
        PtwScenario sc;
        sc.desc          = desc;
        sc.itlb_miss     = is_dtlb ? 0 : 1;
        sc.itlb_va       = is_dtlb ? 0 : va;
        sc.dtlb_miss     = is_dtlb ? 1 : 0;
        sc.dtlb_va       = is_dtlb ? va : 0;
        sc.dtlb_is_store = is_store ? 1 : 0;
        sc.satp          = sv32::make_satp(1, asid, root_ppn20);
        sc.priv_mode     = priv;
        sc.mstatus_sum   = sum;
        sc.mstatus_mxr   = mxr;
        sc.mstatus_mprv  = mprv;
        sc.mstatus_mpp   = mpp;
        sc.l1_ar_wait    = l1_ar_w;
        sc.l1_r_wait     = l1_r_w;
        sc.l2_ar_wait    = l2_ar_w;
        sc.l2_r_wait     = l2_r_w;

        uint32_t l1_addr = sv32::l1_pte_addr(root_ppn20, va);
        uint32_t l2_addr = sv32::l2_pte_addr(l2_ppn20, va);
        // Non-leaf pointer: V=1, R=W=X=0, U=A=D=0
        sc.pte_writes.push_back({l1_addr, PteMemEntry{sv32::make_pte(l2_ppn20, sv32::PTE_V), sv32::AXI_OKAY}});
        sc.pte_writes.push_back({l2_addr, PteMemEntry{sv32::make_pte(leaf_ppn20, leaf_flags), sv32::AXI_OKAY}});
        return sc;
    }

    // Helper to create a 1-level (4 MB superpage) scenario
    static PtwScenario make_4mb(
        const std::string& desc,
        bool is_dtlb, bool is_store,
        uint32_t va, uint16_t asid,
        uint32_t root_ppn20, uint32_t super_ppn20,  // lower 10 bits 0 for aligned
        uint8_t leaf_flags, uint8_t priv,
        uint8_t sum = 0, uint8_t mxr = 0, uint8_t mprv = 0, uint8_t mpp = 0,
        uint8_t l1_ar_w = 0, uint8_t l1_r_w = 0) {
        PtwScenario sc;
        sc.desc          = desc;
        sc.itlb_miss     = is_dtlb ? 0 : 1;
        sc.itlb_va       = is_dtlb ? 0 : va;
        sc.dtlb_miss     = is_dtlb ? 1 : 0;
        sc.dtlb_va       = is_dtlb ? va : 0;
        sc.dtlb_is_store = is_store ? 1 : 0;
        sc.satp          = sv32::make_satp(1, asid, root_ppn20);
        sc.priv_mode     = priv;
        sc.mstatus_sum   = sum;
        sc.mstatus_mxr   = mxr;
        sc.mstatus_mprv  = mprv;
        sc.mstatus_mpp   = mpp;
        sc.l1_ar_wait    = l1_ar_w;
        sc.l1_r_wait     = l1_r_w;

        uint32_t l1_addr = sv32::l1_pte_addr(root_ppn20, va);
        sc.pte_writes.push_back({l1_addr, PteMemEntry{sv32::make_pte(super_ppn20, leaf_flags), sv32::AXI_OKAY}});
        return sc;
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(120, 220, len_override);

        using namespace sv32;

        // ====================================================================
        // PHASE 1: Directed Architectural Verification Vectors
        // ====================================================================

        // 1. Valid 4 KB Translations (I-TLB, D-TLB Load, D-TLB Store in S & U)
        q.push(make_4kb("DIR_4KB_ITLB_S", false, false, 0x80001004U, 0x001, 0x80100, 0x80101, 0x80200,
                        PTE_V | PTE_X | PTE_A | PTE_G, PRIV_S));
        q.push(make_4kb("DIR_4KB_ITLB_U", false, false, 0x00402000U, 0x042, 0x80100, 0x80102, 0x80201,
                        PTE_V | PTE_X | PTE_U | PTE_A, PRIV_U));
        q.push(make_4kb("DIR_4KB_DTLB_LD_S", true, false, 0xC0003008U, 0x1FF, 0x80100, 0x80103, 0x80202,
                        PTE_V | PTE_R | PTE_A, PRIV_S));
        q.push(make_4kb("DIR_4KB_DTLB_LD_U", true, false, 0x1000400CU, 0x15A, 0x80100, 0x80104, 0x80203,
                        PTE_V | PTE_R | PTE_U | PTE_A, PRIV_U));
        q.push(make_4kb("DIR_4KB_DTLB_ST_S", true, true, 0xFFFFF000U, 0x000, 0x80100, 0x80105, 0x80204,
                        PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S));
        q.push(make_4kb("DIR_4KB_DTLB_ST_U", true, true, 0x00000000U, 0x100, 0x80100, 0x80106, 0x80205,
                        PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D, PRIV_U));

        // 2. Valid 4 MB Superpage Translations (L1 leaf, PPN[0]==0)
        q.push(make_4mb("DIR_4MB_ITLB_S", false, false, 0x80400123U, 0x011, 0x80110, 0x80400,
                        PTE_V | PTE_X | PTE_A | PTE_G, PRIV_S));
        q.push(make_4mb("DIR_4MB_DTLB_LD_U", true, false, 0x04800456U, 0x022, 0x80110, 0x80800,
                        PTE_V | PTE_R | PTE_U | PTE_A, PRIV_U));
        q.push(make_4mb("DIR_4MB_DTLB_ST_S", true, true, 0xFC000789U, 0x033, 0x80110, 0x80C00,
                        PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S));

        // 3. mstatus SUM, MXR, and MPRV/MPP rules
        q.push(make_4kb("DIR_SUM1_DLD_S_ON_U", true, false, 0x12345000U, 0x005, 0x80120, 0x80121, 0x80300,
                        PTE_V | PTE_R | PTE_U | PTE_A, PRIV_S, /*sum=*/1));
        q.push(make_4kb("DIR_SUM0_DLD_S_ON_U_PF", true, false, 0x12346000U, 0x005, 0x80120, 0x80121, 0x80301,
                        PTE_V | PTE_R | PTE_U | PTE_A, PRIV_S, /*sum=*/0));
        q.push(make_4kb("DIR_SUM1_IF_S_ON_U_PF", false, false, 0x12347000U, 0x005, 0x80120, 0x80121, 0x80302,
                        PTE_V | PTE_X | PTE_U | PTE_A, PRIV_S, /*sum=*/1));
        q.push(make_4kb("DIR_MXR1_DLD_XONLY", true, false, 0x12348000U, 0x006, 0x80120, 0x80122, 0x80303,
                        PTE_V | PTE_X | PTE_A, PRIV_S, /*sum=*/0, /*mxr=*/1));
        q.push(make_4kb("DIR_MXR0_DLD_XONLY_PF", true, false, 0x12349000U, 0x006, 0x80120, 0x80122, 0x80304,
                        PTE_V | PTE_X | PTE_A, PRIV_S, /*sum=*/0, /*mxr=*/0));
        q.push(make_4kb("DIR_MXR1_DST_XONLY_PF", true, true, 0x1234A000U, 0x006, 0x80120, 0x80122, 0x80305,
                        PTE_V | PTE_X | PTE_A | PTE_D, PRIV_S, /*sum=*/0, /*mxr=*/1));
        q.push(make_4kb("DIR_MPRV_M_AS_S_PASS", true, false, 0x1234B000U, 0x007, 0x80120, 0x80123, 0x80306,
                        PTE_V | PTE_R | PTE_A, PRIV_M, /*sum=*/0, /*mxr=*/0, /*mprv=*/1, /*mpp=*/PRIV_S));
        q.push(make_4kb("DIR_MPRV_M_AS_U_PASS", true, false, 0x1234C000U, 0x007, 0x80120, 0x80123, 0x80307,
                        PTE_V | PTE_R | PTE_U | PTE_A, PRIV_M, /*sum=*/0, /*mxr=*/0, /*mprv=*/1, /*mpp=*/PRIV_U));
        q.push(make_4kb("DIR_MPRV_M_AS_U_ON_S_PF", true, false, 0x1234D000U, 0x007, 0x80120, 0x80123, 0x80308,
                        PTE_V | PTE_R | PTE_A, PRIV_M, /*sum=*/1, /*mxr=*/0, /*mprv=*/1, /*mpp=*/PRIV_U));
        q.push(make_4kb("DIR_MPRV_M_AS_S_SUM1_PASS", true, true, 0x1234E000U, 0x007, 0x80120, 0x80123, 0x80309,
                        PTE_V | PTE_R | PTE_W | PTE_U | PTE_A | PTE_D, PRIV_M, /*sum=*/1, /*mxr=*/0, /*mprv=*/1, /*mpp=*/PRIV_S));

        // 4. Svade A/D Page Faults (4 KB & 4 MB)
        q.push(make_4kb("DIR_SVADE_A0_IF_PF", false, false, 0x20001000U, 0x010, 0x80130, 0x80131, 0x80400,
                        PTE_V | PTE_X, PRIV_S));
        q.push(make_4kb("DIR_SVADE_A0_LD_PF", true, false, 0x20002000U, 0x010, 0x80130, 0x80131, 0x80401,
                        PTE_V | PTE_R, PRIV_S));
        q.push(make_4kb("DIR_SVADE_D0_ST_PF", true, true, 0x20003000U, 0x010, 0x80130, 0x80131, 0x80402,
                        PTE_V | PTE_R | PTE_W | PTE_A, PRIV_S));
        q.push(make_4mb("DIR_SVADE_4MB_D0_ST_PF", true, true, 0x24000000U, 0x010, 0x80130, 0x81000,
                        PTE_V | PTE_R | PTE_W | PTE_A, PRIV_S));
        q.push(make_4kb("DIR_U_ACCESS_S_PAGE_PF", true, false, 0x20004000U, 0x010, 0x80130, 0x80131, 0x80403,
                        PTE_V | PTE_R | PTE_A, PRIV_U));
        q.push(make_4kb("DIR_NO_X_IF_PF", false, false, 0x20005000U, 0x010, 0x80130, 0x80131, 0x80404,
                        PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S));
        q.push(make_4kb("DIR_NO_W_ST_PF", true, true, 0x20006000U, 0x010, 0x80130, 0x80131, 0x80405,
                        PTE_V | PTE_R | PTE_A | PTE_D, PRIV_S));

        // 5. PTE Encoding & Structural Page Faults
        // L1 V=0
        q.push(make_4mb("DIR_L1_V0_PF", false, false, 0x30000000U, 0x020, 0x80140, 0x81400, 0x00, PRIV_S));
        // L1 W=1, R=0 (reserved)
        q.push(make_4mb("DIR_L1_W1R0_PF", true, true, 0x30400000U, 0x020, 0x80140, 0x81400,
                        PTE_V | PTE_W | PTE_A | PTE_D, PRIV_S));
        q.push(make_4mb("DIR_L1_W1R0X1_PF", false, false, 0x30800000U, 0x020, 0x80140, 0x81400,
                        PTE_V | PTE_W | PTE_X | PTE_A | PTE_D, PRIV_S));
        // L1 misaligned superpage (PPN[0] != 0)
        q.push(make_4mb("DIR_L1_MISALIGN_SUPER_PF", true, false, 0x30C00000U, 0x020, 0x80140, 0x81401,
                        PTE_V | PTE_R | PTE_A, PRIV_S));
        // L1 non-leaf pointer with reserved D=1, A=1, U=1
        {
            const uint8_t res_bits[3] = {PTE_D, PTE_A, PTE_U};
            const char*   res_names[3] = {"DIR_L1_PTR_RES_D_PF", "DIR_L1_PTR_RES_A_PF", "DIR_L1_PTR_RES_U_PF"};
            for (int i = 0; i < 3; ++i) {
                PtwScenario sc = make_4kb(res_names[i], true, false, 0x31000000U + i * 0x400000U, 0x021,
                                          0x80141, 0x80142, 0x80500, PTE_V | PTE_R | PTE_A, PRIV_S);
                sc.pte_writes[0].second.data = make_pte(0x80142, PTE_V | res_bits[i]);
                q.push(sc);
            }
        }
        // L2 V=0, L2 non-leaf pointer, L2 W&&!R
        q.push(make_4kb("DIR_L2_V0_PF", true, false, 0x32001000U, 0x022, 0x80143, 0x80144, 0x80501, 0x00, PRIV_S));
        q.push(make_4kb("DIR_L2_NONLEAF_PF", false, false, 0x32002000U, 0x022, 0x80143, 0x80144, 0x80502, PTE_V, PRIV_S));
        q.push(make_4kb("DIR_L2_W1R0_PF", true, true, 0x32003000U, 0x022, 0x80143, 0x80144, 0x80503,
                        PTE_V | PTE_W | PTE_A | PTE_D, PRIV_S));

        // 6. 32-bit PA Subset & AXI Access Faults
        {
            PtwScenario sc = make_4kb("DIR_SATP_PPN_HI_ITLB_AF", false, false, 0x40001000U, 0x030,
                                      0x80150, 0x80151, 0x80600, PTE_V | PTE_X | PTE_A, PRIV_S);
            sc.satp = make_satp(1, 0x030, 0x180150U);  // satp[20]=1
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_SATP_PPN_HI_DTLB_AF", true, true, 0x40002000U, 0x031,
                                      0x80150, 0x80151, 0x80601, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S);
            sc.satp = make_satp(1, 0x031, 0x280150U);  // satp[21]=1
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_L1_PTR_PPN_HI_AF", true, false, 0x40401000U, 0x032,
                                      0x80150, 0x80152, 0x80602, PTE_V | PTE_R | PTE_A, PRIV_S);
            sc.pte_writes[0].second.data = make_pte(0x380152U, PTE_V);  // pte[31:30]=3
            q.push(sc);
        }
        {
            PtwScenario sc = make_4mb("DIR_L1_SUPER_PPN_HI_AF", false, false, 0x40800000U, 0x033,
                                      0x80150, 0x81800, PTE_V | PTE_X | PTE_A, PRIV_S);
            sc.pte_writes[0].second.data = make_pte(0x181800U, PTE_V | PTE_X | PTE_A);  // pte[30]=1
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_L2_LEAF_PPN_HI_AF", true, true, 0x40C01000U, 0x034,
                                      0x80150, 0x80153, 0x80603, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S);
            sc.pte_writes[1].second.data = make_pte(0x280603U, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D);
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_L1_AXI_SLVERR_AF", false, false, 0x41001000U, 0x035,
                                      0x80150, 0x80154, 0x80604, PTE_V | PTE_X | PTE_A, PRIV_S);
            sc.pte_writes[0].second.rresp = AXI_SLVERR;
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_L1_AXI_DECERR_AF", true, false, 0x41401000U, 0x036,
                                      0x80150, 0x80155, 0x80605, PTE_V | PTE_R | PTE_A, PRIV_S);
            sc.pte_writes[0].second.rresp = AXI_DECERR;
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_L2_AXI_SLVERR_AF", true, true, 0x41801000U, 0x037,
                                      0x80150, 0x80156, 0x80606, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S);
            sc.pte_writes[1].second.rresp = AXI_SLVERR;
            q.push(sc);
        }

        // 7. Arbitration (D-TLB > I-TLB) & Idle Abort Ignore
        {
            PtwScenario sc = make_4kb("DIR_ARB_DTLB_WINS", true, false, 0x50001000U, 0x040,
                                      0x80160, 0x80161, 0x80700, PTE_V | PTE_R | PTE_A, PRIV_S);
            sc.itlb_miss = 1;
            sc.itlb_va   = 0x50402000U;
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_IDLE_ITLB_ABORT_IGN", false, false, 0x50801000U, 0x041,
                                      0x80160, 0x80162, 0x80701, PTE_V | PTE_X | PTE_A, PRIV_S);
            sc.abort_phase = AbortPhase::IDLE_IGNORE;
            sc.use_sfence  = false;
            q.push(sc);
        }
        {
            PtwScenario sc = make_4kb("DIR_IDLE_SFENCE_ABORT_IGN", true, false, 0x50C01000U, 0x042,
                                      0x80160, 0x80163, 0x80702, PTE_V | PTE_R | PTE_A, PRIV_S);
            sc.abort_phase = AbortPhase::IDLE_IGNORE;
            sc.use_sfence  = true;
            q.push(sc);
        }

        // 8. AXI4-Compliant Walk Aborts across L1/L2 AR/R/CHECK phases (with AXI backpressure!)
        {
            const AbortPhase phases[] = {
                AbortPhase::L1_AR, AbortPhase::L1_R, AbortPhase::L1_CHECK,
                AbortPhase::L2_AR, AbortPhase::L2_R, AbortPhase::L2_CHECK
            };
            const char* pnames[] = {"L1_AR", "L1_R", "L1_CHK", "L2_AR", "L2_R", "L2_CHK"};
            for (int i = 0; i < 6; ++i) {
                // itlb_abort on I-TLB walk (must abort cleanly after AXI handshake)
                PtwScenario sci = make_4kb(std::string("DIR_ITLB_ABORT_") + pnames[i],
                                           false, false, 0x60000000U + i * 0x1000U, 0x050,
                                           0x80170, 0x80171, 0x80800 + i, PTE_V | PTE_X | PTE_A, PRIV_S,
                                           0, 0, 0, 0, /*ar/r waits*/ 3, 3, 3, 3);
                sci.abort_phase = phases[i];
                sci.use_sfence  = false;
                q.push(sci);

                // sfence_abort on D-TLB walk (must abort cleanly after AXI handshake)
                PtwScenario scd = make_4kb(std::string("DIR_SFENCE_DTLB_ABORT_") + pnames[i],
                                           true, false, 0x61000000U + i * 0x1000U, 0x051,
                                           0x80170, 0x80172, 0x80810 + i, PTE_V | PTE_R | PTE_A, PRIV_S,
                                           0, 0, 0, 0, /*ar/r waits*/ 2, 2, 2, 2);
                scd.abort_phase = phases[i];
                scd.use_sfence  = true;
                q.push(scd);
            }
            // itlb_abort during a D-TLB walk MUST NOT abort the D-TLB walk!
            PtwScenario sc_no_ab = make_4kb("DIR_ITLB_ABORT_DURING_DTLB_NOOP",
                                            true, true, 0x62001000U, 0x052,
                                            0x80170, 0x80173, 0x80820, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S,
                                            0, 0, 0, 0, 2, 2, 2, 2);
            sc_no_ab.abort_phase = AbortPhase::L1_R;
            sc_no_ab.use_sfence  = false;
            q.push(sc_no_ab);
        }

        // 9. Context Latching (Mid-Flight Input Mutation)
        {
            PtwScenario sc = make_4kb("DIR_MID_FLIGHT_MUTATE", true, false, 0x70001000U, 0x060,
                                      0x80180, 0x80181, 0x80900, PTE_V | PTE_R | PTE_A, PRIV_S,
                                      0, 0, 0, 0, 2, 2, 2, 2);
            sc.mutate_mid_flight = true;
            q.push(sc);
        }

        // 10. Mid-Flight Synchronous Reset + Recovery Walk
        {
            PtwScenario sc = make_4kb("DIR_MID_FLIGHT_RESET", false, false, 0x71001000U, 0x061,
                                      0x80180, 0x80182, 0x80901, PTE_V | PTE_X | PTE_A, PRIV_S,
                                      0, 0, 0, 0, 4, 4, 2, 2);
            sc.inject_reset_mid = true;
            q.push(sc);
            q.push(make_4kb("DIR_POST_RESET_RECOVER", true, true, 0x71002000U, 0x062,
                            0x80180, 0x80182, 0x80902, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D, PRIV_S));
        }

        // ====================================================================
        // PHASE 2: Seeded Constrained-Random Suite
        // ====================================================================
        enum class RandCat {
            VALID_4KB,
            VALID_4MB,
            PERM_OR_AD_PF,
            STRUCT_PF,
            ACCESS_FAULT,
            ABORT_WALK,
            ARB_CONTENTION
        };

        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::VALID_4KB,      30)
              .add(RandCat::VALID_4MB,      15)
              .add(RandCat::PERM_OR_AD_PF,  18)
              .add(RandCat::STRUCT_PF,      12)
              .add(RandCat::ACCESS_FAULT,   10)
              .add(RandCat::ABORT_WALK,     10)
              .add(RandCat::ARB_CONTENTION,  5);

        for (uint64_t i = 0; i < rand_len; ++i) {
            RandCat  cat       = picker.pick(rng);
            bool     is_dtlb   = (cat == RandCat::ARB_CONTENTION) ? true : rng.chance(60);
            bool     is_store  = is_dtlb ? rng.chance(45) : false;
            uint32_t va        = rng.u32();
            uint16_t asid      = static_cast<uint16_t>(rng.range_u32(0, 0x1FFU));
            uint32_t root_ppn  = rng.range_u32(0x10000U, 0x7FFFFU);
            uint32_t l2_ppn    = rng.range_u32(0x80000U, 0xBFFFFU);
            uint32_t leaf_ppn  = rng.range_u32(0xC0000U, 0xFFFFFU);
            uint32_t super_ppn = (rng.range_u32(0x001U, 0x3FFU) << 10);  // aligned PPN[0]==0

            uint8_t priv = rng.chance(50) ? PRIV_S : PRIV_U;
            uint8_t sum  = rng.chance(50) ? 1 : 0;
            uint8_t mxr  = rng.chance(50) ? 1 : 0;
            uint8_t mprv = 0;
            uint8_t mpp  = PRIV_S;
            if (is_dtlb && rng.chance(25)) {
                priv = PRIV_M;
                mprv = 1;
                mpp  = rng.chance(50) ? PRIV_S : PRIV_U;
            }
            uint8_t eff_priv = (is_dtlb && priv == PRIV_M && mprv) ? mpp : priv;

            uint8_t l1_ar_w = static_cast<uint8_t>(rng.range_u32(0, 3));
            uint8_t l1_r_w  = static_cast<uint8_t>(rng.range_u32(0, 3));
            uint8_t l2_ar_w = static_cast<uint8_t>(rng.range_u32(0, 3));
            uint8_t l2_r_w  = static_cast<uint8_t>(rng.range_u32(0, 3));

            auto make_valid_flags = [&]() -> uint8_t {
                uint8_t f = PTE_V | PTE_A;
                if (rng.chance(30)) f |= PTE_G;
                if (eff_priv == PRIV_U) {
                    f |= PTE_U;
                } else if (is_dtlb && sum && rng.chance(40)) {
                    f |= PTE_U;
                }
                if (!is_dtlb) {
                    f |= PTE_X;
                    if (rng.chance(50)) f |= PTE_R;
                    if (rng.chance(30)) f |= PTE_D;
                } else if (is_store) {
                    f |= PTE_R | PTE_W | PTE_D;
                    if (rng.chance(30)) f |= PTE_X;
                } else {
                    if (mxr && rng.chance(35)) f |= PTE_X;
                    else                       f |= PTE_R;
                    if (rng.chance(40)) f |= PTE_D;
                }
                return f;
            };

            PtwScenario sc;
            if (cat == RandCat::VALID_4KB || cat == RandCat::ARB_CONTENTION) {
                sc = make_4kb("RAND_4KB", is_dtlb, is_store, va, asid, root_ppn, l2_ppn, leaf_ppn,
                              make_valid_flags(), priv, sum, mxr, mprv, mpp, l1_ar_w, l1_r_w, l2_ar_w, l2_r_w);
                if (cat == RandCat::ARB_CONTENTION) {
                    sc.desc      = "RAND_ARB";
                    sc.itlb_miss = 1;
                    sc.itlb_va   = rng.u32();
                }
            } else if (cat == RandCat::VALID_4MB) {
                sc = make_4mb("RAND_4MB", is_dtlb, is_store, va, asid, root_ppn, super_ppn,
                              make_valid_flags(), priv, sum, mxr, mprv, mpp, l1_ar_w, l1_r_w);
            } else if (cat == RandCat::PERM_OR_AD_PF) {
                bool super = rng.chance(35);
                uint8_t f = make_valid_flags();
                int fault_kind = rng.range_int(0, 4);
                if (fault_kind == 0) {
                    f &= ~PTE_A;  // Svade A==0
                } else if (fault_kind == 1 && is_store) {
                    f &= ~PTE_D;  // Svade D==0 on store
                } else if (fault_kind == 2) {
                    // Flip U bit to cause privilege fault
                    if (eff_priv == PRIV_U) f &= ~PTE_U;
                    else { f |= PTE_U; if (is_dtlb) sum = 0; }
                } else if (fault_kind == 3) {
                    // Clear required RWX bit while keeping valid leaf
                    if (!is_dtlb)      { f = (f & ~PTE_X) | PTE_R; }
                    else if (is_store) { f = (f & ~PTE_W) | PTE_R; }
                    else               { f = (f & ~(PTE_R | PTE_W)) | PTE_X; mxr = 0; }
                } else {
                    f &= ~PTE_A;
                }
                if (super) {
                    sc = make_4mb("RAND_PERM_4MB_PF", is_dtlb, is_store, va, asid, root_ppn, super_ppn,
                                  f, priv, sum, mxr, mprv, mpp, l1_ar_w, l1_r_w);
                } else {
                    sc = make_4kb("RAND_PERM_4KB_PF", is_dtlb, is_store, va, asid, root_ppn, l2_ppn, leaf_ppn,
                                  f, priv, sum, mxr, mprv, mpp, l1_ar_w, l1_r_w, l2_ar_w, l2_r_w);
                }
            } else if (cat == RandCat::STRUCT_PF) {
                int kind = rng.range_int(0, 5);
                sc = make_4kb("RAND_STRUCT_PF", is_dtlb, is_store, va, asid, root_ppn, l2_ppn, leaf_ppn,
                              make_valid_flags(), priv, sum, mxr, mprv, mpp, l1_ar_w, l1_r_w, l2_ar_w, l2_r_w);
                if (kind == 0) {
                    sc.pte_writes[0].second.data &= ~PTE_V;  // L1 V=0
                } else if (kind == 1) {
                    sc.pte_writes[0].second.data = make_pte(super_ppn, PTE_V | PTE_W | PTE_A | PTE_D);  // L1 W&&!R
                } else if (kind == 2) {
                    uint32_t bad_super = super_ppn | rng.range_u32(1, 0x3FFU);
                    sc.pte_writes[0].second.data = make_pte(bad_super, make_valid_flags());  // Misaligned superpage
                } else if (kind == 3) {
                    uint8_t bad_ptr = (rng.chance(33) ? PTE_D : (rng.chance(50) ? PTE_A : PTE_U));
                    sc.pte_writes[0].second.data = make_pte(l2_ppn, PTE_V | bad_ptr);  // Reserved ptr D/A/U
                } else if (kind == 4) {
                    sc.pte_writes[1].second.data = make_pte(leaf_ppn, PTE_V);  // L2 non-leaf
                } else {
                    sc.pte_writes[1].second.data = make_pte(leaf_ppn, PTE_V | PTE_W | PTE_A | PTE_D);  // L2 W&&!R
                }
            } else if (cat == RandCat::ACCESS_FAULT) {
                int kind = rng.range_int(0, 4);
                uint32_t hi = rng.range_u32(1, 3) << 20;
                uint8_t bad_rresp = static_cast<uint8_t>(rng.range_u32(1, 3));
                sc = make_4kb("RAND_AF", is_dtlb, is_store, va, asid, root_ppn, l2_ppn, leaf_ppn,
                              make_valid_flags(), priv, sum, mxr, mprv, mpp, l1_ar_w, l1_r_w, l2_ar_w, l2_r_w);
                if (kind == 0) {
                    sc.satp = make_satp(1, asid, root_ppn | hi);
                } else if (kind == 1) {
                    sc.pte_writes[0].second.data = make_pte(l2_ppn | hi, PTE_V);
                } else if (kind == 2) {
                    sc.pte_writes[1].second.data = make_pte(leaf_ppn | hi, make_valid_flags());
                } else if (kind == 3) {
                    sc.pte_writes[0].second.rresp = bad_rresp;
                } else {
                    sc.pte_writes[1].second.rresp = bad_rresp;
                }
            } else {  // ABORT_WALK
                sc = make_4kb("RAND_ABORT", is_dtlb, is_store, va, asid, root_ppn, l2_ppn, leaf_ppn,
                              make_valid_flags(), priv, sum, mxr, mprv, mpp,
                              static_cast<uint8_t>(rng.range_u32(1, 3)),
                              static_cast<uint8_t>(rng.range_u32(1, 3)),
                              static_cast<uint8_t>(rng.range_u32(1, 3)),
                              static_cast<uint8_t>(rng.range_u32(1, 3)));
                static const AbortPhase kPhases[] = {
                    AbortPhase::IDLE_IGNORE, AbortPhase::L1_AR, AbortPhase::L1_R,
                    AbortPhase::L1_CHECK,    AbortPhase::L2_AR, AbortPhase::L2_R, AbortPhase::L2_CHECK
                };
                sc.abort_phase = kPhases[rng.range_u32(0, 6)];
                sc.use_sfence  = is_dtlb ? rng.chance(75) : rng.chance(50);
            }

            sc.mutate_mid_flight = rng.chance(25);
            sc.post_idle_cycles  = rng.chance(30) ? static_cast<uint8_t>(rng.range_u32(1, 2)) : 0;
            q.push(sc);
        }
    }

    bool has_next() const { return !q.empty(); }
    PtwScenario next() {
        PtwScenario sc = std::move(q.front());
        q.pop();
        return sc;
    }
};

// ============================================================================
// 3. GOLDEN REFERENCE MODEL & CHECKER / SCOREBOARD
// ============================================================================
struct GoldenExpect {
    bool           is_dtlb         = false;
    sv32::RespKind resp            = sv32::RespKind::NONE;
    int            expected_axi_n  = 0;
    uint32_t       exp_l1_addr     = 0;
    uint32_t       exp_l2_addr     = 0;
    uint32_t       refill_vpn      = 0;
    uint16_t       refill_asid     = 0;
    uint32_t       refill_ppn      = 0;
    uint8_t        refill_super    = 0;
    uint8_t        refill_g        = 0;
    uint8_t        refill_r        = 0;
    uint8_t        refill_w        = 0;
    uint8_t        refill_x        = 0;
    uint8_t        refill_u        = 0;
    uint8_t        refill_a        = 0;
    uint8_t        refill_d        = 0;
};

static bool check_svade_permissions(
    bool is_dtlb, bool is_store, uint8_t priv_mode,
    uint8_t mstatus_sum, uint8_t mstatus_mxr, uint8_t mstatus_mprv, uint8_t mstatus_mpp,
    uint32_t pte) {
    using namespace sv32;
    uint8_t eff_priv = (is_dtlb && priv_mode == PRIV_M && mstatus_mprv) ? mstatus_mpp : priv_mode;

    bool r = (pte & PTE_R) != 0;
    bool w = (pte & PTE_W) != 0;
    bool x = (pte & PTE_X) != 0;
    bool u = (pte & PTE_U) != 0;
    bool a = (pte & PTE_A) != 0;
    bool d = (pte & PTE_D) != 0;

    // Privilege vs U bit
    if (eff_priv == PRIV_U) {
        if (!u) return false;
    } else if (eff_priv == PRIV_S) {
        if (u) {
            if (!is_dtlb) return false;       // S-mode can NEVER execute U=1 page
            if (!mstatus_sum) return false;   // S-mode data access to U=1 requires SUM=1
        }
    }

    // Access type vs R/W/X + MXR
    if (!is_dtlb) {
        if (!x) return false;
    } else if (is_store) {
        if (!w) return false;
    } else {
        if (!(r || (mstatus_mxr && x))) return false;
    }

    // Svade A/D bits
    if (!a) return false;
    if (is_dtlb && is_store && !d) return false;

    return true;
}

static GoldenExpect compute_golden(const Sv32_PTW_InTx& in) {
    using namespace sv32;
    GoldenExpect g{};
    g.is_dtlb = (in.dtlb_miss != 0);

    uint32_t va        = g.is_dtlb ? in.dtlb_va : in.itlb_va;
    uint32_t vpn       = (va >> 12) & 0xFFFFFU;
    uint16_t asid      = static_cast<uint16_t>((in.satp >> 22) & 0x1FFU);
    uint32_t root_ppn  = in.satp & 0xFFFFFU;
    uint8_t  satp_hi   = static_cast<uint8_t>((in.satp >> 20) & 0x3U);

    g.refill_vpn  = vpn;
    g.refill_asid = asid;
    g.exp_l1_addr = l1_pte_addr(root_ppn, va);

    bool walk_aborted = in.saw_sfence_abort || (!g.is_dtlb && in.saw_itlb_abort);

    // Immediate Access Fault on satp[21:20] != 0 (0 AXI fetches)
    if (satp_hi != 0) {
        g.expected_axi_n = 0;
        g.resp           = walk_aborted ? RespKind::ABORTED : RespKind::ACCESS_FAULT;
        return g;
    }

    // Must have at least L1 AXI fetch
    g.expected_axi_n = 1;
    if (in.axi_beats.empty() || !in.axi_beats[0].r_done) {
        g.resp = walk_aborted ? RespKind::ABORTED : RespKind::NONE;
        return g;
    }

    // If aborted before/during L1 check, no L2 fetch and no response pulse
    if (walk_aborted && in.axi_beats.size() == 1) {
        g.resp = RespKind::ABORTED;
        return g;
    }

    uint32_t pte1  = in.axi_beats[0].rdata;
    uint8_t  resp1 = in.axi_beats[0].rresp;

    // L1 Check
    if (resp1 != AXI_OKAY) {
        g.resp = walk_aborted ? RespKind::ABORTED : RespKind::ACCESS_FAULT;
        return g;
    }
    bool v1 = (pte1 & PTE_V) != 0;
    bool r1 = (pte1 & PTE_R) != 0;
    bool w1 = (pte1 & PTE_W) != 0;
    bool x1 = (pte1 & PTE_X) != 0;
    bool u1 = (pte1 & PTE_U) != 0;
    bool a1 = (pte1 & PTE_A) != 0;
    bool d1 = (pte1 & PTE_D) != 0;

    if (!v1 || (w1 && !r1)) {
        g.resp = walk_aborted ? RespKind::ABORTED : RespKind::PAGE_FAULT;
        return g;
    }

    if (r1 || x1) {
        // 4 MB Superpage Leaf
        if (((pte1 >> 10) & 0x3FFU) != 0) {
            g.resp = walk_aborted ? RespKind::ABORTED : RespKind::PAGE_FAULT;
            return g;
        }
        if (((pte1 >> 30) & 0x3U) != 0) {
            g.resp = walk_aborted ? RespKind::ABORTED : RespKind::ACCESS_FAULT;
            return g;
        }
        if (!check_svade_permissions(g.is_dtlb, in.dtlb_is_store != 0, in.priv_mode,
                                     in.mstatus_sum, in.mstatus_mxr, in.mstatus_mprv, in.mstatus_mpp, pte1)) {
            g.resp = walk_aborted ? RespKind::ABORTED : RespKind::PAGE_FAULT;
            return g;
        }
        g.resp         = walk_aborted ? RespKind::ABORTED : RespKind::REFILL;
        g.refill_ppn   = (pte1 >> 10) & 0xFFFFFU;
        g.refill_super = 1;
        g.refill_g     = (pte1 & PTE_G) ? 1 : 0;
        g.refill_r     = r1 ? 1 : 0;
        g.refill_w     = w1 ? 1 : 0;
        g.refill_x     = x1 ? 1 : 0;
        g.refill_u     = u1 ? 1 : 0;
        g.refill_a     = a1 ? 1 : 0;
        g.refill_d     = d1 ? 1 : 0;
        return g;
    }

    // L1 Non-leaf pointer
    if (d1 || a1 || u1) {
        g.resp = walk_aborted ? RespKind::ABORTED : RespKind::PAGE_FAULT;
        return g;
    }
    if (((pte1 >> 30) & 0x3U) != 0) {
        g.resp = walk_aborted ? RespKind::ABORTED : RespKind::ACCESS_FAULT;
        return g;
    }

    // Valid L1 pointer -> L2 fetch
    uint32_t l2_base_ppn = (pte1 >> 10) & 0xFFFFFU;
    g.exp_l2_addr        = l2_pte_addr(l2_base_ppn, va);
    g.expected_axi_n     = 2;

    if (in.axi_beats.size() < 2 || !in.axi_beats[1].r_done) {
        g.resp = walk_aborted ? RespKind::ABORTED : RespKind::NONE;
        return g;
    }
    if (walk_aborted) {
        g.resp = RespKind::ABORTED;
        return g;
    }

    uint32_t pte2  = in.axi_beats[1].rdata;
    uint8_t  resp2 = in.axi_beats[1].rresp;

    if (resp2 != AXI_OKAY) {
        g.resp = RespKind::ACCESS_FAULT;
        return g;
    }
    bool v2 = (pte2 & PTE_V) != 0;
    bool r2 = (pte2 & PTE_R) != 0;
    bool w2 = (pte2 & PTE_W) != 0;
    bool x2 = (pte2 & PTE_X) != 0;
    bool u2 = (pte2 & PTE_U) != 0;
    bool a2 = (pte2 & PTE_A) != 0;
    bool d2 = (pte2 & PTE_D) != 0;

    // L2 must be a valid leaf
    if (!v2 || !(r2 || x2) || (w2 && !r2)) {
        g.resp = RespKind::PAGE_FAULT;
        return g;
    }
    if (((pte2 >> 30) & 0x3U) != 0) {
        g.resp = RespKind::ACCESS_FAULT;
        return g;
    }
    if (!check_svade_permissions(g.is_dtlb, in.dtlb_is_store != 0, in.priv_mode,
                                 in.mstatus_sum, in.mstatus_mxr, in.mstatus_mprv, in.mstatus_mpp, pte2)) {
        g.resp = RespKind::PAGE_FAULT;
        return g;
    }

    g.resp         = RespKind::REFILL;
    g.refill_ppn   = (pte2 >> 10) & 0xFFFFFU;
    g.refill_super = 0;
    g.refill_g     = (pte2 & PTE_G) ? 1 : 0;
    g.refill_r     = r2 ? 1 : 0;
    g.refill_w     = w2 ? 1 : 0;
    g.refill_x     = x2 ? 1 : 0;
    g.refill_u     = u2 ? 1 : 0;
    g.refill_a     = a2 ? 1 : 0;
    g.refill_d     = d2 ? 1 : 0;
    return g;
}

class Sv32_PTW_Checker {
public:
    std::map<uint64_t, Sv32_PTW_InTx> pending_in;
    dv::CoverageCollector             cov;
    int total_checked  = 0;
    int pass_count     = 0;
    int fail_count     = 0;
    int protocol_fails = 0;

    Sv32_PTW_Checker() {
        cov.define("walk/itlb_4kb_refill", 5);
        cov.define("walk/dtlb_ld_4kb_refill", 5);
        cov.define("walk/dtlb_st_4kb_refill", 5);
        cov.define("walk/superpage_4mb_refill", 5);
        cov.define("fault/itlb_page_fault", 5);
        cov.define("fault/dtlb_page_fault", 5);
        cov.define("fault/itlb_access_fault", 3);
        cov.define("fault/dtlb_access_fault", 3);
        cov.define("fault/satp_hi_immediate_af", 2);
        cov.define("priv/mode_s", 10);
        cov.define("priv/mode_u", 10);
        cov.define("priv/mprv_active", 4);
        cov.define("priv/sum_enabled", 4);
        cov.define("priv/mxr_enabled", 4);
        cov.define("arb/dtlb_over_itlb", 3);
        cov.define("abort/itlb_aborted", 5);
        cov.define("abort/sfence_aborted", 5);
        cov.define("abort/idle_ignored", 2);
        cov.define("reset/mid_flight_reset", 1);
    }

    void write_input(const Sv32_PTW_InTx& in_tx) { pending_in[in_tx.seq_id] = in_tx; }

    void observe_axi_ar(uint64_t seq_id, uint32_t araddr, uint8_t arlen, uint8_t arsize, uint8_t arburst) {
        auto it = pending_in.find(seq_id);
        if (it == pending_in.end()) return;
        Sv32_PTW_InTx::AxiBeat b;
        b.araddr  = araddr;
        b.arlen   = arlen;
        b.arsize  = arsize;
        b.arburst = arburst;
        it->second.axi_beats.push_back(b);
    }

    void observe_axi_r(uint64_t seq_id, uint32_t rdata, uint8_t rresp, uint8_t rlast) {
        auto it = pending_in.find(seq_id);
        if (it == pending_in.end() || it->second.axi_beats.empty()) return;
        auto& b = it->second.axi_beats.back();
        b.rdata  = rdata;
        b.rresp  = rresp;
        b.rlast  = rlast;
        b.r_done = true;
    }

    void observe_abort(uint64_t seq_id, bool sfence, bool itlb_ab) {
        auto it = pending_in.find(seq_id);
        if (it == pending_in.end()) return;
        if (sfence)  it->second.saw_sfence_abort = true;
        if (itlb_ab) it->second.saw_itlb_abort   = true;
    }

    void on_reset() {
        if (!pending_in.empty()) cov.hit("reset/mid_flight_reset");
        pending_in.clear();
    }

    void record_protocol_error(uint64_t cycle, const std::string& msg) {
        protocol_fails++;
        fail_count++;
        std::cerr << "[PROTOCOL-FAIL] cyc=" << cycle << " : " << msg << "\n";
    }

    std::string write_output(const Sv32_PTW_OutTx& out_tx) {
        using namespace sv32;
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id=" << out_tx.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const Sv32_PTW_InTx in = it->second;
        pending_in.erase(it);
        total_checked++;

        GoldenExpect exp = compute_golden(in);

        // Determine actual response kind & target TLB
        RespKind act_resp    = RespKind::NONE;
        bool     act_is_dtlb = false;
        int      pulse_cnt   = (out_tx.itlb_refill_valid ? 1 : 0) + (out_tx.itlb_page_fault ? 1 : 0) +
                               (out_tx.itlb_access_fault ? 1 : 0) + (out_tx.dtlb_refill_valid ? 1 : 0) +
                               (out_tx.dtlb_page_fault ? 1 : 0) + (out_tx.dtlb_access_fault ? 1 : 0);

        if (out_tx.aborted_return && pulse_cnt == 0) {
            act_resp    = RespKind::ABORTED;
            act_is_dtlb = exp.is_dtlb;
        } else if (out_tx.itlb_refill_valid) {
            act_resp = RespKind::REFILL;       act_is_dtlb = false;
        } else if (out_tx.itlb_page_fault) {
            act_resp = RespKind::PAGE_FAULT;   act_is_dtlb = false;
        } else if (out_tx.itlb_access_fault) {
            act_resp = RespKind::ACCESS_FAULT; act_is_dtlb = false;
        } else if (out_tx.dtlb_refill_valid) {
            act_resp = RespKind::REFILL;       act_is_dtlb = true;
        } else if (out_tx.dtlb_page_fault) {
            act_resp = RespKind::PAGE_FAULT;   act_is_dtlb = true;
        } else if (out_tx.dtlb_access_fault) {
            act_resp = RespKind::ACCESS_FAULT; act_is_dtlb = true;
        }

        std::ostringstream errs;
        if (pulse_cnt > 1) {
            errs << "multi-pulse(" << pulse_cnt << ") ";
        }
        if (act_resp != exp.resp) {
            errs << "resp[exp=" << resp_name(exp.resp) << " got=" << resp_name(act_resp) << "] ";
        }
        if (act_resp != RespKind::ABORTED && act_is_dtlb != exp.is_dtlb) {
            errs << "tlb[exp=" << (exp.is_dtlb ? "D" : "I") << " got=" << (act_is_dtlb ? "D" : "I") << "] ";
        }

        // Verify AXI fetch count and exact physical PTE addresses
        if (static_cast<int>(in.axi_beats.size()) != exp.expected_axi_n) {
            errs << "axi_n[exp=" << exp.expected_axi_n << " got=" << in.axi_beats.size() << "] ";
        }
        if (!in.axi_beats.empty()) {
            const auto& b0 = in.axi_beats[0];
            if (b0.araddr != exp.exp_l1_addr) {
                errs << "L1_addr[exp=" << dv::fmt_hex32(exp.exp_l1_addr)
                     << " got=" << dv::fmt_hex32(b0.araddr) << "] ";
            }
            if (b0.arlen != 0 || b0.arsize != 2 || b0.arburst != 1) {
                errs << "L1_axi_attr[len=" << int(b0.arlen) << " sz=" << int(b0.arsize)
                     << " brst=" << int(b0.arburst) << "] ";
            }
        }
        if (in.axi_beats.size() >= 2) {
            const auto& b1 = in.axi_beats[1];
            if (b1.araddr != exp.exp_l2_addr) {
                errs << "L2_addr[exp=" << dv::fmt_hex32(exp.exp_l2_addr)
                     << " got=" << dv::fmt_hex32(b1.araddr) << "] ";
            }
            if (b1.arlen != 0 || b1.arsize != 2 || b1.arburst != 1) {
                errs << "L2_axi_attr[len=" << int(b1.arlen) << " sz=" << int(b1.arsize)
                     << " brst=" << int(b1.arburst) << "] ";
            }
        }

        // Verify refill payload fields on REFILL
        if (exp.resp == RespKind::REFILL && act_resp == RespKind::REFILL) {
            if ((out_tx.refill_vpn & 0xFFFFFU) != exp.refill_vpn)
                errs << "vpn[exp=" << dv::fmt_hex(exp.refill_vpn, 5) << " got=" << dv::fmt_hex(out_tx.refill_vpn, 5) << "] ";
            if ((out_tx.refill_asid & 0x1FFU) != exp.refill_asid)
                errs << "asid[exp=" << dv::fmt_hex(exp.refill_asid, 3) << " got=" << dv::fmt_hex(out_tx.refill_asid, 3) << "] ";
            if ((out_tx.refill_ppn & 0xFFFFFU) != exp.refill_ppn)
                errs << "ppn[exp=" << dv::fmt_hex(exp.refill_ppn, 5) << " got=" << dv::fmt_hex(out_tx.refill_ppn, 5) << "] ";
            if (out_tx.refill_superpage != exp.refill_super)
                errs << "super[exp=" << int(exp.refill_super) << " got=" << int(out_tx.refill_superpage) << "] ";
            if (out_tx.refill_global != exp.refill_g)
                errs << "G[exp=" << int(exp.refill_g) << " got=" << int(out_tx.refill_global) << "] ";
            if (out_tx.refill_r != exp.refill_r || out_tx.refill_w != exp.refill_w ||
                out_tx.refill_x != exp.refill_x || out_tx.refill_u != exp.refill_u ||
                out_tx.refill_a != exp.refill_a || out_tx.refill_d != exp.refill_d) {
                errs << "flags[exp=" << int(exp.refill_d) << int(exp.refill_a) << int(exp.refill_u)
                     << int(exp.refill_x) << int(exp.refill_w) << int(exp.refill_r)
                     << " got=" << int(out_tx.refill_d) << int(out_tx.refill_a) << int(out_tx.refill_u)
                     << int(out_tx.refill_x) << int(out_tx.refill_w) << int(out_tx.refill_r) << "] ";
            }
        }

        // Functional coverage hits
        if (in.dtlb_miss && in.itlb_miss) cov.hit("arb/dtlb_over_itlb");
        if (in.priv_mode == PRIV_S)       cov.hit("priv/mode_s");
        if (in.priv_mode == PRIV_U)       cov.hit("priv/mode_u");
        if (in.priv_mode == PRIV_M && in.mstatus_mprv && exp.is_dtlb) cov.hit("priv/mprv_active");
        if (in.mstatus_sum) cov.hit("priv/sum_enabled");
        if (in.mstatus_mxr) cov.hit("priv/mxr_enabled");

        if (exp.resp == RespKind::REFILL) {
            if (exp.refill_super) cov.hit("walk/superpage_4mb_refill");
            else if (!exp.is_dtlb) cov.hit("walk/itlb_4kb_refill");
            else if (in.dtlb_is_store) cov.hit("walk/dtlb_st_4kb_refill");
            else cov.hit("walk/dtlb_ld_4kb_refill");
        } else if (exp.resp == RespKind::PAGE_FAULT) {
            cov.hit(exp.is_dtlb ? "fault/dtlb_page_fault" : "fault/itlb_page_fault");
        } else if (exp.resp == RespKind::ACCESS_FAULT) {
            cov.hit(exp.is_dtlb ? "fault/dtlb_access_fault" : "fault/itlb_access_fault");
            if (exp.expected_axi_n == 0) cov.hit("fault/satp_hi_immediate_af");
        } else if (exp.resp == RespKind::ABORTED) {
            if (in.saw_sfence_abort) cov.hit("abort/sfence_aborted");
            else                     cov.hit("abort/itlb_aborted");
        }

        std::string err_s = errs.str();
        if (err_s.empty()) {
            pass_count++;
            std::ostringstream ok;
            ok << resp_name(act_resp) << " (" << out_tx.latency_cycles << "c) -> PASS";
            return ok.str();
        }

        fail_count++;
        std::cerr << "[DV-FAIL] SEQ#" << out_tx.seq_id << " cyc=" << out_tx.complete_cycle
                  << " tlb=" << (exp.is_dtlb ? "D" : "I")
                  << " va=" << dv::fmt_hex32(exp.is_dtlb ? in.dtlb_va : in.itlb_va)
                  << " satp=" << dv::fmt_hex32(in.satp)
                  << " priv=" << int(in.priv_mode)
                  << " sum=" << int(in.mstatus_sum) << " mxr=" << int(in.mstatus_mxr)
                  << " mprv=" << int(in.mstatus_mprv) << " mpp=" << int(in.mstatus_mpp)
                  << " st=" << int(in.dtlb_is_store)
                  << " : " << err_s << "\n";
        return "FAIL [" + err_s + "]";
    }
};

// ============================================================================
// 4. PASSIVE INPUT & OUTPUT MONITORS (Strictly const VSv32_PTW_dv* ONLY)
// ============================================================================
class Sv32_PTW_InMonitor {
public:
    const VSv32_PTW_dv* dut;
    uint64_t            next_seq_id  = 1;
    bool                in_flight    = false;
    uint64_t            cur_seq_id   = 0;
    uint64_t            launch_cycle = 0;

    explicit Sv32_PTW_InMonitor(const VSv32_PTW_dv* d) : dut(d) {}

    void on_reset() {
        in_flight    = false;
        cur_seq_id   = 0;
        launch_cycle = 0;
    }

    // Returns true if a new walk launched on this cycle
    bool sample(uint64_t cycle, Sv32_PTW_Checker& chk, std::string& event_out) {
        if (dut->reset) {
            on_reset();
            return false;
        }
        bool launched = false;
        if (!in_flight && !dut->ptw_busy) {
            bool valid_d = (dut->dtlb_miss != 0) && (dut->sfence_abort == 0);
            bool valid_i = (dut->itlb_miss != 0) && (dut->itlb_abort == 0) && (dut->sfence_abort == 0);
            if (valid_d || valid_i) {
                Sv32_PTW_InTx tx;
                tx.seq_id        = next_seq_id++;
                tx.start_cycle   = cycle;
                tx.itlb_miss     = dut->itlb_miss;
                tx.itlb_va       = dut->itlb_va;
                tx.itlb_abort    = dut->itlb_abort;
                tx.dtlb_miss     = dut->dtlb_miss;
                tx.dtlb_va       = dut->dtlb_va;
                tx.dtlb_is_store = dut->dtlb_is_store;
                tx.sfence_abort  = dut->sfence_abort;
                tx.satp          = dut->satp;
                tx.priv_mode     = dut->priv_mode;
                tx.mstatus_sum   = dut->mstatus_sum;
                tx.mstatus_mxr   = dut->mstatus_mxr;
                tx.mstatus_mprv  = dut->mstatus_mprv;
                tx.mstatus_mpp   = dut->mstatus_mpp;

                in_flight    = true;
                cur_seq_id   = tx.seq_id;
                launch_cycle = cycle;
                chk.write_input(tx);
                launched = true;

                std::ostringstream oss;
                oss << "LAUNCH " << (valid_d ? (tx.dtlb_is_store ? "D-ST" : "D-LD") : "I-IF")
                    << " VA=" << dv::fmt_hex32(valid_d ? tx.dtlb_va : tx.itlb_va)
                    << " satp=" << dv::fmt_hex32(tx.satp);
                event_out = oss.str();
            }
        } else if (in_flight) {
            // Observe AXI AR handshake
            if (dut->m_axi_arvalid && dut->m_axi_arready) {
                chk.observe_axi_ar(cur_seq_id, dut->m_axi_araddr, dut->m_axi_arlen,
                                   dut->m_axi_arsize, dut->m_axi_arburst);
                event_out = "AXI_AR " + dv::fmt_hex32(dut->m_axi_araddr);
            }
            // Observe AXI R handshake
            if (dut->m_axi_rvalid && dut->m_axi_rready) {
                chk.observe_axi_r(cur_seq_id, dut->m_axi_rdata, dut->m_axi_rresp, dut->m_axi_rlast);
                std::ostringstream oss;
                oss << "AXI_R pte=" << dv::fmt_hex32(dut->m_axi_rdata)
                    << " rresp=" << int(dut->m_axi_rresp);
                event_out = oss.str();
            }
            // Observe aborts while in flight (prior to PTW_RESP pulse)
            bool any_resp = dut->itlb_refill_valid || dut->itlb_page_fault || dut->itlb_access_fault ||
                            dut->dtlb_refill_valid || dut->dtlb_page_fault || dut->dtlb_access_fault;
            if (!any_resp && (dut->sfence_abort || dut->itlb_abort)) {
                chk.observe_abort(cur_seq_id, dut->sfence_abort != 0, dut->itlb_abort != 0);
                if (!event_out.empty()) event_out += " + ";
                event_out += (dut->sfence_abort ? "SFENCE_ABORT" : "ITLB_ABORT");
            }
        }
        return launched;
    }
};

class Sv32_PTW_OutMonitor {
public:
    const VSv32_PTW_dv*          dut;
    dv::axi4::Axi4StabilityMonitor axi_stab;
    bool                         prev_busy = false;

    explicit Sv32_PTW_OutMonitor(const VSv32_PTW_dv* d) : dut(d) {}

    void on_reset() {
        axi_stab.reset();
        prev_busy = false;
    }

    // Called at start of cycle (before new Driver inputs) to detect abort-return to PTW_IDLE
    // or unexpected busy assertion when idle
    bool check_state_transition(uint64_t cycle, Sv32_PTW_InMonitor& in_mon,
                                Sv32_PTW_Checker& chk, std::string& event_out) {
        if (dut->reset) return false;
        if (in_mon.in_flight && !dut->ptw_busy) {
            // Walk returned to PTW_IDLE without emitting a response pulse (aborted)
            Sv32_PTW_OutTx out;
            out.seq_id         = in_mon.cur_seq_id;
            out.complete_cycle = cycle;
            out.latency_cycles = cycle - in_mon.launch_cycle;
            out.aborted_return = true;
            in_mon.in_flight   = false;
            event_out          = chk.write_output(out);
            return true;
        }
        if (!in_mon.in_flight && dut->ptw_busy) {
            chk.record_protocol_error(cycle, "ptw_busy asserted when no valid walk was launched");
            event_out = "FAIL [Spurious ptw_busy]";
            return true;
        }
        return false;
    }

    // Called after sim.eval() to check protocol invariants & response pulses
    bool sample(uint64_t cycle, Sv32_PTW_InMonitor& in_mon,
                Sv32_PTW_Checker& chk, std::string& event_out) {
        if (dut->reset) {
            on_reset();
            return false;
        }

        // 1. AXI4 AR channel stability & fixed attributes
        std::string ar_err = axi_stab.check_ar(
            dut->m_axi_arvalid != 0, dut->m_axi_arready != 0,
            dut->m_axi_araddr, dut->m_axi_arlen, dut->m_axi_arsize, dut->m_axi_arburst);
        if (!ar_err.empty()) {
            chk.record_protocol_error(cycle, ar_err);
            event_out = "FAIL [" + ar_err + "]";
        }
        if (dut->m_axi_arvalid) {
            if (dut->m_axi_arlen != 0 || dut->m_axi_arsize != 2 || dut->m_axi_arburst != 1) {
                chk.record_protocol_error(cycle, "Invalid AXI ARlen/ARsize/ARburst");
            }
            if (!dut->ptw_busy) {
                chk.record_protocol_error(cycle, "m_axi_arvalid asserted while ptw_busy==0");
            }
        }
        if (dut->m_axi_rready && !dut->ptw_busy) {
            chk.record_protocol_error(cycle, "m_axi_rready asserted while ptw_busy==0");
        }

        // 2. Response pulses (PTW_RESP)
        int pulse_cnt = (dut->itlb_refill_valid ? 1 : 0) + (dut->itlb_page_fault ? 1 : 0) +
                        (dut->itlb_access_fault ? 1 : 0) + (dut->dtlb_refill_valid ? 1 : 0) +
                        (dut->dtlb_page_fault ? 1 : 0) + (dut->dtlb_access_fault ? 1 : 0);

        if (pulse_cnt > 0) {
            if (!dut->ptw_busy) {
                chk.record_protocol_error(cycle, "Response pulse asserted while ptw_busy==0");
            }
            Sv32_PTW_OutTx out;
            out.seq_id            = in_mon.in_flight ? in_mon.cur_seq_id : 0;
            out.complete_cycle    = cycle;
            out.latency_cycles    = in_mon.in_flight ? (cycle - in_mon.launch_cycle) : 0;
            out.itlb_refill_valid = dut->itlb_refill_valid;
            out.itlb_page_fault   = dut->itlb_page_fault;
            out.itlb_access_fault = dut->itlb_access_fault;
            out.dtlb_refill_valid = dut->dtlb_refill_valid;
            out.dtlb_page_fault   = dut->dtlb_page_fault;
            out.dtlb_access_fault = dut->dtlb_access_fault;
            out.refill_vpn        = dut->refill_vpn;
            out.refill_asid       = dut->refill_asid;
            out.refill_ppn        = dut->refill_ppn;
            out.refill_superpage  = dut->refill_superpage;
            out.refill_global     = dut->refill_global;
            out.refill_r          = dut->refill_r;
            out.refill_w          = dut->refill_w;
            out.refill_x          = dut->refill_x;
            out.refill_u          = dut->refill_u;
            out.refill_a          = dut->refill_a;
            out.refill_d          = dut->refill_d;

            in_mon.in_flight = false;
            event_out        = chk.write_output(out);
            prev_busy        = (dut->ptw_busy != 0);
            return true;
        }

        prev_busy = (dut->ptw_busy != 0);
        return false;
    }
};

// ============================================================================
// 5. DRIVER (Drives DUT Input Pins per Scenario & Protocol)
// ============================================================================
class Sv32_PTW_Driver {
public:
    bool        active            = false;
    bool        launched          = false;
    PtwScenario cur;
    int         idle_wait         = 0;
    int         axi_ar_seen       = 0;
    int         axi_r_seen        = 0;
    int         cycles_since_r    = 0;
    int         busy_cycles       = 0;
    int         reset_cycles_left = 0;

    static void drive_idle(VSv32_PTW_dv* dut) {
        dut->reset         = 0;
        dut->itlb_miss     = 0;
        dut->itlb_va       = 0;
        dut->itlb_abort    = 0;
        dut->dtlb_miss     = 0;
        dut->dtlb_va       = 0;
        dut->dtlb_is_store = 0;
        dut->sfence_abort  = 0;
        dut->satp          = 0;
        dut->priv_mode     = sv32::PRIV_S;
        dut->mstatus_sum   = 0;
        dut->mstatus_mxr   = 0;
        dut->mstatus_mprv  = 0;
        dut->mstatus_mpp   = 0;
    }

    void drive_cycle(VSv32_PTW_dv* dut, Sv32_PTW_Generator& gen, PtwAxiResponder& axi,
                     Sv32_PTW_Checker& chk, dv::DvRng& mut_rng) {
        // Handle mid-flight synchronous reset sequence
        if (reset_cycles_left > 0) {
            drive_idle(dut);
            dut->reset = 1;
            reset_cycles_left--;
            if (reset_cycles_left == 0) {
                active   = false;
                launched = false;
            }
            return;
        }

        // Wait out post-scenario idle bubbles
        if (!active && idle_wait > 0) {
            drive_idle(dut);
            idle_wait--;
            return;
        }

        // Pop next scenario when PTW is idle
        if (!active && !dut->ptw_busy && gen.has_next()) {
            cur            = gen.next();
            active         = true;
            launched       = false;
            axi_ar_seen    = 0;
            axi_r_seen     = 0;
            cycles_since_r = 0;
            busy_cycles    = 0;
            axi.configure_walk(cur);
        }

        if (!active) {
            drive_idle(dut);
            return;
        }

        // Launch cycle (PTW is in PTW_IDLE)
        if (!launched) {
            drive_idle(dut);
            dut->itlb_miss     = cur.itlb_miss;
            dut->itlb_va       = cur.itlb_va;
            dut->dtlb_miss     = cur.dtlb_miss;
            dut->dtlb_va       = cur.dtlb_va;
            dut->dtlb_is_store = cur.dtlb_is_store;
            dut->satp          = cur.satp;
            dut->priv_mode     = cur.priv_mode;
            dut->mstatus_sum   = cur.mstatus_sum;
            dut->mstatus_mxr   = cur.mstatus_mxr;
            dut->mstatus_mprv  = cur.mstatus_mprv;
            dut->mstatus_mpp   = cur.mstatus_mpp;

            if (cur.abort_phase == AbortPhase::IDLE_IGNORE) {
                dut->sfence_abort = cur.use_sfence ? 1 : 0;
                dut->itlb_abort   = cur.use_sfence ? 0 : 1;
                chk.cov.hit("abort/idle_ignored");
                // This scenario finishes after 1 cycle (PTW must ignore it and stay idle)
                active    = false;
                idle_wait = cur.post_idle_cycles;
            } else {
                launched = true;
            }
            return;
        }

        // In-flight cycles: check if walk finished (ptw_busy returned to 0)
        if (!dut->ptw_busy) {
            active    = false;
            launched  = false;
            idle_wait = cur.post_idle_cycles;
            drive_idle(dut);
            return;
        }

        busy_cycles++;

        // Mid-flight synchronous reset test
        if (cur.inject_reset_mid && busy_cycles == 2) {
            drive_idle(dut);
            dut->reset        = 1;
            reset_cycles_left = 2;
            return;
        }

        // Clear miss requests while in-flight; optionally mutate context pins
        dut->reset        = 0;
        dut->itlb_miss    = 0;
        dut->dtlb_miss    = 0;
        dut->sfence_abort = 0;
        dut->itlb_abort   = 0;

        if (cur.mutate_mid_flight) {
            dut->itlb_va       = mut_rng.u32();
            dut->dtlb_va       = mut_rng.u32();
            dut->dtlb_is_store = static_cast<uint8_t>(mut_rng.range_u32(0, 1));
            dut->satp          = mut_rng.u32();
            dut->priv_mode     = static_cast<uint8_t>(mut_rng.range_u32(0, 3));
            dut->mstatus_sum   = static_cast<uint8_t>(mut_rng.range_u32(0, 1));
            dut->mstatus_mxr   = static_cast<uint8_t>(mut_rng.range_u32(0, 1));
            dut->mstatus_mprv  = static_cast<uint8_t>(mut_rng.range_u32(0, 1));
            dut->mstatus_mpp   = static_cast<uint8_t>(mut_rng.range_u32(0, 3));
        }

        // Inject phase-targeted abort
        bool fire_abort = false;
        switch (cur.abort_phase) {
            case AbortPhase::L1_AR:
                fire_abort = (axi_ar_seen == 0 && dut->m_axi_arvalid);
                break;
            case AbortPhase::L1_R:
                fire_abort = (axi_ar_seen == 1 && axi_r_seen == 0 && dut->m_axi_rready);
                break;
            case AbortPhase::L1_CHECK:
                fire_abort = (axi_r_seen == 1 && cycles_since_r == 1);
                break;
            case AbortPhase::L2_AR:
                fire_abort = (axi_ar_seen == 1 && axi_r_seen == 1 && dut->m_axi_arvalid);
                break;
            case AbortPhase::L2_R:
                fire_abort = (axi_ar_seen == 2 && axi_r_seen == 1 && dut->m_axi_rready);
                break;
            case AbortPhase::L2_CHECK:
                fire_abort = (axi_r_seen == 2 && cycles_since_r == 1);
                break;
            default:
                break;
        }
        if (fire_abort) {
            if (cur.use_sfence) dut->sfence_abort = 1;
            else                dut->itlb_abort   = 1;
        }
    }

    void observe_post_eval(const VSv32_PTW_dv* dut) {
        if (dut->reset || !launched) return;
        if (dut->m_axi_arvalid && dut->m_axi_arready) {
            axi_ar_seen++;
        }
        if (dut->m_axi_rvalid && dut->m_axi_rready) {
            axi_r_seen++;
            cycles_since_r = 0;
        } else if (axi_r_seen > 0) {
            cycles_since_r++;
        }
    }
};

// ============================================================================
// MAIN SIMULATION LOOP
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../Sv32_PTW.trace");
    dv::SimContext<VSv32_PTW_dv> sim(opt.vcd_trace, "Sv32_PTW_waveform.vcd");

    Sv32_PTW_Generator   gen;
    gen.generate(opt.seed, opt.len);
    Sv32_PTW_Driver      drv;
    PtwAxiResponder      axi;
    Sv32_PTW_InMonitor   in_mon(sim.dut.get());
    Sv32_PTW_OutMonitor  out_mon(sim.dut.get());
    Sv32_PTW_Checker     chk;
    dv::DvRng            mut_rng(opt.seed ^ 0x9E3779B9U);
    dv::CycleTraceLogger log;

    // Strictly aligned column headers
    // Cycle(10+2=12) | SeqID(10) | Busy(6) | AR/R(13) | Resp(12) | Event & Verdict
    const std::string hdr = "   Cycle    |  SeqID   | Busy |  AXI AR/R   |    Resp    | Event & Verdict";
    const std::string sep = "------------+----------+------+-------------+------------+----------------------------------";
    if (!log.open(opt.trace_file_path, "Sv32_PTW", opt.seed, hdr, sep, 96, 10)) return 1;

    auto fmt_cols = [&](uint64_t seq_id, bool is_rst) -> std::string {
        const auto* d = sim.dut.get();
        std::ostringstream oss;
        oss << dv::fmt_seq_id(seq_id, is_rst) << "|  " << int(d->ptw_busy) << "   | ";
        if (d->m_axi_arvalid && d->m_axi_arready)      oss << "AR " << dv::fmt_hex(d->m_axi_araddr >> 12, 5) << " ";
        else if (d->m_axi_arvalid)                     oss << "AR_WAIT    ";
        else if (d->m_axi_rvalid && d->m_axi_rready)   oss << "R_BEAT     ";
        else if (d->m_axi_rready)                      oss << "R_WAIT     ";
        else                                           oss << "     -     ";
        oss << " | ";
        if (d->itlb_refill_valid)      oss << "I-REFILL  ";
        else if (d->itlb_page_fault)   oss << "I-PGFAULT ";
        else if (d->itlb_access_fault) oss << "I-ACFAULT ";
        else if (d->dtlb_refill_valid) oss << "D-REFILL  ";
        else if (d->dtlb_page_fault)   oss << "D-PGFAULT ";
        else if (d->dtlb_access_fault) oss << "D-ACFAULT ";
        else                           oss << "    -     ";
        oss << " |";
        return oss.str();
    };

    // 1. Synchronous Reset (3 cycles)
    Sv32_PTW_Driver::drive_idle(sim.dut.get());
    sim.dut->reset = 1;
    for (int r = 0; r < 3; ++r) {
        axi.drive_outputs(sim.dut.get(), true);
        sim.eval();
        log.log_row(sim.cycle, true, "RESET", fmt_cols(0, true), "RESET asserted");
        axi.step_before_posedge(sim.dut.get(), true);
        sim.tick();
    }
    sim.dut->reset = 0;
    sim.eval();

    // Verify clean reset state
    if (sim.dut->ptw_busy || sim.dut->m_axi_arvalid || sim.dut->m_axi_rready ||
        sim.dut->itlb_refill_valid || sim.dut->itlb_page_fault || sim.dut->itlb_access_fault ||
        sim.dut->dtlb_refill_valid || sim.dut->dtlb_page_fault || sim.dut->dtlb_access_fault) {
        chk.record_protocol_error(sim.cycle, "Non-zero outputs immediately after reset");
    }

    // 2. Main Simulation Loop
    const uint64_t MAX_CYCLES = 200000;
    uint64_t       hang_watch = 0;

    while ((gen.has_next() || drv.active || in_mon.in_flight || drv.reset_cycles_left > 0) &&
           sim.cycle < MAX_CYCLES) {
        // Step A: Detect abort return to PTW_IDLE (or spurious busy) from previous posedge
        std::string trans_ev;
        bool had_trans = out_mon.check_state_transition(sim.cycle, in_mon, chk, trans_ev);
        if (had_trans) {
            log.log_row(sim.cycle, false, "", fmt_cols(in_mon.cur_seq_id, false), trans_ev);
        }

        // Step B: Drive DUT inputs and AXI slave responder
        drv.drive_cycle(sim.dut.get(), gen, axi, chk, mut_rng);
        bool in_rst = (sim.dut->reset != 0);
        axi.drive_outputs(sim.dut.get(), in_rst);
        sim.eval();

        if (in_rst) {
            in_mon.on_reset();
            out_mon.on_reset();
            chk.on_reset();
            log.log_row(sim.cycle, true, "RESET", fmt_cols(0, true), "MID-FLIGHT RESET");
            axi.step_before_posedge(sim.dut.get(), true);
            sim.tick();
            hang_watch = 0;
            continue;
        }

        // Step C: Passive Input & Output Monitors sample DUT pins
        std::string in_ev, out_ev;
        bool launched  = in_mon.sample(sim.cycle, chk, in_ev);
        bool completed = out_mon.sample(sim.cycle, in_mon, chk, out_ev);
        drv.observe_post_eval(sim.dut.get());

        // Step D: Cycle-collapsed trace logging
        uint64_t disp_seq = in_mon.in_flight ? in_mon.cur_seq_id : (completed ? in_mon.cur_seq_id : 0);
        if (launched || completed || !in_ev.empty() || !out_ev.empty()) {
            std::string ev = in_ev;
            if (!out_ev.empty()) {
                if (!ev.empty()) ev += " | ";
                ev += out_ev;
            }
            log.log_row(sim.cycle, false, "", fmt_cols(disp_seq, false), ev);
            hang_watch = 0;
        } else {
            bool busy = (sim.dut->ptw_busy != 0);
            std::string key = busy ? ("WAIT_" + std::to_string(disp_seq)) : "IDLE";
            log.log_row(sim.cycle, true, key, fmt_cols(disp_seq, false), busy ? "IN-FLIGHT WAIT" : "IDLE");
            if (busy && ++hang_watch > 100) {
                chk.record_protocol_error(sim.cycle, "FSM deadlock/hang detected (>100 cycles without progress)");
                break;
            }
        }

        // Step E: Advance AXI responder and DUT clock
        axi.step_before_posedge(sim.dut.get(), false);
        sim.tick();
    }

    // Drain any final abort-return transition
    if (in_mon.in_flight && !sim.dut->ptw_busy) {
        std::string trans_ev;
        out_mon.check_state_transition(sim.cycle, in_mon, chk, trans_ev);
        log.log_row(sim.cycle, false, "", fmt_cols(in_mon.cur_seq_id, false), trans_ev);
    }

    if (!chk.pending_in.empty()) {
        chk.record_protocol_error(sim.cycle, "Simulation ended with pending in-flight walk(s)");
    }

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    chk.cov.write_json(opt.cov_out_path, "Sv32_PTW", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary("Sv32_PTW", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Memory/Sv32_PTW/Sv32_PTW.trace",
                         {{"Coverage Bins", std::to_string(chk.cov.covered_bins()) + "/" +
                                            std::to_string(chk.cov.total_bins()) + " covered"}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
