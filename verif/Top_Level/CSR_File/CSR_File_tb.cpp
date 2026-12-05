// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: CSR_File (Top_Level)
// Location: verif/Top_Level/CSR_File/CSR_File_tb.cpp
// Derived strictly from RTL Documentation: docs/rtl_docs_db/Top_Level/CSR_File.json
//
// Architecture:
//   1. CSR_File_Generator  : Directed + Corner + Weighted Constrained-Random/GIGO
//   2. CSR_File_Driver     : Drives DUT input pins, assigns monotonic seq_id
//   3. CSR_File_Monitor    : Passive dv::SingleCycleMonitor (const VCSR_File_dv* ONLY)
//   4. CSR_File_Checker    : Independent RV32IMFD Priv v1.12 Golden Reference Model
//   5. CycleTraceLogger    : Aligned cycle-collapsed I/O trace writer
//   6. CoverageCollector   : Black-box functional coverage bins + JSON export
// ============================================================================

#include "VCSR_File_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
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

// ============================================================================
// Architectural Constants (Strictly from docs/rtl_docs_db/Top_Level/CSR_File.json)
// ============================================================================
namespace csr_spec {

constexpr uint32_t HART_ID        = 0x00000000U;

constexpr uint8_t  PRIV_U         = 0x0U;
constexpr uint8_t  PRIV_S         = 0x1U;
constexpr uint8_t  PRIV_M         = 0x3U;

constexpr uint8_t  CSR_CMD_NONE   = 0x0U;
constexpr uint8_t  CSR_CMD_RW     = 0x1U;
constexpr uint8_t  CSR_CMD_RS     = 0x2U;
constexpr uint8_t  CSR_CMD_RC     = 0x3U;

constexpr uint32_t MISA_VAL       = 0x40141128U;
constexpr uint32_t MEDELEG_MASK   = 0x0000B3FFU;
constexpr uint32_t MIDELEG_MASK   = 0x00000222U;
constexpr uint32_t MIE_MASK       = 0x00000AAAU;
constexpr uint32_t COUNTEREN_MASK = 0x0000001FU;
constexpr uint32_t SSTATUS_RMASK  = 0x800C6122U;
constexpr uint32_t SSTATUS_WMASK  = 0x000C6122U;
constexpr uint32_t MSTATUS_WMASK  = 0x007E79AAU;

// CSR Addresses
constexpr uint16_t CSR_FFLAGS        = 0x001U;
constexpr uint16_t CSR_FRM           = 0x002U;
constexpr uint16_t CSR_FCSR          = 0x003U;

constexpr uint16_t CSR_SSTATUS       = 0x100U;
constexpr uint16_t CSR_SIE           = 0x104U;
constexpr uint16_t CSR_STVEC         = 0x105U;
constexpr uint16_t CSR_SCOUNTEREN    = 0x106U;
constexpr uint16_t CSR_SSCRATCH      = 0x140U;
constexpr uint16_t CSR_SEPC          = 0x141U;
constexpr uint16_t CSR_SCAUSE        = 0x142U;
constexpr uint16_t CSR_STVAL         = 0x143U;
constexpr uint16_t CSR_SIP           = 0x144U;
constexpr uint16_t CSR_SATP          = 0x180U;

constexpr uint16_t CSR_MSTATUS       = 0x300U;
constexpr uint16_t CSR_MISA          = 0x301U;
constexpr uint16_t CSR_MEDELEG       = 0x302U;
constexpr uint16_t CSR_MIDELEG       = 0x303U;
constexpr uint16_t CSR_MIE           = 0x304U;
constexpr uint16_t CSR_MTVEC         = 0x305U;
constexpr uint16_t CSR_MCOUNTEREN    = 0x306U;
constexpr uint16_t CSR_MSTATUSH      = 0x310U;
constexpr uint16_t CSR_MSCRATCH      = 0x340U;
constexpr uint16_t CSR_MEPC          = 0x341U;
constexpr uint16_t CSR_MCAUSE        = 0x342U;
constexpr uint16_t CSR_MTVAL         = 0x343U;
constexpr uint16_t CSR_MIP           = 0x344U;

constexpr uint16_t CSR_MCYCLE        = 0xB00U;
constexpr uint16_t CSR_MINSTRET      = 0xB02U;
constexpr uint16_t CSR_MHPMCOUNTER3  = 0xB03U;
constexpr uint16_t CSR_MHPMCOUNTER4  = 0xB04U;
constexpr uint16_t CSR_MCYCLEH       = 0xB80U;
constexpr uint16_t CSR_MINSTRETH     = 0xB82U;
constexpr uint16_t CSR_MHPMCOUNTER3H = 0xB83U;
constexpr uint16_t CSR_MHPMCOUNTER4H = 0xB84U;

constexpr uint16_t CSR_CYCLE         = 0xC00U;
constexpr uint16_t CSR_TIME          = 0xC01U;
constexpr uint16_t CSR_INSTRET       = 0xC02U;
constexpr uint16_t CSR_HPMCOUNTER3   = 0xC03U;
constexpr uint16_t CSR_HPMCOUNTER4   = 0xC04U;
constexpr uint16_t CSR_CYCLEH        = 0xC80U;
constexpr uint16_t CSR_TIMEH         = 0xC81U;
constexpr uint16_t CSR_INSTRETH      = 0xC82U;
constexpr uint16_t CSR_HPMCOUNTER3H  = 0xC83U;
constexpr uint16_t CSR_HPMCOUNTER4H  = 0xC84U;

constexpr uint16_t CSR_MVENDORID     = 0xF11U;
constexpr uint16_t CSR_MARCHID       = 0xF12U;
constexpr uint16_t CSR_MIMPID        = 0xF13U;
constexpr uint16_t CSR_MHARTID       = 0xF14U;

constexpr std::array<uint16_t, 48> ALL_IMPLEMENTED_CSRS = {
    CSR_FFLAGS, CSR_FRM, CSR_FCSR,
    CSR_SSTATUS, CSR_SIE, CSR_STVEC, CSR_SCOUNTEREN,
    CSR_SSCRATCH, CSR_SEPC, CSR_SCAUSE, CSR_STVAL, CSR_SIP, CSR_SATP,
    CSR_MSTATUS, CSR_MISA, CSR_MEDELEG, CSR_MIDELEG, CSR_MIE, CSR_MTVEC,
    CSR_MCOUNTEREN, CSR_MSTATUSH, CSR_MSCRATCH, CSR_MEPC, CSR_MCAUSE,
    CSR_MTVAL, CSR_MIP,
    CSR_MCYCLE, CSR_MINSTRET, CSR_MHPMCOUNTER3, CSR_MHPMCOUNTER4,
    CSR_MCYCLEH, CSR_MINSTRETH, CSR_MHPMCOUNTER3H, CSR_MHPMCOUNTER4H,
    CSR_CYCLE, CSR_TIME, CSR_INSTRET, CSR_HPMCOUNTER3, CSR_HPMCOUNTER4,
    CSR_CYCLEH, CSR_TIMEH, CSR_INSTRETH, CSR_HPMCOUNTER3H, CSR_HPMCOUNTER4H,
    CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID
};

constexpr std::array<uint16_t, 12> UNIMPLEMENTED_CSRS = {
    0x000U, 0x004U, 0x101U, 0x102U, 0x307U, 0x345U,
    0x7A0U, 0xB01U, 0xC05U, 0xC85U, 0xF10U, 0xFFFU
};

inline bool is_implemented_csr(uint16_t addr) {
    for (uint16_t a : ALL_IMPLEMENTED_CSRS) {
        if (a == addr) return true;
    }
    return false;
}

inline bool is_counter_shadow(uint16_t addr) {
    return (addr >= 0xC00U && addr <= 0xC04U) || (addr >= 0xC80U && addr <= 0xC84U);
}

inline const char* priv_name(uint8_t p) {
    switch (p & 3U) {
        case PRIV_U: return "U";
        case PRIV_S: return "S";
        case PRIV_M: return "M";
        default:     return "?";
    }
}

inline const char* cmd_name(uint8_t cmd) {
    switch (cmd & 3U) {
        case CSR_CMD_RW: return "RW";
        case CSR_CMD_RS: return "RS";
        case CSR_CMD_RC: return "RC";
        default:         return "NO";
    }
}

}  // namespace csr_spec

// ============================================================================
// Transaction Structs
// ============================================================================
struct CSR_File_InTx {
    uint64_t      seq_id       = 0;
    uint64_t      start_cycle  = 0;
    dv::NegPolicy neg_policy   = dv::NegPolicy::NORMAL;
    bool          assert_reset = false;
    std::string   desc;

    uint16_t csr_addr      = 0;
    uint8_t  csr_req       = 0;
    uint8_t  csr_we        = 0;
    uint8_t  csr_cmd       = 0;
    uint32_t csr_wdata     = 0;
    uint8_t  csr_commit    = 0;

    uint8_t  trap_valid    = 0;
    uint8_t  trap_is_irq   = 0;
    uint8_t  trap_cause    = 0;
    uint32_t trap_pc       = 0;
    uint32_t trap_tval     = 0;
    uint8_t  mret_valid    = 0;
    uint8_t  sret_valid    = 0;

    uint8_t  msip_irq      = 0;
    uint8_t  mtip_irq      = 0;
    uint8_t  meip_irq      = 0;
    uint8_t  seip_irq      = 0;

    uint8_t  fpu_fflags_we = 0;
    uint8_t  fpu_fflags_in = 0;

    uint8_t  instret_inc   = 0;
    uint8_t  l1i_miss_inc  = 0;
    uint8_t  l1d_miss_inc  = 0;
    uint64_t mtime_in      = 0;
};

struct CSR_File_OutTx {
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;

    uint32_t csr_rdata        = 0;
    uint8_t  csr_illegal      = 0;
    uint32_t trap_target_pc   = 0;
    uint8_t  trap_to_smode    = 0;
    uint32_t mepc_out         = 0;
    uint32_t sepc_out         = 0;
    uint8_t  irq_pending      = 0;
    uint8_t  irq_cause        = 0;
    uint8_t  irq_to_smode     = 0;
    uint8_t  frm_out          = 0;
    uint8_t  priv_mode_out    = 0;
    uint32_t satp_out         = 0;
    uint8_t  mstatus_sum_out  = 0;
    uint8_t  mstatus_mxr_out  = 0;
    uint8_t  mstatus_tvm_out  = 0;
    uint8_t  mstatus_tw_out   = 0;
    uint8_t  mstatus_tsr_out  = 0;
    uint8_t  mstatus_mprv_out = 0;
    uint8_t  mstatus_mpp_out  = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Corner Tables + Weighted Constrained-Random Bank
// ============================================================================
class CSR_File_Generator {
public:
    std::queue<CSR_File_InTx> tx_queue;

    static CSR_File_InTx make_idle(uint64_t mtime = 0, const std::string& d = "IDLE") {
        CSR_File_InTx tx{};
        tx.mtime_in = mtime;
        tx.desc = d;
        return tx;
    }

    static CSR_File_InTx make_reset(const std::string& d = "RESET") {
        CSR_File_InTx tx{};
        tx.assert_reset = true;
        tx.desc = d;
        return tx;
    }

    static CSR_File_InTx make_csr_read(uint16_t addr, uint64_t mtime = 0,
                                       dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                                       const std::string& d = "CSR_RD") {
        CSR_File_InTx tx{};
        tx.csr_addr   = addr & 0xFFFU;
        tx.csr_req    = 1;
        tx.csr_we     = 0;
        tx.csr_cmd    = csr_spec::CSR_CMD_RS;
        tx.csr_wdata  = 0;
        tx.csr_commit = 0;
        tx.mtime_in   = mtime;
        tx.neg_policy = pol;
        tx.desc       = d;
        return tx;
    }

    static CSR_File_InTx make_csr_write(uint16_t addr, uint8_t cmd, uint32_t wdata,
                                        bool commit = true, uint64_t mtime = 0,
                                        dv::NegPolicy pol = dv::NegPolicy::NORMAL,
                                        const std::string& d = "CSR_WR") {
        CSR_File_InTx tx{};
        tx.csr_addr   = addr & 0xFFFU;
        tx.csr_req    = 1;
        tx.csr_we     = 1;
        tx.csr_cmd    = cmd & 3U;
        tx.csr_wdata  = wdata;
        tx.csr_commit = commit ? 1 : 0;
        tx.mtime_in   = mtime;
        tx.neg_policy = pol;
        tx.desc       = d;
        return tx;
    }

    static CSR_File_InTx make_trap(bool is_irq, uint8_t cause, uint32_t pc, uint32_t tval,
                                   const std::string& d = "TRAP") {
        CSR_File_InTx tx{};
        tx.trap_valid  = 1;
        tx.trap_is_irq = is_irq ? 1 : 0;
        tx.trap_cause  = cause & 0xFU;
        tx.trap_pc     = pc;
        tx.trap_tval   = tval;
        tx.desc        = d;
        return tx;
    }

    static CSR_File_InTx make_mret(const std::string& d = "MRET") {
        CSR_File_InTx tx{};
        tx.mret_valid = 1;
        tx.desc       = d;
        return tx;
    }

    static CSR_File_InTx make_sret(const std::string& d = "SRET") {
        CSR_File_InTx tx{};
        tx.sret_valid = 1;
        tx.desc       = d;
        return tx;
    }

    void push(const CSR_File_InTx& tx) { tx_queue.push(tx); }

    // Helper: Transition M -> S using mstatus.MPP=S + MRET
    void push_m_to_s(uint32_t mstatus_extra = 0) {
        uint32_t val = (static_cast<uint32_t>(csr_spec::PRIV_S) << 11) | mstatus_extra;
        push(make_csr_write(csr_spec::CSR_MSTATUS, csr_spec::CSR_CMD_RW, val, true, 0,
                            dv::NegPolicy::NORMAL, "SET_MPP_S"));
        push(make_mret("MRET_TO_S"));
    }

    // Helper: Transition M -> U using mstatus.MPP=U + MRET
    void push_m_to_u(uint32_t mstatus_extra = 0) {
        uint32_t val = (static_cast<uint32_t>(csr_spec::PRIV_U) << 11) | mstatus_extra;
        push(make_csr_write(csr_spec::CSR_MSTATUS, csr_spec::CSR_CMD_RW, val, true, 0,
                            dv::NegPolicy::NORMAL, "SET_MPP_U"));
        push(make_mret("MRET_TO_U"));
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        using namespace csr_spec;
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(450, 750, len_override);

        // --------------------------------------------------------------------
        // Phase 1: Post-Reset Read Sweep of ALL 48 Implemented CSRs
        // --------------------------------------------------------------------
        uint64_t mtime = 0x123456789ABCDEF0ULL;
        for (uint16_t addr : ALL_IMPLEMENTED_CSRS) {
            push(make_csr_read(addr, mtime, dv::NegPolicy::NORMAL, "POST_RST_RD"));
            mtime += 0x101U;
        }

        // --------------------------------------------------------------------
        // Phase 2: WARL Masking, Aliasing, & CSR ALU Commands (RW/RS/RC/NONE)
        // --------------------------------------------------------------------
        // mstatus: all-1s, MPP=2'b10 coercion to PRIV_U, FS=00/01/10/11 (SD check), RS/RC
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MSTATUS_ALL1"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_RD1"));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (2U << 11) | (2U << 13), true, 0, dv::NegPolicy::NORMAL, "MSTATUS_MPP10_FS10"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_RD2"));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (1U << 13), true, 0, dv::NegPolicy::NORMAL, "MSTATUS_FS01"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_RD3"));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "MSTATUS_ZERO"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_RD4"));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RS, 0x007E79AAU, true, 0, dv::NegPolicy::NORMAL, "MSTATUS_RS"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_RD5"));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RC, 0x00001800U, true, 0, dv::NegPolicy::NORMAL, "MSTATUS_RC"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_RD6"));
        // sstatus alias write/read (verify M-only bits preserved)
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "SSTATUS_CLR"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_AFTER_SCLR"));
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "SSTATUS_ALL1"));
        push(make_csr_read(CSR_SSTATUS, 0, dv::NegPolicy::NORMAL, "SSTATUS_RD"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_AFTER_SALL1"));

        // mtvec & stvec mode coercion (00, 01, 10->00, 11->00)
        for (uint32_t m = 0; m < 4; ++m) {
            push(make_csr_write(CSR_MTVEC, CSR_CMD_RW, 0x80001000U | m, true, 0, dv::NegPolicy::NORMAL, "MTVEC_MODE"));
            push(make_csr_read(CSR_MTVEC, 0, dv::NegPolicy::NORMAL, "MTVEC_RD"));
            push(make_csr_write(CSR_STVEC, CSR_CMD_RW, 0x80002000U | m, true, 0, dv::NegPolicy::NORMAL, "STVEC_MODE"));
            push(make_csr_read(CSR_STVEC, 0, dv::NegPolicy::NORMAL, "STVEC_RD"));
        }

        // mepc & sepc alignment
        for (uint32_t lo = 0; lo < 4; ++lo) {
            push(make_csr_write(CSR_MEPC, CSR_CMD_RW, 0x80000100U | lo, true, 0, dv::NegPolicy::NORMAL, "MEPC_ALIGN"));
            push(make_csr_read(CSR_MEPC, 0, dv::NegPolicy::NORMAL, "MEPC_RD"));
            push(make_csr_write(CSR_SEPC, CSR_CMD_RW, 0x80000200U | lo, true, 0, dv::NegPolicy::NORMAL, "SEPC_ALIGN"));
            push(make_csr_read(CSR_SEPC, 0, dv::NegPolicy::NORMAL, "SEPC_RD"));
        }

        // WARL masks: medeleg, mideleg, mie, mcounteren, scounteren, misa, mstatush
        push(make_csr_write(CSR_MEDELEG, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MEDELEG_ALL1"));
        push(make_csr_read(CSR_MEDELEG));
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MIDELEG_ALL1"));
        push(make_csr_read(CSR_MIDELEG));
        push(make_csr_write(CSR_MIE, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MIE_ALL1"));
        push(make_csr_read(CSR_MIE));
        push(make_csr_write(CSR_MCOUNTEREN, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MCNTR_ALL1"));
        push(make_csr_read(CSR_MCOUNTEREN));
        push(make_csr_write(CSR_SCOUNTEREN, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "SCNTR_ALL1"));
        push(make_csr_read(CSR_SCOUNTEREN));
        push(make_csr_write(CSR_MISA, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "MISA_WR_IGN"));
        push(make_csr_read(CSR_MISA));
        push(make_csr_write(CSR_MSTATUSH, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MSTATUSH_WR_IGN"));
        push(make_csr_read(CSR_MSTATUSH));

        // sie masking by mideleg
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000022U, true, 0, dv::NegPolicy::NORMAL, "MIDELEG_PARTIAL"));
        push(make_csr_write(CSR_MIE, CSR_CMD_RW, 0x00000AAAU, true, 0, dv::NegPolicy::NORMAL, "MIE_FULL"));
        push(make_csr_read(CSR_SIE, 0, dv::NegPolicy::NORMAL, "SIE_RD_PARTIAL"));
        push(make_csr_write(CSR_SIE, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "SIE_CLR_PARTIAL"));
        push(make_csr_read(CSR_MIE, 0, dv::NegPolicy::NORMAL, "MIE_AFTER_SIE_CLR"));
        push(make_csr_write(CSR_SIE, CSR_CMD_RS, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "SIE_SET_PARTIAL"));
        push(make_csr_read(CSR_MIE, 0, dv::NegPolicy::NORMAL, "MIE_AFTER_SIE_SET"));

        // mip & sip with HW IRQ pins and SW bits
        {
            auto tx = make_csr_write(CSR_MIP, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MIP_SW_ALL1");
            tx.msip_irq = 1; tx.mtip_irq = 0; tx.meip_irq = 1; tx.seip_irq = 0;
            push(tx);
            auto rd = make_csr_read(CSR_MIP, 0, dv::NegPolicy::NORMAL, "MIP_RD_HW_SW");
            rd.msip_irq = 0; rd.mtip_irq = 1; rd.meip_irq = 0; rd.seip_irq = 1;
            push(rd);
            // Clear mip_seip_sw while seip_irq=1, then check with seip_irq=0
            push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "MIP_SW_CLR"));
            auto rd2 = make_csr_read(CSR_MIP, 0, dv::NegPolicy::NORMAL, "MIP_RD_SEIP_HW");
            rd2.seip_irq = 1;
            push(rd2);
            push(make_csr_read(CSR_MIP, 0, dv::NegPolicy::NORMAL, "MIP_RD_ALL0"));
            // sip write SSIP when mideleg[1]==1 vs mideleg[1]==0
            push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000002U, true, 0, dv::NegPolicy::NORMAL, "MIDELEG_SSIP"));
            push(make_csr_write(CSR_SIP, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "SIP_SET_SSIP"));
            push(make_csr_read(CSR_SIP, 0, dv::NegPolicy::NORMAL, "SIP_RD1"));
            push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000220U, true, 0, dv::NegPolicy::NORMAL, "MIDELEG_NO_SSIP"));
            push(make_csr_write(CSR_SIP, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "SIP_NO_CLR_SSIP"));
            push(make_csr_read(CSR_MIP, 0, dv::NegPolicy::NORMAL, "MIP_SSIP_KEPT"));
            push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "MIP_CLEAN"));
        }

        // fflags, frm, fcsr & FPU flag accumulation
        push(make_csr_write(CSR_FCSR, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "FCSR_ALL1"));
        push(make_csr_read(CSR_FFLAGS));
        push(make_csr_read(CSR_FRM));
        push(make_csr_read(CSR_FCSR));
        push(make_csr_write(CSR_FFLAGS, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "FFLAGS_CLR"));
        push(make_csr_write(CSR_FRM, CSR_CMD_RW, 0x00000004U, true, 0, dv::NegPolicy::NORMAL, "FRM_SET4"));
        {
            // fpu_fflags_we accumulation
            CSR_File_InTx ftx = make_idle(0, "FPU_OR_05");
            ftx.fpu_fflags_we = 1; ftx.fpu_fflags_in = 0x05U;
            push(ftx);
            ftx.fpu_fflags_in = 0x12U; ftx.desc = "FPU_OR_12";
            push(ftx);
            push(make_csr_read(CSR_FCSR, 0, dv::NegPolicy::NORMAL, "FCSR_AFTER_FPU"));
            // Simultaneous fpu_fflags_we + CSR write to fflags -> CSR write wins
            auto sim1 = make_csr_write(CSR_FFLAGS, CSR_CMD_RW, 0x00000001U, true, 0, dv::NegPolicy::NORMAL, "FPU_VS_FFLAGS");
            sim1.fpu_fflags_we = 1; sim1.fpu_fflags_in = 0x1EU;
            push(sim1);
            push(make_csr_read(CSR_FFLAGS));
            // Simultaneous fpu_fflags_we + CSR write to fcsr -> CSR write wins
            auto sim2 = make_csr_write(CSR_FCSR, CSR_CMD_RW, 0x00000062U, true, 0, dv::NegPolicy::NORMAL, "FPU_VS_FCSR");
            sim2.fpu_fflags_we = 1; sim2.fpu_fflags_in = 0x1DU;
            push(sim2);
            push(make_csr_read(CSR_FCSR));
            // Simultaneous fpu_fflags_we + CSR write to frm -> fpu_fflags_we still ORs into fflags!
            auto sim3 = make_csr_write(CSR_FRM, CSR_CMD_RW, 0x00000001U, true, 0, dv::NegPolicy::NORMAL, "FPU_WITH_FRM");
            sim3.fpu_fflags_we = 1; sim3.fpu_fflags_in = 0x08U;
            push(sim3);
            push(make_csr_read(CSR_FCSR));
        }

        // General RW registers: satp, mscratch, sscratch, mcause, scause, mtval, stval
        push(make_csr_write(CSR_SATP, CSR_CMD_RW, 0x80355AA5U, true, 0, dv::NegPolicy::NORMAL, "SATP_WR"));
        push(make_csr_read(CSR_SATP));
        push(make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0xDEADBEEFU));
        push(make_csr_read(CSR_MSCRATCH));
        push(make_csr_write(CSR_SSCRATCH, CSR_CMD_RW, 0xCAFEBABEU));
        push(make_csr_read(CSR_SSCRATCH));
        push(make_csr_write(CSR_MCAUSE, CSR_CMD_RW, 0x8000000BU));
        push(make_csr_read(CSR_MCAUSE));
        push(make_csr_write(CSR_SCAUSE, CSR_CMD_RW, 0x0000000DU));
        push(make_csr_read(CSR_SCAUSE));
        push(make_csr_write(CSR_MTVAL, CSR_CMD_RW, 0x11223344U));
        push(make_csr_read(CSR_MTVAL));
        push(make_csr_write(CSR_STVAL, CSR_CMD_RW, 0x55667788U));
        push(make_csr_read(CSR_STVAL));

        // --------------------------------------------------------------------
        // Phase 3: 64-Bit Performance Counters, 32-bit Rollover & Simultaneous Write
        // --------------------------------------------------------------------
        // mcycle rollover
        push(make_csr_write(CSR_MCYCLEH, CSR_CMD_RW, 0x00000005U, true, 0, dv::NegPolicy::NORMAL, "MCYCLEH_5"));
        push(make_csr_write(CSR_MCYCLE,  CSR_CMD_RW, 0xFFFFFFFEU, true, 0, dv::NegPolicy::NORMAL, "MCYCLE_NEAR_OVF"));
        push(make_csr_read(CSR_MCYCLE, 0, dv::NegPolicy::NORMAL, "MCYCLE_FF"));
        push(make_csr_read(CSR_MCYCLEH, 0, dv::NegPolicy::NORMAL, "MCYCLEH_CARRY"));
        push(make_csr_read(CSR_MCYCLE, 0, dv::NegPolicy::NORMAL, "MCYCLE_POST_OVF"));
        // Simultaneous rollover + write to low half (high half must still get carry!)
        push(make_csr_write(CSR_MCYCLE, CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MCYCLE_SET_MAX"));
        push(make_csr_write(CSR_MCYCLE, CSR_CMD_RW, 0x12345678U, true, 0, dv::NegPolicy::NORMAL, "MCYCLE_OVF_WR_LO"));
        push(make_csr_read(CSR_MCYCLEH, 0, dv::NegPolicy::NORMAL, "MCYCLEH_CARRY2"));
        // Simultaneous rollover + write to high half (low half rolls to 0, high half takes write)
        push(make_csr_write(CSR_MCYCLE,  CSR_CMD_RW, 0xFFFFFFFFU, true, 0, dv::NegPolicy::NORMAL, "MCYCLE_SET_MAX2"));
        push(make_csr_write(CSR_MCYCLEH, CSR_CMD_RW, 0x0000ABCDU, true, 0, dv::NegPolicy::NORMAL, "MCYCLE_OVF_WR_HI"));
        push(make_csr_read(CSR_MCYCLE));
        push(make_csr_read(CSR_MCYCLEH));

        // minstret, mhpmcounter3, mhpmcounter4 rollover + simultaneous write
        auto test_counter = [&](uint16_t lo, uint16_t hi, bool is_inst, bool is_l1i, bool is_l1d) {
            push(make_csr_write(hi, CSR_CMD_RW, 0x0000000AU));
            push(make_csr_write(lo, CSR_CMD_RW, 0xFFFFFFFFU));
            CSR_File_InTx inc = make_csr_read(lo, 0, dv::NegPolicy::NORMAL, "CNTR_INC_OVF");
            inc.instret_inc  = is_inst ? 1 : 0;
            inc.l1i_miss_inc = is_l1i  ? 1 : 0;
            inc.l1d_miss_inc = is_l1d  ? 1 : 0;
            push(inc);
            push(make_csr_read(hi, 0, dv::NegPolicy::NORMAL, "CNTR_HI_CARRY"));
            push(make_csr_read(lo, 0, dv::NegPolicy::NORMAL, "CNTR_LO_ZERO"));
            // Simultaneous increment + write to low half on rollover
            push(make_csr_write(lo, CSR_CMD_RW, 0xFFFFFFFFU));
            auto sim = make_csr_write(lo, CSR_CMD_RW, 0x0000BEEFU, true, 0, dv::NegPolicy::NORMAL, "CNTR_SIM_WRLO");
            sim.instret_inc  = is_inst ? 1 : 0;
            sim.l1i_miss_inc = is_l1i  ? 1 : 0;
            sim.l1d_miss_inc = is_l1d  ? 1 : 0;
            push(sim);
            push(make_csr_read(hi, 0, dv::NegPolicy::NORMAL, "CNTR_HI_AFTER_SIM"));
            push(make_csr_read(lo, 0, dv::NegPolicy::NORMAL, "CNTR_LO_AFTER_SIM"));
        };
        test_counter(CSR_MINSTRET, CSR_MINSTRETH, true, false, false);
        test_counter(CSR_MHPMCOUNTER3, CSR_MHPMCOUNTER3H, false, true, false);
        test_counter(CSR_MHPMCOUNTER4, CSR_MHPMCOUNTER4H, false, false, true);

        // --------------------------------------------------------------------
        // Phase 4: Illegal CSR Checks (All 5 Spec Conditions) across M / S / U
        // --------------------------------------------------------------------
        // Cond 1: Unimplemented CSRs
        for (uint16_t bad : UNIMPLEMENTED_CSRS) {
            push(make_csr_read(bad, 0, dv::NegPolicy::DOC_ERROR, "UNIMPL_RD"));
            push(make_csr_write(bad, CSR_CMD_RW, 0xA5A5A5A5U, true, 0, dv::NegPolicy::DOC_ERROR, "UNIMPL_WR"));
        }
        // Cond 3: RO CSRs with csr_we=1 (illegal) vs csr_we=0 (legal)
        for (uint16_t ro : {CSR_CYCLE, CSR_TIME, CSR_INSTRET, CSR_HPMCOUNTER3, CSR_HPMCOUNTER4,
                            CSR_CYCLEH, CSR_TIMEH, CSR_INSTRETH, CSR_HPMCOUNTER3H, CSR_HPMCOUNTER4H,
                            CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID}) {
            push(make_csr_write(ro, CSR_CMD_RW, 0x12345678U, true, 0, dv::NegPolicy::DOC_ERROR, "RO_WR_ILL"));
            push(make_csr_read(ro, mtime, dv::NegPolicy::NORMAL, "RO_RD_OK"));
        }
        // csr_req=0 suppresses csr_illegal even on unimplemented + RO write
        {
            CSR_File_InTx no_req{};
            no_req.csr_addr = 0xFFFU;
            no_req.csr_req  = 0;
            no_req.csr_we   = 1;
            no_req.csr_cmd  = CSR_CMD_RW;
            no_req.desc     = "NO_REQ_NO_ILL";
            push(no_req);
        }

        // Cond 4 & 5 in M-mode: TVM=1 and mcounteren=0, scounteren=0 -> still LEGAL in M-mode
        push(make_csr_write(CSR_MCOUNTEREN, CSR_CMD_RW, 0x00000000U));
        push(make_csr_write(CSR_SCOUNTEREN, CSR_CMD_RW, 0x00000000U));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (1U << 20) | (1U << 17) | (PRIV_M << 11), true, 0,
                            dv::NegPolicy::NORMAL, "M_TVM1_MPRV1"));
        push(make_csr_read(CSR_SATP, 0, dv::NegPolicy::NORMAL, "M_SATP_TVM1_OK"));
        push(make_csr_read(CSR_CYCLE, 0, dv::NegPolicy::NORMAL, "M_CYCLE_CNTR0_OK"));
        // MRET with MPP=M preserves MPRV=1
        push(make_mret("MRET_M_KEEP_MPRV"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "MSTATUS_MPRV1"));

        // Enter S-mode with TVM=1, MPRV=1 (MRET clears MPRV), mcounteren=0x05 (CY, IR enabled)
        push(make_csr_write(CSR_MCOUNTEREN, CSR_CMD_RW, 0x00000005U));
        push(make_csr_write(CSR_SCOUNTEREN, CSR_CMD_RW, 0x00000003U));
        push_m_to_s((1U << 20) | (1U << 17));  // TVM=1, MPRV=1 -> MRET clears MPRV
        // S-mode: satp illegal (TVM=1)
        push(make_csr_read(CSR_SATP, 0, dv::NegPolicy::DOC_ERROR, "S_SATP_TVM1_ILL"));
        push(make_csr_write(CSR_SATP, CSR_CMD_RW, 0x0U, true, 0, dv::NegPolicy::DOC_ERROR, "S_SATP_WR_TVM1_ILL"));
        // S-mode: M-mode CSR illegal (Cond 2)
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::DOC_ERROR, "S_MSTATUS_ILL"));
        push(make_csr_read(CSR_MVENDORID, 0, dv::NegPolicy::DOC_ERROR, "S_MVENDORID_ILL"));
        // S-mode: counter gating (mcounteren=0x05 -> idx 0,2 legal; 1,3,4 illegal)
        for (uint16_t off = 0; off < 5; ++off) {
            bool ok = (off == 0 || off == 2);
            push(make_csr_read(CSR_CYCLE + off, mtime, ok ? dv::NegPolicy::NORMAL : dv::NegPolicy::DOC_ERROR, "S_CNTR_LO"));
            push(make_csr_read(CSR_CYCLEH + off, mtime, ok ? dv::NegPolicy::NORMAL : dv::NegPolicy::DOC_ERROR, "S_CNTR_HI"));
        }
        // S-mode -> U-mode via SRET (with SPP=0)
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RC, (1U << 8), true, 0, dv::NegPolicy::NORMAL, "S_CLR_SPP"));
        push(make_sret("SRET_TO_U"));
        // U-mode: S-mode & M-mode CSRs illegal
        push(make_csr_read(CSR_SSTATUS, 0, dv::NegPolicy::DOC_ERROR, "U_SSTATUS_ILL"));
        push(make_csr_read(CSR_SATP, 0, dv::NegPolicy::DOC_ERROR, "U_SATP_ILL"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::DOC_ERROR, "U_MSTATUS_ILL"));
        // U-mode: fflags/frm/fcsr legal
        push(make_csr_read(CSR_FCSR, 0, dv::NegPolicy::NORMAL, "U_FCSR_OK"));
        // U-mode: counter gating (mcounteren=0x05 & scounteren=0x03 -> only idx 0 legal!)
        for (uint16_t off = 0; off < 5; ++off) {
            bool ok = (off == 0);
            push(make_csr_read(CSR_CYCLE + off, mtime, ok ? dv::NegPolicy::NORMAL : dv::NegPolicy::DOC_ERROR, "U_CNTR_LO"));
            push(make_csr_read(CSR_CYCLEH + off, mtime, ok ? dv::NegPolicy::NORMAL : dv::NegPolicy::DOC_ERROR, "U_CNTR_HI"));
        }

        // --------------------------------------------------------------------
        // Phase 5: Trap Entry, Delegation, Direct/Vectored Targets, Priority
        // --------------------------------------------------------------------
        // Trap from U-mode -> M-mode (cause=11 not delegatable -> always M-mode)
        push(make_trap(false, 11, 0x00001003U, 0x00000000U, "U_TRAP_ECALL_M"));
        push(make_csr_read(CSR_MEPC));
        push(make_csr_read(CSR_MCAUSE));
        push(make_csr_read(CSR_MTVAL));
        push(make_csr_read(CSR_MSTATUS));

        // Configure mtvec=Direct, stvec=Vectored, medeleg=0x0100 (U-ECALL=8), mideleg=0x0222
        push(make_csr_write(CSR_MTVEC, CSR_CMD_RW, 0x80004000U, true, 0, dv::NegPolicy::NORMAL, "MTVEC_DIRECT"));
        push(make_csr_write(CSR_STVEC, CSR_CMD_RW, 0x80008001U, true, 0, dv::NegPolicy::NORMAL, "STVEC_VECTORED"));
        push(make_csr_write(CSR_MEDELEG, CSR_CMD_RW, 0x00000100U, true, 0, dv::NegPolicy::NORMAL, "MEDELEG_CAUSE8"));
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000222U, true, 0, dv::NegPolicy::NORMAL, "MIDELEG_ALLS"));
        // M-mode exception with medeleg[8]=1 -> NEVER delegated!
        push(make_trap(false, 8, 0x80000012U, 0xBAD00001U, "M_EXC_NO_DELEG"));
        // Go to U-mode and trigger delegated exception (cause=8 -> S-mode, Direct target even though stvec is vectored!)
        push_m_to_u((1U << 5) | (1U << 1));  // SPIE=1, SIE=1
        push(make_trap(false, 8, 0x00002002U, 0x00000008U, "U_EXC_DELEG_S"));
        push(make_csr_read(CSR_SEPC));
        push(make_csr_read(CSR_SCAUSE));
        push(make_csr_read(CSR_STVAL));
        push(make_csr_read(CSR_SSTATUS));
        // From S-mode, trigger delegated IRQ (cause=9 SEI -> S-mode, Vectored target BASE + 4*9)
        push(make_trap(true, 9, 0x80008014U, 0x00000000U, "S_IRQ_DELEG_VEC"));
        // SRET back to S-mode (SPP was 1)
        push(make_sret("SRET_TO_S"));
        // From S-mode, trigger non-delegated IRQ (cause=11 MEI -> M-mode)
        push(make_trap(true, 11, 0x80008020U, 0x00000000U, "S_IRQ_TO_M"));
        // Switch mtvec to Vectored and trigger M-mode IRQ (cause=7 MTI -> BASE + 4*7)
        push(make_csr_write(CSR_MTVEC, CSR_CMD_RW, 0x80005001U, true, 0, dv::NegPolicy::NORMAL, "MTVEC_VECTORED"));
        push(make_trap(true, 7, 0x80005104U, 0x00000000U, "M_IRQ_VEC"));

        // Simultaneous strobe priority tests (trap > mret > sret > csr_commit)
        {
            CSR_File_InTx p1 = make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0x11111111U, true, 0,
                                              dv::NegPolicy::NORMAL, "PRIO_TRAP_WINS");
            p1.trap_valid = 1; p1.trap_is_irq = 0; p1.trap_cause = 2; p1.trap_pc = 0x80006000U; p1.trap_tval = 0x2222U;
            p1.mret_valid = 1; p1.sret_valid = 1;
            push(p1);

            CSR_File_InTx p2 = make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0x22222222U, true, 0,
                                              dv::NegPolicy::NORMAL, "PRIO_MRET_WINS");
            p2.mret_valid = 1; p2.sret_valid = 1;
            push(p2);

            // Back to M-mode, test sret > csr_commit
            push(make_trap(false, 3, 0x80006010U, 0x0U, "BACK_TO_M"));
            CSR_File_InTx p3 = make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0x33333333U, true, 0,
                                              dv::NegPolicy::NORMAL, "PRIO_SRET_WINS");
            p3.sret_valid = 1;
            push(p3);
            push(make_trap(false, 3, 0x80006020U, 0x0U, "BACK_TO_M2"));
            push(make_csr_read(CSR_MSCRATCH, 0, dv::NegPolicy::NORMAL, "MSCRATCH_UNMOD"));
        }

        // --------------------------------------------------------------------
        // Phase 6: Exhaustive Interrupt Priority Resolution (Priv v1.12 §3.1.9)
        // --------------------------------------------------------------------
        push(make_csr_write(CSR_MIE, CSR_CMD_RW, MIE_MASK, true, 0, dv::NegPolicy::NORMAL, "IRQ_MIE_ALL"));
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000000U, true, 0, dv::NegPolicy::NORMAL, "IRQ_MIDELEG_0"));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (1U << 3) | (1U << 1), true, 0, dv::NegPolicy::NORMAL, "IRQ_MIE1_SIE1"));
        // All 6 pending in M-mode -> MEI(11) > MSI(3) > MTI(7) > SEI(9) > SSI(1) > STI(5)
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000222U, true, 0, dv::NegPolicy::NORMAL, "IRQ_MIP_SW_ALL"));
        auto push_irq_probe = [&](uint8_t meip, uint8_t msip, uint8_t mtip, uint8_t seip, const std::string& d) {
            CSR_File_InTx tx = make_csr_read(CSR_MIP, 0, dv::NegPolicy::NORMAL, d);
            tx.meip_irq = meip; tx.msip_irq = msip; tx.mtip_irq = mtip; tx.seip_irq = seip;
            push(tx);
        };
        push_irq_probe(1, 1, 1, 1, "PRIO_MEI_11");
        push_irq_probe(0, 1, 1, 1, "PRIO_MSI_3");
        push_irq_probe(0, 0, 1, 1, "PRIO_MTI_7");
        push_irq_probe(0, 0, 0, 1, "PRIO_SEI_9");
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000022U, true, 0, dv::NegPolicy::NORMAL, "IRQ_DROP_SEIP"));
        push_irq_probe(0, 0, 0, 0, "PRIO_SSI_1");
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000020U, true, 0, dv::NegPolicy::NORMAL, "IRQ_DROP_SSIP"));
        push_irq_probe(0, 0, 0, 0, "PRIO_STI_5");

        // Delegate S-IRQs (mideleg=0x0222), verify M-mode disables MIE=0 suppresses M-IRQs & S-IRQs in M-mode
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, MIDELEG_MASK));
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000222U));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (1U << 1), true, 0, dv::NegPolicy::NORMAL, "M_MIE0_SIE1"));
        push_irq_probe(1, 1, 1, 1, "M_MIE0_MASKED");

        // Enter S-mode with SIE=1: M-IRQs (undel) ALWAYS enabled and preempt S-IRQs!
        push_m_to_s((1U << 7) | (1U << 1));  // MPIE=1, SIE=1
        push_irq_probe(0, 0, 1, 1, "S_MTI_PREEMPT_SEI");
        push_irq_probe(0, 0, 0, 1, "S_DELEG_SEI_9");
        // Enter S-mode with SIE=0: S-IRQs masked, M-IRQs still enabled!
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RC, (1U << 1), true, 0, dv::NegPolicy::NORMAL, "S_SIE0"));
        push_irq_probe(0, 0, 0, 1, "S_SIE0_S_MASKED");
        push_irq_probe(0, 1, 0, 1, "S_SIE0_M_STILL_ON");

        // Enter U-mode: BOTH M-IRQs and S-IRQs globally enabled even with MIE=0, SIE=0!
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RC, (1U << 8) | (1U << 5), true, 0, dv::NegPolicy::NORMAL, "U_SPP0_SPIE0"));
        push(make_sret("SRET_U_IRQ"));
        push_irq_probe(0, 0, 0, 1, "U_DELEG_SEI_9");
        push_irq_probe(1, 0, 0, 1, "U_MEI_PREEMPT");

        // --------------------------------------------------------------------
        // Phase 7: Mid-Simulation Synchronous Reset Recovery
        // --------------------------------------------------------------------
        push(make_reset("MID_RESET_1"));
        push(make_reset("MID_RESET_2"));
        push(make_csr_read(CSR_MSTATUS, 0, dv::NegPolicy::NORMAL, "POST_MIDRST_MSTATUS"));
        push(make_csr_read(CSR_MCYCLE,  0, dv::NegPolicy::NORMAL, "POST_MIDRST_MCYCLE"));

        // --------------------------------------------------------------------
        // Phase 8: Weighted Constrained-Random & Negative/GIGO Stress Bank
        // --------------------------------------------------------------------
        enum class RandCat { CSR_VALID, CSR_CORNER_WR, TRAP, MRET, SRET, IRQ_PROBE, COUNTER_FPU, DOC_ERR, PURE_GIGO, IDLE };
        dv::WeightedPicker<RandCat> picker;
        picker.add(RandCat::CSR_VALID,    28)
              .add(RandCat::CSR_CORNER_WR,16)
              .add(RandCat::TRAP,         10)
              .add(RandCat::MRET,          6)
              .add(RandCat::SRET,          6)
              .add(RandCat::IRQ_PROBE,    10)
              .add(RandCat::COUNTER_FPU,   8)
              .add(RandCat::DOC_ERR,       8)
              .add(RandCat::PURE_GIGO,     4)
              .add(RandCat::IDLE,          4);

        for (uint64_t i = 0; i < rand_len; ++i) {
            mtime += rng.range_u32(1, 10000);
            CSR_File_InTx tx{};
            tx.mtime_in = (static_cast<uint64_t>(rng.u32()) << 32) | rng.u32();

            // Random background counter/FPU/IRQ activity on many cycles
            if (rng.chance(30)) tx.instret_inc  = 1;
            if (rng.chance(25)) tx.l1i_miss_inc = 1;
            if (rng.chance(25)) tx.l1d_miss_inc = 1;
            if (rng.chance(20)) { tx.fpu_fflags_we = 1; tx.fpu_fflags_in = rng.range_u32(0, 31); }
            if (rng.chance(35)) tx.msip_irq = rng.range_u32(0, 1);
            if (rng.chance(35)) tx.mtip_irq = rng.range_u32(0, 1);
            if (rng.chance(35)) tx.meip_irq = rng.range_u32(0, 1);
            if (rng.chance(35)) tx.seip_irq = rng.range_u32(0, 1);

            RandCat cat = picker.pick(rng);
            switch (cat) {
                case RandCat::CSR_VALID: {
                    tx.csr_addr   = rng.pick_one(ALL_IMPLEMENTED_CSRS);
                    tx.csr_req    = 1;
                    tx.csr_we     = rng.chance(60) ? 1 : 0;
                    tx.csr_cmd    = rng.range_u32(1, 3);
                    tx.csr_wdata  = rng.u32();
                    tx.csr_commit = (tx.csr_we && rng.chance(85)) ? 1 : 0;
                    tx.desc       = "RND_CSR";
                    break;
                }
                case RandCat::CSR_CORNER_WR: {
                    tx.csr_addr   = rng.pick_one(ALL_IMPLEMENTED_CSRS);
                    tx.csr_req    = 1;
                    tx.csr_we     = 1;
                    tx.csr_cmd    = rng.range_u32(1, 3);
                    tx.csr_wdata  = rng.pick_one(dv::INT32_CORNERS);
                    tx.csr_commit = 1;
                    tx.desc       = "RND_CORNER";
                    break;
                }
                case RandCat::TRAP: {
                    tx.trap_valid  = 1;
                    tx.trap_is_irq = rng.range_u32(0, 1);
                    tx.trap_cause  = rng.range_u32(0, 15);
                    tx.trap_pc     = rng.u32();
                    tx.trap_tval   = rng.u32();
                    tx.desc        = "RND_TRAP";
                    break;
                }
                case RandCat::MRET: {
                    tx.mret_valid = 1;
                    tx.desc       = "RND_MRET";
                    break;
                }
                case RandCat::SRET: {
                    tx.sret_valid = 1;
                    tx.desc       = "RND_SRET";
                    break;
                }
                case RandCat::IRQ_PROBE: {
                    tx.csr_addr = rng.chance(50) ? CSR_MIP : CSR_SIP;
                    tx.csr_req  = 1;
                    tx.csr_we   = 0;
                    tx.csr_cmd  = CSR_CMD_RS;
                    tx.msip_irq = rng.range_u32(0, 1);
                    tx.mtip_irq = rng.range_u32(0, 1);
                    tx.meip_irq = rng.range_u32(0, 1);
                    tx.seip_irq = rng.range_u32(0, 1);
                    tx.desc     = "RND_IRQ";
                    break;
                }
                case RandCat::COUNTER_FPU: {
                    tx.instret_inc   = 1;
                    tx.l1i_miss_inc  = 1;
                    tx.l1d_miss_inc  = 1;
                    tx.fpu_fflags_we = 1;
                    tx.fpu_fflags_in = rng.range_u32(0, 31);
                    tx.csr_addr      = rng.pick_one(std::array<uint16_t, 8>{
                        CSR_MCYCLE, CSR_MINSTRET, CSR_MHPMCOUNTER3, CSR_MHPMCOUNTER4,
                        CSR_CYCLE, CSR_TIME, CSR_FFLAGS, CSR_FCSR});
                    tx.csr_req       = 1;
                    tx.csr_we        = rng.chance(50) ? 1 : 0;
                    tx.csr_cmd       = rng.range_u32(1, 3);
                    tx.csr_wdata     = rng.pick_one(dv::INT32_CORNERS);
                    tx.csr_commit    = tx.csr_we;
                    tx.desc          = "RND_CNTR_FPU";
                    break;
                }
                case RandCat::DOC_ERR: {
                    tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                    tx.csr_addr   = rng.chance(60) ? rng.pick_one(UNIMPLEMENTED_CSRS)
                                                   : rng.pick_one(std::array<uint16_t, 4>{CSR_MVENDORID, CSR_MIMPID, CSR_CYCLE, CSR_TIME});
                    tx.csr_req    = 1;
                    tx.csr_we     = 1;
                    tx.csr_cmd    = rng.range_u32(1, 3);
                    tx.csr_wdata  = rng.u32();
                    tx.csr_commit = 1;
                    tx.desc       = "RND_DOC_ERR";
                    break;
                }
                case RandCat::PURE_GIGO: {
                    // csr_cmd=2'b00 (non-RW/RS/RC) or simultaneous conflicting strobes
                    tx.neg_policy = dv::NegPolicy::PURE_GIGO;
                    tx.csr_addr   = rng.pick_one(ALL_IMPLEMENTED_CSRS);
                    tx.csr_req    = 1;
                    tx.csr_we     = 1;
                    tx.csr_cmd    = CSR_CMD_NONE;
                    tx.csr_wdata  = rng.u32();
                    tx.csr_commit = 1;
                    if (rng.chance(30)) tx.trap_valid = 1;
                    if (rng.chance(30)) tx.mret_valid = 1;
                    if (rng.chance(30)) tx.sret_valid = 1;
                    tx.trap_cause = rng.range_u32(0, 15);
                    tx.trap_pc    = rng.u32();
                    tx.desc       = "RND_GIGO";
                    break;
                }
                case RandCat::IDLE: {
                    tx = make_idle(tx.mtime_in, "RND_IDLE");
                    break;
                }
            }
            push(tx);
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    CSR_File_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Drives DUT Input Pins & Assigns Monotonic seq_id
// ============================================================================
class CSR_File_Driver {
public:
    uint64_t next_seq_id = 1;

    void drive(VCSR_File_dv* dut, const CSR_File_InTx& tx) {
        dut->reset         = tx.assert_reset ? 1 : 0;
        dut->csr_addr      = tx.csr_addr & 0xFFFU;
        dut->csr_req       = tx.csr_req & 1U;
        dut->csr_we        = tx.csr_we & 1U;
        dut->csr_cmd       = tx.csr_cmd & 3U;
        dut->csr_wdata     = tx.csr_wdata;
        dut->csr_commit    = tx.csr_commit & 1U;
        dut->trap_valid    = tx.trap_valid & 1U;
        dut->trap_is_irq   = tx.trap_is_irq & 1U;
        dut->trap_cause    = tx.trap_cause & 0xFU;
        dut->trap_pc       = tx.trap_pc;
        dut->trap_tval     = tx.trap_tval;
        dut->mret_valid    = tx.mret_valid & 1U;
        dut->sret_valid    = tx.sret_valid & 1U;
        dut->msip_irq      = tx.msip_irq & 1U;
        dut->mtip_irq      = tx.mtip_irq & 1U;
        dut->meip_irq      = tx.meip_irq & 1U;
        dut->seip_irq      = tx.seip_irq & 1U;
        dut->fpu_fflags_we = tx.fpu_fflags_we & 1U;
        dut->fpu_fflags_in = tx.fpu_fflags_in & 0x1FU;
        dut->instret_inc   = tx.instret_inc & 1U;
        dut->l1i_miss_inc  = tx.l1i_miss_inc & 1U;
        dut->l1d_miss_inc  = tx.l1d_miss_inc & 1U;
        dut->mtime_in      = tx.mtime_in;

        if (!tx.assert_reset &&
            (tx.csr_req || tx.csr_commit || tx.trap_valid || tx.mret_valid || tx.sret_valid ||
             tx.fpu_fflags_we || tx.instret_inc || tx.l1i_miss_inc || tx.l1d_miss_inc ||
             tx.msip_irq || tx.mtip_irq || tx.meip_irq || tx.seip_irq)) {
            next_seq_id++;
        }
    }
};

// ============================================================================
// 3. CHECKER / SCOREBOARD (Independent RV32IMFD Priv v1.12 Golden Model)
// ============================================================================
class CSR_File_Checker {
public:
    // Architectural state
    uint8_t  priv_mode    = csr_spec::PRIV_M;
    uint32_t mstatus      = 0x80006000U;  // FS=2'b11, SD=1
    uint32_t medeleg      = 0;
    uint32_t mideleg      = 0;
    uint32_t mie          = 0;
    uint32_t mtvec        = 0;
    uint32_t mcounteren   = 0;
    uint32_t mscratch     = 0;
    uint32_t mepc         = 0;
    uint32_t mcause       = 0;
    uint32_t mtval        = 0;
    uint8_t  mip_ssip     = 0;
    uint8_t  mip_stip     = 0;
    uint8_t  mip_seip_sw  = 0;

    uint32_t stvec        = 0;
    uint32_t scounteren   = 0;
    uint32_t sscratch     = 0;
    uint32_t sepc         = 0;
    uint32_t scause       = 0;
    uint32_t stval        = 0;
    uint32_t satp         = 0;

    uint8_t  fflags       = 0;
    uint8_t  frm          = 0;

    uint64_t mcycle       = 0;
    uint64_t minstret     = 0;
    uint64_t mhpmcounter3 = 0;
    uint64_t mhpmcounter4 = 0;

    std::map<uint64_t, CSR_File_InTx> pending_in;
    dv::CoverageCollector cov;
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;

    CSR_File_Checker() {
        reset_state();
        init_coverage_bins();
    }

    void init_coverage_bins() {
        cov.define("priv/M", 10);
        cov.define("priv/S", 5);
        cov.define("priv/U", 5);
        cov.define("cmd/RW", 10);
        cov.define("cmd/RS", 5);
        cov.define("cmd/RC", 5);
        cov.define("cmd/NONE", 1);
        cov.define("illegal/unimpl", 2);
        cov.define("illegal/priv", 2);
        cov.define("illegal/ro_write", 2);
        cov.define("illegal/tvm_satp", 1);
        cov.define("illegal/counteren", 2);
        cov.define("trap/to_M_direct", 1);
        cov.define("trap/to_M_vectored", 1);
        cov.define("trap/to_S_direct", 1);
        cov.define("trap/to_S_vectored", 1);
        cov.define("ret/mret", 2);
        cov.define("ret/sret", 2);
        cov.define("irq/to_M", 3);
        cov.define("irq/to_S", 2);
        cov.define("counter/mcycle_rollover", 1);
        cov.define("counter/minstret_rollover", 1);
        cov.define("counter/hpm3_rollover", 1);
        cov.define("counter/hpm4_rollover", 1);
        cov.define("fpu/fflags_accum", 2);
        cov.define("fpu/csr_override_fflags", 1);
        cov.define("prio/trap_over_mret", 1);
        cov.define("prio/mret_over_sret", 1);
        cov.define("prio/sret_over_csr", 1);
        cov.define("reset/sync", 2);
    }

    void reset_state() {
        priv_mode    = csr_spec::PRIV_M;
        mstatus      = 0x80006000U;
        medeleg      = 0;
        mideleg      = 0;
        mie          = 0;
        mtvec        = 0;
        mcounteren   = 0;
        mscratch     = 0;
        mepc         = 0;
        mcause       = 0;
        mtval        = 0;
        mip_ssip     = 0;
        mip_stip     = 0;
        mip_seip_sw  = 0;
        stvec        = 0;
        scounteren   = 0;
        sscratch     = 0;
        sepc         = 0;
        scause       = 0;
        stval        = 0;
        satp         = 0;
        fflags       = 0;
        frm          = 0;
        mcycle       = 0;
        minstret     = 0;
        mhpmcounter3 = 0;
        mhpmcounter4 = 0;
    }

    static uint32_t normalize_mstatus(uint32_t raw) {
        uint32_t v = raw & csr_spec::MSTATUS_WMASK;
        // Coerce reserved MPP == 2'b10 to PRIV_U (2'b00)
        if (((v >> 11) & 3U) == 2U) {
            v &= ~(3U << 11);
        }
        // SD bit 31 = (FS == 2'b11)
        if (((v >> 13) & 3U) == 3U) {
            v |= (1U << 31);
        }
        return v;
    }

    uint32_t calc_mip(const CSR_File_InTx& in) const {
        return (static_cast<uint32_t>(in.meip_irq & 1U) << 11) |
               (static_cast<uint32_t>((in.seip_irq | mip_seip_sw) & 1U) << 9) |
               (static_cast<uint32_t>(in.mtip_irq & 1U) << 7) |
               (static_cast<uint32_t>(mip_stip & 1U) << 5) |
               (static_cast<uint32_t>(in.msip_irq & 1U) << 3) |
               (static_cast<uint32_t>(mip_ssip & 1U) << 1);
    }

    uint32_t eval_csr_rdata(const CSR_File_InTx& in) const {
        using namespace csr_spec;
        switch (in.csr_addr) {
            case CSR_FFLAGS:        return static_cast<uint32_t>(fflags & 0x1FU);
            case CSR_FRM:           return static_cast<uint32_t>(frm & 0x7U);
            case CSR_FCSR:          return (static_cast<uint32_t>(frm & 0x7U) << 5) | (fflags & 0x1FU);
            case CSR_SSTATUS:       return mstatus & SSTATUS_RMASK;
            case CSR_SIE:           return mie & mideleg;
            case CSR_STVEC:         return stvec;
            case CSR_SCOUNTEREN:    return scounteren;
            case CSR_SSCRATCH:      return sscratch;
            case CSR_SEPC:          return sepc;
            case CSR_SCAUSE:        return scause;
            case CSR_STVAL:         return stval;
            case CSR_SIP:           return calc_mip(in) & mideleg;
            case CSR_SATP:          return satp;
            case CSR_MSTATUS:       return mstatus;
            case CSR_MISA:          return MISA_VAL;
            case CSR_MEDELEG:       return medeleg;
            case CSR_MIDELEG:       return mideleg;
            case CSR_MIE:           return mie;
            case CSR_MTVEC:         return mtvec;
            case CSR_MCOUNTEREN:    return mcounteren;
            case CSR_MSTATUSH:      return 0U;
            case CSR_MSCRATCH:      return mscratch;
            case CSR_MEPC:          return mepc;
            case CSR_MCAUSE:        return mcause;
            case CSR_MTVAL:         return mtval;
            case CSR_MIP:           return calc_mip(in);
            case CSR_MCYCLE:        return static_cast<uint32_t>(mcycle & 0xFFFFFFFFULL);
            case CSR_MINSTRET:      return static_cast<uint32_t>(minstret & 0xFFFFFFFFULL);
            case CSR_MHPMCOUNTER3:  return static_cast<uint32_t>(mhpmcounter3 & 0xFFFFFFFFULL);
            case CSR_MHPMCOUNTER4:  return static_cast<uint32_t>(mhpmcounter4 & 0xFFFFFFFFULL);
            case CSR_MCYCLEH:       return static_cast<uint32_t>(mcycle >> 32);
            case CSR_MINSTRETH:     return static_cast<uint32_t>(minstret >> 32);
            case CSR_MHPMCOUNTER3H: return static_cast<uint32_t>(mhpmcounter3 >> 32);
            case CSR_MHPMCOUNTER4H: return static_cast<uint32_t>(mhpmcounter4 >> 32);
            case CSR_CYCLE:         return static_cast<uint32_t>(mcycle & 0xFFFFFFFFULL);
            case CSR_TIME:          return static_cast<uint32_t>(in.mtime_in & 0xFFFFFFFFULL);
            case CSR_INSTRET:       return static_cast<uint32_t>(minstret & 0xFFFFFFFFULL);
            case CSR_HPMCOUNTER3:   return static_cast<uint32_t>(mhpmcounter3 & 0xFFFFFFFFULL);
            case CSR_HPMCOUNTER4:   return static_cast<uint32_t>(mhpmcounter4 & 0xFFFFFFFFULL);
            case CSR_CYCLEH:        return static_cast<uint32_t>(mcycle >> 32);
            case CSR_TIMEH:         return static_cast<uint32_t>(in.mtime_in >> 32);
            case CSR_INSTRETH:      return static_cast<uint32_t>(minstret >> 32);
            case CSR_HPMCOUNTER3H:  return static_cast<uint32_t>(mhpmcounter3 >> 32);
            case CSR_HPMCOUNTER4H:  return static_cast<uint32_t>(mhpmcounter4 >> 32);
            case CSR_MVENDORID:     return 0U;
            case CSR_MARCHID:       return 0U;
            case CSR_MIMPID:        return 0x00000001U;
            case CSR_MHARTID:       return HART_ID;
            default:                return 0U;
        }
    }

    uint8_t eval_csr_illegal(const CSR_File_InTx& in, bool record_cov = false) {
        using namespace csr_spec;
        if (!in.csr_req) return 0;

        bool ill_unimpl = !is_implemented_csr(in.csr_addr);
        uint8_t min_priv = static_cast<uint8_t>((in.csr_addr >> 8) & 3U);
        bool ill_priv = (priv_mode < min_priv);
        bool ill_ro = (in.csr_we != 0) && (((in.csr_addr >> 10) & 3U) == 3U);
        bool tvm = ((mstatus >> 20) & 1U) != 0;
        bool ill_tvm = (in.csr_addr == CSR_SATP) && (priv_mode == PRIV_S) && tvm;
        bool ill_cntr = false;
        if (is_counter_shadow(in.csr_addr)) {
            uint8_t idx = static_cast<uint8_t>(in.csr_addr & 0x7U);
            bool m_en = ((mcounteren >> idx) & 1U) != 0;
            bool s_en = ((scounteren >> idx) & 1U) != 0;
            if (priv_mode == PRIV_S && !m_en) ill_cntr = true;
            if (priv_mode == PRIV_U && (!m_en || !s_en)) ill_cntr = true;
        }

        if (record_cov) {
            if (ill_unimpl) cov.hit("illegal/unimpl");
            if (ill_priv)   cov.hit("illegal/priv");
            if (ill_ro)     cov.hit("illegal/ro_write");
            if (ill_tvm)    cov.hit("illegal/tvm_satp");
            if (ill_cntr)   cov.hit("illegal/counteren");
        }
        return (ill_unimpl || ill_priv || ill_ro || ill_tvm || ill_cntr) ? 1 : 0;
    }

    CSR_File_OutTx eval_expected(const CSR_File_InTx& in, bool record_cov = false) {
        using namespace csr_spec;
        CSR_File_OutTx exp{};

        exp.csr_rdata   = eval_csr_rdata(in);
        exp.csr_illegal = eval_csr_illegal(in, record_cov);

        // Trap delegation & target PC
        uint32_t deleg_reg = in.trap_is_irq ? mideleg : medeleg;
        bool deleg = (priv_mode != PRIV_M) && (((deleg_reg >> (in.trap_cause & 0xFU)) & 1U) != 0);
        exp.trap_to_smode = deleg ? 1 : 0;

        uint32_t active_tvec = deleg ? stvec : mtvec;
        uint32_t base = active_tvec & ~3U;
        if (in.trap_is_irq && ((active_tvec & 3U) == 1U)) {
            exp.trap_target_pc = base + (static_cast<uint32_t>(in.trap_cause & 0xFU) << 2);
        } else {
            exp.trap_target_pc = base;
        }

        // Interrupt priority resolution (Priv v1.12 §3.1.9)
        uint32_t mip = calc_mip(in);
        bool m_mie = ((mstatus >> 3) & 1U) != 0;
        bool m_sie = ((mstatus >> 1) & 1U) != 0;
        bool m_global_ie = (priv_mode != PRIV_M) || m_mie;
        bool s_global_ie = (priv_mode == PRIV_U) || (priv_mode == PRIV_S && m_sie);

        uint32_t m_irqs = m_global_ie ? (mip & mie & ~mideleg) : 0U;
        uint32_t s_irqs = s_global_ie ? (mip & mie &  mideleg) : 0U;

        exp.irq_pending  = 0;
        exp.irq_cause    = 0;
        exp.irq_to_smode = 0;

        if (m_irqs != 0U) {
            exp.irq_pending  = 1;
            exp.irq_to_smode = 0;
            constexpr std::array<uint8_t, 6> M_PRIO = {11, 3, 7, 9, 1, 5};
            for (uint8_t c : M_PRIO) {
                if ((m_irqs >> c) & 1U) { exp.irq_cause = c; break; }
            }
            if (record_cov) cov.hit("irq/to_M");
        } else if (s_irqs != 0U) {
            exp.irq_pending  = 1;
            exp.irq_to_smode = 1;
            constexpr std::array<uint8_t, 3> S_PRIO = {9, 1, 5};
            for (uint8_t c : S_PRIO) {
                if ((s_irqs >> c) & 1U) { exp.irq_cause = c; break; }
            }
            if (record_cov) cov.hit("irq/to_S");
        }

        exp.mepc_out         = mepc;
        exp.sepc_out         = sepc;
        exp.frm_out          = frm & 7U;
        exp.priv_mode_out    = priv_mode & 3U;
        exp.satp_out         = satp;
        exp.mstatus_sum_out  = static_cast<uint8_t>((mstatus >> 18) & 1U);
        exp.mstatus_mxr_out  = static_cast<uint8_t>((mstatus >> 19) & 1U);
        exp.mstatus_tvm_out  = static_cast<uint8_t>((mstatus >> 20) & 1U);
        exp.mstatus_tw_out   = static_cast<uint8_t>((mstatus >> 21) & 1U);
        exp.mstatus_tsr_out  = static_cast<uint8_t>((mstatus >> 22) & 1U);
        exp.mstatus_mprv_out = static_cast<uint8_t>((mstatus >> 17) & 1U);
        exp.mstatus_mpp_out  = static_cast<uint8_t>((mstatus >> 11) & 3U);

        return exp;
    }

    void step_sync(const CSR_File_InTx& in) {
        using namespace csr_spec;

        // Pre-edge combinational values
        uint32_t old_rdata = eval_csr_rdata(in);
        uint8_t  illegal   = eval_csr_illegal(in, false);
        uint32_t new_val   = old_rdata;
        switch (in.csr_cmd & 3U) {
            case CSR_CMD_RW: new_val = in.csr_wdata; break;
            case CSR_CMD_RS: new_val = old_rdata | in.csr_wdata; break;
            case CSR_CMD_RC: new_val = old_rdata & ~in.csr_wdata; break;
            default:         new_val = old_rdata; break;
        }

        // Coverage for current privilege & command
        if (priv_mode == PRIV_M) cov.hit("priv/M");
        else if (priv_mode == PRIV_S) cov.hit("priv/S");
        else cov.hit("priv/U");

        if (in.csr_req) {
            if (in.csr_cmd == CSR_CMD_RW) cov.hit("cmd/RW");
            else if (in.csr_cmd == CSR_CMD_RS) cov.hit("cmd/RS");
            else if (in.csr_cmd == CSR_CMD_RC) cov.hit("cmd/RC");
            else cov.hit("cmd/NONE");
        }

        // 1. 64-bit Performance Counter increments (before CSR write override)
        if ((mcycle & 0xFFFFFFFFULL) == 0xFFFFFFFFULL) cov.hit("counter/mcycle_rollover");
        mcycle += 1ULL;

        if (in.instret_inc) {
            if ((minstret & 0xFFFFFFFFULL) == 0xFFFFFFFFULL) cov.hit("counter/minstret_rollover");
            minstret += 1ULL;
        }
        if (in.l1i_miss_inc) {
            if ((mhpmcounter3 & 0xFFFFFFFFULL) == 0xFFFFFFFFULL) cov.hit("counter/hpm3_rollover");
            mhpmcounter3 += 1ULL;
        }
        if (in.l1d_miss_inc) {
            if ((mhpmcounter4 & 0xFFFFFFFFULL) == 0xFFFFFFFFULL) cov.hit("counter/hpm4_rollover");
            mhpmcounter4 += 1ULL;
        }

        bool csr_will_write = (!in.trap_valid && !in.mret_valid && !in.sret_valid &&
                               in.csr_commit && in.csr_we && !illegal);

        // 2. FPU flag accumulation (unless overridden by committing CSR write to fflags/fcsr)
        bool csr_overrides_fflags = csr_will_write &&
            (in.csr_addr == CSR_FFLAGS || in.csr_addr == CSR_FCSR);
        if (in.fpu_fflags_we) {
            if (csr_overrides_fflags) {
                cov.hit("fpu/csr_override_fflags");
            } else {
                fflags = static_cast<uint8_t>((fflags | in.fpu_fflags_in) & 0x1FU);
                cov.hit("fpu/fflags_accum");
            }
        }

        // 3. State update priority: trap_valid > mret_valid > sret_valid > csr_commit
        if (in.trap_valid) {
            if (in.mret_valid || in.sret_valid || in.csr_commit) cov.hit("prio/trap_over_mret");
            uint32_t deleg_reg = in.trap_is_irq ? mideleg : medeleg;
            bool to_s = (priv_mode != PRIV_M) && (((deleg_reg >> (in.trap_cause & 0xFU)) & 1U) != 0);
            uint32_t tvec = to_s ? stvec : mtvec;
            bool vec = (in.trap_is_irq && ((tvec & 3U) == 1U));
            if (to_s) cov.hit(vec ? "trap/to_S_vectored" : "trap/to_S_direct");
            else      cov.hit(vec ? "trap/to_M_vectored" : "trap/to_M_direct");

            if (to_s) {
                sepc   = in.trap_pc & ~3U;
                scause = (static_cast<uint32_t>(in.trap_is_irq & 1U) << 31) | (in.trap_cause & 0xFU);
                stval  = in.trap_tval;
                uint32_t sie = (mstatus >> 1) & 1U;
                mstatus = (mstatus & ~((1U << 8) | (1U << 5) | (1U << 1))) |
                          (static_cast<uint32_t>(priv_mode & 1U) << 8) |
                          (sie << 5);
                priv_mode = PRIV_S;
            } else {
                mepc   = in.trap_pc & ~3U;
                mcause = (static_cast<uint32_t>(in.trap_is_irq & 1U) << 31) | (in.trap_cause & 0xFU);
                mtval  = in.trap_tval;
                uint32_t mie_bit = (mstatus >> 3) & 1U;
                mstatus = (mstatus & ~((3U << 11) | (1U << 7) | (1U << 3))) |
                          (static_cast<uint32_t>(priv_mode & 3U) << 11) |
                          (mie_bit << 7);
                priv_mode = PRIV_M;
            }
            mstatus = normalize_mstatus(mstatus);
        } else if (in.mret_valid) {
            if (in.sret_valid || in.csr_commit) cov.hit("prio/mret_over_sret");
            cov.hit("ret/mret");
            uint8_t prev_mpp = static_cast<uint8_t>((mstatus >> 11) & 3U);
            uint32_t mpie    = (mstatus >> 7) & 1U;
            priv_mode = prev_mpp;
            mstatus = (mstatus & ~((3U << 11) | (1U << 7) | (1U << 3))) |
                      (1U << 7) |
                      (mpie << 3);
            if (prev_mpp != PRIV_M) {
                mstatus &= ~(1U << 17);  // Clear MPRV if previous MPP != M
            }
            mstatus = normalize_mstatus(mstatus);
        } else if (in.sret_valid) {
            if (in.csr_commit) cov.hit("prio/sret_over_csr");
            cov.hit("ret/sret");
            uint8_t prev_spp = static_cast<uint8_t>((mstatus >> 8) & 1U);
            uint32_t spie    = (mstatus >> 5) & 1U;
            priv_mode = prev_spp;  // {0, SPP}
            mstatus = (mstatus & ~((1U << 17) | (1U << 8) | (1U << 5) | (1U << 1))) |
                      (1U << 5) |
                      (spie << 1);
            mstatus = normalize_mstatus(mstatus);
        } else if (csr_will_write) {
            switch (in.csr_addr) {
                case CSR_FFLAGS:
                    fflags = static_cast<uint8_t>(new_val & 0x1FU);
                    break;
                case CSR_FRM:
                    frm = static_cast<uint8_t>(new_val & 0x7U);
                    break;
                case CSR_FCSR:
                    fflags = static_cast<uint8_t>(new_val & 0x1FU);
                    frm    = static_cast<uint8_t>((new_val >> 5) & 0x7U);
                    break;
                case CSR_SSTATUS:
                    mstatus = normalize_mstatus((mstatus & ~SSTATUS_WMASK) | (new_val & SSTATUS_WMASK));
                    break;
                case CSR_SIE: {
                    uint32_t mask = mideleg & MIE_MASK;
                    mie = (mie & ~mask) | (new_val & mask);
                    break;
                }
                case CSR_STVEC:
                    stvec = (new_val & ~3U) | (((new_val & 3U) == 1U) ? 1U : 0U);
                    break;
                case CSR_SCOUNTEREN:
                    scounteren = new_val & COUNTEREN_MASK;
                    break;
                case CSR_SSCRATCH:
                    sscratch = new_val;
                    break;
                case CSR_SEPC:
                    sepc = new_val & ~3U;
                    break;
                case CSR_SCAUSE:
                    scause = new_val;
                    break;
                case CSR_STVAL:
                    stval = new_val;
                    break;
                case CSR_SIP:
                    if ((mideleg >> 1) & 1U) {
                        mip_ssip = static_cast<uint8_t>((new_val >> 1) & 1U);
                    }
                    break;
                case CSR_SATP:
                    satp = new_val;
                    break;
                case CSR_MSTATUS:
                    mstatus = normalize_mstatus(new_val);
                    break;
                case CSR_MISA:
                case CSR_MSTATUSH:
                    // Writes silently ignored
                    break;
                case CSR_MEDELEG:
                    medeleg = new_val & MEDELEG_MASK;
                    break;
                case CSR_MIDELEG:
                    mideleg = new_val & MIDELEG_MASK;
                    break;
                case CSR_MIE:
                    mie = new_val & MIE_MASK;
                    break;
                case CSR_MTVEC:
                    mtvec = (new_val & ~3U) | (((new_val & 3U) == 1U) ? 1U : 0U);
                    break;
                case CSR_MCOUNTEREN:
                    mcounteren = new_val & COUNTEREN_MASK;
                    break;
                case CSR_MSCRATCH:
                    mscratch = new_val;
                    break;
                case CSR_MEPC:
                    mepc = new_val & ~3U;
                    break;
                case CSR_MCAUSE:
                    mcause = new_val;
                    break;
                case CSR_MTVAL:
                    mtval = new_val;
                    break;
                case CSR_MIP:
                    mip_ssip    = static_cast<uint8_t>((new_val >> 1) & 1U);
                    mip_stip    = static_cast<uint8_t>((new_val >> 5) & 1U);
                    mip_seip_sw = static_cast<uint8_t>((new_val >> 9) & 1U);
                    break;
                case CSR_MCYCLE:
                    mcycle = (mcycle & 0xFFFFFFFF00000000ULL) | new_val;
                    break;
                case CSR_MCYCLEH:
                    mcycle = (mcycle & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(new_val) << 32);
                    break;
                case CSR_MINSTRET:
                    minstret = (minstret & 0xFFFFFFFF00000000ULL) | new_val;
                    break;
                case CSR_MINSTRETH:
                    minstret = (minstret & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(new_val) << 32);
                    break;
                case CSR_MHPMCOUNTER3:
                    mhpmcounter3 = (mhpmcounter3 & 0xFFFFFFFF00000000ULL) | new_val;
                    break;
                case CSR_MHPMCOUNTER3H:
                    mhpmcounter3 = (mhpmcounter3 & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(new_val) << 32);
                    break;
                case CSR_MHPMCOUNTER4:
                    mhpmcounter4 = (mhpmcounter4 & 0xFFFFFFFF00000000ULL) | new_val;
                    break;
                case CSR_MHPMCOUNTER4H:
                    mhpmcounter4 = (mhpmcounter4 & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(new_val) << 32);
                    break;
                default:
                    break;
            }
        }
    }

    std::string compare_outputs(const CSR_File_InTx& in, const CSR_File_OutTx& got, const CSR_File_OutTx& exp) {
        std::ostringstream diff;
        auto chk32 = [&](const char* name, uint32_t g, uint32_t e) {
            if (g != e) diff << " " << name << "(exp=" << dv::fmt_hex32(e) << " got=" << dv::fmt_hex32(g) << ")";
        };
        auto chk8 = [&](const char* name, uint8_t g, uint8_t e) {
            if (g != e) diff << " " << name << "(exp=" << static_cast<int>(e) << " got=" << static_cast<int>(g) << ")";
        };

        chk32("csr_rdata",      got.csr_rdata,        exp.csr_rdata);
        chk8 ("csr_illegal",    got.csr_illegal,      exp.csr_illegal);
        chk32("trap_target_pc", got.trap_target_pc,   exp.trap_target_pc);
        chk8 ("trap_to_smode",  got.trap_to_smode,    exp.trap_to_smode);
        chk32("mepc_out",       got.mepc_out,         exp.mepc_out);
        chk32("sepc_out",       got.sepc_out,         exp.sepc_out);
        chk8 ("irq_pending",    got.irq_pending,      exp.irq_pending);
        chk8 ("irq_cause",      got.irq_cause,        exp.irq_cause);
        chk8 ("irq_to_smode",   got.irq_to_smode,     exp.irq_to_smode);
        chk8 ("frm_out",        got.frm_out,          exp.frm_out);
        chk8 ("priv_mode_out",  got.priv_mode_out,    exp.priv_mode_out);
        chk32("satp_out",       got.satp_out,         exp.satp_out);
        chk8 ("sum",            got.mstatus_sum_out,  exp.mstatus_sum_out);
        chk8 ("mxr",            got.mstatus_mxr_out,  exp.mstatus_mxr_out);
        chk8 ("tvm",            got.mstatus_tvm_out,  exp.mstatus_tvm_out);
        chk8 ("tw",             got.mstatus_tw_out,   exp.mstatus_tw_out);
        chk8 ("tsr",            got.mstatus_tsr_out,  exp.mstatus_tsr_out);
        chk8 ("mprv",           got.mstatus_mprv_out, exp.mstatus_mprv_out);
        chk8 ("mpp",            got.mstatus_mpp_out,  exp.mstatus_mpp_out);

        std::string ds = diff.str();
        if (ds.empty()) return "PASS";

        std::cerr << "[FAIL] Cycle=" << got.complete_cycle
                  << " SEQ#" << got.seq_id
                  << " addr=" << dv::fmt_hex(in.csr_addr, 3)
                  << " req=" << static_cast<int>(in.csr_req)
                  << " we=" << static_cast<int>(in.csr_we)
                  << " cmd=" << static_cast<int>(in.csr_cmd)
                  << " wdata=" << dv::fmt_hex32(in.csr_wdata)
                  << " commit=" << static_cast<int>(in.csr_commit)
                  << " trap=" << static_cast<int>(in.trap_valid)
                  << " mret=" << static_cast<int>(in.mret_valid)
                  << " sret=" << static_cast<int>(in.sret_valid)
                  << " |" << ds << "\n";
        return "FAIL [" + ds.substr(1) + "]";
    }

    // Monitor callbacks (for dv::SingleCycleMonitor)
    void on_reset() {
        pending_in.clear();
        reset_state();
        cov.hit("reset/sync");
    }

    void write_input(const CSR_File_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    std::string write_output(const CSR_File_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id=" << out_tx.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const CSR_File_InTx in_tx = it->second;
        pending_in.erase(it);
        total_checked++;

        CSR_File_OutTx exp = eval_expected(in_tx, true);
        std::string verdict = compare_outputs(in_tx, out_tx, exp);
        if (verdict == "PASS") {
            pass_count++;
        } else {
            fail_count++;
        }

        // Advance golden model synchronous state for the upcoming posedge clk
        step_sync(in_tx);
        return verdict;
    }

    std::string check_idle(const CSR_File_InTx& in_tx, const CSR_File_OutTx& out_tx, uint64_t /*cycle_num*/) {
        CSR_File_OutTx exp = eval_expected(in_tx, false);
        std::string verdict = compare_outputs(in_tx, out_tx, exp);
        if (verdict != "PASS") {
            total_checked++;
            fail_count++;
        }
        // Advance golden model synchronous state (mcycle still increments on idle cycles)
        step_sync(in_tx);
        return (verdict == "PASS") ? "IDLE" : verdict;
    }
};

// ============================================================================
// 4. PASSIVE PIN ADAPTER (Strictly const VCSR_File_dv* ONLY)
// ============================================================================
struct CSR_File_PinAdapter {
    static bool is_reset(const VCSR_File_dv* d) {
        return (d->reset & 1U) != 0U;
    }

    static bool is_req_active(const VCSR_File_dv* d) {
        return (d->csr_req || d->csr_commit || d->trap_valid || d->mret_valid || d->sret_valid ||
                d->fpu_fflags_we || d->instret_inc || d->l1i_miss_inc || d->l1d_miss_inc ||
                d->msip_irq || d->mtip_irq || d->meip_irq || d->seip_irq);
    }

    static CSR_File_InTx sample_in(const VCSR_File_dv* d) {
        CSR_File_InTx in{};
        in.assert_reset  = (d->reset & 1U) != 0U;
        in.csr_addr      = static_cast<uint16_t>(d->csr_addr & 0xFFFU);
        in.csr_req       = static_cast<uint8_t>(d->csr_req & 1U);
        in.csr_we        = static_cast<uint8_t>(d->csr_we & 1U);
        in.csr_cmd       = static_cast<uint8_t>(d->csr_cmd & 3U);
        in.csr_wdata     = d->csr_wdata;
        in.csr_commit    = static_cast<uint8_t>(d->csr_commit & 1U);
        in.trap_valid    = static_cast<uint8_t>(d->trap_valid & 1U);
        in.trap_is_irq   = static_cast<uint8_t>(d->trap_is_irq & 1U);
        in.trap_cause    = static_cast<uint8_t>(d->trap_cause & 0xFU);
        in.trap_pc       = d->trap_pc;
        in.trap_tval     = d->trap_tval;
        in.mret_valid    = static_cast<uint8_t>(d->mret_valid & 1U);
        in.sret_valid    = static_cast<uint8_t>(d->sret_valid & 1U);
        in.msip_irq      = static_cast<uint8_t>(d->msip_irq & 1U);
        in.mtip_irq      = static_cast<uint8_t>(d->mtip_irq & 1U);
        in.meip_irq      = static_cast<uint8_t>(d->meip_irq & 1U);
        in.seip_irq      = static_cast<uint8_t>(d->seip_irq & 1U);
        in.fpu_fflags_we = static_cast<uint8_t>(d->fpu_fflags_we & 1U);
        in.fpu_fflags_in = static_cast<uint8_t>(d->fpu_fflags_in & 0x1FU);
        in.instret_inc   = static_cast<uint8_t>(d->instret_inc & 1U);
        in.l1i_miss_inc  = static_cast<uint8_t>(d->l1i_miss_inc & 1U);
        in.l1d_miss_inc  = static_cast<uint8_t>(d->l1d_miss_inc & 1U);
        in.mtime_in      = d->mtime_in;
        return in;
    }

    static CSR_File_OutTx sample_out(const VCSR_File_dv* d) {
        CSR_File_OutTx out{};
        out.csr_rdata        = d->csr_rdata;
        out.csr_illegal      = static_cast<uint8_t>(d->csr_illegal & 1U);
        out.trap_target_pc   = d->trap_target_pc;
        out.trap_to_smode    = static_cast<uint8_t>(d->trap_to_smode & 1U);
        out.mepc_out         = d->mepc_out;
        out.sepc_out         = d->sepc_out;
        out.irq_pending      = static_cast<uint8_t>(d->irq_pending & 1U);
        out.irq_cause        = static_cast<uint8_t>(d->irq_cause & 0xFU);
        out.irq_to_smode     = static_cast<uint8_t>(d->irq_to_smode & 1U);
        out.frm_out          = static_cast<uint8_t>(d->frm_out & 7U);
        out.priv_mode_out    = static_cast<uint8_t>(d->priv_mode_out & 3U);
        out.satp_out         = d->satp_out;
        out.mstatus_sum_out  = static_cast<uint8_t>(d->mstatus_sum_out & 1U);
        out.mstatus_mxr_out  = static_cast<uint8_t>(d->mstatus_mxr_out & 1U);
        out.mstatus_tvm_out  = static_cast<uint8_t>(d->mstatus_tvm_out & 1U);
        out.mstatus_tw_out   = static_cast<uint8_t>(d->mstatus_tw_out & 1U);
        out.mstatus_tsr_out  = static_cast<uint8_t>(d->mstatus_tsr_out & 1U);
        out.mstatus_mprv_out = static_cast<uint8_t>(d->mstatus_mprv_out & 1U);
        out.mstatus_mpp_out  = static_cast<uint8_t>(d->mstatus_mpp_out & 3U);
        return out;
    }
};

using CSR_File_Monitor = dv::SingleCycleMonitor<
    VCSR_File_dv, CSR_File_InTx, CSR_File_OutTx, CSR_File_PinAdapter>;

// ============================================================================
// Aligned Trace Column Formatter
// ============================================================================
static std::string format_trace_cols(const CSR_File_InTx& in, const CSR_File_OutTx& out, bool is_reset) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(in.seq_id, is_reset) << "|";
    if (is_reset) {
        oss << "  -  |   -   |  - |     -      |     -      |  -  |  -  |";
    } else {
        oss << "  " << csr_spec::priv_name(out.priv_mode_out) << "  |";
        if (in.csr_req) {
            oss << " " << dv::fmt_hex(in.csr_addr, 3) << " |"
                << " " << csr_spec::cmd_name(in.csr_cmd) << " |"
                << " " << (in.csr_we ? dv::fmt_hex32(in.csr_wdata) : "    -     ") << " |"
                << " " << dv::fmt_hex32(out.csr_rdata) << " |"
                << "  " << (out.csr_illegal ? "1" : "0") << "  |";
        } else {
            oss << "   -   |  - |     -      |     -      |  -  |";
        }
        if (out.irq_pending) {
            oss << " " << (out.irq_to_smode ? "S" : "M") << ":" << std::setw(2) << std::setfill('0')
                << static_cast<int>(out.irq_cause) << "|";
        } else {
            oss << "  -  |";
        }
    }
    return oss.str();
}

// ============================================================================
// Main Simulation Entry Point
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../CSR_File.trace");
    dv::SimContext<VCSR_File_dv> sim(opt.vcd_trace, "CSR_File_waveform.vcd");

    CSR_File_Generator gen;
    gen.generate(opt.seed, opt.len);
    CSR_File_Driver  drv;
    CSR_File_Monitor mon(sim.dut.get());
    CSR_File_Checker chk;
    dv::CycleTraceLogger log;

    // Exact column widths:
    //  Cycle(12) | SeqID(10) |Priv(5)| Addr(7)|Cmd(4)|  WData(12) |  RData(12) |Ill(5)|IRQ(5)| Event & Verdict
    const std::string hdr = "   Cycle    |  SeqID   |Priv |  Addr |Cmd |   WData    |   RData    | Ill | IRQ | Event & Verdict";
    const std::string sep = "------------+----------+-----+-------+----+------------+------------+-----+-----+---------------------------";
    if (!log.open(opt.trace_file_path, "CSR_File", opt.seed, hdr, sep, 108, 10)) return 1;

    // Initial synchronous reset (3 cycles)
    for (int r = 0; r < 3; ++r) {
        CSR_File_InTx rtx = CSR_File_Generator::make_reset("INIT_RESET");
        drv.drive(sim.dut.get(), rtx);
        sim.eval();
        CSR_File_InTx  mon_in{};
        CSR_File_OutTx mon_out{};
        std::string verdict;
        mon.sample(sim.cycle, chk, mon_in, mon_out, verdict);
        log.log_row(sim.cycle, true, "RESET", format_trace_cols(mon_in, mon_out, true), "DUT Reset asserted");
        sim.tick();
    }

    // Main stimulus loop
    while (gen.has_next()) {
        CSR_File_InTx tx = gen.next();
        drv.drive(sim.dut.get(), tx);
        sim.eval();

        CSR_File_InTx  mon_in{};
        CSR_File_OutTx mon_out{};
        std::string verdict;
        mon.sample(sim.cycle, chk, mon_in, mon_out, verdict);

        bool is_rst  = CSR_File_PinAdapter::is_reset(sim.dut.get());
        bool is_idle = (!is_rst && mon_in.seq_id == 0 && verdict == "IDLE");
        std::string cols = format_trace_cols(mon_in, mon_out, is_rst);

        if (is_rst) {
            log.log_row(sim.cycle, true, "RESET", cols, "DUT Reset asserted");
        } else if (is_idle) {
            log.log_row(sim.cycle, true, "IDLE", cols, "IDLE");
        } else {
            std::ostringstream ev;
            if (mon_in.trap_valid)      ev << "TRAP(" << (mon_in.trap_is_irq ? "IRQ" : "EXC") << ":" << static_cast<int>(mon_in.trap_cause) << ") ";
            else if (mon_in.mret_valid) ev << "MRET ";
            else if (mon_in.sret_valid) ev << "SRET ";
            else if (mon_in.csr_req)    ev << (mon_in.csr_commit && mon_in.csr_we ? "CSR_WR " : "CSR_RD ");
            else                        ev << "EVENT ";
            ev << "-> " << dv::CycleTraceLogger::strip_pass_details(verdict);
            log.log_row(sim.cycle, false, "", cols, ev.str());
        }

        sim.tick();
    }

    // Final idle drain cycle to observe last synchronous commit
    {
        CSR_File_InTx idle = CSR_File_Generator::make_idle(0, "FINAL_IDLE");
        drv.drive(sim.dut.get(), idle);
        sim.eval();
        CSR_File_InTx  mon_in{};
        CSR_File_OutTx mon_out{};
        std::string verdict;
        mon.sample(sim.cycle, chk, mon_in, mon_out, verdict);
        log.log_row(sim.cycle, true, "IDLE", format_trace_cols(mon_in, mon_out, false),
                    (verdict == "IDLE") ? "IDLE" : verdict);
        sim.tick();
    }

    std::ostringstream cov_str;
    cov_str << "Coverage=" << chk.cov.covered_bins() << "/" << chk.cov.total_bins() << " bins";
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, cov_str.str());

    chk.cov.write_json(opt.cov_out_path, "CSR_File", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary("CSR_File", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Top_Level/CSR_File/CSR_File.trace",
                         {{"Functional Coverage", cov_str.str()}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
