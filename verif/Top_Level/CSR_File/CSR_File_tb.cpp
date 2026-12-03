// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: CSR_File (Top_Level)
// Location: verif/Top_Level/CSR_File/CSR_File_tb.cpp
// Generated strictly from RTL Documentation (docs/rtl_docs_db/Top_Level/CSR_File.json)
//
// Architecture:
//   1. CSR_File_Generator  : Generates directed & constrained-random input sequences
//   2. CSR_File_Driver     : Assigns Sequence ID (seq_id) & drives DUT inputs
//   3. CSR_File_InMonitor  : Passive pin observer (const VCSR_File_dv*) -> .trace & Checker
//   4. CSR_File_OutMonitor : Passive pin observer (const VCSR_File_dv*) -> .trace & Checker
//   5. CSR_File_Checker    : Spec-derived Golden Reference Model verifying all outputs
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "VCSR_File_dv.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// ============================================================================
// Documented Architectural Constants (from docs/rtl_docs_db/Top_Level/CSR_File.json)
// ============================================================================
namespace csr_spec {
    static constexpr uint32_t HART_ID        = 0x00000000u;

    static constexpr uint8_t  PRIV_U         = 0x0u;
    static constexpr uint8_t  PRIV_S         = 0x1u;
    static constexpr uint8_t  PRIV_M         = 0x3u;

    static constexpr uint8_t  CSR_CMD_NONE   = 0x0u;
    static constexpr uint8_t  CSR_CMD_RW     = 0x1u;
    static constexpr uint8_t  CSR_CMD_RS     = 0x2u;
    static constexpr uint8_t  CSR_CMD_RC     = 0x3u;

    static constexpr uint32_t MISA_VAL       = 0x40141128u;
    static constexpr uint32_t MEDELEG_MASK   = 0x0000B3FFu;
    static constexpr uint32_t MIDELEG_MASK   = 0x00000222u;
    static constexpr uint32_t MIE_MASK       = 0x00000AAAu;
    static constexpr uint32_t COUNTEREN_MASK = 0x0000001Fu;
    static constexpr uint32_t SSTATUS_RMASK  = 0x800C6122u;
    static constexpr uint32_t SSTATUS_WMASK  = 0x000C6122u;

    // Implemented CSR Addresses
    static constexpr uint16_t CSR_FFLAGS        = 0x001u;
    static constexpr uint16_t CSR_FRM           = 0x002u;
    static constexpr uint16_t CSR_FCSR          = 0x003u;

    static constexpr uint16_t CSR_SSTATUS       = 0x100u;
    static constexpr uint16_t CSR_SIE           = 0x104u;
    static constexpr uint16_t CSR_STVEC         = 0x105u;
    static constexpr uint16_t CSR_SCOUNTEREN    = 0x106u;
    static constexpr uint16_t CSR_SSCRATCH      = 0x140u;
    static constexpr uint16_t CSR_SEPC          = 0x141u;
    static constexpr uint16_t CSR_SCAUSE        = 0x142u;
    static constexpr uint16_t CSR_STVAL         = 0x143u;
    static constexpr uint16_t CSR_SIP           = 0x144u;
    static constexpr uint16_t CSR_SATP          = 0x180u;

    static constexpr uint16_t CSR_MSTATUS       = 0x300u;
    static constexpr uint16_t CSR_MISA          = 0x301u;
    static constexpr uint16_t CSR_MEDELEG       = 0x302u;
    static constexpr uint16_t CSR_MIDELEG       = 0x303u;
    static constexpr uint16_t CSR_MIE           = 0x304u;
    static constexpr uint16_t CSR_MTVEC         = 0x305u;
    static constexpr uint16_t CSR_MCOUNTEREN    = 0x306u;
    static constexpr uint16_t CSR_MSTATUSH      = 0x310u;
    static constexpr uint16_t CSR_MSCRATCH      = 0x340u;
    static constexpr uint16_t CSR_MEPC          = 0x341u;
    static constexpr uint16_t CSR_MCAUSE        = 0x342u;
    static constexpr uint16_t CSR_MTVAL         = 0x343u;
    static constexpr uint16_t CSR_MIP           = 0x344u;

    static constexpr uint16_t CSR_MCYCLE        = 0xB00u;
    static constexpr uint16_t CSR_MINSTRET      = 0xB02u;
    static constexpr uint16_t CSR_MHPMCOUNTER3  = 0xB03u;
    static constexpr uint16_t CSR_MHPMCOUNTER4  = 0xB04u;
    static constexpr uint16_t CSR_MCYCLEH       = 0xB80u;
    static constexpr uint16_t CSR_MINSTRETH     = 0xB82u;
    static constexpr uint16_t CSR_MHPMCOUNTER3H = 0xB83u;
    static constexpr uint16_t CSR_MHPMCOUNTER4H = 0xB84u;

    static constexpr uint16_t CSR_CYCLE         = 0xC00u;
    static constexpr uint16_t CSR_TIME          = 0xC01u;
    static constexpr uint16_t CSR_INSTRET       = 0xC02u;
    static constexpr uint16_t CSR_HPMCOUNTER3   = 0xC03u;
    static constexpr uint16_t CSR_HPMCOUNTER4   = 0xC04u;
    static constexpr uint16_t CSR_CYCLEH        = 0xC80u;
    static constexpr uint16_t CSR_TIMEH         = 0xC81u;
    static constexpr uint16_t CSR_INSTRETH      = 0xC82u;
    static constexpr uint16_t CSR_HPMCOUNTER3H  = 0xC83u;
    static constexpr uint16_t CSR_HPMCOUNTER4H  = 0xC84u;

    static constexpr uint16_t CSR_MVENDORID     = 0xF11u;
    static constexpr uint16_t CSR_MARCHID       = 0xF12u;
    static constexpr uint16_t CSR_MIMPID        = 0xF13u;
    static constexpr uint16_t CSR_MHARTID       = 0xF14u;

    static constexpr std::array<uint16_t, 48> ALL_CSRS = {
        CSR_FFLAGS, CSR_FRM, CSR_FCSR,
        CSR_SSTATUS, CSR_SIE, CSR_STVEC, CSR_SCOUNTEREN,
        CSR_SSCRATCH, CSR_SEPC, CSR_SCAUSE, CSR_STVAL, CSR_SIP, CSR_SATP,
        CSR_MSTATUS, CSR_MISA, CSR_MEDELEG, CSR_MIDELEG, CSR_MIE,
        CSR_MTVEC, CSR_MCOUNTEREN, CSR_MSTATUSH,
        CSR_MSCRATCH, CSR_MEPC, CSR_MCAUSE, CSR_MTVAL, CSR_MIP,
        CSR_MCYCLE, CSR_MINSTRET, CSR_MHPMCOUNTER3, CSR_MHPMCOUNTER4,
        CSR_MCYCLEH, CSR_MINSTRETH, CSR_MHPMCOUNTER3H, CSR_MHPMCOUNTER4H,
        CSR_CYCLE, CSR_TIME, CSR_INSTRET, CSR_HPMCOUNTER3, CSR_HPMCOUNTER4,
        CSR_CYCLEH, CSR_TIMEH, CSR_INSTRETH, CSR_HPMCOUNTER3H, CSR_HPMCOUNTER4H,
        CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID
    };

    static inline bool is_implemented_csr(uint16_t addr) {
        for (uint16_t c : ALL_CSRS) {
            if (c == addr) return true;
        }
        return false;
    }

    static inline bool is_unpriv_counter_shadow(uint16_t addr) {
        return (addr >= 0xC00u && addr <= 0xC04u) || (addr >= 0xC80u && addr <= 0xC84u);
    }

    static inline const char* priv_str(uint8_t p) {
        switch (p & 3u) {
            case PRIV_U: return "U";
            case PRIV_S: return "S";
            case PRIV_M: return "M";
            default:     return "?";
        }
    }
} // namespace csr_spec

// ============================================================================
// Transaction Structs
// ============================================================================
struct CSR_File_InTx {
    uint64_t seq_id = 0;
    uint64_t start_cycle = 0;
    uint8_t  reset = 0;
    uint16_t csr_addr = 0;
    uint8_t  csr_req = 0;
    uint8_t  csr_we = 0;
    uint8_t  csr_cmd = 0;
    uint32_t csr_wdata = 0;
    uint8_t  csr_commit = 0;
    uint8_t  trap_valid = 0;
    uint8_t  trap_is_irq = 0;
    uint8_t  trap_cause = 0;
    uint32_t trap_pc = 0;
    uint32_t trap_tval = 0;
    uint8_t  mret_valid = 0;
    uint8_t  sret_valid = 0;
    uint8_t  msip_irq = 0;
    uint8_t  mtip_irq = 0;
    uint8_t  meip_irq = 0;
    uint8_t  seip_irq = 0;
    uint8_t  fpu_fflags_we = 0;
    uint8_t  fpu_fflags_in = 0;
    uint8_t  instret_inc = 0;
    uint8_t  l1i_miss_inc = 0;
    uint8_t  l1d_miss_inc = 0;
    uint64_t mtime_in = 0;
};

struct CSR_File_OutTx {
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 1;
    // Pre-edge combinational & current-state outputs
    uint32_t csr_rdata = 0;
    uint8_t  csr_illegal = 0;
    uint32_t trap_target_pc = 0;
    uint8_t  trap_to_smode = 0;
    uint8_t  irq_pending = 0;
    uint8_t  irq_cause = 0;
    uint8_t  irq_to_smode = 0;
    uint8_t  pre_priv_mode = 0;
    // Post-edge registered state outputs
    uint32_t mepc_out = 0;
    uint32_t sepc_out = 0;
    uint8_t  frm_out = 0;
    uint8_t  priv_mode_out = 0;
    uint32_t satp_out = 0;
    uint8_t  mstatus_sum_out = 0;
    uint8_t  mstatus_mxr_out = 0;
    uint8_t  mstatus_tvm_out = 0;
    uint8_t  mstatus_tw_out = 0;
    uint8_t  mstatus_tsr_out = 0;
    uint8_t  mstatus_mprv_out = 0;
    uint8_t  mstatus_mpp_out = 0;
};

// ============================================================================
// Cycle-Collapsed Trace Logger (Strict Column Alignment)
// ============================================================================
class CSR_File_TraceLogger {
public:
    std::ofstream ofs;
    bool open_ok = false;

    // Collapsed run state for consecutive RESET/IDLE cycles
    bool     has_pending_run = false;
    uint64_t run_start_cycle = 0;
    uint64_t run_end_cycle   = 0;
    std::string run_seq_tag;
    std::string run_priv_tag;
    std::string run_event_base;

    void open(const std::string& path, uint32_t seed) {
        ofs.open(path);
        open_ok = ofs.is_open();
        if (!open_ok) return;
        ofs << "================================================================================================================================\n";
        ofs << " Black-Box Verilator Cycle-Collapsed Trace: CSR_File (Top_Level)\n";
        ofs << " Spec Source : docs/rtl_docs_db/Top_Level/CSR_File.json\n";
        ofs << " Testbench   : verif/Top_Level/CSR_File/CSR_File_tb.cpp\n";
        ofs << " Seed        : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
            << std::dec << std::nouppercase << " (" << seed << ")\n";
        ofs << "================================================================================================================================\n";
        // Exact column widths:
        // Cycle(11) | SeqID(10) | Priv(6) | CSR Op(14) | WData(12) | RData(12) | Ill(5) | Trap/Ret(14) | IRQ(10) | Event & Verdict
        ofs << "   Cycle   |  SeqID   | Priv |    CSR Op    |   WData    |   RData    | Ill |   Trap/Ret   |   IRQ    | Event & Verdict\n";
        ofs << "-----------+----------+------+--------------+------------+------------+-----+--------------+----------+--------------------------------\n";
    }

    static std::string fmt_hex32(uint32_t v) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "0x%08X", v);
        return std::string(buf);
    }

    void flush_run() {
        if (!has_pending_run || !open_ok) return;
        char cyc_buf[16];
        uint64_t count = (run_end_cycle - run_start_cycle) + 1;
        if (run_start_cycle == run_end_cycle) {
            std::snprintf(cyc_buf, sizeof(cyc_buf), "%9llu", static_cast<unsigned long long>(run_start_cycle));
        } else {
            std::snprintf(cyc_buf, sizeof(cyc_buf), "%llu..%llu",
                          static_cast<unsigned long long>(run_start_cycle),
                          static_cast<unsigned long long>(run_end_cycle));
        }
        char line[256];
        std::snprintf(line, sizeof(line),
                      " %9s | %8s |  %2s  | %-12s | %-10s | %-10s |  %1s  | %-12s | %-8s | %s (%lluc)\n",
                      cyc_buf, run_seq_tag.c_str(), run_priv_tag.c_str(),
                      "-", "-", "-", "-", "-", "-",
                      run_event_base.c_str(), static_cast<unsigned long long>(count));
        ofs << line;
        has_pending_run = false;
    }

    void log_reset_cycle(uint64_t cycle, uint8_t post_priv, bool ok, const std::string& err) {
        if (!open_ok) return;
        if (!ok) {
            flush_run();
            char cyc_buf[16];
            std::snprintf(cyc_buf, sizeof(cyc_buf), "%9llu", static_cast<unsigned long long>(cycle));
            char line[256];
            std::snprintf(line, sizeof(line),
                          " %9s | %8s |  %2s  | %-12s | %-10s | %-10s |  %1s  | %-12s | %-8s | FAIL %s\n",
                          cyc_buf, "RESET", csr_spec::priv_str(post_priv),
                          "-", "-", "-", "-", "-", "-", err.c_str());
            ofs << line;
            return;
        }
        std::string ptag = csr_spec::priv_str(post_priv);
        if (has_pending_run && run_seq_tag == "RESET" && run_priv_tag == ptag && run_end_cycle + 1 == cycle) {
            run_end_cycle = cycle;
        } else {
            flush_run();
            has_pending_run = true;
            run_start_cycle = cycle;
            run_end_cycle = cycle;
            run_seq_tag = "RESET";
            run_priv_tag = ptag;
            run_event_base = "DUT Reset asserted -> PASS";
        }
    }

    void log_active_cycle(uint64_t cycle, const CSR_File_InTx& in, const CSR_File_OutTx& out,
                          bool ok, const std::string& detail) {
        if (!open_ok) return;
        bool is_idle = !in.csr_req && !in.csr_commit && !in.trap_valid && !in.mret_valid && !in.sret_valid &&
                       !in.fpu_fflags_we && !in.instret_inc && !in.l1i_miss_inc && !in.l1d_miss_inc &&
                       !out.irq_pending && ok;
        if (is_idle) {
            std::string ptag = csr_spec::priv_str(out.priv_mode_out);
            if (has_pending_run && run_seq_tag == "IDLE" && run_priv_tag == ptag && run_end_cycle + 1 == cycle) {
                run_end_cycle = cycle;
                return;
            }
            flush_run();
            has_pending_run = true;
            run_start_cycle = cycle;
            run_end_cycle = cycle;
            run_seq_tag = "IDLE";
            run_priv_tag = ptag;
            run_event_base = "IDLE -> PASS";
            return;
        }

        flush_run();

        char cyc_buf[16];
        std::snprintf(cyc_buf, sizeof(cyc_buf), "%9llu", static_cast<unsigned long long>(cycle));

        char seq_buf[16];
        std::snprintf(seq_buf, sizeof(seq_buf), "SEQ#%04llu", static_cast<unsigned long long>(in.seq_id));

        std::string csr_op = "-";
        std::string wdata_s = "-";
        std::string rdata_s = "-";
        std::string ill_s = "-";
        if (in.csr_req || in.csr_commit) {
            const char* cmd_s = "RD";
            if (in.csr_we) {
                switch (in.csr_cmd & 3u) {
                    case csr_spec::CSR_CMD_RW: cmd_s = in.csr_commit ? "RW*" : "RW"; break;
                    case csr_spec::CSR_CMD_RS: cmd_s = in.csr_commit ? "RS*" : "RS"; break;
                    case csr_spec::CSR_CMD_RC: cmd_s = in.csr_commit ? "RC*" : "RC"; break;
                    default:                   cmd_s = in.csr_commit ? "N0*" : "N0"; break;
                }
                wdata_s = fmt_hex32(in.csr_wdata);
            }
            char op_buf[20];
            std::snprintf(op_buf, sizeof(op_buf), "%-3s 0x%03X", cmd_s, in.csr_addr & 0xFFFu);
            csr_op = op_buf;
            rdata_s = fmt_hex32(out.csr_rdata);
            ill_s = out.csr_illegal ? "1" : "0";
        }

        std::string tr_s = "-";
        if (in.trap_valid) {
            char tb[20];
            std::snprintf(tb, sizeof(tb), "TRAP %c:%02u->%s",
                          in.trap_is_irq ? 'I' : 'E',
                          static_cast<unsigned>(in.trap_cause & 0xFu),
                          out.trap_to_smode ? "S" : "M");
            tr_s = tb;
        } else if (in.mret_valid) {
            char tb[20];
            std::snprintf(tb, sizeof(tb), "MRET ->%s", csr_spec::priv_str(out.priv_mode_out));
            tr_s = tb;
        } else if (in.sret_valid) {
            char tb[20];
            std::snprintf(tb, sizeof(tb), "SRET ->%s", csr_spec::priv_str(out.priv_mode_out));
            tr_s = tb;
        }

        std::string irq_s = "-";
        if (out.irq_pending) {
            char ib[16];
            std::snprintf(ib, sizeof(ib), "%s:%02u", out.irq_to_smode ? "S" : "M",
                          static_cast<unsigned>(out.irq_cause & 0xFu));
            irq_s = ib;
        }

        char line[512];
        std::snprintf(line, sizeof(line),
                      " %9s | %8s |  %2s  | %-12s | %-10s | %-10s |  %1s  | %-12s | %-8s | %s\n",
                      cyc_buf, seq_buf, csr_spec::priv_str(out.pre_priv_mode),
                      csr_op.c_str(), wdata_s.c_str(), rdata_s.c_str(), ill_s.c_str(),
                      tr_s.c_str(), irq_s.c_str(),
                      ok ? "PASS" : detail.c_str());
        ofs << line;
    }

    void close(int passed, int failed) {
        if (!open_ok) return;
        flush_run();
        ofs << "--------------------------------------------------------------------------------------------------------------------------------\n";
        ofs << " Summary: Sequences Verified = " << (passed + failed)
            << " | Passed = " << passed << " | Failed = " << failed << "\n";
        ofs << "================================================================================================================================\n";
        ofs.close();
    }
};

// ============================================================================
// 1. GENERATOR (Directed + Boundary/Corner + Constrained-Random)
// ============================================================================
class CSR_File_Generator {
public:
    std::queue<CSR_File_InTx> tx_queue;

    static CSR_File_InTx make_idle(uint64_t mtime = 0) {
        CSR_File_InTx tx{};
        tx.mtime_in = mtime;
        return tx;
    }

    static CSR_File_InTx make_reset(uint64_t mtime = 0) {
        CSR_File_InTx tx{};
        tx.reset = 1;
        tx.mtime_in = mtime;
        return tx;
    }

    static CSR_File_InTx make_csr_read(uint16_t addr, uint64_t mtime = 0) {
        CSR_File_InTx tx{};
        tx.csr_addr = addr;
        tx.csr_req = 1;
        tx.csr_we = 0;
        tx.csr_cmd = csr_spec::CSR_CMD_RS;
        tx.csr_wdata = 0;
        tx.csr_commit = 0;
        tx.mtime_in = mtime;
        return tx;
    }

    static CSR_File_InTx make_csr_write(uint16_t addr, uint8_t cmd, uint32_t wdata,
                                        bool commit = true, uint64_t mtime = 0) {
        CSR_File_InTx tx{};
        tx.csr_addr = addr;
        tx.csr_req = 1;
        tx.csr_we = 1;
        tx.csr_cmd = cmd;
        tx.csr_wdata = wdata;
        tx.csr_commit = commit ? 1 : 0;
        tx.mtime_in = mtime;
        return tx;
    }

    static CSR_File_InTx make_trap(uint8_t is_irq, uint8_t cause, uint32_t pc, uint32_t tval) {
        CSR_File_InTx tx{};
        tx.trap_valid = 1;
        tx.trap_is_irq = is_irq & 1u;
        tx.trap_cause = cause & 0xFu;
        tx.trap_pc = pc;
        tx.trap_tval = tval;
        return tx;
    }

    static CSR_File_InTx make_mret() {
        CSR_File_InTx tx{};
        tx.mret_valid = 1;
        return tx;
    }

    static CSR_File_InTx make_sret() {
        CSR_File_InTx tx{};
        tx.sret_valid = 1;
        return tx;
    }

    void push(const CSR_File_InTx& tx) { tx_queue.push(tx); }

    void generate(uint32_t seed) {
        std::mt19937 rng(seed);
        using namespace csr_spec;

        // --------------------------------------------------------------------
        // Phase 0: Initial Reset (3 cycles)
        // --------------------------------------------------------------------
        for (int i = 0; i < 3; ++i) push(make_reset(0x1122334455667788ULL));

        // --------------------------------------------------------------------
        // Phase 1: Read All 48 Implemented CSRs Immediately After Reset
        // --------------------------------------------------------------------
        for (uint16_t addr : ALL_CSRS) {
            push(make_csr_read(addr, 0xCAFEBABE12345678ULL));
        }

        // --------------------------------------------------------------------
        // Phase 2: WARL Masking & Zicsr RW/RS/RC/CMD=0 Tests (in M-mode)
        // --------------------------------------------------------------------
        // mstatus: write all 1s -> verify reserved bits masked, FS=11 -> SD=1, MPP=11
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_read(CSR_SSTATUS));
        // mstatus: MPP = 2'b10 (reserved) -> coerced to PRIV_U (2'b00); FS = 2'b01 -> SD=0
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (2u << 11) | (1u << 13) | (1u << 31)));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_read(CSR_SSTATUS));
        // mstatus: FS = 2'b00 -> SD=0, FS = 2'b10 -> SD=0, FS = 2'b11 -> SD=1
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (0u << 13)));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RS, (2u << 13) | (1u << 22) | (1u << 21) | (1u << 20)));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RS, (3u << 13)));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RC, (1u << 22) | (1u << 20)));
        push(make_csr_read(CSR_MSTATUS));
        // CSR_CMD_NONE (0) with csr_we=1, csr_commit=1 leaves register unchanged
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_NONE, 0x00000000u));
        push(make_csr_read(CSR_MSTATUS));

        // sstatus: write all 1s -> must only touch SSTATUS_WMASK, leaving M-only bits intact
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (3u << 11) | (1u << 17) | (1u << 7) | (1u << 3)));
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_read(CSR_SSTATUS));
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RC, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_read(CSR_SSTATUS));

        // misa & mstatush: writes ignored
        push(make_csr_write(CSR_MISA, CSR_CMD_RW, 0x00000000u));
        push(make_csr_read(CSR_MISA));
        push(make_csr_write(CSR_MSTATUSH, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MSTATUSH));

        // medeleg, mideleg, mie, mcounteren, scounteren WARL masks
        push(make_csr_write(CSR_MEDELEG, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MEDELEG));
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MIDELEG));
        push(make_csr_write(CSR_MIE, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MIE));
        push(make_csr_write(CSR_MCOUNTEREN, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_MCOUNTEREN));
        push(make_csr_write(CSR_SCOUNTEREN, CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_read(CSR_SCOUNTEREN));

        // sie masked by mideleg
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000022u)); // delegate SSIP(1) and STIP(5), NOT SEIP(9)
        push(make_csr_write(CSR_SIE, CSR_CMD_RC, 0xFFFFFFFFu));     // should clear bits 1,5 in mie, leave 3,7,9,11!
        push(make_csr_read(CSR_MIE));
        push(make_csr_read(CSR_SIE));
        push(make_csr_write(CSR_SIE, CSR_CMD_RW, 0xFFFFFFFFu));     // should set bits 1,5 only
        push(make_csr_read(CSR_MIE));
        push(make_csr_read(CSR_SIE));

        // mtvec & stvec: all 4 MODE encodings (00, 01, 10->00, 11->00)
        for (uint32_t mode = 0; mode < 4; ++mode) {
            push(make_csr_write(CSR_MTVEC, CSR_CMD_RW, 0x80001000u | mode));
            push(make_csr_read(CSR_MTVEC));
            push(make_csr_write(CSR_STVEC, CSR_CMD_RW, 0x80002000u | mode));
            push(make_csr_read(CSR_STVEC));
        }

        // mepc & sepc: bits [1:0] hardwired 0
        push(make_csr_write(CSR_MEPC, CSR_CMD_RW, 0x8000123Fu));
        push(make_csr_read(CSR_MEPC));
        push(make_csr_write(CSR_SEPC, CSR_CMD_RW, 0x8000567Eu));
        push(make_csr_read(CSR_SEPC));

        // mscratch, sscratch, mcause, scause, mtval, stval, satp
        push(make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0xDEADBEEFu));
        push(make_csr_read(CSR_MSCRATCH));
        push(make_csr_write(CSR_SSCRATCH, CSR_CMD_RW, 0xCAFEBABEu));
        push(make_csr_read(CSR_SSCRATCH));
        push(make_csr_write(CSR_MCAUSE, CSR_CMD_RW, 0x8000000Bu));
        push(make_csr_read(CSR_MCAUSE));
        push(make_csr_write(CSR_SCAUSE, CSR_CMD_RW, 0x00000009u));
        push(make_csr_read(CSR_SCAUSE));
        push(make_csr_write(CSR_MTVAL, CSR_CMD_RW, 0x12345678u));
        push(make_csr_read(CSR_MTVAL));
        push(make_csr_write(CSR_STVAL, CSR_CMD_RW, 0x87654321u));
        push(make_csr_read(CSR_STVAL));
        push(make_csr_write(CSR_SATP, CSR_CMD_RW, 0x80081234u));
        push(make_csr_read(CSR_SATP));

        // mip & sip: HW pins + SW-writable SSIP/STIP/SEIP_sw + mideleg[1] gating
        {
            auto tx = make_csr_write(CSR_MIP, CSR_CMD_RW, 0xFFFFFFFFu);
            tx.meip_irq = 1; tx.mtip_irq = 1; tx.msip_irq = 1; tx.seip_irq = 0;
            push(tx);
            auto r1 = make_csr_read(CSR_MIP);
            r1.meip_irq = 0; r1.mtip_irq = 0; r1.msip_irq = 0; r1.seip_irq = 0;
            push(r1); // should see only SSIP(1), STIP(5), SEIP_sw(9) = 0x222
            auto r2 = make_csr_read(CSR_MIP);
            r2.meip_irq = 1; r2.mtip_irq = 1; r2.msip_irq = 1; r2.seip_irq = 1;
            push(r2); // should see 0xAAA
            // Clear SEIP_sw while seip_irq=1 -> mip[9] stays 1 while seip_irq=1, drops to 0 when seip_irq=0
            auto c1 = make_csr_write(CSR_MIP, CSR_CMD_RC, (1u << 9));
            c1.seip_irq = 1;
            push(c1);
            auto r3 = make_csr_read(CSR_MIP); r3.seip_irq = 1; push(r3);
            auto r4 = make_csr_read(CSR_MIP); r4.seip_irq = 0; push(r4);
        }
        // sip write when mideleg[1]=0 vs mideleg[1]=1
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000220u)); // mideleg[1]=0
        push(make_csr_write(CSR_SIP, CSR_CMD_RC, 0xFFFFFFFFu));     // must NOT clear SSIP!
        push(make_csr_read(CSR_MIP));
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000222u)); // mideleg[1]=1
        push(make_csr_write(CSR_SIP, CSR_CMD_RC, (1u << 1)));       // clears SSIP
        push(make_csr_read(CSR_SIP));
        push(make_csr_write(CSR_SIP, CSR_CMD_RS, (1u << 1)));       // sets SSIP
        push(make_csr_read(CSR_SIP));
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000000u));

        // --------------------------------------------------------------------
        // Phase 3: FPU CSRs (fflags, frm, fcsr) & fpu_fflags_we Priority
        // --------------------------------------------------------------------
        push(make_csr_write(CSR_FCSR, CSR_CMD_RW, 0xFFFFFFFFu)); // frm=7, fflags=0x1F
        push(make_csr_read(CSR_FCSR));
        push(make_csr_read(CSR_FRM));
        push(make_csr_read(CSR_FFLAGS));
        push(make_csr_write(CSR_FFLAGS, CSR_CMD_RW, 0x00u));
        push(make_csr_write(CSR_FRM, CSR_CMD_RW, 0x03u));
        push(make_csr_read(CSR_FCSR));
        {
            // fpu_fflags_we ORs into fflags
            auto tx = make_idle();
            tx.fpu_fflags_we = 1; tx.fpu_fflags_in = 0x05u;
            push(tx);
            push(make_csr_read(CSR_FFLAGS));
            // Simultaneous fpu_fflags_we + CSR write to fflags -> CSR write wins
            auto tx2 = make_csr_write(CSR_FFLAGS, CSR_CMD_RW, 0x10u);
            tx2.fpu_fflags_we = 1; tx2.fpu_fflags_in = 0x0Fu;
            push(tx2);
            push(make_csr_read(CSR_FFLAGS));
            // Simultaneous fpu_fflags_we + CSR write to fcsr -> CSR write wins
            auto tx3 = make_csr_write(CSR_FCSR, CSR_CMD_RW, (0x2u << 5) | 0x01u);
            tx3.fpu_fflags_we = 1; tx3.fpu_fflags_in = 0x1Eu;
            push(tx3);
            push(make_csr_read(CSR_FCSR));
            // Simultaneous fpu_fflags_we + CSR write to frm -> BOTH apply!
            auto tx4 = make_csr_write(CSR_FRM, CSR_CMD_RW, 0x4u);
            tx4.fpu_fflags_we = 1; tx4.fpu_fflags_in = 0x08u;
            push(tx4);
            push(make_csr_read(CSR_FCSR));
        }

        // --------------------------------------------------------------------
        // Phase 4: 64-Bit Performance Counters & 32-Bit Rollover + Same-Cycle Writes
        // --------------------------------------------------------------------
        // mcycle rollover
        push(make_csr_write(CSR_MCYCLEH, CSR_CMD_RW, 0x00000010u));
        push(make_csr_write(CSR_MCYCLE,  CSR_CMD_RW, 0xFFFFFFFEu));
        push(make_csr_read(CSR_MCYCLE));  // reads FFFFFFFE, increments to FFFFFFFF
        push(make_csr_read(CSR_MCYCLE));  // reads FFFFFFFF, increments to 00000000 + carry!
        push(make_csr_read(CSR_MCYCLEH)); // reads 00000011!
        // mcycle rollover + simultaneous low write (high half must get carry!)
        push(make_csr_write(CSR_MCYCLEH, CSR_CMD_RW, 0x00000020u));
        push(make_csr_write(CSR_MCYCLE,  CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_write(CSR_MCYCLE,  CSR_CMD_RW, 0x12345678u)); // rollover on this edge -> high=21, low=12345678
        push(make_csr_read(CSR_MCYCLE));
        push(make_csr_read(CSR_MCYCLEH));
        // mcycle rollover + simultaneous high write (low wraps to 0, high gets written value)
        push(make_csr_write(CSR_MCYCLE,  CSR_CMD_RW, 0xFFFFFFFFu));
        push(make_csr_write(CSR_MCYCLEH, CSR_CMD_RW, 0xAAAABBBBu));
        push(make_csr_read(CSR_MCYCLE));
        push(make_csr_read(CSR_MCYCLEH));

        // minstret, mhpmcounter3, mhpmcounter4 rollover + simultaneous write
        push(make_csr_write(CSR_MINSTRETH, CSR_CMD_RW, 0x00000005u));
        push(make_csr_write(CSR_MINSTRET,  CSR_CMD_RW, 0xFFFFFFFFu));
        {
            auto tx = make_csr_write(CSR_MINSTRET, CSR_CMD_RW, 0x000000AAu);
            tx.instret_inc = 1;
            push(tx);
        }
        push(make_csr_read(CSR_MINSTRET));
        push(make_csr_read(CSR_MINSTRETH));

        push(make_csr_write(CSR_MHPMCOUNTER3H, CSR_CMD_RW, 0x00000001u));
        push(make_csr_write(CSR_MHPMCOUNTER3,  CSR_CMD_RW, 0xFFFFFFFFu));
        {
            auto tx = make_idle(); tx.l1i_miss_inc = 1; push(tx);
        }
        push(make_csr_read(CSR_MHPMCOUNTER3));
        push(make_csr_read(CSR_MHPMCOUNTER3H));

        push(make_csr_write(CSR_MHPMCOUNTER4H, CSR_CMD_RW, 0x00000002u));
        push(make_csr_write(CSR_MHPMCOUNTER4,  CSR_CMD_RW, 0xFFFFFFFFu));
        {
            auto tx = make_idle(); tx.l1d_miss_inc = 1; push(tx);
        }
        push(make_csr_read(CSR_MHPMCOUNTER4));
        push(make_csr_read(CSR_MHPMCOUNTER4H));

        // --------------------------------------------------------------------
        // Phase 5: Interrupt Priority Resolution (All Modes & Delegation)
        // --------------------------------------------------------------------
        // Set up M-mode MIE=1, mie=all, mideleg=0
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (1u << 3) | (1u << 1))); // MIE=1, SIE=1
        push(make_csr_write(CSR_MIE, CSR_CMD_RW, 0x00000AAAu));
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000000u));
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000222u)); // SSIP, STIP, SEIP_sw all 1
        // Peel off M-mode priority: MEI(11) > MSI(3) > MTI(7) > SEI(9) > SSI(1) > STI(5)
        {
            auto t1 = make_idle(); t1.meip_irq=1; t1.msip_irq=1; t1.mtip_irq=1; push(t1); // 11
            auto t2 = make_idle(); t2.meip_irq=0; t2.msip_irq=1; t2.mtip_irq=1; push(t2); // 3
            auto t3 = make_idle(); t3.meip_irq=0; t3.msip_irq=0; t3.mtip_irq=1; push(t3); // 7
            push(make_idle());                                                             // 9
            push(make_csr_write(CSR_MIP, CSR_CMD_RC, (1u << 9)));
            push(make_idle());                                                             // 1
            push(make_csr_write(CSR_MIP, CSR_CMD_RC, (1u << 1)));
            push(make_idle());                                                             // 5
            push(make_csr_write(CSR_MIP, CSR_CMD_RC, (1u << 5)));
            push(make_idle());                                                             // none
        }
        // In M-mode with MIE=0, M-mode interrupts disabled
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RC, (1u << 3)));
        {
            auto t = make_idle(); t.meip_irq = 1; push(t);
        }

        // Delegate SEI/SSI/STI to S-mode, transition to S-mode via MRET
        push(make_csr_write(CSR_MIDELEG, CSR_CMD_RW, 0x00000222u));
        push(make_csr_write(CSR_MIP, CSR_CMD_RW, 0x00000222u));
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (PRIV_S << 11) | (1u << 17) | (1u << 7) | (1u << 1))); // MPP=S, MPRV=1, MPIE=1, SIE=1
        push(make_mret()); // enters S-mode, MIE=1, MPRV cleared to 0, MPP=U
        // In S-mode with SIE=1: test M-mode IRQ overrides S-mode IRQ, then peel S-mode priority SEI(9)>SSI(1)>STI(5)
        {
            auto t1 = make_idle(); t1.mtip_irq = 1; push(t1); // M:7 overrides S:9!
            push(make_idle());                                // S:9
        }
        // Disable SIE in S-mode -> S-mode IRQs suppressed, M-mode IRQs still enabled (priv != M)
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RC, (1u << 1)));
        push(make_idle());                                    // irq_pending=0
        {
            auto t = make_idle(); t.msip_irq = 1; push(t);    // M:3 still pending!
        }

        // --------------------------------------------------------------------
        // Phase 6: Illegal Access Checking in S-mode, U-mode, and M-mode
        // --------------------------------------------------------------------
        // Currently in S-mode!
        // 1. S-mode accessing MRW/MRO -> illegal
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_read(CSR_MHARTID));
        // 2. S-mode accessing satp with TVM=0 (legal), then trap to M, set TVM=1, MRET to S -> satp illegal!
        push(make_csr_read(CSR_SATP));
        // 3. S-mode accessing counter shadows with mcounteren=0x1F (set earlier) -> legal
        push(make_csr_read(CSR_CYCLE));
        push(make_csr_read(CSR_TIMEH));
        // 4. S-mode write to read-only counter shadow -> illegal
        push(make_csr_write(CSR_CYCLE, CSR_CMD_RW, 0x1234u));
        // 5. Unimplemented CSRs -> illegal
        push(make_csr_read(0x000u));
        push(make_csr_read(0xB01u));
        push(make_csr_read(0xC05u));
        push(make_csr_read(0xF10u));
        // 6. csr_req=0 with unimplemented CSR -> csr_illegal=0
        {
            auto tx = make_idle();
            tx.csr_addr = 0xFFFu; tx.csr_req = 0; tx.csr_we = 1;
            push(tx);
        }

        // Trap from S-mode to M-mode (non-delegated exception: cause 11)
        push(make_trap(0, 11, 0x80004003u, 0xBAD00001u)); // mepc aligned to 0x80004000
        // Set TVM=1, mcounteren=0x05 (CY=1, TM=0, IR=1, HPM3=0, HPM4=0), scounteren=0x01 (CY=1 only)
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (1u << 20) | (PRIV_S << 11) | (1u << 17)));
        push(make_csr_write(CSR_MCOUNTEREN, CSR_CMD_RW, 0x00000005u));
        push(make_csr_write(CSR_SCOUNTEREN, CSR_CMD_RW, 0x00000001u));
        // In M-mode with TVM=1, satp is still legal!
        push(make_csr_read(CSR_SATP));
        // Return to S-mode
        push(make_mret());
        // In S-mode with TVM=1 -> satp read & write are illegal!
        push(make_csr_read(CSR_SATP));
        push(make_csr_write(CSR_SATP, CSR_CMD_RW, 0x0u));
        // In S-mode with mcounteren=0x05: CYCLE(0)/INSTRET(2) legal, TIME(1)/HPM3(3)/HPM4(4) illegal
        push(make_csr_read(CSR_CYCLE));
        push(make_csr_read(CSR_TIME));
        push(make_csr_read(CSR_INSTRET));
        push(make_csr_read(CSR_HPMCOUNTER3));
        push(make_csr_read(CSR_HPMCOUNTER4H));

        // Transition S -> U via SRET (SPP=0)
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RC, (1u << 8))); // SPP=0
        push(make_csr_write(CSR_SSTATUS, CSR_CMD_RS, (1u << 5))); // SPIE=1
        push(make_sret()); // enters U-mode, SIE=1, SPIE=1, SPP=0, MPRV=0
        // In U-mode:
        // - URW (fflags/frm/fcsr) legal
        push(make_csr_read(CSR_FCSR));
        push(make_csr_write(CSR_FRM, CSR_CMD_RW, 0x1u));
        // - SRW/MRW illegal
        push(make_csr_read(CSR_SSTATUS));
        push(make_csr_read(CSR_MSTATUS));
        // - Counter shadows: mcounteren=0x05, scounteren=0x01 -> ONLY CYCLE/CYCLEH legal; INSTRET illegal!
        push(make_csr_read(CSR_CYCLE));
        push(make_csr_read(CSR_CYCLEH));
        push(make_csr_read(CSR_INSTRET));
        push(make_csr_read(CSR_TIME));
        // - In U-mode, S-mode IRQs are globally enabled regardless of SIE!
        push(make_idle());

        // --------------------------------------------------------------------
        // Phase 7: Trap Delegation, Direct vs Vectored Target PC, & Priority
        // --------------------------------------------------------------------
        // Currently in U-mode; medeleg=0xB3FF, mideleg=0x0222
        // Delegated exception (cause 8 = U-mode ECALL) -> goes to S-mode (stvec)
        push(make_trap(0, 8, 0x00010002u, 0x0u)); // enters S-mode
        // Set stvec to Vectored mode (base 0x80002000 | 1)
        push(make_csr_write(CSR_STVEC, CSR_CMD_RW, 0x80002001u));
        // Delegated IRQ (cause 9 = SEI) in S-mode -> Vectored target = 0x80002000 + 4*9 = 0x80002024
        push(make_trap(1, 9, 0x80003000u, 0x0u));
        // Non-delegated exception (cause 11) in S-mode -> M-mode
        push(make_trap(0, 11, 0x80003004u, 0x11112222u));
        // Set mtvec to Vectored mode (base 0x80000100 | 1)
        push(make_csr_write(CSR_MTVEC, CSR_CMD_RW, 0x80000101u));
        // In M-mode, even delegated cause 9 IRQ stays in M-mode! Vectored = 0x80000124
        push(make_trap(1, 9, 0x80000400u, 0x0u));
        // Exception in Vectored mode uses Direct BASE (0x80000100)
        push(make_trap(0, 2, 0x80000404u, 0xDEADC0DEu));
        // MRET keeping MPRV=1 when MPP==M!
        push(make_csr_write(CSR_MSTATUS, CSR_CMD_RW, (PRIV_M << 11) | (1u << 17)));
        push(make_mret()); // prev_MPP==M -> MPRV MUST remain 1!
        push(make_csr_read(CSR_MSTATUS));

        // Priority on posedge: trap_valid > mret_valid > sret_valid > csr_commit
        {
            auto tx = make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0x11111111u);
            tx.trap_valid = 1; tx.trap_is_irq = 0; tx.trap_cause = 3; tx.trap_pc = 0x4000u; tx.trap_tval = 0x5555u;
            tx.mret_valid = 1; tx.sret_valid = 1;
            push(tx); // trap wins, mscratch unchanged!
            push(make_csr_read(CSR_MSCRATCH));

            auto tx2 = make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0x22222222u);
            tx2.mret_valid = 1; tx2.sret_valid = 1;
            push(tx2); // mret wins!
            push(make_csr_read(CSR_MSCRATCH));

            auto tx3 = make_csr_write(CSR_MSCRATCH, CSR_CMD_RW, 0x33333333u);
            tx3.sret_valid = 1;
            push(tx3); // sret wins!
            push(make_csr_read(CSR_MSCRATCH));
        }

        // --------------------------------------------------------------------
        // Phase 8: Mid-Run Synchronous Reset Recovery
        // --------------------------------------------------------------------
        push(make_reset(0x0ULL));
        push(make_csr_read(CSR_MSTATUS));
        push(make_csr_read(CSR_MCYCLE));
        push(make_csr_read(CSR_MSCRATCH));

        // --------------------------------------------------------------------
        // Phase 9: Constrained-Random Stress Sequence (600 cycles)
        // --------------------------------------------------------------------
        static constexpr std::array<uint16_t, 10> UNIMP_CSRS = {
            0x000u, 0x004u, 0x101u, 0x181u, 0x307u, 0x311u, 0xB01u, 0xB81u, 0xC05u, 0xF15u
        };

        std::uniform_int_distribution<uint32_t> u32_dist(0u, 0xFFFFFFFFu);
        std::uniform_int_distribution<int> pct_dist(0, 99);

        for (int i = 0; i < 600; ++i) {
            CSR_File_InTx tx{};
            tx.mtime_in = (static_cast<uint64_t>(u32_dist(rng)) << 32) | u32_dist(rng);

            // Occasional mid-run reset (~1%)
            if (pct_dist(rng) < 1) {
                tx.reset = 1;
                push(tx);
                continue;
            }

            // Random external interrupt lines
            tx.msip_irq = (pct_dist(rng) < 20) ? 1 : 0;
            tx.mtip_irq = (pct_dist(rng) < 20) ? 1 : 0;
            tx.meip_irq = (pct_dist(rng) < 20) ? 1 : 0;
            tx.seip_irq = (pct_dist(rng) < 20) ? 1 : 0;

            // Random counter increments & FPU fflags
            tx.instret_inc   = (pct_dist(rng) < 40) ? 1 : 0;
            tx.l1i_miss_inc  = (pct_dist(rng) < 25) ? 1 : 0;
            tx.l1d_miss_inc  = (pct_dist(rng) < 25) ? 1 : 0;
            tx.fpu_fflags_we = (pct_dist(rng) < 25) ? 1 : 0;
            tx.fpu_fflags_in = static_cast<uint8_t>(u32_dist(rng) & 0x1Fu);

            // Random CSR access (~80%)
            if (pct_dist(rng) < 80) {
                tx.csr_req = 1;
                if (pct_dist(rng) < 85) {
                    tx.csr_addr = ALL_CSRS[u32_dist(rng) % ALL_CSRS.size()];
                } else {
                    tx.csr_addr = UNIMP_CSRS[u32_dist(rng) % UNIMP_CSRS.size()];
                }
                tx.csr_we = (pct_dist(rng) < 60) ? 1 : 0;
                tx.csr_cmd = static_cast<uint8_t>(u32_dist(rng) & 3u);
                // Mix corner values and full random wdata
                int wpick = pct_dist(rng);
                if (wpick < 10)      tx.csr_wdata = 0x00000000u;
                else if (wpick < 20) tx.csr_wdata = 0xFFFFFFFFu;
                else                 tx.csr_wdata = u32_dist(rng);
                tx.csr_commit = (tx.csr_we && pct_dist(rng) < 80) ? 1 : 0;
            }

            // Random trap / mret / sret (~20% combined, including occasional overlaps)
            if (pct_dist(rng) < 10) {
                tx.trap_valid  = 1;
                tx.trap_is_irq = static_cast<uint8_t>(u32_dist(rng) & 1u);
                tx.trap_cause  = static_cast<uint8_t>(u32_dist(rng) & 0xFu);
                tx.trap_pc     = u32_dist(rng);
                tx.trap_tval   = u32_dist(rng);
            }
            if (pct_dist(rng) < 6) {
                tx.mret_valid = 1;
            }
            if (pct_dist(rng) < 6) {
                tx.sret_valid = 1;
            }

            push(tx);
        }

        // Final observe/drain cycle
        push(make_csr_read(CSR_MSTATUS));
    }

    bool has_next() const { return !tx_queue.empty(); }
    CSR_File_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER (Assigns seq_id and drives physical DUT input pins)
// ============================================================================
class CSR_File_Driver {
public:
    VCSR_File_dv* dut;
    uint64_t next_seq_id = 1;

    explicit CSR_File_Driver(VCSR_File_dv* d) : dut(d) {}

    void drive(CSR_File_InTx& tx) {
        if (!tx.reset) {
            tx.seq_id = next_seq_id++;
        } else {
            tx.seq_id = 0;
        }
        dut->reset         = tx.reset & 1u;
        dut->csr_addr      = tx.csr_addr & 0xFFFu;
        dut->csr_req       = tx.csr_req & 1u;
        dut->csr_we        = tx.csr_we & 1u;
        dut->csr_cmd       = tx.csr_cmd & 3u;
        dut->csr_wdata     = tx.csr_wdata;
        dut->csr_commit    = tx.csr_commit & 1u;
        dut->trap_valid    = tx.trap_valid & 1u;
        dut->trap_is_irq   = tx.trap_is_irq & 1u;
        dut->trap_cause    = tx.trap_cause & 0xFu;
        dut->trap_pc       = tx.trap_pc;
        dut->trap_tval     = tx.trap_tval;
        dut->mret_valid    = tx.mret_valid & 1u;
        dut->sret_valid    = tx.sret_valid & 1u;
        dut->msip_irq      = tx.msip_irq & 1u;
        dut->mtip_irq      = tx.mtip_irq & 1u;
        dut->meip_irq      = tx.meip_irq & 1u;
        dut->seip_irq      = tx.seip_irq & 1u;
        dut->fpu_fflags_we = tx.fpu_fflags_we & 1u;
        dut->fpu_fflags_in = tx.fpu_fflags_in & 0x1Fu;
        dut->instret_inc   = tx.instret_inc & 1u;
        dut->l1i_miss_inc  = tx.l1i_miss_inc & 1u;
        dut->l1d_miss_inc  = tx.l1d_miss_inc & 1u;
        dut->mtime_in      = tx.mtime_in;
    }
};

// ============================================================================
// 3a. PASSIVE INPUT MONITOR (Observes ONLY const VCSR_File_dv* dut pins)
// ============================================================================
class CSR_File_InMonitor {
public:
    const VCSR_File_dv* dut;
    uint64_t mon_seq_id = 0;

    explicit CSR_File_InMonitor(const VCSR_File_dv* d) : dut(d) {}

    CSR_File_InTx sample(uint64_t cycle) {
        CSR_File_InTx tx{};
        tx.start_cycle   = cycle;
        tx.reset         = dut->reset & 1u;
        tx.seq_id        = tx.reset ? 0 : ++mon_seq_id;
        tx.csr_addr      = dut->csr_addr & 0xFFFu;
        tx.csr_req       = dut->csr_req & 1u;
        tx.csr_we        = dut->csr_we & 1u;
        tx.csr_cmd       = dut->csr_cmd & 3u;
        tx.csr_wdata     = dut->csr_wdata;
        tx.csr_commit    = dut->csr_commit & 1u;
        tx.trap_valid    = dut->trap_valid & 1u;
        tx.trap_is_irq   = dut->trap_is_irq & 1u;
        tx.trap_cause    = dut->trap_cause & 0xFu;
        tx.trap_pc       = dut->trap_pc;
        tx.trap_tval     = dut->trap_tval;
        tx.mret_valid    = dut->mret_valid & 1u;
        tx.sret_valid    = dut->sret_valid & 1u;
        tx.msip_irq      = dut->msip_irq & 1u;
        tx.mtip_irq      = dut->mtip_irq & 1u;
        tx.meip_irq      = dut->meip_irq & 1u;
        tx.seip_irq      = dut->seip_irq & 1u;
        tx.fpu_fflags_we = dut->fpu_fflags_we & 1u;
        tx.fpu_fflags_in = dut->fpu_fflags_in & 0x1Fu;
        tx.instret_inc   = dut->instret_inc & 1u;
        tx.l1i_miss_inc  = dut->l1i_miss_inc & 1u;
        tx.l1d_miss_inc  = dut->l1d_miss_inc & 1u;
        tx.mtime_in      = dut->mtime_in;
        return tx;
    }
};

// ============================================================================
// 3b. PASSIVE OUTPUT MONITOR (Observes ONLY const VCSR_File_dv* dut pins)
// ============================================================================
class CSR_File_OutMonitor {
public:
    const VCSR_File_dv* dut;

    explicit CSR_File_OutMonitor(const VCSR_File_dv* d) : dut(d) {}

    void sample_pre_edge(CSR_File_OutTx& out, uint64_t seq_id) const {
        out.seq_id         = seq_id;
        out.csr_rdata      = dut->csr_rdata;
        out.csr_illegal    = dut->csr_illegal & 1u;
        out.trap_target_pc = dut->trap_target_pc;
        out.trap_to_smode  = dut->trap_to_smode & 1u;
        out.irq_pending    = dut->irq_pending & 1u;
        out.irq_cause      = dut->irq_cause & 0xFu;
        out.irq_to_smode   = dut->irq_to_smode & 1u;
        out.pre_priv_mode  = dut->priv_mode_out & 3u;
    }

    void sample_post_edge(CSR_File_OutTx& out, uint64_t cycle) const {
        out.complete_cycle   = cycle;
        out.latency_cycles   = 1;
        out.mepc_out         = dut->mepc_out;
        out.sepc_out         = dut->sepc_out;
        out.frm_out          = dut->frm_out & 7u;
        out.priv_mode_out    = dut->priv_mode_out & 3u;
        out.satp_out         = dut->satp_out;
        out.mstatus_sum_out  = dut->mstatus_sum_out & 1u;
        out.mstatus_mxr_out  = dut->mstatus_mxr_out & 1u;
        out.mstatus_tvm_out  = dut->mstatus_tvm_out & 1u;
        out.mstatus_tw_out   = dut->mstatus_tw_out & 1u;
        out.mstatus_tsr_out  = dut->mstatus_tsr_out & 1u;
        out.mstatus_mprv_out = dut->mstatus_mprv_out & 1u;
        out.mstatus_mpp_out  = dut->mstatus_mpp_out & 3u;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived Golden Reference Model)
// ============================================================================
class CSR_File_Checker {
public:
    // Architectural Golden State
    uint8_t  priv_mode = csr_spec::PRIV_M;
    // mstatus fields
    uint8_t  m_tsr = 0, m_tw = 0, m_tvm = 0, m_mxr = 0, m_sum = 0, m_mprv = 0;
    uint8_t  m_fs = 3u; // Resets to 2'b11 (SD=1)
    uint8_t  m_mpp = 0, m_spp = 0, m_mpie = 0, m_spie = 0, m_mie = 0, m_sie = 0;

    uint32_t medeleg = 0, mideleg = 0, mie = 0;
    uint32_t mtvec = 0, stvec = 0;
    uint32_t mcounteren = 0, scounteren = 0;
    uint32_t mscratch = 0, sscratch = 0;
    uint32_t mepc = 0, sepc = 0;
    uint32_t mcause = 0, scause = 0;
    uint32_t mtval = 0, stval = 0;
    uint32_t satp = 0;
    uint8_t  mip_ssip = 0, mip_stip = 0, mip_seip_sw = 0;
    uint8_t  fflags = 0, frm = 0;
    uint64_t mcycle = 0, minstret = 0, mhpmcounter3 = 0, mhpmcounter4 = 0;

    std::map<uint64_t, CSR_File_InTx> pending_in;
    int pass_count = 0;
    int fail_count = 0;
    std::string last_err;

    void reset_state() {
        priv_mode = csr_spec::PRIV_M;
        m_tsr = m_tw = m_tvm = m_mxr = m_sum = m_mprv = 0;
        m_fs = 3u;
        m_mpp = m_spp = m_mpie = m_spie = m_mie = m_sie = 0;
        medeleg = mideleg = mie = 0;
        mtvec = stvec = 0;
        mcounteren = scounteren = 0;
        mscratch = sscratch = 0;
        mepc = sepc = 0;
        mcause = scause = 0;
        mtval = stval = 0;
        satp = 0;
        mip_ssip = mip_stip = mip_seip_sw = 0;
        fflags = frm = 0;
        mcycle = minstret = mhpmcounter3 = mhpmcounter4 = 0;
    }

    uint32_t compose_mstatus() const {
        uint32_t sd = (m_fs == 3u) ? 1u : 0u;
        return (sd << 31) |
               (uint32_t(m_tsr & 1u) << 22) |
               (uint32_t(m_tw  & 1u) << 21) |
               (uint32_t(m_tvm & 1u) << 20) |
               (uint32_t(m_mxr & 1u) << 19) |
               (uint32_t(m_sum & 1u) << 18) |
               (uint32_t(m_mprv & 1u) << 17) |
               (uint32_t(m_fs  & 3u) << 13) |
               (uint32_t(m_mpp & 3u) << 11) |
               (uint32_t(m_spp & 1u) << 8)  |
               (uint32_t(m_mpie & 1u) << 7) |
               (uint32_t(m_spie & 1u) << 5) |
               (uint32_t(m_mie & 1u) << 3)  |
               (uint32_t(m_sie & 1u) << 1);
    }

    uint32_t compose_mip(const CSR_File_InTx& in) const {
        return (uint32_t(in.meip_irq & 1u) << 11) |
               (uint32_t((in.seip_irq | mip_seip_sw) & 1u) << 9) |
               (uint32_t(in.mtip_irq & 1u) << 7) |
               (uint32_t(mip_stip & 1u) << 5) |
               (uint32_t(in.msip_irq & 1u) << 3) |
               (uint32_t(mip_ssip & 1u) << 1);
    }

    uint32_t eval_csr_rdata(const CSR_File_InTx& in) const {
        using namespace csr_spec;
        uint32_t mip_v = compose_mip(in);
        switch (in.csr_addr) {
            case CSR_FFLAGS:        return uint32_t(fflags & 0x1Fu);
            case CSR_FRM:           return uint32_t(frm & 0x7u);
            case CSR_FCSR:          return (uint32_t(frm & 0x7u) << 5) | uint32_t(fflags & 0x1Fu);
            case CSR_SSTATUS:       return compose_mstatus() & SSTATUS_RMASK;
            case CSR_SIE:           return mie & mideleg;
            case CSR_STVEC:         return stvec;
            case CSR_SCOUNTEREN:    return scounteren;
            case CSR_SSCRATCH:      return sscratch;
            case CSR_SEPC:          return sepc;
            case CSR_SCAUSE:        return scause;
            case CSR_STVAL:         return stval;
            case CSR_SIP:           return mip_v & mideleg;
            case CSR_SATP:          return satp;
            case CSR_MSTATUS:       return compose_mstatus();
            case CSR_MISA:          return MISA_VAL;
            case CSR_MEDELEG:       return medeleg;
            case CSR_MIDELEG:       return mideleg;
            case CSR_MIE:           return mie;
            case CSR_MTVEC:         return mtvec;
            case CSR_MCOUNTEREN:    return mcounteren;
            case CSR_MSTATUSH:      return 0u;
            case CSR_MSCRATCH:      return mscratch;
            case CSR_MEPC:          return mepc;
            case CSR_MCAUSE:        return mcause;
            case CSR_MTVAL:         return mtval;
            case CSR_MIP:           return mip_v;
            case CSR_MCYCLE:        return uint32_t(mcycle & 0xFFFFFFFFULL);
            case CSR_MINSTRET:      return uint32_t(minstret & 0xFFFFFFFFULL);
            case CSR_MHPMCOUNTER3:  return uint32_t(mhpmcounter3 & 0xFFFFFFFFULL);
            case CSR_MHPMCOUNTER4:  return uint32_t(mhpmcounter4 & 0xFFFFFFFFULL);
            case CSR_MCYCLEH:       return uint32_t(mcycle >> 32);
            case CSR_MINSTRETH:     return uint32_t(minstret >> 32);
            case CSR_MHPMCOUNTER3H: return uint32_t(mhpmcounter3 >> 32);
            case CSR_MHPMCOUNTER4H: return uint32_t(mhpmcounter4 >> 32);
            case CSR_CYCLE:         return uint32_t(mcycle & 0xFFFFFFFFULL);
            case CSR_TIME:          return uint32_t(in.mtime_in & 0xFFFFFFFFULL);
            case CSR_INSTRET:       return uint32_t(minstret & 0xFFFFFFFFULL);
            case CSR_HPMCOUNTER3:   return uint32_t(mhpmcounter3 & 0xFFFFFFFFULL);
            case CSR_HPMCOUNTER4:   return uint32_t(mhpmcounter4 & 0xFFFFFFFFULL);
            case CSR_CYCLEH:        return uint32_t(mcycle >> 32);
            case CSR_TIMEH:         return uint32_t(in.mtime_in >> 32);
            case CSR_INSTRETH:      return uint32_t(minstret >> 32);
            case CSR_HPMCOUNTER3H:  return uint32_t(mhpmcounter3 >> 32);
            case CSR_HPMCOUNTER4H:  return uint32_t(mhpmcounter4 >> 32);
            case CSR_MVENDORID:     return 0x00000000u;
            case CSR_MARCHID:       return 0x00000000u;
            case CSR_MIMPID:        return 0x00000001u;
            case CSR_MHARTID:       return HART_ID;
            default:                return 0x00000000u;
        }
    }

    uint8_t eval_csr_illegal(const CSR_File_InTx& in) const {
        using namespace csr_spec;
        if (!in.csr_req) return 0u;
        if (!is_implemented_csr(in.csr_addr)) return 1u;
        uint8_t req_priv = (in.csr_addr >> 8) & 3u;
        if (priv_mode < req_priv) return 1u;
        bool is_ro = (((in.csr_addr >> 10) & 3u) == 3u);
        if (in.csr_we && is_ro) return 1u;
        if (in.csr_addr == CSR_SATP && priv_mode == PRIV_S && m_tvm) return 1u;
        if (is_unpriv_counter_shadow(in.csr_addr)) {
            uint8_t idx = in.csr_addr & 7u;
            bool m_en = (mcounteren >> idx) & 1u;
            bool s_en = (scounteren >> idx) & 1u;
            if (priv_mode == PRIV_S && !m_en) return 1u;
            if (priv_mode == PRIV_U && (!m_en || !s_en)) return 1u;
        }
        return 0u;
    }

    void eval_irq(const CSR_File_InTx& in, uint8_t& pending, uint8_t& cause, uint8_t& to_smode) const {
        using namespace csr_spec;
        uint32_t mip_v = compose_mip(in);
        bool m_global_ie = (priv_mode != PRIV_M) || (m_mie != 0);
        bool s_global_ie = (priv_mode == PRIV_U) || (priv_mode == PRIV_S && m_sie != 0);
        uint32_t m_irqs = m_global_ie ? (mip_v & mie & ~mideleg) : 0u;
        uint32_t s_irqs = s_global_ie ? (mip_v & mie &  mideleg) : 0u;

        if (m_irqs != 0u) {
            pending = 1u;
            to_smode = 0u;
            if      (m_irqs & (1u << 11)) cause = 11u;
            else if (m_irqs & (1u << 3))  cause = 3u;
            else if (m_irqs & (1u << 7))  cause = 7u;
            else if (m_irqs & (1u << 9))  cause = 9u;
            else if (m_irqs & (1u << 1))  cause = 1u;
            else if (m_irqs & (1u << 5))  cause = 5u;
            else                          cause = 0u;
        } else if (s_irqs != 0u) {
            pending = 1u;
            to_smode = 1u;
            if      (s_irqs & (1u << 9))  cause = 9u;
            else if (s_irqs & (1u << 1))  cause = 1u;
            else if (s_irqs & (1u << 5))  cause = 5u;
            else                          cause = 0u;
        } else {
            pending = 0u;
            cause = 0u;
            to_smode = 0u;
        }
    }

    void step_state(const CSR_File_InTx& in, uint32_t pre_rdata, uint8_t pre_illegal, uint8_t pre_trap_to_smode) {
        using namespace csr_spec;
        if (in.reset) {
            reset_state();
            return;
        }

        // 1. Default 64-bit counter increments & FPU fflags accumulation
        uint64_t next_mcycle   = mcycle + 1ULL;
        uint64_t next_minstret = minstret + (in.instret_inc ? 1ULL : 0ULL);
        uint64_t next_mhpm3    = mhpmcounter3 + (in.l1i_miss_inc ? 1ULL : 0ULL);
        uint64_t next_mhpm4    = mhpmcounter4 + (in.l1d_miss_inc ? 1ULL : 0ULL);
        uint8_t  next_fflags   = (fflags | (in.fpu_fflags_we ? (in.fpu_fflags_in & 0x1Fu) : 0u)) & 0x1Fu;

        // 2. Priority: trap_valid > mret_valid > sret_valid > (csr_commit && csr_we && !csr_illegal)
        if (in.trap_valid) {
            if (pre_trap_to_smode) {
                sepc   = in.trap_pc & ~3u;
                scause = (uint32_t(in.trap_is_irq & 1u) << 31) | uint32_t(in.trap_cause & 0xFu);
                stval  = in.trap_tval;
                m_spie = m_sie;
                m_sie  = 0u;
                m_spp  = priv_mode & 1u;
                priv_mode = PRIV_S;
            } else {
                mepc   = in.trap_pc & ~3u;
                mcause = (uint32_t(in.trap_is_irq & 1u) << 31) | uint32_t(in.trap_cause & 0xFu);
                mtval  = in.trap_tval;
                m_mpie = m_mie;
                m_mie  = 0u;
                m_mpp  = priv_mode & 3u;
                priv_mode = PRIV_M;
            }
        } else if (in.mret_valid) {
            uint8_t prev_mpp = m_mpp;
            priv_mode = prev_mpp;
            m_mie     = m_mpie;
            m_mpie    = 1u;
            m_mpp     = PRIV_U;
            if (prev_mpp != PRIV_M) {
                m_mprv = 0u;
            }
        } else if (in.sret_valid) {
            priv_mode = m_spp & 1u;
            m_sie     = m_spie;
            m_spie    = 1u;
            m_spp     = 0u;
            m_mprv    = 0u;
        } else if (in.csr_commit && in.csr_we && !pre_illegal) {
            uint32_t new_val = pre_rdata;
            switch (in.csr_cmd & 3u) {
                case CSR_CMD_RW: new_val = in.csr_wdata; break;
                case CSR_CMD_RS: new_val = pre_rdata | in.csr_wdata; break;
                case CSR_CMD_RC: new_val = pre_rdata & ~in.csr_wdata; break;
                default:         new_val = pre_rdata; break;
            }
            switch (in.csr_addr) {
                case CSR_FFLAGS:
                    next_fflags = new_val & 0x1Fu;
                    break;
                case CSR_FRM:
                    frm = new_val & 0x7u;
                    break;
                case CSR_FCSR:
                    next_fflags = new_val & 0x1Fu;
                    frm = (new_val >> 5) & 0x7u;
                    break;
                case CSR_SSTATUS:
                    m_mxr  = (new_val >> 19) & 1u;
                    m_sum  = (new_val >> 18) & 1u;
                    m_fs   = (new_val >> 13) & 3u;
                    m_spp  = (new_val >> 8)  & 1u;
                    m_spie = (new_val >> 5)  & 1u;
                    m_sie  = (new_val >> 1)  & 1u;
                    break;
                case CSR_SIE: {
                    uint32_t mask = mideleg & MIE_MASK;
                    mie = (mie & ~mask) | (new_val & mask);
                    break;
                }
                case CSR_STVEC:
                    stvec = (new_val & ~3u) | (((new_val & 3u) == 1u) ? 1u : 0u);
                    break;
                case CSR_SCOUNTEREN:
                    scounteren = new_val & COUNTEREN_MASK;
                    break;
                case CSR_SSCRATCH:
                    sscratch = new_val;
                    break;
                case CSR_SEPC:
                    sepc = new_val & ~3u;
                    break;
                case CSR_SCAUSE:
                    scause = new_val;
                    break;
                case CSR_STVAL:
                    stval = new_val;
                    break;
                case CSR_SIP:
                    if (mideleg & (1u << 1)) {
                        mip_ssip = (new_val >> 1) & 1u;
                    }
                    break;
                case CSR_SATP:
                    satp = new_val;
                    break;
                case CSR_MSTATUS: {
                    m_tsr  = (new_val >> 22) & 1u;
                    m_tw   = (new_val >> 21) & 1u;
                    m_tvm  = (new_val >> 20) & 1u;
                    m_mxr  = (new_val >> 19) & 1u;
                    m_sum  = (new_val >> 18) & 1u;
                    m_mprv = (new_val >> 17) & 1u;
                    m_fs   = (new_val >> 13) & 3u;
                    uint8_t cand_mpp = (new_val >> 11) & 3u;
                    m_mpp  = (cand_mpp == 2u) ? PRIV_U : cand_mpp;
                    m_spp  = (new_val >> 8)  & 1u;
                    m_mpie = (new_val >> 7)  & 1u;
                    m_spie = (new_val >> 5)  & 1u;
                    m_mie  = (new_val >> 3)  & 1u;
                    m_sie  = (new_val >> 1)  & 1u;
                    break;
                }
                case CSR_MISA:
                case CSR_MSTATUSH:
                    break; // writes ignored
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
                    mtvec = (new_val & ~3u) | (((new_val & 3u) == 1u) ? 1u : 0u);
                    break;
                case CSR_MCOUNTEREN:
                    mcounteren = new_val & COUNTEREN_MASK;
                    break;
                case CSR_MSCRATCH:
                    mscratch = new_val;
                    break;
                case CSR_MEPC:
                    mepc = new_val & ~3u;
                    break;
                case CSR_MCAUSE:
                    mcause = new_val;
                    break;
                case CSR_MTVAL:
                    mtval = new_val;
                    break;
                case CSR_MIP:
                    mip_ssip    = (new_val >> 1) & 1u;
                    mip_stip    = (new_val >> 5) & 1u;
                    mip_seip_sw = (new_val >> 9) & 1u;
                    break;
                case CSR_MCYCLE:
                    next_mcycle = (next_mcycle & 0xFFFFFFFF00000000ULL) | uint64_t(new_val);
                    break;
                case CSR_MCYCLEH:
                    next_mcycle = (uint64_t(new_val) << 32) | (next_mcycle & 0xFFFFFFFFULL);
                    break;
                case CSR_MINSTRET:
                    next_minstret = (next_minstret & 0xFFFFFFFF00000000ULL) | uint64_t(new_val);
                    break;
                case CSR_MINSTRETH:
                    next_minstret = (uint64_t(new_val) << 32) | (next_minstret & 0xFFFFFFFFULL);
                    break;
                case CSR_MHPMCOUNTER3:
                    next_mhpm3 = (next_mhpm3 & 0xFFFFFFFF00000000ULL) | uint64_t(new_val);
                    break;
                case CSR_MHPMCOUNTER3H:
                    next_mhpm3 = (uint64_t(new_val) << 32) | (next_mhpm3 & 0xFFFFFFFFULL);
                    break;
                case CSR_MHPMCOUNTER4:
                    next_mhpm4 = (next_mhpm4 & 0xFFFFFFFF00000000ULL) | uint64_t(new_val);
                    break;
                case CSR_MHPMCOUNTER4H:
                    next_mhpm4 = (uint64_t(new_val) << 32) | (next_mhpm4 & 0xFFFFFFFFULL);
                    break;
                default:
                    break;
            }
        }

        mcycle       = next_mcycle;
        minstret     = next_minstret;
        mhpmcounter3 = next_mhpm3;
        mhpmcounter4 = next_mhpm4;
        fflags       = next_fflags;
    }

    void write_input(const CSR_File_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    bool verify_reset(const CSR_File_OutTx& out) {
        reset_state();
        std::ostringstream oss;
        auto chk = [&](const char* name, uint32_t exp, uint32_t got) {
            if (exp != got) {
                if (!oss.str().empty()) oss << "; ";
                oss << name << " exp=0x" << std::hex << exp << " got=0x" << got << std::dec;
            }
        };
        chk("priv_mode_out",    priv_mode, out.priv_mode_out);
        chk("mepc_out",         mepc,      out.mepc_out);
        chk("sepc_out",         sepc,      out.sepc_out);
        chk("frm_out",          frm,       out.frm_out);
        chk("satp_out",         satp,      out.satp_out);
        chk("mstatus_sum_out",  m_sum,     out.mstatus_sum_out);
        chk("mstatus_mxr_out",  m_mxr,     out.mstatus_mxr_out);
        chk("mstatus_tvm_out",  m_tvm,     out.mstatus_tvm_out);
        chk("mstatus_tw_out",   m_tw,      out.mstatus_tw_out);
        chk("mstatus_tsr_out",  m_tsr,     out.mstatus_tsr_out);
        chk("mstatus_mprv_out", m_mprv,    out.mstatus_mprv_out);
        chk("mstatus_mpp_out",  m_mpp,     out.mstatus_mpp_out);

        last_err = oss.str();
        if (!last_err.empty()) {
            fail_count++;
            std::cerr << "[FAIL] RESET cycle=" << out.complete_cycle << " " << last_err << "\n";
            return false;
        }
        return true;
    }

    bool write_output(const CSR_File_OutTx& out) {
        auto it = pending_in.find(out.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            last_err = "Unrecorded seq_id";
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id=" << out.seq_id << "\n";
            return false;
        }
        const CSR_File_InTx in = it->second;
        pending_in.erase(it);

        // 1. Evaluate pre-edge combinational expectations
        uint32_t exp_rdata = eval_csr_rdata(in);
        uint8_t  exp_ill   = eval_csr_illegal(in);
        uint8_t  exp_trap_to_smode = (priv_mode != csr_spec::PRIV_M) &&
            (in.trap_is_irq ? ((mideleg >> in.trap_cause) & 1u) : ((medeleg >> in.trap_cause) & 1u));
        uint32_t active_tvec = exp_trap_to_smode ? stvec : mtvec;
        uint32_t tvec_base   = active_tvec & ~3u;
        uint32_t exp_trap_target = (in.trap_is_irq && ((active_tvec & 3u) == 1u))
            ? (tvec_base + (uint32_t(in.trap_cause & 0xFu) << 2))
            : tvec_base;

        uint8_t exp_irq_pending = 0, exp_irq_cause = 0, exp_irq_to_smode = 0;
        eval_irq(in, exp_irq_pending, exp_irq_cause, exp_irq_to_smode);

        // 2. Step golden architectural state across posedge clk
        step_state(in, exp_rdata, exp_ill, exp_trap_to_smode);

        // 3. Compare all pre-edge and post-edge outputs
        std::ostringstream oss;
        auto chk = [&](const char* name, uint32_t exp, uint32_t got) {
            if (exp != got) {
                if (!oss.str().empty()) oss << "; ";
                oss << name << " exp=0x" << std::hex << exp << " got=0x" << got << std::dec;
            }
        };

        chk("csr_rdata",        exp_rdata,         out.csr_rdata);
        chk("csr_illegal",      exp_ill,           out.csr_illegal);
        chk("trap_to_smode",    exp_trap_to_smode, out.trap_to_smode);
        chk("trap_target_pc",   exp_trap_target,   out.trap_target_pc);
        chk("irq_pending",      exp_irq_pending,   out.irq_pending);
        chk("irq_cause",        exp_irq_cause,     out.irq_cause);
        chk("irq_to_smode",     exp_irq_to_smode,  out.irq_to_smode);

        chk("priv_mode_out",    priv_mode,         out.priv_mode_out);
        chk("mepc_out",         mepc,              out.mepc_out);
        chk("sepc_out",         sepc,              out.sepc_out);
        chk("frm_out",          frm,               out.frm_out);
        chk("satp_out",         satp,              out.satp_out);
        chk("mstatus_sum_out",  m_sum,             out.mstatus_sum_out);
        chk("mstatus_mxr_out",  m_mxr,             out.mstatus_mxr_out);
        chk("mstatus_tvm_out",  m_tvm,             out.mstatus_tvm_out);
        chk("mstatus_tw_out",   m_tw,              out.mstatus_tw_out);
        chk("mstatus_tsr_out",  m_tsr,             out.mstatus_tsr_out);
        chk("mstatus_mprv_out", m_mprv,            out.mstatus_mprv_out);
        chk("mstatus_mpp_out",  m_mpp,             out.mstatus_mpp_out);

        last_err = oss.str();
        if (last_err.empty()) {
            pass_count++;
            return true;
        } else {
            fail_count++;
            std::cerr << "[FAIL] seq_id=" << in.seq_id << " cycle=" << out.complete_cycle
                      << " addr=0x" << std::hex << in.csr_addr << std::dec
                      << " " << last_err << "\n";
            return false;
        }
    }
};

// ============================================================================
// Main Simulation Harness
// ============================================================================
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    uint32_t seed = 0;
    bool seed_provided = false;
    bool vcd_trace = false;
    std::string trace_file_path = "../CSR_File.trace";

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--trace" || arg == "--vcd") {
            vcd_trace = true;
        } else if (arg == "--trace-file" && i + 1 < argc) {
            trace_file_path = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
            seed_provided = true;
        }
    }
    if (!seed_provided) {
        std::random_device rd;
        seed = rd();
        if (seed == 0) seed = 1;
    }

    VCSR_File_dv* dut = new VCSR_File_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("CSR_File_waveform.vcd");
    }

    CSR_File_Generator   gen;
    CSR_File_Driver      drv(dut);
    CSR_File_InMonitor   in_mon(dut);
    CSR_File_OutMonitor  out_mon(dut);
    CSR_File_Checker     chk;
    CSR_File_TraceLogger logger;

    gen.generate(seed);
    logger.open(trace_file_path, seed);

    uint64_t sim_time = 0;
    uint64_t cycle = 0;

    while (gen.has_next()) {
        CSR_File_InTx tx = gen.next();

        // Low half-cycle: Drive inputs and let combinational paths settle
        dut->clk = 0;
        drv.drive(tx);
        dut->eval();
        if (tfp) tfp->dump(sim_time);
        sim_time += 5;

        // Passive monitors sample settled inputs & pre-edge combinational outputs
        CSR_File_InTx  mon_in = in_mon.sample(cycle);
        CSR_File_OutTx mon_out{};
        if (!mon_in.reset) {
            chk.write_input(mon_in);
            out_mon.sample_pre_edge(mon_out, mon_in.seq_id);
        }

        // Rising edge: synchronous state transition
        dut->clk = 1;
        dut->eval();
        if (tfp) tfp->dump(sim_time);
        sim_time += 5;

        // Passive output monitor samples post-edge registered outputs
        out_mon.sample_post_edge(mon_out, cycle);

        if (mon_in.reset) {
            bool ok = chk.verify_reset(mon_out);
            logger.log_reset_cycle(cycle, mon_out.priv_mode_out, ok, chk.last_err);
        } else {
            bool ok = chk.write_output(mon_out);
            logger.log_active_cycle(cycle, mon_in, mon_out, ok,
                                    ok ? "PASS" : ("FAIL [" + chk.last_err + "]"));
        }

        cycle++;
    }

    logger.close(chk.pass_count, chk.fail_count);

    if (tfp) {
        tfp->close();
        delete tfp;
    }
    delete dut;

    int total_seq = chk.pass_count + chk.fail_count;
    std::cout << "========================================================\n";
    std::cout << " CSR_File Layered Black-Box DV Summary\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << " Test Seed          : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\n";
    std::cout << " Cycles Simulated   : " << cycle << "\n";
    std::cout << " Sequences Verified : " << total_seq << "\n";
    std::cout << " Passed             : " << chk.pass_count << "\n";
    std::cout << " Failed             : " << chk.fail_count << "\n";
    std::cout << " Trace File         : verif/Top_Level/CSR_File/CSR_File.trace\n";
    std::cout << "========================================================\n";

    return (chk.fail_count == 0) ? 0 : 1;
}
