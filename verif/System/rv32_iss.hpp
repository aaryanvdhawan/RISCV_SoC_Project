// ============================================================================
// verif/System/rv32_iss.hpp
// Self-Contained, Multi-Hart-Ready RV32IMFD + Sv32 Instruction Set Simulator
//
// Features:
//   - Reuses verif/common/fp_golden.hpp (IEEE-754 F/D) and axi4_dv.hpp
//     (Axi4SparseMemory) with zero external simulator dependencies.
//   - Complete RV32I + RV32M + RV32FD + Zicsr + Zifencei + Privileged M/S/U
//     (matching RISCV_Core.sv + CSR_File.sv + Sv32_PTW.sv + TLB.sv).
//   - Software 2-level Sv32 (Svade) page-table walker (4 KB pages, 4 MB
//     superpages, SUM/MXR/MPRV, 32-bit PA subset).
//   - Ready for Phase 4-6 scaling (multi-hart HartState array, LR/SC
//     reservation slot for RV32A, HTM hook).
// ============================================================================
#ifndef VERIF_SYSTEM_RV32_ISS_HPP
#define VERIF_SYSTEM_RV32_ISS_HPP

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "axi4_dv.hpp"
#include "fp_golden.hpp"

namespace dv {
namespace iss {

static constexpr uint8_t PRIV_U = 0;
static constexpr uint8_t PRIV_S = 1;
static constexpr uint8_t PRIV_M = 3;

static constexpr uint32_t MISA_VAL       = 0x40141128U;
static constexpr uint32_t MEDELEG_MASK   = 0x0000B3FFU;
static constexpr uint32_t MIDELEG_MASK   = 0x00000222U;
static constexpr uint32_t MIE_MASK       = 0x00000AAAU;
static constexpr uint32_t COUNTEREN_MASK = 0x0000001FU;

struct RvfiCommit {
    uint8_t  hart_id     = 0;
    uint64_t order       = 0;
    uint32_t insn        = 0;
    bool     trap        = false;
    uint32_t trap_cause  = 0;
    uint8_t  mode        = PRIV_M;
    uint32_t pc_rdata    = 0;
    uint32_t pc_wdata    = 0;
    uint8_t  rd_addr     = 0;
    uint64_t rd_wdata    = 0;
    bool     rd_is_fp    = false;
    uint32_t mem_addr    = 0;
    uint8_t  mem_rmask   = 0;
    uint8_t  mem_wmask   = 0;
    uint64_t mem_rdata   = 0;
    uint64_t mem_wdata   = 0;
    uint32_t csr_mstatus = 0;
    uint8_t  csr_fflags  = 0;
    uint32_t csr_satp    = 0;
};

struct HartState {
    uint32_t hart_id = 0;
    uint32_t pc      = 0x00000000U;
    uint32_t x[32]   = {};
    uint64_t f[32]   = {};
    uint8_t  priv    = PRIV_M;

    // FP CSRs
    uint8_t fflags = 0;
    uint8_t frm    = 0;

    // mstatus fields (matching CSR_File.sv reset values)
    bool    mstatus_sie  = false;
    bool    mstatus_mie  = false;
    bool    mstatus_spie = false;
    bool    mstatus_mpie = false;
    bool    mstatus_spp  = false;
    uint8_t mstatus_mpp  = PRIV_U;
    uint8_t mstatus_fs   = 3;  // Dirty/Enabled at reset
    bool    mstatus_mprv = false;
    bool    mstatus_sum  = false;
    bool    mstatus_mxr  = false;
    bool    mstatus_tvm  = false;
    bool    mstatus_tw   = false;
    bool    mstatus_tsr  = false;

    // M-mode CSRs
    uint32_t medeleg    = 0;
    uint32_t mideleg    = 0;
    uint32_t mie        = 0;
    uint32_t mtvec      = 0;
    uint32_t mcounteren = 0;
    uint32_t mscratch   = 0;
    uint32_t mepc       = 0;
    uint32_t mcause     = 0;
    uint32_t mtval      = 0;
    bool     mip_ssip   = false;
    bool     mip_stip   = false;
    bool     mip_seip   = false;

    // S-mode CSRs
    uint32_t stvec      = 0;
    uint32_t scounteren = 0;
    uint32_t sscratch   = 0;
    uint32_t sepc       = 0;
    uint32_t scause     = 0;
    uint32_t stval      = 0;
    uint32_t satp       = 0;

    // Counters & Co-Sim Tracking
    uint64_t minstret         = 0;
    uint64_t next_order       = 0;
    uint64_t last_fence_cycle = 0;

    // Reserved for Phase 6 RV32A / HTM
    bool     lr_valid   = false;
    uint32_t lr_addr    = 0;
    bool     htm_active = false;

    uint32_t mstatus_val() const {
        uint32_t sd = (mstatus_fs == 3) ? 1U : 0U;
        return (sd << 31) |
               (static_cast<uint32_t>(mstatus_tsr) << 22) |
               (static_cast<uint32_t>(mstatus_tw) << 21) |
               (static_cast<uint32_t>(mstatus_tvm) << 20) |
               (static_cast<uint32_t>(mstatus_mxr) << 19) |
               (static_cast<uint32_t>(mstatus_sum) << 18) |
               (static_cast<uint32_t>(mstatus_mprv) << 17) |
               (static_cast<uint32_t>(mstatus_fs & 3U) << 13) |
               (static_cast<uint32_t>(mstatus_mpp & 3U) << 11) |
               (static_cast<uint32_t>(mstatus_spp) << 8) |
               (static_cast<uint32_t>(mstatus_mpie) << 7) |
               (static_cast<uint32_t>(mstatus_spie) << 5) |
               (static_cast<uint32_t>(mstatus_mie) << 3) |
               (static_cast<uint32_t>(mstatus_sie) << 1);
    }

    uint32_t sstatus_val() const { return mstatus_val() & 0x800C6122U; }

    void write_mstatus(uint32_t v) {
        mstatus_sie  = ((v >> 1) & 1U) != 0;
        mstatus_mie  = ((v >> 3) & 1U) != 0;
        mstatus_spie = ((v >> 5) & 1U) != 0;
        mstatus_mpie = ((v >> 7) & 1U) != 0;
        mstatus_spp  = ((v >> 8) & 1U) != 0;
        uint8_t mpp  = static_cast<uint8_t>((v >> 11) & 3U);
        mstatus_mpp  = (mpp == 2U) ? PRIV_U : mpp;
        mstatus_fs   = static_cast<uint8_t>((v >> 13) & 3U);
        mstatus_mprv = ((v >> 17) & 1U) != 0;
        mstatus_sum  = ((v >> 18) & 1U) != 0;
        mstatus_mxr  = ((v >> 19) & 1U) != 0;
        mstatus_tvm  = ((v >> 20) & 1U) != 0;
        mstatus_tw   = ((v >> 21) & 1U) != 0;
        mstatus_tsr  = ((v >> 22) & 1U) != 0;
    }

    void write_sstatus(uint32_t v) {
        mstatus_sie  = ((v >> 1) & 1U) != 0;
        mstatus_spie = ((v >> 5) & 1U) != 0;
        mstatus_spp  = ((v >> 8) & 1U) != 0;
        mstatus_fs   = static_cast<uint8_t>((v >> 13) & 3U);
        mstatus_sum  = ((v >> 18) & 1U) != 0;
        mstatus_mxr  = ((v >> 19) & 1U) != 0;
    }
};

struct XhartPrevWrite {
    uint32_t writer_hart = 0;
    uint64_t write_cycle = 0;
    uint32_t prev_word   = 0;
};

class Rv32Iss {
public:
    std::vector<HartState>                              harts;
    dv::axi4::Axi4SparseMemory                          mem;
    std::unordered_map<uint32_t, XhartPrevWrite>        xhart_prev;
    std::vector<std::unordered_map<uint32_t, uint64_t>> hart_obs_cycle;
    uint64_t                                            rvwmo_precommit_loads = 0;

    explicit Rv32Iss(uint32_t num_harts = 2) : harts(num_harts), hart_obs_cycle(num_harts) {
        for (uint32_t i = 0; i < num_harts; ++i) {
            harts[i].hart_id = i;
        }
        install_boot_to_ram_rom();
    }

    void install_boot_to_ram_rom() {
        // Matches rtl/Top_Level/BootROM.sv under -DBOOT_TO_RAM (Multi-Hart Trampoline)
        static const uint32_t kBootRomWords[20] = {
            0xF14022F3U,  // 0x00: csrr t0, mhartid
            0x00029663U,  // 0x04: bnez t0, h1_park (0x10)
            0x800000B7U,  // 0x08: lui  x1, 0x80000
            0x00008067U,  // 0x0C: jalr x0, 0(x1)
            0x00800293U,  // 0x10: addi t0, x0, 8      (MSIE bit 3)
            0x3042A073U,  // 0x14: csrs mie, t0
            0x10500073U,  // 0x18: wfi
            0x34402373U,  // 0x1C: csrr t1, mip
            0x00837313U,  // 0x20: andi t1, t1, 8
            0xFE030AE3U,  // 0x24: beqz t1, h1_wfi (0x18)
            0xF14022F3U,  // 0x28: csrr t0, mhartid
            0x00229293U,  // 0x2C: slli t0, t0, 2
            0x02000337U,  // 0x30: lui  t1, 0x02000
            0x006282B3U,  // 0x34: add  t0, t0, t1
            0x0002A023U,  // 0x38: sw   x0, 0(t0)
            0x30401073U,  // 0x3C: csrw mie, x0
            0x00000293U,  // 0x40: addi t0, x0, 0
            0x00000313U,  // 0x44: addi t1, x0, 0
            0x800000B7U,  // 0x48: lui  x1, 0x80000
            0x00008067U,  // 0x4C: jalr x0, 0(x1)
        };
        for (uint32_t i = 0; i < 20U; ++i) {
            mem.write_u32(i * 4U, 0xFU, kBootRomWords[i]);
        }
        for (uint32_t a = 20U * 4U; a < 0x00000200U; a += 4U) {
            mem.write_u32(a, 0xFU, 0x00000013U);  // nop
        }
    }

    static uint32_t extract_int_load(uint32_t w, uint32_t pa, uint8_t f3) {
        uint32_t sh = (pa & 3U) * 8U;
        switch (f3) {
            case 0: return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>((w >> sh) & 0xFFU)));
            case 1: return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>((w >> sh) & 0xFFFFU)));
            case 2: return w;
            case 4: return (w >> sh) & 0xFFU;
            case 5: return (w >> sh) & 0xFFFFU;
            default: return 0U;
        }
    }

    void record_ram_write(uint32_t hart_id, uint64_t cycle, uint32_t word_pa, uint8_t strb, uint32_t data) {
        if (harts.size() > 1) {
            uint32_t old_w = mem.read_u32(word_pa);
            mem.write_u32(word_pa, strb, data);
            uint32_t new_w = mem.read_u32(word_pa);
            if (new_w != old_w) {
                xhart_prev[word_pa] = XhartPrevWrite{hart_id, cycle, old_w};
            }
            hart_obs_cycle[hart_id][word_pa] = cycle;
        } else {
            mem.write_u32(word_pa, strb, data);
        }
    }

    static bool is_mmio_phys(uint32_t pa) {
        return pa >= 0x02000000U && pa < 0x20000000U;
    }

    static bool is_bootrom_phys(uint32_t pa) { return pa < 0x00000200U; }

    static bool is_ram_phys(uint32_t pa) { return pa >= 0x80000000U; }

    static bool is_mapped_phys(uint32_t pa, bool is_write) {
        if (is_ram_phys(pa)) return true;
        if ((pa >> 24) == 0x0CU) return true;  // PLIC: 0x0C00_0000 - 0x0CFF_FFFF
        if (is_mmio_phys(pa)) {
            uint32_t hi = pa >> 16;
            return hi == 0x0200U || hi == 0x1000U || hi == 0x1001U ||
                   hi == 0x1002U || hi == 0x1003U;
        }
        if ((pa >> 25) == 0U) return !is_write;  // BootROM: 0x0000_0000 - 0x01FF_FFFF (RO)
        return false;
    }

    static bool is_volatile_csr(uint16_t addr) {
        switch (addr) {
            case 0x144:  // sip
            case 0x344:  // mip
            case 0xB00:  // mcycle
            case 0xB03:  // mhpmcounter3
            case 0xB04:  // mhpmcounter4
            case 0xB80:  // mcycleh
            case 0xB83:  // mhpmcounter3h
            case 0xB84:  // mhpmcounter4h
            case 0xC00:  // cycle
            case 0xC01:  // time
            case 0xC03:  // hpmcounter3
            case 0xC04:  // hpmcounter4
            case 0xC80:  // cycleh
            case 0xC81:  // timeh
            case 0xC83:  // hpmcounter3h
            case 0xC84:  // hpmcounter4h
                return true;
            default:
                return false;
        }
    }

    // ------------------------------------------------------------------------
    // Sv32 (Svade) Software Page-Table Walker (0=OK, 1=PageFault, 2=AccessFault)
    // ------------------------------------------------------------------------
    enum class TransResult { OK, PAGE_FAULT, ACCESS_FAULT };

    TransResult translate(const HartState& h, uint32_t va, int access_type, uint32_t& pa_out) const {
        // access_type: 0=FETCH, 1=LOAD, 2=STORE
        uint8_t eff_priv = (access_type != 0 && h.mstatus_mprv) ? h.mstatus_mpp : h.priv;
        if (eff_priv == PRIV_M || ((h.satp >> 31) == 0U)) {
            pa_out = va;
            if (!is_mapped_phys(pa_out, access_type == 2)) return TransResult::ACCESS_FAULT;
            return TransResult::OK;
        }

        uint32_t root_ppn = h.satp & 0x003FFFFFU;
        if ((root_ppn >> 20) != 0U) return TransResult::ACCESS_FAULT;

        uint32_t vpn1 = (va >> 22) & 0x3FFU;
        uint32_t vpn0 = (va >> 12) & 0x3FFU;

        uint32_t pte1_pa = (root_ppn << 12) | (vpn1 << 2);
        if (!is_mapped_phys(pte1_pa, false)) return TransResult::ACCESS_FAULT;
        uint32_t pte = mem.read_u32(pte1_pa);

        bool v = (pte & 1U) != 0;
        bool r = (pte & 2U) != 0;
        bool w = (pte & 4U) != 0;
        bool x = (pte & 8U) != 0;
        if (!v || (!r && w)) return TransResult::PAGE_FAULT;

        uint32_t ppn       = (pte >> 10) & 0x003FFFFFU;
        bool     superpage = false;

        if (r || x) {
            // Level-1 4 MB superpage leaf
            if ((ppn & 0x3FFU) != 0U) return TransResult::PAGE_FAULT;
            if ((ppn >> 20) != 0U) return TransResult::ACCESS_FAULT;
            superpage = true;
        } else {
            // Pointer PTE -> Level-0
            if ((ppn >> 20) != 0U) return TransResult::ACCESS_FAULT;
            uint32_t pte0_pa = (ppn << 12) | (vpn0 << 2);
            if (!is_mapped_phys(pte0_pa, false)) return TransResult::ACCESS_FAULT;
            pte = mem.read_u32(pte0_pa);
            v   = (pte & 1U) != 0;
            r   = (pte & 2U) != 0;
            w   = (pte & 4U) != 0;
            x   = (pte & 8U) != 0;
            if (!v || (!r && w) || (!r && !x)) return TransResult::PAGE_FAULT;
            ppn = (pte >> 10) & 0x003FFFFFU;
            if ((ppn >> 20) != 0U) return TransResult::ACCESS_FAULT;
        }

        // Permission & Svade A/D checks
        bool u = (pte & 16U) != 0;
        bool a = (pte & 64U) != 0;
        bool d = (pte & 128U) != 0;

        if (!a) return TransResult::PAGE_FAULT;
        if (access_type == 2 && !d) return TransResult::PAGE_FAULT;

        if (eff_priv == PRIV_U && !u) return TransResult::PAGE_FAULT;
        if (eff_priv == PRIV_S && u) {
            if (access_type == 0) return TransResult::PAGE_FAULT;
            if (!h.mstatus_sum) return TransResult::PAGE_FAULT;
        }

        if (access_type == 0 && !x) return TransResult::PAGE_FAULT;
        if (access_type == 1 && !(r || (h.mstatus_mxr && x))) return TransResult::PAGE_FAULT;
        if (access_type == 2 && !w) return TransResult::PAGE_FAULT;

        if (superpage) {
            pa_out = ((ppn & 0x000FFC00U) << 12) | (va & 0x003FFFFFU);
        } else {
            pa_out = ((ppn & 0x000FFFFFU) << 12) | (va & 0x00000FFFU);
        }
        if (!is_mapped_phys(pa_out, access_type == 2)) return TransResult::ACCESS_FAULT;
        return TransResult::OK;
    }

    // ------------------------------------------------------------------------
    // Trap Entry
    // ------------------------------------------------------------------------
    void take_trap(HartState& h, bool is_irq, uint32_t cause, uint32_t tval, RvfiCommit& exp) {
        uint32_t deleg_mask = is_irq ? h.mideleg : h.medeleg;
        bool     to_smode   = (h.priv != PRIV_M) && (((deleg_mask >> (cause & 31U)) & 1U) != 0U);
        uint32_t tvec       = to_smode ? h.stvec : h.mtvec;
        uint32_t target     = (is_irq && ((tvec & 3U) == 1U)) ? ((tvec & ~3U) + 4U * (cause & 15U))
                                                              : (tvec & ~3U);

        uint32_t full_cause = (is_irq ? 0x80000000U : 0U) | (cause & 0xFU);
        if (to_smode) {
            h.sepc         = h.pc & ~3U;
            h.scause       = full_cause;
            h.stval        = tval;
            h.mstatus_spp  = (h.priv == PRIV_S);
            h.mstatus_spie = h.mstatus_sie;
            h.mstatus_sie  = false;
            h.priv         = PRIV_S;
        } else {
            h.mepc         = h.pc & ~3U;
            h.mcause       = full_cause;
            h.mtval        = tval;
            h.mstatus_mpp  = h.priv;
            h.mstatus_mpie = h.mstatus_mie;
            h.mstatus_mie  = false;
            h.priv         = PRIV_M;
        }

        h.pc            = target;
        exp.trap        = true;
        exp.trap_cause  = full_cause;
        exp.pc_wdata    = target;
        exp.csr_mstatus = h.mstatus_val();
        exp.csr_fflags  = h.fflags;
        exp.csr_satp    = h.satp;
    }

    // ------------------------------------------------------------------------
    // CSR Read / Write (matching CSR_File.sv)
    // ------------------------------------------------------------------------
    bool csr_access(HartState& h, uint16_t addr, uint8_t cmd, bool we, uint32_t wdata,
                    uint32_t& rdata_out, uint32_t dut_rd_wdata) {
        uint8_t csr_priv = static_cast<uint8_t>((addr >> 8) & 3U);
        bool    is_ro    = ((addr >> 10) & 3U) == 3U;
        if (h.priv < csr_priv) return false;
        if (is_ro && we) return false;
        if (addr == 0x180 && h.priv == PRIV_S && h.mstatus_tvm) return false;

        // Counter-enable gating for U/S modes
        int ctr_bit = -1;
        if (addr == 0xC00 || addr == 0xC80) ctr_bit = 0;
        else if (addr == 0xC01 || addr == 0xC81) ctr_bit = 1;
        else if (addr == 0xC02 || addr == 0xC82) ctr_bit = 2;
        else if (addr == 0xC03 || addr == 0xC83) ctr_bit = 3;
        else if (addr == 0xC04 || addr == 0xC84) ctr_bit = 4;
        if (ctr_bit >= 0) {
            if (h.priv == PRIV_S && (((h.mcounteren >> ctr_bit) & 1U) == 0U)) return false;
            if (h.priv == PRIV_U &&
                ((((h.mcounteren >> ctr_bit) & 1U) == 0U) || (((h.scounteren >> ctr_bit) & 1U) == 0U))) {
                return false;
            }
        }

        // Read existing CSR
        uint32_t rval = 0;
        switch (addr) {
            case 0x001: rval = h.fflags; break;
            case 0x002: rval = h.frm; break;
            case 0x003: rval = (static_cast<uint32_t>(h.frm) << 5) | h.fflags; break;
            case 0x100: rval = h.sstatus_val(); break;
            case 0x104: rval = h.mie & h.mideleg; break;
            case 0x105: rval = h.stvec; break;
            case 0x106: rval = h.scounteren; break;
            case 0x140: rval = h.sscratch; break;
            case 0x141: rval = h.sepc; break;
            case 0x142: rval = h.scause; break;
            case 0x143: rval = h.stval; break;
            case 0x144: rval = dut_rd_wdata; break;  // volatile sip
            case 0x180: rval = h.satp; break;
            case 0x300: rval = h.mstatus_val(); break;
            case 0x301: rval = MISA_VAL; break;
            case 0x302: rval = h.medeleg; break;
            case 0x303: rval = h.mideleg; break;
            case 0x304: rval = h.mie; break;
            case 0x305: rval = h.mtvec; break;
            case 0x306: rval = h.mcounteren; break;
            case 0x340: rval = h.mscratch; break;
            case 0x341: rval = h.mepc; break;
            case 0x342: rval = h.mcause; break;
            case 0x343: rval = h.mtval; break;
            case 0x344: rval = dut_rd_wdata; break;  // volatile mip
            case 0xB02:
            case 0xC02: rval = static_cast<uint32_t>(h.minstret & 0xFFFFFFFFULL); break;
            case 0xB82:
            case 0xC82: rval = static_cast<uint32_t>((h.minstret >> 32) & 0xFFFFFFFFULL); break;
            case 0xB00: case 0xB03: case 0xB04:
            case 0xB80: case 0xB83: case 0xB84:
            case 0xC00: case 0xC01: case 0xC03: case 0xC04:
            case 0xC80: case 0xC81: case 0xC83: case 0xC84:
                rval = dut_rd_wdata;
                break;
            case 0xF11: case 0xF12: case 0xF13: rval = 0; break;
            case 0xF14: rval = h.hart_id; break;
            default: return false;
        }

        rdata_out = rval;
        if (!we) return true;

        uint32_t nval = rval;
        if (cmd == 1U) nval = wdata;
        else if (cmd == 2U) nval = rval | wdata;
        else if (cmd == 3U) nval = rval & ~wdata;

        switch (addr) {
            case 0x001: h.fflags = static_cast<uint8_t>(nval & 0x1FU); break;
            case 0x002: h.frm    = static_cast<uint8_t>(nval & 0x07U); break;
            case 0x003:
                h.fflags = static_cast<uint8_t>(nval & 0x1FU);
                h.frm    = static_cast<uint8_t>((nval >> 5) & 0x07U);
                break;
            case 0x100: h.write_sstatus(nval); break;
            case 0x104: h.mie = (h.mie & ~h.mideleg) | (nval & h.mideleg & MIE_MASK); break;
            case 0x105: h.stvec = (nval & ~3U) | ((nval & 3U) == 1U ? 1U : 0U); break;
            case 0x106: h.scounteren = nval & COUNTEREN_MASK; break;
            case 0x140: h.sscratch = nval; break;
            case 0x141: h.sepc = nval & ~3U; break;
            case 0x142: h.scause = nval; break;
            case 0x143: h.stval = nval; break;
            case 0x144:
                if (h.mideleg & (1U << 1)) h.mip_ssip = ((nval >> 1) & 1U) != 0;
                break;
            case 0x180: h.satp = nval; break;
            case 0x300: h.write_mstatus(nval); break;
            case 0x301: break;  // misa WARL RO
            case 0x302: h.medeleg = nval & MEDELEG_MASK; break;
            case 0x303: h.mideleg = nval & MIDELEG_MASK; break;
            case 0x304: h.mie = nval & MIE_MASK; break;
            case 0x305: h.mtvec = (nval & ~3U) | ((nval & 3U) == 1U ? 1U : 0U); break;
            case 0x306: h.mcounteren = nval & COUNTEREN_MASK; break;
            case 0x340: h.mscratch = nval; break;
            case 0x341: h.mepc = nval & ~3U; break;
            case 0x342: h.mcause = nval; break;
            case 0x343: h.mtval = nval; break;
            case 0x344:
                h.mip_ssip = ((nval >> 1) & 1U) != 0;
                h.mip_stip = ((nval >> 5) & 1U) != 0;
                h.mip_seip = ((nval >> 9) & 1U) != 0;
                break;
            case 0xB02:
                h.minstret = (h.minstret & 0xFFFFFFFF00000000ULL) | nval;
                break;
            case 0xB82:
                h.minstret = (h.minstret & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(nval) << 32);
                break;
            default: break;
        }
        return true;
    }

    // ------------------------------------------------------------------------
    // Execute 1 Instruction in Lockstep with an RVFI Commit Packet
    // ------------------------------------------------------------------------
    RvfiCommit step(uint32_t hart_id, const RvfiCommit& dut, uint64_t cycle = 0) {
        HartState& h = harts.at(hart_id);
        RvfiCommit exp{};
        exp.hart_id  = static_cast<uint8_t>(hart_id);
        exp.order    = h.next_order++;
        exp.mode     = h.priv;
        exp.pc_rdata = h.pc;

        // 1. Asynchronous Interrupt Sync
        if (dut.trap && ((dut.trap_cause & 0x80000000U) != 0U)) {
            uint32_t fpa = 0;
            if (translate(h, h.pc, 0, fpa) == TransResult::OK) {
                exp.insn = mem.read_u32(fpa);
            } else {
                exp.insn = dut.insn;
            }
            take_trap(h, true, dut.trap_cause & 0xFU, 0U, exp);
            return exp;
        }

        // 2. Instruction Fetch & Address Translation
        if ((h.pc & 3U) != 0U) {
            exp.insn = 0x00000013U;
            take_trap(h, false, 0U, h.pc, exp);
            return exp;
        }
        uint32_t fetch_pa = 0;
        TransResult ftr = translate(h, h.pc, 0, fetch_pa);
        if (ftr != TransResult::OK) {
            exp.insn = 0x00000013U;
            take_trap(h, false, (ftr == TransResult::PAGE_FAULT) ? 12U : 1U, h.pc, exp);
            return exp;
        }

        uint32_t insn = mem.read_u32(fetch_pa);
        exp.insn      = insn;

        uint32_t opcode = insn & 0x7FU;
        uint8_t  rd     = static_cast<uint8_t>((insn >> 7) & 0x1FU);
        uint8_t  f3     = static_cast<uint8_t>((insn >> 12) & 0x7U);
        uint8_t  rs1    = static_cast<uint8_t>((insn >> 15) & 0x1FU);
        uint8_t  rs2    = static_cast<uint8_t>((insn >> 20) & 0x1FU);
        uint8_t  rs3    = static_cast<uint8_t>((insn >> 27) & 0x1FU);
        uint8_t  f7     = static_cast<uint8_t>((insn >> 25) & 0x7FU);

        auto sext = [](uint32_t val, int bits) -> int32_t {
            uint32_t m = 1U << (bits - 1);
            return static_cast<int32_t>((val ^ m) - m);
        };

        uint32_t next_pc        = h.pc + 4U;
        bool     write_int      = false;
        uint32_t int_val        = 0;
        bool     write_fp       = false;
        uint64_t fp_val         = 0;
        bool     wrote_minstret = false;

        auto illegal_insn = [&]() -> RvfiCommit {
            take_trap(h, false, 2U, insn, exp);
            return exp;
        };

        switch (opcode) {
            case 0x37: {  // LUI
                write_int = true;
                int_val   = insn & 0xFFFFF000U;
                break;
            }
            case 0x17: {  // AUIPC
                write_int = true;
                int_val   = h.pc + (insn & 0xFFFFF000U);
                break;
            }
            case 0x6F: {  // JAL
                uint32_t imm = (((insn >> 31) & 1U) << 20) | (((insn >> 21) & 0x3FFU) << 1) |
                               (((insn >> 20) & 1U) << 11) | (((insn >> 12) & 0xFFU) << 12);
                uint32_t target = h.pc + static_cast<uint32_t>(sext(imm, 21));
                if ((target & 3U) != 0U) {
                    take_trap(h, false, 0U, target, exp);
                    return exp;
                }
                write_int = true;
                int_val   = h.pc + 4U;
                next_pc   = target;
                break;
            }
            case 0x67: {  // JALR
                if (f3 != 0) return illegal_insn();
                int32_t  imm    = sext(insn >> 20, 12);
                uint32_t target = (h.x[rs1] + static_cast<uint32_t>(imm)) & ~1U;
                if ((target & 3U) != 0U) {
                    take_trap(h, false, 0U, target, exp);
                    return exp;
                }
                write_int = true;
                int_val   = h.pc + 4U;
                next_pc   = target;
                break;
            }
            case 0x63: {  // BRANCH
                uint32_t imm = (((insn >> 31) & 1U) << 12) | (((insn >> 25) & 0x3FU) << 5) |
                               (((insn >> 8) & 0xFU) << 1) | (((insn >> 7) & 1U) << 11);
                uint32_t a = h.x[rs1], b = h.x[rs2];
                bool taken = false;
                switch (f3) {
                    case 0: taken = (a == b); break;
                    case 1: taken = (a != b); break;
                    case 4: taken = (static_cast<int32_t>(a) < static_cast<int32_t>(b)); break;
                    case 5: taken = (static_cast<int32_t>(a) >= static_cast<int32_t>(b)); break;
                    case 6: taken = (a < b); break;
                    case 7: taken = (a >= b); break;
                    default: return illegal_insn();
                }
                if (taken) {
                    uint32_t target = h.pc + static_cast<uint32_t>(sext(imm, 13));
                    if ((target & 3U) != 0U) {
                        take_trap(h, false, 0U, target, exp);
                        return exp;
                    }
                    next_pc = target;
                }
                break;
            }
            case 0x03: {  // LOAD (LB/LH/LW/LBU/LHU)
                int32_t  imm = sext(insn >> 20, 12);
                uint32_t va  = h.x[rs1] + static_cast<uint32_t>(imm);
                uint8_t  rmask = 0;
                uint32_t align = 1;
                switch (f3) {
                    case 0: case 4: rmask = 0x01; align = 1; break;
                    case 1: case 5: rmask = 0x03; align = 2; break;
                    case 2:         rmask = 0x0F; align = 4; break;
                    default: return illegal_insn();
                }
                if ((va & (align - 1U)) != 0U) {
                    take_trap(h, false, 4U, va, exp);
                    return exp;
                }
                uint32_t pa = 0;
                TransResult tr = translate(h, va, 1, pa);
                if (tr != TransResult::OK) {
                    take_trap(h, false, (tr == TransResult::PAGE_FAULT) ? 13U : 5U, va, exp);
                    return exp;
                }
                uint32_t val = 0;
                if (is_mmio_phys(pa)) {
                    val = static_cast<uint32_t>(dut.mem_rdata & 0xFFFFFFFFULL);
                } else {
                    uint32_t word_pa = pa & ~3U;
                    uint32_t w       = mem.read_u32(word_pa);
                    val              = extract_int_load(w, pa, f3);
                    if (harts.size() > 1 && rd != 0 &&
                        static_cast<uint64_t>(val) != dut.rd_wdata) {
                        auto it = xhart_prev.find(word_pa);
                        if (it != xhart_prev.end()) {
                            const XhartPrevWrite& pw = it->second;
                            uint64_t obs_c = 0;
                            auto oit = hart_obs_cycle[hart_id].find(word_pa);
                            if (oit != hart_obs_cycle[hart_id].end()) obs_c = oit->second;
                            if (pw.writer_hart != hart_id &&
                                h.last_fence_cycle < pw.write_cycle &&
                                obs_c < pw.write_cycle &&
                                (cycle >= pw.write_cycle) &&
                                ((cycle - pw.write_cycle) <= 512ULL)) {
                                uint32_t prev_val = extract_int_load(pw.prev_word, pa, f3);
                                if (static_cast<uint64_t>(prev_val) == dut.rd_wdata) {
                                    val = prev_val;
                                    rvwmo_precommit_loads++;
                                }
                            }
                        }
                    } else if (harts.size() > 1) {
                        hart_obs_cycle[hart_id][word_pa] = cycle;
                    }
                }
                write_int     = true;
                int_val       = val;
                exp.mem_addr  = va;
                exp.mem_rmask = rmask;
                exp.mem_rdata = val;
                break;
            }
            case 0x07: {  // LOAD-FP (FLW / FLD)
                if (f3 != 2 && f3 != 3) return illegal_insn();
                int32_t  imm   = sext(insn >> 20, 12);
                uint32_t va    = h.x[rs1] + static_cast<uint32_t>(imm);
                uint32_t align = (f3 == 3) ? 8U : 4U;
                if ((va & (align - 1U)) != 0U) {
                    take_trap(h, false, 4U, va, exp);
                    return exp;
                }
                uint32_t pa = 0;
                TransResult tr = translate(h, va, 1, pa);
                if (tr != TransResult::OK) {
                    take_trap(h, false, (tr == TransResult::PAGE_FAULT) ? 13U : 5U, va, exp);
                    return exp;
                }
                uint64_t val = 0;
                if (is_mmio_phys(pa)) {
                    val = dut.mem_rdata;
                } else if (f3 == 2) {
                    val = 0xFFFFFFFF00000000ULL | static_cast<uint64_t>(mem.read_u32(pa));
                } else {
                    uint64_t lo = mem.read_u32(pa);
                    uint64_t hi = mem.read_u32(pa + 4U);
                    val = (hi << 32) | lo;
                }
                write_fp      = true;
                fp_val        = val;
                exp.mem_addr  = va;
                exp.mem_rmask = (f3 == 3) ? 0xFF : 0x0F;
                exp.mem_rdata = val;
                break;
            }
            case 0x23: {  // STORE (SB / SH / SW)
                uint32_t imm   = (((insn >> 25) & 0x7FU) << 5) | ((insn >> 7) & 0x1FU);
                uint32_t va    = h.x[rs1] + static_cast<uint32_t>(sext(imm, 12));
                uint8_t  wmask = 0;
                uint32_t align = 1;
                switch (f3) {
                    case 0: wmask = 0x01; align = 1; break;
                    case 1: wmask = 0x03; align = 2; break;
                    case 2: wmask = 0x0F; align = 4; break;
                    default: return illegal_insn();
                }
                if ((va & (align - 1U)) != 0U) {
                    take_trap(h, false, 6U, va, exp);
                    return exp;
                }
                uint32_t pa = 0;
                TransResult tr = translate(h, va, 2, pa);
                if (tr != TransResult::OK) {
                    take_trap(h, false, (tr == TransResult::PAGE_FAULT) ? 15U : 7U, va, exp);
                    return exp;
                }
                uint32_t sdata = h.x[rs2];
                if (is_ram_phys(pa)) {
                    uint32_t sh = (pa & 3U) * 8U;
                    uint8_t  st = static_cast<uint8_t>(wmask << (pa & 3U));
                    record_ram_write(hart_id, cycle, pa & ~3U, st, sdata << sh);
                }
                exp.mem_addr  = va;
                exp.mem_wmask = wmask;
                exp.mem_wdata = (f3 == 0) ? (sdata & 0xFFU) : ((f3 == 1) ? (sdata & 0xFFFFU) : sdata);
                break;
            }
            case 0x27: {  // STORE-FP (FSW / FSD)
                if (f3 != 2 && f3 != 3) return illegal_insn();
                uint32_t imm   = (((insn >> 25) & 0x7FU) << 5) | ((insn >> 7) & 0x1FU);
                uint32_t va    = h.x[rs1] + static_cast<uint32_t>(sext(imm, 12));
                uint32_t align = (f3 == 3) ? 8U : 4U;
                if ((va & (align - 1U)) != 0U) {
                    take_trap(h, false, 6U, va, exp);
                    return exp;
                }
                uint32_t pa = 0;
                TransResult tr = translate(h, va, 2, pa);
                if (tr != TransResult::OK) {
                    take_trap(h, false, (tr == TransResult::PAGE_FAULT) ? 15U : 7U, va, exp);
                    return exp;
                }
                uint64_t fdata = h.f[rs2];
                if (is_ram_phys(pa)) {
                    record_ram_write(hart_id, cycle, pa, 0xFU, static_cast<uint32_t>(fdata & 0xFFFFFFFFULL));
                    if (f3 == 3) record_ram_write(hart_id, cycle, pa + 4U, 0xFU, static_cast<uint32_t>(fdata >> 32));
                }
                exp.mem_addr  = va;
                exp.mem_wmask = (f3 == 3) ? 0xFF : 0x0F;
                exp.mem_wdata = (f3 == 3) ? fdata : (fdata & 0xFFFFFFFFULL);
                break;
            }
            case 0x13: {  // OP-IMM
                int32_t  imm = sext(insn >> 20, 12);
                uint32_t a   = h.x[rs1];
                uint32_t sh  = rs2;
                write_int    = true;
                switch (f3) {
                    case 0: int_val = a + static_cast<uint32_t>(imm); break;
                    case 2: int_val = (static_cast<int32_t>(a) < imm) ? 1U : 0U; break;
                    case 3: int_val = (a < static_cast<uint32_t>(imm)) ? 1U : 0U; break;
                    case 4: int_val = a ^ static_cast<uint32_t>(imm); break;
                    case 6: int_val = a | static_cast<uint32_t>(imm); break;
                    case 7: int_val = a & static_cast<uint32_t>(imm); break;
                    case 1:
                        if (f7 != 0x00) return illegal_insn();
                        int_val = a << sh;
                        break;
                    case 5:
                        if (f7 == 0x00) int_val = a >> sh;
                        else if (f7 == 0x20) int_val = static_cast<uint32_t>(static_cast<int32_t>(a) >> sh);
                        else return illegal_insn();
                        break;
                    default: return illegal_insn();
                }
                break;
            }
            case 0x33: {  // OP (RV32I + RV32M)
                uint32_t a = h.x[rs1], b = h.x[rs2];
                write_int = true;
                if (f7 == 0x01) {  // RV32M
                    int64_t  sa = static_cast<int32_t>(a), sb = static_cast<int32_t>(b);
                    uint64_t ua = a, ub = b;
                    switch (f3) {
                        case 0: int_val = static_cast<uint32_t>(sa * sb); break;
                        case 1: int_val = static_cast<uint32_t>((sa * sb) >> 32); break;
                        case 2: int_val = static_cast<uint32_t>((sa * static_cast<int64_t>(ub)) >> 32); break;
                        case 3: int_val = static_cast<uint32_t>((ua * ub) >> 32); break;
                        case 4:  // DIV
                            if (b == 0U) int_val = 0xFFFFFFFFU;
                            else if (a == 0x80000000U && b == 0xFFFFFFFFU) int_val = 0x80000000U;
                            else int_val = static_cast<uint32_t>(static_cast<int32_t>(a) / static_cast<int32_t>(b));
                            break;
                        case 5:  // DIVU
                            int_val = (b == 0U) ? 0xFFFFFFFFU : (a / b);
                            break;
                        case 6:  // REM
                            if (b == 0U) int_val = a;
                            else if (a == 0x80000000U && b == 0xFFFFFFFFU) int_val = 0U;
                            else int_val = static_cast<uint32_t>(static_cast<int32_t>(a) % static_cast<int32_t>(b));
                            break;
                        case 7:  // REMU
                            int_val = (b == 0U) ? a : (a % b);
                            break;
                    }
                } else {
                    switch (f3) {
                        case 0:
                            if (f7 == 0x00) int_val = a + b;
                            else if (f7 == 0x20) int_val = a - b;
                            else return illegal_insn();
                            break;
                        case 1: if (f7 != 0x00) return illegal_insn(); int_val = a << (b & 31U); break;
                        case 2: if (f7 != 0x00) return illegal_insn(); int_val = (static_cast<int32_t>(a) < static_cast<int32_t>(b)) ? 1U : 0U; break;
                        case 3: if (f7 != 0x00) return illegal_insn(); int_val = (a < b) ? 1U : 0U; break;
                        case 4: if (f7 != 0x00) return illegal_insn(); int_val = a ^ b; break;
                        case 5:
                            if (f7 == 0x00) int_val = a >> (b & 31U);
                            else if (f7 == 0x20) int_val = static_cast<uint32_t>(static_cast<int32_t>(a) >> (b & 31U));
                            else return illegal_insn();
                            break;
                        case 6: if (f7 != 0x00) return illegal_insn(); int_val = a | b; break;
                        case 7: if (f7 != 0x00) return illegal_insn(); int_val = a & b; break;
                    }
                }
                break;
            }
            case 0x0F: {  // FENCE / FENCE.I
                if (f3 != 0 && f3 != 1) return illegal_insn();
                h.last_fence_cycle = cycle;
                break;
            }
            case 0x73: {  // SYSTEM (ECALL / EBREAK / MRET / SRET / WFI / SFENCE.VMA / CSR)
                if (f3 == 0) {
                    if (insn == 0x00000073U) {  // ECALL
                        uint32_t c = (h.priv == PRIV_M) ? 11U : ((h.priv == PRIV_S) ? 9U : 8U);
                        take_trap(h, false, c, 0U, exp);
                        return exp;
                    } else if (insn == 0x00100073U) {  // EBREAK
                        take_trap(h, false, 3U, h.pc, exp);
                        return exp;
                    } else if (insn == 0x30200073U) {  // MRET
                        if (h.priv != PRIV_M) return illegal_insn();
                        next_pc        = h.mepc;
                        h.priv         = h.mstatus_mpp;
                        h.mstatus_mie  = h.mstatus_mpie;
                        h.mstatus_mpie = true;
                        h.mstatus_mpp  = PRIV_U;
                        if (h.priv != PRIV_M) h.mstatus_mprv = false;
                    } else if (insn == 0x10200073U) {  // SRET
                        if (h.priv == PRIV_U || (h.priv == PRIV_S && h.mstatus_tsr)) return illegal_insn();
                        next_pc        = h.sepc;
                        h.priv         = h.mstatus_spp ? PRIV_S : PRIV_U;
                        h.mstatus_sie  = h.mstatus_spie;
                        h.mstatus_spie = true;
                        h.mstatus_spp  = false;
                        h.mstatus_mprv = false;
                    } else if (insn == 0x10500073U) {  // WFI
                        if (h.priv != PRIV_M && h.mstatus_tw) return illegal_insn();
                    } else if (f7 == 0x09 && rd == 0) {  // SFENCE.VMA
                        if (h.priv == PRIV_U || (h.priv == PRIV_S && h.mstatus_tvm)) return illegal_insn();
                    } else {
                        return illegal_insn();
                    }
                } else {
                    uint8_t  cmd = f3 & 3U;
                    if (cmd == 0) return illegal_insn();
                    bool     is_imm = (f3 & 4U) != 0;
                    uint16_t caddr  = static_cast<uint16_t>((insn >> 20) & 0xFFFU);
                    uint32_t wdata  = is_imm ? static_cast<uint32_t>(rs1) : h.x[rs1];
                    bool     we     = (cmd == 1U) || (rs1 != 0U);
                    uint32_t rdata  = 0;
                    uint32_t dut_v  = static_cast<uint32_t>(dut.rd_wdata & 0xFFFFFFFFULL);
                    if (!csr_access(h, caddr, cmd, we, wdata, rdata, dut_v)) {
                        return illegal_insn();
                    }
                    if (we && (caddr == 0xB02 || caddr == 0xB82)) wrote_minstret = true;
                    write_int = true;
                    int_val   = rdata;
                }
                break;
            }
            case 0x43: case 0x47: case 0x4B: case 0x4F:  // FMADD/FMSUB/FNMSUB/FNMADD
            case 0x53: {                                 // OP-FP
                uint8_t fmt = static_cast<uint8_t>(f7 & 3U);
                if (fmt != 0 && fmt != 1) return illegal_insn();
                uint8_t ctrl   = dv::fp::CTRL_INVALID;
                bool    to_int = false;
                if (opcode == 0x43) ctrl = dv::fp::CTRL_FMADD;
                else if (opcode == 0x47) ctrl = dv::fp::CTRL_FMSUB;
                else if (opcode == 0x4B) ctrl = dv::fp::CTRL_FNMSUB;
                else if (opcode == 0x4F) ctrl = dv::fp::CTRL_FNMADD;
                else {
                    uint8_t f5 = static_cast<uint8_t>(f7 >> 2);
                    switch (f5) {
                        case 0x00: ctrl = dv::fp::CTRL_FADD; break;
                        case 0x01: ctrl = dv::fp::CTRL_FSUB; break;
                        case 0x02: ctrl = dv::fp::CTRL_FMUL; break;
                        case 0x03: ctrl = dv::fp::CTRL_FDIV; break;
                        case 0x0B: ctrl = dv::fp::CTRL_FSQRT; break;
                        case 0x04: ctrl = dv::fp::CTRL_FSGNJ; break;
                        case 0x05: ctrl = dv::fp::CTRL_FMINMAX; break;
                        case 0x08: ctrl = dv::fp::CTRL_FCVT_SD; break;
                        case 0x14: ctrl = dv::fp::CTRL_FCMP; to_int = true; break;
                        case 0x18: ctrl = dv::fp::CTRL_FCVT_F2I; to_int = true; break;
                        case 0x1A: ctrl = dv::fp::CTRL_FCVT_I2F; break;
                        case 0x1C: ctrl = dv::fp::CTRL_FMV_CLASS; to_int = true; break;
                        case 0x1E: ctrl = dv::fp::CTRL_FMV_I2F; break;
                        default: return illegal_insn();
                    }
                }
                dv::fp::GoldenResult gr = dv::fp::golden_fpu_top(
                    ctrl, f3, fmt, rs2, h.frm, h.f[rs1], h.f[rs2], h.f[rs3], h.x[rs1]);
                h.fflags = static_cast<uint8_t>((h.fflags | gr.fflags) & 0x1FU);
                if (to_int) {
                    write_int = true;
                    int_val   = static_cast<uint32_t>(gr.result & 0xFFFFFFFFULL);
                } else {
                    write_fp = true;
                    fp_val   = gr.result;
                }
                break;
            }
            default:
                return illegal_insn();
        }

        // Commit architectural state
        if (!wrote_minstret) h.minstret++;
        h.pc = next_pc;
        if (write_fp) {
            h.f[rd]       = fp_val;
            exp.rd_addr   = rd;
            exp.rd_wdata  = fp_val;
            exp.rd_is_fp  = true;
        } else if (write_int && rd != 0) {
            h.x[rd]       = int_val;
            exp.rd_addr   = rd;
            exp.rd_wdata  = int_val;
            exp.rd_is_fp  = false;
        }
        h.x[0] = 0;

        exp.pc_wdata    = next_pc;
        exp.csr_mstatus = h.mstatus_val();
        exp.csr_fflags  = h.fflags;
        exp.csr_satp    = h.satp;
        return exp;
    }

    // Compare DUT RVFI commit packet against ISS expected commit
    static std::string compare(uint64_t cycle, const RvfiCommit& dut, const RvfiCommit& exp) {
        auto mismatch = [&](const char* field, uint64_t a, uint64_t e) {
            char buf[512];
            std::snprintf(
                buf, sizeof(buf),
                "COSIM DIVERGENCE cycle=%llu hart=%u order=%llu pc=0x%08x insn=0x%08x: "
                "%s actual=0x%llx expected=0x%llx",
                static_cast<unsigned long long>(cycle), dut.hart_id,
                static_cast<unsigned long long>(dut.order), dut.pc_rdata, dut.insn, field,
                static_cast<unsigned long long>(a), static_cast<unsigned long long>(e));
            return std::string(buf);
        };
        if (dut.hart_id != exp.hart_id) return mismatch("hart_id", dut.hart_id, exp.hart_id);
        if (dut.order != exp.order) return mismatch("order", dut.order, exp.order);
        if (dut.pc_rdata != exp.pc_rdata) return mismatch("pc_rdata", dut.pc_rdata, exp.pc_rdata);
        if (dut.insn != exp.insn) return mismatch("insn", dut.insn, exp.insn);
        if (dut.mode != exp.mode) return mismatch("mode", dut.mode, exp.mode);
        if (dut.trap != exp.trap) return mismatch("trap", dut.trap, exp.trap);
        if (dut.trap && dut.trap_cause != exp.trap_cause)
            return mismatch("trap_cause", dut.trap_cause, exp.trap_cause);
        if (dut.pc_wdata != exp.pc_wdata) return mismatch("pc_wdata", dut.pc_wdata, exp.pc_wdata);
        if (dut.rd_is_fp != exp.rd_is_fp) return mismatch("rd_is_fp", dut.rd_is_fp, exp.rd_is_fp);
        if (dut.rd_addr != exp.rd_addr) return mismatch("rd_addr", dut.rd_addr, exp.rd_addr);
        if (dut.rd_wdata != exp.rd_wdata) return mismatch("rd_wdata", dut.rd_wdata, exp.rd_wdata);
        if (dut.mem_wmask != exp.mem_wmask) return mismatch("mem_wmask", dut.mem_wmask, exp.mem_wmask);
        if (dut.mem_wmask != 0) {
            if (dut.mem_addr != exp.mem_addr) return mismatch("mem_addr", dut.mem_addr, exp.mem_addr);
            uint64_t mask = (dut.mem_wmask == 0xFF) ? ~0ULL
                            : ((dut.mem_wmask == 0x0F) ? 0xFFFFFFFFULL
                               : ((dut.mem_wmask == 0x03) ? 0xFFFFULL : 0xFFULL));
            if ((dut.mem_wdata & mask) != (exp.mem_wdata & mask))
                return mismatch("mem_wdata", dut.mem_wdata & mask, exp.mem_wdata & mask);
        }
        if (dut.csr_fflags != exp.csr_fflags) return mismatch("csr_fflags", dut.csr_fflags, exp.csr_fflags);
        if (dut.csr_satp != exp.csr_satp) return mismatch("csr_satp", dut.csr_satp, exp.csr_satp);
        if (dut.csr_mstatus != exp.csr_mstatus) return mismatch("csr_mstatus", dut.csr_mstatus, exp.csr_mstatus);
        return {};
    }
};

}  // namespace iss
}  // namespace dv

#endif  // VERIF_SYSTEM_RV32_ISS_HPP
