// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: RenameUnit (Rename)
// Location: verif/Rename/RenameUnit/RenameUnit_tb.cpp
// Derived strictly from RTL Documentation: docs/rtl_docs_db/Rename/RenameUnit.json
//
// Architecture:
//   1. RenameUnit_Generator  : Directed + Corner + Exhaustion + Priority +
//                              GIGO + Weighted Constrained-Random OoO ROB Bank
//   2. RenameUnit_Driver     : Drives DUT input pins with monotonic seq_id
//   3. RenameUnit_InMonitor  : Passive pin-level observer (const VRenameUnit_dv*)
//      RenameUnit_OutMonitor : Passive pin-level observer (const VRenameUnit_dv*)
//   4. RenameUnit_Checker    : Independent spec-derived golden model, invariant
//                              checker, and functional coverage collector
// ============================================================================

#include "VRenameUnit_dv.h"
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
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr int INT_PRF_ENTRIES = 80;
constexpr int FP_PRF_ENTRIES  = 64;
constexpr int FL_DEPTH        = 64;
constexpr int FL_MASK         = FL_DEPTH - 1;
constexpr int NUM_CKPTS       = 4;
constexpr int INT_INIT_FREE   = INT_PRF_ENTRIES - 32;  // 48
constexpr int FP_INIT_FREE    = FP_PRF_ENTRIES - 32;   // 32

inline uint32_t pack4_5b(const std::array<uint8_t, 4>& v) {
    uint32_t r = 0;
    for (int k = 0; k < 4; ++k) r |= (static_cast<uint32_t>(v[k] & 0x1FU) << (5 * k));
    return r;
}
inline uint32_t pack4_7b(const std::array<uint8_t, 4>& v) {
    uint32_t r = 0;
    for (int k = 0; k < 4; ++k) r |= (static_cast<uint32_t>(v[k] & 0x7FU) << (7 * k));
    return r;
}
inline uint32_t pack4_6b(const std::array<uint8_t, 4>& v) {
    uint32_t r = 0;
    for (int k = 0; k < 4; ++k) r |= (static_cast<uint32_t>(v[k] & 0x3FU) << (6 * k));
    return r;
}
inline uint8_t pack4_2b(const std::array<uint8_t, 4>& v) {
    uint8_t r = 0;
    for (int k = 0; k < 4; ++k) r |= static_cast<uint8_t>((v[k] & 0x3U) << (2 * k));
    return r;
}
inline uint16_t pack4_4b(const std::array<uint8_t, 4>& v) {
    uint16_t r = 0;
    for (int k = 0; k < 4; ++k) r |= static_cast<uint16_t>((v[k] & 0xFU) << (4 * k));
    return r;
}

inline uint8_t unpack_5b(uint32_t v, int k) { return static_cast<uint8_t>((v >> (5 * k)) & 0x1FU); }
inline uint8_t unpack_6b(uint32_t v, int k) { return static_cast<uint8_t>((v >> (6 * k)) & 0x3FU); }
inline uint8_t unpack_7b(uint32_t v, int k) { return static_cast<uint8_t>((v >> (7 * k)) & 0x7FU); }
inline uint8_t unpack_2b(uint8_t v, int k)  { return static_cast<uint8_t>((v >> (2 * k)) & 0x03U); }
inline uint8_t unpack_4b(uint16_t v, int k) { return static_cast<uint8_t>((v >> (4 * k)) & 0x0FU); }

inline int popcount4(uint8_t m) {
    int c = 0;
    for (int k = 0; k < 4; ++k) c += ((m >> k) & 1U) ? 1 : 0;
    return c;
}

}  // namespace

// ============================================================================
// Transactions (Input / Output)
// ============================================================================
struct RenameUnit_InTx {
    uint64_t      seq_id            = 0;
    uint64_t      start_cycle       = 0;
    dv::NegPolicy neg_policy        = dv::NegPolicy::NORMAL;
    std::string   desc;

    uint8_t  reset              = 0;
    uint8_t  rn_valid           = 0;
    uint8_t  rn_disp_ready      = 1;
    uint32_t rn_rs1_arch        = 0;
    uint32_t rn_rs2_arch        = 0;
    uint32_t rn_rs3_arch        = 0;
    uint32_t rn_rd_arch         = 0;
    uint8_t  rn_rs1_is_fp       = 0;
    uint8_t  rn_rs2_is_fp       = 0;
    uint8_t  rn_rs3_valid       = 0;
    uint8_t  rn_rd_we           = 0;
    uint8_t  rn_rd_is_fp        = 0;
    uint8_t  rn_is_branch       = 0;

    uint8_t  br_resolve_valid   = 0;
    uint8_t  br_resolve_mispred = 0;
    uint8_t  br_resolve_ckpt_id = 0;

    uint8_t  comm_valid         = 0;
    uint8_t  comm_rd_we         = 0;
    uint8_t  comm_rd_is_fp      = 0;
    uint32_t comm_rd_arch       = 0;
    uint32_t comm_prd_new       = 0;
    uint32_t comm_prd_old       = 0;

    uint8_t  trap_flush_valid   = 0;
};

struct RenameUnit_OutTx {
    uint64_t seq_id          = 0;
    uint64_t complete_cycle  = 0;
    uint64_t latency_cycles  = 0;

    uint8_t  rn_ready        = 0;
    uint8_t  rn_out_valid    = 0;
    uint32_t rn_prs1         = 0;
    uint32_t rn_prs2         = 0;
    uint32_t rn_prs3         = 0;
    uint32_t rn_prd_new      = 0;
    uint32_t rn_prd_old      = 0;
    uint8_t  rn_alloc_rd     = 0;
    uint8_t  rn_ckpt_id      = 0;
    uint16_t rn_ckpt_mask    = 0;
    uint8_t  stall_fl_empty  = 0;
    uint8_t  stall_ckpt_full = 0;
    uint8_t  int_fl_free_cnt = 0;
    uint8_t  fp_fl_free_cnt  = 0;
    uint8_t  ckpt_busy_out   = 0;
};

// ============================================================================
// Spec-Derived RenameUnit Architectural Model (Used independently by Checker,
// and a separate instance inside Generator's ROB stimulus builder)
// ============================================================================
struct RenameSpecModel {
    std::array<uint8_t, 32> spec_int_rat{};
    std::array<uint8_t, 32> spec_fp_rat{};
    std::array<uint8_t, 32> arch_int_rat{};
    std::array<uint8_t, 32> arch_fp_rat{};

    std::array<uint8_t, FL_DEPTH> int_fl_mem{};
    std::array<uint8_t, FL_DEPTH> fp_fl_mem{};
    uint8_t spec_int_fl_head = 0;
    uint8_t arch_int_fl_head = 0;
    uint8_t int_fl_tail      = INT_INIT_FREE;

    uint8_t spec_fp_fl_head  = 0;
    uint8_t arch_fp_fl_head  = 0;
    uint8_t fp_fl_tail       = FP_INIT_FREE;

    uint8_t ckpt_busy = 0;
    std::array<std::array<uint8_t, 32>, NUM_CKPTS> ckpt_int_rat{};
    std::array<std::array<uint8_t, 32>, NUM_CKPTS> ckpt_fp_rat{};
    std::array<uint8_t, NUM_CKPTS>                 ckpt_int_head{};
    std::array<uint8_t, NUM_CKPTS>                 ckpt_fp_head{};
    std::array<uint8_t, NUM_CKPTS>                 ckpt_older_mask{};

    // Track total allocations for wraparound coverage
    uint64_t total_int_allocs = 0;
    uint64_t total_fp_allocs  = 0;

    RenameSpecModel() { reset(); }

    void reset() {
        for (int r = 0; r < 32; ++r) {
            spec_int_rat[r] = static_cast<uint8_t>(r);
            spec_fp_rat[r]  = static_cast<uint8_t>(r);
            arch_int_rat[r] = static_cast<uint8_t>(r);
            arch_fp_rat[r]  = static_cast<uint8_t>(r);
        }
        int_fl_mem.fill(0);
        fp_fl_mem.fill(0);
        for (int i = 0; i < INT_INIT_FREE; ++i) int_fl_mem[i] = static_cast<uint8_t>(32 + i);
        for (int i = 0; i < FP_INIT_FREE; ++i)  fp_fl_mem[i]  = static_cast<uint8_t>(32 + i);
        spec_int_fl_head = 0;
        arch_int_fl_head = 0;
        int_fl_tail      = INT_INIT_FREE;
        spec_fp_fl_head  = 0;
        arch_fp_fl_head  = 0;
        fp_fl_tail       = FP_INIT_FREE;
        ckpt_busy        = 0;
        for (int c = 0; c < NUM_CKPTS; ++c) {
            ckpt_int_rat[c]    = spec_int_rat;
            ckpt_fp_rat[c]     = spec_fp_rat;
            ckpt_int_head[c]   = 0;
            ckpt_fp_head[c]    = 0;
            ckpt_older_mask[c] = 0;
        }
    }

    struct EvalResult {
        RenameUnit_OutTx out{};
        std::array<uint8_t, 32> int_rat_after[4];
        std::array<uint8_t, 32> fp_rat_after[4];
        uint8_t int_head_after[4]{};
        uint8_t fp_head_after[4]{};
        uint8_t ckpt_slot_alloc[4]{};
        uint8_t ckpt_older_pre[4]{};
        bool    eff_int_we[4]{};
        bool    eff_fp_we[4]{};
        bool    eff_br[4]{};
        bool    rn_fire = false;
    };

    EvalResult eval_comb(const RenameUnit_InTx& in) const {
        EvalResult res{};
        uint8_t int_free = static_cast<uint8_t>((int_fl_tail - spec_int_fl_head) & FL_MASK);
        uint8_t fp_free  = static_cast<uint8_t>((fp_fl_tail  - spec_fp_fl_head)  & FL_MASK);
        int free_ckpts   = 4 - popcount4(ckpt_busy);

        int req_int  = 0;
        int req_fp   = 0;
        int req_ckpt = 0;
        for (int k = 0; k < 4; ++k) {
            bool v     = ((in.rn_valid >> k) & 1U) != 0;
            bool rd_we = ((in.rn_rd_we >> k) & 1U) != 0;
            bool rd_fp = ((in.rn_rd_is_fp >> k) & 1U) != 0;
            bool is_br = ((in.rn_is_branch >> k) & 1U) != 0;
            uint8_t rd = unpack_5b(in.rn_rd_arch, k);

            res.eff_int_we[k] = v && rd_we && !rd_fp && (rd != 0);
            res.eff_fp_we[k]  = v && rd_we && rd_fp;
            res.eff_br[k]     = v && is_br;
            if (res.eff_int_we[k]) req_int++;
            if (res.eff_fp_we[k])  req_fp++;
            if (res.eff_br[k])     req_ckpt++;
        }

        bool int_fl_avail = (int_free >= req_int);
        bool fp_fl_avail  = (fp_free >= req_fp);
        bool ckpt_avail   = (free_ckpts >= req_ckpt);

        bool stall_fl   = (in.rn_valid != 0) && (!int_fl_avail || !fp_fl_avail);
        bool stall_ckpt = (in.rn_valid != 0) && (!ckpt_avail);
        bool mispred    = (in.br_resolve_valid != 0) && (in.br_resolve_mispred != 0);
        bool ready      = (in.rn_disp_ready != 0) && int_fl_avail && fp_fl_avail && ckpt_avail &&
                          (in.trap_flush_valid == 0) && !mispred;

        res.out.int_fl_free_cnt = int_free;
        res.out.fp_fl_free_cnt  = fp_free;
        res.out.ckpt_busy_out   = static_cast<uint8_t>(ckpt_busy & 0xFU);
        res.out.stall_fl_empty  = stall_fl ? 1 : 0;
        res.out.stall_ckpt_full = stall_ckpt ? 1 : 0;
        res.out.rn_ready        = ready ? 1 : 0;
        res.out.rn_out_valid    = ready ? static_cast<uint8_t>(in.rn_valid & 0xFU) : 0;
        res.rn_fire             = ready && (in.rn_valid != 0);

        auto cur_int_rat  = spec_int_rat;
        auto cur_fp_rat   = spec_fp_rat;
        uint8_t cur_ih    = spec_int_fl_head;
        uint8_t cur_fh    = spec_fp_fl_head;
        uint8_t cur_cmask = static_cast<uint8_t>(ckpt_busy & 0xFU);

        std::array<uint8_t, 4> prs1{}, prs2{}, prs3{}, prd_new{}, prd_old{}, ckpt_id{}, ckpt_mask{};
        uint8_t alloc_rd = 0;

        for (int k = 0; k < 4; ++k) {
            uint8_t rs1 = unpack_5b(in.rn_rs1_arch, k);
            uint8_t rs2 = unpack_5b(in.rn_rs2_arch, k);
            uint8_t rs3 = unpack_5b(in.rn_rs3_arch, k);
            uint8_t rd  = unpack_5b(in.rn_rd_arch, k);

            bool rs1_fp = ((in.rn_rs1_is_fp >> k) & 1U) != 0;
            bool rs2_fp = ((in.rn_rs2_is_fp >> k) & 1U) != 0;
            bool rs3_v  = ((in.rn_rs3_valid >> k) & 1U) != 0;

            prs1[k] = rs1_fp ? static_cast<uint8_t>(cur_fp_rat[rs1] & 0x3FU)
                             : static_cast<uint8_t>(cur_int_rat[rs1] & 0x7FU);
            prs2[k] = rs2_fp ? static_cast<uint8_t>(cur_fp_rat[rs2] & 0x3FU)
                             : static_cast<uint8_t>(cur_int_rat[rs2] & 0x7FU);
            prs3[k] = rs3_v ? static_cast<uint8_t>(cur_fp_rat[rs3] & 0x3FU) : 0;

            if (res.eff_int_we[k]) {
                alloc_rd  |= static_cast<uint8_t>(1U << k);
                prd_old[k] = static_cast<uint8_t>(cur_int_rat[rd] & 0x7FU);
                prd_new[k] = static_cast<uint8_t>(int_fl_mem[cur_ih & FL_MASK] & 0x7FU);
                cur_int_rat[rd] = prd_new[k];
                cur_ih = static_cast<uint8_t>((cur_ih + 1U) & FL_MASK);
            } else if (res.eff_fp_we[k]) {
                alloc_rd  |= static_cast<uint8_t>(1U << k);
                prd_old[k] = static_cast<uint8_t>(cur_fp_rat[rd] & 0x3FU);
                prd_new[k] = static_cast<uint8_t>(fp_fl_mem[cur_fh & FL_MASK] & 0x3FU);
                cur_fp_rat[rd] = prd_new[k];
                cur_fh = static_cast<uint8_t>((cur_fh + 1U) & FL_MASK);
            } else {
                prd_old[k] = 0;
                prd_new[k] = 0;
            }

            if (res.eff_br[k]) {
                uint8_t slot = 0;
                bool found   = false;
                for (uint8_t c = 0; c < NUM_CKPTS; ++c) {
                    if (((cur_cmask >> c) & 1U) == 0) {
                        slot  = c;
                        found = true;
                        break;
                    }
                }
                ckpt_id[k]          = slot;
                res.ckpt_slot_alloc[k] = slot;
                res.ckpt_older_pre[k]  = cur_cmask;
                if (found) {
                    cur_cmask = static_cast<uint8_t>(cur_cmask | (1U << slot));
                }
            } else {
                ckpt_id[k] = 0;
            }

            ckpt_mask[k]       = cur_cmask;
            res.int_rat_after[k] = cur_int_rat;
            res.fp_rat_after[k]  = cur_fp_rat;
            res.int_head_after[k] = cur_ih;
            res.fp_head_after[k]  = cur_fh;
        }

        res.out.rn_prs1      = pack4_7b(prs1);
        res.out.rn_prs2      = pack4_7b(prs2);
        res.out.rn_prs3      = pack4_6b(prs3);
        res.out.rn_prd_new   = pack4_7b(prd_new);
        res.out.rn_prd_old   = pack4_7b(prd_old);
        res.out.rn_alloc_rd  = alloc_rd;
        res.out.rn_ckpt_id   = pack4_2b(ckpt_id);
        res.out.rn_ckpt_mask = pack4_4b(ckpt_mask);
        return res;
    }

    void step_posedge(const RenameUnit_InTx& in, const EvalResult& ev) {
        if (in.reset != 0) {
            reset();
            return;
        }

        // 1. Commit stage (always runs on !reset)
        auto arch_int_next = arch_int_rat;
        auto arch_fp_next  = arch_fp_rat;
        uint8_t int_tail_next      = int_fl_tail;
        uint8_t arch_int_head_next = arch_int_fl_head;
        uint8_t fp_tail_next       = fp_fl_tail;
        uint8_t arch_fp_head_next  = arch_fp_fl_head;

        for (int k = 0; k < 4; ++k) {
            bool cv     = ((in.comm_valid >> k) & 1U) != 0;
            bool cwe    = ((in.comm_rd_we >> k) & 1U) != 0;
            bool cfp    = ((in.comm_rd_is_fp >> k) & 1U) != 0;
            uint8_t crd = unpack_5b(in.comm_rd_arch, k);
            uint8_t pnew = unpack_7b(in.comm_prd_new, k);
            uint8_t pold = unpack_7b(in.comm_prd_old, k);

            if (cv && cwe && !cfp && (crd != 0)) {
                arch_int_next[crd] = static_cast<uint8_t>(pnew & 0x7FU);
                int_fl_mem[int_tail_next & FL_MASK] = static_cast<uint8_t>(pold & 0x7FU);
                int_tail_next      = static_cast<uint8_t>((int_tail_next + 1U) & FL_MASK);
                arch_int_head_next = static_cast<uint8_t>((arch_int_head_next + 1U) & FL_MASK);
            } else if (cv && cwe && cfp) {
                arch_fp_next[crd] = static_cast<uint8_t>(pnew & 0x3FU);
                fp_fl_mem[fp_tail_next & FL_MASK] = static_cast<uint8_t>(pold & 0x3FU);
                fp_tail_next      = static_cast<uint8_t>((fp_tail_next + 1U) & FL_MASK);
                arch_fp_head_next = static_cast<uint8_t>((arch_fp_head_next + 1U) & FL_MASK);
            }
        }

        arch_int_rat     = arch_int_next;
        arch_fp_rat      = arch_fp_next;
        int_fl_tail      = int_tail_next;
        arch_int_fl_head = arch_int_head_next;
        fp_fl_tail       = fp_tail_next;
        arch_fp_fl_head  = arch_fp_head_next;

        // 2. Speculative state update: Trap > Mispredict > Normal (Resolve + Rename)
        bool br_mispred = (in.br_resolve_valid != 0) && (in.br_resolve_mispred != 0);
        bool br_correct = (in.br_resolve_valid != 0) && (in.br_resolve_mispred == 0);
        uint8_t res_id  = static_cast<uint8_t>(in.br_resolve_ckpt_id & 0x3U);

        if (in.trap_flush_valid != 0) {
            spec_int_rat     = arch_int_next;
            spec_fp_rat      = arch_fp_next;
            spec_int_fl_head = arch_int_head_next;
            spec_fp_fl_head  = arch_fp_head_next;
            ckpt_busy        = 0;
        } else if (br_mispred) {
            spec_int_rat     = ckpt_int_rat[res_id];
            spec_fp_rat      = ckpt_fp_rat[res_id];
            spec_int_fl_head = ckpt_int_head[res_id];
            spec_fp_fl_head  = ckpt_fp_head[res_id];
            ckpt_busy        = static_cast<uint8_t>(ckpt_older_mask[res_id] & 0xFU);
        } else {
            uint8_t clear_mask = br_correct ? static_cast<uint8_t>(1U << res_id) : 0;
            uint8_t next_busy  = static_cast<uint8_t>(ckpt_busy & ~clear_mask & 0xFU);

            if (br_correct) {
                for (int c = 0; c < NUM_CKPTS; ++c) {
                    ckpt_older_mask[c] = static_cast<uint8_t>(ckpt_older_mask[c] & ~clear_mask & 0xFU);
                }
            }

            if (ev.rn_fire) {
                spec_int_rat     = ev.int_rat_after[3];
                spec_fp_rat      = ev.fp_rat_after[3];
                spec_int_fl_head = ev.int_head_after[3];
                spec_fp_fl_head  = ev.fp_head_after[3];

                for (int k = 0; k < 4; ++k) {
                    if (ev.eff_int_we[k]) total_int_allocs++;
                    if (ev.eff_fp_we[k])  total_fp_allocs++;
                    if (ev.eff_br[k]) {
                        uint8_t c = ev.ckpt_slot_alloc[k];
                        ckpt_int_rat[c]    = ev.int_rat_after[k];
                        ckpt_fp_rat[c]     = ev.fp_rat_after[k];
                        ckpt_int_head[c]   = ev.int_head_after[k];
                        ckpt_fp_head[c]    = ev.fp_head_after[k];
                        ckpt_older_mask[c] = static_cast<uint8_t>(ev.ckpt_older_pre[k] & ~clear_mask & 0xFU);
                        next_busy          = static_cast<uint8_t>(next_busy | (1U << c));
                    }
                }
            }
            ckpt_busy = next_busy;
        }
    }
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + Exhaustion + Priority + GIGO + Random ROB
// ============================================================================
class RenameUnit_Generator {
public:
    std::queue<RenameUnit_InTx> tx_queue;

private:
    struct RobEntry {
        uint64_t inst_id  = 0;
        bool     rd_we    = false;
        bool     rd_is_fp = false;
        uint8_t  rd_arch  = 0;
        uint8_t  prd_new  = 0;
        uint8_t  prd_old  = 0;
        bool     is_br    = false;
        uint8_t  ckpt_id  = 0;
        bool     br_resolved = false;
    };

    struct StimEnv {
        RenameSpecModel      m;
        std::deque<RobEntry> rob;
        uint64_t             next_inst_id = 1;

        void reset() {
            m.reset();
            rob.clear();
        }

        // Fill commit ports from oldest ROB entries (up to max_retire, stopping
        // at unresolved branches so we never retire past an unresolved branch).
        int fill_commits(RenameUnit_InTx& tx, int max_retire) const {
            std::array<uint8_t, 4> rd_arch{}, prd_new{}, prd_old{};
            uint8_t cvalid = 0, cwe = 0, cfp = 0;
            int cnt = 0;
            for (int k = 0; k < max_retire && k < 4 && static_cast<size_t>(k) < rob.size(); ++k) {
                const auto& e = rob[static_cast<size_t>(k)];
                if (e.is_br && !e.br_resolved) break;
                cvalid |= static_cast<uint8_t>(1U << k);
                if (e.rd_we)    cwe |= static_cast<uint8_t>(1U << k);
                if (e.rd_is_fp) cfp |= static_cast<uint8_t>(1U << k);
                rd_arch[k] = e.rd_arch;
                prd_new[k] = e.prd_new;
                prd_old[k] = e.prd_old;
                cnt++;
            }
            tx.comm_valid    = cvalid;
            tx.comm_rd_we    = cwe;
            tx.comm_rd_is_fp = cfp;
            tx.comm_rd_arch  = pack4_5b(rd_arch);
            tx.comm_prd_new  = pack4_7b(prd_new);
            tx.comm_prd_old  = pack4_7b(prd_old);
            return cnt;
        }

        std::vector<uint8_t> active_ckpts() const {
            std::vector<uint8_t> out;
            for (const auto& e : rob) {
                if (e.is_br && !e.br_resolved) out.push_back(e.ckpt_id);
            }
            return out;
        }

        void apply_tx(const RenameUnit_InTx& tx) {
            if (tx.reset != 0) {
                reset();
                return;
            }
            auto ev = m.eval_comb(tx);

            // Pop committed entries from ROB
            int popped = popcount4(tx.comm_valid);
            for (int i = 0; i < popped && !rob.empty(); ++i) rob.pop_front();

            // Speculative update on ROB matching RenameUnit priority
            bool mispred = (tx.br_resolve_valid != 0) && (tx.br_resolve_mispred != 0);
            bool correct = (tx.br_resolve_valid != 0) && (tx.br_resolve_mispred == 0);
            uint8_t rid  = static_cast<uint8_t>(tx.br_resolve_ckpt_id & 0x3U);

            if (tx.trap_flush_valid != 0) {
                rob.clear();
            } else if (mispred) {
                // Keep everything up to and including the mispredicting branch (it is now resolved)
                for (size_t i = 0; i < rob.size(); ++i) {
                    if (rob[i].is_br && !rob[i].br_resolved && rob[i].ckpt_id == rid) {
                        rob[i].br_resolved = true;
                        rob.resize(i + 1);
                        break;
                    }
                }
            } else {
                if (correct) {
                    for (auto& e : rob) {
                        if (e.is_br && !e.br_resolved && e.ckpt_id == rid) {
                            e.br_resolved = true;
                            break;
                        }
                    }
                }
                if (ev.rn_fire) {
                    for (int k = 0; k < 4; ++k) {
                        if (((tx.rn_valid >> k) & 1U) == 0) continue;
                        RobEntry e{};
                        e.inst_id     = next_inst_id++;
                        e.rd_we       = ((ev.out.rn_alloc_rd >> k) & 1U) != 0;
                        e.rd_is_fp    = ((tx.rn_rd_is_fp >> k) & 1U) != 0;
                        e.rd_arch     = unpack_5b(tx.rn_rd_arch, k);
                        e.prd_new     = unpack_7b(ev.out.rn_prd_new, k);
                        e.prd_old     = unpack_7b(ev.out.rn_prd_old, k);
                        e.is_br       = ev.eff_br[k];
                        e.ckpt_id     = unpack_2b(ev.out.rn_ckpt_id, k);
                        e.br_resolved = false;
                        rob.push_back(e);
                    }
                }
            }
            m.step_posedge(tx, ev);
        }
    };

    void emit(StimEnv& env, RenameUnit_InTx tx) {
        env.apply_tx(tx);
        tx_queue.push(std::move(tx));
    }

    void emit_reset(StimEnv& env, int cycles, const std::string& desc = "Reset") {
        for (int i = 0; i < cycles; ++i) {
            RenameUnit_InTx tx{};
            tx.reset = 1;
            tx.desc  = desc;
            emit(env, tx);
        }
    }

    void drain_rob(StimEnv& env) {
        // Resolve any remaining branches correctly, then commit all ROB entries
        while (!env.rob.empty()) {
            RenameUnit_InTx tx{};
            tx.rn_disp_ready = 1;
            auto ckpts = env.active_ckpts();
            if (!ckpts.empty()) {
                tx.br_resolve_valid   = 1;
                tx.br_resolve_mispred = 0;
                tx.br_resolve_ckpt_id = ckpts.front();
            }
            env.fill_commits(tx, 4);
            tx.desc = "DrainROB";
            emit(env, tx);
        }
    }

public:
    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        StimEnv env;

        // --------------------------------------------------------------------
        // PHASE 1: Reset & Identity RAT Verification (all x0..x31 & f0..f31)
        // --------------------------------------------------------------------
        emit_reset(env, 3, "InitialReset");
        for (int base = 0; base < 32; base += 4) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            std::array<uint8_t, 4> r1{}, r2{}, r3{};
            for (int k = 0; k < 4; ++k) {
                r1[k] = static_cast<uint8_t>(base + k);
                r2[k] = static_cast<uint8_t>(base + k);
                r3[k] = static_cast<uint8_t>(base + k);
            }
            tx.rn_rs1_arch  = pack4_5b(r1);
            tx.rn_rs2_arch  = pack4_5b(r2);
            tx.rn_rs3_arch  = pack4_5b(r3);
            tx.rn_rs1_is_fp = 0x0;  // INT rs1
            tx.rn_rs2_is_fp = 0xF;  // FP rs2
            tx.rn_rs3_valid = ((base / 4) % 2 == 0) ? 0xF : 0x0;  // Alternate masked & valid rs3
            tx.desc         = "InitRAT_Check";
            emit(env, tx);
        }

        // --------------------------------------------------------------------
        // PHASE 2: x0 Hardwiring vs f0 Writability
        // --------------------------------------------------------------------
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0x0;  // INT x0 writes across all 4 lanes
            tx.rn_rd_arch    = pack4_5b({0, 0, 0, 0});
            tx.rn_rs1_arch   = pack4_5b({0, 0, 0, 0});
            tx.rn_rs2_arch   = pack4_5b({0, 0, 0, 0});
            tx.desc          = "Dir_x0_Hardwired";
            emit(env, tx);
        }
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0xF;  // FP f0 writes across all 4 lanes (WAW + RAW chain)
            tx.rn_rd_arch    = pack4_5b({0, 0, 0, 0});
            tx.rn_rs1_arch   = pack4_5b({0, 0, 0, 0});
            tx.rn_rs2_arch   = pack4_5b({0, 0, 0, 0});
            tx.rn_rs3_arch   = pack4_5b({0, 0, 0, 0});
            tx.rn_rs1_is_fp  = 0xF;
            tx.rn_rs2_is_fp  = 0xF;
            tx.rn_rs3_valid  = 0xF;
            tx.desc          = "Dir_f0_WritableChain";
            emit(env, tx);
        }

        // --------------------------------------------------------------------
        // PHASE 3: All 6 Intra-Bundle RAW/WAW Pairs (INT, FP+rs3, Isolation, Sparse)
        // --------------------------------------------------------------------
        {
            // INT 4-lane chain on x5 -> exercises (0->1),(0->2),(0->3),(1->2),(1->3),(2->3)
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_arch    = pack4_5b({5, 5, 5, 5});
            tx.rn_rs1_arch   = pack4_5b({5, 5, 5, 5});
            tx.rn_rs2_arch   = pack4_5b({5, 5, 5, 5});
            tx.desc          = "Dir_INT_All6Pairs_Chain";
            emit(env, tx);
        }
        {
            // Explicit distinct pair test: lane0 writes x1, lane1 writes x2, lane2 reads x1 & x2 writes x1,
            // lane3 reads x1 (from lane2) & x2 (from lane1) writes x2
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_arch    = pack4_5b({1, 2, 1, 2});
            tx.rn_rs1_arch   = pack4_5b({1, 1, 1, 1});
            tx.rn_rs2_arch   = pack4_5b({2, 2, 2, 2});
            tx.desc          = "Dir_INT_CrossPairs";
            emit(env, tx);
        }
        {
            // FP 4-lane FMA chain on f7 -> exercises all 6 pairs on rs1, rs2, rs3 & WAW
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0xF;
            tx.rn_rs1_is_fp  = 0xF;
            tx.rn_rs2_is_fp  = 0xF;
            tx.rn_rs3_valid  = 0xF;
            tx.rn_rd_arch    = pack4_5b({7, 7, 7, 7});
            tx.rn_rs1_arch   = pack4_5b({7, 7, 7, 7});
            tx.rn_rs2_arch   = pack4_5b({7, 7, 7, 7});
            tx.rn_rs3_arch   = pack4_5b({7, 7, 7, 7});
            tx.desc          = "Dir_FP_FMA_All6Pairs";
            emit(env, tx);
        }
        {
            // INT/FP Register File Isolation (same index 3 in both files)
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0b0100;  // lane 2 writes f3; lanes 0,1,3 write INT
            tx.rn_rs1_is_fp  = 0b0010;  // lane 1 reads f3 (must NOT get lane0 x3!)
            tx.rn_rs2_is_fp  = 0b1000;  // lane 3 reads f3 (MUST get lane2 f3!) and rs1=x3 (from lane0!)
            tx.rn_rs3_valid  = 0b1010;  // lane 1 reads old f3, lane 3 reads lane2 f3
            tx.rn_rd_arch    = pack4_5b({3, 4, 3, 6});
            tx.rn_rs1_arch   = pack4_5b({3, 3, 3, 3});
            tx.rn_rs2_arch   = pack4_5b({3, 3, 3, 3});
            tx.rn_rs3_arch   = pack4_5b({3, 3, 3, 3});
            tx.desc          = "Dir_INT_FP_Isolation";
            emit(env, tx);
        }
        {
            // Sparse valid mask with garbage we/branch on invalid lanes
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b1010;  // lanes 0 and 2 invalid!
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_is_branch  = 0b0101;  // branches ONLY on invalid lanes -> must NOT alloc ckpt!
            tx.rn_rd_arch    = pack4_5b({8, 9, 10, 9});
            tx.rn_rs1_arch   = pack4_5b({8, 8, 9, 9});  // lane 3 reads x9 from lane 1 (not lane 2)
            tx.rn_rs2_arch   = pack4_5b({8, 9, 10, 10});
            tx.desc          = "Dir_SparseValid";
            emit(env, tx);
        }

        // --------------------------------------------------------------------
        // PHASE 4: Downstream Backpressure (rn_disp_ready = 0)
        // --------------------------------------------------------------------
        for (int hold = 0; hold < 3; ++hold) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = (hold == 2) ? 1 : 0;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_arch    = pack4_5b({11, 12, 13, 14});
            tx.rn_rs1_arch   = pack4_5b({11, 11, 12, 13});
            tx.rn_is_branch  = 0b0001;
            tx.desc          = (hold < 2) ? "Dir_DispStall" : "Dir_DispResume";
            emit(env, tx);
        }
        drain_rob(env);

        // --------------------------------------------------------------------
        // PHASE 5: 4-Slot Branch Checkpoints, JAL/JALR Save, Full Stall, OOO Resolve & Nested Mispredict
        // --------------------------------------------------------------------
        {
            // Single bundle with 4 branches, each also writing a destination register (JAL/JALR)
            // Lane 0: JAL x10 (ckpt 0)
            // Lane 1: JALR x11, x10 (ckpt 1)
            // Lane 2: JAL x12 (ckpt 2)
            // Lane 3: JALR x13, x12 (ckpt 3)
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_is_branch  = 0xF;
            tx.rn_rd_arch    = pack4_5b({10, 11, 12, 13});
            tx.rn_rs1_arch   = pack4_5b({1, 10, 11, 12});
            tx.desc          = "Dir_4Br_SingleBundle_JAL";
            emit(env, tx);
        }
        {
            // All 4 checkpoints busy -> branch bundle MUST stall with stall_ckpt_full=1
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0011;
            tx.rn_is_branch  = 0b0010;
            tx.rn_rd_arch    = pack4_5b({14, 15, 0, 0});
            tx.desc          = "Dir_StallCkptFull";
            emit(env, tx);
        }
        {
            // All 4 checkpoints busy -> non-branch bundle MUST succeed!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_is_branch  = 0x0;
            tx.rn_rd_arch    = pack4_5b({16, 17, 18, 19});
            tx.rn_rs1_arch   = pack4_5b({10, 11, 12, 13});
            tx.desc          = "Dir_NonBr_WhileCkptFull";
            emit(env, tx);
        }
        {
            // Out-of-order correct resolve of slot 2 (younger than 0 and 1, older than 3)
            // AND simultaneously present a 2-branch bundle -> only 0 free in ckpt_busy_q! Must stall!
            RenameUnit_InTx tx{};
            tx.rn_valid           = 0b0011;
            tx.rn_disp_ready      = 1;
            tx.rn_is_branch       = 0b0011;
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 0;
            tx.br_resolve_ckpt_id = 2;
            tx.desc               = "Dir_OOOResolve2_PlusStall";
            emit(env, tx);
        }
        {
            // Now slot 2 is free (ckpt_busy = 1011).
            // Test partial shortage: 1 free slot, bundle wants 2 branches -> stall_ckpt_full=1!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0101;
            tx.rn_disp_ready = 1;
            tx.rn_is_branch  = 0b0101;
            tx.desc          = "Dir_PartialCkptShortage";
            emit(env, tx);
        }
        {
            // Same-cycle correct resolve of slot 0 + 1-branch bundle -> allocates slot 2 (lowest free in ckpt_busy_q=1011),
            // and ckpt_older_mask[2] must have slot 0 cleared (leaving slots 1 & 3)!
            RenameUnit_InTx tx{};
            tx.rn_valid           = 0b0011;
            tx.rn_disp_ready      = 1;
            tx.rn_rd_we           = 0b0011;
            tx.rn_is_branch       = 0b0001;
            tx.rn_rd_arch         = pack4_5b({20, 21, 0, 0});
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 0;
            tx.br_resolve_ckpt_id = 0;
            tx.desc               = "Dir_SameCycle_Resolve0_AllocBr2";
            emit(env, tx);
        }
        {
            // Speculative writes after branch slot 2
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0b1100;
            tx.rn_rd_arch    = pack4_5b({10, 11, 2, 3});
            tx.desc          = "Dir_SpecWrites_AfterBr";
            emit(env, tx);
        }
        {
            // Mispredict of slot 3 (older than slot 2, younger than slot 1!) + same-cycle commit of older inst (slot 0)!
            // Also try to rename in same cycle -> rn_ready must be 0!
            RenameUnit_InTx tx{};
            tx.rn_valid           = 0xF;
            tx.rn_disp_ready      = 1;
            tx.rn_rd_we           = 0xF;
            tx.rn_rd_arch         = pack4_5b({22, 23, 24, 25});
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 3;
            env.fill_commits(tx, 1);  // Retires lane 0 (JAL x10, already resolved!)
            tx.desc               = "Dir_Mispred3_KeepOlder1_Squash2_Commit";
            emit(env, tx);
        }
        {
            // Verify post-mispredict state: x10..x13 keep JAL/JALR values, x20/x21/f2/f3 rolled back,
            // and ckpt_busy_out == 0010 (slot 1 still alive!)
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rs1_arch   = pack4_5b({10, 11, 12, 13});
            tx.rn_rs2_arch   = pack4_5b({20, 21, 2, 3});
            tx.rn_rs2_is_fp  = 0b1100;
            tx.desc          = "Dir_VerifyPostMispred3";
            emit(env, tx);
        }
        {
            // Now mispredict the surviving older branch (slot 1, JALR x11)!
            // Must preserve x11's JALR write, roll back x12 & x13, and clear ckpt_busy to 0!
            RenameUnit_InTx tx{};
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 1;
            tx.desc               = "Dir_MispredOlder1";
            emit(env, tx);
        }
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rs1_arch   = pack4_5b({10, 11, 12, 13});
            tx.desc          = "Dir_VerifyPostMispred1";
            emit(env, tx);
        }
        drain_rob(env);

        // --------------------------------------------------------------------
        // PHASE 5B: Multi-Branch + Same-Cycle Resolve + Mispredict of Newly Allocated Branch
        // (Proves ckpt_older_mask clears same-cycle resolved bit; no zombie slot resurrection!)
        // --------------------------------------------------------------------
        {
            // Allocate slots 0 and 2? First allocate slots 0, 1, 2
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0111;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0111;
            tx.rn_is_branch  = 0b0111;
            tx.rn_rd_arch    = pack4_5b({1, 2, 3, 0});
            tx.desc          = "Dir_ZombieTest_Alloc012";
            emit(env, tx);
        }
        {
            // Resolve slot 1 correctly -> ckpt_busy = 0101 (slots 0 & 2 busy; slots 1 & 3 free)
            RenameUnit_InTx tx{};
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 0;
            tx.br_resolve_ckpt_id = 1;
            tx.desc               = "Dir_ZombieTest_Resolve1";
            emit(env, tx);
        }
        {
            // Same cycle: resolve slot 0 correctly AND allocate TWO branches in lanes 0 & 3!
            // Lane 0 -> slot 1 (older_mask = 0100, bit 0 cleared!)
            // Lane 3 -> slot 3 (older_mask = 0110, bit 0 cleared!)
            // Lane 3 also writes x3 (WAW over lane 0's x3) to test post-lane-3 JALR save!
            RenameUnit_InTx tx{};
            tx.rn_valid           = 0xF;
            tx.rn_disp_ready      = 1;
            tx.rn_rd_we           = 0xF;
            tx.rn_rd_is_fp        = 0b0100;  // lane 2 writes f5
            tx.rn_is_branch       = 0b1001;  // lanes 0 and 3 are branches
            tx.rn_rd_arch         = pack4_5b({3, 4, 5, 3});
            tx.rn_rs1_arch        = pack4_5b({3, 3, 5, 3});
            tx.rn_rs1_is_fp       = 0b0100;
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 0;
            tx.br_resolve_ckpt_id = 0;
            tx.desc               = "Dir_ZombieTest_Resolve0_Alloc1And3";
            emit(env, tx);
        }
        {
            // Mispredict slot 3 -> ckpt_busy MUST become 0110 (slots 1 & 2, NOT 0111!)
            RenameUnit_InTx tx{};
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 3;
            tx.desc               = "Dir_ZombieTest_Mispred3";
            emit(env, tx);
        }
        {
            // Mispredict slot 1 -> ckpt_busy MUST become 0100 (slot 2 ONLY, NOT 0101!)
            RenameUnit_InTx tx{};
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 1;
            tx.desc               = "Dir_ZombieTest_Mispred1";
            emit(env, tx);
        }
        drain_rob(env);

        // --------------------------------------------------------------------
        // PHASE 6: INT & FP Free List Exhaustion, Simultaneous FL+CKPT Stall,
        //          Same-Cycle Commit-at-Zero Non-Bypass, & Wraparound
        // --------------------------------------------------------------------
        // Deplete INT FL from 48 down to 2 (11 bundles * 4 + 1 bundle * 2 = 46)
        for (int b = 0; b < 12; ++b) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = (b < 11) ? 0xF : 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = tx.rn_valid;
            tx.rn_rd_arch    = pack4_5b({static_cast<uint8_t>(1 + (b % 30)),
                                         static_cast<uint8_t>(2 + (b % 29)),
                                         static_cast<uint8_t>(3 + (b % 28)),
                                         static_cast<uint8_t>(4 + (b % 27))});
            tx.desc          = "Dir_INT_FL_Drain";
            emit(env, tx);
        }
        {
            // Partial INT FL shortage: 2 free, request 3 -> stall_fl_empty=1, rn_ready=0!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0111;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0111;
            tx.rn_rd_arch    = pack4_5b({1, 2, 3, 0});
            tx.desc          = "Dir_INT_FL_PartialStall";
            emit(env, tx);
        }
        {
            // Consume final 2 INT regs (int_fl_free_cnt -> 0) AND fill all 4 checkpoints simultaneously!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0011;
            tx.rn_is_branch  = 0xF;
            tx.rn_rd_arch    = pack4_5b({1, 2, 0, 0});
            tx.desc          = "Dir_INT_FL_HitZero_And_4Ckpts";
            emit(env, tx);
        }
        {
            // Simultaneous stall_fl_empty=1 AND stall_ckpt_full=1!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0001;
            tx.rn_is_branch  = 0b0010;
            tx.rn_rd_arch    = pack4_5b({5, 0, 0, 0});
            tx.desc          = "Dir_Simultaneous_FL_And_Ckpt_Stall";
            emit(env, tx);
        }
        {
            // At 0 INT free: commit 4 older INT insts while requesting 1 INT reg -> MUST still stall this cycle!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0001;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0001;
            tx.rn_rd_arch    = pack4_5b({5, 0, 0, 0});
            env.fill_commits(tx, 4);
            tx.desc          = "Dir_INT_FL_Zero_SameCycleCommitStillStalls";
            emit(env, tx);
        }
        {
            // Next cycle: int_fl_free_cnt == 4 -> same request now SUCCEEDS and pops reclaimed tag!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0001;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0001;
            tx.rn_rd_arch    = pack4_5b({5, 0, 0, 0});
            tx.desc          = "Dir_INT_FL_ReclaimedNextCycleOK";
            emit(env, tx);
        }
        {
            // Drain down to 0 again (use 3 regs? we have 3 free left -> allocate 3 to hit 0)
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0111;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0111;
            tx.rn_rd_arch    = pack4_5b({6, 7, 8, 0});
            tx.desc          = "Dir_INT_FL_BackToZero";
            emit(env, tx);
        }
        {
            // At 0 INT free: x0-write + FP-write bundle SUCCEEDS!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0011;
            tx.rn_rd_is_fp   = 0b0010;  // lane 0 writes x0 (no alloc), lane 1 writes f1 (FP alloc)
            tx.rn_rd_arch    = pack4_5b({0, 1, 0, 0});
            tx.desc          = "Dir_INT_FL_Zero_FP_And_x0_OK";
            emit(env, tx);
        }
        drain_rob(env);

        // Now deplete FP FL from 32 down to 1 (7*4 + 3 = 31)
        for (int b = 0; b < 8; ++b) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = (b < 7) ? 0xF : 0b0111;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = tx.rn_valid;
            tx.rn_rd_is_fp   = tx.rn_valid;
            tx.rn_rd_arch    = pack4_5b({static_cast<uint8_t>((b * 4 + 0) & 31),
                                         static_cast<uint8_t>((b * 4 + 1) & 31),
                                         static_cast<uint8_t>((b * 4 + 2) & 31),
                                         static_cast<uint8_t>((b * 4 + 3) & 31)});
            tx.desc          = "Dir_FP_FL_Drain";
            emit(env, tx);
        }
        {
            // Partial FP FL shortage: 1 free, request 2 -> stall_fl_empty=1!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0011;
            tx.rn_rd_is_fp   = 0b0011;
            tx.rn_rd_arch    = pack4_5b({10, 11, 0, 0});
            tx.desc          = "Dir_FP_FL_PartialStall";
            emit(env, tx);
        }
        {
            // Consume last FP reg (fp_fl_free_cnt -> 0)
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0001;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0001;
            tx.rn_rd_is_fp   = 0b0001;
            tx.rn_rd_arch    = pack4_5b({12, 0, 0, 0});
            tx.desc          = "Dir_FP_FL_HitZero";
            emit(env, tx);
        }
        {
            // At 0 FP free: INT-only bundle SUCCEEDS!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0011;
            tx.rn_rd_arch    = pack4_5b({15, 16, 0, 0});
            tx.desc          = "Dir_FP_FL_Zero_INT_OK";
            emit(env, tx);
        }
        {
            // At 0 FP free: same-cycle FP commit + FP alloc -> still stalls on cycle T!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0001;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0001;
            tx.rn_rd_is_fp   = 0b0001;
            tx.rn_rd_arch    = pack4_5b({13, 0, 0, 0});
            env.fill_commits(tx, 4);
            tx.desc          = "Dir_FP_FL_Zero_SameCycleCommitStillStalls";
            emit(env, tx);
        }
        {
            // Cycle T+1: FP alloc succeeds with reclaimed tag!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0001;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0001;
            tx.rn_rd_is_fp   = 0b0001;
            tx.rn_rd_arch    = pack4_5b({13, 0, 0, 0});
            tx.desc          = "Dir_FP_FL_ReclaimedNextCycleOK";
            emit(env, tx);
        }
        drain_rob(env);

        // Force both INT and FP Free List pointers to wrap past 64!
        for (int iter = 0; iter < 20; ++iter) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = (iter % 2 == 0) ? 0x0 : 0xF;
            tx.rn_rd_arch    = pack4_5b({static_cast<uint8_t>(1 + (iter % 15)),
                                         static_cast<uint8_t>(1 + (iter % 15)),
                                         static_cast<uint8_t>(16 + (iter % 15)),
                                         static_cast<uint8_t>(16 + (iter % 15))});
            tx.rn_rs1_arch   = tx.rn_rd_arch;
            tx.rn_rs1_is_fp  = tx.rn_rd_is_fp;
            env.fill_commits(tx, 4);
            tx.desc          = "Dir_FL_Wraparound";
            emit(env, tx);
        }
        drain_rob(env);

        // --------------------------------------------------------------------
        // PHASE 7: Trap Flush, Same-Cycle Commit+Trap, & Trap > Mispredict > Rename Priority
        // --------------------------------------------------------------------
        {
            // Create 4 retiring INT WAW instructions on x4, then speculative branch + writes
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_arch    = pack4_5b({4, 4, 4, 4});
            tx.desc          = "Dir_MultiLaneWAW_Setup";
            emit(env, tx);
        }
        {
            // Speculative branch + INT/FP writes that should be flushed by trap
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0b1100;
            tx.rn_is_branch  = 0b0011;
            tx.rn_rd_arch    = pack4_5b({4, 5, 6, 7});
            tx.desc          = "Dir_SpecBeforeTrap";
            emit(env, tx);
        }
        {
            // Simultaneous: 4-lane WAW commit + trap_flush_valid + br_resolve_mispred + incoming rn_valid!
            // Priority MUST be: Trap > Mispredict > Rename, and Trap MUST include same-cycle 4-lane WAW commit!
            RenameUnit_InTx tx{};
            tx.rn_valid           = 0xF;
            tx.rn_disp_ready      = 1;
            tx.rn_rd_we           = 0xF;
            tx.rn_rd_arch         = pack4_5b({8, 9, 10, 11});
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 0;
            tx.trap_flush_valid   = 1;
            env.fill_commits(tx, 4);  // All 4 WAW x4 commits!
            tx.desc               = "Dir_Priority_TrapOverMispred_With4WAWCommit";
            emit(env, tx);
        }
        {
            // Verify post-trap state: int_fl_free_cnt=48, fp_fl_free_cnt=32, ckpt_busy=0,
            // x4 has the 4th committed prd_new, x5/f6/f7 rolled back!
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rs1_arch   = pack4_5b({4, 5, 6, 7});
            tx.rn_rs1_is_fp  = 0b1100;
            tx.desc          = "Dir_VerifyPostTrap";
            emit(env, tx);
        }
        drain_rob(env);

        // 4-lane FP WAW commit on f0 + same-cycle trap_flush_valid
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0xF;
            tx.rn_rd_arch    = pack4_5b({0, 0, 0, 0});
            tx.desc          = "Dir_FP_f0_4WAW_Setup";
            emit(env, tx);
        }
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0b0011;
            tx.rn_rd_is_fp   = 0b0011;
            tx.rn_rd_arch    = pack4_5b({0, 1, 0, 0});
            tx.desc          = "Dir_FP_SpecBeforeTrap";
            emit(env, tx);
        }
        {
            RenameUnit_InTx tx{};
            tx.trap_flush_valid = 1;
            env.fill_commits(tx, 4);  // Retires 4 f0 WAW writes on trap cycle!
            tx.desc             = "Dir_FP_f0_4WAW_Commit_Plus_Trap";
            emit(env, tx);
        }
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0011;
            tx.rn_disp_ready = 1;
            tx.rn_rs1_arch   = pack4_5b({0, 1, 0, 0});
            tx.rn_rs1_is_fp  = 0b0011;
            tx.desc          = "Dir_FP_VerifyPostTrap";
            emit(env, tx);
        }
        drain_rob(env);

        // --------------------------------------------------------------------
        // PHASE 8: Negative / GIGO / Idle-Garbage / Mid-Flight Reset
        // --------------------------------------------------------------------
        {
            // Idle (rn_valid=0) with garbage rd_we=0xF, is_branch=0xF, rs3_valid=0x0
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0x0;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0b1010;
            tx.rn_is_branch  = 0xF;
            tx.rn_rs1_arch   = 0xFFFFF;
            tx.rn_rs2_arch   = 0xAAAAA;
            tx.rn_rs3_arch   = 0x55555;
            tx.rn_rd_arch    = 0xFFFFF;
            tx.neg_policy    = dv::NegPolicy::DOC_ERROR;
            tx.desc          = "GIGO_IdleGarbageInputs";
            emit(env, tx);
        }
        {
            // Commit x0 with comm_rd_we=1 (DOC_ERROR: x0 must never enter Free List or alter arch_int_rat[0])
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0x0;
            tx.rn_disp_ready = 1;
            tx.comm_valid    = 0b0001;
            tx.comm_rd_we    = 0b0001;
            tx.comm_rd_is_fp = 0b0000;
            tx.comm_rd_arch  = pack4_5b({0, 0, 0, 0});
            tx.comm_prd_new  = pack4_7b({55, 0, 0, 0});
            tx.comm_prd_old  = pack4_7b({66, 0, 0, 0});
            tx.neg_policy    = dv::NegPolicy::DOC_ERROR;
            tx.desc          = "Neg_CommitX0_Suppressed";
            // Do not pop ROB since ROB is empty
            auto ev = env.m.eval_comb(tx);
            env.m.step_posedge(tx, ev);
            tx_queue.push(tx);
        }
        {
            // Verify x0 still maps to p0 and int_fl_free_cnt still 48
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0b0001;
            tx.rn_disp_ready = 1;
            tx.rn_rs1_arch   = pack4_5b({0, 0, 0, 0});
            tx.desc          = "Verify_X0_AfterCommitX0";
            emit(env, tx);
        }
        // Create busy state then hit mid-flight reset with everything asserted simultaneously!
        {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_is_branch  = 0xF;
            tx.rn_rd_arch    = pack4_5b({1, 2, 3, 4});
            tx.desc          = "PreMidFlightReset";
            emit(env, tx);
        }
        {
            RenameUnit_InTx tx{};
            tx.reset              = 1;
            tx.rn_valid           = 0xF;
            tx.rn_disp_ready      = 1;
            tx.rn_rd_we           = 0xF;
            tx.rn_is_branch       = 0xF;
            tx.br_resolve_valid   = 1;
            tx.br_resolve_mispred = 1;
            tx.trap_flush_valid   = 1;
            tx.desc               = "MidFlightReset";
            emit(env, tx);
        }

        // --------------------------------------------------------------------
        // PHASE 9: Weighted Constrained-Random OoO Execution Stress
        // --------------------------------------------------------------------
        enum class RandMode : uint8_t {
            NORMAL_MIXED,
            HOTSPOT_RAW_WAW,
            DRAIN_INT_FL,
            DRAIN_FP_FL,
            BRANCH_STORM,
            BACKPRESSURE,
            TRAP_FLUSH,
            IDLE_BUBBLE
        };
        dv::WeightedPicker<RandMode> picker;
        picker.add(RandMode::NORMAL_MIXED,    42)
              .add(RandMode::HOTSPOT_RAW_WAW, 18)
              .add(RandMode::DRAIN_INT_FL,     8)
              .add(RandMode::DRAIN_FP_FL,      8)
              .add(RandMode::BRANCH_STORM,    10)
              .add(RandMode::BACKPRESSURE,     6)
              .add(RandMode::TRAP_FLUSH,       4)
              .add(RandMode::IDLE_BUBBLE,      4);

        uint64_t rand_len = rng.pick_test_length(300, 500, len_override);
        for (uint64_t step = 0; step < rand_len; ++step) {
            RandMode mode = picker.pick(rng);
            RenameUnit_InTx tx{};
            tx.rn_disp_ready = (mode == RandMode::BACKPRESSURE) ? 0 : (rng.chance(90) ? 1 : 0);

            bool pause_commit  = (mode == RandMode::DRAIN_INT_FL || mode == RandMode::DRAIN_FP_FL);
            bool pause_resolve = (mode == RandMode::BRANCH_STORM);

            // Commit 0..4 oldest ROB entries
            if (!pause_commit && !env.rob.empty() && rng.chance(70)) {
                int max_ret = rng.range_int(1, 4);
                env.fill_commits(tx, max_ret);
            }

            // Branch resolution (in-order or out-of-order, correct or mispredict)
            auto ckpts = env.active_ckpts();
            if (!pause_resolve && !ckpts.empty() && rng.chance(45)) {
                tx.br_resolve_valid = 1;
                // Pick either oldest (60%) or random OOO active checkpoint (40%)
                uint8_t cid = rng.chance(60) ? ckpts.front() : rng.pick_one(ckpts);
                tx.br_resolve_ckpt_id = cid;
                tx.br_resolve_mispred = rng.chance(30) ? 1 : 0;
            }

            // Occasional trap flush (including simultaneous with commit and/or mispredict)
            if (mode == RandMode::TRAP_FLUSH) {
                tx.trap_flush_valid = 1;
            }

            // Build incoming 4-wide bundle
            if (mode != RandMode::IDLE_BUBBLE) {
                tx.rn_valid = static_cast<uint8_t>(rng.range_u32(1, 15));
                std::array<uint8_t, 4> rs1{}, rs2{}, rs3{}, rd{};
                for (int k = 0; k < 4; ++k) {
                    bool hotspot = (mode == RandMode::HOTSPOT_RAW_WAW);
                    uint32_t reg_max = hotspot ? 3U : 31U;
                    rs1[k] = static_cast<uint8_t>(rng.range_u32(0, reg_max));
                    rs2[k] = static_cast<uint8_t>(rng.range_u32(0, reg_max));
                    rs3[k] = static_cast<uint8_t>(rng.range_u32(0, reg_max));
                    rd[k]  = static_cast<uint8_t>(rng.range_u32(0, reg_max));

                    bool rd_fp = false;
                    if (mode == RandMode::DRAIN_INT_FL)      rd_fp = false;
                    else if (mode == RandMode::DRAIN_FP_FL)  rd_fp = true;
                    else                                     rd_fp = rng.chance(45);

                    bool rd_we = (mode == RandMode::DRAIN_INT_FL || mode == RandMode::DRAIN_FP_FL)
                                     ? true
                                     : rng.chance(80);
                    bool is_br = (mode == RandMode::BRANCH_STORM) ? rng.chance(75) : rng.chance(20);
                    bool rs1_fp = rng.chance(45);
                    bool rs2_fp = rng.chance(45);
                    bool rs3_v  = rd_fp && rng.chance(45);

                    if (rs1_fp) tx.rn_rs1_is_fp |= static_cast<uint8_t>(1U << k);
                    if (rs2_fp) tx.rn_rs2_is_fp |= static_cast<uint8_t>(1U << k);
                    if (rs3_v)  tx.rn_rs3_valid |= static_cast<uint8_t>(1U << k);
                    if (rd_we)  tx.rn_rd_we     |= static_cast<uint8_t>(1U << k);
                    if (rd_fp)  tx.rn_rd_is_fp  |= static_cast<uint8_t>(1U << k);
                    if (is_br)  tx.rn_is_branch |= static_cast<uint8_t>(1U << k);
                }
                tx.rn_rs1_arch = pack4_5b(rs1);
                tx.rn_rs2_arch = pack4_5b(rs2);
                tx.rn_rs3_arch = pack4_5b(rs3);
                tx.rn_rd_arch  = pack4_5b(rd);
            } else {
                tx.rn_valid = 0;
            }

            tx.desc = "Rand_" + std::to_string(step);
            emit(env, tx);
        }

        // Final clean drain + trap flush + full physical-register conservation sweep!
        drain_rob(env);
        {
            RenameUnit_InTx tx{};
            tx.trap_flush_valid = 1;
            tx.desc             = "FinalTrapSanity";
            emit(env, tx);
        }
        // Read all 32 INT & 32 FP arch registers, then pop all 48 INT & 32 FP free tags
        // to prove zero leaks and zero duplicates directly on DUT output pins!
        for (int base = 0; base < 32; base += 4) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            std::array<uint8_t, 4> r{};
            for (int k = 0; k < 4; ++k) r[k] = static_cast<uint8_t>(base + k);
            tx.rn_rs1_arch  = pack4_5b(r);
            tx.rn_rs2_arch  = pack4_5b(r);
            tx.rn_rs1_is_fp = 0x0;
            tx.rn_rs2_is_fp = 0xF;
            tx.desc         = "FinalConservation_ReadRAT";
            emit(env, tx);
        }
        for (int b = 0; b < 12; ++b) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_arch    = pack4_5b({1, 2, 3, 4});
            tx.desc          = "FinalConservation_DrainINT";
            emit(env, tx);
        }
        for (int b = 0; b < 8; ++b) {
            RenameUnit_InTx tx{};
            tx.rn_valid      = 0xF;
            tx.rn_disp_ready = 1;
            tx.rn_rd_we      = 0xF;
            tx.rn_rd_is_fp   = 0xF;
            tx.rn_rd_arch    = pack4_5b({0, 1, 2, 3});
            tx.desc          = "FinalConservation_DrainFP";
            emit(env, tx);
        }
    }

    bool has_next() const { return !tx_queue.empty(); }
    RenameUnit_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Assigns seq_id & drives DUT input ports
// ============================================================================
class RenameUnit_Driver {
public:
    uint64_t next_seq_id = 1;

    RenameUnit_InTx drive(VRenameUnit_dv* dut, RenameUnit_Generator& gen, uint64_t cycle) {
        RenameUnit_InTx tx = gen.next();
        tx.start_cycle = cycle;
        tx.seq_id      = (tx.reset != 0) ? 0 : next_seq_id++;

        dut->reset              = tx.reset & 1U;
        dut->rn_valid           = tx.rn_valid & 0xFU;
        dut->rn_disp_ready      = tx.rn_disp_ready & 1U;
        dut->rn_rs1_arch        = tx.rn_rs1_arch & 0xFFFFFU;
        dut->rn_rs2_arch        = tx.rn_rs2_arch & 0xFFFFFU;
        dut->rn_rs3_arch        = tx.rn_rs3_arch & 0xFFFFFU;
        dut->rn_rd_arch         = tx.rn_rd_arch & 0xFFFFFU;
        dut->rn_rs1_is_fp       = tx.rn_rs1_is_fp & 0xFU;
        dut->rn_rs2_is_fp       = tx.rn_rs2_is_fp & 0xFU;
        dut->rn_rs3_valid       = tx.rn_rs3_valid & 0xFU;
        dut->rn_rd_we           = tx.rn_rd_we & 0xFU;
        dut->rn_rd_is_fp        = tx.rn_rd_is_fp & 0xFU;
        dut->rn_is_branch       = tx.rn_is_branch & 0xFU;
        dut->br_resolve_valid   = tx.br_resolve_valid & 1U;
        dut->br_resolve_mispred = tx.br_resolve_mispred & 1U;
        dut->br_resolve_ckpt_id = tx.br_resolve_ckpt_id & 0x3U;
        dut->comm_valid         = tx.comm_valid & 0xFU;
        dut->comm_rd_we         = tx.comm_rd_we & 0xFU;
        dut->comm_rd_is_fp      = tx.comm_rd_is_fp & 0xFU;
        dut->comm_rd_arch       = tx.comm_rd_arch & 0xFFFFFU;
        dut->comm_prd_new       = tx.comm_prd_new & 0xFFFFFFFU;
        dut->comm_prd_old       = tx.comm_prd_old & 0xFFFFFFFU;
        dut->trap_flush_valid   = tx.trap_flush_valid & 1U;
        return tx;
    }
};

// ============================================================================
// 3. PASSIVE PIN-LEVEL MONITORS (Strictly const VRenameUnit_dv* ONLY)
// ============================================================================
class RenameUnit_InMonitor {
public:
    const VRenameUnit_dv* dut;
    uint64_t              mon_seq_id = 1;

    explicit RenameUnit_InMonitor(const VRenameUnit_dv* d) : dut(d) {}

    RenameUnit_InTx sample(uint64_t cycle) {
        RenameUnit_InTx tx{};
        tx.start_cycle        = cycle;
        tx.reset              = dut->reset & 1U;
        tx.seq_id             = (tx.reset != 0) ? 0 : mon_seq_id++;
        tx.rn_valid           = dut->rn_valid & 0xFU;
        tx.rn_disp_ready      = dut->rn_disp_ready & 1U;
        tx.rn_rs1_arch        = dut->rn_rs1_arch & 0xFFFFFU;
        tx.rn_rs2_arch        = dut->rn_rs2_arch & 0xFFFFFU;
        tx.rn_rs3_arch        = dut->rn_rs3_arch & 0xFFFFFU;
        tx.rn_rd_arch         = dut->rn_rd_arch & 0xFFFFFU;
        tx.rn_rs1_is_fp       = dut->rn_rs1_is_fp & 0xFU;
        tx.rn_rs2_is_fp       = dut->rn_rs2_is_fp & 0xFU;
        tx.rn_rs3_valid       = dut->rn_rs3_valid & 0xFU;
        tx.rn_rd_we           = dut->rn_rd_we & 0xFU;
        tx.rn_rd_is_fp        = dut->rn_rd_is_fp & 0xFU;
        tx.rn_is_branch       = dut->rn_is_branch & 0xFU;
        tx.br_resolve_valid   = dut->br_resolve_valid & 1U;
        tx.br_resolve_mispred = dut->br_resolve_mispred & 1U;
        tx.br_resolve_ckpt_id = dut->br_resolve_ckpt_id & 0x3U;
        tx.comm_valid         = dut->comm_valid & 0xFU;
        tx.comm_rd_we         = dut->comm_rd_we & 0xFU;
        tx.comm_rd_is_fp      = dut->comm_rd_is_fp & 0xFU;
        tx.comm_rd_arch       = dut->comm_rd_arch & 0xFFFFFU;
        tx.comm_prd_new       = dut->comm_prd_new & 0xFFFFFFFU;
        tx.comm_prd_old       = dut->comm_prd_old & 0xFFFFFFFU;
        tx.trap_flush_valid   = dut->trap_flush_valid & 1U;
        return tx;
    }
};

class RenameUnit_OutMonitor {
public:
    const VRenameUnit_dv* dut;

    explicit RenameUnit_OutMonitor(const VRenameUnit_dv* d) : dut(d) {}

    RenameUnit_OutTx sample(uint64_t cycle, uint64_t seq_id) const {
        RenameUnit_OutTx tx{};
        tx.seq_id          = seq_id;
        tx.complete_cycle  = cycle;
        tx.latency_cycles  = 1;
        tx.rn_ready        = dut->rn_ready & 1U;
        tx.rn_out_valid    = dut->rn_out_valid & 0xFU;
        tx.rn_prs1         = dut->rn_prs1 & 0xFFFFFFFU;
        tx.rn_prs2         = dut->rn_prs2 & 0xFFFFFFFU;
        tx.rn_prs3         = dut->rn_prs3 & 0xFFFFFFU;
        tx.rn_prd_new      = dut->rn_prd_new & 0xFFFFFFFU;
        tx.rn_prd_old      = dut->rn_prd_old & 0xFFFFFFFU;
        tx.rn_alloc_rd     = dut->rn_alloc_rd & 0xFU;
        tx.rn_ckpt_id      = dut->rn_ckpt_id & 0xFFU;
        tx.rn_ckpt_mask    = dut->rn_ckpt_mask & 0xFFFFU;
        tx.stall_fl_empty  = dut->stall_fl_empty & 1U;
        tx.stall_ckpt_full = dut->stall_ckpt_full & 1U;
        tx.int_fl_free_cnt = dut->int_fl_free_cnt & 0x3FU;
        tx.fp_fl_free_cnt  = dut->fp_fl_free_cnt & 0x3FU;
        tx.ckpt_busy_out   = dut->ckpt_busy_out & 0xFU;
        return tx;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Strictly Pin-Driven Golden Model + Coverage)
// ============================================================================
class RenameUnit_Checker {
public:
    RenameSpecModel       golden;
    dv::CoverageCollector cov;
    std::map<uint64_t, RenameUnit_InTx> pending_in;

    bool seen_initial_reset = false;
    bool prev_was_reset     = false;
    int  total_checked      = 0;
    int  pass_count         = 0;
    int  fail_count         = 0;
    int  max_err_prints     = 20;

    RenameUnit_Checker() { register_coverage_bins(); }

    void register_coverage_bins() {
        cov.define("reset/init", 1);
        cov.define("reset/mid_flight", 1);
        cov.define("rename/int_alloc", 10);
        cov.define("rename/fp_alloc", 10);
        cov.define("rename/int_x0_suppressed", 1);
        cov.define("rename/fp_f0_alloc", 1);
        cov.define("rename/fma_rs3_valid", 4);
        cov.define("rename/fma_rs3_masked_zero", 4);
        cov.define("rename/sparse_valid_mask", 1);
        cov.define("bypass/int_raw_all_pairs", 6);
        cov.define("bypass/int_waw_all_pairs", 6);
        cov.define("bypass/fp_raw_rs3", 3);
        cov.define("bypass/int_fp_isolation", 1);
        cov.define("stall/disp_backpressure", 1);
        cov.define("stall/int_fl_empty", 1);
        cov.define("stall/fp_fl_empty", 1);
        cov.define("stall/ckpt_full", 1);
        cov.define("stall/simultaneous_fl_and_ckpt", 1);
        cov.define("fl/int_wraparound", 1);
        cov.define("fl/fp_wraparound", 1);
        cov.define("fl/conservation_no_leak_no_dup", 1);
        cov.define("ckpt/4_branches_single_bundle", 1);
        cov.define("ckpt/jal_rd_alloc_with_branch", 1);
        cov.define("ckpt/resolve_correct", 4);
        cov.define("ckpt/resolve_same_cycle_rename_br", 1);
        cov.define("ckpt/mispred_preserve_older", 1);
        cov.define("ckpt/mispred_squash_younger", 1);
        cov.define("commit/int_reclaim", 10);
        cov.define("commit/fp_reclaim", 10);
        cov.define("commit/multi_lane_waw", 1);
        cov.define("recovery/trap_flush", 1);
        cov.define("recovery/trap_with_same_cycle_commit", 1);
        cov.define("recovery/mispred_with_same_cycle_commit", 1);
        cov.define("recovery/priority_trap_over_mispred", 1);
        cov.define("recovery/priority_mispred_over_rename", 1);
        cov.define("gigo/idle_garbage_inputs", 1);
    }

    void write_input(const RenameUnit_InTx& in_tx) {
        if (in_tx.reset != 0) {
            if (!seen_initial_reset) {
                cov.hit("reset/init");
            } else if (!prev_was_reset) {
                cov.hit("reset/mid_flight");
            }
            prev_was_reset = true;
            pending_in.clear();
            return;
        }
        seen_initial_reset = true;
        prev_was_reset     = false;
        pending_in[in_tx.seq_id] = in_tx;
    }

    void record_coverage(const RenameUnit_InTx& in, const RenameSpecModel::EvalResult& ev) {
        if (in.rn_valid == 0 && (in.rn_rd_we != 0 || in.rn_is_branch != 0)) {
            cov.hit("gigo/idle_garbage_inputs");
        }
        if (in.rn_valid != 0 && in.rn_disp_ready == 0) {
            cov.hit("stall/disp_backpressure");
        }
        if (ev.out.stall_fl_empty) {
            int req_i = 0, req_f = 0;
            for (int k = 0; k < 4; ++k) {
                if (ev.eff_int_we[k]) req_i++;
                if (ev.eff_fp_we[k])  req_f++;
            }
            if (ev.out.int_fl_free_cnt < req_i) cov.hit("stall/int_fl_empty");
            if (ev.out.fp_fl_free_cnt < req_f)  cov.hit("stall/fp_fl_empty");
        }
        if (ev.out.stall_ckpt_full) {
            cov.hit("stall/ckpt_full");
        }
        if (ev.out.stall_fl_empty && ev.out.stall_ckpt_full) {
            cov.hit("stall/simultaneous_fl_and_ckpt");
        }

        if (ev.rn_fire) {
            int pop_v = popcount4(in.rn_valid);
            if (pop_v > 0 && pop_v < 4 && in.rn_valid != 0x1 && in.rn_valid != 0x3 && in.rn_valid != 0x7) {
                cov.hit("rename/sparse_valid_mask");
            }
            int br_cnt = 0;
            for (int k = 0; k < 4; ++k) {
                bool v = ((in.rn_valid >> k) & 1U) != 0;
                if (!v) continue;
                uint8_t rd = unpack_5b(in.rn_rd_arch, k);
                bool rd_we = ((in.rn_rd_we >> k) & 1U) != 0;
                bool rd_fp = ((in.rn_rd_is_fp >> k) & 1U) != 0;
                if (ev.eff_int_we[k]) cov.hit("rename/int_alloc");
                if (ev.eff_fp_we[k]) {
                    cov.hit("rename/fp_alloc");
                    if (rd == 0) cov.hit("rename/fp_f0_alloc");
                }
                if (rd_we && !rd_fp && rd == 0) cov.hit("rename/int_x0_suppressed");
                if ((in.rn_rs3_valid >> k) & 1U) cov.hit("rename/fma_rs3_valid");
                else cov.hit("rename/fma_rs3_masked_zero");
                if (ev.eff_br[k]) {
                    br_cnt++;
                    if (ev.eff_int_we[k] || ev.eff_fp_we[k]) cov.hit("ckpt/jal_rd_alloc_with_branch");
                }
            }
            if (br_cnt == 4) cov.hit("ckpt/4_branches_single_bundle");
            if (br_cnt > 0 && in.br_resolve_valid && !in.br_resolve_mispred) {
                cov.hit("ckpt/resolve_same_cycle_rename_br");
            }

            // Intra-bundle RAW / WAW / cross-file checks
            for (int i = 0; i < 4; ++i) {
                for (int j = i + 1; j < 4; ++j) {
                    if (!((in.rn_valid >> i) & 1U) || !((in.rn_valid >> j) & 1U)) continue;
                    uint8_t rd_i  = unpack_5b(in.rn_rd_arch, i);
                    uint8_t rd_j  = unpack_5b(in.rn_rd_arch, j);
                    uint8_t rs1_j = unpack_5b(in.rn_rs1_arch, j);
                    uint8_t rs2_j = unpack_5b(in.rn_rs2_arch, j);
                    uint8_t rs3_j = unpack_5b(in.rn_rs3_arch, j);
                    bool rs1_fp_j = ((in.rn_rs1_is_fp >> j) & 1U) != 0;
                    bool rs2_fp_j = ((in.rn_rs2_is_fp >> j) & 1U) != 0;
                    bool rs3_v_j  = ((in.rn_rs3_valid >> j) & 1U) != 0;

                    if (ev.eff_int_we[i]) {
                        if ((!rs1_fp_j && rs1_j == rd_i) || (!rs2_fp_j && rs2_j == rd_i))
                            cov.hit("bypass/int_raw_all_pairs");
                        if (ev.eff_int_we[j] && rd_j == rd_i)
                            cov.hit("bypass/int_waw_all_pairs");
                        if ((rs1_fp_j && rs1_j == rd_i) || (rs2_fp_j && rs2_j == rd_i))
                            cov.hit("bypass/int_fp_isolation");
                    }
                    if (ev.eff_fp_we[i]) {
                        if (rs3_v_j && rs3_j == rd_i) cov.hit("bypass/fp_raw_rs3");
                    }
                }
            }
        }

        // Commit coverage
        int comm_int = 0, comm_fp = 0;
        for (int k = 0; k < 4; ++k) {
            bool cv  = ((in.comm_valid >> k) & 1U) != 0;
            bool cwe = ((in.comm_rd_we >> k) & 1U) != 0;
            bool cfp = ((in.comm_rd_is_fp >> k) & 1U) != 0;
            uint8_t crd = unpack_5b(in.comm_rd_arch, k);
            if (cv && cwe && !cfp && crd != 0) comm_int++;
            if (cv && cwe && cfp)              comm_fp++;
            for (int j = k + 1; j < 4; ++j) {
                bool cv2  = ((in.comm_valid >> j) & 1U) != 0;
                bool cwe2 = ((in.comm_rd_we >> j) & 1U) != 0;
                bool cfp2 = ((in.comm_rd_is_fp >> j) & 1U) != 0;
                uint8_t crd2 = unpack_5b(in.comm_rd_arch, j);
                if (cv && cwe && cv2 && cwe2 && cfp == cfp2 && crd == crd2 && (cfp || crd != 0)) {
                    cov.hit("commit/multi_lane_waw");
                }
            }
        }
        if (comm_int > 0) cov.hit("commit/int_reclaim", static_cast<uint64_t>(comm_int));
        if (comm_fp > 0)  cov.hit("commit/fp_reclaim", static_cast<uint64_t>(comm_fp));

        // Recovery & resolution coverage
        bool br_mispred = (in.br_resolve_valid != 0) && (in.br_resolve_mispred != 0);
        bool br_correct = (in.br_resolve_valid != 0) && (in.br_resolve_mispred == 0);
        if (br_correct) cov.hit("ckpt/resolve_correct");
        if (in.trap_flush_valid) {
            cov.hit("recovery/trap_flush");
            if (in.comm_valid != 0) cov.hit("recovery/trap_with_same_cycle_commit");
            if (br_mispred)         cov.hit("recovery/priority_trap_over_mispred");
        } else if (br_mispred) {
            uint8_t rid   = static_cast<uint8_t>(in.br_resolve_ckpt_id & 0x3U);
            uint8_t older = golden.ckpt_older_mask[rid];
            uint8_t squashed = static_cast<uint8_t>(golden.ckpt_busy & ~older & ~(1U << rid) & 0xFU);
            if (older != 0)         cov.hit("ckpt/mispred_preserve_older");
            if (squashed != 0)      cov.hit("ckpt/mispred_squash_younger");
            if (in.comm_valid != 0) cov.hit("recovery/mispred_with_same_cycle_commit");
            if (in.rn_valid != 0)   cov.hit("recovery/priority_mispred_over_rename");
        }

        if (golden.total_int_allocs >= FL_DEPTH) cov.hit("fl/int_wraparound");
        if (golden.total_fp_allocs >= FL_DEPTH)  cov.hit("fl/fp_wraparound");
    }

    std::string write_output(const RenameUnit_OutTx& got, bool is_reset) {
        if (is_reset) {
            RenameUnit_InTx rst{};
            rst.reset = 1;
            auto ev   = golden.eval_comb(rst);
            golden.step_posedge(rst, ev);
            return "RESET";
        }

        auto it = pending_in.find(got.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unknown seq_id=" << got.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const RenameUnit_InTx in = it->second;
        pending_in.erase(it);
        total_checked++;

        auto ev = golden.eval_comb(in);
        const auto& exp = ev.out;

        std::vector<std::string> errs;
        auto chk_eq = [&](const char* name, uint64_t e, uint64_t g) {
            if (e != g) {
                std::ostringstream oss;
                oss << name << "(exp=0x" << std::hex << std::uppercase << e
                    << ",got=0x" << g << ")";
                errs.push_back(oss.str());
            }
        };

        // Always-defined status & handshake ports
        chk_eq("int_fl_free_cnt", exp.int_fl_free_cnt, got.int_fl_free_cnt);
        chk_eq("fp_fl_free_cnt",  exp.fp_fl_free_cnt,  got.fp_fl_free_cnt);
        chk_eq("ckpt_busy_out",   exp.ckpt_busy_out,   got.ckpt_busy_out);
        chk_eq("stall_fl_empty",  exp.stall_fl_empty,  got.stall_fl_empty);
        chk_eq("stall_ckpt_full", exp.stall_ckpt_full, got.stall_ckpt_full);
        chk_eq("rn_ready",        exp.rn_ready,        got.rn_ready);
        chk_eq("rn_out_valid",    exp.rn_out_valid,    got.rn_out_valid);

        // Non-allocating lane invariant (valid or invalid lanes without alloc)
        if (!exp.stall_fl_empty) {
            chk_eq("rn_alloc_rd", exp.rn_alloc_rd, got.rn_alloc_rd);
            chk_eq("rn_prs1",     exp.rn_prs1,     got.rn_prs1);
            chk_eq("rn_prs2",     exp.rn_prs2,     got.rn_prs2);
            chk_eq("rn_prs3",     exp.rn_prs3,     got.rn_prs3);
            chk_eq("rn_prd_new",  exp.rn_prd_new,  got.rn_prd_new);
            chk_eq("rn_prd_old",  exp.rn_prd_old,  got.rn_prd_old);
        }

        // Checkpoint ID & mask outputs when bundle is accepted (no ckpt stall)
        if (exp.rn_out_valid != 0) {
            chk_eq("rn_ckpt_mask", exp.rn_ckpt_mask, got.rn_ckpt_mask);
            for (int k = 0; k < 4; ++k) {
                if (ev.eff_br[k]) {
                    uint8_t e_id = unpack_2b(exp.rn_ckpt_id, k);
                    uint8_t g_id = unpack_2b(got.rn_ckpt_id, k);
                    if (e_id != g_id) {
                        std::ostringstream oss;
                        oss << "rn_ckpt_id[" << k << "](exp=" << static_cast<int>(e_id)
                            << ",got=" << static_cast<int>(g_id) << ")";
                        errs.push_back(oss.str());
                    }
                }
            }
        }

        // Advance golden model for posedge clk and record coverage
        record_coverage(in, ev);
        golden.step_posedge(in, ev);

        // Verify exact physical register conservation invariant after trap flush
        if (in.trap_flush_valid != 0) {
            std::array<int, INT_PRF_ENTRIES> int_seen{};
            std::array<int, FP_PRF_ENTRIES>  fp_seen{};
            bool ok_inv = true;
            for (int r = 0; r < 32; ++r) {
                uint8_t pi = golden.spec_int_rat[r];
                uint8_t pf = golden.spec_fp_rat[r];
                if (pi >= INT_PRF_ENTRIES || ++int_seen[pi] > 1) ok_inv = false;
                if (pf >= FP_PRF_ENTRIES  || ++fp_seen[pf]  > 1) ok_inv = false;
            }
            uint8_t int_free = static_cast<uint8_t>((golden.int_fl_tail - golden.spec_int_fl_head) & FL_MASK);
            uint8_t fp_free  = static_cast<uint8_t>((golden.fp_fl_tail  - golden.spec_fp_fl_head)  & FL_MASK);
            if (int_free != INT_INIT_FREE || fp_free != FP_INIT_FREE) ok_inv = false;
            for (int i = 0; i < int_free; ++i) {
                uint8_t pi = golden.int_fl_mem[(golden.spec_int_fl_head + i) & FL_MASK];
                if (pi >= INT_PRF_ENTRIES || ++int_seen[pi] > 1) ok_inv = false;
            }
            for (int i = 0; i < fp_free; ++i) {
                uint8_t pf = golden.fp_fl_mem[(golden.spec_fp_fl_head + i) & FL_MASK];
                if (pf >= FP_PRF_ENTRIES || ++fp_seen[pf] > 1) ok_inv = false;
            }
            if (golden.spec_int_rat[0] != 0) ok_inv = false;
            for (int p = 0; p < INT_PRF_ENTRIES; ++p) if (int_seen[p] != 1) ok_inv = false;
            for (int p = 0; p < FP_PRF_ENTRIES;  ++p) if (fp_seen[p]  != 1) ok_inv = false;
            if (ok_inv) {
                cov.hit("fl/conservation_no_leak_no_dup");
            } else {
                errs.push_back("PRF_Conservation_Violation");
            }
        }

        if (errs.empty()) {
            pass_count++;
            return "PASS";
        }

        fail_count++;
        std::ostringstream msg;
        msg << "FAIL [";
        for (size_t i = 0; i < errs.size(); ++i) {
            if (i > 0) msg << " ";
            msg << errs[i];
        }
        msg << "]";
        if (fail_count <= max_err_prints) {
            std::cerr << "[FAIL] cycle=" << got.complete_cycle
                      << " seq_id=" << got.seq_id
                      << " rn_v=0x" << std::hex << static_cast<int>(in.rn_valid)
                      << " disp_rdy=" << static_cast<int>(in.rn_disp_ready)
                      << " br_res=" << static_cast<int>(in.br_resolve_valid)
                      << "/" << static_cast<int>(in.br_resolve_mispred)
                      << "/id" << static_cast<int>(in.br_resolve_ckpt_id)
                      << " trap=" << static_cast<int>(in.trap_flush_valid)
                      << " comm_v=0x" << static_cast<int>(in.comm_valid)
                      << std::dec << " -> " << msg.str() << "\n";
        }
        return msg.str();
    }
};

// ============================================================================
// Trace Row Formatting (Strict Column Width Alignment)
// ============================================================================
static std::string format_trace_cols(const RenameUnit_InTx& in, const RenameUnit_OutTx& out) {
    std::ostringstream oss;
    oss << dv::fmt_seq_id(in.seq_id, in.reset != 0) << "|";
    if (in.reset != 0) {
        oss << "   -  |   -   |   -  |   -  |   -   |   -  |   -   |";
        return oss.str();
    }
    //  rnV(6) | r/oV(7) | brRs(6) | comm(6) | I/F(7) | ckpt(6) | stall(7)
    oss << "  0x" << std::hex << std::uppercase << static_cast<int>(in.rn_valid) << " |";
    oss << " " << static_cast<int>(out.rn_ready) << "/0x" << static_cast<int>(out.rn_out_valid) << " |";
    if (in.trap_flush_valid) {
        oss << " TRAP |";
    } else if (in.br_resolve_valid) {
        oss << " " << (in.br_resolve_mispred ? "MP" : "OK") << "#" << std::dec << static_cast<int>(in.br_resolve_ckpt_id) << " |";
    } else {
        oss << "   -  |";
    }
    oss << "  0x" << std::hex << std::uppercase << static_cast<int>(in.comm_valid) << " |";
    oss << " " << std::dec << std::setw(2) << std::setfill('0') << static_cast<int>(out.int_fl_free_cnt)
        << "/" << std::setw(2) << std::setfill('0') << static_cast<int>(out.fp_fl_free_cnt) << " |";
    oss << "  0x" << std::hex << std::uppercase << static_cast<int>(out.ckpt_busy_out) << " |";
    oss << " " << (out.stall_fl_empty ? "FL" : "--") << "/" << (out.stall_ckpt_full ? "CK" : "--") << " |";
    return oss.str();
}

// ============================================================================
// Main Simulation Entry
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../RenameUnit.trace");
    dv::SimContext<VRenameUnit_dv> sim(opt.vcd_trace, "RenameUnit_waveform.vcd");

    RenameUnit_Generator  gen;
    gen.generate(opt.seed, opt.len);

    RenameUnit_Driver     drv;
    RenameUnit_InMonitor  in_mon(sim.dut.get());
    RenameUnit_OutMonitor out_mon(sim.dut.get());
    RenameUnit_Checker    chk;
    dv::CycleTraceLogger  log;

    // Exact column widths:
    //  Cycle(12) | SeqID(10) | rnV(6) | r/oV(7) | brRs(6) | comm(6) | I/F(7) | ckpt(6) | stall(7) | Event
    const std::string hdr =
        "    Cycle   |  SeqID   | rnV  | r/oV  | brRs | comm |  I/F  | ckpt | stall | Event & Verdict";
    const std::string sep =
        "------------+----------+------+-------+------+------+-------+------+-------+-------------------------------";
    if (!log.open(opt.trace_file_path, "RenameUnit", opt.seed, hdr, sep, 109, 10)) {
        std::cerr << "[ERROR] Failed to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    sim.dut->clk = 0;

    while (gen.has_next()) {
        uint64_t cyc = sim.cycle;

        // 1. Driver drives DUT inputs for current cycle
        drv.drive(sim.dut.get(), gen, cyc);

        // 2. Combinational settle before posedge clk (clk=0)
        sim.tick_negedge_only();

        // 3. Passive pin-level monitors observe DUT pins (zero Driver coupling)
        RenameUnit_InTx  in_tx  = in_mon.sample(cyc);
        RenameUnit_OutTx out_tx = out_mon.sample(cyc, in_tx.seq_id);

        // 4. Checker verifies combinational outputs & steps golden state
        chk.write_input(in_tx);
        std::string verdict = chk.write_output(out_tx, in_tx.reset != 0);

        // 5. Cycle-collapsed trace logging
        std::string cols = format_trace_cols(in_tx, out_tx);
        bool is_reset    = (in_tx.reset != 0);
        bool is_fail     = !is_reset && dv::CycleTraceLogger::is_fail_verdict(verdict);
        bool is_idle     = (!is_reset && in_tx.rn_valid == 0 && in_tx.comm_valid == 0 &&
                            in_tx.br_resolve_valid == 0 && in_tx.trap_flush_valid == 0);
        bool collapsible = !is_fail && (is_reset || is_idle);
        std::string key  = is_reset ? "RST" : (is_idle ? ("IDLE:" + cols) : "");
        std::string ev_s = is_reset ? "RESET asserted"
                                    : (is_fail ? verdict : (is_idle ? "IDLE -> PASS" : "EVAL -> PASS"));
        log.log_row(cyc, collapsible, key, cols, ev_s);

        // 6. Rising clock edge latches sequential state in DUT
        sim.tick_posedge_only();
    }

    // Export functional coverage JSON
    std::ostringstream cov_str;
    cov_str << chk.cov.covered_bins() << "/" << chk.cov.total_bins() << " bins ("
            << chk.cov.hit_bins() << " hit)";
    chk.cov.write_json(opt.cov_out_path, "RenameUnit", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "Coverage=" + cov_str.str());

    dv::print_dv_summary("RenameUnit", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Rename/RenameUnit/RenameUnit.trace",
                         {{"Functional Coverage", cov_str.str()}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
