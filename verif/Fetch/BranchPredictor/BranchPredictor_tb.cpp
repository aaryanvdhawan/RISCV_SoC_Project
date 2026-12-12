// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: BranchPredictor (Fetch)
// Location: verif/Fetch/BranchPredictor/BranchPredictor_tb.cpp
// Derived strictly from RTL Documentation:
//   docs/rtl_docs_db/Fetch/BranchPredictor.json
//
// Architecture:
//   1. BranchPredictor_Generator : Directed + Corner + Priority-Collision +
//                                  Seeded Weighted Constrained-Random Bank
//   2. BranchPredictor_Driver    : Drives DUT pins, assigns monotonic seq_id
//   3. BranchPredictor_Monitor   : Passive pin-level observer (const VDut* ONLY)
//                                  via dv::SingleCycleMonitor
//   4. BranchPredictor_Checker   : Independent spec-derived Golden Model
//                                  (BTB + Gshare + RAS + Checkpoints + Comm)
//                                  with dv::CoverageCollector functional bins
// ============================================================================

#include "VBranchPredictor_dv.h"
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

namespace bp_spec {

static constexpr int      NUM_HARTS   = 1;
static constexpr int      BTB_SETS    = 64;
static constexpr int      BTB_WAYS    = 2;
static constexpr int      GSHARE_ROWS = 256;
static constexpr int      GSHARE_SLOTS = 4;
static constexpr int      RAS_DEPTH   = 8;
static constexpr int      NUM_CKPTS   = 4;

static constexpr uint8_t  BR_COND     = 0;  // 2'b00
static constexpr uint8_t  BR_JAL      = 1;  // 2'b01
static constexpr uint8_t  BR_CALL     = 2;  // 2'b10
static constexpr uint8_t  BR_RET      = 3;  // 2'b11

static inline const char* br_type_name(uint8_t t) {
    switch (t & 0x3U) {
        case BR_COND: return "COND";
        case BR_JAL:  return "JAL ";
        case BR_CALL: return "CALL";
        case BR_RET:  return "RET ";
        default:      return "????";
    }
}

static inline uint8_t clamp_hart(uint8_t h) {
    return (NUM_HARTS > 1) ? static_cast<uint8_t>(h & 0x1U) : 0U;
}

}  // namespace bp_spec

// ----------------------------------------------------------------------------
// Transaction Structs
// ----------------------------------------------------------------------------
struct BranchPredictor_InTx {
    uint64_t      seq_id      = 0;
    uint64_t      start_cycle = 0;
    dv::NegPolicy neg_policy  = dv::NegPolicy::NORMAL;
    std::string   desc;

    uint8_t  reset             = 0;
    uint8_t  fetch_valid       = 0;
    uint8_t  fetch_advance     = 0;
    uint8_t  fetch_hart        = 0;
    uint32_t fetch_pc          = 0;
    uint8_t  ckpt_save_en      = 0;
    uint8_t  ckpt_save_id      = 0;
    uint8_t  ckpt_save_hart    = 0;
    uint16_t ckpt_save_ghr     = 0;
    uint8_t  ckpt_save_ras_tos = 0;
    uint8_t  ckpt_save_ras_cnt = 0;
    uint8_t  upd_valid         = 0;
    uint8_t  upd_hart          = 0;
    uint32_t upd_pc            = 0;
    uint32_t upd_target        = 0;
    uint8_t  upd_br_type       = 0;
    uint8_t  upd_taken         = 0;
    uint8_t  upd_mispred       = 0;
    uint8_t  upd_use_ckpt      = 0;
    uint8_t  upd_ckpt_id       = 0;
    uint16_t upd_ghr           = 0;
    uint8_t  upd_ras_tos       = 0;
    uint8_t  upd_ras_cnt       = 0;
    uint8_t  comm_valid        = 0;
    uint8_t  comm_hart         = 0;
    uint8_t  comm_br_type      = 0;
    uint8_t  comm_taken        = 0;
    uint8_t  trap_flush_valid  = 0;
    uint8_t  trap_flush_hart   = 0;
};

struct BranchPredictor_OutTx {
    uint64_t seq_id           = 0;
    uint64_t complete_cycle   = 0;
    uint64_t latency_cycles   = 0;

    uint8_t  pred_btb_hit     = 0;
    uint8_t  pred_taken       = 0;
    uint8_t  pred_br_offset   = 0;
    uint8_t  pred_br_type     = 0;
    uint32_t pred_target      = 0;
    uint8_t  pred_valid_mask  = 0;
    uint16_t pred_ghr_out     = 0;
    uint8_t  pred_ras_tos_out = 0;
    uint8_t  pred_ras_cnt_out = 0;
};

// ----------------------------------------------------------------------------
// 1. GENERATOR: Directed + Corner + Priority Collisions + Constrained Random
// ----------------------------------------------------------------------------
class BranchPredictor_Generator {
public:
    std::queue<BranchPredictor_InTx> tx_queue;

    static BranchPredictor_InTx make_idle(uint32_t fpc = 0x80000000U, const std::string& d = "IDLE") {
        BranchPredictor_InTx tx;
        tx.fetch_pc = fpc;
        tx.desc     = d;
        return tx;
    }

    static BranchPredictor_InTx make_reset(const std::string& d = "RESET") {
        BranchPredictor_InTx tx;
        tx.reset = 1;
        tx.desc  = d;
        return tx;
    }

    static BranchPredictor_InTx make_fetch(uint32_t pc, uint8_t adv = 1, const std::string& d = "FETCH") {
        BranchPredictor_InTx tx;
        tx.fetch_valid   = 1;
        tx.fetch_advance = adv;
        tx.fetch_pc      = pc;
        tx.desc          = d;
        return tx;
    }

    static BranchPredictor_InTx make_upd(uint32_t pc, uint32_t target, uint8_t br_type,
                                         uint8_t taken, uint16_t ghr = 0,
                                         uint8_t mispred = 0, uint8_t use_ckpt = 0,
                                         uint8_t ckpt_id = 0, uint8_t ras_tos = 0,
                                         uint8_t ras_cnt = 0, const std::string& d = "UPD") {
        BranchPredictor_InTx tx;
        tx.upd_valid    = 1;
        tx.upd_pc       = pc;
        tx.upd_target   = target;
        tx.upd_br_type  = br_type & 0x3U;
        tx.upd_taken    = taken & 0x1U;
        tx.upd_mispred  = mispred & 0x1U;
        tx.upd_use_ckpt = use_ckpt & 0x1U;
        tx.upd_ckpt_id  = ckpt_id & 0x3U;
        tx.upd_ghr      = ghr & 0x3FFU;
        tx.upd_ras_tos  = ras_tos & 0x7U;
        tx.upd_ras_cnt  = ras_cnt & 0xFU;
        tx.desc         = d;
        return tx;
    }

    static BranchPredictor_InTx make_ckpt(uint8_t id, uint16_t ghr, uint8_t tos, uint8_t cnt,
                                          const std::string& d = "CKPT") {
        BranchPredictor_InTx tx;
        tx.ckpt_save_en      = 1;
        tx.ckpt_save_id      = id & 0x3U;
        tx.ckpt_save_ghr     = ghr & 0x3FFU;
        tx.ckpt_save_ras_tos = tos & 0x7U;
        tx.ckpt_save_ras_cnt = cnt & 0xFU;
        tx.desc              = d;
        return tx;
    }

    static BranchPredictor_InTx make_comm(uint8_t br_type, uint8_t taken, const std::string& d = "COMM") {
        BranchPredictor_InTx tx;
        tx.comm_valid   = 1;
        tx.comm_br_type = br_type & 0x3U;
        tx.comm_taken   = taken & 0x1U;
        tx.desc         = d;
        return tx;
    }

    static BranchPredictor_InTx make_trap(const std::string& d = "TRAP") {
        BranchPredictor_InTx tx;
        tx.trap_flush_valid = 1;
        tx.desc             = d;
        return tx;
    }

    void push(const BranchPredictor_InTx& tx) { tx_queue.push(tx); }

    void emit_directed_suite() {
        using namespace bp_spec;

        // --------------------------------------------------------------------
        // D1: Initial Reset + Cold Misses + Valid Mask + PC Wrap + Low Bits
        // --------------------------------------------------------------------
        for (int i = 0; i < 3; ++i) push(make_reset("INIT_RST"));
        push(make_idle(0x80000000U, "IDLE_POST_RST"));
        push(make_idle(0xFFFFFFFCU, "IDLE_PC_WRAP"));
        for (uint32_t off = 0; off < 4; ++off) {
            push(make_fetch(0x80000000U | (off << 2), 1, "COLD_MISS_OFF"));
        }
        // 32-bit PC fall-through wraparound & misaligned PC[1:0] corners
        push(make_fetch(0xFFFFFFF0U, 1, "PC_WRAP_OFF0"));
        push(make_fetch(0xFFFFFFFCU, 1, "PC_WRAP_OFF3"));
        push(make_fetch(0x80000013U, 0, "MISALIGNED_FPC_LOWBITS"));

        // --------------------------------------------------------------------
        // D2: BTB Never-Taken Conditional Miss Policy + Gshare Saturation
        // --------------------------------------------------------------------
        // PC=0x80000104 (set 0x10, off 1). Reset PHT=01.
        // Never-taken COND miss: must NOT allocate BTB, decrements PHT 01->00.
        push(make_upd(0x80000104U, 0x80001000U, BR_COND, 0, 0, 0, 0, 0, 0, 0, "NT_COND_NO_ALLOC"));
        push(make_fetch(0x80000100U, 1, "VERIFY_NO_ALLOC"));
        // Decrement again at 00 -> saturates at 00
        push(make_upd(0x80000104U, 0x80001000U, BR_COND, 0, 0, 0, 0, 0, 0, 0, "PHT_SAT_00"));
        // Taken COND miss: allocates Way 0, increments PHT 00->01 (still NT!)
        push(make_upd(0x80000104U, 0x80001003U, BR_COND, 1, 0, 0, 0, 0, 0, 0, "T_COND_ALLOC_W0_00_01"));
        push(make_fetch(0x80000100U, 0, "HIT_PRED_NT_01"));
        // Taken again: updates Way 0 in-place, PHT 01->10 (weakly taken!)
        push(make_upd(0x80000104U, 0x80001004U, BR_COND, 1, 0, 0, 0, 0, 0, 0, "PHT_01_10"));
        push(make_fetch(0x80000100U, 0, "HIT_PRED_T_10"));
        // Taken twice more: PHT 10->11->11 (saturates at 11)
        push(make_upd(0x80000104U, 0x80001004U, BR_COND, 1, 0, 0, 0, 0, 0, 0, "PHT_10_11"));
        push(make_upd(0x80000104U, 0x80001004U, BR_COND, 1, 0, 0, 0, 0, 0, 0, "PHT_SAT_11"));
        push(make_fetch(0x80000100U, 0, "HIT_PRED_T_11"));
        // Not-taken once: PHT 11->10 (still taken!) + in-place target update
        push(make_upd(0x80000104U, 0x80002008U, BR_COND, 0, 0, 0, 0, 0, 0, 0, "PHT_11_10_INPLACE"));
        push(make_fetch(0x80000100U, 0, "HIT_STILL_T_NEW_TGT"));
        // Not-taken again: PHT 10->01 (now NT!)
        push(make_upd(0x80000104U, 0x80002008U, BR_COND, 0, 0, 0, 0, 0, 0, 0, "PHT_10_01"));
        push(make_fetch(0x80000100U, 0, "HIT_NOW_NT_01"));

        // --------------------------------------------------------------------
        // D3: 4-Wide Fetch-Block Earliest-Branch Selection (Both Way Orders)
        // --------------------------------------------------------------------
        // Block A (0x80000200): Way 0 at off=1 (JAL), Way 1 at off=3 (JAL)
        push(make_upd(0x80000204U, 0x8000A000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "BLK_A_W0_OFF1"));
        push(make_upd(0x8000020CU, 0x8000B000U, BR_JAL, 0, 0, 0, 0, 0, 0, 0, "BLK_A_W1_OFF3_NT_JAL"));
        push(make_fetch(0x80000200U, 0, "BLK_A_START0_W0"));
        push(make_fetch(0x80000204U, 0, "BLK_A_START1_W0"));
        push(make_fetch(0x80000208U, 0, "BLK_A_START2_W1"));
        push(make_fetch(0x8000020CU, 0, "BLK_A_START3_W1"));

        // Block B (0x80000210): Way 0 at off=3 (JAL), Way 1 at off=0 (JAL) -> Way 1 smaller offset wins!
        push(make_upd(0x8000021CU, 0x8000C000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "BLK_B_W0_OFF3"));
        push(make_upd(0x80000210U, 0x8000D000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "BLK_B_W1_OFF0"));
        push(make_fetch(0x80000210U, 0, "BLK_B_START0_W1_WINS"));
        push(make_fetch(0x80000214U, 0, "BLK_B_START1_W0_WINS"));
        push(make_fetch(0x80000218U, 0, "BLK_B_START2_W0_WINS"));
        push(make_fetch(0x8000021CU, 0, "BLK_B_START3_W0_WINS"));

        // Block C (0x80000220): Entry at off=0 only; query start=1..3 must MISS
        push(make_upd(0x80000220U, 0x8000E000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "BLK_C_OFF0"));
        push(make_fetch(0x80000220U, 0, "BLK_C_START0_HIT"));
        push(make_fetch(0x80000224U, 0, "BLK_C_START1_MISS"));
        push(make_fetch(0x80000228U, 0, "BLK_C_START2_MISS"));
        push(make_fetch(0x8000022CU, 0, "BLK_C_START3_MISS"));

        // Block D (0x80000230): Way 0 = NT COND at off=1, Way 1 = JAL at off=3 -> Way 0 still wins earliest!
        // Train COND at off=1 taken once (alloc Way 0, PHT 01->10), then NT once (PHT 10->01 = NT)
        push(make_upd(0x80000234U, 0x8000E100U, BR_COND, 1, 0, 0, 0, 0, 0, 0, "BLK_D_W0_COND_ALLOC"));
        push(make_upd(0x80000234U, 0x8000E100U, BR_COND, 0, 0, 0, 0, 0, 0, 0, "BLK_D_W0_COND_NT"));
        push(make_upd(0x8000023CU, 0x8000E200U, BR_JAL,  1, 0, 0, 0, 0, 0, 0, "BLK_D_W1_JAL"));
        push(make_fetch(0x80000230U, 0, "BLK_D_W0_NT_BEATS_W1_JAL"));
        push(make_fetch(0x80000238U, 0, "BLK_D_START2_W1_JAL_WINS"));

        // --------------------------------------------------------------------
        // D4: BTB 2-Way PLRU Replacement & Fetch-Advance PLRU Touch
        // --------------------------------------------------------------------
        // Set 0x30 (PC[9:4]=0x30 -> offset 0x300). Tag A=0x200000, Tag B=0x200001, Tag C=0x200002, Tag D=0x200003
        const uint32_t s30_A = 0x80000300U;
        const uint32_t s30_B = 0x80000700U;
        const uint32_t s30_C = 0x80000B00U;
        const uint32_t s30_D = 0x80000F00U;
        push(make_upd(s30_A, 0x90000000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU_ALLOC_A_W0"));
        push(make_upd(s30_B, 0x90000100U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU_ALLOC_B_W1"));
        // PLRU is now 0 (Way 0 victim). Touch A with fetch_advance=0 -> must NOT flip PLRU!
        push(make_fetch(s30_A, 0, "PLRU_NO_ADV_TOUCH_A"));
        // Touch A with fetch_advance=1 -> flips PLRU to 1 (Way 1 victim)!
        push(make_fetch(s30_A, 1, "PLRU_ADV_TOUCH_A"));
        // Allocate C -> evicts Way 1 (B), keeps Way 0 (A)!
        push(make_upd(s30_C, 0x90000200U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU_ALLOC_C_EVICT_B"));
        push(make_fetch(s30_A, 0, "PLRU_CHK_A_SURVIVED"));
        push(make_fetch(s30_B, 0, "PLRU_CHK_B_EVICTED"));
        push(make_fetch(s30_C, 0, "PLRU_CHK_C_PRESENT"));
        // Now PLRU=0 (Way 0 victim). In-place update on A (Way 0) then allocate D:
        push(make_upd(s30_A, 0x90000004U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU_INPLACE_A_W0"));
        push(make_upd(s30_D, 0x90000300U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU_ALLOC_D"));
        push(make_fetch(s30_A, 0, "PLRU_POST_INPLACE_CHK_A"));
        push(make_fetch(s30_C, 0, "PLRU_POST_INPLACE_CHK_C"));
        push(make_fetch(s30_D, 0, "PLRU_POST_INPLACE_CHK_D"));

        // Simultaneous upd_valid + fetch_advance on different sets: verify !upd_valid gates fetch PLRU
        const uint32_t s31_A = 0x80000310U;
        const uint32_t s31_B = 0x80000710U;
        const uint32_t s31_C = 0x80000B10U;
        push(make_upd(s31_A, 0x90001000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU31_ALLOC_A"));
        push(make_upd(s31_B, 0x90001100U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU31_ALLOC_B"));
        {
            // PLRU[31] == 0. Fetch A with advance=1 while upd_valid=1 targets set 0x32 -> PLRU[31] must stay 0!
            auto tx = make_upd(0x80000320U, 0x90002000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "SIMUL_UPD_FETCH_PLRU");
            tx.fetch_valid   = 1;
            tx.fetch_advance = 1;
            tx.fetch_pc      = s31_A;
            push(tx);
        }
        push(make_upd(s31_C, 0x90001200U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "PLRU31_ALLOC_C_EVICT_A"));
        push(make_fetch(s31_A, 0, "PLRU31_CHK_A"));
        push(make_fetch(s31_B, 0, "PLRU31_CHK_B"));
        push(make_fetch(s31_C, 0, "PLRU31_CHK_C"));

        // Tag MSB bit difference & set boundary (set 0 and set 63)
        push(make_upd(0x00000000U, 0x00004000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "SET0_TAG0"));
        push(make_upd(0x80000000U, 0x80004000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "SET0_TAG_MSB"));
        push(make_upd(0xFFFFF3F0U, 0x00008000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "SET63_TAG_HI"));
        push(make_fetch(0x00000000U, 0, "CHK_SET0_TAG0"));
        push(make_fetch(0x80000000U, 0, "CHK_SET0_TAG_MSB"));
        push(make_fetch(0xFFFFF3F0U, 0, "CHK_SET63_TAG_HI"));

        // --------------------------------------------------------------------
        // D5: 8-Entry Circular RAS (Empty Fallback, 10x Push Wrap, 10x Pop)
        // --------------------------------------------------------------------
        const uint32_t ret_pc = 0x80000348U;
        push(make_upd(ret_pc, 0x8000BEEFU, BR_RET, 1, 0, 0, 0, 0, 0, 0, "TRAIN_RET"));
        // Empty RAS: RET must predict taken using BTB fallback target (0x8000BEEC), no underflow
        push(make_fetch(0x80000340U, 1, "RET_EMPTY_FALLBACK"));
        push(make_fetch(0x80000340U, 1, "RET_EMPTY_NO_UNDERFLOW"));

        // Train 10 distinct CALL PCs at varied offsets (0..3) and push them to overflow RAS (>8)
        for (uint32_t i = 0; i < 10; ++i) {
            uint32_t off     = i & 0x3U;
            uint32_t call_pc = 0x80010000U + (i << 4) + (off << 2);
            push(make_upd(call_pc, 0x80020000U + (i << 8), BR_CALL, 1, 0, 0, 0, 0, 0, 0, "TRAIN_CALL"));
            // Query starting at block base (slot 0) so hit_off may be > pc[3:2]; push must be block_base+hit_off*4+4
            push(make_fetch(call_pc & 0xFFFFFFF0U, 0, "CALL_NO_ADV"));
            push(make_fetch(call_pc & 0xFFFFFFF0U, 1, "CALL_PUSH_ADV"));
        }
        // Pop 10 times: first 8 return LIFO targets of calls 9..2, last 2 fall back to BTB!
        for (int i = 0; i < 10; ++i) {
            push(make_fetch(0x80000340U, 1, "RET_POP_UNWIND"));
        }

        // 32-bit PC wraparound CALL at 0xFFFFFFFC -> pushed return address must wrap to 0x00000000
        push(make_upd(0xFFFFFFFCU, 0x80050000U, BR_CALL, 1, 0, 0, 0, 0, 0, 0, "CALL_WRAP_TRAIN"));
        push(make_fetch(0xFFFFFFF0U, 1, "CALL_WRAP_PUSH_FETCH"));
        push(make_fetch(0x80000340U, 1, "CALL_WRAP_POP_VERIFY"));
        // Same via mispredict direct rollback CALL at 0xFFFFFFFC
        push(make_upd(0xFFFFFFFCU, 0x80050000U, BR_CALL, 1, 0, 1, 0, 0, 0, 0, "CALL_WRAP_PUSH_MISP"));
        push(make_fetch(0x80000340U, 1, "CALL_WRAP_MISP_POP_VERIFY"));

        // --------------------------------------------------------------------
        // D6: Gshare Speculative GHR Shifting & XOR Indexing Across All 10 GHR Bits
        // --------------------------------------------------------------------
        // Train conditional branch at 0x80000368 (off=2, row_pc=0x36) with several GHR values
        const uint32_t ghr_br_pc = 0x80000368U;
        // Allocate BTB entry and train PHT for GHR=0x000 (taken), GHR=0x001 (NT), GHR=0x002 (taken)
        push(make_upd(ghr_br_pc, 0x80005500U, BR_COND, 1, 0x000, 0, 0, 0, 0, 0, "GHR_TR_000_T"));
        push(make_upd(ghr_br_pc, 0x80005500U, BR_COND, 0, 0x001, 0, 0, 0, 0, 0, "GHR_TR_001_NT"));
        push(make_upd(ghr_br_pc, 0x80005500U, BR_COND, 1, 0x002, 0, 0, 0, 0, 0, "GHR_TR_002_T"));
        push(make_upd(ghr_br_pc, 0x80005500U, BR_COND, 1, 0x005, 0, 0, 0, 0, 0, "GHR_TR_005_T"));
        // Fetch 12 times with advance=1 to exercise full 10-bit shift register + wrapout
        for (int i = 0; i < 12; ++i) {
            push(make_fetch(0x80000360U, 1, "GHR_SPEC_SHIFT"));
        }
        // Verify each of the 10 GHR bits [9:0] independently indexes Gshare XOR (pc[11:4]^ghr[9:2], off^ghr[1:0])
        for (uint16_t bit = 0; bit < 10; ++bit) {
            uint16_t g = static_cast<uint16_t>(1U << bit);
            // Set spec_ghr = g via direct JAL rollback, train PHT at (ghr_br_pc, g) taken, verify hit taken
            push(make_upd(0x80000370U, 0x80005600U, BR_JAL, 1, g, 1, 0, 0, 0, 0, "GHR_BIT_SET"));
            push(make_upd(ghr_br_pc, 0x80005500U, BR_COND, 1, g, 0, 0, 0, 0, 0, "GHR_BIT_TRAIN"));
            push(make_fetch(0x80000360U, 0, "GHR_BIT_CHK_TAKEN"));
            // Check complementary g=0 vs g=(1<<bit) isolation
            push(make_upd(ghr_br_pc, 0x80005500U, BR_COND, 0, g, 0, 0, 0, 0, 0, "GHR_BIT_TRAIN_NT"));
            push(make_fetch(0x80000360U, 0, "GHR_BIT_CHK_NT"));
        }

        // --------------------------------------------------------------------
        // D7: 4-Slot Checkpoints & Mispredict Rollback (Checkpoint & Direct)
        // --------------------------------------------------------------------
        // First push 4 known entries into RAS via CALLs so slots 0..3 hold known return addresses
        for (uint32_t i = 0; i < 4; ++i) {
            uint32_t cpc = 0x80010000U + (i << 4);
            push(make_fetch(cpc, 1, "PRE_CKPT_CALL"));
        }
        // Save all 4 checkpoint slots with distinct GHR/RAS states (within valid pushed slots)
        push(make_ckpt(0, 0x155, 2, 2, "SAVE_CKPT0"));
        push(make_ckpt(1, 0x2AA, 3, 3, "SAVE_CKPT1"));
        push(make_ckpt(2, 0x3FF, 4, 8, "SAVE_CKPT2_FULLRAS"));
        push(make_ckpt(3, 0x000, 1, 0, "SAVE_CKPT3_EMPTYRAS"));

        // Mispredict rollback via each checkpoint slot for all 4 branch types:
        // Slot 0 + BR_COND taken
        push(make_upd(0x80030000U, 0x80031000U, BR_COND, 1, 0x0F0, 1, 1, 0, 0, 0, "MISP_CKPT0_COND_T"));
        push(make_fetch(0x80000340U, 0, "OBS_POST_CKPT0"));
        // Slot 1 + BR_COND not-taken
        push(make_upd(0x80030004U, 0x80031000U, BR_COND, 0, 0x00F, 1, 1, 1, 0, 0, "MISP_CKPT1_COND_NT"));
        push(make_fetch(0x80000340U, 0, "OBS_POST_CKPT1"));
        // Slot 2 + BR_CALL (saturates cnt at 8, pushes 0x80030008 + 4 = 0x8003000C at tos=4)
        push(make_upd(0x8003000BU, 0x80032000U, BR_CALL, 1, 0x000, 1, 1, 2, 0, 0, "MISP_CKPT2_CALL_SAT"));
        push(make_fetch(0x80000340U, 1, "OBS_POST_CKPT2_POP"));
        // Slot 3 + BR_RET with empty RAS (cnt=0 -> stays 0, tos stays 1)
        push(make_upd(0x8003000CU, 0x80033000U, BR_RET, 1, 0x000, 1, 1, 3, 0, 0, "MISP_CKPT3_RET_EMPTY"));
        push(make_fetch(0x80000340U, 0, "OBS_POST_CKPT3"));
        // Slot 1 + BR_RET with non-empty RAS (cnt=3 -> 2, tos=3 -> 2)
        push(make_upd(0x80030010U, 0x80033000U, BR_RET, 1, 0x000, 1, 1, 1, 0, 0, "MISP_CKPT1_RET_POP"));
        push(make_fetch(0x80000340U, 0, "OBS_POST_CKPT1_RET"));
        // Slot 0 + BR_JAL (restores exact checkpoint without shifting/pushing/popping)
        push(make_upd(0x80030014U, 0x80034000U, BR_JAL, 1, 0x000, 1, 1, 0, 0, 0, "MISP_CKPT0_JAL"));
        push(make_fetch(0x80000340U, 0, "OBS_POST_CKPT0_JAL"));

        // Direct rollback (upd_use_ckpt == 0) for COND, JAL, CALL, RET (non-empty & empty)
        push(make_upd(0x80030020U, 0x80035000U, BR_COND, 1, 0x123, 1, 0, 0, 2, 2, "MISP_DIR_COND_T"));
        push(make_fetch(0x80000340U, 0, "OBS_DIR_COND"));
        push(make_upd(0x80030024U, 0x80035100U, BR_JAL,  1, 0x321, 1, 0, 0, 3, 3, "MISP_DIR_JAL"));
        push(make_fetch(0x80000340U, 0, "OBS_DIR_JAL"));
        push(make_upd(0x80030028U, 0x80035200U, BR_CALL, 1, 0x05A, 1, 0, 0, 7, 7, "MISP_DIR_CALL_WRAP"));
        push(make_fetch(0x80000340U, 1, "OBS_DIR_CALL_POP"));
        push(make_upd(0x8003002CU, 0x80035300U, BR_RET,  1, 0x0A5, 1, 0, 0, 3, 2, "MISP_DIR_RET_POP"));
        push(make_fetch(0x80000340U, 0, "OBS_DIR_RET"));
        push(make_upd(0x80030030U, 0x80035400U, BR_RET,  1, 0x0A5, 1, 0, 0, 0, 0, "MISP_DIR_RET_EMPTY"));
        push(make_fetch(0x80000340U, 0, "OBS_DIR_RET_EMPTY"));

        // Same-cycle ckpt_save_en + upd_mispred(use_ckpt=1) on SAME ckpt_id=0:
        // Must read OLD ckpt[0] for rollback while writing NEW value into ckpt[0]
        {
            auto tx = make_upd(0x80030040U, 0x80036000U, BR_JAL, 1, 0, 1, 1, 0, 0, 0, "SAME_CYC_CKPT_RW");
            tx.ckpt_save_en      = 1;
            tx.ckpt_save_id      = 0;
            tx.ckpt_save_ghr     = 0x249;
            tx.ckpt_save_ras_tos = 1;
            tx.ckpt_save_ras_cnt = 1;
            push(tx);
        }
        push(make_fetch(0x80000340U, 0, "OBS_OLD_CKPT0"));
        push(make_upd(0x80030044U, 0x80036100U, BR_JAL, 1, 0, 1, 1, 0, 0, 0, "ROLLBACK_NEW_CKPT0"));
        push(make_fetch(0x80000340U, 0, "OBS_NEW_CKPT0"));

        // --------------------------------------------------------------------
        // D8: Committed State Updates & Precise Trap Flush (+ Same-Cycle Comm)
        // --------------------------------------------------------------------
        // Commit COND(1), COND(0), JAL, CALL x 9 (test sat at 8), RET x 10 (test floor at 0)
        push(make_comm(BR_COND, 1, "COMM_COND_1"));
        push(make_comm(BR_COND, 0, "COMM_COND_0"));
        push(make_comm(BR_JAL,  1, "COMM_JAL"));
        for (int i = 0; i < 9; ++i) push(make_comm(BR_CALL, 1, "COMM_CALL_SAT"));
        push(make_trap("TRAP_AFTER_COMM_SAT"));
        push(make_fetch(0x80000340U, 0, "OBS_TRAP_SAT"));
        for (int i = 0; i < 10; ++i) push(make_comm(BR_RET, 1, "COMM_RET_EMPTY"));
        push(make_trap("TRAP_AFTER_COMM_EMPTY"));
        push(make_fetch(0x80000340U, 0, "OBS_TRAP_EMPTY"));

        // Same-cycle comm_valid + trap_flush_valid for all 4 branch types
        for (uint8_t bt = 0; bt < 4; ++bt) {
            auto tx = make_trap("TRAP_PLUS_COMM");
            tx.comm_valid   = 1;
            tx.comm_br_type = bt;
            tx.comm_taken   = (bt == BR_COND) ? 1 : 1;
            push(tx);
            push(make_fetch(0x80000340U, 0, "OBS_TRAP_PLUS_COMM"));
        }

        // Verify ras_stack entries below comm_ras_tos survive speculative CALLs + trap_flush_valid
        // First align spec_ras_tos/cnt to comm_ras_tos/cnt via trap_flush
        push(make_trap("SYNC_SPEC_TO_COMM_FOR_RAS"));
        // Fetch + commit 3 CALLs (0x80010000, 0x80010010, 0x80010020)
        for (uint32_t i = 0; i < 3; ++i) {
            auto tx = make_fetch(0x80010000U + (i << 4), 1, "RAS_COMM_CALL");
            tx.comm_valid   = 1;
            tx.comm_br_type = BR_CALL;
            tx.comm_taken   = 1;
            push(tx);
        }
        // Speculatively push 4 more CALLs (without committing)
        for (uint32_t i = 3; i < 7; ++i) {
            push(make_fetch(0x80010000U + (i << 4), 1, "RAS_SPEC_CALL_UNCOMM"));
        }
        // Precise trap flush -> restores comm_ras_tos/cnt; unwinding 3 RETs must return committed addresses!
        push(make_trap("TRAP_PRESERVE_COMM_RAS"));
        for (int i = 0; i < 3; ++i) {
            push(make_fetch(0x80000340U, 1, "RAS_POP_PRESERVED_COMM"));
        }

        // --------------------------------------------------------------------
        // D9: 3-Way Priority Collisions (Trap > Mispred > FetchAdv)
        // --------------------------------------------------------------------
        // Collision 1: Trap + Mispred + FetchAdv + Comm + CkptSave all high simultaneously
        {
            auto tx = make_upd(0x80040000U, 0x80041000U, BR_COND, 1, 0x012, 1, 0, 0, 5, 5, "COLL_3WAY_TRAP_WINS");
            tx.trap_flush_valid  = 1;
            tx.comm_valid        = 1;
            tx.comm_br_type      = BR_COND;
            tx.comm_taken        = 1;
            tx.fetch_valid       = 1;
            tx.fetch_advance     = 1;
            tx.fetch_pc          = 0x80000360U;  // hits COND
            tx.ckpt_save_en      = 1;
            tx.ckpt_save_id      = 2;
            tx.ckpt_save_ghr     = 0x333;
            tx.ckpt_save_ras_tos = 2;
            tx.ckpt_save_ras_cnt = 2;
            push(tx);
        }
        // Verify BTB trained 0x80040000 despite trap_flush_valid, and spec state followed trap+comm
        push(make_fetch(0x80040000U, 0, "VERIFY_BTB_TRAINED_ON_TRAP"));

        // Collision 2: Mispred + FetchAdv (no trap) -> Mispred wins over FetchAdv
        {
            auto tx = make_upd(0x80040010U, 0x80042000U, BR_COND, 0, 0x111, 1, 1, 2, 0, 0, "COLL_MISP_BEATS_FETCH");
            tx.fetch_valid   = 1;
            tx.fetch_advance = 1;
            tx.fetch_pc      = 0x80010000U;  // hits CALL
            push(tx);
        }
        push(make_fetch(0x80000340U, 0, "OBS_MISP_BEAT_FETCH"));

        // Collision 3: Non-mispred upd_valid + FetchAdv (no trap) -> FetchAdv updates spec state!
        {
            auto tx = make_upd(0x80040020U, 0x80043000U, BR_JAL, 1, 0, 0, 0, 0, 0, 0, "COLL_NOMISP_FETCH_ADV");
            tx.fetch_valid   = 1;
            tx.fetch_advance = 1;
            tx.fetch_pc      = 0x80010000U;  // hits CALL -> must push RAS!
            push(tx);
        }
        push(make_fetch(0x80000340U, 1, "OBS_NOMISP_FETCH_PUSHED"));

        // --------------------------------------------------------------------
        // D10: Hart-ID Clamping Corner (NUM_HARTS=1 -> hart=1 clamps to 0)
        //      and Mid-Flight Synchronous Reset with All Enables High
        // --------------------------------------------------------------------
        {
            auto tx = make_fetch(0x80040000U, 1, "HART1_CLAMP_FETCH");
            tx.fetch_hart = 1;
            push(tx);
        }
        {
            auto tx = make_reset("MIDFLIGHT_RST_ALL_EN");
            tx.fetch_valid      = 1;
            tx.fetch_advance    = 1;
            tx.fetch_pc         = 0x80040000U;
            tx.upd_valid        = 1;
            tx.upd_pc           = 0x80040000U;
            tx.upd_target       = 0x80049000U;
            tx.upd_br_type      = BR_JAL;
            tx.upd_taken        = 1;
            tx.upd_mispred      = 1;
            tx.ckpt_save_en     = 1;
            tx.ckpt_save_ghr    = 0x3FF;
            tx.comm_valid       = 1;
            tx.comm_br_type     = BR_CALL;
            tx.trap_flush_valid = 1;
            push(tx);
        }
        // Verify post-midflight-reset clean state (all previously trained PCs must miss!)
        push(make_fetch(0x80040000U, 0, "POST_MIDRST_MISS"));
        push(make_fetch(0x80000360U, 0, "POST_MIDRST_GHR0"));
    }

    void emit_random_suite(dv::DvRng& rng, uint64_t num_cycles) {
        using namespace bp_spec;

        // Prime all 8 RAS stack slots via 8 CALLs right after reset so any
        // randomized direct rollback / checkpoint recovery reads deterministic RAS data
        std::vector<uint32_t> hot_blocks;
        // 16 hot 16B blocks sharing a few BTB sets to force frequent 2-way hits,
        // same-block multi-branch selection, and PLRU evictions
        const uint32_t base_sets[4] = {0x00U, 0x01U, 0x1FU, 0x3FU};
        for (int s = 0; s < 4; ++s) {
            for (int t = 0; t < 4; ++t) {
                uint32_t pc = 0x80000000U | (static_cast<uint32_t>(t) << 10) | (base_sets[s] << 4);
                hot_blocks.push_back(pc);
            }
        }
        // Plus corner wraparound block
        hot_blocks.push_back(0xFFFFFFF0U);

        // Prime all 8 RAS entries using CALLs at hot_blocks[0..7]
        for (uint32_t i = 0; i < 8; ++i) {
            uint32_t cpc = hot_blocks[i] | ((i & 3U) << 2);
            push(make_upd(cpc, 0x80100000U + (i << 6), BR_CALL, 1, 0, 0, 0, 0, 0, 0, "RND_PRIME_CALL_TR"));
            push(make_fetch(hot_blocks[i], 1, "RND_PRIME_CALL_PUSH"));
        }

        auto pick_pc = [&]() -> uint32_t {
            int r = rng.range_int(0, 99);
            uint32_t pc = 0;
            if (r < 75) {
                pc = rng.pick_one(hot_blocks) | (rng.range_u32(0, 3) << 2);
            } else if (r < 90) {
                // Random PC in a smaller tag space for Gshare aliasing
                pc = 0x80000000U | (rng.range_u32(0, 0x3FFFU) << 2);
            } else {
                pc = rng.u32() & 0xFFFFFFFCU;
            }
            // Occasionally inject non-zero low bits [1:0] (10% chance)
            if (rng.chance(10)) pc |= rng.range_u32(1, 3);
            return pc;
        };

        auto pick_target = [&]() -> uint32_t {
            uint32_t t = rng.chance(70)
                             ? (rng.pick_one(hot_blocks) | (rng.range_u32(0, 3) << 2))
                             : (rng.u32() & 0xFFFFFFFCU);
            if (rng.chance(10)) t |= rng.range_u32(1, 3);
            return t;
        };

        enum class Cat {
            FETCH_ONLY,
            UPD_TRAIN,
            UPD_MISPRED,
            CKPT_SAVE,
            COMM_ONLY,
            TRAP_FLUSH,
            MULTI_COLLISION,
            IDLE_BUBBLE,
            MID_RESET
        };

        dv::WeightedPicker<Cat> picker;
        picker.add(Cat::FETCH_ONLY,      30)
              .add(Cat::UPD_TRAIN,       22)
              .add(Cat::UPD_MISPRED,     12)
              .add(Cat::CKPT_SAVE,        6)
              .add(Cat::COMM_ONLY,        8)
              .add(Cat::TRAP_FLUSH,       5)
              .add(Cat::MULTI_COLLISION, 12)
              .add(Cat::IDLE_BUBBLE,      4)
              .add(Cat::MID_RESET,        1);

        for (uint64_t i = 0; i < num_cycles; ++i) {
            Cat c = picker.pick(rng);
            BranchPredictor_InTx tx;

            if (c == Cat::MID_RESET) {
                tx.reset            = 1;
                tx.fetch_valid      = rng.chance(50) ? 1 : 0;
                tx.fetch_advance    = rng.chance(50) ? 1 : 0;
                tx.fetch_pc         = pick_pc();
                tx.upd_valid        = rng.chance(50) ? 1 : 0;
                tx.upd_pc           = pick_pc();
                tx.upd_target       = pick_target();
                tx.upd_br_type      = static_cast<uint8_t>(rng.range_u32(0, 3));
                tx.upd_taken        = static_cast<uint8_t>(rng.range_u32(0, 1));
                tx.trap_flush_valid = rng.chance(50) ? 1 : 0;
                tx.desc             = "RND_MID_RESET";
                push(tx);
                // Re-prime all 8 RAS entries after reset so subsequent direct rollbacks never read uninitialized slots
                for (uint32_t k = 0; k < 8; ++k) {
                    uint32_t cpc = hot_blocks[k] | ((k & 3U) << 2);
                    push(make_upd(cpc, 0x80100000U + (k << 6), BR_CALL, 1, 0, 0, 0, 0, 0, 0, "RND_REPRIME_TR"));
                    push(make_fetch(hot_blocks[k], 1, "RND_REPRIME_PUSH"));
                }
                continue;
            }

            if (c == Cat::IDLE_BUBBLE) {
                tx.fetch_pc = pick_pc();
                tx.desc     = "RND_IDLE";
                push(tx);
                continue;
            }

            if (c == Cat::FETCH_ONLY || c == Cat::MULTI_COLLISION) {
                tx.fetch_valid   = 1;
                tx.fetch_advance = rng.chance(80) ? 1 : 0;
                tx.fetch_pc      = pick_pc();
                tx.fetch_hart    = rng.chance(5) ? 1 : 0;
            }

            if (c == Cat::UPD_TRAIN || c == Cat::UPD_MISPRED ||
                (c == Cat::MULTI_COLLISION && rng.chance(85))) {
                tx.upd_valid    = 1;
                tx.upd_hart     = rng.chance(5) ? 1 : 0;
                tx.upd_pc       = pick_pc();
                tx.upd_target   = pick_target();
                tx.upd_br_type  = static_cast<uint8_t>(rng.range_u32(0, 3));
                tx.upd_taken    = (tx.upd_br_type == BR_COND)
                                      ? static_cast<uint8_t>(rng.range_u32(0, 1))
                                      : (rng.chance(90) ? 1 : 0);
                tx.upd_mispred  = (c == Cat::UPD_MISPRED) ? 1 : (c == Cat::MULTI_COLLISION && rng.chance(60) ? 1 : 0);
                tx.upd_use_ckpt = rng.chance(55) ? 1 : 0;
                tx.upd_ckpt_id  = static_cast<uint8_t>(rng.range_u32(0, 3));
                tx.upd_ghr      = static_cast<uint16_t>(rng.range_u32(0, 0x3FFU));
                tx.upd_ras_tos  = static_cast<uint8_t>(rng.range_u32(0, 7));
                tx.upd_ras_cnt  = static_cast<uint8_t>(rng.range_u32(0, 8));
            }

            if (c == Cat::CKPT_SAVE || (c == Cat::MULTI_COLLISION && rng.chance(40))) {
                tx.ckpt_save_en      = 1;
                tx.ckpt_save_hart    = rng.chance(5) ? 1 : 0;
                tx.ckpt_save_id      = static_cast<uint8_t>(rng.range_u32(0, 3));
                tx.ckpt_save_ghr     = static_cast<uint16_t>(rng.range_u32(0, 0x3FFU));
                tx.ckpt_save_ras_tos = static_cast<uint8_t>(rng.range_u32(0, 7));
                tx.ckpt_save_ras_cnt = static_cast<uint8_t>(rng.range_u32(0, 8));
            }

            if (c == Cat::COMM_ONLY || (c == Cat::MULTI_COLLISION && rng.chance(50))) {
                tx.comm_valid   = 1;
                tx.comm_hart    = rng.chance(5) ? 1 : 0;
                tx.comm_br_type = static_cast<uint8_t>(rng.range_u32(0, 3));
                tx.comm_taken   = static_cast<uint8_t>(rng.range_u32(0, 1));
            }

            if (c == Cat::TRAP_FLUSH || (c == Cat::MULTI_COLLISION && rng.chance(35))) {
                tx.trap_flush_valid = 1;
                tx.trap_flush_hart  = rng.chance(5) ? 1 : 0;
            }

            // Ensure non-idle when in multi-collision
            if (c == Cat::MULTI_COLLISION && !tx.fetch_valid && !tx.upd_valid &&
                !tx.ckpt_save_en && !tx.comm_valid && !tx.trap_flush_valid) {
                tx.fetch_valid   = 1;
                tx.fetch_advance = 1;
                tx.fetch_pc      = pick_pc();
            }

            switch (c) {
                case Cat::FETCH_ONLY:      tx.desc = "RND_FETCH"; break;
                case Cat::UPD_TRAIN:       tx.desc = "RND_UPD";   break;
                case Cat::UPD_MISPRED:     tx.desc = "RND_MISP";  break;
                case Cat::CKPT_SAVE:       tx.desc = "RND_CKPT";  break;
                case Cat::COMM_ONLY:       tx.desc = "RND_COMM";  break;
                case Cat::TRAP_FLUSH:      tx.desc = "RND_TRAP";  break;
                case Cat::MULTI_COLLISION: tx.desc = "RND_COLL";  break;
                default:                   tx.desc = "RND";       break;
            }
            push(tx);
        }
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(600, 1400, len_override);
        emit_directed_suite();
        emit_random_suite(rng, rand_len);
    }

    bool has_next() const { return !tx_queue.empty(); }

    BranchPredictor_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ----------------------------------------------------------------------------
// 2. DRIVER: Drives DUT Inputs & Assigns Monotonic Sequence IDs
// ----------------------------------------------------------------------------
class BranchPredictor_Driver {
public:
    uint64_t next_seq_id = 1;

    static void clear_inputs(VBranchPredictor_dv* dut) {
        dut->reset             = 0;
        dut->fetch_valid       = 0;
        dut->fetch_advance     = 0;
        dut->fetch_hart        = 0;
        dut->fetch_pc          = 0;
        dut->ckpt_save_en      = 0;
        dut->ckpt_save_id      = 0;
        dut->ckpt_save_hart    = 0;
        dut->ckpt_save_ghr     = 0;
        dut->ckpt_save_ras_tos = 0;
        dut->ckpt_save_ras_cnt = 0;
        dut->upd_valid         = 0;
        dut->upd_hart          = 0;
        dut->upd_pc            = 0;
        dut->upd_target        = 0;
        dut->upd_br_type       = 0;
        dut->upd_taken         = 0;
        dut->upd_mispred       = 0;
        dut->upd_use_ckpt      = 0;
        dut->upd_ckpt_id       = 0;
        dut->upd_ghr           = 0;
        dut->upd_ras_tos       = 0;
        dut->upd_ras_cnt       = 0;
        dut->comm_valid        = 0;
        dut->comm_hart         = 0;
        dut->comm_br_type      = 0;
        dut->comm_taken        = 0;
        dut->trap_flush_valid  = 0;
        dut->trap_flush_hart   = 0;
    }

    void drive(VBranchPredictor_dv* dut, BranchPredictor_InTx& tx) {
        const bool is_active = !tx.reset && (tx.fetch_valid || tx.ckpt_save_en ||
                                             tx.upd_valid || tx.comm_valid || tx.trap_flush_valid);
        tx.seq_id = is_active ? next_seq_id++ : 0;

        dut->reset             = tx.reset & 0x1U;
        dut->fetch_valid       = tx.fetch_valid & 0x1U;
        dut->fetch_advance     = tx.fetch_advance & 0x1U;
        dut->fetch_hart        = tx.fetch_hart & 0x1U;
        dut->fetch_pc          = tx.fetch_pc;
        dut->ckpt_save_en      = tx.ckpt_save_en & 0x1U;
        dut->ckpt_save_id      = tx.ckpt_save_id & 0x3U;
        dut->ckpt_save_hart    = tx.ckpt_save_hart & 0x1U;
        dut->ckpt_save_ghr     = tx.ckpt_save_ghr & 0x3FFU;
        dut->ckpt_save_ras_tos = tx.ckpt_save_ras_tos & 0x7U;
        dut->ckpt_save_ras_cnt = tx.ckpt_save_ras_cnt & 0xFU;
        dut->upd_valid         = tx.upd_valid & 0x1U;
        dut->upd_hart          = tx.upd_hart & 0x1U;
        dut->upd_pc            = tx.upd_pc;
        dut->upd_target        = tx.upd_target;
        dut->upd_br_type       = tx.upd_br_type & 0x3U;
        dut->upd_taken         = tx.upd_taken & 0x1U;
        dut->upd_mispred       = tx.upd_mispred & 0x1U;
        dut->upd_use_ckpt      = tx.upd_use_ckpt & 0x1U;
        dut->upd_ckpt_id       = tx.upd_ckpt_id & 0x3U;
        dut->upd_ghr           = tx.upd_ghr & 0x3FFU;
        dut->upd_ras_tos       = tx.upd_ras_tos & 0x7U;
        dut->upd_ras_cnt       = tx.upd_ras_cnt & 0xFU;
        dut->comm_valid        = tx.comm_valid & 0x1U;
        dut->comm_hart         = tx.comm_hart & 0x1U;
        dut->comm_br_type      = tx.comm_br_type & 0x3U;
        dut->comm_taken        = tx.comm_taken & 0x1U;
        dut->trap_flush_valid  = tx.trap_flush_valid & 0x1U;
        dut->trap_flush_hart   = tx.trap_flush_hart & 0x1U;
    }
};

// ----------------------------------------------------------------------------
// 3. CHECKER / SCOREBOARD: Independent Spec-Derived Golden Model + Coverage
// ----------------------------------------------------------------------------
class BranchPredictor_Checker {
public:
    struct BtbEntry {
        bool     valid  = false;
        uint32_t tag    = 0;  // 22 bits: pc[31:10]
        uint8_t  offset = 0;  // 2 bits:  pc[3:2]
        uint32_t target = 0;  // 30 bits: target[31:2]
        uint8_t  type   = 0;  // 2 bits:  BR_*
    };

    // Golden architectural state (derived exclusively from BranchPredictor.json)
    BtbEntry btb[bp_spec::BTB_WAYS][bp_spec::BTB_SETS];
    uint8_t  btb_plru[bp_spec::BTB_SETS]{};
    uint8_t  gshare_pht[bp_spec::GSHARE_ROWS][bp_spec::GSHARE_SLOTS]{};

    uint16_t spec_ghr[bp_spec::NUM_HARTS]{};
    uint8_t  spec_ras_tos[bp_spec::NUM_HARTS]{};
    uint8_t  spec_ras_cnt[bp_spec::NUM_HARTS]{};
    uint32_t ras_stack[bp_spec::NUM_HARTS][bp_spec::RAS_DEPTH]{};

    uint16_t comm_ghr[bp_spec::NUM_HARTS]{};
    uint8_t  comm_ras_tos[bp_spec::NUM_HARTS]{};
    uint8_t  comm_ras_cnt[bp_spec::NUM_HARTS]{};

    uint16_t ckpt_ghr[bp_spec::NUM_HARTS][bp_spec::NUM_CKPTS]{};
    uint8_t  ckpt_ras_tos[bp_spec::NUM_HARTS][bp_spec::NUM_CKPTS]{};
    uint8_t  ckpt_ras_cnt[bp_spec::NUM_HARTS][bp_spec::NUM_CKPTS]{};

    std::map<uint64_t, BranchPredictor_InTx> pending_in;
    dv::CoverageCollector cov;

    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int idle_checked  = 0;
    int fail_print_budget = 25;

    BranchPredictor_Checker() {
        reset_model();
        define_coverage_bins();
    }

    void define_coverage_bins() {
        cov.define("reset/initial", 1);
        cov.define("reset/midflight", 1);
        cov.define("fetch/idle_valid0", 1);
        cov.define("fetch/btb_miss", 1);
        cov.define("fetch/btb_hit_way0", 1);
        cov.define("fetch/btb_hit_way1", 1);
        cov.define("fetch/dual_way_w0_wins", 1);
        cov.define("fetch/dual_way_w1_wins", 1);
        cov.define("fetch/pc_wrap_fallthrough", 1);
        cov.define("fetch/misaligned_low_bits", 1);
        cov.define("fetch/no_advance_stall", 1);
        for (int off = 0; off < 4; ++off) {
            cov.define("fetch/start_off_" + std::to_string(off), 1);
        }
        cov.define("pred/cond_taken", 1);
        cov.define("pred/cond_not_taken", 1);
        cov.define("pred/jal_taken", 1);
        cov.define("pred/call_taken", 1);
        cov.define("pred/ret_ras_hit", 1);
        cov.define("pred/ret_ras_empty_fallback", 1);
        cov.define("btb/alloc_way0", 1);
        cov.define("btb/alloc_way1", 1);
        cov.define("btb/evict_way0_plru", 1);
        cov.define("btb/evict_way1_plru", 1);
        cov.define("btb/inplace_update_way0", 1);
        cov.define("btb/inplace_update_way1", 1);
        cov.define("btb/nt_cond_miss_no_alloc", 1);
        cov.define("btb/fetch_plru_touch", 1);
        cov.define("gshare/sat_up_3", 1);
        cov.define("gshare/sat_down_0", 1);
        cov.define("gshare/non_cond_no_pht_upd", 1);
        cov.define("ras/push_wrap_sat8", 1);
        cov.define("ras/pop_normal", 1);
        cov.define("ras/pop_empty_no_underflow", 1);
        for (int c = 0; c < 4; ++c) {
            cov.define("ckpt/save_slot_" + std::to_string(c), 1);
            cov.define("ckpt/rollback_slot_" + std::to_string(c), 1);
        }
        cov.define("mispred/direct_cond", 1);
        cov.define("mispred/direct_jal", 1);
        cov.define("mispred/direct_call", 1);
        cov.define("mispred/direct_ret", 1);
        cov.define("mispred/same_cycle_ckpt_rw", 1);
        cov.define("comm/cond", 1);
        cov.define("comm/jal", 1);
        cov.define("comm/call_sat8", 1);
        cov.define("comm/ret_empty", 1);
        cov.define("priority/trap_only", 1);
        cov.define("priority/trap_plus_comm", 1);
        cov.define("priority/trap_over_mispred_and_fetch", 1);
        cov.define("priority/mispred_over_fetch", 1);
        cov.define("priority/nomispred_fetch_advances", 1);
        cov.define("corner/hart1_clamped", 1);
    }

    void reset_model() {
        for (int w = 0; w < bp_spec::BTB_WAYS; ++w) {
            for (int s = 0; s < bp_spec::BTB_SETS; ++s) {
                btb[w][s] = BtbEntry{};
            }
        }
        for (int s = 0; s < bp_spec::BTB_SETS; ++s) btb_plru[s] = 0;
        for (int r = 0; r < bp_spec::GSHARE_ROWS; ++r) {
            for (int k = 0; k < bp_spec::GSHARE_SLOTS; ++k) {
                gshare_pht[r][k] = 1U;  // 2'b01 (weakly not-taken)
            }
        }
        for (int h = 0; h < bp_spec::NUM_HARTS; ++h) {
            spec_ghr[h]     = 0;
            spec_ras_tos[h] = 0;
            spec_ras_cnt[h] = 0;
            comm_ghr[h]     = 0;
            comm_ras_tos[h] = 0;
            comm_ras_cnt[h] = 0;
            for (int c = 0; c < bp_spec::NUM_CKPTS; ++c) {
                ckpt_ghr[h][c]     = 0;
                ckpt_ras_tos[h][c] = 0;
                ckpt_ras_cnt[h][c] = 0;
            }
        }
    }

    struct CombResult {
        BranchPredictor_OutTx exp;
        bool     w0_elig  = false;
        bool     w1_elig  = false;
        uint8_t  hit_way1 = 0;
        uint8_t  hit_off  = 3;
        uint8_t  hit_type = 0;
    };

    CombResult eval_comb(const BranchPredictor_InTx& in) const {
        using namespace bp_spec;
        CombResult res;
        const uint8_t  fh         = clamp_hart(in.fetch_hart);
        const uint32_t f_btb_idx  = (in.fetch_pc >> 4) & 0x3FU;
        const uint32_t f_btb_tag  = (in.fetch_pc >> 10) & 0x3FFFFFU;
        const uint8_t  f_start_off = static_cast<uint8_t>((in.fetch_pc >> 2) & 0x3U);

        const auto& e0 = btb[0][f_btb_idx];
        const auto& e1 = btb[1][f_btb_idx];

        res.w0_elig = e0.valid && (e0.tag == f_btb_tag) && (e0.offset >= f_start_off);
        res.w1_elig = e1.valid && (e1.tag == f_btb_tag) && (e1.offset >= f_start_off);

        if (res.w0_elig && res.w1_elig) {
            res.hit_way1 = (e1.offset < e0.offset) ? 1U : 0U;  // tie favors Way 0
        } else if (res.w1_elig) {
            res.hit_way1 = 1U;
        } else {
            res.hit_way1 = 0U;
        }

        const bool btb_hit = (in.fetch_valid != 0) && (res.w0_elig || res.w1_elig);
        const auto& win    = res.hit_way1 ? e1 : e0;

        res.hit_off  = btb_hit ? win.offset : 3U;
        res.hit_type = btb_hit ? win.type   : BR_COND;

        const uint16_t cur_ghr = spec_ghr[fh];
        const uint8_t  cur_tos = spec_ras_tos[fh];
        const uint8_t  cur_cnt = spec_ras_cnt[fh];

        const uint32_t row_idx  = (((in.fetch_pc >> 4) & 0xFFU) ^ ((cur_ghr >> 2) & 0xFFU)) & 0xFFU;
        const uint32_t slot_idx = (static_cast<uint32_t>(res.hit_off) ^ (cur_ghr & 0x3U)) & 0x3U;
        const uint8_t  pht_ctr  = gshare_pht[row_idx][slot_idx];

        const bool taken = btb_hit && ((res.hit_type != BR_COND) || ((pht_ctr >> 1) & 1U));

        uint32_t target = 0;
        if (taken) {
            if (res.hit_type == BR_RET && cur_cnt != 0) {
                uint8_t top_idx = static_cast<uint8_t>((cur_tos - 1U) & 0x7U);
                target = ras_stack[fh][top_idx];
            } else {
                target = (win.target << 2);
            }
        } else {
            target = (in.fetch_pc & 0xFFFFFFF0U) + 0x10U;
        }

        uint8_t vmask = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            if ((in.fetch_valid != 0) && (i >= f_start_off) && (!taken || i <= res.hit_off)) {
                vmask |= static_cast<uint8_t>(1U << i);
            }
        }

        res.exp.pred_btb_hit     = btb_hit ? 1U : 0U;
        res.exp.pred_taken       = taken ? 1U : 0U;
        res.exp.pred_br_offset   = res.hit_off;
        res.exp.pred_br_type     = res.hit_type;
        res.exp.pred_target      = target;
        res.exp.pred_valid_mask  = vmask;
        res.exp.pred_ghr_out     = cur_ghr;
        res.exp.pred_ras_tos_out = cur_tos;
        res.exp.pred_ras_cnt_out = cur_cnt;
        return res;
    }

    void step_sequential(const BranchPredictor_InTx& in, const CombResult& comb) {
        using namespace bp_spec;

        if (in.fetch_hart || in.ckpt_save_hart || in.upd_hart || in.comm_hart || in.trap_flush_hart) {
            cov.hit("corner/hart1_clamped");
        }

        // Snapshot pre-edge checkpoints for same-cycle save + mispred rollback
        uint16_t pre_ckpt_ghr[NUM_HARTS][NUM_CKPTS];
        uint8_t  pre_ckpt_tos[NUM_HARTS][NUM_CKPTS];
        uint8_t  pre_ckpt_cnt[NUM_HARTS][NUM_CKPTS];
        for (int h = 0; h < NUM_HARTS; ++h) {
            for (int c = 0; c < NUM_CKPTS; ++c) {
                pre_ckpt_ghr[h][c] = ckpt_ghr[h][c];
                pre_ckpt_tos[h][c] = ckpt_ras_tos[h][c];
                pre_ckpt_cnt[h][c] = ckpt_ras_cnt[h][c];
            }
        }

        // 1. BTB & Gshare Training (EX Stage) — runs regardless of trap_flush_valid
        const uint32_t f_btb_idx = (in.fetch_pc >> 4) & 0x3FU;
        if (in.upd_valid) {
            const uint32_t u_btb_idx = (in.upd_pc >> 4) & 0x3FU;
            const uint32_t u_btb_tag = (in.upd_pc >> 10) & 0x3FFFFFU;
            const uint8_t  u_offset  = static_cast<uint8_t>((in.upd_pc >> 2) & 0x3U);
            const uint32_t u_tgt30   = (in.upd_target >> 2) & 0x3FFFFFFFU;
            const uint8_t  u_type    = in.upd_br_type & 0x3U;

            const bool match0 = btb[0][u_btb_idx].valid &&
                                (btb[0][u_btb_idx].tag == u_btb_tag) &&
                                (btb[0][u_btb_idx].offset == u_offset);
            const bool match1 = btb[1][u_btb_idx].valid &&
                                (btb[1][u_btb_idx].tag == u_btb_tag) &&
                                (btb[1][u_btb_idx].offset == u_offset);

            if (match0) {
                btb[0][u_btb_idx].target = u_tgt30;
                btb[0][u_btb_idx].type   = u_type;
                btb_plru[u_btb_idx]      = 1U;
                cov.hit("btb/inplace_update_way0");
            } else if (match1) {
                btb[1][u_btb_idx].target = u_tgt30;
                btb[1][u_btb_idx].type   = u_type;
                btb_plru[u_btb_idx]      = 0U;
                cov.hit("btb/inplace_update_way1");
            } else if (in.upd_taken || (u_type != BR_COND)) {
                uint8_t alloc_way = 0;
                if (!btb[0][u_btb_idx].valid) {
                    alloc_way = 0;
                    cov.hit("btb/alloc_way0");
                } else if (!btb[1][u_btb_idx].valid) {
                    alloc_way = 1;
                    cov.hit("btb/alloc_way1");
                } else {
                    alloc_way = btb_plru[u_btb_idx] & 0x1U;
                    cov.hit(alloc_way == 0 ? "btb/evict_way0_plru" : "btb/evict_way1_plru");
                }
                btb[alloc_way][u_btb_idx].valid  = true;
                btb[alloc_way][u_btb_idx].tag    = u_btb_tag;
                btb[alloc_way][u_btb_idx].offset = u_offset;
                btb[alloc_way][u_btb_idx].target = u_tgt30;
                btb[alloc_way][u_btb_idx].type   = u_type;
                btb_plru[u_btb_idx]              = static_cast<uint8_t>((~alloc_way) & 0x1U);
            } else {
                cov.hit("btb/nt_cond_miss_no_alloc");
            }

            if (u_type == BR_COND) {
                const uint32_t u_row  = (((in.upd_pc >> 4) & 0xFFU) ^ ((in.upd_ghr >> 2) & 0xFFU)) & 0xFFU;
                const uint32_t u_slot = (static_cast<uint32_t>(u_offset) ^ (in.upd_ghr & 0x3U)) & 0x3U;
                uint8_t& ctr = gshare_pht[u_row][u_slot];
                if (in.upd_taken) {
                    if (ctr == 3U) cov.hit("gshare/sat_up_3");
                    else ctr++;
                } else {
                    if (ctr == 0U) cov.hit("gshare/sat_down_0");
                    else ctr--;
                }
            } else {
                cov.hit("gshare/non_cond_no_pht_upd");
            }
        } else if (in.fetch_valid && in.fetch_advance && comb.exp.pred_btb_hit) {
            btb_plru[f_btb_idx] = static_cast<uint8_t>((~comb.hit_way1) & 0x1U);
            cov.hit("btb/fetch_plru_touch");
        }

        // 2. Checkpoint Save
        if (in.ckpt_save_en) {
            const uint8_t sh  = clamp_hart(in.ckpt_save_hart);
            const uint8_t cid = in.ckpt_save_id & 0x3U;
            ckpt_ghr[sh][cid]     = in.ckpt_save_ghr & 0x3FFU;
            ckpt_ras_tos[sh][cid] = in.ckpt_save_ras_tos & 0x7U;
            ckpt_ras_cnt[sh][cid] = in.ckpt_save_ras_cnt & 0xFU;
            cov.hit("ckpt/save_slot_" + std::to_string(cid));
        }

        // 3. Committed GHR / RAS Update (compute next values per hart)
        uint16_t next_comm_ghr[NUM_HARTS];
        uint8_t  next_comm_tos[NUM_HARTS];
        uint8_t  next_comm_cnt[NUM_HARTS];
        for (int h = 0; h < NUM_HARTS; ++h) {
            next_comm_ghr[h] = comm_ghr[h];
            next_comm_tos[h] = comm_ras_tos[h];
            next_comm_cnt[h] = comm_ras_cnt[h];
        }
        if (in.comm_valid) {
            const uint8_t ch = clamp_hart(in.comm_hart);
            const uint8_t ct = in.comm_br_type & 0x3U;
            if (ct == BR_COND) {
                next_comm_ghr[ch] = static_cast<uint16_t>(((comm_ghr[ch] << 1) | (in.comm_taken & 1U)) & 0x3FFU);
                cov.hit("comm/cond");
            } else if (ct == BR_JAL) {
                cov.hit("comm/jal");
            } else if (ct == BR_CALL) {
                next_comm_tos[ch] = static_cast<uint8_t>((comm_ras_tos[ch] + 1U) & 0x7U);
                if (comm_ras_cnt[ch] < RAS_DEPTH) {
                    next_comm_cnt[ch] = static_cast<uint8_t>(comm_ras_cnt[ch] + 1U);
                } else {
                    next_comm_cnt[ch] = RAS_DEPTH;
                    cov.hit("comm/call_sat8");
                }
            } else if (ct == BR_RET) {
                if (comm_ras_cnt[ch] != 0) {
                    next_comm_tos[ch] = static_cast<uint8_t>((comm_ras_tos[ch] - 1U) & 0x7U);
                    next_comm_cnt[ch] = static_cast<uint8_t>(comm_ras_cnt[ch] - 1U);
                } else {
                    cov.hit("comm/ret_empty");
                }
            }
        }
        for (int h = 0; h < NUM_HARTS; ++h) {
            comm_ghr[h]     = next_comm_ghr[h];
            comm_ras_tos[h] = next_comm_tos[h];
            comm_ras_cnt[h] = next_comm_cnt[h];
        }

        // 4. Speculative GHR / RAS Update per Hart with Strict 3-Level Priority
        for (int h = 0; h < NUM_HARTS; ++h) {
            const bool do_trap   = (in.trap_flush_valid != 0) && (clamp_hart(in.trap_flush_hart) == h);
            const bool do_misp   = (in.upd_valid != 0) && (in.upd_mispred != 0) && (clamp_hart(in.upd_hart) == h);
            const bool do_fadv   = (in.fetch_valid != 0) && (in.fetch_advance != 0) &&
                                   (comb.exp.pred_btb_hit != 0) && (clamp_hart(in.fetch_hart) == h);

            if (do_trap) {
                spec_ghr[h]     = next_comm_ghr[h];
                spec_ras_tos[h] = next_comm_tos[h];
                spec_ras_cnt[h] = next_comm_cnt[h];

                if (in.comm_valid && clamp_hart(in.comm_hart) == h) cov.hit("priority/trap_plus_comm");
                else cov.hit("priority/trap_only");
                if (do_misp && do_fadv) cov.hit("priority/trap_over_mispred_and_fetch");
            } else if (do_misp) {
                if (do_fadv) cov.hit("priority/mispred_over_fetch");
                uint16_t base_ghr = 0;
                uint8_t  base_tos = 0;
                uint8_t  base_cnt = 0;
                if (in.upd_use_ckpt) {
                    const uint8_t cid = in.upd_ckpt_id & 0x3U;
                    base_ghr = pre_ckpt_ghr[h][cid];
                    base_tos = pre_ckpt_tos[h][cid];
                    base_cnt = pre_ckpt_cnt[h][cid];
                    cov.hit("ckpt/rollback_slot_" + std::to_string(cid));
                    if (in.ckpt_save_en && clamp_hart(in.ckpt_save_hart) == h &&
                        (in.ckpt_save_id & 0x3U) == cid) {
                        cov.hit("mispred/same_cycle_ckpt_rw");
                    }
                } else {
                    base_ghr = in.upd_ghr & 0x3FFU;
                    base_tos = in.upd_ras_tos & 0x7U;
                    base_cnt = in.upd_ras_cnt & 0xFU;
                }

                const uint8_t ut = in.upd_br_type & 0x3U;
                spec_ghr[h]     = base_ghr;
                spec_ras_tos[h] = base_tos;
                spec_ras_cnt[h] = base_cnt;

                if (ut == BR_COND) {
                    spec_ghr[h] = static_cast<uint16_t>(((base_ghr << 1) | (in.upd_taken & 1U)) & 0x3FFU);
                    if (!in.upd_use_ckpt) cov.hit("mispred/direct_cond");
                } else if (ut == BR_JAL) {
                    if (!in.upd_use_ckpt) cov.hit("mispred/direct_jal");
                } else if (ut == BR_CALL) {
                    ras_stack[h][base_tos] = (in.upd_pc & 0xFFFFFFFCU) + 4U;
                    spec_ras_tos[h] = static_cast<uint8_t>((base_tos + 1U) & 0x7U);
                    spec_ras_cnt[h] = (base_cnt < RAS_DEPTH) ? static_cast<uint8_t>(base_cnt + 1U) : RAS_DEPTH;
                    if (!in.upd_use_ckpt) cov.hit("mispred/direct_call");
                } else if (ut == BR_RET) {
                    if (base_cnt != 0) {
                        spec_ras_tos[h] = static_cast<uint8_t>((base_tos - 1U) & 0x7U);
                        spec_ras_cnt[h] = static_cast<uint8_t>(base_cnt - 1U);
                    }
                    if (!in.upd_use_ckpt) cov.hit("mispred/direct_ret");
                }
            } else if (do_fadv) {
                if (in.upd_valid && !in.upd_mispred) cov.hit("priority/nomispred_fetch_advances");
                if (comb.hit_type == BR_COND) {
                    spec_ghr[h] = static_cast<uint16_t>(((spec_ghr[h] << 1) | (comb.exp.pred_taken & 1U)) & 0x3FFU);
                } else if (comb.hit_type == BR_CALL) {
                    uint32_t ret_addr = ((in.fetch_pc & 0xFFFFFFF0U) | (static_cast<uint32_t>(comb.hit_off) << 2)) + 4U;
                    ras_stack[h][spec_ras_tos[h]] = ret_addr;
                    spec_ras_tos[h] = static_cast<uint8_t>((spec_ras_tos[h] + 1U) & 0x7U);
                    if (spec_ras_cnt[h] < RAS_DEPTH) {
                        spec_ras_cnt[h]++;
                    } else {
                        spec_ras_cnt[h] = RAS_DEPTH;
                        cov.hit("ras/push_wrap_sat8");
                    }
                } else if (comb.hit_type == BR_RET) {
                    if (spec_ras_cnt[h] != 0) {
                        spec_ras_tos[h] = static_cast<uint8_t>((spec_ras_tos[h] - 1U) & 0x7U);
                        spec_ras_cnt[h]--;
                        cov.hit("ras/pop_normal");
                    } else {
                        cov.hit("ras/pop_empty_no_underflow");
                    }
                }
            }
        }
    }

    void record_comb_coverage(const BranchPredictor_InTx& in, const CombResult& comb) {
        using namespace bp_spec;
        if (!in.fetch_valid) {
            cov.hit("fetch/idle_valid0");
            return;
        }
        uint8_t start_off = static_cast<uint8_t>((in.fetch_pc >> 2) & 0x3U);
        cov.hit("fetch/start_off_" + std::to_string(start_off));
        if ((in.fetch_pc & 0x3U) != 0) cov.hit("fetch/misaligned_low_bits");
        if (!in.fetch_advance) cov.hit("fetch/no_advance_stall");
        if (!comb.exp.pred_taken && ((in.fetch_pc & 0xFFFFFFF0U) == 0xFFFFFFF0U)) {
            cov.hit("fetch/pc_wrap_fallthrough");
        }
        if (!comb.exp.pred_btb_hit) {
            cov.hit("fetch/btb_miss");
        } else {
            cov.hit(comb.hit_way1 ? "fetch/btb_hit_way1" : "fetch/btb_hit_way0");
            if (comb.w0_elig && comb.w1_elig) {
                cov.hit(comb.hit_way1 ? "fetch/dual_way_w1_wins" : "fetch/dual_way_w0_wins");
            }
            if (comb.hit_type == BR_COND) {
                cov.hit(comb.exp.pred_taken ? "pred/cond_taken" : "pred/cond_not_taken");
            } else if (comb.hit_type == BR_JAL) {
                cov.hit("pred/jal_taken");
            } else if (comb.hit_type == BR_CALL) {
                cov.hit("pred/call_taken");
            } else if (comb.hit_type == BR_RET) {
                cov.hit(comb.exp.pred_ras_cnt_out != 0 ? "pred/ret_ras_hit" : "pred/ret_ras_empty_fallback");
            }
        }
    }

    bool compare_outputs(const BranchPredictor_InTx& in,
                         const BranchPredictor_OutTx& got,
                         const BranchPredictor_OutTx& exp,
                         std::string& detail_out) {
        std::ostringstream diff;
        bool ok = true;
        auto chk_u = [&](const char* name, uint32_t g, uint32_t e, bool hex) {
            if (g != e) {
                if (!ok) diff << ", ";
                ok = false;
                diff << name << "(exp=" << (hex ? dv::fmt_hex32(e) : std::to_string(e))
                     << " got=" << (hex ? dv::fmt_hex32(g) : std::to_string(g)) << ")";
            }
        };
        chk_u("btb_hit", got.pred_btb_hit,     exp.pred_btb_hit,     false);
        chk_u("taken",   got.pred_taken,       exp.pred_taken,       false);
        chk_u("br_off",  got.pred_br_offset,   exp.pred_br_offset,   false);
        chk_u("br_type", got.pred_br_type,     exp.pred_br_type,     false);
        chk_u("target",  got.pred_target,      exp.pred_target,      true);
        chk_u("vmask",   got.pred_valid_mask,  exp.pred_valid_mask,  false);
        chk_u("ghr",     got.pred_ghr_out,     exp.pred_ghr_out,     true);
        chk_u("ras_tos", got.pred_ras_tos_out, exp.pred_ras_tos_out, false);
        chk_u("ras_cnt", got.pred_ras_cnt_out, exp.pred_ras_cnt_out, false);

        if (!ok) {
            detail_out = "FAIL [" + diff.str() + "]";
            if (fail_print_budget > 0) {
                fail_print_budget--;
                std::cerr << "[CHECKER-FAIL] Cycle=" << got.complete_cycle
                          << " SEQ#" << got.seq_id
                          << " f_v=" << static_cast<int>(in.fetch_valid)
                          << " f_adv=" << static_cast<int>(in.fetch_advance)
                          << " f_pc=" << dv::fmt_hex32(in.fetch_pc)
                          << " u_v=" << static_cast<int>(in.upd_valid)
                          << " u_pc=" << dv::fmt_hex32(in.upd_pc)
                          << " trap=" << static_cast<int>(in.trap_flush_valid)
                          << " | " << detail_out << "\n";
            }
        }
        return ok;
    }

    // Required SingleCycleMonitor callbacks
    void on_reset() {
        if (total_checked == 0) cov.hit("reset/initial");
        else cov.hit("reset/midflight");
        pending_in.clear();
        reset_model();
    }

    void write_input(const BranchPredictor_InTx& in_tx) {
        pending_in[in_tx.seq_id] = in_tx;
    }

    std::string write_output(const BranchPredictor_OutTx& out_tx) {
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unrecorded seq_id=" << out_tx.seq_id << "\n";
            return "FAIL [Unknown SeqID]";
        }
        const BranchPredictor_InTx in_tx = it->second;
        pending_in.erase(it);
        total_checked++;

        CombResult comb = eval_comb(in_tx);
        record_comb_coverage(in_tx, comb);

        std::string detail;
        bool ok = compare_outputs(in_tx, out_tx, comb.exp, detail);

        // Advance golden model's synchronous state (models posedge clk)
        step_sequential(in_tx, comb);

        if (ok) {
            pass_count++;
            return "PASS";
        }
        fail_count++;
        return detail;
    }

    std::string check_idle(const BranchPredictor_InTx& in_tx,
                           const BranchPredictor_OutTx& out_tx,
                           uint64_t /*cycle_num*/) {
        idle_checked++;
        CombResult comb = eval_comb(in_tx);
        record_comb_coverage(in_tx, comb);
        std::string detail;
        bool ok = compare_outputs(in_tx, out_tx, comb.exp, detail);
        // No state updates when idle (all enables are 0)
        if (ok) return "PASS";
        fail_count++;
        return detail;
    }
};

// ----------------------------------------------------------------------------
// 4. PASSIVE PIN ADAPTER (Strictly const VBranchPredictor_dv* ONLY)
// ----------------------------------------------------------------------------
struct BranchPredictor_PinAdapter {
    static bool is_reset(const VBranchPredictor_dv* d) {
        return (d->reset & 0x1U) != 0;
    }

    static bool is_req_active(const VBranchPredictor_dv* d) {
        return ((d->fetch_valid & 0x1U) != 0) ||
               ((d->ckpt_save_en & 0x1U) != 0) ||
               ((d->upd_valid & 0x1U) != 0) ||
               ((d->comm_valid & 0x1U) != 0) ||
               ((d->trap_flush_valid & 0x1U) != 0);
    }

    static BranchPredictor_InTx sample_in(const VBranchPredictor_dv* d) {
        BranchPredictor_InTx tx;
        tx.reset             = d->reset & 0x1U;
        tx.fetch_valid       = d->fetch_valid & 0x1U;
        tx.fetch_advance     = d->fetch_advance & 0x1U;
        tx.fetch_hart        = d->fetch_hart & 0x1U;
        tx.fetch_pc          = d->fetch_pc;
        tx.ckpt_save_en      = d->ckpt_save_en & 0x1U;
        tx.ckpt_save_id      = d->ckpt_save_id & 0x3U;
        tx.ckpt_save_hart    = d->ckpt_save_hart & 0x1U;
        tx.ckpt_save_ghr     = d->ckpt_save_ghr & 0x3FFU;
        tx.ckpt_save_ras_tos = d->ckpt_save_ras_tos & 0x7U;
        tx.ckpt_save_ras_cnt = d->ckpt_save_ras_cnt & 0xFU;
        tx.upd_valid         = d->upd_valid & 0x1U;
        tx.upd_hart          = d->upd_hart & 0x1U;
        tx.upd_pc            = d->upd_pc;
        tx.upd_target        = d->upd_target;
        tx.upd_br_type       = d->upd_br_type & 0x3U;
        tx.upd_taken         = d->upd_taken & 0x1U;
        tx.upd_mispred       = d->upd_mispred & 0x1U;
        tx.upd_use_ckpt      = d->upd_use_ckpt & 0x1U;
        tx.upd_ckpt_id       = d->upd_ckpt_id & 0x3U;
        tx.upd_ghr           = d->upd_ghr & 0x3FFU;
        tx.upd_ras_tos       = d->upd_ras_tos & 0x7U;
        tx.upd_ras_cnt       = d->upd_ras_cnt & 0xFU;
        tx.comm_valid        = d->comm_valid & 0x1U;
        tx.comm_hart         = d->comm_hart & 0x1U;
        tx.comm_br_type      = d->comm_br_type & 0x3U;
        tx.comm_taken        = d->comm_taken & 0x1U;
        tx.trap_flush_valid  = d->trap_flush_valid & 0x1U;
        tx.trap_flush_hart   = d->trap_flush_hart & 0x1U;
        return tx;
    }

    static BranchPredictor_OutTx sample_out(const VBranchPredictor_dv* d) {
        BranchPredictor_OutTx out;
        out.pred_btb_hit     = d->pred_btb_hit & 0x1U;
        out.pred_taken       = d->pred_taken & 0x1U;
        out.pred_br_offset   = d->pred_br_offset & 0x3U;
        out.pred_br_type     = d->pred_br_type & 0x3U;
        out.pred_target      = d->pred_target;
        out.pred_valid_mask  = d->pred_valid_mask & 0xFU;
        out.pred_ghr_out     = d->pred_ghr_out & 0x3FFU;
        out.pred_ras_tos_out = d->pred_ras_tos_out & 0x7U;
        out.pred_ras_cnt_out = d->pred_ras_cnt_out & 0xFU;
        return out;
    }
};

using BranchPredictor_Monitor = dv::SingleCycleMonitor<
    VBranchPredictor_dv, BranchPredictor_InTx, BranchPredictor_OutTx, BranchPredictor_PinAdapter>;

// ----------------------------------------------------------------------------
// Trace Column Formatter (Strict Character-Width Alignment)
// ----------------------------------------------------------------------------
static std::string fmt_trace_cols(const BranchPredictor_InTx& in,
                                  const BranchPredictor_OutTx& out,
                                  bool is_reset) {
    std::ostringstream oss;
    // SeqID: 10 chars
    oss << dv::fmt_seq_id(in.seq_id, is_reset) << "|";
    // FetchPC: 12 chars (" 0xXXXXXXXX " or "     -      ")
    if (!is_reset && in.fetch_valid) {
        oss << " " << dv::fmt_hex32(in.fetch_pc) << " |";
    } else {
        oss << "     -      |";
    }
    // Flags (F/A/U/M/C/K/T): 9 chars (" FAU-C-T ")
    if (is_reset) {
        oss << "   RST   |";
    } else {
        char fl[8];
        fl[0] = in.fetch_valid      ? 'F' : '.';
        fl[1] = in.fetch_advance    ? 'A' : '.';
        fl[2] = in.upd_valid        ? 'U' : '.';
        fl[3] = in.upd_mispred      ? 'M' : '.';
        fl[4] = in.comm_valid       ? 'C' : '.';
        fl[5] = in.ckpt_save_en     ? 'K' : '.';
        fl[6] = in.trap_flush_valid ? 'T' : '.';
        fl[7] = '\0';
        oss << " " << fl << " |";
    }
    // Pred (Hit/Tkn/Off/Typ/Mask): 14 chars (" H1 T1 O3 RET ") -> wait exact width:
    // " 1/1/3/COND/F " = 14 chars
    if (is_reset) {
        oss << "      -       |";
    } else {
        oss << " " << static_cast<int>(out.pred_btb_hit)
            << "/" << static_cast<int>(out.pred_taken)
            << "/" << static_cast<int>(out.pred_br_offset)
            << "/" << bp_spec::br_type_name(out.pred_br_type)
            << "/" << std::hex << std::uppercase << static_cast<int>(out.pred_valid_mask) << std::dec
            << " |";
    }
    // PredTarget: 12 chars (" 0xXXXXXXXX ")
    if (is_reset) {
        oss << "     -      |";
    } else {
        oss << " " << dv::fmt_hex32(out.pred_target) << " |";
    }
    // GHR/RAS (G:XXX T:X C:X): 15 chars (" 0x3FF t0 c0   " -> " 3FF/t0/c0 ") -> 11 chars
    if (is_reset) {
        oss << "     -     |";
    } else {
        oss << " " << std::hex << std::uppercase << std::setw(3) << std::setfill('0')
            << static_cast<int>(out.pred_ghr_out) << std::dec
            << "/t" << static_cast<int>(out.pred_ras_tos_out)
            << "/c" << static_cast<int>(out.pred_ras_cnt_out) << " |";
    }
    return oss.str();
}

// ----------------------------------------------------------------------------
// Main Simulation Entry Point
// ----------------------------------------------------------------------------
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../BranchPredictor.trace");
    dv::SimContext<VBranchPredictor_dv> sim(opt.vcd_trace, "BranchPredictor_waveform.vcd");

    BranchPredictor_Generator gen;
    gen.generate(opt.seed, opt.len);

    BranchPredictor_Driver  drv;
    BranchPredictor_Monitor mon(sim.dut.get());
    BranchPredictor_Checker chk;
    dv::CycleTraceLogger    log;

    // Column widths:
    // Cycle:      12 ("   Cycle    ") -> 1 + 10 + 1
    // SeqID:      10 ("  SeqID   ")
    // FetchPC:    12 ("  FetchPC   ")
    // Flags:       9 (" FAUMCKT ")
    // H/T/O/Typ/M:14 (" H/T/O/Type/M ")
    // PredTarget: 12 (" PredTarget ")
    // GHR/RAS:    11 (" GHR/T/Cnt ")
    const std::string hdr =
        "   Cycle    |  SeqID   |  FetchPC   | FAUMCKT | H/T/O/Type/M | PredTarget | GHR/T/Cnt | Event & Verdict";
    const std::string sep =
        "------------+----------+------------+---------+--------------+------------+-----------+-------------------------";
    if (!log.open(opt.trace_file_path, "BranchPredictor", opt.seed, hdr, sep, 118, 10)) {
        std::cerr << "[TB-ERROR] Could not open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    drv.clear_inputs(sim.dut.get());
    sim.dut->clk = 0;
    sim.eval();

    while (gen.has_next()) {
        BranchPredictor_InTx tx = gen.next();
        drv.drive(sim.dut.get(), tx);

        // Settle combinational outputs on clk=0 BEFORE posedge state update
        sim.dut->clk = 0;
        sim.eval();

        BranchPredictor_InTx  in_obs{};
        BranchPredictor_OutTx out_obs{};
        std::string           verdict;
        mon.sample(sim.cycle, chk, in_obs, out_obs, verdict);

        const bool is_rst = (in_obs.reset != 0);
        const bool is_idl = (!is_rst && in_obs.seq_id == 0);
        const bool is_fail = dv::CycleTraceLogger::is_fail_verdict(verdict);

        if (log.is_open()) {
            std::string cols = fmt_trace_cols(in_obs, out_obs, is_rst);
            if (is_rst) {
                log.log_row(sim.cycle, true, "RST", cols, "DUT Reset asserted");
            } else if (is_idl && !is_fail) {
                log.log_row(sim.cycle, true, "IDLE:" + cols, cols, "IDLE -> PASS");
            } else {
                std::string ev = tx.desc + " -> " +
                                 (is_fail ? verdict : dv::CycleTraceLogger::strip_pass_details(verdict));
                log.log_row(sim.cycle, false, "", cols, ev);
            }
        }

        // Advance DUT synchronous state on rising clock edge
        sim.tick();
    }

    // Flush trailing idle cycle after last vector
    drv.clear_inputs(sim.dut.get());
    sim.dut->clk = 0;
    sim.eval();
    {
        BranchPredictor_InTx  in_obs{};
        BranchPredictor_OutTx out_obs{};
        std::string           verdict;
        mon.sample(sim.cycle, chk, in_obs, out_obs, verdict);
        if (log.is_open()) {
            std::string cols = fmt_trace_cols(in_obs, out_obs, false);
            bool is_fail = dv::CycleTraceLogger::is_fail_verdict(verdict);
            log.log_row(sim.cycle, !is_fail, "IDLE_END", cols, is_fail ? verdict : "IDLE_END -> PASS");
        }
        sim.tick();
    }

    const std::string cov_summary =
        std::to_string(chk.cov.covered_bins()) + "/" + std::to_string(chk.cov.total_bins()) + " bins covered";

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count,
                   "Coverage=" + cov_summary);

    if (!chk.cov.write_json(opt.cov_out_path, "BranchPredictor", opt.seed, sim.cycle,
                            chk.total_checked, chk.pass_count, chk.fail_count)) {
        std::cerr << "[TB-ERROR] Could not write coverage JSON: " << opt.cov_out_path << "\n";
        return 1;
    }

    dv::print_dv_summary("BranchPredictor", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/Fetch/BranchPredictor/BranchPredictor.trace",
                         {{"Idle Checks", std::to_string(chk.idle_checked)},
                          {"Functional Coverage", cov_summary}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
