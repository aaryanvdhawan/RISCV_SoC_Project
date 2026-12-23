// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: INT_ExecCluster (Execute)
// Location: verif/Execute/INT_ExecCluster/INT_ExecCluster_tb.cpp
// Derived strictly from RTL Documentation:
//   - docs/rtl_docs_db/Execute/INT_ExecCluster.json
//   - docs/RTL_Documentation.pdf (ALU, RV32M, SRT_Radix4_Divider specs)
//
// Architecture (4 Decoupled Layers):
//   1. INT_ExecCluster_Generator  : Directed, corner, FSM/arbitration, and
//                                   seeded constrained-random/GIGO stimulus.
//   2. INT_ExecCluster_Driver     : Drives DUT pins per cycle, assigning seq_id.
//   3. INT_ExecCluster_InMonitor  : Strictly passive (`const VINT_ExecCluster_dv*`)
//      INT_ExecCluster_OutMonitor   pin observers with zero Driver/Gen coupling.
//   4. INT_ExecCluster_Checker    : Spec-derived Golden Reference Model for all
//                                   4 ALU lanes (Port 2 shared with RV32M),
//                                   Port 3 branch/jump resolver, 2x RV32M OoO
//                                   shims, 2->1 fixed-priority CDB arbiter, and
//                                   2-way SMT per-hart flush/squash isolation.
// ============================================================================

#include "VINT_ExecCluster_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr int NUM_ALU_LANES    = 4;
constexpr int NUM_MULDIV_UNITS = 2;
constexpr int MULDIV_LANE      = 2;
constexpr int BRANCH_LANE      = 3;

// ----------------------------------------------------------------------------
// Documented Encodings (from docs/rtl_docs_db/Execute/INT_ExecCluster.json)
// ----------------------------------------------------------------------------
constexpr uint8_t ALU_AND  = 0b00000;
constexpr uint8_t ALU_OR   = 0b00001;
constexpr uint8_t ALU_ADD  = 0b00010;
constexpr uint8_t ALU_SLT  = 0b00011;
constexpr uint8_t ALU_SLTU = 0b00100;
constexpr uint8_t ALU_SLL  = 0b00101;
constexpr uint8_t ALU_XOR  = 0b00110;
constexpr uint8_t ALU_SRA  = 0b00111;
constexpr uint8_t ALU_SRL  = 0b01000;
constexpr uint8_t ALU_SUB  = 0b01100;

constexpr std::array<uint8_t, 10> VALID_ALU_OPS = {
    ALU_AND, ALU_OR, ALU_ADD, ALU_SLT, ALU_SLTU,
    ALU_SLL, ALU_XOR, ALU_SRA, ALU_SRL, ALU_SUB
};

constexpr uint8_t BR_BEQ  = 0b000;
constexpr uint8_t BR_BNE  = 0b001;
constexpr uint8_t BR_BLT  = 0b100;
constexpr uint8_t BR_BGE  = 0b101;
constexpr uint8_t BR_BLTU = 0b110;
constexpr uint8_t BR_BGEU = 0b111;

constexpr std::array<uint8_t, 6> VALID_BR_F3 = {
    BR_BEQ, BR_BNE, BR_BLT, BR_BGE, BR_BLTU, BR_BGEU
};

constexpr uint8_t MD_MUL    = 0b000;
constexpr uint8_t MD_MULH   = 0b001;
constexpr uint8_t MD_MULHSU = 0b010;
constexpr uint8_t MD_MULHU  = 0b011;
constexpr uint8_t MD_DIV    = 0b100;
constexpr uint8_t MD_DIVU   = 0b101;
constexpr uint8_t MD_REM    = 0b110;
constexpr uint8_t MD_REMU   = 0b111;

enum class MdState : uint8_t {
    MD_IDLE   = 0,
    MD_LAUNCH = 1,
    MD_BUSY   = 2,
    MD_SKID   = 3
};

// ----------------------------------------------------------------------------
// Bit-Packing / Unpacking Helpers for Packed 4-Lane Ports
// ----------------------------------------------------------------------------
inline uint8_t get_lane_op(uint32_t packed, int p) {
    return static_cast<uint8_t>((packed >> (p * 5)) & 0x1Fu);
}
inline void set_lane_op(uint32_t& packed, int p, uint8_t v) {
    packed &= ~(0x1Fu << (p * 5));
    packed |= (static_cast<uint32_t>(v & 0x1Fu) << (p * 5));
}

inline uint8_t get_lane_prd(uint32_t packed, int p) {
    return static_cast<uint8_t>((packed >> (p * 7)) & 0x7Fu);
}
inline void set_lane_prd(uint32_t& packed, int p, uint8_t v) {
    packed &= ~(0x7Fu << (p * 7));
    packed |= (static_cast<uint32_t>(v & 0x7Fu) << (p * 7));
}

inline uint8_t get_lane_rob(uint32_t packed, int p) {
    return static_cast<uint8_t>((packed >> (p * 6)) & 0x3Fu);
}
inline void set_lane_rob(uint32_t& packed, int p, uint8_t v) {
    packed &= ~(0x3Fu << (p * 6));
    packed |= (static_cast<uint32_t>(v & 0x3Fu) << (p * 6));
}

inline uint8_t get_lane_bmask(uint16_t packed, int p) {
    return static_cast<uint8_t>((packed >> (p * 4)) & 0xFu);
}
inline void set_lane_bmask(uint16_t& packed, int p, uint8_t v) {
    packed &= static_cast<uint16_t>(~(0xFu << (p * 4)));
    packed |= static_cast<uint16_t>((static_cast<uint16_t>(v & 0xFu)) << (p * 4));
}

inline uint8_t popcount2(uint8_t v) {
    return static_cast<uint8_t>((v & 1u) + ((v >> 1) & 1u));
}

inline uint8_t rob_hart(uint8_t rob_idx) {
    return static_cast<uint8_t>((rob_idx >> 5) & 1u);
}

inline std::string fmt_bin(uint32_t val, int bits) {
    std::string s(static_cast<size_t>(bits), '0');
    for (int i = 0; i < bits; ++i) {
        if ((val >> (bits - 1 - i)) & 1u) s[static_cast<size_t>(i)] = '1';
    }
    return s;
}

inline const char* alu_op_name(uint8_t op) {
    switch (op & 0x1Fu) {
        case ALU_AND:  return "AND";
        case ALU_OR:   return "OR";
        case ALU_ADD:  return "ADD";
        case ALU_SLT:  return "SLT";
        case ALU_SLTU: return "SLTU";
        case ALU_SLL:  return "SLL";
        case ALU_XOR:  return "XOR";
        case ALU_SRA:  return "SRA";
        case ALU_SRL:  return "SRL";
        case ALU_SUB:  return "SUB";
        default:       return "INVALID_OP";
    }
}

inline const char* br_f3_name(uint8_t f3) {
    switch (f3 & 0x7u) {
        case BR_BEQ:  return "BEQ";
        case BR_BNE:  return "BNE";
        case BR_BLT:  return "BLT";
        case BR_BGE:  return "BGE";
        case BR_BLTU: return "BLTU";
        case BR_BGEU: return "BGEU";
        default:      return "INV_BR";
    }
}

inline const char* md_f3_name(uint8_t f3) {
    switch (f3 & 0x7u) {
        case MD_MUL:    return "MUL";
        case MD_MULH:   return "MULH";
        case MD_MULHSU: return "MULHSU";
        case MD_MULHU:  return "MULHU";
        case MD_DIV:    return "DIV";
        case MD_DIVU:   return "DIVU";
        case MD_REM:    return "REM";
        case MD_REMU:   return "REMU";
        default:        return "???";
    }
}

// ----------------------------------------------------------------------------
// Spec-Derived Golden Arithmetic Helpers
// ----------------------------------------------------------------------------
inline uint32_t golden_sra32(uint32_t a, uint32_t sh) {
    sh &= 31u;
    if (sh == 0u) return a;
    if (a & 0x80000000u) return (a >> sh) | (~0u << (32u - sh));
    return a >> sh;
}

inline uint32_t golden_alu(uint8_t op, uint32_t a, uint32_t b) {
    switch (op & 0x1Fu) {
        case ALU_AND:  return a & b;
        case ALU_OR:   return a | b;
        case ALU_ADD:  return a + b;
        case ALU_SLT:  return (static_cast<int32_t>(a) < static_cast<int32_t>(b)) ? 1u : 0u;
        case ALU_SLTU: return (a < b) ? 1u : 0u;
        case ALU_SLL:  return a << (b & 31u);
        case ALU_XOR:  return a ^ b;
        case ALU_SRA:  return golden_sra32(a, b);
        case ALU_SRL:  return a >> (b & 31u);
        case ALU_SUB:  return a - b;
        default:       return 0u;
    }
}

inline uint32_t golden_rv32m(uint8_t funct3, uint32_t rs1, uint32_t rs2) {
    const int32_t  s1 = static_cast<int32_t>(rs1);
    const int32_t  s2 = static_cast<int32_t>(rs2);
    switch (funct3 & 0x7u) {
        case MD_MUL: {
            int64_t p = static_cast<int64_t>(s1) * static_cast<int64_t>(s2);
            return static_cast<uint32_t>(static_cast<uint64_t>(p) & 0xFFFFFFFFULL);
        }
        case MD_MULH: {
            int64_t p = static_cast<int64_t>(s1) * static_cast<int64_t>(s2);
            return static_cast<uint32_t>(static_cast<uint64_t>(p) >> 32);
        }
        case MD_MULHSU: {
            int64_t p = static_cast<int64_t>(s1) * static_cast<int64_t>(static_cast<uint64_t>(rs2));
            return static_cast<uint32_t>(static_cast<uint64_t>(p) >> 32);
        }
        case MD_MULHU: {
            uint64_t p = static_cast<uint64_t>(rs1) * static_cast<uint64_t>(rs2);
            return static_cast<uint32_t>(p >> 32);
        }
        case MD_DIV: {
            if (rs2 == 0u) return 0xFFFFFFFFu;
            if (rs1 == 0x80000000u && rs2 == 0xFFFFFFFFu) return 0x80000000u;
            return static_cast<uint32_t>(s1 / s2);
        }
        case MD_DIVU: {
            if (rs2 == 0u) return 0xFFFFFFFFu;
            return rs1 / rs2;
        }
        case MD_REM: {
            if (rs2 == 0u) return rs1;
            if (rs1 == 0x80000000u && rs2 == 0xFFFFFFFFu) return 0x00000000u;
            return static_cast<uint32_t>(s1 % s2);
        }
        case MD_REMU: {
            if (rs2 == 0u) return rs1;
            return rs1 % rs2;
        }
        default:
            return 0u;
    }
}

// ============================================================================
// Transaction Structs
// ============================================================================
struct INT_ExecCluster_InTx {
    uint64_t      seq_id      = 0;
    uint64_t      cycle       = 0;
    dv::NegPolicy neg_policy  = dv::NegPolicy::NORMAL;
    std::string   desc;

    uint8_t  reset              = 0;
    uint8_t  flush_hart         = 0;
    uint8_t  br_resolve_valid   = 0;
    uint8_t  br_resolve_hart    = 0;
    uint8_t  br_resolve_mispred = 0;
    uint8_t  br_resolve_ckpt_id = 0;

    uint8_t  alu_valid          = 0;
    uint32_t alu_op             = 0;
    std::array<uint32_t, NUM_ALU_LANES> alu_a{};
    std::array<uint32_t, NUM_ALU_LANES> alu_b{};
    uint32_t alu_prd            = 0;
    uint8_t  alu_rd_we          = 0;
    uint32_t alu_rob_idx        = 0;
    uint16_t alu_bmask          = 0;

    uint8_t  br_en              = 0;
    uint8_t  br_is_jal          = 0;
    uint8_t  br_is_jalr         = 0;
    uint8_t  br_funct3          = 0;
    uint32_t br_pc              = 0;
    uint32_t br_imm             = 0;
    uint8_t  br_pred_taken      = 0;
    uint32_t br_pred_target     = 0;
    uint8_t  br_ckpt_id         = 0;

    uint8_t  muldiv_launch      = 0;
    uint8_t  muldiv_funct3      = 0;

    void set_lane(int p, uint8_t op, uint32_t a, uint32_t b,
                  uint8_t prd, uint8_t rd_we, uint8_t rob, uint8_t bmask = 0) {
        alu_valid |= static_cast<uint8_t>(1u << p);
        set_lane_op(alu_op, p, op);
        alu_a[static_cast<size_t>(p)] = a;
        alu_b[static_cast<size_t>(p)] = b;
        set_lane_prd(alu_prd, p, prd);
        if (rd_we) alu_rd_we |= static_cast<uint8_t>(1u << p);
        else       alu_rd_we &= static_cast<uint8_t>(~(1u << p));
        set_lane_rob(alu_rob_idx, p, rob);
        set_lane_bmask(alu_bmask, p, bmask);
    }

    void set_branch(bool is_jal, bool is_jalr, uint8_t f3,
                    uint32_t a, uint32_t b, uint32_t pc, uint32_t imm,
                    bool pred_taken, uint32_t pred_target, uint8_t ckpt,
                    uint8_t prd, uint8_t rd_we, uint8_t rob, uint8_t bmask = 0,
                    uint8_t alu3_op = ALU_ADD) {
        set_lane(BRANCH_LANE, alu3_op, a, b, prd, rd_we, rob, bmask);
        br_en          = 1;
        br_is_jal      = is_jal ? 1 : 0;
        br_is_jalr     = is_jalr ? 1 : 0;
        br_funct3      = f3 & 0x7u;
        br_pc          = pc;
        br_imm         = imm;
        br_pred_taken  = pred_taken ? 1 : 0;
        br_pred_target = pred_target;
        br_ckpt_id     = ckpt & 0x3u;
    }

    void set_muldiv(uint8_t f3, uint32_t rs1, uint32_t rs2,
                    uint8_t prd, uint8_t rd_we, uint8_t rob, uint8_t bmask = 0) {
        set_lane(MULDIV_LANE, ALU_ADD, rs1, rs2, prd, rd_we, rob, bmask);
        muldiv_launch = 1;
        muldiv_funct3 = f3 & 0x7u;
    }

    bool has_activity() const {
        return (alu_valid != 0) || (flush_hart != 0) || (br_resolve_valid != 0) || (muldiv_launch != 0);
    }
};

struct INT_ExecCluster_OutTx {
    uint64_t cycle = 0;

    uint8_t  muldiv_free       = 0;
    uint8_t  muldiv_free_cnt   = 0;

    uint8_t  wb_alu_valid      = 0;
    std::array<uint32_t, NUM_ALU_LANES> wb_alu_data{};
    uint32_t wb_alu_prd        = 0;
    uint8_t  wb_alu_rd_we      = 0;
    uint32_t wb_alu_rob_idx    = 0;

    uint8_t  wb_br_valid       = 0;
    uint8_t  wb_br_taken       = 0;
    uint8_t  wb_br_mispred     = 0;
    uint32_t wb_br_target      = 0;
    uint32_t wb_br_pc          = 0;
    uint8_t  wb_br_ckpt_id     = 0;
    uint8_t  wb_br_exc_valid   = 0;
    uint32_t wb_br_exc_tval    = 0;

    uint8_t  wb_muldiv_valid   = 0;
    uint32_t wb_muldiv_data    = 0;
    uint8_t  wb_muldiv_prd     = 0;
    uint8_t  wb_muldiv_rd_we   = 0;
    uint8_t  wb_muldiv_rob_idx = 0;
};

// ============================================================================
// 1. GENERATOR: Directed + Corner + FSM/Arbitration + Seeded Constrained-Random
// ============================================================================
class INT_ExecCluster_Generator {
public:
    std::queue<INT_ExecCluster_InTx> tx_queue;

    void push_idle(int cycles = 1, const std::string& desc = "IDLE") {
        for (int i = 0; i < cycles; ++i) {
            INT_ExecCluster_InTx tx;
            tx.desc = desc;
            tx_queue.push(tx);
        }
    }

    void push_reset(int cycles = 3, const std::string& desc = "RESET") {
        for (int i = 0; i < cycles; ++i) {
            INT_ExecCluster_InTx tx;
            tx.reset = 1;
            tx.desc  = desc;
            tx_queue.push(tx);
        }
    }

    void generate(uint32_t seed, uint64_t len_override = 0) {
        dv::DvRng rng(seed);
        uint8_t prd_ctr = 1;
        uint8_t rob_ctr = 0;
        std::array<uint8_t, 2> hart_rob_ctr = {0, 0};
        auto next_prd = [&]() -> uint8_t {
            uint8_t p = prd_ctr;
            prd_ctr = static_cast<uint8_t>((prd_ctr % 127u) + 1u);
            return p;
        };
        auto next_rob = [&]() -> uint8_t {
            uint8_t r = rob_ctr;
            rob_ctr = static_cast<uint8_t>((rob_ctr + 1u) & 0x3Fu);
            return r;
        };
        auto next_rob_h = [&](uint8_t hart) -> uint8_t {
            uint8_t h = hart & 1u;
            uint8_t r = static_cast<uint8_t>((h << 5) | (hart_rob_ctr[h] & 0x1Fu));
            hart_rob_ctr[h] = static_cast<uint8_t>((hart_rob_ctr[h] + 1u) & 0x1Fu);
            return r;
        };

        // --------------------------------------------------------------------
        // Phase 1: Initial Reset & Idle Quiescence
        // --------------------------------------------------------------------
        push_reset(3, "INIT_RESET");
        push_idle(2, "POST_RESET_IDLE");

        // --------------------------------------------------------------------
        // Phase 2: 4x General ALU Lanes Directed & Corner Vectors
        // --------------------------------------------------------------------
        // 2a. Sweep all 10 valid ALU ops across all 4 lanes simultaneously
        for (size_t base = 0; base < VALID_ALU_OPS.size(); base += NUM_ALU_LANES) {
            INT_ExecCluster_InTx tx;
            tx.desc = "ALU_4LANE_SWEEP";
            for (int p = 0; p < NUM_ALU_LANES; ++p) {
                uint8_t op = VALID_ALU_OPS[(base + static_cast<size_t>(p)) % VALID_ALU_OPS.size()];
                uint32_t a = dv::INT32_CORNERS[(base * 3 + static_cast<size_t>(p) * 5) % dv::INT32_CORNERS.size()];
                uint32_t b = dv::INT32_CORNERS[(base * 7 + static_cast<size_t>(p) * 3 + 1) % dv::INT32_CORNERS.size()];
                tx.set_lane(p, op, a, b, next_prd(), 1, next_rob(), 0);
            }
            tx_queue.push(tx);
        }

        // 2b. Corner pairs for every valid ALU op (shift boundaries, signed/unsigned SLT, wraparound)
        const std::vector<std::pair<uint32_t, uint32_t>> alu_corners = {
            {0x00000000u, 0x00000000u},
            {0x00000000u, 0x00000001u},
            {0x7FFFFFFFu, 0x00000001u},
            {0x80000000u, 0x00000001u},
            {0x80000000u, 0x7FFFFFFFu},
            {0x7FFFFFFFu, 0x80000000u},
            {0xFFFFFFFFu, 0x00000000u},
            {0xFFFFFFFFu, 0xFFFFFFFFu},
            {0x80000000u, 0x0000001Fu},  // SRA/SRL/SLL by 31
            {0x80000001u, 0x00000020u},  // shift by 32 -> masked to 0
            {0x80000001u, 0xFFFFFFE5u},  // shift by 5 (upper bits non-zero)
            {0x55AA55AAu, 0xAA55AA55u},
        };
        for (size_t i = 0; i < alu_corners.size(); ++i) {
            INT_ExecCluster_InTx tx;
            tx.desc = "ALU_CORNERS";
            for (int p = 0; p < NUM_ALU_LANES; ++p) {
                uint8_t op = VALID_ALU_OPS[(i * 2 + static_cast<size_t>(p)) % VALID_ALU_OPS.size()];
                tx.set_lane(p, op, alu_corners[i].first, alu_corners[i].second,
                            next_prd(), (p == 0 && (i & 1)) ? 0 : 1, next_rob(), 0);
            }
            tx_queue.push(tx);
        }

        // 2c. Invalid ALU opcodes (documented as others=0) across all 4 lanes
        {
            const std::array<uint8_t, 4> inv_ops_a = {0b01001, 0b01010, 0b01101, 0b10000};
            const std::array<uint8_t, 4> inv_ops_b = {0b01011, 0b01111, 0b10101, 0b11111};
            for (const auto& inv_ops : {inv_ops_a, inv_ops_b}) {
                INT_ExecCluster_InTx tx;
                tx.desc       = "ALU_INVALID_OPS_ZERO";
                tx.neg_policy = dv::NegPolicy::DOC_ERROR;
                for (int p = 0; p < NUM_ALU_LANES; ++p) {
                    tx.set_lane(p, inv_ops[static_cast<size_t>(p)], 0x12345678u, 0xABCDEF01u,
                                next_prd(), 1, next_rob(), 0);
                }
                tx_queue.push(tx);
            }
        }

        // 2d. Individual lane isolation & prd/rob boundary values (0, 63, 127)
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            INT_ExecCluster_InTx tx;
            tx.desc = "ALU_SINGLE_LANE";
            tx.set_lane(p, ALU_SUB, 0x00000010u, 0x00000025u,
                        (p == 0) ? 0 : 127, (p % 2), (p == 0) ? 0 : 63, 0);
            tx_queue.push(tx);
        }

        // --------------------------------------------------------------------
        // Phase 3: Port 3 Branch & Jump Resolution Directed Suite
        // --------------------------------------------------------------------
        struct BrVec {
            const char* name;
            bool is_jal;
            bool is_jalr;
            uint8_t f3;
            uint32_t a, b, pc, imm;
            bool pred_taken;
            uint32_t pred_target;
            uint8_t ckpt;
            uint8_t alu_op;
        };
        const std::vector<BrVec> br_vecs = {
            // BEQ taken & not-taken (with non-SUB alu_op to verify comparator independence)
            {"BEQ_T_HIT",    false, false, BR_BEQ,  42, 42, 0x1000, 0x20, true,  0x1020, 0, ALU_AND},
            {"BEQ_T_MISP",   false, false, BR_BEQ,  42, 42, 0x1000, 0x20, false, 0x1004, 1, ALU_OR},
            {"BEQ_T_TGTM",   false, false, BR_BEQ,  42, 42, 0x1000, 0x20, true,  0x1040, 2, ALU_XOR},
            {"BEQ_NT_HIT",   false, false, BR_BEQ,  42, 43, 0x1000, 0x20, false, 0x9999, 3, ALU_ADD}, // pred_target ignored when NT!
            {"BEQ_NT_MISP",  false, false, BR_BEQ,  42, 43, 0x1000, 0x20, true,  0x1020, 0, ALU_ADD},
            // BNE
            {"BNE_T",        false, false, BR_BNE,  10, 20, 0x2000, static_cast<uint32_t>(-16), true, 0x1FF0, 1, ALU_ADD},
            {"BNE_NT",       false, false, BR_BNE,  10, 10, 0x2000, 0x10, false, 0x2004, 2, ALU_ADD},
            // BLT (signed: INT_MIN < INT_MAX, -1 < 0, equal -> NT)
            {"BLT_T_SIGN",   false, false, BR_BLT,  0x80000000u, 0x7FFFFFFFu, 0x3000, 0x08, true,  0x3008, 3, ALU_OR},
            {"BLT_NT_EQ",    false, false, BR_BLT,  0x80000000u, 0x80000000u, 0x3000, 0x08, false, 0x3004, 0, ALU_OR},
            {"BLT_NT_POS",   false, false, BR_BLT,  0x00000001u, 0xFFFFFFFFu, 0x3000, 0x08, false, 0x3004, 1, ALU_OR},
            // BGE (signed)
            {"BGE_T_EQ",     false, false, BR_BGE,  0xFFFFFFFFu, 0xFFFFFFFFu, 0x4000, 0x10, true,  0x4010, 2, ALU_AND},
            {"BGE_T_GT",     false, false, BR_BGE,  0x00000000u, 0xFFFFFFFFu, 0x4000, 0x10, false, 0x4004, 3, ALU_AND},
            {"BGE_NT",       false, false, BR_BGE,  0xFFFFFFFFu, 0x00000000u, 0x4000, 0x10, true,  0x4010, 0, ALU_AND},
            // BLTU (unsigned: 0x7FFFFFFF < 0x80000000, 0 < 0xFFFFFFFF)
            {"BLTU_T",       false, false, BR_BLTU, 0x7FFFFFFFu, 0x80000000u, 0x5000, 0x0C, true,  0x500C, 1, ALU_XOR},
            {"BLTU_NT_EQ",   false, false, BR_BLTU, 0x80000000u, 0x80000000u, 0x5000, 0x0C, false, 0x5004, 2, ALU_XOR},
            {"BLTU_NT_GT",   false, false, BR_BLTU, 0xFFFFFFFFu, 0x00000001u, 0x5000, 0x0C, false, 0x5004, 3, ALU_XOR},
            // BGEU (unsigned)
            {"BGEU_T_GT",    false, false, BR_BGEU, 0xFFFFFFFFu, 0x00000000u, 0x6000, 0x14, true,  0x6014, 0, ALU_SLL},
            {"BGEU_T_EQ",    false, false, BR_BGEU, 0x00000000u, 0x00000000u, 0x6000, 0x14, true,  0x6014, 1, ALU_SLL},
            {"BGEU_NT",      false, false, BR_BGEU, 0x00000000u, 0x00000001u, 0x6000, 0x14, false, 0x6004, 2, ALU_SLL},
            // Undocumented branch funct3 (010, 011 -> others=0 => not taken)
            {"BR_INV_010",   false, false, 0b010,   0x11111111u, 0x11111111u, 0x7000, 0x10, false, 0x7004, 3, ALU_ADD},
            {"BR_INV_011",   false, false, 0b011,   0x00000000u, 0xFFFFFFFFu, 0x7004, 0x10, true,  0x7014, 0, ALU_ADD},
            // JAL (aligned, wraparound pc+4, mispredicted)
            {"JAL_HIT",      true,  false, 0b000,   0xDEAD0000u, 0xBEEF0000u, 0x8000, 0x100, true,  0x8100, 1, ALU_ADD},
            {"JAL_MISP_DIR", true,  false, 0b000,   0x00000000u, 0x00000000u, 0xFFFFFFFCu, 0x10, false, 0x00000000u, 2, ALU_SUB},
            {"JAL_MISP_TGT", true,  false, 0b000,   0x00000000u, 0x00000000u, 0x8010, static_cast<uint32_t>(-16), true, 0x8020, 3, ALU_ADD},
            // JALR (odd target bit 0 cleared -> aligned; target mismatch; link = pc+4)
            {"JALR_ODD_ALN", false, true,  0b000,   0x9001u, 0x0000u, 0x8100, 0x0000u, true,  0x9000u, 0, ALU_ADD},
            {"JALR_MISP",    false, true,  0b000,   0x9000u, 0x0000u, 0x8104, 0x0005u, true,  0x9000u, 1, ALU_ADD}, // (0x9005 & ~1)=0x9004
            // Misaligned target exceptions (exc_valid=1, mispred suppressed to 0!)
            {"BR_EXC_1",     false, false, BR_BEQ,  7, 7, 0xA000, 0x01, false, 0xA004, 2, ALU_ADD},
            {"BR_EXC_2",     false, false, BR_BEQ,  7, 7, 0xA000, 0x02, true,  0xA004, 3, ALU_ADD},
            {"BR_EXC_3",     false, false, BR_BEQ,  7, 7, 0xA000, 0x03, false, 0xA004, 0, ALU_ADD},
            {"BR_NT_NOEXC",  false, false, BR_BEQ,  7, 8, 0xA000, 0x02, false, 0xA004, 1, ALU_ADD}, // NOT taken -> NO exception!
            {"JAL_EXC_2",    true,  false, 0b000,   0, 0, 0xA100, 0x02, false, 0xA104, 2, ALU_ADD},
            {"JALR_EXC_2",   false, true,  0b000,   0xB003u, 0, 0xA200, 0x0000u, false, 0xA204, 3, ALU_ADD}, // (0xB003 & ~1)=0xB002 -> misaligned!
        };
        for (const auto& v : br_vecs) {
            INT_ExecCluster_InTx tx;
            tx.desc = v.name;
            uint8_t rd_we = (v.is_jal || v.is_jalr) ? 1 : 0;
            tx.set_branch(v.is_jal, v.is_jalr, v.f3, v.a, v.b, v.pc, v.imm,
                          v.pred_taken, v.pred_target, v.ckpt,
                          next_prd(), rd_we, next_rob(), 0, v.alu_op);
            // Also fire parallel ALU ops on lanes 0, 1, 2 to verify independence
            tx.set_lane(0, ALU_ADD, v.a, v.b, next_prd(), 1, next_rob(), 0);
            tx.set_lane(2, ALU_XOR, v.pc, v.imm, next_prd(), 1, next_rob(), 0);
            tx_queue.push(tx);
        }

        // --------------------------------------------------------------------
        // Phase 4: Per-Hart Speculative Squash, Clear-Bit, & flush_hart on ALU/Branch
        // --------------------------------------------------------------------
        // 4a. flush_hart=2'b11 suppresses all 4 lanes + Port 3 branch across both harts
        {
            INT_ExecCluster_InTx tx;
            tx.desc       = "FLUSH_BOTH_4ALU_BR";
            tx.flush_hart = 0b11;
            for (int p = 0; p < NUM_ALU_LANES; ++p) {
                tx.set_lane(p, ALU_ADD, 100u + static_cast<uint32_t>(p), 50u,
                            next_prd(), 1, next_rob_h(static_cast<uint8_t>(p & 1)), 0xF);
            }
            tx.set_branch(true, false, 0, 0, 0, 0x1000, 0x40, false, 0x1004, 2,
                          next_prd(), 1, next_rob_h(1), 0xF);
            tx_queue.push(tx);
        }

        // 4b. Per-hart flush_hart isolation (2'b01 flushes H0 only; 2'b10 flushes H1 only)
        for (uint8_t fh = 1; fh <= 2; ++fh) {
            uint8_t victim_h   = (fh == 1) ? 0 : 1;
            uint8_t survivor_h = 1u - victim_h;

            // Case 1: Port 3 branch belongs to survivor hart -> MUST fire while victim lanes squash
            INT_ExecCluster_InTx tx1;
            tx1.desc       = (fh == 1) ? "FLUSH_H0_ONLY_BR_H1" : "FLUSH_H1_ONLY_BR_H0";
            tx1.flush_hart = fh;
            tx1.set_lane(0, ALU_ADD, 10u, 20u, next_prd(), 1, next_rob_h(victim_h),   0xF);
            tx1.set_lane(1, ALU_SUB, 50u, 12u, next_prd(), 1, next_rob_h(survivor_h), 0xF);
            tx1.set_lane(2, ALU_XOR, 0xAAu, 0x55u, next_prd(), 1, next_rob_h(victim_h), 0xF);
            tx1.set_branch(false, false, BR_BEQ, 99u, 99u, 0x2200, 0x10, true, 0x2210, 1,
                           next_prd(), 0, next_rob_h(survivor_h), 0xF);
            tx_queue.push(tx1);

            // Case 2: Port 3 branch belongs to victim hart -> MUST squash while survivor lanes fire
            INT_ExecCluster_InTx tx2;
            tx2.desc       = (fh == 1) ? "FLUSH_H0_ONLY_BR_H0" : "FLUSH_H1_ONLY_BR_H1";
            tx2.flush_hart = fh;
            tx2.set_lane(0, ALU_OR,  0xF0u, 0x0Fu, next_prd(), 1, next_rob_h(survivor_h), 0xF);
            tx2.set_lane(1, ALU_AND, 0xFFu, 0x3Cu, next_prd(), 1, next_rob_h(victim_h),   0xF);
            tx2.set_lane(2, ALU_ADD, 0x10u, 0x20u, next_prd(), 1, next_rob_h(survivor_h), 0xF);
            tx2.set_branch(true, false, 0, 0, 0, 0x2400, 0x40, false, 0x2404, 2,
                           next_prd(), 1, next_rob_h(victim_h), 0xF);
            tx_queue.push(tx2);
        }

        // 4c. Selective per-lane & per-hart br_resolve_mispred across all 4 ckpt IDs and both harts
        for (uint8_t h = 0; h < 2; ++h) {
            for (uint8_t ckpt = 0; ckpt < 4; ++ckpt) {
                INT_ExecCluster_InTx tx;
                tx.desc               = "BR_SQUASH_SELECTIVE_SMT";
                tx.br_resolve_valid   = 1;
                tx.br_resolve_hart    = h;
                tx.br_resolve_mispred = 1;
                tx.br_resolve_ckpt_id = ckpt;
                uint8_t bit  = static_cast<uint8_t>(1u << ckpt);
                uint8_t nbit = static_cast<uint8_t>(~bit & 0xFu);
                uint8_t oth  = 1u - h;
                bool alt = (ckpt & 1u) != 0;
                // Mix matching-hart (squashed when bit set, survives when nbit) and sibling-hart (ALWAYS survives even with bit set!)
                tx.set_lane(0, ALU_ADD, 1, 2, next_prd(), 1, next_rob_h(h),   alt ? nbit : bit);
                tx.set_lane(1, ALU_ADD, 3, 4, next_prd(), 1, next_rob_h(alt ? h : oth), bit);
                tx.set_lane(2, ALU_SUB, 9, 5, next_prd(), 1, next_rob_h(alt ? oth : h), bit);
                tx.set_branch(false, false, BR_BEQ, 5, 5, 0x2000, 0x10, false, 0x2004, ckpt,
                              next_prd(), 0, next_rob_h(alt ? oth : h), bit);
                tx_queue.push(tx);
            }
        }

        // 4d. br_resolve_valid=1, mispred=0 (clear bit) must NOT squash ALU/BR lanes on either hart
        {
            INT_ExecCluster_InTx tx;
            tx.desc               = "BR_CLEAR_NO_SQUASH";
            tx.br_resolve_valid   = 1;
            tx.br_resolve_hart    = 0;
            tx.br_resolve_mispred = 0;
            tx.br_resolve_ckpt_id = 2;
            for (int p = 0; p < NUM_ALU_LANES; ++p) {
                tx.set_lane(p, ALU_ADD, 10u, static_cast<uint32_t>(p), next_prd(), 1,
                            next_rob_h(static_cast<uint8_t>(p & 1)), 0xFu);
            }
            tx.set_branch(false, false, BR_BNE, 1, 2, 0x3000, 0x20, true, 0x3020, 1,
                          next_prd(), 0, next_rob_h(0), 0xFu);
            tx_queue.push(tx);
        }

        // 4e. br_resolve_valid=0, mispred=1 must NOT squash
        {
            INT_ExecCluster_InTx tx;
            tx.desc               = "BR_INVALID_MISPRED_NO_SQUASH";
            tx.br_resolve_valid   = 0;
            tx.br_resolve_hart    = 0;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 1;
            tx.set_lane(0, ALU_ADD, 7, 8, next_prd(), 1, next_rob_h(0), 0xFu);
            tx_queue.push(tx);
        }

        // --------------------------------------------------------------------
        // Phase 5: 2x RV32M Operations, Allocation, Concurrency & 2->1 Arbiter
        // --------------------------------------------------------------------
        // 5a. Directed corner suite for all 8 RV32M ops (MUL*, DIV/REM* including div-by-0 & INT_MIN/-1)
        struct MdVec {
            const char* name;
            uint8_t f3;
            uint32_t rs1, rs2;
        };
        const std::vector<MdVec> md_vecs = {
            {"MUL_BASIC",      MD_MUL,    0x00001234u, 0x00005678u},
            {"MUL_NEG",        MD_MUL,    0xFFFFFFFFu, 0x80000000u},
            {"MULH_SS_NEG",    MD_MULH,   0x80000000u, 0x80000000u},
            {"MULH_SS_MIX",    MD_MULH,   0x7FFFFFFFu, 0xFFFFFFFFu},
            {"MULHSU_EDGE",    MD_MULHSU, 0x80000000u, 0xFFFFFFFFu},
            {"MULHSU_POS",     MD_MULHSU, 0x7FFFFFFFu, 0xFFFFFFFFu},
            {"MULHU_MAX",      MD_MULHU,  0xFFFFFFFFu, 0xFFFFFFFFu},
            {"MULHU_ZERO",     MD_MULHU,  0xFFFFFFFFu, 0x00000000u},
            // Div-by-0 (2-cycle bypass -> 3c from launch)
            {"DIV_BY_0",       MD_DIV,    0x12345678u, 0x00000000u},
            {"DIVU_BY_0",      MD_DIVU,   0x80000000u, 0x00000000u},
            {"REM_BY_0",       MD_REM,    0x80000005u, 0x00000000u},
            {"REMU_BY_0",      MD_REMU,   0xDEADCAFEu, 0x00000000u},
            // Signed overflow INT_MIN / -1 (19-cycle SRT-4 -> 20c from launch)
            {"DIV_OVERFLOW",   MD_DIV,    0x80000000u, 0xFFFFFFFFu},
            {"REM_OVERFLOW",   MD_REM,    0x80000000u, 0xFFFFFFFFu},
            // General signed/unsigned DIV & REM sign combinations
            {"DIV_PP",         MD_DIV,    100u,        7u},
            {"DIV_NP",         MD_DIV,    static_cast<uint32_t>(-100), 7u},
            {"DIV_PN",         MD_DIV,    100u,        static_cast<uint32_t>(-7)},
            {"DIV_NN",         MD_DIV,    static_cast<uint32_t>(-100), static_cast<uint32_t>(-7)},
            {"REM_NP",         MD_REM,    static_cast<uint32_t>(-100), 7u},
            {"REM_PN",         MD_REM,    100u,        static_cast<uint32_t>(-7)},
            {"DIVU_LARGE",     MD_DIVU,   0xFFFFFFFFu, 0x00000003u},
            {"REMU_LARGE",     MD_REMU,   0xFFFFFFFEu, 0x80000001u},
        };
        for (const auto& v : md_vecs) {
            INT_ExecCluster_InTx tx;
            tx.desc = v.name;
            tx.set_muldiv(v.f3, v.rs1, v.rs2, next_prd(), 1, next_rob(), 0);
            // Concurrently run ALU0, ALU1, ALU3 to verify Port 2 muldiv does not disturb other lanes
            tx.set_lane(0, ALU_ADD, v.rs1, v.rs2, next_prd(), 1, next_rob(), 0);
            tx.set_lane(1, ALU_XOR, v.rs1, v.rs2, next_prd(), 1, next_rob(), 0);
            tx.set_lane(3, ALU_SUB, v.rs1, v.rs2, next_prd(), 1, next_rob(), 0);
            tx_queue.push(tx);
            // Space launches so both RV32M units overlap without overflowing in this directed sweep
            push_idle((v.f3 >= MD_DIV && v.rs2 != 0) ? 11 : 2, "MD_SPACE");
        }
        push_idle(25, "MD_DRAIN_5A");

        // 5b. Port 2 idle launch (alu_valid[2]=0, muldiv_launch=1) must do nothing
        {
            INT_ExecCluster_InTx tx;
            tx.desc          = "MD_LAUNCH_WITHOUT_VALID";
            tx.muldiv_launch = 1;
            tx.muldiv_funct3 = MD_MUL;
            tx_queue.push(tx);
        }

        // 5c. Fill both RV32M units (0->1) + 3rd overflow launch (must be dropped safely)
        for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
            INT_ExecCluster_InTx tx;
            tx.desc = "MD_FILL_U" + std::to_string(u);
            tx.set_muldiv(MD_DIV, 1000u + static_cast<uint32_t>(u) * 111u, 13u + static_cast<uint32_t>(u),
                          next_prd(), 1, next_rob(), 0);
            tx_queue.push(tx);
        }
        {
            // Both units are now busy (muldiv_free == 00)! Attempt 3rd launch:
            INT_ExecCluster_InTx tx;
            tx.desc       = "MD_OVERFLOW_LAUNCH";
            tx.neg_policy = dv::NegPolicy::DOC_ERROR;
            tx.set_muldiv(MD_MUL, 0x55555555u, 0x33333333u, next_prd(), 1, next_rob(), 0);
            tx_queue.push(tx);
        }
        push_idle(25, "MD_DRAIN_5C");

        // 5d. 2-way MD_SKID contention & 2->1 Fixed-Priority CDB Arbitration (0 > 1)
        //   T+0  : launch DIV (20c -> SKID at T+20) onto u0
        //   T+1..T+16 : idle (16 cycles)
        //   T+17 : launch MUL (3c  -> SKID at T+20) onto u1 [collides with u0 at T+20!]
        //   Expected retire order: T+20=u0, T+21=u1!
        {
            INT_ExecCluster_InTx t0; t0.desc = "ARB_U0_DIV";
            t0.set_muldiv(MD_DIV, 99999u, 17u, next_prd(), 1, next_rob(), 0);
            tx_queue.push(t0);

            push_idle(16, "ARB_WAIT");

            INT_ExecCluster_InTx t17; t17.desc = "ARB_U1_MUL_COLLIDE";
            t17.set_muldiv(MD_MUL, 1234u, 5678u, next_prd(), 1, next_rob(), 0);
            tx_queue.push(t17);

            push_idle(10, "ARB_DRAIN");
        }

        // 5e. Reverse-arrival priority check (u1 launches DIV earlier than u0's MUL; both arrive at same cycle -> u0 beats u1!)
        //   T+0 : launch MUL on u0 (frees at T+4)
        //   T+1 : launch DIV on u1 (SKID at T+21)
        //   T+2..T+17 : idle (16 cycles)
        //   T+18: launch MUL on u0 (SKID at T+21 -> collides with older u1; u0 MUST win!)
        {
            INT_ExecCluster_InTx t0; t0.desc = "REVARB_U0_DUMMY_MUL";
            t0.set_muldiv(MD_MUL, 3u, 5u, next_prd(), 1, next_rob(), 0);
            tx_queue.push(t0);

            INT_ExecCluster_InTx t1; t1.desc = "REVARB_U1_OLD_DIV";
            t1.set_muldiv(MD_DIVU, 0xCAFEBABEu, 0x100u, next_prd(), 1, next_rob(), 0);
            tx_queue.push(t1);

            push_idle(16, "REVARB_WAIT");

            INT_ExecCluster_InTx t18; t18.desc = "REVARB_U0_NEW_MUL";
            t18.set_muldiv(MD_MUL, 77u, 88u, next_prd(), 1, next_rob(), 0);
            tx_queue.push(t18);

            push_idle(10, "REVARB_DRAIN");
        }

        // --------------------------------------------------------------------
        // Phase 6: RV32M Shim FSM Kill, Squash, Clear-Bit, Flush & SMT Isolation
        // --------------------------------------------------------------------
        // 6a. Launch-cycle squash (matching hart -> stays MD_IDLE, muldiv_free remains 11)
        {
            INT_ExecCluster_InTx tx;
            tx.desc               = "MD_LAUNCH_CYCLE_SQUASH";
            tx.br_resolve_valid   = 1;
            tx.br_resolve_hart    = 0;
            tx.br_resolve_mispred = 1;
            tx.br_resolve_ckpt_id = 1;
            tx.set_muldiv(MD_DIV, 500u, 7u, next_prd(), 1, next_rob_h(0), 0b0010);
            tx_queue.push(tx);
            push_idle(2, "MD_CHECK_IDLE");
        }

        // 6b. Launch-cycle matching-hart flush (stays MD_IDLE)
        {
            INT_ExecCluster_InTx tx;
            tx.desc       = "MD_LAUNCH_CYCLE_FLUSH_H1";
            tx.flush_hart = 0b10;
            tx.set_muldiv(MD_DIV, 600u, 7u, next_prd(), 1, next_rob_h(1), 0);
            tx_queue.push(tx);
            push_idle(2, "MD_CHECK_IDLE");
        }

        // 6c. Launch-cycle matching-hart br_clear_fire clears bit 0 on launch -> later mispred on bit 0 MUST NOT kill!
        {
            INT_ExecCluster_InTx t0;
            t0.desc               = "MD_LAUNCH_CLEAR_BIT0_H0";
            t0.br_resolve_valid   = 1;
            t0.br_resolve_hart    = 0;
            t0.br_resolve_mispred = 0;
            t0.br_resolve_ckpt_id = 0;
            t0.set_muldiv(MD_MUL, 111u, 222u, next_prd(), 1, next_rob_h(0), 0b0001);
            tx_queue.push(t0);

            INT_ExecCluster_InTx t1;
            t1.desc               = "MD_MISPRED_CLEARED_BIT0_H0";
            t1.br_resolve_valid   = 1;
            t1.br_resolve_hart    = 0;
            t1.br_resolve_mispred = 1;
            t1.br_resolve_ckpt_id = 0;
            tx_queue.push(t1);

            push_idle(5, "MD_CLEAR_DRAIN");
        }

        // 6d. Kill while in MD_LAUNCH (matching hart suppresses start -> immediate return to MD_IDLE next cycle!)
        {
            INT_ExecCluster_InTx t0;
            t0.desc = "MD_LAUNCH_KILL_PREP_H1";
            t0.set_muldiv(MD_DIV, 999u, 11u, next_prd(), 1, next_rob_h(1), 0b0100);
            tx_queue.push(t0);

            INT_ExecCluster_InTx t1;
            t1.desc               = "MD_KILL_IN_MD_LAUNCH_H1";
            t1.br_resolve_valid   = 1;
            t1.br_resolve_hart    = 1;
            t1.br_resolve_mispred = 1;
            t1.br_resolve_ckpt_id = 2;
            tx_queue.push(t1);

            // On the very next cycle, u0 MUST already be free (MD_IDLE) and accept a fresh MUL!
            INT_ExecCluster_InTx t2;
            t2.desc = "MD_REUSE_AFTER_LAUNCH_KILL";
            t2.set_muldiv(MD_MUL, 9u, 8u, next_prd(), 1, next_rob_h(0), 0);
            tx_queue.push(t2);

            push_idle(5, "MD_LAUNCH_KILL_DRAIN");
        }

        // 6e. Matching-hart br_clear_fire while in MD_LAUNCH -> later mispred on cleared bit survives!
        {
            INT_ExecCluster_InTx t0;
            t0.desc = "MD_CLEAR_IN_LAUNCH_PREP_H0";
            t0.set_muldiv(MD_DIV, 777u, 13u, next_prd(), 1, next_rob_h(0), 0b1000);
            tx_queue.push(t0);

            INT_ExecCluster_InTx t1;
            t1.desc               = "MD_CLEAR_BIT3_IN_LAUNCH_H0";
            t1.br_resolve_valid   = 1;
            t1.br_resolve_hart    = 0;
            t1.br_resolve_mispred = 0;
            t1.br_resolve_ckpt_id = 3;
            tx_queue.push(t1);

            push_idle(2, "MD_WAIT");

            INT_ExecCluster_InTx t4;
            t4.desc               = "MD_MISPRED_BIT3_AFTER_CLEAR_H0";
            t4.br_resolve_valid   = 1;
            t4.br_resolve_hart    = 0;
            t4.br_resolve_mispred = 1;
            t4.br_resolve_ckpt_id = 3;
            tx_queue.push(t4);

            push_idle(20, "MD_CLEAR_LAUNCH_DRAIN");
        }

        // 6f. Kill while in MD_BUSY (mid-DIV squash -> drains safely, drops result, frees unit at T+20)
        {
            INT_ExecCluster_InTx t0;
            t0.desc = "MD_BUSY_KILL_DIV_H0";
            t0.set_muldiv(MD_DIV, 123456u, 7u, next_prd(), 1, next_rob_h(0), 0b0010);
            tx_queue.push(t0);

            push_idle(5, "MD_BUSY_WAIT");

            INT_ExecCluster_InTx t6;
            t6.desc               = "MD_KILL_IN_MD_BUSY_H0";
            t6.br_resolve_valid   = 1;
            t6.br_resolve_hart    = 0;
            t6.br_resolve_mispred = 1;
            t6.br_resolve_ckpt_id = 1;
            tx_queue.push(t6);

            push_idle(16, "MD_BUSY_DRAIN");

            // Reuse unit immediately after drained kill
            INT_ExecCluster_InTx t23;
            t23.desc = "MD_REUSE_AFTER_BUSY_KILL";
            t23.set_muldiv(MD_REM, 4321u, 10u, next_prd(), 1, next_rob_h(1), 0);
            tx_queue.push(t23);

            push_idle(24, "MD_REUSE_DRAIN");
        }

        // 6g. Matching-hart br_clear_fire while in MD_BUSY -> later mispred on cleared bit survives!
        {
            INT_ExecCluster_InTx t0;
            t0.desc = "MD_BUSY_CLEAR_DIV_H1";
            t0.set_muldiv(MD_DIV, 54321u, 11u, next_prd(), 1, next_rob_h(1), 0b0100);
            tx_queue.push(t0);

            push_idle(4, "MD_BUSY_WAIT");

            INT_ExecCluster_InTx t5;
            t5.desc               = "MD_CLEAR_BIT2_IN_BUSY_H1";
            t5.br_resolve_valid   = 1;
            t5.br_resolve_hart    = 1;
            t5.br_resolve_mispred = 0;
            t5.br_resolve_ckpt_id = 2;
            tx_queue.push(t5);

            push_idle(3, "MD_BUSY_WAIT2");

            INT_ExecCluster_InTx t9;
            t9.desc               = "MD_MISPRED_BIT2_IN_BUSY_H1";
            t9.br_resolve_valid   = 1;
            t9.br_resolve_hart    = 1;
            t9.br_resolve_mispred = 1;
            t9.br_resolve_ckpt_id = 2;
            tx_queue.push(t9);

            push_idle(16, "MD_BUSY_CLEAR_DRAIN");
        }

        // 6h. Kill on EXACT rv32m_valid cycle (cycle T+2 for MUL)
        {
            INT_ExecCluster_InTx t0;
            t0.desc = "MD_MUL_EXACT_VALID_KILL_H0";
            t0.set_muldiv(MD_MUL, 55u, 66u, next_prd(), 1, next_rob_h(0), 0b0001);
            tx_queue.push(t0);

            push_idle(1, "MD_LAUNCH_WAIT");

            // Cycle T+2: MUL's rv32m_valid[0] == 1! Assert flush_hart[0] on this exact cycle!
            INT_ExecCluster_InTx t2;
            t2.desc       = "FLUSH_H0_ON_EXACT_MUL_VALID";
            t2.flush_hart = 0b01;
            tx_queue.push(t2);

            push_idle(4, "MD_EXACT_KILL_DRAIN");
        }

        // 6i. MD_SKID selective squash bypass:
        //   u0 (H0 DIV, bmask=0001) launched at T+0 (SKID at T+20).
        //   u1 (H0 MUL, bmask=0010) launched at T+17 (SKID at T+20).
        //   At T+20: assert br_squash_fire on H0 ckpt_id=0 (squashes u0 ONLY!).
        //   u1 MUST win CDB immediately on T+20, and BOTH u0 and u1 return to MD_IDLE at T+21!
        {
            INT_ExecCluster_InTx t0; t0.desc = "SKID_BYPASS_U0_DIV";
            t0.set_muldiv(MD_DIV, 7777u, 13u, next_prd(), 1, next_rob_h(0), 0b0001);
            tx_queue.push(t0);

            push_idle(16, "SKID_BYPASS_WAIT");

            INT_ExecCluster_InTx t17; t17.desc = "SKID_BYPASS_U1_MUL";
            t17.set_muldiv(MD_MUL, 33u, 44u, next_prd(), 1, next_rob_h(0), 0b0010);
            tx_queue.push(t17);

            push_idle(2, "SKID_BYPASS_WAIT2");

            // T+20: both u0 and u1 in MD_SKID; squash u0 (H0 ckpt 0) -> u1 retires immediately!
            INT_ExecCluster_InTx t20;
            t20.desc               = "SKID_SQUASH_U0_GRANT_U1";
            t20.br_resolve_valid   = 1;
            t20.br_resolve_hart    = 0;
            t20.br_resolve_mispred = 1;
            t20.br_resolve_ckpt_id = 0;
            tx_queue.push(t20);

            push_idle(4, "SKID_BYPASS_DRAIN");
        }

        // 6j. MD_SKID matching-hart br_clear_fire while stalled behind u0 -> later mispred on cleared bit survives!
        {
            INT_ExecCluster_InTx t0; t0.desc = "SKID_CLEAR_U0_DIV";
            t0.set_muldiv(MD_DIV, 9000u, 3u, next_prd(), 1, next_rob_h(0), 0);
            tx_queue.push(t0);

            push_idle(16, "SKID_CLEAR_WAIT");

            INT_ExecCluster_InTx t17; t17.desc = "SKID_CLEAR_U1_MUL";
            t17.set_muldiv(MD_MUL, 25u, 40u, next_prd(), 1, next_rob_h(1), 0b1000);
            tx_queue.push(t17);

            push_idle(2, "SKID_CLEAR_WAIT2");

            // T+20: u0 wins CDB, u1 (H1) stalls in MD_SKID while H1 br_clear_fire clears bit 3!
            INT_ExecCluster_InTx t20;
            t20.desc               = "SKID_CLEAR_BIT3_H1_STALLED";
            t20.br_resolve_valid   = 1;
            t20.br_resolve_hart    = 1;
            t20.br_resolve_mispred = 0;
            t20.br_resolve_ckpt_id = 3;
            tx_queue.push(t20);

            // T+21: u1 now at head of CDB, H1 mispred on bit 3 MUST NOT squash u1!
            INT_ExecCluster_InTx t21;
            t21.desc               = "SKID_MISPRED_CLEARED_BIT3_H1";
            t21.br_resolve_valid   = 1;
            t21.br_resolve_hart    = 1;
            t21.br_resolve_mispred = 1;
            t21.br_resolve_ckpt_id = 3;
            tx_queue.push(t21);

            push_idle(4, "SKID_CLEAR_DRAIN");
        }

        // 6k. MD_SKID flush_hart suppresses combinational wb_muldiv_valid
        {
            INT_ExecCluster_InTx t0; t0.desc = "SKID_FLUSH_MUL_H1";
            t0.set_muldiv(MD_MUL, 19u, 23u, next_prd(), 1, next_rob_h(1), 0);
            tx_queue.push(t0);

            push_idle(2, "SKID_FLUSH_WAIT");

            INT_ExecCluster_InTx t3;
            t3.desc       = "FLUSH_H1_ON_MD_SKID";
            t3.flush_hart = 0b10;
            tx_queue.push(t3);

            push_idle(3, "SKID_FLUSH_DRAIN");
        }

        // 6l. SMT RV32M Launch-cycle cross-hart flush & mispred non-interference
        {
            // H0 launches while H1 is flushed AND H1 mispredicts matching bmask bit -> H0 MUST succeed!
            INT_ExecCluster_InTx t0;
            t0.desc               = "SMT_MD_LAUNCH_H0_SURVIVE_H1_FL_MISP";
            t0.flush_hart         = 0b10;
            t0.br_resolve_valid   = 1;
            t0.br_resolve_hart    = 1;
            t0.br_resolve_mispred = 1;
            t0.br_resolve_ckpt_id = 2;
            t0.set_muldiv(MD_MUL, 13u, 17u, next_prd(), 1, next_rob_h(0), 0b0100);
            tx_queue.push(t0);

            // H1 launches while H0 is flushed AND H0 mispredicts matching bmask bit -> H1 MUST succeed!
            INT_ExecCluster_InTx t1;
            t1.desc               = "SMT_MD_LAUNCH_H1_SURVIVE_H0_FL_MISP";
            t1.flush_hart         = 0b01; // Also flushes u0 (H0) which is now in MD_LAUNCH!
            t1.br_resolve_valid   = 1;
            t1.br_resolve_hart    = 0;
            t1.br_resolve_mispred = 1;
            t1.br_resolve_ckpt_id = 1;
            t1.set_muldiv(MD_MUL, 19u, 29u, next_prd(), 1, next_rob_h(1), 0b0010);
            tx_queue.push(t1);

            push_idle(6, "SMT_MD_LAUNCH_DRAIN");
        }

        // 6m. SMT RV32M MD_BUSY cross-hart kill isolation (u0=H0 DIV, u1=H1 DIV, identical bmask)
        {
            INT_ExecCluster_InTx t0; t0.desc = "SMT_BUSY_U0_H0_DIV";
            t0.set_muldiv(MD_DIV, 50000u, 17u, next_prd(), 1, next_rob_h(0), 0b0100);
            tx_queue.push(t0);

            INT_ExecCluster_InTx t1; t1.desc = "SMT_BUSY_U1_H1_DIV";
            t1.set_muldiv(MD_DIV, 60000u, 19u, next_prd(), 1, next_rob_h(1), 0b0100);
            tx_queue.push(t1);

            push_idle(4, "SMT_BUSY_WAIT");

            // H0 mispredicts ckpt 2 -> kills u0 (H0) ONLY; u1 (H1) with identical bmask=0100 MUST complete!
            INT_ExecCluster_InTx t6;
            t6.desc               = "SMT_BUSY_MISP_H0_ONLY";
            t6.br_resolve_valid   = 1;
            t6.br_resolve_hart    = 0;
            t6.br_resolve_mispred = 1;
            t6.br_resolve_ckpt_id = 2;
            tx_queue.push(t6);

            push_idle(20, "SMT_BUSY_DRAIN1");

            // Symmetric test: u0=H0 DIV, u1=H1 DIV; flush_hart=2'b10 kills u1 ONLY, u0 completes!
            INT_ExecCluster_InTx s0; s0.desc = "SMT_BUSY_U0_H0_DIV2";
            s0.set_muldiv(MD_REM, 88888u, 23u, next_prd(), 1, next_rob_h(0), 0);
            tx_queue.push(s0);

            INT_ExecCluster_InTx s1; s1.desc = "SMT_BUSY_U1_H1_DIV2";
            s1.set_muldiv(MD_REM, 77777u, 29u, next_prd(), 1, next_rob_h(1), 0);
            tx_queue.push(s1);

            push_idle(5, "SMT_BUSY_WAIT2");

            INT_ExecCluster_InTx s7;
            s7.desc       = "SMT_BUSY_FLUSH_H1_ONLY";
            s7.flush_hart = 0b10;
            tx_queue.push(s7);

            push_idle(20, "SMT_BUSY_DRAIN2");
        }

        // 6n. SMT RV32M MD_SKID cross-hart flush & mispred CDB bypass (u0=H0, u1=H1, same bmask)
        {
            // Case A: flush_hart=2'b01 drops u0 (H0) in MD_SKID -> u1 (H1) wins CDB immediately!
            INT_ExecCluster_InTx t0; t0.desc = "SMT_SKID_FL_U0_H0";
            t0.set_muldiv(MD_DIV, 4000u, 9u, next_prd(), 1, next_rob_h(0), 0b0001);
            tx_queue.push(t0);

            push_idle(16, "SMT_SKID_WAIT");

            INT_ExecCluster_InTx t17; t17.desc = "SMT_SKID_FL_U1_H1";
            t17.set_muldiv(MD_MUL, 41u, 43u, next_prd(), 1, next_rob_h(1), 0b0001);
            tx_queue.push(t17);

            push_idle(2, "SMT_SKID_WAIT2");

            INT_ExecCluster_InTx t20;
            t20.desc       = "SMT_SKID_FLUSH_H0_BYPASS_H1";
            t20.flush_hart = 0b01;
            tx_queue.push(t20);

            push_idle(4, "SMT_SKID_DRAIN1");

            // Case B: br_resolve_mispred on H0 ckpt 0 drops u0 (H0) ONLY -> u1 (H1, same bmask!) wins CDB!
            INT_ExecCluster_InTx m0; m0.desc = "SMT_SKID_MISP_U0_H0";
            m0.set_muldiv(MD_DIV, 5000u, 11u, next_prd(), 1, next_rob_h(0), 0b0001);
            tx_queue.push(m0);

            push_idle(16, "SMT_SKID_MWAIT");

            INT_ExecCluster_InTx m17; m17.desc = "SMT_SKID_MISP_U1_H1";
            m17.set_muldiv(MD_MUL, 53u, 59u, next_prd(), 1, next_rob_h(1), 0b0001);
            tx_queue.push(m17);

            push_idle(2, "SMT_SKID_MWAIT2");

            INT_ExecCluster_InTx m20;
            m20.desc               = "SMT_SKID_MISP_H0_BYPASS_H1";
            m20.br_resolve_valid   = 1;
            m20.br_resolve_hart    = 0;
            m20.br_resolve_mispred = 1;
            m20.br_resolve_ckpt_id = 0;
            tx_queue.push(m20);

            push_idle(4, "SMT_SKID_DRAIN2");

            // Case C: flush_hart=2'b10 while u0 (H0) wins CDB and u1 (H1) is in MD_SKID -> u0 retires, u1 dropped!
            INT_ExecCluster_InTx c0; c0.desc = "SMT_SKID_C_U0_H0";
            c0.set_muldiv(MD_DIV, 6000u, 13u, next_prd(), 1, next_rob_h(0), 0);
            tx_queue.push(c0);

            push_idle(16, "SMT_SKID_CWAIT");

            INT_ExecCluster_InTx c17; c17.desc = "SMT_SKID_C_U1_H1";
            c17.set_muldiv(MD_MUL, 61u, 67u, next_prd(), 1, next_rob_h(1), 0);
            tx_queue.push(c17);

            push_idle(2, "SMT_SKID_CWAIT2");

            INT_ExecCluster_InTx c20;
            c20.desc       = "SMT_SKID_FLUSH_H1_GRANT_H0";
            c20.flush_hart = 0b10;
            tx_queue.push(c20);

            push_idle(4, "SMT_SKID_DRAIN3");
        }

        // 6o. SMT Cross-Hart br_clear_fire Isolation across MD_IDLE(launch), MD_LAUNCH, MD_BUSY, MD_SKID:
        //   Clearing ckpt bit on H0 MUST NOT clear the same ckpt bit on H1!
        {
            // Sub-case 1: Launch-cycle cross-hart clear (H1 launches with bmask=0001 while H0 clears ckpt 0)
            //             Then H1 mispredicts ckpt 0 in MD_LAUNCH -> H1 MUST be killed!
            INT_ExecCluster_InTx a0;
            a0.desc               = "SMT_CLEAR_ISO_LAUNCH_H1";
            a0.br_resolve_valid   = 1;
            a0.br_resolve_hart    = 0;
            a0.br_resolve_mispred = 0;
            a0.br_resolve_ckpt_id = 0;
            a0.set_muldiv(MD_DIV, 1234u, 5u, next_prd(), 1, next_rob_h(1), 0b0001);
            tx_queue.push(a0);

            INT_ExecCluster_InTx a1;
            a1.desc               = "SMT_CLEAR_ISO_MISP_H1_IN_LAUNCH";
            a1.br_resolve_valid   = 1;
            a1.br_resolve_hart    = 1;
            a1.br_resolve_mispred = 1;
            a1.br_resolve_ckpt_id = 0;
            tx_queue.push(a1);

            push_idle(4, "SMT_CLEAR_ISO_DRAIN1");

            // Sub-case 2: MD_LAUNCH + MD_BUSY cross-hart clear (H0 launches with bmask=0010, H1 clears ckpt 1
            //             in MD_LAUNCH and again in MD_BUSY, then H0 mispredicts ckpt 1 -> H0 MUST be killed!)
            INT_ExecCluster_InTx b0;
            b0.desc = "SMT_CLEAR_ISO_BUSY_H0";
            b0.set_muldiv(MD_DIV, 9876u, 7u, next_prd(), 1, next_rob_h(0), 0b0010);
            tx_queue.push(b0);

            INT_ExecCluster_InTx b1;
            b1.desc               = "SMT_CLEAR_ISO_H1_CLR_IN_LAUNCH";
            b1.br_resolve_valid   = 1;
            b1.br_resolve_hart    = 1;
            b1.br_resolve_mispred = 0;
            b1.br_resolve_ckpt_id = 1;
            tx_queue.push(b1);

            push_idle(2, "SMT_CLEAR_ISO_WAIT");

            INT_ExecCluster_InTx b4;
            b4.desc               = "SMT_CLEAR_ISO_H1_CLR_IN_BUSY";
            b4.br_resolve_valid   = 1;
            b4.br_resolve_hart    = 1;
            b4.br_resolve_mispred = 0;
            b4.br_resolve_ckpt_id = 1;
            tx_queue.push(b4);

            push_idle(2, "SMT_CLEAR_ISO_WAIT2");

            INT_ExecCluster_InTx b7;
            b7.desc               = "SMT_CLEAR_ISO_H0_MISP_KILLS_H0";
            b7.br_resolve_valid   = 1;
            b7.br_resolve_hart    = 0;
            b7.br_resolve_mispred = 1;
            b7.br_resolve_ckpt_id = 1;
            tx_queue.push(b7);

            push_idle(18, "SMT_CLEAR_ISO_DRAIN2");

            // Sub-case 3: MD_SKID cross-hart clear (u0=H0 wins CDB at T+20 while u1=H1 bmask=1000 stalls
            //             in MD_SKID and H0 clears ckpt 3; at T+21 H1 mispredicts ckpt 3 -> u1 MUST be squashed!)
            INT_ExecCluster_InTx c0; c0.desc = "SMT_SKID_CLR_ISO_U0_H0";
            c0.set_muldiv(MD_DIV, 3333u, 11u, next_prd(), 1, next_rob_h(0), 0);
            tx_queue.push(c0);

            push_idle(16, "SMT_SKID_CLR_ISO_W1");

            INT_ExecCluster_InTx c17; c17.desc = "SMT_SKID_CLR_ISO_U1_H1";
            c17.set_muldiv(MD_MUL, 71u, 73u, next_prd(), 1, next_rob_h(1), 0b1000);
            tx_queue.push(c17);

            push_idle(2, "SMT_SKID_CLR_ISO_W2");

            INT_ExecCluster_InTx c20;
            c20.desc               = "SMT_SKID_CLR_H0_NOT_H1";
            c20.br_resolve_valid   = 1;
            c20.br_resolve_hart    = 0;
            c20.br_resolve_mispred = 0;
            c20.br_resolve_ckpt_id = 3;
            tx_queue.push(c20);

            INT_ExecCluster_InTx c21;
            c21.desc               = "SMT_SKID_MISP_H1_KILLS_U1";
            c21.br_resolve_valid   = 1;
            c21.br_resolve_hart    = 1;
            c21.br_resolve_mispred = 1;
            c21.br_resolve_ckpt_id = 3;
            tx_queue.push(c21);

            push_idle(4, "SMT_SKID_CLR_ISO_DRAIN3");
        }

        // --------------------------------------------------------------------
        // Phase 7: Seeded Constrained-Random & Negative/GIGO Stress Suite
        // --------------------------------------------------------------------
        const uint64_t rand_cycles = rng.pick_test_length(450, 850, len_override);

        auto rand_operand = [&]() -> uint32_t {
            if (rng.chance(35)) return rng.pick_one(dv::INT32_CORNERS);
            return rng.u32();
        };

        for (uint64_t i = 0; i < rand_cycles; ++i) {
            INT_ExecCluster_InTx tx;
            tx.desc = "RAND";

            // Occasional mid-flight synchronous reset (~1% chance)
            if (rng.chance(1)) {
                tx.reset = 1;
                tx.desc  = "RAND_MIDFLIGHT_RESET";
                tx_queue.push(tx);
                continue;
            }

            // Occasional per-hart flush (~6% chance: H0 only, H1 only, or both)
            if (rng.chance(6)) {
                tx.flush_hart = static_cast<uint8_t>(rng.range_u32(1, 3));
                tx.desc       = "RAND_FLUSH_HART";
            }

            // Occasional br_resolve (~22% chance: random hart, ~half mispred squash, ~half clear bit)
            if (rng.chance(22)) {
                tx.br_resolve_valid   = 1;
                tx.br_resolve_hart    = static_cast<uint8_t>(rng.range_u32(0, 1));
                tx.br_resolve_mispred = rng.chance(45) ? 1 : 0;
                tx.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
            } else if (rng.chance(5)) {
                // GIGO: mispred=1 with br_resolve_valid=0
                tx.br_resolve_valid   = 0;
                tx.br_resolve_hart    = static_cast<uint8_t>(rng.range_u32(0, 1));
                tx.br_resolve_mispred = 1;
                tx.br_resolve_ckpt_id = static_cast<uint8_t>(rng.range_u32(0, 3));
            }

            // Random 4 ALU lanes
            for (int p = 0; p < NUM_ALU_LANES; ++p) {
                if (!rng.chance(70)) continue;

                uint8_t bmask = rng.chance(50) ? static_cast<uint8_t>(rng.range_u32(0, 15)) : 0;
                uint8_t prd   = static_cast<uint8_t>(rng.range_u32(0, 127));
                uint8_t rd_we = rng.chance(85) ? 1 : 0;
                uint8_t rob   = static_cast<uint8_t>(rng.range_u32(0, 63));
                uint8_t op    = rng.chance(92) ? rng.pick_one(VALID_ALU_OPS)
                                               : static_cast<uint8_t>(rng.range_u32(0, 31));
                uint32_t a    = rand_operand();
                uint32_t b    = rand_operand();

                if (p == MULDIV_LANE && rng.chance(45)) {
                    // Port 2 RV32M launch (suppresses ALU2 writeback)
                    uint8_t f3 = static_cast<uint8_t>(rng.range_u32(0, 7));
                    if (f3 >= MD_DIV && rng.chance(15)) b = 0u; // div-by-0 bypass
                    else if (f3 >= MD_DIV && rng.chance(10)) { a = 0x80000000u; b = 0xFFFFFFFFu; }
                    tx.set_muldiv(f3, a, b, prd, rd_we, rob, bmask);
                } else if (p == BRANCH_LANE && rng.chance(55)) {
                    // Port 3 Branch / Jump
                    int kind = rng.range_int(0, 9);
                    bool is_jal  = (kind == 7);
                    bool is_jalr = (kind == 8);
                    uint8_t f3   = (kind == 9) ? (rng.chance(50) ? 0b010 : 0b011)
                                               : rng.pick_one(VALID_BR_F3);
                    uint32_t pc  = rng.u32() & ~3u;
                    uint32_t imm = rng.chance(85) ? (rng.u32() & ~3u) : rng.u32(); // 15% misaligned!
                    if (is_jalr && rng.chance(30)) a |= 1u; // test bit 0 clear on JALR
                    bool pred_t  = rng.chance(50);
                    uint32_t raw_t = is_jalr ? ((a + imm) & ~1u) : (pc + imm);
                    uint32_t pred_tgt = rng.chance(50) ? raw_t : (pc + 4u + (rng.range_u32(1, 8) << 2));
                    uint8_t ckpt = static_cast<uint8_t>(rng.range_u32(0, 3));
                    tx.set_branch(is_jal, is_jalr, f3, a, b, pc, imm,
                                  pred_t, pred_tgt, ckpt, prd, rd_we, rob, bmask, op);
                } else {
                    tx.set_lane(p, op, a, b, prd, rd_we, rob, bmask);
                }
            }

            // Occasional muldiv_launch without alu_valid[2]
            if (((tx.alu_valid >> MULDIV_LANE) & 1u) == 0 && rng.chance(10)) {
                tx.muldiv_launch = 1;
                tx.muldiv_funct3 = static_cast<uint8_t>(rng.range_u32(0, 7));
            }

            tx_queue.push(tx);
        }

        // Final drain so all surviving in-flight RV32M operations retire & get checked
        push_idle(30, "FINAL_DRAIN");
    }

    bool has_next() const { return !tx_queue.empty(); }
    INT_ExecCluster_InTx next() {
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }
};

// ============================================================================
// 2. DRIVER: Drives DUT Input Pins & Assigns Monotonic Sequence IDs
// ============================================================================
class INT_ExecCluster_Driver {
public:
    uint64_t next_seq_id = 1;

    INT_ExecCluster_InTx drive(VINT_ExecCluster_dv* dut, const INT_ExecCluster_InTx& raw_tx, uint64_t cycle) {
        INT_ExecCluster_InTx tx = raw_tx;
        tx.cycle  = cycle;
        tx.seq_id = (!tx.reset && tx.has_activity()) ? next_seq_id++ : 0;

        dut->reset              = tx.reset & 1u;
        dut->flush_hart         = tx.flush_hart & 0x3u;
        dut->br_resolve_valid   = tx.br_resolve_valid & 1u;
        dut->br_resolve_hart    = tx.br_resolve_hart & 1u;
        dut->br_resolve_mispred = tx.br_resolve_mispred & 1u;
        dut->br_resolve_ckpt_id = tx.br_resolve_ckpt_id & 0x3u;

        dut->alu_valid          = tx.alu_valid & 0xFu;
        dut->alu_op             = tx.alu_op & 0xFFFFFu;
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            dut->alu_a[p] = tx.alu_a[static_cast<size_t>(p)];
            dut->alu_b[p] = tx.alu_b[static_cast<size_t>(p)];
        }
        dut->alu_prd            = tx.alu_prd & 0x0FFFFFFFu;
        dut->alu_rd_we          = tx.alu_rd_we & 0xFu;
        dut->alu_rob_idx        = tx.alu_rob_idx & 0xFFFFFFu;
        dut->alu_bmask          = tx.alu_bmask & 0xFFFFu;

        dut->br_en              = tx.br_en & 1u;
        dut->br_is_jal          = tx.br_is_jal & 1u;
        dut->br_is_jalr         = tx.br_is_jalr & 1u;
        dut->br_funct3          = tx.br_funct3 & 0x7u;
        dut->br_pc              = tx.br_pc;
        dut->br_imm             = tx.br_imm;
        dut->br_pred_taken      = tx.br_pred_taken & 1u;
        dut->br_pred_target     = tx.br_pred_target;
        dut->br_ckpt_id         = tx.br_ckpt_id & 0x3u;

        dut->muldiv_launch      = tx.muldiv_launch & 1u;
        dut->muldiv_funct3      = tx.muldiv_funct3 & 0x7u;
        return tx;
    }
};

// ============================================================================
// 3. PASSIVE PIN-LEVEL MONITORS (Strictly `const VINT_ExecCluster_dv*` ONLY)
// ============================================================================
class INT_ExecCluster_InMonitor {
public:
    const VINT_ExecCluster_dv* dut;
    uint64_t mon_seq_id = 0;

    explicit INT_ExecCluster_InMonitor(const VINT_ExecCluster_dv* d) : dut(d) {}

    INT_ExecCluster_InTx sample(uint64_t cycle) {
        INT_ExecCluster_InTx tx;
        tx.cycle              = cycle;
        tx.reset              = dut->reset & 1u;
        tx.flush_hart         = dut->flush_hart & 0x3u;
        tx.br_resolve_valid   = dut->br_resolve_valid & 1u;
        tx.br_resolve_hart    = dut->br_resolve_hart & 1u;
        tx.br_resolve_mispred = dut->br_resolve_mispred & 1u;
        tx.br_resolve_ckpt_id = dut->br_resolve_ckpt_id & 0x3u;

        tx.alu_valid          = dut->alu_valid & 0xFu;
        tx.alu_op             = dut->alu_op & 0xFFFFFu;
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            tx.alu_a[static_cast<size_t>(p)] = dut->alu_a[p];
            tx.alu_b[static_cast<size_t>(p)] = dut->alu_b[p];
        }
        tx.alu_prd            = dut->alu_prd & 0x0FFFFFFFu;
        tx.alu_rd_we          = dut->alu_rd_we & 0xFu;
        tx.alu_rob_idx        = dut->alu_rob_idx & 0xFFFFFFu;
        tx.alu_bmask          = static_cast<uint16_t>(dut->alu_bmask & 0xFFFFu);

        tx.br_en              = dut->br_en & 1u;
        tx.br_is_jal          = dut->br_is_jal & 1u;
        tx.br_is_jalr         = dut->br_is_jalr & 1u;
        tx.br_funct3          = dut->br_funct3 & 0x7u;
        tx.br_pc              = dut->br_pc;
        tx.br_imm             = dut->br_imm;
        tx.br_pred_taken      = dut->br_pred_taken & 1u;
        tx.br_pred_target     = dut->br_pred_target;
        tx.br_ckpt_id         = dut->br_ckpt_id & 0x3u;

        tx.muldiv_launch      = dut->muldiv_launch & 1u;
        tx.muldiv_funct3      = dut->muldiv_funct3 & 0x7u;

        if (!tx.reset && tx.has_activity()) {
            mon_seq_id++;
            tx.seq_id = mon_seq_id;
        } else {
            tx.seq_id = 0;
        }
        return tx;
    }
};

class INT_ExecCluster_OutMonitor {
public:
    const VINT_ExecCluster_dv* dut;

    explicit INT_ExecCluster_OutMonitor(const VINT_ExecCluster_dv* d) : dut(d) {}

    INT_ExecCluster_OutTx sample(uint64_t cycle) const {
        INT_ExecCluster_OutTx out;
        out.cycle             = cycle;
        out.muldiv_free       = dut->muldiv_free & 0x3u;
        out.muldiv_free_cnt   = dut->muldiv_free_cnt & 0x7u;

        out.wb_alu_valid      = dut->wb_alu_valid & 0xFu;
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            out.wb_alu_data[static_cast<size_t>(p)] = dut->wb_alu_data[p];
        }
        out.wb_alu_prd        = dut->wb_alu_prd & 0x0FFFFFFFu;
        out.wb_alu_rd_we      = dut->wb_alu_rd_we & 0xFu;
        out.wb_alu_rob_idx    = dut->wb_alu_rob_idx & 0xFFFFFFu;

        out.wb_br_valid       = dut->wb_br_valid & 1u;
        out.wb_br_taken       = dut->wb_br_taken & 1u;
        out.wb_br_mispred     = dut->wb_br_mispred & 1u;
        out.wb_br_target      = dut->wb_br_target;
        out.wb_br_pc          = dut->wb_br_pc;
        out.wb_br_ckpt_id     = dut->wb_br_ckpt_id & 0x3u;
        out.wb_br_exc_valid   = dut->wb_br_exc_valid & 1u;
        out.wb_br_exc_tval    = dut->wb_br_exc_tval;

        out.wb_muldiv_valid   = dut->wb_muldiv_valid & 1u;
        out.wb_muldiv_data    = dut->wb_muldiv_data;
        out.wb_muldiv_prd     = dut->wb_muldiv_prd & 0x7Fu;
        out.wb_muldiv_rd_we   = dut->wb_muldiv_rd_we & 1u;
        out.wb_muldiv_rob_idx = dut->wb_muldiv_rob_idx & 0x3Fu;
        return out;
    }
};

// ============================================================================
// 4. CHECKER / SCOREBOARD (Independent Spec-Derived Cycle-Accurate Model)
// ============================================================================
class INT_ExecCluster_Checker {
public:
    struct MdUnitModel {
        MdState  state        = MdState::MD_IDLE;
        uint64_t seq_id       = 0;
        uint64_t launch_cycle = 0;
        uint8_t  funct3       = 0;
        uint32_t rs1          = 0;
        uint32_t rs2          = 0;
        uint8_t  prd          = 0;
        uint8_t  rd_we        = 0;
        uint8_t  rob_idx      = 0;
        uint8_t  bmask        = 0;
        uint8_t  xhart_clr_m  = 0;  // Tracks bmask bits that saw a sibling-hart br_clear_fire
        bool     killed       = false;
        int      busy_rem     = 0;  // Remaining cycles in MD_BUSY until rv32m_valid==1
        uint32_t result       = 0;
    };

    // Registered EX->WB state expected on the current cycle (produced by previous posedge)
    bool     has_been_reset   = false;
    uint64_t wb_seq_id        = 0;
    uint8_t  exp_wb_alu_valid = 0;
    std::array<uint32_t, NUM_ALU_LANES> exp_wb_alu_data{};
    std::array<uint8_t, NUM_ALU_LANES>  exp_wb_alu_prd{};
    std::array<uint8_t, NUM_ALU_LANES>  exp_wb_alu_rd_we{};
    std::array<uint8_t, NUM_ALU_LANES>  exp_wb_alu_rob{};

    uint8_t  exp_wb_br_valid     = 0;
    uint8_t  exp_wb_br_taken     = 0;
    uint8_t  exp_wb_br_mispred   = 0;
    uint32_t exp_wb_br_target    = 0;
    uint32_t exp_wb_br_pc        = 0;
    uint8_t  exp_wb_br_ckpt_id   = 0;
    uint8_t  exp_wb_br_exc_valid = 0;
    uint32_t exp_wb_br_exc_tval  = 0;

    // 2x RV32M OoO shim models
    std::array<MdUnitModel, NUM_MULDIV_UNITS> md{};

    // Scoreboard Counters & Coverage
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;
    int max_err_logs  = 25;

    dv::CoverageCollector cov;

    INT_ExecCluster_Checker() { register_coverage_bins(); }

    void register_coverage_bins() {
        for (uint8_t op : VALID_ALU_OPS) cov.define(std::string("alu_op/") + alu_op_name(op), 1);
        cov.define("alu_op/INVALID_OP", 1);
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            cov.define("alu_lane/fire_lane" + std::to_string(p), 1);
            cov.define("alu_lane/squashed_lane" + std::to_string(p), 1);
        }
        for (uint8_t f3 : VALID_BR_F3) {
            cov.define(std::string("br/") + br_f3_name(f3) + "_taken", 1);
            cov.define(std::string("br/") + br_f3_name(f3) + "_not_taken", 1);
        }
        cov.define("br/INV_BR", 1);
        cov.define("br/JAL", 1);
        cov.define("br/JALR", 1);
        cov.define("br/mispred_hit", 1);
        cov.define("br/mispred_miss", 1);
        cov.define("br/exc_misaligned_taken", 1);
        cov.define("br/misaligned_not_taken_no_exc", 1);
        for (uint8_t f3 = 0; f3 < 8; ++f3) cov.define(std::string("rv32m_op/") + md_f3_name(f3), 1);
        for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
            cov.define("rv32m_unit/alloc_u" + std::to_string(u), 1);
            cov.define("rv32m_unit/retire_u" + std::to_string(u), 1);
        }
        cov.define("rv32m_corner/div_by_zero", 1);
        cov.define("rv32m_corner/int_min_div_neg1", 1);
        cov.define("rv32m_corner/all_2_busy", 1);
        cov.define("rv32m_corner/overflow_launch_dropped", 1);
        cov.define("rv32m_corner/cdb_contention_arb", 1);
        cov.define("rv32m_fsm/launch_squashed", 1);
        cov.define("rv32m_fsm/md_launch_killed", 1);
        cov.define("rv32m_fsm/md_busy_killed", 1);
        cov.define("rv32m_fsm/md_skid_killed", 1);
        cov.define("rv32m_fsm/md_skid_bypass_grant", 1);
        cov.define("rv32m_fsm/bmask_clear_survived", 1);
        cov.define("ctrl/flush_hart0_only", 1);
        cov.define("ctrl/flush_hart1_only", 1);
        cov.define("ctrl/flush_both_harts", 1);
        cov.define("ctrl/mid_flight_reset", 1);
        cov.define("smt/br_resolve_hart0", 1);
        cov.define("smt/br_resolve_hart1", 1);
        cov.define("smt/alu_h0_flush_h1_survives", 1);
        cov.define("smt/alu_h1_flush_h0_survives", 1);
        cov.define("smt/alu_br_misp_cross_hart_survives", 1);
        cov.define("smt/md_launch_cross_hart_flush_survives", 1);
        cov.define("smt/md_launch_cross_hart_misp_survives", 1);
        cov.define("smt/md_busy_cross_hart_kill_isolation", 1);
        cov.define("smt/md_skid_cross_hart_flush_bypass", 1);
        cov.define("smt/md_bmask_cross_hart_clear_isolated", 1);
    }

    void reset_model() {
        has_been_reset = true;
        wb_seq_id      = 0;
        exp_wb_alu_valid = 0;
        exp_wb_alu_data.fill(0);
        exp_wb_alu_prd.fill(0);
        exp_wb_alu_rd_we.fill(0);
        exp_wb_alu_rob.fill(0);
        exp_wb_br_valid     = 0;
        exp_wb_br_taken     = 0;
        exp_wb_br_mispred   = 0;
        exp_wb_br_target    = 0;
        exp_wb_br_pc        = 0;
        exp_wb_br_ckpt_id   = 0;
        exp_wb_br_exc_valid = 0;
        exp_wb_br_exc_tval  = 0;
        for (auto& u : md) u = MdUnitModel{};
    }

    struct CycleCheckResult {
        bool        ok         = true;
        bool        had_event  = false;
        int         md_granted = -1;
        uint64_t    md_seq_id  = 0;
        uint64_t    md_lat     = 0;
        std::string event_str;
    };

    // Called at clk==0 (before posedge) with passively observed InTx & OutTx.
    // 1) Verifies current-cycle outputs (registered WB from prev cycle + combinational RV32M CDB/free)
    // 2) Advances golden model state across the upcoming posedge.
    CycleCheckResult check_and_step(const INT_ExecCluster_InTx& in,
                                    const INT_ExecCluster_OutTx& out) {
        CycleCheckResult res;
        std::vector<std::string> notes;
        std::vector<std::string> errs;

        const bool br_squash_fire = (in.br_resolve_valid != 0) && (in.br_resolve_mispred != 0);
        const bool br_clear_fire  = (in.br_resolve_valid != 0) && (in.br_resolve_mispred == 0);
        const uint8_t ckpt_bit    = static_cast<uint8_t>(1u << (in.br_resolve_ckpt_id & 0x3u));

        // --------------------------------------------------------------------
        // Step A: Verify DUT Outputs Before Posedge (skip pre-init reset cycle 0)
        // --------------------------------------------------------------------
        if (has_been_reset) {
            // 1. Check combinational muldiv_free & muldiv_free_cnt
            uint8_t exp_free = 0;
            for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
                if (md[static_cast<size_t>(u)].state == MdState::MD_IDLE) {
                    exp_free |= static_cast<uint8_t>(1u << u);
                }
            }
            uint8_t exp_free_cnt = popcount2(exp_free);
            if (exp_free == 0) cov.hit("rv32m_corner/all_2_busy");

            if (out.muldiv_free != exp_free) {
                errs.push_back("muldiv_free exp=" + fmt_bin(exp_free, NUM_MULDIV_UNITS) +
                               " got=" + fmt_bin(out.muldiv_free, NUM_MULDIV_UNITS));
            }
            if (out.muldiv_free_cnt != exp_free_cnt) {
                errs.push_back("muldiv_free_cnt exp=" + std::to_string(exp_free_cnt) +
                               " got=" + std::to_string(out.muldiv_free_cnt));
            }

            // 2. Check registered WB ALU outputs (from previous cycle)
            if (out.wb_alu_valid != exp_wb_alu_valid) {
                errs.push_back("wb_alu_valid exp=" + fmt_bin(exp_wb_alu_valid, NUM_ALU_LANES) +
                               " got=" + fmt_bin(out.wb_alu_valid, NUM_ALU_LANES));
            }
            for (int p = 0; p < NUM_ALU_LANES; ++p) {
                bool exp_v  = ((exp_wb_alu_valid >> p) & 1u) != 0;
                bool got_v  = ((out.wb_alu_valid >> p) & 1u) != 0;
                uint8_t got_we = (out.wb_alu_rd_we >> p) & 1u;
                if (got_we != exp_wb_alu_rd_we[static_cast<size_t>(p)]) {
                    errs.push_back("wb_alu_rd_we[" + std::to_string(p) + "] exp=" +
                                   std::to_string(exp_wb_alu_rd_we[static_cast<size_t>(p)]) +
                                   " got=" + std::to_string(got_we));
                }
                if (exp_v && got_v) {
                    uint32_t got_d   = out.wb_alu_data[static_cast<size_t>(p)];
                    uint8_t  got_prd = get_lane_prd(out.wb_alu_prd, p);
                    uint8_t  got_rob = get_lane_rob(out.wb_alu_rob_idx, p);
                    if (got_d != exp_wb_alu_data[static_cast<size_t>(p)]) {
                        errs.push_back("wb_alu_data[" + std::to_string(p) + "] exp=" +
                                       dv::fmt_hex32(exp_wb_alu_data[static_cast<size_t>(p)]) +
                                       " got=" + dv::fmt_hex32(got_d));
                    }
                    if (got_prd != exp_wb_alu_prd[static_cast<size_t>(p)]) {
                        errs.push_back("wb_alu_prd[" + std::to_string(p) + "] exp=" +
                                       std::to_string(exp_wb_alu_prd[static_cast<size_t>(p)]) +
                                       " got=" + std::to_string(got_prd));
                    }
                    if (got_rob != exp_wb_alu_rob[static_cast<size_t>(p)]) {
                        errs.push_back("wb_alu_rob[" + std::to_string(p) + "] exp=" +
                                       std::to_string(exp_wb_alu_rob[static_cast<size_t>(p)]) +
                                       " got=" + std::to_string(got_rob));
                    }
                }
            }

            // 3. Check registered WB Branch outputs (from previous cycle)
            if (out.wb_br_valid != exp_wb_br_valid) {
                errs.push_back("wb_br_valid exp=" + std::to_string(exp_wb_br_valid) +
                               " got=" + std::to_string(out.wb_br_valid));
            }
            if (out.wb_br_taken != exp_wb_br_taken) {
                errs.push_back("wb_br_taken exp=" + std::to_string(exp_wb_br_taken) +
                               " got=" + std::to_string(out.wb_br_taken));
            }
            if (out.wb_br_mispred != exp_wb_br_mispred) {
                errs.push_back("wb_br_mispred exp=" + std::to_string(exp_wb_br_mispred) +
                               " got=" + std::to_string(out.wb_br_mispred));
            }
            if (out.wb_br_exc_valid != exp_wb_br_exc_valid) {
                errs.push_back("wb_br_exc_valid exp=" + std::to_string(exp_wb_br_exc_valid) +
                               " got=" + std::to_string(out.wb_br_exc_valid));
            }
            if (exp_wb_br_valid && out.wb_br_valid) {
                if (out.wb_br_target != exp_wb_br_target) {
                    errs.push_back("wb_br_target exp=" + dv::fmt_hex32(exp_wb_br_target) +
                                   " got=" + dv::fmt_hex32(out.wb_br_target));
                }
                if (out.wb_br_pc != exp_wb_br_pc) {
                    errs.push_back("wb_br_pc exp=" + dv::fmt_hex32(exp_wb_br_pc) +
                                   " got=" + dv::fmt_hex32(out.wb_br_pc));
                }
                if (out.wb_br_ckpt_id != exp_wb_br_ckpt_id) {
                    errs.push_back("wb_br_ckpt_id exp=" + std::to_string(exp_wb_br_ckpt_id) +
                                   " got=" + std::to_string(out.wb_br_ckpt_id));
                }
                if (exp_wb_br_exc_valid && out.wb_br_exc_tval != exp_wb_br_exc_tval) {
                    errs.push_back("wb_br_exc_tval exp=" + dv::fmt_hex32(exp_wb_br_exc_tval) +
                                   " got=" + dv::fmt_hex32(out.wb_br_exc_tval));
                }
            }

            // 4. Check combinational 2->1 RV32M CDB Arbiter outputs (MD_SKID)
            //    Note: during synchronous reset=1 cycle, combinational CDB may still reflect pre-reset state
            //    if not gated by reset; skip combinational CDB check only when in.reset==1.
            int skid_requesters   = 0;
            int skid_squashed     = 0;
            int skid_dropped_hart = -1;
            int grant_u           = -1;
            if (!in.reset) {
                for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
                    const auto& mu = md[static_cast<size_t>(u)];
                    if (mu.state == MdState::MD_SKID) {
                        uint8_t u_hart     = rob_hart(mu.rob_idx);
                        bool u_flushed     = ((in.flush_hart >> u_hart) & 1u) != 0;
                        bool u_br_squashed = br_squash_fire && (u_hart == in.br_resolve_hart) &&
                                             ((mu.bmask & ckpt_bit) != 0);
                        bool u_drop        = u_flushed || u_br_squashed || mu.killed;
                        if (u_drop) {
                            skid_squashed++;
                            if (u_flushed || u_br_squashed) skid_dropped_hart = static_cast<int>(u_hart);
                            cov.hit("rv32m_fsm/md_skid_killed");
                        } else {
                            skid_requesters++;
                            if (grant_u < 0) grant_u = u;
                        }
                    }
                }
                if (skid_requesters >= 2) cov.hit("rv32m_corner/cdb_contention_arb");
                if (skid_squashed >= 1 && grant_u >= 0) {
                    cov.hit("rv32m_fsm/md_skid_bypass_grant");
                    if (skid_dropped_hart >= 0 &&
                        static_cast<int>(rob_hart(md[static_cast<size_t>(grant_u)].rob_idx)) != skid_dropped_hart) {
                        cov.hit("smt/md_skid_cross_hart_flush_bypass");
                    }
                }

                uint8_t exp_md_v = (grant_u >= 0) ? 1u : 0u;
                if (out.wb_muldiv_valid != exp_md_v) {
                    errs.push_back("wb_muldiv_valid exp=" + std::to_string(exp_md_v) +
                                   " got=" + std::to_string(out.wb_muldiv_valid));
                }
                if (grant_u < 0 && out.wb_muldiv_rd_we != 0) {
                    errs.push_back("wb_muldiv_rd_we exp=0 (when wb_muldiv_valid=0) got=" +
                                   std::to_string(out.wb_muldiv_rd_we));
                }
                if (grant_u >= 0 && out.wb_muldiv_valid == 1) {
                    const auto& mu = md[static_cast<size_t>(grant_u)];
                    res.md_granted = grant_u;
                    res.md_seq_id  = mu.seq_id;
                    res.md_lat     = out.cycle - mu.launch_cycle;
                    cov.hit("rv32m_unit/retire_u" + std::to_string(grant_u));
                    if (out.wb_muldiv_data != mu.result) {
                        errs.push_back("wb_muldiv_data(u" + std::to_string(grant_u) +
                                       ",seq=" + std::to_string(mu.seq_id) + ") exp=" +
                                       dv::fmt_hex32(mu.result) + " got=" + dv::fmt_hex32(out.wb_muldiv_data));
                    }
                    if (out.wb_muldiv_prd != mu.prd) {
                        errs.push_back("wb_muldiv_prd exp=" + std::to_string(mu.prd) +
                                       " got=" + std::to_string(out.wb_muldiv_prd));
                    }
                    if (out.wb_muldiv_rd_we != mu.rd_we) {
                        errs.push_back("wb_muldiv_rd_we exp=" + std::to_string(mu.rd_we) +
                                       " got=" + std::to_string(out.wb_muldiv_rd_we));
                    }
                    if (out.wb_muldiv_rob_idx != mu.rob_idx) {
                        errs.push_back("wb_muldiv_rob_idx exp=" + std::to_string(mu.rob_idx) +
                                       " got=" + std::to_string(out.wb_muldiv_rob_idx));
                    }
                }
            }

            // Record scoreboard counts
            bool any_wb_check = (exp_wb_alu_valid != 0) || (exp_wb_br_valid != 0) ||
                                (out.wb_alu_valid != 0) || (out.wb_br_valid != 0) ||
                                (grant_u >= 0) || (out.wb_muldiv_valid != 0) ||
                                (!errs.empty());
            if (any_wb_check) {
                res.had_event = true;
                total_checked++;
                if (errs.empty()) {
                    pass_count++;
                } else {
                    fail_count++;
                    res.ok = false;
                    if (fail_count <= max_err_logs) {
                        std::cerr << "[FAIL] Cycle " << out.cycle
                                  << " (in_seq=" << in.seq_id
                                  << ", wb_seq=" << wb_seq_id << "): ";
                        for (size_t i = 0; i < errs.size(); ++i) {
                            if (i > 0) std::cerr << "; ";
                            std::cerr << errs[i];
                        }
                        std::cerr << "\n";
                    }
                }
            }

            if (exp_wb_alu_valid != 0 || exp_wb_br_valid != 0) {
                notes.push_back("WB(SEQ#" + std::to_string(wb_seq_id) + ")");
            }
            if (grant_u >= 0) {
                notes.push_back("MD_RET u" + std::to_string(grant_u) +
                                "(SEQ#" + std::to_string(res.md_seq_id) + "," +
                                std::to_string(res.md_lat) + "c)");
            }
        }

        // --------------------------------------------------------------------
        // Step B: Advance Golden Reference Model Across Posedge
        // --------------------------------------------------------------------
        if (in.reset) {
            bool any_md_busy = false;
            for (const auto& u : md) {
                if (u.state != MdState::MD_IDLE) any_md_busy = true;
            }
            if (has_been_reset && (exp_wb_alu_valid != 0 || any_md_busy)) {
                cov.hit("ctrl/mid_flight_reset");
            }
            reset_model();
            res.event_str = "RESET";
            return res;
        }

        if (in.flush_hart != 0) {
            if (in.flush_hart == 0b01)      cov.hit("ctrl/flush_hart0_only");
            else if (in.flush_hart == 0b10) cov.hit("ctrl/flush_hart1_only");
            else if (in.flush_hart == 0b11) cov.hit("ctrl/flush_both_harts");
            notes.push_back("FLUSH_H(" + fmt_bin(in.flush_hart, 2) + ")");
            res.had_event = true;
        }
        if (in.br_resolve_valid) {
            cov.hit(in.br_resolve_hart ? "smt/br_resolve_hart1" : "smt/br_resolve_hart0");
        }

        // B1. Next-cycle EX->WB ALU & Branch Pipeline Registers
        wb_seq_id = in.seq_id;
        exp_wb_alu_valid = 0;
        exp_wb_alu_rd_we.fill(0);
        exp_wb_br_valid     = 0;
        exp_wb_br_taken     = 0;
        exp_wb_br_mispred   = 0;
        exp_wb_br_exc_valid = 0;

        std::array<bool, NUM_ALU_LANES>    lane_squashed{};
        std::array<bool, NUM_ALU_LANES>    lane_flushed{};
        std::array<uint8_t, NUM_ALU_LANES> lane_hart{};
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            uint8_t h   = rob_hart(get_lane_rob(in.alu_rob_idx, p));
            uint8_t bm  = get_lane_bmask(in.alu_bmask, p);
            bool fl     = ((in.flush_hart >> h) & 1u) != 0;
            bool br_sq  = br_squash_fire && (h == in.br_resolve_hart) && ((bm & ckpt_bit) != 0);
            lane_hart[static_cast<size_t>(p)]     = h;
            lane_flushed[static_cast<size_t>(p)]  = fl;
            lane_squashed[static_cast<size_t>(p)] = fl || br_sq;
        }

        bool h0_flushed_alu = false, h1_flushed_alu = false;
        bool h0_fired_alu   = false, h1_fired_alu   = false;
        for (int p = 0; p < NUM_ALU_LANES; ++p) {
            bool valid_in = ((in.alu_valid >> p) & 1u) != 0;
            bool is_md_p2 = (p == MULDIV_LANE) && (in.muldiv_launch != 0);
            uint8_t h     = lane_hart[static_cast<size_t>(p)];
            uint8_t bm    = get_lane_bmask(in.alu_bmask, p);
            if (valid_in && !is_md_p2) {
                if (lane_squashed[static_cast<size_t>(p)]) {
                    cov.hit("alu_lane/squashed_lane" + std::to_string(p));
                    if (lane_flushed[static_cast<size_t>(p)]) {
                        if (h == 0) h0_flushed_alu = true;
                        else        h1_flushed_alu = true;
                    }
                } else {
                    if (h == 0) h0_fired_alu = true;
                    else        h1_fired_alu = true;
                    if (br_squash_fire && (h != in.br_resolve_hart) && ((bm & ckpt_bit) != 0)) {
                        cov.hit("smt/alu_br_misp_cross_hart_survives");
                    }
                }
            }
            bool fire = valid_in && !lane_squashed[static_cast<size_t>(p)] && !is_md_p2;
            if (fire) {
                exp_wb_alu_valid |= static_cast<uint8_t>(1u << p);
                uint8_t op = get_lane_op(in.alu_op, p);
                uint32_t a = in.alu_a[static_cast<size_t>(p)];
                uint32_t b = in.alu_b[static_cast<size_t>(p)];
                uint32_t alu_res = golden_alu(op, a, b);

                cov.hit(std::string("alu_op/") + alu_op_name(op));
                cov.hit("alu_lane/fire_lane" + std::to_string(p));

                exp_wb_alu_data[static_cast<size_t>(p)]  = alu_res;
                exp_wb_alu_prd[static_cast<size_t>(p)]   = get_lane_prd(in.alu_prd, p);
                exp_wb_alu_rd_we[static_cast<size_t>(p)] = (in.alu_rd_we >> p) & 1u;
                exp_wb_alu_rob[static_cast<size_t>(p)]   = get_lane_rob(in.alu_rob_idx, p);

                // Port 3 Branch & Jump Resolution
                if (p == BRANCH_LANE && in.br_en) {
                    bool zero        = (a == b);
                    bool lt_signed   = (static_cast<int32_t>(a) < static_cast<int32_t>(b));
                    bool lt_unsigned = (a < b);

                    bool cond_taken = false;
                    switch (in.br_funct3 & 0x7u) {
                        case BR_BEQ:  cond_taken = zero;         break;
                        case BR_BNE:  cond_taken = !zero;        break;
                        case BR_BLT:  cond_taken = lt_signed;    break;
                        case BR_BGE:  cond_taken = !lt_signed;   break;
                        case BR_BLTU: cond_taken = lt_unsigned;  break;
                        case BR_BGEU: cond_taken = !lt_unsigned; break;
                        default:      cond_taken = false;        break;
                    }

                    bool is_jump      = (in.br_is_jal != 0) || (in.br_is_jalr != 0);
                    bool actual_taken = is_jump || cond_taken;
                    uint32_t raw_tgt  = (in.br_is_jalr != 0) ? ((a + in.br_imm) & ~1u)
                                                             : (in.br_pc + in.br_imm);
                    uint32_t act_tgt  = actual_taken ? raw_tgt : (in.br_pc + 4u);
                    bool misaligned   = actual_taken && ((raw_tgt & 0x3u) != 0u);
                    bool mispred      = misaligned ? false
                                                   : ((actual_taken != (in.br_pred_taken != 0)) ||
                                                      (actual_taken && (act_tgt != in.br_pred_target)));

                    exp_wb_br_valid     = 1;
                    exp_wb_br_taken     = actual_taken ? 1 : 0;
                    exp_wb_br_mispred   = mispred ? 1 : 0;
                    exp_wb_br_target    = act_tgt;
                    exp_wb_br_pc        = in.br_pc;
                    exp_wb_br_ckpt_id   = in.br_ckpt_id & 0x3u;
                    exp_wb_br_exc_valid = misaligned ? 1 : 0;
                    exp_wb_br_exc_tval  = raw_tgt;

                    if (is_jump) {
                        exp_wb_alu_data[BRANCH_LANE] = in.br_pc + 4u;
                        if (in.br_is_jal)  cov.hit("br/JAL");
                        if (in.br_is_jalr) cov.hit("br/JALR");
                    } else {
                        const char* bn = br_f3_name(in.br_funct3);
                        if (std::string(bn) == "INV_BR") {
                            cov.hit("br/INV_BR");
                        } else {
                            cov.hit(std::string("br/") + bn + (actual_taken ? "_taken" : "_not_taken"));
                        }
                    }
                    if (misaligned) cov.hit("br/exc_misaligned_taken");
                    else if (!actual_taken && ((raw_tgt & 0x3u) != 0u)) cov.hit("br/misaligned_not_taken_no_exc");
                    cov.hit(mispred ? "br/mispred_miss" : "br/mispred_hit");
                }
            }
        }
        if (in.flush_hart == 0b01 && h0_flushed_alu && h1_fired_alu) cov.hit("smt/alu_h0_flush_h1_survives");
        if (in.flush_hart == 0b10 && h1_flushed_alu && h0_fired_alu) cov.hit("smt/alu_h1_flush_h0_survives");

        // B2. Next-cycle 2x RV32M OoO Shim FSM Transitions
        // Determine Port 2 launch allocation (lowest-indexed MD_IDLE unit wins)
        bool md_launch_req = (((in.alu_valid >> MULDIV_LANE) & 1u) != 0) && (in.muldiv_launch != 0);
        bool md_launch_ok  = md_launch_req && !lane_squashed[MULDIV_LANE];
        if (md_launch_req && lane_squashed[MULDIV_LANE]) {
            cov.hit("rv32m_fsm/launch_squashed");
        }
        int launch_u = -1;
        if (md_launch_ok) {
            uint8_t lh  = lane_hart[MULDIV_LANE];
            uint8_t lbm = get_lane_bmask(in.alu_bmask, MULDIV_LANE);
            if (((in.flush_hart >> (1u - lh)) & 1u) != 0) {
                cov.hit("smt/md_launch_cross_hart_flush_survives");
            }
            if (br_squash_fire && (lh != in.br_resolve_hart) && ((lbm & ckpt_bit) != 0)) {
                cov.hit("smt/md_launch_cross_hart_misp_survives");
            }
            for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
                if (md[static_cast<size_t>(u)].state == MdState::MD_IDLE) {
                    launch_u = u;
                    break;
                }
            }
            if (launch_u < 0) {
                cov.hit("rv32m_corner/overflow_launch_dropped");
                notes.push_back("MD_OVF_DROP");
                res.had_event = true;
            }
        }

        // Determine current cycle's CDB skid grant (lowest non-dropped MD_SKID unit)
        int skid_grant_u = -1;
        for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
            const auto& mu = md[static_cast<size_t>(u)];
            if (mu.state == MdState::MD_SKID) {
                uint8_t u_hart     = rob_hart(mu.rob_idx);
                bool u_flushed     = ((in.flush_hart >> u_hart) & 1u) != 0;
                bool u_br_squashed = br_squash_fire && (u_hart == in.br_resolve_hart) &&
                                     ((mu.bmask & ckpt_bit) != 0);
                if (!u_flushed && !u_br_squashed && !mu.killed) {
                    skid_grant_u = u;
                    break;
                }
            }
        }

        // Snapshot pre-step unit states for cross-hart MD_BUSY kill-isolation coverage
        std::array<MdState, NUM_MULDIV_UNITS> pre_state{};
        std::array<uint8_t, NUM_MULDIV_UNITS> pre_hart{};
        std::array<bool, NUM_MULDIV_UNITS>    pre_kill{};
        for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
            const auto& mu = md[static_cast<size_t>(u)];
            pre_state[static_cast<size_t>(u)] = mu.state;
            uint8_t h = rob_hart(mu.rob_idx);
            pre_hart[static_cast<size_t>(u)]  = h;
            bool fl   = ((in.flush_hart >> h) & 1u) != 0;
            bool bsq  = br_squash_fire && (h == in.br_resolve_hart) && ((mu.bmask & ckpt_bit) != 0);
            pre_kill[static_cast<size_t>(u)]  = fl || bsq || mu.killed;
        }

        for (int u = 0; u < NUM_MULDIV_UNITS; ++u) {
            auto& mu           = md[static_cast<size_t>(u)];
            uint8_t u_hart     = rob_hart(mu.rob_idx);
            bool u_flushed     = ((in.flush_hart >> u_hart) & 1u) != 0;
            bool u_br_squashed = br_squash_fire && (u_hart == in.br_resolve_hart) &&
                                 ((mu.bmask & ckpt_bit) != 0);
            bool u_kill_now    = u_flushed || u_br_squashed;
            bool u_clear_now   = br_clear_fire && (u_hart == in.br_resolve_hart);

            switch (mu.state) {
                case MdState::MD_IDLE: {
                    if (u == launch_u) {
                        uint8_t l_rob  = get_lane_rob(in.alu_rob_idx, MULDIV_LANE);
                        uint8_t l_hart = rob_hart(l_rob);
                        uint8_t bm     = get_lane_bmask(in.alu_bmask, MULDIV_LANE);
                        uint8_t xcm    = 0;
                        if (br_clear_fire && ((bm & ckpt_bit) != 0)) {
                            if (l_hart == in.br_resolve_hart) {
                                bm &= static_cast<uint8_t>(~ckpt_bit);
                                cov.hit("rv32m_fsm/bmask_clear_survived");
                            } else {
                                xcm |= ckpt_bit;
                            }
                        }
                        mu.state        = MdState::MD_LAUNCH;
                        mu.seq_id       = in.seq_id;
                        mu.launch_cycle = in.cycle;
                        mu.funct3       = in.muldiv_funct3 & 0x7u;
                        mu.rs1          = in.alu_a[MULDIV_LANE];
                        mu.rs2          = in.alu_b[MULDIV_LANE];
                        mu.prd          = get_lane_prd(in.alu_prd, MULDIV_LANE);
                        mu.rd_we        = (in.alu_rd_we >> MULDIV_LANE) & 1u;
                        mu.rob_idx      = l_rob;
                        mu.bmask        = bm;
                        mu.xhart_clr_m  = xcm;
                        mu.killed       = false;
                        mu.result       = golden_rv32m(mu.funct3, mu.rs1, mu.rs2);
                        // Latency in MD_BUSY cycles until rv32m_valid==1:
                        //   MUL* (0..3) or div-by-0: 1 cycle in MD_BUSY (SKID at launch+3)
                        //   DIV/REM* (rs2 != 0)    : 18 cycles in MD_BUSY (SKID at launch+20)
                        bool is_div = (mu.funct3 >= MD_DIV);
                        mu.busy_rem = (!is_div || mu.rs2 == 0u) ? 1 : 18;

                        cov.hit(std::string("rv32m_op/") + md_f3_name(mu.funct3));
                        cov.hit("rv32m_unit/alloc_u" + std::to_string(u));
                        if (is_div && mu.rs2 == 0u) cov.hit("rv32m_corner/div_by_zero");
                        if (is_div && mu.rs1 == 0x80000000u && mu.rs2 == 0xFFFFFFFFu) {
                            cov.hit("rv32m_corner/int_min_div_neg1");
                        }
                        notes.push_back("MD_LAUNCH u" + std::to_string(u) + "(H" + std::to_string(l_hart) +
                                        ")=" + md_f3_name(mu.funct3));
                        res.had_event = true;
                    }
                    break;
                }
                case MdState::MD_LAUNCH: {
                    if (u_kill_now || mu.killed) {
                        if (u_br_squashed && ((mu.xhart_clr_m & ckpt_bit) != 0)) {
                            cov.hit("smt/md_bmask_cross_hart_clear_isolated");
                        }
                        mu.state       = MdState::MD_IDLE;
                        mu.killed      = false;
                        mu.xhart_clr_m = 0;
                        cov.hit("rv32m_fsm/md_launch_killed");
                        notes.push_back("MD_KILL_L u" + std::to_string(u));
                        res.had_event = true;
                    } else {
                        if (br_clear_fire && ((mu.bmask & ckpt_bit) != 0)) {
                            if (u_clear_now) {
                                mu.bmask &= static_cast<uint8_t>(~ckpt_bit);
                                cov.hit("rv32m_fsm/bmask_clear_survived");
                            } else {
                                mu.xhart_clr_m |= ckpt_bit;
                            }
                        }
                        mu.state = MdState::MD_BUSY;
                    }
                    break;
                }
                case MdState::MD_BUSY: {
                    bool will_kill = mu.killed || u_kill_now;
                    if (u_kill_now && !mu.killed) {
                        cov.hit("rv32m_fsm/md_busy_killed");
                        if (u_br_squashed && ((mu.xhart_clr_m & ckpt_bit) != 0)) {
                            cov.hit("smt/md_bmask_cross_hart_clear_isolated");
                        }
                        int sib = 1 - u;
                        if (pre_state[static_cast<size_t>(sib)] != MdState::MD_IDLE &&
                            pre_hart[static_cast<size_t>(sib)] != u_hart &&
                            !pre_kill[static_cast<size_t>(sib)]) {
                            cov.hit("smt/md_busy_cross_hart_kill_isolation");
                        }
                        notes.push_back("MD_KILL_B u" + std::to_string(u));
                        res.had_event = true;
                    }
                    if (br_clear_fire && ((mu.bmask & ckpt_bit) != 0)) {
                        if (u_clear_now) {
                            mu.bmask &= static_cast<uint8_t>(~ckpt_bit);
                            cov.hit("rv32m_fsm/bmask_clear_survived");
                        } else {
                            mu.xhart_clr_m |= ckpt_bit;
                        }
                    }
                    if (mu.busy_rem <= 1) {
                        // rv32m_valid[u] == 1 on this cycle!
                        if (will_kill) {
                            mu.state       = MdState::MD_IDLE;
                            mu.killed      = false;
                            mu.xhart_clr_m = 0;
                            notes.push_back("MD_DROP u" + std::to_string(u));
                            res.had_event = true;
                        } else {
                            mu.state = MdState::MD_SKID;
                        }
                    } else {
                        mu.busy_rem--;
                        if (will_kill) mu.killed = true;
                    }
                    break;
                }
                case MdState::MD_SKID: {
                    if (u == skid_grant_u || u_kill_now || mu.killed) {
                        if (u_br_squashed && ((mu.xhart_clr_m & ckpt_bit) != 0)) {
                            cov.hit("smt/md_bmask_cross_hart_clear_isolated");
                        }
                        mu.state       = MdState::MD_IDLE;
                        mu.killed      = false;
                        mu.xhart_clr_m = 0;
                    } else if (br_clear_fire && ((mu.bmask & ckpt_bit) != 0)) {
                        if (u_clear_now) {
                            mu.bmask &= static_cast<uint8_t>(~ckpt_bit);
                            cov.hit("rv32m_fsm/bmask_clear_survived");
                        } else {
                            mu.xhart_clr_m |= ckpt_bit;
                        }
                    }
                    break;
                }
            }
        }

        // Format concise event/verdict string for trace
        std::ostringstream ev;
        for (size_t i = 0; i < notes.size(); ++i) {
            if (i > 0) ev << " | ";
            ev << notes[i];
        }
        if (!errs.empty()) {
            if (!notes.empty()) ev << " | ";
            ev << "FAIL [";
            for (size_t i = 0; i < errs.size(); ++i) {
                if (i > 0) ev << "; ";
                ev << errs[i];
            }
            ev << "]";
        } else if (res.had_event) {
            if (!notes.empty()) ev << " -> ";
            ev << "PASS";
        } else if (in.seq_id != 0) {
            ev << "ISSUE";
        } else {
            ev << "IDLE";
        }
        res.event_str = ev.str();
        return res;
    }
};

// ----------------------------------------------------------------------------
// Trace Row Formatter (Exact Column Width Alignment)
// ----------------------------------------------------------------------------
std::string format_trace_cols(const INT_ExecCluster_InTx& in,
                              const INT_ExecCluster_OutTx& out) {
    std::ostringstream oss;
    // SeqID: 10 chars
    oss << dv::fmt_seq_id(in.seq_id, in.reset != 0) << "|";
    // FH: " 00 " (4 chars)
    oss << " " << fmt_bin(in.flush_hart, 2) << " |";
    // ALUV: " 1111 " (6 chars)
    oss << " " << fmt_bin(in.alu_valid, NUM_ALU_LANES) << " |";
    // BR: " JALR " (6 chars)
    std::string br_s = "  - ";
    if (!in.reset && ((in.alu_valid >> BRANCH_LANE) & 1u) && in.br_en) {
        if (in.br_is_jal)       br_s = " JAL";
        else if (in.br_is_jalr) br_s = "JALR";
        else {
            std::string bn = br_f3_name(in.br_funct3);
            if (bn.size() > 4) bn = bn.substr(0, 4);
            br_s = std::string(4 - bn.size(), ' ') + bn;
        }
    }
    oss << " " << br_s << " |";
    // MDFree: "  11(2) " (8 chars)
    oss << "  " << fmt_bin(out.muldiv_free, NUM_MULDIV_UNITS) << "("
        << static_cast<int>(out.muldiv_free_cnt) << ") |";
    // MD_In: " MULHSU " (8 chars)
    std::string mdi = "   -  ";
    if (!in.reset && ((in.alu_valid >> MULDIV_LANE) & 1u) && in.muldiv_launch) {
        std::string mn = md_f3_name(in.muldiv_funct3);
        mdi = std::string(6 - mn.size(), ' ') + mn;
    }
    oss << " " << mdi << " |";
    // WB_ALU: " 1111 " (6 chars)
    oss << " " << fmt_bin(out.wb_alu_valid, NUM_ALU_LANES) << " |";
    // WB_BR: " T/M " (5 chars)
    std::string wbr = " - ";
    if (out.wb_br_valid) {
        if (out.wb_br_exc_valid)    wbr = "T/E";
        else if (out.wb_br_taken)   wbr = out.wb_br_mispred ? "T/M" : "T/H";
        else                        wbr = out.wb_br_mispred ? "N/M" : "N/H";
    }
    oss << " " << wbr << " |";
    // WB_MD: " 0x12345678 " (12 chars)
    if (out.wb_muldiv_valid) oss << " " << dv::fmt_hex32(out.wb_muldiv_data) << " |";
    else                     oss << "     -      |";
    return oss.str();
}

}  // namespace

// ============================================================================
// MAIN SIMULATION HARNESS
// ============================================================================
int main(int argc, char** argv) {
    auto opt = dv::parse_dv_cli(argc, argv, "../INT_ExecCluster.trace");
    dv::SimContext<VINT_ExecCluster_dv> sim(opt.vcd_trace, "INT_ExecCluster_waveform.vcd");

    INT_ExecCluster_Generator  gen;
    gen.generate(opt.seed, opt.len);

    INT_ExecCluster_Driver     drv;
    INT_ExecCluster_InMonitor  in_mon(sim.dut.get());
    INT_ExecCluster_OutMonitor out_mon(sim.dut.get());
    INT_ExecCluster_Checker    chk;
    dv::CycleTraceLogger       log;

    const std::string hdr =
        "   Cycle    |  SeqID   | FH | ALUV |  BR  | MDFree |  MD_In |WB_ALU|WB_BR|   WB_MD    | Event & Verdict";
    const std::string sep =
        "------------+----------+----+------+------+--------+--------+------+-----+------------+-----------------------------------------";
    if (!log.open(opt.trace_file_path, "INT_ExecCluster", opt.seed, hdr, sep, 128, 10)) {
        std::cerr << "[ERROR] Unable to open trace file: " << opt.trace_file_path << "\n";
        return 1;
    }

    while (gen.has_next()) {
        // 1. Driver drives current-cycle inputs on clk=0 (pre-posedge)
        const auto next_tx = gen.next();
        (void)drv.drive(sim.dut.get(), next_tx, sim.cycle);
        sim.tick_negedge_only();

        // 2. Strictly passive monitors observe settled pre-posedge DUT pins
        const auto sampled_in  = in_mon.sample(sim.cycle);
        const auto sampled_out = out_mon.sample(sim.cycle);

        // 3. Independent Checker verifies outputs & advances golden state
        const auto res = chk.check_and_step(sampled_in, sampled_out);

        // 4. Cycle-collapsed trace logging
        const bool is_reset_row = (sampled_in.reset != 0);
        const bool collapsible  = res.ok && (is_reset_row || (!res.had_event && sampled_in.seq_id == 0));
        const std::string ckey  = is_reset_row ? "RST" : ("IDL:" + fmt_bin(sampled_out.muldiv_free, NUM_MULDIV_UNITS));
        log.log_row(sim.cycle, collapsible, ckey, format_trace_cols(sampled_in, sampled_out), res.event_str);

        // 5. Rising clock edge latches inputs into DUT registers
        sim.tick_posedge_only();
    }

    const std::string cov_summary =
        "Cov=" + std::to_string(chk.cov.covered_bins()) + "/" + std::to_string(chk.cov.total_bins());
    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count, cov_summary);
    chk.cov.write_json(opt.cov_out_path, "INT_ExecCluster", opt.seed, sim.cycle,
                       chk.total_checked, chk.pass_count, chk.fail_count);

    dv::print_dv_summary(
        "INT_ExecCluster", opt.seed, sim.cycle,
        chk.total_checked, chk.pass_count, chk.fail_count,
        "verif/Execute/INT_ExecCluster/INT_ExecCluster.trace",
        {{"Functional Coverage", cov_summary + " bins"}});

    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}
