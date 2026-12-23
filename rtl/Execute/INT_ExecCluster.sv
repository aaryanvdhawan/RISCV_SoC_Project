`timescale 1ns/1ps
// ============================================================================
// INT_ExecCluster.sv — Integer Execution Cluster (4x General ALU + 2x RV32M)
// ============================================================================
// Stage 8 (EX) -> Stage 9 (WB) integer execution pool for the 4-wide, 10-stage
// Out-of-Order RV32IMFD core:
//   - 4x general ALU (`ALU0..ALU3`, reusing unmodified `rtl/Execute/ALU.sv`):
//       * All 4 lanes execute single-cycle integer ALU ops (ADD/SUB/AND/OR/XOR/
//         SLL/SRL/SRA/SLT/SLTU/LUI/AUIPC) into registered WB outputs (`wb_alu_*`).
//       * Lane 2 (`ALU2`) shares its issue port with the `2x RV32M` launch path
//         when `muldiv_launch == 1`.
//       * Lane 3 (`ALU3`) additionally resolves conditional branches (`BEQ`..`BGEU`)
//         and jumps (`JAL`/`JALR`), computing actual target, misaligned-target
//         exceptions (cause 0), link address (`pc + 4`), and mispredict detection.
//   - 2x `RV32M` multi-cycle multiply/divide units (reusing unmodified hardened
//     `rtl/Execute/RV32M.sv` leaf macros):
//       * Each unit has an independent OoO shim (`MD_IDLE -> MD_LAUNCH ->
//         MD_BUSY -> MD_SKID`) registering both inputs and outputs for 100 MHz
//         Sky130 macro timing closure, holding `funct3` stable, tracking branch
//         checkpoint masks (`bmask`) with `killed_q` drop-on-completion, and
//         feeding a 2->1 fixed-priority RV32M CDB writeback arbiter (`wb_muldiv_*`).
// ============================================================================

module INT_ExecCluster (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset
    input  logic [1:0]   flush_hart,          // Per-hart full pipeline flush (trap / replay / serial)

    // --- Branch Resolution & Speculative Squash Input ---
    input  logic         br_resolve_valid,    // High when a checkpointed branch resolves
    input  logic         br_resolve_hart,     // Hart ID of resolving branch [0..1]
    input  logic         br_resolve_mispred,  // 1=squash matching-hart in-flight ops, 0=clear bit
    input  logic [1:0]   br_resolve_ckpt_id,  // Resolving branch checkpoint ID [0..3]

    // --- 4-Wide Integer Issue Inputs (Stage 7 -> 8: RR -> EX; lane p at [p*W +: W]) ---
    input  logic [3:0]   alu_valid,           // Issue valid strobes for ports 0..3
    input  logic [19:0]  alu_op,              // 4 x 5-bit ALU.sv operation encodings
    input  logic [127:0] alu_a,               // 4 x 32-bit operand A (rs1 / pc / 0)
    input  logic [127:0] alu_b,               // 4 x 32-bit operand B (rs2 / imm)
    input  logic [27:0]  alu_prd,             // 4 x 7-bit destination physical register tags
    input  logic [3:0]   alu_rd_we,           // 4 x 1-bit destination write enables
    input  logic [23:0]  alu_rob_idx,         // 4 x 6-bit ROB indices
    input  logic [15:0]  alu_bmask,           // 4 x 4-bit speculative branch checkpoint masks

    // --- Branch/Jump Sideband Inputs (Qualified by alu_valid[3] && br_en) ---
    input  logic         br_en,               // High when port 3 executes a branch/jump instead of plain ALU
    input  logic         br_is_jal,           // High for JAL
    input  logic         br_is_jalr,          // High for JALR
    input  logic [2:0]   br_funct3,           // Branch funct3 (000=BEQ,001=BNE,100=BLT,101=BGE,110=BLTU,111=BGEU)
    input  logic [31:0]  br_pc,               // PC of the branch/jump instruction
    input  logic [31:0]  br_imm,              // Sign-extended branch/jump offset
    input  logic         br_pred_taken,       // Predicted branch direction from frontend
    input  logic [31:0]  br_pred_target,      // Predicted branch target from frontend
    input  logic [1:0]   br_ckpt_id,          // Branch checkpoint slot ID assigned by RenameUnit

    // --- RV32M Launch Sideband Inputs (Qualified by alu_valid[2] && muldiv_launch) ---
    input  logic         muldiv_launch,       // High when port 2 dispatches to a free RV32M unit (not ALU2)
    input  logic [2:0]   muldiv_funct3,       // RV32M funct3 (0..3=MUL*, 4..7=DIV/REM*)

    // --- RV32M Resource Availability Outputs (to IQ_INT) ---
    output logic [1:0]   muldiv_free,         // Per-unit free mask [1:0] for the 2 RV32M units
    output logic [2:0]   muldiv_free_cnt,     // Number of currently free RV32M units [0..2]

    // --- 4x Registered ALU Writeback Outputs (Stage 9: WB; lane p at [p*W +: W]) ---
    output logic [3:0]   wb_alu_valid,        // Completion strobes for ALU0..ALU3
    output logic [127:0] wb_alu_data,         // 4 x 32-bit ALU results (pc+4 on JAL/JALR)
    output logic [27:0]  wb_alu_prd,          // 4 x 7-bit destination physical register tags
    output logic [3:0]   wb_alu_rd_we,        // 4 x 1-bit PRF_INT write enables
    output logic [23:0]  wb_alu_rob_idx,      // 4 x 6-bit ROB indices

    // --- Registered Branch Resolution Outputs (from Port 3, Stage 9: WB) ---
    output logic         wb_br_valid,         // High when port 3 completed a branch/jump
    output logic         wb_br_taken,         // Actual branch outcome (1=taken, 0=not taken)
    output logic         wb_br_mispred,       // High when direction or taken target mismatched prediction
    output logic [31:0]  wb_br_target,        // Actual resolved next PC (target if taken, else pc+4)
    output logic [31:0]  wb_br_pc,            // PC of resolved branch/jump
    output logic [1:0]   wb_br_ckpt_id,       // Checkpoint ID of resolved branch/jump
    output logic         wb_br_exc_valid,     // High on misaligned taken branch/jump target (cause 0)
    output logic [31:0]  wb_br_exc_tval,      // Misaligned raw target address

    // --- RV32M Cluster Writeback Outputs (1-wide CDB arbiter from 2x RV32M, Stage 9: WB) ---
    output logic         wb_muldiv_valid,     // High when an RV32M unit retires a result on CDB
    output logic [31:0]  wb_muldiv_data,      // 32-bit multiply/divide/remainder result
    output logic [6:0]   wb_muldiv_prd,       // 7-bit destination physical register tag
    output logic         wb_muldiv_rd_we,     // PRF_INT write enable
    output logic [5:0]   wb_muldiv_rob_idx    // 6-bit ROB index
);

    wire       br_mispred_fire = br_resolve_valid && br_resolve_mispred;
    wire       br_clear_fire   = br_resolve_valid && !br_resolve_mispred;
    wire [3:0] br_bit          = 4'b0001 << br_resolve_ckpt_id;

    // ------------------------------------------------------------------------
    // 1. 4x General ALU Pool (Unmodified rtl/Execute/ALU.sv Leaf Units)
    // ------------------------------------------------------------------------
    logic [31:0] alu_res_c       [0:3];
    logic        alu_lt_s_c      [0:3];
    logic        alu_lt_u_c      [0:3];
    logic        alu_zero_c      [0:3];

    genvar g_a;
    generate
        for (g_a = 0; g_a < 4; g_a++) begin : gen_alu
            ALU #(.WIDTH(32)) u_alu (
                .a          (alu_a[g_a*32 +: 32]),
                .b          (alu_b[g_a*32 +: 32]),
                .alu_op     (alu_op[g_a*5 +: 5]),
                .result     (alu_res_c[g_a]),
                .lt_signed  (alu_lt_s_c[g_a]),
                .lt_unsigned(alu_lt_u_c[g_a]),
                .zero       (alu_zero_c[g_a])
            );
        end
    endgenerate

    // Tie off comparator flags on ALU0..2 (only ALU3 resolves branches)
    logic _unused_alu_flags;
    assign _unused_alu_flags = &{1'b0,
                                 alu_lt_s_c[0], alu_lt_u_c[0], alu_zero_c[0],
                                 alu_lt_s_c[1], alu_lt_u_c[1], alu_zero_c[1],
                                 alu_lt_s_c[2], alu_lt_u_c[2], alu_zero_c[2]};

    // ------------------------------------------------------------------------
    // 2. Port 3 Branch / Jump Resolution Logic (Combinational in EX)
    // ------------------------------------------------------------------------
    logic br_cond_taken;
    always_comb begin
        case (br_funct3)
            3'b000:  br_cond_taken =  alu_zero_c[3]; // BEQ
            3'b001:  br_cond_taken = !alu_zero_c[3]; // BNE
            3'b100:  br_cond_taken =  alu_lt_s_c[3]; // BLT
            3'b101:  br_cond_taken = !alu_lt_s_c[3]; // BGE
            3'b110:  br_cond_taken =  alu_lt_u_c[3]; // BLTU
            3'b111:  br_cond_taken = !alu_lt_u_c[3]; // BGEU
            default: br_cond_taken = 1'b0;
        endcase
    end

    wire        br_is_jump     = br_is_jal || br_is_jalr;
    wire        br_act_taken   = br_is_jump || br_cond_taken;
    wire [31:0] br_pc_plus4    = br_pc + 32'd4;
    wire [31:0] br_jalr_raw    = (alu_a[3*32 +: 32] + br_imm) & 32'hFFFF_FFFE;
    wire [31:0] br_jal_raw     = br_pc + br_imm;
    wire [31:0] br_raw_target  = br_is_jalr ? br_jalr_raw : br_jal_raw;
    wire [31:0] br_act_target  = br_act_taken ? br_raw_target : br_pc_plus4;
    wire        br_misaligned  = br_act_taken && (br_raw_target[1:0] != 2'b00);
    wire        br_act_mispred = !br_misaligned &&
                                 ((br_act_taken != br_pred_taken) ||
                                  (br_act_taken && (br_act_target != br_pred_target)));

    // Per-lane EX flush, squash & fire check (hart ID encoded in alu_rob_idx[p*6 + 5])
    logic [3:0] alu_in_hart;
    logic [3:0] alu_in_flushed;
    logic [3:0] alu_in_squashed;
    logic [3:0] alu_lane_fire;
    always_comb begin
        for (int p = 0; p < 4; p++) begin
            alu_in_hart[p]     = alu_rob_idx[p*6 + 5];
            alu_in_flushed[p]  = flush_hart[alu_in_hart[p]];
            alu_in_squashed[p] = alu_in_flushed[p] ||
                                 (br_mispred_fire && (alu_in_hart[p] == br_resolve_hart) &&
                                  ((alu_bmask[p*4 +: 4] & br_bit) != 4'b0000));
            alu_lane_fire[p]   = alu_valid[p] && !alu_in_squashed[p] && !((p == 2) && muldiv_launch);
        end
    end

    // Registered EX -> WB Stage for 4x ALU & Port 3 Branch Unit
    always_ff @(posedge clk) begin
        if (reset) begin
            wb_alu_valid    <= 4'b0000;
            wb_alu_rd_we    <= 4'b0000;
            wb_br_valid     <= 1'b0;
            wb_br_taken     <= 1'b0;
            wb_br_mispred   <= 1'b0;
            wb_br_exc_valid <= 1'b0;
        end else begin
            for (int p = 0; p < 4; p++) begin
                wb_alu_valid[p] <= alu_lane_fire[p];
                wb_alu_rd_we[p] <= alu_lane_fire[p] ? alu_rd_we[p] : 1'b0;
            end

            wb_br_valid     <= alu_valid[3] && br_en && !alu_in_squashed[3];
            wb_br_taken     <= (alu_valid[3] && br_en && !alu_in_squashed[3]) ? br_act_taken   : 1'b0;
            wb_br_mispred   <= (alu_valid[3] && br_en && !alu_in_squashed[3]) ? br_act_mispred : 1'b0;
            wb_br_exc_valid <= (alu_valid[3] && br_en && !alu_in_squashed[3]) ? br_misaligned  : 1'b0;
        end
    end

    // Unreset EX -> WB Datapath Registers (gated by wb_alu_valid / wb_br_valid)
    always_ff @(posedge clk) begin
        if (!reset) begin
            for (int p = 0; p < 4; p++) begin
                if (alu_lane_fire[p]) begin
                    wb_alu_data[p*32 +: 32]   <= ((p == 3) && br_en && br_is_jump) ? br_pc_plus4 : alu_res_c[p];
                    wb_alu_prd[p*7 +: 7]      <= alu_prd[p*7 +: 7];
                    wb_alu_rob_idx[p*6 +: 6]  <= alu_rob_idx[p*6 +: 6];
                end
            end

            if (alu_valid[3] && br_en && !alu_in_squashed[3]) begin
                wb_br_target   <= br_act_target;
                wb_br_pc       <= br_pc;
                wb_br_ckpt_id  <= br_ckpt_id;
                wb_br_exc_tval <= br_misaligned ? br_raw_target : 32'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // 3. 2x RV32M Multi-Cycle Pool (Unmodified rtl/Execute/RV32M.sv Leaf Macros)
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        MD_IDLE   = 2'b00,
        MD_LAUNCH = 2'b01,
        MD_BUSY   = 2'b10,
        MD_SKID   = 2'b11
    } md_state_t;

    md_state_t   md_state_q   [0:1];
    logic        md_killed_q  [0:1];
    logic [3:0]  md_bmask_q   [0:1];
    logic [2:0]  md_funct3_q  [0:1];
    logic [31:0] md_rs1_q     [0:1];
    logic [31:0] md_rs2_q     [0:1];
    logic [6:0]  md_prd_q     [0:1];
    logic        md_rd_we_q   [0:1];
    logic [5:0]  md_rob_idx_q [0:1];
    logic [31:0] md_res_q     [0:1];

    logic        rv32m_start  [0:1];
    logic [31:0] rv32m_res    [0:1];
    logic        rv32m_busy   [0:1];
    logic        rv32m_valid  [0:1];

    // Tie off unused rv32m_busy (shim tracks completion via rv32m_valid)
    logic _unused_md_busy;
    assign _unused_md_busy = &{1'b0, rv32m_busy[0], rv32m_busy[1]};

    genvar g_m;
    generate
        for (g_m = 0; g_m < 2; g_m++) begin : gen_rv32m
            RV32M u_rv32m (
                .clk    (clk),
                .reset  (reset),
                .start  (rv32m_start[g_m]),
                .funct3 (md_funct3_q[g_m]),
                .rs1    (md_rs1_q[g_m]),
                .rs2    (md_rs2_q[g_m]),
                .result (rv32m_res[g_m]),
                .busy   (rv32m_busy[g_m]),
                .valid  (rv32m_valid[g_m])
            );
        end
    endgenerate

    // Free mask, launch unit selection, per-unit hart-qualified squash, and 2->1 CDB skid arbiter
    logic [1:0] md_flushed;
    logic [1:0] md_squashed;
    logic [1:0] md_br_clr;
    logic [1:0] md_launch_sel;
    logic [1:0] md_skid_req;
    logic [1:0] md_skid_grant;

    wire md_in_fire = alu_valid[2] && muldiv_launch && !alu_in_squashed[2];

    always_comb begin
        logic found_free;
        logic found_grant;

        found_free    = 1'b0;
        found_grant   = 1'b0;
        md_launch_sel = 2'b00;
        md_skid_grant = 2'b00;

        for (int u = 0; u < 2; u++) begin
            muldiv_free[u] = (md_state_q[u] == MD_IDLE);
            md_flushed[u]  = flush_hart[md_rob_idx_q[u][5]];
            md_squashed[u] = md_flushed[u] ||
                             (br_mispred_fire && (md_rob_idx_q[u][5] == br_resolve_hart) &&
                              ((md_bmask_q[u] & br_bit) != 4'b0000));
            md_br_clr[u]   = br_clear_fire && (md_rob_idx_q[u][5] == br_resolve_hart);

            // Launch into lowest-indexed free RV32M unit
            if (md_in_fire && muldiv_free[u] && !found_free) begin
                md_launch_sel[u] = 1'b1;
                found_free       = 1'b1;
            end

            // Suppress RV32M start pulse if flushed/squashed during MD_LAUNCH
            rv32m_start[u] = (md_state_q[u] == MD_LAUNCH) &&
                             !md_killed_q[u] && !md_squashed[u];

            // Fixed-priority 2->1 CDB arbiter over valid unsquashed MD_SKID entries
            md_skid_req[u] = (md_state_q[u] == MD_SKID) &&
                             !md_killed_q[u] && !md_squashed[u];
            if (md_skid_req[u] && !found_grant) begin
                md_skid_grant[u] = 1'b1;
                found_grant      = 1'b1;
            end
        end
    end

    assign muldiv_free_cnt = {2'b00, muldiv_free[0]} + {2'b00, muldiv_free[1]};

    // Drive RV32M CDB writeback outputs from granted MD_SKID register
    always_comb begin
        wb_muldiv_valid   = 1'b0;
        wb_muldiv_data    = 32'b0;
        wb_muldiv_prd     = 7'd0;
        wb_muldiv_rd_we   = 1'b0;
        wb_muldiv_rob_idx = 6'd0;

        for (int u = 0; u < 2; u++) begin
            if (md_skid_grant[u]) begin
                wb_muldiv_valid   = 1'b1;
                wb_muldiv_data    = md_res_q[u];
                wb_muldiv_prd     = md_prd_q[u];
                wb_muldiv_rd_we   = md_rd_we_q[u];
                wb_muldiv_rob_idx = md_rob_idx_q[u];
            end
        end
    end

    // Per-unit RV32M OoO Shim FSM & Sideband Registers
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int u = 0; u < 2; u++) begin
                md_state_q[u]  <= MD_IDLE;
                md_killed_q[u] <= 1'b0;
                md_bmask_q[u]  <= 4'b0000;
            end
        end else begin
            for (int u = 0; u < 2; u++) begin
                case (md_state_q[u])
                    MD_IDLE: begin
                        if (md_launch_sel[u]) begin
                            md_state_q[u]  <= MD_LAUNCH;
                            md_killed_q[u] <= 1'b0;
                            md_bmask_q[u]  <= (br_clear_fire && (alu_in_hart[2] == br_resolve_hart))
                                              ? (alu_bmask[2*4 +: 4] & ~br_bit)
                                              : alu_bmask[2*4 +: 4];
                        end
                    end

                    MD_LAUNCH: begin
                        if (md_squashed[u] || md_killed_q[u]) begin
                            // Start pulse was gated off; immediately reclaim unit
                            md_state_q[u]  <= MD_IDLE;
                            md_killed_q[u] <= 1'b0;
                        end else begin
                            if (md_br_clr[u]) begin
                                md_bmask_q[u] <= md_bmask_q[u] & ~br_bit;
                            end
                            if (rv32m_valid[u]) begin
                                md_state_q[u] <= MD_SKID;
                            end else begin
                                md_state_q[u] <= MD_BUSY;
                            end
                        end
                    end

                    MD_BUSY: begin
                        if (md_squashed[u]) begin
                            if (rv32m_valid[u]) begin
                                md_state_q[u]  <= MD_IDLE;
                                md_killed_q[u] <= 1'b0;
                            end else begin
                                md_killed_q[u] <= 1'b1;
                            end
                        end else begin
                            if (md_br_clr[u]) begin
                                md_bmask_q[u] <= md_bmask_q[u] & ~br_bit;
                            end
                            if (rv32m_valid[u]) begin
                                if (md_killed_q[u]) begin
                                    md_state_q[u]  <= MD_IDLE;
                                    md_killed_q[u] <= 1'b0;
                                end else begin
                                    md_state_q[u] <= MD_SKID;
                                end
                            end
                        end
                    end

                    MD_SKID: begin
                        if (md_squashed[u] || md_killed_q[u] || md_skid_grant[u]) begin
                            md_state_q[u]  <= MD_IDLE;
                            md_killed_q[u] <= 1'b0;
                        end else if (md_br_clr[u]) begin
                            md_bmask_q[u] <= md_bmask_q[u] & ~br_bit;
                        end
                    end

                    default: begin
                        md_state_q[u]  <= MD_IDLE;
                        md_killed_q[u] <= 1'b0;
                    end
                endcase
            end
        end
    end

    // Unreset RV32M Operand / Sideband / Result Storage
    always_ff @(posedge clk) begin
        if (!reset) begin
            for (int u = 0; u < 2; u++) begin
                if (md_state_q[u] == MD_IDLE && md_launch_sel[u]) begin
                    md_funct3_q[u]  <= muldiv_funct3;
                    md_rs1_q[u]     <= alu_a[2*32 +: 32];
                    md_rs2_q[u]     <= alu_b[2*32 +: 32];
                    md_prd_q[u]     <= alu_prd[2*7 +: 7];
                    md_rd_we_q[u]   <= alu_rd_we[2];
                    md_rob_idx_q[u] <= alu_rob_idx[2*6 +: 6];
                end else if ((md_state_q[u] == MD_LAUNCH || md_state_q[u] == MD_BUSY) && rv32m_valid[u]) begin
                    md_res_q[u]     <= rv32m_res[u];
                end
            end
        end
    end

endmodule
