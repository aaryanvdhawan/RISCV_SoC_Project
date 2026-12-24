`timescale 1ns/1ps
// ============================================================================
// FP_ExecCluster.sv — Decomposed Out-of-Order FP Execution Cluster
//                     (3x ACU_Core + 2x FMA_Core + 2x DIV_SQRT_Core)
// ============================================================================
// Replaces the serial `FPU.sv` wrapper for the 4-wide, 10-stage Out-of-Order
// RV32IMFD core, enabling all 7 multi-cycle FP subcores to execute concurrently
// behind an asymmetric 2-wide FP issue port:
//   - Port 0 (3R full port): launches FMA/FMUL -> FMA_Core[0..1],
//     FDIV/FSQRT -> DIV_SQRT_Core[0..1], or ACU ops -> ACU_Core[0..2].
//   - Port 1 (2R port, no opC): launches FDIV/FSQRT -> DIV_SQRT_Core[0..1]
//     or ACU ops -> ACU_Core[0..2] (can launch a second ACU or DIV_SQRT in the
//     exact same cycle as Port 0 when >= 2 subcores of that class are free).
//   - Reuses unmodified hardened leaf macros `ACU_Core`, `FMA_Core`, and
//     `DIV_SQRT_Core`, wrapping each with an independent OoO shim
//     (`FP_IDLE -> FP_LAUNCH -> FP_BUSY -> FP_SKID`), unpacked operand/control
//     input registers, `bmask[3:0]` + `killed_q` drop-on-completion squash,
//     and a 2-wide FP CDB writeback arbiter (`DIV_SQRT[0..1] > FMA[0..1] >
//     ACU[0..2]`).
// ============================================================================

module FP_ExecCluster
    import fp_pkg::*;
(
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset
    input  logic [1:0]   flush_hart,          // Per-hart full pipeline flush (trap / replay / serial)
    input  logic [5:0]   frm_in_h,            // 2 x 3-bit dynamic rounding modes {frm_h1, frm_h0}

    // --- Branch Resolution & Speculative Squash Input ---
    input  logic         br_resolve_valid,    // High when a checkpointed branch resolves
    input  logic         br_resolve_hart,     // Hart ID of resolving branch [0..1]
    input  logic         br_resolve_mispred,  // 1=squash matching-hart in-flight ops, 0=clear bit
    input  logic [1:0]   br_resolve_ckpt_id,  // Resolving branch checkpoint ID [0..3]

    // --- Asymmetric FP Issue Port 0 (3R: FMA / FMUL / ACU / DIV_SQRT) ---
    input  logic         p0_valid,            // Port 0 issue valid strobe
    input  logic [4:0]   p0_fpu_ctrl,         // FPUCtrl encoding (fp_pkg::FPU_*)
    input  logic [2:0]   p0_funct3,           // Instruction funct3 / static rm (3'b111=dynamic frm_in)
    input  logic         p0_fmt,              // 0=Single, 1=Double (dst fmt for FCVT.S.D/D.S)
    input  logic         p0_rs2_subop,        // rs2[0]: 0=signed/S-src, 1=unsigned/D-src
    input  logic [63:0]  p0_opA,              // 64-bit FP operand A (NaN-boxed for Single)
    input  logic [63:0]  p0_opB,              // 64-bit FP operand B
    input  logic [63:0]  p0_opC,              // 64-bit FP operand C (FMA addend)
    input  logic [31:0]  p0_rs1_int,          // 32-bit integer operand (FCVT.S/D.W(U), FMV.W.X)
    input  logic [6:0]   p0_prd,              // Destination physical tag (7b INT or zero-ext 6b FP)
    input  logic         p0_rd_we,            // Destination register write enable
    input  logic         p0_rd_is_int,        // 1 if result writes PRF_INT (FCMP/FCVT.W/FMV.X.W/FCLASS)
    input  logic [5:0]   p0_rob_idx,          // 6-bit ROB index
    input  logic [3:0]   p0_bmask,            // 4-bit speculative branch checkpoint mask

    // --- Asymmetric FP Issue Port 1 (2R: ACU / DIV_SQRT, no opC) ---
    input  logic         p1_valid,            // Port 1 issue valid strobe
    input  logic [4:0]   p1_fpu_ctrl,         // FPUCtrl encoding (ACU or FDIV/FSQRT only)
    input  logic [2:0]   p1_funct3,           // Instruction funct3 / static rm (3'b111=dynamic frm_in)
    input  logic         p1_fmt,              // 0=Single, 1=Double (dst fmt for FCVT.S.D/D.S)
    input  logic         p1_rs2_subop,        // rs2[0]: 0=signed/S-src, 1=unsigned/D-src
    input  logic [63:0]  p1_opA,              // 64-bit FP operand A (NaN-boxed for Single)
    input  logic [63:0]  p1_opB,              // 64-bit FP operand B
    input  logic [31:0]  p1_rs1_int,          // 32-bit integer operand (FCVT.S/D.W(U), FMV.W.X)
    input  logic [6:0]   p1_prd,              // Destination physical tag (7b INT or zero-ext 6b FP)
    input  logic         p1_rd_we,            // Destination register write enable
    input  logic         p1_rd_is_int,        // 1 if result writes PRF_INT
    input  logic [5:0]   p1_rob_idx,          // 6-bit ROB index
    input  logic [3:0]   p1_bmask,            // 4-bit speculative branch checkpoint mask

    // --- Subcore Resource Availability Outputs (to IQ_FP) ---
    output logic [6:0]   subcore_free,        // Free bitmask {div_free[1:0], fma_free[1:0], acu_free[2:0]}
    output logic [2:0]   acu_free_cnt,        // Free ACU_Core count [0..3]
    output logic [2:0]   fma_free_cnt,        // Free FMA_Core count [0..2]
    output logic [2:0]   div_free_cnt,        // Free DIV_SQRT_Core count [0..2]

    // --- 2-Wide FP CDB Writeback Outputs (Stage 9: WB; port c at [c*W +: W]) ---
    output logic [1:0]   wb_fp_valid,         // Completion strobes for FP CDB ports 0..1
    output logic [127:0] wb_fp_data,          // 2 x 64-bit results (low 32b used when rd_is_int=1)
    output logic [9:0]   wb_fp_fflags,        // 2 x 5-bit IEEE-754 flags {NV,DZ,OF,UF,NX}
    output logic [13:0]  wb_fp_prd,           // 2 x 7-bit destination physical register tags
    output logic [1:0]   wb_fp_rd_we,         // 2 x 1-bit destination register write enables
    output logic [1:0]   wb_fp_rd_is_int,     // 2 x 1-bit destination domain (1=PRF_INT, 0=PRF_FP)
    output logic [11:0]  wb_fp_rob_idx        // 2 x 6-bit ROB indices
);

    // Subcore slot indexing for unified 7->2 CDB arbiter (priority: DIV > FMA > ACU)
    //   Slot 0..1: DIV_SQRT_Core[0..1]
    //   Slot 2..3: FMA_Core[0..1]
    //   Slot 4..6: ACU_Core[0..2]
    localparam int NUM_ACU = 3;
    localparam int NUM_FMA = 2;
    localparam int NUM_DIV = 2;
    localparam int NUM_SUB = 7;

    typedef enum logic [1:0] {
        FP_IDLE   = 2'b00,
        FP_LAUNCH = 2'b01,
        FP_BUSY   = 2'b10,
        FP_SKID   = 2'b11
    } fp_state_t;

    wire       br_mispred_fire = br_resolve_valid && br_resolve_mispred;
    wire       br_clear_fire   = br_resolve_valid && !br_resolve_mispred;
    wire [3:0] br_bit          = 4'b0001 << br_resolve_ckpt_id;

    // ------------------------------------------------------------------------
    // 1. Input Classification, Unpacking & Per-Hart Dynamic RM Resolution
    // ------------------------------------------------------------------------
    wire p0_hart        = p0_rob_idx[5];
    wire p1_hart        = p1_rob_idx[5];
    wire p0_in_squashed = flush_hart[p0_hart] ||
                          (br_mispred_fire && (p0_hart == br_resolve_hart) && ((p0_bmask & br_bit) != 4'b0000));
    wire p1_in_squashed = flush_hart[p1_hart] ||
                          (br_mispred_fire && (p1_hart == br_resolve_hart) && ((p1_bmask & br_bit) != 4'b0000));

    wire p0_fire    = p0_valid && !p0_in_squashed && (p0_fpu_ctrl != FPU_INVALID);
    wire p1_fire    = p1_valid && !p1_in_squashed && (p1_fpu_ctrl != FPU_INVALID);

    wire p0_is_fma  = p0_fire && ((p0_fpu_ctrl == FPU_FMUL) || (p0_fpu_ctrl[4:2] == 3'b100));
    wire p0_is_div  = p0_fire && ((p0_fpu_ctrl == FPU_FDIV) || (p0_fpu_ctrl == FPU_FSQRT));
    wire p0_is_acu  = p0_fire && !p0_is_fma && !p0_is_div;

    wire p1_is_fma  = p1_fire && ((p1_fpu_ctrl == FPU_FMUL) || (p1_fpu_ctrl[4:2] == 3'b100));
    wire p1_is_div  = p1_fire && ((p1_fpu_ctrl == FPU_FDIV) || (p1_fpu_ctrl == FPU_FSQRT));
    wire p1_is_acu  = p1_fire && !p1_is_fma && !p1_is_div;

    // Unpack Port 0 & Port 1 operands identically to FPU.sv
    wire      p0_src_fmt = (p0_fpu_ctrl == FPU_FCVT_SD) ? p0_rs2_subop : p0_fmt;
    wire      p1_src_fmt = (p1_fpu_ctrl == FPU_FCVT_SD) ? p1_rs2_subop : p1_fmt;
    fp_data_t p0_opA_u, p0_opB_u, p0_opC_u;
    fp_data_t p1_opA_u, p1_opB_u;
    assign p0_opA_u = unpack_fp(p0_opA, p0_src_fmt);
    assign p0_opB_u = unpack_fp(p0_opB, p0_fmt);
    assign p0_opC_u = unpack_fp(p0_opC, p0_fmt);
    assign p1_opA_u = unpack_fp(p1_opA, p1_src_fmt);
    assign p1_opB_u = unpack_fp(p1_opB, p1_fmt);

    wire [2:0] p0_frm    = p0_hart ? frm_in_h[5:3] : frm_in_h[2:0];
    wire [2:0] p1_frm    = p1_hart ? frm_in_h[5:3] : frm_in_h[2:0];
    wire [2:0] p0_rm_eff = (p0_funct3 == 3'b111) ? p0_frm : p0_funct3;
    wire [2:0] p1_rm_eff = (p1_funct3 == 3'b111) ? p1_frm : p1_funct3;

    // ------------------------------------------------------------------------
    // 2. Unified Per-Subcore OoO Shim Control & Skid Storage (Slots 0..6)
    // ------------------------------------------------------------------------
    fp_state_t   sub_state_q     [0:NUM_SUB-1];
    logic        sub_killed_q    [0:NUM_SUB-1];
    logic [3:0]  sub_bmask_q     [0:NUM_SUB-1];
    logic [6:0]  sub_prd_q       [0:NUM_SUB-1];
    logic        sub_rd_we_q     [0:NUM_SUB-1];
    logic        sub_rd_is_int_q [0:NUM_SUB-1];
    logic [5:0]  sub_rob_idx_q   [0:NUM_SUB-1];
    logic [63:0] sub_res_q       [0:NUM_SUB-1];
    logic [4:0]  sub_fflags_q    [0:NUM_SUB-1];

    // Subcore operand/control registers
    // DIV_SQRT_Core[0..1] (Slots 0..1)
    fp_data_t    div_opA_q   [0:NUM_DIV-1];
    fp_data_t    div_opB_q   [0:NUM_DIV-1];
    logic [4:0]  div_ctrl_q  [0:NUM_DIV-1];
    logic [2:0]  div_rm_q    [0:NUM_DIV-1];
    logic        div_fmt_q   [0:NUM_DIV-1];

    // FMA_Core[0..1] (Slots 2..3)
    fp_data_t    fma_opA_q   [0:NUM_FMA-1];
    fp_data_t    fma_opB_q   [0:NUM_FMA-1];
    fp_data_t    fma_opC_q   [0:NUM_FMA-1];
    logic [4:0]  fma_ctrl_q  [0:NUM_FMA-1];
    logic [2:0]  fma_rm_q    [0:NUM_FMA-1];
    logic        fma_fmt_q   [0:NUM_FMA-1];

    // ACU_Core[0..2] (Slots 4..6)
    fp_data_t    acu_opA_q       [0:NUM_ACU-1];
    fp_data_t    acu_opB_q       [0:NUM_ACU-1];
    logic [31:0] acu_raw_a_lo_q  [0:NUM_ACU-1];
    logic [31:0] acu_rs1_int_q   [0:NUM_ACU-1];
    logic [4:0]  acu_ctrl_q      [0:NUM_ACU-1];
    logic [2:0]  acu_funct3_q    [0:NUM_ACU-1];
    logic [2:0]  acu_rm_q        [0:NUM_ACU-1];
    logic        acu_fmt_q       [0:NUM_ACU-1];
    logic        acu_rs2_subop_q [0:NUM_ACU-1];

    // Subcore start/done/result/fflags wires (indexed by unified slot 0..6)
    logic        sub_start  [0:NUM_SUB-1];
    logic        sub_done   [0:NUM_SUB-1];
    logic [63:0] sub_res    [0:NUM_SUB-1];
    logic [4:0]  sub_fflags [0:NUM_SUB-1];

    // ------------------------------------------------------------------------
    // 3. Leaf Hardened Macro Instances (2x DIV_SQRT, 2x FMA, 3x ACU)
    // ------------------------------------------------------------------------
    genvar g_d, g_f, g_a;
    generate
        for (g_d = 0; g_d < NUM_DIV; g_d++) begin : gen_div
            DIV_SQRT_Core u_div_core (
                .clk    (clk),
                .reset  (reset),
                .start  (sub_start[g_d]),
                .fmt    (div_fmt_q[g_d]),
                .opA    (div_opA_q[g_d]),
                .opB    (div_opB_q[g_d]),
                .FPUCtrl(div_ctrl_q[g_d]),
                .rm     (div_rm_q[g_d]),
                .result (sub_res[g_d]),
                .fflags (sub_fflags[g_d]),
                .done   (sub_done[g_d])
            );
        end

        for (g_f = 0; g_f < NUM_FMA; g_f++) begin : gen_fma
            FMA_Core u_fma_core (
                .clk    (clk),
                .reset  (reset),
                .start  (sub_start[2 + g_f]),
                .fmt    (fma_fmt_q[g_f]),
                .opA    (fma_opA_q[g_f]),
                .opB    (fma_opB_q[g_f]),
                .opC    (fma_opC_q[g_f]),
                .FPUCtrl(fma_ctrl_q[g_f]),
                .rm     (fma_rm_q[g_f]),
                .result (sub_res[2 + g_f]),
                .fflags (sub_fflags[2 + g_f]),
                .done   (sub_done[2 + g_f])
            );
        end

        for (g_a = 0; g_a < NUM_ACU; g_a++) begin : gen_acu
            ACU_Core u_acu_core (
                .clk      (clk),
                .reset    (reset),
                .start    (sub_start[4 + g_a]),
                .fmt      (acu_fmt_q[g_a]),
                .opA      (acu_opA_q[g_a]),
                .opB      (acu_opB_q[g_a]),
                .raw_a_lo (acu_raw_a_lo_q[g_a]),
                .rs1_int  (acu_rs1_int_q[g_a]),
                .FPUCtrl  (acu_ctrl_q[g_a]),
                .Funct3   (acu_funct3_q[g_a]),
                .rm       (acu_rm_q[g_a]),
                .rs2_subop(acu_rs2_subop_q[g_a]),
                .result   (sub_res[4 + g_a]),
                .fflags   (sub_fflags[4 + g_a]),
                .done     (sub_done[4 + g_a])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // 4. Subcore Free Masks, Dual-Port Launch Allocation & 7->2 CDB Arbiter
    // ------------------------------------------------------------------------
    logic [NUM_SUB-1:0] sub_free;
    logic [NUM_SUB-1:0] sub_flushed;
    logic [NUM_SUB-1:0] sub_squashed;
    logic [NUM_SUB-1:0] sub_br_clr;
    logic [NUM_SUB-1:0] launch_from_p0;
    logic [NUM_SUB-1:0] launch_from_p1;
    logic [NUM_SUB-1:0] skid_req;
    logic [NUM_SUB-1:0] skid_grant_c0;
    logic [NUM_SUB-1:0] skid_grant_c1;

    always_comb begin
        logic f_p0_div, f_p0_fma, f_p0_acu;
        logic f_p1_div, f_p1_acu;
        logic f_g0, f_g1;

        f_p0_div       = 1'b0;
        f_p0_fma       = 1'b0;
        f_p0_acu       = 1'b0;
        f_p1_div       = 1'b0;
        f_p1_acu       = 1'b0;
        f_g0           = 1'b0;
        f_g1           = 1'b0;
        launch_from_p0 = '0;
        launch_from_p1 = '0;
        skid_grant_c0  = '0;
        skid_grant_c1  = '0;

        for (int s = 0; s < NUM_SUB; s++) begin
            sub_free[s]     = (sub_state_q[s] == FP_IDLE);
            sub_flushed[s]  = flush_hart[sub_rob_idx_q[s][5]];
            sub_squashed[s] = sub_flushed[s] ||
                              (br_mispred_fire && (sub_rob_idx_q[s][5] == br_resolve_hart) &&
                               ((sub_bmask_q[s] & br_bit) != 4'b0000));
            sub_br_clr[s]   = br_clear_fire && (sub_rob_idx_q[s][5] == br_resolve_hart);
            sub_start[s]    = (sub_state_q[s] == FP_LAUNCH) &&
                              !sub_killed_q[s] && !sub_squashed[s];
            skid_req[s]     = (sub_state_q[s] == FP_SKID) &&
                              !sub_killed_q[s] && !sub_squashed[s];
        end

        // --- Port 0 allocation (lowest free matching subcore) ---
        if (p0_is_div) begin
            for (int d = 0; d < NUM_DIV; d++) begin
                if (sub_free[d] && !f_p0_div) begin
                    launch_from_p0[d] = 1'b1;
                    f_p0_div          = 1'b1;
                end
            end
        end else if (p0_is_fma) begin
            for (int f = 0; f < NUM_FMA; f++) begin
                if (sub_free[2 + f] && !f_p0_fma) begin
                    launch_from_p0[2 + f] = 1'b1;
                    f_p0_fma              = 1'b1;
                end
            end
        end else if (p0_is_acu) begin
            for (int a = 0; a < NUM_ACU; a++) begin
                if (sub_free[4 + a] && !f_p0_acu) begin
                    launch_from_p0[4 + a] = 1'b1;
                    f_p0_acu              = 1'b1;
                end
            end
        end

        // --- Port 1 allocation (excludes any slot just claimed by Port 0) ---
        if (p1_is_div) begin
            for (int d = 0; d < NUM_DIV; d++) begin
                if (sub_free[d] && !launch_from_p0[d] && !f_p1_div) begin
                    launch_from_p1[d] = 1'b1;
                    f_p1_div          = 1'b1;
                end
            end
        end else if (p1_is_acu) begin
            for (int a = 0; a < NUM_ACU; a++) begin
                if (sub_free[4 + a] && !launch_from_p0[4 + a] && !f_p1_acu) begin
                    launch_from_p1[4 + a] = 1'b1;
                    f_p1_acu              = 1'b1;
                end
            end
        end

        // --- 7->2 Fixed-Priority CDB Arbiter (DIV[0..1] > FMA[0..1] > ACU[0..2]) ---
        // Port 1 grants FP-destination ops only so at most one FP->INT writeback
        // retires per cycle (via Port 0), saving one PRF_INT write port.
        for (int s = 0; s < NUM_SUB; s++) begin
            if (skid_req[s]) begin
                if (!f_g0) begin
                    skid_grant_c0[s] = 1'b1;
                    f_g0             = 1'b1;
                end else if (!f_g1 && !sub_rd_is_int_q[s]) begin
                    skid_grant_c1[s] = 1'b1;
                    f_g1             = 1'b1;
                end
            end
        end
    end

    // Export subcore free mask {div_free[1:0], fma_free[1:0], acu_free[2:0]} and counts
    assign subcore_free = {sub_free[1:0], sub_free[3:2], sub_free[6:4]};
    assign acu_free_cnt = {2'b00, sub_free[4]} + {2'b00, sub_free[5]} + {2'b00, sub_free[6]};
    assign fma_free_cnt = {2'b00, sub_free[2]} + {2'b00, sub_free[3]};
    assign div_free_cnt = {2'b00, sub_free[0]} + {2'b00, sub_free[1]};

    wire [NUM_SUB-1:0] skid_granted = skid_grant_c0 | skid_grant_c1;
    wire [NUM_SUB-1:0] launch_any   = launch_from_p0 | launch_from_p1;

    // Drive 2-wide FP CDB writeback outputs from granted FP_SKID registers
    always_comb begin
        wb_fp_valid     = 2'b00;
        wb_fp_data      = 128'b0;
        wb_fp_fflags    = 10'b0;
        wb_fp_prd       = 14'b0;
        wb_fp_rd_we     = 2'b00;
        wb_fp_rd_is_int = 2'b00;
        wb_fp_rob_idx   = 12'b0;

        for (int s = 0; s < NUM_SUB; s++) begin
            if (skid_grant_c0[s]) begin
                wb_fp_valid[0]        = 1'b1;
                wb_fp_data[63:0]      = sub_res_q[s];
                wb_fp_fflags[4:0]     = sub_fflags_q[s];
                wb_fp_prd[6:0]        = sub_prd_q[s];
                wb_fp_rd_we[0]        = sub_rd_we_q[s];
                wb_fp_rd_is_int[0]    = sub_rd_is_int_q[s];
                wb_fp_rob_idx[5:0]    = sub_rob_idx_q[s];
            end
            if (skid_grant_c1[s]) begin
                wb_fp_valid[1]        = 1'b1;
                wb_fp_data[127:64]    = sub_res_q[s];
                wb_fp_fflags[9:5]     = sub_fflags_q[s];
                wb_fp_prd[13:7]       = sub_prd_q[s];
                wb_fp_rd_we[1]        = sub_rd_we_q[s];
                wb_fp_rd_is_int[1]    = sub_rd_is_int_q[s];
                wb_fp_rob_idx[11:6]   = sub_rob_idx_q[s];
            end
        end
    end

    // ------------------------------------------------------------------------
    // 5. Per-Subcore OoO Shim FSMs (Control & Branch Mask Updates)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int s = 0; s < NUM_SUB; s++) begin
                sub_state_q[s]  <= FP_IDLE;
                sub_killed_q[s] <= 1'b0;
                sub_bmask_q[s]  <= 4'b0000;
            end
        end else begin
            for (int s = 0; s < NUM_SUB; s++) begin
                case (sub_state_q[s])
                    FP_IDLE: begin
                        if (launch_any[s]) begin
                            logic l_hart;
                            l_hart = launch_from_p0[s] ? p0_hart : p1_hart;
                            sub_state_q[s]  <= FP_LAUNCH;
                            sub_killed_q[s] <= 1'b0;
                            sub_bmask_q[s]  <= (br_clear_fire && (l_hart == br_resolve_hart))
                                               ? ((launch_from_p0[s] ? p0_bmask : p1_bmask) & ~br_bit)
                                               :  (launch_from_p0[s] ? p0_bmask : p1_bmask);
                        end
                    end

                    FP_LAUNCH: begin
                        if (sub_squashed[s] || sub_killed_q[s]) begin
                            // Start pulse was gated off; immediately reclaim subcore
                            sub_state_q[s]  <= FP_IDLE;
                            sub_killed_q[s] <= 1'b0;
                        end else begin
                            if (sub_br_clr[s]) begin
                                sub_bmask_q[s] <= sub_bmask_q[s] & ~br_bit;
                            end
                            // Support 1-cycle fast-path ACU ops that assert done combinationally on start
                            if (sub_done[s]) begin
                                sub_state_q[s] <= FP_SKID;
                            end else begin
                                sub_state_q[s] <= FP_BUSY;
                            end
                        end
                    end

                    FP_BUSY: begin
                        if (sub_squashed[s]) begin
                            if (sub_done[s]) begin
                                sub_state_q[s]  <= FP_IDLE;
                                sub_killed_q[s] <= 1'b0;
                            end else begin
                                sub_killed_q[s] <= 1'b1;
                            end
                        end else begin
                            if (sub_br_clr[s]) begin
                                sub_bmask_q[s] <= sub_bmask_q[s] & ~br_bit;
                            end
                            if (sub_done[s]) begin
                                if (sub_killed_q[s]) begin
                                    sub_state_q[s]  <= FP_IDLE;
                                    sub_killed_q[s] <= 1'b0;
                                end else begin
                                    sub_state_q[s] <= FP_SKID;
                                end
                            end
                        end
                    end

                    FP_SKID: begin
                        if (sub_squashed[s] || sub_killed_q[s] || skid_granted[s]) begin
                            sub_state_q[s]  <= FP_IDLE;
                            sub_killed_q[s] <= 1'b0;
                        end else if (sub_br_clr[s]) begin
                            sub_bmask_q[s] <= sub_bmask_q[s] & ~br_bit;
                        end
                    end

                    default: begin
                        sub_state_q[s]  <= FP_IDLE;
                        sub_killed_q[s] <= 1'b0;
                    end
                endcase
            end
        end
    end

    // ------------------------------------------------------------------------
    // 6. Unreset Wide Operand, Sideband & Skid Result Storage
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!reset) begin
            // Unified sideband and skid result capture across all 7 slots
            for (int s = 0; s < NUM_SUB; s++) begin
                if (sub_state_q[s] == FP_IDLE && launch_any[s]) begin
                    sub_prd_q[s]       <= launch_from_p0[s] ? p0_prd       : p1_prd;
                    sub_rd_we_q[s]     <= launch_from_p0[s] ? p0_rd_we     : p1_rd_we;
                    sub_rd_is_int_q[s] <= launch_from_p0[s] ? p0_rd_is_int : p1_rd_is_int;
                    sub_rob_idx_q[s]   <= launch_from_p0[s] ? p0_rob_idx   : p1_rob_idx;
                end else if ((sub_state_q[s] == FP_LAUNCH || sub_state_q[s] == FP_BUSY) && sub_done[s]) begin
                    sub_res_q[s]       <= sub_res[s];
                    sub_fflags_q[s]    <= sub_fflags[s];
                end
            end

            // DIV_SQRT_Core[0..1] operand latches (Port 0 or Port 1)
            for (int d = 0; d < NUM_DIV; d++) begin
                if (sub_state_q[d] == FP_IDLE && launch_any[d]) begin
                    div_opA_q[d]  <= launch_from_p0[d] ? p0_opA_u    : p1_opA_u;
                    div_opB_q[d]  <= launch_from_p0[d] ? p0_opB_u    : p1_opB_u;
                    div_ctrl_q[d] <= launch_from_p0[d] ? p0_fpu_ctrl : p1_fpu_ctrl;
                    div_rm_q[d]   <= launch_from_p0[d] ? p0_rm_eff   : p1_rm_eff;
                    div_fmt_q[d]  <= launch_from_p0[d] ? p0_fmt      : p1_fmt;
                end
            end

            // FMA_Core[0..1] operand latches (Port 0 only)
            for (int f = 0; f < NUM_FMA; f++) begin
                if (sub_state_q[2 + f] == FP_IDLE && launch_from_p0[2 + f]) begin
                    fma_opA_q[f]  <= p0_opA_u;
                    fma_opB_q[f]  <= p0_opB_u;
                    fma_opC_q[f]  <= p0_opC_u;
                    fma_ctrl_q[f] <= p0_fpu_ctrl;
                    fma_rm_q[f]   <= p0_rm_eff;
                    fma_fmt_q[f]  <= p0_fmt;
                end
            end

            // ACU_Core[0..2] operand latches (Port 0 or Port 1)
            for (int a = 0; a < NUM_ACU; a++) begin
                if (sub_state_q[4 + a] == FP_IDLE && launch_any[4 + a]) begin
                    acu_opA_q[a]       <= launch_from_p0[4 + a] ? p0_opA_u      : p1_opA_u;
                    acu_opB_q[a]       <= launch_from_p0[4 + a] ? p0_opB_u      : p1_opB_u;
                    acu_raw_a_lo_q[a]  <= launch_from_p0[4 + a] ? p0_opA[31:0]  : p1_opA[31:0];
                    acu_rs1_int_q[a]   <= launch_from_p0[4 + a] ? p0_rs1_int    : p1_rs1_int;
                    acu_ctrl_q[a]      <= launch_from_p0[4 + a] ? p0_fpu_ctrl   : p1_fpu_ctrl;
                    acu_funct3_q[a]    <= launch_from_p0[4 + a] ? p0_funct3     : p1_funct3;
                    acu_rm_q[a]        <= launch_from_p0[4 + a] ? p0_rm_eff     : p1_rm_eff;
                    acu_fmt_q[a]       <= launch_from_p0[4 + a] ? p0_fmt        : p1_fmt;
                    acu_rs2_subop_q[a] <= launch_from_p0[4 + a] ? p0_rs2_subop  : p1_rs2_subop;
                end
            end
        end
    end

endmodule
