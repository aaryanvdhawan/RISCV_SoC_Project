`timescale 1ns/1ps
// ============================================================================
// IssueQueue.sv — Parameterized 2-Way SMT Distributed Issue Queue (Stage 6: ISS)
// ============================================================================
// Reusable Merged-PRF Issue Queue instantiated across all three clusters of
// the 4-wide, 10-stage, 2-way SMT Out-of-Order RV32IMFD core:
//   - u_iq_int : DEPTH=20, DISPATCH_W=4, ISSUE_W=4 (4x ALU + 2x RV32M launch)
//   - u_iq_fp  : DEPTH=16, DISPATCH_W=2, ISSUE_W=2 (asymmetric 2-wide FP issue)
//   - u_iq_mem : DEPTH=12, DISPATCH_W=2, ISSUE_W=1 (1-wide LSU AGU issue)
//
// Phase 5 SMT Highlights:
//   - Every entry is tagged with `hart_q[i]` (matching `rob_idx_q[i][5]`).
//   - Per-hart full flush (`flush_hart[1:0]`) and hart-qualified branch
//     resolution/mispredict squash (`br_resolve_hart`) leave the sibling hart's
//     resident entries completely untouched in 1 cycle.
//   - Exposes per-hart occupancy (`iq_count_h0`, `iq_count_h1`) for ICOUNT.
//   - Preserves Phase 4.5 timing closure: registered `base_rdy`, disjoint
//     home-port parallel selection for ISSUE_W > 2, post-select squash/avail
//     gating, and decoupled `src*_rdy_q`/`bmask_q`/`age_q`.
// ============================================================================

module IssueQueue #(
    parameter int DEPTH      = 20, // Number of IQ entries (20=INT, 16=FP, 12=MEM)
    parameter int DISPATCH_W = 4,  // Max entries dispatched per cycle (4=INT, 2=FP/MEM)
    parameter int ISSUE_W    = 4,  // Max entries issued per cycle (4=INT, 2=FP, 1=MEM)
    parameter int NUM_WAKEUP = 9,  // Number of CDB wakeup broadcast ports
    parameter int TAG_W      = 7,  // Physical register tag width (7b INT / 7b FP)
    parameter int PAYLOAD_W  = 32  // Opaque micro-op control payload width per entry
) (
    input  logic                              clk,              // System clock
    input  logic                              reset,            // Synchronous active-high reset
    input  logic [1:0]                        flush_hart,       // Per-hart full pipeline flush (trap/replay/serial)

    // --- Branch Resolution & Speculative Squash (from EX) ---
    input  logic                              br_resolve_valid,   // High when a checkpointed branch resolves
    input  logic                              br_resolve_hart,    // Hart ID of resolving branch [0..1]
    input  logic                              br_resolve_mispred, // 1=squash matching-hart bmask[ckpt_id], 0=clear bit
    input  logic [1:0]                        br_resolve_ckpt_id, // Resolving branch checkpoint ID [0..3]

    // --- Execution Resource Availability Counts (4 classes x 3 bits [0..7]) ---
    input  logic [11:0]                       fu_avail_cnt,     // Saturating free unit count per FU class [0..3]

    // --- CDB Wakeup Broadcast Bus (NUM_WAKEUP ports; port w at [w*W +: W]) ---
    input  logic [NUM_WAKEUP-1:0]             wakeup_valid,     // High when CDB port w broadcasts a ready tag
    input  logic [NUM_WAKEUP-1:0]             wakeup_is_fp,     // Domain of CDB port w (1=FP, 0=INT)
    input  logic [NUM_WAKEUP*TAG_W-1:0]       wakeup_tag,       // Physical register tag broadcast on port w

    // --- Single-Hart Dispatch Interface (Stage 5: DISP; lane k at [k*W +: W]) ---
    input  logic                              disp_hart,        // Hart ID of current dispatch bundle [0..1]
    input  logic [DISPATCH_W-1:0]             disp_valid,       // Per-lane dispatch valid mask
    output logic                              disp_ready,       // High when IQ has >= DISPATCH_W free slots (registered)
    input  logic [DISPATCH_W*6-1:0]           disp_rob_idx,     // Assigned 6-bit global ROB index per lane
    input  logic [DISPATCH_W*TAG_W-1:0]       disp_prd,         // Destination physical register tag per lane
    input  logic [DISPATCH_W-1:0]             disp_rd_we,       // Destination write enable per lane
    input  logic [DISPATCH_W-1:0]             disp_rd_is_fp,    // Destination register domain (1=FP, 0=INT)
    input  logic [DISPATCH_W*TAG_W-1:0]       disp_src1_tag,    // Source 1 physical register tag
    input  logic [DISPATCH_W-1:0]             disp_src1_is_fp,  // Source 1 domain (1=FP, 0=INT)
    input  logic [DISPATCH_W-1:0]             disp_src1_rdy,    // Source 1 initial ready bit (1 if ready/unused)
    input  logic [DISPATCH_W*TAG_W-1:0]       disp_src2_tag,    // Source 2 physical register tag
    input  logic [DISPATCH_W-1:0]             disp_src2_is_fp,  // Source 2 domain (1=FP, 0=INT)
    input  logic [DISPATCH_W-1:0]             disp_src2_rdy,    // Source 2 initial ready bit (1 if ready/unused)
    input  logic [DISPATCH_W*TAG_W-1:0]       disp_src3_tag,    // Source 3 physical register tag (always FP)
    input  logic [DISPATCH_W-1:0]             disp_src3_rdy,    // Source 3 initial ready bit (1 if ready/unused)
    input  logic [DISPATCH_W*ISSUE_W-1:0]     disp_port_mask,   // Allowed issue port bitmask per lane
    input  logic [DISPATCH_W*2-1:0]           disp_fu_class,    // FU resource class [0..3] per lane
    input  logic [DISPATCH_W*4-1:0]           disp_bmask,       // 4-bit speculative branch checkpoint mask per lane
    input  logic [DISPATCH_W*PAYLOAD_W-1:0]   disp_payload,     // Opaque micro-op control payload per lane

    // --- Issue Output Interface (Stage 6 -> 7: ISS -> RR; port p at [p*W +: W]) ---
    output logic [ISSUE_W-1:0]                iss_valid,        // High when issue port p launches an op
    output logic [ISSUE_W*6-1:0]              iss_rob_idx,      // Issued op global ROB index per port
    output logic [ISSUE_W*TAG_W-1:0]          iss_prd,          // Issued op destination physical tag per port
    output logic [ISSUE_W-1:0]                iss_rd_we,        // Issued op destination write enable per port
    output logic [ISSUE_W-1:0]                iss_rd_is_fp,     // Issued op destination domain per port
    output logic [ISSUE_W*TAG_W-1:0]          iss_src1_tag,     // Issued op source 1 physical tag (to PRF_INT/FP)
    output logic [ISSUE_W-1:0]                iss_src1_is_fp,   // Issued op source 1 domain
    output logic [ISSUE_W*TAG_W-1:0]          iss_src2_tag,     // Issued op source 2 physical tag (to PRF_INT/FP)
    output logic [ISSUE_W-1:0]                iss_src2_is_fp,   // Issued op source 2 domain
    output logic [ISSUE_W*TAG_W-1:0]          iss_src3_tag,     // Issued op source 3 physical FP tag (to PRF_FP)
    output logic [ISSUE_W*2-1:0]              iss_fu_class,     // Issued op FU resource class [0..3]
    output logic [ISSUE_W*4-1:0]              iss_bmask,        // Issued op branch checkpoint mask (post-clear)
    output logic [ISSUE_W*PAYLOAD_W-1:0]      iss_payload,      // Issued op opaque control payload

    // --- Occupancy Status (Global & Per-Hart for ICOUNT) ---
    output logic [5:0]                        iq_count,         // Total valid IQ entries [0..DEPTH]
    output logic [5:0]                        iq_count_h0,      // Valid IQ entries belonging to Hart 0
    output logic [5:0]                        iq_count_h1,      // Valid IQ entries belonging to Hart 1
    output logic                              iq_empty,         // High when IQ has 0 valid entries
    output logic                              iq_full           // High when IQ has DEPTH valid entries
);

    localparam int IDX_W = $clog2(DEPTH);
    localparam logic [5:0] DEPTH_U6      = DEPTH[5:0];
    localparam logic [5:0] DISPATCH_U6   = DISPATCH_W[5:0];

    // ------------------------------------------------------------------------
    // 1. Entry Storage & Strict Age Matrix (`age_q[i][j]` = 1 iff i older than j)
    // ------------------------------------------------------------------------
    logic [DEPTH-1:0]     valid_q;
    logic [DEPTH-1:0]     hart_q;
    logic [DEPTH-1:0]     src1_rdy_q;
    logic [DEPTH-1:0]     src2_rdy_q;
    logic [DEPTH-1:0]     src3_rdy_q;
    logic [3:0]           bmask_q      [0:DEPTH-1];
    logic [DEPTH-1:0]     age_q        [0:DEPTH-1];

    // Unreset payload arrays (gated by valid_q)
    logic [5:0]           rob_idx_q    [0:DEPTH-1];
    logic [TAG_W-1:0]     prd_q        [0:DEPTH-1];
    logic                 rd_we_q      [0:DEPTH-1];
    logic                 rd_is_fp_q   [0:DEPTH-1];
    logic [TAG_W-1:0]     src1_tag_q   [0:DEPTH-1];
    logic                 src1_is_fp_q [0:DEPTH-1];
    logic [TAG_W-1:0]     src2_tag_q   [0:DEPTH-1];
    logic                 src2_is_fp_q [0:DEPTH-1];
    logic [TAG_W-1:0]     src3_tag_q   [0:DEPTH-1];
    logic [ISSUE_W-1:0]   port_mask_q  [0:DEPTH-1];
    logic [1:0]           fu_class_q   [0:DEPTH-1];
    logic [PAYLOAD_W-1:0] payload_q    [0:DEPTH-1];

    // ------------------------------------------------------------------------
    // 2. Global & Per-Hart Occupancy + Registered Dispatch Readiness
    // ------------------------------------------------------------------------
    logic [5:0] occ_cnt;
    logic [5:0] occ_h0;
    logic [5:0] occ_h1;
    always_comb begin
        occ_cnt = 6'd0;
        occ_h0  = 6'd0;
        occ_h1  = 6'd0;
        for (int i = 0; i < DEPTH; i++) begin
            occ_cnt = occ_cnt + {5'b0, valid_q[i]};
            occ_h0  = occ_h0  + {5'b0, (valid_q[i] && !hart_q[i])};
            occ_h1  = occ_h1  + {5'b0, (valid_q[i] &&  hart_q[i])};
        end
    end

    wire [5:0] free_cnt = DEPTH_U6 - occ_cnt;
    assign iq_count     = occ_cnt;
    assign iq_count_h0  = occ_h0;
    assign iq_count_h1  = occ_h1;
    assign iq_empty     = (occ_cnt == 6'd0);
    assign iq_full      = (occ_cnt == DEPTH_U6);
    assign disp_ready   = (free_cnt >= DISPATCH_U6);

    wire br_mispred_fire = br_resolve_valid && br_resolve_mispred;
    wire br_clear_fire   = br_resolve_valid && !br_resolve_mispred;
    wire [3:0] br_bit    = 4'b0001 << br_resolve_ckpt_id;

    // ------------------------------------------------------------------------
    // 3. Domain-Qualified Wakeup Tag Snoop & Per-Hart Kill Mask
    // ------------------------------------------------------------------------
    logic [TAG_W-1:0] wu_tag [0:NUM_WAKEUP-1];
    always_comb begin
        for (int w = 0; w < NUM_WAKEUP; w++) begin
            wu_tag[w] = wakeup_tag[w*TAG_W +: TAG_W];
        end
    end

    logic [DEPTH-1:0] src1_rdy_eff;
    logic [DEPTH-1:0] src2_rdy_eff;
    logic [DEPTH-1:0] src3_rdy_eff;
    logic [DEPTH-1:0] entry_squashed;
    logic [DEPTH-1:0] entry_flushed;
    logic [DEPTH-1:0] entry_kill;

    always_comb begin
        logic s1_hit, s2_hit, s3_hit;
        for (int i = 0; i < DEPTH; i++) begin
            s1_hit = 1'b0;
            s2_hit = 1'b0;
            s3_hit = 1'b0;
            for (int w = 0; w < NUM_WAKEUP; w++) begin
                if (wakeup_valid[w]) begin
                    if ((wakeup_is_fp[w] == src1_is_fp_q[i]) && (wu_tag[w] == src1_tag_q[i])) s1_hit = 1'b1;
                    if ((wakeup_is_fp[w] == src2_is_fp_q[i]) && (wu_tag[w] == src2_tag_q[i])) s2_hit = 1'b1;
                    if ( wakeup_is_fp[w]                     && (wu_tag[w] == src3_tag_q[i])) s3_hit = 1'b1;
                end
            end
            src1_rdy_eff[i]   = src1_rdy_q[i] || s1_hit;
            src2_rdy_eff[i]   = src2_rdy_q[i] || s2_hit;
            src3_rdy_eff[i]   = src3_rdy_q[i] || s3_hit;
            entry_flushed[i]  = flush_hart[hart_q[i]];
            entry_squashed[i] = br_mispred_fire && (hart_q[i] == br_resolve_hart) &&
                                ((bmask_q[i] & br_bit) != 4'b0000);
            entry_kill[i]     = entry_flushed[i] || entry_squashed[i];
        end
    end

    // Transpose age columns: older_than[i][j] = 1 iff entry j is strictly older than entry i
    logic [DEPTH-1:0] older_than [0:DEPTH-1];
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            for (int j = 0; j < DEPTH; j++) begin
                older_than[i][j] = age_q[j][i];
            end
        end
    end

    // ------------------------------------------------------------------------
    // 4. Parallel Age-Ordered Multi-Port Issue Selection (Registered Wakeup)
    // ------------------------------------------------------------------------
    logic [DEPTH-1:0] base_rdy;
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            base_rdy[i] = valid_q[i] &&
                          src1_rdy_q[i] && src2_rdy_q[i] && src3_rdy_q[i];
        end
    end

    logic [DEPTH-1:0]   iss_picked_mask;
    logic [DEPTH-1:0]   port_sel_oh    [0:ISSUE_W-1];
    logic [DEPTH-1:0]   port_data_oh   [0:ISSUE_W-1];
    logic [ISSUE_W-1:0] port_sel_valid;

    logic _unused_iq_sel_oh;
    always_comb begin
        _unused_iq_sel_oh = 1'b0;
        for (int p = 0; p < ISSUE_W; p++) _unused_iq_sel_oh ^= (^port_sel_oh[p]);
    end

    generate
        if (ISSUE_W <= 2) begin : gen_sel_small
            always_comb begin
                logic [2:0]       rem_avail [0:3];
                logic [DEPTH-1:0] picked;
                logic [DEPTH-1:0] elig;
                logic [DEPTH-1:0] oldest_oh;
                logic             found;
                logic [1:0]       sel_cls;

                for (int c = 0; c < 4; c++) begin
                    rem_avail[c] = fu_avail_cnt[c*3 +: 3];
                end

                picked         = '0;
                elig           = '0;
                oldest_oh      = '0;
                found          = 1'b0;
                sel_cls        = 2'd0;
                port_sel_valid = '0;
                for (int p = 0; p < ISSUE_W; p++) begin
                    port_sel_oh[p]  = '0;
                    port_data_oh[p] = '0;
                end

                for (int p = 0; p < ISSUE_W; p++) begin
                    for (int i = 0; i < DEPTH; i++) begin
                        elig[i] = base_rdy[i] &&
                                  !picked[i] &&
                                  port_mask_q[i][p] &&
                                  (rem_avail[fu_class_q[i]] != 3'd0);
                    end

                    sel_cls = 2'd0;
                    for (int i = 0; i < DEPTH; i++) begin
                        oldest_oh[i] = elig[i] && ((elig & older_than[i]) == '0);
                        if (oldest_oh[i]) begin
                            sel_cls |= fu_class_q[i];
                        end
                    end
                    found = |oldest_oh;

                    if (found) begin
                        port_sel_valid[p]  = 1'b1;
                        port_sel_oh[p]     = oldest_oh;
                        port_data_oh[p]    = oldest_oh;
                        picked             = picked | oldest_oh;
                        rem_avail[sel_cls] = rem_avail[sel_cls] - 3'd1;
                    end
                end

                iss_picked_mask = picked;
            end
        end else begin : gen_sel_parallel
            logic [ISSUE_W-1:0] home_port_oh [0:DEPTH-1];
            always_comb begin
                logic [ISSUE_W-1:0] pm;
                for (int i = 0; i < DEPTH; i++) begin
                    pm = port_mask_q[i];
                    if (pm[i % ISSUE_W]) begin
                        home_port_oh[i] = ISSUE_W'(1) << (i % ISSUE_W);
                    end else begin
                        home_port_oh[i] = pm & (~pm + ISSUE_W'(1));
                    end
                end
            end

            logic [DEPTH-1:0]   raw_oh    [0:ISSUE_W-1];
            logic [ISSUE_W-1:0] raw_valid;
            logic [1:0]         raw_cls   [0:ISSUE_W-1];

            always_comb begin
                logic [DEPTH-1:0] pool;
                logic [DEPTH-1:0] oh;
                logic [1:0]       cls_or;
                for (int p = 0; p < ISSUE_W; p++) begin
                    pool = '0;
                    for (int i = 0; i < DEPTH; i++) begin
                        pool[i] = base_rdy[i] && home_port_oh[i][p];
                    end
                    oh     = '0;
                    cls_or = 2'd0;
                    for (int i = 0; i < DEPTH; i++) begin
                        oh[i] = pool[i] && ((pool & older_than[i]) == '0);
                        if (oh[i]) begin
                            cls_or |= fu_class_q[i];
                        end
                    end
                    raw_oh[p]    = oh;
                    raw_valid[p] = |oh;
                    raw_cls[p]   = cls_or;
                end
            end

            always_comb begin
                logic [2:0]       prior_same;
                logic [2:0]       avail_c;
                logic [DEPTH-1:0] picked;
                picked         = '0;
                port_sel_valid = '0;
                for (int p = 0; p < ISSUE_W; p++) begin
                    port_sel_oh[p]  = '0;
                    port_data_oh[p] = raw_oh[p];
                    prior_same      = 3'd0;
                    for (int q = 0; q < p; q++) begin
                        if (raw_valid[q] && (raw_cls[q] == raw_cls[p])) begin
                            prior_same = prior_same + 3'd1;
                        end
                    end
                    avail_c = fu_avail_cnt[raw_cls[p]*3 +: 3];
                    if (raw_valid[p] && (prior_same < avail_c)) begin
                        port_sel_valid[p] = 1'b1;
                        port_sel_oh[p]    = raw_oh[p];
                        picked            = picked | raw_oh[p];
                    end
                end
                iss_picked_mask = picked;
            end
        end
    endgenerate

    // Drive packed issue port outputs via balanced one-hot OR-reduction;
    // gate `iss_valid[p]` post-selection on per-hart flush & branch-mispredict squash.
    always_comb begin
        logic [5:0]           o_rob;
        logic                 o_hart;
        logic [TAG_W-1:0]     o_prd;
        logic                 o_rd_we;
        logic                 o_rd_fp;
        logic [TAG_W-1:0]     o_s1_tag;
        logic                 o_s1_fp;
        logic [TAG_W-1:0]     o_s2_tag;
        logic                 o_s2_fp;
        logic [TAG_W-1:0]     o_s3_tag;
        logic [1:0]           o_fu_cls;
        logic [3:0]           o_bmask;
        logic [PAYLOAD_W-1:0] o_payload;
        logic                 o_flushed;
        logic                 o_squashed;

        for (int p = 0; p < ISSUE_W; p++) begin
            o_rob     = 6'd0;
            o_hart    = 1'b0;
            o_prd     = '0;
            o_rd_we   = 1'b0;
            o_rd_fp   = 1'b0;
            o_s1_tag  = '0;
            o_s1_fp   = 1'b0;
            o_s2_tag  = '0;
            o_s2_fp   = 1'b0;
            o_s3_tag  = '0;
            o_fu_cls  = 2'd0;
            o_bmask   = 4'b0000;
            o_payload = '0;

            for (int i = 0; i < DEPTH; i++) begin
                if (port_data_oh[p][i]) begin
                    o_rob     |= rob_idx_q[i];
                    o_hart    |= hart_q[i];
                    o_prd     |= prd_q[i];
                    o_rd_we   |= rd_we_q[i];
                    o_rd_fp   |= rd_is_fp_q[i];
                    o_s1_tag  |= src1_tag_q[i];
                    o_s1_fp   |= src1_is_fp_q[i];
                    o_s2_tag  |= src2_tag_q[i];
                    o_s2_fp   |= src2_is_fp_q[i];
                    o_s3_tag  |= src3_tag_q[i];
                    o_fu_cls  |= fu_class_q[i];
                    o_bmask   |= bmask_q[i];
                    o_payload |= payload_q[i];
                end
            end

            o_flushed                             = flush_hart[o_hart];
            o_squashed                            = br_mispred_fire && (o_hart == br_resolve_hart) &&
                                                    ((o_bmask & br_bit) != 4'b0000);
            iss_valid[p]                          = port_sel_valid[p] && !o_flushed && !o_squashed;
            iss_rob_idx[p*6 +: 6]                 = o_rob;
            iss_prd[p*TAG_W +: TAG_W]             = o_prd;
            iss_rd_we[p]                          = o_rd_we;
            iss_rd_is_fp[p]                       = o_rd_fp;
            iss_src1_tag[p*TAG_W +: TAG_W]        = o_s1_tag;
            iss_src1_is_fp[p]                     = o_s1_fp;
            iss_src2_tag[p*TAG_W +: TAG_W]        = o_s2_tag;
            iss_src2_is_fp[p]                     = o_s2_fp;
            iss_src3_tag[p*TAG_W +: TAG_W]        = o_s3_tag;
            iss_fu_class[p*2 +: 2]                = o_fu_cls;
            iss_bmask[p*4 +: 4]                   = (br_clear_fire && (o_hart == br_resolve_hart))
                                                    ? (o_bmask & ~br_bit) : o_bmask;
            iss_payload[p*PAYLOAD_W +: PAYLOAD_W] = o_payload;
        end
    end

    // ------------------------------------------------------------------------
    // 5. Free-Slot Allocation for Up To DISPATCH_W Incoming Lanes
    // ------------------------------------------------------------------------
    // Only flushes targeting disp_hart block disp_hart's dispatch!
    wire do_disp = (disp_valid != '0) && disp_ready &&
                   !flush_hart[disp_hart] &&
                   !(br_mispred_fire && (br_resolve_hart == disp_hart));

    logic [IDX_W-1:0]      disp_slot_idx   [0:DISPATCH_W-1];
    logic [DISPATCH_W-1:0] disp_slot_en;
    logic [DEPTH-1:0]      disp_alloc_mask;
    logic [DISPATCH_W-1:0] disp_s1_rdy_eff;
    logic [DISPATCH_W-1:0] disp_s2_rdy_eff;
    logic [DISPATCH_W-1:0] disp_s3_rdy_eff;

    always_comb begin
        logic [DEPTH-1:0] taken_lo, taken_hi;
        logic [IDX_W-1:0] free_i;
        logic             found_f;
        logic             s1_h, s2_h, s3_h;
        logic [TAG_W-1:0] d_s1, d_s2, d_s3;

        taken_lo        = valid_q;
        taken_hi        = valid_q;
        free_i          = '0;
        found_f         = 1'b0;
        disp_slot_en    = '0;
        disp_alloc_mask = '0;
        for (int k = 0; k < DISPATCH_W; k++) begin
            disp_slot_idx[k]   = '0;
            disp_s1_rdy_eff[k] = 1'b0;
            disp_s2_rdy_eff[k] = 1'b0;
            disp_s3_rdy_eff[k] = 1'b0;
        end

        for (int k = 0; k < DISPATCH_W; k++) begin
            d_s1 = disp_src1_tag[k*TAG_W +: TAG_W];
            d_s2 = disp_src2_tag[k*TAG_W +: TAG_W];
            d_s3 = disp_src3_tag[k*TAG_W +: TAG_W];
            s1_h = 1'b0;
            s2_h = 1'b0;
            s3_h = 1'b0;
            for (int w = 0; w < NUM_WAKEUP; w++) begin
                if (wakeup_valid[w]) begin
                    if ((wakeup_is_fp[w] == disp_src1_is_fp[k]) && (wu_tag[w] == d_s1)) s1_h = 1'b1;
                    if ((wakeup_is_fp[w] == disp_src2_is_fp[k]) && (wu_tag[w] == d_s2)) s2_h = 1'b1;
                    if ( wakeup_is_fp[w]                        && (wu_tag[w] == d_s3)) s3_h = 1'b1;
                end
            end
            disp_s1_rdy_eff[k] = disp_src1_rdy[k] || s1_h;
            disp_s2_rdy_eff[k] = disp_src2_rdy[k] || s2_h;
            disp_s3_rdy_eff[k] = disp_src3_rdy[k] || s3_h;
        end

        for (int k = 0; k < DISPATCH_W; k += 2) begin
            if (do_disp && disp_valid[k]) begin
                free_i  = '0;
                found_f = 1'b0;
                for (int i = 0; i < DEPTH; i++) begin
                    if (!taken_lo[i] && !found_f) begin
                        free_i  = i[IDX_W-1:0];
                        found_f = 1'b1;
                    end
                end
                if (found_f) begin
                    disp_slot_en[k]         = 1'b1;
                    disp_slot_idx[k]        = free_i;
                    taken_lo[free_i]        = 1'b1;
                    disp_alloc_mask[free_i] = 1'b1;
                end
            end
        end

        for (int k = 1; k < DISPATCH_W; k += 2) begin
            if (do_disp && disp_valid[k]) begin
                free_i  = '0;
                found_f = 1'b0;
                for (int i = DEPTH - 1; i >= 0; i--) begin
                    if (!taken_hi[i] && !found_f) begin
                        free_i  = i[IDX_W-1:0];
                        found_f = 1'b1;
                    end
                end
                if (found_f) begin
                    disp_slot_en[k]         = 1'b1;
                    disp_slot_idx[k]        = free_i;
                    taken_hi[free_i]        = 1'b1;
                    disp_alloc_mask[free_i] = 1'b1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 6. Sequential State Updates (Valid, Hart Tag, Ready Bits, BMasks, Age Matrix)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            valid_q    <= '0;
            hart_q     <= '0;
            src1_rdy_q <= '0;
            src2_rdy_q <= '0;
            src3_rdy_q <= '0;
            for (int i = 0; i < DEPTH; i++) begin
                bmask_q[i] <= 4'b0000;
                age_q[i]   <= '0;
            end
        end else begin
            // --- A. Resident Entries: Clear Issued/Flushed/Squashed, Latch Wakeups & Branch-Clear ---
            for (int i = 0; i < DEPTH; i++) begin
                if (entry_kill[i] || iss_picked_mask[i]) begin
                    valid_q[i] <= 1'b0;
                end
                if (valid_q[i]) begin
                    src1_rdy_q[i] <= src1_rdy_eff[i];
                    src2_rdy_q[i] <= src2_rdy_eff[i];
                    src3_rdy_q[i] <= src3_rdy_eff[i];
                    if (br_clear_fire && (hart_q[i] == br_resolve_hart)) begin
                        bmask_q[i] <= bmask_q[i] & ~br_bit;
                    end
                end
            end

            // --- B. Newly Dispatched Entries: Allocate & Update Age Matrix ---
            for (int k = 0; k < DISPATCH_W; k++) begin
                if (disp_slot_en[k]) begin
                    valid_q[disp_slot_idx[k]]    <= 1'b1;
                    hart_q[disp_slot_idx[k]]     <= disp_hart;
                    src1_rdy_q[disp_slot_idx[k]] <= disp_s1_rdy_eff[k];
                    src2_rdy_q[disp_slot_idx[k]] <= disp_s2_rdy_eff[k];
                    src3_rdy_q[disp_slot_idx[k]] <= disp_s3_rdy_eff[k];
                    bmask_q[disp_slot_idx[k]]    <= (br_clear_fire && (disp_hart == br_resolve_hart))
                                                    ? (disp_bmask[k*4 +: 4] & ~br_bit)
                                                    : disp_bmask[k*4 +: 4];

                    age_q[disp_slot_idx[k]] <= '0;
                    for (int j = 0; j < DEPTH; j++) begin
                        if (valid_q[j]) begin
                            age_q[j][disp_slot_idx[k]] <= 1'b1;
                        end else if (!disp_alloc_mask[j]) begin
                            age_q[j][disp_slot_idx[k]] <= 1'b0;
                        end
                    end
                end
            end

            // Intra-bundle relative age ordering among lanes dispatched on the same cycle
            for (int a = 0; a < DISPATCH_W; a++) begin
                for (int b = 0; b < DISPATCH_W; b++) begin
                    if (disp_slot_en[a] && disp_slot_en[b]) begin
                        if (a < b) begin
                            age_q[disp_slot_idx[a]][disp_slot_idx[b]] <= 1'b1;
                            age_q[disp_slot_idx[b]][disp_slot_idx[a]] <= 1'b0;
                        end else if (a == b) begin
                            age_q[disp_slot_idx[a]][disp_slot_idx[b]] <= 1'b0;
                        end
                    end
                end
            end
        end
    end

    // --- Unreset Bulk Payload Storage (Gated by valid_q) ---
    always_ff @(posedge clk) begin
        if (!reset) begin
            for (int k = 0; k < DISPATCH_W; k++) begin
                if (disp_slot_en[k]) begin
                    rob_idx_q[disp_slot_idx[k]]    <= disp_rob_idx[k*6 +: 6];
                    prd_q[disp_slot_idx[k]]        <= disp_prd[k*TAG_W +: TAG_W];
                    rd_we_q[disp_slot_idx[k]]      <= disp_rd_we[k];
                    rd_is_fp_q[disp_slot_idx[k]]   <= disp_rd_is_fp[k];
                    src1_tag_q[disp_slot_idx[k]]   <= disp_src1_tag[k*TAG_W +: TAG_W];
                    src1_is_fp_q[disp_slot_idx[k]] <= disp_src1_is_fp[k];
                    src2_tag_q[disp_slot_idx[k]]   <= disp_src2_tag[k*TAG_W +: TAG_W];
                    src2_is_fp_q[disp_slot_idx[k]] <= disp_src2_is_fp[k];
                    src3_tag_q[disp_slot_idx[k]]   <= disp_src3_tag[k*TAG_W +: TAG_W];
                    port_mask_q[disp_slot_idx[k]]  <= disp_port_mask[k*ISSUE_W +: ISSUE_W];
                    fu_class_q[disp_slot_idx[k]]   <= disp_fu_class[k*2 +: 2];
                    payload_q[disp_slot_idx[k]]    <= disp_payload[k*PAYLOAD_W +: PAYLOAD_W];
                end
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid_iq;
    initial f_past_valid_iq = 1'b0;

    always @(posedge clk) begin
        f_past_valid_iq <= 1'b1;
        if (!f_past_valid_iq) assume(reset == 1'b1);
        if (!reset) begin
            // Per-hart occupancy sum equals total occupancy
            assert((iq_count_h0 + iq_count_h1) == iq_count);

            // Strict total order on age_q & hart_q == rob_idx_q[5] inductive invariant across valid entries
            for (int i = 0; i < DEPTH; i++) begin
                if (valid_q[i]) begin
                    assert(hart_q[i] == rob_idx_q[i][5]);
                    assert(!age_q[i][i]);
                    for (int j = 0; j < DEPTH; j++) begin
                        if (valid_q[j] && (i != j)) begin
                            assert(age_q[i][j] ^ age_q[j][i]);
                            for (int k = 0; k < DEPTH; k++) begin
                                if (valid_q[k] && age_q[i][j] && age_q[j][k]) begin
                                    assert(age_q[i][k]);
                                end
                            end
                        end
                    end
                end
            end
            // Distinct slots selected across all issue ports
            for (int p = 0; p < ISSUE_W; p++) begin
                for (int q = p + 1; q < ISSUE_W; q++) begin
                    assert((port_sel_oh[p] & port_sel_oh[q]) == '0);
                end
            end
            // Cross-hart flush isolation: flushing hart 0 never clears unissued hart 1 entries
            if (f_past_valid_iq && !$past(reset)) begin
                for (int i = 0; i < DEPTH; i++) begin
                    if ($past(valid_q[i] && (hart_q[i] == 1'b1) && flush_hart[0] && !flush_hart[1] &&
                              !entry_squashed[i] && !iss_picked_mask[i])) begin
                        assert(valid_q[i]);
                    end
                end
            end
        end
    end
`endif

endmodule
