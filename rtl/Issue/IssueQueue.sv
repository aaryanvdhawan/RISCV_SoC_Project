`timescale 1ns/1ps
// ============================================================================
// IssueQueue.sv — Parameterized Out-of-Order Distributed Issue Queue (Stage 6: ISS)
// ============================================================================
// Reusable Merged-PRF Issue Queue instantiated across all three clusters of
// the 4-wide, 10-stage OoO RV32IMFD core:
//   - u_iq_int : DEPTH=20, DISPATCH_W=4, ISSUE_W=5 (5x ALU + 4x RV32M launch)
//   - u_iq_fp  : DEPTH=16, DISPATCH_W=2, ISSUE_W=2 (asymmetric 2-wide FP issue)
//   - u_iq_mem : DEPTH=12, DISPATCH_W=2, ISSUE_W=1 (1-wide LSU AGU issue)
//
// Microarchitecture Highlights:
//   - Non-compacting storage with DEPTH x DEPTH strict age matrix (`age_q[i][j]`
//     = 1 iff entry i is strictly older than entry j) for true oldest-first
//     selection across all ISSUE_W ports without shifting wide payloads.
//   - Domain-qualified (INT vs FP) 3-source wakeup snooping across NUM_WAKEUP
//     CDB ports with same-cycle wakeup-to-issue and dispatch-cycle snooping.
//   - Per-entry `port_mask[ISSUE_W-1:0]` and `fu_class[1:0]` gated by 3-bit
//     saturating resource counts `fu_avail_cnt[11:0]` (4 classes x 3 bits),
//     preventing over-subscription when e.g. only 1 ACU subcore is free.
//   - 4-bit speculative branch checkpoint mask (`bmask[3:0]`) for 1-cycle
//     partial mispredict squash and checkpoint-bit clear on correct resolution.
//   - Registered-only `disp_ready` (`free_cnt >= DISPATCH_W`) prevents
//     combinational dispatch loops.
// ============================================================================

module IssueQueue #(
    parameter int DEPTH      = 20, // Number of IQ entries (20=INT, 16=FP, 12=MEM)
    parameter int DISPATCH_W = 4,  // Max entries dispatched per cycle (4=INT, 2=FP/MEM)
    parameter int ISSUE_W    = 5,  // Max entries issued per cycle (5=INT, 2=FP, 1=MEM)
    parameter int NUM_WAKEUP = 10, // Number of CDB wakeup broadcast ports
    parameter int TAG_W      = 7,  // Physical register tag width (7b INT / zero-ext FP)
    parameter int PAYLOAD_W  = 32  // Opaque micro-op control payload width per entry
) (
    input  logic                              clk,              // System clock
    input  logic                              reset,            // Synchronous active-high reset
    input  logic                              flush_all,        // Full pipeline flush (trap / replay / serial)

    // --- Branch Resolution & Speculative Squash (from EX) ---
    input  logic                              br_resolve_valid,   // High when a checkpointed branch resolves
    input  logic                              br_resolve_mispred, // 1=squash entries with bmask[ckpt_id], 0=clear bit
    input  logic [1:0]                        br_resolve_ckpt_id, // Resolving branch checkpoint ID [0..3]

    // --- Execution Resource Availability Counts (4 classes x 3 bits [0..7]) ---
    input  logic [11:0]                       fu_avail_cnt,     // Saturating free unit count per FU class [0..3]

    // --- CDB Wakeup Broadcast Bus (NUM_WAKEUP ports; port w at [w*W +: W]) ---
    input  logic [NUM_WAKEUP-1:0]             wakeup_valid,     // High when CDB port w broadcasts a ready tag
    input  logic [NUM_WAKEUP-1:0]             wakeup_is_fp,     // Domain of CDB port w (1=FP, 0=INT)
    input  logic [NUM_WAKEUP*TAG_W-1:0]       wakeup_tag,       // Physical register tag broadcast on port w

    // --- Dispatch Interface (Stage 5: DISP; lane k at [k*W +: W], lane 0 oldest) ---
    input  logic [DISPATCH_W-1:0]             disp_valid,       // Per-lane dispatch valid mask
    output logic                              disp_ready,       // High when IQ has >= DISPATCH_W free slots (registered)
    input  logic [DISPATCH_W*6-1:0]           disp_rob_idx,     // Assigned 6-bit ROB index per lane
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
    output logic [ISSUE_W*6-1:0]              iss_rob_idx,      // Issued op ROB index per port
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

    // --- Occupancy Status ---
    output logic [5:0]                        iq_count,         // Current number of valid IQ entries [0..DEPTH]
    output logic                              iq_empty,         // High when IQ has 0 valid entries
    output logic                              iq_full           // High when IQ has DEPTH valid entries
);

    localparam int IDX_W = $clog2(DEPTH); // Entry index width (5b for DEPTH=20)
    localparam logic [5:0] DEPTH_U6      = DEPTH[5:0];
    localparam logic [5:0] DISPATCH_U6   = DISPATCH_W[5:0];

    // ------------------------------------------------------------------------
    // 1. Entry Storage & Strict Age Matrix (`age_q[i][j]` = 1 iff i older than j)
    // ------------------------------------------------------------------------
    logic [DEPTH-1:0]     valid_q;
    logic [DEPTH-1:0]     src1_rdy_q;
    logic [DEPTH-1:0]     src2_rdy_q;
    logic [DEPTH-1:0]     src3_rdy_q;
    logic [3:0]           bmask_q      [0:DEPTH-1];
    logic [DEPTH-1:0]     age_q        [0:DEPTH-1]; // age_q[i][j]: entry i strictly older than entry j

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
    // 2. Occupancy & Registered Dispatch Readiness
    // ------------------------------------------------------------------------
    logic [5:0] occ_cnt;
    always_comb begin
        occ_cnt = 6'd0;
        for (int i = 0; i < DEPTH; i++) begin
            occ_cnt = occ_cnt + {5'b0, valid_q[i]};
        end
    end

    wire [5:0] free_cnt = DEPTH_U6 - occ_cnt;
    assign iq_count     = occ_cnt;
    assign iq_empty     = (occ_cnt == 6'd0);
    assign iq_full      = (occ_cnt == DEPTH_U6);
    assign disp_ready   = (free_cnt >= DISPATCH_U6);

    wire br_mispred_fire = br_resolve_valid && br_resolve_mispred;
    wire br_clear_fire   = br_resolve_valid && !br_resolve_mispred;
    wire [3:0] br_bit    = 4'b0001 << br_resolve_ckpt_id;

    // ------------------------------------------------------------------------
    // 3. Domain-Qualified Wakeup Tag Snoop (Resident Entries & Dispatched Lanes)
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
            entry_squashed[i] = br_mispred_fire && ((bmask_q[i] & br_bit) != 4'b0000);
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
    // 4. Age-Ordered Multi-Port Issue Selection with Resource Count Tracking
    // ------------------------------------------------------------------------
    logic [DEPTH-1:0] iss_picked_mask;
    logic [IDX_W-1:0] port_sel_idx [0:ISSUE_W-1];
    logic [ISSUE_W-1:0] port_sel_valid;

    always_comb begin
        logic [2:0]       rem_avail [0:3];
        logic [DEPTH-1:0] picked;
        logic [DEPTH-1:0] elig;
        logic [DEPTH-1:0] oldest_oh;
        logic [IDX_W-1:0] sel_i;
        logic             found;
        logic [1:0]       sel_cls;

        for (int c = 0; c < 4; c++) begin
            rem_avail[c] = fu_avail_cnt[c*3 +: 3];
        end

        picked         = '0;
        elig           = '0;
        oldest_oh      = '0;
        sel_i          = '0;
        found          = 1'b0;
        sel_cls        = 2'd0;
        port_sel_valid = '0;
        for (int p = 0; p < ISSUE_W; p++) begin
            port_sel_idx[p] = '0;
        end

        if (!flush_all) begin
            for (int p = 0; p < ISSUE_W; p++) begin
                // Determine all ready, unpicked, unsquashed, resource-available candidates for port p
                for (int i = 0; i < DEPTH; i++) begin
                    elig[i] = valid_q[i] &&
                              !entry_squashed[i] &&
                              !picked[i] &&
                              src1_rdy_eff[i] && src2_rdy_eff[i] && src3_rdy_eff[i] &&
                              port_mask_q[i][p] &&
                              (rem_avail[fu_class_q[i]] != 3'd0);
                end

                // Unique oldest candidate via age matrix: no other eligible entry j is older than i
                sel_i = '0;
                found = 1'b0;
                for (int i = 0; i < DEPTH; i++) begin
                    oldest_oh[i] = elig[i] && ((elig & older_than[i]) == '0);
                    if (oldest_oh[i] && !found) begin
                        sel_i = i[IDX_W-1:0];
                        found = 1'b1;
                    end
                end

                if (found) begin
                    port_sel_valid[p] = 1'b1;
                    port_sel_idx[p]   = sel_i;
                    picked[sel_i]     = 1'b1;
                    sel_cls           = fu_class_q[sel_i];
                    rem_avail[sel_cls] = rem_avail[sel_cls] - 3'd1;
                end
            end
        end

        iss_picked_mask = picked;
    end

    // Drive packed issue port outputs
    always_comb begin
        logic [IDX_W-1:0] idx;
        logic [3:0]       bm_out;
        for (int p = 0; p < ISSUE_W; p++) begin
            idx = port_sel_idx[p];
            bm_out = br_clear_fire ? (bmask_q[idx] & ~br_bit) : bmask_q[idx];

            iss_valid[p]                             = port_sel_valid[p];
            iss_rob_idx[p*6 +: 6]                    = port_sel_valid[p] ? rob_idx_q[idx]    : 6'd0;
            iss_prd[p*TAG_W +: TAG_W]                = port_sel_valid[p] ? prd_q[idx]        : '0;
            iss_rd_we[p]                             = port_sel_valid[p] ? rd_we_q[idx]      : 1'b0;
            iss_rd_is_fp[p]                          = port_sel_valid[p] ? rd_is_fp_q[idx]   : 1'b0;
            iss_src1_tag[p*TAG_W +: TAG_W]           = port_sel_valid[p] ? src1_tag_q[idx]   : '0;
            iss_src1_is_fp[p]                        = port_sel_valid[p] ? src1_is_fp_q[idx] : 1'b0;
            iss_src2_tag[p*TAG_W +: TAG_W]           = port_sel_valid[p] ? src2_tag_q[idx]   : '0;
            iss_src2_is_fp[p]                        = port_sel_valid[p] ? src2_is_fp_q[idx] : 1'b0;
            iss_src3_tag[p*TAG_W +: TAG_W]           = port_sel_valid[p] ? src3_tag_q[idx]   : '0;
            iss_fu_class[p*2 +: 2]                   = port_sel_valid[p] ? fu_class_q[idx]   : 2'd0;
            iss_bmask[p*4 +: 4]                      = port_sel_valid[p] ? bm_out            : 4'b0000;
            iss_payload[p*PAYLOAD_W +: PAYLOAD_W]    = port_sel_valid[p] ? payload_q[idx]    : '0;
        end
    end

    // ------------------------------------------------------------------------
    // 5. Free-Slot Allocation for Up To DISPATCH_W Incoming Lanes
    // ------------------------------------------------------------------------
    wire do_disp = (disp_valid != '0) && disp_ready && !flush_all && !br_mispred_fire;

    logic [IDX_W-1:0]    disp_slot_idx   [0:DISPATCH_W-1];
    logic [DISPATCH_W-1:0] disp_slot_en;
    logic [DEPTH-1:0]    disp_alloc_mask;
    logic [DISPATCH_W-1:0] disp_s1_rdy_eff;
    logic [DISPATCH_W-1:0] disp_s2_rdy_eff;
    logic [DISPATCH_W-1:0] disp_s3_rdy_eff;

    always_comb begin
        logic [DEPTH-1:0] taken;
        logic [IDX_W-1:0] free_i;
        logic             found_f;
        logic             s1_h, s2_h, s3_h;
        logic [TAG_W-1:0] d_s1, d_s2, d_s3;

        taken           = valid_q;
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

            if (do_disp && disp_valid[k]) begin
                free_i  = '0;
                found_f = 1'b0;
                for (int i = 0; i < DEPTH; i++) begin
                    if (!taken[i] && !found_f) begin
                        free_i  = i[IDX_W-1:0];
                        found_f = 1'b1;
                    end
                end
                if (found_f) begin
                    disp_slot_en[k]        = 1'b1;
                    disp_slot_idx[k]       = free_i;
                    taken[free_i]          = 1'b1;
                    disp_alloc_mask[free_i]= 1'b1;
                end
            end
        end
    end

    // Surviving valid mask before new allocations (used for age-matrix update)
    wire [DEPTH-1:0] surviving_valid = valid_q & ~entry_squashed & ~iss_picked_mask;

    // ------------------------------------------------------------------------
    // 6. Sequential State Updates (Valid, Ready Bits, Branch Masks, Age Matrix)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset || flush_all) begin
            valid_q    <= '0;
            src1_rdy_q <= '0;
            src2_rdy_q <= '0;
            src3_rdy_q <= '0;
            for (int i = 0; i < DEPTH; i++) begin
                bmask_q[i] <= 4'b0000;
                age_q[i]   <= '0;
            end
        end else begin
            // --- A. Resident Entries: Clear Issued/Squashed, Latch Wakeups & Branch-Clear ---
            for (int i = 0; i < DEPTH; i++) begin
                if (entry_squashed[i] || iss_picked_mask[i]) begin
                    valid_q[i] <= 1'b0;
                end else if (valid_q[i]) begin
                    src1_rdy_q[i] <= src1_rdy_eff[i];
                    src2_rdy_q[i] <= src2_rdy_eff[i];
                    src3_rdy_q[i] <= src3_rdy_eff[i];
                    if (br_clear_fire) begin
                        bmask_q[i] <= bmask_q[i] & ~br_bit;
                    end
                end
            end

            // --- B. Newly Dispatched Entries: Allocate & Update Age Matrix ---
            for (int k = 0; k < DISPATCH_W; k++) begin
                if (disp_slot_en[k]) begin
                    valid_q[disp_slot_idx[k]]    <= 1'b1;
                    src1_rdy_q[disp_slot_idx[k]] <= disp_s1_rdy_eff[k];
                    src2_rdy_q[disp_slot_idx[k]] <= disp_s2_rdy_eff[k];
                    src3_rdy_q[disp_slot_idx[k]] <= disp_s3_rdy_eff[k];
                    bmask_q[disp_slot_idx[k]]    <= br_clear_fire
                                                    ? (disp_bmask[k*4 +: 4] & ~br_bit)
                                                    : disp_bmask[k*4 +: 4];

                    // Every surviving resident entry is strictly older than this new entry
                    age_q[disp_slot_idx[k]] <= '0;
                    for (int j = 0; j < DEPTH; j++) begin
                        if (surviving_valid[j]) begin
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
        if (!reset && !flush_all) begin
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
    always @(posedge clk) begin
        if (!reset) begin
            // Strict total order on age_q across all valid entries (irreflexive, antisymmetric, transitive)
            for (int i = 0; i < DEPTH; i++) begin
                if (valid_q[i]) begin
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
            // Distinct slots selected across issue ports
            if (ISSUE_W >= 2 && port_sel_valid[0] && port_sel_valid[1]) begin
                assert(port_sel_idx[0] != port_sel_idx[1]);
            end
            // Oldest-first guarantee on Port 0
            if (port_sel_valid[0]) begin
                for (int j = 0; j < DEPTH; j++) begin
                    if (valid_q[j] && !entry_squashed[j] &&
                        src1_rdy_eff[j] && src2_rdy_eff[j] && src3_rdy_eff[j] &&
                        port_mask_q[j][0] &&
                        (fu_avail_cnt[fu_class_q[j]*3 +: 3] != 3'd0) &&
                        (j[IDX_W-1:0] != port_sel_idx[0])) begin
                        assert(age_q[port_sel_idx[0]][j]);
                    end
                end
            end
        end
    end
`endif

endmodule
