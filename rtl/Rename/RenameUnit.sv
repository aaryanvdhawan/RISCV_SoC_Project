`timescale 1ns/1ps
// ============================================================================
// RenameUnit.sv — 4-Wide, 2-Way SMT Register Renaming Unit (Stage 4: RN)
// ============================================================================
// Implements 4-wide single-hart-per-cycle Out-of-Order register renaming for
// the 10-stage, 2-way SMT RV32IMFD core with zero-leak bitmap reclamation:
//   - Per-hart Speculative & Architected RAT banks (NUM_HARTS=2):
//       * INT: 32 arch -> 7b physical tag (p0..p95); x0 hardwired to shared p0;
//              Hart 0 init p1..p31, Hart 1 init p32..p62 -> 33 initially free (p63..p95).
//       * FP : 32 arch -> 7b physical tag (p0..p95); f0 is writable;
//              Hart 0 init p0..p31, Hart 1 init p32..p63 -> 32 initially free (p64..p95).
//   - Full 6-pair intra-bundle RAW and WAW dependency bypass (0->1..3, 1->2..3, 2->3).
//   - Per-hart 4-slot Branch Checkpoint Array (`2 x 4` slots) saving post-branch
//     Speculative RAT, older-checkpoint mask, and per-checkpoint speculative
//     allocation ownership bitmaps (`int_ckpt_own_q`, `fp_ckpt_own_q`) for
//     exact 1-cycle single-hart mispredict recovery without touching the sibling hart!
//   - Unified 96-bit Free-List Bitmaps (`int_free_q`, `fp_free_q`) with exact
//     12x8-bit chunk find-first-4 allocators (zero false stalls, < 2 ns depth)
//     supporting simultaneous commit, trap flush, branch rollback, and rename
//     across different harts in the same clock cycle with zero register leaks.
// ============================================================================

module RenameUnit #(
    parameter int INT_PRF_ENTRIES = 96, // Number of INT physical registers (p0..p95; 33 free in 2-hart SMT)
    parameter int FP_PRF_ENTRIES  = 96, // Number of FP physical registers (p0..p95; 32 free in 2-hart SMT)
    parameter int NUM_CKPTS       = 4,  // Number of speculative branch checkpoints per hart
    parameter int NUM_HARTS       = 2   // Number of hardware threads (1 or 2)
) (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset

    // --- 4-Wide Single-Hart Decode Input Bundle (from ID stage; lane k at [k*W +: W]) ---
    input  logic         rn_hart,             // Hart ID of current 4-wide rename bundle [0..1]
    input  logic [3:0]   rn_valid,            // Valid instruction mask for lanes [3:0] (lane 0 oldest)
    input  logic         rn_disp_ready,       // High when downstream DISP stage can accept bundle
    input  logic [19:0]  rn_rs1_arch,         // 4 x 5-bit architectural rs1 indices
    input  logic [19:0]  rn_rs2_arch,         // 4 x 5-bit architectural rs2 indices
    input  logic [19:0]  rn_rs3_arch,         // 4 x 5-bit architectural rs3 indices (FP FMA)
    input  logic [19:0]  rn_rd_arch,          // 4 x 5-bit architectural rd indices
    input  logic [3:0]   rn_rs1_is_fp,        // 1 if lane k rs1 reads FP RAT, 0 if INT RAT
    input  logic [3:0]   rn_rs2_is_fp,        // 1 if lane k rs2 reads FP RAT, 0 if INT RAT
    input  logic [3:0]   rn_rs3_valid,        // 1 if lane k uses FP rs3 (FMA)
    input  logic [3:0]   rn_rd_we,            // 1 if lane k writes destination register rd
    input  logic [3:0]   rn_rd_is_fp,         // 1 if lane k destination is FP, 0 if INT
    input  logic [3:0]   rn_is_branch,        // 1 if lane k is a branch/jump allocating a checkpoint

    // --- 4-Wide Renamed Output Bundle (to DISP stage; lane k at [k*W +: W]) ---
    output logic         rn_ready,            // High when Rename can accept the current bundle
    output logic [3:0]   rn_out_valid,        // Renamed valid mask forwarded to DISP (`rn_valid & {4{rn_ready}}`)
    output logic [27:0]  rn_prs1,             // 4 x 7-bit physical rs1 tags
    output logic [27:0]  rn_prs2,             // 4 x 7-bit physical rs2 tags
    output logic [27:0]  rn_prs3,             // 4 x 7-bit physical FP rs3 tags (0 when !rn_rs3_valid)
    output logic [27:0]  rn_prd_new,          // 4 x 7-bit newly allocated physical rd tags (0 if no alloc)
    output logic [27:0]  rn_prd_old,          // 4 x 7-bit previous physical rd tags for commit reclaim
    output logic [3:0]   rn_alloc_rd,         // 1 if lane k actually allocated a new physical register
    output logic [7:0]   rn_ckpt_id,          // 4 x 2-bit allocated checkpoint ID for each branch lane
    output logic [15:0]  rn_ckpt_mask,        // 4 x 4-bit active speculative branch mask per lane (post-lane)

    // --- Branch Resolution & Mispredict Recovery (from EX stage) ---
    input  logic         br_resolve_valid,    // High when a checkpointed branch resolves in EX
    input  logic         br_resolve_hart,     // Hart ID of the resolving branch
    input  logic         br_resolve_mispred,  // High on branch mispredict (restores checkpoint for br_resolve_hart)
    input  logic [1:0]   br_resolve_ckpt_id,  // Checkpoint slot ID of the resolving branch

    // --- 4-Wide Commit & Precise Trap Recovery (from ROB CM stage) ---
    input  logic         comm_hart,           // Hart ID owning this cycle's commit & optional trap flush
    input  logic [3:0]   comm_valid,          // Valid retiring lanes [3:0] (lane 0 oldest)
    input  logic [3:0]   comm_rd_we,          // 1 if retiring lane wrote a destination register
    input  logic [3:0]   comm_rd_is_fp,       // 1 if retiring lane destination is FP, 0 if INT
    input  logic [19:0]  comm_rd_arch,        // 4 x 5-bit retiring architectural rd indices
    input  logic [27:0]  comm_prd_new,        // 4 x 7-bit retiring new physical rd tags
    input  logic [27:0]  comm_prd_old,        // 4 x 7-bit retiring old physical rd tags to reclaim
    input  logic         trap_flush_valid,    // High on precise trap/replay/serial flush for trap_flush_hart
    input  logic         trap_flush_hart,     // Hart ID being flushed (restores its Arch RAT & reclaims its spec regs)

    // --- Status & Stall Diagnostics ---
    output logic         stall_fl_empty,      // High when incoming bundle stalls due to Free List exhaustion
    output logic         stall_ckpt_full,     // High when incoming bundle stalls due to 4 checkpoints full
    output logic [6:0]   int_fl_free_cnt,     // Current number of free INT physical registers [0..INT_PRF_ENTRIES]
    output logic [6:0]   fp_fl_free_cnt,      // Current number of free FP physical registers [0..FP_PRF_ENTRIES]
    output logic [7:0]   ckpt_busy_out        // {ckpt_busy_h1[3:0], ckpt_busy_h0[3:0]}
);

    localparam int TAG_W       = 7;                           // 7-bit physical tag (0..95)
    localparam int INT_CHUNKS  = INT_PRF_ENTRIES / 8;         // 12 chunks of 8 bits for 96 entries
    localparam int FP_CHUNKS   = FP_PRF_ENTRIES  / 8;         // 12 chunks of 8 bits for 96 entries

    wire h_rn   = (NUM_HARTS > 1) ? rn_hart         : 1'b0;
    wire h_br   = (NUM_HARTS > 1) ? br_resolve_hart : 1'b0;
    wire h_cm   = (NUM_HARTS > 1) ? comm_hart       : 1'b0;
    wire h_trap = (NUM_HARTS > 1) ? trap_flush_hart : 1'b0;

    // ------------------------------------------------------------------------
    // 1. Per-Hart Speculative RAT, Architected RAT & 4-Slot Branch Checkpoints
    // ------------------------------------------------------------------------
    logic [TAG_W-1:0] spec_int_rat [0:1][0:31];
    logic [TAG_W-1:0] spec_fp_rat  [0:1][0:31];
    logic [TAG_W-1:0] arch_int_rat [0:1][0:31];
    logic [TAG_W-1:0] arch_fp_rat  [0:1][0:31];

    logic [TAG_W-1:0]     ckpt_int_rat    [0:1][0:NUM_CKPTS-1][0:31];
    logic [TAG_W-1:0]     ckpt_fp_rat     [0:1][0:NUM_CKPTS-1][0:31];
    logic [NUM_CKPTS-1:0] ckpt_older_mask [0:1][0:NUM_CKPTS-1];
    logic [NUM_CKPTS-1:0] ckpt_busy_q     [0:1];

    // ------------------------------------------------------------------------
    // 2. Unified Shared Free-List Bitmaps & Per-Hart / Per-Ckpt Ownership Bitmaps
    // ------------------------------------------------------------------------
    logic [INT_PRF_ENTRIES-1:0] int_free_q;
    logic [INT_PRF_ENTRIES-1:0] int_spec_own_q [0:1];
    logic [INT_PRF_ENTRIES-1:0] int_ckpt_own_q [0:1][0:NUM_CKPTS-1];

    logic [FP_PRF_ENTRIES-1:0]  fp_free_q;
    logic [FP_PRF_ENTRIES-1:0]  fp_spec_own_q  [0:1];
    logic [FP_PRF_ENTRIES-1:0]  fp_ckpt_own_q  [0:1][0:NUM_CKPTS-1];

    // ------------------------------------------------------------------------
    // 3. Exact 12x8-Bit Chunk Find-First-4 Free-List Allocators (INT & FP)
    // ------------------------------------------------------------------------
    logic [2:0]       int_chunk_cnt [0:INT_CHUNKS-1];
    logic [2:0]       int_chunk_pos [0:INT_CHUNKS-1][0:3];
    logic [2:0]       int_pfx       [0:INT_CHUNKS];
    logic [TAG_W-1:0] int_slot_tag  [0:3];

    logic [2:0]       fp_chunk_cnt  [0:FP_CHUNKS-1];
    logic [2:0]       fp_chunk_pos  [0:FP_CHUNKS-1][0:3];
    logic [2:0]       fp_pfx        [0:FP_CHUNKS];
    logic [TAG_W-1:0] fp_slot_tag   [0:3];

    always_comb begin
        logic [2:0] cnt;
        logic [3:0] psum;
        logic [1:0] loc;

        // --- INT Free-List Find-First-4 ---
        int_pfx[0] = 3'd0;
        for (int g = 0; g < INT_CHUNKS; g++) begin
            cnt = 3'd0;
            for (int s = 0; s < 4; s++) int_chunk_pos[g][s] = 3'd0;
            for (int b = 0; b < 8; b++) begin
                if (int_free_q[g*8 + b] && (cnt < 3'd4)) begin
                    int_chunk_pos[g][cnt[1:0]] = b[2:0];
                    cnt = cnt + 3'd1;
                end
            end
            int_chunk_cnt[g] = cnt;
            psum             = {1'b0, int_pfx[g]} + {1'b0, cnt};
            int_pfx[g+1]     = (psum > 4'd4) ? 3'd4 : psum[2:0];
        end

        loc = 2'd0;
        for (int s = 0; s < 4; s++) begin
            int_slot_tag[s] = 7'd0;
            for (int g = 0; g < INT_CHUNKS; g++) begin
                if (({1'b0, int_pfx[g]} <= s[3:0]) &&
                    (({1'b0, int_pfx[g]} + {1'b0, int_chunk_cnt[g]}) > s[3:0])) begin
                    loc = s[1:0] - int_pfx[g][1:0];
                    int_slot_tag[s] = {g[3:0], int_chunk_pos[g][loc]};
                end
            end
        end

        // --- FP Free-List Find-First-4 ---
        fp_pfx[0] = 3'd0;
        for (int g = 0; g < FP_CHUNKS; g++) begin
            cnt = 3'd0;
            for (int s = 0; s < 4; s++) fp_chunk_pos[g][s] = 3'd0;
            for (int b = 0; b < 8; b++) begin
                if (fp_free_q[g*8 + b] && (cnt < 3'd4)) begin
                    fp_chunk_pos[g][cnt[1:0]] = b[2:0];
                    cnt = cnt + 3'd1;
                end
            end
            fp_chunk_cnt[g] = cnt;
            psum            = {1'b0, fp_pfx[g]} + {1'b0, cnt};
            fp_pfx[g+1]     = (psum > 4'd4) ? 3'd4 : psum[2:0];
        end

        for (int s = 0; s < 4; s++) begin
            fp_slot_tag[s] = 7'd0;
            for (int g = 0; g < FP_CHUNKS; g++) begin
                if (({1'b0, fp_pfx[g]} <= s[3:0]) &&
                    (({1'b0, fp_pfx[g]} + {1'b0, fp_chunk_cnt[g]}) > s[3:0])) begin
                    loc = s[1:0] - fp_pfx[g][1:0];
                    fp_slot_tag[s] = {g[3:0], fp_chunk_pos[g][loc]};
                end
            end
        end
    end

    // Diagnostic free-register counts (off critical allocation path)
    always_comb begin
        int_fl_free_cnt = 7'd0;
        for (int p = 0; p < INT_PRF_ENTRIES; p++) begin
            int_fl_free_cnt = int_fl_free_cnt + {6'd0, int_free_q[p]};
        end
        fp_fl_free_cnt = 7'd0;
        for (int p = 0; p < FP_PRF_ENTRIES; p++) begin
            fp_fl_free_cnt = fp_fl_free_cnt + {6'd0, fp_free_q[p]};
        end
    end
    assign ckpt_busy_out = {ckpt_busy_q[1], ckpt_busy_q[0]};

    // ------------------------------------------------------------------------
    // 4. Per-Lane Unpacking & Allocation Demand Calculation (for h_rn)
    // ------------------------------------------------------------------------
    logic [4:0] rs1_arch [0:3];
    logic [4:0] rs2_arch [0:3];
    logic [4:0] rs3_arch [0:3];
    logic [4:0] rd_arch  [0:3];
    logic [3:0] eff_int_we;
    logic [3:0] eff_fp_we;
    logic [3:0] eff_br_req;

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            rs1_arch[k]   = rn_rs1_arch[k*5 +: 5];
            rs2_arch[k]   = rn_rs2_arch[k*5 +: 5];
            rs3_arch[k]   = rn_rs3_arch[k*5 +: 5];
            rd_arch[k]    = rn_rd_arch[k*5 +: 5];
            eff_int_we[k] = rn_valid[k] && rn_rd_we[k] && !rn_rd_is_fp[k] && (rd_arch[k] != 5'd0);
            eff_fp_we[k]  = rn_valid[k] && rn_rd_we[k] &&  rn_rd_is_fp[k];
            eff_br_req[k] = rn_valid[k] && rn_is_branch[k];
        end
    end

    logic [1:0] int_pop_off [0:3];
    logic [1:0] fp_pop_off  [0:3];
    logic [2:0] req_int_cnt;
    logic [2:0] req_fp_cnt;
    logic [2:0] req_ckpt_cnt;

    always_comb begin
        int_pop_off[0] = 2'd0;
        int_pop_off[1] = {1'b0, eff_int_we[0]};
        int_pop_off[2] = {1'b0, eff_int_we[0]} + {1'b0, eff_int_we[1]};
        int_pop_off[3] = {1'b0, eff_int_we[0]} + {1'b0, eff_int_we[1]} + {1'b0, eff_int_we[2]};
        req_int_cnt    = {2'b00, eff_int_we[0]} + {2'b00, eff_int_we[1]} +
                         {2'b00, eff_int_we[2]} + {2'b00, eff_int_we[3]};

        fp_pop_off[0]  = 2'd0;
        fp_pop_off[1]  = {1'b0, eff_fp_we[0]};
        fp_pop_off[2]  = {1'b0, eff_fp_we[0]} + {1'b0, eff_fp_we[1]};
        fp_pop_off[3]  = {1'b0, eff_fp_we[0]} + {1'b0, eff_fp_we[1]} + {1'b0, eff_fp_we[2]};
        req_fp_cnt     = {2'b00, eff_fp_we[0]} + {2'b00, eff_fp_we[1]} +
                         {2'b00, eff_fp_we[2]} + {2'b00, eff_fp_we[3]};

        req_ckpt_cnt   = {2'b00, eff_br_req[0]} + {2'b00, eff_br_req[1]} +
                         {2'b00, eff_br_req[2]} + {2'b00, eff_br_req[3]};
    end

    wire [2:0] free_ckpt_cnt = {2'b00, !ckpt_busy_q[h_rn][0]} + {2'b00, !ckpt_busy_q[h_rn][1]} +
                               {2'b00, !ckpt_busy_q[h_rn][2]} + {2'b00, !ckpt_busy_q[h_rn][3]};

    wire int_fl_avail    = (int_pfx[INT_CHUNKS] >= req_int_cnt);
    wire fp_fl_avail     = (fp_pfx[FP_CHUNKS]   >= req_fp_cnt);
    wire ckpt_avail      = (free_ckpt_cnt       >= req_ckpt_cnt);
    wire br_mispred_fire = br_resolve_valid && br_resolve_mispred &&
                           !(trap_flush_valid && (h_trap == h_br));
    wire br_clear_fire   = br_resolve_valid && !br_resolve_mispred &&
                           !(trap_flush_valid && (h_trap == h_br));

    // Only a flush targeting h_rn blocks h_rn's rename; sibling-hart flushes do NOT stall h_rn
    wire rn_blocked_by_flush = (trap_flush_valid && (h_trap == h_rn)) ||
                               (br_mispred_fire  && (h_br   == h_rn));

    assign stall_fl_empty  = (rn_valid != 4'b0000) && (!int_fl_avail || !fp_fl_avail);
    assign stall_ckpt_full = (rn_valid != 4'b0000) && !ckpt_avail;
    assign rn_ready        = rn_disp_ready && int_fl_avail && fp_fl_avail && ckpt_avail &&
                             !rn_blocked_by_flush;
    assign rn_out_valid    = rn_ready ? rn_valid : 4'b0000;
    wire   rn_fire         = (rn_valid != 4'b0000) && rn_ready;

    // ------------------------------------------------------------------------
    // 5. Checkpoint Slot Assignment Across Up To 4 Branches in Same Bundle
    // ------------------------------------------------------------------------
    logic [1:0]           lane_ckpt_id     [0:3];
    logic [NUM_CKPTS-1:0] lane_post_bmask  [0:3];
    logic [NUM_CKPTS-1:0] ckpt_alloc_en;
    logic [1:0]           ckpt_alloc_lane  [0:NUM_CKPTS-1];
    logic [NUM_CKPTS-1:0] ckpt_alloc_older [0:NUM_CKPTS-1];

    always_comb begin
        logic [NUM_CKPTS-1:0] cur_busy;
        logic [1:0]           chosen_slot;
        logic                 found_slot;

        cur_busy      = ckpt_busy_q[h_rn];
        chosen_slot   = 2'd0;
        found_slot    = 1'b0;
        ckpt_alloc_en = '0;
        for (int c = 0; c < NUM_CKPTS; c++) begin
            ckpt_alloc_lane[c]  = 2'd0;
            ckpt_alloc_older[c] = '0;
        end
        for (int k = 0; k < 4; k++) begin
            lane_ckpt_id[k]    = 2'd0;
            lane_post_bmask[k] = '0;
        end

        for (int k = 0; k < 4; k++) begin
            if (eff_br_req[k]) begin
                chosen_slot = 2'd0;
                found_slot  = 1'b0;
                for (int c = 0; c < NUM_CKPTS; c++) begin
                    if (!cur_busy[c] && !found_slot) begin
                        chosen_slot = c[1:0];
                        found_slot  = 1'b1;
                    end
                end
                lane_ckpt_id[k] = chosen_slot;
                if (found_slot) begin
                    ckpt_alloc_en[chosen_slot]    = 1'b1;
                    ckpt_alloc_lane[chosen_slot]  = k[1:0];
                    ckpt_alloc_older[chosen_slot] = cur_busy;
                    cur_busy[chosen_slot]         = 1'b1;
                end
            end
            lane_post_bmask[k] = cur_busy;
        end
    end

    // ------------------------------------------------------------------------
    // 6. 4-Lane Rename Cascade (6-Pair RAW/WAW) & Allocation Bitmasks
    // ------------------------------------------------------------------------
    logic [TAG_W-1:0] pop_int_prd [0:3];
    logic [TAG_W-1:0] pop_fp_prd  [0:3];
    logic [TAG_W-1:0] int_rat_after [0:3][0:31];
    logic [TAG_W-1:0] fp_rat_after  [0:3][0:31];

    logic [INT_PRF_ENTRIES-1:0] rn_int_alloc_mask;
    logic [FP_PRF_ENTRIES-1:0]  rn_fp_alloc_mask;
    logic [INT_PRF_ENTRIES-1:0] rn_int_after_lane [0:3];
    logic [FP_PRF_ENTRIES-1:0]  rn_fp_after_lane  [0:3];

    always_comb begin
        logic [TAG_W-1:0] tmp_int_rat [0:31];
        logic [TAG_W-1:0] tmp_fp_rat  [0:31];

        for (int k = 0; k < 4; k++) begin
            pop_int_prd[k] = int_slot_tag[int_pop_off[k]];
            pop_fp_prd[k]  = fp_slot_tag[fp_pop_off[k]];
        end

        for (int r = 0; r < 32; r++) begin
            tmp_int_rat[r] = spec_int_rat[h_rn][r];
            tmp_fp_rat[r]  = spec_fp_rat[h_rn][r];
        end

        for (int k = 0; k < 4; k++) begin
            rn_prs1[k*7 +: 7] = rn_rs1_is_fp[k]
                                ? tmp_fp_rat[rs1_arch[k]]
                                : tmp_int_rat[rs1_arch[k]];
            rn_prs2[k*7 +: 7] = rn_rs2_is_fp[k]
                                ? tmp_fp_rat[rs2_arch[k]]
                                : tmp_int_rat[rs2_arch[k]];
            rn_prs3[k*7 +: 7] = rn_rs3_valid[k]
                                ? tmp_fp_rat[rs3_arch[k]]
                                : 7'd0;

            if (eff_int_we[k]) begin
                rn_alloc_rd[k]          = 1'b1;
                rn_prd_new[k*7 +: 7]    = pop_int_prd[k];
                rn_prd_old[k*7 +: 7]    = tmp_int_rat[rd_arch[k]];
                tmp_int_rat[rd_arch[k]] = pop_int_prd[k];
            end else if (eff_fp_we[k]) begin
                rn_alloc_rd[k]          = 1'b1;
                rn_prd_new[k*7 +: 7]    = pop_fp_prd[k];
                rn_prd_old[k*7 +: 7]    = tmp_fp_rat[rd_arch[k]];
                tmp_fp_rat[rd_arch[k]]  = pop_fp_prd[k];
            end else begin
                rn_alloc_rd[k]          = 1'b0;
                rn_prd_new[k*7 +: 7]    = 7'd0;
                rn_prd_old[k*7 +: 7]    = 7'd0;
            end

            rn_ckpt_id[k*2 +: 2]   = lane_ckpt_id[k];
            rn_ckpt_mask[k*4 +: 4] = lane_post_bmask[k];

            for (int r = 0; r < 32; r++) begin
                int_rat_after[k][r] = tmp_int_rat[r];
                fp_rat_after[k][r]  = tmp_fp_rat[r];
            end
        end

        // Build full-bundle and strictly-younger-than-lane-L allocation masks
        rn_int_alloc_mask = '0;
        rn_fp_alloc_mask  = '0;
        for (int l = 0; l < 4; l++) begin
            rn_int_after_lane[l] = '0;
            rn_fp_after_lane[l]  = '0;
        end
        if (rn_fire) begin
            for (int k = 0; k < 4; k++) begin
                if (eff_int_we[k]) begin
                    rn_int_alloc_mask[pop_int_prd[k]] = 1'b1;
                    for (int l = 0; l < 4; l++) begin
                        if (k > l) rn_int_after_lane[l][pop_int_prd[k]] = 1'b1;
                    end
                end
                if (eff_fp_we[k]) begin
                    rn_fp_alloc_mask[pop_fp_prd[k]] = 1'b1;
                    for (int l = 0; l < 4; l++) begin
                        if (k > l) rn_fp_after_lane[l][pop_fp_prd[k]] = 1'b1;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 7. Commit, Trap & Branch Reclaim Bitmask Precomputation
    // ------------------------------------------------------------------------
    logic [4:0]                 c_rd_arch  [0:3];
    logic [TAG_W-1:0]           c_prd_new  [0:3];
    logic [TAG_W-1:0]           c_prd_old  [0:3];
    logic [3:0]                 c_int_we;
    logic [3:0]                 c_fp_we;
    logic [INT_PRF_ENTRIES-1:0] c_int_new_mask;
    logic [INT_PRF_ENTRIES-1:0] c_int_old_mask;
    logic [FP_PRF_ENTRIES-1:0]  c_fp_new_mask;
    logic [FP_PRF_ENTRIES-1:0]  c_fp_old_mask;

    logic [TAG_W-1:0]           arch_int_rat_next [0:1][0:31];
    logic [TAG_W-1:0]           arch_fp_rat_next  [0:1][0:31];

    logic [INT_PRF_ENTRIES-1:0] trap_int_reclaim_mask;
    logic [FP_PRF_ENTRIES-1:0]  trap_fp_reclaim_mask;
    logic [INT_PRF_ENTRIES-1:0] br_int_reclaim_mask;
    logic [FP_PRF_ENTRIES-1:0]  br_fp_reclaim_mask;

    always_comb begin
        c_int_new_mask = '0;
        c_int_old_mask = '0;
        c_fp_new_mask  = '0;
        c_fp_old_mask  = '0;

        for (int m = 0; m < 4; m++) begin
            c_rd_arch[m] = comm_rd_arch[m*5 +: 5];
            c_prd_new[m] = comm_prd_new[m*7 +: 7];
            c_prd_old[m] = comm_prd_old[m*7 +: 7];
            c_int_we[m]  = comm_valid[m] && comm_rd_we[m] && !comm_rd_is_fp[m] && (c_rd_arch[m] != 5'd0);
            c_fp_we[m]   = comm_valid[m] && comm_rd_we[m] &&  comm_rd_is_fp[m];
            if (c_int_we[m]) begin
                c_int_new_mask[c_prd_new[m]] = 1'b1;
                c_int_old_mask[c_prd_old[m]] = 1'b1;
            end
            if (c_fp_we[m]) begin
                c_fp_new_mask[c_prd_new[m]]  = 1'b1;
                c_fp_old_mask[c_prd_old[m]]  = 1'b1;
            end
        end

        for (int h = 0; h < 2; h++) begin
            for (int r = 0; r < 32; r++) begin
                arch_int_rat_next[h][r] = arch_int_rat[h][r];
                arch_fp_rat_next[h][r]  = arch_fp_rat[h][r];
            end
            if (h_cm == h[0]) begin
                for (int m = 0; m < 4; m++) begin
                    if (c_int_we[m]) arch_int_rat_next[h][c_rd_arch[m]] = c_prd_new[m];
                    if (c_fp_we[m])  arch_fp_rat_next[h][c_rd_arch[m]]  = c_prd_new[m];
                end
            end
        end

        // Trap/serial flush reclaims all uncommitted speculative regs of h_trap
        // EXCEPT any prd_new retiring on this exact same cycle (e.g. CSRRW satp serial flush).
        if (trap_flush_valid) begin
            trap_int_reclaim_mask = int_spec_own_q[h_trap] & ~((h_cm == h_trap) ? c_int_new_mask : '0);
            trap_fp_reclaim_mask  = fp_spec_own_q[h_trap]  & ~((h_cm == h_trap) ? c_fp_new_mask  : '0);
        end else begin
            trap_int_reclaim_mask = '0;
            trap_fp_reclaim_mask  = '0;
        end

        // Branch mispredict reclaims all regs allocated strictly after br_resolve_ckpt_id on h_br
        if (br_mispred_fire) begin
            br_int_reclaim_mask = int_ckpt_own_q[h_br][br_resolve_ckpt_id] &
                                  ~((h_cm == h_br) ? c_int_new_mask : '0);
            br_fp_reclaim_mask  = fp_ckpt_own_q[h_br][br_resolve_ckpt_id] &
                                  ~((h_cm == h_br) ? c_fp_new_mask  : '0);
        end else begin
            br_int_reclaim_mask = '0;
            br_fp_reclaim_mask  = '0;
        end
    end

    // ------------------------------------------------------------------------
    // 8. Sequential State Updates (Reset + Per-Hart Commit/Trap/Branch/Rename)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            // Hart 0 INT: x0->p0, x1..x31->p1..p31; Hart 1 INT: x0->p0, x1..x31->p32..p62
            // Hart 0 FP : f0..f31->p0..p31;         Hart 1 FP : f0..f31->p32..p63
            for (int r = 0; r < 32; r++) begin
                spec_int_rat[0][r] <= r[TAG_W-1:0];
                arch_int_rat[0][r] <= r[TAG_W-1:0];
                spec_int_rat[1][r] <= (r == 0) ? 7'd0 : (7'd31 + r[TAG_W-1:0]);
                arch_int_rat[1][r] <= (r == 0) ? 7'd0 : (7'd31 + r[TAG_W-1:0]);

                spec_fp_rat[0][r]  <= r[TAG_W-1:0];
                arch_fp_rat[0][r]  <= r[TAG_W-1:0];
                spec_fp_rat[1][r]  <= 7'd32 + r[TAG_W-1:0];
                arch_fp_rat[1][r]  <= 7'd32 + r[TAG_W-1:0];
            end

            // Free bitmaps: INT p63..p95 free (33 regs in 2-hart, p32..p95 in 1-hart);
            //               FP  p64..p95 free (32 regs in 2-hart, p32..p95 in 1-hart)
            for (int p = 0; p < INT_PRF_ENTRIES; p++) begin
                int_free_q[p] <= (NUM_HARTS > 1) ? (p >= 63) : (p >= 32);
            end
            for (int p = 0; p < FP_PRF_ENTRIES; p++) begin
                fp_free_q[p] <= (NUM_HARTS > 1) ? (p >= 64) : (p >= 32);
            end

            for (int h = 0; h < 2; h++) begin
                int_spec_own_q[h] <= '0;
                fp_spec_own_q[h]  <= '0;
                ckpt_busy_q[h]    <= '0;
                for (int c = 0; c < NUM_CKPTS; c++) begin
                    ckpt_older_mask[h][c] <= '0;
                    int_ckpt_own_q[h][c]  <= '0;
                    fp_ckpt_own_q[h][c]   <= '0;
                end
            end
        end else begin
            // --- A. Always Apply Unified Shared Free-List Bitmap Update ---
            int_free_q <= (int_free_q & ~rn_int_alloc_mask) |
                          c_int_old_mask | trap_int_reclaim_mask | br_int_reclaim_mask;
            fp_free_q  <= (fp_free_q  & ~rn_fp_alloc_mask)  |
                          c_fp_old_mask  | trap_fp_reclaim_mask  | br_fp_reclaim_mask;

            // --- B. Per-Hart Arch RAT, Spec RAT, Ownership & Checkpoint Updates ---
            for (int h = 0; h < 2; h++) begin
                // Arch RAT always advances on commit for hart h
                for (int r = 0; r < 32; r++) begin
                    arch_int_rat[h][r] <= arch_int_rat_next[h][r];
                    arch_fp_rat[h][r]  <= arch_fp_rat_next[h][r];
                end

                if (trap_flush_valid && (h_trap == h[0])) begin
                    // Precise Trap / Replay / Serial Flush on Hart h
                    for (int r = 0; r < 32; r++) begin
                        spec_int_rat[h][r] <= arch_int_rat_next[h][r];
                        spec_fp_rat[h][r]  <= arch_fp_rat_next[h][r];
                    end
                    int_spec_own_q[h] <= '0;
                    fp_spec_own_q[h]  <= '0;
                    ckpt_busy_q[h]    <= '0;
                    for (int c = 0; c < NUM_CKPTS; c++) begin
                        ckpt_older_mask[h][c] <= '0;
                        int_ckpt_own_q[h][c]  <= '0;
                        fp_ckpt_own_q[h][c]   <= '0;
                    end
                end else if (br_mispred_fire && (h_br == h[0])) begin
                    // Branch Mispredict Rollback on Hart h
                    for (int r = 0; r < 32; r++) begin
                        spec_int_rat[h][r] <= ckpt_int_rat[h][br_resolve_ckpt_id][r];
                        spec_fp_rat[h][r]  <= ckpt_fp_rat[h][br_resolve_ckpt_id][r];
                    end
                    int_spec_own_q[h] <= int_spec_own_q[h] &
                                         ~br_int_reclaim_mask &
                                         ~((h_cm == h[0]) ? c_int_new_mask : '0);
                    fp_spec_own_q[h]  <= fp_spec_own_q[h] &
                                         ~br_fp_reclaim_mask &
                                         ~((h_cm == h[0]) ? c_fp_new_mask : '0);
                    ckpt_busy_q[h]    <= ckpt_older_mask[h][br_resolve_ckpt_id];
                    for (int c = 0; c < NUM_CKPTS; c++) begin
                        if (!ckpt_older_mask[h][br_resolve_ckpt_id][c]) begin
                            ckpt_older_mask[h][c] <= '0;
                            int_ckpt_own_q[h][c]  <= '0;
                            fp_ckpt_own_q[h][c]   <= '0;
                        end else begin
                            int_ckpt_own_q[h][c] <= int_ckpt_own_q[h][c] &
                                                    ~br_int_reclaim_mask &
                                                    ~((h_cm == h[0]) ? c_int_new_mask : '0);
                            fp_ckpt_own_q[h][c]  <= fp_ckpt_own_q[h][c] &
                                                    ~br_fp_reclaim_mask &
                                                    ~((h_cm == h[0]) ? c_fp_new_mask : '0);
                        end
                    end
                end else begin
                    // Normal Operation on Hart h: Commit Clear + Correct Branch Clear + Rename Alloc
                    logic [NUM_CKPTS-1:0]       next_cb;
                    logic [INT_PRF_ENTRIES-1:0] cm_int_clr;
                    logic [FP_PRF_ENTRIES-1:0]  cm_fp_clr;
                    logic                       do_rn_h;
                    logic                       do_br_clr_h;

                    next_cb     = ckpt_busy_q[h];
                    cm_int_clr  = (h_cm == h[0]) ? c_int_new_mask : '0;
                    cm_fp_clr   = (h_cm == h[0]) ? c_fp_new_mask  : '0;
                    do_rn_h     = rn_fire && (h_rn == h[0]);
                    do_br_clr_h = br_clear_fire && (h_br == h[0]);

                    int_spec_own_q[h] <= (int_spec_own_q[h] & ~cm_int_clr) | (do_rn_h ? rn_int_alloc_mask : '0);
                    fp_spec_own_q[h]  <= (fp_spec_own_q[h]  & ~cm_fp_clr)  | (do_rn_h ? rn_fp_alloc_mask  : '0);

                    if (do_br_clr_h) begin
                        next_cb[br_resolve_ckpt_id] = 1'b0;
                    end

                    for (int c = 0; c < NUM_CKPTS; c++) begin
                        if (do_rn_h && ckpt_alloc_en[c]) begin
                            next_cb[c]            = 1'b1;
                            ckpt_older_mask[h][c] <= do_br_clr_h
                                                     ? (ckpt_alloc_older[c] & ~(4'b0001 << br_resolve_ckpt_id))
                                                     : ckpt_alloc_older[c];
                            // New checkpoint at lane L owns ONLY allocations from strictly younger lanes > L
                            int_ckpt_own_q[h][c]  <= rn_int_after_lane[ckpt_alloc_lane[c]];
                            fp_ckpt_own_q[h][c]   <= rn_fp_after_lane[ckpt_alloc_lane[c]];
                        end else if (do_br_clr_h && (br_resolve_ckpt_id == c[1:0])) begin
                            ckpt_older_mask[h][c] <= '0;
                            int_ckpt_own_q[h][c]  <= '0;
                            fp_ckpt_own_q[h][c]   <= '0;
                        end else begin
                            if (do_br_clr_h) begin
                                ckpt_older_mask[h][c][br_resolve_ckpt_id] <= 1'b0;
                            end
                            if (ckpt_busy_q[h][c]) begin
                                int_ckpt_own_q[h][c] <= (int_ckpt_own_q[h][c] & ~cm_int_clr) |
                                                        (do_rn_h ? rn_int_alloc_mask : '0);
                                fp_ckpt_own_q[h][c]  <= (fp_ckpt_own_q[h][c]  & ~cm_fp_clr)  |
                                                        (do_rn_h ? rn_fp_alloc_mask  : '0);
                            end
                        end
                    end

                    if (do_rn_h) begin
                        for (int r = 0; r < 32; r++) begin
                            spec_int_rat[h][r] <= int_rat_after[3][r];
                            spec_fp_rat[h][r]  <= fp_rat_after[3][r];
                        end
                    end

                    ckpt_busy_q[h] <= next_cb;
                end
            end
        end
    end

    // --- Unreset Bulk Checkpoint RAT Arrays (Gated by ckpt_busy_q) ---
    always_ff @(posedge clk) begin
        if (!reset && rn_fire) begin
            for (int c = 0; c < NUM_CKPTS; c++) begin
                if (ckpt_alloc_en[c]) begin
                    for (int r = 0; r < 32; r++) begin
                        ckpt_int_rat[h_rn][c][r] <= int_rat_after[ckpt_alloc_lane[c]][r];
                        ckpt_fp_rat[h_rn][c][r]  <= fp_rat_after[ckpt_alloc_lane[c]][r];
                    end
                end
            end
        end
    end

`ifdef FORMAL
    localparam int H_MAX = (NUM_HARTS > 1) ? 2 : 1;
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic f_prev_reset;
    logic f_prev_trap_flush;
    logic f_prev_trap_hart;

    always @(posedge clk) begin
        f_past_valid      <= 1'b1;
        f_prev_reset      <= reset;
        f_prev_trap_flush <= trap_flush_valid;
        f_prev_trap_hart  <= h_trap;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end
        if (!reset) begin
            // 1. x0 hardwired zero invariant on BOTH harts & never free/spec-owned
            for (int h = 0; h < H_MAX; h++) begin
                assert(spec_int_rat[h][0] == 7'd0);
                assert(arch_int_rat[h][0] == 7'd0);
                assert(int_spec_own_q[h][0] == 1'b0);
            end
            assert(int_free_q[0] == 1'b0);

            // 2. Pairwise disjointness: no register is simultaneously free and spec-owned,
            //    nor spec-owned by both harts simultaneously
            assert((int_free_q & int_spec_own_q[0]) == '0);
            assert((int_free_q & int_spec_own_q[1]) == '0);
            assert((int_spec_own_q[0] & int_spec_own_q[1]) == '0);
            assert((fp_free_q  & fp_spec_own_q[0])  == '0);
            assert((fp_free_q  & fp_spec_own_q[1])  == '0);
            assert((fp_spec_own_q[0]  & fp_spec_own_q[1])  == '0);

            // 3. 1-cycle trap recovery syncs Spec RAT identically to Arch RAT for flushed hart
            if (f_past_valid && f_prev_trap_flush && !f_prev_reset) begin
                assert(ckpt_busy_q[f_prev_trap_hart]    == 4'b0000);
                assert(int_spec_own_q[f_prev_trap_hart] == '0);
                assert(fp_spec_own_q[f_prev_trap_hart]  == '0);
                for (int r = 0; r < 32; r++) begin
                    assert(spec_int_rat[f_prev_trap_hart][r] == arch_int_rat[f_prev_trap_hart][r]);
                    assert(spec_fp_rat[f_prev_trap_hart][r]  == arch_fp_rat[f_prev_trap_hart][r]);
                end
            end
        end
    end
`endif

endmodule
