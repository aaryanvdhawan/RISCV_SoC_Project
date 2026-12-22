`timescale 1ns/1ps
// ============================================================================
// RenameUnit.sv — 4-Wide Register Renaming Unit (Stage 4: RN)
// ============================================================================
// Implements 4-wide Out-of-Order register renaming for the 10-stage RV32IMFD
// core with zero-leak physical register reclamation:
//   - Speculative RAT (32 INT -> 7b p0..p79; 32 FP -> 6b p0..p63) with full
//     6-pair intra-bundle RAW and WAW dependency bypass (0->1..3, 1->2..3, 2->3).
//   - x0 is hardwired to INT p0 (writes to x0 never allocate a physical reg);
//     f0 is a normal writable FP register.
//   - 4-slot Branch Checkpoint Array saving post-branch Speculative RAT,
//     Free-List head pointers, and older-checkpoint dependency masks for
//     1-cycle mispredict recovery (stalls Rename when all 4 checkpoints busy).
//   - Architected RAT + `arch_fl_head` pointers updated at 4-wide ROB commit
//     for 1-cycle precise trap recovery.
//   - Power-of-2 64-slot circular-FIFO Free Lists for INT (48 initially free:
//     p32..p79) and FP (32 initially free: p32..p63) — strictly larger than max
//     free count so wrap-around is unambiguous and checkpoint rollback never
//     loses or duplicates physical registers.
// ============================================================================

module RenameUnit #(
    parameter int INT_PRF_ENTRIES = 80, // Number of INT physical registers (p0..p79; 48 free)
    parameter int FP_PRF_ENTRIES  = 64, // Number of FP physical registers (p0..p63; 32 free)
    parameter int FL_DEPTH        = 64, // Power-of-2 circular Free List FIFO depth (> max free)
    parameter int NUM_CKPTS       = 4   // Number of speculative branch checkpoints
) (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset

    // --- 4-Wide Decode Input Bundle (from ID stage; lane k at [k*W +: W]) ---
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
    output logic [27:0]  rn_prs1,             // 4 x 7-bit physical rs1 tags (FP zero-extended in bit 6)
    output logic [27:0]  rn_prs2,             // 4 x 7-bit physical rs2 tags (FP zero-extended in bit 6)
    output logic [23:0]  rn_prs3,             // 4 x 6-bit physical FP rs3 tags (0 when !rn_rs3_valid)
    output logic [27:0]  rn_prd_new,          // 4 x 7-bit newly allocated physical rd tags (0 if no alloc)
    output logic [27:0]  rn_prd_old,          // 4 x 7-bit previous physical rd tags for commit reclaim
    output logic [3:0]   rn_alloc_rd,         // 1 if lane k actually allocated a new physical register
    output logic [7:0]   rn_ckpt_id,          // 4 x 2-bit allocated checkpoint ID for each branch lane
    output logic [15:0]  rn_ckpt_mask,        // 4 x 4-bit active speculative branch mask per lane (post-lane)

    // --- Branch Resolution & Mispredict Recovery (from EX stage) ---
    input  logic         br_resolve_valid,    // High when a checkpointed branch resolves in EX
    input  logic         br_resolve_mispred,  // High on branch mispredict (restores checkpoint)
    input  logic [1:0]   br_resolve_ckpt_id,  // Checkpoint slot ID of the resolving branch

    // --- 4-Wide Commit & Precise Trap Recovery (from ROB CM stage) ---
    input  logic [3:0]   comm_valid,          // Valid retiring lanes [3:0] (lane 0 oldest)
    input  logic [3:0]   comm_rd_we,          // 1 if retiring lane wrote a destination register
    input  logic [3:0]   comm_rd_is_fp,       // 1 if retiring lane destination is FP, 0 if INT
    input  logic [19:0]  comm_rd_arch,        // 4 x 5-bit retiring architectural rd indices
    input  logic [27:0]  comm_prd_new,        // 4 x 7-bit retiring new physical rd tags
    input  logic [27:0]  comm_prd_old,        // 4 x 7-bit retiring old physical rd tags to reclaim
    input  logic         trap_flush_valid,    // High on precise trap/pipeline flush (restores Arch RAT & FL)

    // --- Status & Stall Diagnostics ---
    output logic         stall_fl_empty,      // High when incoming bundle stalls due to Free List exhaustion
    output logic         stall_ckpt_full,     // High when incoming bundle stalls due to 4 checkpoints full
    output logic [5:0]   int_fl_free_cnt,     // Current number of free INT physical registers [0..48]
    output logic [5:0]   fp_fl_free_cnt,      // Current number of free FP physical registers [0..32]
    output logic [3:0]   ckpt_busy_out        // Current 4-bit bitmap of occupied branch checkpoint slots
);

    localparam int INT_TAG_W    = 7;                    // 7-bit physical tag for up to 128 INT regs (0..79)
    localparam int FP_TAG_W     = 6;                    // 6-bit physical tag for up to 64 FP regs (0..63)
    localparam int FL_PTR_W     = $clog2(FL_DEPTH);     // 6 bits for FL_DEPTH=64
    localparam int INT_INIT_FREE = INT_PRF_ENTRIES - 32;// 48 initially free INT regs (p32..p79)
    localparam int FP_INIT_FREE  = FP_PRF_ENTRIES  - 32;// 32 initially free FP regs (p32..p63)

    // ------------------------------------------------------------------------
    // 1. Speculative RAT, Architected RAT & 4-Slot Branch Checkpoint Storage
    // ------------------------------------------------------------------------
    logic [INT_TAG_W-1:0] spec_int_rat [0:31];
    logic [FP_TAG_W-1:0]  spec_fp_rat  [0:31];

    logic [INT_TAG_W-1:0] arch_int_rat [0:31];
    logic [FP_TAG_W-1:0]  arch_fp_rat  [0:31];

    logic [INT_TAG_W-1:0] ckpt_int_rat     [0:NUM_CKPTS-1][0:31];
    logic [FP_TAG_W-1:0]  ckpt_fp_rat      [0:NUM_CKPTS-1][0:31];
    logic [FL_PTR_W-1:0]  ckpt_int_fl_head [0:NUM_CKPTS-1];
    logic [FL_PTR_W-1:0]  ckpt_fp_fl_head  [0:NUM_CKPTS-1];
    logic [NUM_CKPTS-1:0] ckpt_older_mask  [0:NUM_CKPTS-1]; // Checkpoints strictly older than slot c
    logic [NUM_CKPTS-1:0] ckpt_busy_q;

    // ------------------------------------------------------------------------
    // 2. Circular-FIFO Free Lists (INT: 48 free in 64 slots; FP: 32 free in 64)
    // ------------------------------------------------------------------------
    logic [INT_TAG_W-1:0] int_fl_mem [0:FL_DEPTH-1];
    logic [FL_PTR_W-1:0]  spec_int_fl_head_q;
    logic [FL_PTR_W-1:0]  arch_int_fl_head_q;
    logic [FL_PTR_W-1:0]  int_fl_tail_q;

    logic [FP_TAG_W-1:0]  fp_fl_mem [0:FL_DEPTH-1];
    logic [FL_PTR_W-1:0]  spec_fp_fl_head_q;
    logic [FL_PTR_W-1:0]  arch_fp_fl_head_q;
    logic [FL_PTR_W-1:0]  fp_fl_tail_q;

    // ------------------------------------------------------------------------
    // 3. Per-Lane Unpacking & Allocation Demand Calculation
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

    // Prefix popcounts for INT Free List, FP Free List, and Branch Checkpoints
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

    // Free List occupancy (strictly < FL_DEPTH=64, so modulo-64 diff is exact)
    assign int_fl_free_cnt = int_fl_tail_q - spec_int_fl_head_q;
    assign fp_fl_free_cnt  = fp_fl_tail_q  - spec_fp_fl_head_q;
    assign ckpt_busy_out   = ckpt_busy_q;

    // Count currently free branch checkpoints
    wire [2:0] free_ckpt_cnt = {2'b00, !ckpt_busy_q[0]} + {2'b00, !ckpt_busy_q[1]} +
                               {2'b00, !ckpt_busy_q[2]} + {2'b00, !ckpt_busy_q[3]};

    wire int_fl_avail = (int_fl_free_cnt >= {3'b000, req_int_cnt});
    wire fp_fl_avail  = (fp_fl_free_cnt  >= {3'b000, req_fp_cnt});
    wire ckpt_avail   = (free_ckpt_cnt   >= req_ckpt_cnt);
    wire br_mispred_fire = br_resolve_valid && br_resolve_mispred;

    assign stall_fl_empty  = (rn_valid != 4'b0000) && (!int_fl_avail || !fp_fl_avail);
    assign stall_ckpt_full = (rn_valid != 4'b0000) && !ckpt_avail;
    assign rn_ready        = rn_disp_ready && int_fl_avail && fp_fl_avail && ckpt_avail &&
                             !trap_flush_valid && !br_mispred_fire;
    assign rn_out_valid    = rn_ready ? rn_valid : 4'b0000;
    wire   rn_fire         = (rn_valid != 4'b0000) && rn_ready;

    // ------------------------------------------------------------------------
    // 4. Checkpoint Slot Assignment Across Up To 4 Branches in Same Bundle
    // ------------------------------------------------------------------------
    logic [1:0]           lane_ckpt_id    [0:3];
    logic [NUM_CKPTS-1:0] lane_post_bmask [0:3];
    logic [NUM_CKPTS-1:0] ckpt_alloc_en;
    logic [1:0]           ckpt_alloc_lane [0:NUM_CKPTS-1];
    logic [NUM_CKPTS-1:0] ckpt_alloc_older[0:NUM_CKPTS-1];

    always_comb begin
        logic [NUM_CKPTS-1:0] cur_busy;
        logic [1:0]           chosen_slot;
        logic                 found_slot;

        cur_busy        = ckpt_busy_q;
        chosen_slot     = 2'd0;
        found_slot      = 1'b0;
        ckpt_alloc_en   = '0;
        for (int c = 0; c < NUM_CKPTS; c++) begin
            ckpt_alloc_lane[c]  = 2'd0;
            ckpt_alloc_older[c] = '0;
        end
        for (int k = 0; k < 4; k++) begin
            lane_ckpt_id[k]    = 2'd0;
            lane_post_bmask[k] = '0;
        end

        for (int k = 0; k < 4; k++) begin
            lane_ckpt_id[k] = 2'd0;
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
    // 5. Free List Pop & Sequential 4-Lane Rename Cascade (6-Pair RAW/WAW)
    // ------------------------------------------------------------------------
    logic [INT_TAG_W-1:0] pop_int_prd [0:3];
    logic [FP_TAG_W-1:0]  pop_fp_prd  [0:3];

    // Intermediate Speculative RATs and Free List heads after each lane 0..3
    // (used both for final RAT update and for exact post-branch checkpointing)
    logic [INT_TAG_W-1:0] int_rat_after [0:3][0:31];
    logic [FP_TAG_W-1:0]  fp_rat_after  [0:3][0:31];
    logic [FL_PTR_W-1:0]  int_fl_head_after [0:3];
    logic [FL_PTR_W-1:0]  fp_fl_head_after  [0:3];

    always_comb begin
        logic [FL_PTR_W-1:0] int_ridx;
        logic [FL_PTR_W-1:0] fp_ridx;
        logic [INT_TAG_W-1:0] tmp_int_rat [0:31];
        logic [FP_TAG_W-1:0]  tmp_fp_rat  [0:31];
        logic [FL_PTR_W-1:0]  tmp_int_head;
        logic [FL_PTR_W-1:0]  tmp_fp_head;

        for (int k = 0; k < 4; k++) begin
            int_ridx       = spec_int_fl_head_q + {{(FL_PTR_W-2){1'b0}}, int_pop_off[k]};
            fp_ridx        = spec_fp_fl_head_q  + {{(FL_PTR_W-2){1'b0}}, fp_pop_off[k]};
            pop_int_prd[k] = int_fl_mem[int_ridx];
            pop_fp_prd[k]  = fp_fl_mem[fp_ridx];
        end

        for (int r = 0; r < 32; r++) begin
            tmp_int_rat[r] = spec_int_rat[r];
            tmp_fp_rat[r]  = spec_fp_rat[r];
        end
        tmp_int_head = spec_int_fl_head_q;
        tmp_fp_head  = spec_fp_fl_head_q;

        for (int k = 0; k < 4; k++) begin
            // Source operand lookups see all older lanes' updates (0..k-1)
            rn_prs1[k*7 +: 7] = rn_rs1_is_fp[k]
                                ? {1'b0, tmp_fp_rat[rs1_arch[k]]}
                                : tmp_int_rat[rs1_arch[k]];
            rn_prs2[k*7 +: 7] = rn_rs2_is_fp[k]
                                ? {1'b0, tmp_fp_rat[rs2_arch[k]]}
                                : tmp_int_rat[rs2_arch[k]];
            rn_prs3[k*6 +: 6] = rn_rs3_valid[k]
                                ? tmp_fp_rat[rs3_arch[k]]
                                : 6'd0;

            // Old physical rd lookup sees any older lane's WAW update to same rd
            if (eff_int_we[k]) begin
                rn_alloc_rd[k]       = 1'b1;
                rn_prd_new[k*7 +: 7] = pop_int_prd[k];
                rn_prd_old[k*7 +: 7] = tmp_int_rat[rd_arch[k]];
                tmp_int_rat[rd_arch[k]] = pop_int_prd[k];
                tmp_int_head            = tmp_int_head + {{(FL_PTR_W-1){1'b0}}, 1'b1};
            end else if (eff_fp_we[k]) begin
                rn_alloc_rd[k]       = 1'b1;
                rn_prd_new[k*7 +: 7] = {1'b0, pop_fp_prd[k]};
                rn_prd_old[k*7 +: 7] = {1'b0, tmp_fp_rat[rd_arch[k]]};
                tmp_fp_rat[rd_arch[k]]  = pop_fp_prd[k];
                tmp_fp_head             = tmp_fp_head + {{(FL_PTR_W-1){1'b0}}, 1'b1};
            end else begin
                rn_alloc_rd[k]       = 1'b0;
                rn_prd_new[k*7 +: 7] = 7'd0;
                rn_prd_old[k*7 +: 7] = 7'd0;
            end

            rn_ckpt_id[k*2 +: 2]   = lane_ckpt_id[k];
            rn_ckpt_mask[k*4 +: 4] = lane_post_bmask[k];

            for (int r = 0; r < 32; r++) begin
                int_rat_after[k][r] = tmp_int_rat[r];
                fp_rat_after[k][r]  = tmp_fp_rat[r];
            end
            int_fl_head_after[k] = tmp_int_head;
            fp_fl_head_after[k]  = tmp_fp_head;
        end
    end

    // ------------------------------------------------------------------------
    // 6. Commit-Stage Architected RAT & Free List Reclaim Precomputation
    // ------------------------------------------------------------------------
    logic [4:0]           c_rd_arch  [0:3];
    logic [INT_TAG_W-1:0] c_prd_new  [0:3];
    logic [INT_TAG_W-1:0] c_prd_old  [0:3];
    logic [3:0]           c_int_we;
    logic [3:0]           c_fp_we;
    logic [1:0]           c_int_off  [0:3];
    logic [1:0]           c_fp_off   [0:3];
    logic [2:0]           c_int_cnt;
    logic [2:0]           c_fp_cnt;

    logic [INT_TAG_W-1:0] arch_int_rat_next [0:31];
    logic [FP_TAG_W-1:0]  arch_fp_rat_next  [0:31];
    logic [FL_PTR_W-1:0]  arch_int_fl_head_next;
    logic [FL_PTR_W-1:0]  arch_fp_fl_head_next;
    logic [FL_PTR_W-1:0]  int_fl_tail_next;
    logic [FL_PTR_W-1:0]  fp_fl_tail_next;

    always_comb begin
        for (int m = 0; m < 4; m++) begin
            c_rd_arch[m] = comm_rd_arch[m*5 +: 5];
            c_prd_new[m] = comm_prd_new[m*7 +: 7];
            c_prd_old[m] = comm_prd_old[m*7 +: 7];
            c_int_we[m]  = comm_valid[m] && comm_rd_we[m] && !comm_rd_is_fp[m] && (c_rd_arch[m] != 5'd0);
            c_fp_we[m]   = comm_valid[m] && comm_rd_we[m] &&  comm_rd_is_fp[m];
        end

        c_int_off[0] = 2'd0;
        c_int_off[1] = {1'b0, c_int_we[0]};
        c_int_off[2] = {1'b0, c_int_we[0]} + {1'b0, c_int_we[1]};
        c_int_off[3] = {1'b0, c_int_we[0]} + {1'b0, c_int_we[1]} + {1'b0, c_int_we[2]};
        c_int_cnt    = {2'b00, c_int_we[0]} + {2'b00, c_int_we[1]} +
                       {2'b00, c_int_we[2]} + {2'b00, c_int_we[3]};

        c_fp_off[0]  = 2'd0;
        c_fp_off[1]  = {1'b0, c_fp_we[0]};
        c_fp_off[2]  = {1'b0, c_fp_we[0]} + {1'b0, c_fp_we[1]};
        c_fp_off[3]  = {1'b0, c_fp_we[0]} + {1'b0, c_fp_we[1]} + {1'b0, c_fp_we[2]};
        c_fp_cnt     = {2'b00, c_fp_we[0]} + {2'b00, c_fp_we[1]} +
                       {2'b00, c_fp_we[2]} + {2'b00, c_fp_we[3]};

        for (int r = 0; r < 32; r++) begin
            arch_int_rat_next[r] = arch_int_rat[r];
            arch_fp_rat_next[r]  = arch_fp_rat[r];
        end
        for (int m = 0; m < 4; m++) begin
            if (c_int_we[m]) begin
                arch_int_rat_next[c_rd_arch[m]] = c_prd_new[m];
            end
            if (c_fp_we[m]) begin
                arch_fp_rat_next[c_rd_arch[m]] = c_prd_new[m][FP_TAG_W-1:0];
            end
        end

        arch_int_fl_head_next = arch_int_fl_head_q + {{(FL_PTR_W-3){1'b0}}, c_int_cnt};
        arch_fp_fl_head_next  = arch_fp_fl_head_q  + {{(FL_PTR_W-3){1'b0}}, c_fp_cnt};
        int_fl_tail_next      = int_fl_tail_q      + {{(FL_PTR_W-3){1'b0}}, c_int_cnt};
        fp_fl_tail_next       = fp_fl_tail_q       + {{(FL_PTR_W-3){1'b0}}, c_fp_cnt};
    end

    // ------------------------------------------------------------------------
    // 7. Sequential State Updates (Reset + Commit + Recovery Priority)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int r = 0; r < 32; r++) begin
                spec_int_rat[r] <= r[INT_TAG_W-1:0];
                arch_int_rat[r] <= r[INT_TAG_W-1:0];
                spec_fp_rat[r]  <= r[FP_TAG_W-1:0];
                arch_fp_rat[r]  <= r[FP_TAG_W-1:0];
            end

            for (int i = 0; i < FL_DEPTH; i++) begin
                int_fl_mem[i] <= (i < INT_INIT_FREE) ? (7'd32 + i[INT_TAG_W-1:0]) : '0;
                fp_fl_mem[i]  <= (i < FP_INIT_FREE)  ? (6'd32 + i[FP_TAG_W-1:0])  : '0;
            end

            spec_int_fl_head_q <= '0;
            arch_int_fl_head_q <= '0;
            int_fl_tail_q      <= INT_INIT_FREE[FL_PTR_W-1:0];

            spec_fp_fl_head_q  <= '0;
            arch_fp_fl_head_q  <= '0;
            fp_fl_tail_q       <= FP_INIT_FREE[FL_PTR_W-1:0];

            ckpt_busy_q <= '0;
            for (int c = 0; c < NUM_CKPTS; c++) begin
                ckpt_older_mask[c]  <= '0;
                ckpt_int_fl_head[c] <= '0;
                ckpt_fp_fl_head[c]  <= '0;
            end
        end else begin
            // --- A. Always Apply In-Order Commit to Arch RAT & Free List Tail ---
            for (int r = 0; r < 32; r++) begin
                arch_int_rat[r] <= arch_int_rat_next[r];
                arch_fp_rat[r]  <= arch_fp_rat_next[r];
            end
            arch_int_fl_head_q <= arch_int_fl_head_next;
            arch_fp_fl_head_q  <= arch_fp_fl_head_next;
            int_fl_tail_q      <= int_fl_tail_next;
            fp_fl_tail_q       <= fp_fl_tail_next;

            for (int m = 0; m < 4; m++) begin
                if (c_int_we[m]) begin
                    int_fl_mem[int_fl_tail_q + {{(FL_PTR_W-2){1'b0}}, c_int_off[m]}] <= c_prd_old[m];
                end
                if (c_fp_we[m]) begin
                    fp_fl_mem[fp_fl_tail_q + {{(FL_PTR_W-2){1'b0}}, c_fp_off[m]}] <= c_prd_old[m][FP_TAG_W-1:0];
                end
            end

            // --- B. Speculative State Update Priority: Trap Flush > Mispredict > Rename ---
            if (trap_flush_valid) begin
                for (int r = 0; r < 32; r++) begin
                    spec_int_rat[r] <= arch_int_rat_next[r];
                    spec_fp_rat[r]  <= arch_fp_rat_next[r];
                end
                spec_int_fl_head_q <= arch_int_fl_head_next;
                spec_fp_fl_head_q  <= arch_fp_fl_head_next;
                ckpt_busy_q        <= '0;
                for (int c = 0; c < NUM_CKPTS; c++) begin
                    ckpt_older_mask[c] <= '0;
                end
            end else if (br_mispred_fire) begin
                for (int r = 0; r < 32; r++) begin
                    spec_int_rat[r] <= ckpt_int_rat[br_resolve_ckpt_id][r];
                    spec_fp_rat[r]  <= ckpt_fp_rat[br_resolve_ckpt_id][r];
                end
                spec_int_fl_head_q <= ckpt_int_fl_head[br_resolve_ckpt_id];
                spec_fp_fl_head_q  <= ckpt_fp_fl_head[br_resolve_ckpt_id];
                // Keep only checkpoints strictly older than the mispredicted branch
                ckpt_busy_q        <= ckpt_older_mask[br_resolve_ckpt_id];
                for (int c = 0; c < NUM_CKPTS; c++) begin
                    if (!ckpt_older_mask[br_resolve_ckpt_id][c]) begin
                        ckpt_older_mask[c] <= '0;
                    end
                end
            end else begin
                // Non-mispredict branch resolution frees its checkpoint slot
                logic [NUM_CKPTS-1:0] next_ckpt_busy;
                next_ckpt_busy = ckpt_busy_q;

                if (br_resolve_valid) begin
                    next_ckpt_busy[br_resolve_ckpt_id] = 1'b0;
                    for (int c = 0; c < NUM_CKPTS; c++) begin
                        ckpt_older_mask[c][br_resolve_ckpt_id] <= 1'b0;
                    end
                end

                // Apply 4-wide Rename & Checkpoint Allocation
                if (rn_fire) begin
                    for (int r = 0; r < 32; r++) begin
                        spec_int_rat[r] <= int_rat_after[3][r];
                        spec_fp_rat[r]  <= fp_rat_after[3][r];
                    end
                    spec_int_fl_head_q <= int_fl_head_after[3];
                    spec_fp_fl_head_q  <= fp_fl_head_after[3];

                    for (int c = 0; c < NUM_CKPTS; c++) begin
                        if (ckpt_alloc_en[c]) begin
                            next_ckpt_busy[c]   = 1'b1;
                            ckpt_int_fl_head[c] <= int_fl_head_after[ckpt_alloc_lane[c]];
                            ckpt_fp_fl_head[c]  <= fp_fl_head_after[ckpt_alloc_lane[c]];
                            // Clear bit of any branch resolving correctly on this exact same cycle
                            ckpt_older_mask[c]  <= br_resolve_valid
                                                   ? (ckpt_alloc_older[c] & ~(4'b0001 << br_resolve_ckpt_id))
                                                   : ckpt_alloc_older[c];
                        end
                    end
                end

                ckpt_busy_q <= next_ckpt_busy;
            end
        end
    end

    // --- Unreset Bulk Checkpoint RAT Arrays (Gated by ckpt_busy_q) ---
    always_ff @(posedge clk) begin
        if (!reset && !trap_flush_valid && !br_mispred_fire && rn_fire) begin
            for (int c = 0; c < NUM_CKPTS; c++) begin
                if (ckpt_alloc_en[c]) begin
                    for (int r = 0; r < 32; r++) begin
                        ckpt_int_rat[c][r] <= int_rat_after[ckpt_alloc_lane[c]][r];
                        ckpt_fp_rat[c][r]  <= fp_rat_after[ckpt_alloc_lane[c]][r];
                    end
                end
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic f_prev_reset;
    logic f_prev_trap_flush;

    always @(posedge clk) begin
        f_past_valid      <= 1'b1;
        f_prev_reset      <= reset;
        f_prev_trap_flush <= trap_flush_valid;

        if (f_past_valid && !reset) begin
            // x0 hardwired zero invariant
            assert(spec_int_rat[0] == 7'd0);
            assert(arch_int_rat[0] == 7'd0);
            // 1-cycle trap recovery syncs Spec RAT identically to Arch RAT
            if (f_prev_trap_flush && !f_prev_reset) begin
                assert(int_fl_free_cnt == 6'd48);
                assert(fp_fl_free_cnt  == 6'd32);
                assert(ckpt_busy_q     == 4'b0000);
                for (int r = 0; r < 32; r++) begin
                    assert(spec_int_rat[r] == arch_int_rat[r]);
                    assert(spec_fp_rat[r]  == arch_fp_rat[r]);
                end
            end
        end
    end
`endif

endmodule
