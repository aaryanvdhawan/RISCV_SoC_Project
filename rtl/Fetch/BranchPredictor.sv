`timescale 1ns/1ps
// ============================================================================
// BranchPredictor.sv — 4-Wide Fetch-Block Branch Predictor (BTB + Gshare + RAS)
// ============================================================================
// Predicts control-flow changes across a 16-byte (4 x 32-bit instruction)
// aligned fetch block in a single cycle for the 4-wide, 10-stage OoO frontend:
//   - 128-entry, 2-way set-associative Fetch-Block BTB (64 sets x 2 ways)
//     with per-set 1-bit PLRU and earliest-slot (`br_offset >= pc[3:2]`) select.
//   - 1024-entry Gshare PHT (256 rows x 4 slots x 2-bit saturating counters)
//     read in parallel with BTB using `pc[11:4] ^ ghr[9:2]` and finalized via
//     a 4:1 mux on `br_offset ^ ghr[1:0]` for 100 MHz Sky130 timing closure.
//   - 8-entry circular Return Address Stack (RAS) per hart.
//   - 4-slot speculative checkpoint table for 1-cycle branch mispredict
//     recovery, plus committed GHR/RAS state for precise trap rollback.
//   - Parameterized `NUM_HARTS` (1 in Phase 4, 2 in Phase 5 SMT).
// ============================================================================

module BranchPredictor #(
    parameter int NUM_HARTS      = 2,    // Number of hardware threads (1=Phase 4, 2=Phase 5 SMT)
    parameter int BTB_SETS       = 64,   // Number of BTB sets (2 ways -> 128 total entries)
    parameter int GSHARE_ROWS    = 256,  // Number of 4-slot Gshare rows (256 x 4 = 1024 counters)
    parameter int RAS_DEPTH      = 8,    // Depth of per-hart Return Address Stack
    parameter int NUM_CKPTS      = 4,    // Number of branch speculative checkpoints
    parameter bit USE_BTB_SRAM   = 1'b1  // 1=back 64-set BTB with sram_sp_112x64_wm2 macro; 0=FF array
) (
    input  logic clk,                    // System clock
    input  logic reset,                  // Synchronous active-high reset

    // --- Fetch-Stage Prediction Query (IF1) ---
    input  logic        fetch_valid,     // High when frontend queries a valid fetch block
    input  logic        fetch_advance,   // High when fetch block is accepted (advances spec GHR/RAS)
    input  logic        fetch_hart,      // Active fetch hart ID (0 in Phase 4)
    input  logic [31:0] fetch_pc,        // Fetch PC (word-aligned; pc[3:2] is starting slot in 16B line)
    input  logic [31:0] fetch_next_pc,   // Lookahead next-cycle fetch PC for synchronous BTB SRAM read

    output logic        pred_btb_hit,    // High when an eligible BTB entry matches at slot >= pc[3:2]
    output logic        pred_taken,      // High when predicted branch is taken
    output logic [1:0]  pred_br_offset,  // Slot offset [0..3] of predicted branch (3 if no BTB hit)
    output logic [1:0]  pred_br_type,    // Predicted branch type (0=COND, 1=JAL, 2=CALL, 3=RET)
    output logic [31:0] pred_target,     // Predicted next fetch PC (branch target if taken, else next 16B line)
    output logic [3:0]  pred_valid_mask, // Per-slot validity mask [3:0] for 4-wide FetchBuffer enqueue
    output logic [9:0]  pred_ghr_out,    // Pre-branch speculative GHR snapshot (carried into FetchBuffer/RN)
    output logic [2:0]  pred_ras_tos_out,// Pre-branch speculative RAS top-of-stack pointer snapshot
    output logic [3:0]  pred_ras_cnt_out,// Pre-branch speculative RAS valid entry count snapshot

    // --- Rename-Stage Branch Checkpoint Save (RN) ---
    input  logic        ckpt_save_en,      // High to save branch pre-state into checkpoint slot
    input  logic [1:0]  ckpt_save_id,      // Checkpoint slot index [0..NUM_CKPTS-1]
    input  logic        ckpt_save_hart,    // Hart ID for checkpoint save (0 in Phase 4)
    input  logic [9:0]  ckpt_save_ghr,     // Pre-branch GHR snapshot saved from FetchBuffer
    input  logic [2:0]  ckpt_save_ras_tos, // Pre-branch RAS TOS snapshot saved from FetchBuffer
    input  logic [3:0]  ckpt_save_ras_cnt, // Pre-branch RAS count snapshot saved from FetchBuffer

    // --- Execute-Stage Branch Resolution & Training (EX) ---
    input  logic        upd_valid,       // High when a branch/jump resolves and trains predictor
    input  logic        upd_hart,        // Hart ID of resolving branch (0 in Phase 4)
    input  logic [31:0] upd_pc,          // PC of the resolving branch instruction
    input  logic [31:0] upd_target,      // Actual target PC of the resolving branch (word-aligned)
    input  logic [1:0]  upd_br_type,     // Actual branch type (0=COND, 1=JAL, 2=CALL, 3=RET)
    input  logic        upd_taken,       // Actual branch outcome (1=taken, 0=not taken)
    input  logic        upd_mispred,     // High when branch was mispredicted (triggers spec GHR/RAS rollback)
    input  logic        upd_use_ckpt,    // High to rollback from ckpt[upd_ckpt_id], low to use upd_ghr/ras directly
    input  logic [1:0]  upd_ckpt_id,     // Checkpoint slot ID associated with mispredicted branch
    input  logic [9:0]  upd_ghr,         // Pre-branch GHR used when upd_valid trains Gshare (and direct rollback)
    input  logic [2:0]  upd_ras_tos,     // Pre-branch RAS TOS for direct rollback (when upd_use_ckpt=0)
    input  logic [3:0]  upd_ras_cnt,     // Pre-branch RAS count for direct rollback (when upd_use_ckpt=0)

    // --- Commit-Stage Architectural History Update & Precise Trap Recovery (CM) ---
    input  logic        comm_valid,      // High when a branch/jump commits in-order at ROB head
    input  logic        comm_hart,       // Hart ID of committing branch (0 in Phase 4)
    input  logic [1:0]  comm_br_type,    // Committed branch type (0=COND, 1=JAL, 2=CALL, 3=RET)
    input  logic        comm_taken,      // Committed branch outcome (1=taken, 0=not taken)
    input  logic        trap_flush_valid,// High on precise trap/pipeline flush (restores committed GHR/RAS)
    input  logic        trap_flush_hart  // Hart ID of trap flush (0 in Phase 4)
);

    // Branch type encodings
    localparam logic [1:0] BR_COND = 2'b00; // Conditional branch (BEQ/BNE/BLT/BGE/BLTU/BGEU)
    localparam logic [1:0] BR_JAL  = 2'b01; // Unconditional direct jump (non-call JAL)
    localparam logic [1:0] BR_CALL = 2'b10; // Function call (JAL/JALR with rd in {x1, x5})
    localparam logic [1:0] BR_RET  = 2'b11; // Function return (JALR with rs1 in {x1, x5}, rd == x0)

    localparam int BTB_WAYS  = 2;
    localparam int BTB_IDX_W = $clog2(BTB_SETS);       // 6 bits for 64 sets
    localparam int BTB_TAG_W = 32 - 4 - BTB_IDX_W;     // 22 bits (pc[31:10])
    localparam int ROW_IDX_W = $clog2(GSHARE_ROWS);    // 8 bits for 256 rows
    localparam int RAS_PTR_W = $clog2(RAS_DEPTH);      // 3 bits for 8 entries
    localparam int H_MAX     = (NUM_HARTS > 1) ? NUM_HARTS : 1;
    localparam logic [RAS_PTR_W-1:0] RAS_PTR_ONE = {{(RAS_PTR_W-1){1'b0}}, 1'b1};
    localparam logic [RAS_PTR_W:0]   RAS_CNT_ONE = {{RAS_PTR_W{1'b0}}, 1'b1};
    localparam logic [RAS_PTR_W:0]   RAS_CNT_MAX = RAS_DEPTH[RAS_PTR_W:0];

    // ------------------------------------------------------------------------
    // 1. BTB Storage (2-way x 64 sets = 128 entries)
    //    Valid + PLRU stay in FFs (1-cycle reset); bulk 112b x 64 payload uses
    //    OpenRAM macro `sram_sp_112x64_wm2` when USE_BTB_SRAM && BTB_SETS == 64.
    // ------------------------------------------------------------------------
    localparam bit BTB_SRAM_EN = USE_BTB_SRAM && (BTB_SETS == 64);

    logic                 btb_valid  [0:BTB_WAYS-1][0:BTB_SETS-1];
    logic [BTB_SETS-1:0]  btb_plru;  // 0 => way 0 is LRU victim, 1 => way 1 is LRU victim

    // Resolved fetch-set BTB outputs (driven by SRAM macro or FF fallback)
    logic                 btb_f_data_valid;
    logic [BTB_TAG_W-1:0] f_w0_tag, f_w1_tag;
    logic [29:0]          f_w0_tgt, f_w1_tgt;
    logic [1:0]           f_w0_off, f_w1_off;
    logic [1:0]           f_w0_type, f_w1_type;

    // Update-path match flags (combinational in FF mode; opportunistically matched in SRAM mode)
    logic                 u_hit_w0, u_hit_w1;

    // ------------------------------------------------------------------------
    // 2. Gshare PHT Storage (256 rows x 4 slots x 2-bit saturating counters)
    // ------------------------------------------------------------------------
    logic [1:0] gshare_pht [0:GSHARE_ROWS-1][0:3];

    // ------------------------------------------------------------------------
    // 3. Per-Hart Speculative, Committed & Checkpointed GHR + RAS State
    // ------------------------------------------------------------------------
    logic [9:0]           spec_ghr     [0:H_MAX-1];
    logic [9:0]           comm_ghr     [0:H_MAX-1];

    logic [31:0]          ras_stack    [0:H_MAX-1][0:RAS_DEPTH-1];
    logic [RAS_PTR_W-1:0] spec_ras_tos [0:H_MAX-1];
    logic [RAS_PTR_W:0]   spec_ras_cnt [0:H_MAX-1];
    logic [RAS_PTR_W-1:0] comm_ras_tos [0:H_MAX-1];
    logic [RAS_PTR_W:0]   comm_ras_cnt [0:H_MAX-1];

    logic [9:0]           ckpt_ghr     [0:H_MAX-1][0:NUM_CKPTS-1];
    logic [RAS_PTR_W-1:0] ckpt_ras_tos [0:H_MAX-1][0:NUM_CKPTS-1];
    logic [RAS_PTR_W:0]   ckpt_ras_cnt [0:H_MAX-1][0:NUM_CKPTS-1];

    // Hart index clamping (keeps lint and Yosys clean when NUM_HARTS == 1; 1-bit supports 1..2 harts)
    localparam int HART_W = 1;
    logic [HART_W-1:0] f_hart, s_hart, u_hart, c_hart, t_hart;
    always_comb begin
        if (NUM_HARTS > 1) begin
            f_hart = fetch_hart;
            s_hart = ckpt_save_hart;
            u_hart = upd_hart;
            c_hart = comm_hart;
            t_hart = trap_flush_hart;
        end else begin
            f_hart = 1'b0;
            s_hart = 1'b0;
            u_hart = 1'b0;
            c_hart = 1'b0;
            t_hart = 1'b0;
        end
    end

    // Tie off unused lower PC bits and hart bits when NUM_HARTS == 1
    logic _unused_bp;
    assign _unused_bp = &{1'b0, fetch_pc[1:0], fetch_next_pc[3:0], fetch_next_pc[31:10],
                          upd_pc[1:0], upd_target[1:0],
                          fetch_hart, ckpt_save_hart, upd_hart, comm_hart, trap_flush_hart};

    // ------------------------------------------------------------------------
    // 4. Combinational Fetch-Block Prediction Path (IF1)
    // ------------------------------------------------------------------------
    wire [BTB_IDX_W-1:0] f_btb_idx = fetch_pc[4 +: BTB_IDX_W];
    wire [BTB_TAG_W-1:0] f_btb_tag = fetch_pc[31 : 4 + BTB_IDX_W];
    wire [1:0]           f_offset  = fetch_pc[3:2];

    wire [BTB_IDX_W-1:0] u_btb_idx = upd_pc[4 +: BTB_IDX_W];
    wire [BTB_TAG_W-1:0] u_btb_tag = upd_pc[31 : 4 + BTB_IDX_W];
    wire [1:0]           u_offset  = upd_pc[3:2];

    logic u_alloc_way;
    always_comb begin
        if (u_hit_w0) begin
            u_alloc_way = 1'b0;
        end else if (u_hit_w1) begin
            u_alloc_way = 1'b1;
        end else if (!btb_valid[0][u_btb_idx]) begin
            u_alloc_way = 1'b0;
        end else if (!btb_valid[1][u_btb_idx]) begin
            u_alloc_way = 1'b1;
        end else begin
            u_alloc_way = btb_plru[u_btb_idx];
        end
    end

    wire btb_do_alloc = upd_valid && (u_hit_w0 || u_hit_w1 || upd_taken || (upd_br_type != BR_COND));

    generate
        if (BTB_SRAM_EN) begin : gen_btb_sram
            // 112-bit OpenRAM macro: {way1[55:0], way0[55:0]}
            // Each 56-bit entry: {tag[21:0], target[29:0], offset[1:0], type[1:0]}
            // Timing Closure Architecture (100+ MHz Sky130):
            //   OpenRAM `sky130_sram_896b_1rw_112x64` launches `dout0` on `negedge clk`
            //   (~6.46 ns). Keeping {tag, offset, type} in a compact posedge FF shadow
            //   array moves 22-bit tag compare, Gshare, RAS, and update-way hit checks
            //   onto the full 10 ns posedge cycle, leaving only a 2:1 target mux (~0.6 ns)
            //   after `sram_dout` and zero `negedge -> posedge` R2R paths.
            logic [BTB_TAG_W-1:0] s_btb_tag    [0:BTB_WAYS-1][0:BTB_SETS-1];
            logic [1:0]           s_btb_offset [0:BTB_WAYS-1][0:BTB_SETS-1];
            logic [1:0]           s_btb_type   [0:BTB_WAYS-1][0:BTB_SETS-1];

            wire [55:0]  upd_entry_56 = {u_btb_tag, upd_target[31:2], u_offset, upd_br_type};
            // Only write single-port BTB SRAM on mispredict (correctly-predicted taken branches
            // already match the SRAM entry; skipping redundant writes avoids knocking out the
            // next cycle's BTB lookup with btb_rd_valid_q <= 0).
            wire         sram_wr_en   = !reset && btb_do_alloc && upd_mispred;
            wire         sram_cs_n    = reset;
            wire         sram_we_n    = !sram_wr_en;
            wire [1:0]   sram_wmask   = u_alloc_way ? 2'b10 : 2'b01;
            wire [5:0]   sram_addr    = sram_wr_en ? u_btb_idx : fetch_next_pc[9:4];
            wire [111:0] sram_din     = {upd_entry_56, upd_entry_56};
            logic [111:0] sram_dout;

            sram_sp_112x64_wm2 u_btb_sram (
                .clk   (clk),
                .cs_n  (sram_cs_n),
                .we_n  (sram_we_n),
                .wmask (sram_wmask),
                .addr  (sram_addr),
                .din   (sram_din),
                .dout  (sram_dout)
            );

            logic       btb_rd_valid_q;
            logic [5:0] btb_rd_idx_q;
            logic [BTB_TAG_W-1:0] f_w0_tag_q, f_w1_tag_q;
            logic [1:0]           f_w0_off_q, f_w1_off_q;
            logic [1:0]           f_w0_type_q, f_w1_type_q;

            always_ff @(posedge clk) begin
                if (reset) begin
                    btb_rd_valid_q <= 1'b0;
                    btb_rd_idx_q   <= 6'd0;
                end else if (sram_wr_en) begin
                    btb_rd_valid_q <= 1'b0;
                end else begin
                    btb_rd_valid_q <= 1'b1;
                    btb_rd_idx_q   <= fetch_next_pc[9:4];
                end
            end

            always_ff @(posedge clk) begin
                if (sram_wr_en) begin
                    s_btb_tag[u_alloc_way][u_btb_idx]    <= u_btb_tag;
                    s_btb_offset[u_alloc_way][u_btb_idx] <= u_offset;
                    s_btb_type[u_alloc_way][u_btb_idx]   <= upd_br_type;
                end else if (!reset) begin
                    // Pre-read shadow tags on fetch_next_pc[9:4] in lockstep with u_btb_sram,
                    // eliminating the 64:1 mux from the fetch_pc -> pred_target critical path.
                    f_w0_tag_q  <= s_btb_tag[0][fetch_next_pc[9:4]];
                    f_w0_off_q  <= s_btb_offset[0][fetch_next_pc[9:4]];
                    f_w0_type_q <= s_btb_type[0][fetch_next_pc[9:4]];
                    f_w1_tag_q  <= s_btb_tag[1][fetch_next_pc[9:4]];
                    f_w1_off_q  <= s_btb_offset[1][fetch_next_pc[9:4]];
                    f_w1_type_q <= s_btb_type[1][fetch_next_pc[9:4]];
                end
            end

            assign btb_f_data_valid = btb_rd_valid_q && (btb_rd_idx_q == f_btb_idx);
            assign f_w0_tag  = f_w0_tag_q;
            assign f_w0_off  = f_w0_off_q;
            assign f_w0_type = f_w0_type_q;
            assign f_w0_tgt  = sram_dout[33:4];

            assign f_w1_tag  = f_w1_tag_q;
            assign f_w1_off  = f_w1_off_q;
            assign f_w1_type = f_w1_type_q;
            assign f_w1_tgt  = sram_dout[89:60];

            // Opportunistic update hit check using pre-registered posedge tags
            // (eliminates a second 64:1 read mux and keeps zero SRAM feedback)
            wire u_sram_match = btb_rd_valid_q && (btb_rd_idx_q == u_btb_idx);
            assign u_hit_w0 = u_sram_match && btb_valid[0][u_btb_idx] &&
                              (f_w0_tag_q == u_btb_tag) && (f_w0_off_q == u_offset);
            assign u_hit_w1 = u_sram_match && btb_valid[1][u_btb_idx] &&
                              (f_w1_tag_q == u_btb_tag) && (f_w1_off_q == u_offset);

            logic _unused_sram_meta;
            assign _unused_sram_meta = &{1'b0, sram_dout[55:34], sram_dout[3:0],
                                         sram_dout[111:90], sram_dout[59:56]};
        end else begin : gen_btb_ff
            logic [BTB_TAG_W-1:0] btb_tag    [0:BTB_WAYS-1][0:BTB_SETS-1];
            logic [1:0]           btb_offset [0:BTB_WAYS-1][0:BTB_SETS-1];
            logic [29:0]          btb_target [0:BTB_WAYS-1][0:BTB_SETS-1];
            logic [1:0]           btb_type   [0:BTB_WAYS-1][0:BTB_SETS-1];

            assign btb_f_data_valid = 1'b1;
            assign f_w0_tag  = btb_tag[0][f_btb_idx];
            assign f_w0_tgt  = btb_target[0][f_btb_idx];
            assign f_w0_off  = btb_offset[0][f_btb_idx];
            assign f_w0_type = btb_type[0][f_btb_idx];
            assign f_w1_tag  = btb_tag[1][f_btb_idx];
            assign f_w1_tgt  = btb_target[1][f_btb_idx];
            assign f_w1_off  = btb_offset[1][f_btb_idx];
            assign f_w1_type = btb_type[1][f_btb_idx];

            assign u_hit_w0 = btb_valid[0][u_btb_idx] &&
                              (btb_tag[0][u_btb_idx] == u_btb_tag) &&
                              (btb_offset[0][u_btb_idx] == u_offset);
            assign u_hit_w1 = btb_valid[1][u_btb_idx] &&
                              (btb_tag[1][u_btb_idx] == u_btb_tag) &&
                              (btb_offset[1][u_btb_idx] == u_offset);

            always_ff @(posedge clk) begin
                if (!reset && btb_do_alloc) begin
                    btb_tag[u_alloc_way][u_btb_idx]    <= u_btb_tag;
                    btb_offset[u_alloc_way][u_btb_idx] <= u_offset;
                    btb_target[u_alloc_way][u_btb_idx] <= upd_target[31:2];
                    btb_type[u_alloc_way][u_btb_idx]   <= upd_br_type;
                end
            end
        end
    endgenerate

    wire [9:0]           f_ghr     = spec_ghr[f_hart];
    wire [RAS_PTR_W-1:0] f_ras_tos = spec_ras_tos[f_hart];
    wire [RAS_PTR_W:0]   f_ras_cnt = spec_ras_cnt[f_hart];
    wire [RAS_PTR_W-1:0] f_ras_top_idx = f_ras_tos - RAS_PTR_ONE;
    wire [31:0]          f_ras_top_pc  = ras_stack[f_hart][f_ras_top_idx];

    // Parallel Gshare row lookup (runs concurrently with BTB tag compare;
    // XORs f_hart into LSB when NUM_HARTS > 1 to reduce cross-thread PHT aliasing)
    wire [ROW_IDX_W-1:0] f_gshare_row_idx = fetch_pc[11:4] ^ f_ghr[9:2] ^ {{(ROW_IDX_W-1){1'b0}}, f_hart};
    wire [1:0]           f_gshare_row [0:3];
    assign f_gshare_row[0] = gshare_pht[f_gshare_row_idx][0];
    assign f_gshare_row[1] = gshare_pht[f_gshare_row_idx][1];
    assign f_gshare_row[2] = gshare_pht[f_gshare_row_idx][2];
    assign f_gshare_row[3] = gshare_pht[f_gshare_row_idx][3];

    // 2-way BTB match check (only entries at slot >= fetch_pc[3:2] are eligible)
    wire w0_elig = btb_f_data_valid && btb_valid[0][f_btb_idx] &&
                   (f_w0_tag == f_btb_tag) &&
                   (f_w0_off >= f_offset);
    wire w1_elig = btb_f_data_valid && btb_valid[1][f_btb_idx] &&
                   (f_w1_tag == f_btb_tag) &&
                   (f_w1_off >= f_offset);

    // If both ways match in the same 16B fetch block, select the earliest branch in program order
    wire        hit_way1 = w1_elig && (!w0_elig || (f_w1_off < f_w0_off));
    wire        hit_any  = fetch_valid && (w0_elig || w1_elig);

    wire [1:0]  hit_off  = hit_way1 ? f_w1_off  : f_w0_off;
    wire [29:0] hit_tgt  = hit_way1 ? f_w1_tgt  : f_w0_tgt;
    wire [1:0]  hit_type = hit_way1 ? f_w1_type : f_w0_type;

    // Finalize Gshare counter via 4:1 mux on `hit_off ^ f_ghr[1:0]`
    wire [1:0]  f_gshare_slot = hit_off ^ f_ghr[1:0];
    wire [1:0]  f_gshare_cnt  = f_gshare_row[f_gshare_slot];

    wire        cond_taken    = f_gshare_cnt[1];
    wire        raw_taken     = hit_any && ((hit_type == BR_COND) ? cond_taken : 1'b1);
    wire [31:0] next_line_pc  = {fetch_pc[31:4] + 28'd1, 4'b0000};
    wire [31:0] resolved_tgt  = (hit_type == BR_RET && f_ras_cnt != 0) ? f_ras_top_pc : {hit_tgt, 2'b00};
    wire [31:0] call_ret_addr = {fetch_pc[31:4], hit_off, 2'b00} + 32'd4;

    assign pred_btb_hit     = hit_any;
    assign pred_taken       = raw_taken;
    assign pred_br_offset   = hit_any ? hit_off : 2'd3;
    assign pred_br_type     = hit_any ? hit_type : BR_COND;
    assign pred_target      = raw_taken ? resolved_tgt : next_line_pc;
    assign pred_ghr_out     = f_ghr;
    assign pred_ras_tos_out = f_ras_tos;
    assign pred_ras_cnt_out = f_ras_cnt;

    always_comb begin
        for (int i = 0; i < 4; i++) begin
            pred_valid_mask[i] = fetch_valid &&
                                 (i[1:0] >= f_offset) &&
                                 (!raw_taken || (i[1:0] <= hit_off));
        end
    end

    // ------------------------------------------------------------------------
    // 5. Update & Recovery Helper Signals (Gshare & Checkpoints)
    // ------------------------------------------------------------------------
    // Gshare training index matches lookup: {upd_pc[11:4] ^ upd_ghr[9:2] ^ u_hart, upd_pc[3:2] ^ upd_ghr[1:0]}
    wire [ROW_IDX_W-1:0] u_gshare_row  = upd_pc[11:4] ^ upd_ghr[9:2] ^ {{(ROW_IDX_W-1){1'b0}}, u_hart};
    wire [1:0]           u_gshare_slot = upd_pc[3:2]  ^ upd_ghr[1:0];
    wire [1:0]           u_old_cnt     = gshare_pht[u_gshare_row][u_gshare_slot];
    logic [1:0]          u_new_cnt;
    always_comb begin
        if (upd_taken) begin
            u_new_cnt = (u_old_cnt == 2'b11) ? 2'b11 : (u_old_cnt + 2'b01);
        end else begin
            u_new_cnt = (u_old_cnt == 2'b00) ? 2'b00 : (u_old_cnt - 2'b01);
        end
    end

    // Pre-branch base state for mispredict rollback
    wire [9:0]           rb_base_ghr = upd_use_ckpt ? ckpt_ghr[u_hart][upd_ckpt_id]     : upd_ghr;
    wire [RAS_PTR_W-1:0] rb_base_tos = upd_use_ckpt ? ckpt_ras_tos[u_hart][upd_ckpt_id] : upd_ras_tos;
    wire [RAS_PTR_W:0]   rb_base_cnt = upd_use_ckpt ? ckpt_ras_cnt[u_hart][upd_ckpt_id] : upd_ras_cnt;

    wire [9:0]           rb_next_ghr = (upd_br_type == BR_COND) ? {rb_base_ghr[8:0], upd_taken} : rb_base_ghr;
    wire [31:0]          u_call_ret  = {upd_pc[31:2], 2'b00} + 32'd4;

    // ------------------------------------------------------------------------
    // 6. Sequential State Updates (Reset-Protected Control + Unreset Bulk Arrays)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            btb_plru <= '0;
            for (int w = 0; w < BTB_WAYS; w++) begin
                for (int s = 0; s < BTB_SETS; s++) begin
                    btb_valid[w][s] <= 1'b0;
                end
            end
            for (int r = 0; r < GSHARE_ROWS; r++) begin
                for (int k = 0; k < 4; k++) begin
                    gshare_pht[r][k] <= 2'b01; // Weakly not-taken
                end
            end
            for (int h = 0; h < H_MAX; h++) begin
                spec_ghr[h]     <= 10'b0;
                comm_ghr[h]     <= 10'b0;
                spec_ras_tos[h] <= '0;
                spec_ras_cnt[h] <= '0;
                comm_ras_tos[h] <= '0;
                comm_ras_cnt[h] <= '0;
                for (int c = 0; c < NUM_CKPTS; c++) begin
                    ckpt_ghr[h][c]     <= 10'b0;
                    ckpt_ras_tos[h][c] <= '0;
                    ckpt_ras_cnt[h][c] <= '0;
                end
            end
        end else begin
            // --- A. Checkpoint Save (RN) ---
            if (ckpt_save_en) begin
                ckpt_ghr[s_hart][ckpt_save_id]     <= ckpt_save_ghr;
                ckpt_ras_tos[s_hart][ckpt_save_id] <= ckpt_save_ras_tos;
                ckpt_ras_cnt[s_hart][ckpt_save_id] <= ckpt_save_ras_cnt;
            end

            // --- B. BTB Valid/PLRU & Gshare Table Training (EX) ---
            if (upd_valid) begin
                // Update existing BTB entry, or allocate on taken / unconditional branches
                if (u_hit_w0 || u_hit_w1 || upd_taken || (upd_br_type != BR_COND)) begin
                    btb_valid[u_alloc_way][u_btb_idx] <= 1'b1;
                    btb_plru[u_btb_idx]               <= ~u_alloc_way;
                end

                // Update Gshare saturating counter for conditional branches
                if (upd_br_type == BR_COND) begin
                    gshare_pht[u_gshare_row][u_gshare_slot] <= u_new_cnt;
                end
            end else if (fetch_valid && fetch_advance && hit_any) begin
                // Update BTB PLRU on prediction hit when no write port conflict
                btb_plru[f_btb_idx] <= ~hit_way1;
            end

            // --- C. Committed GHR & RAS Pointer Tracking (CM) ---
            if (comm_valid) begin
                if (comm_br_type == BR_COND) begin
                    comm_ghr[c_hart] <= {comm_ghr[c_hart][8:0], comm_taken};
                end else if (comm_br_type == BR_CALL) begin
                    comm_ras_tos[c_hart] <= comm_ras_tos[c_hart] + RAS_PTR_ONE;
                    if (comm_ras_cnt[c_hart] < RAS_CNT_MAX) begin
                        comm_ras_cnt[c_hart] <= comm_ras_cnt[c_hart] + RAS_CNT_ONE;
                    end
                end else if (comm_br_type == BR_RET) begin
                    if (comm_ras_cnt[c_hart] != 0) begin
                        comm_ras_tos[c_hart] <= comm_ras_tos[c_hart] - RAS_PTR_ONE;
                        comm_ras_cnt[c_hart] <= comm_ras_cnt[c_hart] - RAS_CNT_ONE;
                    end
                end
            end

            // --- D. Speculative GHR & RAS Update / Recovery (Priority: Trap > Mispredict > Fetch) ---
            for (int h = 0; h < H_MAX; h++) begin
                if (trap_flush_valid && (t_hart == h[HART_W-1:0])) begin
                    // If a branch committed on the same cycle on the same hart, reflect its post-commit state
                    if (comm_valid && (c_hart == h[HART_W-1:0])) begin
                        spec_ghr[h] <= (comm_br_type == BR_COND) ? {comm_ghr[h][8:0], comm_taken} : comm_ghr[h];
                        if (comm_br_type == BR_CALL) begin
                            spec_ras_tos[h] <= comm_ras_tos[h] + RAS_PTR_ONE;
                            spec_ras_cnt[h] <= (comm_ras_cnt[h] < RAS_CNT_MAX)
                                               ? (comm_ras_cnt[h] + RAS_CNT_ONE)
                                               : comm_ras_cnt[h];
                        end else if (comm_br_type == BR_RET && comm_ras_cnt[h] != 0) begin
                            spec_ras_tos[h] <= comm_ras_tos[h] - RAS_PTR_ONE;
                            spec_ras_cnt[h] <= comm_ras_cnt[h] - RAS_CNT_ONE;
                        end else begin
                            spec_ras_tos[h] <= comm_ras_tos[h];
                            spec_ras_cnt[h] <= comm_ras_cnt[h];
                        end
                    end else begin
                        spec_ghr[h]     <= comm_ghr[h];
                        spec_ras_tos[h] <= comm_ras_tos[h];
                        spec_ras_cnt[h] <= comm_ras_cnt[h];
                    end
                end else if (upd_valid && upd_mispred && (u_hart == h[HART_W-1:0])) begin
                    spec_ghr[h] <= rb_next_ghr;
                    if (upd_br_type == BR_CALL) begin
                        spec_ras_tos[h] <= rb_base_tos + RAS_PTR_ONE;
                        spec_ras_cnt[h] <= (rb_base_cnt < RAS_CNT_MAX)
                                           ? (rb_base_cnt + RAS_CNT_ONE)
                                           : rb_base_cnt;
                    end else if (upd_br_type == BR_RET && rb_base_cnt != 0) begin
                        spec_ras_tos[h] <= rb_base_tos - RAS_PTR_ONE;
                        spec_ras_cnt[h] <= rb_base_cnt - RAS_CNT_ONE;
                    end else begin
                        spec_ras_tos[h] <= rb_base_tos;
                        spec_ras_cnt[h] <= rb_base_cnt;
                    end
                end else if (fetch_valid && fetch_advance && (f_hart == h[HART_W-1:0]) && hit_any) begin
                    if (hit_type == BR_COND) begin
                        spec_ghr[h] <= {spec_ghr[h][8:0], raw_taken};
                    end else if (hit_type == BR_CALL) begin
                        spec_ras_tos[h] <= f_ras_tos + RAS_PTR_ONE;
                        spec_ras_cnt[h] <= (f_ras_cnt < RAS_CNT_MAX)
                                           ? (f_ras_cnt + RAS_CNT_ONE)
                                           : f_ras_cnt;
                    end else if (hit_type == BR_RET && f_ras_cnt != 0) begin
                        spec_ras_tos[h] <= f_ras_tos - RAS_PTR_ONE;
                        spec_ras_cnt[h] <= f_ras_cnt - RAS_CNT_ONE;
                    end
                end
            end
        end
    end

    // --- Unreset Bulk RAS Payload Array (Gated by spec_ras_cnt) ---
    always_ff @(posedge clk) begin
        if (!reset) begin
            for (int h = 0; h < H_MAX; h++) begin
                if (!(trap_flush_valid && (t_hart == h[HART_W-1:0]))) begin
                    if (upd_valid && upd_mispred && (u_hart == h[HART_W-1:0])) begin
                        if (upd_br_type == BR_CALL) begin
                            ras_stack[h][rb_base_tos] <= u_call_ret;
                        end
                    end else if (fetch_valid && fetch_advance && (f_hart == h[HART_W-1:0]) && hit_any) begin
                        if (hit_type == BR_CALL) begin
                            ras_stack[h][f_ras_tos] <= call_ret_addr;
                        end
                    end
                end
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic f_prev_reset;
    logic f_prev_trap;
    logic f_prev_trap_hart;

    always @(posedge clk) begin
        f_past_valid     <= 1'b1;
        f_prev_reset     <= reset;
        f_prev_trap      <= trap_flush_valid;
        f_prev_trap_hart <= (NUM_HARTS > 1) ? trap_flush_hart : 1'b0;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end
        if (!reset) begin
            for (int h = 0; h < H_MAX; h++) begin
                assert(spec_ras_cnt[h] <= RAS_CNT_MAX);
                assert(comm_ras_cnt[h] <= RAS_CNT_MAX);
                for (int c = 0; c < NUM_CKPTS; c++) begin
                    assert(ckpt_ras_cnt[h][c] <= RAS_CNT_MAX);
                end
            end
            // Trap flush exact restoration from committed history for flushed hart
            if (f_past_valid && f_prev_trap && !f_prev_reset) begin
                assert(spec_ghr[f_prev_trap_hart]     == comm_ghr[f_prev_trap_hart]);
                assert(spec_ras_tos[f_prev_trap_hart] == comm_ras_tos[f_prev_trap_hart]);
                assert(spec_ras_cnt[f_prev_trap_hart] == comm_ras_cnt[f_prev_trap_hart]);
            end
            // Earliest-slot BTB priority cover when both ways match in same 16B fetch block
            cover(w0_elig && w1_elig && (f_w0_off != f_w1_off));
        end
    end
`endif

endmodule
