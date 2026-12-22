`timescale 1ns/1ps
// ============================================================================
// FetchBuffer.sv — 16-Entry, 4-Wide Enqueue / 4-Wide Dequeue Fetch Queue
// ============================================================================
// Decouples the 4-wide L1I + BranchPredictor frontend (IF1/IF2) from the
// 4-wide Decode/Rename backend (ID/RN/DISP).
//   - Accepts up to 4 instructions per cycle from an aligned 16B fetch line,
//     compacting valid slots (`enq_mask[3:0]`) into contiguous circular entries.
//   - Supplies up to 4 contiguous instructions per cycle (`deq_valid[3:0]`) to
//     the 4-wide Decode stage, consuming `min(deq_ready_cnt, count, 4)` entries.
//   - `enq_ready` depends strictly on registered occupancy (`count <= DEPTH-4`)
//     to guarantee zero combinational ready-valid loops with BranchPredictor.
//   - 1-cycle synchronous `flush` clears pointers and occupancy immediately.
// ============================================================================

module FetchBuffer #(
    parameter int DEPTH = 16 // Circular buffer depth (power of 2, >= 8)
) (
    input  logic         clk,              // System clock
    input  logic         reset,            // Synchronous active-high reset
    input  logic         flush,            // Synchronous pipeline flush (branch mispredict / trap)

    // --- 4-Wide Enqueue Interface (from IF2: L1I_Cache + BranchPredictor) ---
    input  logic         enq_valid,        // High when IF2 presents a valid fetch packet
    input  logic [3:0]   enq_mask,         // Per-slot validity mask [3:0] within 16B fetch line
    input  logic [31:0]  enq_pc_base,      // 16-byte aligned fetch-block base PC (bits [3:0] ignored)
    input  logic [127:0] enq_fetch_line,   // 4 x 32-bit instructions {word3, word2, word1, word0}
    input  logic         enq_pred_taken,   // High if a branch in this fetch block was predicted taken
    input  logic [1:0]   enq_pred_br_offset, // Slot offset [0..3] of predicted branch in fetch block
    input  logic [1:0]   enq_pred_br_type, // Predicted branch type (0=COND, 1=JAL, 2=CALL, 3=RET)
    input  logic [31:0]  enq_pred_target,  // Predicted branch target PC (applied to predicted branch slot)
    input  logic [9:0]   enq_ghr,          // Pre-block speculative GHR snapshot
    input  logic [2:0]   enq_ras_tos,      // Pre-block speculative RAS top-of-stack pointer snapshot
    input  logic [3:0]   enq_ras_cnt,      // Pre-block speculative RAS count snapshot
    input  logic         enq_exc_valid,    // High on I-TLB page fault or L1I bus access fault
    input  logic [3:0]   enq_exc_cause,    // RISC-V fetch exception cause (1=access, 12=page fault)
    output logic         enq_ready,        // High when buffer has >= 4 free entries (registered-only)

    // --- 4-Wide Dequeue Interface (to ID Stage; lane k at [k*W +: W]) ---
    output logic [3:0]   deq_valid,        // Contiguous lane validity mask (lane k valid iff count > k)
    input  logic [2:0]   deq_ready_cnt,    // Number of lanes [0..4] consumed by ID this cycle
    output logic [127:0] deq_pc,           // 4 x 32-bit instruction PCs
    output logic [127:0] deq_instr,        // 4 x 32-bit raw RISC-V instructions
    output logic [3:0]   deq_pred_taken,   // 4 x 1-bit per-instruction predicted-taken flags
    output logic [7:0]   deq_pred_br_type, // 4 x 2-bit per-instruction predicted branch types
    output logic [127:0] deq_pred_target,  // 4 x 32-bit per-instruction predicted target (or pc+4)
    output logic [39:0]  deq_ghr,          // 4 x 10-bit pre-block GHR snapshots
    output logic [11:0]  deq_ras_tos,      // 4 x 3-bit pre-block RAS TOS snapshots
    output logic [15:0]  deq_ras_cnt,      // 4 x 4-bit pre-block RAS count snapshots
    output logic [3:0]   deq_exc_valid,    // 4 x 1-bit per-instruction fetch exception valid flags
    output logic [15:0]  deq_exc_cause,    // 4 x 4-bit per-instruction fetch exception causes

    // --- Status Outputs ---
    output logic [4:0]   fb_count,         // Current number of valid entries [0..DEPTH]
    output logic         fb_empty,         // High when buffer is empty (fb_count == 0)
    output logic         fb_full           // High when buffer is completely full (fb_count == DEPTH)
);

    localparam int PTR_W = $clog2(DEPTH);  // 4 bits for DEPTH=16
    localparam logic [4:0] DEPTH_U5     = DEPTH[4:0];
    localparam logic [4:0] ENQ_THRESH   = DEPTH_U5 - 5'd4;

    // ------------------------------------------------------------------------
    // 1. Entry Storage Arrays (Unreset Bulk Data, Gated by count/head/tail)
    // ------------------------------------------------------------------------
    logic [31:0] mem_pc          [0:DEPTH-1];
    logic [31:0] mem_instr       [0:DEPTH-1];
    logic        mem_pred_taken  [0:DEPTH-1];
    logic [1:0]  mem_pred_btype  [0:DEPTH-1];
    logic [31:0] mem_pred_target [0:DEPTH-1];
    logic [9:0]  mem_ghr         [0:DEPTH-1];
    logic [2:0]  mem_ras_tos     [0:DEPTH-1];
    logic [3:0]  mem_ras_cnt     [0:DEPTH-1];
    logic        mem_exc_valid   [0:DEPTH-1];
    logic [3:0]  mem_exc_cause   [0:DEPTH-1];

    logic [PTR_W-1:0] head_q;
    logic [PTR_W-1:0] tail_q;
    logic [4:0]       count_q;

    // Tie off ignored low 4 bits of 16B-aligned enq_pc_base
    logic _unused_fb;
    assign _unused_fb = &{1'b0, enq_pc_base[3:0]};

    // ------------------------------------------------------------------------
    // 2. Enqueue Compaction & Handshake Logic
    // ------------------------------------------------------------------------
    // Pure registered occupancy check prevents combinational loops with BranchPredictor
    assign enq_ready = (count_q <= ENQ_THRESH);
    assign fb_count  = count_q;
    assign fb_empty  = (count_q == 5'd0);
    assign fb_full   = (count_q == DEPTH_U5);

    // Per-slot prefix popcount: compact slot s into tail_q + slot_off[s]
    logic [1:0] slot_off [0:3];
    logic [2:0] enq_popcnt;
    always_comb begin
        slot_off[0] = 2'd0;
        slot_off[1] = {1'b0, enq_mask[0]};
        slot_off[2] = {1'b0, enq_mask[0]} + {1'b0, enq_mask[1]};
        slot_off[3] = {1'b0, enq_mask[0]} + {1'b0, enq_mask[1]} + {1'b0, enq_mask[2]};
        enq_popcnt  = {2'b00, enq_mask[0]} + {2'b00, enq_mask[1]} +
                      {2'b00, enq_mask[2]} + {2'b00, enq_mask[3]};
    end

    wire       do_enq      = enq_valid && enq_ready && !flush;
    wire [2:0] act_enq_cnt = do_enq ? enq_popcnt : 3'd0;

    // Clamp dequeue count to min(deq_ready_cnt, 4, count_q)
    wire [2:0] deq_req_clamped = (deq_ready_cnt > 3'd4) ? 3'd4 : deq_ready_cnt;
    wire [2:0] act_deq_cnt     = flush ? 3'd0 :
                                 (({2'b00, deq_req_clamped} > count_q) ? count_q[2:0] : deq_req_clamped);

    // ------------------------------------------------------------------------
    // 3. 4-Wide Dequeue Readout (Combinational from Circular Buffer Head)
    // ------------------------------------------------------------------------
    always_comb begin
        logic [PTR_W-1:0] ridx;
        for (int k = 0; k < 4; k++) begin
            ridx = head_q + k[PTR_W-1:0];

            deq_valid[k]                 = (count_q > {2'b00, k[2:0]});
            deq_pc[k*32 +: 32]           = deq_valid[k] ? mem_pc[ridx]          : 32'b0;
            deq_instr[k*32 +: 32]        = deq_valid[k] ? mem_instr[ridx]       : 32'b0;
            deq_pred_taken[k]            = deq_valid[k] ? mem_pred_taken[ridx]  : 1'b0;
            deq_pred_br_type[k*2 +: 2]   = deq_valid[k] ? mem_pred_btype[ridx]  : 2'b00;
            deq_pred_target[k*32 +: 32]  = deq_valid[k] ? mem_pred_target[ridx] : 32'b0;
            deq_ghr[k*10 +: 10]          = deq_valid[k] ? mem_ghr[ridx]         : 10'b0;
            deq_ras_tos[k*3 +: 3]        = deq_valid[k] ? mem_ras_tos[ridx]     : 3'b0;
            deq_ras_cnt[k*4 +: 4]        = deq_valid[k] ? mem_ras_cnt[ridx]     : 4'b0;
            deq_exc_valid[k]             = deq_valid[k] ? mem_exc_valid[ridx]   : 1'b0;
            deq_exc_cause[k*4 +: 4]      = deq_valid[k] ? mem_exc_cause[ridx]   : 4'b0;
        end
    end

    // Precompute enqueue slot write targets and per-slot branch metadata
    logic [PTR_W-1:0] enq_widx    [0:3];
    logic [31:0]      enq_slot_pc [0:3];
    logic             enq_is_br   [0:3];
    always_comb begin
        for (int s = 0; s < 4; s++) begin
            enq_widx[s]    = tail_q + {{(PTR_W-2){1'b0}}, slot_off[s]};
            enq_slot_pc[s] = {enq_pc_base[31:4], s[1:0], 2'b00};
            enq_is_br[s]   = enq_pred_taken && (s[1:0] == enq_pred_br_offset);
        end
    end

    // ------------------------------------------------------------------------
    // 4. Sequential Pointer & Storage Updates
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset || flush) begin
            head_q  <= '0;
            tail_q  <= '0;
            count_q <= 5'd0;
        end else begin
            head_q  <= head_q  + {{(PTR_W-3){1'b0}}, act_deq_cnt};
            tail_q  <= tail_q  + {{(PTR_W-3){1'b0}}, act_enq_cnt};
            count_q <= count_q + {2'b00, act_enq_cnt} - {2'b00, act_deq_cnt};
        end
    end

    // Unreset payload storage writes (up to 4 distinct circular slots written per cycle)
    always_ff @(posedge clk) begin
        if (!reset && do_enq) begin
            for (int s = 0; s < 4; s++) begin
                if (enq_mask[s]) begin
                    mem_pc[enq_widx[s]]          <= enq_slot_pc[s];
                    mem_instr[enq_widx[s]]       <= enq_fetch_line[s*32 +: 32];
                    mem_pred_taken[enq_widx[s]]  <= enq_is_br[s];
                    mem_pred_btype[enq_widx[s]]  <= enq_is_br[s] ? enq_pred_br_type : 2'b00;
                    mem_pred_target[enq_widx[s]] <= enq_is_br[s] ? enq_pred_target  : (enq_slot_pc[s] + 32'd4);
                    mem_ghr[enq_widx[s]]         <= enq_ghr;
                    mem_ras_tos[enq_widx[s]]     <= enq_ras_tos;
                    mem_ras_cnt[enq_widx[s]]     <= enq_ras_cnt;
                    mem_exc_valid[enq_widx[s]]   <= enq_exc_valid;
                    mem_exc_cause[enq_widx[s]]   <= enq_exc_valid ? enq_exc_cause : 4'b0;
                end
            end
        end
    end

`ifdef FORMAL
    always @(posedge clk) begin
        if (!reset) begin
            assert(count_q <= DEPTH_U5);
            assert(count_q[PTR_W-1:0] == (tail_q - head_q));
        end
    end
`endif

endmodule
