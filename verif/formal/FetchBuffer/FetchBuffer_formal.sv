`timescale 1ns/1ps
// ============================================================================
// FetchBuffer_formal.sv — SymbiYosys Formal Suite for FetchBuffer (DEPTH=8)
// Proves:
//   1. Reset & synchronous flush clear count/empty/full/enq_ready/deq_valid
//   2. Registered-only backpressure: enq_ready == (fb_count <= DEPTH - 4)
//   3. Contiguous deq_valid mask & zeroed invalid lane payloads
//   4. Exact occupancy bounds (0..DEPTH) and count conservation across
//      simultaneous 4-wide masked enqueue & clamped 4-wide dequeue
//   5. End-to-end shadow FIFO data integrity (PC, instr, branch slot vs
//      fall-through target, GHR/RAS snapshots, exception cause) via arbitrary
//      tracked-slot proof in BMC (constant-index muxes for fast z3 solving)
// ============================================================================
module FetchBuffer_formal #(
    parameter int DEPTH = 8
) (
    input logic         clk,
    input logic         reset,
    input logic         flush,

    input logic         enq_valid,
    input logic [3:0]   enq_mask,
    input logic [31:0]  enq_pc_base,
    input logic [127:0] enq_fetch_line,
    input logic         enq_pred_taken,
    input logic [1:0]   enq_pred_br_offset,
    input logic [1:0]   enq_pred_br_type,
    input logic [31:0]  enq_pred_target,
    input logic [9:0]   enq_ghr,
    input logic [2:0]   enq_ras_tos,
    input logic [3:0]   enq_ras_cnt,
    input logic         enq_exc_valid,
    input logic [3:0]   enq_exc_cause,

    input logic [2:0]   deq_ready_cnt,
    input logic         tr_sample
);

    logic         enq_ready;
    logic [3:0]   deq_valid;
    logic [127:0] deq_pc;
    logic [127:0] deq_instr;
    logic [3:0]   deq_pred_taken;
    logic [7:0]   deq_pred_br_type;
    logic [127:0] deq_pred_target;
    logic [39:0]  deq_ghr;
    logic [11:0]  deq_ras_tos;
    logic [15:0]  deq_ras_cnt;
    logic [3:0]   deq_exc_valid;
    logic [15:0]  deq_exc_cause;
    logic [4:0]   fb_count;
    logic         fb_empty;
    logic         fb_full;

    FetchBuffer #(.DEPTH(DEPTH)) dut (
        .clk                (clk),
        .reset              (reset),
        .flush              (flush),
        .enq_valid          (enq_valid),
        .enq_mask           (enq_mask),
        .enq_pc_base        (enq_pc_base),
        .enq_fetch_line     (enq_fetch_line),
        .enq_pred_taken     (enq_pred_taken),
        .enq_pred_br_offset (enq_pred_br_offset),
        .enq_pred_br_type   (enq_pred_br_type),
        .enq_pred_target    (enq_pred_target),
        .enq_ghr            (enq_ghr),
        .enq_ras_tos        (enq_ras_tos),
        .enq_ras_cnt        (enq_ras_cnt),
        .enq_exc_valid      (enq_exc_valid),
        .enq_exc_cause      (enq_exc_cause),
        .enq_ready          (enq_ready),
        .deq_valid          (deq_valid),
        .deq_ready_cnt      (deq_ready_cnt),
        .deq_pc             (deq_pc),
        .deq_instr          (deq_instr),
        .deq_pred_taken     (deq_pred_taken),
        .deq_pred_br_type   (deq_pred_br_type),
        .deq_pred_target    (deq_pred_target),
        .deq_ghr            (deq_ghr),
        .deq_ras_tos        (deq_ras_tos),
        .deq_ras_cnt        (deq_ras_cnt),
        .deq_exc_valid      (deq_exc_valid),
        .deq_exc_cause      (deq_exc_cause),
        .fb_count           (fb_count),
        .fb_empty           (fb_empty),
        .fb_full            (fb_full)
    );

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    // Expected counts
    wire [2:0] enq_pop = {2'b00, enq_mask[0]} + {2'b00, enq_mask[1]} +
                         {2'b00, enq_mask[2]} + {2'b00, enq_mask[3]};
    wire [2:0] act_enq = (enq_valid && enq_ready && !flush) ? enq_pop : 3'd0;
    wire [2:0] deq_lim = (deq_ready_cnt > 3'd4) ? 3'd4 : deq_ready_cnt;
    wire [2:0] act_deq = flush ? 3'd0 : (({2'b00, deq_lim} > fb_count) ? fb_count[2:0] : deq_lim);

`ifdef BMC
    // Single arbitrary tracked-entry shadow FIFO checker (uses constant 4:1 muxes for fast z3)
    logic        tr_active;
    logic [4:0]  tr_pos;
    logic [31:0] tr_pc;
    logic [31:0] tr_instr;
    logic        tr_pred_taken;
    logic [1:0]  tr_pred_btype;
    logic [31:0] tr_pred_target;
    logic [9:0]  tr_ghr;
    logic [2:0]  tr_ras_tos;
    logic [3:0]  tr_ras_cnt;
    logic        tr_exc_valid;
    logic [3:0]  tr_exc_cause;

    (* anyconst *) logic [1:0] tr_pick_slot;

    logic [1:0]  pick_off;
    logic [31:0] pick_instr;
    always_comb begin
        case (tr_pick_slot)
            2'd0: begin pick_off = 2'd0;                                                       pick_instr = enq_fetch_line[31:0];   end
            2'd1: begin pick_off = {1'b0, enq_mask[0]};                                        pick_instr = enq_fetch_line[63:32];  end
            2'd2: begin pick_off = {1'b0, enq_mask[0]} + {1'b0, enq_mask[1]};                  pick_instr = enq_fetch_line[95:64];  end
            2'd3: begin pick_off = {1'b0, enq_mask[0]} + {1'b0, enq_mask[1]} + {1'b0, enq_mask[2]}; pick_instr = enq_fetch_line[127:96]; end
        endcase
    end

    // Constant-slice readout for tracked visible lane tr_pos[1:0]
    logic        obs_valid, obs_ptaken, obs_exc;
    logic [1:0]  obs_btype;
    logic [2:0]  obs_rtos;
    logic [3:0]  obs_rcnt, obs_ecause;
    logic [9:0]  obs_ghr;
    logic [31:0] obs_pc, obs_instr, obs_ptgt;
    always_comb begin
        case (tr_pos[1:0])
            2'd0: begin
                obs_valid = deq_valid[0]; obs_pc = deq_pc[31:0]; obs_instr = deq_instr[31:0];
                obs_ptaken = deq_pred_taken[0]; obs_btype = deq_pred_br_type[1:0]; obs_ptgt = deq_pred_target[31:0];
                obs_ghr = deq_ghr[9:0]; obs_rtos = deq_ras_tos[2:0]; obs_rcnt = deq_ras_cnt[3:0];
                obs_exc = deq_exc_valid[0]; obs_ecause = deq_exc_cause[3:0];
            end
            2'd1: begin
                obs_valid = deq_valid[1]; obs_pc = deq_pc[63:32]; obs_instr = deq_instr[63:32];
                obs_ptaken = deq_pred_taken[1]; obs_btype = deq_pred_br_type[3:2]; obs_ptgt = deq_pred_target[63:32];
                obs_ghr = deq_ghr[19:10]; obs_rtos = deq_ras_tos[5:3]; obs_rcnt = deq_ras_cnt[7:4];
                obs_exc = deq_exc_valid[1]; obs_ecause = deq_exc_cause[7:4];
            end
            2'd2: begin
                obs_valid = deq_valid[2]; obs_pc = deq_pc[95:64]; obs_instr = deq_instr[95:64];
                obs_ptaken = deq_pred_taken[2]; obs_btype = deq_pred_br_type[5:4]; obs_ptgt = deq_pred_target[95:64];
                obs_ghr = deq_ghr[29:20]; obs_rtos = deq_ras_tos[8:6]; obs_rcnt = deq_ras_cnt[11:8];
                obs_exc = deq_exc_valid[2]; obs_ecause = deq_exc_cause[11:8];
            end
            default: begin
                obs_valid = deq_valid[3]; obs_pc = deq_pc[127:96]; obs_instr = deq_instr[127:96];
                obs_ptaken = deq_pred_taken[3]; obs_btype = deq_pred_br_type[7:6]; obs_ptgt = deq_pred_target[127:96];
                obs_ghr = deq_ghr[39:30]; obs_rtos = deq_ras_tos[11:9]; obs_rcnt = deq_ras_cnt[15:12];
                obs_exc = deq_exc_valid[3]; obs_ecause = deq_exc_cause[15:12];
            end
        endcase
    end
`endif

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
`ifdef BMC
            tr_active <= 1'b0;
`endif
        end else begin
            assume(reset == 1'b0);

            // --- 1. Structural & Occupancy Invariants (Inductive) ---
            assert(fb_count <= DEPTH[4:0]);
            assert(fb_empty == (fb_count == 5'd0));
            assert(fb_full  == (fb_count == DEPTH[4:0]));
            assert(enq_ready == (fb_count <= (DEPTH[4:0] - 5'd4)));

            // --- 2. Contiguous Dequeue Validity & Zeroed Invalid Lanes ---
            for (int k = 0; k < 4; k++) begin
                assert(deq_valid[k] == (fb_count > k[4:0]));
                if (!deq_valid[k]) begin
                    assert(deq_pc[k*32 +: 32]          == 32'b0);
                    assert(deq_instr[k*32 +: 32]       == 32'b0);
                    assert(deq_pred_taken[k]           == 1'b0);
                    assert(deq_pred_br_type[k*2 +: 2]  == 2'b00);
                    assert(deq_pred_target[k*32 +: 32] == 32'b0);
                    assert(deq_ghr[k*10 +: 10]         == 10'b0);
                    assert(deq_ras_tos[k*3 +: 3]       == 3'b0);
                    assert(deq_ras_cnt[k*4 +: 4]       == 4'b0);
                    assert(deq_exc_valid[k]            == 1'b0);
                    assert(deq_exc_cause[k*4 +: 4]     == 4'b0);
                end
            end

            // --- 3. Exact Count Transition & Flush/Reset Clearing ---
            if ($past(reset) || $past(flush)) begin
                assert(fb_count  == 5'd0);
                assert(fb_empty  == 1'b1);
                assert(fb_full   == 1'b0);
                assert(enq_ready == 1'b1);
                assert(deq_valid == 4'b0000);
            end else begin
                assert(fb_count == ($past(fb_count) + {2'b00, $past(act_enq)} - {2'b00, $past(act_deq)}));
            end

`ifdef BMC
            // --- 4. Arbitrary Tracked Item End-to-End Integrity Proof ---
            if (tr_active) begin
                assert(tr_pos < fb_count);
                if (tr_pos < 5'd4) begin
                    assert(obs_valid  == 1'b1);
                    assert(obs_pc     == tr_pc);
                    assert(obs_instr  == tr_instr);
                    assert(obs_ptaken == tr_pred_taken);
                    assert(obs_btype  == tr_pred_btype);
                    assert(obs_ptgt   == tr_pred_target);
                    assert(obs_ghr    == tr_ghr);
                    assert(obs_rtos   == tr_ras_tos);
                    assert(obs_rcnt   == tr_ras_cnt);
                    assert(obs_exc    == tr_exc_valid);
                    assert(obs_ecause == tr_exc_cause);
                end
            end

            if (flush) begin
                tr_active <= 1'b0;
            end else if (tr_active) begin
                if ({2'b00, act_deq} > tr_pos) tr_active <= 1'b0;
                else                           tr_pos    <= tr_pos - {2'b00, act_deq};
            end else if (tr_sample && enq_valid && enq_ready && enq_mask[tr_pick_slot]) begin
                tr_active      <= 1'b1;
                tr_pos         <= fb_count + {3'b000, pick_off} - {2'b00, act_deq};
                tr_pc          <= {enq_pc_base[31:4], tr_pick_slot, 2'b00};
                tr_instr       <= pick_instr;
                tr_pred_taken  <= enq_pred_taken && (tr_pick_slot == enq_pred_br_offset);
                tr_pred_btype  <= (enq_pred_taken && (tr_pick_slot == enq_pred_br_offset))
                                  ? enq_pred_br_type : 2'b00;
                tr_pred_target <= (enq_pred_taken && (tr_pick_slot == enq_pred_br_offset))
                                  ? enq_pred_target
                                  : ({enq_pc_base[31:4], tr_pick_slot, 2'b00} + 32'd4);
                tr_ghr         <= enq_ghr;
                tr_ras_tos     <= enq_ras_tos;
                tr_ras_cnt     <= enq_ras_cnt;
                tr_exc_valid   <= enq_exc_valid;
                tr_exc_cause   <= enq_exc_valid ? enq_exc_cause : 4'b0;
            end

            // --- 5. Cover Properties ---
            cover(fb_full);
            cover(!enq_ready && enq_valid);
            cover(fb_count >= 5'd4 && act_enq == 3'd4 && act_deq == 3'd4);
            cover(tr_active && (tr_pos == 5'd0) && (act_deq > 3'd0) && tr_pred_taken);
            cover(fb_count >= 5'd5 && flush);
`endif
        end
    end

endmodule
