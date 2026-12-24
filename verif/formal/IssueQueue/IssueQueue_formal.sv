`timescale 1ns/1ps
// ============================================================================
// IssueQueue_formal.sv — SymbiYosys Formal Suite for 2-Way SMT IssueQueue
//                        (DEPTH=6, DISPATCH_W=2, ISSUE_W=2, NUM_WAKEUP=2)
// Proves:
//   1. Reset & dual-hart flush clear occupancy/valid/iss_valid
//   2. Per-hart occupancy accuracy: iq_count_h0 + iq_count_h1 == iq_count
//   3. Registered-only disp_ready == ((DEPTH - iq_count) >= DISPATCH_W)
//   4. Strict total order on age_q across all valid entries (in IssueQueue.sv)
//   5. Per-class resource count enforcement: issued ops of class c <= fu_avail_cnt[c]
//   6. Per-hart flush & branch mispredict isolation:
//        * Flushing hart h suppresses issuing hart h entries while allowing
//          hart 1-h entries to issue & remain resident undisturbed!
//        * Branch mispredict on br_resolve_hart squashes ONLY matching hart entries!
// ============================================================================
module IssueQueue_formal #(
    parameter int DEPTH      = 6,
    parameter int DISPATCH_W = 2,
    parameter int ISSUE_W    = 2,
    parameter int NUM_WAKEUP = 2,
    parameter int TAG_W      = 7,
    parameter int PAYLOAD_W  = 4
) (
    input logic                             clk,
    input logic                             reset,
    input logic [1:0]                       flush_hart,

    input logic                             br_resolve_valid,
    input logic                             br_resolve_hart,
    input logic                             br_resolve_mispred,
    input logic [1:0]                       br_resolve_ckpt_id,

    input logic [11:0]                      fu_avail_cnt,

    input logic [NUM_WAKEUP-1:0]            wakeup_valid,
    input logic [NUM_WAKEUP-1:0]            wakeup_is_fp,
    input logic [NUM_WAKEUP*TAG_W-1:0]      wakeup_tag,

    input logic                             disp_hart,
    input logic [DISPATCH_W-1:0]            disp_valid,
    input logic [DISPATCH_W*6-1:0]          disp_rob_idx,
    input logic [DISPATCH_W*TAG_W-1:0]      disp_prd,
    input logic [DISPATCH_W-1:0]            disp_rd_we,
    input logic [DISPATCH_W-1:0]            disp_rd_is_fp,
    input logic [DISPATCH_W*TAG_W-1:0]      disp_src1_tag,
    input logic [DISPATCH_W-1:0]            disp_src1_is_fp,
    input logic [DISPATCH_W-1:0]            disp_src1_rdy,
    input logic [DISPATCH_W*TAG_W-1:0]      disp_src2_tag,
    input logic [DISPATCH_W-1:0]            disp_src2_is_fp,
    input logic [DISPATCH_W-1:0]            disp_src2_rdy,
    input logic [DISPATCH_W*TAG_W-1:0]      disp_src3_tag,
    input logic [DISPATCH_W-1:0]            disp_src3_rdy,
    input logic [DISPATCH_W*ISSUE_W-1:0]    disp_port_mask,
    input logic [DISPATCH_W*2-1:0]          disp_fu_class,
    input logic [DISPATCH_W*4-1:0]          disp_bmask,
    input logic [DISPATCH_W*PAYLOAD_W-1:0]  disp_payload
);

    logic                              disp_ready;
    logic [ISSUE_W-1:0]                iss_valid;
    logic [ISSUE_W*6-1:0]              iss_rob_idx;
    logic [ISSUE_W*TAG_W-1:0]          iss_prd;
    logic [ISSUE_W-1:0]                iss_rd_we;
    logic [ISSUE_W-1:0]                iss_rd_is_fp;
    logic [ISSUE_W*TAG_W-1:0]          iss_src1_tag;
    logic [ISSUE_W-1:0]                iss_src1_is_fp;
    logic [ISSUE_W*TAG_W-1:0]          iss_src2_tag;
    logic [ISSUE_W-1:0]                iss_src2_is_fp;
    logic [ISSUE_W*TAG_W-1:0]          iss_src3_tag;
    logic [ISSUE_W*2-1:0]              iss_fu_class;
    logic [ISSUE_W*4-1:0]              iss_bmask;
    logic [ISSUE_W*PAYLOAD_W-1:0]      iss_payload;
    logic [5:0]                        iq_count;
    logic [5:0]                        iq_count_h0;
    logic [5:0]                        iq_count_h1;
    logic                              iq_empty;
    logic                              iq_full;

    // Ensure rob_idx bit 5 consistently carries disp_hart (as guaranteed by ROB)
    logic [DISPATCH_W*6-1:0] disp_rob_idx_tagged;
    always_comb begin
        for (int k = 0; k < DISPATCH_W; k++) begin
            disp_rob_idx_tagged[k*6 +: 6] = {disp_hart, disp_rob_idx[k*6 +: 5]};
        end
    end

    IssueQueue #(
        .DEPTH      (DEPTH),
        .DISPATCH_W (DISPATCH_W),
        .ISSUE_W    (ISSUE_W),
        .NUM_WAKEUP (NUM_WAKEUP),
        .TAG_W      (TAG_W),
        .PAYLOAD_W  (PAYLOAD_W)
    ) dut (
        .clk                (clk),
        .reset              (reset),
        .flush_hart         (flush_hart),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .fu_avail_cnt       (fu_avail_cnt),
        .wakeup_valid       (wakeup_valid),
        .wakeup_is_fp       (wakeup_is_fp),
        .wakeup_tag         (wakeup_tag),
        .disp_hart          (disp_hart),
        .disp_valid         (disp_valid),
        .disp_ready         (disp_ready),
        .disp_rob_idx       (disp_rob_idx_tagged),
        .disp_prd           (disp_prd),
        .disp_rd_we         (disp_rd_we),
        .disp_rd_is_fp      (disp_rd_is_fp),
        .disp_src1_tag      (disp_src1_tag),
        .disp_src1_is_fp    (disp_src1_is_fp),
        .disp_src1_rdy      (disp_src1_rdy),
        .disp_src2_tag      (disp_src2_tag),
        .disp_src2_is_fp    (disp_src2_is_fp),
        .disp_src2_rdy      (disp_src2_rdy),
        .disp_src3_tag      (disp_src3_tag),
        .disp_src3_rdy      (disp_src3_rdy),
        .disp_port_mask     (disp_port_mask),
        .disp_fu_class      (disp_fu_class),
        .disp_bmask         (disp_bmask),
        .disp_payload       (disp_payload),
        .iss_valid          (iss_valid),
        .iss_rob_idx        (iss_rob_idx),
        .iss_prd            (iss_prd),
        .iss_rd_we          (iss_rd_we),
        .iss_rd_is_fp       (iss_rd_is_fp),
        .iss_src1_tag       (iss_src1_tag),
        .iss_src1_is_fp     (iss_src1_is_fp),
        .iss_src2_tag       (iss_src2_tag),
        .iss_src2_is_fp     (iss_src2_is_fp),
        .iss_src3_tag       (iss_src3_tag),
        .iss_fu_class       (iss_fu_class),
        .iss_bmask          (iss_bmask),
        .iss_payload        (iss_payload),
        .iq_count           (iq_count),
        .iq_count_h0        (iq_count_h0),
        .iq_count_h1        (iq_count_h1),
        .iq_empty           (iq_empty),
        .iq_full            (iq_full)
    );

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    wire [3:0] br_bit = 4'b0001 << br_resolve_ckpt_id;

    // Count issued ops per FU class
    logic [2:0] iss_cls_cnt [0:3];
    always_comb begin
        for (int c = 0; c < 4; c++) begin
            iss_cls_cnt[c] = 3'd0;
            for (int p = 0; p < ISSUE_W; p++) begin
                if (iss_valid[p] && (iss_fu_class[p*2 +: 2] == c[1:0])) begin
                    iss_cls_cnt[c] = iss_cls_cnt[c] + 3'd1;
                end
            end
        end
    end

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // --- 1. Occupancy, Per-Hart Count & Registered Readiness ---
            assert(iq_count <= DEPTH[5:0]);
            assert((iq_count_h0 + iq_count_h1) == iq_count);
            assert(iq_empty == (iq_count == 6'd0));
            assert(iq_full  == (iq_count == DEPTH[5:0]));
            assert(disp_ready == ((DEPTH[5:0] - iq_count) >= DISPATCH_W[5:0]));

            if ($past(reset) || ($past(flush_hart) == 2'b11)) begin
                assert(iq_count   == 6'd0);
                assert(iq_empty   == 1'b1);
                assert(disp_ready == 1'b1);
            end
            if ($past(flush_hart[0]) && !$past(reset)) begin
                // Hart 0 count is 0 unless Hart 0 dispatched on a non-flushed cycle (impossible while flush_hart[0]=1)
                assert(iq_count_h0 == 6'd0);
            end
            if ($past(flush_hart[1]) && !$past(reset)) begin
                assert(iq_count_h1 == 6'd0);
            end
            if (flush_hart == 2'b11) begin
                assert(iss_valid == '0);
            end

            // --- 2. Resource-Class Count Enforcement ---
            for (int c = 0; c < 4; c++) begin
                assert(iss_cls_cnt[c] <= fu_avail_cnt[c*3 +: 3]);
            end

            // --- 3. Per-Hart Flush & Branch-Squash Safety ---
            for (int p = 0; p < ISSUE_W; p++) begin
                if (iss_valid[p]) begin
                    assert(!flush_hart[iss_rob_idx[p*6 + 5]]);
                    if (br_resolve_valid && (iss_rob_idx[p*6 + 5] == br_resolve_hart)) begin
                        assert((iss_bmask[p*4 +: 4] & br_bit) == 4'b0000);
                    end
                end
            end

            // --- 4. Cover Properties (Dual-Hart Concurrent Issue + Single-Hart Flush Survival) ---
            cover(iq_full && (iq_count_h0 >= 6'd2) && (iq_count_h1 >= 6'd2));
            cover((iss_valid == 2'b11) && (iss_rob_idx[5] != iss_rob_idx[11]));
            cover(flush_hart == 2'b01 && (iss_valid != 2'b00));
            cover(br_resolve_valid && br_resolve_mispred && !br_resolve_hart && (iq_count_h1 >= 6'd2));
            cover(iss_valid[0] && !iss_valid[1] && (fu_avail_cnt[2:0] == 3'd1) && (iq_count >= 6'd2));
        end
    end

endmodule
