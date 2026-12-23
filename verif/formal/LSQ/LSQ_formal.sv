`timescale 1ns/1ps
// ============================================================================
// LSQ_formal.sv — SymbiYosys Formal Suite for 2-Way SMT Split LSQ
//                 (2 x 6-Entry LQ + 2 x 6-Entry SQ = 12 LQ + 12 SQ total)
// Proves (combined with `ifdef FORMAL invariants in LSQ.sv):
//   1. Per-hart pointer & occupancy invariants: lq_count_h[h] <= 6,
//      sq_count_h[h] <= 6, sq_comm_pending_h[h] <= sq_count_h[h]
//   2. Registered per-hart disp_ready[h] == (lq_count <= 4 && sq_count <= 4)
//   3. Committed-store survival across per-hart flush & branch mispredicts
//   4. Cross-hart flush isolation: flushing Hart 0 leaves Hart 1's LQ & SQ intact
//   5. Cross-hart RVWMO coherence (verified in LSQ.sv `ifdef FORMAL)
//   6. Strictly-once ROB-head uncacheable MMIO serialization per hart
// ============================================================================
module LSQ_formal (
    input logic        clk,
    input logic        reset,
    input logic [1:0]  flush_hart,

    input logic        br_resolve_valid,
    input logic        br_resolve_hart,
    input logic        br_resolve_mispred,
    input logic [1:0]  br_resolve_ckpt_id,

    input logic        disp_hart,
    input logic [1:0]  disp_valid,
    input logic [1:0]  disp_is_store,
    input logic [11:0] disp_rob_idx,
    input logic [13:0] disp_prd,
    input logic [1:0]  disp_rd_we,
    input logic [1:0]  disp_rd_is_fp,
    input logic [5:0]  disp_funct3,
    input logic [7:0]  disp_bmask,

    input logic        agu_valid,
    input logic        agu_is_store,
    input logic [3:0]  agu_lsq_idx,
    input logic [31:0] agu_base,
    input logic [31:0] agu_imm,
    input logic [63:0] agu_store_data,

    input logic        dtlb_hit,
    input logic        dtlb_page_fault,
    input logic [19:0] dtlb_pa_ppn,
    input logic        ptw_access_fault,

    input logic        dcache_req_ready,
    input logic        dcache_resp_valid,
    input logic        dcache_resp_is_store,
    input logic [3:0]  dcache_resp_lq_idx,
    input logic [63:0] dcache_resp_rdata,
    input logic        dcache_resp_bus_fault,

    input logic [1:0]  rob_head_valid_h,
    input logic [11:0] rob_head_idx_h,
    input logic        comm_hart,
    input logic [2:0]  comm_ld_cnt,
    input logic [2:0]  comm_st_cnt
);

    logic [1:0]  disp_ready;
    logic [7:0]  disp_lsq_idx;
    logic        agu_ready;
    logic        dtlb_req_valid;
    logic        dtlb_req_hart;
    logic        dtlb_req_is_store;
    logic [31:0] dtlb_req_va;
    logic        dcache_req_valid;
    logic        dcache_req_is_store;
    logic        dcache_req_uncacheable;
    logic [31:0] dcache_req_addr;
    logic [19:0] dcache_req_pa_ppn;
    logic [7:0]  dcache_req_wstrb;
    logic [63:0] dcache_req_wdata;
    logic [3:0]  dcache_req_lq_idx;
    logic        ld_wb_valid;
    logic [63:0] ld_wb_data;
    logic [6:0]  ld_wb_prd;
    logic        ld_wb_rd_we;
    logic        ld_wb_rd_is_fp;
    logic [5:0]  ld_wb_rob_idx;
    logic        rob_wb_valid;
    logic [5:0]  rob_wb_rob_idx;
    logic        rob_wb_exc_valid;
    logic [3:0]  rob_wb_exc_cause;
    logic [31:0] rob_wb_exc_tval;
    logic        rob_wb_replay;
    logic [1:0]  head_mmio_done_h;
    logic [1:0]  head_mmio_exc_valid_h;
    logic [7:0]  head_mmio_exc_cause_h;
    logic [63:0] head_mmio_exc_tval_h;
    logic [7:0]  lq_count_h;
    logic [7:0]  sq_count_h;
    logic [7:0]  sq_comm_pending_h;
    logic [1:0]  lsq_empty_h;

    LSQ #(.LQ_DEPTH(6), .SQ_DEPTH(6)) dut (
        .clk                    (clk),
        .reset                  (reset),
        .flush_hart             (flush_hart),
        .br_resolve_valid       (br_resolve_valid),
        .br_resolve_hart        (br_resolve_hart),
        .br_resolve_mispred     (br_resolve_mispred),
        .br_resolve_ckpt_id     (br_resolve_ckpt_id),
        .disp_hart              (disp_hart),
        .disp_valid             (disp_valid),
        .disp_is_store          (disp_is_store),
        .disp_rob_idx           (disp_rob_idx),
        .disp_prd               (disp_prd),
        .disp_rd_we             (disp_rd_we),
        .disp_rd_is_fp          (disp_rd_is_fp),
        .disp_funct3            (disp_funct3),
        .disp_bmask             (disp_bmask),
        .disp_ready             (disp_ready),
        .disp_lsq_idx           (disp_lsq_idx),
        .agu_valid              (agu_valid),
        .agu_is_store           (agu_is_store),
        .agu_lsq_idx            (agu_lsq_idx),
        .agu_base               (agu_base),
        .agu_imm                (agu_imm),
        .agu_store_data         (agu_store_data),
        .agu_ready              (agu_ready),
        .dtlb_req_valid         (dtlb_req_valid),
        .dtlb_req_hart          (dtlb_req_hart),
        .dtlb_req_is_store      (dtlb_req_is_store),
        .dtlb_req_va            (dtlb_req_va),
        .dtlb_hit               (dtlb_hit),
        .dtlb_page_fault        (dtlb_page_fault),
        .dtlb_pa_ppn            (dtlb_pa_ppn),
        .ptw_access_fault       (ptw_access_fault),
        .dcache_req_valid       (dcache_req_valid),
        .dcache_req_is_store    (dcache_req_is_store),
        .dcache_req_uncacheable (dcache_req_uncacheable),
        .dcache_req_addr        (dcache_req_addr),
        .dcache_req_pa_ppn      (dcache_req_pa_ppn),
        .dcache_req_wstrb       (dcache_req_wstrb),
        .dcache_req_wdata       (dcache_req_wdata),
        .dcache_req_lq_idx      (dcache_req_lq_idx),
        .dcache_req_ready       (dcache_req_ready),
        .dcache_resp_valid      (dcache_resp_valid),
        .dcache_resp_is_store   (dcache_resp_is_store),
        .dcache_resp_lq_idx     (dcache_resp_lq_idx),
        .dcache_resp_rdata      (dcache_resp_rdata),
        .dcache_resp_bus_fault  (dcache_resp_bus_fault),
        .ld_wb_valid            (ld_wb_valid),
        .ld_wb_data             (ld_wb_data),
        .ld_wb_prd              (ld_wb_prd),
        .ld_wb_rd_we            (ld_wb_rd_we),
        .ld_wb_rd_is_fp         (ld_wb_rd_is_fp),
        .ld_wb_rob_idx          (ld_wb_rob_idx),
        .rob_wb_valid           (rob_wb_valid),
        .rob_wb_rob_idx         (rob_wb_rob_idx),
        .rob_wb_exc_valid       (rob_wb_exc_valid),
        .rob_wb_exc_cause       (rob_wb_exc_cause),
        .rob_wb_exc_tval        (rob_wb_exc_tval),
        .rob_wb_replay          (rob_wb_replay),
        .rob_head_valid_h       (rob_head_valid_h),
        .rob_head_idx_h         (rob_head_idx_h),
        .head_mmio_done_h       (head_mmio_done_h),
        .head_mmio_exc_valid_h  (head_mmio_exc_valid_h),
        .head_mmio_exc_cause_h  (head_mmio_exc_cause_h),
        .head_mmio_exc_tval_h   (head_mmio_exc_tval_h),
        .comm_hart              (comm_hart),
        .comm_ld_cnt            (comm_ld_cnt),
        .comm_st_cnt            (comm_st_cnt),
        .lq_count_h             (lq_count_h),
        .sq_count_h             (sq_count_h),
        .sq_comm_pending_h      (sq_comm_pending_h),
        .lsq_empty_h            (lsq_empty_h)
    );

    wire [3:0] lq_cnt0 = lq_count_h[3:0];
    wire [3:0] lq_cnt1 = lq_count_h[7:4];
    wire [3:0] sq_cnt0 = sq_count_h[3:0];
    wire [3:0] sq_cnt1 = sq_count_h[7:4];
    wire [3:0] sq_cp0  = sq_comm_pending_h[3:0];
    wire [3:0] sq_cp1  = sq_comm_pending_h[7:4];

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // --- 1. Per-Hart Pointer, Occupancy & Registered-Readiness Invariants ---
            for (int h = 0; h < 2; h++) begin
                assert(lq_count_h[h*4 +: 4] <= 4'd6);
                assert(sq_count_h[h*4 +: 4] <= 4'd6);
                assert(sq_comm_pending_h[h*4 +: 4] <= sq_count_h[h*4 +: 4]);
                assert(lsq_empty_h[h] == ((lq_count_h[h*4 +: 4] == 4'd0) && (sq_count_h[h*4 +: 4] == 4'd0)));
                assert(disp_ready[h]  == ((lq_count_h[h*4 +: 4] <= 4'd4) && (sq_count_h[h*4 +: 4] <= 4'd4)));
            end

            // --- 2. Top-Level Per-Hart MMIO & Flush Invariants ---
            if (dcache_req_valid && dcache_req_uncacheable) begin
                assert(rob_head_valid_h[dcache_req_lq_idx[3]]);
                assert(sq_comm_pending_h[dcache_req_lq_idx[3]*4 +: 4] == 4'd0);
            end
            if ($past(flush_hart[0]) && !$past(reset)) begin
                assert(lq_cnt0 == 4'd0);
                assert(sq_cnt0 == sq_cp0);
            end
            if ($past(flush_hart[1]) && !$past(reset)) begin
                assert(lq_cnt1 == 4'd0);
                assert(sq_cnt1 == sq_cp1);
            end

            // --- 3. Cover Properties (Dual-Hart Concurrent Occupancy & Cross-Hart Flush) ---
            cover((lq_cnt0 >= 4'd2) && (lq_cnt1 >= 4'd2));
            cover((sq_cnt0 >= 4'd2) && (sq_cnt1 >= 4'd2));
            cover($past(flush_hart == 2'b01) && !$past(reset) && (lq_cnt1 >= 4'd1));
            cover(dcache_req_valid && dcache_req_uncacheable && dcache_req_lq_idx[3]);
        end
    end

endmodule
