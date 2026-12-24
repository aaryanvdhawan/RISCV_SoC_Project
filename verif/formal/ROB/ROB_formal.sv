`timescale 1ns/1ps
// ============================================================================
// ROB_formal.sv — SymbiYosys Formal Suite for 2-Hart Split ROB (2 x 32-Entry, 4-Wide)
// Proves:
//   1. Reset clears both harts' count/head/tail/valid; full flush clears ONLY comm_hart
//   2. Registered per-hart alloc_ready[h] == (rob_count_h[h] <= 28) & count <= 32
//   3. Exact circular range invariant per hart (in ROB.sv `ifdef FORMAL)
//   4. Strict head priority on comm_hart: Async IRQ > Sync Exception > Replay > Commit
//   5. Flush mutual exclusion (trap / replay / serial on comm_hart; independent br_flush)
//   6. Contiguous comm_valid & strict head-only serialized retirement
//   7. Cross-hart isolation: trap/replay/serial flush on Hart 0 never clears Hart 1!
// ============================================================================
module ROB_formal (
    input logic         clk,
    input logic         reset,

    input logic         alloc_hart,
    input logic [3:0]   alloc_valid,
    input logic [127:0] alloc_pc,
    input logic [3:0]   alloc_rd_we,
    input logic [3:0]   alloc_rd_is_fp,
    input logic [19:0]  alloc_rd_arch,
    input logic [27:0]  alloc_prd_new,
    input logic [27:0]  alloc_prd_old,
    input logic [3:0]   alloc_is_store,
    input logic [3:0]   alloc_is_branch,
    input logic [7:0]   alloc_ckpt_id,
    input logic [3:0]   alloc_is_serial,
    input logic [3:0]   alloc_exc_valid,
    input logic [15:0]  alloc_exc_cause,
    input logic [127:0] alloc_exc_tval,

    input logic [4:0]   wb_alu_valid,
    input logic [29:0]  wb_alu_rob_idx,
    input logic         wb_br_mispred,
    input logic [31:0]  wb_br_target,
    input logic         wb_br_exc_valid,
    input logic [31:0]  wb_br_exc_tval,

    input logic         wb_muldiv_valid,
    input logic [5:0]   wb_muldiv_rob_idx,

    input logic [1:0]   wb_fp_valid,
    input logic [11:0]  wb_fp_rob_idx,
    input logic [9:0]   wb_fp_fflags,

    input logic         wb_lsu_valid,
    input logic [5:0]   wb_lsu_rob_idx,
    input logic         wb_lsu_exc_valid,
    input logic [3:0]   wb_lsu_exc_cause,
    input logic [31:0]  wb_lsu_exc_tval,
    input logic         wb_lsu_replay,

    input logic [1:0]   head_serial_done,
    input logic [1:0]   head_serial_flush,
    input logic [1:0]   head_serial_exc_valid,
    input logic [7:0]   head_serial_exc_cause,
    input logic [63:0]  head_serial_exc_tval,
    input logic [1:0]   irq_pending,
    input logic [7:0]   irq_cause
);

    logic [1:0]   alloc_ready;
    logic [23:0]  alloc_rob_idx;
    logic         comm_hart;
    logic [3:0]   comm_valid;
    logic [2:0]   comm_count;
    logic [23:0]  comm_rob_idx;
    logic [127:0] comm_pc;
    logic [3:0]   comm_rd_we;
    logic [3:0]   comm_rd_is_fp;
    logic [19:0]  comm_rd_arch;
    logic [27:0]  comm_prd_new;
    logic [27:0]  comm_prd_old;
    logic [3:0]   comm_is_store;
    logic [3:0]   comm_is_branch;
    logic [4:0]   comm_fflags;
    logic [11:0]  rob_head_idx_h;
    logic [1:0]   rob_head_valid_h;
    logic [1:0]   rob_head_ready_h;
    logic [1:0]   rob_head_is_serial_h;
    logic [63:0]  rob_head_pc_h;
    logic         trap_flush_valid;
    logic         trap_is_irq;
    logic [31:0]  trap_pc;
    logic [3:0]   trap_cause;
    logic [31:0]  trap_tval;
    logic         replay_flush_valid;
    logic [31:0]  replay_pc;
    logic         serial_flush_valid;
    logic         br_flush_valid;
    logic         br_flush_hart;
    logic [5:0]   br_flush_rob_idx;
    logic [31:0]  br_flush_target;
    logic [1:0]   br_flush_ckpt_id;
    logic [11:0]  rob_count_h;
    logic [1:0]   rob_empty_h;
    logic [1:0]   rob_full_h;

    ROB #(.DEPTH(32), .NUM_HARTS(2)) dut (
        .clk                   (clk),
        .reset                 (reset),
        .alloc_hart            (alloc_hart),
        .alloc_valid           (alloc_valid),
        .alloc_ready           (alloc_ready),
        .alloc_rob_idx         (alloc_rob_idx),
        .alloc_pc              (alloc_pc),
        .alloc_rd_we           (alloc_rd_we),
        .alloc_rd_is_fp        (alloc_rd_is_fp),
        .alloc_rd_arch         (alloc_rd_arch),
        .alloc_prd_new         (alloc_prd_new),
        .alloc_prd_old         (alloc_prd_old),
        .alloc_is_store        (alloc_is_store),
        .alloc_is_branch       (alloc_is_branch),
        .alloc_ckpt_id         (alloc_ckpt_id),
        .alloc_is_serial       (alloc_is_serial),
        .alloc_exc_valid       (alloc_exc_valid),
        .alloc_exc_cause       (alloc_exc_cause),
        .alloc_exc_tval        (alloc_exc_tval),
        .wb_alu_valid          (wb_alu_valid),
        .wb_alu_rob_idx        (wb_alu_rob_idx),
        .wb_br_mispred         (wb_br_mispred),
        .wb_br_target          (wb_br_target),
        .wb_br_exc_valid       (wb_br_exc_valid),
        .wb_br_exc_tval        (wb_br_exc_tval),
        .wb_muldiv_valid       (wb_muldiv_valid),
        .wb_muldiv_rob_idx     (wb_muldiv_rob_idx),
        .wb_fp_valid           (wb_fp_valid),
        .wb_fp_rob_idx         (wb_fp_rob_idx),
        .wb_fp_fflags          (wb_fp_fflags),
        .wb_lsu_valid          (wb_lsu_valid),
        .wb_lsu_rob_idx        (wb_lsu_rob_idx),
        .wb_lsu_exc_valid      (wb_lsu_exc_valid),
        .wb_lsu_exc_cause      (wb_lsu_exc_cause),
        .wb_lsu_exc_tval       (wb_lsu_exc_tval),
        .wb_lsu_replay         (wb_lsu_replay),
        .head_serial_done      (head_serial_done),
        .head_serial_flush     (head_serial_flush),
        .head_serial_exc_valid (head_serial_exc_valid),
        .head_serial_exc_cause (head_serial_exc_cause),
        .head_serial_exc_tval  (head_serial_exc_tval),
        .irq_pending           (irq_pending),
        .irq_cause             (irq_cause),
        .comm_hart             (comm_hart),
        .comm_valid            (comm_valid),
        .comm_count            (comm_count),
        .comm_rob_idx          (comm_rob_idx),
        .comm_pc               (comm_pc),
        .comm_rd_we            (comm_rd_we),
        .comm_rd_is_fp         (comm_rd_is_fp),
        .comm_rd_arch          (comm_rd_arch),
        .comm_prd_new          (comm_prd_new),
        .comm_prd_old          (comm_prd_old),
        .comm_is_store         (comm_is_store),
        .comm_is_branch        (comm_is_branch),
        .comm_fflags           (comm_fflags),
        .rob_head_idx_h        (rob_head_idx_h),
        .rob_head_valid_h      (rob_head_valid_h),
        .rob_head_ready_h      (rob_head_ready_h),
        .rob_head_is_serial_h  (rob_head_is_serial_h),
        .rob_head_pc_h         (rob_head_pc_h),
        .trap_flush_valid      (trap_flush_valid),
        .trap_is_irq           (trap_is_irq),
        .trap_pc               (trap_pc),
        .trap_cause            (trap_cause),
        .trap_tval             (trap_tval),
        .replay_flush_valid    (replay_flush_valid),
        .replay_pc             (replay_pc),
        .serial_flush_valid    (serial_flush_valid),
        .br_flush_valid        (br_flush_valid),
        .br_flush_hart         (br_flush_hart),
        .br_flush_rob_idx      (br_flush_rob_idx),
        .br_flush_target       (br_flush_target),
        .br_flush_ckpt_id      (br_flush_ckpt_id),
        .rob_count_h           (rob_count_h),
        .rob_empty_h           (rob_empty_h),
        .rob_full_h            (rob_full_h)
    );

    wire [5:0] cnt_h0 = rob_count_h[5:0];
    wire [5:0] cnt_h1 = rob_count_h[11:6];
    wire [5:0] cnt_cm = comm_hart ? cnt_h1 : cnt_h0;
    wire       full_flush_cm = trap_flush_valid || replay_flush_valid || serial_flush_valid;

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // --- 1. Per-Hart Circular Buffer & Occupancy Invariants ---
            for (int h = 0; h < 2; h++) begin
                assert(rob_count_h[h*6 +: 6] <= 6'd32);
                assert(rob_empty_h[h]        == (rob_count_h[h*6 +: 6] == 6'd0));
                assert(rob_full_h[h]         == (rob_count_h[h*6 +: 6] == 6'd32));
                assert(alloc_ready[h]        == (rob_count_h[h*6 +: 6] <= 6'd28));
                assert(rob_head_valid_h[h]   == !rob_empty_h[h]);
            end

            // --- 2. Reset & Per-Hart Full-Flush Clearing + Cross-Hart Isolation ---
            if ($past(reset)) begin
                assert(cnt_h0 == 6'd0 && cnt_h1 == 6'd0);
                assert(rob_empty_h == 2'b11);
                assert(alloc_ready == 2'b11);
            end else begin
                if ($past(full_flush_cm && !comm_hart)) begin
                    assert(cnt_h0 == 6'd0);
                    // Hart 1 preserved if Hart 1 did not allocate or branch-flush on the same cycle
                    if (!$past((alloc_valid != 4'b0000) && alloc_hart && alloc_ready[1]) &&
                        !$past(br_flush_valid && br_flush_hart)) begin
                        assert(cnt_h1 == $past(cnt_h1));
                    end
                end
                if ($past(full_flush_cm && comm_hart)) begin
                    assert(cnt_h1 == 6'd0);
                    if (!$past((alloc_valid != 4'b0000) && !alloc_hart && alloc_ready[0]) &&
                        !$past(br_flush_valid && !br_flush_hart)) begin
                        assert(cnt_h0 == $past(cnt_h0));
                    end
                end
            end

            // --- 3. Same-Hart Flush Mutual Exclusion & Strict Head Priority ---
            assert(!(trap_flush_valid && replay_flush_valid));
            assert(!(trap_flush_valid && serial_flush_valid));
            assert(!(replay_flush_valid && serial_flush_valid));
            if (br_flush_valid && (br_flush_hart == comm_hart)) begin
                assert(!trap_flush_valid && !replay_flush_valid && !serial_flush_valid);
            end

            if (rob_head_valid_h[comm_hart] && irq_pending[comm_hart]) begin
                assert(trap_flush_valid && trap_is_irq);
                assert(trap_cause == irq_cause[comm_hart*4 +: 4]);
                assert(trap_tval  == 32'b0);
                assert(comm_valid == 4'b0000);
            end
            if (trap_flush_valid || replay_flush_valid) begin
                assert(comm_valid == 4'b0000);
            end

            // --- 4. Contiguous Commit & Head-Only Serialization ---
            assert(comm_valid == 4'b0000 || comm_valid == 4'b0001 ||
                   comm_valid == 4'b0011 || comm_valid == 4'b0111 ||
                   comm_valid == 4'b1111);
            assert(comm_count == ({2'b00, comm_valid[0]} + {2'b00, comm_valid[1]} +
                                  {2'b00, comm_valid[2]} + {2'b00, comm_valid[3]}));
            assert({3'b000, comm_count} <= cnt_cm);

            if (rob_head_is_serial_h[comm_hart]) begin
                assert(comm_valid[3:1] == 3'b000);
            end
            if (serial_flush_valid) begin
                assert(comm_valid == 4'b0001);
            end

            // --- 5. Cover Properties (Dual-Hart Commit & Cross-Hart Flush Isolation) ---
            cover(comm_valid == 4'b1111 && !comm_hart);
            cover(comm_valid == 4'b1111 &&  comm_hart);
            cover(trap_flush_valid && !comm_hart && (cnt_h1 >= 6'd2));
            cover(trap_flush_valid &&  comm_hart && (cnt_h0 >= 6'd2));
            cover(br_flush_valid && br_flush_hart && (comm_count >= 3'd1) && !comm_hart);
            cover(replay_flush_valid);
            cover(serial_flush_valid);
        end
    end

endmodule
