`timescale 1ns/1ps
// ============================================================================
// ROB.sv — 64-Entry, 4-Wide Reorder Buffer (Stages 5 DISP & 10 CM)
// ============================================================================
// Guarantees precise in-order architectural state commitment for the 4-wide,
// 10-stage Out-of-Order RV32IMFD processor:
//   - 64-entry circular queue (`head_q`, `tail_q`, `count_q`) with 4-wide
//     masked allocation (`alloc_ready = count_q <= DEPTH - 4`, registered-only).
//   - 9 specialized per-cluster writeback completion ports (zero CDB stalls):
//       * 5x INT ALU (`wb_alu_valid[4:0]`, Port 3 carries branch mispredict/exc)
//       * 1x RV32M (`wb_muldiv_valid`)
//       * 2x FP (`wb_fp_valid[1:0]` with `fflags[4:0]` per port)
//       * 1x LSU (`wb_lsu_valid` with load/store faults & memory-order replay)
//   - 1-cycle branch mispredict tail rollback (`tail_q <= br_idx + 1`, clearing
//     all entries strictly younger than `br_idx` via 6-bit circular age compare).
//   - 4-wide in-order commit with single-commit-point serialization at ROB head
//     for precise traps, async IRQs, memory-order replays, CSRs, MRET/SRET,
//     SFENCE.VMA, FENCE.I, and uncacheable MMIO.
// ============================================================================

module ROB #(
    parameter int DEPTH = 64 // Power-of-2 ROB capacity (64 entries -> 6-bit index)
) (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset

    // --- 4-Wide Dispatch Allocation Interface (Stage 5: DISP; lane k at [k*W +: W]) ---
    input  logic [3:0]   alloc_valid,         // Per-lane allocation request mask [3:0] (lane 0 oldest)
    output logic         alloc_ready,         // High when ROB has >= 4 free entries (registered-only)
    output logic [23:0]  alloc_rob_idx,       // 4 x 6-bit assigned ROB indices for each lane
    input  logic [127:0] alloc_pc,            // 4 x 32-bit instruction PCs
    input  logic [3:0]   alloc_rd_we,         // 4 x 1-bit destination register write enables
    input  logic [3:0]   alloc_rd_is_fp,      // 4 x 1-bit destination domain (1=FP, 0=INT)
    input  logic [19:0]  alloc_rd_arch,       // 4 x 5-bit architectural destination register indices
    input  logic [27:0]  alloc_prd_new,       // 4 x 7-bit newly allocated physical rd tags
    input  logic [27:0]  alloc_prd_old,       // 4 x 7-bit previous physical rd tags (for reclaim)
    input  logic [3:0]   alloc_is_store,      // 4 x 1-bit store instruction flags
    input  logic [3:0]   alloc_is_branch,     // 4 x 1-bit branch/jump instruction flags
    input  logic [7:0]   alloc_ckpt_id,       // 4 x 2-bit branch checkpoint slot IDs
    input  logic [3:0]   alloc_is_serial,     // 4 x 1-bit head-serialized op flags (CSR/SYS/MMIO)
    input  logic [3:0]   alloc_exc_valid,     // 4 x 1-bit frontend/decode exception flags (marks ready=1)
    input  logic [15:0]  alloc_exc_cause,     // 4 x 4-bit frontend/decode exception causes
    input  logic [127:0] alloc_exc_tval,      // 4 x 32-bit frontend/decode exception trap values

    // --- 9 Specialized Per-Cluster Writeback Completion Ports (Stage 9: WB) ---
    // 5x INT ALU (Port 3 is Branch/Jump unit)
    input  logic [4:0]   wb_alu_valid,        // Completion strobes for ALU0..ALU4
    input  logic [29:0]  wb_alu_rob_idx,      // 5 x 6-bit ROB indices for ALU0..ALU4
    input  logic         wb_br_mispred,       // Branch mispredict flag (qualified by wb_alu_valid[3])
    input  logic [31:0]  wb_br_target,        // Resolved branch redirect PC (qualified by wb_alu_valid[3])
    input  logic         wb_br_exc_valid,     // Misaligned branch/jump target exception (cause 0)
    input  logic [31:0]  wb_br_exc_tval,      // Misaligned target address tval

    // 1x RV32M (MUL/DIV cluster arbiter)
    input  logic         wb_muldiv_valid,     // Completion strobe from RV32M cluster
    input  logic [5:0]   wb_muldiv_rob_idx,   // ROB index of completing RV32M op

    // 2x FP_ExecCluster (2-wide FP CDB arbiter)
    input  logic [1:0]   wb_fp_valid,         // Completion strobes for FP CDB ports 0..1
    input  logic [11:0]  wb_fp_rob_idx,       // 2 x 6-bit ROB indices for FP CDB ports 0..1
    input  logic [9:0]   wb_fp_fflags,        // 2 x 5-bit IEEE-754 exception flags {NV,DZ,OF,UF,NX}

    // 1x LSU (Load/Store unit)
    input  logic         wb_lsu_valid,        // Completion strobe from LSU
    input  logic [5:0]   wb_lsu_rob_idx,      // ROB index of completing memory op
    input  logic         wb_lsu_exc_valid,    // Memory fault flag (page/access/misaligned)
    input  logic [3:0]   wb_lsu_exc_cause,    // Memory fault cause
    input  logic [31:0]  wb_lsu_exc_tval,     // Faulting virtual/physical address
    input  logic         wb_lsu_replay,       // Memory-order disambiguation replay flag

    // --- Head-Serialized Execution Handshake & Async Interrupts (Stage 10: CM) ---
    input  logic         head_serial_done,      // High when serialized head op (CSR/MMIO/SYS) is ready to retire
    input  logic         head_serial_flush,     // High when retiring head op must flush younger ops (MRET/SFENCE/FENCE.I)
    input  logic         head_serial_exc_valid, // High if serialized head op raised an exception (e.g., illegal CSR/ECALL)
    input  logic [3:0]   head_serial_exc_cause, // Exception cause from serialized head op
    input  logic [31:0]  head_serial_exc_tval,  // Exception tval from serialized head op
    input  logic         irq_pending,           // Active-high architectural interrupt pending at ROB head
    input  logic [3:0]   irq_cause,             // Interrupt cause code (3=MSIP, 7=MTIP, 9=SEIP, 11=MEIP, etc.)

    // --- 4-Wide In-Order Commit Outputs (Stage 10: CM; lane k at [k*W +: W]) ---
    output logic [3:0]   comm_valid,          // Contiguous retiring lanes [3:0] (lane 0 oldest)
    output logic [2:0]   comm_count,          // Number of instructions retiring this cycle [0..4]
    output logic [23:0]  comm_rob_idx,        // 4 x 6-bit retiring ROB indices
    output logic [127:0] comm_pc,             // 4 x 32-bit retiring instruction PCs
    output logic [3:0]   comm_rd_we,          // 4 x 1-bit retiring rd write enables
    output logic [3:0]   comm_rd_is_fp,       // 4 x 1-bit retiring rd domain (1=FP, 0=INT)
    output logic [19:0]  comm_rd_arch,        // 4 x 5-bit retiring architectural rd indices
    output logic [27:0]  comm_prd_new,        // 4 x 7-bit retiring new physical rd tags
    output logic [27:0]  comm_prd_old,        // 4 x 7-bit retiring old physical rd tags
    output logic [3:0]   comm_is_store,       // 4 x 1-bit retiring store flags (releases SQ entries)
    output logic [3:0]   comm_is_branch,      // 4 x 1-bit retiring branch flags (trains committed BP history)
    output logic [4:0]   comm_fflags,         // Bitwise-OR accumulated FP fflags across retiring FP lanes

    // --- Head Inspection & Pipeline Flush/Redirect Outputs ---
    output logic [5:0]   rob_head_idx,        // Current ROB head pointer [0..63]
    output logic         rob_head_valid,      // High when ROB head entry is valid
    output logic         rob_head_ready,      // High when ROB head entry is completed
    output logic         rob_head_is_serial,  // High when ROB head entry requires serialized execution
    output logic [31:0]  rob_head_pc,         // PC of current ROB head entry

    output logic         trap_flush_valid,    // High on precise exception or async IRQ at ROB head (flushes all)
    output logic         trap_is_irq,         // 1 if trap_flush_valid is an async interrupt, 0 if sync exception
    output logic [31:0]  trap_pc,             // Architectural faulting/interrupted PC (mepc/sepc)
    output logic [3:0]   trap_cause,          // Trap cause code
    output logic [31:0]  trap_tval,           // Trap value (mtval/stval)

    output logic         replay_flush_valid,  // High on memory-order replay at ROB head (re-fetches replay_pc)
    output logic [31:0]  replay_pc,           // PC of load instruction triggering memory-order replay

    output logic         serial_flush_valid,  // High when lane 0 commits a serializing op with head_serial_flush=1

    output logic         br_flush_valid,      // High on EX branch mispredict (rolls back ROB tail & younger ops)
    output logic [5:0]   br_flush_rob_idx,    // ROB index of the mispredicted branch (kept; younger squashed)
    output logic [31:0]  br_flush_target,     // Correct redirect target PC for frontend
    output logic [1:0]   br_flush_ckpt_id,    // Checkpoint slot ID of the mispredicted branch

    // --- Occupancy Status ---
    output logic [6:0]   rob_count,           // Current number of valid ROB entries [0..DEPTH]
    output logic         rob_empty,           // High when ROB is empty (rob_count == 0)
    output logic         rob_full             // High when ROB is full (rob_count == DEPTH)
);

    localparam int IDX_W = $clog2(DEPTH);      // 6 bits for DEPTH=64
    localparam logic [6:0] DEPTH_U7   = DEPTH[6:0];
    localparam logic [6:0] ALLOC_TH   = DEPTH_U7 - 7'd4;

    // ------------------------------------------------------------------------
    // 1. ROB Entry Storage Arrays
    // ------------------------------------------------------------------------
    logic        mem_valid     [0:DEPTH-1];
    logic        mem_ready     [0:DEPTH-1];
    logic [31:0] mem_pc        [0:DEPTH-1];
    logic        mem_rd_we     [0:DEPTH-1];
    logic        mem_rd_is_fp  [0:DEPTH-1];
    logic [4:0]  mem_rd_arch   [0:DEPTH-1];
    logic [6:0]  mem_prd_new   [0:DEPTH-1];
    logic [6:0]  mem_prd_old   [0:DEPTH-1];
    logic        mem_is_store  [0:DEPTH-1];
    logic        mem_is_branch [0:DEPTH-1];
    logic [1:0]  mem_ckpt_id   [0:DEPTH-1];
    logic        mem_is_serial [0:DEPTH-1];
    logic        mem_exc_valid [0:DEPTH-1];
    logic [3:0]  mem_exc_cause [0:DEPTH-1];
    logic [31:0] mem_exc_tval  [0:DEPTH-1];
    logic [4:0]  mem_fflags    [0:DEPTH-1];
    logic        mem_replay    [0:DEPTH-1];

    logic [IDX_W-1:0] head_q;
    logic [IDX_W-1:0] tail_q;
    logic [6:0]       count_q;

    // ------------------------------------------------------------------------
    // 2. Occupancy, Registered Allocation Readiness & Head Inspection
    // ------------------------------------------------------------------------
    assign alloc_ready        = (count_q <= ALLOC_TH);
    assign rob_count          = count_q;
    assign rob_empty          = (count_q == 7'd0);
    assign rob_full           = (count_q == DEPTH_U7);

    assign rob_head_idx       = head_q;
    assign rob_head_valid     = mem_valid[head_q];
    assign rob_head_ready     = mem_valid[head_q] && mem_ready[head_q];
    assign rob_head_is_serial = mem_valid[head_q] && mem_is_serial[head_q];
    assign rob_head_pc        = mem_valid[head_q] ? mem_pc[head_q] : 32'b0;

    // ------------------------------------------------------------------------
    // 3. Branch Mispredict Early Flush Detection (EX Port 3)
    // ------------------------------------------------------------------------
    wire [IDX_W-1:0] wb_br_idx  = wb_alu_rob_idx[3*6 +: 6];
    // Guard against stale/duplicate WB on already-completed, invalid, or head-serialized entries
    wire             wb_br_live = wb_alu_valid[3] && mem_valid[wb_br_idx] &&
                                  !mem_ready[wb_br_idx] && !mem_is_serial[wb_br_idx];

    // ------------------------------------------------------------------------
    // 4. 4-Wide In-Order Commit, Trap, Replay & Serial Flush Decision (CM)
    // ------------------------------------------------------------------------
    wire head_sync_exc   = mem_valid[head_q] &&
                           ((mem_ready[head_q] && mem_exc_valid[head_q]) ||
                            (mem_is_serial[head_q] && head_serial_done && head_serial_exc_valid));
    wire head_replay_hit = mem_valid[head_q] && mem_ready[head_q] &&
                           !head_sync_exc && mem_replay[head_q];

    // Priority at ROB Head: Async IRQ > Sync Exception > Memory-Order Replay > Commit
    assign trap_flush_valid   = mem_valid[head_q] && (irq_pending || head_sync_exc);
    assign trap_is_irq        = mem_valid[head_q] && irq_pending;
    assign trap_pc            = trap_flush_valid ? mem_pc[head_q] : 32'b0;
    assign trap_cause         = !trap_flush_valid ? 4'd0 :
                                irq_pending       ? irq_cause :
                                mem_exc_valid[head_q] ? mem_exc_cause[head_q] : head_serial_exc_cause;
    assign trap_tval          = !trap_flush_valid ? 32'b0 :
                                irq_pending       ? 32'b0 :
                                mem_exc_valid[head_q] ? mem_exc_tval[head_q] : head_serial_exc_tval;

    assign replay_flush_valid = !trap_flush_valid && head_replay_hit;
    assign replay_pc          = replay_flush_valid ? mem_pc[head_q] : 32'b0;

    logic [IDX_W-1:0] cm_idx [0:3];
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            cm_idx[k] = head_q + k[IDX_W-1:0];
        end

        comm_valid = 4'b0000;
        if (!trap_flush_valid && !replay_flush_valid) begin
            // Lane 0: head entry (serialized ops retire via head_serial_done; normal ops via mem_ready)
            if (mem_valid[cm_idx[0]]) begin
                if (mem_is_serial[cm_idx[0]] ? head_serial_done : mem_ready[cm_idx[0]]) begin
                    comm_valid[0] = 1'b1;
                end
            end

            // Lanes 1..3: contiguous non-serial, non-faulting, non-replaying entries
            // Blocked if lane 0 was serialized (serialized ops retire strictly alone)
            if (comm_valid[0] && !mem_is_serial[cm_idx[0]]) begin
                for (int k = 1; k < 4; k++) begin
                    if (comm_valid[k-1] &&
                        mem_valid[cm_idx[k]] && mem_ready[cm_idx[k]] &&
                        !mem_is_serial[cm_idx[k]] &&
                        !mem_exc_valid[cm_idx[k]] &&
                        !mem_replay[cm_idx[k]]) begin
                        comm_valid[k] = 1'b1;
                    end
                end
            end
        end
    end

    assign serial_flush_valid = comm_valid[0] && mem_is_serial[cm_idx[0]] && head_serial_flush;
    assign comm_count         = {2'b00, comm_valid[0]} + {2'b00, comm_valid[1]} +
                                {2'b00, comm_valid[2]} + {2'b00, comm_valid[3]};

    // Pack 4-wide commit outputs and accumulate fflags across committing FP lanes
    always_comb begin
        comm_fflags = 5'b00000;
        for (int k = 0; k < 4; k++) begin
            comm_rob_idx[k*6 +: 6]  = comm_valid[k] ? cm_idx[k]                : 6'd0;
            comm_pc[k*32 +: 32]     = comm_valid[k] ? mem_pc[cm_idx[k]]        : 32'b0;
            comm_rd_we[k]           = comm_valid[k] ? mem_rd_we[cm_idx[k]]     : 1'b0;
            comm_rd_is_fp[k]        = comm_valid[k] ? mem_rd_is_fp[cm_idx[k]]  : 1'b0;
            comm_rd_arch[k*5 +: 5]  = comm_valid[k] ? mem_rd_arch[cm_idx[k]]   : 5'd0;
            comm_prd_new[k*7 +: 7]  = comm_valid[k] ? mem_prd_new[cm_idx[k]]   : 7'd0;
            comm_prd_old[k*7 +: 7]  = comm_valid[k] ? mem_prd_old[cm_idx[k]]   : 7'd0;
            comm_is_store[k]        = comm_valid[k] ? mem_is_store[cm_idx[k]]  : 1'b0;
            comm_is_branch[k]       = comm_valid[k] ? mem_is_branch[cm_idx[k]] : 1'b0;
            if (comm_valid[k] && mem_rd_is_fp[cm_idx[k]]) begin
                comm_fflags = comm_fflags | mem_fflags[cm_idx[k]];
            end
        end
    end

    // Suppress branch flush if a full ROB flush (trap/replay/serial) already takes priority
    wire full_flush = trap_flush_valid || replay_flush_valid || serial_flush_valid;
    assign br_flush_valid   = !full_flush && wb_br_live && wb_br_mispred && !wb_br_exc_valid;
    assign br_flush_rob_idx = br_flush_valid ? wb_br_idx              : 6'd0;
    assign br_flush_target  = br_flush_valid ? wb_br_target           : 32'b0;
    assign br_flush_ckpt_id = br_flush_valid ? mem_ckpt_id[wb_br_idx] : 2'd0;

    // ------------------------------------------------------------------------
    // 5. 4-Wide Allocation Compaction (DISP)
    // ------------------------------------------------------------------------
    logic [1:0] alloc_off [0:3];
    logic [2:0] alloc_popcnt;
    logic [IDX_W-1:0] alloc_widx [0:3];

    always_comb begin
        alloc_off[0] = 2'd0;
        alloc_off[1] = {1'b0, alloc_valid[0]};
        alloc_off[2] = {1'b0, alloc_valid[0]} + {1'b0, alloc_valid[1]};
        alloc_off[3] = {1'b0, alloc_valid[0]} + {1'b0, alloc_valid[1]} + {1'b0, alloc_valid[2]};
        alloc_popcnt = {2'b00, alloc_valid[0]} + {2'b00, alloc_valid[1]} +
                       {2'b00, alloc_valid[2]} + {2'b00, alloc_valid[3]};

        for (int k = 0; k < 4; k++) begin
            alloc_widx[k]            = tail_q + {{(IDX_W-2){1'b0}}, alloc_off[k]};
            alloc_rob_idx[k*6 +: 6]  = alloc_widx[k];
        end
    end

    wire       do_alloc      = (alloc_valid != 4'b0000) && alloc_ready && !full_flush && !br_flush_valid;
    wire [2:0] act_alloc_cnt = do_alloc ? alloc_popcnt : 3'd0;

    // ------------------------------------------------------------------------
    // 6. Writeback Port Unpacking & Branch-Age Helper
    // ------------------------------------------------------------------------
    logic [IDX_W-1:0] alu_idx [0:4];
    logic [IDX_W-1:0] fp_idx  [0:1];
    always_comb begin
        for (int p = 0; p < 5; p++) begin
            alu_idx[p] = wb_alu_rob_idx[p*6 +: 6];
        end
        for (int p = 0; p < 2; p++) begin
            fp_idx[p]  = wb_fp_rob_idx[p*6 +: 6];
        end
    end

    wire [IDX_W-1:0] head_next   = head_q + {{(IDX_W-3){1'b0}}, comm_count};
    wire [IDX_W-1:0] br_age      = wb_br_idx - head_q;
    wire [IDX_W-1:0] br_dist_nxt = wb_br_idx - head_next;

    // ------------------------------------------------------------------------
    // 7. Sequential State Updates (Reset, Flush, Branch Rollback, Alloc, WB, Commit)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset || full_flush) begin
            head_q  <= '0;
            tail_q  <= '0;
            count_q <= 7'd0;
            for (int i = 0; i < DEPTH; i++) begin
                mem_valid[i] <= 1'b0;
                mem_ready[i] <= 1'b0;
            end
        end else begin
            // --- A. Clear Valid/Ready for Committed Lanes ---
            for (int k = 0; k < 4; k++) begin
                if (comm_valid[k]) begin
                    mem_valid[cm_idx[k]] <= 1'b0;
                    mem_ready[cm_idx[k]] <= 1'b0;
                end
            end

            // --- B. Apply All 9 Writeback Completion Ports (Gated by mem_valid && !mem_ready) ---
            for (int p = 0; p < 5; p++) begin
                if (wb_alu_valid[p] && mem_valid[alu_idx[p]] && !mem_ready[alu_idx[p]]) begin
                    mem_ready[alu_idx[p]] <= 1'b1;
                end
            end
            if (wb_muldiv_valid && mem_valid[wb_muldiv_rob_idx] && !mem_ready[wb_muldiv_rob_idx]) begin
                mem_ready[wb_muldiv_rob_idx] <= 1'b1;
            end
            for (int p = 0; p < 2; p++) begin
                if (wb_fp_valid[p] && mem_valid[fp_idx[p]] && !mem_ready[fp_idx[p]]) begin
                    mem_ready[fp_idx[p]] <= 1'b1;
                end
            end
            if (wb_lsu_valid && mem_valid[wb_lsu_rob_idx] && !mem_ready[wb_lsu_rob_idx]) begin
                mem_ready[wb_lsu_rob_idx] <= 1'b1;
            end

            // --- C. Branch Mispredict Partial Rollback vs Normal Allocate ---
            if (br_flush_valid) begin
                // Clear all entries strictly younger than wb_br_idx
                for (int i = 0; i < DEPTH; i++) begin
                    if ((i[IDX_W-1:0] - head_q) > br_age) begin
                        mem_valid[i] <= 1'b0;
                        mem_ready[i] <= 1'b0;
                    end
                end
                head_q  <= head_next;
                tail_q  <= wb_br_idx + {{(IDX_W-1){1'b0}}, 1'b1};
                count_q <= {1'b0, br_dist_nxt} + 7'd1;
            end else begin
                if (do_alloc) begin
                    for (int k = 0; k < 4; k++) begin
                        if (alloc_valid[k]) begin
                            mem_valid[alloc_widx[k]] <= 1'b1;
                            // Frontend/decode faults complete immediately so they trap at ROB head
                            mem_ready[alloc_widx[k]] <= alloc_exc_valid[k];
                        end
                    end
                end
                head_q  <= head_next;
                tail_q  <= tail_q + {{(IDX_W-3){1'b0}}, act_alloc_cnt};
                count_q <= count_q + {4'b0000, act_alloc_cnt} - {4'b0000, comm_count};
            end
        end
    end

    // --- Unreset Bulk Payload Storage (Gated by mem_valid) ---
    always_ff @(posedge clk) begin
        if (!reset && !full_flush) begin
            // Allocation metadata writes (suppressed during branch rollback)
            if (do_alloc) begin
                for (int k = 0; k < 4; k++) begin
                    if (alloc_valid[k]) begin
                        mem_pc[alloc_widx[k]]        <= alloc_pc[k*32 +: 32];
                        mem_rd_we[alloc_widx[k]]     <= alloc_rd_we[k];
                        mem_rd_is_fp[alloc_widx[k]]  <= alloc_rd_is_fp[k];
                        mem_rd_arch[alloc_widx[k]]   <= alloc_rd_arch[k*5 +: 5];
                        mem_prd_new[alloc_widx[k]]   <= alloc_prd_new[k*7 +: 7];
                        mem_prd_old[alloc_widx[k]]   <= alloc_prd_old[k*7 +: 7];
                        mem_is_store[alloc_widx[k]]  <= alloc_is_store[k];
                        mem_is_branch[alloc_widx[k]] <= alloc_is_branch[k];
                        mem_ckpt_id[alloc_widx[k]]   <= alloc_ckpt_id[k*2 +: 2];
                        mem_is_serial[alloc_widx[k]] <= alloc_is_serial[k];
                        mem_exc_valid[alloc_widx[k]] <= alloc_exc_valid[k];
                        mem_exc_cause[alloc_widx[k]] <= alloc_exc_valid[k] ? alloc_exc_cause[k*4 +: 4] : 4'd0;
                        mem_exc_tval[alloc_widx[k]]  <= alloc_exc_valid[k] ? alloc_exc_tval[k*32 +: 32] : 32'b0;
                        mem_fflags[alloc_widx[k]]    <= 5'b00000;
                        mem_replay[alloc_widx[k]]    <= 1'b0;
                    end
                end
            end

            // Writeback metadata updates (FP fflags, Branch misaligned fault, LSU fault/replay)
            if (wb_br_live && wb_br_exc_valid) begin
                mem_exc_valid[wb_br_idx] <= 1'b1;
                mem_exc_cause[wb_br_idx] <= 4'd0; // Instruction address misaligned
                mem_exc_tval[wb_br_idx]  <= wb_br_exc_tval;
            end

            for (int p = 0; p < 2; p++) begin
                if (wb_fp_valid[p] && mem_valid[fp_idx[p]] && !mem_ready[fp_idx[p]]) begin
                    mem_fflags[fp_idx[p]] <= wb_fp_fflags[p*5 +: 5];
                end
            end

            if (wb_lsu_valid && mem_valid[wb_lsu_rob_idx] && !mem_ready[wb_lsu_rob_idx]) begin
                if (wb_lsu_exc_valid) begin
                    mem_exc_valid[wb_lsu_rob_idx] <= 1'b1;
                    mem_exc_cause[wb_lsu_rob_idx] <= wb_lsu_exc_cause;
                    mem_exc_tval[wb_lsu_rob_idx]  <= wb_lsu_exc_tval;
                end
                mem_replay[wb_lsu_rob_idx] <= wb_lsu_replay;
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic       f_prev_reset;
    logic       f_prev_br_flush;
    logic [5:0] f_prev_br_idx;

    always @(posedge clk) begin
        f_past_valid    <= 1'b1;
        f_prev_reset    <= reset;
        f_prev_br_flush <= br_flush_valid;
        f_prev_br_idx   <= br_flush_rob_idx;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end
        if (!reset) begin
            assert(count_q <= DEPTH_U7);
            assert(count_q[IDX_W-1:0] == (tail_q - head_q));
            // Exact circular validity bitmap matches [head_q, head_q + count_q)
            for (int i = 0; i < DEPTH; i++) begin
                assert(mem_valid[i] == ({1'b0, (i[IDX_W-1:0] - head_q)} < count_q));
            end
            // Exact 1-cycle branch tail rollback verification
            if (f_past_valid && f_prev_br_flush && !f_prev_reset) begin
                assert(tail_q == (f_prev_br_idx + 6'd1));
                assert(count_q >= 7'd1);
                assert(mem_valid[f_prev_br_idx] == 1'b1);
                assert(mem_ready[f_prev_br_idx] == 1'b1);
            end
        end
    end
`endif

endmodule
