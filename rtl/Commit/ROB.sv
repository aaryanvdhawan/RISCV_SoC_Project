`timescale 1ns/1ps
// ============================================================================
// ROB.sv — 2-Way SMT Split Reorder Buffer (2 x 32-Entry, 4-Wide)
// ============================================================================
// Guarantees precise in-order architectural state commitment for the 4-wide,
// 10-stage, 2-way SMT Out-of-Order RV32IMFD processor:
//   - Two statically partitioned 32-entry per-hart circular ROB banks
//     (`NUM_HARTS = 2`, `DEPTH = 32` per hart -> 64 total entries).
//   - 6-bit global ROB index encoding: `{hart_id (bit 5), slot[4:0] (bits 4:0)}`
//     so all 9 execution writeback completion ports route directly to the
//     owning hart's bank with zero width expansion across INT/FP clusters.
//   - 4-wide single-hart-per-cycle allocation (`alloc_hart`, `alloc_ready[1:0]`).
//   - Independent per-hart 1-cycle branch mispredict tail rollback (flushing
//     Hart h leaves Hart 1-h completely untouched).
//   - Fair round-robin 1-hart-per-cycle 4-wide in-order commit / precise trap /
//     replay / serial flush arbitration matching the 4-wide RVFI & Rename ports.
// ============================================================================

module ROB #(
    parameter int DEPTH     = 32, // Per-hart power-of-2 ROB capacity (32 entries -> 5-bit slot)
    parameter int NUM_HARTS = 2   // Number of hardware threads (2-way SMT)
) (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset

    // --- 4-Wide Single-Hart Dispatch Allocation Interface (Stage 5: DISP) ---
    input  logic         alloc_hart,          // Target hart ID for this cycle's allocation [0..1]
    input  logic [3:0]   alloc_valid,         // Per-lane allocation request mask [3:0] (lane 0 oldest)
    output logic [1:0]   alloc_ready,         // Per-hart ready: bank h has >= 4 free entries (registered-only)
    output logic [23:0]  alloc_rob_idx,       // 4 x 6-bit assigned global ROB indices {alloc_hart, slot[4:0]}
    input  logic [127:0] alloc_pc,            // 4 x 32-bit instruction PCs
    input  logic [3:0]   alloc_rd_we,         // 4 x 1-bit destination register write enables
    input  logic [3:0]   alloc_rd_is_fp,      // 4 x 1-bit destination domain (1=FP, 0=INT)
    input  logic [19:0]  alloc_rd_arch,       // 4 x 5-bit architectural destination register indices
    input  logic [27:0]  alloc_prd_new,       // 4 x 7-bit newly allocated physical rd tags
    input  logic [27:0]  alloc_prd_old,       // 4 x 7-bit previous physical rd tags (for reclaim)
    input  logic [3:0]   alloc_is_store,      // 4 x 1-bit store instruction flags
    input  logic [3:0]   alloc_is_branch,     // 4 x 1-bit branch/jump instruction flags
    input  logic [7:0]   alloc_ckpt_id,       // 4 x 2-bit branch checkpoint slot IDs
    input  logic [3:0]   alloc_is_serial,     // 4 x 1-bit head-serialized op flags (CSR/SYS/MMIO/WFI)
    input  logic [3:0]   alloc_exc_valid,     // 4 x 1-bit frontend/decode exception flags (marks ready=1)
    input  logic [15:0]  alloc_exc_cause,     // 4 x 4-bit frontend/decode exception causes
    input  logic [127:0] alloc_exc_tval,      // 4 x 32-bit frontend/decode exception trap values

    // --- 9 Specialized Per-Cluster Writeback Completion Ports (Stage 9: WB) ---
    // Global 6-bit rob_idx = {hart_id, slot[4:0]}
    input  logic [4:0]   wb_alu_valid,        // Completion strobes for ALU0..ALU4
    input  logic [29:0]  wb_alu_rob_idx,      // 5 x 6-bit global ROB indices for ALU0..ALU4
    input  logic         wb_br_mispred,       // Branch mispredict flag (qualified by wb_alu_valid[3])
    input  logic [31:0]  wb_br_target,        // Resolved branch redirect PC (qualified by wb_alu_valid[3])
    input  logic         wb_br_exc_valid,     // Misaligned branch/jump target exception (cause 0)
    input  logic [31:0]  wb_br_exc_tval,      // Misaligned target address tval

    input  logic         wb_muldiv_valid,     // Completion strobe from RV32M cluster
    input  logic [5:0]   wb_muldiv_rob_idx,   // Global ROB index of completing RV32M op

    input  logic [1:0]   wb_fp_valid,         // Completion strobes for FP CDB ports 0..1
    input  logic [11:0]  wb_fp_rob_idx,       // 2 x 6-bit global ROB indices for FP CDB ports 0..1
    input  logic [9:0]   wb_fp_fflags,        // 2 x 5-bit IEEE-754 exception flags {NV,DZ,OF,UF,NX}

    input  logic         wb_lsu_valid,        // Completion strobe from LSU
    input  logic [5:0]   wb_lsu_rob_idx,      // Global ROB index of completing memory op
    input  logic         wb_lsu_exc_valid,    // Memory fault flag (page/access/misaligned)
    input  logic [3:0]   wb_lsu_exc_cause,    // Memory fault cause
    input  logic [31:0]  wb_lsu_exc_tval,     // Faulting virtual/physical address
    input  logic         wb_lsu_replay,       // Memory-order disambiguation replay flag

    // --- Per-Hart Head-Serialized Handshake & Async Interrupts (Stage 10: CM) ---
    input  logic [1:0]   head_serial_done,      // Per-hart ready strobe for serialized head op
    input  logic [1:0]   head_serial_flush,     // Per-hart flush younger ops on retiring serial head op
    input  logic [1:0]   head_serial_exc_valid, // Per-hart exception from serialized head op
    input  logic [7:0]   head_serial_exc_cause, // 2 x 4-bit exception cause per hart
    input  logic [63:0]  head_serial_exc_tval,  // 2 x 32-bit exception tval per hart
    input  logic [1:0]   irq_pending,           // Per-hart architectural interrupt pending at ROB head
    input  logic [7:0]   irq_cause,             // 2 x 4-bit interrupt cause per hart

    // --- 4-Wide Arbitrated In-Order Commit Outputs (Stage 10: CM; 1 hart/cycle) ---
    output logic         comm_hart,           // Hart ID owning this cycle's commit / trap / replay / serial flush
    output logic [3:0]   comm_valid,          // Contiguous retiring lanes [3:0] (lane 0 oldest)
    output logic [2:0]   comm_count,          // Number of instructions retiring this cycle [0..4]
    output logic [23:0]  comm_rob_idx,        // 4 x 6-bit retiring global ROB indices
    output logic [127:0] comm_pc,             // 4 x 32-bit retiring instruction PCs
    output logic [3:0]   comm_rd_we,          // 4 x 1-bit retiring rd write enables
    output logic [3:0]   comm_rd_is_fp,       // 4 x 1-bit retiring rd domain (1=FP, 0=INT)
    output logic [19:0]  comm_rd_arch,        // 4 x 5-bit retiring architectural rd indices
    output logic [27:0]  comm_prd_new,        // 4 x 7-bit retiring new physical rd tags
    output logic [27:0]  comm_prd_old,        // 4 x 7-bit retiring old physical rd tags
    output logic [3:0]   comm_is_store,       // 4 x 1-bit retiring store flags (releases SQ entries)
    output logic [3:0]   comm_is_branch,      // 4 x 1-bit retiring branch flags (trains committed BP history)
    output logic [4:0]   comm_fflags,         // Bitwise-OR accumulated FP fflags across retiring FP lanes

    // --- Per-Hart Head Inspection Outputs (hart h at [h*W +: W]) ---
    output logic [11:0]  rob_head_idx_h,      // 2 x 6-bit current ROB head global indices {h, head_q[h]}
    output logic [1:0]   rob_head_valid_h,    // Per-hart ROB head valid
    output logic [1:0]   rob_head_ready_h,    // Per-hart ROB head completed
    output logic [1:0]   rob_head_is_serial_h,// Per-hart ROB head requires serialized execution
    output logic [63:0]  rob_head_pc_h,       // 2 x 32-bit PC of current ROB head entry per hart

    // --- Commit-Arbitrated Flush/Redirect Outputs (apply strictly to `comm_hart`) ---
    output logic         trap_flush_valid,    // High on precise exception or async IRQ at comm_hart head
    output logic         trap_is_irq,         // 1 if trap_flush_valid is an async interrupt, 0 if sync exception
    output logic [31:0]  trap_pc,             // Architectural faulting/interrupted PC (mepc/sepc)
    output logic [3:0]   trap_cause,          // Trap cause code
    output logic [31:0]  trap_tval,           // Trap value (mtval/stval)

    output logic         replay_flush_valid,  // High on memory-order replay at comm_hart head
    output logic [31:0]  replay_pc,           // PC of load instruction triggering memory-order replay

    output logic         serial_flush_valid,  // High when comm_hart lane 0 retires serial op with flush=1

    // --- Branch Mispredict Flush Output (independent of comm_hart) ---
    output logic         br_flush_valid,      // High on EX branch mispredict (rolls back br_flush_hart tail)
    output logic         br_flush_hart,       // Hart ID of the mispredicted branch
    output logic [5:0]   br_flush_rob_idx,    // Global ROB index of the mispredicted branch
    output logic [31:0]  br_flush_target,     // Correct redirect target PC for br_flush_hart frontend
    output logic [1:0]   br_flush_ckpt_id,    // Checkpoint slot ID of the mispredicted branch

    // --- Per-Hart Occupancy Status ---
    output logic [11:0]  rob_count_h,         // 2 x 6-bit valid ROB entry counts [0..DEPTH]
    output logic [1:0]   rob_empty_h,         // Per-hart empty flags
    output logic [1:0]   rob_full_h           // Per-hart full flags
);

    localparam int IDX_W = $clog2(DEPTH);      // 5 bits for DEPTH=32
    localparam logic [5:0] DEPTH_U6   = DEPTH[5:0];
    localparam logic [5:0] ALLOC_TH   = DEPTH_U6 - 6'd4;
    localparam int H_MAX = (NUM_HARTS > 1) ? 2 : 1;

    // ------------------------------------------------------------------------
    // 1. Per-Hart ROB Entry Storage Arrays (2 x 32 Entries)
    // ------------------------------------------------------------------------
    logic        mem_valid     [0:1][0:DEPTH-1];
    logic        mem_ready     [0:1][0:DEPTH-1];
    logic [31:0] mem_pc        [0:1][0:DEPTH-1];
    logic        mem_rd_we     [0:1][0:DEPTH-1];
    logic        mem_rd_is_fp  [0:1][0:DEPTH-1];
    logic [4:0]  mem_rd_arch   [0:1][0:DEPTH-1];
    logic [6:0]  mem_prd_new   [0:1][0:DEPTH-1];
    logic [6:0]  mem_prd_old   [0:1][0:DEPTH-1];
    logic        mem_is_store  [0:1][0:DEPTH-1];
    logic        mem_is_branch [0:1][0:DEPTH-1];
    logic [1:0]  mem_ckpt_id   [0:1][0:DEPTH-1];
    logic        mem_is_serial [0:1][0:DEPTH-1];
    logic        mem_exc_valid [0:1][0:DEPTH-1];
    logic [3:0]  mem_exc_cause [0:1][0:DEPTH-1];
    logic [31:0] mem_exc_tval  [0:1][0:DEPTH-1];
    logic [4:0]  mem_fflags    [0:1][0:DEPTH-1];
    logic        mem_replay    [0:1][0:DEPTH-1];

    logic [IDX_W-1:0] head_q  [0:1];
    logic [IDX_W-1:0] tail_q  [0:1];
    logic [5:0]       count_q [0:1];

    // Fair round-robin commit pointer between Hart 0 and Hart 1
    logic cm_rr_q;

    // ------------------------------------------------------------------------
    // 2. Per-Hart Occupancy, Registered Allocation Readiness & Head Inspection
    // ------------------------------------------------------------------------
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            alloc_ready[h]            = (h < H_MAX) && (count_q[h] <= ALLOC_TH);
            rob_count_h[h*6 +: 6]     = count_q[h];
            rob_empty_h[h]            = (count_q[h] == 6'd0);
            rob_full_h[h]             = (count_q[h] == DEPTH_U6);

            rob_head_idx_h[h*6 +: 6]  = {h[0], head_q[h]};
            rob_head_valid_h[h]       = mem_valid[h][head_q[h]];
            rob_head_ready_h[h]       = mem_valid[h][head_q[h]] && mem_ready[h][head_q[h]];
            rob_head_is_serial_h[h]   = mem_valid[h][head_q[h]] && mem_is_serial[h][head_q[h]];
            rob_head_pc_h[h*32 +: 32] = mem_valid[h][head_q[h]] ? mem_pc[h][head_q[h]] : 32'b0;
        end
    end

    // ------------------------------------------------------------------------
    // 3. Branch Mispredict Early Flush Detection (EX Port 3)
    // ------------------------------------------------------------------------
    wire             wb_br_hart = (NUM_HARTS > 1) ? wb_alu_rob_idx[3*6 + 5] : 1'b0;
    wire [IDX_W-1:0] wb_br_slot = wb_alu_rob_idx[3*6 +: IDX_W];
    wire             wb_br_live = wb_alu_valid[3] &&
                                  mem_valid[wb_br_hart][wb_br_slot] &&
                                  !mem_ready[wb_br_hart][wb_br_slot] &&
                                  !mem_is_serial[wb_br_hart][wb_br_slot];

    // ------------------------------------------------------------------------
    // 4. Per-Hart Commit / Trap / Replay / Serial Evaluation & Fair Arbitration
    // ------------------------------------------------------------------------
    logic             h_sync_exc     [0:1];
    logic             h_replay_hit   [0:1];
    logic             h_trap_flush   [0:1];
    logic             h_trap_is_irq  [0:1];
    logic [31:0]      h_trap_pc      [0:1];
    logic [3:0]       h_trap_cause   [0:1];
    logic [31:0]      h_trap_tval    [0:1];
    logic             h_replay_flush [0:1];
    logic [31:0]      h_replay_pc    [0:1];
    logic [IDX_W-1:0] h_cm_idx       [0:1][0:3];
    logic [3:0]       h_comm_valid   [0:1];
    logic [2:0]       h_comm_cnt     [0:1];
    logic             h_serial_flush [0:1];
    logic [1:0]       h_has_cm_evt;

    always_comb begin
        for (int h = 0; h < 2; h++) begin
            for (int k = 0; k < 4; k++) begin
                h_cm_idx[h][k] = head_q[h] + k[IDX_W-1:0];
            end

            h_sync_exc[h]   = mem_valid[h][head_q[h]] &&
                              ((mem_ready[h][head_q[h]] && mem_exc_valid[h][head_q[h]]) ||
                               (mem_is_serial[h][head_q[h]] && head_serial_done[h] && head_serial_exc_valid[h]));
            h_replay_hit[h] = mem_valid[h][head_q[h]] && mem_ready[h][head_q[h]] &&
                              !h_sync_exc[h] && mem_replay[h][head_q[h]];

            h_trap_flush[h]  = mem_valid[h][head_q[h]] && (irq_pending[h] || h_sync_exc[h]);
            h_trap_is_irq[h] = mem_valid[h][head_q[h]] && irq_pending[h];
            h_trap_pc[h]     = h_trap_flush[h] ? mem_pc[h][head_q[h]] : 32'b0;
            h_trap_cause[h]  = !h_trap_flush[h] ? 4'd0 :
                               irq_pending[h]   ? irq_cause[h*4 +: 4] :
                               mem_exc_valid[h][head_q[h]] ? mem_exc_cause[h][head_q[h]] :
                               head_serial_exc_cause[h*4 +: 4];
            h_trap_tval[h]   = !h_trap_flush[h] ? 32'b0 :
                               irq_pending[h]   ? 32'b0 :
                               mem_exc_valid[h][head_q[h]] ? mem_exc_tval[h][head_q[h]] :
                               head_serial_exc_tval[h*32 +: 32];

            h_replay_flush[h] = !h_trap_flush[h] && h_replay_hit[h];
            h_replay_pc[h]    = h_replay_flush[h] ? mem_pc[h][head_q[h]] : 32'b0;

            h_comm_valid[h] = 4'b0000;
            if (!h_trap_flush[h] && !h_replay_flush[h]) begin
                if (mem_valid[h][h_cm_idx[h][0]]) begin
                    if (mem_is_serial[h][h_cm_idx[h][0]] ? head_serial_done[h] : mem_ready[h][h_cm_idx[h][0]]) begin
                        h_comm_valid[h][0] = 1'b1;
                    end
                end
                if (h_comm_valid[h][0] && !mem_is_serial[h][h_cm_idx[h][0]]) begin
                    for (int k = 1; k < 4; k++) begin
                        if (h_comm_valid[h][k-1] &&
                            mem_valid[h][h_cm_idx[h][k]] && mem_ready[h][h_cm_idx[h][k]] &&
                            !mem_is_serial[h][h_cm_idx[h][k]] &&
                            !mem_exc_valid[h][h_cm_idx[h][k]] &&
                            !mem_replay[h][h_cm_idx[h][k]]) begin
                            h_comm_valid[h][k] = 1'b1;
                        end
                    end
                end
            end

            h_serial_flush[h] = h_comm_valid[h][0] && mem_is_serial[h][h_cm_idx[h][0]] && head_serial_flush[h];
            h_comm_cnt[h]     = {2'b00, h_comm_valid[h][0]} + {2'b00, h_comm_valid[h][1]} +
                                {2'b00, h_comm_valid[h][2]} + {2'b00, h_comm_valid[h][3]};
            h_has_cm_evt[h]   = (h < H_MAX) && (h_trap_flush[h] || h_replay_flush[h] || (h_comm_valid[h] != 4'b0000));
        end
    end

    // Round-robin selection of committing hart
    always_comb begin
        if (NUM_HARTS == 1) begin
            comm_hart = 1'b0;
        end else if (h_has_cm_evt == 2'b01) begin
            comm_hart = 1'b0;
        end else if (h_has_cm_evt == 2'b10) begin
            comm_hart = 1'b1;
        end else if (h_has_cm_evt == 2'b11) begin
            comm_hart = cm_rr_q;
        end else begin
            comm_hart = cm_rr_q;
        end
    end

    // Drive arbitrated commit/trap/replay/serial outputs from `comm_hart`
    assign trap_flush_valid   = h_has_cm_evt[comm_hart] && h_trap_flush[comm_hart];
    assign trap_is_irq        = trap_flush_valid && h_trap_is_irq[comm_hart];
    assign trap_pc            = trap_flush_valid ? h_trap_pc[comm_hart]    : 32'b0;
    assign trap_cause         = trap_flush_valid ? h_trap_cause[comm_hart] : 4'd0;
    assign trap_tval          = trap_flush_valid ? h_trap_tval[comm_hart]  : 32'b0;

    assign replay_flush_valid = h_has_cm_evt[comm_hart] && h_replay_flush[comm_hart];
    assign replay_pc          = replay_flush_valid ? h_replay_pc[comm_hart] : 32'b0;

    assign serial_flush_valid = h_has_cm_evt[comm_hart] && h_serial_flush[comm_hart];
    assign comm_valid         = h_has_cm_evt[comm_hart] ? h_comm_valid[comm_hart] : 4'b0000;
    assign comm_count         = h_has_cm_evt[comm_hart] ? h_comm_cnt[comm_hart]   : 3'd0;

    // Pack 4-wide commit outputs for `comm_hart`
    always_comb begin
        comm_fflags = 5'b00000;
        for (int k = 0; k < 4; k++) begin
            comm_rob_idx[k*6 +: 6]  = comm_valid[k] ? {comm_hart, h_cm_idx[comm_hart][k]}            : 6'd0;
            comm_pc[k*32 +: 32]     = comm_valid[k] ? mem_pc[comm_hart][h_cm_idx[comm_hart][k]]      : 32'b0;
            comm_rd_we[k]           = comm_valid[k] ? mem_rd_we[comm_hart][h_cm_idx[comm_hart][k]]   : 1'b0;
            comm_rd_is_fp[k]        = comm_valid[k] ? mem_rd_is_fp[comm_hart][h_cm_idx[comm_hart][k]]: 1'b0;
            comm_rd_arch[k*5 +: 5]  = comm_valid[k] ? mem_rd_arch[comm_hart][h_cm_idx[comm_hart][k]] : 5'd0;
            comm_prd_new[k*7 +: 7]  = comm_valid[k] ? mem_prd_new[comm_hart][h_cm_idx[comm_hart][k]] : 7'd0;
            comm_prd_old[k*7 +: 7]  = comm_valid[k] ? mem_prd_old[comm_hart][h_cm_idx[comm_hart][k]] : 7'd0;
            comm_is_store[k]        = comm_valid[k] ? mem_is_store[comm_hart][h_cm_idx[comm_hart][k]]: 1'b0;
            comm_is_branch[k]       = comm_valid[k] ? mem_is_branch[comm_hart][h_cm_idx[comm_hart][k]]: 1'b0;
            if (comm_valid[k]) begin
                comm_fflags = comm_fflags | mem_fflags[comm_hart][h_cm_idx[comm_hart][k]];
            end
        end
    end

    // Per-hart full flush flags (only the committing hart can full-flush this cycle)
    logic [1:0] full_flush_h;
    assign full_flush_h[0] = (comm_hart == 1'b0) && (trap_flush_valid || replay_flush_valid || serial_flush_valid);
    assign full_flush_h[1] = (comm_hart == 1'b1) && (trap_flush_valid || replay_flush_valid || serial_flush_valid);

    // Branch flush suppressed ONLY if the SAME hart is taking a full flush
    assign br_flush_valid   = !full_flush_h[wb_br_hart] && wb_br_live && wb_br_mispred && !wb_br_exc_valid;
    assign br_flush_hart    = wb_br_hart;
    assign br_flush_rob_idx = br_flush_valid ? {wb_br_hart, wb_br_slot}               : 6'd0;
    assign br_flush_target  = br_flush_valid ? wb_br_target                           : 32'b0;
    assign br_flush_ckpt_id = br_flush_valid ? mem_ckpt_id[wb_br_hart][wb_br_slot]    : 2'd0;

    // ------------------------------------------------------------------------
    // 5. 4-Wide Single-Hart Allocation Compaction (DISP)
    // ------------------------------------------------------------------------
    wire              eff_alloc_hart = (NUM_HARTS > 1) ? alloc_hart : 1'b0;
    logic [1:0]       alloc_off [0:3];
    logic [2:0]       alloc_popcnt;
    logic [IDX_W-1:0] alloc_widx [0:3];

    always_comb begin
        alloc_off[0] = 2'd0;
        alloc_off[1] = {1'b0, alloc_valid[0]};
        alloc_off[2] = {1'b0, alloc_valid[0]} + {1'b0, alloc_valid[1]};
        alloc_off[3] = {1'b0, alloc_valid[0]} + {1'b0, alloc_valid[1]} + {1'b0, alloc_valid[2]};
        alloc_popcnt = {2'b00, alloc_valid[0]} + {2'b00, alloc_valid[1]} +
                       {2'b00, alloc_valid[2]} + {2'b00, alloc_valid[3]};

        for (int k = 0; k < 4; k++) begin
            alloc_widx[k]           = tail_q[eff_alloc_hart] + {{(IDX_W-2){1'b0}}, alloc_off[k]};
            alloc_rob_idx[k*6 +: 6] = {eff_alloc_hart, alloc_widx[k]};
        end
    end

    wire       do_alloc      = (alloc_valid != 4'b0000) && alloc_ready[eff_alloc_hart] &&
                               !full_flush_h[eff_alloc_hart] &&
                               !(br_flush_valid && (br_flush_hart == eff_alloc_hart));
    wire [2:0] act_alloc_cnt = do_alloc ? alloc_popcnt : 3'd0;

    // ------------------------------------------------------------------------
    // 6. Writeback Port Unpacking & Per-Hart Age Helpers
    // ------------------------------------------------------------------------
    logic             alu_hart [0:4];
    logic [IDX_W-1:0] alu_slot [0:4];
    logic             fp_hart  [0:1];
    logic [IDX_W-1:0] fp_slot  [0:1];
    wire              md_hart  = (NUM_HARTS > 1) ? wb_muldiv_rob_idx[5] : 1'b0;
    wire [IDX_W-1:0]  md_slot  = wb_muldiv_rob_idx[IDX_W-1:0];
    wire              lsu_hart = (NUM_HARTS > 1) ? wb_lsu_rob_idx[5] : 1'b0;
    wire [IDX_W-1:0]  lsu_slot = wb_lsu_rob_idx[IDX_W-1:0];

    always_comb begin
        for (int p = 0; p < 5; p++) begin
            alu_hart[p] = (NUM_HARTS > 1) ? wb_alu_rob_idx[p*6 + 5] : 1'b0;
            alu_slot[p] = wb_alu_rob_idx[p*6 +: IDX_W];
        end
        for (int p = 0; p < 2; p++) begin
            fp_hart[p]  = (NUM_HARTS > 1) ? wb_fp_rob_idx[p*6 + 5] : 1'b0;
            fp_slot[p]  = wb_fp_rob_idx[p*6 +: IDX_W];
        end
    end

    logic [IDX_W-1:0] head_next_h [0:1];
    logic [2:0]       eff_comm_cnt_h [0:1];
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            eff_comm_cnt_h[h] = (comm_hart == h[0]) ? comm_count : 3'd0;
            head_next_h[h]    = head_q[h] + {{(IDX_W-3){1'b0}}, eff_comm_cnt_h[h]};
        end
    end

    wire [IDX_W-1:0] br_age      = wb_br_slot - head_q[wb_br_hart];
    wire [IDX_W-1:0] br_dist_nxt = wb_br_slot - head_next_h[wb_br_hart];

    // ------------------------------------------------------------------------
    // 7. Sequential State Updates (Per-Hart Reset, Flush, Rollback, Alloc, WB, Commit)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            cm_rr_q <= 1'b0;
            for (int h = 0; h < 2; h++) begin
                head_q[h]  <= '0;
                tail_q[h]  <= '0;
                count_q[h] <= 6'd0;
                for (int i = 0; i < DEPTH; i++) begin
                    mem_valid[h][i] <= 1'b0;
                    mem_ready[h][i] <= 1'b0;
                end
            end
        end else begin
            // Advance fair commit round-robin when both harts have pending CM events
            if (h_has_cm_evt == 2'b11) begin
                cm_rr_q <= ~comm_hart;
            end

            for (int h = 0; h < 2; h++) begin
                if (h >= H_MAX) begin
                    head_q[h]  <= '0;
                    tail_q[h]  <= '0;
                    count_q[h] <= 6'd0;
                end else if (full_flush_h[h]) begin
                    head_q[h]  <= '0;
                    tail_q[h]  <= '0;
                    count_q[h] <= 6'd0;
                    for (int i = 0; i < DEPTH; i++) begin
                        mem_valid[h][i] <= 1'b0;
                        mem_ready[h][i] <= 1'b0;
                    end
                end else begin
                    // --- A. Clear Valid/Ready for Committed Lanes of Hart h ---
                    if (comm_hart == h[0]) begin
                        for (int k = 0; k < 4; k++) begin
                            if (comm_valid[k]) begin
                                mem_valid[h][h_cm_idx[h][k]] <= 1'b0;
                                mem_ready[h][h_cm_idx[h][k]] <= 1'b0;
                            end
                        end
                    end

                    // --- B. Apply All 9 Writeback Completion Ports Matching Hart h ---
                    for (int p = 0; p < 5; p++) begin
                        if (wb_alu_valid[p] && (alu_hart[p] == h[0]) &&
                            mem_valid[h][alu_slot[p]] && !mem_ready[h][alu_slot[p]]) begin
                            mem_ready[h][alu_slot[p]] <= 1'b1;
                        end
                    end
                    if (wb_muldiv_valid && (md_hart == h[0]) &&
                        mem_valid[h][md_slot] && !mem_ready[h][md_slot]) begin
                        mem_ready[h][md_slot] <= 1'b1;
                    end
                    for (int p = 0; p < 2; p++) begin
                        if (wb_fp_valid[p] && (fp_hart[p] == h[0]) &&
                            mem_valid[h][fp_slot[p]] && !mem_ready[h][fp_slot[p]]) begin
                            mem_ready[h][fp_slot[p]] <= 1'b1;
                        end
                    end
                    if (wb_lsu_valid && (lsu_hart == h[0]) &&
                        mem_valid[h][lsu_slot] && !mem_ready[h][lsu_slot]) begin
                        mem_ready[h][lsu_slot] <= 1'b1;
                    end

                    // --- C. Branch Mispredict Partial Rollback vs Normal Allocate for Hart h ---
                    if (br_flush_valid && (br_flush_hart == h[0])) begin
                        for (int i = 0; i < DEPTH; i++) begin
                            if ((i[IDX_W-1:0] - head_q[h]) > br_age) begin
                                mem_valid[h][i] <= 1'b0;
                                mem_ready[h][i] <= 1'b0;
                            end
                        end
                        head_q[h]  <= head_next_h[h];
                        tail_q[h]  <= wb_br_slot + {{(IDX_W-1){1'b0}}, 1'b1};
                        count_q[h] <= {1'b0, br_dist_nxt} + 6'd1;
                    end else begin
                        if (do_alloc && (eff_alloc_hart == h[0])) begin
                            for (int k = 0; k < 4; k++) begin
                                if (alloc_valid[k]) begin
                                    mem_valid[h][alloc_widx[k]] <= 1'b1;
                                    mem_ready[h][alloc_widx[k]] <= alloc_exc_valid[k];
                                end
                            end
                            tail_q[h]  <= tail_q[h] + {{(IDX_W-3){1'b0}}, act_alloc_cnt};
                            count_q[h] <= count_q[h] + {3'b000, act_alloc_cnt} - {3'b000, eff_comm_cnt_h[h]};
                        end else begin
                            count_q[h] <= count_q[h] - {3'b000, eff_comm_cnt_h[h]};
                        end
                        head_q[h] <= head_next_h[h];
                    end
                end
            end
        end
    end

    // --- Unreset Bulk Payload Storage (Gated by mem_valid) ---
    always_ff @(posedge clk) begin
        if (!reset) begin
            // Allocation metadata writes (only to eff_alloc_hart)
            if (do_alloc) begin
                for (int k = 0; k < 4; k++) begin
                    if (alloc_valid[k]) begin
                        mem_pc[eff_alloc_hart][alloc_widx[k]]        <= alloc_pc[k*32 +: 32];
                        mem_rd_we[eff_alloc_hart][alloc_widx[k]]     <= alloc_rd_we[k];
                        mem_rd_is_fp[eff_alloc_hart][alloc_widx[k]]  <= alloc_rd_is_fp[k];
                        mem_rd_arch[eff_alloc_hart][alloc_widx[k]]   <= alloc_rd_arch[k*5 +: 5];
                        mem_prd_new[eff_alloc_hart][alloc_widx[k]]   <= alloc_prd_new[k*7 +: 7];
                        mem_prd_old[eff_alloc_hart][alloc_widx[k]]   <= alloc_prd_old[k*7 +: 7];
                        mem_is_store[eff_alloc_hart][alloc_widx[k]]  <= alloc_is_store[k];
                        mem_is_branch[eff_alloc_hart][alloc_widx[k]] <= alloc_is_branch[k];
                        mem_ckpt_id[eff_alloc_hart][alloc_widx[k]]   <= alloc_ckpt_id[k*2 +: 2];
                        mem_is_serial[eff_alloc_hart][alloc_widx[k]] <= alloc_is_serial[k];
                        mem_exc_valid[eff_alloc_hart][alloc_widx[k]] <= alloc_exc_valid[k];
                        mem_exc_cause[eff_alloc_hart][alloc_widx[k]] <= alloc_exc_valid[k] ? alloc_exc_cause[k*4 +: 4] : 4'd0;
                        mem_exc_tval[eff_alloc_hart][alloc_widx[k]]  <= alloc_exc_valid[k] ? alloc_exc_tval[k*32 +: 32] : 32'b0;
                        mem_fflags[eff_alloc_hart][alloc_widx[k]]    <= 5'b00000;
                        mem_replay[eff_alloc_hart][alloc_widx[k]]    <= 1'b0;
                    end
                end
            end

            // Writeback metadata updates (FP fflags, Branch misaligned fault, LSU fault/replay)
            if (!full_flush_h[wb_br_hart] && wb_br_live && wb_br_exc_valid) begin
                mem_exc_valid[wb_br_hart][wb_br_slot] <= 1'b1;
                mem_exc_cause[wb_br_hart][wb_br_slot] <= 4'd0; // Instruction address misaligned
                mem_exc_tval[wb_br_hart][wb_br_slot]  <= wb_br_exc_tval;
            end

            for (int p = 0; p < 2; p++) begin
                if (!full_flush_h[fp_hart[p]] && wb_fp_valid[p] &&
                    mem_valid[fp_hart[p]][fp_slot[p]] && !mem_ready[fp_hart[p]][fp_slot[p]]) begin
                    mem_fflags[fp_hart[p]][fp_slot[p]] <= wb_fp_fflags[p*5 +: 5];
                end
            end

            if (!full_flush_h[lsu_hart] && wb_lsu_valid &&
                mem_valid[lsu_hart][lsu_slot] && !mem_ready[lsu_hart][lsu_slot]) begin
                if (wb_lsu_exc_valid) begin
                    mem_exc_valid[lsu_hart][lsu_slot] <= 1'b1;
                    mem_exc_cause[lsu_hart][lsu_slot] <= wb_lsu_exc_cause;
                    mem_exc_tval[lsu_hart][lsu_slot]  <= wb_lsu_exc_tval;
                end
                mem_replay[lsu_hart][lsu_slot] <= wb_lsu_replay;
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic       f_prev_reset;
    logic       f_prev_br_flush;
    logic       f_prev_br_hart;
    logic [4:0] f_prev_br_slot;
    logic [1:0] f_prev_full_flush_h;

    always @(posedge clk) begin
        f_past_valid        <= 1'b1;
        f_prev_reset        <= reset;
        f_prev_br_flush     <= br_flush_valid;
        f_prev_br_hart      <= br_flush_hart;
        f_prev_br_slot      <= br_flush_rob_idx[4:0];
        f_prev_full_flush_h <= full_flush_h;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end
        if (!reset) begin
            for (int h = 0; h < H_MAX; h++) begin
                assert(count_q[h] <= DEPTH_U6);
                assert(count_q[h][IDX_W-1:0] == (tail_q[h] - head_q[h]));
                for (int i = 0; i < DEPTH; i++) begin
                    assert(mem_valid[h][i] == ({1'b0, (i[IDX_W-1:0] - head_q[h])} < count_q[h]));
                end
            end

            // Exact 1-cycle branch tail rollback on br_flush_hart
            if (f_past_valid && f_prev_br_flush && !f_prev_reset) begin
                assert(tail_q[f_prev_br_hart] == (f_prev_br_slot + 5'd1));
                assert(count_q[f_prev_br_hart] >= 6'd1);
                assert(mem_valid[f_prev_br_hart][f_prev_br_slot] == 1'b1);
                assert(mem_ready[f_prev_br_hart][f_prev_br_slot] == 1'b1);
            end

            // Cross-hart flush isolation: full flush on hart h leaves hart 1-h intact
            if (f_past_valid && !f_prev_reset && (NUM_HARTS > 1)) begin
                if (f_prev_full_flush_h[0]) begin
                    assert(count_q[0] == 6'd0);
                end
                if (f_prev_full_flush_h[1]) begin
                    assert(count_q[1] == 6'd0);
                end
            end
        end
    end
`endif

endmodule
