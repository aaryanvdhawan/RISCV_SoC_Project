`timescale 1ns/1ps
// ============================================================================
// LSQ.sv — 2-Way SMT Split Load-Store Queue (2 x 6-Entry LQ + 2 x 6-Entry SQ)
// ============================================================================
// Out-of-Order memory disambiguation, store-to-load forwarding, cross-hart
// committed-store coherence, and ROB-gated store retirement for the 4-wide,
// 10-stage, 2-way SMT Out-of-Order RV32IMFD core:
//   - Two statically partitioned circular per-hart banks (`2 x 6e LQ` and
//     `2 x 6e SQ`, 12 LQ + 12 SQ total) eliminating head-of-line starvation
//     and enabling clean 1-cycle single-hart flush & branch tail rollback.
//   - 4-bit global LSQ slot index encoding: `{hart_id (bit 3), slot[2:0] (0..5)}`
//     shared end-to-end across IQ_MEM, AGU, and L1D_Cache_64 (REQ_TAG_W=4).
//   - Shared 1-wide AGU + alignment check + hart-tagged external `u_dtlb` lookup.
//   - Registered per-hart 6x6 PA/byte-mask CAM + 1-entry pipelined same-hart
//     SQ-to-load forward (`fwd_pipe_*_q`) for 100+ MHz Sky130 timing closure.
//   - Cross-hart RVWMO coherence: uncommitted stores never forward across harts,
//     and a cacheable load on Hart h stalls L1D issue while Hart 1-h holds a
//     committed undrained store overlapping PA[31:3] (drains have Priority 1).
//   - Strictly-once ROB-head-serialized uncacheable MMIO (`!PA[31]`) per hart.
// ============================================================================

module LSQ #(
    parameter int LQ_DEPTH = 6, // Per-hart Load Queue capacity (6 entries -> 12 total across 2 harts)
    parameter int SQ_DEPTH = 6  // Per-hart Store Queue capacity (6 entries -> 12 total across 2 harts)
) (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset
    input  logic [1:0]   flush_hart,          // Per-hart full flush (squashes LQ[h] + uncommitted SQ[h] only)

    // --- Branch Resolution & Speculative Squash (from EX) ---
    input  logic         br_resolve_valid,    // High when a checkpointed branch resolves
    input  logic         br_resolve_hart,     // Hart ID of resolving branch [0..1]
    input  logic         br_resolve_mispred,  // 1=squash matching-hart LQ & uncommitted SQ, 0=clear bit
    input  logic [1:0]   br_resolve_ckpt_id,  // Resolving branch checkpoint ID [0..3]

    // --- 2-Wide Single-Hart Dispatch Allocation Interface (Stage 5: DISP) ---
    input  logic         disp_hart,           // Target hart ID for this cycle's dispatch [0..1]
    input  logic [1:0]   disp_valid,          // Per-lane dispatch valid mask (lane 0 oldest)
    input  logic [1:0]   disp_is_store,       // 1=allocate SQ[disp_hart], 0=allocate LQ[disp_hart]
    input  logic [11:0]  disp_rob_idx,        // 2 x 6-bit global ROB indices
    input  logic [13:0]  disp_prd,            // 2 x 7-bit destination physical tags (loads)
    input  logic [1:0]   disp_rd_we,          // 2 x 1-bit destination write enables (loads)
    input  logic [1:0]   disp_rd_is_fp,       // 2 x 1-bit FP domain flags (FLW/FLD/FSW/FSD)
    input  logic [5:0]   disp_funct3,         // 2 x 3-bit memory funct3
    input  logic [7:0]   disp_bmask,          // 2 x 4-bit speculative branch checkpoint masks
    output logic [1:0]   disp_ready,          // Per-hart registered ready (LQ free >= 2 && SQ free >= 2)
    output logic [7:0]   disp_lsq_idx,        // 2 x 4-bit global slot indices {disp_hart, slot[2:0]}

    // --- 1-Wide Out-of-Order AGU & Store-Data Issue Port (from IQ_MEM / RR) ---
    input  logic         agu_valid,           // High when an address-generation op arrives
    input  logic         agu_is_store,        // 1=SQ entry, 0=LQ entry
    input  logic [3:0]   agu_lsq_idx,         // Target 4-bit global LQ/SQ index {hart, slot[2:0]}
    input  logic [31:0]  agu_base,            // Base virtual address (rs1)
    input  logic [31:0]  agu_imm,             // Sign-extended address offset
    input  logic [63:0]  agu_store_data,      // Store data (rs2; low 32b INT or 64b FP)
    output logic         agu_ready,           // Low during D-TLB miss stall; high on accept/fault/idle

    // --- External Hart-Tagged D-TLB & PTW Interface ---
    output logic         dtlb_req_valid,      // High when querying u_dtlb for aligned AGU op
    output logic         dtlb_req_hart,       // Requesting hart ID [0..1] for u_dtlb / Sv32_PTW
    output logic         dtlb_req_is_store,   // 1=store permission check, 0=load permission check
    output logic [31:0]  dtlb_req_va,         // 32-bit effective virtual address
    input  logic         dtlb_hit,            // 1 when u_dtlb translation is valid (or Bare mode)
    input  logic         dtlb_page_fault,     // 1 on Sv32 page/permission/A/D fault
    input  logic [19:0]  dtlb_pa_ppn,         // Translated 20-bit physical page number PA[31:12]
    input  logic         ptw_access_fault,    // 1 on Sv32 PTW access fault for dtlb_req_hart

    // --- L1D Cache Request / Response Interface (REQ_TAG_W = 4) ---
    output logic         dcache_req_valid,       // High when issuing a load or store to L1D_Cache_64
    output logic         dcache_req_is_store,    // 1=store, 0=load
    output logic         dcache_req_uncacheable, // 1=uncacheable MMIO access (!PA[31])
    output logic [31:0]  dcache_req_addr,        // 32-bit physical address
    output logic [19:0]  dcache_req_pa_ppn,      // Physical page number PA[31:12]
    output logic [7:0]   dcache_req_wstrb,       // 8-bit byte write strobe within 64-bit doubleword
    output logic [63:0]  dcache_req_wdata,       // 64-bit lane-aligned store data
    output logic [3:0]   dcache_req_lq_idx,      // 4-bit global LQ tag {hart, slot[2:0]} for OoO return
    input  logic         dcache_req_ready,       // High when L1D accepts the request this cycle

    input  logic         dcache_resp_valid,      // High when L1D returns a completed load or store
    input  logic         dcache_resp_is_store,   // 1=store completion, 0=load completion
    input  logic [3:0]   dcache_resp_lq_idx,     // Returning 4-bit global LQ tag {hart, slot[2:0]}
    input  logic [63:0]  dcache_resp_rdata,      // Returning 64-bit doubleword data (loads)
    input  logic         dcache_resp_bus_fault,  // 1 on AXI4 SLVERR/DECERR bus fault

    // --- Load Data Writeback / CDB Wakeup Port (to PRF_INT, PRF_FP & IQs) ---
    output logic         ld_wb_valid,         // High when a load produces data (SQ forward or L1D return)
    output logic [63:0]  ld_wb_data,          // Extracted, sign/zero-extended or NaN-boxed load data
    output logic [6:0]   ld_wb_prd,           // Destination physical register tag
    output logic         ld_wb_rd_we,         // PRF write enable
    output logic         ld_wb_rd_is_fp,      // 1=PRF_FP, 0=PRF_INT
    output logic [5:0]   ld_wb_rob_idx,       // Global ROB index of returning load

    // --- ROB LSU Completion Port (to ROB.wb_lsu_*) ---
    output logic         rob_wb_valid,        // Marks ROB entry ready (safe load, clean store, fault, or replay)
    output logic [5:0]   rob_wb_rob_idx,      // Global ROB index {hart, slot[4:0]}
    output logic         rob_wb_exc_valid,    // High on misaligned / page fault / access fault / bus fault
    output logic [3:0]   rob_wb_exc_cause,    // RISC-V load/store exception cause (4,5,6,7,13,15)
    output logic [31:0]  rob_wb_exc_tval,     // Faulting VA or PA
    output logic         rob_wb_replay,       // High when speculative load aliased an older same-hart store

    // --- Per-Hart ROB Head Inspection & Commit Retirement Handshake (Stage 10: CM) ---
    input  logic [1:0]   rob_head_valid_h,      // Per-hart ROB head valid
    input  logic [11:0]  rob_head_idx_h,        // 2 x 6-bit current ROB head global indices
    output logic [1:0]   head_mmio_done_h,      // Per-hart ROB-head uncacheable MMIO completion strobe
    output logic [1:0]   head_mmio_exc_valid_h, // Per-hart ROB-head MMIO AXI bus fault flag
    output logic [7:0]   head_mmio_exc_cause_h, // 2 x 4-bit MMIO bus fault cause (5 or 7)
    output logic [63:0]  head_mmio_exc_tval_h,  // 2 x 32-bit faulting MMIO PA per hart
    input  logic         comm_hart,             // Hart ID owning this cycle's ROB commit retirement
    input  logic [2:0]   comm_ld_cnt,           // Retiring loads [0..4] popped from LQ[comm_hart] head
    input  logic [2:0]   comm_st_cnt,           // Retiring stores [0..4] advancing SQ[comm_hart] commit

    // --- Per-Hart Occupancy Status ---
    output logic [7:0]   lq_count_h,            // 2 x 4-bit valid LQ occupancy [0..LQ_DEPTH]
    output logic [7:0]   sq_count_h,            // 2 x 4-bit valid SQ occupancy [0..SQ_DEPTH]
    output logic [7:0]   sq_comm_pending_h,     // 2 x 4-bit committed stores awaiting L1D drain
    output logic [1:0]   lsq_empty_h            // Per-hart empty flags
);

    localparam logic [2:0] LQ_DEPTH_U3 = LQ_DEPTH[2:0];
    localparam logic [2:0] SQ_DEPTH_U3 = SQ_DEPTH[2:0];
    localparam logic [3:0] LQ_DEPTH_U4 = LQ_DEPTH[3:0];
    localparam logic [3:0] SQ_DEPTH_U4 = SQ_DEPTH[3:0];
    localparam logic [3:0] LQ_ALLOC_TH = LQ_DEPTH_U4 - 4'd2;
    localparam logic [3:0] SQ_ALLOC_TH = SQ_DEPTH_U4 - 4'd2;

    // RISC-V Memory Exception Causes
    localparam logic [3:0] EXC_LOAD_MISALIGN  = 4'd4;
    localparam logic [3:0] EXC_LOAD_ACCESS    = 4'd5;
    localparam logic [3:0] EXC_STORE_MISALIGN = 4'd6;
    localparam logic [3:0] EXC_STORE_ACCESS   = 4'd7;
    localparam logic [3:0] EXC_LOAD_PAGE      = 4'd13;
    localparam logic [3:0] EXC_STORE_PAGE     = 4'd15;

    // Modulo-DEPTH circular index addition helper (works for any DEPTH <= 8, e.g. 6)
    function automatic logic [2:0] mod_lq_add(input logic [2:0] p, input logic [2:0] d);
        logic [3:0] sum;
        sum        = {1'b0, p} + {1'b0, d};
        mod_lq_add = (sum >= LQ_DEPTH_U4) ? (sum[2:0] - LQ_DEPTH_U3) : sum[2:0];
    endfunction

    function automatic logic [2:0] mod_sq_add(input logic [2:0] p, input logic [2:0] d);
        logic [3:0] sum;
        sum        = {1'b0, p} + {1'b0, d};
        mod_sq_add = (sum >= SQ_DEPTH_U4) ? (sum[2:0] - SQ_DEPTH_U3) : sum[2:0];
    endfunction

    wire       br_mispred_fire = br_resolve_valid && br_resolve_mispred;
    wire       br_clear_fire   = br_resolve_valid && !br_resolve_mispred;
    wire [3:0] br_bit          = 4'b0001 << br_resolve_ckpt_id;

    // ------------------------------------------------------------------------
    // 1. Per-Hart Load Queue (LQ) Storage (2 x LQ_DEPTH)
    // ------------------------------------------------------------------------
    logic [2:0]          lq_head_q  [0:1];
    logic [2:0]          lq_tail_q  [0:1];
    logic [3:0]          lq_count_q [0:1];

    logic [LQ_DEPTH-1:0] lq_valid_q       [0:1];
    logic [LQ_DEPTH-1:0] lq_addr_valid_q  [0:1];
    logic [LQ_DEPTH-1:0] lq_executed_q    [0:1];
    logic [LQ_DEPTH-1:0] lq_issued_q      [0:1];
    logic [LQ_DEPTH-1:0] lq_rob_done_q    [0:1];
    logic [LQ_DEPTH-1:0] lq_replay_q      [0:1];
    logic [LQ_DEPTH-1:0] lq_uncacheable_q [0:1];
    logic [LQ_DEPTH-1:0] lq_exc_valid_q   [0:1];

    logic [5:0]          lq_rob_idx_q   [0:1][0:LQ_DEPTH-1];
    logic [6:0]          lq_prd_q       [0:1][0:LQ_DEPTH-1];
    logic                lq_rd_we_q     [0:1][0:LQ_DEPTH-1];
    logic                lq_rd_is_fp_q  [0:1][0:LQ_DEPTH-1];
    logic [2:0]          lq_funct3_q    [0:1][0:LQ_DEPTH-1];
    logic [3:0]          lq_bmask_q     [0:1][0:LQ_DEPTH-1];
    logic [SQ_DEPTH-1:0] lq_older_sq_q  [0:1][0:LQ_DEPTH-1];
    logic [SQ_DEPTH-1:0] cam_ov_q       [0:1][0:LQ_DEPTH-1];
    logic [SQ_DEPTH-1:0] cam_full_q     [0:1][0:LQ_DEPTH-1];
    logic [31:0]         lq_pa_q        [0:1][0:LQ_DEPTH-1];
    logic [7:0]          lq_mask_q      [0:1][0:LQ_DEPTH-1];
    logic [3:0]          lq_exc_cause_q [0:1][0:LQ_DEPTH-1];
    logic [31:0]         lq_exc_tval_q  [0:1][0:LQ_DEPTH-1];

    // 1-Entry Shared SQ-Forward Pipeline Stage
    logic                fwd_pipe_valid_q;
    logic                fwd_pipe_hart_q;
    logic [2:0]          fwd_pipe_lq_idx_q;
    logic [3:0]          fwd_pipe_bmask_q;
    logic [63:0]         fwd_pipe_raw_data_q;
    logic [2:0]          fwd_pipe_byte_off_q;
    logic [2:0]          fwd_pipe_funct3_q;
    logic [6:0]          fwd_pipe_prd_q;
    logic                fwd_pipe_rd_we_q;
    logic                fwd_pipe_rd_is_fp_q;
    logic [5:0]          fwd_pipe_rob_idx_q;

    // ------------------------------------------------------------------------
    // 2. Per-Hart Store Queue (SQ) Storage (2 x SQ_DEPTH)
    // ------------------------------------------------------------------------
    logic [2:0]          sq_head_q      [0:1];
    logic [2:0]          sq_comm_q      [0:1];
    logic [2:0]          sq_tail_q      [0:1];
    logic [3:0]          sq_count_q     [0:1];
    logic [3:0]          sq_comm_pend_q [0:1];

    logic [SQ_DEPTH-1:0] sq_valid_q       [0:1];
    logic [SQ_DEPTH-1:0] sq_committed_q   [0:1];
    logic [SQ_DEPTH-1:0] sq_addr_valid_q  [0:1];
    logic [SQ_DEPTH-1:0] sq_rob_done_q    [0:1];
    logic [SQ_DEPTH-1:0] sq_uncacheable_q [0:1];
    logic [SQ_DEPTH-1:0] sq_exc_valid_q   [0:1];

    logic                sq_draining_q;      // Shared L1D store-drain busy
    logic                sq_drain_hart_q;    // Owning hart of active L1D store drain
    logic                sq_drain_is_mmio_q; // Active store drain is ROB-head MMIO

    logic [5:0]          sq_rob_idx_q   [0:1][0:SQ_DEPTH-1];
    logic [1:0]          sq_size_q      [0:1][0:SQ_DEPTH-1];
    logic [3:0]          sq_bmask_q     [0:1][0:SQ_DEPTH-1];
    logic [31:0]         sq_pa_q        [0:1][0:SQ_DEPTH-1];
    logic [7:0]          sq_mask_q      [0:1][0:SQ_DEPTH-1];
    logic [63:0]         sq_data_q      [0:1][0:SQ_DEPTH-1];
    logic [3:0]          sq_exc_cause_q [0:1][0:SQ_DEPTH-1];
    logic [31:0]         sq_exc_tval_q  [0:1][0:SQ_DEPTH-1];

    // Fair round-robin pointers for shared datapath arbiters
    logic                fwd_rr_q;
    logic                drain_rr_q;
    logic                ld_rr_q;
    logic                rob_wb_rr_q;

    // ------------------------------------------------------------------------
    // 3. Per-Hart Occupancy & Registered Dispatch Backpressure
    // ------------------------------------------------------------------------
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            lq_count_h[h*4 +: 4]        = lq_count_q[h];
            sq_count_h[h*4 +: 4]        = sq_count_q[h];
            sq_comm_pending_h[h*4 +: 4] = sq_comm_pend_q[h];
            lsq_empty_h[h]              = (lq_count_q[h] == 4'd0) && (sq_count_q[h] == 4'd0);
            disp_ready[h]               = (lq_count_q[h] <= LQ_ALLOC_TH) && (sq_count_q[h] <= SQ_ALLOC_TH);
        end
    end

    // ------------------------------------------------------------------------
    // 4. 2-Wide Single-Hart Dispatch Slot Assignment (DISP)
    // ------------------------------------------------------------------------
    wire do_disp = (disp_valid != 2'b00) && disp_ready[disp_hart] &&
                   !flush_hart[disp_hart] &&
                   !(br_mispred_fire && (br_resolve_hart == disp_hart));

    logic [1:0] disp_lq_en;
    logic [1:0] disp_sq_en;
    logic [2:0] disp_lq_slot [0:1];
    logic [2:0] disp_sq_slot [0:1];
    logic [1:0] disp_lq_cnt;
    logic [1:0] disp_sq_cnt;

    always_comb begin
        logic [2:0] cur_lq;
        logic [2:0] cur_sq;

        cur_lq       = lq_tail_q[disp_hart];
        cur_sq       = sq_tail_q[disp_hart];
        disp_lq_en   = 2'b00;
        disp_sq_en   = 2'b00;
        disp_lq_cnt  = 2'd0;
        disp_sq_cnt  = 2'd0;
        disp_lsq_idx = 8'd0;

        for (int k = 0; k < 2; k++) begin
            disp_lq_slot[k] = cur_lq;
            disp_sq_slot[k] = cur_sq;
            if (disp_valid[k]) begin
                if (disp_is_store[k]) begin
                    disp_sq_en[k]          = do_disp;
                    disp_lsq_idx[k*4 +: 4] = {disp_hart, cur_sq};
                    cur_sq                 = mod_sq_add(cur_sq, 3'd1);
                    if (do_disp) disp_sq_cnt = disp_sq_cnt + 2'd1;
                end else begin
                    disp_lq_en[k]          = do_disp;
                    disp_lsq_idx[k*4 +: 4] = {disp_hart, cur_lq};
                    cur_lq                 = mod_lq_add(cur_lq, 3'd1);
                    if (do_disp) disp_lq_cnt = disp_lq_cnt + 2'd1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 5. Out-of-Order AGU, Alignment Check, Hart-Tagged D-TLB & Store Alignment
    // ------------------------------------------------------------------------
    wire       agu_hart         = agu_lsq_idx[3];
    wire [2:0] agu_slot         = agu_lsq_idx[2:0];
    wire       agu_slot_in_rng  = agu_is_store ? ({1'b0, agu_slot} < SQ_DEPTH_U4)
                                               : ({1'b0, agu_slot} < LQ_DEPTH_U4);
    wire       agu_entry_valid  = agu_slot_in_rng &&
                                  (agu_is_store ? sq_valid_q[agu_hart][agu_slot]
                                                : lq_valid_q[agu_hart][agu_slot]);
    wire [3:0] agu_entry_bmask  = agu_is_store ? sq_bmask_q[agu_hart][agu_slot]
                                               : lq_bmask_q[agu_hart][agu_slot];
    wire [1:0] agu_entry_size   = agu_is_store ? sq_size_q[agu_hart][agu_slot]
                                               : lq_funct3_q[agu_hart][agu_slot][1:0];
    wire       agu_entry_sqsh   = br_mispred_fire && (br_resolve_hart == agu_hart) &&
                                  ((agu_entry_bmask & br_bit) != 4'b0000);
    wire       agu_active       = agu_valid && agu_entry_valid &&
                                  !flush_hart[agu_hart] && !agu_entry_sqsh;

    wire [31:0] agu_va = agu_base + agu_imm;

    logic agu_misaligned;
    always_comb begin
        case (agu_entry_size)
            2'b00:   agu_misaligned = 1'b0;
            2'b01:   agu_misaligned = agu_va[0];
            2'b10:   agu_misaligned = (agu_va[1:0] != 2'b00);
            2'b11:   agu_misaligned = (agu_va[2:0] != 3'b000);
            default: agu_misaligned = 1'b0;
        endcase
    end

    assign dtlb_req_valid    = agu_active && !agu_misaligned;
    assign dtlb_req_hart     = agu_hart;
    assign dtlb_req_is_store = agu_is_store;
    assign dtlb_req_va       = agu_va;

    wire agu_tlb_resolved = dtlb_hit || dtlb_page_fault || ptw_access_fault;
    assign agu_ready      = !agu_active || agu_misaligned || agu_tlb_resolved;

    wire       agu_fire      = agu_active && agu_ready;
    wire       agu_exc_valid = agu_misaligned || dtlb_page_fault || ptw_access_fault;
    wire [3:0] agu_exc_cause = agu_misaligned  ? (agu_is_store ? EXC_STORE_MISALIGN : EXC_LOAD_MISALIGN) :
                               dtlb_page_fault ? (agu_is_store ? EXC_STORE_PAGE     : EXC_LOAD_PAGE)     :
                                                 (agu_is_store ? EXC_STORE_ACCESS   : EXC_LOAD_ACCESS);
    wire [31:0] agu_pa       = {dtlb_pa_ppn, agu_va[11:0]};
    wire        agu_uncache  = !dtlb_pa_ppn[19];

    logic [7:0]  agu_bmask8;
    logic [63:0] agu_st_aligned;
    always_comb begin
        case (agu_entry_size)
            2'b00:   agu_bmask8 = 8'h01 << agu_va[2:0];
            2'b01:   agu_bmask8 = 8'h03 << {agu_va[2:1], 1'b0};
            2'b10:   agu_bmask8 = agu_va[2] ? 8'hF0 : 8'h0F;
            2'b11:   agu_bmask8 = 8'hFF;
            default: agu_bmask8 = 8'h00;
        endcase

        case (agu_entry_size)
            2'b00:   agu_st_aligned = {8{agu_store_data[7:0]}};
            2'b01:   agu_st_aligned = {4{agu_store_data[15:0]}};
            2'b10:   agu_st_aligned = {2{agu_store_data[31:0]}};
            2'b11:   agu_st_aligned = agu_store_data;
            default: agu_st_aligned = 64'b0;
        endcase
    end

    // ------------------------------------------------------------------------
    // 6. Per-Hart Commit Clamping, Branch-Mispredict Rollback & Clear Masks
    // ------------------------------------------------------------------------
    wire sq_drain_complete = dcache_resp_valid && dcache_resp_is_store && sq_draining_q;

    logic [3:0]          act_comm_ld       [0:1];
    logic [3:0]          spec_sq_cnt       [0:1];
    logic [3:0]          act_comm_st       [0:1];
    logic [3:0]          lq_cnt_after_br   [0:1];
    logic [3:0]          sq_cnt_after_br   [0:1];
    logic [LQ_DEPTH-1:0] lq_br_squash_mask [0:1];
    logic [SQ_DEPTH-1:0] sq_br_squash_mask [0:1];
    logic [1:0]          sq_retire_h;
    logic [LQ_DEPTH-1:0] lq_clr_mask       [0:1];
    logic [SQ_DEPTH-1:0] sq_clr_mask       [0:1];
    logic [SQ_DEPTH-1:0] sq_cam_clr_mask   [0:1];

    always_comb begin
        logic [2:0] slot;
        logic       hit_sqsh;
        logic [3:0] kept_lq;
        logic [3:0] kept_spec_sq;
        logic       h_br_mp;
        logic       h_drain_done;

        slot = 3'd0;
        for (int h = 0; h < 2; h++) begin
            spec_sq_cnt[h] = sq_count_q[h] - sq_comm_pend_q[h];
            if (flush_hart[h] || (comm_hart != h[0])) begin
                act_comm_ld[h] = 4'd0;
                act_comm_st[h] = 4'd0;
            end else begin
                act_comm_ld[h] = ({1'b0, comm_ld_cnt} > lq_count_q[h]) ? lq_count_q[h] : {1'b0, comm_ld_cnt};
                act_comm_st[h] = ({1'b0, comm_st_cnt} > spec_sq_cnt[h]) ? spec_sq_cnt[h] : {1'b0, comm_st_cnt};
            end

            // Branch rollback masks for hart h
            lq_br_squash_mask[h] = '0;
            kept_lq              = 4'd0;
            hit_sqsh             = 1'b0;
            for (int a = 0; a < LQ_DEPTH; a++) begin
                if (a[3:0] < lq_count_q[h]) begin
                    slot = mod_lq_add(lq_head_q[h], a[2:0]);
                    if (a[3:0] >= act_comm_ld[h]) begin
                        if (!hit_sqsh && ((lq_bmask_q[h][slot] & br_bit) == 4'b0000)) begin
                            kept_lq = kept_lq + 4'd1;
                        end else begin
                            hit_sqsh                   = 1'b1;
                            lq_br_squash_mask[h][slot] = 1'b1;
                        end
                    end
                end
            end
            lq_cnt_after_br[h] = kept_lq;

            sq_br_squash_mask[h] = '0;
            kept_spec_sq         = 4'd0;
            hit_sqsh             = 1'b0;
            for (int a = 0; a < SQ_DEPTH; a++) begin
                if (a[3:0] < spec_sq_cnt[h]) begin
                    slot = mod_sq_add(sq_comm_q[h], a[2:0]);
                    if (a[3:0] >= act_comm_st[h]) begin
                        if (!hit_sqsh && ((sq_bmask_q[h][slot] & br_bit) == 4'b0000)) begin
                            kept_spec_sq = kept_spec_sq + 4'd1;
                        end else begin
                            hit_sqsh                   = 1'b1;
                            sq_br_squash_mask[h][slot] = 1'b1;
                        end
                    end
                end
            end

            h_br_mp      = br_mispred_fire && (br_resolve_hart == h[0]);
            h_drain_done = sq_drain_complete && (sq_drain_hart_q == h[0]);
            sq_retire_h[h] = h_drain_done && (
                !sq_drain_is_mmio_q ||
                (!dcache_resp_bus_fault && !flush_hart[h] &&
                 sq_valid_q[h][sq_head_q[h]] && !(h_br_mp && sq_br_squash_mask[h][sq_head_q[h]]))
            );

            // Net surviving SQ count after branch rollback + commit + drain
            sq_cnt_after_br[h] = sq_comm_pend_q[h] + act_comm_st[h] + kept_spec_sq - {3'b000, sq_retire_h[h]};

            // Slot clear masks for CAM & lq_older_sq_q maintenance
            lq_clr_mask[h] = h_br_mp ? lq_br_squash_mask[h] : '0;
            for (int k = 0; k < 4; k++) begin
                if (k[3:0] < act_comm_ld[h]) begin
                    lq_clr_mask[h][mod_lq_add(lq_head_q[h], k[2:0])] = 1'b1;
                end
            end
            if (disp_hart == h[0]) begin
                for (int k = 0; k < 2; k++) begin
                    if (disp_lq_en[k]) lq_clr_mask[h][disp_lq_slot[k]] = 1'b1;
                end
            end

            sq_clr_mask[h] = h_br_mp ? sq_br_squash_mask[h] : '0;
            if (sq_retire_h[h]) sq_clr_mask[h][sq_head_q[h]] = 1'b1;

            sq_cam_clr_mask[h] = sq_clr_mask[h];
            if (disp_hart == h[0]) begin
                for (int k = 0; k < 2; k++) begin
                    if (disp_sq_en[k]) sq_cam_clr_mask[h][disp_sq_slot[k]] = 1'b1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 7. Shared 6-Wide AGU PA/Mask Comparator & Same-Hart Disambiguation
    // ------------------------------------------------------------------------
    logic [LQ_DEPTH-1:0] agu_cmp_ov;
    logic [LQ_DEPTH-1:0] agu_cmp_full;
    always_comb begin
        logic [28:0] peer_pa_dw;
        logic [7:0]  peer_mask;
        logic [7:0]  ov_m;
        logic [7:0]  ld_m;
        for (int idx = 0; idx < LQ_DEPTH; idx++) begin
            peer_pa_dw        = agu_is_store ? lq_pa_q[agu_hart][idx][31:3] : sq_pa_q[agu_hart][idx][31:3];
            peer_mask         = agu_is_store ? lq_mask_q[agu_hart][idx]     : sq_mask_q[agu_hart][idx];
            ov_m              = peer_mask & agu_bmask8;
            ld_m              = agu_is_store ? lq_mask_q[agu_hart][idx]     : agu_bmask8;
            agu_cmp_ov[idx]   = (peer_pa_dw == agu_pa[31:3]) && (ov_m != 8'h00);
            agu_cmp_full[idx] = agu_cmp_ov[idx] && (ov_m == ld_m);
        end
    end

    logic [LQ_DEPTH-1:0] agu_st_alias_older [0:1];
    logic [LQ_DEPTH-1:0] ld_replay_trigger  [0:1];
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            agu_st_alias_older[h] = '0;
            ld_replay_trigger[h]  = '0;
        end
        if (agu_fire && agu_is_store && !agu_exc_valid) begin
            for (int l = 0; l < LQ_DEPTH; l++) begin
                if (lq_valid_q[agu_hart][l] && lq_addr_valid_q[agu_hart][l] &&
                    !lq_exc_valid_q[agu_hart][l] &&
                    lq_older_sq_q[agu_hart][l][agu_slot] && agu_cmp_ov[l]) begin
                    agu_st_alias_older[agu_hart][l] = 1'b1;
                    if (lq_executed_q[agu_hart][l] ||
                        (fwd_pipe_valid_q && (fwd_pipe_hart_q == agu_hart) && (fwd_pipe_lq_idx_q == l[2:0]))) begin
                        ld_replay_trigger[agu_hart][l] = 1'b1;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 8. Per-Hart Registered-CAM Forwarding, Safe-Load & Cross-Hart Coherence
    // ------------------------------------------------------------------------
    logic [LQ_DEPTH-1:0] lq_older_st_unresolved [0:1];
    logic [LQ_DEPTH-1:0] lq_no_sq_ov            [0:1];
    logic [LQ_DEPTH-1:0] lq_sq_fwd_full         [0:1];
    logic [LQ_DEPTH-1:0] lq_sq_fwd_partial      [0:1];
    logic [2:0]          lq_sq_fwd_slot         [0:1][0:LQ_DEPTH-1];
    logic [LQ_DEPTH-1:0] lq_xhart_comm_sq_ov    [0:1];

    always_comb begin
        logic [SQ_DEPTH-1:0] sq_unres_vec;
        logic [2:0]          s_slot;
        logic                hit_any;
        logic                hit_full;
        logic [2:0]          hit_slot;
        logic                xh_ov;
        logic                other;

        s_slot = 3'd0;
        for (int h = 0; h < 2; h++) begin
            other = ~h[0];
            for (int s = 0; s < SQ_DEPTH; s++) begin
                sq_unres_vec[s] = sq_valid_q[h][s] && !sq_addr_valid_q[h][s];
            end

            for (int l = 0; l < LQ_DEPTH; l++) begin
                lq_older_st_unresolved[h][l] = |(lq_older_sq_q[h][l] & sq_unres_vec);
                lq_no_sq_ov[h][l]            = ((lq_older_sq_q[h][l] & cam_ov_q[h][l]) == '0);

                hit_any  = 1'b0;
                hit_full = 1'b0;
                hit_slot = 3'd0;
                for (int a = 0; a < SQ_DEPTH; a++) begin
                    s_slot = mod_sq_add(sq_head_q[h], a[2:0]);
                    if (lq_older_sq_q[h][l][s_slot] && cam_ov_q[h][l][s_slot]) begin
                        hit_any  = 1'b1;
                        hit_full = cam_full_q[h][l][s_slot];
                        hit_slot = s_slot;
                    end
                end
                lq_sq_fwd_full[h][l]    = hit_any && hit_full;
                lq_sq_fwd_partial[h][l] = hit_any && !hit_full;
                lq_sq_fwd_slot[h][l]    = hit_slot;

                // Cross-hart RVWMO coherence: stall L1D load issue if sibling hart has a
                // committed undrained store targeting the same 64-bit doubleword.
                xh_ov = 1'b0;
                for (int s = 0; s < SQ_DEPTH; s++) begin
                    if (sq_valid_q[other][s] && sq_committed_q[other][s] &&
                        sq_addr_valid_q[other][s] &&
                        (sq_pa_q[other][s][31:3] == lq_pa_q[h][l][31:3])) begin
                        xh_ov = 1'b1;
                    end
                end
                lq_xhart_comm_sq_ov[h][l] = xh_ov;
            end
        end
    end

    logic _unused_lsq_partial;
    assign _unused_lsq_partial = &{1'b0, lq_sq_fwd_partial[0], lq_sq_fwd_partial[1]};

    // ------------------------------------------------------------------------
    // 9. Load Execution Selection: Pipelined SQ Forward vs. L1D Issue vs. SQ Drain
    // ------------------------------------------------------------------------
    function automatic logic [63:0] extract_load_data(
        input logic [63:0] raw_dw,
        input logic [2:0]  byte_off,
        input logic [2:0]  f3,
        input logic        is_fp
    );
        logic [63:0] sh;
        sh = raw_dw >> {byte_off, 3'b000};
        case (f3)
            3'b000:  extract_load_data = {{56{sh[7]}},  sh[7:0]};
            3'b001:  extract_load_data = {{48{sh[15]}}, sh[15:0]};
            3'b010:  extract_load_data = is_fp ? {32'hFFFF_FFFF, sh[31:0]}
                                               : {{32{sh[31]}}, sh[31:0]};
            3'b011:  extract_load_data = sh[63:0];
            3'b100:  extract_load_data = {56'b0, sh[7:0]};
            3'b101:  extract_load_data = {48'b0, sh[15:0]};
            default: extract_load_data = sh[63:0];
        endcase
    endfunction

    // A. Stage 1 SQ-Forward Selection (Per-Hart Candidate + Round-Robin Arbiter)
    logic [1:0] fwd_cand_valid;
    logic [2:0] fwd_cand_idx [0:1];
    always_comb begin
        logic [2:0] l_slot;
        l_slot = 3'd0;
        for (int h = 0; h < 2; h++) begin
            fwd_cand_valid[h] = 1'b0;
            fwd_cand_idx[h]   = 3'd0;
            for (int a = 0; a < LQ_DEPTH; a++) begin
                if (a[3:0] < lq_count_q[h]) begin
                    l_slot = mod_lq_add(lq_head_q[h], a[2:0]);
                    if (!fwd_cand_valid[h] && !flush_hart[h] &&
                        lq_valid_q[h][l_slot] && lq_addr_valid_q[h][l_slot] &&
                        !lq_executed_q[h][l_slot] && !lq_issued_q[h][l_slot] &&
                        !lq_exc_valid_q[h][l_slot] && !lq_uncacheable_q[h][l_slot] &&
                        lq_sq_fwd_full[h][l_slot] &&
                        !lq_clr_mask[h][l_slot] && !agu_st_alias_older[h][l_slot] &&
                        !(fwd_pipe_valid_q && (fwd_pipe_hart_q == h[0]) && (fwd_pipe_lq_idx_q == l_slot))) begin
                        fwd_cand_valid[h] = 1'b1;
                        fwd_cand_idx[h]   = l_slot;
                    end
                end
            end
        end
    end

    wire       fwd_sel_hart    = (fwd_cand_valid == 2'b11) ? fwd_rr_q :
                                 (fwd_cand_valid == 2'b10) ? 1'b1 : 1'b0;
    wire       fwd_pipe_launch = |fwd_cand_valid;
    wire [2:0] fwd_sel_idx     = fwd_cand_idx[fwd_sel_hart];
    wire [2:0] fwd_sq_slot     = lq_sq_fwd_slot[fwd_sel_hart][fwd_sel_idx];

    // B. L1D Request Arbitration (Per-Hart Candidates + Fair Round-Robin)
    logic [1:0] sq_head_cache_drain_h;
    logic [1:0] sq_head_mmio_go_h;
    logic [1:0] lq_head_mmio_go_h;
    logic [1:0] ld_dcache_live_h;
    logic [2:0] ld_dcache_sel_idx_h [0:1];
    logic [31:0] ld_dcache_pa_h     [0:1];

    always_comb begin
        logic [2:0] sq_h, lq_h, l_slot;
        logic       sq_h_sqsh, lq_h_sqsh, h_br_mp;
        logic [5:0] rh_idx;

        l_slot = 3'd0;
        for (int h = 0; h < 2; h++) begin
            sq_h    = sq_head_q[h];
            lq_h    = lq_head_q[h];
            rh_idx  = rob_head_idx_h[h*6 +: 6];
            h_br_mp = br_mispred_fire && (br_resolve_hart == h[0]);

            sq_head_cache_drain_h[h] = !sq_draining_q && (sq_comm_pend_q[h] != 4'd0) &&
                                       sq_valid_q[h][sq_h] && sq_committed_q[h][sq_h] &&
                                       sq_addr_valid_q[h][sq_h] && !sq_uncacheable_q[h][sq_h] &&
                                       !sq_exc_valid_q[h][sq_h];

            sq_h_sqsh = h_br_mp && !sq_committed_q[h][sq_h] && ((sq_bmask_q[h][sq_h] & br_bit) != 4'b0000);
            lq_h_sqsh = h_br_mp && ((lq_bmask_q[h][lq_h] & br_bit) != 4'b0000);

            sq_head_mmio_go_h[h] = !flush_hart[h] && !sq_h_sqsh && !sq_draining_q &&
                                   (sq_comm_pend_q[h] == 4'd0) &&
                                   sq_valid_q[h][sq_h] && !sq_committed_q[h][sq_h] &&
                                   sq_addr_valid_q[h][sq_h] && sq_uncacheable_q[h][sq_h] &&
                                   !sq_exc_valid_q[h][sq_h] && !sq_rob_done_q[h][sq_h] &&
                                   rob_head_valid_h[h] && (sq_rob_idx_q[h][sq_h] == rh_idx);

            lq_head_mmio_go_h[h] = !flush_hart[h] && !lq_h_sqsh && !sq_draining_q &&
                                   (sq_comm_pend_q[h] == 4'd0) &&
                                   lq_valid_q[h][lq_h] && lq_addr_valid_q[h][lq_h] &&
                                   lq_uncacheable_q[h][lq_h] && !lq_executed_q[h][lq_h] &&
                                   !lq_issued_q[h][lq_h] && !lq_exc_valid_q[h][lq_h] &&
                                   rob_head_valid_h[h] && (lq_rob_idx_q[h][lq_h] == rh_idx);

            ld_dcache_live_h[h]    = 1'b0;
            ld_dcache_sel_idx_h[h] = 3'd0;
            ld_dcache_pa_h[h]      = 32'b0;
            for (int a = 0; a < LQ_DEPTH; a++) begin
                if (a[3:0] < lq_count_q[h]) begin
                    l_slot = mod_lq_add(lq_head_q[h], a[2:0]);
                    if (!ld_dcache_live_h[h] && !flush_hart[h] &&
                        lq_valid_q[h][l_slot] && lq_addr_valid_q[h][l_slot] &&
                        !lq_executed_q[h][l_slot] && !lq_issued_q[h][l_slot] &&
                        !lq_exc_valid_q[h][l_slot] && !lq_uncacheable_q[h][l_slot] &&
                        lq_no_sq_ov[h][l_slot] && !lq_xhart_comm_sq_ov[h][l_slot] &&
                        !(h_br_mp && ((lq_bmask_q[h][l_slot] & br_bit) != 4'b0000)) &&
                        !(fwd_pipe_valid_q && (fwd_pipe_hart_q == h[0]) && (fwd_pipe_lq_idx_q == l_slot))) begin
                        ld_dcache_live_h[h]    = 1'b1;
                        ld_dcache_sel_idx_h[h] = l_slot;
                        ld_dcache_pa_h[h]      = lq_pa_q[h][l_slot];
                    end
                end
            end
        end
    end

    wire       sq_drain_any   = |sq_head_cache_drain_h;
    wire       sq_drain_sel_h = (sq_head_cache_drain_h == 2'b11) ? drain_rr_q :
                                (sq_head_cache_drain_h == 2'b10) ? 1'b1 : 1'b0;
    wire       sq_mmio_any    = |sq_head_mmio_go_h;
    wire       sq_mmio_sel_h  = (sq_head_mmio_go_h == 2'b11) ? drain_rr_q :
                                (sq_head_mmio_go_h == 2'b10) ? 1'b1 : 1'b0;
    wire       lq_mmio_any    = |lq_head_mmio_go_h;
    wire       lq_mmio_sel_h  = (lq_head_mmio_go_h == 2'b11) ? ld_rr_q :
                                (lq_head_mmio_go_h == 2'b10) ? 1'b1 : 1'b0;
    wire       ld_cache_any   = |ld_dcache_live_h;
    wire       ld_cache_sel_h = (ld_dcache_live_h == 2'b11) ? ld_rr_q :
                                (ld_dcache_live_h == 2'b10) ? 1'b1 : 1'b0;

    wire       dcache_use_sq_req = sq_drain_any || sq_mmio_any;
    wire       sq_req_h          = sq_drain_any ? sq_drain_sel_h : sq_mmio_sel_h;
    wire [2:0] sq_req_slot       = sq_head_q[sq_req_h];
    wire [2:0] lq_mmio_slot      = lq_head_q[lq_mmio_sel_h];

    always_comb begin
        dcache_req_valid       = dcache_use_sq_req || lq_mmio_any || ld_cache_any;
        dcache_req_is_store    = dcache_use_sq_req;
        dcache_req_uncacheable = (!sq_drain_any && sq_mmio_any) ||
                                 (!dcache_use_sq_req && lq_mmio_any);
        dcache_req_addr        = dcache_use_sq_req ? sq_pa_q[sq_req_h][sq_req_slot] :
                                 lq_mmio_any       ? lq_pa_q[lq_mmio_sel_h][lq_mmio_slot] :
                                                     ld_dcache_pa_h[ld_cache_sel_h];
        dcache_req_pa_ppn      = dcache_req_addr[31:12];
        dcache_req_wstrb       = dcache_use_sq_req ? sq_mask_q[sq_req_h][sq_req_slot] : 8'h00;
        dcache_req_wdata       = dcache_use_sq_req ? sq_data_q[sq_req_h][sq_req_slot] : 64'b0;
        dcache_req_lq_idx      = dcache_use_sq_req ? {sq_req_h, sq_req_slot} :
                                 lq_mmio_any       ? {lq_mmio_sel_h, lq_mmio_slot} :
                                                     {ld_cache_sel_h, ld_dcache_sel_idx_h[ld_cache_sel_h]};
    end

    wire dcache_fire_cache_st = sq_drain_any && dcache_req_ready;
    wire dcache_fire_mmio_st  = !sq_drain_any && sq_mmio_any && dcache_req_ready;
    wire dcache_fire_mmio_ld  = !dcache_use_sq_req && lq_mmio_any && dcache_req_ready;
    wire dcache_fire_cache_ld = !dcache_use_sq_req && !lq_mmio_any && ld_cache_any && dcache_req_ready;

    // ------------------------------------------------------------------------
    // 10. Load Data Writeback Port (`ld_wb_*`) & ROB Completion Port (`rob_wb_*`)
    // ------------------------------------------------------------------------
    wire       resp_ld_hart   = dcache_resp_lq_idx[3];
    wire [2:0] resp_ld_slot   = dcache_resp_lq_idx[2:0];
    wire       resp_ld_in_rng = ({1'b0, resp_ld_slot} < LQ_DEPTH_U4);

    wire dcache_ld_resp_live = dcache_resp_valid && !dcache_resp_is_store && resp_ld_in_rng &&
                               !flush_hart[resp_ld_hart] &&
                               lq_valid_q[resp_ld_hart][resp_ld_slot] &&
                               lq_issued_q[resp_ld_hart][resp_ld_slot] &&
                               !(br_mispred_fire && (br_resolve_hart == resp_ld_hart) &&
                                 ((lq_bmask_q[resp_ld_hart][resp_ld_slot] & br_bit) != 4'b0000));

    wire dcache_ld_wb_go = dcache_ld_resp_live && !dcache_resp_bus_fault;
    wire fwd_pipe_sqsh   = br_mispred_fire && (br_resolve_hart == fwd_pipe_hart_q) &&
                           ((fwd_pipe_bmask_q & br_bit) != 4'b0000);
    wire fwd_pipe_live   = fwd_pipe_valid_q && !flush_hart[fwd_pipe_hart_q] && !fwd_pipe_sqsh &&
                           lq_valid_q[fwd_pipe_hart_q][fwd_pipe_lq_idx_q] &&
                           !lq_executed_q[fwd_pipe_hart_q][fwd_pipe_lq_idx_q];
    wire fwd_pipe_fire   = fwd_pipe_live && !dcache_ld_wb_go;

    wire [63:0] ld_wb_raw   = dcache_ld_wb_go ? dcache_resp_rdata                          : fwd_pipe_raw_data_q;
    wire [2:0]  ld_wb_boff  = dcache_ld_wb_go ? lq_pa_q[resp_ld_hart][resp_ld_slot][2:0]   : fwd_pipe_byte_off_q;
    wire [2:0]  ld_wb_f3    = dcache_ld_wb_go ? lq_funct3_q[resp_ld_hart][resp_ld_slot]    : fwd_pipe_funct3_q;
    wire        ld_wb_is_fp = dcache_ld_wb_go ? lq_rd_is_fp_q[resp_ld_hart][resp_ld_slot]  : fwd_pipe_rd_is_fp_q;

    always_comb begin
        ld_wb_valid    = dcache_ld_wb_go || fwd_pipe_fire;
        ld_wb_data     = ld_wb_valid
                         ? extract_load_data(ld_wb_raw, ld_wb_boff, ld_wb_f3, ld_wb_is_fp)
                         : 64'b0;
        ld_wb_prd      = dcache_ld_wb_go ? lq_prd_q[resp_ld_hart][resp_ld_slot]      :
                         fwd_pipe_fire   ? fwd_pipe_prd_q                            : 7'd0;
        ld_wb_rd_we    = dcache_ld_wb_go ? lq_rd_we_q[resp_ld_hart][resp_ld_slot]    :
                         fwd_pipe_fire   ? fwd_pipe_rd_we_q                          : 1'b0;
        ld_wb_rd_is_fp = dcache_ld_wb_go ? lq_rd_is_fp_q[resp_ld_hart][resp_ld_slot] :
                         fwd_pipe_fire   ? fwd_pipe_rd_is_fp_q                       : 1'b0;
        ld_wb_rob_idx  = dcache_ld_wb_go ? lq_rob_idx_q[resp_ld_hart][resp_ld_slot]  :
                         fwd_pipe_fire   ? fwd_pipe_rob_idx_q                        : 6'd0;
    end

    // Per-hart ROB-head uncacheable MMIO completion strobes
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            logic st_done, ld_done;
            st_done = sq_drain_complete && sq_drain_is_mmio_q && (sq_drain_hart_q == h[0]);
            ld_done = dcache_ld_resp_live && (resp_ld_hart == h[0]) && lq_uncacheable_q[h][resp_ld_slot];
            head_mmio_done_h[h]              = !flush_hart[h] && (st_done || ld_done);
            head_mmio_exc_valid_h[h]         = head_mmio_done_h[h] && dcache_resp_bus_fault;
            head_mmio_exc_cause_h[h*4 +: 4]  = st_done ? EXC_STORE_ACCESS : EXC_LOAD_ACCESS;
            head_mmio_exc_tval_h[h*32 +: 32] = !head_mmio_exc_valid_h[h] ? 32'b0 :
                                               st_done ? sq_pa_q[h][sq_head_q[h]] : lq_pa_q[h][resp_ld_slot];
        end
    end

    // ROB Completion Arbiter (Per-Hart Candidate + Round-Robin Across Harts)
    logic [1:0]  h_rob_wb_fire;
    logic [1:0]  h_rob_wb_is_st;
    logic [2:0]  h_rob_wb_slot  [0:1];
    logic [5:0]  h_rob_wb_idx   [0:1];
    logic [1:0]  h_rob_wb_exc;
    logic [3:0]  h_rob_wb_cause [0:1];
    logic [31:0] h_rob_wb_tval  [0:1];
    logic [1:0]  h_rob_wb_rpl;

    always_comb begin
        logic [2:0] l_slot;
        logic       l_safe_done, h_br_mp;
        logic       lq_any, sq_any, lq_sqsh, sq_sqsh, lq_live, sq_live;
        logic [2:0] lq_sel, sq_sel;

        l_slot      = 3'd0;
        l_safe_done = 1'b0;
        for (int h = 0; h < 2; h++) begin
            h_br_mp = br_mispred_fire && (br_resolve_hart == h[0]);
            lq_any  = 1'b0;
            lq_sel  = 3'd0;
            for (int a = 0; a < LQ_DEPTH; a++) begin
                if (a[3:0] < lq_count_q[h]) begin
                    l_slot      = mod_lq_add(lq_head_q[h], a[2:0]);
                    l_safe_done = lq_exc_valid_q[h][l_slot] ||
                                  lq_replay_q[h][l_slot]    ||
                                  (lq_executed_q[h][l_slot] && !lq_older_st_unresolved[h][l_slot]);
                    if (!lq_any && lq_valid_q[h][l_slot] && !lq_rob_done_q[h][l_slot] && l_safe_done) begin
                        lq_any = 1'b1;
                        lq_sel = l_slot;
                    end
                end
            end

            sq_any = 1'b0;
            sq_sel = 3'd0;
            for (int s = 0; s < SQ_DEPTH; s++) begin
                if (!sq_any && sq_valid_q[h][s] && !sq_rob_done_q[h][s] &&
                    (sq_exc_valid_q[h][s] || (sq_addr_valid_q[h][s] && !sq_uncacheable_q[h][s]))) begin
                    sq_any = 1'b1;
                    sq_sel = s[2:0];
                end
            end

            lq_sqsh = h_br_mp && ((lq_bmask_q[h][lq_sel] & br_bit) != 4'b0000);
            sq_sqsh = h_br_mp && !sq_committed_q[h][sq_sel] && ((sq_bmask_q[h][sq_sel] & br_bit) != 4'b0000);
            lq_live = !flush_hart[h] && lq_any && !lq_sqsh;
            sq_live = !flush_hart[h] && !lq_any && sq_any && !sq_sqsh;

            h_rob_wb_fire[h]  = lq_live || sq_live;
            h_rob_wb_is_st[h] = sq_live;
            h_rob_wb_slot[h]  = lq_any ? lq_sel : sq_sel;
            h_rob_wb_idx[h]   = lq_any ? lq_rob_idx_q[h][lq_sel] : sq_rob_idx_q[h][sq_sel];
            h_rob_wb_exc[h]   = h_rob_wb_fire[h] && (lq_any ? lq_exc_valid_q[h][lq_sel] : sq_exc_valid_q[h][sq_sel]);
            h_rob_wb_cause[h] = lq_any ? (lq_exc_valid_q[h][lq_sel] ? lq_exc_cause_q[h][lq_sel] : 4'd0)
                                       : (sq_exc_valid_q[h][sq_sel] ? sq_exc_cause_q[h][sq_sel] : 4'd0);
            h_rob_wb_tval[h]  = lq_any ? (lq_exc_valid_q[h][lq_sel] ? lq_exc_tval_q[h][lq_sel]  : 32'b0)
                                       : (sq_exc_valid_q[h][sq_sel] ? sq_exc_tval_q[h][sq_sel]  : 32'b0);
            h_rob_wb_rpl[h]   = lq_live && !lq_exc_valid_q[h][lq_sel] && lq_replay_q[h][lq_sel];
        end
    end

    wire       rob_wb_sel_hart  = (h_rob_wb_fire == 2'b11) ? rob_wb_rr_q :
                                  (h_rob_wb_fire == 2'b10) ? 1'b1 : 1'b0;
    wire       rob_wb_sel_fire  = |h_rob_wb_fire;
    wire       rob_wb_sel_is_st = h_rob_wb_is_st[rob_wb_sel_hart];
    wire [2:0] rob_wb_sel_idx   = h_rob_wb_slot[rob_wb_sel_hart];

    assign rob_wb_valid     = rob_wb_sel_fire;
    assign rob_wb_rob_idx   = rob_wb_sel_fire ? h_rob_wb_idx[rob_wb_sel_hart]   : 6'd0;
    assign rob_wb_exc_valid = rob_wb_sel_fire && h_rob_wb_exc[rob_wb_sel_hart];
    assign rob_wb_exc_cause = rob_wb_sel_fire ? h_rob_wb_cause[rob_wb_sel_hart] : 4'd0;
    assign rob_wb_exc_tval  = rob_wb_sel_fire ? h_rob_wb_tval[rob_wb_sel_hart]  : 32'b0;
    assign rob_wb_replay    = rob_wb_sel_fire && h_rob_wb_rpl[rob_wb_sel_hart];

    // ------------------------------------------------------------------------
    // 11. Sequential Control & Metadata Updates
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            sq_draining_q      <= 1'b0;
            sq_drain_hart_q    <= 1'b0;
            sq_drain_is_mmio_q <= 1'b0;
            fwd_pipe_valid_q   <= 1'b0;
            fwd_pipe_hart_q    <= 1'b0;
            fwd_pipe_lq_idx_q  <= 3'd0;
            fwd_pipe_bmask_q   <= 4'b0000;
            fwd_rr_q           <= 1'b0;
            drain_rr_q         <= 1'b0;
            ld_rr_q            <= 1'b0;
            rob_wb_rr_q        <= 1'b0;

            for (int h = 0; h < 2; h++) begin
                lq_head_q[h]        <= 3'd0;
                lq_tail_q[h]        <= 3'd0;
                lq_count_q[h]       <= 4'd0;
                lq_valid_q[h]       <= '0;
                lq_addr_valid_q[h]  <= '0;
                lq_executed_q[h]    <= '0;
                lq_issued_q[h]      <= '0;
                lq_rob_done_q[h]    <= '0;
                lq_replay_q[h]      <= '0;
                lq_uncacheable_q[h] <= '0;
                lq_exc_valid_q[h]   <= '0;

                sq_head_q[h]        <= 3'd0;
                sq_comm_q[h]        <= 3'd0;
                sq_tail_q[h]        <= 3'd0;
                sq_count_q[h]       <= 4'd0;
                sq_comm_pend_q[h]   <= 4'd0;
                sq_valid_q[h]       <= '0;
                sq_committed_q[h]   <= '0;
                sq_addr_valid_q[h]  <= '0;
                sq_rob_done_q[h]    <= '0;
                sq_uncacheable_q[h] <= '0;
                sq_exc_valid_q[h]   <= '0;

                for (int i = 0; i < LQ_DEPTH; i++) begin
                    lq_bmask_q[h][i]    <= 4'b0000;
                    lq_older_sq_q[h][i] <= '0;
                    cam_ov_q[h][i]      <= '0;
                    cam_full_q[h][i]    <= '0;
                end
                for (int i = 0; i < SQ_DEPTH; i++) sq_bmask_q[h][i] <= 4'b0000;
            end
        end else begin
            // --- A. Round-Robin Arbiter Toggles ---
            if (fwd_cand_valid == 2'b11) fwd_rr_q <= ~fwd_sel_hart;
            if ((dcache_fire_cache_st && (sq_head_cache_drain_h == 2'b11)) ||
                (dcache_fire_mmio_st  && (sq_head_mmio_go_h     == 2'b11))) begin
                drain_rr_q <= ~sq_req_h;
            end
            if ((dcache_fire_mmio_ld  && (lq_head_mmio_go_h == 2'b11)) ||
                (dcache_fire_cache_ld && (ld_dcache_live_h  == 2'b11))) begin
                ld_rr_q <= ~(dcache_fire_mmio_ld ? lq_mmio_sel_h : ld_cache_sel_h);
            end
            if (h_rob_wb_fire == 2'b11) rob_wb_rr_q <= ~rob_wb_sel_hart;

            // --- B. Shared L1D Store-Drain Lifecycle ---
            if (sq_drain_complete) begin
                sq_draining_q      <= 1'b0;
                sq_drain_is_mmio_q <= 1'b0;
            end else if (dcache_fire_cache_st || dcache_fire_mmio_st) begin
                sq_draining_q      <= 1'b1;
                sq_drain_hart_q    <= sq_req_h;
                sq_drain_is_mmio_q <= dcache_fire_mmio_st;
            end

            // --- C. Shared 1-Entry SQ-Forward Pipeline Register ---
            if (fwd_pipe_launch) begin
                fwd_pipe_valid_q  <= 1'b1;
                fwd_pipe_hart_q   <= fwd_sel_hart;
                fwd_pipe_lq_idx_q <= fwd_sel_idx;
                fwd_pipe_bmask_q  <= (br_clear_fire && (br_resolve_hart == fwd_sel_hart))
                                     ? (lq_bmask_q[fwd_sel_hart][fwd_sel_idx] & ~br_bit)
                                     :  lq_bmask_q[fwd_sel_hart][fwd_sel_idx];
            end else begin
                fwd_pipe_valid_q <= 1'b0;
            end

            // --- D. Per-Hart Bank State Updates ---
            for (int h = 0; h < 2; h++) begin
                logic                h_br_mp;
                logic                h_br_clr;
                logic                h_drain_done;
                logic                h_mmio_st_retire;
                logic [SQ_DEPTH-1:0] sq_surv_h;

                h_br_mp          = br_mispred_fire && (br_resolve_hart == h[0]);
                h_br_clr         = br_clear_fire   && (br_resolve_hart == h[0]);
                h_drain_done     = sq_drain_complete && (sq_drain_hart_q == h[0]);
                h_mmio_st_retire = h_drain_done && sq_drain_is_mmio_q &&
                                   !dcache_resp_bus_fault && !flush_hart[h] &&
                                   sq_valid_q[h][sq_head_q[h]] &&
                                   !(h_br_mp && sq_br_squash_mask[h][sq_head_q[h]]);
                sq_surv_h        = sq_valid_q[h] & ~sq_clr_mask[h];

                // Committed cacheable store drain retirement (always progresses even on flush_hart[h])
                if (h_drain_done && !sq_drain_is_mmio_q) begin
                    sq_valid_q[h][sq_head_q[h]]     <= 1'b0;
                    sq_committed_q[h][sq_head_q[h]] <= 1'b0;
                    sq_head_q[h]                    <= mod_sq_add(sq_head_q[h], 3'd1);
                end else if (h_mmio_st_retire) begin
                    sq_valid_q[h][sq_head_q[h]]     <= 1'b0;
                    sq_committed_q[h][sq_head_q[h]] <= 1'b0;
                    sq_rob_done_q[h][sq_head_q[h]]  <= 1'b1;
                    sq_head_q[h]                    <= mod_sq_add(sq_head_q[h], 3'd1);
                    sq_comm_q[h]                    <= mod_sq_add(sq_comm_q[h], 3'd1);
                end

                if (flush_hart[h]) begin
                    // Squash all LQ[h] & uncommitted SQ[h]; preserve committed SQ[h]
                    lq_head_q[h]        <= 3'd0;
                    lq_tail_q[h]        <= 3'd0;
                    lq_count_q[h]       <= 4'd0;
                    lq_valid_q[h]       <= '0;
                    lq_addr_valid_q[h]  <= '0;
                    lq_executed_q[h]    <= '0;
                    lq_issued_q[h]      <= '0;
                    lq_rob_done_q[h]    <= '0;
                    lq_replay_q[h]      <= '0;
                    lq_uncacheable_q[h] <= '0;
                    lq_exc_valid_q[h]   <= '0;
                    for (int l = 0; l < LQ_DEPTH; l++) begin
                        lq_older_sq_q[h][l] <= '0;
                        cam_ov_q[h][l]      <= '0;
                        cam_full_q[h][l]    <= '0;
                    end

                    sq_tail_q[h]      <= sq_comm_q[h];
                    sq_comm_pend_q[h] <= sq_comm_pend_q[h] - {3'b000, (h_drain_done && !sq_drain_is_mmio_q)};
                    sq_count_q[h]     <= sq_comm_pend_q[h] - {3'b000, (h_drain_done && !sq_drain_is_mmio_q)};
                    for (int s = 0; s < SQ_DEPTH; s++) begin
                        if (sq_valid_q[h][s] && !sq_committed_q[h][s]) begin
                            sq_valid_q[h][s]      <= 1'b0;
                            sq_addr_valid_q[h][s] <= 1'b0;
                            sq_rob_done_q[h][s]   <= 1'b0;
                            sq_exc_valid_q[h][s]  <= 1'b0;
                        end
                    end
                end else begin
                    // Commit retirement from ROB (for comm_hart == h)
                    for (int k = 0; k < 4; k++) begin
                        if (k[3:0] < act_comm_ld[h]) begin
                            lq_valid_q[h][mod_lq_add(lq_head_q[h], k[2:0])] <= 1'b0;
                        end
                        if (k[3:0] < act_comm_st[h]) begin
                            sq_committed_q[h][mod_sq_add(sq_comm_q[h], k[2:0])] <= 1'b1;
                        end
                    end
                    lq_head_q[h] <= mod_lq_add(lq_head_q[h], act_comm_ld[h][2:0]);
                    if (!h_mmio_st_retire) begin
                        sq_comm_q[h]      <= mod_sq_add(sq_comm_q[h], act_comm_st[h][2:0]);
                        sq_comm_pend_q[h] <= sq_comm_pend_q[h] + act_comm_st[h] -
                                             {3'b000, (h_drain_done && !sq_drain_is_mmio_q)};
                    end

                    // Maintain lq_older_sq_q & 6x6 CAM masks
                    for (int l = 0; l < LQ_DEPTH; l++) begin
                        if (lq_clr_mask[h][l]) begin
                            lq_older_sq_q[h][l] <= '0;
                            cam_ov_q[h][l]      <= '0;
                            cam_full_q[h][l]    <= '0;
                        end else begin
                            lq_older_sq_q[h][l] <= lq_older_sq_q[h][l] & ~sq_clr_mask[h];
                            cam_ov_q[h][l]      <= cam_ov_q[h][l]      & ~sq_cam_clr_mask[h];
                            cam_full_q[h][l]    <= cam_full_q[h][l]    & ~sq_cam_clr_mask[h];
                        end
                    end

                    // AGU resolution for hart h
                    if (agu_fire && (agu_hart == h[0])) begin
                        if (agu_is_store) begin
                            sq_addr_valid_q[h][agu_slot]  <= !agu_exc_valid;
                            sq_uncacheable_q[h][agu_slot] <= !agu_exc_valid && agu_uncache;
                            sq_exc_valid_q[h][agu_slot]   <= agu_exc_valid;
                            if (!agu_exc_valid && !sq_cam_clr_mask[h][agu_slot]) begin
                                for (int l = 0; l < LQ_DEPTH; l++) begin
                                    if (lq_valid_q[h][l] && lq_addr_valid_q[h][l] && !lq_clr_mask[h][l]) begin
                                        cam_ov_q[h][l][agu_slot]   <= agu_cmp_ov[l];
                                        cam_full_q[h][l][agu_slot] <= agu_cmp_full[l];
                                    end
                                end
                            end else begin
                                for (int l = 0; l < LQ_DEPTH; l++) begin
                                    cam_ov_q[h][l][agu_slot]   <= 1'b0;
                                    cam_full_q[h][l][agu_slot] <= 1'b0;
                                end
                            end
                        end else begin
                            lq_addr_valid_q[h][agu_slot]  <= !agu_exc_valid;
                            lq_uncacheable_q[h][agu_slot] <= !agu_exc_valid && agu_uncache;
                            lq_exc_valid_q[h][agu_slot]   <= agu_exc_valid;
                            if (!agu_exc_valid && !lq_clr_mask[h][agu_slot]) begin
                                for (int s = 0; s < SQ_DEPTH; s++) begin
                                    cam_ov_q[h][agu_slot][s]   <= sq_valid_q[h][s] && sq_addr_valid_q[h][s] &&
                                                                  !sq_cam_clr_mask[h][s] && agu_cmp_ov[s];
                                    cam_full_q[h][agu_slot][s] <= sq_valid_q[h][s] && sq_addr_valid_q[h][s] &&
                                                                  !sq_cam_clr_mask[h][s] && agu_cmp_full[s];
                                end
                            end else begin
                                cam_ov_q[h][agu_slot]   <= '0;
                                cam_full_q[h][agu_slot] <= '0;
                            end
                        end
                    end

                    // Replay trigger
                    for (int l = 0; l < LQ_DEPTH; l++) begin
                        if (ld_replay_trigger[h][l]) lq_replay_q[h][l] <= 1'b1;
                    end

                    // Pipelined SQ forward completion & L1D load issue/return
                    if (fwd_pipe_fire && (fwd_pipe_hart_q == h[0])) begin
                        lq_executed_q[h][fwd_pipe_lq_idx_q] <= 1'b1;
                    end
                    if (dcache_fire_mmio_ld && (lq_mmio_sel_h == h[0])) begin
                        lq_issued_q[h][lq_head_q[h]] <= 1'b1;
                    end else if (dcache_fire_cache_ld && (ld_cache_sel_h == h[0])) begin
                        lq_issued_q[h][ld_dcache_sel_idx_h[h]] <= 1'b1;
                    end
                    if (dcache_ld_resp_live && (resp_ld_hart == h[0])) begin
                        lq_issued_q[h][resp_ld_slot] <= 1'b0;
                        if (dcache_resp_bus_fault) begin
                            lq_exc_valid_q[h][resp_ld_slot] <= 1'b1;
                        end else begin
                            lq_executed_q[h][resp_ld_slot] <= 1'b1;
                        end
                    end

                    // ROB completion notification
                    if (rob_wb_sel_fire && (rob_wb_sel_hart == h[0])) begin
                        if (rob_wb_sel_is_st) sq_rob_done_q[h][rob_wb_sel_idx] <= 1'b1;
                        else                  lq_rob_done_q[h][rob_wb_sel_idx] <= 1'b1;
                    end

                    // Branch mispredict rollback vs normal dispatch/branch-clear for hart h
                    if (h_br_mp) begin
                        for (int l = 0; l < LQ_DEPTH; l++) begin
                            if (lq_br_squash_mask[h][l]) begin
                                lq_valid_q[h][l]      <= 1'b0;
                                lq_addr_valid_q[h][l] <= 1'b0;
                                lq_executed_q[h][l]   <= 1'b0;
                                lq_issued_q[h][l]     <= 1'b0;
                                lq_rob_done_q[h][l]   <= 1'b0;
                                lq_replay_q[h][l]     <= 1'b0;
                                lq_exc_valid_q[h][l]  <= 1'b0;
                            end
                        end
                        for (int s = 0; s < SQ_DEPTH; s++) begin
                            if (sq_br_squash_mask[h][s]) begin
                                sq_valid_q[h][s]      <= 1'b0;
                                sq_addr_valid_q[h][s] <= 1'b0;
                                sq_rob_done_q[h][s]   <= 1'b0;
                                sq_exc_valid_q[h][s]  <= 1'b0;
                            end
                        end
                        lq_count_q[h] <= lq_cnt_after_br[h];
                        lq_tail_q[h]  <= mod_lq_add(mod_lq_add(lq_head_q[h], act_comm_ld[h][2:0]), lq_cnt_after_br[h][2:0]);
                        sq_count_q[h] <= sq_cnt_after_br[h];
                        sq_tail_q[h]  <= mod_sq_add(
                                             sq_retire_h[h] ? mod_sq_add(sq_head_q[h], 3'd1) : sq_head_q[h],
                                             sq_cnt_after_br[h][2:0]
                                         );
                    end else begin
                        if (h_br_clr) begin
                            for (int l = 0; l < LQ_DEPTH; l++) lq_bmask_q[h][l] <= lq_bmask_q[h][l] & ~br_bit;
                            for (int s = 0; s < SQ_DEPTH; s++) sq_bmask_q[h][s] <= sq_bmask_q[h][s] & ~br_bit;
                        end

                        if (disp_hart == h[0]) begin
                            for (int k = 0; k < 2; k++) begin
                                if (disp_lq_en[k]) begin
                                    lq_valid_q[h][disp_lq_slot[k]]       <= 1'b1;
                                    lq_addr_valid_q[h][disp_lq_slot[k]]  <= 1'b0;
                                    lq_executed_q[h][disp_lq_slot[k]]    <= 1'b0;
                                    lq_issued_q[h][disp_lq_slot[k]]      <= 1'b0;
                                    lq_rob_done_q[h][disp_lq_slot[k]]    <= 1'b0;
                                    lq_replay_q[h][disp_lq_slot[k]]      <= 1'b0;
                                    lq_uncacheable_q[h][disp_lq_slot[k]] <= 1'b0;
                                    lq_exc_valid_q[h][disp_lq_slot[k]]   <= 1'b0;
                                    lq_bmask_q[h][disp_lq_slot[k]]       <= h_br_clr
                                                                            ? (disp_bmask[k*4 +: 4] & ~br_bit)
                                                                            :  disp_bmask[k*4 +: 4];
                                    lq_older_sq_q[h][disp_lq_slot[k]]    <= (k == 1 && disp_sq_en[0])
                                                                            ? (sq_surv_h | (SQ_DEPTH'(1) << disp_sq_slot[0]))
                                                                            :  sq_surv_h;
                                end
                                if (disp_sq_en[k]) begin
                                    sq_valid_q[h][disp_sq_slot[k]]       <= 1'b1;
                                    sq_committed_q[h][disp_sq_slot[k]]   <= 1'b0;
                                    sq_addr_valid_q[h][disp_sq_slot[k]]  <= 1'b0;
                                    sq_rob_done_q[h][disp_sq_slot[k]]    <= 1'b0;
                                    sq_uncacheable_q[h][disp_sq_slot[k]] <= 1'b0;
                                    sq_exc_valid_q[h][disp_sq_slot[k]]   <= 1'b0;
                                    sq_bmask_q[h][disp_sq_slot[k]]       <= h_br_clr
                                                                            ? (disp_bmask[k*4 +: 4] & ~br_bit)
                                                                            :  disp_bmask[k*4 +: 4];
                                end
                            end
                            lq_tail_q[h]  <= mod_lq_add(lq_tail_q[h], {1'b0, disp_lq_cnt});
                            sq_tail_q[h]  <= mod_sq_add(sq_tail_q[h], {1'b0, disp_sq_cnt});
                            lq_count_q[h] <= lq_count_q[h] + {2'b00, disp_lq_cnt} - act_comm_ld[h];
                            sq_count_q[h] <= sq_count_q[h] + {2'b00, disp_sq_cnt} - {3'b000, sq_retire_h[h]};
                        end else begin
                            lq_count_q[h] <= lq_count_q[h] - act_comm_ld[h];
                            sq_count_q[h] <= sq_count_q[h] - {3'b000, sq_retire_h[h]};
                        end
                    end
                end
            end
        end
    end

    // --- Unreset Bulk Payload Storage (Gated by valid_q / fwd_pipe_valid_q) ---
    always_ff @(posedge clk) begin
        if (!reset) begin
            for (int k = 0; k < 2; k++) begin
                if (disp_lq_en[k]) begin
                    lq_rob_idx_q[disp_hart][disp_lq_slot[k]]  <= disp_rob_idx[k*6 +: 6];
                    lq_prd_q[disp_hart][disp_lq_slot[k]]      <= disp_prd[k*7 +: 7];
                    lq_rd_we_q[disp_hart][disp_lq_slot[k]]    <= disp_rd_we[k];
                    lq_rd_is_fp_q[disp_hart][disp_lq_slot[k]] <= disp_rd_is_fp[k];
                    lq_funct3_q[disp_hart][disp_lq_slot[k]]   <= disp_funct3[k*3 +: 3];
                end
                if (disp_sq_en[k]) begin
                    sq_rob_idx_q[disp_hart][disp_sq_slot[k]]  <= disp_rob_idx[k*6 +: 6];
                    sq_size_q[disp_hart][disp_sq_slot[k]]     <= disp_funct3[k*3 +: 2];
                end
            end

            if (agu_fire) begin
                if (agu_is_store) begin
                    sq_pa_q[agu_hart][agu_slot]        <= agu_pa;
                    sq_mask_q[agu_hart][agu_slot]      <= agu_bmask8;
                    sq_data_q[agu_hart][agu_slot]      <= agu_st_aligned;
                    sq_exc_cause_q[agu_hart][agu_slot] <= agu_exc_cause;
                    sq_exc_tval_q[agu_hart][agu_slot]  <= agu_va;
                end else begin
                    lq_pa_q[agu_hart][agu_slot]        <= agu_pa;
                    lq_mask_q[agu_hart][agu_slot]      <= agu_bmask8;
                    lq_exc_cause_q[agu_hart][agu_slot] <= agu_exc_cause;
                    lq_exc_tval_q[agu_hart][agu_slot]  <= agu_va;
                end
            end

            if (dcache_ld_resp_live && dcache_resp_bus_fault) begin
                lq_exc_cause_q[resp_ld_hart][resp_ld_slot] <= EXC_LOAD_ACCESS;
                lq_exc_tval_q[resp_ld_hart][resp_ld_slot]  <= lq_pa_q[resp_ld_hart][resp_ld_slot];
            end

            if (fwd_pipe_launch) begin
                fwd_pipe_raw_data_q <= sq_data_q[fwd_sel_hart][fwd_sq_slot];
                fwd_pipe_byte_off_q <= lq_pa_q[fwd_sel_hart][fwd_sel_idx][2:0];
                fwd_pipe_funct3_q   <= lq_funct3_q[fwd_sel_hart][fwd_sel_idx];
                fwd_pipe_prd_q      <= lq_prd_q[fwd_sel_hart][fwd_sel_idx];
                fwd_pipe_rd_we_q    <= lq_rd_we_q[fwd_sel_hart][fwd_sel_idx];
                fwd_pipe_rd_is_fp_q <= lq_rd_is_fp_q[fwd_sel_hart][fwd_sel_idx];
                fwd_pipe_rob_idx_q  <= lq_rob_idx_q[fwd_sel_hart][fwd_sel_idx];
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic [1:0] f_prev_flush_h;
    logic [3:0] f_prev_sq_comm_pend [0:1];
    logic       f_prev_sq_drain_done;
    logic       f_prev_sq_drain_hart;
    logic       f_prev_reset;

    always @(posedge clk) begin
        f_past_valid         <= 1'b1;
        f_prev_reset         <= reset;
        f_prev_flush_h       <= flush_hart;
        f_prev_sq_comm_pend[0] <= sq_comm_pend_q[0];
        f_prev_sq_comm_pend[1] <= sq_comm_pend_q[1];
        f_prev_sq_drain_done <= sq_drain_complete;
        f_prev_sq_drain_hart <= sq_drain_hart_q;

        if (!f_past_valid) assume(reset == 1'b1);

        if (f_past_valid && !reset) begin
            // Legal protocol assumptions
            if (comm_st_cnt > 3'd0) begin
                assume(comm_st_cnt <= 3'd2);
                for (int k = 0; k < 2; k++) begin
                    if (k[2:0] < comm_st_cnt) begin
                        assume(sq_valid_q[comm_hart][mod_sq_add(sq_comm_q[comm_hart], k[2:0])]);
                        assume(sq_addr_valid_q[comm_hart][mod_sq_add(sq_comm_q[comm_hart], k[2:0])]);
                        assume(!sq_uncacheable_q[comm_hart][mod_sq_add(sq_comm_q[comm_hart], k[2:0])]);
                    end
                end
            end
            if (dcache_resp_valid && dcache_resp_is_store) assume(sq_draining_q);
            if (agu_valid) begin
                assume(agu_slot_in_rng);
                if (agu_is_store) assume(!sq_addr_valid_q[agu_hart][agu_slot] && !sq_exc_valid_q[agu_hart][agu_slot]);
                else              assume(!lq_addr_valid_q[agu_hart][agu_slot] && !lq_exc_valid_q[agu_hart][agu_slot]);
            end

            // Per-hart circular invariants & registered CAM equivalence
            for (int h = 0; h < 2; h++) begin
                assert(lq_count_q[h] <= LQ_DEPTH_U4);
                assert(sq_count_q[h] <= SQ_DEPTH_U4);
                assert(sq_comm_pend_q[h] <= sq_count_q[h]);
                assert(lq_head_q[h] < LQ_DEPTH_U3);
                assert(lq_tail_q[h] < LQ_DEPTH_U3);
                assert(sq_head_q[h] < SQ_DEPTH_U3);
                assert(sq_comm_q[h] < SQ_DEPTH_U3);
                assert(sq_tail_q[h] < SQ_DEPTH_U3);
                for (int a = 0; a < LQ_DEPTH; a++) begin
                    assert(lq_valid_q[h][mod_lq_add(lq_head_q[h], a[2:0])] == (a[3:0] < lq_count_q[h]));
                end
                for (int a = 0; a < SQ_DEPTH; a++) begin
                    assert(sq_valid_q[h][mod_sq_add(sq_head_q[h], a[2:0])] == (a[3:0] < sq_count_q[h]));
                    assert(sq_committed_q[h][mod_sq_add(sq_head_q[h], a[2:0])] == (a[3:0] < sq_comm_pend_q[h]));
                end
                for (int l = 0; l < LQ_DEPTH; l++) begin
                    assert((lq_older_sq_q[h][l] & ~sq_valid_q[h]) == '0);
                    assert(lq_no_sq_ov[h][l] == (!lq_sq_fwd_full[h][l] && !lq_sq_fwd_partial[h][l]));
                end

                // Committed stores strictly survive per-hart flush
                if (!f_prev_reset && f_prev_flush_h[h]) begin
                    assert(lq_count_q[h] == 4'd0);
                    assert(sq_count_q[h] == sq_comm_pend_q[h]);
                    if (!(f_prev_sq_drain_done && (f_prev_sq_drain_hart == h[0]))) begin
                        assert(sq_comm_pend_q[h] == f_prev_sq_comm_pend[h]);
                    end
                end
            end

            // Cross-hart coherence: cacheable L1D load never fires while sibling has overlapping committed SQ
            if (dcache_fire_cache_ld) begin
                assert(!lq_xhart_comm_sq_ov[ld_cache_sel_h][ld_dcache_sel_idx_h[ld_cache_sel_h]]);
                assert(!lq_sq_fwd_full[ld_cache_sel_h][ld_dcache_sel_idx_h[ld_cache_sel_h]]);
                assert(!lq_sq_fwd_partial[ld_cache_sel_h][ld_dcache_sel_idx_h[ld_cache_sel_h]]);
            end

            // ROB-head MMIO serialization
            if (dcache_req_valid && dcache_req_uncacheable) begin
                if (dcache_req_is_store) begin
                    assert(rob_head_valid_h[sq_req_h]);
                    assert(sq_comm_pend_q[sq_req_h] == 4'd0);
                end else begin
                    assert(rob_head_valid_h[lq_mmio_sel_h]);
                    assert(sq_comm_pend_q[lq_mmio_sel_h] == 4'd0);
                end
            end
        end
    end
`endif

endmodule
