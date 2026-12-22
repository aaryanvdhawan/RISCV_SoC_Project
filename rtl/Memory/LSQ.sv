`timescale 1ns/1ps
// ============================================================================
// LSQ.sv — 16-Entry Split Load-Store Queue (8-Entry LQ + 8-Entry SQ)
// ============================================================================
// Out-of-Order memory disambiguation, store-to-load forwarding, and ROB-gated
// store retirement unit for the 4-wide, 10-stage RV32IMFD core:
//   - 8-entry circular Load Queue (LQ) + 8-entry circular Store Queue (SQ)
//     allocated in program order at DISP (up to 2 memory ops/cycle).
//   - 3-pointer SQ (`sq_head_q`, `sq_comm_q`, `sq_tail_q` with wrap MSB)
//     preserving committed stores across traps and branch mispredicts while
//     providing exact modulo-16 age comparison against `lq_sq_tail_q`.
//   - Out-of-order AGU + natural alignment checks + external `u_dtlb` Sv32
//     translation (with `agu_ready` stall on D-TLB miss).
//   - 1-cycle physical-address store-to-load forwarding when the youngest
//     overlapping older SQ entry covers all load bytes; stalls on partial
//     overlap until the older store commits and drains to L1D.
//   - Speculative load execution ahead of unresolved older stores with
//     address-resolution disambiguation and ROB-head memory-order replay
//     (load holds ROB completion until all older stores resolve or trigger
//     replay, while still writing PRF/CDB immediately for zero-bubble wakeup).
//   - Strictly-once ROB-head-serialized uncacheable MMIO (`!PA[31]`).
// ============================================================================

module LSQ #(
    parameter int LQ_DEPTH = 8, // Power-of-2 Load Queue capacity (8 entries)
    parameter int SQ_DEPTH = 8  // Power-of-2 Store Queue capacity (8 entries)
) (
    input  logic         clk,                 // System clock
    input  logic         reset,               // Synchronous active-high reset
    input  logic         flush_all,           // Full pipeline flush (squashes LQ + uncommitted SQ only)

    // --- Branch Resolution & Speculative Squash (from EX) ---
    input  logic         br_resolve_valid,    // High when a checkpointed branch resolves
    input  logic         br_resolve_mispred,  // 1=squash matching LQ & uncommitted SQ entries, 0=clear bit
    input  logic [1:0]   br_resolve_ckpt_id,  // Resolving branch checkpoint ID [0..3]

    // --- 2-Wide Dispatch Allocation Interface (Stage 5: DISP; lane k at [k*W +: W]) ---
    input  logic [1:0]   disp_valid,          // Per-lane dispatch valid mask (lane 0 oldest)
    input  logic [1:0]   disp_is_store,       // 1=allocate SQ entry, 0=allocate LQ entry
    input  logic [11:0]  disp_rob_idx,        // 2 x 6-bit ROB indices
    input  logic [13:0]  disp_prd,            // 2 x 7-bit destination physical tags (loads)
    input  logic [1:0]   disp_rd_we,          // 2 x 1-bit destination write enables (loads)
    input  logic [1:0]   disp_rd_is_fp,       // 2 x 1-bit FP domain flags (FLW/FLD/FSW/FSD)
    input  logic [5:0]   disp_funct3,         // 2 x 3-bit memory funct3 (LB/LH/LW/FLD/LBU/LHU/SB/SH/SW/FSD)
    input  logic [7:0]   disp_bmask,          // 2 x 4-bit speculative branch checkpoint masks
    output logic         disp_ready,          // Registered-only ready (LQ free >= 2 && SQ free >= 2)
    output logic [5:0]   disp_lsq_idx,        // 2 x 3-bit assigned LQ or SQ slot index per lane

    // --- 1-Wide Out-of-Order AGU & Store-Data Issue Port (from IQ_MEM / RR) ---
    input  logic         agu_valid,           // High when an address-generation op arrives
    input  logic         agu_is_store,        // 1=SQ entry, 0=LQ entry
    input  logic [2:0]   agu_lsq_idx,         // Target LQ or SQ slot index [0..7]
    input  logic [31:0]  agu_base,            // Base virtual address (rs1)
    input  logic [31:0]  agu_imm,             // Sign-extended address offset
    input  logic [63:0]  agu_store_data,      // Store data (rs2; low 32b INT or 64b FP)
    output logic         agu_ready,           // Low during D-TLB miss stall; high on accept/fault/idle

    // --- External D-TLB & PTW Interface (Combinational Translation Lookup) ---
    output logic         dtlb_req_valid,      // High when querying u_dtlb for aligned AGU op
    output logic         dtlb_req_is_store,   // 1=store permission check, 0=load permission check
    output logic [31:0]  dtlb_req_va,         // 32-bit effective virtual address
    input  logic         dtlb_hit,            // 1 when u_dtlb translation is valid (or Bare mode)
    input  logic         dtlb_page_fault,     // 1 on Sv32 page/permission/A/D fault
    input  logic [19:0]  dtlb_pa_ppn,         // Translated 20-bit physical page number PA[31:12]
    input  logic         ptw_access_fault,    // 1 on Sv32 PTW access fault (PPN[21:20]!=0 or bus error)

    // --- L1D Cache Request / Response Interface (Compatible w/ Non-Blocking MSHRs) ---
    output logic         dcache_req_valid,       // High when issuing a load or store to L1D_Cache_64
    output logic         dcache_req_is_store,    // 1=store, 0=load
    output logic         dcache_req_uncacheable, // 1=uncacheable MMIO access (!PA[31])
    output logic [31:0]  dcache_req_addr,        // 32-bit physical address (virtual offset [11:0] == PA[11:0])
    output logic [19:0]  dcache_req_pa_ppn,      // Physical page number PA[31:12]
    output logic [7:0]   dcache_req_wstrb,       // 8-bit byte write strobe within 64-bit doubleword
    output logic [63:0]  dcache_req_wdata,       // 64-bit lane-aligned store data
    output logic [2:0]   dcache_req_lq_idx,      // LQ index tag for out-of-order load return
    input  logic         dcache_req_ready,       // High when L1D accepts the request this cycle

    input  logic         dcache_resp_valid,      // High when L1D returns a completed load or store
    input  logic         dcache_resp_is_store,   // 1=store completion, 0=load completion
    input  logic [2:0]   dcache_resp_lq_idx,     // Returning LQ index (when !dcache_resp_is_store)
    input  logic [63:0]  dcache_resp_rdata,      // Returning 64-bit doubleword data (loads)
    input  logic         dcache_resp_bus_fault,  // 1 on AXI4 SLVERR/DECERR bus fault

    // --- Load Data Writeback / CDB Wakeup Port (to PRF_INT, PRF_FP & IQs) ---
    output logic         ld_wb_valid,         // High when a load produces data (SQ forward or L1D return)
    output logic [63:0]  ld_wb_data,          // Extracted, sign/zero-extended or NaN-boxed load data
    output logic [6:0]   ld_wb_prd,           // Destination physical register tag
    output logic         ld_wb_rd_we,         // PRF write enable
    output logic         ld_wb_rd_is_fp,      // 1=PRF_FP, 0=PRF_INT
    output logic [5:0]   ld_wb_rob_idx,       // ROB index of returning load

    // --- ROB LSU Completion Port (to ROB.wb_lsu_*) ---
    output logic         rob_wb_valid,        // Marks ROB entry ready (safe load, clean store, fault, or replay)
    output logic [5:0]   rob_wb_rob_idx,      // Completing ROB index
    output logic         rob_wb_exc_valid,    // High on misaligned / page fault / access fault / MMIO bus fault
    output logic [3:0]   rob_wb_exc_cause,    // RISC-V load/store exception cause (4,5,6,7,13,15)
    output logic [31:0]  rob_wb_exc_tval,     // Faulting VA or PA
    output logic         rob_wb_replay,       // High when speculative load aliased an older store

    // --- ROB Head Inspection & Commit Retirement Handshake (Stage 10: CM) ---
    input  logic         rob_head_valid,      // High when ROB head is valid
    input  logic [5:0]   rob_head_idx,        // Current ROB head pointer (gates uncacheable MMIO)
    output logic         head_mmio_done,      // High when ROB-head serialized uncacheable MMIO completes
    output logic         head_mmio_exc_valid, // High if ROB-head MMIO encountered an AXI bus fault
    output logic [3:0]   head_mmio_exc_cause, // Cause 5 (load) or 7 (store) on MMIO bus fault
    output logic [31:0]  head_mmio_exc_tval,  // Faulting MMIO PA on bus fault
    input  logic [2:0]   comm_ld_cnt,         // Number of retiring loads [0..4] popped from LQ head
    input  logic [2:0]   comm_st_cnt,         // Number of retiring stores [0..4] advancing sq_comm_q

    // --- Occupancy Status ---
    output logic [3:0]   lq_count,            // Current valid LQ occupancy [0..8]
    output logic [3:0]   sq_count,            // Current valid SQ occupancy (committed + spec) [0..8]
    output logic [3:0]   sq_comm_pending,     // Committed stores awaiting L1D drain [0..8]
    output logic         lsq_empty            // High when both LQ and SQ are completely empty
);

    localparam int LQ_IDX_W = $clog2(LQ_DEPTH); // 3 bits
    localparam int SQ_IDX_W = $clog2(SQ_DEPTH); // 3 bits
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

    wire       br_mispred_fire = br_resolve_valid && br_resolve_mispred;
    wire       br_clear_fire   = br_resolve_valid && !br_resolve_mispred;
    wire [3:0] br_bit          = 4'b0001 << br_resolve_ckpt_id;

    // ------------------------------------------------------------------------
    // 1. Load Queue (LQ) Storage — Structure-of-Arrays (Yosys-Formal Safe)
    // ------------------------------------------------------------------------
    logic [3:0]  lq_head_q; // Wrap MSB [3] + slot index [2:0]
    logic [3:0]  lq_tail_q;

    logic [LQ_DEPTH-1:0] lq_valid_q;
    logic [LQ_DEPTH-1:0] lq_addr_valid_q;
    logic [LQ_DEPTH-1:0] lq_executed_q;     // Speculative or final load data already obtained
    logic [LQ_DEPTH-1:0] lq_issued_q;       // Waiting on L1D response
    logic [LQ_DEPTH-1:0] lq_rob_done_q;     // ROB already notified via rob_wb_valid
    logic [LQ_DEPTH-1:0] lq_replay_q;       // Older store alias violation detected
    logic [LQ_DEPTH-1:0] lq_uncacheable_q;
    logic [LQ_DEPTH-1:0] lq_exc_valid_q;

    logic [5:0]          lq_rob_idx_q   [0:LQ_DEPTH-1];
    logic [6:0]          lq_prd_q       [0:LQ_DEPTH-1];
    logic                lq_rd_we_q     [0:LQ_DEPTH-1];
    logic                lq_rd_is_fp_q  [0:LQ_DEPTH-1];
    logic [2:0]          lq_funct3_q    [0:LQ_DEPTH-1];
    logic [3:0]          lq_bmask_q     [0:LQ_DEPTH-1];
    logic [SQ_DEPTH-1:0] lq_older_sq_q  [0:LQ_DEPTH-1]; // Bit s=1 iff valid SQ slot s is strictly older than LQ slot l
    logic [SQ_DEPTH-1:0] cam_ov_q       [0:LQ_DEPTH-1]; // Registered PA[31:3] & byte-mask overlap matrix (l vs s)
    logic [SQ_DEPTH-1:0] cam_full_q     [0:LQ_DEPTH-1]; // Registered full-coverage forwarding matrix (l vs s)
    logic [31:0]         lq_pa_q        [0:LQ_DEPTH-1];
    logic [7:0]          lq_mask_q      [0:LQ_DEPTH-1];
    logic [3:0]          lq_exc_cause_q [0:LQ_DEPTH-1];
    logic [31:0]         lq_exc_tval_q  [0:LQ_DEPTH-1];

    // 1-Entry SQ-Forward Pipeline Stage (breaks CAM -> sq_data_q -> extract_load_data -> ld_wb_data)
    logic                fwd_pipe_valid_q;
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
    // 2. Store Queue (SQ) Storage — Structure-of-Arrays (Yosys-Formal Safe)
    // ------------------------------------------------------------------------
    logic [3:0]  sq_head_q; // Oldest undrained committed store
    logic [3:0]  sq_comm_q; // Boundary: committed (< sq_comm_q) vs speculative (>= sq_comm_q)
    logic [3:0]  sq_tail_q; // Next free slot for dispatch allocation

    logic [SQ_DEPTH-1:0] sq_valid_q;
    logic [SQ_DEPTH-1:0] sq_committed_q;
    logic [SQ_DEPTH-1:0] sq_addr_valid_q;
    logic [SQ_DEPTH-1:0] sq_rob_done_q;     // ROB already notified of store resolution/fault
    logic [SQ_DEPTH-1:0] sq_uncacheable_q;
    logic [SQ_DEPTH-1:0] sq_exc_valid_q;
    logic                sq_draining_q;     // A store is currently in flight in L1D_Cache_64
    logic                sq_drain_is_mmio_q;// In-flight store is ROB-head uncacheable MMIO

    logic [5:0]  sq_rob_idx_q   [0:SQ_DEPTH-1];
    logic [1:0]  sq_size_q      [0:SQ_DEPTH-1];
    logic [3:0]  sq_bmask_q     [0:SQ_DEPTH-1];
    logic [31:0] sq_pa_q        [0:SQ_DEPTH-1];
    logic [7:0]  sq_mask_q      [0:SQ_DEPTH-1];
    logic [63:0] sq_data_q      [0:SQ_DEPTH-1];
    logic [3:0]  sq_exc_cause_q [0:SQ_DEPTH-1];
    logic [31:0] sq_exc_tval_q  [0:SQ_DEPTH-1];

    // ------------------------------------------------------------------------
    // 3. Occupancy & Registered Dispatch Backpressure
    // ------------------------------------------------------------------------
    assign lq_count        = lq_tail_q - lq_head_q;
    assign sq_count        = sq_tail_q - sq_head_q;
    assign sq_comm_pending = sq_comm_q - sq_head_q;
    assign lsq_empty       = (lq_count == 4'd0) && (sq_count == 4'd0);
    assign disp_ready      = (lq_count <= LQ_ALLOC_TH) && (sq_count <= SQ_ALLOC_TH);

    // ------------------------------------------------------------------------
    // 4. 2-Wide Dispatch Slot Assignment (DISP)
    // ------------------------------------------------------------------------
    wire do_disp = (disp_valid != 2'b00) && disp_ready && !flush_all && !br_mispred_fire;

    logic [1:0] disp_lq_en;
    logic [1:0] disp_sq_en;
    logic [3:0] disp_lq_ptr   [0:1];
    logic [3:0] disp_sq_ptr   [0:1];
    logic [3:0] lq_tail_after_disp;
    logic [3:0] sq_tail_after_disp;

    always_comb begin
        logic [3:0] cur_lq;
        logic [3:0] cur_sq;

        cur_lq     = lq_tail_q;
        cur_sq     = sq_tail_q;
        disp_lq_en = 2'b00;
        disp_sq_en = 2'b00;
        disp_lsq_idx = 6'd0;

        for (int k = 0; k < 2; k++) begin
            disp_lq_ptr[k]   = cur_lq;
            disp_sq_ptr[k]   = cur_sq;
            if (disp_valid[k]) begin
                if (disp_is_store[k]) begin
                    disp_sq_en[k]         = do_disp;
                    disp_lsq_idx[k*3 +: 3]= cur_sq[SQ_IDX_W-1:0];
                    cur_sq                = cur_sq + 4'd1;
                end else begin
                    disp_lq_en[k]         = do_disp;
                    disp_lsq_idx[k*3 +: 3]= cur_lq[LQ_IDX_W-1:0];
                    cur_lq                = cur_lq + 4'd1;
                end
            end
        end
        lq_tail_after_disp = do_disp ? cur_lq : lq_tail_q;
        sq_tail_after_disp = do_disp ? cur_sq : sq_tail_q;
    end

    // ------------------------------------------------------------------------
    // 5. Out-of-Order AGU, Alignment Check, D-TLB Lookup & Store Byte Alignment
    // ------------------------------------------------------------------------
    wire       agu_entry_valid  = agu_is_store ? sq_valid_q[agu_lsq_idx] : lq_valid_q[agu_lsq_idx];
    wire [3:0] agu_entry_bmask  = agu_is_store ? sq_bmask_q[agu_lsq_idx] : lq_bmask_q[agu_lsq_idx];
    wire [1:0] agu_entry_size   = agu_is_store ? sq_size_q[agu_lsq_idx]  : lq_funct3_q[agu_lsq_idx][1:0];
    wire       agu_entry_sqsh   = br_mispred_fire && ((agu_entry_bmask & br_bit) != 4'b0000);
    wire       agu_active       = agu_valid && agu_entry_valid && !flush_all && !agu_entry_sqsh;

    wire [31:0] agu_va = agu_base + agu_imm;

    logic agu_misaligned;
    always_comb begin
        case (agu_entry_size)
            2'b00:   agu_misaligned = 1'b0;                    // Byte
            2'b01:   agu_misaligned = agu_va[0];               // Halfword
            2'b10:   agu_misaligned = (agu_va[1:0] != 2'b00);  // Word (LW/SW/FLW/FSW)
            2'b11:   agu_misaligned = (agu_va[2:0] != 3'b000); // Doubleword (FLD/FSD)
            default: agu_misaligned = 1'b0;
        endcase
    end

    assign dtlb_req_valid    = agu_active && !agu_misaligned;
    assign dtlb_req_is_store = agu_is_store;
    assign dtlb_req_va       = agu_va;

    wire agu_tlb_resolved = dtlb_hit || dtlb_page_fault || ptw_access_fault;
    assign agu_ready      = !agu_active || agu_misaligned || agu_tlb_resolved;

    wire       agu_fire       = agu_active && agu_ready;
    wire       agu_exc_valid  = agu_misaligned || dtlb_page_fault || ptw_access_fault;
    wire [3:0] agu_exc_cause  = agu_misaligned   ? (agu_is_store ? EXC_STORE_MISALIGN : EXC_LOAD_MISALIGN) :
                                dtlb_page_fault  ? (agu_is_store ? EXC_STORE_PAGE     : EXC_LOAD_PAGE)     :
                                                   (agu_is_store ? EXC_STORE_ACCESS   : EXC_LOAD_ACCESS);
    wire [31:0] agu_pa        = {dtlb_pa_ppn, agu_va[11:0]};
    wire        agu_uncache   = !dtlb_pa_ppn[19]; // Physical address < 0x8000_0000 => MMIO

    // Generate 8-bit byte mask and lane-aligned 64-bit store data within 64-bit doubleword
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
    // 6. Commit Clamping, Branch-Mispredict Rollback & Slot Clear Masks
    // ------------------------------------------------------------------------
    wire [2:0] sq_h_idx          = sq_head_q[SQ_IDX_W-1:0];
    wire [2:0] lq_h_idx          = lq_head_q[LQ_IDX_W-1:0];
    wire       sq_drain_complete = dcache_resp_valid && dcache_resp_is_store && sq_draining_q;

    wire [3:0] act_comm_ld = flush_all ? 4'd0 :
                             (({1'b0, comm_ld_cnt} > lq_count) ? lq_count : {1'b0, comm_ld_cnt});
    wire [3:0] spec_sq_cnt = sq_tail_q - sq_comm_q;
    wire [3:0] act_comm_st = flush_all ? 4'd0 :
                             (({1'b0, comm_st_cnt} > spec_sq_cnt) ? spec_sq_cnt : {1'b0, comm_st_cnt});

    // Compute contiguous branch-mispredict rollback tails for LQ and uncommitted SQ
    logic [3:0]          lq_tail_after_br;
    logic [3:0]          sq_tail_after_br;
    logic [LQ_DEPTH-1:0] lq_br_squash_mask;
    logic [SQ_DEPTH-1:0] sq_br_squash_mask;
    always_comb begin
        logic [2:0] slot;
        logic       hit_sqsh;

        slot              = 3'd0;
        lq_tail_after_br  = lq_head_q + act_comm_ld;
        lq_br_squash_mask = '0;
        sq_tail_after_br  = sq_comm_q + act_comm_st;
        sq_br_squash_mask = '0;
        hit_sqsh          = 1'b0;
        for (int a = 0; a < LQ_DEPTH; a++) begin
            if (a[3:0] < lq_count) begin
                slot = lq_head_q[LQ_IDX_W-1:0] + a[LQ_IDX_W-1:0];
                if (a[3:0] >= act_comm_ld) begin
                    if (!hit_sqsh && ((lq_bmask_q[slot] & br_bit) == 4'b0000)) begin
                        lq_tail_after_br = lq_head_q + a[3:0] + 4'd1;
                    end else begin
                        hit_sqsh                = 1'b1;
                        lq_br_squash_mask[slot] = 1'b1;
                    end
                end
            end
        end

        // Committed stores (sq_head_q .. sq_comm_q + act_comm_st - 1) are NEVER squashed
        sq_tail_after_br  = sq_comm_q + act_comm_st;
        sq_br_squash_mask = '0;
        hit_sqsh          = 1'b0;
        for (int a = 0; a < SQ_DEPTH; a++) begin
            if (a[3:0] < spec_sq_cnt) begin
                slot = sq_comm_q[SQ_IDX_W-1:0] + a[SQ_IDX_W-1:0];
                if (a[3:0] >= act_comm_st) begin
                    if (!hit_sqsh && ((sq_bmask_q[slot] & br_bit) == 4'b0000)) begin
                        sq_tail_after_br = sq_comm_q + a[3:0] + 4'd1;
                    end else begin
                        hit_sqsh                = 1'b1;
                        sq_br_squash_mask[slot] = 1'b1;
                    end
                end
            end
        end
    end

    // Exact masks of LQ and SQ slots invalidated or freshly allocated this cycle
    // (used to keep registered `lq_older_sq_q` and `cam_ov_q`/`cam_full_q` exact)
    wire sq_retire_h = sq_drain_complete && (
        !sq_drain_is_mmio_q ||
        (!dcache_resp_bus_fault && !flush_all && sq_valid_q[sq_h_idx] &&
         !(br_mispred_fire && sq_br_squash_mask[sq_h_idx]))
    );

    logic [LQ_DEPTH-1:0] lq_clr_mask;
    logic [SQ_DEPTH-1:0] sq_clr_mask;
    logic [SQ_DEPTH-1:0] sq_cam_clr_mask;
    always_comb begin
        lq_clr_mask = br_mispred_fire ? lq_br_squash_mask : '0;
        for (int k = 0; k < 4; k++) begin
            if (k[3:0] < act_comm_ld) begin
                lq_clr_mask[lq_head_q[LQ_IDX_W-1:0] + k[LQ_IDX_W-1:0]] = 1'b1;
            end
        end
        for (int k = 0; k < 2; k++) begin
            if (disp_lq_en[k]) begin
                lq_clr_mask[disp_lq_ptr[k][LQ_IDX_W-1:0]] = 1'b1;
            end
        end

        sq_clr_mask = br_mispred_fire ? sq_br_squash_mask : '0;
        if (sq_retire_h) begin
            sq_clr_mask[sq_h_idx] = 1'b1;
        end

        sq_cam_clr_mask = sq_clr_mask;
        for (int k = 0; k < 2; k++) begin
            if (disp_sq_en[k]) begin
                sq_cam_clr_mask[disp_sq_ptr[k][SQ_IDX_W-1:0]] = 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // 7. Shared 8-Wide AGU PA/Mask Comparator & Disambiguation Trigger
    // ------------------------------------------------------------------------
    // Computes PA[31:3] and byte-mask overlap once on `agu_fire` (8 comparators
    // instead of 64) to populate `cam_ov_q`/`cam_full_q` and `ld_replay_trigger`.
    logic [LQ_DEPTH-1:0] agu_cmp_ov;
    logic [LQ_DEPTH-1:0] agu_cmp_full;
    always_comb begin
        logic [28:0] peer_pa_dw;
        logic [7:0]  peer_mask;
        logic [7:0]  ov_m;
        logic [7:0]  ld_m;
        for (int idx = 0; idx < LQ_DEPTH; idx++) begin
            peer_pa_dw        = agu_is_store ? lq_pa_q[idx][31:3] : sq_pa_q[idx][31:3];
            peer_mask         = agu_is_store ? lq_mask_q[idx]     : sq_mask_q[idx];
            ov_m              = peer_mask & agu_bmask8;
            ld_m              = agu_is_store ? lq_mask_q[idx]     : agu_bmask8;
            agu_cmp_ov[idx]   = (peer_pa_dw == agu_pa[31:3]) && (ov_m != 8'h00);
            agu_cmp_full[idx] = agu_cmp_ov[idx] && (ov_m == ld_m);
        end
    end

    logic [LQ_DEPTH-1:0] agu_st_alias_older;
    logic [LQ_DEPTH-1:0] ld_replay_trigger;
    always_comb begin
        agu_st_alias_older = '0;
        ld_replay_trigger  = '0;
        if (agu_fire && agu_is_store && !agu_exc_valid) begin
            for (int l = 0; l < LQ_DEPTH; l++) begin
                if (lq_valid_q[l] && lq_addr_valid_q[l] && !lq_exc_valid_q[l] &&
                    lq_older_sq_q[l][agu_lsq_idx] && agu_cmp_ov[l]) begin
                    agu_st_alias_older[l] = 1'b1;
                    if (lq_executed_q[l] || (fwd_pipe_valid_q && (fwd_pipe_lq_idx_q == l[LQ_IDX_W-1:0]))) begin
                        ld_replay_trigger[l] = 1'b1;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 8. Registered-CAM Forwarding & Safe-Load Check (Per LQ Entry)
    // ------------------------------------------------------------------------
    // Timing Closure Architecture (100+ MHz Sky130):
    //   - `lq_older_st_unresolved[l]` and `lq_no_sq_ov[l]` are 2-level bitmask
    //     reductions on registered `lq_older_sq_q[l]` and `cam_ov_q[l]` (zero
    //     `sq_head_q` fanout or 29-bit PA compare in `rob_wb_*`/`dcache_req_*`).
    //   - Only SQ-forward selection scans `cam_ov_q`/`cam_full_q` in circular
    //     age order and latches into the 1-entry `fwd_pipe_*_q` stage ahead of
    //     `extract_load_data`, keeping L1D load returns 0-extra-cycle while
    //     closing all `reg-out` paths with >2.5 ns margin.
    logic [LQ_DEPTH-1:0] lq_older_st_unresolved;
    logic [LQ_DEPTH-1:0] lq_no_sq_ov;
    logic [LQ_DEPTH-1:0] lq_sq_fwd_full;
    logic [LQ_DEPTH-1:0] lq_sq_fwd_partial;
    logic [SQ_IDX_W-1:0] lq_sq_fwd_slot [0:LQ_DEPTH-1];
    logic [SQ_DEPTH-1:0] sq_unres_vec;

    always_comb begin
        logic [SQ_IDX_W-1:0] s_slot;
        logic                hit_any;
        logic                hit_full;
        logic [SQ_IDX_W-1:0] hit_slot;

        for (int s = 0; s < SQ_DEPTH; s++) begin
            sq_unres_vec[s] = sq_valid_q[s] && !sq_addr_valid_q[s];
        end

        s_slot = '0;
        for (int l = 0; l < LQ_DEPTH; l++) begin
            lq_older_st_unresolved[l] = |(lq_older_sq_q[l] & sq_unres_vec);
            lq_no_sq_ov[l]            = ((lq_older_sq_q[l] & cam_ov_q[l]) == '0);

            hit_any  = 1'b0;
            hit_full = 1'b0;
            hit_slot = '0;
            // Scan SQ slots oldest-to-youngest from sq_head_q using registered 1-bit flags
            for (int a = 0; a < SQ_DEPTH; a++) begin
                s_slot = sq_head_q[SQ_IDX_W-1:0] + a[SQ_IDX_W-1:0];
                if (lq_older_sq_q[l][s_slot] && cam_ov_q[l][s_slot]) begin
                    hit_any  = 1'b1;
                    hit_full = cam_full_q[l][s_slot];
                    hit_slot = s_slot;
                end
            end

            lq_sq_fwd_full[l]    = hit_any && hit_full;
            lq_sq_fwd_partial[l] = hit_any && !hit_full;
            lq_sq_fwd_slot[l]    = hit_slot;
        end
    end

    // ------------------------------------------------------------------------
    // 9. Load Execution Selection: Pipelined SQ Forward vs. L1D Issue vs. SQ Drain
    // ------------------------------------------------------------------------
    // Helper function: extract and sign/zero-extend or NaN-box load data from 64-bit DW
    function automatic logic [63:0] extract_load_data(
        input logic [63:0] raw_dw,
        input logic [2:0]  byte_off,
        input logic [2:0]  f3,
        input logic        is_fp
    );
        logic [63:0] sh;
        sh = raw_dw >> {byte_off, 3'b000};
        case (f3)
            3'b000:  extract_load_data = {{56{sh[7]}},  sh[7:0]};                            // LB
            3'b001:  extract_load_data = {{48{sh[15]}}, sh[15:0]};                           // LH
            3'b010:  extract_load_data = is_fp ? {32'hFFFF_FFFF, sh[31:0]}
                                               : {{32{sh[31]}}, sh[31:0]};                   // FLW / LW
            3'b011:  extract_load_data = sh[63:0];                                           // FLD
            3'b100:  extract_load_data = {56'b0, sh[7:0]};                                   // LBU
            3'b101:  extract_load_data = {48'b0, sh[15:0]};                                  // LHU
            default: extract_load_data = sh[63:0];
        endcase
    endfunction

    // A. Stage 1 SQ-Forward Selection (launches into `fwd_pipe_*_q` for next-cycle `ld_wb`)
    logic       fwd_sel_valid;
    logic [2:0] fwd_sel_idx;
    always_comb begin
        logic [2:0] l_slot;
        l_slot        = 3'd0;
        fwd_sel_valid = 1'b0;
        fwd_sel_idx   = 3'd0;

        for (int a = 0; a < LQ_DEPTH; a++) begin
            if (a[3:0] < lq_count) begin
                l_slot = lq_head_q[LQ_IDX_W-1:0] + a[LQ_IDX_W-1:0];
                if (!fwd_sel_valid && lq_valid_q[l_slot] &&
                    lq_addr_valid_q[l_slot] && !lq_executed_q[l_slot] &&
                    !lq_issued_q[l_slot] && !lq_exc_valid_q[l_slot] &&
                    !lq_uncacheable_q[l_slot] && lq_sq_fwd_full[l_slot] &&
                    !(fwd_pipe_valid_q && (fwd_pipe_lq_idx_q == l_slot))) begin
                    fwd_sel_valid = 1'b1;
                    fwd_sel_idx   = l_slot;
                end
            end
        end
    end

    wire [SQ_IDX_W-1:0] fwd_sq_slot     = lq_sq_fwd_slot[fwd_sel_idx];
    wire                fwd_pipe_launch = !flush_all && fwd_sel_valid &&
                                          !lq_clr_mask[fwd_sel_idx] &&
                                          !agu_st_alias_older[fwd_sel_idx];

    // B. L1D Request Arbitration:
    //    Priority 1: Committed cacheable store drain at sq_head_q
    //    Priority 2: ROB-head uncacheable MMIO store (after all older stores drained)
    //    Priority 3: ROB-head uncacheable MMIO load (after all older stores drained)
    //    Priority 4: Oldest ready cacheable load (no older overlapping store in SQ)
    wire sq_head_cache_drain = !sq_draining_q && (sq_head_q != sq_comm_q) &&
                               sq_valid_q[sq_h_idx] && sq_committed_q[sq_h_idx] &&
                               sq_addr_valid_q[sq_h_idx] && !sq_uncacheable_q[sq_h_idx] &&
                               !sq_exc_valid_q[sq_h_idx];

    wire sq_h_sqsh           = br_mispred_fire && !sq_committed_q[sq_h_idx] &&
                               ((sq_bmask_q[sq_h_idx] & br_bit) != 4'b0000);
    wire lq_h_sqsh           = br_mispred_fire && ((lq_bmask_q[lq_h_idx] & br_bit) != 4'b0000);

    wire sq_head_mmio_go     = !flush_all && !sq_h_sqsh && !sq_draining_q && (sq_head_q == sq_comm_q) &&
                               sq_valid_q[sq_h_idx] && !sq_committed_q[sq_h_idx] &&
                               sq_addr_valid_q[sq_h_idx] && sq_uncacheable_q[sq_h_idx] &&
                               !sq_exc_valid_q[sq_h_idx] && !sq_rob_done_q[sq_h_idx] &&
                               rob_head_valid && (sq_rob_idx_q[sq_h_idx] == rob_head_idx);

    wire lq_head_mmio_go     = !flush_all && !lq_h_sqsh && !sq_draining_q && (sq_head_q == sq_comm_q) &&
                               lq_valid_q[lq_h_idx] && lq_addr_valid_q[lq_h_idx] &&
                               lq_uncacheable_q[lq_h_idx] && !lq_executed_q[lq_h_idx] &&
                               !lq_issued_q[lq_h_idx] && !lq_exc_valid_q[lq_h_idx] &&
                               rob_head_valid && (lq_rob_idx_q[lq_h_idx] == rob_head_idx);

    logic                ld_dcache_sel_valid;
    logic [2:0]          ld_dcache_sel_idx;
    logic [LQ_DEPTH-1:0] ld_dcache_oh;
    logic [31:0]         ld_dcache_pa;
    logic [3:0]          ld_dcache_bmask;
    always_comb begin
        logic [2:0] l_slot;
        l_slot              = 3'd0;
        ld_dcache_sel_valid = 1'b0;
        ld_dcache_sel_idx   = 3'd0;
        ld_dcache_oh        = '0;

        for (int a = 0; a < LQ_DEPTH; a++) begin
            if (a[3:0] < lq_count) begin
                l_slot = lq_head_q[LQ_IDX_W-1:0] + a[LQ_IDX_W-1:0];
                if (!ld_dcache_sel_valid && lq_valid_q[l_slot] &&
                    lq_addr_valid_q[l_slot] && !lq_executed_q[l_slot] &&
                    !lq_issued_q[l_slot] && !lq_exc_valid_q[l_slot] &&
                    !lq_uncacheable_q[l_slot] && lq_no_sq_ov[l_slot] &&
                    !(fwd_pipe_valid_q && (fwd_pipe_lq_idx_q == l_slot))) begin
                    ld_dcache_sel_valid  = 1'b1;
                    ld_dcache_sel_idx    = l_slot;
                    ld_dcache_oh[l_slot] = 1'b1;
                end
            end
        end

        ld_dcache_pa    = 32'b0;
        ld_dcache_bmask = 4'b0000;
        for (int l = 0; l < LQ_DEPTH; l++) begin
            if (ld_dcache_oh[l]) begin
                ld_dcache_pa    |= lq_pa_q[l];
                ld_dcache_bmask |= lq_bmask_q[l];
            end
        end
    end

    wire ld_dcache_live = !flush_all && ld_dcache_sel_valid &&
                          !(br_mispred_fire && ((ld_dcache_bmask & br_bit) != 4'b0000));

    wire dcache_use_sq_req = sq_head_cache_drain || sq_head_mmio_go;

    always_comb begin
        dcache_req_valid       = dcache_use_sq_req || lq_head_mmio_go || ld_dcache_live;
        dcache_req_is_store    = dcache_use_sq_req;
        dcache_req_uncacheable = (!sq_head_cache_drain && sq_head_mmio_go) ||
                                 (!dcache_use_sq_req && lq_head_mmio_go);
        dcache_req_addr        = dcache_use_sq_req ? sq_pa_q[sq_h_idx] :
                                 lq_head_mmio_go   ? lq_pa_q[lq_h_idx] :
                                                     ld_dcache_pa;
        dcache_req_pa_ppn      = dcache_req_addr[31:12];
        dcache_req_wstrb       = dcache_use_sq_req ? sq_mask_q[sq_h_idx] : 8'h00;
        dcache_req_wdata       = dcache_use_sq_req ? sq_data_q[sq_h_idx] : 64'b0;
        dcache_req_lq_idx      = lq_head_mmio_go   ? lq_h_idx : ld_dcache_sel_idx;
    end

    wire dcache_fire_cache_st = sq_head_cache_drain && dcache_req_ready;
    wire dcache_fire_mmio_st  = !sq_head_cache_drain && sq_head_mmio_go && dcache_req_ready;
    wire dcache_fire_mmio_ld  = !dcache_use_sq_req && lq_head_mmio_go && dcache_req_ready;
    wire dcache_fire_cache_ld = !dcache_use_sq_req && !lq_head_mmio_go && ld_dcache_live && dcache_req_ready;

    // ------------------------------------------------------------------------
    // 10. Load Data Writeback Port (`ld_wb_*`) & ROB Completion Port (`rob_wb_*`)
    // ------------------------------------------------------------------------
    wire dcache_ld_resp_live = dcache_resp_valid && !dcache_resp_is_store && !flush_all &&
                               lq_valid_q[dcache_resp_lq_idx] && lq_issued_q[dcache_resp_lq_idx] &&
                               !(br_mispred_fire && ((lq_bmask_q[dcache_resp_lq_idx] & br_bit) != 4'b0000));

    wire dcache_ld_wb_go = dcache_ld_resp_live && !dcache_resp_bus_fault;
    wire fwd_pipe_sqsh   = br_mispred_fire && ((fwd_pipe_bmask_q & br_bit) != 4'b0000);
    wire fwd_pipe_live   = fwd_pipe_valid_q && !flush_all && !fwd_pipe_sqsh &&
                           lq_valid_q[fwd_pipe_lq_idx_q] && !lq_executed_q[fwd_pipe_lq_idx_q];
    wire fwd_pipe_fire   = fwd_pipe_live && !dcache_ld_wb_go;

    wire [63:0] ld_wb_raw   = dcache_ld_wb_go ? dcache_resp_rdata                 : fwd_pipe_raw_data_q;
    wire [2:0]  ld_wb_boff  = dcache_ld_wb_go ? lq_pa_q[dcache_resp_lq_idx][2:0]  : fwd_pipe_byte_off_q;
    wire [2:0]  ld_wb_f3    = dcache_ld_wb_go ? lq_funct3_q[dcache_resp_lq_idx]   : fwd_pipe_funct3_q;
    wire        ld_wb_is_fp = dcache_ld_wb_go ? lq_rd_is_fp_q[dcache_resp_lq_idx] : fwd_pipe_rd_is_fp_q;

    always_comb begin
        ld_wb_valid    = dcache_ld_wb_go || fwd_pipe_fire;
        ld_wb_data     = ld_wb_valid
                         ? extract_load_data(ld_wb_raw, ld_wb_boff, ld_wb_f3, ld_wb_is_fp)
                         : 64'b0;
        ld_wb_prd      = dcache_ld_wb_go ? lq_prd_q[dcache_resp_lq_idx]      :
                         fwd_pipe_fire   ? fwd_pipe_prd_q                    : 7'd0;
        ld_wb_rd_we    = dcache_ld_wb_go ? lq_rd_we_q[dcache_resp_lq_idx]    :
                         fwd_pipe_fire   ? fwd_pipe_rd_we_q                  : 1'b0;
        ld_wb_rd_is_fp = dcache_ld_wb_go ? lq_rd_is_fp_q[dcache_resp_lq_idx] :
                         fwd_pipe_fire   ? fwd_pipe_rd_is_fp_q               : 1'b0;
        ld_wb_rob_idx  = dcache_ld_wb_go ? lq_rob_idx_q[dcache_resp_lq_idx]  :
                         fwd_pipe_fire   ? fwd_pipe_rob_idx_q                : 6'd0;
    end

    // ROB-head uncacheable MMIO completion strobe (load or store)
    wire mmio_st_resp_done = dcache_resp_valid && dcache_resp_is_store && sq_draining_q && sq_drain_is_mmio_q;
    wire mmio_ld_resp_done = dcache_ld_resp_live && lq_uncacheable_q[dcache_resp_lq_idx];

    assign head_mmio_done      = !flush_all && (mmio_st_resp_done || mmio_ld_resp_done);
    assign head_mmio_exc_valid = head_mmio_done && dcache_resp_bus_fault;
    assign head_mmio_exc_cause = mmio_st_resp_done ? EXC_STORE_ACCESS : EXC_LOAD_ACCESS;
    assign head_mmio_exc_tval  = !head_mmio_exc_valid ? 32'b0 :
                                 mmio_st_resp_done    ? sq_pa_q[sq_h_idx] : lq_pa_q[dcache_resp_lq_idx];

    // ROB Completion Arbiter: parallel LQ (oldest-first) & SQ (fixed-index) selection
    // with balanced 1-hot OR-reduction muxes and post-selection flush/branch-squash gate.
    logic       rob_wb_sel_is_st;
    logic [2:0] rob_wb_sel_idx;
    logic       rob_wb_sel_fire;

    always_comb begin
        logic [2:0]          l_slot;
        logic                l_safe_done;
        logic                lq_rob_any;
        logic [2:0]          lq_rob_idx_sel;
        logic [LQ_DEPTH-1:0] lq_rob_oh;
        logic                sq_rob_any;
        logic [2:0]          sq_rob_idx_sel;
        logic [SQ_DEPTH-1:0] sq_rob_oh;

        logic [5:0]          lq_o_rob,  sq_o_rob;
        logic                lq_o_exc,  sq_o_exc;
        logic [3:0]          lq_o_cau,  sq_o_cau;
        logic [31:0]         lq_o_tval, sq_o_tval;
        logic                lq_o_rpl;
        logic [3:0]          lq_o_bmask, sq_o_bmask;
        logic                sq_o_comm;
        logic                lq_o_sqsh, sq_o_sqsh;
        logic                lq_rob_live, sq_rob_live;

        l_slot         = 3'd0;
        l_safe_done    = 1'b0;
        lq_rob_any     = 1'b0;
        lq_rob_idx_sel = 3'd0;
        lq_rob_oh      = '0;
        for (int a = 0; a < LQ_DEPTH; a++) begin
            if (a[3:0] < lq_count) begin
                l_slot      = lq_head_q[LQ_IDX_W-1:0] + a[LQ_IDX_W-1:0];
                l_safe_done = lq_exc_valid_q[l_slot] ||
                              lq_replay_q[l_slot]    ||
                              (lq_executed_q[l_slot] && !lq_older_st_unresolved[l_slot]);
                if (!lq_rob_any && lq_valid_q[l_slot] && !lq_rob_done_q[l_slot] && l_safe_done) begin
                    lq_rob_any        = 1'b1;
                    lq_rob_idx_sel    = l_slot;
                    lq_rob_oh[l_slot] = 1'b1;
                end
            end
        end

        sq_rob_any     = 1'b0;
        sq_rob_idx_sel = 3'd0;
        sq_rob_oh      = '0;
        for (int s = 0; s < SQ_DEPTH; s++) begin
            if (!sq_rob_any && sq_valid_q[s] && !sq_rob_done_q[s] &&
                (sq_exc_valid_q[s] || (sq_addr_valid_q[s] && !sq_uncacheable_q[s]))) begin
                sq_rob_any     = 1'b1;
                sq_rob_idx_sel = s[SQ_IDX_W-1:0];
                sq_rob_oh[s]   = 1'b1;
            end
        end

        lq_o_rob   = 6'd0;  lq_o_exc   = 1'b0; lq_o_cau   = 4'd0;
        lq_o_tval  = 32'b0; lq_o_rpl   = 1'b0; lq_o_bmask = 4'b0000;
        for (int l = 0; l < LQ_DEPTH; l++) begin
            if (lq_rob_oh[l]) begin
                lq_o_rob   |= lq_rob_idx_q[l];
                lq_o_exc   |= lq_exc_valid_q[l];
                lq_o_cau   |= lq_exc_cause_q[l];
                lq_o_tval  |= lq_exc_tval_q[l];
                lq_o_rpl   |= lq_replay_q[l];
                lq_o_bmask |= lq_bmask_q[l];
            end
        end

        sq_o_rob   = 6'd0;  sq_o_exc   = 1'b0; sq_o_cau   = 4'd0;
        sq_o_tval  = 32'b0; sq_o_bmask = 4'b0000; sq_o_comm = 1'b0;
        for (int s = 0; s < SQ_DEPTH; s++) begin
            if (sq_rob_oh[s]) begin
                sq_o_rob   |= sq_rob_idx_q[s];
                sq_o_exc   |= sq_exc_valid_q[s];
                sq_o_cau   |= sq_exc_cause_q[s];
                sq_o_tval  |= sq_exc_tval_q[s];
                sq_o_bmask |= sq_bmask_q[s];
                sq_o_comm  |= sq_committed_q[s];
            end
        end

        lq_o_sqsh        = br_mispred_fire && ((lq_o_bmask & br_bit) != 4'b0000);
        sq_o_sqsh        = br_mispred_fire && !sq_o_comm && ((sq_o_bmask & br_bit) != 4'b0000);
        lq_rob_live      = !flush_all && lq_rob_any && !lq_o_sqsh;
        sq_rob_live      = !flush_all && !lq_rob_any && sq_rob_any && !sq_o_sqsh;

        rob_wb_sel_fire  = lq_rob_live || sq_rob_live;
        rob_wb_sel_is_st = sq_rob_live;
        rob_wb_sel_idx   = lq_rob_any ? lq_rob_idx_sel : sq_rob_idx_sel;

        rob_wb_valid     = rob_wb_sel_fire;
        rob_wb_rob_idx   = lq_rob_any ? lq_o_rob : sq_o_rob;
        rob_wb_exc_valid = rob_wb_sel_fire && (lq_rob_any ? lq_o_exc : sq_o_exc);
        rob_wb_exc_cause = lq_rob_any ? (lq_o_exc ? lq_o_cau  : 4'd0)  : (sq_o_exc ? sq_o_cau  : 4'd0);
        rob_wb_exc_tval  = lq_rob_any ? (lq_o_exc ? lq_o_tval : 32'b0) : (sq_o_exc ? sq_o_tval : 32'b0);
        rob_wb_replay    = lq_rob_live && !lq_o_exc && lq_o_rpl;
    end

    wire [SQ_DEPTH-1:0] sq_surv_disp = sq_valid_q & ~sq_clr_mask;

    // ------------------------------------------------------------------------
    // 11. Sequential Control & Metadata Updates
    // ------------------------------------------------------------------------

    always_ff @(posedge clk) begin
        if (reset) begin
            lq_head_q          <= 4'd0;
            lq_tail_q          <= 4'd0;
            lq_valid_q         <= '0;
            lq_addr_valid_q    <= '0;
            lq_executed_q      <= '0;
            lq_issued_q        <= '0;
            lq_rob_done_q      <= '0;
            lq_replay_q        <= '0;
            lq_uncacheable_q   <= '0;
            lq_exc_valid_q     <= '0;

            sq_head_q          <= 4'd0;
            sq_comm_q          <= 4'd0;
            sq_tail_q          <= 4'd0;
            sq_valid_q         <= '0;
            sq_committed_q     <= '0;
            sq_addr_valid_q    <= '0;
            sq_rob_done_q      <= '0;
            sq_uncacheable_q   <= '0;
            sq_exc_valid_q     <= '0;
            sq_draining_q      <= 1'b0;
            sq_drain_is_mmio_q <= 1'b0;

            fwd_pipe_valid_q   <= 1'b0;
            fwd_pipe_lq_idx_q  <= 3'd0;
            fwd_pipe_bmask_q   <= 4'b0000;

            for (int i = 0; i < LQ_DEPTH; i++) begin
                lq_bmask_q[i]    <= 4'b0000;
                lq_older_sq_q[i] <= '0;
                cam_ov_q[i]      <= '0;
                cam_full_q[i]    <= '0;
            end
            for (int i = 0; i < SQ_DEPTH; i++) sq_bmask_q[i] <= 4'b0000;
        end else begin
            // --- A. Committed Store Drain Completion (Always Progresses Even During Flush) ---
            if (sq_drain_complete) begin
                sq_draining_q      <= 1'b0;
                sq_drain_is_mmio_q <= 1'b0;
                if (!sq_drain_is_mmio_q) begin
                    sq_valid_q[sq_h_idx]     <= 1'b0;
                    sq_committed_q[sq_h_idx] <= 1'b0;
                    sq_head_q                <= sq_head_q + 4'd1;
                end else if (!dcache_resp_bus_fault && !flush_all && sq_valid_q[sq_h_idx] &&
                             !(br_mispred_fire && sq_br_squash_mask[sq_h_idx])) begin
                    // Uncacheable MMIO store completed cleanly at ROB head; retire immediately
                    sq_valid_q[sq_h_idx]     <= 1'b0;
                    sq_committed_q[sq_h_idx] <= 1'b0;
                    sq_rob_done_q[sq_h_idx]  <= 1'b1;
                    sq_head_q                <= sq_head_q + 4'd1;
                    sq_comm_q                <= sq_comm_q + 4'd1;
                end
            end else if (dcache_fire_cache_st || dcache_fire_mmio_st) begin
                sq_draining_q      <= 1'b1;
                sq_drain_is_mmio_q <= dcache_fire_mmio_st;
            end

            // --- B. Full Pipeline Flush (Squash All LQ & Uncommitted SQ; Keep Committed SQ) ---
            if (flush_all) begin
                lq_head_q        <= 4'd0;
                lq_tail_q        <= 4'd0;
                lq_valid_q       <= '0;
                lq_addr_valid_q  <= '0;
                lq_executed_q    <= '0;
                lq_issued_q      <= '0;
                lq_rob_done_q    <= '0;
                lq_replay_q      <= '0;
                lq_uncacheable_q <= '0;
                lq_exc_valid_q   <= '0;
                fwd_pipe_valid_q <= 1'b0;
                for (int l = 0; l < LQ_DEPTH; l++) begin
                    lq_older_sq_q[l] <= '0;
                    cam_ov_q[l]      <= '0;
                    cam_full_q[l]    <= '0;
                end

                // Roll back SQ tail to sq_comm_q and invalidate only uncommitted SQ entries
                sq_tail_q <= sq_comm_q;
                for (int s = 0; s < SQ_DEPTH; s++) begin
                    if (sq_valid_q[s] && !sq_committed_q[s]) begin
                        sq_valid_q[s]      <= 1'b0;
                        sq_addr_valid_q[s] <= 1'b0;
                        sq_rob_done_q[s]   <= 1'b0;
                        sq_exc_valid_q[s]  <= 1'b0;
                    end
                end
            end else begin
                // --- C. Commit Retirement from ROB (LQ Pop & SQ Commit Mark) ---
                for (int k = 0; k < 4; k++) begin
                    if (k[3:0] < act_comm_ld) begin
                        lq_valid_q[lq_head_q[LQ_IDX_W-1:0] + k[LQ_IDX_W-1:0]] <= 1'b0;
                    end
                    if (k[3:0] < act_comm_st) begin
                        sq_committed_q[sq_comm_q[SQ_IDX_W-1:0] + k[SQ_IDX_W-1:0]] <= 1'b1;
                    end
                end
                lq_head_q <= lq_head_q + act_comm_ld;
                if (!(sq_drain_complete && sq_drain_is_mmio_q && !dcache_resp_bus_fault &&
                      sq_valid_q[sq_h_idx] && !(br_mispred_fire && sq_br_squash_mask[sq_h_idx]))) begin
                    sq_comm_q <= sq_comm_q + act_comm_st;
                end

                // --- D. AGU, D-TLB Resolution & Registered 8x8 CAM Updates ---
                for (int l = 0; l < LQ_DEPTH; l++) begin
                    if (lq_clr_mask[l]) begin
                        lq_older_sq_q[l] <= '0;
                        cam_ov_q[l]      <= '0;
                        cam_full_q[l]    <= '0;
                    end else begin
                        lq_older_sq_q[l] <= lq_older_sq_q[l] & ~sq_clr_mask;
                        cam_ov_q[l]      <= cam_ov_q[l]      & ~sq_cam_clr_mask;
                        cam_full_q[l]    <= cam_full_q[l]    & ~sq_cam_clr_mask;
                    end
                end

                if (agu_fire) begin
                    if (agu_is_store) begin
                        sq_addr_valid_q[agu_lsq_idx]  <= !agu_exc_valid;
                        sq_uncacheable_q[agu_lsq_idx] <= !agu_exc_valid && agu_uncache;
                        sq_exc_valid_q[agu_lsq_idx]   <= agu_exc_valid;
                        if (!agu_exc_valid && !sq_cam_clr_mask[agu_lsq_idx]) begin
                            for (int l = 0; l < LQ_DEPTH; l++) begin
                                if (lq_valid_q[l] && lq_addr_valid_q[l] && !lq_clr_mask[l]) begin
                                    cam_ov_q[l][agu_lsq_idx]   <= agu_cmp_ov[l];
                                    cam_full_q[l][agu_lsq_idx] <= agu_cmp_full[l];
                                end
                            end
                        end else begin
                            for (int l = 0; l < LQ_DEPTH; l++) begin
                                cam_ov_q[l][agu_lsq_idx]   <= 1'b0;
                                cam_full_q[l][agu_lsq_idx] <= 1'b0;
                            end
                        end
                    end else begin
                        lq_addr_valid_q[agu_lsq_idx]  <= !agu_exc_valid;
                        lq_uncacheable_q[agu_lsq_idx] <= !agu_exc_valid && agu_uncache;
                        lq_exc_valid_q[agu_lsq_idx]   <= agu_exc_valid;
                        if (!agu_exc_valid && !lq_clr_mask[agu_lsq_idx]) begin
                            for (int s = 0; s < SQ_DEPTH; s++) begin
                                cam_ov_q[agu_lsq_idx][s]   <= sq_valid_q[s] && sq_addr_valid_q[s] &&
                                                              !sq_cam_clr_mask[s] && agu_cmp_ov[s];
                                cam_full_q[agu_lsq_idx][s] <= sq_valid_q[s] && sq_addr_valid_q[s] &&
                                                              !sq_cam_clr_mask[s] && agu_cmp_full[s];
                            end
                        end else begin
                            cam_ov_q[agu_lsq_idx]   <= '0;
                            cam_full_q[agu_lsq_idx] <= '0;
                        end
                    end
                end

                // --- E. Memory-Order Replay Triggers on Younger Executed / In-Pipe Loads ---
                for (int l = 0; l < LQ_DEPTH; l++) begin
                    if (ld_replay_trigger[l]) begin
                        lq_replay_q[l] <= 1'b1;
                    end
                end

                // --- F. Pipelined SQ Forward, L1D Issue & L1D Load Return ---
                if (fwd_pipe_fire) begin
                    lq_executed_q[fwd_pipe_lq_idx_q] <= 1'b1;
                end
                if (fwd_pipe_launch) begin
                    fwd_pipe_valid_q  <= 1'b1;
                    fwd_pipe_lq_idx_q <= fwd_sel_idx;
                    fwd_pipe_bmask_q  <= br_clear_fire ? (lq_bmask_q[fwd_sel_idx] & ~br_bit)
                                                       :  lq_bmask_q[fwd_sel_idx];
                end else begin
                    fwd_pipe_valid_q  <= 1'b0;
                end

                if (dcache_fire_mmio_ld) begin
                    lq_issued_q[lq_h_idx] <= 1'b1;
                end else if (dcache_fire_cache_ld) begin
                    lq_issued_q[ld_dcache_sel_idx] <= 1'b1;
                end
                if (dcache_ld_resp_live) begin
                    lq_issued_q[dcache_resp_lq_idx] <= 1'b0;
                    if (dcache_resp_bus_fault) begin
                        lq_exc_valid_q[dcache_resp_lq_idx] <= 1'b1;
                    end else begin
                        lq_executed_q[dcache_resp_lq_idx] <= 1'b1;
                    end
                end

                // --- G. ROB Notification Tracking ---
                if (rob_wb_sel_fire) begin
                    if (rob_wb_sel_is_st) begin
                        sq_rob_done_q[rob_wb_sel_idx] <= 1'b1;
                    end else begin
                        lq_rob_done_q[rob_wb_sel_idx] <= 1'b1;
                    end
                end

                // --- H. Branch Mispredict Partial Rollback vs. Normal Dispatch + Branch Clear ---
                if (br_mispred_fire) begin
                    for (int l = 0; l < LQ_DEPTH; l++) begin
                        if (lq_br_squash_mask[l]) begin
                            lq_valid_q[l]      <= 1'b0;
                            lq_addr_valid_q[l] <= 1'b0;
                            lq_executed_q[l]   <= 1'b0;
                            lq_issued_q[l]     <= 1'b0;
                            lq_rob_done_q[l]   <= 1'b0;
                            lq_replay_q[l]     <= 1'b0;
                            lq_exc_valid_q[l]  <= 1'b0;
                        end
                    end
                    for (int s = 0; s < SQ_DEPTH; s++) begin
                        if (sq_br_squash_mask[s]) begin
                            sq_valid_q[s]      <= 1'b0;
                            sq_addr_valid_q[s] <= 1'b0;
                            sq_rob_done_q[s]   <= 1'b0;
                            sq_exc_valid_q[s]  <= 1'b0;
                        end
                    end
                    lq_tail_q <= lq_tail_after_br;
                    sq_tail_q <= sq_tail_after_br;
                end else begin
                    if (br_clear_fire) begin
                        for (int l = 0; l < LQ_DEPTH; l++) lq_bmask_q[l] <= lq_bmask_q[l] & ~br_bit;
                        for (int s = 0; s < SQ_DEPTH; s++) sq_bmask_q[s] <= sq_bmask_q[s] & ~br_bit;
                    end

                    // 2-wide Dispatch Allocation
                    for (int k = 0; k < 2; k++) begin
                        if (disp_lq_en[k]) begin
                            lq_valid_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]       <= 1'b1;
                            lq_addr_valid_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]  <= 1'b0;
                            lq_executed_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]    <= 1'b0;
                            lq_issued_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]      <= 1'b0;
                            lq_rob_done_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]    <= 1'b0;
                            lq_replay_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]      <= 1'b0;
                            lq_uncacheable_q[disp_lq_ptr[k][LQ_IDX_W-1:0]] <= 1'b0;
                            lq_exc_valid_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]   <= 1'b0;
                            lq_bmask_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]       <= br_clear_fire
                                                                              ? (disp_bmask[k*4 +: 4] & ~br_bit)
                                                                              :  disp_bmask[k*4 +: 4];
                            // Capture all valid surviving older stores (plus lane-0 store if k==1)
                            lq_older_sq_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]    <= (k == 1 && disp_sq_en[0])
                                                                              ? (sq_surv_disp | (SQ_DEPTH'(1) << disp_sq_ptr[0][SQ_IDX_W-1:0]))
                                                                              :  sq_surv_disp;
                        end
                        if (disp_sq_en[k]) begin
                            sq_valid_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]       <= 1'b1;
                            sq_committed_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]   <= 1'b0;
                            sq_addr_valid_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]  <= 1'b0;
                            sq_rob_done_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]    <= 1'b0;
                            sq_uncacheable_q[disp_sq_ptr[k][SQ_IDX_W-1:0]] <= 1'b0;
                            sq_exc_valid_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]   <= 1'b0;
                            sq_bmask_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]       <= br_clear_fire
                                                                              ? (disp_bmask[k*4 +: 4] & ~br_bit)
                                                                              :  disp_bmask[k*4 +: 4];
                        end
                    end

                    lq_tail_q <= lq_tail_after_disp;
                    sq_tail_q <= sq_tail_after_disp;
                end
            end
        end
    end

    // --- Unreset Bulk Payload Storage (Gated by valid_q / fwd_pipe_valid_q) ---
    always_ff @(posedge clk) begin
        if (!reset && !flush_all) begin
            for (int k = 0; k < 2; k++) begin
                if (disp_lq_en[k]) begin
                    lq_rob_idx_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]  <= disp_rob_idx[k*6 +: 6];
                    lq_prd_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]      <= disp_prd[k*7 +: 7];
                    lq_rd_we_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]    <= disp_rd_we[k];
                    lq_rd_is_fp_q[disp_lq_ptr[k][LQ_IDX_W-1:0]] <= disp_rd_is_fp[k];
                    lq_funct3_q[disp_lq_ptr[k][LQ_IDX_W-1:0]]   <= disp_funct3[k*3 +: 3];
                end
                if (disp_sq_en[k]) begin
                    sq_rob_idx_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]  <= disp_rob_idx[k*6 +: 6];
                    sq_size_q[disp_sq_ptr[k][SQ_IDX_W-1:0]]     <= disp_funct3[k*3 +: 2];
                end
            end

            if (agu_fire) begin
                if (agu_is_store) begin
                    sq_pa_q[agu_lsq_idx]        <= agu_pa;
                    sq_mask_q[agu_lsq_idx]      <= agu_bmask8;
                    sq_data_q[agu_lsq_idx]      <= agu_st_aligned;
                    sq_exc_cause_q[agu_lsq_idx] <= agu_exc_cause;
                    sq_exc_tval_q[agu_lsq_idx]  <= agu_va;
                end else begin
                    lq_pa_q[agu_lsq_idx]        <= agu_pa;
                    lq_mask_q[agu_lsq_idx]      <= agu_bmask8;
                    lq_exc_cause_q[agu_lsq_idx] <= agu_exc_cause;
                    lq_exc_tval_q[agu_lsq_idx]  <= agu_va;
                end
            end

            if (dcache_ld_resp_live && dcache_resp_bus_fault) begin
                lq_exc_cause_q[dcache_resp_lq_idx] <= EXC_LOAD_ACCESS;
                lq_exc_tval_q[dcache_resp_lq_idx]  <= lq_pa_q[dcache_resp_lq_idx];
            end

            if (fwd_pipe_launch) begin
                fwd_pipe_raw_data_q <= sq_data_q[fwd_sq_slot];
                fwd_pipe_byte_off_q <= lq_pa_q[fwd_sel_idx][2:0];
                fwd_pipe_funct3_q   <= lq_funct3_q[fwd_sel_idx];
                fwd_pipe_prd_q      <= lq_prd_q[fwd_sel_idx];
                fwd_pipe_rd_we_q    <= lq_rd_we_q[fwd_sel_idx];
                fwd_pipe_rd_is_fp_q <= lq_rd_is_fp_q[fwd_sel_idx];
                fwd_pipe_rob_idx_q  <= lq_rob_idx_q[fwd_sel_idx];
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;
    logic [LQ_DEPTH-1:0] f_prev_replay_trig;
    logic                f_prev_flush_all;
    logic                f_prev_sq_drain_done;
    logic [3:0]          f_prev_sq_comm_pend;
    logic                f_prev_br_mispred;
    logic                f_prev_reset;

    // Protocol environment assumptions on internal state (cleanly inside DUT for Yosys)
    always @(posedge clk) begin
        f_past_valid         <= 1'b1;
        f_prev_reset         <= reset;
        f_prev_flush_all     <= flush_all;
        f_prev_br_mispred    <= br_mispred_fire;
        f_prev_replay_trig   <= ld_replay_trigger;
        f_prev_sq_drain_done <= sq_drain_complete;
        f_prev_sq_comm_pend  <= sq_comm_pending;

        if (f_past_valid && !reset) begin
            // Legal ROB/LSQ protocol assumptions
            if (comm_st_cnt > 3'd0) begin
                assume(comm_st_cnt <= 3'd2);
                for (int k = 0; k < 2; k++) begin
                    if (k[2:0] < comm_st_cnt) begin
                        assume(sq_valid_q[sq_comm_q[2:0] + k[2:0]]);
                        assume(sq_addr_valid_q[sq_comm_q[2:0] + k[2:0]]);
                        assume(!sq_uncacheable_q[sq_comm_q[2:0] + k[2:0]]);
                    end
                end
            end
            if (dcache_resp_valid && dcache_resp_is_store) begin
                assume(sq_draining_q);
            end
            if (agu_valid) begin
                if (agu_is_store) assume(!sq_addr_valid_q[agu_lsq_idx] && !sq_exc_valid_q[agu_lsq_idx]);
                else              assume(!lq_addr_valid_q[agu_lsq_idx] && !lq_exc_valid_q[agu_lsq_idx]);
            end

            // Circular bitmap invariants for LQ and 3-pointer SQ
            for (int a = 0; a < LQ_DEPTH; a++) begin
                assert(lq_valid_q[lq_head_q[LQ_IDX_W-1:0] + a[LQ_IDX_W-1:0]] == (a[3:0] < lq_count));
            end
            for (int a = 0; a < SQ_DEPTH; a++) begin
                assert(sq_valid_q[sq_head_q[SQ_IDX_W-1:0] + a[SQ_IDX_W-1:0]] == (a[3:0] < sq_count));
                assert(sq_committed_q[sq_head_q[SQ_IDX_W-1:0] + a[SQ_IDX_W-1:0]] == (a[3:0] < sq_comm_pending));
            end
            // Registered older-SQ & 8x8 CAM exact-equivalence proofs
            for (int l = 0; l < LQ_DEPTH; l++) begin
                assert((lq_older_sq_q[l] & ~sq_valid_q) == '0);
                assert(lq_no_sq_ov[l] == (!lq_sq_fwd_full[l] && !lq_sq_fwd_partial[l]));
                for (int s = 0; s < SQ_DEPTH; s++) begin
                    assert(cam_ov_q[l][s] == (
                        lq_valid_q[l] && lq_addr_valid_q[l] &&
                        sq_valid_q[s] && sq_addr_valid_q[s] &&
                        (lq_pa_q[l][31:3] == sq_pa_q[s][31:3]) &&
                        ((lq_mask_q[l] & sq_mask_q[s]) != 8'h00)
                    ));
                    assert(cam_full_q[l][s] == (
                        lq_valid_q[l] && lq_addr_valid_q[l] &&
                        sq_valid_q[s] && sq_addr_valid_q[s] &&
                        (lq_pa_q[l][31:3] == sq_pa_q[s][31:3]) &&
                        ((lq_mask_q[l] & sq_mask_q[s]) != 8'h00) &&
                        ((lq_mask_q[l] & sq_mask_q[s]) == lq_mask_q[l])
                    ));
                end
            end
            // Pipelined SQ-forward & flush writeback safety
            if (flush_all) begin
                assert(!ld_wb_valid);
                assert(!rob_wb_valid);
            end
            if (fwd_pipe_fire) begin
                assert(ld_wb_valid && !dcache_ld_wb_go && !flush_all && !fwd_pipe_sqsh);
            end
            // Store-to-load forwarding & partial-overlap soundness
            if (fwd_sel_valid) begin
                assert(lq_sq_fwd_full[fwd_sel_idx]);
                assert(!lq_sq_fwd_partial[fwd_sel_idx]);
                assert(!lq_uncacheable_q[fwd_sel_idx]);
            end
            if (dcache_fire_cache_ld) begin
                assert(!lq_sq_fwd_full[ld_dcache_sel_idx]);
                assert(!lq_sq_fwd_partial[ld_dcache_sel_idx]);
            end
            // Memory-order disambiguation safety: never report clean ROB completion while older store unresolved
            if (rob_wb_valid && !rob_wb_sel_is_st && !rob_wb_exc_valid && !rob_wb_replay) begin
                assert(lq_executed_q[rob_wb_sel_idx]);
                assert(!lq_older_st_unresolved[rob_wb_sel_idx]);
            end
            // Store resolution overlapping younger executed load must latch lq_replay_q
            if (!f_prev_reset && !f_prev_flush_all && !f_prev_br_mispred) begin
                for (int l = 0; l < LQ_DEPTH; l++) begin
                    if (f_prev_replay_trig[l] && lq_valid_q[l]) begin
                        assert(lq_replay_q[l] == 1'b1);
                    end
                end
            end
            // ROB-head uncacheable MMIO serialization
            if (dcache_req_valid && dcache_req_uncacheable) begin
                assert(rob_head_valid);
                assert(sq_comm_pending == 4'd0);
                if (dcache_req_is_store) begin
                    assert(sq_rob_idx_q[sq_head_q[SQ_IDX_W-1:0]] == rob_head_idx);
                end else begin
                    assert(lq_rob_idx_q[lq_head_q[LQ_IDX_W-1:0]] == rob_head_idx);
                end
            end
            // Misaligned AGU ops never query D-TLB
            if (agu_misaligned) begin
                assert(!dtlb_req_valid);
            end
            // Committed stores strictly survive flush_all
            if (f_prev_flush_all && !f_prev_reset) begin
                assert(lq_count == 4'd0);
                assert(sq_count == sq_comm_pending);
                if (!f_prev_sq_drain_done) begin
                    assert(sq_comm_pending == f_prev_sq_comm_pend);
                end
            end
            // Cover key LSQ microarchitectural events
            cover(fwd_pipe_fire && ld_wb_valid);
            cover(lq_valid_q[0] && lq_sq_fwd_partial[0]);
            cover(rob_wb_valid && rob_wb_replay);
            cover(flush_all && (sq_comm_pending >= 4'd1) && (lq_count >= 4'd1));
            cover(dcache_req_valid && dcache_req_uncacheable && !dcache_req_is_store);
            cover(dcache_req_valid && dcache_req_uncacheable &&  dcache_req_is_store);
        end
    end
`endif

endmodule
