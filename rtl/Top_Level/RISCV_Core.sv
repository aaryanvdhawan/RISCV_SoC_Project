`timescale 1ns/1ps
// ============================================================================
// RISCV_Core.sv — 4-Wide, 10-Stage, 2-Way SMT Out-of-Order RV32IMFD+Sv32 Core
// ============================================================================
// Phase 5 (2-Way SMT) Architecture:
//   Stage 1  (IF1)  : 2x PC + ICOUNT SMT_FetchArbiter + BranchPredictor(2H) + u_itlb
//   Stage 2  (IF2)  : 4 KB 128b VIPT L1I_Cache + 2x 8-Entry Per-Hart FetchBuffers
//   Stage 3  (ID)   : ICOUNT-Arbitrated 4-Wide Single-Hart Decode & Bundle Truncation
//   Stage 4  (RN)   : 2-Hart RenameUnit (2x RAT/4-Ckpt + Shared 96b INT/FP Free Bitmaps)
//   Stage 5  (DISP) : 4-Wide ROB / 3x IssueQueue / Split 2x6e LSQ Alloc + 96b Busy Tables
//   Stage 6  (ISS)  : Hart-Tagged Distributed Age-Ordered Issue (4-INT, 2-FP, 1-MEM)
//   Stage 7  (RR)   : PRF_INT (96x32, 12R/8W) + PRF_FP (96x64, 6R/3W) + WB->EX Bypass
//   Stage 8  (EX)   : INT_ExecCluster (4x ALU + 2x RV32M) | FP_ExecCluster (3 ACU + 2 FMA + 2 DIV)
//                     | Split 2x6e LSQ + Hart-Tagged u_dtlb/Sv32_PTW + 4-MSHR L1D_Cache_64
//   Stage 9  (WB)   : 9-Port CDB Wakeup / PRF Write / 8-Port ROB Completion
//   Stage 10 (CM)   : 2x 32e Split ROB (RR 4-Wide Commit), 2x CSR_File, True WFI & 2H RVFI
// ============================================================================

module RISCV_Core
    import fp_pkg::*;
(
    input  logic         clk,
    input  logic         reset,
    input  logic         start,
    input  logic [1:0]   core_id,

    // Per-Hart External Interrupt & Shared Timer Inputs (from SoC_Peripherals / Uncore)
    input  logic [1:0]   msip_irq,  // Per-hart machine software interrupt pending (CLINT)
    input  logic [1:0]   mtip_irq,  // Per-hart machine timer interrupt pending (CLINT)
    input  logic [1:0]   meip_irq,  // Per-hart machine external interrupt pending (PLIC)
    input  logic [1:0]   seip_irq,  // Per-hart supervisor external interrupt pending (PLIC)
    input  logic [63:0]  mtime_in,  // 64-bit shared CLINT mtime for RO time/timeh CSRs

    // Flat 64-bit Cacheable AXI4 Master Port (PA[31]==1 -> Private L2_Cache)
    output logic [1:0]   m_mem_axi_arid,
    output logic [31:0]  m_mem_axi_araddr,
    output logic [7:0]   m_mem_axi_arlen,
    output logic         m_mem_axi_arvalid,
    input  logic         m_mem_axi_arready,
    input  logic [1:0]   m_mem_axi_rid,
    input  logic [63:0]  m_mem_axi_rdata,
    input  logic         m_mem_axi_rlast,
    input  logic         m_mem_axi_rvalid,
    output logic         m_mem_axi_rready,
    input  logic [1:0]   m_mem_axi_rresp,
    output logic [31:0]  m_mem_axi_awaddr,
    output logic [7:0]   m_mem_axi_awlen,
    output logic         m_mem_axi_awvalid,
    input  logic         m_mem_axi_awready,
    output logic [63:0]  m_mem_axi_wdata,
    output logic         m_mem_axi_wlast,
    output logic         m_mem_axi_wvalid,
    input  logic         m_mem_axi_wready,
    output logic [7:0]   m_mem_axi_wstrb,
    input  logic [1:0]   m_mem_axi_bresp,
    input  logic         m_mem_axi_bvalid,
    output logic         m_mem_axi_bready,

    // Flat 32-bit Uncacheable MMIO AXI4 Master Port (PA[31]==0 -> SoC_Peripherals / Uncore)
    output logic [31:0]  m_mmio_axi_araddr,
    output logic [7:0]   m_mmio_axi_arlen,
    output logic         m_mmio_axi_arvalid,
    input  logic         m_mmio_axi_arready,
    input  logic [31:0]  m_mmio_axi_rdata,
    input  logic         m_mmio_axi_rlast,
    input  logic         m_mmio_axi_rvalid,
    output logic         m_mmio_axi_rready,
    input  logic [1:0]   m_mmio_axi_rresp,
    output logic [31:0]  m_mmio_axi_awaddr,
    output logic [7:0]   m_mmio_axi_awlen,
    output logic         m_mmio_axi_awvalid,
    input  logic         m_mmio_axi_awready,
    output logic [31:0]  m_mmio_axi_wdata,
    output logic         m_mmio_axi_wlast,
    output logic         m_mmio_axi_wvalid,
    input  logic         m_mmio_axi_wready,
    output logic [3:0]   m_mmio_axi_wstrb,
    input  logic [1:0]   m_mmio_axi_bresp,
    input  logic         m_mmio_axi_bvalid,
    output logic         m_mmio_axi_bready
`ifdef SIMULATION
    ,
    // Simulation-only 4-Wide RVFI Commit Port (zero synthesis overhead; lane k at [k*W +: W])
    output logic [3:0]   rvfi_valid,
    output logic [15:0]  rvfi_hart_id,
    output logic [255:0] rvfi_order,
    output logic [127:0] rvfi_insn,
    output logic [3:0]   rvfi_trap,
    output logic [127:0] rvfi_trap_cause,
    output logic [7:0]   rvfi_mode,
    output logic [127:0] rvfi_pc_rdata,
    output logic [127:0] rvfi_pc_wdata,
    output logic [19:0]  rvfi_rd_addr,
    output logic [255:0] rvfi_rd_wdata,
    output logic [3:0]   rvfi_rd_is_fp,
    output logic [127:0] rvfi_mem_addr,
    output logic [31:0]  rvfi_mem_rmask,
    output logic [31:0]  rvfi_mem_wmask,
    output logic [255:0] rvfi_mem_rdata,
    output logic [255:0] rvfi_mem_wdata,
    output logic [127:0] rvfi_csr_mstatus,
    output logic [19:0]  rvfi_csr_fflags,
    output logic [127:0] rvfi_csr_satp
`endif
);

    localparam int          RVFI_NRET = 4;
    localparam logic [31:0] NOP       = 32'h0000_0013; // ADDI x0, x0, 0

    // Branch type encodings (matching BranchPredictor.sv)
    localparam logic [1:0] BR_COND = 2'b00;
    localparam logic [1:0] BR_JAL  = 2'b01;
    localparam logic [1:0] BR_CALL = 2'b10;
    localparam logic [1:0] BR_RET  = 2'b11;

    // Issue Queue micro-op payload structs
    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] imm;
        logic [4:0]  alu_op;
        logic        alu_src;
        logic        is_lui;
        logic        is_auipc;
        logic        is_muldiv;
        logic [2:0]  funct3;
        logic        br_en;
        logic        br_is_jal;
        logic        br_is_jalr;
        logic        br_pred_taken;
        logic [31:0] br_pred_target;
        logic [1:0]  br_ckpt_id;
        logic [1:0]  br_type;
        logic [9:0]  br_ghr;
    } iq_int_payload_t;

    typedef struct packed {
        logic [4:0] fpu_ctrl;
        logic [2:0] funct3;
        logic       fmt;
        logic       rs2_subop;
    } iq_fp_payload_t;

    typedef struct packed {
        logic        is_store;
        logic [3:0]  lsq_idx; // 4-bit global LSQ slot {hart_id, slot[2:0]}
        logic [31:0] imm;
    } iq_mem_payload_t;

    localparam int IQ_INT_PW = $bits(iq_int_payload_t);
    localparam int IQ_FP_PW  = $bits(iq_fp_payload_t);
    localparam int IQ_MEM_PW = $bits(iq_mem_payload_t);

    // =========================================================================
    // 0. Internal L1I / L1D AXI4 Buses (routed into Core_Ctrl_MMU u_core_ctrl_mmu)
    // =========================================================================
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) l1i_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(64)) l1d_axi();
    assign l1i_axi.arid = 2'd0;

    // =========================================================================
    // 1. Forward-Declared Control, Redirect, CSR & Writeback Wires (2-Way SMT)
    // =========================================================================
    // ROB arbitrated commit / flush signals (apply to rob_comm_hart)
    logic        rob_comm_hart;
    logic        rob_trap_flush_valid;
    logic        rob_trap_is_irq;
    logic [31:0] rob_trap_pc;
    logic [3:0]  rob_trap_cause;
    logic [31:0] rob_trap_tval;
    logic        rob_replay_flush_valid;
    logic [31:0] rob_replay_pc;
    logic        rob_serial_flush_valid;
    logic        rob_br_flush_valid;
    logic        rob_br_flush_hart;
    logic [5:0]  rob_br_flush_rob_idx;
    logic [31:0] rob_br_flush_target;
    logic [1:0]  rob_br_flush_ckpt_id;

    logic        full_flush_any;
    logic [1:0]  full_flush_h;
    logic [31:0] full_flush_target;

    // Global hart-qualified branch resolution broadcast
    logic        br_resolve_valid;
    logic        br_resolve_hart;
    logic        br_resolve_mispred;
    logic [1:0]  br_resolve_ckpt_id;
    logic        br_mispred_fire;
    logic        br_clear_fire;
    logic [3:0]  br_bit;

    // Per-hart CSR_File outputs [0:1]
    logic [31:0] csr_rdata_csr    [0:1];
    logic [1:0]  csr_illegal_csr;
    logic [31:0] trap_target_pc_csr [0:1];
    logic [1:0]  trap_to_smode_csr;
    logic [31:0] mepc_csr         [0:1];
    logic [31:0] sepc_csr         [0:1];
    logic [1:0]  irq_pending_csr;
    logic [3:0]  irq_cause_csr    [0:1];
    logic [1:0]  irq_to_smode_csr;
    logic [1:0]  wfi_wake_csr;
    logic [2:0]  frm_csr          [0:1];
    logic [1:0]  priv_mode_csr    [0:1];
    logic [31:0] satp_csr         [0:1];
    logic [1:0]  mstatus_sum_csr;
    logic [1:0]  mstatus_mxr_csr;
    logic [1:0]  mstatus_tvm_csr;
    logic [1:0]  mstatus_tw_csr;
    logic [1:0]  mstatus_tsr_csr;
    logic [1:0]  mstatus_mprv_csr;
    logic [1:0]  mstatus_mpp_csr  [0:1];
`ifdef SIMULATION
    logic [31:0] csr_rvfi_mstatus_out [0:1];
    logic [4:0]  csr_rvfi_fflags_out  [0:1];
`endif

    // Commit / head-serial control strobes (apply to rob_comm_hart)
    logic        head_mret_commit;
    logic        head_sret_commit;
    logic        head_sfence_commit;
    logic        head_fence_i_commit;
    logic        head_csr_commit;
    logic        head_sfence_rs1_zero;
    logic        head_sfence_rs2_zero;
    logic [31:0] head_sfence_vaddr;
    logic [8:0]  head_sfence_asid;
    logic [1:0]  wfi_sleep_h;
    logic [1:0]  head_is_sfence_h;

    // Shared Hart-Tagged Sv32_PTW & TLB wires
    logic        itlb_hit, itlb_miss, itlb_page_fault;
    logic [19:0] itlb_pa_ppn;
    logic        dtlb_hit, dtlb_miss, dtlb_page_fault;
    logic [19:0] dtlb_pa_ppn;

    logic        ptw_itlb_refill_valid, ptw_itlb_page_fault, ptw_itlb_access_fault;
    logic        ptw_dtlb_refill_valid, ptw_dtlb_page_fault, ptw_dtlb_access_fault;
    logic        ptw_resp_hart;
    logic        ptw_active_hart;
    logic        ptw_busy;

    // Branch resolution WB & commit sidebands for BranchPredictor
    logic        wb_br_valid;
    logic        wb_br_taken;
    logic        wb_br_mispred;
    logic [31:0] wb_br_target;
    logic [31:0] wb_br_pc;
    logic [1:0]  wb_br_ckpt_id;
    logic        wb_br_exc_valid;
    logic [31:0] wb_br_exc_tval;
    logic [1:0]  wb_br_type_q;
    logic [9:0]  wb_br_ghr_q;

    logic        bp_ckpt_save_en;
    logic        bp_ckpt_save_hart;
    logic [1:0]  bp_ckpt_save_id;
    logic [9:0]  bp_ckpt_save_ghr;
    logic [2:0]  bp_ckpt_save_ras_tos;
    logic [3:0]  bp_ckpt_save_ras_cnt;

    logic        bp_comm_valid;
    logic        bp_comm_hart;
    logic [1:0]  bp_comm_br_type;
    logic        bp_comm_taken;

    // Forward-declared per-hart IQ occupancy & dispatch status for SMT_FetchArbiter
    logic [5:0]  iq_int_count_h0, iq_int_count_h1;
    logic [5:0]  iq_fp_count_h0,  iq_fp_count_h1;
    logic [5:0]  iq_mem_count_h0, iq_mem_count_h1;
    logic [1:0]  rob_alloc_ready_h;
    logic [1:0]  lsq_disp_ready_h;
    logic [1:0]  barrier_inflight_q;
    logic        id_sel_hart;
    logic        id_any_runnable;
    logic        id_advance;

    // =========================================================================
    // 2. Stages 1 & 2 (IF1 / IF2): 2-Hart ICOUNT Fetch + BP(2H) + L1I + 2x FB(8)
    // =========================================================================
    logic [31:0]  pc_IF             [0:1];
    logic [31:0]  next_pc_IF        [0:1];
    logic         fetch_hart_q;
    logic         next_fetch_hart;
    logic         if_any_runnable;

    logic [1:0]   if_exc_hold_q;
    logic [1:0]   if_ptw_pf_hold_q;
    logic [1:0]   if_ptw_af_hold_q;
    logic [1:0]   if_l1i_af_hold_q;
    logic [1:0]   if_itlb_miss_pend_q;
    logic [31:0]  if_itlb_miss_va_q [0:1];

    // Track L1I_Cache AXI refill lifecycle & owning hart to suppress stale faults
    logic         l1i_refill_busy_q;
    logic         l1i_refill_hart_q;
    logic         l1i_alloc_cycle_q;
    logic         l1i_flush_in_flight_q;

    logic [127:0] l1i_fetch_line;
    logic [31:0]  l1i_instr_out_unused;
    logic         l1i_stall;
    logic         l1i_bus_fault;
    logic         l1i_miss_pulse;

    logic         bp_pred_btb_hit;
    logic         bp_pred_taken;
    logic [1:0]   bp_pred_br_offset;
    logic [1:0]   bp_pred_br_type;
    logic [31:0]  bp_pred_target;
    logic [3:0]   bp_pred_valid_mask;
    logic [9:0]   bp_pred_ghr_out;
    logic [2:0]   bp_pred_ras_tos_out;
    logic [3:0]   bp_pred_ras_cnt_out;

    // Per-hart 8-entry FetchBuffer wires
    logic [1:0]   fb_enq_ready_h;
    logic [3:0]   fb_deq_valid_h        [0:1];
    logic [127:0] fb_deq_pc_h           [0:1];
    logic [127:0] fb_deq_instr_h        [0:1];
    logic [3:0]   fb_deq_pred_taken_h   [0:1];
    logic [7:0]   fb_deq_pred_btype_h   [0:1];
    logic [127:0] fb_deq_pred_target_h  [0:1];
    logic [39:0]  fb_deq_ghr_h          [0:1];
    logic [11:0]  fb_deq_ras_tos_h      [0:1];
    logic [15:0]  fb_deq_ras_cnt_h      [0:1];
    logic [3:0]   fb_deq_exc_valid_h    [0:1];
    logic [15:0]  fb_deq_exc_cause_h    [0:1];
    logic [4:0]   fb_count_h            [0:1];
    logic [1:0]   fb_empty_h;
    logic [1:0]   fb_full_h;

    // Selected ID-stage FetchBuffer outputs (muxed by id_sel_hart)
    logic [2:0]   fb_deq_ready_cnt;
    wire [3:0]    fb_deq_valid       = id_any_runnable ? fb_deq_valid_h[id_sel_hart]      : 4'b0000;
    wire [127:0]  fb_deq_pc          = fb_deq_pc_h[id_sel_hart];
    wire [127:0]  fb_deq_instr       = fb_deq_instr_h[id_sel_hart];
    wire [3:0]    fb_deq_pred_taken  = fb_deq_pred_taken_h[id_sel_hart];
    wire [7:0]    fb_deq_pred_br_type= fb_deq_pred_btype_h[id_sel_hart];
    wire [127:0]  fb_deq_pred_target = fb_deq_pred_target_h[id_sel_hart];
    wire [39:0]   fb_deq_ghr         = fb_deq_ghr_h[id_sel_hart];
    wire [11:0]   fb_deq_ras_tos     = fb_deq_ras_tos_h[id_sel_hart];
    wire [15:0]   fb_deq_ras_cnt     = fb_deq_ras_cnt_h[id_sel_hart];
    wire [3:0]    fb_deq_exc_valid   = fb_deq_exc_valid_h[id_sel_hart];
    wire [15:0]   fb_deq_exc_cause   = fb_deq_exc_cause_h[id_sel_hart];

    // Per-hart redirect signals
    wire [1:0] if_redirect_h = {
        full_flush_h[1] || (rob_br_flush_valid && (rob_br_flush_hart == 1'b1)),
        full_flush_h[0] || (rob_br_flush_valid && (rob_br_flush_hart == 1'b0))
    };

    wire [31:0] cur_pc_IF     = pc_IF[fetch_hart_q];
    wire        if_active_cur = start && !wfi_sleep_h[fetch_hart_q] &&
                                !if_exc_hold_q[fetch_hart_q] && !if_itlb_miss_pend_q[fetch_hart_q];
    wire        l1i_in_flight = l1i_refill_busy_q || l1i_alloc_cycle_q;
    wire        l1i_bus_fault_eff = l1i_bus_fault && !l1i_flush_in_flight_q;
    wire        l1i_stale_alloc   = l1i_alloc_cycle_q && l1i_flush_in_flight_q;

    wire ptw_if_pf_cur   = ptw_itlb_page_fault   && (ptw_resp_hart == fetch_hart_q);
    wire ptw_if_af_cur   = ptw_itlb_access_fault && (ptw_resp_hart == fetch_hart_q);
    wire if_page_fault   = itlb_page_fault || ptw_if_pf_cur || if_ptw_pf_hold_q[fetch_hart_q];
    wire if_access_fault = (l1i_bus_fault_eff && (l1i_refill_hart_q == fetch_hart_q)) ||
                           if_l1i_af_hold_q[fetch_hart_q] || ptw_if_af_cur || if_ptw_af_hold_q[fetch_hart_q];
    wire if_tlb_fault    = if_page_fault || ptw_if_af_cur || if_ptw_af_hold_q[fetch_hart_q];
    wire if_exc_valid    = if_active_cur && !l1i_stale_alloc &&
                           ((cur_pc_IF[1:0] != 2'b00) || if_page_fault || if_access_fault);
    wire [3:0] if_exc_cause = (cur_pc_IF[1:0] != 2'b00) ? 4'd0  :
                              if_page_fault             ? 4'd12 : 4'd1;

    wire itlb_req_valid  = if_active_cur && (cur_pc_IF[1:0] == 2'b00) &&
                           !if_ptw_pf_hold_q[fetch_hart_q] && !if_ptw_af_hold_q[fetch_hart_q] &&
                           !if_l1i_af_hold_q[fetch_hart_q];
    wire if_fetch_ok     = if_active_cur && !if_exc_valid && !l1i_stall && !l1i_in_flight &&
                           itlb_hit && fb_enq_ready_h[fetch_hart_q] && !if_redirect_h[fetch_hart_q];
    wire if_exc_enq_ok   = if_exc_valid && fb_enq_ready_h[fetch_hart_q] && !if_redirect_h[fetch_hart_q];
    wire fb_enq_valid    = if_fetch_ok || if_exc_enq_ok;

    // Lookahead next-cycle FetchBuffer readiness & ICOUNT per-hart load metrics
    wire [3:0] fb_enq_mask_eff = if_exc_valid ? (4'b0001 << cur_pc_IF[3:2]) : bp_pred_valid_mask;
    wire [2:0] fb_enq_popcnt   = {2'b00, fb_enq_mask_eff[0]} + {2'b00, fb_enq_mask_eff[1]} +
                                 {2'b00, fb_enq_mask_eff[2]} + {2'b00, fb_enq_mask_eff[3]};

    logic [1:0] if_runnable_h;
    logic [1:0] rn_runnable_h;
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            logic [4:0] nxt_fb_cnt;
            logic       nxt_itlb_pend;
            logic       nxt_exc_hold;
            nxt_fb_cnt = if_redirect_h[h] ? 5'd0 :
                         (fb_count_h[h]
                          + ((fb_enq_valid && (fetch_hart_q == h[0])) ? {2'b00, fb_enq_popcnt} : 5'd0)
                          - ((id_advance   && (id_sel_hart  == h[0])) ? {2'b00, fb_deq_ready_cnt} : 5'd0));
            nxt_itlb_pend = !if_redirect_h[h] &&
                            ((if_itlb_miss_pend_q[h] &&
                              !((ptw_itlb_refill_valid || ptw_itlb_page_fault || ptw_itlb_access_fault) &&
                                (ptw_resp_hart == h[0]))) ||
                             (itlb_miss && (fetch_hart_q == h[0])));
            nxt_exc_hold  = !if_redirect_h[h] &&
                            (if_exc_hold_q[h] || (if_exc_enq_ok && (fetch_hart_q == h[0])));
            if_runnable_h[h] = start && !wfi_sleep_h[h] && !nxt_exc_hold && !nxt_itlb_pend &&
                               (nxt_fb_cnt <= 5'd4);
            rn_runnable_h[h] = !fb_empty_h[h] && !if_redirect_h[h] && !wfi_sleep_h[h] &&
                               !barrier_inflight_q[h] && rob_alloc_ready_h[h] && lsq_disp_ready_h[h];
        end
    end

    wire [5:0] icount_h0 = {1'b0, fb_count_h[0]} + iq_int_count_h0 + iq_fp_count_h0 + iq_mem_count_h0;
    wire [5:0] icount_h1 = {1'b0, fb_count_h[1]} + iq_int_count_h1 + iq_fp_count_h1 + iq_mem_count_h1;

    SMT_FetchArbiter u_smt_arb (
        .clk             (clk),
        .reset           (reset),
        .icount_h0       (icount_h0),
        .icount_h1       (icount_h1),
        .if_hold_hart    (l1i_in_flight || l1i_miss_pulse),
        .if_cur_hart     (fetch_hart_q),
        .if_runnable     (if_runnable_h),
        .if_advance      (fb_enq_valid),
        .if_next_hart    (next_fetch_hart),
        .if_any_runnable (if_any_runnable),
        .rn_runnable     (rn_runnable_h),
        .rn_advance      (id_advance),
        .rn_sel_hart     (id_sel_hart),
        .rn_any_runnable (id_any_runnable)
    );

    // L1I_Cache in-flight refill & stale-flush tracking (hart-aware)
    always_ff @(posedge clk) begin
        if (reset) begin
            l1i_refill_busy_q     <= 1'b0;
            l1i_refill_hart_q     <= 1'b0;
            l1i_alloc_cycle_q     <= 1'b0;
            l1i_flush_in_flight_q <= 1'b0;
        end else begin
            l1i_alloc_cycle_q <= 1'b0;
            if (l1i_miss_pulse) begin
                l1i_refill_busy_q <= 1'b1;
                l1i_refill_hart_q <= fetch_hart_q;
            end else if (l1i_refill_busy_q && l1i_axi.rvalid && l1i_axi.rready && l1i_axi.rlast) begin
                l1i_refill_busy_q <= 1'b0;
                l1i_alloc_cycle_q <= 1'b1;
            end

            if ((l1i_miss_pulse && if_redirect_h[fetch_hart_q]) ||
                (l1i_refill_busy_q && if_redirect_h[l1i_refill_hart_q])) begin
                l1i_flush_in_flight_q <= 1'b1;
            end else if (l1i_alloc_cycle_q) begin
                l1i_flush_in_flight_q <= 1'b0;
            end
        end
    end

    // Per-hart fetch exception holds & background I-TLB miss tracking
    always_ff @(posedge clk) begin
        if (reset) begin
            if_exc_hold_q       <= 2'b00;
            if_ptw_pf_hold_q    <= 2'b00;
            if_ptw_af_hold_q    <= 2'b00;
            if_l1i_af_hold_q    <= 2'b00;
            if_itlb_miss_pend_q <= 2'b00;
            if_itlb_miss_va_q[0]<= 32'h0;
            if_itlb_miss_va_q[1]<= 32'h0;
        end else begin
            for (int h = 0; h < 2; h++) begin
                if (if_redirect_h[h]) begin
                    if_exc_hold_q[h]       <= 1'b0;
                    if_ptw_pf_hold_q[h]    <= 1'b0;
                    if_ptw_af_hold_q[h]    <= 1'b0;
                    if_l1i_af_hold_q[h]    <= 1'b0;
                    if_itlb_miss_pend_q[h] <= 1'b0;
                end else begin
                    if (if_exc_enq_ok && (fetch_hart_q == h[0])) begin
                        if_exc_hold_q[h]    <= 1'b1;
                        if_ptw_pf_hold_q[h] <= 1'b0;
                        if_ptw_af_hold_q[h] <= 1'b0;
                        if_l1i_af_hold_q[h] <= 1'b0;
                    end else if (if_fetch_ok && (fetch_hart_q == h[0])) begin
                        if_ptw_pf_hold_q[h] <= 1'b0;
                        if_ptw_af_hold_q[h] <= 1'b0;
                        if_l1i_af_hold_q[h] <= 1'b0;
                    end else begin
                        if (ptw_itlb_page_fault   && (ptw_resp_hart == h[0])) if_ptw_pf_hold_q[h] <= 1'b1;
                        if (ptw_itlb_access_fault && (ptw_resp_hart == h[0])) if_ptw_af_hold_q[h] <= 1'b1;
                        if (l1i_bus_fault_eff && (l1i_refill_hart_q == h[0])) if_l1i_af_hold_q[h] <= 1'b1;
                    end

                    // Latch I-TLB miss so sibling hart can fetch during PTW walk
                    if (itlb_miss && (fetch_hart_q == h[0])) begin
                        if_itlb_miss_pend_q[h] <= 1'b1;
                        if_itlb_miss_va_q[h]   <= pc_IF[h];
                    end else if ((ptw_itlb_refill_valid || ptw_itlb_page_fault || ptw_itlb_access_fault) &&
                                 (ptw_resp_hart == h[0])) begin
                        if_itlb_miss_pend_q[h] <= 1'b0;
                    end
                end
            end
        end
    end

    // Per-hart Next-PC lookahead (shared by PC registers, L1I_Cache & BranchPredictor SRAM)
    always_comb begin
        for (int h = 0; h < 2; h++) begin
            next_pc_IF[h] = pc_IF[h];
            if (full_flush_h[h]) begin
                next_pc_IF[h] = full_flush_target;
            end else if (rob_br_flush_valid && (rob_br_flush_hart == h[0])) begin
                next_pc_IF[h] = rob_br_flush_target;
            end else if (if_fetch_ok && (fetch_hart_q == h[0])) begin
                next_pc_IF[h] = bp_pred_target;
            end
        end
    end

    wire [31:0] lookahead_next_pc = next_pc_IF[next_fetch_hart];

    always_ff @(posedge clk) begin
        if (reset) begin
            pc_IF[0]     <= 32'h0000_0000;
            pc_IF[1]     <= 32'h0000_0000;
            fetch_hart_q <= 1'b0;
        end else begin
            pc_IF[0]     <= next_pc_IF[0];
            pc_IF[1]     <= next_pc_IF[1];
            fetch_hart_q <= next_fetch_hart;
        end
    end

    BranchPredictor u_branch_predictor (
        .clk               (clk),
        .reset             (reset),
        .fetch_valid       (if_active_cur && !if_exc_valid),
        .fetch_advance     (if_fetch_ok),
        .fetch_hart        (fetch_hart_q),
        .fetch_pc          (cur_pc_IF),
        .fetch_next_pc     (lookahead_next_pc),
        .pred_btb_hit      (bp_pred_btb_hit),
        .pred_taken        (bp_pred_taken),
        .pred_br_offset    (bp_pred_br_offset),
        .pred_br_type      (bp_pred_br_type),
        .pred_target       (bp_pred_target),
        .pred_valid_mask   (bp_pred_valid_mask),
        .pred_ghr_out      (bp_pred_ghr_out),
        .pred_ras_tos_out  (bp_pred_ras_tos_out),
        .pred_ras_cnt_out  (bp_pred_ras_cnt_out),
        .ckpt_save_en      (bp_ckpt_save_en),
        .ckpt_save_id      (bp_ckpt_save_id),
        .ckpt_save_hart    (bp_ckpt_save_hart),
        .ckpt_save_ghr     (bp_ckpt_save_ghr),
        .ckpt_save_ras_tos (bp_ckpt_save_ras_tos),
        .ckpt_save_ras_cnt (bp_ckpt_save_ras_cnt),
        .upd_valid         (!full_flush_h[br_resolve_hart] && wb_br_valid && !wb_br_exc_valid),
        .upd_hart          (br_resolve_hart),
        .upd_pc            (wb_br_pc),
        .upd_target        (wb_br_target),
        .upd_br_type       (wb_br_type_q),
        .upd_taken         (wb_br_taken),
        .upd_mispred       (rob_br_flush_valid),
        .upd_use_ckpt      (1'b1),
        .upd_ckpt_id       (wb_br_ckpt_id),
        .upd_ghr           (wb_br_ghr_q),
        .upd_ras_tos       (3'd0),
        .upd_ras_cnt       (4'd0),
        .comm_valid        (bp_comm_valid),
        .comm_hart         (bp_comm_hart),
        .comm_br_type      (bp_comm_br_type),
        .comm_taken        (bp_comm_taken),
        .trap_flush_valid  (full_flush_any),
        .trap_flush_hart   (rob_comm_hart)
    );

    // u_itlb is housed inside Core_Ctrl_MMU (u_core_ctrl_mmu)

    L1I_Cache l1_icache_inst (
        .clk             (clk),
        .reset           (reset),
        .cpu_pc          (cur_pc_IF),
        .cpu_next_pc     (lookahead_next_pc),
        .cpu_pa_ppn      (itlb_pa_ppn),
        .cpu_tlb_hit     (itlb_hit),
        .cpu_page_fault  (if_tlb_fault),
        .cpu_req_valid   (itlb_req_valid),
        .cache_inv_all   (head_fence_i_commit),
        .cpu_fetch_line  (l1i_fetch_line),
        .cpu_instr_out   (l1i_instr_out_unused),
        .cpu_stall       (l1i_stall),
        .cpu_bus_fault   (l1i_bus_fault),
        .perf_miss_pulse (l1i_miss_pulse),
        .m_axi_araddr    (l1i_axi.araddr),
        .m_axi_arlen     (l1i_axi.arlen),
        .m_axi_arvalid   (l1i_axi.arvalid),
        .m_axi_arready   (l1i_axi.arready),
        .m_axi_rdata     (l1i_axi.rdata),
        .m_axi_rresp     (l1i_axi.rresp),
        .m_axi_rlast     (l1i_axi.rlast),
        .m_axi_rvalid    (l1i_axi.rvalid),
        .m_axi_rready    (l1i_axi.rready),
        .m_axi_arsize    (l1i_axi.arsize),
        .m_axi_arburst   (l1i_axi.arburst)
    );

    genvar g_fb;
    generate
        for (g_fb = 0; g_fb < 2; g_fb++) begin : gen_fb
            FetchBuffer #(
                .DEPTH (8)
            ) u_fetch_buffer (
                .clk                (clk),
                .reset              (reset),
                .flush              (if_redirect_h[g_fb]),
                .enq_valid          (fb_enq_valid && (fetch_hart_q == g_fb[0])),
                .enq_mask           (fb_enq_mask_eff),
                .enq_pc_base        (cur_pc_IF),
                .enq_fetch_line     (if_exc_valid ? {4{NOP}} : l1i_fetch_line),
                .enq_pred_taken     (if_exc_valid ? 1'b0 : bp_pred_taken),
                .enq_pred_br_offset (bp_pred_br_offset),
                .enq_pred_br_type   (bp_pred_br_type),
                .enq_pred_target    (bp_pred_target),
                .enq_ghr            (bp_pred_ghr_out),
                .enq_ras_tos        (bp_pred_ras_tos_out),
                .enq_ras_cnt        (bp_pred_ras_cnt_out),
                .enq_exc_valid      (if_exc_valid),
                .enq_exc_cause      (if_exc_cause),
                .enq_ready          (fb_enq_ready_h[g_fb]),
                .deq_valid          (fb_deq_valid_h[g_fb]),
                .deq_ready_cnt      ((id_sel_hart == g_fb[0]) ? fb_deq_ready_cnt : 3'd0),
                .deq_pc             (fb_deq_pc_h[g_fb]),
                .deq_instr          (fb_deq_instr_h[g_fb]),
                .deq_pred_taken     (fb_deq_pred_taken_h[g_fb]),
                .deq_pred_br_type   (fb_deq_pred_btype_h[g_fb]),
                .deq_pred_target    (fb_deq_pred_target_h[g_fb]),
                .deq_ghr            (fb_deq_ghr_h[g_fb]),
                .deq_ras_tos        (fb_deq_ras_tos_h[g_fb]),
                .deq_ras_cnt        (fb_deq_ras_cnt_h[g_fb]),
                .deq_exc_valid      (fb_deq_exc_valid_h[g_fb]),
                .deq_exc_cause      (fb_deq_exc_cause_h[g_fb]),
                .fb_count           (fb_count_h[g_fb]),
                .fb_empty           (fb_empty_h[g_fb]),
                .fb_full            (fb_full_h[g_fb])
            );
        end
    endgenerate

    // =========================================================================
    // 3. Stage 3 (ID): 4-Wide Decode & Bundle Truncation
    // =========================================================================
    logic [31:0] id_pc           [0:3];
    logic [31:0] id_instr        [0:3];
    logic [6:0]  id_opcode       [0:3];
    logic [4:0]  id_rd           [0:3];
    logic [2:0]  id_funct3       [0:3];
    logic [4:0]  id_rs1          [0:3];
    logic [4:0]  id_rs2          [0:3];
    logic [4:0]  id_rs3          [0:3];
    logic [6:0]  id_funct7       [0:3];
    logic [31:0] id_imm          [0:3];

    logic [3:0]  id_regWrite;
    logic [3:0]  id_memWrite;
    logic [3:0]  id_branch;
    logic [1:0]  id_aluOp        [0:3];
    logic [3:0]  id_aluSrc;
    logic [2:0]  id_ImmSrc       [0:3];
    logic [2:0]  id_ResultSrc    [0:3];
    logic [3:0]  id_jump;
    logic [3:0]  id_FpRegWrite;
    logic [3:0]  id_fpuOp;
    logic [3:0]  id_fpPrecision;
    logic [3:0]  id_uses_int_rs1;
    logic [3:0]  id_uses_int_rs2;
    logic [3:0]  id_uses_fp_rs1;
    logic [3:0]  id_uses_fp_rs2;
    logic [3:0]  id_uses_fp_rs3;
    logic [3:0]  id_csr_op_valid;
    logic [1:0]  id_csr_cmd      [0:3];
    logic [3:0]  id_csr_use_imm;
    logic [3:0]  id_csr_we;
    logic [3:0]  id_sys_ecall;
    logic [3:0]  id_sys_ebreak;
    logic [3:0]  id_sys_mret;
    logic [3:0]  id_sys_sret;
    logic [3:0]  id_sys_wfi;
    logic [3:0]  id_sys_sfence_vma;
    logic [3:0]  id_sys_fence_i;
    logic [3:0]  id_illegal_instr;

    logic [4:0]  id_ALUCtrl      [0:3];
    logic [4:0]  id_FPUCtrl      [0:3];

    logic [3:0]  id_exc_valid;
    logic [3:0]  id_exc_cause    [0:3];
    logic [31:0] id_exc_tval     [0:3];

    logic [3:0]  id_valid_fpu_op;
    logic [3:0]  id_is_load;
    logic [3:0]  id_is_store;
    logic [3:0]  id_is_mem;
    logic [3:0]  id_is_fp_op;
    logic [3:0]  id_is_branch;
    logic [3:0]  id_is_fence;
    logic [3:0]  id_is_serial_op;
    logic [3:0]  id_btb_false_pos;
    logic [3:0]  id_is_serial;
    logic [3:0]  id_is_int_op;
    logic [3:0]  id_is_muldiv;
    logic [3:0]  id_is_lui;
    logic [3:0]  id_is_auipc;
    logic [3:0]  id_is_jal;
    logic [3:0]  id_is_jalr;
    logic [1:0]  id_br_type      [0:3];

    genvar g_id;
    generate
        for (g_id = 0; g_id < 4; g_id++) begin : gen_id_lane
            assign id_pc[g_id]     = fb_deq_pc[g_id*32 +: 32];
            assign id_instr[g_id]  = fb_deq_instr[g_id*32 +: 32];
            assign id_opcode[g_id] = id_instr[g_id][6:0];
            assign id_rd[g_id]     = id_instr[g_id][11:7];
            assign id_funct3[g_id] = id_instr[g_id][14:12];
            assign id_rs1[g_id]    = id_instr[g_id][19:15];
            assign id_rs2[g_id]    = id_instr[g_id][24:20];
            assign id_funct7[g_id] = id_instr[g_id][31:25];
            assign id_rs3[g_id]    = id_instr[g_id][31:27];

            ControlUnit u_ctrl (
                .opcode         (id_opcode[g_id]),
                .funct7         (id_funct7[g_id]),
                .funct3         (id_funct3[g_id]),
                .rs1            (id_rs1[g_id]),
                .rs2            (id_rs2[g_id]),
                .rd             (id_rd[g_id]),
                .funct12        (id_instr[g_id][31:20]),
                .regWrite       (id_regWrite[g_id]),
                .memWrite       (id_memWrite[g_id]),
                .branch         (id_branch[g_id]),
                .aluOp          (id_aluOp[g_id]),
                .aluSrc         (id_aluSrc[g_id]),
                .ImmSrc         (id_ImmSrc[g_id]),
                .ResultSrc      (id_ResultSrc[g_id]),
                .jump           (id_jump[g_id]),
                .FpRegWrite     (id_FpRegWrite[g_id]),
                .fpuOp          (id_fpuOp[g_id]),
                .fpPrecision    (id_fpPrecision[g_id]),
                .uses_int_rs1   (id_uses_int_rs1[g_id]),
                .uses_int_rs2   (id_uses_int_rs2[g_id]),
                .uses_fp_rs1    (id_uses_fp_rs1[g_id]),
                .uses_fp_rs2    (id_uses_fp_rs2[g_id]),
                .uses_fp_rs3    (id_uses_fp_rs3[g_id]),
                .csr_op_valid   (id_csr_op_valid[g_id]),
                .csr_cmd        (id_csr_cmd[g_id]),
                .csr_use_imm    (id_csr_use_imm[g_id]),
                .csr_we         (id_csr_we[g_id]),
                .sys_ecall      (id_sys_ecall[g_id]),
                .sys_ebreak     (id_sys_ebreak[g_id]),
                .sys_mret       (id_sys_mret[g_id]),
                .sys_sret       (id_sys_sret[g_id]),
                .sys_wfi        (id_sys_wfi[g_id]),
                .sys_sfence_vma (id_sys_sfence_vma[g_id]),
                .sys_fence_i    (id_sys_fence_i[g_id]),
                .illegal_instr  (id_illegal_instr[g_id])
            );

            ALUControl u_alu_ctrl (
                .funct7  (id_funct7[g_id]),
                .funct3  (id_funct3[g_id]),
                .ALUOp   (id_aluOp[g_id]),
                .opcode  (id_opcode[g_id]),
                .fpuOp   (id_fpuOp[g_id]),
                .ALUCtrl (id_ALUCtrl[g_id]),
                .FPUCtrl (id_FPUCtrl[g_id])
            );

            SignExtend u_sext (
                .instr   (id_instr[g_id][31:7]),
                .ImmSrc  (id_ImmSrc[g_id]),
                .imm_out (id_imm[g_id])
            );

            assign id_valid_fpu_op[g_id] = id_fpuOp[g_id] && (id_FPUCtrl[g_id] != FPU_INVALID);

            always_comb begin
                if (fb_deq_exc_valid[g_id]) begin
                    id_exc_valid[g_id] = 1'b1;
                    id_exc_cause[g_id] = fb_deq_exc_cause[g_id*4 +: 4];
                    id_exc_tval[g_id]  = id_pc[g_id];
                end else if (id_illegal_instr[g_id] || (id_fpuOp[g_id] && !id_valid_fpu_op[g_id])) begin
                    id_exc_valid[g_id] = 1'b1;
                    id_exc_cause[g_id] = 4'd2; // Illegal Instruction
                    id_exc_tval[g_id]  = id_instr[g_id];
                end else if (id_sys_ebreak[g_id]) begin
                    id_exc_valid[g_id] = 1'b1;
                    id_exc_cause[g_id] = 4'd3; // Breakpoint
                    id_exc_tval[g_id]  = id_pc[g_id];
                end else begin
                    id_exc_valid[g_id] = 1'b0;
                    id_exc_cause[g_id] = 4'd0;
                    id_exc_tval[g_id]  = 32'h0;
                end
            end

            assign id_is_load[g_id]      = !id_exc_valid[g_id] && (id_ResultSrc[g_id] == 3'b001);
            assign id_is_store[g_id]     = !id_exc_valid[g_id] && id_memWrite[g_id];
            assign id_is_mem[g_id]       = id_is_load[g_id] || id_is_store[g_id];
            assign id_is_fp_op[g_id]     = !id_exc_valid[g_id] && id_valid_fpu_op[g_id];
            assign id_is_branch[g_id]    = !id_exc_valid[g_id] && (id_branch[g_id] || id_jump[g_id]);
            assign id_is_fence[g_id]     = !id_exc_valid[g_id] && (id_opcode[g_id] == 7'b0001111) && (id_funct3[g_id] == 3'b000);
            assign id_is_serial_op[g_id] = !id_exc_valid[g_id] && (
                                            id_csr_op_valid[g_id]   || id_sys_ecall[g_id] ||
                                            id_sys_mret[g_id]       || id_sys_sret[g_id]  ||
                                            id_sys_wfi[g_id]        || id_sys_sfence_vma[g_id] ||
                                            id_sys_fence_i[g_id]    || id_is_fence[g_id]);
            assign id_btb_false_pos[g_id]= !id_exc_valid[g_id] && !id_is_branch[g_id] && fb_deq_pred_taken[g_id];
            assign id_is_serial[g_id]    = id_is_serial_op[g_id] || id_btb_false_pos[g_id];
            assign id_is_int_op[g_id]    = !id_exc_valid[g_id] && !id_is_mem[g_id] &&
                                           !id_is_fp_op[g_id]  && !id_is_serial_op[g_id];
            assign id_is_muldiv[g_id]    = id_is_int_op[g_id] && (id_opcode[g_id] == 7'b0110011) &&
                                           (id_funct7[g_id] == 7'b0000001);
            assign id_is_lui[g_id]       = (id_opcode[g_id] == 7'b0110111);
            assign id_is_auipc[g_id]     = (id_opcode[g_id] == 7'b0010111);
            assign id_is_jal[g_id]       = (id_opcode[g_id] == 7'b1101111);
            assign id_is_jalr[g_id]      = (id_opcode[g_id] == 7'b1100111);

            always_comb begin
                logic rd_link, rs1_link;
                rd_link  = (id_rd[g_id]  == 5'd1) || (id_rd[g_id]  == 5'd5);
                rs1_link = (id_rs1[g_id] == 5'd1) || (id_rs1[g_id] == 5'd5);
                if (id_branch[g_id]) begin
                    id_br_type[g_id] = BR_COND;
                end else if (id_is_jal[g_id]) begin
                    id_br_type[g_id] = rd_link ? BR_CALL : BR_JAL;
                end else if (id_is_jalr[g_id]) begin
                    if (rd_link)                            id_br_type[g_id] = BR_CALL;
                    else if (rs1_link && id_rd[g_id] == 5'd0) id_br_type[g_id] = BR_RET;
                    else                                    id_br_type[g_id] = BR_JAL;
                end else begin
                    id_br_type[g_id] = BR_COND;
                end
            end
        end
    endgenerate

    // Truncate FetchBuffer dequeue count so every bundle has:
    //   <= 2 mem ops, <= 2 FP ops, <= 1 branch/jump, and stops after any memory/icache barrier
    logic [3:0] id_bundle_valid;
    logic [2:0] id_bundle_cnt;
    always_comb begin
        logic [2:0] m_cnt, f_cnt, b_cnt;
        logic       stop;
        m_cnt           = 3'd0;
        f_cnt           = 3'd0;
        b_cnt           = 3'd0;
        stop            = 1'b0;
        id_bundle_valid = 4'b0000;
        id_bundle_cnt   = 3'd0;
        for (int k = 0; k < 4; k++) begin
            if (!stop && fb_deq_valid[k]) begin
                if ((m_cnt + {2'b00, id_is_mem[k]}    <= 3'd2) &&
                    (f_cnt + {2'b00, id_is_fp_op[k]}  <= 3'd2) &&
                    (b_cnt + {2'b00, id_is_branch[k]} <= 3'd1)) begin
                    id_bundle_valid[k] = 1'b1;
                    id_bundle_cnt      = id_bundle_cnt + 3'd1;
                    m_cnt = m_cnt + {2'b00, id_is_mem[k]};
                    f_cnt = f_cnt + {2'b00, id_is_fp_op[k]};
                    b_cnt = b_cnt + {2'b00, id_is_branch[k]};
                    if (id_is_fence[k] || id_sys_sfence_vma[k] || id_sys_fence_i[k]) begin
                        stop = 1'b1;
                    end
                end else begin
                    stop = 1'b1;
                end
            end else begin
                stop = 1'b1;
            end
        end
    end

    // =========================================================================
    // 4. ID -> RN Pipeline Register & Stage 4 (RN): 2-Way SMT RenameUnit
    // =========================================================================
    logic        rn_hart_q;
    logic [3:0]  rn_valid_q;
    logic [31:0] rn_pc_q            [0:3];
    logic [31:0] rn_instr_q         [0:3];
    logic [31:0] rn_imm_q           [0:3];
    logic [4:0]  rn_rs1_arch_q      [0:3];
    logic [4:0]  rn_rs2_arch_q      [0:3];
    logic [4:0]  rn_rs3_arch_q      [0:3];
    logic [4:0]  rn_rd_arch_q       [0:3];
    logic [2:0]  rn_funct3_q        [0:3];
    logic [4:0]  rn_alu_op_q        [0:3];
    logic [4:0]  rn_fpu_ctrl_q      [0:3];
    logic [3:0]  rn_alu_src_q;
    logic [3:0]  rn_fp_prec_q;
    logic [3:0]  rn_uses_rs1_q;
    logic [3:0]  rn_uses_rs2_q;
    logic [3:0]  rn_uses_rs3_q;
    logic [3:0]  rn_rs1_is_fp_q;
    logic [3:0]  rn_rs2_is_fp_q;
    logic [3:0]  rn_rd_we_q;
    logic [3:0]  rn_rd_is_fp_q;
    logic [3:0]  rn_is_load_q;
    logic [3:0]  rn_is_store_q;
    logic [3:0]  rn_is_mem_q;
    logic [3:0]  rn_is_fp_op_q;
    logic [3:0]  rn_is_int_op_q;
    logic [3:0]  rn_is_branch_q;
    logic [3:0]  rn_is_muldiv_q;
    logic [3:0]  rn_is_lui_q;
    logic [3:0]  rn_is_auipc_q;
    logic [3:0]  rn_is_jal_q;
    logic [3:0]  rn_is_jalr_q;
    logic [1:0]  rn_br_type_q       [0:3];
    logic [3:0]  rn_pred_taken_q;
    logic [31:0] rn_pred_target_q   [0:3];
    logic [9:0]  rn_ghr_q           [0:3];
    logic [2:0]  rn_ras_tos_q       [0:3];
    logic [3:0]  rn_ras_cnt_q       [0:3];
    logic [3:0]  rn_is_serial_op_q;
    logic [3:0]  rn_btb_false_pos_q;
    logic [3:0]  rn_is_serial_q;
    logic [3:0]  rn_is_csr_q;
    logic [1:0]  rn_csr_cmd_q       [0:3];
    logic [3:0]  rn_csr_use_imm_q;
    logic [3:0]  rn_csr_we_q;
    logic [3:0]  rn_is_ecall_q;
    logic [3:0]  rn_is_mret_q;
    logic [3:0]  rn_is_sret_q;
    logic [3:0]  rn_is_wfi_q;
    logic [3:0]  rn_is_sfence_q;
    logic [3:0]  rn_is_fence_i_q;
    logic [3:0]  rn_is_fence_q;
    logic [3:0]  rn_exc_valid_q;
    logic [3:0]  rn_exc_cause_q     [0:3];
    logic [31:0] rn_exc_tval_q      [0:3];

    logic        rn_ready;
    logic [3:0]  rn_out_valid;
    logic [27:0] rn_prs1;
    logic [27:0] rn_prs2;
    logic [27:0] rn_prs3;
    logic [27:0] rn_prd_new;
    logic [27:0] rn_prd_old;
    logic [3:0]  rn_alloc_rd;
    logic [7:0]  rn_ckpt_id;
    logic [15:0] rn_ckpt_mask;
    logic        rn_stall_fl_empty;
    logic        rn_stall_ckpt_full;
    logic [6:0]  rn_int_fl_free_cnt;
    logic [6:0]  rn_fp_fl_free_cnt;
    logic [7:0]  rn_ckpt_busy_out;

    logic        rn_disp_can_accept;
    wire         rn_flushed       = (rn_valid_q != 4'b0000) &&
                                    (full_flush_h[rn_hart_q] || (br_mispred_fire && (br_resolve_hart == rn_hart_q)));
    wire         id_rn_can_accept = (rn_valid_q == 4'b0000) || rn_ready || rn_flushed;
    assign       id_advance       = (id_bundle_valid != 4'b0000) && id_rn_can_accept &&
                                    !full_flush_h[id_sel_hart] && !(br_mispred_fire && (br_resolve_hart == id_sel_hart));
    assign       fb_deq_ready_cnt = id_advance ? id_bundle_cnt : 3'd0;

    always_ff @(posedge clk) begin
        if (reset) begin
            rn_valid_q <= 4'b0000;
            rn_hart_q  <= 1'b0;
        end else if (id_rn_can_accept) begin
            rn_valid_q <= id_advance ? id_bundle_valid : 4'b0000;
            if (id_advance) rn_hart_q <= id_sel_hart;
            for (int k = 0; k < 4; k++) begin
                if (id_advance && id_bundle_valid[k]) begin
                    rn_pc_q[k]           <= id_pc[k];
                    rn_instr_q[k]        <= id_instr[k];
                    rn_imm_q[k]          <= id_imm[k];
                    rn_rs1_arch_q[k]     <= id_rs1[k];
                    rn_rs2_arch_q[k]     <= id_rs2[k];
                    rn_rs3_arch_q[k]     <= id_rs3[k];
                    rn_rd_arch_q[k]      <= id_rd[k];
                    rn_funct3_q[k]       <= id_funct3[k];
                    rn_alu_op_q[k]       <= id_ALUCtrl[k];
                    rn_fpu_ctrl_q[k]     <= id_FPUCtrl[k];
                    rn_alu_src_q[k]      <= id_aluSrc[k];
                    rn_fp_prec_q[k]      <= id_fpPrecision[k];
                    rn_uses_rs1_q[k]     <= id_uses_int_rs1[k] || id_uses_fp_rs1[k];
                    rn_uses_rs2_q[k]     <= id_uses_int_rs2[k] || id_uses_fp_rs2[k];
                    rn_uses_rs3_q[k]     <= id_uses_fp_rs3[k];
                    rn_rs1_is_fp_q[k]    <= id_uses_fp_rs1[k];
                    rn_rs2_is_fp_q[k]    <= id_uses_fp_rs2[k];
                    rn_rd_we_q[k]        <= !id_exc_valid[k] && (id_regWrite[k] || id_FpRegWrite[k]);
                    rn_rd_is_fp_q[k]     <= !id_exc_valid[k] && id_FpRegWrite[k];
                    rn_is_load_q[k]      <= id_is_load[k];
                    rn_is_store_q[k]     <= id_is_store[k];
                    rn_is_mem_q[k]       <= id_is_mem[k];
                    rn_is_fp_op_q[k]     <= id_is_fp_op[k];
                    rn_is_int_op_q[k]    <= id_is_int_op[k];
                    rn_is_branch_q[k]    <= id_is_branch[k];
                    rn_is_muldiv_q[k]    <= id_is_muldiv[k];
                    rn_is_lui_q[k]       <= id_is_lui[k];
                    rn_is_auipc_q[k]     <= id_is_auipc[k];
                    rn_is_jal_q[k]       <= id_is_jal[k];
                    rn_is_jalr_q[k]      <= id_is_jalr[k];
                    rn_br_type_q[k]      <= id_br_type[k];
                    rn_pred_taken_q[k]   <= fb_deq_pred_taken[k];
                    rn_pred_target_q[k]  <= fb_deq_pred_target[k*32 +: 32];
                    rn_ghr_q[k]          <= fb_deq_ghr[k*10 +: 10];
                    rn_ras_tos_q[k]      <= fb_deq_ras_tos[k*3 +: 3];
                    rn_ras_cnt_q[k]      <= fb_deq_ras_cnt[k*4 +: 4];
                    rn_is_serial_op_q[k] <= id_is_serial_op[k];
                    rn_btb_false_pos_q[k]<= id_btb_false_pos[k];
                    rn_is_serial_q[k]    <= id_is_serial[k];
                    rn_is_csr_q[k]       <= !id_exc_valid[k] && id_csr_op_valid[k];
                    rn_csr_cmd_q[k]      <= id_csr_cmd[k];
                    rn_csr_use_imm_q[k]  <= id_csr_use_imm[k];
                    rn_csr_we_q[k]       <= id_csr_we[k];
                    rn_is_ecall_q[k]     <= !id_exc_valid[k] && id_sys_ecall[k];
                    rn_is_mret_q[k]      <= !id_exc_valid[k] && id_sys_mret[k];
                    rn_is_sret_q[k]      <= !id_exc_valid[k] && id_sys_sret[k];
                    rn_is_wfi_q[k]       <= !id_exc_valid[k] && id_sys_wfi[k];
                    rn_is_sfence_q[k]    <= !id_exc_valid[k] && id_sys_sfence_vma[k];
                    rn_is_fence_i_q[k]   <= !id_exc_valid[k] && id_sys_fence_i[k];
                    rn_is_fence_q[k]     <= id_is_fence[k];
                    rn_exc_valid_q[k]    <= id_exc_valid[k];
                    rn_exc_cause_q[k]    <= id_exc_cause[k];
                    rn_exc_tval_q[k]     <= id_exc_tval[k];
                end
            end
        end
    end

    // Pack architectural register indices for RenameUnit
    wire [19:0] rn_rs1_arch_pk = {rn_rs1_arch_q[3], rn_rs1_arch_q[2], rn_rs1_arch_q[1], rn_rs1_arch_q[0]};
    wire [19:0] rn_rs2_arch_pk = {rn_rs2_arch_q[3], rn_rs2_arch_q[2], rn_rs2_arch_q[1], rn_rs2_arch_q[0]};
    wire [19:0] rn_rs3_arch_pk = {rn_rs3_arch_q[3], rn_rs3_arch_q[2], rn_rs3_arch_q[1], rn_rs3_arch_q[0]};
    wire [19:0] rn_rd_arch_pk  = {rn_rd_arch_q[3],  rn_rd_arch_q[2],  rn_rd_arch_q[1],  rn_rd_arch_q[0]};

    // ROB commit wires feeding RenameUnit (declared before u_rename)
    logic [3:0]   rob_comm_valid;
    logic [2:0]   rob_comm_count;
    logic [23:0]  rob_comm_rob_idx;
    logic [127:0] rob_comm_pc;
    logic [3:0]   rob_comm_rd_we;
    logic [3:0]   rob_comm_rd_is_fp;
    logic [19:0]  rob_comm_rd_arch;
    logic [27:0]  rob_comm_prd_new;
    logic [27:0]  rob_comm_prd_old;
    logic [3:0]   rob_comm_is_store;
    logic [3:0]   rob_comm_is_branch;
    logic [4:0]   rob_comm_fflags;

    RenameUnit #(
        .INT_PRF_ENTRIES (96),
        .FP_PRF_ENTRIES  (96),
        .NUM_CKPTS       (4),
        .NUM_HARTS       (2)
    ) u_rename (
        .clk                (clk),
        .reset              (reset),
        .rn_hart            (rn_hart_q),
        .rn_valid           (rn_valid_q),
        .rn_disp_ready      (rn_disp_can_accept),
        .rn_rs1_arch        (rn_rs1_arch_pk),
        .rn_rs2_arch        (rn_rs2_arch_pk),
        .rn_rs3_arch        (rn_rs3_arch_pk),
        .rn_rd_arch         (rn_rd_arch_pk),
        .rn_rs1_is_fp       (rn_rs1_is_fp_q),
        .rn_rs2_is_fp       (rn_rs2_is_fp_q),
        .rn_rs3_valid       (rn_uses_rs3_q),
        .rn_rd_we           (rn_rd_we_q),
        .rn_rd_is_fp        (rn_rd_is_fp_q),
        .rn_is_branch       (rn_is_branch_q),
        .rn_ready           (rn_ready),
        .rn_out_valid       (rn_out_valid),
        .rn_prs1            (rn_prs1),
        .rn_prs2            (rn_prs2),
        .rn_prs3            (rn_prs3),
        .rn_prd_new         (rn_prd_new),
        .rn_prd_old         (rn_prd_old),
        .rn_alloc_rd        (rn_alloc_rd),
        .rn_ckpt_id         (rn_ckpt_id),
        .rn_ckpt_mask       (rn_ckpt_mask),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .comm_hart          (rob_comm_hart),
        .comm_valid         (rob_comm_valid),
        .comm_rd_we         (rob_comm_rd_we),
        .comm_rd_is_fp      (rob_comm_rd_is_fp),
        .comm_rd_arch       (rob_comm_rd_arch),
        .comm_prd_new       (rob_comm_prd_new),
        .comm_prd_old       (rob_comm_prd_old),
        .trap_flush_valid   (full_flush_any),
        .trap_flush_hart    (rob_comm_hart),
        .stall_fl_empty     (rn_stall_fl_empty),
        .stall_ckpt_full    (rn_stall_ckpt_full),
        .int_fl_free_cnt    (rn_int_fl_free_cnt),
        .fp_fl_free_cnt     (rn_fp_fl_free_cnt),
        .ckpt_busy_out      (rn_ckpt_busy_out)
    );

    // BranchPredictor 1-port checkpoint save (guaranteed <= 1 branch per bundle)
    always_comb begin
        bp_ckpt_save_en      = 1'b0;
        bp_ckpt_save_hart    = rn_hart_q;
        bp_ckpt_save_id      = 2'd0;
        bp_ckpt_save_ghr     = 10'd0;
        bp_ckpt_save_ras_tos = 3'd0;
        bp_ckpt_save_ras_cnt = 4'd0;
        for (int k = 0; k < 4; k++) begin
            if (rn_out_valid[k] && rn_is_branch_q[k]) begin
                bp_ckpt_save_en      = 1'b1;
                bp_ckpt_save_id      = rn_ckpt_id[k*2 +: 2];
                bp_ckpt_save_ghr     = rn_ghr_q[k];
                bp_ckpt_save_ras_tos = rn_ras_tos_q[k];
                bp_ckpt_save_ras_cnt = rn_ras_cnt_q[k];
            end
        end
    end

    // =========================================================================
    // 5. RN -> DISP Pipeline Register & Stage 5 (DISP): Busy Tables + Allocation
    // =========================================================================
    logic        disp_hart_q;
    logic [3:0]  disp_valid_q;
    logic [31:0] disp_pc_q            [0:3];
    logic [31:0] disp_instr_q         [0:3];
    logic [31:0] disp_imm_q           [0:3];
    logic [4:0]  disp_rs2_arch_q      [0:3];
    logic [4:0]  disp_rd_arch_q       [0:3];
    logic [2:0]  disp_funct3_q        [0:3];
    logic [4:0]  disp_alu_op_q        [0:3];
    logic [4:0]  disp_fpu_ctrl_q      [0:3];
    logic [3:0]  disp_alu_src_q;
    logic [3:0]  disp_fp_prec_q;
    logic [3:0]  disp_uses_rs1_q;
    logic [3:0]  disp_uses_rs2_q;
    logic [3:0]  disp_uses_rs3_q;
    logic [3:0]  disp_rs1_is_fp_q;
    logic [3:0]  disp_rs2_is_fp_q;
    logic [3:0]  disp_rd_is_fp_q;
    logic [6:0]  disp_prs1_q          [0:3];
    logic [6:0]  disp_prs2_q          [0:3];
    logic [6:0]  disp_prs3_q          [0:3];
    logic [6:0]  disp_prd_new_q       [0:3];
    logic [6:0]  disp_prd_old_q       [0:3];
    logic [3:0]  disp_alloc_rd_q;
    logic [1:0]  disp_ckpt_id_q       [0:3];
    logic [3:0]  disp_bmask_q         [0:3];
    logic [3:0]  disp_is_load_q;
    logic [3:0]  disp_is_store_q;
    logic [3:0]  disp_is_mem_q;
    logic [3:0]  disp_is_fp_op_q;
    logic [3:0]  disp_is_int_op_q;
    logic [3:0]  disp_is_branch_q;
    logic [3:0]  disp_is_muldiv_q;
    logic [3:0]  disp_is_lui_q;
    logic [3:0]  disp_is_auipc_q;
    logic [3:0]  disp_is_jal_q;
    logic [3:0]  disp_is_jalr_q;
    logic [1:0]  disp_br_type_q       [0:3];
    logic [3:0]  disp_pred_taken_q;
    logic [31:0] disp_pred_target_q   [0:3];
    logic [9:0]  disp_ghr_q           [0:3];
    logic [3:0]  disp_is_serial_op_q;
    logic [3:0]  disp_btb_false_pos_q;
    logic [3:0]  disp_is_serial_q;
    logic [3:0]  disp_is_csr_q;
    logic [1:0]  disp_csr_cmd_q       [0:3];
    logic [3:0]  disp_csr_use_imm_q;
    logic [3:0]  disp_csr_we_q;
    logic [3:0]  disp_is_ecall_q;
    logic [3:0]  disp_is_mret_q;
    logic [3:0]  disp_is_sret_q;
    logic [3:0]  disp_is_wfi_q;
    logic [3:0]  disp_is_sfence_q;
    logic [3:0]  disp_is_fence_i_q;
    logic [3:0]  disp_is_fence_q;
    logic [3:0]  disp_exc_valid_q;
    logic [3:0]  disp_exc_cause_q     [0:3];
    logic [31:0] disp_exc_tval_q      [0:3];

    // Downstream DISP readiness (all pure registered signals + per-hart barrier fence)
    logic       iq_int_disp_ready;
    logic       iq_fp_disp_ready;
    logic       iq_mem_disp_ready;
    logic [3:0] barrier_bmask_q [0:1];

    wire disp_flushed        = (disp_valid_q != 4'b0000) &&
                               (full_flush_h[disp_hart_q] || (br_mispred_fire && (br_resolve_hart == disp_hart_q)));
    wire disp_all_ready      = !barrier_inflight_q[disp_hart_q] && rob_alloc_ready_h[disp_hart_q] &&
                               iq_int_disp_ready && iq_fp_disp_ready && iq_mem_disp_ready &&
                               lsq_disp_ready_h[disp_hart_q];
    assign rn_disp_can_accept = (disp_valid_q == 4'b0000) || disp_all_ready || disp_flushed;
    wire disp_fire           = (disp_valid_q != 4'b0000) && disp_all_ready && !disp_flushed;

    // Hold younger dispatches behind per-hart in-flight FENCE / SFENCE.VMA / FENCE.I barriers
    always_ff @(posedge clk) begin
        if (reset) begin
            barrier_inflight_q <= 2'b00;
            barrier_bmask_q[0] <= 4'b0000;
            barrier_bmask_q[1] <= 4'b0000;
        end else begin
            for (int h = 0; h < 2; h++) begin
                if (full_flush_h[h]) begin
                    barrier_inflight_q[h] <= 1'b0;
                    barrier_bmask_q[h]    <= 4'b0000;
                end else if (br_mispred_fire && (br_resolve_hart == h[0]) &&
                             barrier_inflight_q[h] && ((barrier_bmask_q[h] & br_bit) != 4'b0000)) begin
                    barrier_inflight_q[h] <= 1'b0;
                    barrier_bmask_q[h]    <= 4'b0000;
                end else begin
                    if (br_clear_fire && (br_resolve_hart == h[0]) && barrier_inflight_q[h]) begin
                        barrier_bmask_q[h] <= barrier_bmask_q[h] & ~br_bit;
                    end
                    if (disp_fire && (disp_hart_q == h[0])) begin
                        for (int k = 0; k < 4; k++) begin
                            if (disp_valid_q[k] && (disp_is_fence_q[k] || disp_is_sfence_q[k] || disp_is_fence_i_q[k])) begin
                                barrier_inflight_q[h] <= 1'b1;
                                barrier_bmask_q[h]    <= (br_clear_fire && (br_resolve_hart == h[0]))
                                                         ? (disp_bmask_q[k] & ~br_bit) : disp_bmask_q[k];
                            end
                        end
                    end
                end
            end
        end
    end

    // Mask out a branch's own checkpoint bit from its own bmask (only strictly older branches remain)
    logic [3:0] rn_lane_bmask [0:3];
    always_comb begin
        logic [3:0] raw_bm;
        logic [3:0] self_bit;
        for (int k = 0; k < 4; k++) begin
            raw_bm   = rn_ckpt_mask[k*4 +: 4];
            self_bit = 4'b0001 << rn_ckpt_id[k*2 +: 2];
            rn_lane_bmask[k] = rn_is_branch_q[k] ? (raw_bm & ~self_bit) : raw_bm;
            if (br_clear_fire && (br_resolve_hart == rn_hart_q)) begin
                rn_lane_bmask[k] = rn_lane_bmask[k] & ~br_bit;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            disp_valid_q <= 4'b0000;
            disp_hart_q  <= 1'b0;
            for (int k = 0; k < 4; k++) disp_bmask_q[k] <= 4'b0000;
        end else if (rn_disp_can_accept) begin
            disp_valid_q <= rn_out_valid;
            if (rn_out_valid != 4'b0000) disp_hart_q <= rn_hart_q;
            for (int k = 0; k < 4; k++) begin
                if (rn_out_valid[k]) begin
                    disp_pc_q[k]            <= rn_pc_q[k];
                    disp_instr_q[k]         <= rn_instr_q[k];
                    disp_imm_q[k]           <= rn_imm_q[k];
                    disp_rs2_arch_q[k]      <= rn_rs2_arch_q[k];
                    disp_rd_arch_q[k]       <= rn_rd_arch_q[k];
                    disp_funct3_q[k]        <= rn_funct3_q[k];
                    disp_alu_op_q[k]        <= rn_alu_op_q[k];
                    disp_fpu_ctrl_q[k]      <= rn_fpu_ctrl_q[k];
                    disp_alu_src_q[k]       <= rn_alu_src_q[k];
                    disp_fp_prec_q[k]       <= rn_fp_prec_q[k];
                    disp_uses_rs1_q[k]      <= rn_uses_rs1_q[k];
                    disp_uses_rs2_q[k]      <= rn_uses_rs2_q[k];
                    disp_uses_rs3_q[k]      <= rn_uses_rs3_q[k];
                    disp_rs1_is_fp_q[k]     <= rn_rs1_is_fp_q[k];
                    disp_rs2_is_fp_q[k]     <= rn_rs2_is_fp_q[k];
                    disp_rd_is_fp_q[k]      <= rn_rd_is_fp_q[k];
                    disp_prs1_q[k]          <= rn_prs1[k*7 +: 7];
                    disp_prs2_q[k]          <= rn_prs2[k*7 +: 7];
                    disp_prs3_q[k]          <= rn_prs3[k*7 +: 7];
                    disp_prd_new_q[k]       <= rn_prd_new[k*7 +: 7];
                    disp_prd_old_q[k]       <= rn_prd_old[k*7 +: 7];
                    disp_alloc_rd_q[k]      <= rn_alloc_rd[k];
                    disp_ckpt_id_q[k]       <= rn_ckpt_id[k*2 +: 2];
                    disp_bmask_q[k]         <= rn_lane_bmask[k];
                    disp_is_load_q[k]       <= rn_is_load_q[k];
                    disp_is_store_q[k]      <= rn_is_store_q[k];
                    disp_is_mem_q[k]        <= rn_is_mem_q[k];
                    disp_is_fp_op_q[k]      <= rn_is_fp_op_q[k];
                    disp_is_int_op_q[k]     <= rn_is_int_op_q[k];
                    disp_is_branch_q[k]     <= rn_is_branch_q[k];
                    disp_is_muldiv_q[k]     <= rn_is_muldiv_q[k];
                    disp_is_lui_q[k]        <= rn_is_lui_q[k];
                    disp_is_auipc_q[k]      <= rn_is_auipc_q[k];
                    disp_is_jal_q[k]        <= rn_is_jal_q[k];
                    disp_is_jalr_q[k]       <= rn_is_jalr_q[k];
                    disp_br_type_q[k]       <= rn_br_type_q[k];
                    disp_pred_taken_q[k]    <= rn_pred_taken_q[k];
                    disp_pred_target_q[k]   <= rn_pred_target_q[k];
                    disp_ghr_q[k]           <= rn_ghr_q[k];
                    disp_is_serial_op_q[k]  <= rn_is_serial_op_q[k];
                    disp_btb_false_pos_q[k] <= rn_btb_false_pos_q[k];
                    disp_is_serial_q[k]     <= rn_is_serial_q[k];
                    disp_is_csr_q[k]        <= rn_is_csr_q[k];
                    disp_csr_cmd_q[k]       <= rn_csr_cmd_q[k];
                    disp_csr_use_imm_q[k]   <= rn_csr_use_imm_q[k];
                    disp_csr_we_q[k]        <= rn_csr_we_q[k];
                    disp_is_ecall_q[k]      <= rn_is_ecall_q[k];
                    disp_is_mret_q[k]       <= rn_is_mret_q[k];
                    disp_is_sret_q[k]       <= rn_is_sret_q[k];
                    disp_is_wfi_q[k]        <= rn_is_wfi_q[k];
                    disp_is_sfence_q[k]     <= rn_is_sfence_q[k];
                    disp_is_fence_i_q[k]    <= rn_is_fence_i_q[k];
                    disp_is_fence_q[k]      <= rn_is_fence_q[k];
                    disp_exc_valid_q[k]     <= rn_exc_valid_q[k];
                    disp_exc_cause_q[k]     <= rn_exc_cause_q[k];
                    disp_exc_tval_q[k]      <= rn_exc_tval_q[k];
                end
            end
        end else if (br_clear_fire && (br_resolve_hart == disp_hart_q)) begin
            // Stalled in DISP: still clear resolved branch checkpoint bit for disp_hart_q
            for (int k = 0; k < 4; k++) begin
                disp_bmask_q[k] <= disp_bmask_q[k] & ~br_bit;
            end
        end
    end

    // --- 9-Port CDB Wakeup Bus (declared here for Busy Table & IQs) ---
    localparam int NUM_WAKEUP = 9;
    logic [NUM_WAKEUP-1:0]   wakeup_valid;
    logic [NUM_WAKEUP-1:0]   wakeup_is_fp;
    logic [NUM_WAKEUP*7-1:0] wakeup_tag;

    // --- Per-Hart-Tracked PRF Busy Tables (96 INT, 96 FP; p0 always ready) ---
    logic [95:0] busy_int_q;
    logic [95:0] busy_int_hart_q;
    logic [95:0] busy_fp_q;
    logic [95:0] busy_fp_hart_q;

    always_ff @(posedge clk) begin
        if (reset) begin
            busy_int_q      <= 96'b0;
            busy_int_hart_q <= 96'b0;
            busy_fp_q       <= 96'b0;
            busy_fp_hart_q  <= 96'b0;
        end else begin
            // 1. Clear busy bits owned by any hart taking a full flush (leaves sibling intact)
            for (int p = 0; p < 96; p++) begin
                if (busy_int_q[p] && full_flush_h[busy_int_hart_q[p]]) begin
                    busy_int_q[p] <= 1'b0;
                end
                if (busy_fp_q[p] && full_flush_h[busy_fp_hart_q[p]]) begin
                    busy_fp_q[p] <= 1'b0;
                end
            end

            // 2. Clear busy bits on CDB wakeup broadcast
            for (int w = 0; w < NUM_WAKEUP; w++) begin
                if (wakeup_valid[w]) begin
                    if (wakeup_is_fp[w]) begin
                        busy_fp_q[wakeup_tag[w*7 +: 7]] <= 1'b0;
                    end else if (wakeup_tag[w*7 +: 7] != 7'd0) begin
                        busy_int_q[wakeup_tag[w*7 +: 7]] <= 1'b0;
                    end
                end
            end

            // 3. Set busy bits on DISP allocation (recording owning hart)
            if (disp_fire) begin
                for (int k = 0; k < 4; k++) begin
                    if (disp_valid_q[k] && disp_alloc_rd_q[k] && !disp_exc_valid_q[k]) begin
                        if (disp_rd_is_fp_q[k]) begin
                            busy_fp_q[disp_prd_new_q[k]]      <= 1'b1;
                            busy_fp_hart_q[disp_prd_new_q[k]] <= disp_hart_q;
                        end else if (disp_prd_new_q[k] != 7'd0) begin
                            busy_int_q[disp_prd_new_q[k]]      <= 1'b1;
                            busy_int_hart_q[disp_prd_new_q[k]] <= disp_hart_q;
                        end
                    end
                end
            end

            busy_int_q[0] <= 1'b0; // p0 (x0) always ready
        end
    end

    // Compute initial source readiness in DISP (with intra-bundle RAW + same-cycle CDB bypass)
    logic [3:0] disp_src1_rdy;
    logic [3:0] disp_src2_rdy;
    logic [3:0] disp_src3_rdy;

    always_comb begin
        logic       raw1, raw2, raw3;
        logic       wu1, wu2, wu3;
        logic       b1, b2, b3;
        logic [6:0] s1, s2, s3;
        logic [6:0] wtag;

        for (int k = 0; k < 4; k++) begin
            s1   = disp_prs1_q[k];
            s2   = disp_prs2_q[k];
            s3   = disp_prs3_q[k];
            raw1 = 1'b0;
            raw2 = 1'b0;
            raw3 = 1'b0;

            for (int j = 0; j < k; j++) begin
                if (disp_valid_q[j] && disp_alloc_rd_q[j] && !disp_exc_valid_q[j]) begin
                    if ((disp_rd_is_fp_q[j] == disp_rs1_is_fp_q[k]) && (disp_prd_new_q[j] == s1)) raw1 = 1'b1;
                    if ((disp_rd_is_fp_q[j] == disp_rs2_is_fp_q[k]) && (disp_prd_new_q[j] == s2)) raw2 = 1'b1;
                    if ( disp_rd_is_fp_q[j]                         && (disp_prd_new_q[j] == s3)) raw3 = 1'b1;
                end
            end

            wu1 = 1'b0;
            wu2 = 1'b0;
            wu3 = 1'b0;
            for (int w = 0; w < NUM_WAKEUP; w++) begin
                wtag = wakeup_tag[w*7 +: 7];
                if (wakeup_valid[w]) begin
                    if ((wakeup_is_fp[w] == disp_rs1_is_fp_q[k]) && (wtag == s1)) wu1 = 1'b1;
                    if ((wakeup_is_fp[w] == disp_rs2_is_fp_q[k]) && (wtag == s2)) wu2 = 1'b1;
                    if ( wakeup_is_fp[w]                         && (wtag == s3)) wu3 = 1'b1;
                end
            end

            b1 = disp_rs1_is_fp_q[k] ? busy_fp_q[s1] : busy_int_q[s1];
            b2 = disp_rs2_is_fp_q[k] ? busy_fp_q[s2] : busy_int_q[s2];
            b3 = busy_fp_q[s3];

            if (!disp_uses_rs1_q[k] || (!disp_rs1_is_fp_q[k] && s1 == 7'd0)) disp_src1_rdy[k] = 1'b1;
            else if (raw1)                                                   disp_src1_rdy[k] = 1'b0;
            else                                                             disp_src1_rdy[k] = !b1 || wu1;

            if (!disp_uses_rs2_q[k] || (!disp_rs2_is_fp_q[k] && s2 == 7'd0)) disp_src2_rdy[k] = 1'b1;
            else if (raw2)                                                   disp_src2_rdy[k] = 1'b0;
            else                                                             disp_src2_rdy[k] = !b2 || wu2;

            if (!disp_uses_rs3_q[k]) disp_src3_rdy[k] = 1'b1;
            else if (raw3)           disp_src3_rdy[k] = 1'b0;
            else                     disp_src3_rdy[k] = !b3 || wu3;
        end
    end

    // --- ROB Per-Hart Head & Occupancy Wires ---
    logic [23:0]  rob_alloc_rob_idx;
    logic [11:0]  rob_head_idx_h;
    logic [1:0]   rob_head_valid_h;
    logic [1:0]   rob_head_ready_h;
    logic [1:0]   rob_head_is_serial_h;
    logic [63:0]  rob_head_pc_h;
    logic [11:0]  rob_count_h;
    logic [1:0]   rob_empty_h;
    logic [1:0]   rob_full_h;

    wire [5:0]  rob_head_idx_cm = rob_head_idx_h[rob_comm_hart*6 +: 6];
    wire [31:0] rob_head_pc_cm  = rob_head_pc_h[rob_comm_hart*32 +: 32];

    // Pack 4-wide ROB allocation inputs
    logic [127:0] rob_alloc_pc_pk;
    logic [19:0]  rob_alloc_rd_arch_pk;
    logic [27:0]  rob_alloc_prd_new_pk;
    logic [27:0]  rob_alloc_prd_old_pk;
    logic [7:0]   rob_alloc_ckpt_id_pk;
    logic [15:0]  rob_alloc_exc_cause_pk;
    logic [127:0] rob_alloc_exc_tval_pk;

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            rob_alloc_pc_pk[k*32 +: 32]        = disp_pc_q[k];
            rob_alloc_rd_arch_pk[k*5 +: 5]     = disp_rd_arch_q[k];
            rob_alloc_prd_new_pk[k*7 +: 7]     = disp_prd_new_q[k];
            rob_alloc_prd_old_pk[k*7 +: 7]     = disp_prd_old_q[k];
            rob_alloc_ckpt_id_pk[k*2 +: 2]     = disp_ckpt_id_q[k];
            rob_alloc_exc_cause_pk[k*4 +: 4]   = disp_exc_cause_q[k];
            rob_alloc_exc_tval_pk[k*32 +: 32]  = disp_exc_tval_q[k];
        end
    end

    // =========================================================================
    // 6. Compaction into IQ_INT (4-wide), IQ_FP (2-wide), IQ_MEM & LSQ (2-wide)
    // =========================================================================
    // --- A. IQ_INT (4-wide direct lane mapping) ---
    logic [3:0]               iq_int_disp_valid;
    logic [23:0]              iq_int_disp_rob_idx;
    logic [27:0]              iq_int_disp_prd;
    logic [3:0]               iq_int_disp_rd_we;
    logic [27:0]              iq_int_disp_src1_tag;
    logic [3:0]               iq_int_disp_src1_rdy;
    logic [27:0]              iq_int_disp_src2_tag;
    logic [3:0]               iq_int_disp_src2_rdy;
    logic [15:0]              iq_int_disp_port_mask;
    logic [7:0]               iq_int_disp_fu_class;
    logic [15:0]              iq_int_disp_bmask;
    logic [4*IQ_INT_PW-1:0]   iq_int_disp_payload;

    always_comb begin
        iq_int_payload_t pl;
        iq_int_disp_valid     = 4'b0000;
        iq_int_disp_rob_idx   = '0;
        iq_int_disp_prd       = '0;
        iq_int_disp_rd_we     = 4'b0000;
        iq_int_disp_src1_tag  = '0;
        iq_int_disp_src1_rdy  = 4'b1111;
        iq_int_disp_src2_tag  = '0;
        iq_int_disp_src2_rdy  = 4'b1111;
        iq_int_disp_port_mask = '0;
        iq_int_disp_fu_class  = '0;
        iq_int_disp_bmask     = '0;
        iq_int_disp_payload   = '0;

        for (int k = 0; k < 4; k++) begin
            iq_int_disp_valid[k]       = disp_fire && disp_valid_q[k] && disp_is_int_op_q[k];
            iq_int_disp_rob_idx[k*6 +: 6] = rob_alloc_rob_idx[k*6 +: 6];
            iq_int_disp_prd[k*7 +: 7]  = disp_prd_new_q[k];
            iq_int_disp_rd_we[k]       = disp_alloc_rd_q[k];
            iq_int_disp_src1_tag[k*7 +: 7] = disp_prs1_q[k];
            iq_int_disp_src1_rdy[k]    = disp_src1_rdy[k];
            iq_int_disp_src2_tag[k*7 +: 7] = disp_prs2_q[k];
            iq_int_disp_src2_rdy[k]    = disp_src2_rdy[k];
            iq_int_disp_bmask[k*4 +: 4] = disp_bmask_q[k];

            if (disp_is_branch_q[k]) begin
                iq_int_disp_port_mask[k*4 +: 4] = 4'b1000; // Port 3 (ALU3/Branch)
                iq_int_disp_fu_class[k*2 +: 2]  = 2'd1;
            end else if (disp_is_muldiv_q[k]) begin
                iq_int_disp_port_mask[k*4 +: 4] = 4'b0100; // Port 2 (ALU2/RV32M launch)
                iq_int_disp_fu_class[k*2 +: 2]  = 2'd2;
            end else begin
                iq_int_disp_port_mask[k*4 +: 4] = 4'b1111; // Any of ALU0..ALU3
                iq_int_disp_fu_class[k*2 +: 2]  = 2'd0;
            end

            pl                = '0;
            pl.pc             = disp_pc_q[k];
            pl.imm            = disp_imm_q[k];
            pl.alu_op         = disp_alu_op_q[k];
            pl.alu_src        = disp_alu_src_q[k];
            pl.is_lui         = disp_is_lui_q[k];
            pl.is_auipc       = disp_is_auipc_q[k];
            pl.is_muldiv      = disp_is_muldiv_q[k];
            pl.funct3         = disp_funct3_q[k];
            pl.br_en          = disp_is_branch_q[k];
            pl.br_is_jal      = disp_is_jal_q[k];
            pl.br_is_jalr     = disp_is_jalr_q[k];
            pl.br_pred_taken  = disp_pred_taken_q[k];
            pl.br_pred_target = disp_pred_target_q[k];
            pl.br_ckpt_id     = disp_ckpt_id_q[k];
            pl.br_type        = disp_br_type_q[k];
            pl.br_ghr         = disp_ghr_q[k];
            iq_int_disp_payload[k*IQ_INT_PW +: IQ_INT_PW] = pl;
        end
    end

    // --- B. IQ_FP (compact <= 2 FP lanes from disp_q[0..3]) ---
    logic [1:0]             iq_fp_disp_valid;
    logic [11:0]            iq_fp_disp_rob_idx;
    logic [13:0]            iq_fp_disp_prd;
    logic [1:0]             iq_fp_disp_rd_we;
    logic [1:0]             iq_fp_disp_rd_is_fp;
    logic [13:0]            iq_fp_disp_src1_tag;
    logic [1:0]             iq_fp_disp_src1_is_fp;
    logic [1:0]             iq_fp_disp_src1_rdy;
    logic [13:0]            iq_fp_disp_src2_tag;
    logic [1:0]             iq_fp_disp_src2_is_fp;
    logic [1:0]             iq_fp_disp_src2_rdy;
    logic [13:0]            iq_fp_disp_src3_tag;
    logic [1:0]             iq_fp_disp_src3_rdy;
    logic [3:0]             iq_fp_disp_port_mask;
    logic [3:0]             iq_fp_disp_fu_class;
    logic [7:0]             iq_fp_disp_bmask;
    logic [2*IQ_FP_PW-1:0]  iq_fp_disp_payload;

    always_comb begin
        logic [1:0]     fp_slot;
        logic           is_fma_op, is_div_op;
        iq_fp_payload_t fpl;

        fp_slot               = 2'd0;
        is_fma_op             = 1'b0;
        is_div_op             = 1'b0;
        fpl                   = '0;
        iq_fp_disp_valid      = 2'b00;
        iq_fp_disp_rob_idx    = '0;
        iq_fp_disp_prd        = '0;
        iq_fp_disp_rd_we      = 2'b00;
        iq_fp_disp_rd_is_fp   = 2'b00;
        iq_fp_disp_src1_tag   = '0;
        iq_fp_disp_src1_is_fp = 2'b00;
        iq_fp_disp_src1_rdy   = 2'b11;
        iq_fp_disp_src2_tag   = '0;
        iq_fp_disp_src2_is_fp = 2'b00;
        iq_fp_disp_src2_rdy   = 2'b11;
        iq_fp_disp_src3_tag   = '0;
        iq_fp_disp_src3_rdy   = 2'b11;
        iq_fp_disp_port_mask  = '0;
        iq_fp_disp_fu_class   = '0;
        iq_fp_disp_bmask      = '0;
        iq_fp_disp_payload    = '0;

        for (int k = 0; k < 4; k++) begin
            if (disp_fire && disp_valid_q[k] && disp_is_fp_op_q[k] && (fp_slot < 2'd2)) begin
                is_fma_op = (disp_fpu_ctrl_q[k] == FPU_FMUL) || (disp_fpu_ctrl_q[k][4:2] == 3'b100);
                is_div_op = (disp_fpu_ctrl_q[k] == FPU_FDIV) || (disp_fpu_ctrl_q[k] == FPU_FSQRT);

                iq_fp_disp_valid[fp_slot[0]]            = 1'b1;
                iq_fp_disp_rob_idx[fp_slot[0]*6 +: 6]   = rob_alloc_rob_idx[k*6 +: 6];
                iq_fp_disp_prd[fp_slot[0]*7 +: 7]       = disp_prd_new_q[k];
                iq_fp_disp_rd_we[fp_slot[0]]            = disp_alloc_rd_q[k];
                iq_fp_disp_rd_is_fp[fp_slot[0]]         = disp_rd_is_fp_q[k];
                iq_fp_disp_src1_tag[fp_slot[0]*7 +: 7]  = disp_prs1_q[k];
                iq_fp_disp_src1_is_fp[fp_slot[0]]       = disp_rs1_is_fp_q[k];
                iq_fp_disp_src1_rdy[fp_slot[0]]         = disp_src1_rdy[k];
                iq_fp_disp_src2_tag[fp_slot[0]*7 +: 7]  = disp_prs2_q[k];
                iq_fp_disp_src2_is_fp[fp_slot[0]]       = disp_rs2_is_fp_q[k];
                iq_fp_disp_src2_rdy[fp_slot[0]]         = disp_src2_rdy[k];
                iq_fp_disp_src3_tag[fp_slot[0]*7 +: 7]  = disp_prs3_q[k];
                iq_fp_disp_src3_rdy[fp_slot[0]]         = disp_src3_rdy[k];
                iq_fp_disp_bmask[fp_slot[0]*4 +: 4]     = disp_bmask_q[k];

                if (is_fma_op) begin
                    // FMA/FMUL must launch on Port 0 only (3R port)
                    iq_fp_disp_port_mask[fp_slot[0]*2 +: 2] = 2'b01;
                    iq_fp_disp_fu_class[fp_slot[0]*2 +: 2]  = 2'd1;
                end else if (is_div_op) begin
                    iq_fp_disp_port_mask[fp_slot[0]*2 +: 2] = 2'b11;
                    iq_fp_disp_fu_class[fp_slot[0]*2 +: 2]  = 2'd2;
                end else if (!disp_rs1_is_fp_q[k]) begin
                    // INT-to-FP ops (FMV.W.X / FCVT.*.W*) read PRF_INT via Port 0 only
                    iq_fp_disp_port_mask[fp_slot[0]*2 +: 2] = 2'b01;
                    iq_fp_disp_fu_class[fp_slot[0]*2 +: 2]  = 2'd0;
                end else begin
                    iq_fp_disp_port_mask[fp_slot[0]*2 +: 2] = 2'b11;
                    iq_fp_disp_fu_class[fp_slot[0]*2 +: 2]  = 2'd0;
                end

                fpl           = '0;
                fpl.fpu_ctrl  = disp_fpu_ctrl_q[k];
                fpl.funct3    = disp_funct3_q[k];
                fpl.fmt       = disp_fp_prec_q[k];
                fpl.rs2_subop = disp_rs2_arch_q[k][0];
                iq_fp_disp_payload[fp_slot[0]*IQ_FP_PW +: IQ_FP_PW] = fpl;

                fp_slot = fp_slot + 2'd1;
            end
        end
    end

    // --- C. LSQ & IQ_MEM (compact <= 2 memory lanes from disp_q[0..3]) ---
    logic [1:0]              lsq_disp_valid;
    logic [1:0]              lsq_disp_is_store;
    logic [11:0]             lsq_disp_rob_idx;
    logic [13:0]             lsq_disp_prd;
    logic [1:0]              lsq_disp_rd_we;
    logic [1:0]              lsq_disp_rd_is_fp;
    logic [5:0]              lsq_disp_funct3;
    logic [7:0]              lsq_disp_bmask;
    logic [7:0]              lsq_disp_idx;

    logic [13:0]             iq_mem_disp_src1_tag;
    logic [1:0]              iq_mem_disp_src1_rdy;
    logic [13:0]             iq_mem_disp_src2_tag;
    logic [1:0]              iq_mem_disp_src2_is_fp;
    logic [1:0]              iq_mem_disp_src2_rdy;
    logic [31:0]             iq_mem_disp_imm [0:1];
    logic [2*IQ_MEM_PW-1:0]  iq_mem_disp_payload;

    always_comb begin
        logic [1:0] mem_slot;
        mem_slot               = 2'd0;
        lsq_disp_valid         = 2'b00;
        lsq_disp_is_store      = 2'b00;
        lsq_disp_rob_idx       = '0;
        lsq_disp_prd           = '0;
        lsq_disp_rd_we         = 2'b00;
        lsq_disp_rd_is_fp      = 2'b00;
        lsq_disp_funct3        = '0;
        lsq_disp_bmask         = '0;
        iq_mem_disp_src1_tag   = '0;
        iq_mem_disp_src1_rdy   = 2'b11;
        iq_mem_disp_src2_tag   = '0;
        iq_mem_disp_src2_is_fp = 2'b00;
        iq_mem_disp_src2_rdy   = 2'b11;
        iq_mem_disp_imm[0]     = 32'h0;
        iq_mem_disp_imm[1]     = 32'h0;

        for (int k = 0; k < 4; k++) begin
            if (disp_fire && disp_valid_q[k] && disp_is_mem_q[k] && (mem_slot < 2'd2)) begin
                lsq_disp_valid[mem_slot[0]]            = 1'b1;
                lsq_disp_is_store[mem_slot[0]]         = disp_is_store_q[k];
                lsq_disp_rob_idx[mem_slot[0]*6 +: 6]   = rob_alloc_rob_idx[k*6 +: 6];
                lsq_disp_prd[mem_slot[0]*7 +: 7]       = disp_prd_new_q[k];
                lsq_disp_rd_we[mem_slot[0]]            = disp_alloc_rd_q[k];
                lsq_disp_rd_is_fp[mem_slot[0]]         = disp_is_store_q[k] ? disp_rs2_is_fp_q[k] : disp_rd_is_fp_q[k];
                lsq_disp_funct3[mem_slot[0]*3 +: 3]    = disp_funct3_q[k];
                lsq_disp_bmask[mem_slot[0]*4 +: 4]     = disp_bmask_q[k];

                iq_mem_disp_src1_tag[mem_slot[0]*7 +: 7] = disp_prs1_q[k];
                iq_mem_disp_src1_rdy[mem_slot[0]]        = disp_src1_rdy[k];
                iq_mem_disp_src2_tag[mem_slot[0]*7 +: 7] = disp_prs2_q[k];
                iq_mem_disp_src2_is_fp[mem_slot[0]]      = disp_rs2_is_fp_q[k];
                iq_mem_disp_src2_rdy[mem_slot[0]]        = disp_src2_rdy[k];
                iq_mem_disp_imm[mem_slot[0]]             = disp_imm_q[k];

                mem_slot = mem_slot + 2'd1;
            end
        end
    end

    always_comb begin
        iq_mem_payload_t mpl;
        for (int m = 0; m < 2; m++) begin
            mpl          = '0;
            mpl.is_store = lsq_disp_is_store[m];
            mpl.lsq_idx  = lsq_disp_idx[m*4 +: 4];
            mpl.imm      = iq_mem_disp_imm[m];
            iq_mem_disp_payload[m*IQ_MEM_PW +: IQ_MEM_PW] = mpl;
        end
    end

    // =========================================================================
    // 7. Stage 6 (ISS): Distributed Issue Queues (INT 20e, FP 16e, MEM 12e)
    // =========================================================================
    // INT IQ outputs (4-wide)
    logic [3:0]               iq_int_iss_valid;
    logic [23:0]              iq_int_iss_rob_idx;
    logic [27:0]              iq_int_iss_prd;
    logic [3:0]               iq_int_iss_rd_we;
    logic [3:0]               iq_int_iss_rd_is_fp_unused;
    logic [27:0]              iq_int_iss_src1_tag;
    logic [3:0]               iq_int_iss_src1_is_fp_unused;
    logic [27:0]              iq_int_iss_src2_tag;
    logic [3:0]               iq_int_iss_src2_is_fp_unused;
    logic [27:0]              iq_int_iss_src3_tag_unused;
    logic [7:0]               iq_int_iss_fu_class_unused;
    logic [15:0]              iq_int_iss_bmask;
    logic [4*IQ_INT_PW-1:0]   iq_int_iss_payload;
    logic [5:0]               iq_int_count;
    logic                     iq_int_empty, iq_int_full;

    // FP IQ outputs
    logic [1:0]               iq_fp_iss_valid;
    logic [11:0]              iq_fp_iss_rob_idx;
    logic [13:0]              iq_fp_iss_prd;
    logic [1:0]               iq_fp_iss_rd_we;
    logic [1:0]               iq_fp_iss_rd_is_fp;
    logic [13:0]              iq_fp_iss_src1_tag;
    logic [1:0]               iq_fp_iss_src1_is_fp_unused;
    logic [13:0]              iq_fp_iss_src2_tag;
    logic [1:0]               iq_fp_iss_src2_is_fp_unused;
    logic [13:0]              iq_fp_iss_src3_tag;
    logic [3:0]               iq_fp_iss_fu_class_unused;
    logic [7:0]               iq_fp_iss_bmask;
    logic [2*IQ_FP_PW-1:0]    iq_fp_iss_payload;
    logic [5:0]               iq_fp_count;
    logic                     iq_fp_empty, iq_fp_full;

    // MEM IQ outputs
    logic [0:0]               iq_mem_iss_valid;
    logic [5:0]               iq_mem_iss_rob_idx;
    logic [6:0]               iq_mem_iss_prd_unused;
    logic [0:0]               iq_mem_iss_rd_we_unused;
    logic [0:0]               iq_mem_iss_rd_is_fp_unused;
    logic [6:0]               iq_mem_iss_src1_tag;
    logic [0:0]               iq_mem_iss_src1_is_fp_unused;
    logic [6:0]               iq_mem_iss_src2_tag;
    logic [0:0]               iq_mem_iss_src2_is_fp;
    logic [6:0]               iq_mem_iss_src3_tag_unused;
    logic [1:0]               iq_mem_iss_fu_class_unused;
    logic [3:0]               iq_mem_iss_bmask;
    logic [IQ_MEM_PW-1:0]     iq_mem_iss_payload;
    logic [5:0]               iq_mem_count;
    logic                     iq_mem_empty, iq_mem_full;

    // Resource availability counts (adjusted for ops in-flight in RR stage)
    logic [2:0] eff_muldiv_free;
    logic [2:0] eff_acu_free;
    logic [2:0] eff_fma_free;
    logic [2:0] eff_div_free;
    logic       rr_mem_hold;

    IssueQueue #(
        .DEPTH      (20),
        .DISPATCH_W (4),
        .ISSUE_W    (4),
        .NUM_WAKEUP (NUM_WAKEUP),
        .TAG_W      (7),
        .PAYLOAD_W  (IQ_INT_PW)
    ) u_iq_int (
        .clk                (clk),
        .reset              (reset),
        .flush_hart         (full_flush_h),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .fu_avail_cnt       ({3'd0, eff_muldiv_free, 3'd1, 3'd4}),
        .wakeup_valid       (wakeup_valid),
        .wakeup_is_fp       (wakeup_is_fp),
        .wakeup_tag         (wakeup_tag),
        .disp_hart          (disp_hart_q),
        .disp_valid         (iq_int_disp_valid),
        .disp_ready         (iq_int_disp_ready),
        .disp_rob_idx       (iq_int_disp_rob_idx),
        .disp_prd           (iq_int_disp_prd),
        .disp_rd_we         (iq_int_disp_rd_we),
        .disp_rd_is_fp      (4'b0000),
        .disp_src1_tag      (iq_int_disp_src1_tag),
        .disp_src1_is_fp    (4'b0000),
        .disp_src1_rdy      (iq_int_disp_src1_rdy),
        .disp_src2_tag      (iq_int_disp_src2_tag),
        .disp_src2_is_fp    (4'b0000),
        .disp_src2_rdy      (iq_int_disp_src2_rdy),
        .disp_src3_tag      (28'd0),
        .disp_src3_rdy      (4'b1111),
        .disp_port_mask     (iq_int_disp_port_mask),
        .disp_fu_class      (iq_int_disp_fu_class),
        .disp_bmask         (iq_int_disp_bmask),
        .disp_payload       (iq_int_disp_payload),
        .iss_valid          (iq_int_iss_valid),
        .iss_rob_idx        (iq_int_iss_rob_idx),
        .iss_prd            (iq_int_iss_prd),
        .iss_rd_we          (iq_int_iss_rd_we),
        .iss_rd_is_fp       (iq_int_iss_rd_is_fp_unused),
        .iss_src1_tag       (iq_int_iss_src1_tag),
        .iss_src1_is_fp     (iq_int_iss_src1_is_fp_unused),
        .iss_src2_tag       (iq_int_iss_src2_tag),
        .iss_src2_is_fp     (iq_int_iss_src2_is_fp_unused),
        .iss_src3_tag       (iq_int_iss_src3_tag_unused),
        .iss_fu_class       (iq_int_iss_fu_class_unused),
        .iss_bmask          (iq_int_iss_bmask),
        .iss_payload        (iq_int_iss_payload),
        .iq_count           (iq_int_count),
        .iq_count_h0        (iq_int_count_h0),
        .iq_count_h1        (iq_int_count_h1),
        .iq_empty           (iq_int_empty),
        .iq_full            (iq_int_full)
    );

    IssueQueue #(
        .DEPTH      (16),
        .DISPATCH_W (2),
        .ISSUE_W    (2),
        .NUM_WAKEUP (NUM_WAKEUP),
        .TAG_W      (7),
        .PAYLOAD_W  (IQ_FP_PW)
    ) u_iq_fp (
        .clk                (clk),
        .reset              (reset),
        .flush_hart         (full_flush_h),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .fu_avail_cnt       ({3'd0, eff_div_free, eff_fma_free, eff_acu_free}),
        .wakeup_valid       (wakeup_valid),
        .wakeup_is_fp       (wakeup_is_fp),
        .wakeup_tag         (wakeup_tag),
        .disp_hart          (disp_hart_q),
        .disp_valid         (iq_fp_disp_valid),
        .disp_ready         (iq_fp_disp_ready),
        .disp_rob_idx       (iq_fp_disp_rob_idx),
        .disp_prd           (iq_fp_disp_prd),
        .disp_rd_we         (iq_fp_disp_rd_we),
        .disp_rd_is_fp      (iq_fp_disp_rd_is_fp),
        .disp_src1_tag      (iq_fp_disp_src1_tag),
        .disp_src1_is_fp    (iq_fp_disp_src1_is_fp),
        .disp_src1_rdy      (iq_fp_disp_src1_rdy),
        .disp_src2_tag      (iq_fp_disp_src2_tag),
        .disp_src2_is_fp    (iq_fp_disp_src2_is_fp),
        .disp_src2_rdy      (iq_fp_disp_src2_rdy),
        .disp_src3_tag      (iq_fp_disp_src3_tag),
        .disp_src3_rdy      (iq_fp_disp_src3_rdy),
        .disp_port_mask     (iq_fp_disp_port_mask),
        .disp_fu_class      (iq_fp_disp_fu_class),
        .disp_bmask         (iq_fp_disp_bmask),
        .disp_payload       (iq_fp_disp_payload),
        .iss_valid          (iq_fp_iss_valid),
        .iss_rob_idx        (iq_fp_iss_rob_idx),
        .iss_prd            (iq_fp_iss_prd),
        .iss_rd_we          (iq_fp_iss_rd_we),
        .iss_rd_is_fp       (iq_fp_iss_rd_is_fp),
        .iss_src1_tag       (iq_fp_iss_src1_tag),
        .iss_src1_is_fp     (iq_fp_iss_src1_is_fp_unused),
        .iss_src2_tag       (iq_fp_iss_src2_tag),
        .iss_src2_is_fp     (iq_fp_iss_src2_is_fp_unused),
        .iss_src3_tag       (iq_fp_iss_src3_tag),
        .iss_fu_class       (iq_fp_iss_fu_class_unused),
        .iss_bmask          (iq_fp_iss_bmask),
        .iss_payload        (iq_fp_iss_payload),
        .iq_count           (iq_fp_count),
        .iq_count_h0        (iq_fp_count_h0),
        .iq_count_h1        (iq_fp_count_h1),
        .iq_empty           (iq_fp_empty),
        .iq_full            (iq_fp_full)
    );

    IssueQueue #(
        .DEPTH      (12),
        .DISPATCH_W (2),
        .ISSUE_W    (1),
        .NUM_WAKEUP (NUM_WAKEUP),
        .TAG_W      (7),
        .PAYLOAD_W  (IQ_MEM_PW)
    ) u_iq_mem (
        .clk                (clk),
        .reset              (reset),
        .flush_hart         (full_flush_h),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .fu_avail_cnt       ({9'd0, rr_mem_hold ? 3'd0 : 3'd1}),
        .wakeup_valid       (wakeup_valid),
        .wakeup_is_fp       (wakeup_is_fp),
        .wakeup_tag         (wakeup_tag),
        .disp_hart          (disp_hart_q),
        .disp_valid         (lsq_disp_valid),
        .disp_ready         (iq_mem_disp_ready),
        .disp_rob_idx       (lsq_disp_rob_idx),
        .disp_prd           (lsq_disp_prd),
        .disp_rd_we         (lsq_disp_rd_we),
        .disp_rd_is_fp      (lsq_disp_rd_is_fp),
        .disp_src1_tag      (iq_mem_disp_src1_tag),
        .disp_src1_is_fp    (2'b00),
        .disp_src1_rdy      (iq_mem_disp_src1_rdy),
        .disp_src2_tag      (iq_mem_disp_src2_tag),
        .disp_src2_is_fp    (iq_mem_disp_src2_is_fp),
        .disp_src2_rdy      (iq_mem_disp_src2_rdy),
        .disp_src3_tag      (14'd0),
        .disp_src3_rdy      (2'b11),
        .disp_port_mask     (2'b11),
        .disp_fu_class      (4'b0000),
        .disp_bmask         (lsq_disp_bmask),
        .disp_payload       (iq_mem_disp_payload),
        .iss_valid          (iq_mem_iss_valid),
        .iss_rob_idx        (iq_mem_iss_rob_idx),
        .iss_prd            (iq_mem_iss_prd_unused),
        .iss_rd_we          (iq_mem_iss_rd_we_unused),
        .iss_rd_is_fp       (iq_mem_iss_rd_is_fp_unused),
        .iss_src1_tag       (iq_mem_iss_src1_tag),
        .iss_src1_is_fp     (iq_mem_iss_src1_is_fp_unused),
        .iss_src2_tag       (iq_mem_iss_src2_tag),
        .iss_src2_is_fp     (iq_mem_iss_src2_is_fp),
        .iss_src3_tag       (iq_mem_iss_src3_tag_unused),
        .iss_fu_class       (iq_mem_iss_fu_class_unused),
        .iss_bmask          (iq_mem_iss_bmask),
        .iss_payload        (iq_mem_iss_payload),
        .iq_count           (iq_mem_count),
        .iq_count_h0        (iq_mem_count_h0),
        .iq_count_h1        (iq_mem_count_h1),
        .iq_empty           (iq_mem_empty),
        .iq_full            (iq_mem_full)
    );

    // =========================================================================
    // 8. Stage 7 (RR): Physical Register Files (PRF_INT 12R/8W, PRF_FP 6R/3W)
    // =========================================================================
    logic [6:0] rob_serial_prs1_q [0:63];
    logic [6:0] rob_serial_prs2_q [0:63];

    // Execution Cluster & LSU Writeback Signals (wired to PRF + CDB Wakeup + ROB)
    logic [3:0]   wb_alu_valid;
    logic [127:0] wb_alu_data;
    logic [27:0]  wb_alu_prd;
    logic [3:0]   wb_alu_rd_we;
    logic [23:0]  wb_alu_rob_idx;

    logic         wb_muldiv_valid;
    logic [31:0]  wb_muldiv_data;
    logic [6:0]   wb_muldiv_prd;
    logic         wb_muldiv_rd_we;
    logic [5:0]   wb_muldiv_rob_idx;

    logic [1:0]   wb_fp_valid;
    logic [127:0] wb_fp_data;
    logic [9:0]   wb_fp_fflags;
    logic [13:0]  wb_fp_prd;
    logic [1:0]   wb_fp_rd_we;
    logic [1:0]   wb_fp_rd_is_int;
    logic [11:0]  wb_fp_rob_idx;

    logic         lsq_ld_wb_valid;
    logic [63:0]  lsq_ld_wb_data;
    logic [6:0]   lsq_ld_wb_prd;
    logic         lsq_ld_wb_rd_we;
    logic         lsq_ld_wb_rd_is_fp;
    logic [5:0]   lsq_ld_wb_rob_idx;

    // PRF_INT 12R / 8W
    logic [12*7-1:0]  prf_int_raddr;
    logic [12*32-1:0] prf_int_rdata;
    logic [7:0]       prf_int_we;
    logic [8*7-1:0]   prf_int_waddr;
    logic [8*32-1:0]  prf_int_wdata;

    always_comb begin
        // Ports 0..7: IQ_INT issue ports 0..3 (rs1, rs2)
        for (int p = 0; p < 4; p++) begin
            prf_int_raddr[(2*p)*7 +: 7]     = iq_int_iss_src1_tag[p*7 +: 7];
            prf_int_raddr[(2*p + 1)*7 +: 7] = iq_int_iss_src2_tag[p*7 +: 7];
        end
        // Ports 8..9: IQ_MEM base (rs1) & INT store data (rs2)
        prf_int_raddr[8*7 +: 7] = iq_mem_iss_src1_tag;
        prf_int_raddr[9*7 +: 7] = iq_mem_iss_src2_tag;
        // Port 10: IQ_FP Port 0 rs1_int (shared with ROB-head SFENCE.VMA rs2; ACU gated when SFENCE at head)
        prf_int_raddr[10*7 +: 7] = (rob_head_valid_h[rob_comm_hart] && head_is_sfence_h[rob_comm_hart])
                                   ? rob_serial_prs2_q[rob_head_idx_cm]
                                   : iq_fp_iss_src1_tag[6:0];
        // Port 11: ROB-head serialized CSR/SFENCE.VMA rs1 for rob_comm_hart
        prf_int_raddr[11*7 +: 7] = rob_serial_prs1_q[rob_head_idx_cm];

        // Write Ports 0..3: ALU0..ALU3
        for (int p = 0; p < 4; p++) begin
            prf_int_we[p]             = wb_alu_valid[p] && wb_alu_rd_we[p];
            prf_int_waddr[p*7 +: 7]   = wb_alu_prd[p*7 +: 7];
            prf_int_wdata[p*32 +: 32] = wb_alu_data[p*32 +: 32];
        end
        // Write Port 4: RV32M
        prf_int_we[4]             = wb_muldiv_valid && wb_muldiv_rd_we;
        prf_int_waddr[4*7 +: 7]   = wb_muldiv_prd;
        prf_int_wdata[4*32 +: 32] = wb_muldiv_data;
        // Write Port 5: LSU INT load
        prf_int_we[5]             = lsq_ld_wb_valid && lsq_ld_wb_rd_we && !lsq_ld_wb_rd_is_fp;
        prf_int_waddr[5*7 +: 7]   = lsq_ld_wb_prd;
        prf_int_wdata[5*32 +: 32] = lsq_ld_wb_data[31:0];
        // Write Port 6: FP-to-INT (FP CDB Port 0 only; Port 1 never grants rd_is_int)
        prf_int_we[6]             = wb_fp_valid[0] && wb_fp_rd_we[0] && wb_fp_rd_is_int[0];
        prf_int_waddr[6*7 +: 7]   = wb_fp_prd[6:0];
        prf_int_wdata[6*32 +: 32] = wb_fp_data[31:0];
        // Write Port 7: ROB-head CSR commit (for rob_comm_hart)
        prf_int_we[7]             = head_csr_commit && rob_comm_rd_we[0] && (rob_comm_rd_arch[4:0] != 5'd0);
        prf_int_waddr[7*7 +: 7]   = rob_comm_prd_new[6:0];
        prf_int_wdata[7*32 +: 32] = csr_rdata_csr[rob_comm_hart];
    end

    PRF_INT u_prf_int (
        .clk   (clk),
        .reset (reset),
        .raddr (prf_int_raddr),
        .rdata (prf_int_rdata),
        .we    (prf_int_we),
        .waddr (prf_int_waddr),
        .wdata (prf_int_wdata)
    );

    wire [31:0] prf_head_rs1_data = prf_int_rdata[11*32 +: 32];
    wire [31:0] prf_head_rs2_data = prf_int_rdata[10*32 +: 32];

    // PRF_FP 6R / 3W (96x64, 7-bit tags)
    logic [6*7-1:0]  prf_fp_raddr;
    logic [6*64-1:0] prf_fp_rdata;
    logic [2:0]      prf_fp_we;
    logic [3*7-1:0]  prf_fp_waddr;
    logic [3*64-1:0] prf_fp_wdata;

    always_comb begin
        // Ports 0..2: IQ_FP Port 0 (rs1, rs2, rs3)
        prf_fp_raddr[0*7 +: 7] = iq_fp_iss_src1_tag[6:0];
        prf_fp_raddr[1*7 +: 7] = iq_fp_iss_src2_tag[6:0];
        prf_fp_raddr[2*7 +: 7] = iq_fp_iss_src3_tag[6:0];
        // Ports 3..4: IQ_FP Port 1 (rs1, rs2)
        prf_fp_raddr[3*7 +: 7] = iq_fp_iss_src1_tag[7 +: 7];
        prf_fp_raddr[4*7 +: 7] = iq_fp_iss_src2_tag[7 +: 7];
        // Port 5: IQ_MEM FP store data (rs2)
        prf_fp_raddr[5*7 +: 7] = iq_mem_iss_src2_tag[6:0];

        // Write Ports 0..1: FP_ExecCluster FP-to-FP
        for (int c = 0; c < 2; c++) begin
            prf_fp_we[c]             = wb_fp_valid[c] && wb_fp_rd_we[c] && !wb_fp_rd_is_int[c];
            prf_fp_waddr[c*7 +: 7]   = wb_fp_prd[c*7 +: 7];
            prf_fp_wdata[c*64 +: 64] = wb_fp_data[c*64 +: 64];
        end
        // Write Port 2: LSU FP load
        prf_fp_we[2]             = lsq_ld_wb_valid && lsq_ld_wb_rd_we && lsq_ld_wb_rd_is_fp;
        prf_fp_waddr[2*7 +: 7]   = lsq_ld_wb_prd[6:0];
        prf_fp_wdata[2*64 +: 64] = lsq_ld_wb_data;
    end

    PRF_FP u_prf_fp (
        .clk   (clk),
        .reset (reset),
        .raddr (prf_fp_raddr),
        .rdata (prf_fp_rdata),
        .we    (prf_fp_we),
        .waddr (prf_fp_waddr),
        .wdata (prf_fp_wdata)
    );

    // 9-Port CDB Wakeup Broadcast Bus (4 Early ISS-ALU + 1 RV32M + 2 FP + 1 LSU + 1 CSR)
    iq_int_payload_t iss_pl2_c;
    assign iss_pl2_c = iq_int_iss_payload[2*IQ_INT_PW +: IQ_INT_PW];

    always_comb begin
        for (int p = 0; p < 4; p++) begin
            logic p_hart;
            p_hart                = iq_int_iss_rob_idx[p*6 + 5];
            wakeup_valid[p]       = iq_int_iss_valid[p] && iq_int_iss_rd_we[p] &&
                                    !((p == 2) && iss_pl2_c.is_muldiv) &&
                                    !full_flush_h[p_hart] &&
                                    (iq_int_iss_prd[p*7 +: 7] != 7'd0);
            wakeup_is_fp[p]       = 1'b0;
            wakeup_tag[p*7 +: 7]  = iq_int_iss_prd[p*7 +: 7];
        end
        wakeup_valid[4]       = wb_muldiv_valid && wb_muldiv_rd_we && (wb_muldiv_prd != 7'd0);
        wakeup_is_fp[4]       = 1'b0;
        wakeup_tag[4*7 +: 7]  = wb_muldiv_prd;

        for (int c = 0; c < 2; c++) begin
            wakeup_valid[5 + c]           = wb_fp_valid[c] && wb_fp_rd_we[c] &&
                                            (!wb_fp_rd_is_int[c] || (wb_fp_prd[c*7 +: 7] != 7'd0));
            wakeup_is_fp[5 + c]           = !wb_fp_rd_is_int[c];
            wakeup_tag[(5 + c)*7 +: 7]    = wb_fp_prd[c*7 +: 7];
        end

        wakeup_valid[7]       = lsq_ld_wb_valid && lsq_ld_wb_rd_we &&
                                (lsq_ld_wb_rd_is_fp || (lsq_ld_wb_prd != 7'd0));
        wakeup_is_fp[7]       = lsq_ld_wb_rd_is_fp;
        wakeup_tag[7*7 +: 7]  = lsq_ld_wb_prd;

        wakeup_valid[8]       = head_csr_commit && rob_comm_rd_we[0] && (rob_comm_rd_arch[4:0] != 5'd0);
        wakeup_is_fp[8]       = 1'b0;
        wakeup_tag[8*7 +: 7]  = rob_comm_prd_new[6:0];
    end

    // =========================================================================
    // 9. RR -> EX Pipeline Registers (INT[0..3], FP[0..1], MEM[0])
    // =========================================================================
    // --- A. RR_INT[0..3] + Registered WB->EX Bypass Selects ---
    logic [3:0]   rr_int_valid_q;
    logic [19:0]  rr_int_alu_op_q;
    logic [127:0] rr_int_alu_a_q;
    logic [127:0] rr_int_alu_b_q;
    logic [3:0]   rr_int_byp_a_q [0:3];
    logic [3:0]   rr_int_byp_b_q [0:3];
    logic [27:0]  rr_int_prd_q;
    logic [3:0]   rr_int_rd_we_q;
    logic [23:0]  rr_int_rob_idx_q;
    logic [15:0]  rr_int_bmask_q;

    // Port 3 Branch sideband in RR
    logic         rr_br_en_q;
    logic         rr_br_is_jal_q;
    logic         rr_br_is_jalr_q;
    logic [2:0]   rr_br_funct3_q;
    logic [31:0]  rr_br_pc_q;
    logic [31:0]  rr_br_imm_q;
    logic         rr_br_pred_taken_q;
    logic [31:0]  rr_br_pred_target_q;
    logic [1:0]   rr_br_ckpt_id_q;
    logic [1:0]   rr_br_type_q;
    logic [9:0]   rr_br_ghr_q;

    // Port 2 RV32M sideband in RR
    logic         rr_muldiv_launch_q;
    logic [2:0]   rr_muldiv_funct3_q;

    // Valid single-cycle ALU producers currently in EX (will be in wb_alu_data next cycle)
    logic [3:0] ex_alu_byp_v;
    always_comb begin
        for (int j = 0; j < 4; j++) begin
            logic j_hart, j_sqsh;
            j_hart          = rr_int_rob_idx_q[j*6 + 5];
            j_sqsh          = full_flush_h[j_hart] ||
                              (br_mispred_fire && (br_resolve_hart == j_hart) &&
                               ((rr_int_bmask_q[j*4 +: 4] & br_bit) != 4'b0000));
            ex_alu_byp_v[j] = rr_int_valid_q[j] && rr_int_rd_we_q[j] &&
                              !((j == 2) && rr_muldiv_launch_q) &&
                              !j_sqsh &&
                              (rr_int_prd_q[j*7 +: 7] != 7'd0);
        end
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            rr_int_valid_q     <= 4'b0000;
            rr_br_en_q         <= 1'b0;
            rr_muldiv_launch_q <= 1'b0;
            rr_int_bmask_q     <= 16'd0;
            for (int p = 0; p < 4; p++) begin
                rr_int_byp_a_q[p] <= 4'b0000;
                rr_int_byp_b_q[p] <= 4'b0000;
            end
        end else begin
            for (int p = 0; p < 4; p++) begin
                iq_int_payload_t pl;
                logic [31:0]     rs1_v, rs2_v;
                logic [6:0]      s1_t, s2_t;
                logic [3:0]      byp_a, byp_b;
                pl    = iq_int_iss_payload[p*IQ_INT_PW +: IQ_INT_PW];
                rs1_v = prf_int_rdata[(2*p)*32 +: 32];
                rs2_v = prf_int_rdata[(2*p + 1)*32 +: 32];
                s1_t  = iq_int_iss_src1_tag[p*7 +: 7];
                s2_t  = iq_int_iss_src2_tag[p*7 +: 7];
                byp_a = 4'b0000;
                byp_b = 4'b0000;
                for (int j = 0; j < 4; j++) begin
                    if (ex_alu_byp_v[j]) begin
                        if (!pl.is_auipc && !pl.is_lui && (rr_int_prd_q[j*7 +: 7] == s1_t)) byp_a[j] = 1'b1;
                        if (!pl.alu_src                && (rr_int_prd_q[j*7 +: 7] == s2_t)) byp_b[j] = 1'b1;
                    end
                end

                rr_int_valid_q[p] <= iq_int_iss_valid[p];
                if (iq_int_iss_valid[p]) begin
                    rr_int_alu_op_q[p*5 +: 5]    <= pl.alu_op;
                    rr_int_alu_a_q[p*32 +: 32]   <= pl.is_auipc ? pl.pc :
                                                    pl.is_lui   ? 32'd0 : rs1_v;
                    rr_int_alu_b_q[p*32 +: 32]   <= pl.alu_src  ? pl.imm : rs2_v;
                    rr_int_byp_a_q[p]            <= byp_a;
                    rr_int_byp_b_q[p]            <= byp_b;
                    rr_int_prd_q[p*7 +: 7]       <= iq_int_iss_prd[p*7 +: 7];
                    rr_int_rd_we_q[p]            <= iq_int_iss_rd_we[p];
                    rr_int_rob_idx_q[p*6 +: 6]   <= iq_int_iss_rob_idx[p*6 +: 6];
                    rr_int_bmask_q[p*4 +: 4]     <= iq_int_iss_bmask[p*4 +: 4];

                    if (p == 2) begin
                        rr_muldiv_launch_q  <= pl.is_muldiv;
                        rr_muldiv_funct3_q  <= pl.funct3;
                    end
                    if (p == 3) begin
                        rr_br_en_q          <= pl.br_en;
                        rr_br_is_jal_q      <= pl.br_is_jal;
                        rr_br_is_jalr_q     <= pl.br_is_jalr;
                        rr_br_funct3_q      <= pl.funct3;
                        rr_br_pc_q          <= pl.pc;
                        rr_br_imm_q         <= pl.imm;
                        rr_br_pred_taken_q  <= pl.br_pred_taken;
                        rr_br_pred_target_q <= pl.br_pred_target;
                        rr_br_ckpt_id_q     <= pl.br_ckpt_id;
                        rr_br_type_q        <= pl.br_type;
                        rr_br_ghr_q         <= pl.br_ghr;
                    end
                end else begin
                    rr_int_byp_a_q[p] <= 4'b0000;
                    rr_int_byp_b_q[p] <= 4'b0000;
                    if (p == 2) rr_muldiv_launch_q <= 1'b0;
                    if (p == 3) rr_br_en_q         <= 1'b0;
                end
            end
        end
    end

    // Apply registered 1-hot WB->EX bypass mux ahead of INT_ExecCluster ALU inputs
    logic [127:0] rr_int_alu_a_eff;
    logic [127:0] rr_int_alu_b_eff;
    always_comb begin
        for (int p = 0; p < 4; p++) begin
            logic [31:0] a_v, b_v;
            a_v = rr_int_alu_a_q[p*32 +: 32];
            b_v = rr_int_alu_b_q[p*32 +: 32];
            for (int j = 0; j < 4; j++) begin
                if (rr_int_byp_a_q[p][j]) a_v = wb_alu_data[j*32 +: 32];
                if (rr_int_byp_b_q[p][j]) b_v = wb_alu_data[j*32 +: 32];
            end
            rr_int_alu_a_eff[p*32 +: 32] = a_v;
            rr_int_alu_b_eff[p*32 +: 32] = b_v;
        end
    end

    // --- B. RR_FP[0..1] ---
    logic [1:0]  rr_fp_valid_q;
    logic [4:0]  rr_fp_ctrl_q      [0:1];
    logic [2:0]  rr_fp_funct3_q    [0:1];
    logic [1:0]  rr_fp_fmt_q;
    logic [1:0]  rr_fp_rs2_subop_q;
    logic [63:0] rr_fp_opA_q       [0:1];
    logic [63:0] rr_fp_opB_q       [0:1];
    logic [63:0] rr_fp_opC_q;
    logic [31:0] rr_fp_rs1_int_q   [0:1];
    logic [3:0]  rr_fp0_byp_int_q;
    logic [6:0]  rr_fp_prd_q       [0:1];
    logic [1:0]  rr_fp_rd_we_q;
    logic [1:0]  rr_fp_rd_is_int_q;
    logic [5:0]  rr_fp_rob_idx_q   [0:1];
    logic [3:0]  rr_fp_bmask_q     [0:1];

    always_ff @(posedge clk) begin
        if (reset) begin
            rr_fp_valid_q    <= 2'b00;
            rr_fp0_byp_int_q <= 4'b0000;
            rr_fp_bmask_q[0] <= 4'b0000;
            rr_fp_bmask_q[1] <= 4'b0000;
        end else begin
            for (int c = 0; c < 2; c++) begin
                iq_fp_payload_t fpl;
                fpl = iq_fp_iss_payload[c*IQ_FP_PW +: IQ_FP_PW];
                rr_fp_valid_q[c] <= iq_fp_iss_valid[c];
                if (iq_fp_iss_valid[c]) begin
                    rr_fp_ctrl_q[c]      <= fpl.fpu_ctrl;
                    rr_fp_funct3_q[c]    <= fpl.funct3;
                    rr_fp_fmt_q[c]       <= fpl.fmt;
                    rr_fp_rs2_subop_q[c] <= fpl.rs2_subop;
                    rr_fp_prd_q[c]       <= iq_fp_iss_prd[c*7 +: 7];
                    rr_fp_rd_we_q[c]     <= iq_fp_iss_rd_we[c];
                    rr_fp_rd_is_int_q[c] <= !iq_fp_iss_rd_is_fp[c];
                    rr_fp_rob_idx_q[c]   <= iq_fp_iss_rob_idx[c*6 +: 6];
                    rr_fp_bmask_q[c]     <= iq_fp_iss_bmask[c*4 +: 4];
                    rr_fp_rs1_int_q[c]   <= (c == 0) ? prf_int_rdata[10*32 +: 32] : 32'd0;
                    if (c == 0) begin
                        logic [3:0] fp_byp;
                        fp_byp = 4'b0000;
                        for (int j = 0; j < 4; j++) begin
                            if (ex_alu_byp_v[j] && !iq_fp_iss_src1_is_fp_unused[0] &&
                                (rr_int_prd_q[j*7 +: 7] == iq_fp_iss_src1_tag[6:0])) begin
                                fp_byp[j] = 1'b1;
                            end
                        end
                        rr_fp0_byp_int_q <= fp_byp;
                        rr_fp_opA_q[0]   <= prf_fp_rdata[0*64 +: 64];
                        rr_fp_opB_q[0]   <= prf_fp_rdata[1*64 +: 64];
                        rr_fp_opC_q      <= prf_fp_rdata[2*64 +: 64];
                    end else begin
                        rr_fp_opA_q[1] <= prf_fp_rdata[3*64 +: 64];
                        rr_fp_opB_q[1] <= prf_fp_rdata[4*64 +: 64];
                    end
                end else if (c == 0) begin
                    rr_fp0_byp_int_q <= 4'b0000;
                end
            end
        end
    end

    logic [31:0] rr_fp0_rs1_int_eff;
    always_comb begin
        rr_fp0_rs1_int_eff = rr_fp_rs1_int_q[0];
        for (int j = 0; j < 4; j++) begin
            if (rr_fp0_byp_int_q[j]) rr_fp0_rs1_int_eff = wb_alu_data[j*32 +: 32];
        end
    end

    // --- C. RR_MEM[0] (holds when !lsq_agu_ready during D-TLB miss) ---
    logic        rr_mem_valid_q;
    logic        rr_mem_is_store_q;
    logic [3:0]  rr_mem_lsq_idx_q;
    logic [5:0]  rr_mem_rob_idx_q;
    logic [31:0] rr_mem_base_q;
    logic [31:0] rr_mem_imm_q;
    logic [63:0] rr_mem_store_data_q;
    logic [3:0]  rr_mem_byp_base_q;
    logic [3:0]  rr_mem_byp_st_q;
    logic [3:0]  rr_mem_bmask_q;

    logic [31:0] rr_mem_base_eff;
    logic [63:0] rr_mem_store_data_eff;
    always_comb begin
        logic [31:0] base_v;
        logic [63:0] st_v;
        base_v = rr_mem_base_q;
        st_v   = rr_mem_store_data_q;
        for (int j = 0; j < 4; j++) begin
            if (rr_mem_byp_base_q[j]) base_v = wb_alu_data[j*32 +: 32];
            if (rr_mem_byp_st_q[j])   st_v   = {32'h0, wb_alu_data[j*32 +: 32]};
        end
        rr_mem_base_eff       = base_v;
        rr_mem_store_data_eff = st_v;
    end

    logic        lsq_agu_ready;
    wire         rr_mem_hart     = rr_mem_rob_idx_q[5];
    wire         rr_mem_squashed = full_flush_h[rr_mem_hart] ||
                                   (br_mispred_fire && (br_resolve_hart == rr_mem_hart) &&
                                    ((rr_mem_bmask_q & br_bit) != 4'b0000));
    assign       rr_mem_hold     = rr_mem_valid_q && !lsq_agu_ready && !rr_mem_squashed;

    always_ff @(posedge clk) begin
        if (reset) begin
            rr_mem_valid_q    <= 1'b0;
            rr_mem_bmask_q    <= 4'b0000;
            rr_mem_byp_base_q <= 4'b0000;
            rr_mem_byp_st_q   <= 4'b0000;
        end else if (rr_mem_hold) begin
            // Capture bypassed WB->EX values before wb_alu_data advances on the next cycle
            rr_mem_base_q       <= rr_mem_base_eff;
            rr_mem_store_data_q <= rr_mem_store_data_eff;
            rr_mem_byp_base_q   <= 4'b0000;
            rr_mem_byp_st_q     <= 4'b0000;
            if (br_clear_fire && (br_resolve_hart == rr_mem_hart)) begin
                rr_mem_bmask_q <= rr_mem_bmask_q & ~br_bit;
            end
        end else begin
            iq_mem_payload_t mpl;
            logic [3:0]      mb_byp, ms_byp;
            mpl    = iq_mem_iss_payload;
            mb_byp = 4'b0000;
            ms_byp = 4'b0000;
            for (int j = 0; j < 4; j++) begin
                if (ex_alu_byp_v[j]) begin
                    if (rr_int_prd_q[j*7 +: 7] == iq_mem_iss_src1_tag) mb_byp[j] = 1'b1;
                    if (!iq_mem_iss_src2_is_fp[0] && (rr_int_prd_q[j*7 +: 7] == iq_mem_iss_src2_tag)) ms_byp[j] = 1'b1;
                end
            end
            rr_mem_valid_q <= iq_mem_iss_valid[0];
            if (iq_mem_iss_valid[0]) begin
                rr_mem_is_store_q   <= mpl.is_store;
                rr_mem_lsq_idx_q    <= mpl.lsq_idx;
                rr_mem_rob_idx_q    <= iq_mem_iss_rob_idx;
                rr_mem_base_q       <= prf_int_rdata[8*32 +: 32];
                rr_mem_imm_q        <= mpl.imm;
                rr_mem_store_data_q <= iq_mem_iss_src2_is_fp[0]
                                       ? prf_fp_rdata[5*64 +: 64]
                                       : {32'h0, prf_int_rdata[9*32 +: 32]};
                rr_mem_byp_base_q   <= mb_byp;
                rr_mem_byp_st_q     <= ms_byp;
                rr_mem_bmask_q      <= iq_mem_iss_bmask;
            end else begin
                rr_mem_byp_base_q   <= 4'b0000;
                rr_mem_byp_st_q     <= 4'b0000;
            end
        end
    end

    // =========================================================================
    // 10. Stage 8 (EX): INT_ExecCluster & FP_ExecCluster + RR Resource Accounting
    // =========================================================================
    logic [1:0] muldiv_free;
    logic [2:0] muldiv_free_cnt;

    INT_ExecCluster u_int_exec (
        .clk                (clk),
        .reset              (reset),
        .flush_hart         (full_flush_h),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .alu_valid          (rr_int_valid_q),
        .alu_op             (rr_int_alu_op_q),
        .alu_a              (rr_int_alu_a_eff),
        .alu_b              (rr_int_alu_b_eff),
        .alu_prd            (rr_int_prd_q),
        .alu_rd_we          (rr_int_rd_we_q),
        .alu_rob_idx        (rr_int_rob_idx_q),
        .alu_bmask          (rr_int_bmask_q),
        .br_en              (rr_br_en_q),
        .br_is_jal          (rr_br_is_jal_q),
        .br_is_jalr         (rr_br_is_jalr_q),
        .br_funct3          (rr_br_funct3_q),
        .br_pc              (rr_br_pc_q),
        .br_imm             (rr_br_imm_q),
        .br_pred_taken      (rr_br_pred_taken_q),
        .br_pred_target     (rr_br_pred_target_q),
        .br_ckpt_id         (rr_br_ckpt_id_q),
        .muldiv_launch      (rr_muldiv_launch_q),
        .muldiv_funct3      (rr_muldiv_funct3_q),
        .muldiv_free        (muldiv_free),
        .muldiv_free_cnt    (muldiv_free_cnt),
        .wb_alu_valid       (wb_alu_valid),
        .wb_alu_data        (wb_alu_data),
        .wb_alu_prd         (wb_alu_prd),
        .wb_alu_rd_we       (wb_alu_rd_we),
        .wb_alu_rob_idx     (wb_alu_rob_idx),
        .wb_br_valid        (wb_br_valid),
        .wb_br_taken        (wb_br_taken),
        .wb_br_mispred      (wb_br_mispred),
        .wb_br_target       (wb_br_target),
        .wb_br_pc           (wb_br_pc),
        .wb_br_ckpt_id      (wb_br_ckpt_id),
        .wb_br_exc_valid    (wb_br_exc_valid),
        .wb_br_exc_tval     (wb_br_exc_tval),
        .wb_muldiv_valid    (wb_muldiv_valid),
        .wb_muldiv_data     (wb_muldiv_data),
        .wb_muldiv_prd      (wb_muldiv_prd),
        .wb_muldiv_rd_we    (wb_muldiv_rd_we),
        .wb_muldiv_rob_idx  (wb_muldiv_rob_idx)
    );

    // 1-cycle sideband registering br_type & br_ghr alongside INT_ExecCluster Port 3 EX->WB
    wire rr_p3_hart     = rr_int_rob_idx_q[3*6 + 5];
    wire rr_p3_squashed = full_flush_h[rr_p3_hart] ||
                          (br_mispred_fire && (br_resolve_hart == rr_p3_hart) &&
                           ((rr_int_bmask_q[3*4 +: 4] & br_bit) != 4'b0000));
    always_ff @(posedge clk) begin
        if (reset) begin
            wb_br_type_q <= BR_COND;
            wb_br_ghr_q  <= 10'd0;
        end else if (rr_int_valid_q[3] && rr_br_en_q && !rr_p3_squashed) begin
            wb_br_type_q <= rr_br_type_q;
            wb_br_ghr_q  <= rr_br_ghr_q;
        end
    end

    logic [6:0] fp_subcore_free;
    logic [2:0] fp_acu_free_cnt;
    logic [2:0] fp_fma_free_cnt;
    logic [2:0] fp_div_free_cnt;

    FP_ExecCluster u_fp_exec (
        .clk                (clk),
        .reset              (reset),
        .flush_hart         (full_flush_h),
        .frm_in_h           ({frm_csr[1], frm_csr[0]}),
        .br_resolve_valid   (br_resolve_valid),
        .br_resolve_hart    (br_resolve_hart),
        .br_resolve_mispred (br_resolve_mispred),
        .br_resolve_ckpt_id (br_resolve_ckpt_id),
        .p0_valid           (rr_fp_valid_q[0]),
        .p0_fpu_ctrl        (rr_fp_ctrl_q[0]),
        .p0_funct3          (rr_fp_funct3_q[0]),
        .p0_fmt             (rr_fp_fmt_q[0]),
        .p0_rs2_subop       (rr_fp_rs2_subop_q[0]),
        .p0_opA             (rr_fp_opA_q[0]),
        .p0_opB             (rr_fp_opB_q[0]),
        .p0_opC             (rr_fp_opC_q),
        .p0_rs1_int         (rr_fp0_rs1_int_eff),
        .p0_prd             (rr_fp_prd_q[0]),
        .p0_rd_we           (rr_fp_rd_we_q[0]),
        .p0_rd_is_int       (rr_fp_rd_is_int_q[0]),
        .p0_rob_idx         (rr_fp_rob_idx_q[0]),
        .p0_bmask           (rr_fp_bmask_q[0]),
        .p1_valid           (rr_fp_valid_q[1]),
        .p1_fpu_ctrl        (rr_fp_ctrl_q[1]),
        .p1_funct3          (rr_fp_funct3_q[1]),
        .p1_fmt             (rr_fp_fmt_q[1]),
        .p1_rs2_subop       (rr_fp_rs2_subop_q[1]),
        .p1_opA             (rr_fp_opA_q[1]),
        .p1_opB             (rr_fp_opB_q[1]),
        .p1_rs1_int         (rr_fp_rs1_int_q[1]),
        .p1_prd             (rr_fp_prd_q[1]),
        .p1_rd_we           (rr_fp_rd_we_q[1]),
        .p1_rd_is_int       (rr_fp_rd_is_int_q[1]),
        .p1_rob_idx         (rr_fp_rob_idx_q[1]),
        .p1_bmask           (rr_fp_bmask_q[1]),
        .subcore_free       (fp_subcore_free),
        .acu_free_cnt       (fp_acu_free_cnt),
        .fma_free_cnt       (fp_fma_free_cnt),
        .div_free_cnt       (fp_div_free_cnt),
        .wb_fp_valid        (wb_fp_valid),
        .wb_fp_data         (wb_fp_data),
        .wb_fp_fflags       (wb_fp_fflags),
        .wb_fp_prd          (wb_fp_prd),
        .wb_fp_rd_we        (wb_fp_rd_we),
        .wb_fp_rd_is_int    (wb_fp_rd_is_int),
        .wb_fp_rob_idx      (wb_fp_rob_idx)
    );

    // Subtract RR in-flight multi-cycle ops from cluster free counts so IQs never over-issue;
    // gate ACU issue to 0 while either hart has SFENCE.VMA at ROB head (dedicates PRF_INT Port 10)
    wire any_head_is_sfence = (rob_head_valid_h[0] && head_is_sfence_h[0]) ||
                              (rob_head_valid_h[1] && head_is_sfence_h[1]);
    always_comb begin
        logic       rr_p2_hart, rr_p2_sqsh, rr_md_if;
        logic [2:0] rr_acu_c, rr_fma_c, rr_div_c;
        logic       fp_hart, fp_sqsh, is_f, is_d;

        rr_p2_hart      = rr_int_rob_idx_q[2*6 + 5];
        rr_p2_sqsh      = full_flush_h[rr_p2_hart] ||
                          (br_mispred_fire && (br_resolve_hart == rr_p2_hart) &&
                           ((rr_int_bmask_q[2*4 +: 4] & br_bit) != 4'b0000));
        rr_md_if        = rr_int_valid_q[2] && rr_muldiv_launch_q && !rr_p2_sqsh;
        eff_muldiv_free = (muldiv_free_cnt > {2'b00, rr_md_if})
                          ? (muldiv_free_cnt - {2'b00, rr_md_if}) : 3'd0;

        rr_acu_c = 3'd0;
        rr_fma_c = 3'd0;
        rr_div_c = 3'd0;
        fp_hart  = 1'b0;
        fp_sqsh  = 1'b0;
        is_f     = 1'b0;
        is_d     = 1'b0;
        for (int c = 0; c < 2; c++) begin
            fp_hart = rr_fp_rob_idx_q[c][5];
            fp_sqsh = full_flush_h[fp_hart] ||
                      (br_mispred_fire && (br_resolve_hart == fp_hart) &&
                       ((rr_fp_bmask_q[c] & br_bit) != 4'b0000));
            if (rr_fp_valid_q[c] && !fp_sqsh) begin
                is_f = (rr_fp_ctrl_q[c] == FPU_FMUL) || (rr_fp_ctrl_q[c][4:2] == 3'b100);
                is_d = (rr_fp_ctrl_q[c] == FPU_FDIV) || (rr_fp_ctrl_q[c] == FPU_FSQRT);
                if (is_f)      rr_fma_c = rr_fma_c + 3'd1;
                else if (is_d) rr_div_c = rr_div_c + 3'd1;
                else           rr_acu_c = rr_acu_c + 3'd1;
            end
        end
        eff_acu_free = any_head_is_sfence ? 3'd0 :
                       ((fp_acu_free_cnt > rr_acu_c) ? (fp_acu_free_cnt - rr_acu_c) : 3'd0);
        eff_fma_free = (fp_fma_free_cnt > rr_fma_c) ? (fp_fma_free_cnt - rr_fma_c) : 3'd0;
        eff_div_free = (fp_div_free_cnt > rr_div_c) ? (fp_div_free_cnt - rr_div_c) : 3'd0;
    end

    // =========================================================================
    // 11. Stage 8/9 (MEM): Split 2x6e LSQ + Hart-Tagged u_dtlb/PTW + L1D_Cache_64
    // =========================================================================
    logic        lsq_dtlb_req_valid;
    logic        lsq_dtlb_req_hart;
    logic        lsq_dtlb_req_is_store;
    logic [31:0] lsq_dtlb_req_va;

    logic        lsq_dcache_req_valid;
    logic        lsq_dcache_req_is_store;
    logic        lsq_dcache_req_uncacheable;
    logic [31:0] lsq_dcache_req_addr;
    logic [19:0] lsq_dcache_req_pa_ppn;
    logic [7:0]  lsq_dcache_req_wstrb;
    logic [63:0] lsq_dcache_req_wdata;
    logic [3:0]  lsq_dcache_req_lq_idx;

    logic        l1d_req_ready;
    logic        l1d_resp_valid;
    logic        l1d_resp_is_store;
    logic [3:0]  l1d_resp_tag;
    logic [63:0] l1d_resp_data;
    logic        l1d_resp_bus_fault;
    logic        l1d_miss_pulse;
    logic        l1d_mshr_busy;
    logic        l1d_snoop_ready_unused;

    logic        lsq_rob_wb_valid;
    logic [5:0]  lsq_rob_wb_rob_idx;
    logic        lsq_rob_wb_exc_valid;
    logic [3:0]  lsq_rob_wb_exc_cause;
    logic [31:0] lsq_rob_wb_exc_tval;
    logic        lsq_rob_wb_replay;

    logic [1:0]  lsq_head_mmio_done_h;
    logic [1:0]  lsq_head_mmio_exc_valid_h;
    logic [7:0]  lsq_head_mmio_exc_cause_h;
    logic [63:0] lsq_head_mmio_exc_tval_h;
    logic [2:0]  lsq_comm_ld_cnt;
    logic [2:0]  lsq_comm_st_cnt;
    logic [7:0]  lsq_lq_count_h;
    logic [7:0]  lsq_sq_count_h;
    logic [7:0]  lsq_sq_comm_pending_h;
    logic [1:0]  lsq_empty_h;

    // Per-Hart 1-Entry Bridge for Uncacheable MMIO Stores & Strictly-Once MMIO IRQ Gating
    logic [1:0]  l1d_mmio_st_inflight_q;
    logic [5:0]  l1d_mmio_st_rob_idx_q       [0:1];
    logic [1:0]  l1d_mmio_ld_inflight_q;
    logic [1:0]  mmio_ld_commit_pend_q;
    logic [5:0]  mmio_ld_rob_idx_q           [0:1];

    logic [1:0]  mmio_st_wb_pend_q;
    logic [5:0]  mmio_st_wb_rob_idx_q        [0:1];
    logic [1:0]  mmio_st_wb_exc_valid_q;
    logic [3:0]  mmio_st_wb_exc_cause_q      [0:1];
    logic [31:0] mmio_st_wb_exc_tval_q       [0:1];
    logic [1:0]  mmio_st_retired_rob_valid_q;
    logic [5:0]  mmio_st_retired_rob_idx_q   [0:1];
    logic [1:0]  mmio_st_fault_hold_q;

    // Track active 4-bit L1D load tags ({hart, lq_slot[2:0]}) & in-flight same-hart aliasing replay
    logic [15:0] l1d_ld_outstanding_q;
    logic [15:0] l1d_ld_stale_q;
    logic [5:0]  lq_rob_idx_shadow_q  [0:15];
    logic [3:0]  lq_bmask_shadow_q    [0:15];
    logic [1:0]  lq_size_shadow_q     [0:15];
    logic [28:0] lq_pa_dw_shadow_q    [0:15];
    logic [7:0]  lq_mask_shadow_q     [0:15];
    logic [1:0]  sq_size_shadow_q     [0:15];
    logic [63:0] ld_inflight_replay_q;

    wire l1d_ld_tag_blocked    = lsq_dcache_req_valid && !lsq_dcache_req_is_store &&
                                 l1d_ld_stale_q[lsq_dcache_req_lq_idx];
    wire l1d_cpu_req_valid_eff = lsq_dcache_req_valid && !l1d_ld_tag_blocked;
    wire lsq_dcache_req_rdy_eff= l1d_req_ready && !l1d_ld_tag_blocked;
    wire lsq_dcache_resp_v_eff = l1d_resp_valid && (l1d_resp_is_store || !l1d_ld_stale_q[l1d_resp_tag]);

    wire [31:0] agu_va_core = rr_mem_base_eff + rr_mem_imm_q;
    wire [1:0]  agu_sz_core = rr_mem_is_store_q ? sq_size_shadow_q[rr_mem_lsq_idx_q]
                                                : lq_size_shadow_q[rr_mem_lsq_idx_q];
    logic [7:0] agu_mask8_core;
    always_comb begin
        case (agu_sz_core)
            2'b00:   agu_mask8_core = 8'h01 << agu_va_core[2:0];
            2'b01:   agu_mask8_core = 8'h03 << {agu_va_core[2:1], 1'b0};
            2'b10:   agu_mask8_core = agu_va_core[2] ? 8'hF0 : 8'h0F;
            2'b11:   agu_mask8_core = 8'hFF;
            default: agu_mask8_core = 8'h00;
        endcase
    end

    wire ptw_dtlb_pf_cur = ptw_dtlb_page_fault   && (ptw_resp_hart == lsq_dtlb_req_hart);
    wire ptw_dtlb_af_cur = ptw_dtlb_access_fault && (ptw_resp_hart == lsq_dtlb_req_hart);

    wire agu_fire_clean = rr_mem_valid_q && lsq_agu_ready && !rr_mem_squashed &&
                          lsq_dtlb_req_valid && dtlb_hit && !dtlb_page_fault &&
                          !ptw_dtlb_pf_cur && !ptw_dtlb_af_cur;
    wire [28:0] agu_pa_dw_core = {dtlb_pa_ppn, agu_va_core[11:3]};

    wire       req_mmio_hart  = lsq_dcache_req_lq_idx[3];
    wire       mmio_st_fire_req = l1d_cpu_req_valid_eff && l1d_req_ready &&
                                  lsq_dcache_req_uncacheable && lsq_dcache_req_is_store;
    wire       mmio_ld_fire_req = l1d_cpu_req_valid_eff && l1d_req_ready &&
                                  lsq_dcache_req_uncacheable && !lsq_dcache_req_is_store;
    wire [1:0] mmio_st_done_evt = lsq_head_mmio_done_h & l1d_mmio_st_inflight_q;
    wire       mmio_st_wb_sel_h = mmio_st_wb_pend_q[0] ? 1'b0 : 1'b1;
    wire       mmio_st_wb_any   = |mmio_st_wb_pend_q;
    wire       mmio_st_wb_fire  = mmio_st_wb_any && !lsq_rob_wb_valid;

    always_ff @(posedge clk) begin
        if (reset) begin
            l1d_ld_outstanding_q <= 16'b0;
            l1d_ld_stale_q       <= 16'b0;
            ld_inflight_replay_q <= 64'b0;
            for (int l = 0; l < 16; l++) begin
                lq_rob_idx_shadow_q[l] <= 6'd0;
                lq_bmask_shadow_q[l]   <= 4'b0000;
                lq_size_shadow_q[l]    <= 2'd0;
                lq_pa_dw_shadow_q[l]   <= 29'h0;
                lq_mask_shadow_q[l]    <= 8'h00;
                sq_size_shadow_q[l]    <= 2'd0;
            end
        end else begin
            // 1. Update 16-tag L1D outstanding / stale bitmaps (per-hart isolated)
            logic [15:0] next_out;
            logic [15:0] next_stale;
            next_out   = l1d_ld_outstanding_q;
            next_stale = l1d_ld_stale_q;

            if (l1d_resp_valid && !l1d_resp_is_store) begin
                next_out[l1d_resp_tag]   = 1'b0;
                next_stale[l1d_resp_tag] = 1'b0;
            end
            if (l1d_cpu_req_valid_eff && l1d_req_ready && !lsq_dcache_req_is_store) begin
                next_out[lsq_dcache_req_lq_idx] = 1'b1;
            end

            for (int h = 0; h < 2; h++) begin
                if (full_flush_h[h]) begin
                    next_stale[h*8 +: 8] = next_stale[h*8 +: 8] | next_out[h*8 +: 8];
                end else if (br_mispred_fire && (br_resolve_hart == h[0])) begin
                    for (int s = 0; s < 8; s++) begin
                        if (next_out[h*8 + s] && ((lq_bmask_shadow_q[h*8 + s] & br_bit) != 4'b0000)) begin
                            next_stale[h*8 + s] = 1'b1;
                        end
                    end
                end
            end
            l1d_ld_outstanding_q <= next_out;
            l1d_ld_stale_q       <= next_stale;

            // 2. Shadow LQ/SQ metadata from DISP & AGU
            if (br_clear_fire) begin
                for (int s = 0; s < 8; s++) begin
                    if (!full_flush_h[br_resolve_hart]) begin
                        lq_bmask_shadow_q[{br_resolve_hart, s[2:0]}] <=
                            lq_bmask_shadow_q[{br_resolve_hart, s[2:0]}] & ~br_bit;
                    end
                end
            end

            if (!full_flush_h[disp_hart_q] && !(br_mispred_fire && (br_resolve_hart == disp_hart_q))) begin
                for (int m = 0; m < 2; m++) begin
                    if (lsq_disp_valid[m] && lsq_disp_ready_h[disp_hart_q]) begin
                        logic [3:0] midx;
                        midx = lsq_disp_idx[m*4 +: 4];
                        if (lsq_disp_is_store[m]) begin
                            sq_size_shadow_q[midx] <= lsq_disp_funct3[m*3 +: 2];
                        end else begin
                            lq_rob_idx_shadow_q[midx] <= lsq_disp_rob_idx[m*6 +: 6];
                            lq_bmask_shadow_q[midx]   <= (br_clear_fire && (br_resolve_hart == disp_hart_q))
                                                         ? (lsq_disp_bmask[m*4 +: 4] & ~br_bit)
                                                         :  lsq_disp_bmask[m*4 +: 4];
                            lq_size_shadow_q[midx]    <= lsq_disp_funct3[m*3 +: 2];
                        end
                    end
                end
            end

            if (agu_fire_clean && !rr_mem_is_store_q) begin
                lq_pa_dw_shadow_q[rr_mem_lsq_idx_q] <= agu_pa_dw_core;
                lq_mask_shadow_q[rr_mem_lsq_idx_q]  <= agu_mask8_core;
            end

            // 3. Detect older store AGU aliasing any younger same-hart in-flight L1D load
            for (int h = 0; h < 2; h++) begin
                if (full_flush_h[h]) begin
                    ld_inflight_replay_q[h*32 +: 32] <= 32'b0;
                end
            end
            if (disp_fire) begin
                for (int k = 0; k < 4; k++) begin
                    if (disp_valid_q[k]) begin
                        ld_inflight_replay_q[rob_alloc_rob_idx[k*6 +: 6]] <= 1'b0;
                    end
                end
            end
            if (agu_fire_clean && rr_mem_is_store_q && !full_flush_h[rr_mem_hart]) begin
                logic [4:0] head_s, st_age;
                head_s = rob_head_idx_h[rr_mem_hart*6 +: 5];
                st_age = rr_mem_rob_idx_q[4:0] - head_s;
                for (int s = 0; s < 8; s++) begin
                    logic [3:0] ltag;
                    logic       ld_in_flight;
                    logic [4:0] ld_age;
                    ltag = {rr_mem_hart, s[2:0]};
                    ld_in_flight = (l1d_ld_outstanding_q[ltag] && !l1d_ld_stale_q[ltag]) ||
                                   (l1d_cpu_req_valid_eff && l1d_req_ready && !lsq_dcache_req_is_store &&
                                    !lsq_dcache_req_uncacheable && (lsq_dcache_req_lq_idx == ltag));
                    ld_age = lq_rob_idx_shadow_q[ltag][4:0] - head_s;
                    if (ld_in_flight && (st_age < ld_age) &&
                        (lq_pa_dw_shadow_q[ltag] == agu_pa_dw_core) &&
                        ((lq_mask_shadow_q[ltag] & agu_mask8_core) != 8'h00)) begin
                        ld_inflight_replay_q[lq_rob_idx_shadow_q[ltag]] <= 1'b1;
                    end
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            l1d_mmio_st_inflight_q      <= 2'b00;
            l1d_mmio_ld_inflight_q      <= 2'b00;
            mmio_ld_commit_pend_q       <= 2'b00;
            mmio_st_wb_pend_q           <= 2'b00;
            mmio_st_wb_exc_valid_q      <= 2'b00;
            mmio_st_retired_rob_valid_q <= 2'b00;
            mmio_st_fault_hold_q        <= 2'b00;
            for (int h = 0; h < 2; h++) begin
                l1d_mmio_st_rob_idx_q[h]     <= 6'd0;
                mmio_ld_rob_idx_q[h]         <= 6'd0;
                mmio_st_wb_rob_idx_q[h]      <= 6'd0;
                mmio_st_wb_exc_cause_q[h]    <= 4'd0;
                mmio_st_wb_exc_tval_q[h]     <= 32'h0;
                mmio_st_retired_rob_idx_q[h] <= 6'd0;
            end
        end else begin
            for (int h = 0; h < 2; h++) begin
                if (mmio_st_fire_req && (req_mmio_hart == h[0])) begin
                    l1d_mmio_st_inflight_q[h] <= 1'b1;
                    l1d_mmio_st_rob_idx_q[h]  <= rob_head_idx_h[h*6 +: 6];
                end else if (l1d_resp_valid && l1d_resp_is_store && l1d_mmio_st_inflight_q[h]) begin
                    l1d_mmio_st_inflight_q[h] <= 1'b0;
                end

                if (mmio_ld_fire_req && (req_mmio_hart == h[0])) begin
                    l1d_mmio_ld_inflight_q[h] <= 1'b1;
                    mmio_ld_commit_pend_q[h]  <= 1'b1;
                    mmio_ld_rob_idx_q[h]      <= rob_head_idx_h[h*6 +: 6];
                end else if (l1d_resp_valid && !l1d_resp_is_store && (l1d_resp_tag[3] == h[0]) && l1d_mmio_ld_inflight_q[h]) begin
                    l1d_mmio_ld_inflight_q[h] <= 1'b0;
                end

                if (full_flush_h[h]) begin
                    mmio_ld_commit_pend_q[h]       <= 1'b0;
                    mmio_st_wb_pend_q[h]           <= 1'b0;
                    mmio_st_retired_rob_valid_q[h] <= 1'b0;
                    mmio_st_fault_hold_q[h]        <= 1'b0;
                end else begin
                    if (mmio_ld_commit_pend_q[h] && rob_comm_valid[0] && (rob_comm_hart == h[0]) &&
                        (rob_comm_rob_idx[5:0] == mmio_ld_rob_idx_q[h])) begin
                        mmio_ld_commit_pend_q[h] <= 1'b0;
                    end

                    if (mmio_st_done_evt[h]) begin
                        mmio_st_wb_pend_q[h]      <= 1'b1;
                        mmio_st_wb_rob_idx_q[h]   <= l1d_mmio_st_rob_idx_q[h];
                        mmio_st_wb_exc_valid_q[h] <= lsq_head_mmio_exc_valid_h[h];
                        mmio_st_wb_exc_cause_q[h] <= lsq_head_mmio_exc_cause_h[h*4 +: 4];
                        mmio_st_wb_exc_tval_q[h]  <= lsq_head_mmio_exc_tval_h[h*32 +: 32];
                        if (!lsq_head_mmio_exc_valid_h[h]) begin
                            mmio_st_retired_rob_valid_q[h] <= 1'b1;
                            mmio_st_retired_rob_idx_q[h]   <= l1d_mmio_st_rob_idx_q[h];
                        end else begin
                            mmio_st_fault_hold_q[h] <= 1'b1;
                        end
                    end else if (mmio_st_wb_fire && (mmio_st_wb_sel_h == h[0])) begin
                        mmio_st_wb_pend_q[h] <= 1'b0;
                    end

                    if (mmio_st_retired_rob_valid_q[h] && rob_comm_valid[0] && (rob_comm_hart == h[0]) &&
                        (rob_comm_rob_idx[5:0] == mmio_st_retired_rob_idx_q[h])) begin
                        mmio_st_retired_rob_valid_q[h] <= 1'b0;
                    end
                end
            end
        end
    end

    // Mux LSQ ROB completion with per-hart MMIO store completion bridge & in-flight replay flag
    wire        rob_wb_lsu_valid     = lsq_rob_wb_valid || mmio_st_wb_any;
    wire [5:0]  rob_wb_lsu_rob_idx   = lsq_rob_wb_valid ? lsq_rob_wb_rob_idx   : mmio_st_wb_rob_idx_q[mmio_st_wb_sel_h];
    wire        rob_wb_lsu_exc_valid = lsq_rob_wb_valid ? lsq_rob_wb_exc_valid : mmio_st_wb_exc_valid_q[mmio_st_wb_sel_h];
    wire [3:0]  rob_wb_lsu_exc_cause = lsq_rob_wb_valid ? lsq_rob_wb_exc_cause : mmio_st_wb_exc_cause_q[mmio_st_wb_sel_h];
    wire [31:0] rob_wb_lsu_exc_tval  = lsq_rob_wb_valid ? lsq_rob_wb_exc_tval  : mmio_st_wb_exc_tval_q[mmio_st_wb_sel_h];
    wire        rob_wb_lsu_replay    = lsq_rob_wb_valid
                                       ? (lsq_rob_wb_replay || ld_inflight_replay_q[lsq_rob_wb_rob_idx])
                                       : 1'b0;

    LSQ #(
        .LQ_DEPTH (6),
        .SQ_DEPTH (6)
    ) u_lsq (
        .clk                    (clk),
        .reset                  (reset),
        .flush_hart             (full_flush_h),
        .br_resolve_valid       (br_resolve_valid),
        .br_resolve_hart        (br_resolve_hart),
        .br_resolve_mispred     (br_resolve_mispred),
        .br_resolve_ckpt_id     (br_resolve_ckpt_id),
        .disp_hart              (disp_hart_q),
        .disp_valid             (lsq_disp_valid),
        .disp_is_store          (lsq_disp_is_store),
        .disp_rob_idx           (lsq_disp_rob_idx),
        .disp_prd               (lsq_disp_prd),
        .disp_rd_we             (lsq_disp_rd_we),
        .disp_rd_is_fp          (lsq_disp_rd_is_fp),
        .disp_funct3            (lsq_disp_funct3),
        .disp_bmask             (lsq_disp_bmask),
        .disp_ready             (lsq_disp_ready_h),
        .disp_lsq_idx           (lsq_disp_idx),
        .agu_valid              (rr_mem_valid_q),
        .agu_is_store           (rr_mem_is_store_q),
        .agu_lsq_idx            (rr_mem_lsq_idx_q),
        .agu_base               (rr_mem_base_eff),
        .agu_imm                (rr_mem_imm_q),
        .agu_store_data         (rr_mem_store_data_eff),
        .agu_ready              (lsq_agu_ready),
        .dtlb_req_valid         (lsq_dtlb_req_valid),
        .dtlb_req_hart          (lsq_dtlb_req_hart),
        .dtlb_req_is_store      (lsq_dtlb_req_is_store),
        .dtlb_req_va            (lsq_dtlb_req_va),
        .dtlb_hit               (dtlb_hit),
        .dtlb_page_fault        (dtlb_page_fault || ptw_dtlb_pf_cur),
        .dtlb_pa_ppn            (dtlb_pa_ppn),
        .ptw_access_fault       (ptw_dtlb_af_cur),
        .dcache_req_valid       (lsq_dcache_req_valid),
        .dcache_req_is_store    (lsq_dcache_req_is_store),
        .dcache_req_uncacheable (lsq_dcache_req_uncacheable),
        .dcache_req_addr        (lsq_dcache_req_addr),
        .dcache_req_pa_ppn      (lsq_dcache_req_pa_ppn),
        .dcache_req_wstrb       (lsq_dcache_req_wstrb),
        .dcache_req_wdata       (lsq_dcache_req_wdata),
        .dcache_req_lq_idx      (lsq_dcache_req_lq_idx),
        .dcache_req_ready       (lsq_dcache_req_rdy_eff),
        .dcache_resp_valid      (lsq_dcache_resp_v_eff),
        .dcache_resp_is_store   (l1d_resp_is_store),
        .dcache_resp_lq_idx     (l1d_resp_tag),
        .dcache_resp_rdata      (l1d_resp_data),
        .dcache_resp_bus_fault  (l1d_resp_bus_fault),
        .ld_wb_valid            (lsq_ld_wb_valid),
        .ld_wb_data             (lsq_ld_wb_data),
        .ld_wb_prd              (lsq_ld_wb_prd),
        .ld_wb_rd_we            (lsq_ld_wb_rd_we),
        .ld_wb_rd_is_fp         (lsq_ld_wb_rd_is_fp),
        .ld_wb_rob_idx          (lsq_ld_wb_rob_idx),
        .rob_wb_valid           (lsq_rob_wb_valid),
        .rob_wb_rob_idx         (lsq_rob_wb_rob_idx),
        .rob_wb_exc_valid       (lsq_rob_wb_exc_valid),
        .rob_wb_exc_cause       (lsq_rob_wb_exc_cause),
        .rob_wb_exc_tval        (lsq_rob_wb_exc_tval),
        .rob_wb_replay          (lsq_rob_wb_replay),
        .rob_head_valid_h       (rob_head_valid_h & ~mmio_st_fault_hold_q),
        .rob_head_idx_h         (rob_head_idx_h),
        .head_mmio_done_h       (lsq_head_mmio_done_h),
        .head_mmio_exc_valid_h  (lsq_head_mmio_exc_valid_h),
        .head_mmio_exc_cause_h  (lsq_head_mmio_exc_cause_h),
        .head_mmio_exc_tval_h   (lsq_head_mmio_exc_tval_h),
        .comm_hart              (rob_comm_hart),
        .comm_ld_cnt            (lsq_comm_ld_cnt),
        .comm_st_cnt            (lsq_comm_st_cnt),
        .lq_count_h             (lsq_lq_count_h),
        .sq_count_h             (lsq_sq_count_h),
        .sq_comm_pending_h      (lsq_sq_comm_pending_h),
        .lsq_empty_h            (lsq_empty_h)
    );

    // Background I-TLB miss selection for Sv32_PTW (serves pending harts while sibling fetches)
    wire        ptw_itlb_pend0  = if_itlb_miss_pend_q[0] && !if_ptw_pf_hold_q[0] && !if_ptw_af_hold_q[0] && !if_redirect_h[0];
    wire        ptw_itlb_pend1  = if_itlb_miss_pend_q[1] && !if_ptw_pf_hold_q[1] && !if_ptw_af_hold_q[1] && !if_redirect_h[1];
    wire        ptw_itlb_live   = itlb_miss && !if_ptw_pf_hold_q[fetch_hart_q] && !if_ptw_af_hold_q[fetch_hart_q] && !if_redirect_h[fetch_hart_q];
    wire        ptw_itlb_miss_i = ptw_itlb_pend0 || ptw_itlb_pend1 || ptw_itlb_live;
    wire        ptw_itlb_hart_i = ptw_itlb_pend0 ? 1'b0 :
                                  ptw_itlb_pend1 ? 1'b1 : fetch_hart_q;
    wire [31:0] ptw_itlb_va_i   = ptw_itlb_pend0 ? if_itlb_miss_va_q[0] :
                                  ptw_itlb_pend1 ? if_itlb_miss_va_q[1] : cur_pc_IF;

    wire [1:0]  ptw_dtlb_abort_h = {
        full_flush_h[1] || (br_mispred_fire && (br_resolve_hart == 1'b1) && rr_mem_valid_q && (rr_mem_hart == 1'b1) && rr_mem_squashed),
        full_flush_h[0] || (br_mispred_fire && (br_resolve_hart == 1'b0) && rr_mem_valid_q && (rr_mem_hart == 1'b0) && rr_mem_squashed)
    };

    // u_dtlb and u_ptw are housed inside Core_Ctrl_MMU (u_core_ctrl_mmu)

    L1D_Cache_64
`ifndef LIBRELANE_BLACKBOX
    #(
        .REQ_TAG_W (4)
    )
`endif
    l1_dcache_inst (
        .clk                (clk),
        .reset              (reset),
        .cpu_req_addr       (lsq_dcache_req_addr),
        .cpu_pa_ppn         (lsq_dcache_req_pa_ppn),
        .cpu_tlb_hit        (1'b1),
        .cpu_page_fault     (1'b0),
        .cpu_req_valid      (l1d_cpu_req_valid_eff),
        .cpu_uncacheable    (lsq_dcache_req_uncacheable),
        .cpu_write_en       (lsq_dcache_req_is_store),
        .cpu_write_strb     (lsq_dcache_req_wstrb),
        .cpu_write_data     (lsq_dcache_req_wdata),
        .cpu_req_tag        (lsq_dcache_req_lq_idx),
        .cpu_req_ready      (l1d_req_ready),
        .cpu_resp_valid     (l1d_resp_valid),
        .cpu_resp_is_store  (l1d_resp_is_store),
        .cpu_resp_tag       (l1d_resp_tag),
        .cpu_resp_data      (l1d_resp_data),
        .cpu_resp_bus_fault (l1d_resp_bus_fault),
        .perf_miss_pulse    (l1d_miss_pulse),
        .mshr_busy          (l1d_mshr_busy),
        .snoop_inval_valid  (1'b0),
        .snoop_inval_addr   (32'd0),
        .snoop_inval_ready  (l1d_snoop_ready_unused),
        .m_axi_awaddr       (l1d_axi.awaddr),
        .m_axi_awlen        (l1d_axi.awlen),
        .m_axi_awvalid      (l1d_axi.awvalid),
        .m_axi_awready      (l1d_axi.awready),
        .m_axi_wdata        (l1d_axi.wdata),
        .m_axi_wlast        (l1d_axi.wlast),
        .m_axi_wvalid       (l1d_axi.wvalid),
        .m_axi_wready       (l1d_axi.wready),
        .m_axi_bresp        (l1d_axi.bresp),
        .m_axi_bvalid       (l1d_axi.bvalid),
        .m_axi_bready       (l1d_axi.bready),
        .m_axi_arid         (l1d_axi.arid),
        .m_axi_araddr       (l1d_axi.araddr),
        .m_axi_arlen        (l1d_axi.arlen),
        .m_axi_arvalid      (l1d_axi.arvalid),
        .m_axi_arready      (l1d_axi.arready),
        .m_axi_rid          (l1d_axi.rid),
        .m_axi_rdata        (l1d_axi.rdata),
        .m_axi_rresp        (l1d_axi.rresp),
        .m_axi_rlast        (l1d_axi.rlast),
        .m_axi_rvalid       (l1d_axi.rvalid),
        .m_axi_rready       (l1d_axi.rready),
        .m_axi_awsize       (l1d_axi.awsize),
        .m_axi_awburst      (l1d_axi.awburst),
        .m_axi_wstrb        (l1d_axi.wstrb),
        .m_axi_arsize       (l1d_axi.arsize),
        .m_axi_arburst      (l1d_axi.arburst)
    );

    // =========================================================================
    // 12. Stage 10 (CM): 64-Entry ROB + Synthesizable Sideband + Head-Serial CSR
    // =========================================================================
    logic [31:0] rob_instr_q         [0:63];
    logic [63:0] rob_is_load_q;
    logic [63:0] rob_is_serial_op_q;
    logic [63:0] rob_btb_false_pos_q;
    logic [63:0] rob_is_csr_q;
    logic [1:0]  rob_csr_cmd_q       [0:63];
    logic [63:0] rob_csr_use_imm_q;
    logic [63:0] rob_csr_we_q;
    logic [63:0] rob_is_ecall_q;
    logic [63:0] rob_is_mret_q;
    logic [63:0] rob_is_sret_q;
    logic [63:0] rob_is_wfi_q;
    logic [63:0] rob_is_sfence_q;
    logic [63:0] rob_is_fence_i_q;
    logic [63:0] rob_is_fence_q;
    logic [1:0]  rob_br_type_q       [0:63];
    logic [63:0] rob_br_taken_q;

    always_ff @(posedge clk) begin
        if (reset) begin
            rob_is_load_q       <= 64'b0;
            rob_is_serial_op_q  <= 64'b0;
            rob_btb_false_pos_q <= 64'b0;
            rob_is_csr_q        <= 64'b0;
            rob_csr_use_imm_q   <= 64'b0;
            rob_csr_we_q        <= 64'b0;
            rob_is_ecall_q      <= 64'b0;
            rob_is_mret_q       <= 64'b0;
            rob_is_sret_q       <= 64'b0;
            rob_is_wfi_q        <= 64'b0;
            rob_is_sfence_q     <= 64'b0;
            rob_is_fence_i_q    <= 64'b0;
            rob_is_fence_q      <= 64'b0;
            rob_br_taken_q      <= 64'b0;
        end else begin
            if (disp_fire) begin
                for (int k = 0; k < 4; k++) begin
                    if (disp_valid_q[k]) begin
                        logic [5:0] idx;
                        idx = rob_alloc_rob_idx[k*6 +: 6];
                        rob_instr_q[idx]         <= disp_instr_q[k];
                        rob_is_load_q[idx]       <= disp_is_load_q[k];
                        rob_is_serial_op_q[idx]  <= disp_is_serial_op_q[k];
                        rob_btb_false_pos_q[idx] <= disp_btb_false_pos_q[k];
                        rob_is_csr_q[idx]        <= disp_is_csr_q[k];
                        rob_csr_cmd_q[idx]       <= disp_csr_cmd_q[k];
                        rob_csr_use_imm_q[idx]   <= disp_csr_use_imm_q[k];
                        rob_csr_we_q[idx]        <= disp_csr_we_q[k];
                        rob_is_ecall_q[idx]      <= disp_is_ecall_q[k];
                        rob_is_mret_q[idx]       <= disp_is_mret_q[k];
                        rob_is_sret_q[idx]       <= disp_is_sret_q[k];
                        rob_is_wfi_q[idx]        <= disp_is_wfi_q[k];
                        rob_is_sfence_q[idx]     <= disp_is_sfence_q[k];
                        rob_is_fence_i_q[idx]    <= disp_is_fence_i_q[k];
                        rob_is_fence_q[idx]      <= disp_is_fence_q[k];
                        rob_serial_prs1_q[idx]   <= disp_prs1_q[k];
                        rob_serial_prs2_q[idx]   <= disp_prs2_q[k];
                        rob_br_type_q[idx]       <= disp_br_type_q[k];
                        rob_br_taken_q[idx]      <= 1'b0;
                    end
                end
            end

            if (wb_br_valid) begin
                rob_br_taken_q[wb_alu_rob_idx[3*6 +: 6]] <= wb_br_taken;
            end
        end
    end

    // --- Per-Hart Head-Serialized Op Evaluation & True WFI Sleep ---
    logic [31:0] head_instr_h        [0:1];
    logic [11:0] head_csr_addr_h     [0:1];
    logic [1:0]  head_is_serial_op_h;
    logic [1:0]  head_is_csr_h;
    logic [1:0]  head_csr_we_h;
    logic [1:0]  head_is_ecall_h;
    logic [1:0]  head_is_mret_h;
    logic [1:0]  head_is_sret_h;
    logic [1:0]  head_is_wfi_h;
    logic [1:0]  head_is_fence_i_h;
    logic [1:0]  head_is_fence_h;
    logic [1:0]  head_btb_fp_h;
    logic [1:0]  head_priv_illegal_h;
    logic [1:0]  head_needs_mem_drain_h;
    logic [1:0]  head_mem_drained_h;
    logic [1:0]  head_serial_op_rdy_h;
    logic [1:0]  head_csr_serialize_h;

    // Track any active L1D AXI4 write burst (Victim Buffer dirty writeback or MMIO write)
    logic l1d_axi_wr_inflight_q;
    always_ff @(posedge clk) begin
        if (reset) begin
            l1d_axi_wr_inflight_q <= 1'b0;
        end else if (l1d_axi.awvalid && l1d_axi.awready) begin
            l1d_axi_wr_inflight_q <= 1'b1;
        end else if (l1d_axi.bvalid && l1d_axi.bready) begin
            l1d_axi_wr_inflight_q <= 1'b0;
        end
    end

    logic [1:0]  rob_head_serial_done_h;
    logic [1:0]  rob_head_serial_flush_h;
    logic [1:0]  rob_head_serial_exc_valid_h;
    logic [7:0]  rob_head_serial_exc_cause_h;
    logic [63:0] rob_head_serial_exc_tval_h;
    logic [1:0]  rob_irq_pending_h;

    always_comb begin
        for (int h = 0; h < 2; h++) begin
            logic [5:0] hidx;
            hidx                   = rob_head_idx_h[h*6 +: 6];
            head_instr_h[h]        = rob_instr_q[hidx];
            head_csr_addr_h[h]     = head_instr_h[h][31:20];
            head_is_serial_op_h[h] = rob_is_serial_op_q[hidx];
            head_is_csr_h[h]       = rob_is_csr_q[hidx];
            head_csr_we_h[h]       = rob_csr_we_q[hidx];
            head_is_ecall_h[h]     = rob_is_ecall_q[hidx];
            head_is_mret_h[h]      = rob_is_mret_q[hidx];
            head_is_sret_h[h]      = rob_is_sret_q[hidx];
            head_is_wfi_h[h]       = rob_is_wfi_q[hidx];
            head_is_sfence_h[h]    = rob_is_sfence_q[hidx];
            head_is_fence_i_h[h]   = rob_is_fence_i_q[hidx];
            head_is_fence_h[h]     = rob_is_fence_q[hidx];
            head_btb_fp_h[h]       = rob_btb_false_pos_q[hidx];
        end
    end

    always_comb begin
        for (int h = 0; h < 2; h++) begin
            head_priv_illegal_h[h] =
                (head_is_mret_h[h]   && (priv_mode_csr[h] != 2'b11)) ||
                (head_is_sret_h[h]   && ((priv_mode_csr[h] == 2'b00) || (priv_mode_csr[h] == 2'b01 && mstatus_tsr_csr[h]))) ||
                (head_is_sfence_h[h] && ((priv_mode_csr[h] == 2'b00) || (priv_mode_csr[h] == 2'b01 && mstatus_tvm_csr[h]))) ||
                (head_is_wfi_h[h]    && (priv_mode_csr[h] != 2'b11) && mstatus_tw_csr[h]) ||
                (head_is_csr_h[h]    && csr_illegal_csr[h]);

            head_needs_mem_drain_h[h] = head_is_mret_h[h] || head_is_sret_h[h] || head_is_sfence_h[h] ||
                                        head_is_fence_i_h[h] || head_is_fence_h[h] || head_is_ecall_h[h] ||
                                        (head_is_csr_h[h] && head_csr_we_h[h] && (
                                            (head_csr_addr_h[h] == 12'h100) ||
                                            (head_csr_addr_h[h] == 12'h180) ||
                                            (head_csr_addr_h[h] == 12'h300)
                                        ));

            // FENCE drains both harts' committed stores for RVWMO global visibility; other ops drain own hart
            head_mem_drained_h[h] = (head_is_fence_h[h] ? (lsq_sq_comm_pending_h == 8'd0)
                                                        : (lsq_sq_comm_pending_h[h*4 +: 4] == 4'd0)) &&
                                    !l1d_mshr_busy && !l1d_axi_wr_inflight_q && !l1d_axi.awvalid;
            head_serial_op_rdy_h[h] = !head_needs_mem_drain_h[h] || head_mem_drained_h[h];

            head_csr_serialize_h[h] = head_is_csr_h[h] && !csr_illegal_csr[h] && head_csr_we_h[h] && (
                                      (head_csr_addr_h[h] == 12'h001) ||
                                      (head_csr_addr_h[h] == 12'h002) ||
                                      (head_csr_addr_h[h] == 12'h003) ||
                                      (head_csr_addr_h[h] == 12'h100) ||
                                      (head_csr_addr_h[h] == 12'h180) ||
                                      (head_csr_addr_h[h] == 12'h300));

            // True per-hart WFI sleep: stalls Hart h at ROB head & yields frontend until |(mip & mie) != 0
            wfi_sleep_h[h] = rob_head_valid_h[h] && rob_head_is_serial_h[h] &&
                             head_is_wfi_h[h] && !head_priv_illegal_h[h] && !wfi_wake_csr[h];

            rob_head_serial_done_h[h]             = 1'b0;
            rob_head_serial_flush_h[h]            = 1'b0;
            rob_head_serial_exc_valid_h[h]        = 1'b0;
            rob_head_serial_exc_cause_h[h*4 +: 4] = 4'd0;
            rob_head_serial_exc_tval_h[h*32 +: 32]= 32'h0;

            if (rob_head_valid_h[h] && rob_head_is_serial_h[h]) begin
                if (head_is_serial_op_h[h]) begin
                    rob_head_serial_done_h[h]      = head_serial_op_rdy_h[h] && !wfi_sleep_h[h];
                    rob_head_serial_exc_valid_h[h] = head_serial_op_rdy_h[h] && !wfi_sleep_h[h] &&
                                                     (head_priv_illegal_h[h] || head_is_ecall_h[h]);
                    rob_head_serial_exc_cause_h[h*4 +: 4] = head_priv_illegal_h[h] ? 4'd2 :
                                                            ((priv_mode_csr[h] == 2'b11) ? 4'd11 :
                                                             (priv_mode_csr[h] == 2'b01) ? 4'd9  : 4'd8);
                    rob_head_serial_exc_tval_h[h*32 +: 32] = head_priv_illegal_h[h] ? head_instr_h[h] : 32'h0;
                    rob_head_serial_flush_h[h]     = head_is_mret_h[h] || head_is_sret_h[h] || head_is_sfence_h[h] ||
                                                     head_is_fence_i_h[h] || head_is_fence_h[h] || head_is_wfi_h[h] ||
                                                     head_csr_serialize_h[h] || head_btb_fp_h[h];
                end else if (head_btb_fp_h[h]) begin
                    rob_head_serial_done_h[h]  = rob_head_ready_h[h];
                    rob_head_serial_flush_h[h] = 1'b1;
                end
            end

            // Gate async interrupts while MMIO op is in-flight OR while retiring WFI
            // (WFI retires first with pc_wdata = pc + 4; enabled IRQ triggers on next insn per Priv Spec)
            rob_irq_pending_h[h] = irq_pending_csr[h] &&
                                   !(rob_head_valid_h[h] && head_is_wfi_h[h]) &&
                                   !l1d_mmio_st_inflight_q[h] && !l1d_mmio_ld_inflight_q[h] &&
                                   !mmio_st_wb_pend_q[h] && !mmio_st_retired_rob_valid_q[h] &&
                                   !mmio_st_fault_hold_q[h] && !mmio_ld_commit_pend_q[h];
        end
    end

    ROB u_rob (
        .clk                   (clk),
        .reset                 (reset),
        .alloc_hart            (disp_hart_q),
        .alloc_valid           (disp_fire ? disp_valid_q : 4'b0000),
        .alloc_ready           (rob_alloc_ready_h),
        .alloc_rob_idx         (rob_alloc_rob_idx),
        .alloc_pc              (rob_alloc_pc_pk),
        .alloc_rd_we           (disp_alloc_rd_q),
        .alloc_rd_is_fp        (disp_rd_is_fp_q),
        .alloc_rd_arch         (rob_alloc_rd_arch_pk),
        .alloc_prd_new         (rob_alloc_prd_new_pk),
        .alloc_prd_old         (rob_alloc_prd_old_pk),
        .alloc_is_store        (disp_is_store_q),
        .alloc_is_branch       (disp_is_branch_q),
        .alloc_ckpt_id         (rob_alloc_ckpt_id_pk),
        .alloc_is_serial       (disp_is_serial_q),
        .alloc_exc_valid       (disp_exc_valid_q),
        .alloc_exc_cause       (rob_alloc_exc_cause_pk),
        .alloc_exc_tval        (rob_alloc_exc_tval_pk),
        .wb_alu_valid          ({1'b0, wb_alu_valid}),
        .wb_alu_rob_idx        ({6'd0, wb_alu_rob_idx}),
        .wb_br_mispred         (wb_br_mispred),
        .wb_br_target          (wb_br_target),
        .wb_br_exc_valid       (wb_br_exc_valid),
        .wb_br_exc_tval        (wb_br_exc_tval),
        .wb_muldiv_valid       (wb_muldiv_valid),
        .wb_muldiv_rob_idx     (wb_muldiv_rob_idx),
        .wb_fp_valid           (wb_fp_valid),
        .wb_fp_rob_idx         (wb_fp_rob_idx),
        .wb_fp_fflags          (wb_fp_fflags),
        .wb_lsu_valid          (rob_wb_lsu_valid),
        .wb_lsu_rob_idx        (rob_wb_lsu_rob_idx),
        .wb_lsu_exc_valid      (rob_wb_lsu_exc_valid),
        .wb_lsu_exc_cause      (rob_wb_lsu_exc_cause),
        .wb_lsu_exc_tval       (rob_wb_lsu_exc_tval),
        .wb_lsu_replay         (rob_wb_lsu_replay),
        .head_serial_done      (rob_head_serial_done_h),
        .head_serial_flush     (rob_head_serial_flush_h),
        .head_serial_exc_valid (rob_head_serial_exc_valid_h),
        .head_serial_exc_cause (rob_head_serial_exc_cause_h),
        .head_serial_exc_tval  (rob_head_serial_exc_tval_h),
        .irq_pending           (rob_irq_pending_h),
        .irq_cause             ({irq_cause_csr[1], irq_cause_csr[0]}),
        .comm_hart             (rob_comm_hart),
        .comm_valid            (rob_comm_valid),
        .comm_count            (rob_comm_count),
        .comm_rob_idx          (rob_comm_rob_idx),
        .comm_pc               (rob_comm_pc),
        .comm_rd_we            (rob_comm_rd_we),
        .comm_rd_is_fp         (rob_comm_rd_is_fp),
        .comm_rd_arch          (rob_comm_rd_arch),
        .comm_prd_new          (rob_comm_prd_new),
        .comm_prd_old          (rob_comm_prd_old),
        .comm_is_store         (rob_comm_is_store),
        .comm_is_branch        (rob_comm_is_branch),
        .comm_fflags           (rob_comm_fflags),
        .rob_head_idx_h        (rob_head_idx_h),
        .rob_head_valid_h      (rob_head_valid_h),
        .rob_head_ready_h      (rob_head_ready_h),
        .rob_head_is_serial_h  (rob_head_is_serial_h),
        .rob_head_pc_h         (rob_head_pc_h),
        .trap_flush_valid      (rob_trap_flush_valid),
        .trap_is_irq           (rob_trap_is_irq),
        .trap_pc               (rob_trap_pc),
        .trap_cause            (rob_trap_cause),
        .trap_tval             (rob_trap_tval),
        .replay_flush_valid    (rob_replay_flush_valid),
        .replay_pc             (rob_replay_pc),
        .serial_flush_valid    (rob_serial_flush_valid),
        .br_flush_valid        (rob_br_flush_valid),
        .br_flush_hart         (rob_br_flush_hart),
        .br_flush_rob_idx      (rob_br_flush_rob_idx),
        .br_flush_target       (rob_br_flush_target),
        .br_flush_ckpt_id      (rob_br_flush_ckpt_id),
        .rob_count_h           (rob_count_h),
        .rob_empty_h           (rob_empty_h),
        .rob_full_h            (rob_full_h)
    );

    // Derive commit strobes, per-hart full flush, and hart-qualified branch resolution broadcast
    assign full_flush_any      = rob_trap_flush_valid || rob_replay_flush_valid || rob_serial_flush_valid;
    assign full_flush_h[0]     = full_flush_any && (rob_comm_hart == 1'b0);
    assign full_flush_h[1]     = full_flush_any && (rob_comm_hart == 1'b1);
    assign head_mret_commit    = rob_comm_valid[0] && head_is_mret_h[rob_comm_hart]    && !head_priv_illegal_h[rob_comm_hart];
    assign head_sret_commit    = rob_comm_valid[0] && head_is_sret_h[rob_comm_hart]    && !head_priv_illegal_h[rob_comm_hart];
    assign head_sfence_commit  = rob_comm_valid[0] && head_is_sfence_h[rob_comm_hart]  && !head_priv_illegal_h[rob_comm_hart];
    assign head_fence_i_commit = rob_comm_valid[0] && head_is_fence_i_h[rob_comm_hart];
    assign head_csr_commit     = rob_comm_valid[0] && head_is_csr_h[rob_comm_hart]     && !csr_illegal_csr[rob_comm_hart];

    assign head_sfence_rs1_zero = (head_instr_h[rob_comm_hart][19:15] == 5'd0);
    assign head_sfence_rs2_zero = (head_instr_h[rob_comm_hart][24:20] == 5'd0);
    assign head_sfence_vaddr    = prf_head_rs1_data;
    assign head_sfence_asid     = prf_head_rs2_data[8:0];

    assign full_flush_target = rob_trap_flush_valid   ? trap_target_pc_csr[rob_comm_hart] :
                               head_mret_commit       ? mepc_csr[rob_comm_hart]           :
                               head_sret_commit       ? sepc_csr[rob_comm_hart]           :
                               rob_replay_flush_valid ? rob_replay_pc                     :
                                                        (rob_head_pc_cm + 32'd4);

    // Consistent hart-qualified branch resolution broadcast
    assign br_resolve_hart    = wb_alu_rob_idx[3*6 + 5];
    assign br_resolve_valid   = !full_flush_h[br_resolve_hart] && wb_br_valid;
    assign br_resolve_mispred = rob_br_flush_valid;
    assign br_resolve_ckpt_id = wb_br_ckpt_id;
    assign br_mispred_fire    = br_resolve_valid && br_resolve_mispred;
    assign br_clear_fire      = br_resolve_valid && !br_resolve_mispred;
    assign br_bit             = 4'b0001 << br_resolve_ckpt_id;

    // LSQ 4-wide load/store commit counts for rob_comm_hart (excluding already-retired clean MMIO store)
    always_comb begin
        logic [3:0] ld_mask, st_mask;
        logic [5:0] cidx;
        for (int k = 0; k < 4; k++) begin
            cidx       = rob_comm_rob_idx[k*6 +: 6];
            ld_mask[k] = rob_comm_valid[k] && rob_is_load_q[cidx];
            st_mask[k] = rob_comm_valid[k] && rob_comm_is_store[k] &&
                         !(mmio_st_retired_rob_valid_q[rob_comm_hart] && (cidx == mmio_st_retired_rob_idx_q[rob_comm_hart]));
        end
        lsq_comm_ld_cnt = {2'b00, ld_mask[0]} + {2'b00, ld_mask[1]} +
                          {2'b00, ld_mask[2]} + {2'b00, ld_mask[3]};
        lsq_comm_st_cnt = {2'b00, st_mask[0]} + {2'b00, st_mask[1]} +
                          {2'b00, st_mask[2]} + {2'b00, st_mask[3]};
    end

    // Committed branch history update to BranchPredictor
    always_comb begin
        logic [5:0] bidx;
        bidx            = 6'd0;
        bp_comm_valid   = 1'b0;
        bp_comm_hart    = rob_comm_hart;
        bp_comm_br_type = BR_COND;
        bp_comm_taken   = 1'b0;
        for (int k = 0; k < 4; k++) begin
            if (!bp_comm_valid && rob_comm_valid[k] && rob_comm_is_branch[k]) begin
                bidx            = rob_comm_rob_idx[k*6 +: 6];
                bp_comm_valid   = 1'b1;
                bp_comm_br_type = rob_br_type_q[bidx];
                bp_comm_taken   = rob_br_taken_q[bidx];
            end
        end
    end

    // NE Control, MMU & Local AXI Arbiter Macro (2x CSR_File + I/D-TLB + Sv32_PTW + Core_AXI_Arbiter)
    wire [5:0]  h0_head_idx = rob_head_idx_h[5:0];
    wire [5:0]  h1_head_idx = rob_head_idx_h[11:6];
    wire [31:0] h0_csr_wdata = rob_csr_use_imm_q[h0_head_idx]
                               ? {27'b0, head_instr_h[0][19:15]} : prf_head_rs1_data;
    wire [31:0] h1_csr_wdata = rob_csr_use_imm_q[h1_head_idx]
                               ? {27'b0, head_instr_h[1][19:15]} : prf_head_rs1_data;
    wire [1:0]  h_is_cm_vec  = {rob_comm_hart, ~rob_comm_hart};

    logic [63:0] ctrl_csr_rdata_pk, ctrl_trap_target_pk, ctrl_mepc_pk, ctrl_sepc_pk, ctrl_satp_pk;
    logic [7:0]  ctrl_irq_cause_pk;
    logic [5:0]  ctrl_frm_pk;
    logic [3:0]  ctrl_priv_mode_pk, ctrl_mstatus_mpp_pk;
`ifdef SIMULATION
    logic [63:0] ctrl_rvfi_mstatus_pk;
    logic [9:0]  ctrl_rvfi_fflags_pk;
    assign csr_rvfi_mstatus_out[0] = ctrl_rvfi_mstatus_pk[31:0];
    assign csr_rvfi_mstatus_out[1] = ctrl_rvfi_mstatus_pk[63:32];
    assign csr_rvfi_fflags_out[0]  = ctrl_rvfi_fflags_pk[4:0];
    assign csr_rvfi_fflags_out[1]  = ctrl_rvfi_fflags_pk[9:5];
`endif

    assign csr_rdata_csr[0]      = ctrl_csr_rdata_pk[31:0];
    assign csr_rdata_csr[1]      = ctrl_csr_rdata_pk[63:32];
    assign trap_target_pc_csr[0] = ctrl_trap_target_pk[31:0];
    assign trap_target_pc_csr[1] = ctrl_trap_target_pk[63:32];
    assign mepc_csr[0]           = ctrl_mepc_pk[31:0];
    assign mepc_csr[1]           = ctrl_mepc_pk[63:32];
    assign sepc_csr[0]           = ctrl_sepc_pk[31:0];
    assign sepc_csr[1]           = ctrl_sepc_pk[63:32];
    assign satp_csr[0]           = ctrl_satp_pk[31:0];
    assign satp_csr[1]           = ctrl_satp_pk[63:32];
    assign irq_cause_csr[0]      = ctrl_irq_cause_pk[3:0];
    assign irq_cause_csr[1]      = ctrl_irq_cause_pk[7:4];
    assign frm_csr[0]            = ctrl_frm_pk[2:0];
    assign frm_csr[1]            = ctrl_frm_pk[5:3];
    assign priv_mode_csr[0]      = ctrl_priv_mode_pk[1:0];
    assign priv_mode_csr[1]      = ctrl_priv_mode_pk[3:2];
    assign mstatus_mpp_csr[0]    = ctrl_mstatus_mpp_pk[1:0];
    assign mstatus_mpp_csr[1]    = ctrl_mstatus_mpp_pk[3:2];

    Core_Ctrl_MMU u_core_ctrl_mmu (
        .clk                   (clk),
        .reset                 (reset),
        .core_id               (core_id),
        .msip_irq              (msip_irq),
        .mtip_irq              (mtip_irq),
        .meip_irq              (meip_irq),
        .seip_irq              (seip_irq),
        .mtime_in              (mtime_in),
        .csr_addr_pk           ({head_csr_addr_h[1], head_csr_addr_h[0]}),
        .csr_req               ({rob_head_valid_h[1] && head_is_csr_h[1], rob_head_valid_h[0] && head_is_csr_h[0]}),
        .csr_we                ({head_csr_we_h[1], head_csr_we_h[0]}),
        .csr_cmd_pk            ({rob_csr_cmd_q[h1_head_idx], rob_csr_cmd_q[h0_head_idx]}),
        .csr_wdata_pk          ({h1_csr_wdata, h0_csr_wdata}),
        .csr_commit            (h_is_cm_vec & {2{head_csr_commit}}),
        .csr_rdata_pk          (ctrl_csr_rdata_pk),
        .csr_illegal           (csr_illegal_csr),
        .trap_valid            (h_is_cm_vec & {2{rob_trap_flush_valid}}),
        .trap_is_irq           (rob_trap_is_irq),
        .trap_cause            (rob_trap_cause),
        .trap_pc               (rob_trap_pc),
        .trap_tval             (rob_trap_tval),
        .mret_valid            (h_is_cm_vec & {2{head_mret_commit}}),
        .sret_valid            (h_is_cm_vec & {2{head_sret_commit}}),
        .trap_target_pc_pk     (ctrl_trap_target_pk),
        .trap_to_smode         (trap_to_smode_csr),
        .mepc_pk               (ctrl_mepc_pk),
        .sepc_pk               (ctrl_sepc_pk),
        .irq_pending           (irq_pending_csr),
        .irq_cause_pk          (ctrl_irq_cause_pk),
        .irq_to_smode          (irq_to_smode_csr),
        .wfi_wake              (wfi_wake_csr),
        .fpu_fflags_we         (h_is_cm_vec & {2{(rob_comm_fflags != 5'b00000)}}),
        .fpu_fflags_in         (rob_comm_fflags),
        .frm_pk                (ctrl_frm_pk),
        .instret_inc_pk        ({(rob_comm_hart ? rob_comm_count : 3'd0), (~rob_comm_hart ? rob_comm_count : 3'd0)}),
        .l1i_miss_inc          ({l1i_miss_pulse && fetch_hart_q, l1i_miss_pulse && !fetch_hart_q}),
        .l1d_miss_inc          ({1'b0, l1d_miss_pulse}),
        .priv_mode_pk          (ctrl_priv_mode_pk),
        .satp_pk               (ctrl_satp_pk),
        .mstatus_sum           (mstatus_sum_csr),
        .mstatus_mxr           (mstatus_mxr_csr),
        .mstatus_tvm           (mstatus_tvm_csr),
        .mstatus_tw            (mstatus_tw_csr),
        .mstatus_tsr           (mstatus_tsr_csr),
        .mstatus_mprv          (mstatus_mprv_csr),
        .mstatus_mpp_pk        (ctrl_mstatus_mpp_pk),
        .itlb_req_valid        (itlb_req_valid),
        .itlb_req_hart         (fetch_hart_q),
        .itlb_req_va           (cur_pc_IF),
        .itlb_hit              (itlb_hit),
        .itlb_miss             (itlb_miss),
        .itlb_pa_ppn           (itlb_pa_ppn),
        .itlb_page_fault       (itlb_page_fault),
        .dtlb_req_valid        (lsq_dtlb_req_valid),
        .dtlb_req_hart         (lsq_dtlb_req_hart),
        .dtlb_req_is_store     (lsq_dtlb_req_is_store),
        .dtlb_req_va           (lsq_dtlb_req_va),
        .dtlb_hit              (dtlb_hit),
        .dtlb_miss             (dtlb_miss),
        .dtlb_pa_ppn           (dtlb_pa_ppn),
        .dtlb_page_fault       (dtlb_page_fault),
        .sfence_valid          (head_sfence_commit),
        .sfence_hart           (rob_comm_hart),
        .sfence_rs1_zero       (head_sfence_rs1_zero),
        .sfence_rs2_zero       (head_sfence_rs2_zero),
        .sfence_vaddr          (head_sfence_vaddr),
        .sfence_asid           (head_sfence_asid),
        .full_flush_h          (full_flush_h),
        .ptw_itlb_miss_i       (ptw_itlb_miss_i),
        .ptw_itlb_hart_i       (ptw_itlb_hart_i),
        .ptw_itlb_va_i         (ptw_itlb_va_i),
        .ptw_itlb_abort_h      (if_redirect_h),
        .ptw_dtlb_abort_h      (ptw_dtlb_abort_h),
        .ptw_itlb_refill_valid (ptw_itlb_refill_valid),
        .ptw_itlb_page_fault   (ptw_itlb_page_fault),
        .ptw_itlb_access_fault (ptw_itlb_access_fault),
        .ptw_dtlb_refill_valid (ptw_dtlb_refill_valid),
        .ptw_dtlb_page_fault   (ptw_dtlb_page_fault),
        .ptw_dtlb_access_fault (ptw_dtlb_access_fault),
        .ptw_resp_hart         (ptw_resp_hart),
        .ptw_busy              (ptw_busy),
        .ptw_active_hart       (ptw_active_hart),
        .l1i_axi_araddr        (l1i_axi.araddr),
        .l1i_axi_arlen         (l1i_axi.arlen),
        .l1i_axi_arvalid       (l1i_axi.arvalid),
        .l1i_axi_arready       (l1i_axi.arready),
        .l1i_axi_rdata         (l1i_axi.rdata),
        .l1i_axi_rlast         (l1i_axi.rlast),
        .l1i_axi_rvalid        (l1i_axi.rvalid),
        .l1i_axi_rready        (l1i_axi.rready),
        .l1i_axi_rresp         (l1i_axi.rresp),
        .l1d_axi_arid          (l1d_axi.arid),
        .l1d_axi_araddr        (l1d_axi.araddr),
        .l1d_axi_arlen         (l1d_axi.arlen),
        .l1d_axi_arvalid       (l1d_axi.arvalid),
        .l1d_axi_arready       (l1d_axi.arready),
        .l1d_axi_rid           (l1d_axi.rid),
        .l1d_axi_rdata         (l1d_axi.rdata),
        .l1d_axi_rlast         (l1d_axi.rlast),
        .l1d_axi_rvalid        (l1d_axi.rvalid),
        .l1d_axi_rready        (l1d_axi.rready),
        .l1d_axi_rresp         (l1d_axi.rresp),
        .l1d_axi_awaddr        (l1d_axi.awaddr),
        .l1d_axi_awlen         (l1d_axi.awlen),
        .l1d_axi_awvalid       (l1d_axi.awvalid),
        .l1d_axi_awready       (l1d_axi.awready),
        .l1d_axi_wdata         (l1d_axi.wdata),
        .l1d_axi_wlast         (l1d_axi.wlast),
        .l1d_axi_wvalid        (l1d_axi.wvalid),
        .l1d_axi_wready        (l1d_axi.wready),
        .l1d_axi_wstrb         (l1d_axi.wstrb),
        .l1d_axi_bresp         (l1d_axi.bresp),
        .l1d_axi_bvalid        (l1d_axi.bvalid),
        .l1d_axi_bready        (l1d_axi.bready),
        .m_mem_arid            (m_mem_axi_arid),
        .m_mem_araddr          (m_mem_axi_araddr),
        .m_mem_arlen           (m_mem_axi_arlen),
        .m_mem_arvalid         (m_mem_axi_arvalid),
        .m_mem_arready         (m_mem_axi_arready),
        .m_mem_rid             (m_mem_axi_rid),
        .m_mem_rdata           (m_mem_axi_rdata),
        .m_mem_rlast           (m_mem_axi_rlast),
        .m_mem_rvalid          (m_mem_axi_rvalid),
        .m_mem_rready          (m_mem_axi_rready),
        .m_mem_rresp           (m_mem_axi_rresp),
        .m_mem_awaddr          (m_mem_axi_awaddr),
        .m_mem_awlen           (m_mem_axi_awlen),
        .m_mem_awvalid         (m_mem_axi_awvalid),
        .m_mem_awready         (m_mem_axi_awready),
        .m_mem_wdata           (m_mem_axi_wdata),
        .m_mem_wlast           (m_mem_axi_wlast),
        .m_mem_wvalid          (m_mem_axi_wvalid),
        .m_mem_wready          (m_mem_axi_wready),
        .m_mem_wstrb           (m_mem_axi_wstrb),
        .m_mem_bresp           (m_mem_axi_bresp),
        .m_mem_bvalid          (m_mem_axi_bvalid),
        .m_mem_bready          (m_mem_axi_bready),
        .m_mmio_araddr         (m_mmio_axi_araddr),
        .m_mmio_arlen          (m_mmio_axi_arlen),
        .m_mmio_arvalid        (m_mmio_axi_arvalid),
        .m_mmio_arready        (m_mmio_axi_arready),
        .m_mmio_rdata          (m_mmio_axi_rdata),
        .m_mmio_rlast          (m_mmio_axi_rlast),
        .m_mmio_rvalid         (m_mmio_axi_rvalid),
        .m_mmio_rready         (m_mmio_axi_rready),
        .m_mmio_rresp          (m_mmio_axi_rresp),
        .m_mmio_awaddr         (m_mmio_axi_awaddr),
        .m_mmio_awlen          (m_mmio_axi_awlen),
        .m_mmio_awvalid        (m_mmio_axi_awvalid),
        .m_mmio_awready        (m_mmio_axi_awready),
        .m_mmio_wdata          (m_mmio_axi_wdata),
        .m_mmio_wlast          (m_mmio_axi_wlast),
        .m_mmio_wvalid         (m_mmio_axi_wvalid),
        .m_mmio_wready         (m_mmio_axi_wready),
        .m_mmio_wstrb          (m_mmio_axi_wstrb),
        .m_mmio_bresp          (m_mmio_axi_bresp),
        .m_mmio_bvalid         (m_mmio_axi_bvalid),
        .m_mmio_bready         (m_mmio_axi_bready)
`ifdef SIMULATION
        ,
        .csr_rvfi_mstatus_pk   (ctrl_rvfi_mstatus_pk),
        .csr_rvfi_fflags_pk    (ctrl_rvfi_fflags_pk)
`endif
    );

    // Tie off diagnostic/status outputs intentionally unused in core datapath
    logic _unused_core_signals;
    assign _unused_core_signals = &{1'b0,
        l1i_instr_out_unused, l1d_snoop_ready_unused,
        bp_pred_btb_hit, fb_deq_pred_br_type, fb_full_h, if_any_runnable,
        rn_stall_fl_empty, rn_stall_ckpt_full, rn_int_fl_free_cnt, rn_fp_fl_free_cnt, rn_ckpt_busy_out,
        iq_int_iss_rd_is_fp_unused, iq_int_iss_src1_is_fp_unused, iq_int_iss_src2_is_fp_unused,
        iq_int_iss_src3_tag_unused, iq_int_iss_fu_class_unused, iq_int_count, iq_int_empty, iq_int_full,
        iq_fp_iss_src1_is_fp_unused, iq_fp_iss_src2_is_fp_unused, iq_fp_iss_fu_class_unused,
        iq_fp_count, iq_fp_empty, iq_fp_full,
        iq_mem_iss_prd_unused, iq_mem_iss_rd_we_unused, iq_mem_iss_rd_is_fp_unused,
        iq_mem_iss_src1_is_fp_unused, iq_mem_iss_src3_tag_unused, iq_mem_iss_fu_class_unused,
        iq_mem_count, iq_mem_empty, iq_mem_full,
        muldiv_free, fp_subcore_free,
        lsq_ld_wb_rob_idx, lsq_lq_count_h, lsq_sq_count_h, lsq_empty_h,
        rob_br_flush_rob_idx, rob_br_flush_ckpt_id, rob_count_h, rob_empty_h, rob_full_h,
        trap_to_smode_csr, irq_to_smode_csr, ptw_busy, ptw_active_hart,
        RVFI_NRET[0]
    };

`ifdef SIMULATION
    // =========================================================================
    // 13. Simulation-Only 4-Wide RVFI Commit Port (1-Cycle Registered at CM)
    // =========================================================================
    logic [63:0] rvfi_rob_rd_wdata_q  [0:63];
    logic [31:0] rvfi_rob_pc_wdata_q  [0:63];
    logic [31:0] rvfi_rob_mem_addr_q  [0:63];
    logic [7:0]  rvfi_rob_mem_rmask_q [0:63];
    logic [7:0]  rvfi_rob_mem_wmask_q [0:63];
    logic [63:0] rvfi_rob_mem_rdata_q [0:63];
    logic [63:0] rvfi_rob_mem_wdata_q [0:63];
    logic [4:0]  rvfi_rob_fflags_q    [0:63];

    function automatic logic [7:0] rvfi_mem_mask_from_f3(input logic [2:0] f3);
        case (f3)
            3'b000, 3'b100: rvfi_mem_mask_from_f3 = 8'h01;
            3'b001, 3'b101: rvfi_mem_mask_from_f3 = 8'h03;
            3'b010:         rvfi_mem_mask_from_f3 = 8'h0F;
            3'b011:         rvfi_mem_mask_from_f3 = 8'hFF;
            default:        rvfi_mem_mask_from_f3 = 8'h0F;
        endcase
    endfunction

    always_ff @(posedge clk) begin
        if (reset) begin
            for (int i = 0; i < 64; i++) begin
                rvfi_rob_rd_wdata_q[i]  <= 64'h0;
                rvfi_rob_pc_wdata_q[i]  <= 32'h0;
                rvfi_rob_mem_addr_q[i]  <= 32'h0;
                rvfi_rob_mem_rmask_q[i] <= 8'h0;
                rvfi_rob_mem_wmask_q[i] <= 8'h0;
                rvfi_rob_mem_rdata_q[i] <= 64'h0;
                rvfi_rob_mem_wdata_q[i] <= 64'h0;
                rvfi_rob_fflags_q[i]    <= 5'b0;
            end
        end else begin
            // Initialize sideband entries at DISP
            if (disp_fire) begin
                for (int k = 0; k < 4; k++) begin
                    if (disp_valid_q[k]) begin
                        logic [5:0] idx;
                        idx = rob_alloc_rob_idx[k*6 +: 6];
                        rvfi_rob_rd_wdata_q[idx]  <= 64'h0;
                        rvfi_rob_pc_wdata_q[idx]  <= disp_pc_q[k] + 32'd4;
                        rvfi_rob_mem_addr_q[idx]  <= 32'h0;
                        rvfi_rob_mem_rmask_q[idx] <= disp_is_load_q[k]  ? rvfi_mem_mask_from_f3(disp_funct3_q[k]) : 8'h0;
                        rvfi_rob_mem_wmask_q[idx] <= disp_is_store_q[k] ? rvfi_mem_mask_from_f3(disp_funct3_q[k]) : 8'h0;
                        rvfi_rob_mem_rdata_q[idx] <= 64'h0;
                        rvfi_rob_mem_wdata_q[idx] <= 64'h0;
                        rvfi_rob_fflags_q[idx]    <= 5'b0;
                    end
                end
            end

            // Capture writeback results across all 8 execution writeback ports
            for (int p = 0; p < 4; p++) begin
                if (wb_alu_valid[p]) begin
                    rvfi_rob_rd_wdata_q[wb_alu_rob_idx[p*6 +: 6]] <= {32'h0, wb_alu_data[p*32 +: 32]};
                end
            end
            if (wb_br_valid) begin
                rvfi_rob_pc_wdata_q[wb_alu_rob_idx[3*6 +: 6]] <= wb_br_target;
            end
            if (wb_muldiv_valid) begin
                rvfi_rob_rd_wdata_q[wb_muldiv_rob_idx] <= {32'h0, wb_muldiv_data};
            end
            for (int c = 0; c < 2; c++) begin
                if (wb_fp_valid[c]) begin
                    rvfi_rob_rd_wdata_q[wb_fp_rob_idx[c*6 +: 6]] <= wb_fp_rd_is_int[c]
                        ? {32'h0, wb_fp_data[c*64 +: 32]}
                        : wb_fp_data[c*64 +: 64];
                    rvfi_rob_fflags_q[wb_fp_rob_idx[c*6 +: 6]] <= wb_fp_fflags[c*5 +: 5];
                end
            end

            // Capture AGU virtual address & unshifted store data when LSQ accepts AGU op
            if (rr_mem_valid_q && lsq_agu_ready && !rr_mem_squashed) begin
                rvfi_rob_mem_addr_q[rr_mem_rob_idx_q]  <= rr_mem_base_eff + rr_mem_imm_q;
                rvfi_rob_mem_wdata_q[rr_mem_rob_idx_q] <= rr_mem_store_data_eff;
            end

            // Capture extracted load data on LSU load WB (zero-extended for INT, 64b for FP)
            if (lsq_ld_wb_valid) begin
                rvfi_rob_rd_wdata_q[lsq_ld_wb_rob_idx]  <= lsq_ld_wb_rd_is_fp
                    ? lsq_ld_wb_data : {32'h0, lsq_ld_wb_data[31:0]};
                rvfi_rob_mem_rdata_q[lsq_ld_wb_rob_idx] <= lsq_ld_wb_rd_is_fp
                    ? lsq_ld_wb_data : {32'h0, lsq_ld_wb_data[31:0]};
            end
        end
    end

    // Registered 4-wide 2-Hart RVFI outputs (CSR mstatus/satp live post-commit for rvfi_hart_q)
    logic [63:0] rvfi_order_q [0:1];
    logic        rvfi_hart_q;
    logic        rvfi_lane0_is_csr_q;
    logic [4:0]  rvfi_fflags_prefix_q [0:3];

    assign rvfi_hart_id = {4{3'd0, rvfi_hart_q}};

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            rvfi_csr_mstatus[k*32 +: 32] = csr_rvfi_mstatus_out[rvfi_hart_q];
            rvfi_csr_satp[k*32 +: 32]    = satp_csr[rvfi_hart_q];
        end
        rvfi_csr_fflags[0*5 +: 5] = rvfi_lane0_is_csr_q ? csr_rvfi_fflags_out[rvfi_hart_q] : rvfi_fflags_prefix_q[0];
        rvfi_csr_fflags[1*5 +: 5] = rvfi_fflags_prefix_q[1];
        rvfi_csr_fflags[2*5 +: 5] = rvfi_fflags_prefix_q[2];
        rvfi_csr_fflags[3*5 +: 5] = rvfi_fflags_prefix_q[3];
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            rvfi_valid          <= 4'b0000;
            rvfi_hart_q         <= 1'b0;
            rvfi_order          <= 256'd0;
            rvfi_order_q[0]     <= 64'd0;
            rvfi_order_q[1]     <= 64'd0;
            rvfi_insn           <= 128'd0;
            rvfi_trap           <= 4'b0000;
            rvfi_trap_cause     <= 128'd0;
            rvfi_mode           <= {4{2'b11}};
            rvfi_pc_rdata       <= 128'd0;
            rvfi_pc_wdata       <= 128'd0;
            rvfi_rd_addr        <= 20'd0;
            rvfi_rd_wdata       <= 256'd0;
            rvfi_rd_is_fp       <= 4'b0000;
            rvfi_mem_addr       <= 128'd0;
            rvfi_mem_rmask      <= 32'd0;
            rvfi_mem_wmask      <= 32'd0;
            rvfi_mem_rdata      <= 256'd0;
            rvfi_mem_wdata      <= 256'd0;
            rvfi_lane0_is_csr_q <= 1'b0;
            for (int k = 0; k < 4; k++) rvfi_fflags_prefix_q[k] <= 5'b0;
        end else if (rob_trap_flush_valid) begin
            rvfi_valid            <= 4'b0001;
            rvfi_hart_q           <= rob_comm_hart;
            rvfi_order            <= 256'd0;
            rvfi_order[63:0]      <= rvfi_order_q[rob_comm_hart];
            rvfi_order_q[rob_comm_hart] <= rvfi_order_q[rob_comm_hart] + 64'd1;
            rvfi_insn             <= 128'd0;
            rvfi_insn[31:0]       <= rob_instr_q[rob_head_idx_cm];
            rvfi_trap             <= 4'b0001;
            rvfi_trap_cause       <= 128'd0;
            rvfi_trap_cause[31:0] <= {rob_trap_is_irq, 27'b0, rob_trap_cause};
            rvfi_mode             <= {4{priv_mode_csr[rob_comm_hart]}};
            rvfi_pc_rdata         <= 128'd0;
            rvfi_pc_rdata[31:0]   <= rob_trap_pc;
            rvfi_pc_wdata         <= 128'd0;
            rvfi_pc_wdata[31:0]   <= trap_target_pc_csr[rob_comm_hart];
            rvfi_rd_addr          <= 20'd0;
            rvfi_rd_wdata         <= 256'd0;
            rvfi_rd_is_fp         <= 4'b0000;
            rvfi_mem_addr         <= 128'd0;
            rvfi_mem_rmask        <= 32'd0;
            rvfi_mem_wmask        <= 32'd0;
            rvfi_mem_rdata        <= 256'd0;
            rvfi_mem_wdata        <= 256'd0;
            rvfi_lane0_is_csr_q   <= 1'b0;
            rvfi_fflags_prefix_q[0] <= csr_rvfi_fflags_out[rob_comm_hart];
            rvfi_fflags_prefix_q[1] <= csr_rvfi_fflags_out[rob_comm_hart];
            rvfi_fflags_prefix_q[2] <= csr_rvfi_fflags_out[rob_comm_hart];
            rvfi_fflags_prefix_q[3] <= csr_rvfi_fflags_out[rob_comm_hart];
        end else if (rob_comm_valid != 4'b0000) begin
            logic [4:0] f_run;
            f_run = csr_rvfi_fflags_out[rob_comm_hart];

            rvfi_valid                  <= rob_comm_valid;
            rvfi_hart_q                 <= rob_comm_hart;
            rvfi_order_q[rob_comm_hart] <= rvfi_order_q[rob_comm_hart] + {61'd0, rob_comm_count};
            rvfi_trap                   <= 4'b0000;
            rvfi_trap_cause             <= 128'd0;
            rvfi_lane0_is_csr_q         <= head_csr_commit;

            for (int k = 0; k < 4; k++) begin
                logic [5:0]  cidx;
                logic [4:0]  crd;
                logic [31:0] cpc_w;

                cidx = rob_comm_rob_idx[k*6 +: 6];
                crd  = rob_comm_rd_arch[k*5 +: 5];

                if (rob_comm_valid[k]) begin
                    f_run = f_run | rvfi_rob_fflags_q[cidx];
                    rvfi_fflags_prefix_q[k] <= f_run;

                    rvfi_order[k*64 +: 64]   <= rvfi_order_q[rob_comm_hart] + {61'd0, k[2:0]};
                    rvfi_insn[k*32 +: 32]    <= rob_instr_q[cidx];
                    rvfi_mode[k*2 +: 2]      <= priv_mode_csr[rob_comm_hart];
                    rvfi_pc_rdata[k*32 +: 32]<= rob_comm_pc[k*32 +: 32];

                    if (k == 0 && head_mret_commit)      cpc_w = mepc_csr[rob_comm_hart];
                    else if (k == 0 && head_sret_commit) cpc_w = sepc_csr[rob_comm_hart];
                    else                                 cpc_w = rvfi_rob_pc_wdata_q[cidx];
                    rvfi_pc_wdata[k*32 +: 32] <= cpc_w;

                    if (rob_comm_rd_we[k] && rob_comm_rd_is_fp[k]) begin
                        rvfi_rd_addr[k*5 +: 5]    <= crd;
                        rvfi_rd_wdata[k*64 +: 64] <= rvfi_rob_rd_wdata_q[cidx];
                        rvfi_rd_is_fp[k]          <= 1'b1;
                    end else if (rob_comm_rd_we[k] && (crd != 5'd0)) begin
                        rvfi_rd_addr[k*5 +: 5]    <= crd;
                        rvfi_rd_wdata[k*64 +: 64] <= (k == 0 && head_csr_commit)
                                                     ? {32'h0, csr_rdata_csr[rob_comm_hart]}
                                                     : rvfi_rob_rd_wdata_q[cidx];
                        rvfi_rd_is_fp[k]          <= 1'b0;
                    end else begin
                        rvfi_rd_addr[k*5 +: 5]    <= 5'd0;
                        rvfi_rd_wdata[k*64 +: 64] <= 64'h0;
                        rvfi_rd_is_fp[k]          <= 1'b0;
                    end

                    if (rob_is_load_q[cidx]) begin
                        rvfi_mem_addr[k*32 +: 32]  <= rvfi_rob_mem_addr_q[cidx];
                        rvfi_mem_rmask[k*8 +: 8]   <= rvfi_rob_mem_rmask_q[cidx];
                        rvfi_mem_wmask[k*8 +: 8]   <= 8'h0;
                        rvfi_mem_rdata[k*64 +: 64] <= rvfi_rob_mem_rdata_q[cidx];
                        rvfi_mem_wdata[k*64 +: 64] <= 64'h0;
                    end else if (rob_comm_is_store[k]) begin
                        rvfi_mem_addr[k*32 +: 32]  <= rvfi_rob_mem_addr_q[cidx];
                        rvfi_mem_rmask[k*8 +: 8]   <= 8'h0;
                        rvfi_mem_wmask[k*8 +: 8]   <= rvfi_rob_mem_wmask_q[cidx];
                        rvfi_mem_rdata[k*64 +: 64] <= 64'h0;
                        rvfi_mem_wdata[k*64 +: 64] <= rvfi_rob_mem_wdata_q[cidx];
                    end else begin
                        rvfi_mem_addr[k*32 +: 32]  <= 32'h0;
                        rvfi_mem_rmask[k*8 +: 8]   <= 8'h0;
                        rvfi_mem_wmask[k*8 +: 8]   <= 8'h0;
                        rvfi_mem_rdata[k*64 +: 64] <= 64'h0;
                        rvfi_mem_wdata[k*64 +: 64] <= 64'h0;
                    end
                end else begin
                    rvfi_fflags_prefix_q[k]    <= f_run;
                    rvfi_order[k*64 +: 64]     <= 64'd0;
                    rvfi_insn[k*32 +: 32]      <= 32'h0;
                    rvfi_mode[k*2 +: 2]        <= priv_mode_csr[rob_comm_hart];
                    rvfi_pc_rdata[k*32 +: 32]  <= 32'h0;
                    rvfi_pc_wdata[k*32 +: 32]  <= 32'h0;
                    rvfi_rd_addr[k*5 +: 5]     <= 5'd0;
                    rvfi_rd_wdata[k*64 +: 64]  <= 64'h0;
                    rvfi_rd_is_fp[k]           <= 1'b0;
                    rvfi_mem_addr[k*32 +: 32]  <= 32'h0;
                    rvfi_mem_rmask[k*8 +: 8]   <= 8'h0;
                    rvfi_mem_wmask[k*8 +: 8]   <= 8'h0;
                    rvfi_mem_rdata[k*64 +: 64] <= 64'h0;
                    rvfi_mem_wdata[k*64 +: 64] <= 64'h0;
                end
            end
        end else begin
            rvfi_valid          <= 4'b0000;
            rvfi_lane0_is_csr_q <= 1'b0;
        end
    end
`endif

endmodule
