`timescale 1ns/1ps

// ============================================================================
// Core_Ctrl_MMU - NE Control, MMU & Local AXI Arbiter Macro (Tier-1A met4_only)
// ============================================================================
// Physically groups the core's control/MMU/bus blocks into a single flat-port
// hardened macro in the North-East quadrant of RISCV_Core_Tile:
//   - 2x CSR_File (Hart 0 & Hart 1, mhartid = {core_id, hart_idx})
//   - u_itlb (16-entry FA hart-tagged I-TLB)
//   - u_dtlb (16-entry FA hart-tagged D-TLB)
//   - u_ptw  (4-requestor Sv32 Hardware Page Table Walker)
//   - u_axi_arb (Core_AXI_Arbiter: L1D/PTW/L1I -> 64b L2 + 32b MMIO)
// ============================================================================
module Core_Ctrl_MMU (
    input  logic        clk,
    input  logic        reset,
    input  logic [1:0]  core_id,

    // ------------------------------------------------------------------------
    // External Interrupts & Shared Timer (from SoC_Peripherals / Uncore)
    // ------------------------------------------------------------------------
    input  logic [1:0]  msip_irq,
    input  logic [1:0]  mtip_irq,
    input  logic [1:0]  meip_irq,
    input  logic [1:0]  seip_irq,
    input  logic [63:0] mtime_in,

    // ------------------------------------------------------------------------
    // Dual-Hart CSR Access & Commit Interface (packed h0 at [0*W+:W], h1 at [1*W+:W])
    // ------------------------------------------------------------------------
    input  logic [23:0] csr_addr_pk,
    input  logic [1:0]  csr_req,
    input  logic [1:0]  csr_we,
    input  logic [3:0]  csr_cmd_pk,
    input  logic [63:0] csr_wdata_pk,
    input  logic [1:0]  csr_commit,
    output logic [63:0] csr_rdata_pk,
    output logic [1:0]  csr_illegal,

    input  logic [1:0]  trap_valid,
    input  logic        trap_is_irq,
    input  logic [3:0]  trap_cause,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_tval,
    input  logic [1:0]  mret_valid,
    input  logic [1:0]  sret_valid,
    output logic [63:0] trap_target_pc_pk,
    output logic [1:0]  trap_to_smode,
    output logic [63:0] mepc_pk,
    output logic [63:0] sepc_pk,

    output logic [1:0]  irq_pending,
    output logic [7:0]  irq_cause_pk,
    output logic [1:0]  irq_to_smode,
    output logic [1:0]  wfi_wake,

    input  logic [1:0]  fpu_fflags_we,
    input  logic [4:0]  fpu_fflags_in,
    output logic [5:0]  frm_pk,
    input  logic [5:0]  instret_inc_pk,
    input  logic [1:0]  l1i_miss_inc,
    input  logic [1:0]  l1d_miss_inc,

    output logic [3:0]  priv_mode_pk,
    output logic [63:0] satp_pk,
    output logic [1:0]  mstatus_sum,
    output logic [1:0]  mstatus_mxr,
    output logic [1:0]  mstatus_tvm,
    output logic [1:0]  mstatus_tw,
    output logic [1:0]  mstatus_tsr,
    output logic [1:0]  mstatus_mprv,
    output logic [3:0]  mstatus_mpp_pk,

    // ------------------------------------------------------------------------
    // I-TLB & D-TLB Lookup + SFENCE.VMA + PTW Control
    // ------------------------------------------------------------------------
    input  logic        itlb_req_valid,
    input  logic        itlb_req_hart,
    input  logic [31:0] itlb_req_va,
    output logic        itlb_hit,
    output logic        itlb_miss,
    output logic [19:0] itlb_pa_ppn,
    output logic        itlb_page_fault,

    input  logic        dtlb_req_valid,
    input  logic        dtlb_req_hart,
    input  logic        dtlb_req_is_store,
    input  logic [31:0] dtlb_req_va,
    output logic        dtlb_hit,
    output logic        dtlb_miss,
    output logic [19:0] dtlb_pa_ppn,
    output logic        dtlb_page_fault,

    input  logic        sfence_valid,
    input  logic        sfence_hart,
    input  logic        sfence_rs1_zero,
    input  logic        sfence_rs2_zero,
    input  logic [31:0] sfence_vaddr,
    input  logic [8:0]  sfence_asid,
    input  logic [1:0]  full_flush_h,

    input  logic        ptw_itlb_miss_i,
    input  logic        ptw_itlb_hart_i,
    input  logic [31:0] ptw_itlb_va_i,
    input  logic [1:0]  ptw_itlb_abort_h,
    input  logic [1:0]  ptw_dtlb_abort_h,
    output logic        ptw_itlb_refill_valid,
    output logic        ptw_itlb_page_fault,
    output logic        ptw_itlb_access_fault,
    output logic        ptw_dtlb_refill_valid,
    output logic        ptw_dtlb_page_fault,
    output logic        ptw_dtlb_access_fault,
    output logic        ptw_resp_hart,
    output logic        ptw_busy,
    output logic        ptw_active_hart,

    // ------------------------------------------------------------------------
    // Core-Internal Cache Masters (L1I 32b RO, L1D 64b RW)
    // ------------------------------------------------------------------------
    input  logic [31:0] l1i_axi_araddr,
    input  logic [7:0]  l1i_axi_arlen,
    input  logic        l1i_axi_arvalid,
    output logic        l1i_axi_arready,
    output logic [31:0] l1i_axi_rdata,
    output logic        l1i_axi_rlast,
    output logic        l1i_axi_rvalid,
    input  logic        l1i_axi_rready,
    output logic [1:0]  l1i_axi_rresp,

    input  logic [1:0]  l1d_axi_arid,
    input  logic [31:0] l1d_axi_araddr,
    input  logic [7:0]  l1d_axi_arlen,
    input  logic        l1d_axi_arvalid,
    output logic        l1d_axi_arready,
    output logic [1:0]  l1d_axi_rid,
    output logic [63:0] l1d_axi_rdata,
    output logic        l1d_axi_rlast,
    output logic        l1d_axi_rvalid,
    input  logic        l1d_axi_rready,
    output logic [1:0]  l1d_axi_rresp,
    input  logic [31:0] l1d_axi_awaddr,
    input  logic [7:0]  l1d_axi_awlen,
    input  logic        l1d_axi_awvalid,
    output logic        l1d_axi_awready,
    input  logic [63:0] l1d_axi_wdata,
    input  logic        l1d_axi_wlast,
    input  logic        l1d_axi_wvalid,
    output logic        l1d_axi_wready,
    input  logic [7:0]  l1d_axi_wstrb,
    output logic [1:0]  l1d_axi_bresp,
    output logic        l1d_axi_bvalid,
    input  logic        l1d_axi_bready,

    // ------------------------------------------------------------------------
    // Downstream Tile Buses (64b Cacheable -> L2_Cache, 32b MMIO -> Peripherals)
    // ------------------------------------------------------------------------
    output logic [1:0]  m_mem_arid,
    output logic [31:0] m_mem_araddr,
    output logic [7:0]  m_mem_arlen,
    output logic        m_mem_arvalid,
    input  logic        m_mem_arready,
    input  logic [1:0]  m_mem_rid,
    input  logic [63:0] m_mem_rdata,
    input  logic        m_mem_rlast,
    input  logic        m_mem_rvalid,
    output logic        m_mem_rready,
    input  logic [1:0]  m_mem_rresp,
    output logic [31:0] m_mem_awaddr,
    output logic [7:0]  m_mem_awlen,
    output logic        m_mem_awvalid,
    input  logic        m_mem_awready,
    output logic [63:0] m_mem_wdata,
    output logic        m_mem_wlast,
    output logic        m_mem_wvalid,
    input  logic        m_mem_wready,
    output logic [7:0]  m_mem_wstrb,
    input  logic [1:0]  m_mem_bresp,
    input  logic        m_mem_bvalid,
    output logic        m_mem_bready,

    output logic [31:0] m_mmio_araddr,
    output logic [7:0]  m_mmio_arlen,
    output logic        m_mmio_arvalid,
    input  logic        m_mmio_arready,
    input  logic [31:0] m_mmio_rdata,
    input  logic        m_mmio_rlast,
    input  logic        m_mmio_rvalid,
    output logic        m_mmio_rready,
    input  logic [1:0]  m_mmio_rresp,
    output logic [31:0] m_mmio_awaddr,
    output logic [7:0]  m_mmio_awlen,
    output logic        m_mmio_awvalid,
    input  logic        m_mmio_awready,
    output logic [31:0] m_mmio_wdata,
    output logic        m_mmio_wlast,
    output logic        m_mmio_wvalid,
    input  logic        m_mmio_wready,
    output logic [3:0]  m_mmio_wstrb,
    input  logic [1:0]  m_mmio_bresp,
    input  logic        m_mmio_bvalid,
    output logic        m_mmio_bready
`ifdef SIMULATION
    ,
    output logic [63:0] csr_rvfi_mstatus_pk,
    output logic [9:0]  csr_rvfi_fflags_pk
`endif
);

    // ------------------------------------------------------------------------
    // 1. Dual-Hart CSR_File Instances (Hart 0 & Hart 1)
    // ------------------------------------------------------------------------
    logic [31:0] satp_h      [0:1];
    logic [1:0]  priv_mode_h [0:1];
    logic [1:0]  mpp_h       [0:1];

    genvar g_h;
    generate
        for (g_h = 0; g_h < 2; g_h++) begin : gen_csr
            CSR_File #(
                .HART_ID (32'(g_h))
            ) u_csr_file (
                .clk              (clk),
                .reset            (reset),
                .core_id          (core_id),
                .csr_addr         (csr_addr_pk[g_h*12 +: 12]),
                .csr_req          (csr_req[g_h]),
                .csr_we           (csr_we[g_h]),
                .csr_cmd          (csr_cmd_pk[g_h*2 +: 2]),
                .csr_wdata        (csr_wdata_pk[g_h*32 +: 32]),
                .csr_commit       (csr_commit[g_h]),
                .csr_rdata        (csr_rdata_pk[g_h*32 +: 32]),
                .csr_illegal      (csr_illegal[g_h]),
                .trap_valid       (trap_valid[g_h]),
                .trap_is_irq      (trap_is_irq),
                .trap_cause       (trap_cause),
                .trap_pc          (trap_pc),
                .trap_tval        (trap_tval),
                .mret_valid       (mret_valid[g_h]),
                .sret_valid       (sret_valid[g_h]),
                .trap_target_pc   (trap_target_pc_pk[g_h*32 +: 32]),
                .trap_to_smode    (trap_to_smode[g_h]),
                .mepc_out         (mepc_pk[g_h*32 +: 32]),
                .sepc_out         (sepc_pk[g_h*32 +: 32]),
                .msip_irq         (msip_irq[g_h]),
                .mtip_irq         (mtip_irq[g_h]),
                .meip_irq         (meip_irq[g_h]),
                .seip_irq         (seip_irq[g_h]),
                .irq_pending      (irq_pending[g_h]),
                .irq_cause        (irq_cause_pk[g_h*4 +: 4]),
                .irq_to_smode     (irq_to_smode[g_h]),
                .wfi_wake         (wfi_wake[g_h]),
                .fpu_fflags_we    (fpu_fflags_we[g_h]),
                .fpu_fflags_in    (fpu_fflags_in),
                .frm_out          (frm_pk[g_h*3 +: 3]),
                .instret_inc      (instret_inc_pk[g_h*3 +: 3]),
                .l1i_miss_inc     (l1i_miss_inc[g_h]),
                .l1d_miss_inc     (l1d_miss_inc[g_h]),
                .mtime_in         (mtime_in),
                .priv_mode_out    (priv_mode_h[g_h]),
                .satp_out         (satp_h[g_h]),
                .mstatus_sum_out  (mstatus_sum[g_h]),
                .mstatus_mxr_out  (mstatus_mxr[g_h]),
                .mstatus_tvm_out  (mstatus_tvm[g_h]),
                .mstatus_tw_out   (mstatus_tw[g_h]),
                .mstatus_tsr_out  (mstatus_tsr[g_h]),
                .mstatus_mprv_out (mstatus_mprv[g_h]),
                .mstatus_mpp_out  (mpp_h[g_h])
`ifdef SIMULATION
                ,
                .rvfi_mstatus_out (csr_rvfi_mstatus_pk[g_h*32 +: 32]),
                .rvfi_fflags_out  (csr_rvfi_fflags_pk[g_h*5 +: 5])
`endif
            );

            assign priv_mode_pk[g_h*2 +: 2]   = priv_mode_h[g_h];
            assign satp_pk[g_h*32 +: 32]      = satp_h[g_h];
            assign mstatus_mpp_pk[g_h*2 +: 2] = mpp_h[g_h];
        end
    endgenerate

    // ------------------------------------------------------------------------
    // 2. Shared Hart-Tagged I-TLB, D-TLB & Sv32_PTW
    // ------------------------------------------------------------------------
    logic [19:0] ptw_refill_vpn, ptw_refill_ppn;
    logic [8:0]  ptw_refill_asid;
    logic        ptw_refill_superpage, ptw_refill_global;
    logic        ptw_refill_r, ptw_refill_w, ptw_refill_x, ptw_refill_u, ptw_refill_a, ptw_refill_d;

    logic [31:0] ptw_araddr;
    logic [7:0]  ptw_arlen;
    logic [2:0]  ptw_arsize_unused;
    logic [1:0]  ptw_arburst_unused;
    logic        ptw_arvalid, ptw_arready;
    logic [31:0] ptw_rdata;
    logic [1:0]  ptw_rresp;
    logic        ptw_rlast, ptw_rvalid, ptw_rready;

    wire refill_block = (sfence_valid && (sfence_hart == ptw_resp_hart)) || full_flush_h[ptw_resp_hart];
    wire [1:0] ptw_sfence_abort_h = {
        (sfence_valid && (sfence_hart == 1'b1)),
        (sfence_valid && (sfence_hart == 1'b0))
    };

    TLB #(
        .ENTRIES (16),
        .IS_ITLB (1'b1)
    ) u_itlb (
        .clk              (clk),
        .reset            (reset),
        .req_valid        (itlb_req_valid),
        .req_hart         (itlb_req_hart),
        .req_is_store     (1'b0),
        .req_va           (itlb_req_va),
        .satp             (satp_h[itlb_req_hart]),
        .priv_mode        (priv_mode_h[itlb_req_hart]),
        .mstatus_sum      (mstatus_sum[itlb_req_hart]),
        .mstatus_mxr      (mstatus_mxr[itlb_req_hart]),
        .mstatus_mprv     (mstatus_mprv[itlb_req_hart]),
        .mstatus_mpp      (mpp_h[itlb_req_hart]),
        .tlb_hit          (itlb_hit),
        .tlb_miss         (itlb_miss),
        .pa_ppn           (itlb_pa_ppn),
        .page_fault       (itlb_page_fault),
        .refill_valid     (ptw_itlb_refill_valid && !refill_block),
        .refill_hart      (ptw_resp_hart),
        .refill_vpn       (ptw_refill_vpn),
        .refill_asid      (ptw_refill_asid),
        .refill_ppn       (ptw_refill_ppn),
        .refill_superpage (ptw_refill_superpage),
        .refill_global    (ptw_refill_global),
        .refill_r         (ptw_refill_r),
        .refill_w         (ptw_refill_w),
        .refill_x         (ptw_refill_x),
        .refill_u         (ptw_refill_u),
        .refill_a         (ptw_refill_a),
        .refill_d         (ptw_refill_d),
        .sfence_valid     (sfence_valid),
        .sfence_hart      (sfence_hart),
        .sfence_rs1_zero  (sfence_rs1_zero),
        .sfence_rs2_zero  (sfence_rs2_zero),
        .sfence_vaddr     (sfence_vaddr),
        .sfence_asid      (sfence_asid)
    );

    TLB #(
        .ENTRIES (16),
        .IS_ITLB (1'b0)
    ) u_dtlb (
        .clk              (clk),
        .reset            (reset),
        .req_valid        (dtlb_req_valid),
        .req_hart         (dtlb_req_hart),
        .req_is_store     (dtlb_req_is_store),
        .req_va           (dtlb_req_va),
        .satp             (satp_h[dtlb_req_hart]),
        .priv_mode        (priv_mode_h[dtlb_req_hart]),
        .mstatus_sum      (mstatus_sum[dtlb_req_hart]),
        .mstatus_mxr      (mstatus_mxr[dtlb_req_hart]),
        .mstatus_mprv     (mstatus_mprv[dtlb_req_hart]),
        .mstatus_mpp      (mpp_h[dtlb_req_hart]),
        .tlb_hit          (dtlb_hit),
        .tlb_miss         (dtlb_miss),
        .pa_ppn           (dtlb_pa_ppn),
        .page_fault       (dtlb_page_fault),
        .refill_valid     (ptw_dtlb_refill_valid && !refill_block),
        .refill_hart      (ptw_resp_hart),
        .refill_vpn       (ptw_refill_vpn),
        .refill_asid      (ptw_refill_asid),
        .refill_ppn       (ptw_refill_ppn),
        .refill_superpage (ptw_refill_superpage),
        .refill_global    (ptw_refill_global),
        .refill_r         (ptw_refill_r),
        .refill_w         (ptw_refill_w),
        .refill_x         (ptw_refill_x),
        .refill_u         (ptw_refill_u),
        .refill_a         (ptw_refill_a),
        .refill_d         (ptw_refill_d),
        .sfence_valid     (sfence_valid),
        .sfence_hart      (sfence_hart),
        .sfence_rs1_zero  (sfence_rs1_zero),
        .sfence_rs2_zero  (sfence_rs2_zero),
        .sfence_vaddr     (sfence_vaddr),
        .sfence_asid      (sfence_asid)
    );

    Sv32_PTW u_ptw (
        .clk               (clk),
        .reset             (reset),
        .itlb_miss         (ptw_itlb_miss_i),
        .itlb_hart         (ptw_itlb_hart_i),
        .itlb_va           (ptw_itlb_va_i),
        .itlb_abort        (ptw_itlb_abort_h),
        .itlb_refill_valid (ptw_itlb_refill_valid),
        .itlb_page_fault   (ptw_itlb_page_fault),
        .itlb_access_fault (ptw_itlb_access_fault),
        .dtlb_miss         (dtlb_miss),
        .dtlb_hart         (dtlb_req_hart),
        .dtlb_va           (dtlb_req_va),
        .dtlb_is_store     (dtlb_req_is_store),
        .dtlb_abort        (ptw_dtlb_abort_h),
        .dtlb_refill_valid (ptw_dtlb_refill_valid),
        .dtlb_page_fault   (ptw_dtlb_page_fault),
        .dtlb_access_fault (ptw_dtlb_access_fault),
        .sfence_abort      (ptw_sfence_abort_h),
        .satp_h            ({satp_h[1], satp_h[0]}),
        .priv_mode_h       ({priv_mode_h[1], priv_mode_h[0]}),
        .mstatus_sum_h     (mstatus_sum),
        .mstatus_mxr_h     (mstatus_mxr),
        .mstatus_mprv_h    (mstatus_mprv),
        .mstatus_mpp_h     ({mpp_h[1], mpp_h[0]}),
        .resp_hart         (ptw_resp_hart),
        .refill_vpn        (ptw_refill_vpn),
        .refill_asid       (ptw_refill_asid),
        .refill_ppn        (ptw_refill_ppn),
        .refill_superpage  (ptw_refill_superpage),
        .refill_global     (ptw_refill_global),
        .refill_r          (ptw_refill_r),
        .refill_w          (ptw_refill_w),
        .refill_x          (ptw_refill_x),
        .refill_u          (ptw_refill_u),
        .refill_a          (ptw_refill_a),
        .refill_d          (ptw_refill_d),
        .ptw_busy          (ptw_busy),
        .ptw_active_hart   (ptw_active_hart),
        .m_axi_araddr      (ptw_araddr),
        .m_axi_arlen       (ptw_arlen),
        .m_axi_arsize      (ptw_arsize_unused),
        .m_axi_arburst     (ptw_arburst_unused),
        .m_axi_arvalid     (ptw_arvalid),
        .m_axi_arready     (ptw_arready),
        .m_axi_rdata       (ptw_rdata),
        .m_axi_rresp       (ptw_rresp),
        .m_axi_rlast       (ptw_rlast),
        .m_axi_rvalid      (ptw_rvalid),
        .m_axi_rready      (ptw_rready)
    );

    // ------------------------------------------------------------------------
    // 3. Tile-Local 3-Master x 2-Slave AXI4 Arbiter
    // ------------------------------------------------------------------------
    Core_AXI_Arbiter u_axi_arb (
        .clk            (clk),
        .reset          (reset),
        .m_l1i_araddr   (l1i_axi_araddr),
        .m_l1i_arlen    (l1i_axi_arlen),
        .m_l1i_arvalid  (l1i_axi_arvalid),
        .m_l1i_arready  (l1i_axi_arready),
        .m_l1i_rdata    (l1i_axi_rdata),
        .m_l1i_rlast    (l1i_axi_rlast),
        .m_l1i_rvalid   (l1i_axi_rvalid),
        .m_l1i_rready   (l1i_axi_rready),
        .m_l1i_rresp    (l1i_axi_rresp),
        .m_ptw_araddr   (ptw_araddr),
        .m_ptw_arlen    (ptw_arlen),
        .m_ptw_arvalid  (ptw_arvalid),
        .m_ptw_arready  (ptw_arready),
        .m_ptw_rdata    (ptw_rdata),
        .m_ptw_rlast    (ptw_rlast),
        .m_ptw_rvalid   (ptw_rvalid),
        .m_ptw_rready   (ptw_rready),
        .m_ptw_rresp    (ptw_rresp),
        .m_l1d_arid     (l1d_axi_arid),
        .m_l1d_araddr   (l1d_axi_araddr),
        .m_l1d_arlen    (l1d_axi_arlen),
        .m_l1d_arvalid  (l1d_axi_arvalid),
        .m_l1d_arready  (l1d_axi_arready),
        .m_l1d_rid      (l1d_axi_rid),
        .m_l1d_rdata    (l1d_axi_rdata),
        .m_l1d_rlast    (l1d_axi_rlast),
        .m_l1d_rvalid   (l1d_axi_rvalid),
        .m_l1d_rready   (l1d_axi_rready),
        .m_l1d_rresp    (l1d_axi_rresp),
        .m_l1d_awaddr   (l1d_axi_awaddr),
        .m_l1d_awlen    (l1d_axi_awlen),
        .m_l1d_awvalid  (l1d_axi_awvalid),
        .m_l1d_awready  (l1d_axi_awready),
        .m_l1d_wdata    (l1d_axi_wdata),
        .m_l1d_wlast    (l1d_axi_wlast),
        .m_l1d_wvalid   (l1d_axi_wvalid),
        .m_l1d_wready   (l1d_axi_wready),
        .m_l1d_wstrb    (l1d_axi_wstrb),
        .m_l1d_bresp    (l1d_axi_bresp),
        .m_l1d_bvalid   (l1d_axi_bvalid),
        .m_l1d_bready   (l1d_axi_bready),
        .m_mem_arid     (m_mem_arid),
        .m_mem_araddr   (m_mem_araddr),
        .m_mem_arlen    (m_mem_arlen),
        .m_mem_arvalid  (m_mem_arvalid),
        .m_mem_arready  (m_mem_arready),
        .m_mem_rid      (m_mem_rid),
        .m_mem_rdata    (m_mem_rdata),
        .m_mem_rlast    (m_mem_rlast),
        .m_mem_rvalid   (m_mem_rvalid),
        .m_mem_rready   (m_mem_rready),
        .m_mem_rresp    (m_mem_rresp),
        .m_mem_awaddr   (m_mem_awaddr),
        .m_mem_awlen    (m_mem_awlen),
        .m_mem_awvalid  (m_mem_awvalid),
        .m_mem_awready  (m_mem_awready),
        .m_mem_wdata    (m_mem_wdata),
        .m_mem_wlast    (m_mem_wlast),
        .m_mem_wvalid   (m_mem_wvalid),
        .m_mem_wready   (m_mem_wready),
        .m_mem_wstrb    (m_mem_wstrb),
        .m_mem_bresp    (m_mem_bresp),
        .m_mem_bvalid   (m_mem_bvalid),
        .m_mem_bready   (m_mem_bready),
        .m_mmio_araddr  (m_mmio_araddr),
        .m_mmio_arlen   (m_mmio_arlen),
        .m_mmio_arvalid (m_mmio_arvalid),
        .m_mmio_arready (m_mmio_arready),
        .m_mmio_rdata   (m_mmio_rdata),
        .m_mmio_rlast   (m_mmio_rlast),
        .m_mmio_rvalid  (m_mmio_rvalid),
        .m_mmio_rready  (m_mmio_rready),
        .m_mmio_rresp   (m_mmio_rresp),
        .m_mmio_awaddr  (m_mmio_awaddr),
        .m_mmio_awlen   (m_mmio_awlen),
        .m_mmio_awvalid (m_mmio_awvalid),
        .m_mmio_awready (m_mmio_awready),
        .m_mmio_wdata   (m_mmio_wdata),
        .m_mmio_wlast   (m_mmio_wlast),
        .m_mmio_wvalid  (m_mmio_wvalid),
        .m_mmio_wready  (m_mmio_wready),
        .m_mmio_wstrb   (m_mmio_wstrb),
        .m_mmio_bresp   (m_mmio_bresp),
        .m_mmio_bvalid  (m_mmio_bvalid),
        .m_mmio_bready  (m_mmio_bready)
    );

    logic _unused_ctrl_mmu;
    assign _unused_ctrl_mmu = &{1'b0, ptw_arsize_unused, ptw_arburst_unused};

endmodule
