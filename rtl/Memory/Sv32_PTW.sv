`timescale 1ns/1ps

// ============================================================================
// Sv32_PTW — Shared 2-Level Hardware Sv32 Page Table Walker (Svade Policy)
// ============================================================================
// Features:
//   - Services both I-TLB and D-TLB misses (D-TLB has strict priority over I-TLB)
//   - Strictly Read-Only 32-bit AXI4 Master (m_axi_ar/r) connecting to
//     AXI_Interconnect Master 2 -> Unified PIPT L2_Cache
//   - 32-bit PA subset: raises Access Fault if satp.PPN[21:20] != 0 or any
//     traversed/leaf PTE has PPN[21:20] != 0 or AXI rresp != OKAY
//   - Strict RISC-V Priv Spec v1.12 Sv32 + Svade checks:
//       * Invalid PTE (!V or (!R && W)) -> Page Fault
//       * Non-leaf pointer with reserved D/A/U != 0 -> Page Fault
//       * Non-leaf at Level 2 (i == 0) -> Page Fault
//       * Misaligned 4 MB superpage (L1 leaf with PPN[0] != 0) -> Page Fault
//       * Permission & Svade A/D checks (R/W/X/U/A/D, SUM/MXR/MPRV)
//   - Clean AXI4-safe abort handling (itlb_abort / sfence_abort completes any
//     active AXI transaction before discarding the stale walk result)
// ============================================================================
module Sv32_PTW (
    input  logic        clk,
    input  logic        reset,

    // I-TLB Miss Request & Fault/Refill Responses (2-Way SMT Hart-Tagged)
    input  logic        itlb_miss,
    input  logic        itlb_hart,          // Requesting hart ID for I-TLB miss (0 or 1)
    input  logic [31:0] itlb_va,
    input  logic [1:0]  itlb_abort,         // Per-hart abort for in-flight I-TLB walk
    output logic        itlb_refill_valid,
    output logic        itlb_page_fault,    // 1-cycle pulse: Instruction Page Fault (Cause 12)
    output logic        itlb_access_fault,  // 1-cycle pulse: Instruction Access Fault (Cause 1)

    // D-TLB Miss Request & Fault/Refill Responses (2-Way SMT Hart-Tagged)
    input  logic        dtlb_miss,
    input  logic        dtlb_hart,          // Requesting hart ID for D-TLB miss (0 or 1)
    input  logic [31:0] dtlb_va,
    input  logic        dtlb_is_store,
    input  logic [1:0]  dtlb_abort,         // Per-hart abort for in-flight D-TLB walk (e.g. squash)
    output logic        dtlb_refill_valid,
    output logic        dtlb_page_fault,    // 1-cycle pulse: Load/Store Page Fault (Cause 13/15)
    output logic        dtlb_access_fault,  // 1-cycle pulse: Load/Store Access Fault (Cause 5/7)

    // Per-Hart SFENCE.VMA Abort
    input  logic [1:0]  sfence_abort,       // Abort in-flight walk for matching hart after AXI completes

    // Per-Hart CSR / Privilege Contexts (hart h at [h*W +: W])
    input  logic [63:0] satp_h,             // 2 x 32-bit {MODE[31], ASID[30:22], PPN[21:0]}
    input  logic [3:0]  priv_mode_h,        // 2 x 2-bit privilege mode (2'b11=M, 2'b01=S, 2'b00=U)
    input  logic [1:0]  mstatus_sum_h,      // 2 x 1-bit mstatus.SUM
    input  logic [1:0]  mstatus_mxr_h,      // 2 x 1-bit mstatus.MXR
    input  logic [1:0]  mstatus_mprv_h,     // 2 x 1-bit mstatus.MPRV
    input  logic [3:0]  mstatus_mpp_h,      // 2 x 2-bit mstatus.MPP

    // Shared Refill / Fault Payload (valid on itlb/dtlb refill or fault pulse)
    output logic        resp_hart,          // Owning hart ID for refill / fault response
    output logic [19:0] refill_vpn,
    output logic [8:0]  refill_asid,
    output logic [19:0] refill_ppn,
    output logic        refill_superpage,
    output logic        refill_global,
    output logic        refill_r,
    output logic        refill_w,
    output logic        refill_x,
    output logic        refill_u,
    output logic        refill_a,
    output logic        refill_d,

    output logic        ptw_busy,
    output logic        ptw_active_hart,    // Hart ID currently being walked (valid when ptw_busy)

    // Read-Only 32-bit AXI4 Master Interface
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,

    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready
);

    typedef enum logic [2:0] {
        PTW_IDLE     = 3'd0,
        PTW_L1_AR    = 3'd1,
        PTW_L1_R     = 3'd2,
        PTW_CHECK_L1 = 3'd3,
        PTW_L2_AR    = 3'd4,
        PTW_L2_R     = 3'd5,
        PTW_CHECK_L2 = 3'd6,
        PTW_RESP     = 3'd7
    } ptw_state_t;

    ptw_state_t state;

    // Latched Walk Request Context
    logic        walk_hart;
    logic        walk_is_itlb;
    logic        walk_is_store;
    logic [19:0] walk_vpn;
    logic [8:0]  walk_asid;
    logic [19:0] walk_root_ppn;
    logic [1:0]  walk_eff_priv;
    logic        walk_sum;
    logic        walk_mxr;
    logic        walk_aborted;

    // Fetched PTE & Level-2 Base
    logic [31:0] pte_q;
    logic [1:0]  rresp_q;
    logic [19:0] l2_base_ppn;

    // Latched Response Type for PTW_RESP
    typedef enum logic [1:0] {
        RESP_NONE         = 2'd0,
        RESP_REFILL       = 2'd1,
        RESP_PAGE_FAULT   = 2'd2,
        RESP_ACCESS_FAULT = 2'd3
    } resp_kind_t;

    resp_kind_t  resp_kind_q;
    logic        resp_superpage_q;

    // Selected incoming hart context (D-TLB > I-TLB priority)
    wire        req_take_dtlb = dtlb_miss && !dtlb_abort[dtlb_hart] && !sfence_abort[dtlb_hart];
    wire        req_take_itlb = !req_take_dtlb && itlb_miss && !itlb_abort[itlb_hart] && !sfence_abort[itlb_hart];
    wire        sel_hart      = req_take_dtlb ? dtlb_hart : itlb_hart;
    wire [31:0] sel_satp      = sel_hart ? satp_h[63:32]       : satp_h[31:0];
    wire [1:0]  sel_priv      = sel_hart ? priv_mode_h[3:2]    : priv_mode_h[1:0];
    wire        sel_sum       = mstatus_sum_h[sel_hart];
    wire        sel_mxr       = mstatus_mxr_h[sel_hart];
    wire        sel_mprv      = mstatus_mprv_h[sel_hart];
    wire [1:0]  sel_mpp       = sel_hart ? mstatus_mpp_h[3:2]  : mstatus_mpp_h[1:0];
    wire [1:0]  d_eff_priv    = ((sel_priv == 2'b11) && sel_mprv) ? sel_mpp : sel_priv;

    wire walk_abort_now = sfence_abort[walk_hart] ||
                          (walk_is_itlb ? itlb_abort[walk_hart] : dtlb_abort[walk_hart]);

    // Unused tie-offs (sub-page offsets, satp.MODE, RSW bits pte_q[9:8], rlast)
    logic _unused_ptw;
    assign _unused_ptw = &{1'b0, itlb_va[11:0], dtlb_va[11:0], satp_h[63], satp_h[31], sel_satp[31], pte_q[9:8], m_axi_rlast};

    // PTE Field Decoding (from registered pte_q)
    wire        pte_v      = pte_q[0];
    wire        pte_r      = pte_q[1];
    wire        pte_w      = pte_q[2];
    wire        pte_x      = pte_q[3];
    wire        pte_u      = pte_q[4];
    wire        pte_g      = pte_q[5];
    wire        pte_a      = pte_q[6];
    wire        pte_d      = pte_q[7];
    wire [9:0]  pte_ppn0   = pte_q[19:10];
    wire [19:0] pte_ppn20  = pte_q[29:10];
    wire [1:0]  pte_ppn_hi = pte_q[31:30]; // Must be 2'b00 in 32-bit PA subset

    // Permission & Svade A/D Evaluation for Leaf PTE
    logic leaf_priv_ok;
    logic leaf_perm_ok;
    always_comb begin
        if (walk_is_itlb) begin
            leaf_priv_ok = (walk_eff_priv == 2'b00) ? pte_u : !pte_u;
            leaf_perm_ok = pte_x && pte_a && leaf_priv_ok;
        end else begin
            leaf_priv_ok = (walk_eff_priv == 2'b00) ? pte_u : (!pte_u || walk_sum);
            if (walk_is_store) begin
                leaf_perm_ok = pte_w && pte_a && pte_d && leaf_priv_ok;
            end else begin
                leaf_perm_ok = (pte_r || (walk_mxr && pte_x)) && pte_a && leaf_priv_ok;
            end
        end
    end

    // AXI4 Read-Only Master Outputs
    assign m_axi_araddr  = (state == PTW_L1_AR) ? {walk_root_ppn, walk_vpn[19:10], 2'b00}
                                                : {l2_base_ppn,   walk_vpn[9:0],   2'b00};
    assign m_axi_arlen   = 8'd0;    // Single 32-bit PTE read
    assign m_axi_arsize  = 3'b010;  // 4 bytes
    assign m_axi_arburst = 2'b01;   // INCR
    assign m_axi_arvalid = (state == PTW_L1_AR) || (state == PTW_L2_AR);
    assign m_axi_rready  = (state == PTW_L1_R)  || (state == PTW_L2_R);

    // Status & Refill/Fault Outputs
    assign ptw_busy          = (state != PTW_IDLE);
    assign ptw_active_hart   = walk_hart;
    assign resp_hart         = walk_hart;

    assign itlb_refill_valid = (state == PTW_RESP) && !walk_aborted && !walk_abort_now &&  walk_is_itlb && (resp_kind_q == RESP_REFILL);
    assign dtlb_refill_valid = (state == PTW_RESP) && !walk_aborted && !walk_abort_now && !walk_is_itlb && (resp_kind_q == RESP_REFILL);
    assign itlb_page_fault   = (state == PTW_RESP) && !walk_aborted && !walk_abort_now &&  walk_is_itlb && (resp_kind_q == RESP_PAGE_FAULT);
    assign itlb_access_fault = (state == PTW_RESP) && !walk_aborted && !walk_abort_now &&  walk_is_itlb && (resp_kind_q == RESP_ACCESS_FAULT);
    assign dtlb_page_fault   = (state == PTW_RESP) && !walk_aborted && !walk_abort_now && !walk_is_itlb && (resp_kind_q == RESP_PAGE_FAULT);
    assign dtlb_access_fault = (state == PTW_RESP) && !walk_aborted && !walk_abort_now && !walk_is_itlb && (resp_kind_q == RESP_ACCESS_FAULT);

    assign refill_vpn        = walk_vpn;
    assign refill_asid       = walk_asid;
    assign refill_ppn        = pte_ppn20;
    assign refill_superpage  = resp_superpage_q;
    assign refill_global     = pte_g;
    assign refill_r          = pte_r;
    assign refill_w          = pte_w;
    assign refill_x          = pte_x;
    assign refill_u          = pte_u;
    assign refill_a          = pte_a;
    assign refill_d          = pte_d;

    // ========================================================================
    // PTW Sequential FSM
    // ========================================================================
    always_ff @(posedge clk) begin
        if (reset) begin
            state            <= PTW_IDLE;
            walk_hart        <= 1'b0;
            walk_is_itlb     <= 1'b0;
            walk_is_store    <= 1'b0;
            walk_vpn         <= 20'h0;
            walk_asid        <= 9'h0;
            walk_root_ppn    <= 20'h0;
            walk_eff_priv    <= 2'b00;
            walk_sum         <= 1'b0;
            walk_mxr         <= 1'b0;
            walk_aborted     <= 1'b0;
            pte_q            <= 32'h0;
            rresp_q          <= 2'b00;
            l2_base_ppn      <= 20'h0;
            resp_kind_q      <= RESP_NONE;
            resp_superpage_q <= 1'b0;
        end else begin
            // Latch abort if triggered mid-walk for the active hart (active AXI handshake still completes cleanly)
            if (state != PTW_IDLE && state != PTW_RESP) begin
                if (walk_abort_now) begin
                    walk_aborted <= 1'b1;
                end
            end

            case (state)
                PTW_IDLE: begin
                    walk_aborted     <= 1'b0;
                    resp_kind_q      <= RESP_NONE;
                    resp_superpage_q <= 1'b0;

                    if (req_take_dtlb || req_take_itlb) begin
                        walk_hart <= sel_hart;
                        // D-TLB has strict priority over I-TLB
                        if (req_take_dtlb) begin
                            walk_is_itlb  <= 1'b0;
                            walk_is_store <= dtlb_is_store;
                            walk_vpn      <= dtlb_va[31:12];
                            walk_eff_priv <= d_eff_priv;
                        end else begin
                            walk_is_itlb  <= 1'b1;
                            walk_is_store <= 1'b0;
                            walk_vpn      <= itlb_va[31:12];
                            walk_eff_priv <= sel_priv;
                        end

                        walk_asid     <= sel_satp[30:22];
                        walk_root_ppn <= sel_satp[19:0];
                        walk_sum      <= sel_sum;
                        walk_mxr      <= sel_mxr;

                        // 32-bit PA subset check on root page table address
                        if (sel_satp[21:20] != 2'b00) begin
                            resp_kind_q <= RESP_ACCESS_FAULT;
                            state       <= PTW_RESP;
                        end else begin
                            state       <= PTW_L1_AR;
                        end
                    end
                end

                PTW_L1_AR: begin
                    if (m_axi_arready) begin
                        state <= PTW_L1_R;
                    end
                end

                PTW_L1_R: begin
                    if (m_axi_rvalid) begin
                        pte_q   <= m_axi_rdata;
                        rresp_q <= m_axi_rresp;
                        state   <= PTW_CHECK_L1;
                    end
                end

                PTW_CHECK_L1: begin
                    if (walk_aborted || walk_abort_now) begin
                        state <= PTW_IDLE;
                    end else if (rresp_q != 2'b00) begin
                        resp_kind_q <= RESP_ACCESS_FAULT;
                        state       <= PTW_RESP;
                    end else if (!pte_v || (!pte_r && pte_w)) begin
                        resp_kind_q <= RESP_PAGE_FAULT;
                        state       <= PTW_RESP;
                    end else if (pte_r || pte_x) begin
                        // Level-1 Leaf: 4 MB Superpage
                        resp_superpage_q <= 1'b1;
                        if (pte_ppn0 != 10'b0) begin
                            // Misaligned superpage -> Page Fault
                            resp_kind_q <= RESP_PAGE_FAULT;
                            state       <= PTW_RESP;
                        end else if (pte_ppn_hi != 2'b00) begin
                            // Exceeds 32-bit PA subset -> Access Fault
                            resp_kind_q <= RESP_ACCESS_FAULT;
                            state       <= PTW_RESP;
                        end else if (!leaf_perm_ok) begin
                            resp_kind_q <= RESP_PAGE_FAULT;
                            state       <= PTW_RESP;
                        end else begin
                            resp_kind_q <= RESP_REFILL;
                            state       <= PTW_RESP;
                        end
                    end else begin
                        // Non-leaf pointer to Level-2 page table
                        if (pte_d || pte_a || pte_u) begin
                            // Reserved D/A/U bits must be 0 in non-leaf PTEs
                            resp_kind_q <= RESP_PAGE_FAULT;
                            state       <= PTW_RESP;
                        end else if (pte_ppn_hi != 2'b00) begin
                            resp_kind_q <= RESP_ACCESS_FAULT;
                            state       <= PTW_RESP;
                        end else begin
                            l2_base_ppn <= pte_ppn20;
                            state       <= PTW_L2_AR;
                        end
                    end
                end

                PTW_L2_AR: begin
                    if (m_axi_arready) begin
                        state <= PTW_L2_R;
                    end
                end

                PTW_L2_R: begin
                    if (m_axi_rvalid) begin
                        pte_q   <= m_axi_rdata;
                        rresp_q <= m_axi_rresp;
                        state   <= PTW_CHECK_L2;
                    end
                end

                PTW_CHECK_L2: begin
                    resp_superpage_q <= 1'b0;
                    if (walk_aborted || walk_abort_now) begin
                        state <= PTW_IDLE;
                    end else if (rresp_q != 2'b00) begin
                        resp_kind_q <= RESP_ACCESS_FAULT;
                        state       <= PTW_RESP;
                    end else if (!pte_v || (!pte_r && pte_w) || (!pte_r && !pte_x)) begin
                        // Level-2 PTE must be a valid leaf
                        resp_kind_q <= RESP_PAGE_FAULT;
                        state       <= PTW_RESP;
                    end else if (pte_ppn_hi != 2'b00) begin
                        resp_kind_q <= RESP_ACCESS_FAULT;
                        state       <= PTW_RESP;
                    end else if (!leaf_perm_ok) begin
                        resp_kind_q <= RESP_PAGE_FAULT;
                        state       <= PTW_RESP;
                    end else begin
                        resp_kind_q <= RESP_REFILL;
                        state       <= PTW_RESP;
                    end
                end

                PTW_RESP: begin
                    // 1-cycle refill or fault pulse, then return to IDLE
                    state <= PTW_IDLE;
                end

                default: state <= PTW_IDLE;
            endcase
        end
    end

endmodule
