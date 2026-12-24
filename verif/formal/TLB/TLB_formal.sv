`timescale 1ns/1ps

// ============================================================================
// TLB_formal - SymbiYosys Formal Harness for 2-Hart TLB (ENTRIES=4, IS_ITLB=0/1)
// Proves (combined with `ifdef FORMAL invariants in TLB.sv):
//   1. Zero-cycle Bare-mode bypass (satp.MODE==0 or eff_priv==M)
//   2. MPRV applies only to D-TLB (IS_ITLB=0), never to I-TLB (IS_ITLB=1)
//   3. Hit/miss mutual exclusion and page_fault gating
//   4. Immediate post-refill hit (hart-qualified), 4 KB vs. 4 MB superpage PPN
//      composition, 9-bit ASID + Global (G) matching, and Svade permission/A/D
//   5. All 4 SFENCE.VMA invalidation modes with strict per-hart isolation:
//      SFENCE on hart h invalidates matching entries of hart h only and NEVER
//      invalidates entries belonging to hart 1-h!
// ============================================================================
module TLB_formal #(
    parameter int ENTRIES = 4,
    parameter bit IS_ITLB = 1'b0
) (
    input logic        clk,
    input logic        reset,

    input logic        req_valid,
    input logic        req_hart,
    input logic        req_is_store,
    input logic [31:0] req_va,

    input logic [31:0] satp,
    input logic [1:0]  priv_mode,
    input logic        mstatus_sum,
    input logic        mstatus_mxr,
    input logic        mstatus_mprv,
    input logic [1:0]  mstatus_mpp,

    input logic        refill_valid,
    input logic        refill_hart,
    input logic [19:0] refill_vpn,
    input logic [8:0]  refill_asid,
    input logic [19:0] refill_ppn,
    input logic        refill_superpage,
    input logic        refill_global,
    input logic        refill_r,
    input logic        refill_w,
    input logic        refill_x,
    input logic        refill_u,
    input logic        refill_a,
    input logic        refill_d,

    input logic        sfence_valid,
    input logic        sfence_hart,
    input logic        sfence_rs1_zero,
    input logic        sfence_rs2_zero,
    input logic [31:0] sfence_vaddr,
    input logic [8:0]  sfence_asid
);

    logic        tlb_hit, tlb_miss, page_fault;
    logic [19:0] pa_ppn;

    TLB #(.ENTRIES(ENTRIES), .IS_ITLB(IS_ITLB)) dut (
        .clk              (clk),
        .reset            (reset),
        .req_valid        (req_valid),
        .req_hart         (req_hart),
        .req_is_store     (IS_ITLB ? 1'b0 : req_is_store),
        .req_va           (req_va),
        .satp             (satp),
        .priv_mode        (priv_mode),
        .mstatus_sum      (mstatus_sum),
        .mstatus_mxr      (mstatus_mxr),
        .mstatus_mprv     (mstatus_mprv),
        .mstatus_mpp      (mstatus_mpp),
        .tlb_hit          (tlb_hit),
        .tlb_miss         (tlb_miss),
        .pa_ppn           (pa_ppn),
        .page_fault       (page_fault),
        .refill_valid     (refill_valid),
        .refill_hart      (refill_hart),
        .refill_vpn       (refill_vpn),
        .refill_asid      (refill_asid),
        .refill_ppn       (refill_ppn),
        .refill_superpage (refill_superpage),
        .refill_global    (refill_global),
        .refill_r         (refill_r),
        .refill_w         (refill_w),
        .refill_x         (refill_x),
        .refill_u         (refill_u),
        .refill_a         (refill_a),
        .refill_d         (refill_d),
        .sfence_valid     (sfence_valid),
        .sfence_hart      (sfence_hart),
        .sfence_rs1_zero  (sfence_rs1_zero),
        .sfence_rs2_zero  (sfence_rs2_zero),
        .sfence_vaddr     (sfence_vaddr),
        .sfence_asid      (sfence_asid)
    );

    wire [1:0] eff_priv  = (!IS_ITLB && (priv_mode == 2'b11) && mstatus_mprv)
                           ? mstatus_mpp : priv_mode;
    wire       bare_mode = !satp[31] || (eff_priv == 2'b11);

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        // Valid architectural privilege encodings only (never reserved 2'b10)
        assume(priv_mode   != 2'b10);
        assume(mstatus_mpp != 2'b10);

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // 1. Hit/miss mutual exclusion & gating
            assert(!(tlb_hit && tlb_miss));
            assert(!page_fault || tlb_hit);
            if (!req_valid) begin
                assert(!tlb_hit && !tlb_miss && !page_fault);
            end else begin
                assert(tlb_hit ^ tlb_miss);
            end

            // 2. Zero-cycle Bare-mode bypass (and MPRV isolation on I-TLB)
            if (bare_mode) begin
                assert(tlb_hit    == req_valid);
                assert(tlb_miss   == 1'b0);
                assert(pa_ppn     == req_va[31:12]);
                assert(page_fault == 1'b0);
            end

            // 3. Post-reset and post-SFENCE-all (for matching hart): translated lookup MUST miss
            if ($past(reset) ||
                ($past(sfence_valid && sfence_rs1_zero && sfence_rs2_zero) && (req_hart == $past(sfence_hart)))) begin
                if (req_valid && !bare_mode) assert(tlb_miss);
            end

            // 4. Immediate post-refill hit (requires matching hart; survives sibling SFENCE!)
            if (!$past(reset) && $past(refill_valid) &&
                (!$past(sfence_valid) || ($past(sfence_hart) != $past(refill_hart))) &&
                req_valid && !bare_mode && (req_hart == $past(refill_hart))) begin
                if (($past(refill_global) || ($past(refill_asid) == satp[30:22])) &&
                    ($past(refill_vpn[19:10]) == req_va[31:22]) &&
                    ($past(refill_superpage) || ($past(refill_vpn[9:0]) == req_va[21:12]))) begin
                    assert(tlb_hit);
                end
            end

            // 5. Post-SFENCE Mode 2 (by VA, incl. global, matching hart): matching VA MUST miss
            if (!$past(reset) && $past(sfence_valid && !sfence_rs1_zero && sfence_rs2_zero) &&
                req_valid && !bare_mode && (req_hart == $past(sfence_hart)) &&
                (req_va[31:12] == $past(sfence_vaddr[31:12]))) begin
                assert(tlb_miss);
            end

            // 6. Reachability Covers (Both Harts + Cross-Hart SFENCE Survival)
            cover(req_valid && !bare_mode && !req_hart && tlb_hit && !page_fault);
            cover(req_valid && !bare_mode &&  req_hart && tlb_hit && !page_fault);
            cover(req_valid && !bare_mode && tlb_hit && page_fault);
            cover(!$past(reset) && $past(sfence_valid && sfence_rs1_zero && sfence_rs2_zero && !sfence_hart) &&
                  req_valid && !bare_mode && req_hart && tlb_hit);
            cover(sfence_valid &&  sfence_rs1_zero &&  sfence_rs2_zero);
            cover(sfence_valid &&  sfence_rs1_zero && !sfence_rs2_zero);
            cover(sfence_valid && !sfence_rs1_zero &&  sfence_rs2_zero);
            cover(sfence_valid && !sfence_rs1_zero && !sfence_rs2_zero);
        end
    end

endmodule
