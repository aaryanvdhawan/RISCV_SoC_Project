`timescale 1ns/1ps
// ============================================================================
// SMT_FetchArbiter.sv — 2-Way SMT ICOUNT Fetch & Decode/Rename Thread Arbiter
// ============================================================================
// Implements Tullsen et al.'s ICOUNT thread-selection policy for the 4-wide,
// 10-stage, 2-way SMT Out-of-Order RV32IMFD core:
//   - Fetch Arbitration (IF1 -> IF2 lookahead): selects the runnable hart with
//     fewer instructions currently buffered in FetchBuffer + IssueQueues so a
//     hart stalled on L1D/L2/PTW naturally yields 100% of frontend bandwidth to
//     its sibling hart. Holds the active hart while an L1I refill is in flight.
//   - Decode/Rename Arbitration (ID/RN/DISP): selects one runnable hart per
//     cycle for 4-wide Decode/Rename/Dispatch using ICOUNT + round-robin
//     tie-breaking, ensuring starvation freedom across both hardware threads.
// ============================================================================

module SMT_FetchArbiter (
    input  logic       clk,             // System clock
    input  logic       reset,           // Synchronous active-high reset

    // --- Per-Hart ICOUNT Load Metric (FetchBuf + IQ_INT + IQ_FP + IQ_MEM) ---
    input  logic [5:0] icount_h0,       // In-flight frontend+IQ count for Hart 0
    input  logic [5:0] icount_h1,       // In-flight frontend+IQ count for Hart 1

    // --- IF-Stage Fetch Arbitration Inputs ---
    input  logic       if_hold_hart,    // 1 = lock next_fetch_hart to if_cur_hart (e.g. L1I miss in flight)
    input  logic       if_cur_hart,     // Currently fetching hart ID (fetch_hart_q)
    input  logic [1:0] if_runnable,     // Per-hart fetch eligibility (active, !WFI, !ITLB miss, FB ready)
    input  logic       if_advance,      // High when IF actually advanced a fetch block (updates RR tie-breaker)

    output logic       if_next_hart,    // Selected hart ID for next-cycle IF1 / lookahead SRAM read
    output logic       if_any_runnable, // High if at least one hart is fetch-eligible

    // --- ID/RN-Stage Decode/Rename Arbitration Inputs ---
    input  logic [1:0] rn_runnable,     // Per-hart RN eligibility (!FB empty, ROB ready, !barrier, !flush)
    input  logic       rn_advance,      // High when ID/RN/DISP accepted a bundle (updates RR tie-breaker)

    output logic       rn_sel_hart,     // Selected hart ID for 4-wide ID -> RN -> DISP this cycle
    output logic       rn_any_runnable  // High if at least one hart is RN-eligible
);

    // Round-robin tie-breaker pointers (0 => favor Hart 0 on tie, 1 => favor Hart 1 on tie)
    logic rr_if_q;
    logic rr_rn_q;

    assign if_any_runnable = |if_runnable;
    assign rn_any_runnable = |rn_runnable;

    // ------------------------------------------------------------------------
    // 1. Fetch Thread Selection (ICOUNT + Round-Robin Tie-Break)
    // ------------------------------------------------------------------------
    always_comb begin
        if (if_hold_hart) begin
            if_next_hart = if_cur_hart;
        end else if (if_runnable == 2'b01) begin
            if_next_hart = 1'b0;
        end else if (if_runnable == 2'b10) begin
            if_next_hart = 1'b1;
        end else if (if_runnable == 2'b11) begin
            if (icount_h0 < icount_h1) begin
                if_next_hart = 1'b0;
            end else if (icount_h1 < icount_h0) begin
                if_next_hart = 1'b1;
            end else begin
                if_next_hart = rr_if_q;
            end
        end else begin
            // Neither hart runnable: preserve current hart to avoid spurious SRAM toggles
            if_next_hart = if_cur_hart;
        end
    end

    // ------------------------------------------------------------------------
    // 2. Decode/Rename Thread Selection (ICOUNT + Round-Robin Tie-Break)
    // ------------------------------------------------------------------------
    always_comb begin
        if (rn_runnable == 2'b01) begin
            rn_sel_hart = 1'b0;
        end else if (rn_runnable == 2'b10) begin
            rn_sel_hart = 1'b1;
        end else if (rn_runnable == 2'b11) begin
            if (icount_h0 < icount_h1) begin
                rn_sel_hart = 1'b0;
            end else if (icount_h1 < icount_h0) begin
                rn_sel_hart = 1'b1;
            end else begin
                rn_sel_hart = rr_rn_q;
            end
        end else begin
            rn_sel_hart = rr_rn_q;
        end
    end

    // ------------------------------------------------------------------------
    // 3. Round-Robin Tie-Breaker State Updates (Synchronous Active-High Reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            rr_if_q <= 1'b0;
            rr_rn_q <= 1'b0;
        end else begin
            if (!if_hold_hart && if_advance && (if_runnable == 2'b11)) begin
                rr_if_q <= ~if_next_hart;
            end
            if (rn_advance && (rn_runnable == 2'b11)) begin
                rr_rn_q <= ~rn_sel_hart;
            end
        end
    end

`ifdef FORMAL
    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume(reset == 1'b1);
        if (!reset) begin
            // 1. Hold lock respected unconditionally
            if (if_hold_hart) assert(if_next_hart == if_cur_hart);

            // 2. Work-conserving: if exactly one hart is runnable, it MUST be selected
            if (!if_hold_hart && (if_runnable == 2'b01)) assert(if_next_hart == 1'b0);
            if (!if_hold_hart && (if_runnable == 2'b10)) assert(if_next_hart == 1'b1);
            if (rn_runnable == 2'b01) assert(rn_sel_hart == 1'b0);
            if (rn_runnable == 2'b10) assert(rn_sel_hart == 1'b1);

            // 3. ICOUNT strict preference when both runnable and counts differ
            if (!if_hold_hart && (if_runnable == 2'b11) && (icount_h0 < icount_h1)) assert(if_next_hart == 1'b0);
            if (!if_hold_hart && (if_runnable == 2'b11) && (icount_h1 < icount_h0)) assert(if_next_hart == 1'b1);
            if ((rn_runnable == 2'b11) && (icount_h0 < icount_h1)) assert(rn_sel_hart == 1'b0);
            if ((rn_runnable == 2'b11) && (icount_h1 < icount_h0)) assert(rn_sel_hart == 1'b1);

            // 4. Tie-break fairness: advancing on a tie flips priority to the sibling hart
            if (f_past_valid && !$past(reset)) begin
                if ($past(!if_hold_hart && if_advance && (if_runnable == 2'b11) && (icount_h0 == icount_h1))) begin
                    assert(rr_if_q == ~$past(if_next_hart));
                end
                if ($past(rn_advance && (rn_runnable == 2'b11) && (icount_h0 == icount_h1))) begin
                    assert(rr_rn_q == ~$past(rn_sel_hart));
                end
            end
        end
    end
`endif

endmodule
