`timescale 1ns/1ps
// ============================================================================
// SMT_FetchArbiter_formal.sv — SymbiYosys Formal Suite for SMT_FetchArbiter
// Proves (combined with `ifdef FORMAL invariants in SMT_FetchArbiter.sv):
//   1. Reset clears both round-robin tie-breakers to Hart 0
//   2. Unconditional hold-lock: if_hold_hart => if_next_hart == if_cur_hart
//   3. Work conservation on both IF and RN ports (sole runnable hart always wins)
//   4. Strict ICOUNT priority when both harts runnable and icount_h0 != icount_h1
//   5. Exact 2-cycle starvation-freedom on equal-ICOUNT ties: advancing twice
//      in a row with equal icount serves BOTH Hart 0 and Hart 1 (strict ping-pong)
//   6. Reachability covers for asymmetric ICOUNT dominance, tie-break ping-pong,
//      hold-lock override, and single-hart-only operation
// ============================================================================
module SMT_FetchArbiter_formal (
    input logic       clk,
    input logic       reset,

    input logic [5:0] icount_h0,
    input logic [5:0] icount_h1,

    input logic       if_hold_hart,
    input logic       if_cur_hart,
    input logic [1:0] if_runnable,
    input logic       if_advance,

    input logic [1:0] rn_runnable,
    input logic       rn_advance
);

    logic if_next_hart;
    logic if_any_runnable;
    logic rn_sel_hart;
    logic rn_any_runnable;

    SMT_FetchArbiter dut (
        .clk             (clk),
        .reset           (reset),
        .icount_h0       (icount_h0),
        .icount_h1       (icount_h1),
        .if_hold_hart    (if_hold_hart),
        .if_cur_hart     (if_cur_hart),
        .if_runnable     (if_runnable),
        .if_advance      (if_advance),
        .if_next_hart    (if_next_hart),
        .if_any_runnable (if_any_runnable),
        .rn_runnable     (rn_runnable),
        .rn_advance      (rn_advance),
        .rn_sel_hart     (rn_sel_hart),
        .rn_any_runnable (rn_any_runnable)
    );

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // 1. Any-runnable status accuracy
            assert(if_any_runnable == (|if_runnable));
            assert(rn_any_runnable == (|rn_runnable));

            // 2. Post-reset tie-break defaults to Hart 0
            if ($past(reset)) begin
                if (!if_hold_hart && (if_runnable == 2'b11) && (icount_h0 == icount_h1)) begin
                    assert(if_next_hart == 1'b0);
                end
                if ((rn_runnable == 2'b11) && (icount_h0 == icount_h1)) begin
                    assert(rn_sel_hart == 1'b0);
                end
            end

            // 3. Hold lock & idle preservation
            if (if_hold_hart || (if_runnable == 2'b00)) begin
                assert(if_next_hart == if_cur_hart);
            end

            // 4. Work-conserving selection
            if (!if_hold_hart && (if_runnable == 2'b01)) assert(if_next_hart == 1'b0);
            if (!if_hold_hart && (if_runnable == 2'b10)) assert(if_next_hart == 1'b1);
            if (rn_runnable == 2'b01) assert(rn_sel_hart == 1'b0);
            if (rn_runnable == 2'b10) assert(rn_sel_hart == 1'b1);

            // 5. Strict ICOUNT priority
            if (!if_hold_hart && (if_runnable == 2'b11)) begin
                if (icount_h0 < icount_h1) assert(if_next_hart == 1'b0);
                if (icount_h1 < icount_h0) assert(if_next_hart == 1'b1);
            end
            if (rn_runnable == 2'b11) begin
                if (icount_h0 < icount_h1) assert(rn_sel_hart == 1'b0);
                if (icount_h1 < icount_h0) assert(rn_sel_hart == 1'b1);
            end

            // 6. Strict 2-cycle starvation-freedom (ping-pong) on back-to-back equal-ICOUNT ties
            if (!$past(reset)) begin
                if ($past(!if_hold_hart && if_advance && (if_runnable == 2'b11) && (icount_h0 == icount_h1)) &&
                    !if_hold_hart && (if_runnable == 2'b11) && (icount_h0 == icount_h1)) begin
                    assert(if_next_hart == ~$past(if_next_hart));
                end
                if ($past(rn_advance && (rn_runnable == 2'b11) && (icount_h0 == icount_h1)) &&
                    (rn_runnable == 2'b11) && (icount_h0 == icount_h1)) begin
                    assert(rn_sel_hart == ~$past(rn_sel_hart));
                end
            end

            // 7. Reachability Covers
            cover(!if_hold_hart && (if_runnable == 2'b11) && (icount_h0 < icount_h1) && (if_next_hart == 1'b0));
            cover(!if_hold_hart && (if_runnable == 2'b11) && (icount_h1 < icount_h0) && (if_next_hart == 1'b1));
            cover(if_hold_hart && (if_runnable == 2'b01) && (if_cur_hart == 1'b1) && (if_next_hart == 1'b1));
            cover(!$past(reset) && $past(!if_hold_hart && if_advance && (if_runnable == 2'b11) && (icount_h0 == icount_h1) && (if_next_hart == 1'b0)) &&
                  !if_hold_hart && (if_runnable == 2'b11) && (icount_h0 == icount_h1) && (if_next_hart == 1'b1));
            cover(!$past(reset) && $past(rn_advance && (rn_runnable == 2'b11) && (icount_h0 == icount_h1) && (rn_sel_hart == 1'b0)) &&
                  (rn_runnable == 2'b11) && (icount_h0 == icount_h1) && (rn_sel_hart == 1'b1));
        end
    end

endmodule
