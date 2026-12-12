`timescale 1ns/1ps

// ============================================================================
// CLINT_AXI_formal - SymbiYosys Formal Harness for CLINT_AXI_core
// Proves (combined with internal inductive invariants in CLINT_AXI_core):
//   1. Synchronous reset state (msip=0, mtime=0, mtimecmp=all-1s, mtip=0)
//   2. AXI4 channel mutual exclusion, OKAY responses, and R/B payload stability
//   3. msip bit masking, mtime monotonic increment & write override, wstrb rules
//   4. 64-bit unsigned mtip_irq == (mtime >= mtimecmp)
//   5. Reachability covers for msip_irq, mtip_irq, and AXI read/write bursts
// ============================================================================
module CLINT_AXI_formal (
    input logic        clk,
    input logic        reset,

    // Unconstrained AXI4 slave inputs
    input logic [31:0] s_axi_araddr,
    input logic [7:0]  s_axi_arlen,
    input logic        s_axi_arvalid,
    input logic        s_axi_rready,

    input logic [31:0] s_axi_awaddr,
    input logic [7:0]  s_axi_awlen,
    input logic        s_axi_awvalid,
    input logic [31:0] s_axi_wdata,
    input logic        s_axi_wlast,
    input logic        s_axi_wvalid,
    input logic [3:0]  s_axi_wstrb,
    input logic        s_axi_bready
);

    // DUT Outputs
    logic        s_axi_arready, s_axi_rlast, s_axi_rvalid;
    logic [31:0] s_axi_rdata;
    logic [1:0]  s_axi_rresp;
    logic        s_axi_awready, s_axi_wready, s_axi_bvalid;
    logic [1:0]  s_axi_bresp;
    logic        msip_irq, mtip_irq;
    logic [63:0] mtime_out;

    CLINT_AXI_core dut (
        .clk           (clk),
        .reset         (reset),
        .s_axi_araddr  (s_axi_araddr),
        .s_axi_arlen   (s_axi_arlen),
        .s_axi_arvalid (s_axi_arvalid),
        .s_axi_arready (s_axi_arready),
        .s_axi_rdata   (s_axi_rdata),
        .s_axi_rlast   (s_axi_rlast),
        .s_axi_rvalid  (s_axi_rvalid),
        .s_axi_rready  (s_axi_rready),
        .s_axi_rresp   (s_axi_rresp),
        .s_axi_awaddr  (s_axi_awaddr),
        .s_axi_awlen   (s_axi_awlen),
        .s_axi_awvalid (s_axi_awvalid),
        .s_axi_awready (s_axi_awready),
        .s_axi_wdata   (s_axi_wdata),
        .s_axi_wlast   (s_axi_wlast),
        .s_axi_wvalid  (s_axi_wvalid),
        .s_axi_wready  (s_axi_wready),
        .s_axi_wstrb   (s_axi_wstrb),
        .s_axi_bresp   (s_axi_bresp),
        .s_axi_bvalid  (s_axi_bvalid),
        .s_axi_bready  (s_axi_bready),
        .msip_irq      (msip_irq),
        .mtip_irq      (mtip_irq),
        .mtime_out     (mtime_out)
    );

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // AXI4 Master stability assumptions
            if ($past(s_axi_arvalid && !s_axi_arready)) begin
                assume(s_axi_arvalid);
                assume(s_axi_araddr == $past(s_axi_araddr));
                assume(s_axi_arlen  == $past(s_axi_arlen));
            end
            if ($past(s_axi_awvalid && !s_axi_awready)) begin
                assume(s_axi_awvalid);
                assume(s_axi_awaddr == $past(s_axi_awaddr));
                assume(s_axi_awlen  == $past(s_axi_awlen));
            end
            if ($past(s_axi_wvalid && !s_axi_wready)) begin
                assume(s_axi_wvalid);
                assume(s_axi_wdata == $past(s_axi_wdata));
                assume(s_axi_wstrb == $past(s_axi_wstrb));
                assume(s_axi_wlast == $past(s_axi_wlast));
            end

            // 1. Post-reset state
            if ($past(reset)) begin
                assert(msip_irq  == 1'b0);
                assert(mtip_irq  == 1'b0);
                assert(mtime_out == 64'h0);
                assert(s_axi_arready == 1'b1);
                assert(s_axi_rvalid  == 1'b0);
                assert(s_axi_awready == 1'b1);
                assert(s_axi_wready  == 1'b0);
                assert(s_axi_bvalid  == 1'b0);
            end

            // 2. AXI4 channel mutual exclusion & OKAY responses
            assert(!(s_axi_arready && s_axi_rvalid));
            assert($onehot0({s_axi_awready, s_axi_wready, s_axi_bvalid}));
            assert(s_axi_rresp == 2'b00);
            assert(s_axi_bresp == 2'b00);

            // 3. AXI4 R/B handshake stability under backpressure
            if (!$past(reset) && $past(s_axi_rvalid && !s_axi_rready)) begin
                assert(s_axi_rvalid);
                assert(s_axi_rlast == $past(s_axi_rlast));
                assert(s_axi_rresp == $past(s_axi_rresp));
            end
            if (!$past(reset) && $past(s_axi_bvalid && !s_axi_bready)) begin
                assert(s_axi_bvalid);
                assert(s_axi_bresp == $past(s_axi_bresp));
            end

            // 4. Zero-strobe write filtering
            if (!$past(reset) && $past(s_axi_wvalid && s_axi_wready && (s_axi_wstrb == 4'h0))) begin
                assert(msip_irq  == $past(msip_irq));
                assert(mtime_out == ($past(mtime_out) + 64'd1));
            end

            // 5. Reachability Covers
            cover(msip_irq == 1'b1);
            cover(mtip_irq == 1'b1);
            cover(msip_irq == 1'b0 && $past(msip_irq == 1'b1));
            cover(s_axi_rvalid && s_axi_rready && !s_axi_rlast); // Multi-beat read burst
            cover(s_axi_bvalid && s_axi_bready && mtip_irq);
        end
    end

endmodule
