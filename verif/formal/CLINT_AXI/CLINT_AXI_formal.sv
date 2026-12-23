`timescale 1ns/1ps

// ============================================================================
// CLINT_AXI_formal - SymbiYosys Formal Harness for 2-Hart CLINT_AXI_core
// Proves (combined with internal inductive invariants in CLINT_AXI_core):
//   1. Synchronous reset state (msip[1:0]=0, mtime=0, mtimecmp[0..1]=all-1s, mtip[1:0]=0)
//   2. AXI4 channel mutual exclusion, OKAY responses, and R/B payload stability
//   3. Per-hart msip[h] / mtimecmp[h] bit/wstrb masking & cross-hart isolation
//   4. 64-bit unsigned mtip_irq[h] == (mtime >= mtimecmp[h]) for both harts
//   5. Reachability covers for Hart 0 & Hart 1 msip_irq, mtip_irq, and AXI bursts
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

    localparam int NUM_HARTS = 2;

    // DUT Outputs
    logic                 s_axi_arready, s_axi_rlast, s_axi_rvalid;
    logic [31:0]          s_axi_rdata;
    logic [1:0]           s_axi_rresp;
    logic                 s_axi_awready, s_axi_wready, s_axi_bvalid;
    logic [1:0]           s_axi_bresp;
    logic [NUM_HARTS-1:0] msip_irq, mtip_irq;
    logic [63:0]          mtime_out;

    CLINT_AXI_core #(.NUM_HARTS(NUM_HARTS)) dut (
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

            // 1. Post-reset state (both harts)
            if ($past(reset)) begin
                assert(msip_irq  == 2'b00);
                assert(mtip_irq  == 2'b00);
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

            // 4. Zero-strobe write filtering across both harts
            if (!$past(reset) && $past(s_axi_wvalid && s_axi_wready && (s_axi_wstrb == 4'h0))) begin
                assert(msip_irq  == $past(msip_irq));
                assert(mtime_out == ($past(mtime_out) + 64'd1));
            end

            // 5. Reachability Covers (Per-Hart MSIP/MTIP & Independent Hart 1 Firing)
            cover(msip_irq == 2'b01);
            cover(msip_irq == 2'b10);
            cover(msip_irq == 2'b11);
            cover(mtip_irq == 2'b01);
            cover(mtip_irq == 2'b10);
            cover((msip_irq[1] == 1'b0) && $past(msip_irq[1] == 1'b1));
            cover(s_axi_rvalid && s_axi_rready && !s_axi_rlast);
            cover(s_axi_bvalid && s_axi_bready && (|mtip_irq));
        end
    end

endmodule
