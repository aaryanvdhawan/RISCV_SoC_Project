`timescale 1ns/1ps

// ============================================================================
// PLIC_AXI_formal - SymbiYosys Formal Harness for 2-Hart (4-Context) PLIC_AXI_core
// Proves (together with `ifdef FORMAL invariants in PLIC_AXI_core):
//   1. Gateway mutual exclusion: !(pending_q[i] && in_flight_q[i])
//   2. Claim ID bounds (0..NUM_SOURCES) across all 4 contexts (H0 M/S, H1 M/S)
//   3. Enable & threshold masking (priority == 7 cannot exceed threshold == 7)
//   4. AXI4 R/B channel payload stability under backpressure
//   5. Reachability covers for Hart 0 & Hart 1 M/S IRQs, claim, complete, tie-break
// ============================================================================
module PLIC_AXI_formal (
    input logic        clk,
    input logic        reset,

    input logic [31:0] s_araddr,
    input logic [7:0]  s_arlen,
    input logic        s_arvalid,
    input logic        s_rready,
    input logic [31:0] s_awaddr,
    input logic [7:0]  s_awlen,
    input logic        s_awvalid,
    input logic [31:0] s_wdata,
    input logic        s_wlast,
    input logic        s_wvalid,
    input logic [3:0]  s_wstrb,
    input logic        s_bready,

    input logic [4:1]  irq_src,
    output logic [1:0] meip_irq,
    output logic [1:0] seip_irq
);

    localparam int NUM_SOURCES = 4;
    localparam int NUM_HARTS   = 2;

    logic        s_arready, s_rlast, s_rvalid, s_awready, s_wready, s_bvalid;
    logic [31:0] s_rdata;
    logic [1:0]  s_rresp, s_bresp;

    PLIC_AXI_core #(
        .NUM_SOURCES (NUM_SOURCES),
        .NUM_HARTS   (NUM_HARTS)
    ) dut (
        .clk           (clk),
        .reset         (reset),
        .s_axi_araddr  (s_araddr),
        .s_axi_arlen   (s_arlen),
        .s_axi_arvalid (s_arvalid),
        .s_axi_arready (s_arready),
        .s_axi_rdata   (s_rdata),
        .s_axi_rlast   (s_rlast),
        .s_axi_rvalid  (s_rvalid),
        .s_axi_rready  (s_rready),
        .s_axi_rresp   (s_rresp),
        .s_axi_awaddr  (s_awaddr),
        .s_axi_awlen   (s_awlen),
        .s_axi_awvalid (s_awvalid),
        .s_axi_awready (s_awready),
        .s_axi_wdata   (s_wdata),
        .s_axi_wlast   (s_wlast),
        .s_axi_wvalid  (s_wvalid),
        .s_axi_wready  (s_wready),
        .s_axi_wstrb   (s_wstrb),
        .s_axi_bresp   (s_bresp),
        .s_axi_bvalid  (s_bvalid),
        .s_axi_bready  (s_bready),
        .irq_src       (irq_src),
        .meip_irq      (meip_irq),
        .seip_irq      (seip_irq)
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
            if ($past(s_arvalid && !s_arready)) begin
                assume(s_arvalid);
                assume(s_araddr == $past(s_araddr));
                assume(s_arlen  == $past(s_arlen));
            end
            if ($past(s_awvalid && !s_awready)) begin
                assume(s_awvalid);
                assume(s_awaddr == $past(s_awaddr));
                assume(s_awlen  == $past(s_awlen));
            end
            if ($past(s_wvalid && !s_wready)) begin
                assume(s_wvalid);
                assume(s_wdata == $past(s_wdata));
                assume(s_wstrb == $past(s_wstrb));
                assume(s_wlast == $past(s_wlast));
            end

            // Post-reset IRQ outputs clear on both harts
            if ($past(reset)) begin
                assert(meip_irq == 2'b00);
                assert(seip_irq == 2'b00);
            end

            // Port-level AXI4 R/B Payload Stability Under Backpressure
            if ($past(!reset && s_rvalid && !s_rready)) begin
                assert(s_rvalid);
                assert(s_rdata == $past(s_rdata));
                assert(s_rlast == $past(s_rlast));
                assert(s_rresp == $past(s_rresp));
            end
            if ($past(!reset && s_bvalid && !s_bready)) begin
                assert(s_bvalid);
                assert(s_bresp == $past(s_bresp));
            end

            // Port-level Reachability Covers (Both Harts M-mode & S-mode)
            cover(meip_irq[0]);
            cover(seip_irq[0]);
            cover(meip_irq[1]);
            cover(seip_irq[1]);
            cover(meip_irq[1] && !meip_irq[0]);
        end
    end

endmodule
