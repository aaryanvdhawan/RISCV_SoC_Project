`timescale 1ns/1ps

// ============================================================================
// GPIO_AXI_formal - SymbiYosys Formal Harness for GPIO_AXI_core
// Proves (combined with internal inductive invariants in GPIO_AXI_core):
//   1. Reset clears outputs and interrupts
//   2. AXI4 channel mutual exclusion & OKAY response
//   3. Zero-strobe write filtering (wstrb == 0 never mutates outputs)
//   4. 2-FF input sync, W1C vs. simultaneous-edge race, and RO DATA_IN
//   5. Reachability covers for rising/falling IRQs, W1C clear, and AXI R/W
// ============================================================================
module GPIO_AXI_formal (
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
    input logic        s_axi_bready,

    // Unconstrained external GPIO input pins
    input logic [31:0] gpio_in
);

    // DUT Outputs
    logic        s_axi_arready, s_axi_rlast, s_axi_rvalid;
    logic [31:0] s_axi_rdata;
    logic [1:0]  s_axi_rresp;
    logic        s_axi_awready, s_axi_wready, s_axi_bvalid;
    logic [1:0]  s_axi_bresp;
    logic [31:0] gpio_out, gpio_oe;
    logic        gpio_irq;

    GPIO_AXI_core dut (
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
        .gpio_in       (gpio_in),
        .gpio_out      (gpio_out),
        .gpio_oe       (gpio_oe),
        .gpio_irq      (gpio_irq)
    );

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // 1. Post-reset outputs cleared
            if ($past(reset)) begin
                assert(gpio_out == 32'h0);
                assert(gpio_oe  == 32'h0);
                assert(gpio_irq == 1'b0);
            end

            // 2. AXI4 channel mutual exclusion & OKAY response
            assert(!(s_axi_arready && s_axi_rvalid));
            assert($onehot0({s_axi_awready, s_axi_wready, s_axi_bvalid}));
            assert(s_axi_rresp == 2'b00);
            assert(s_axi_bresp == 2'b00);

            // 3. Zero-strobe write filtering: outputs never change on wstrb==0
            if (!$past(reset) && $past(s_axi_wvalid && s_axi_wready && (s_axi_wstrb == 4'h0))) begin
                assert(gpio_out == $past(gpio_out));
                assert(gpio_oe  == $past(gpio_oe));
            end

            // 4. Reachability Covers
            cover(gpio_irq == 1'b1);
            cover(gpio_irq == 1'b0 && $past(gpio_irq == 1'b1));            // IRQ cleared via W1C or mask
            cover(s_axi_rvalid && s_axi_rready && (s_axi_rdata != 32'h0)); // Non-zero AXI read
            cover(s_axi_bvalid && s_axi_bready && (gpio_out != 32'h0));    // Output write complete
            cover(s_axi_bvalid && s_axi_bready && (gpio_oe  != 32'h0));    // Direction write complete
        end
    end

endmodule
