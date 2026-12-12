`timescale 1ns/1ps
module SPI_AXI_cocotb_top #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic                      clk,
    input  logic                      reset,

    // AXI4 Write Address Channel
    input  logic [0:0]                s_axi_awid,
    input  logic [ADDR_WIDTH-1:0]     s_axi_awaddr,
    input  logic [7:0]                s_axi_awlen,
    input  logic [2:0]                s_axi_awsize,
    input  logic [1:0]                s_axi_awburst,
    input  logic                      s_axi_awvalid,
    output logic                      s_axi_awready,

    // AXI4 Write Data Channel
    input  logic [DATA_WIDTH-1:0]     s_axi_wdata,
    input  logic [(DATA_WIDTH/8)-1:0] s_axi_wstrb,
    input  logic                      s_axi_wlast,
    input  logic                      s_axi_wvalid,
    output logic                      s_axi_wready,

    // AXI4 Write Response Channel
    output logic [0:0]                s_axi_bid,
    output logic [1:0]                s_axi_bresp,
    output logic                      s_axi_bvalid,
    input  logic                      s_axi_bready,

    // AXI4 Read Address Channel
    input  logic [0:0]                s_axi_arid,
    input  logic [ADDR_WIDTH-1:0]     s_axi_araddr,
    input  logic [7:0]                s_axi_arlen,
    input  logic [2:0]                s_axi_arsize,
    input  logic [1:0]                s_axi_arburst,
    input  logic                      s_axi_arvalid,
    output logic                      s_axi_arready,

    // AXI4 Read Data Channel
    output logic [0:0]                s_axi_rid,
    output logic [DATA_WIDTH-1:0]     s_axi_rdata,
    output logic [1:0]                s_axi_rresp,
    output logic                      s_axi_rlast,
    output logic                      s_axi_rvalid,
    input  logic                      s_axi_rready,

    // Serial SPI & Interrupt Pins
    output logic                      spi_sclk,
    output logic                      spi_mosi,
    input  logic                      spi_miso,
    output logic                      spi_cs_n,
    output logic                      spi_irq
);
    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) bus ();

    assign bus.awaddr  = s_axi_awaddr;
    assign bus.awlen   = s_axi_awlen;
    assign bus.awsize  = s_axi_awsize;
    assign bus.awburst = s_axi_awburst;
    assign bus.awvalid = s_axi_awvalid;
    assign s_axi_awready = bus.awready;

    assign bus.wdata   = s_axi_wdata;
    assign bus.wstrb   = s_axi_wstrb;
    assign bus.wlast   = s_axi_wlast;
    assign bus.wvalid  = s_axi_wvalid;
    assign s_axi_wready = bus.wready;

    assign s_axi_bresp  = bus.bresp;
    assign s_axi_bvalid = bus.bvalid;
    assign bus.bready   = s_axi_bready;

    assign bus.araddr  = s_axi_araddr;
    assign bus.arlen   = s_axi_arlen;
    assign bus.arsize  = s_axi_arsize;
    assign bus.arburst = s_axi_arburst;
    assign bus.arvalid = s_axi_arvalid;
    assign s_axi_arready = bus.arready;

    assign s_axi_rdata  = bus.rdata;
    assign s_axi_rresp  = bus.rresp;
    assign s_axi_rlast  = bus.rlast;
    assign s_axi_rvalid = bus.rvalid;
    assign bus.rready   = s_axi_rready;

    logic [0:0] bid_q, rid_q;
    always_ff @(posedge clk) begin
        if (reset) begin
            bid_q <= 1'b0;
            rid_q <= 1'b0;
        end else begin
            if (s_axi_awvalid && s_axi_awready) bid_q <= s_axi_awid;
            if (s_axi_arvalid && s_axi_arready) rid_q <= s_axi_arid;
        end
    end
    assign s_axi_bid = bid_q;
    assign s_axi_rid = rid_q;

    SPI_AXI #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) u_dut (
        .clk      (clk),
        .reset    (reset),
        .bus      (bus.slave),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_cs_n (spi_cs_n),
        .spi_irq  (spi_irq)
    );
endmodule
