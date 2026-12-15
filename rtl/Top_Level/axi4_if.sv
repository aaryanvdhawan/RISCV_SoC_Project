`timescale 1ns/1ps
interface axi4_if #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32
);
    // Read Address Channel (AR)
    logic [1:0]            arid;
    logic [ADDR_WIDTH-1:0] araddr;
    logic [7:0]            arlen;
    logic                  arvalid;
    logic                  arready;

    // Read Data Channel (R)
    logic [1:0]            rid;
    logic [DATA_WIDTH-1:0] rdata;
    logic                  rlast;
    logic                  rvalid;
    logic                  rready;
    logic [1:0]            rresp;

    // Write Address Channel (AW)
    logic [ADDR_WIDTH-1:0] awaddr;
    logic [7:0]            awlen;
    logic                  awvalid;
    logic                  awready;

    // Write Data Channel (W)
    logic [DATA_WIDTH-1:0]     wdata;
    logic                      wlast;
    logic                      wvalid;
    logic                      wready;
    logic [(DATA_WIDTH/8)-1:0] wstrb;

    // Write Response Channel (B)
    logic [1:0]            bresp;
    logic                  bvalid;
    logic                  bready;

    // Config handles
    logic [2:0] arsize;
    logic [1:0] arburst;
    logic [2:0] awsize;
    logic [1:0] awburst;

    // Master port (L1 Caches, L2 Cache outward)
    modport master (
        output arid, araddr, arlen, arvalid, rready, awaddr, awlen, awvalid, wdata, wlast, wvalid, bready, wstrb,
        input  arready, rid, rdata, rlast, rvalid, awready, wready, bresp, bvalid, rresp
    );

    // Slave port (BootROM, L2 Cache inward, Main Memory)
    modport slave (
        input  arid, araddr, arlen, arvalid, rready, awaddr, awlen, awvalid, wdata, wlast, wvalid, bready, wstrb,
        output arready, rid, rdata, rlast, rvalid, awready, wready, bresp, bvalid, rresp
    );
endinterface
