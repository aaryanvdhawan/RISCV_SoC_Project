`timescale 1ns/1ps

// ============================================================================
// RISCV_SoC_Top - Synthesizable Top-Level Wrapper for RISCV_Core
// Flattens the `axi4_if.master` external main-memory interface into standard
// top-level AXI4 ports so Yosys (`read_slang` / schematic viewer) and ASIC
// synthesis tools (LibreLane) can elaborate `RISCV_Core` as a child scope.
// ============================================================================
module RISCV_SoC_Top #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic                  clk,
    input  logic                  reset,
    input  logic                  start,

    // AXI4 Read Address Channel (AR)
    output logic [ADDR_WIDTH-1:0] m_axi_araddr,
    output logic [7:0]            m_axi_arlen,
    output logic                  m_axi_arvalid,
    input  logic                  m_axi_arready,

    // AXI4 Read Data Channel (R)
    input  logic [DATA_WIDTH-1:0] m_axi_rdata,
    input  logic                  m_axi_rlast,
    input  logic                  m_axi_rvalid,
    output logic                  m_axi_rready,
    input  logic [1:0]            m_axi_rresp,

    // AXI4 Write Address Channel (AW)
    output logic [ADDR_WIDTH-1:0] m_axi_awaddr,
    output logic [7:0]            m_axi_awlen,
    output logic                  m_axi_awvalid,
    input  logic                  m_axi_awready,

    // AXI4 Write Data Channel (W)
    output logic [DATA_WIDTH-1:0] m_axi_wdata,
    output logic                  m_axi_wlast,
    output logic                  m_axi_wvalid,
    input  logic                  m_axi_wready,
    output logic [3:0]            m_axi_wstrb,

    // AXI4 Write Response Channel (B)
    input  logic [1:0]            m_axi_bresp,
    input  logic                  m_axi_bvalid,
    output logic                  m_axi_bready
);

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_mainmem_bus();

    // Master -> External AXI4 outputs
    assign m_axi_araddr  = ext_mainmem_bus.araddr;
    assign m_axi_arlen   = ext_mainmem_bus.arlen;
    assign m_axi_arvalid = ext_mainmem_bus.arvalid;
    assign m_axi_rready  = ext_mainmem_bus.rready;
    assign m_axi_awaddr  = ext_mainmem_bus.awaddr;
    assign m_axi_awlen   = ext_mainmem_bus.awlen;
    assign m_axi_awvalid = ext_mainmem_bus.awvalid;
    assign m_axi_wdata   = ext_mainmem_bus.wdata;
    assign m_axi_wlast   = ext_mainmem_bus.wlast;
    assign m_axi_wvalid  = ext_mainmem_bus.wvalid;
    assign m_axi_bready  = ext_mainmem_bus.bready;
    assign m_axi_wstrb   = ext_mainmem_bus.wstrb;

    // External AXI4 inputs -> Master
    assign ext_mainmem_bus.arready = m_axi_arready;
    assign ext_mainmem_bus.rdata   = m_axi_rdata;
    assign ext_mainmem_bus.rlast   = m_axi_rlast;
    assign ext_mainmem_bus.rvalid  = m_axi_rvalid;
    assign ext_mainmem_bus.awready = m_axi_awready;
    assign ext_mainmem_bus.wready  = m_axi_wready;
    assign ext_mainmem_bus.bresp   = m_axi_bresp;
    assign ext_mainmem_bus.bvalid  = m_axi_bvalid;
    assign ext_mainmem_bus.rresp   = m_axi_rresp;

    RISCV_Core u_riscv_core (
        .clk             (clk),
        .reset           (reset),
        .start           (start),
        .ext_mainmem_bus (ext_mainmem_bus.master)
    );

endmodule
