`timescale 1ns/1ps

// ============================================================================
// RISCV_SoC_Top - Synthesizable Top-Level Wrapper for RISCV_Core
// Flattens the `axi4_if.master` external main-memory bus to standard
// top-level AXI4 ports so Yosys (`read_slang` / schematic viewer) and ASIC
// synthesis tools (LibreLane) can elaborate `RISCV_Core` as a child scope.
// ============================================================================
module RISCV_SoC_Top #(
    parameter int ADDR_WIDTH          = 32,
    parameter int DATA_WIDTH          = 32,
    parameter bit ENABLE_L2_CACHE     = 1'b1,
    parameter bit ENABLE_OBL_PREFETCH = 1'b1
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
    output logic [DATA_WIDTH-1:0]     m_axi_wdata,
    output logic                      m_axi_wlast,
    output logic                      m_axi_wvalid,
    input  logic                      m_axi_wready,
    output logic [(DATA_WIDTH/8)-1:0] m_axi_wstrb,

    // AXI4 Write Response Channel (B)
    input  logic [1:0]            m_axi_bresp,
    input  logic                  m_axi_bvalid,
    output logic                  m_axi_bready,

    // External Peripheral I/O Pins
    output logic                  uart_tx,
    input  logic                  uart_rx,
    input  logic [31:0]           gpio_in,
    output logic [31:0]           gpio_out,
    output logic [31:0]           gpio_oe,
    output logic                  pwm_out,
    output logic                  spi_sclk,
    output logic                  spi_mosi,
    input  logic                  spi_miso,
    output logic                  spi_cs_n
`ifdef SIMULATION
    ,
    // Simulation-only 4-Wide RVFI Commit Port (zero synthesis overhead; lane k at [k*W +: W])
    output logic [3:0]            rvfi_valid,
    output logic [15:0]           rvfi_hart_id,
    output logic [255:0]          rvfi_order,
    output logic [127:0]          rvfi_insn,
    output logic [3:0]            rvfi_trap,
    output logic [127:0]          rvfi_trap_cause,
    output logic [7:0]            rvfi_mode,
    output logic [127:0]          rvfi_pc_rdata,
    output logic [127:0]          rvfi_pc_wdata,
    output logic [19:0]           rvfi_rd_addr,
    output logic [255:0]          rvfi_rd_wdata,
    output logic [3:0]            rvfi_rd_is_fp,
    output logic [127:0]          rvfi_mem_addr,
    output logic [31:0]           rvfi_mem_rmask,
    output logic [31:0]           rvfi_mem_wmask,
    output logic [255:0]          rvfi_mem_rdata,
    output logic [255:0]          rvfi_mem_wdata,
    output logic [127:0]          rvfi_csr_mstatus,
    output logic [19:0]           rvfi_csr_fflags,
    output logic [127:0]          rvfi_csr_satp
`endif
);

    // Internal 32-bit MMIO Bus (RISCV_Core_Tile <-> North SoC_Peripherals Strip)
    logic [31:0] mmio_araddr, mmio_rdata, mmio_awaddr, mmio_wdata;
    logic [7:0]  mmio_arlen, mmio_awlen;
    logic [3:0]  mmio_wstrb;
    logic [1:0]  mmio_rresp, mmio_bresp;
    logic        mmio_arvalid, mmio_arready, mmio_rlast, mmio_rvalid, mmio_rready;
    logic        mmio_awvalid, mmio_awready, mmio_wlast, mmio_wvalid, mmio_wready;
    logic        mmio_bvalid, mmio_bready;

    // Shared Chip-Wide Interrupts & Global CLINT mtime
    logic [1:0]  msip_irq, mtip_irq, meip_irq, seip_irq;
    logic [63:0] mtime_val;
    logic        tile_snoop_ready_unused;

    logic _unused_soc_params;
    assign _unused_soc_params = &{1'b0, ENABLE_L2_CACHE, ENABLE_OBL_PREFETCH, tile_snoop_ready_unused};

    // North Gray Strip: Chip-Wide Shared Peripherals (BootROM, CLINT, PLIC, UART, GPIO, Timer, SPI)
    SoC_Peripherals u_peripherals (
        .clk            (clk),
        .reset          (reset),
        .s_mmio_araddr  (mmio_araddr),
        .s_mmio_arlen   (mmio_arlen),
        .s_mmio_arvalid (mmio_arvalid),
        .s_mmio_arready (mmio_arready),
        .s_mmio_rdata   (mmio_rdata),
        .s_mmio_rlast   (mmio_rlast),
        .s_mmio_rvalid  (mmio_rvalid),
        .s_mmio_rready  (mmio_rready),
        .s_mmio_rresp   (mmio_rresp),
        .s_mmio_awaddr  (mmio_awaddr),
        .s_mmio_awlen   (mmio_awlen),
        .s_mmio_awvalid (mmio_awvalid),
        .s_mmio_awready (mmio_awready),
        .s_mmio_wdata   (mmio_wdata),
        .s_mmio_wlast   (mmio_wlast),
        .s_mmio_wvalid  (mmio_wvalid),
        .s_mmio_wready  (mmio_wready),
        .s_mmio_wstrb   (mmio_wstrb),
        .s_mmio_bresp   (mmio_bresp),
        .s_mmio_bvalid  (mmio_bvalid),
        .s_mmio_bready  (mmio_bready),
        .msip_irq       (msip_irq),
        .mtip_irq       (mtip_irq),
        .meip_irq       (meip_irq),
        .seip_irq       (seip_irq),
        .mtime_out      (mtime_val),
        .uart_tx        (uart_tx),
        .uart_rx        (uart_rx),
        .gpio_in        (gpio_in),
        .gpio_out       (gpio_out),
        .gpio_oe        (gpio_oe),
        .pwm_out        (pwm_out),
        .spi_sclk       (spi_sclk),
        .spi_mosi       (spi_mosi),
        .spi_miso       (spi_miso),
        .spi_cs_n       (spi_cs_n)
    );

    // Reusable Hardened 2-Hart SMT Core + Private L2 Tile Macro
    RISCV_Core_Tile u_core_tile (
        .clk                (clk),
        .reset              (reset),
        .start              (start),
        .core_id            (2'd0),
        .msip_irq           (msip_irq),
        .mtip_irq           (mtip_irq),
        .meip_irq           (meip_irq),
        .seip_irq           (seip_irq),
        .mtime_in           (mtime_val),
        .m_mem_axi_araddr   (m_axi_araddr),
        .m_mem_axi_arlen    (m_axi_arlen),
        .m_mem_axi_arvalid  (m_axi_arvalid),
        .m_mem_axi_arready  (m_axi_arready),
        .m_mem_axi_rdata    (m_axi_rdata),
        .m_mem_axi_rlast    (m_axi_rlast),
        .m_mem_axi_rvalid   (m_axi_rvalid),
        .m_mem_axi_rready   (m_axi_rready),
        .m_mem_axi_rresp    (m_axi_rresp),
        .m_mem_axi_awaddr   (m_axi_awaddr),
        .m_mem_axi_awlen    (m_axi_awlen),
        .m_mem_axi_awvalid  (m_axi_awvalid),
        .m_mem_axi_awready  (m_axi_awready),
        .m_mem_axi_wdata    (m_axi_wdata),
        .m_mem_axi_wlast    (m_axi_wlast),
        .m_mem_axi_wvalid   (m_axi_wvalid),
        .m_mem_axi_wready   (m_axi_wready),
        .m_mem_axi_wstrb    (m_axi_wstrb),
        .m_mem_axi_bresp    (m_axi_bresp),
        .m_mem_axi_bvalid   (m_axi_bvalid),
        .m_mem_axi_bready   (m_axi_bready),
        .m_mmio_axi_araddr  (mmio_araddr),
        .m_mmio_axi_arlen   (mmio_arlen),
        .m_mmio_axi_arvalid (mmio_arvalid),
        .m_mmio_axi_arready (mmio_arready),
        .m_mmio_axi_rdata   (mmio_rdata),
        .m_mmio_axi_rlast   (mmio_rlast),
        .m_mmio_axi_rvalid  (mmio_rvalid),
        .m_mmio_axi_rready  (mmio_rready),
        .m_mmio_axi_rresp   (mmio_rresp),
        .m_mmio_axi_awaddr  (mmio_awaddr),
        .m_mmio_axi_awlen   (mmio_awlen),
        .m_mmio_axi_awvalid (mmio_awvalid),
        .m_mmio_axi_awready (mmio_awready),
        .m_mmio_axi_wdata   (mmio_wdata),
        .m_mmio_axi_wlast   (mmio_wlast),
        .m_mmio_axi_wvalid  (mmio_wvalid),
        .m_mmio_axi_wready  (mmio_wready),
        .m_mmio_axi_wstrb   (mmio_wstrb),
        .m_mmio_axi_bresp   (mmio_bresp),
        .m_mmio_axi_bvalid  (mmio_bvalid),
        .m_mmio_axi_bready  (mmio_bready),
        .snoop_inval_valid  (1'b0),
        .snoop_inval_addr   (32'h0),
        .snoop_inval_ready  (tile_snoop_ready_unused)
`ifdef SIMULATION
        ,
        .rvfi_valid         (rvfi_valid),
        .rvfi_hart_id       (rvfi_hart_id),
        .rvfi_order         (rvfi_order),
        .rvfi_insn          (rvfi_insn),
        .rvfi_trap          (rvfi_trap),
        .rvfi_trap_cause    (rvfi_trap_cause),
        .rvfi_mode          (rvfi_mode),
        .rvfi_pc_rdata      (rvfi_pc_rdata),
        .rvfi_pc_wdata      (rvfi_pc_wdata),
        .rvfi_rd_addr       (rvfi_rd_addr),
        .rvfi_rd_wdata      (rvfi_rd_wdata),
        .rvfi_rd_is_fp      (rvfi_rd_is_fp),
        .rvfi_mem_addr      (rvfi_mem_addr),
        .rvfi_mem_rmask     (rvfi_mem_rmask),
        .rvfi_mem_wmask     (rvfi_mem_wmask),
        .rvfi_mem_rdata     (rvfi_mem_rdata),
        .rvfi_mem_wdata     (rvfi_mem_wdata),
        .rvfi_csr_mstatus   (rvfi_csr_mstatus),
        .rvfi_csr_fflags    (rvfi_csr_fflags),
        .rvfi_csr_satp      (rvfi_csr_satp)
`endif
    );

endmodule

// ============================================================================
// Dummy_AXI_RAM_Top - Flat-Port Wrapper for Dummy_AXI_RAM
// Connects `axi4_if.slave` so `Dummy_AXI_RAM` elaborates as an instantiated
// child scope without an unconnected top-level interface port in slang.
// ============================================================================
module Dummy_AXI_RAM_Top #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic                      clk,
    input  logic                      reset,

    // AXI4 Read Address Channel (AR)
    input  logic [ADDR_WIDTH-1:0]     s_axi_araddr,
    input  logic [7:0]                s_axi_arlen,
    input  logic                      s_axi_arvalid,
    output logic                      s_axi_arready,

    // AXI4 Read Data Channel (R)
    output logic [DATA_WIDTH-1:0]     s_axi_rdata,
    output logic                      s_axi_rlast,
    output logic                      s_axi_rvalid,
    input  logic                      s_axi_rready,
    output logic [1:0]                s_axi_rresp,

    // AXI4 Write Address Channel (AW)
    input  logic [ADDR_WIDTH-1:0]     s_axi_awaddr,
    input  logic [7:0]                s_axi_awlen,
    input  logic                      s_axi_awvalid,
    output logic                      s_axi_awready,

    // AXI4 Write Data Channel (W)
    input  logic [DATA_WIDTH-1:0]     s_axi_wdata,
    input  logic                      s_axi_wlast,
    input  logic                      s_axi_wvalid,
    output logic                      s_axi_wready,
    input  logic [(DATA_WIDTH/8)-1:0] s_axi_wstrb,

    // AXI4 Write Response Channel (B)
    output logic [1:0]                s_axi_bresp,
    output logic                      s_axi_bvalid,
    input  logic                      s_axi_bready
);

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) s_axi_bus();

    // External AXI4 inputs -> Slave bus
    assign s_axi_bus.araddr  = s_axi_araddr;
    assign s_axi_bus.arlen   = s_axi_arlen;
    assign s_axi_bus.arvalid = s_axi_arvalid;
    assign s_axi_bus.rready  = s_axi_rready;
    assign s_axi_bus.awaddr  = s_axi_awaddr;
    assign s_axi_bus.awlen   = s_axi_awlen;
    assign s_axi_bus.awvalid = s_axi_awvalid;
    assign s_axi_bus.wdata   = s_axi_wdata;
    assign s_axi_bus.wlast   = s_axi_wlast;
    assign s_axi_bus.wvalid  = s_axi_wvalid;
    assign s_axi_bus.bready  = s_axi_bready;
    assign s_axi_bus.wstrb   = s_axi_wstrb;

    // Slave bus -> External AXI4 outputs
    assign s_axi_arready = s_axi_bus.arready;
    assign s_axi_rdata   = s_axi_bus.rdata;
    assign s_axi_rlast   = s_axi_bus.rlast;
    assign s_axi_rvalid  = s_axi_bus.rvalid;
    assign s_axi_rresp   = s_axi_bus.rresp;
    assign s_axi_awready = s_axi_bus.awready;
    assign s_axi_wready  = s_axi_bus.wready;
    assign s_axi_bresp   = s_axi_bus.bresp;
    assign s_axi_bvalid  = s_axi_bus.bvalid;

    Dummy_AXI_RAM u_dummy_axi_ram (
        .clk   (clk),
        .reset (reset),
        .bus   (s_axi_bus.slave)
    );

endmodule
