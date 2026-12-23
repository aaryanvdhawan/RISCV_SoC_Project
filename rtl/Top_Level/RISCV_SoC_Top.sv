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

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_clint_bus();

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_plic_bus();

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_uart_bus();

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_gpio_bus();

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_timer_bus();

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) ext_spi_bus();

    logic [1:0]  msip_irq;
    logic [1:0]  mtip_irq;
    logic [1:0]  meip_irq;
    logic [1:0]  seip_irq;
    logic [63:0] mtime_val;

    logic        uart_irq;
    logic        gpio_irq;
    logic        timer_irq;
    logic        spi_irq;
    logic [7:0]  plic_irq_src;

    assign plic_irq_src = {4'b0000, spi_irq, timer_irq, gpio_irq, uart_irq};

    CLINT_AXI #(
        .NUM_HARTS(2)
    ) u_clint (
        .clk       (clk),
        .reset     (reset),
        .bus       (ext_clint_bus.slave),
        .msip_irq  (msip_irq),
        .mtip_irq  (mtip_irq),
        .mtime_out (mtime_val)
    );

    PLIC_AXI #(
        .NUM_SOURCES(8),
        .NUM_HARTS  (2)
    ) u_plic (
        .clk      (clk),
        .reset    (reset),
        .bus      (ext_plic_bus.slave),
        .irq_src  (plic_irq_src),
        .meip_irq (meip_irq),
        .seip_irq (seip_irq)
    );

    UART_AXI u_uart (
        .clk      (clk),
        .reset    (reset),
        .bus      (ext_uart_bus.slave),
        .uart_tx  (uart_tx),
        .uart_rx  (uart_rx),
        .uart_irq (uart_irq)
    );

    GPIO_AXI u_gpio (
        .clk      (clk),
        .reset    (reset),
        .bus      (ext_gpio_bus.slave),
        .gpio_in  (gpio_in),
        .gpio_out (gpio_out),
        .gpio_oe  (gpio_oe),
        .gpio_irq (gpio_irq)
    );

    Timer_AXI u_timer (
        .clk       (clk),
        .reset     (reset),
        .bus       (ext_timer_bus.slave),
        .pwm_out   (pwm_out),
        .timer_irq (timer_irq)
    );

    SPI_AXI u_spi (
        .clk      (clk),
        .reset    (reset),
        .bus      (ext_spi_bus.slave),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_cs_n (spi_cs_n),
        .spi_irq  (spi_irq)
    );

    axi4_if #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(64)
    ) core_mainmem_bus();

    logic perf_l2_hit_pulse;
    logic perf_l2_miss_pulse;
    logic perf_l2_prefetch_pulse;
    logic l2_snoop_inval_ready;
    logic _unused_soc_l2;
    assign _unused_soc_l2 = &{1'b0, perf_l2_hit_pulse, perf_l2_miss_pulse,
                              perf_l2_prefetch_pulse, l2_snoop_inval_ready,
                              ENABLE_L2_CACHE};

    L2_Cache #(
        .ADDR_WIDTH          (ADDR_WIDTH),
        .S_DATA_WIDTH        (64),
        .M_DATA_WIDTH        (DATA_WIDTH),
        .ENABLE_OBL_PREFETCH (ENABLE_OBL_PREFETCH)
    ) u_l2_cache (
        .clk                    (clk),
        .reset                  (reset),

        .s_axi_arid             (core_mainmem_bus.arid),
        .s_axi_araddr           (core_mainmem_bus.araddr),
        .s_axi_arlen            (core_mainmem_bus.arlen),
        .s_axi_arvalid          (core_mainmem_bus.arvalid),
        .s_axi_arready          (core_mainmem_bus.arready),
        .s_axi_rid              (core_mainmem_bus.rid),
        .s_axi_rdata            (core_mainmem_bus.rdata),
        .s_axi_rresp            (core_mainmem_bus.rresp),
        .s_axi_rlast            (core_mainmem_bus.rlast),
        .s_axi_rvalid           (core_mainmem_bus.rvalid),
        .s_axi_rready           (core_mainmem_bus.rready),

        .s_axi_awaddr           (core_mainmem_bus.awaddr),
        .s_axi_awlen            (core_mainmem_bus.awlen),
        .s_axi_awvalid          (core_mainmem_bus.awvalid),
        .s_axi_awready          (core_mainmem_bus.awready),
        .s_axi_wdata            (core_mainmem_bus.wdata),
        .s_axi_wstrb            (core_mainmem_bus.wstrb),
        .s_axi_wlast            (core_mainmem_bus.wlast),
        .s_axi_wvalid           (core_mainmem_bus.wvalid),
        .s_axi_wready           (core_mainmem_bus.wready),
        .s_axi_bresp            (core_mainmem_bus.bresp),
        .s_axi_bvalid           (core_mainmem_bus.bvalid),
        .s_axi_bready           (core_mainmem_bus.bready),

        .m_axi_araddr           (ext_mainmem_bus.araddr),
        .m_axi_arlen            (ext_mainmem_bus.arlen),
        .m_axi_arsize           (ext_mainmem_bus.arsize),
        .m_axi_arburst          (ext_mainmem_bus.arburst),
        .m_axi_arvalid          (ext_mainmem_bus.arvalid),
        .m_axi_arready          (ext_mainmem_bus.arready),
        .m_axi_rdata            (ext_mainmem_bus.rdata),
        .m_axi_rresp            (ext_mainmem_bus.rresp),
        .m_axi_rlast            (ext_mainmem_bus.rlast),
        .m_axi_rvalid           (ext_mainmem_bus.rvalid),
        .m_axi_rready           (ext_mainmem_bus.rready),

        .m_axi_awaddr           (ext_mainmem_bus.awaddr),
        .m_axi_awlen            (ext_mainmem_bus.awlen),
        .m_axi_awsize           (ext_mainmem_bus.awsize),
        .m_axi_awburst          (ext_mainmem_bus.awburst),
        .m_axi_awvalid          (ext_mainmem_bus.awvalid),
        .m_axi_awready          (ext_mainmem_bus.awready),
        .m_axi_wdata            (ext_mainmem_bus.wdata),
        .m_axi_wstrb            (ext_mainmem_bus.wstrb),
        .m_axi_wlast            (ext_mainmem_bus.wlast),
        .m_axi_wvalid           (ext_mainmem_bus.wvalid),
        .m_axi_wready           (ext_mainmem_bus.wready),
        .m_axi_bresp            (ext_mainmem_bus.bresp),
        .m_axi_bvalid           (ext_mainmem_bus.bvalid),
        .m_axi_bready           (ext_mainmem_bus.bready),

        .snoop_inval_valid      (1'b0),
        .snoop_inval_addr       ('0),
        .snoop_inval_ready      (l2_snoop_inval_ready),

        .perf_l2_hit_pulse      (perf_l2_hit_pulse),
        .perf_l2_miss_pulse     (perf_l2_miss_pulse),
        .perf_l2_prefetch_pulse (perf_l2_prefetch_pulse)
    );

    RISCV_Core u_riscv_core (
        .clk             (clk),
        .reset           (reset),
        .start           (start),
        .msip_irq        (msip_irq),
        .mtip_irq        (mtip_irq),
        .meip_irq        (meip_irq),
        .seip_irq        (seip_irq),
        .mtime_in        (mtime_val),
        .ext_clint_bus   (ext_clint_bus.master),
        .ext_plic_bus    (ext_plic_bus.master),
        .ext_uart_bus    (ext_uart_bus.master),
        .ext_gpio_bus    (ext_gpio_bus.master),
        .ext_timer_bus   (ext_timer_bus.master),
        .ext_spi_bus     (ext_spi_bus.master),
        .ext_mainmem_bus (core_mainmem_bus.master)
`ifdef SIMULATION
        ,
        .rvfi_valid       (rvfi_valid),
        .rvfi_hart_id     (rvfi_hart_id),
        .rvfi_order       (rvfi_order),
        .rvfi_insn        (rvfi_insn),
        .rvfi_trap        (rvfi_trap),
        .rvfi_trap_cause  (rvfi_trap_cause),
        .rvfi_mode        (rvfi_mode),
        .rvfi_pc_rdata    (rvfi_pc_rdata),
        .rvfi_pc_wdata    (rvfi_pc_wdata),
        .rvfi_rd_addr     (rvfi_rd_addr),
        .rvfi_rd_wdata    (rvfi_rd_wdata),
        .rvfi_rd_is_fp    (rvfi_rd_is_fp),
        .rvfi_mem_addr    (rvfi_mem_addr),
        .rvfi_mem_rmask   (rvfi_mem_rmask),
        .rvfi_mem_wmask   (rvfi_mem_wmask),
        .rvfi_mem_rdata   (rvfi_mem_rdata),
        .rvfi_mem_wdata   (rvfi_mem_wdata),
        .rvfi_csr_mstatus (rvfi_csr_mstatus),
        .rvfi_csr_fflags  (rvfi_csr_fflags),
        .rvfi_csr_satp    (rvfi_csr_satp)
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
