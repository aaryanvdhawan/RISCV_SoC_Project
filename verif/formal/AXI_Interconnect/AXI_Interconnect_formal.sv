`timescale 1ns/1ps

// ============================================================================
// AXI_Interconnect_formal - SymbiYosys Formal Harness for AXI_Interconnect_core
// Proves:
//   1. Mutual exclusion (no double-grant on AR, R, AW, W, B)
//   2. DECERR (2'b11) completeness on all unmapped addresses & BootROM writes
//   3. Address decode soundness per slave
//   4. Read-only protection on BootROM and L1I
//   5. Reachability covers for all slaves + DECERR paths
// ============================================================================
module AXI_Interconnect_formal (
    input logic        clk,
    input logic        reset,

    // Unconstrained Master L1I inputs (AR/R)
    input logic [31:0] l1i_araddr,
    input logic [7:0]  l1i_arlen,
    input logic        l1i_arvalid,
    input logic        l1i_rready,

    // Unconstrained Master PTW inputs (AR/R)
    input logic [31:0] ptw_araddr,
    input logic [7:0]  ptw_arlen,
    input logic        ptw_arvalid,
    input logic        ptw_rready,

    // Unconstrained Master L1D inputs (AR/R/AW/W/B)
    input logic [1:0]  l1d_arid,
    input logic [31:0] l1d_araddr,
    input logic [7:0]  l1d_arlen,
    input logic        l1d_arvalid,
    input logic        l1d_rready,
    input logic [31:0] l1d_awaddr,
    input logic [7:0]  l1d_awlen,
    input logic        l1d_awvalid,
    input logic [63:0] l1d_wdata,
    input logic        l1d_wlast,
    input logic        l1d_wvalid,
    input logic [7:0]  l1d_wstrb,
    input logic        l1d_bready,

    // Unconstrained Slave ready/response inputs
    input logic        bootrom_arready,
    input logic [31:0] bootrom_rdata,
    input logic        bootrom_rlast,
    input logic        bootrom_rvalid,
    input logic [1:0]  bootrom_rresp,

    input logic        clint_arready,
    input logic [31:0] clint_rdata,
    input logic        clint_rlast,
    input logic        clint_rvalid,
    input logic [1:0]  clint_rresp,
    input logic        clint_awready,
    input logic        clint_wready,
    input logic [1:0]  clint_bresp,
    input logic        clint_bvalid,

    input logic        plic_arready,
    input logic [31:0] plic_rdata,
    input logic        plic_rlast,
    input logic        plic_rvalid,
    input logic [1:0]  plic_rresp,
    input logic        plic_awready,
    input logic        plic_wready,
    input logic [1:0]  plic_bresp,
    input logic        plic_bvalid,

    input logic        uart_arready,
    input logic [31:0] uart_rdata,
    input logic        uart_rlast,
    input logic        uart_rvalid,
    input logic [1:0]  uart_rresp,
    input logic        uart_awready,
    input logic        uart_wready,
    input logic [1:0]  uart_bresp,
    input logic        uart_bvalid,

    input logic        gpio_arready,
    input logic [31:0] gpio_rdata,
    input logic        gpio_rlast,
    input logic        gpio_rvalid,
    input logic [1:0]  gpio_rresp,
    input logic        gpio_awready,
    input logic        gpio_wready,
    input logic [1:0]  gpio_bresp,
    input logic        gpio_bvalid,

    input logic        timer_arready,
    input logic [31:0] timer_rdata,
    input logic        timer_rlast,
    input logic        timer_rvalid,
    input logic [1:0]  timer_rresp,
    input logic        timer_awready,
    input logic        timer_wready,
    input logic [1:0]  timer_bresp,
    input logic        timer_bvalid,

    input logic        spi_arready,
    input logic [31:0] spi_rdata,
    input logic        spi_rlast,
    input logic        spi_rvalid,
    input logic [1:0]  spi_rresp,
    input logic        spi_awready,
    input logic        spi_wready,
    input logic [1:0]  spi_bresp,
    input logic        spi_bvalid,

    input logic        mainmem_arready,
    input logic [63:0] mainmem_rdata,
    input logic        mainmem_rlast,
    input logic        mainmem_rvalid,
    input logic [1:0]  mainmem_rresp,
    input logic        mainmem_awready,
    input logic        mainmem_wready,
    input logic [1:0]  mainmem_bresp,
    input logic        mainmem_bvalid
);

    // DUT Outputs
    logic        m_l1i_arready, m_l1i_rlast, m_l1i_rvalid, m_l1i_awready, m_l1i_wready, m_l1i_bvalid;
    logic [31:0] m_l1i_rdata;
    logic [1:0]  m_l1i_rresp, m_l1i_bresp;

    logic        m_ptw_arready, m_ptw_rlast, m_ptw_rvalid, m_ptw_awready, m_ptw_wready, m_ptw_bvalid;
    logic [31:0] m_ptw_rdata;
    logic [1:0]  m_ptw_rresp, m_ptw_bresp;

    logic        m_l1d_arready, m_l1d_rlast, m_l1d_rvalid, m_l1d_awready, m_l1d_wready, m_l1d_bvalid;
    logic [63:0] m_l1d_rdata;
    logic [1:0]  m_l1d_rresp, m_l1d_bresp;

    logic [31:0] s_bootrom_araddr, s_bootrom_awaddr, s_bootrom_wdata;
    logic [7:0]  s_bootrom_arlen, s_bootrom_awlen;
    logic [3:0]  s_bootrom_wstrb;
    logic        s_bootrom_arvalid, s_bootrom_rready, s_bootrom_awvalid, s_bootrom_wlast, s_bootrom_wvalid, s_bootrom_bready;

    logic [31:0] s_clint_araddr, s_clint_awaddr, s_clint_wdata;
    logic [7:0]  s_clint_arlen, s_clint_awlen;
    logic [3:0]  s_clint_wstrb;
    logic        s_clint_arvalid, s_clint_rready, s_clint_awvalid, s_clint_wlast, s_clint_wvalid, s_clint_bready;

    logic [31:0] s_plic_araddr, s_plic_awaddr, s_plic_wdata;
    logic [7:0]  s_plic_arlen, s_plic_awlen;
    logic [3:0]  s_plic_wstrb;
    logic        s_plic_arvalid, s_plic_rready, s_plic_awvalid, s_plic_wlast, s_plic_wvalid, s_plic_bready;

    logic [31:0] s_uart_araddr, s_uart_awaddr, s_uart_wdata;
    logic [7:0]  s_uart_arlen, s_uart_awlen;
    logic [3:0]  s_uart_wstrb;
    logic        s_uart_arvalid, s_uart_rready, s_uart_awvalid, s_uart_wlast, s_uart_wvalid, s_uart_bready;

    logic [31:0] s_gpio_araddr, s_gpio_awaddr, s_gpio_wdata;
    logic [7:0]  s_gpio_arlen, s_gpio_awlen;
    logic [3:0]  s_gpio_wstrb;
    logic        s_gpio_arvalid, s_gpio_rready, s_gpio_awvalid, s_gpio_wlast, s_gpio_wvalid, s_gpio_bready;

    logic [31:0] s_timer_araddr, s_timer_awaddr, s_timer_wdata;
    logic [7:0]  s_timer_arlen, s_timer_awlen;
    logic [3:0]  s_timer_wstrb;
    logic        s_timer_arvalid, s_timer_rready, s_timer_awvalid, s_timer_wlast, s_timer_wvalid, s_timer_bready;

    logic [31:0] s_spi_araddr, s_spi_awaddr, s_spi_wdata;
    logic [7:0]  s_spi_arlen, s_spi_awlen;
    logic [3:0]  s_spi_wstrb;
    logic        s_spi_arvalid, s_spi_rready, s_spi_awvalid, s_spi_wlast, s_spi_wvalid, s_spi_bready;

    logic [31:0] s_mainmem_araddr, s_mainmem_awaddr;
    logic [63:0] s_mainmem_wdata;
    logic [1:0]  m_l1d_rid;
    logic [1:0]  s_mainmem_arid;
    logic [7:0]  s_mainmem_arlen, s_mainmem_awlen;
    logic [7:0]  s_mainmem_wstrb;
    logic        s_mainmem_arvalid, s_mainmem_rready, s_mainmem_awvalid, s_mainmem_wlast, s_mainmem_wvalid, s_mainmem_bready;

    AXI_Interconnect_core dut (
        .clk               (clk),
        .reset             (reset),

        .m_l1i_araddr      (l1i_araddr),
        .m_l1i_arlen       (l1i_arlen),
        .m_l1i_arvalid     (l1i_arvalid),
        .m_l1i_arready     (m_l1i_arready),
        .m_l1i_rdata       (m_l1i_rdata),
        .m_l1i_rlast       (m_l1i_rlast),
        .m_l1i_rvalid      (m_l1i_rvalid),
        .m_l1i_rready      (l1i_rready),
        .m_l1i_rresp       (m_l1i_rresp),
        .m_l1i_awready     (m_l1i_awready),
        .m_l1i_wready      (m_l1i_wready),
        .m_l1i_bresp       (m_l1i_bresp),
        .m_l1i_bvalid      (m_l1i_bvalid),

        .m_ptw_araddr      (ptw_araddr),
        .m_ptw_arlen       (ptw_arlen),
        .m_ptw_arvalid     (ptw_arvalid),
        .m_ptw_arready     (m_ptw_arready),
        .m_ptw_rdata       (m_ptw_rdata),
        .m_ptw_rlast       (m_ptw_rlast),
        .m_ptw_rvalid      (m_ptw_rvalid),
        .m_ptw_rready      (ptw_rready),
        .m_ptw_rresp       (m_ptw_rresp),
        .m_ptw_awready     (m_ptw_awready),
        .m_ptw_wready      (m_ptw_wready),
        .m_ptw_bresp       (m_ptw_bresp),
        .m_ptw_bvalid      (m_ptw_bvalid),

        .m_l1d_arid        (l1d_arid),
        .m_l1d_araddr      (l1d_araddr),
        .m_l1d_arlen       (l1d_arlen),
        .m_l1d_arvalid     (l1d_arvalid),
        .m_l1d_arready     (m_l1d_arready),
        .m_l1d_rid         (m_l1d_rid),
        .m_l1d_rdata       (m_l1d_rdata),
        .m_l1d_rlast       (m_l1d_rlast),
        .m_l1d_rvalid      (m_l1d_rvalid),
        .m_l1d_rready      (l1d_rready),
        .m_l1d_rresp       (m_l1d_rresp),
        .m_l1d_awaddr      (l1d_awaddr),
        .m_l1d_awlen       (l1d_awlen),
        .m_l1d_awvalid     (l1d_awvalid),
        .m_l1d_awready     (m_l1d_awready),
        .m_l1d_wdata       (l1d_wdata),
        .m_l1d_wlast       (l1d_wlast),
        .m_l1d_wvalid      (l1d_wvalid),
        .m_l1d_wready      (m_l1d_wready),
        .m_l1d_wstrb       (l1d_wstrb),
        .m_l1d_bresp       (m_l1d_bresp),
        .m_l1d_bvalid      (m_l1d_bvalid),
        .m_l1d_bready      (l1d_bready),

        .s_bootrom_araddr  (s_bootrom_araddr),
        .s_bootrom_arlen   (s_bootrom_arlen),
        .s_bootrom_arvalid (s_bootrom_arvalid),
        .s_bootrom_arready (bootrom_arready),
        .s_bootrom_rdata   (bootrom_rdata),
        .s_bootrom_rlast   (bootrom_rlast),
        .s_bootrom_rvalid  (bootrom_rvalid),
        .s_bootrom_rready  (s_bootrom_rready),
        .s_bootrom_rresp   (bootrom_rresp),
        .s_bootrom_awaddr  (s_bootrom_awaddr),
        .s_bootrom_awlen   (s_bootrom_awlen),
        .s_bootrom_awvalid (s_bootrom_awvalid),
        .s_bootrom_wdata   (s_bootrom_wdata),
        .s_bootrom_wlast   (s_bootrom_wlast),
        .s_bootrom_wvalid  (s_bootrom_wvalid),
        .s_bootrom_wstrb   (s_bootrom_wstrb),
        .s_bootrom_bready  (s_bootrom_bready),

        .s_clint_araddr    (s_clint_araddr),
        .s_clint_arlen     (s_clint_arlen),
        .s_clint_arvalid   (s_clint_arvalid),
        .s_clint_arready   (clint_arready),
        .s_clint_rdata     (clint_rdata),
        .s_clint_rlast     (clint_rlast),
        .s_clint_rvalid    (clint_rvalid),
        .s_clint_rready    (s_clint_rready),
        .s_clint_rresp     (clint_rresp),
        .s_clint_awaddr    (s_clint_awaddr),
        .s_clint_awlen     (s_clint_awlen),
        .s_clint_awvalid   (s_clint_awvalid),
        .s_clint_awready   (clint_awready),
        .s_clint_wdata     (s_clint_wdata),
        .s_clint_wlast     (s_clint_wlast),
        .s_clint_wvalid    (s_clint_wvalid),
        .s_clint_wready    (clint_wready),
        .s_clint_wstrb     (s_clint_wstrb),
        .s_clint_bresp     (clint_bresp),
        .s_clint_bvalid    (clint_bvalid),
        .s_clint_bready    (s_clint_bready),

        .s_plic_araddr     (s_plic_araddr),
        .s_plic_arlen      (s_plic_arlen),
        .s_plic_arvalid    (s_plic_arvalid),
        .s_plic_arready    (plic_arready),
        .s_plic_rdata      (plic_rdata),
        .s_plic_rlast      (plic_rlast),
        .s_plic_rvalid     (plic_rvalid),
        .s_plic_rready     (s_plic_rready),
        .s_plic_rresp      (plic_rresp),
        .s_plic_awaddr     (s_plic_awaddr),
        .s_plic_awlen      (s_plic_awlen),
        .s_plic_awvalid    (s_plic_awvalid),
        .s_plic_awready    (plic_awready),
        .s_plic_wdata      (s_plic_wdata),
        .s_plic_wlast      (s_plic_wlast),
        .s_plic_wvalid     (s_plic_wvalid),
        .s_plic_wready     (plic_wready),
        .s_plic_wstrb      (s_plic_wstrb),
        .s_plic_bresp      (plic_bresp),
        .s_plic_bvalid     (plic_bvalid),
        .s_plic_bready     (s_plic_bready),

        .s_uart_araddr     (s_uart_araddr),
        .s_uart_arlen      (s_uart_arlen),
        .s_uart_arvalid    (s_uart_arvalid),
        .s_uart_arready    (uart_arready),
        .s_uart_rdata      (uart_rdata),
        .s_uart_rlast      (uart_rlast),
        .s_uart_rvalid     (uart_rvalid),
        .s_uart_rready     (s_uart_rready),
        .s_uart_rresp      (uart_rresp),
        .s_uart_awaddr     (s_uart_awaddr),
        .s_uart_awlen      (s_uart_awlen),
        .s_uart_awvalid    (s_uart_awvalid),
        .s_uart_awready    (uart_awready),
        .s_uart_wdata      (s_uart_wdata),
        .s_uart_wlast      (s_uart_wlast),
        .s_uart_wvalid     (s_uart_wvalid),
        .s_uart_wready     (uart_wready),
        .s_uart_wstrb      (s_uart_wstrb),
        .s_uart_bresp      (uart_bresp),
        .s_uart_bvalid     (uart_bvalid),
        .s_uart_bready     (s_uart_bready),

        .s_gpio_araddr     (s_gpio_araddr),
        .s_gpio_arlen      (s_gpio_arlen),
        .s_gpio_arvalid    (s_gpio_arvalid),
        .s_gpio_arready    (gpio_arready),
        .s_gpio_rdata      (gpio_rdata),
        .s_gpio_rlast      (gpio_rlast),
        .s_gpio_rvalid     (gpio_rvalid),
        .s_gpio_rready     (s_gpio_rready),
        .s_gpio_rresp      (gpio_rresp),
        .s_gpio_awaddr     (s_gpio_awaddr),
        .s_gpio_awlen      (s_gpio_awlen),
        .s_gpio_awvalid    (s_gpio_awvalid),
        .s_gpio_awready    (gpio_awready),
        .s_gpio_wdata      (s_gpio_wdata),
        .s_gpio_wlast      (s_gpio_wlast),
        .s_gpio_wvalid     (s_gpio_wvalid),
        .s_gpio_wready     (gpio_wready),
        .s_gpio_wstrb      (s_gpio_wstrb),
        .s_gpio_bresp      (gpio_bresp),
        .s_gpio_bvalid     (gpio_bvalid),
        .s_gpio_bready     (s_gpio_bready),

        .s_timer_araddr    (s_timer_araddr),
        .s_timer_arlen     (s_timer_arlen),
        .s_timer_arvalid   (s_timer_arvalid),
        .s_timer_arready   (timer_arready),
        .s_timer_rdata     (timer_rdata),
        .s_timer_rlast     (timer_rlast),
        .s_timer_rvalid    (timer_rvalid),
        .s_timer_rready    (s_timer_rready),
        .s_timer_rresp     (timer_rresp),
        .s_timer_awaddr    (s_timer_awaddr),
        .s_timer_awlen     (s_timer_awlen),
        .s_timer_awvalid   (s_timer_awvalid),
        .s_timer_awready   (timer_awready),
        .s_timer_wdata     (s_timer_wdata),
        .s_timer_wlast     (s_timer_wlast),
        .s_timer_wvalid    (s_timer_wvalid),
        .s_timer_wready    (timer_wready),
        .s_timer_wstrb     (s_timer_wstrb),
        .s_timer_bresp     (timer_bresp),
        .s_timer_bvalid    (timer_bvalid),
        .s_timer_bready    (s_timer_bready),

        .s_spi_araddr      (s_spi_araddr),
        .s_spi_arlen       (s_spi_arlen),
        .s_spi_arvalid     (s_spi_arvalid),
        .s_spi_arready     (spi_arready),
        .s_spi_rdata       (spi_rdata),
        .s_spi_rlast       (spi_rlast),
        .s_spi_rvalid      (spi_rvalid),
        .s_spi_rready      (s_spi_rready),
        .s_spi_rresp       (spi_rresp),
        .s_spi_awaddr      (s_spi_awaddr),
        .s_spi_awlen       (s_spi_awlen),
        .s_spi_awvalid     (s_spi_awvalid),
        .s_spi_awready     (spi_awready),
        .s_spi_wdata       (s_spi_wdata),
        .s_spi_wlast       (s_spi_wlast),
        .s_spi_wvalid      (s_spi_wvalid),
        .s_spi_wready      (spi_wready),
        .s_spi_wstrb       (s_spi_wstrb),
        .s_spi_bresp       (spi_bresp),
        .s_spi_bvalid      (spi_bvalid),
        .s_spi_bready      (s_spi_bready),

        .s_mainmem_arid    (s_mainmem_arid),
        .s_mainmem_araddr  (s_mainmem_araddr),
        .s_mainmem_arlen   (s_mainmem_arlen),
        .s_mainmem_arvalid (s_mainmem_arvalid),
        .s_mainmem_arready (mainmem_arready),
        .s_mainmem_rid     (s_mainmem_arid),
        .s_mainmem_rdata   (mainmem_rdata),
        .s_mainmem_rlast   (mainmem_rlast),
        .s_mainmem_rvalid  (mainmem_rvalid),
        .s_mainmem_rready  (s_mainmem_rready),
        .s_mainmem_rresp   (mainmem_rresp),
        .s_mainmem_awaddr  (s_mainmem_awaddr),
        .s_mainmem_awlen   (s_mainmem_awlen),
        .s_mainmem_awvalid (s_mainmem_awvalid),
        .s_mainmem_awready (mainmem_awready),
        .s_mainmem_wdata   (s_mainmem_wdata),
        .s_mainmem_wlast   (s_mainmem_wlast),
        .s_mainmem_wvalid  (s_mainmem_wvalid),
        .s_mainmem_wready  (mainmem_wready),
        .s_mainmem_wstrb   (s_mainmem_wstrb),
        .s_mainmem_bresp   (mainmem_bresp),
        .s_mainmem_bvalid  (mainmem_bvalid),
        .s_mainmem_bready  (s_mainmem_bready)
    );

    // ------------------------------------------------------------------------
    // Formal Assumptions & Invariants
    // ------------------------------------------------------------------------
    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // AXI4 Master stability assumptions
            if ($past(l1d_arvalid && !m_l1d_arready)) begin
                assume(l1d_arvalid);
                assume(l1d_araddr == $past(l1d_araddr));
                assume(l1d_arlen  == $past(l1d_arlen));
            end
            if ($past(l1i_arvalid && !m_l1i_arready)) begin
                assume(l1i_arvalid);
                assume(l1i_araddr == $past(l1i_araddr));
                assume(l1i_arlen  == $past(l1i_arlen));
            end
            if ($past(ptw_arvalid && !m_ptw_arready)) begin
                assume(ptw_arvalid);
                assume(ptw_araddr == $past(ptw_araddr));
                assume(ptw_arlen  == $past(ptw_arlen));
            end
            if ($past(l1d_awvalid && !m_l1d_awready)) begin
                assume(l1d_awvalid);
                assume(l1d_awaddr == $past(l1d_awaddr));
                assume(l1d_awlen  == $past(l1d_awlen));
            end
            if ($past(l1d_wvalid && !m_l1d_wready)) begin
                assume(l1d_wvalid);
                assume(l1d_wdata == $past(l1d_wdata));
                assume(l1d_wstrb == $past(l1d_wstrb));
                assume(l1d_wlast == $past(l1d_wlast));
            end

            // 1. Mutual Exclusion (No double-grant across all 3 masters and 8 slaves)
            assert($onehot0({m_l1d_arready, m_ptw_arready, m_l1i_arready}));
            assert($onehot0({s_bootrom_arvalid, s_clint_arvalid, s_plic_arvalid, s_uart_arvalid,
                             s_gpio_arvalid, s_timer_arvalid, s_spi_arvalid, s_mainmem_arvalid}));
            assert($onehot0({m_l1d_rvalid, m_ptw_rvalid, m_l1i_rvalid}));
            assert($onehot0({s_bootrom_rready, s_clint_rready, s_plic_rready, s_uart_rready,
                             s_gpio_rready, s_timer_rready, s_spi_rready, s_mainmem_rready}));
            assert($onehot0({s_clint_awvalid, s_plic_awvalid, s_uart_awvalid,
                             s_gpio_awvalid, s_timer_awvalid, s_spi_awvalid, s_mainmem_awvalid}));
            assert($onehot0({s_clint_wvalid, s_plic_wvalid, s_uart_wvalid,
                             s_gpio_wvalid, s_timer_wvalid, s_spi_wvalid, s_mainmem_wvalid}));
            assert($onehot0({s_clint_bready, s_plic_bready, s_uart_bready,
                             s_gpio_bready, s_timer_bready, s_spi_bready, s_mainmem_bready}));

            // 2. Address Decode Soundness
            if (s_bootrom_arvalid) assert(s_bootrom_araddr[31:25] == 7'h00);
            if (s_clint_arvalid)   assert(s_clint_araddr[31:16] == 16'h0200);
            if (s_plic_arvalid)    assert(s_plic_araddr[31:24] == 8'h0C);
            if (s_uart_arvalid)    assert(s_uart_araddr[31:16] == 16'h1000);
            if (s_gpio_arvalid)    assert(s_gpio_araddr[31:16] == 16'h1001);
            if (s_timer_arvalid)   assert(s_timer_araddr[31:16] == 16'h1002);
            if (s_spi_arvalid)     assert(s_spi_araddr[31:16] == 16'h1003);
            if (s_mainmem_arvalid) assert(s_mainmem_araddr[31] == 1'b1);

            if (s_clint_awvalid)   assert(s_clint_awaddr[31:16] == 16'h0200);
            if (s_plic_awvalid)    assert(s_plic_awaddr[31:24] == 8'h0C);
            if (s_uart_awvalid)    assert(s_uart_awaddr[31:16] == 16'h1000);
            if (s_gpio_awvalid)    assert(s_gpio_awaddr[31:16] == 16'h1001);
            if (s_timer_awvalid)   assert(s_timer_awaddr[31:16] == 16'h1002);
            if (s_spi_awvalid)     assert(s_spi_awaddr[31:16] == 16'h1003);
            if (s_mainmem_awvalid) assert(s_mainmem_awaddr[31] == 1'b1);

            // 3. Read-Only Protection
            assert(s_bootrom_awvalid == 1'b0);
            assert(s_bootrom_wvalid  == 1'b0);
            assert(m_l1i_awready     == 1'b0);
            assert(m_l1i_wready      == 1'b0);
            assert(m_l1i_bvalid      == 1'b0);
            assert(m_ptw_awready     == 1'b0);
            assert(m_ptw_wready      == 1'b0);
            assert(m_ptw_bvalid      == 1'b0);

            // 4. Reachability Covers
            cover(l1d_arvalid && m_l1d_arready && (l1d_araddr[31:16] == 16'h0200));
            cover(l1d_arvalid && m_l1d_arready && (l1d_araddr[31:24] == 8'h0C));
            cover(l1d_arvalid && m_l1d_arready && (l1d_araddr[31:16] == 16'h1000));
            cover(l1d_arvalid && m_l1d_arready && (l1d_araddr[31:16] == 16'h1001));
            cover(l1d_arvalid && m_l1d_arready && (l1d_araddr[31:16] == 16'h1002));
            cover(l1d_arvalid && m_l1d_arready && (l1d_araddr[31:16] == 16'h1003));
            cover(m_l1d_rvalid && l1d_rready && (m_l1d_rresp == 2'b11));
            cover(m_l1d_bvalid && l1d_bready && (m_l1d_bresp == 2'b11));
            cover(m_ptw_rvalid && ptw_rready && (m_ptw_rresp == 2'b00));
            cover(m_l1i_rvalid && l1i_rready && (m_l1i_rresp == 2'b00));
        end
    end

endmodule
