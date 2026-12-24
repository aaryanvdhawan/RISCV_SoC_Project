`timescale 1ns/1ps

// ============================================================================
// SoC_Peripherals - Chip-Wide Shared MMIO Uncore Strip (Release 2 North Bar)
// ============================================================================
// Groups all chip-wide shared peripherals behind a single flat 32-bit AXI4
// slave port so RISCV_Core_Tile contains zero duplicated chip peripherals and
// can be stamped 2x..4x cleanly in Phase 7 (replaced by SoC_Uncore in Phase 6).
//
// Address Map (PA[31] == 1'b0):
//   0x0000_0000 - 0x01FF_FFFF : BootROM_AXI (RO; writes -> DECERR 2'b11)
//   0x0200_0000 - 0x0200_FFFF : CLINT_AXI   (2-Hart global mtime/msip/mtimecmp)
//   0x0C00_0000 - 0x0CFF_FFFF : PLIC_AXI    (8-Src, 2-Hart 4-Ctx IRQ router)
//   0x1000_0000 - 0x1000_FFFF : UART_AXI    (PLIC ID 1)
//   0x1001_0000 - 0x1001_FFFF : GPIO_AXI    (PLIC ID 2)
//   0x1002_0000 - 0x1002_FFFF : Timer_AXI   (PLIC ID 3)
//   0x1003_0000 - 0x1003_FFFF : SPI_AXI     (PLIC ID 4)
//   All other addresses       : Internal DECERR (2'b11) responder
// ============================================================================
module SoC_Peripherals (
    input  logic        clk,
    input  logic        reset,

    // Flat 32-bit AXI4 Slave Port (from RISCV_Core_Tile m_mmio_axi)
    input  logic [31:0] s_mmio_araddr,
    input  logic [7:0]  s_mmio_arlen,
    input  logic        s_mmio_arvalid,
    output logic        s_mmio_arready,
    output logic [31:0] s_mmio_rdata,
    output logic        s_mmio_rlast,
    output logic        s_mmio_rvalid,
    input  logic        s_mmio_rready,
    output logic [1:0]  s_mmio_rresp,

    input  logic [31:0] s_mmio_awaddr,
    input  logic [7:0]  s_mmio_awlen,
    input  logic        s_mmio_awvalid,
    output logic        s_mmio_awready,
    input  logic [31:0] s_mmio_wdata,
    input  logic        s_mmio_wlast,
    input  logic        s_mmio_wvalid,
    output logic        s_mmio_wready,
    input  logic [3:0]  s_mmio_wstrb,
    output logic [1:0]  s_mmio_bresp,
    output logic        s_mmio_bvalid,
    input  logic        s_mmio_bready,

    // Global Interrupt & Timer Outputs (to RISCV_Core_Tile)
    output logic [1:0]  msip_irq,
    output logic [1:0]  mtip_irq,
    output logic [1:0]  meip_irq,
    output logic [1:0]  seip_irq,
    output logic [63:0] mtime_out,

    // External Peripheral I/O Pins
    output logic        uart_tx,
    input  logic        uart_rx,
    input  logic [31:0] gpio_in,
    output logic [31:0] gpio_out,
    output logic [31:0] gpio_oe,
    output logic        pwm_out,
    output logic        spi_sclk,
    output logic        spi_mosi,
    input  logic        spi_miso,
    output logic        spi_cs_n
);

    // ------------------------------------------------------------------------
    // 1. Address Decoding
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        TGT_BOOTROM = 4'd0,
        TGT_CLINT   = 4'd1,
        TGT_PLIC    = 4'd2,
        TGT_UART    = 4'd3,
        TGT_GPIO    = 4'd4,
        TGT_TIMER   = 4'd5,
        TGT_SPI     = 4'd6,
        TGT_ERR     = 4'd7
    } mmio_tgt_t;

    function automatic mmio_tgt_t decode_mmio(input logic [31:0] addr);
        if (addr[31:25] == 7'h00)       decode_mmio = TGT_BOOTROM;
        else if (addr[31:16] == 16'h0200) decode_mmio = TGT_CLINT;
        else if (addr[31:24] == 8'h0C)    decode_mmio = TGT_PLIC;
        else if (addr[31:16] == 16'h1000) decode_mmio = TGT_UART;
        else if (addr[31:16] == 16'h1001) decode_mmio = TGT_GPIO;
        else if (addr[31:16] == 16'h1002) decode_mmio = TGT_TIMER;
        else if (addr[31:16] == 16'h1003) decode_mmio = TGT_SPI;
        else                              decode_mmio = TGT_ERR;
    endfunction

    // ------------------------------------------------------------------------
    // 2. Internal Peripheral AXI4 Interfaces
    // ------------------------------------------------------------------------
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) bootrom_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) clint_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) plic_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) uart_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) gpio_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) timer_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) spi_bus();

    // Tie off unused metadata fields on peripheral buses
    assign bootrom_bus.arid    = 2'd0;
    assign bootrom_bus.arsize  = 3'b010;
    assign bootrom_bus.arburst = 2'b01;
    assign bootrom_bus.awaddr  = 32'h0;
    assign bootrom_bus.awlen   = 8'd0;
    assign bootrom_bus.awsize  = 3'b010;
    assign bootrom_bus.awburst = 2'b01;
    assign bootrom_bus.awvalid = 1'b0;
    assign bootrom_bus.wdata   = 32'h0;
    assign bootrom_bus.wstrb   = 4'h0;
    assign bootrom_bus.wlast   = 1'b0;
    assign bootrom_bus.wvalid  = 1'b0;
    assign bootrom_bus.bready  = 1'b1;

    assign clint_bus.arid    = 2'd0; assign clint_bus.arsize  = 3'b010; assign clint_bus.arburst = 2'b01;
    assign clint_bus.awsize  = 3'b010; assign clint_bus.awburst = 2'b01;
    assign plic_bus.arid     = 2'd0; assign plic_bus.arsize   = 3'b010; assign plic_bus.arburst  = 2'b01;
    assign plic_bus.awsize   = 3'b010; assign plic_bus.awburst  = 2'b01;
    assign uart_bus.arid     = 2'd0; assign uart_bus.arsize   = 3'b010; assign uart_bus.arburst  = 2'b01;
    assign uart_bus.awsize   = 3'b010; assign uart_bus.awburst  = 2'b01;
    assign gpio_bus.arid     = 2'd0; assign gpio_bus.arsize   = 3'b010; assign gpio_bus.arburst  = 2'b01;
    assign gpio_bus.awsize   = 3'b010; assign gpio_bus.awburst  = 2'b01;
    assign timer_bus.arid    = 2'd0; assign timer_bus.arsize  = 3'b010; assign timer_bus.arburst = 2'b01;
    assign timer_bus.awsize  = 3'b010; assign timer_bus.awburst = 2'b01;
    assign spi_bus.arid      = 2'd0; assign spi_bus.arsize    = 3'b010; assign spi_bus.arburst   = 2'b01;
    assign spi_bus.awsize    = 3'b010; assign spi_bus.awburst   = 2'b01;

    // ------------------------------------------------------------------------
    // 3. 1-to-7 32-bit Read Decoder + DECERR Responder
    // ------------------------------------------------------------------------
    logic      r_busy_q;
    mmio_tgt_t r_tgt_q;
    logic [7:0] err_r_len_q;
    logic [7:0] err_r_beat_q;

    mmio_tgt_t ar_tgt;
    assign ar_tgt = decode_mmio(s_mmio_araddr);

    assign bootrom_bus.araddr = s_mmio_araddr; assign bootrom_bus.arlen = s_mmio_arlen;
    assign clint_bus.araddr   = s_mmio_araddr; assign clint_bus.arlen   = s_mmio_arlen;
    assign plic_bus.araddr    = s_mmio_araddr; assign plic_bus.arlen    = s_mmio_arlen;
    assign uart_bus.araddr    = s_mmio_araddr; assign uart_bus.arlen    = s_mmio_arlen;
    assign gpio_bus.araddr    = s_mmio_araddr; assign gpio_bus.arlen    = s_mmio_arlen;
    assign timer_bus.araddr   = s_mmio_araddr; assign timer_bus.arlen   = s_mmio_arlen;
    assign spi_bus.araddr     = s_mmio_araddr; assign spi_bus.arlen     = s_mmio_arlen;

    always_comb begin
        s_mmio_arready      = 1'b0;
        bootrom_bus.arvalid = 1'b0;
        clint_bus.arvalid   = 1'b0;
        plic_bus.arvalid    = 1'b0;
        uart_bus.arvalid    = 1'b0;
        gpio_bus.arvalid    = 1'b0;
        timer_bus.arvalid   = 1'b0;
        spi_bus.arvalid     = 1'b0;

        if (!r_busy_q && s_mmio_arvalid) begin
            case (ar_tgt)
                TGT_BOOTROM: begin bootrom_bus.arvalid = 1'b1; s_mmio_arready = bootrom_bus.arready; end
                TGT_CLINT:   begin clint_bus.arvalid   = 1'b1; s_mmio_arready = clint_bus.arready;   end
                TGT_PLIC:    begin plic_bus.arvalid    = 1'b1; s_mmio_arready = plic_bus.arready;    end
                TGT_UART:    begin uart_bus.arvalid    = 1'b1; s_mmio_arready = uart_bus.arready;    end
                TGT_GPIO:    begin gpio_bus.arvalid    = 1'b1; s_mmio_arready = gpio_bus.arready;    end
                TGT_TIMER:   begin timer_bus.arvalid   = 1'b1; s_mmio_arready = timer_bus.arready;   end
                TGT_SPI:     begin spi_bus.arvalid     = 1'b1; s_mmio_arready = spi_bus.arready;     end
                default:     begin s_mmio_arready      = 1'b1; end
            endcase
        end
    end

    always_comb begin
        s_mmio_rdata       = 32'h0;
        s_mmio_rvalid      = 1'b0;
        s_mmio_rlast       = 1'b0;
        s_mmio_rresp       = 2'b00;
        bootrom_bus.rready = 1'b0;
        clint_bus.rready   = 1'b0;
        plic_bus.rready    = 1'b0;
        uart_bus.rready    = 1'b0;
        gpio_bus.rready    = 1'b0;
        timer_bus.rready   = 1'b0;
        spi_bus.rready     = 1'b0;

        if (r_busy_q) begin
            case (r_tgt_q)
                TGT_BOOTROM: begin
                    s_mmio_rdata = bootrom_bus.rdata; s_mmio_rvalid = bootrom_bus.rvalid;
                    s_mmio_rlast = bootrom_bus.rlast; s_mmio_rresp  = bootrom_bus.rresp;
                    bootrom_bus.rready = s_mmio_rready;
                end
                TGT_CLINT: begin
                    s_mmio_rdata = clint_bus.rdata; s_mmio_rvalid = clint_bus.rvalid;
                    s_mmio_rlast = clint_bus.rlast; s_mmio_rresp  = clint_bus.rresp;
                    clint_bus.rready = s_mmio_rready;
                end
                TGT_PLIC: begin
                    s_mmio_rdata = plic_bus.rdata; s_mmio_rvalid = plic_bus.rvalid;
                    s_mmio_rlast = plic_bus.rlast; s_mmio_rresp  = plic_bus.rresp;
                    plic_bus.rready = s_mmio_rready;
                end
                TGT_UART: begin
                    s_mmio_rdata = uart_bus.rdata; s_mmio_rvalid = uart_bus.rvalid;
                    s_mmio_rlast = uart_bus.rlast; s_mmio_rresp  = uart_bus.rresp;
                    uart_bus.rready = s_mmio_rready;
                end
                TGT_GPIO: begin
                    s_mmio_rdata = gpio_bus.rdata; s_mmio_rvalid = gpio_bus.rvalid;
                    s_mmio_rlast = gpio_bus.rlast; s_mmio_rresp  = gpio_bus.rresp;
                    gpio_bus.rready = s_mmio_rready;
                end
                TGT_TIMER: begin
                    s_mmio_rdata = timer_bus.rdata; s_mmio_rvalid = timer_bus.rvalid;
                    s_mmio_rlast = timer_bus.rlast; s_mmio_rresp  = timer_bus.rresp;
                    timer_bus.rready = s_mmio_rready;
                end
                TGT_SPI: begin
                    s_mmio_rdata = spi_bus.rdata; s_mmio_rvalid = spi_bus.rvalid;
                    s_mmio_rlast = spi_bus.rlast; s_mmio_rresp  = spi_bus.rresp;
                    spi_bus.rready = s_mmio_rready;
                end
                default: begin
                    s_mmio_rdata  = 32'h0;
                    s_mmio_rvalid = 1'b1;
                    s_mmio_rlast  = (err_r_beat_q == err_r_len_q);
                    s_mmio_rresp  = 2'b11; // DECERR
                end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // 4. 1-to-6 32-bit Write Decoder + BootROM/Unmapped DECERR Responder
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { W_IDLE, W_DATA, W_RESP } w_state_t;
    w_state_t  w_state_q;
    mmio_tgt_t w_tgt_q;

    mmio_tgt_t aw_tgt_raw, aw_tgt;
    assign aw_tgt_raw = decode_mmio(s_mmio_awaddr);
    assign aw_tgt     = (aw_tgt_raw == TGT_BOOTROM) ? TGT_ERR : aw_tgt_raw;

    assign clint_bus.awaddr = s_mmio_awaddr; assign clint_bus.awlen = s_mmio_awlen;
    assign plic_bus.awaddr  = s_mmio_awaddr; assign plic_bus.awlen  = s_mmio_awlen;
    assign uart_bus.awaddr  = s_mmio_awaddr; assign uart_bus.awlen  = s_mmio_awlen;
    assign gpio_bus.awaddr  = s_mmio_awaddr; assign gpio_bus.awlen  = s_mmio_awlen;
    assign timer_bus.awaddr = s_mmio_awaddr; assign timer_bus.awlen = s_mmio_awlen;
    assign spi_bus.awaddr   = s_mmio_awaddr; assign spi_bus.awlen   = s_mmio_awlen;

    assign clint_bus.wdata = s_mmio_wdata; assign clint_bus.wstrb = s_mmio_wstrb; assign clint_bus.wlast = s_mmio_wlast;
    assign plic_bus.wdata  = s_mmio_wdata; assign plic_bus.wstrb  = s_mmio_wstrb; assign plic_bus.wlast  = s_mmio_wlast;
    assign uart_bus.wdata  = s_mmio_wdata; assign uart_bus.wstrb  = s_mmio_wstrb; assign uart_bus.wlast  = s_mmio_wlast;
    assign gpio_bus.wdata  = s_mmio_wdata; assign gpio_bus.wstrb  = s_mmio_wstrb; assign gpio_bus.wlast  = s_mmio_wlast;
    assign timer_bus.wdata = s_mmio_wdata; assign timer_bus.wstrb = s_mmio_wstrb; assign timer_bus.wlast = s_mmio_wlast;
    assign spi_bus.wdata   = s_mmio_wdata; assign spi_bus.wstrb   = s_mmio_wstrb; assign spi_bus.wlast   = s_mmio_wlast;

    always_comb begin
        s_mmio_awready    = 1'b0;
        clint_bus.awvalid = 1'b0;
        plic_bus.awvalid  = 1'b0;
        uart_bus.awvalid  = 1'b0;
        gpio_bus.awvalid  = 1'b0;
        timer_bus.awvalid = 1'b0;
        spi_bus.awvalid   = 1'b0;

        if ((w_state_q == W_IDLE) && s_mmio_awvalid) begin
            case (aw_tgt)
                TGT_CLINT: begin clint_bus.awvalid = 1'b1; s_mmio_awready = clint_bus.awready; end
                TGT_PLIC:  begin plic_bus.awvalid  = 1'b1; s_mmio_awready = plic_bus.awready;  end
                TGT_UART:  begin uart_bus.awvalid  = 1'b1; s_mmio_awready = uart_bus.awready;  end
                TGT_GPIO:  begin gpio_bus.awvalid  = 1'b1; s_mmio_awready = gpio_bus.awready;  end
                TGT_TIMER: begin timer_bus.awvalid = 1'b1; s_mmio_awready = timer_bus.awready; end
                TGT_SPI:   begin spi_bus.awvalid   = 1'b1; s_mmio_awready = spi_bus.awready;   end
                default:   begin s_mmio_awready    = 1'b1; end
            endcase
        end
    end

    always_comb begin
        s_mmio_wready    = 1'b0;
        clint_bus.wvalid = 1'b0;
        plic_bus.wvalid  = 1'b0;
        uart_bus.wvalid  = 1'b0;
        gpio_bus.wvalid  = 1'b0;
        timer_bus.wvalid = 1'b0;
        spi_bus.wvalid   = 1'b0;

        if ((w_state_q == W_DATA) && s_mmio_wvalid) begin
            case (w_tgt_q)
                TGT_CLINT: begin clint_bus.wvalid = 1'b1; s_mmio_wready = clint_bus.wready; end
                TGT_PLIC:  begin plic_bus.wvalid  = 1'b1; s_mmio_wready = plic_bus.wready;  end
                TGT_UART:  begin uart_bus.wvalid  = 1'b1; s_mmio_wready = uart_bus.wready;  end
                TGT_GPIO:  begin gpio_bus.wvalid  = 1'b1; s_mmio_wready = gpio_bus.wready;  end
                TGT_TIMER: begin timer_bus.wvalid = 1'b1; s_mmio_wready = timer_bus.wready; end
                TGT_SPI:   begin spi_bus.wvalid   = 1'b1; s_mmio_wready = spi_bus.wready;   end
                default:   begin s_mmio_wready    = 1'b1; end
            endcase
        end
    end

    always_comb begin
        s_mmio_bvalid    = 1'b0;
        s_mmio_bresp     = 2'b00;
        clint_bus.bready = 1'b0;
        plic_bus.bready  = 1'b0;
        uart_bus.bready  = 1'b0;
        gpio_bus.bready  = 1'b0;
        timer_bus.bready = 1'b0;
        spi_bus.bready   = 1'b0;

        if (w_state_q == W_RESP) begin
            case (w_tgt_q)
                TGT_CLINT: begin s_mmio_bvalid = clint_bus.bvalid; s_mmio_bresp = clint_bus.bresp; clint_bus.bready = s_mmio_bready; end
                TGT_PLIC:  begin s_mmio_bvalid = plic_bus.bvalid;  s_mmio_bresp = plic_bus.bresp;  plic_bus.bready  = s_mmio_bready; end
                TGT_UART:  begin s_mmio_bvalid = uart_bus.bvalid;  s_mmio_bresp = uart_bus.bresp;  uart_bus.bready  = s_mmio_bready; end
                TGT_GPIO:  begin s_mmio_bvalid = gpio_bus.bvalid;  s_mmio_bresp = gpio_bus.bresp;  gpio_bus.bready  = s_mmio_bready; end
                TGT_TIMER: begin s_mmio_bvalid = timer_bus.bvalid; s_mmio_bresp = timer_bus.bresp; timer_bus.bready = s_mmio_bready; end
                TGT_SPI:   begin s_mmio_bvalid = spi_bus.bvalid;   s_mmio_bresp = spi_bus.bresp;   spi_bus.bready   = s_mmio_bready; end
                default:   begin s_mmio_bvalid = 1'b1;             s_mmio_bresp = 2'b11;           end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // 5. Sequential State Tracking (Synchronous Active-High Reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            r_busy_q     <= 1'b0;
            r_tgt_q      <= TGT_ERR;
            err_r_len_q  <= 8'd0;
            err_r_beat_q <= 8'd0;
            w_state_q    <= W_IDLE;
            w_tgt_q      <= TGT_ERR;
        end else begin
            if (!r_busy_q && s_mmio_arvalid && s_mmio_arready) begin
                r_busy_q     <= 1'b1;
                r_tgt_q      <= ar_tgt;
                err_r_len_q  <= s_mmio_arlen;
                err_r_beat_q <= 8'd0;
            end else if (r_busy_q && s_mmio_rvalid && s_mmio_rready) begin
                if (r_tgt_q == TGT_ERR) begin
                    err_r_beat_q <= err_r_beat_q + 8'd1;
                end
                if (s_mmio_rlast) begin
                    r_busy_q <= 1'b0;
                end
            end

            case (w_state_q)
                W_IDLE: begin
                    if (s_mmio_awvalid && s_mmio_awready) begin
                        w_tgt_q   <= aw_tgt;
                        w_state_q <= W_DATA;
                    end
                end
                W_DATA: begin
                    if (s_mmio_wvalid && s_mmio_wready && s_mmio_wlast) begin
                        w_state_q <= W_RESP;
                    end
                end
                W_RESP: begin
                    if (s_mmio_bvalid && s_mmio_bready) begin
                        w_state_q <= W_IDLE;
                    end
                end
                default: w_state_q <= W_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // 6. Chip-Wide Shared Peripherals
    // ------------------------------------------------------------------------
    logic       uart_irq, gpio_irq, timer_irq, spi_irq;
    logic [7:0] plic_irq_src;
    assign plic_irq_src = {4'b0000, spi_irq, timer_irq, gpio_irq, uart_irq};

    BootROM_AXI u_boot_rom (
        .clk   (clk),
        .reset (reset),
        .bus   (bootrom_bus.slave)
    );

    CLINT_AXI #(
        .NUM_HARTS (2)
    ) u_clint (
        .clk       (clk),
        .reset     (reset),
        .bus       (clint_bus.slave),
        .msip_irq  (msip_irq),
        .mtip_irq  (mtip_irq),
        .mtime_out (mtime_out)
    );

    PLIC_AXI #(
        .NUM_SOURCES (8),
        .NUM_HARTS   (2)
    ) u_plic (
        .clk      (clk),
        .reset    (reset),
        .bus      (plic_bus.slave),
        .irq_src  (plic_irq_src),
        .meip_irq (meip_irq),
        .seip_irq (seip_irq)
    );

    UART_AXI u_uart (
        .clk      (clk),
        .reset    (reset),
        .bus      (uart_bus.slave),
        .uart_tx  (uart_tx),
        .uart_rx  (uart_rx),
        .uart_irq (uart_irq)
    );

    GPIO_AXI u_gpio (
        .clk      (clk),
        .reset    (reset),
        .bus      (gpio_bus.slave),
        .gpio_in  (gpio_in),
        .gpio_out (gpio_out),
        .gpio_oe  (gpio_oe),
        .gpio_irq (gpio_irq)
    );

    Timer_AXI u_timer (
        .clk       (clk),
        .reset     (reset),
        .bus       (timer_bus.slave),
        .pwm_out   (pwm_out),
        .timer_irq (timer_irq)
    );

    SPI_AXI u_spi (
        .clk      (clk),
        .reset    (reset),
        .bus      (spi_bus.slave),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_cs_n (spi_cs_n),
        .spi_irq  (spi_irq)
    );

endmodule
