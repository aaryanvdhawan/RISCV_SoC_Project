`timescale 1ns/1ps

// ============================================================================
// AXI_Interconnect_core - Flat-Port 2-Master x 8-Slave AXI4 Crossbar
// Address Map:
//   0x0000_0000 - 0x01FF_FFFF : s_bootrom (RO)
//   0x0200_0000 - 0x0200_FFFF : s_clint   (RW, Uncacheable MMIO)
//   0x0C00_0000 - 0x0CFF_FFFF : s_plic    (RW, Uncacheable MMIO)
//   0x1000_0000 - 0x1000_FFFF : s_uart    (RW, Uncacheable MMIO)
//   0x1001_0000 - 0x1001_FFFF : s_gpio    (RW, Uncacheable MMIO)
//   0x1002_0000 - 0x1002_FFFF : s_timer   (RW, Uncacheable MMIO)
//   0x1003_0000 - 0x1003_FFFF : s_spi     (RW, Uncacheable MMIO)
//   0x8000_0000 - 0xFFFF_FFFF : s_mainmem (RW, Cacheable Main Memory)
//   All other addresses       : Internal Error Responder (DECERR = 2'b11)
// ============================================================================
module AXI_Interconnect_core (
    input  logic        clk,
    input  logic        reset,

    // Master: L1I (32-bit, Read-Only)
    input  logic [31:0] m_l1i_araddr,
    input  logic [7:0]  m_l1i_arlen,
    input  logic        m_l1i_arvalid,
    output logic        m_l1i_arready,
    output logic [31:0] m_l1i_rdata,
    output logic        m_l1i_rlast,
    output logic        m_l1i_rvalid,
    input  logic        m_l1i_rready,
    output logic [1:0]  m_l1i_rresp,
    output logic        m_l1i_awready,
    output logic        m_l1i_wready,
    output logic [1:0]  m_l1i_bresp,
    output logic        m_l1i_bvalid,

    // Master: L1D (64-bit, Read/Write)
    input  logic [31:0] m_l1d_araddr,
    input  logic [7:0]  m_l1d_arlen,
    input  logic        m_l1d_arvalid,
    output logic        m_l1d_arready,
    output logic [63:0] m_l1d_rdata,
    output logic        m_l1d_rlast,
    output logic        m_l1d_rvalid,
    input  logic        m_l1d_rready,
    output logic [1:0]  m_l1d_rresp,
    input  logic [31:0] m_l1d_awaddr,
    input  logic [7:0]  m_l1d_awlen,
    input  logic        m_l1d_awvalid,
    output logic        m_l1d_awready,
    input  logic [63:0] m_l1d_wdata,
    input  logic        m_l1d_wlast,
    input  logic        m_l1d_wvalid,
    output logic        m_l1d_wready,
    input  logic [7:0]  m_l1d_wstrb,
    output logic [1:0]  m_l1d_bresp,
    output logic        m_l1d_bvalid,
    input  logic        m_l1d_bready,

    // Slave: BootROM (32-bit, Read-Only)
    output logic [31:0] s_bootrom_araddr,
    output logic [7:0]  s_bootrom_arlen,
    output logic        s_bootrom_arvalid,
    input  logic        s_bootrom_arready,
    input  logic [31:0] s_bootrom_rdata,
    input  logic        s_bootrom_rlast,
    input  logic        s_bootrom_rvalid,
    output logic        s_bootrom_rready,
    input  logic [1:0]  s_bootrom_rresp,
    output logic [31:0] s_bootrom_awaddr,
    output logic [7:0]  s_bootrom_awlen,
    output logic        s_bootrom_awvalid,
    output logic [31:0] s_bootrom_wdata,
    output logic        s_bootrom_wlast,
    output logic        s_bootrom_wvalid,
    output logic [3:0]  s_bootrom_wstrb,
    output logic        s_bootrom_bready,

    // Slave: CLINT (32-bit, RW)
    output logic [31:0] s_clint_araddr,
    output logic [7:0]  s_clint_arlen,
    output logic        s_clint_arvalid,
    input  logic        s_clint_arready,
    input  logic [31:0] s_clint_rdata,
    input  logic        s_clint_rlast,
    input  logic        s_clint_rvalid,
    output logic        s_clint_rready,
    input  logic [1:0]  s_clint_rresp,
    output logic [31:0] s_clint_awaddr,
    output logic [7:0]  s_clint_awlen,
    output logic        s_clint_awvalid,
    input  logic        s_clint_awready,
    output logic [31:0] s_clint_wdata,
    output logic        s_clint_wlast,
    output logic        s_clint_wvalid,
    input  logic        s_clint_wready,
    output logic [3:0]  s_clint_wstrb,
    input  logic [1:0]  s_clint_bresp,
    input  logic        s_clint_bvalid,
    output logic        s_clint_bready,

    // Slave: PLIC (32-bit, RW)
    output logic [31:0] s_plic_araddr,
    output logic [7:0]  s_plic_arlen,
    output logic        s_plic_arvalid,
    input  logic        s_plic_arready,
    input  logic [31:0] s_plic_rdata,
    input  logic        s_plic_rlast,
    input  logic        s_plic_rvalid,
    output logic        s_plic_rready,
    input  logic [1:0]  s_plic_rresp,
    output logic [31:0] s_plic_awaddr,
    output logic [7:0]  s_plic_awlen,
    output logic        s_plic_awvalid,
    input  logic        s_plic_awready,
    output logic [31:0] s_plic_wdata,
    output logic        s_plic_wlast,
    output logic        s_plic_wvalid,
    input  logic        s_plic_wready,
    output logic [3:0]  s_plic_wstrb,
    input  logic [1:0]  s_plic_bresp,
    input  logic        s_plic_bvalid,
    output logic        s_plic_bready,

    // Slave: UART (32-bit, RW)
    output logic [31:0] s_uart_araddr,
    output logic [7:0]  s_uart_arlen,
    output logic        s_uart_arvalid,
    input  logic        s_uart_arready,
    input  logic [31:0] s_uart_rdata,
    input  logic        s_uart_rlast,
    input  logic        s_uart_rvalid,
    output logic        s_uart_rready,
    input  logic [1:0]  s_uart_rresp,
    output logic [31:0] s_uart_awaddr,
    output logic [7:0]  s_uart_awlen,
    output logic        s_uart_awvalid,
    input  logic        s_uart_awready,
    output logic [31:0] s_uart_wdata,
    output logic        s_uart_wlast,
    output logic        s_uart_wvalid,
    input  logic        s_uart_wready,
    output logic [3:0]  s_uart_wstrb,
    input  logic [1:0]  s_uart_bresp,
    input  logic        s_uart_bvalid,
    output logic        s_uart_bready,

    // Slave: GPIO (32-bit, RW)
    output logic [31:0] s_gpio_araddr,
    output logic [7:0]  s_gpio_arlen,
    output logic        s_gpio_arvalid,
    input  logic        s_gpio_arready,
    input  logic [31:0] s_gpio_rdata,
    input  logic        s_gpio_rlast,
    input  logic        s_gpio_rvalid,
    output logic        s_gpio_rready,
    input  logic [1:0]  s_gpio_rresp,
    output logic [31:0] s_gpio_awaddr,
    output logic [7:0]  s_gpio_awlen,
    output logic        s_gpio_awvalid,
    input  logic        s_gpio_awready,
    output logic [31:0] s_gpio_wdata,
    output logic        s_gpio_wlast,
    output logic        s_gpio_wvalid,
    input  logic        s_gpio_wready,
    output logic [3:0]  s_gpio_wstrb,
    input  logic [1:0]  s_gpio_bresp,
    input  logic        s_gpio_bvalid,
    output logic        s_gpio_bready,

    // Slave: Timer (32-bit, RW)
    output logic [31:0] s_timer_araddr,
    output logic [7:0]  s_timer_arlen,
    output logic        s_timer_arvalid,
    input  logic        s_timer_arready,
    input  logic [31:0] s_timer_rdata,
    input  logic        s_timer_rlast,
    input  logic        s_timer_rvalid,
    output logic        s_timer_rready,
    input  logic [1:0]  s_timer_rresp,
    output logic [31:0] s_timer_awaddr,
    output logic [7:0]  s_timer_awlen,
    output logic        s_timer_awvalid,
    input  logic        s_timer_awready,
    output logic [31:0] s_timer_wdata,
    output logic        s_timer_wlast,
    output logic        s_timer_wvalid,
    input  logic        s_timer_wready,
    output logic [3:0]  s_timer_wstrb,
    input  logic [1:0]  s_timer_bresp,
    input  logic        s_timer_bvalid,
    output logic        s_timer_bready,

    // Slave: SPI (32-bit, RW)
    output logic [31:0] s_spi_araddr,
    output logic [7:0]  s_spi_arlen,
    output logic        s_spi_arvalid,
    input  logic        s_spi_arready,
    input  logic [31:0] s_spi_rdata,
    input  logic        s_spi_rlast,
    input  logic        s_spi_rvalid,
    output logic        s_spi_rready,
    input  logic [1:0]  s_spi_rresp,
    output logic [31:0] s_spi_awaddr,
    output logic [7:0]  s_spi_awlen,
    output logic        s_spi_awvalid,
    input  logic        s_spi_awready,
    output logic [31:0] s_spi_wdata,
    output logic        s_spi_wlast,
    output logic        s_spi_wvalid,
    input  logic        s_spi_wready,
    output logic [3:0]  s_spi_wstrb,
    input  logic [1:0]  s_spi_bresp,
    input  logic        s_spi_bvalid,
    output logic        s_spi_bready,

    // Slave: MainMem (32-bit, RW)
    output logic [31:0] s_mainmem_araddr,
    output logic [7:0]  s_mainmem_arlen,
    output logic        s_mainmem_arvalid,
    input  logic        s_mainmem_arready,
    input  logic [31:0] s_mainmem_rdata,
    input  logic        s_mainmem_rlast,
    input  logic        s_mainmem_rvalid,
    output logic        s_mainmem_rready,
    input  logic [1:0]  s_mainmem_rresp,
    output logic [31:0] s_mainmem_awaddr,
    output logic [7:0]  s_mainmem_awlen,
    output logic        s_mainmem_awvalid,
    input  logic        s_mainmem_awready,
    output logic [31:0] s_mainmem_wdata,
    output logic        s_mainmem_wlast,
    output logic        s_mainmem_wvalid,
    input  logic        s_mainmem_wready,
    output logic [3:0]  s_mainmem_wstrb,
    input  logic [1:0]  s_mainmem_bresp,
    input  logic        s_mainmem_bvalid,
    output logic        s_mainmem_bready
);

    // ------------------------------------------------------------------------
    // 1. Address Decoding Helpers
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        TGT_BOOTROM = 4'd0,
        TGT_CLINT   = 4'd1,
        TGT_PLIC    = 4'd2,
        TGT_UART    = 4'd3,
        TGT_GPIO    = 4'd4,
        TGT_TIMER   = 4'd5,
        TGT_SPI     = 4'd6,
        TGT_MAINMEM = 4'd7,
        TGT_ERR     = 4'd8
    } target_t;

    function automatic target_t decode_addr(input logic [31:0] addr);
        if (addr[31]) begin
            decode_addr = TGT_MAINMEM;                 // 0x8000_0000 - 0xFFFF_FFFF
        end else if (addr[31:25] == 7'h00) begin
            decode_addr = TGT_BOOTROM;                 // 0x0000_0000 - 0x01FF_FFFF
        end else if (addr[31:16] == 16'h0200) begin
            decode_addr = TGT_CLINT;                   // 0x0200_0000 - 0x0200_FFFF
        end else if (addr[31:24] == 8'h0C) begin
            decode_addr = TGT_PLIC;                    // 0x0C00_0000 - 0x0CFF_FFFF
        end else if (addr[31:16] == 16'h1000) begin
            decode_addr = TGT_UART;                    // 0x1000_0000 - 0x1000_FFFF
        end else if (addr[31:16] == 16'h1001) begin
            decode_addr = TGT_GPIO;                    // 0x1001_0000 - 0x1001_FFFF
        end else if (addr[31:16] == 16'h1002) begin
            decode_addr = TGT_TIMER;                   // 0x1002_0000 - 0x1002_FFFF
        end else if (addr[31:16] == 16'h1003) begin
            decode_addr = TGT_SPI;                     // 0x1003_0000 - 0x1003_FFFF
        end else begin
            decode_addr = TGT_ERR;                     // Unmapped -> DECERR
        end
    endfunction

    // ------------------------------------------------------------------------
    // 2. Read Address (AR) Arbiter & Read Data (R) 32->64 Packer
    // ------------------------------------------------------------------------
    typedef enum logic { MASTER_L1D = 1'b0, MASTER_L1I = 1'b1 } r_owner_t;
    typedef enum logic [1:0] { AR_IDLE, SERVE_L1D_AR, SERVE_L1I_AR } ar_state_t;

    ar_state_t   ar_state, ar_next_state;
    r_owner_t    r_owner;
    target_t     r_target_q;
    logic        read_in_flight;

    logic        r_pack_phase;
    logic [31:0] r_lo_buf;
    logic [1:0]  r_lo_resp;

    logic [7:0]  err_r_len_q;
    logic [7:0]  err_r_beat_q;

    logic [31:0] active_araddr;
    logic [7:0]  active_arlen;
    target_t     ar_target;
    logic        ar_slave_ready;

    logic [31:0] active_rdata;
    logic        active_rvalid;
    logic        active_rlast;
    logic [1:0]  active_rresp;
    logic        active_rready;

    assign active_araddr = (ar_state == SERVE_L1D_AR) ? m_l1d_araddr :
                           (ar_state == SERVE_L1I_AR) ? m_l1i_araddr : 32'h0;
    assign active_arlen  = (ar_state == SERVE_L1D_AR) ? {m_l1d_arlen[6:0], 1'b1} : m_l1i_arlen;
    assign ar_target     = decode_addr(active_araddr);

    assign s_bootrom_araddr = active_araddr;
    assign s_clint_araddr   = active_araddr;
    assign s_plic_araddr    = active_araddr;
    assign s_uart_araddr    = active_araddr;
    assign s_gpio_araddr    = active_araddr;
    assign s_timer_araddr   = active_araddr;
    assign s_spi_araddr     = active_araddr;
    assign s_mainmem_araddr = active_araddr;

    assign s_bootrom_arlen  = active_arlen;
    assign s_clint_arlen    = active_arlen;
    assign s_plic_arlen     = active_arlen;
    assign s_uart_arlen     = active_arlen;
    assign s_gpio_arlen     = active_arlen;
    assign s_timer_arlen    = active_arlen;
    assign s_spi_arlen      = active_arlen;
    assign s_mainmem_arlen  = active_arlen;

    always_comb begin
        ar_next_state     = ar_state;
        m_l1i_arready     = 1'b0;
        m_l1d_arready     = 1'b0;
        s_bootrom_arvalid = 1'b0;
        s_clint_arvalid   = 1'b0;
        s_plic_arvalid    = 1'b0;
        s_uart_arvalid    = 1'b0;
        s_gpio_arvalid    = 1'b0;
        s_timer_arvalid   = 1'b0;
        s_spi_arvalid     = 1'b0;
        s_mainmem_arvalid = 1'b0;
        ar_slave_ready    = 1'b0;

        case (ar_state)
            AR_IDLE: begin
                if (m_l1d_arvalid && !read_in_flight) begin
                    ar_next_state = SERVE_L1D_AR;
                end else if (m_l1i_arvalid && !read_in_flight) begin
                    ar_next_state = SERVE_L1I_AR;
                end
            end

            SERVE_L1D_AR, SERVE_L1I_AR: begin
                case (ar_target)
                    TGT_BOOTROM: begin s_bootrom_arvalid = 1'b1; ar_slave_ready = s_bootrom_arready; end
                    TGT_CLINT:   begin s_clint_arvalid   = 1'b1; ar_slave_ready = s_clint_arready;   end
                    TGT_PLIC:    begin s_plic_arvalid    = 1'b1; ar_slave_ready = s_plic_arready;    end
                    TGT_UART:    begin s_uart_arvalid    = 1'b1; ar_slave_ready = s_uart_arready;    end
                    TGT_GPIO:    begin s_gpio_arvalid    = 1'b1; ar_slave_ready = s_gpio_arready;    end
                    TGT_TIMER:   begin s_timer_arvalid   = 1'b1; ar_slave_ready = s_timer_arready;   end
                    TGT_SPI:     begin s_spi_arvalid     = 1'b1; ar_slave_ready = s_spi_arready;     end
                    TGT_MAINMEM: begin s_mainmem_arvalid = 1'b1; ar_slave_ready = s_mainmem_arready; end
                    TGT_ERR:     begin ar_slave_ready    = 1'b1; end
                    default:     begin ar_slave_ready    = 1'b1; end
                endcase

                if (ar_slave_ready) begin
                    if (ar_state == SERVE_L1D_AR) m_l1d_arready = 1'b1;
                    else                          m_l1i_arready = 1'b1;
                    ar_next_state = AR_IDLE;
                end
            end

            default: ar_next_state = AR_IDLE;
        endcase
    end

    always_comb begin
        active_rdata  = 32'h0;
        active_rvalid = 1'b0;
        active_rlast  = 1'b0;
        active_rresp  = 2'b00;

        if (read_in_flight) begin
            case (r_target_q)
                TGT_BOOTROM: begin
                    active_rdata  = s_bootrom_rdata;
                    active_rvalid = s_bootrom_rvalid;
                    active_rlast  = s_bootrom_rlast;
                    active_rresp  = s_bootrom_rresp;
                end
                TGT_CLINT: begin
                    active_rdata  = s_clint_rdata;
                    active_rvalid = s_clint_rvalid;
                    active_rlast  = s_clint_rlast;
                    active_rresp  = s_clint_rresp;
                end
                TGT_PLIC: begin
                    active_rdata  = s_plic_rdata;
                    active_rvalid = s_plic_rvalid;
                    active_rlast  = s_plic_rlast;
                    active_rresp  = s_plic_rresp;
                end
                TGT_UART: begin
                    active_rdata  = s_uart_rdata;
                    active_rvalid = s_uart_rvalid;
                    active_rlast  = s_uart_rlast;
                    active_rresp  = s_uart_rresp;
                end
                TGT_GPIO: begin
                    active_rdata  = s_gpio_rdata;
                    active_rvalid = s_gpio_rvalid;
                    active_rlast  = s_gpio_rlast;
                    active_rresp  = s_gpio_rresp;
                end
                TGT_TIMER: begin
                    active_rdata  = s_timer_rdata;
                    active_rvalid = s_timer_rvalid;
                    active_rlast  = s_timer_rlast;
                    active_rresp  = s_timer_rresp;
                end
                TGT_SPI: begin
                    active_rdata  = s_spi_rdata;
                    active_rvalid = s_spi_rvalid;
                    active_rlast  = s_spi_rlast;
                    active_rresp  = s_spi_rresp;
                end
                TGT_MAINMEM: begin
                    active_rdata  = s_mainmem_rdata;
                    active_rvalid = s_mainmem_rvalid;
                    active_rlast  = s_mainmem_rlast;
                    active_rresp  = s_mainmem_rresp;
                end
                TGT_ERR: begin
                    active_rdata  = 32'h0;
                    active_rvalid = 1'b1;
                    active_rlast  = (err_r_beat_q == err_r_len_q);
                    active_rresp  = 2'b11; // DECERR
                end
                default: ;
            endcase
        end
    end

    assign m_l1d_rdata  = {active_rdata, r_lo_buf};
    assign m_l1d_rlast  = active_rlast && r_pack_phase;
    assign m_l1d_rresp  = (r_lo_resp != 2'b00) ? r_lo_resp : active_rresp;

    assign m_l1i_rdata  = active_rdata;
    assign m_l1i_rlast  = active_rlast;
    assign m_l1i_rresp  = active_rresp;

    assign m_l1d_rvalid = read_in_flight && (r_owner == MASTER_L1D) && active_rvalid && r_pack_phase;
    assign m_l1i_rvalid = read_in_flight && (r_owner == MASTER_L1I) && active_rvalid;

    assign active_rready = (r_owner == MASTER_L1D) ? (r_pack_phase ? m_l1d_rready : 1'b1) : m_l1i_rready;

    assign s_bootrom_rready = read_in_flight && (r_target_q == TGT_BOOTROM) && active_rready;
    assign s_clint_rready   = read_in_flight && (r_target_q == TGT_CLINT)   && active_rready;
    assign s_plic_rready    = read_in_flight && (r_target_q == TGT_PLIC)    && active_rready;
    assign s_uart_rready    = read_in_flight && (r_target_q == TGT_UART)    && active_rready;
    assign s_gpio_rready    = read_in_flight && (r_target_q == TGT_GPIO)    && active_rready;
    assign s_timer_rready   = read_in_flight && (r_target_q == TGT_TIMER)   && active_rready;
    assign s_spi_rready     = read_in_flight && (r_target_q == TGT_SPI)     && active_rready;
    assign s_mainmem_rready = read_in_flight && (r_target_q == TGT_MAINMEM) && active_rready;

    // ------------------------------------------------------------------------
    // 3. Write Channels (AW, W, B) with 64->32 Unpacker & DECERR Responder
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { W_IDLE, W_DATA, W_RESP } w_state_t;
    w_state_t w_state;
    target_t  w_target_q;
    target_t  aw_target;
    logic     w_unpack_phase;

    assign aw_target = (decode_addr(m_l1d_awaddr) == TGT_BOOTROM) ? TGT_ERR : decode_addr(m_l1d_awaddr);

    assign s_clint_awaddr   = m_l1d_awaddr;
    assign s_plic_awaddr    = m_l1d_awaddr;
    assign s_uart_awaddr    = m_l1d_awaddr;
    assign s_gpio_awaddr    = m_l1d_awaddr;
    assign s_timer_awaddr   = m_l1d_awaddr;
    assign s_spi_awaddr     = m_l1d_awaddr;
    assign s_mainmem_awaddr = m_l1d_awaddr;

    assign s_clint_awlen    = {m_l1d_awlen[6:0], 1'b1};
    assign s_plic_awlen     = {m_l1d_awlen[6:0], 1'b1};
    assign s_uart_awlen     = {m_l1d_awlen[6:0], 1'b1};
    assign s_gpio_awlen     = {m_l1d_awlen[6:0], 1'b1};
    assign s_timer_awlen    = {m_l1d_awlen[6:0], 1'b1};
    assign s_spi_awlen      = {m_l1d_awlen[6:0], 1'b1};
    assign s_mainmem_awlen  = {m_l1d_awlen[6:0], 1'b1};

    always_comb begin
        m_l1d_awready     = 1'b0;
        s_clint_awvalid   = 1'b0;
        s_plic_awvalid    = 1'b0;
        s_uart_awvalid    = 1'b0;
        s_gpio_awvalid    = 1'b0;
        s_timer_awvalid   = 1'b0;
        s_spi_awvalid     = 1'b0;
        s_mainmem_awvalid = 1'b0;

        if ((w_state == W_IDLE) && m_l1d_awvalid) begin
            case (aw_target)
                TGT_CLINT:   begin s_clint_awvalid   = 1'b1; m_l1d_awready = s_clint_awready;   end
                TGT_PLIC:    begin s_plic_awvalid    = 1'b1; m_l1d_awready = s_plic_awready;    end
                TGT_UART:    begin s_uart_awvalid    = 1'b1; m_l1d_awready = s_uart_awready;    end
                TGT_GPIO:    begin s_gpio_awvalid    = 1'b1; m_l1d_awready = s_gpio_awready;    end
                TGT_TIMER:   begin s_timer_awvalid   = 1'b1; m_l1d_awready = s_timer_awready;   end
                TGT_SPI:     begin s_spi_awvalid     = 1'b1; m_l1d_awready = s_spi_awready;     end
                TGT_MAINMEM: begin s_mainmem_awvalid = 1'b1; m_l1d_awready = s_mainmem_awready; end
                TGT_ERR:     begin m_l1d_awready     = 1'b1; end
                default:     begin m_l1d_awready     = 1'b1; end
            endcase
        end
    end

    logic [31:0] unpack_wdata;
    logic [3:0]  unpack_wstrb;
    logic        unpack_wlast;
    logic        w_slave_ready;

    assign unpack_wdata = w_unpack_phase ? m_l1d_wdata[63:32] : m_l1d_wdata[31:0];
    assign unpack_wstrb = w_unpack_phase ? m_l1d_wstrb[7:4]   : m_l1d_wstrb[3:0];
    assign unpack_wlast = m_l1d_wlast && w_unpack_phase;

    assign s_clint_wdata   = unpack_wdata;
    assign s_plic_wdata    = unpack_wdata;
    assign s_uart_wdata    = unpack_wdata;
    assign s_gpio_wdata    = unpack_wdata;
    assign s_timer_wdata   = unpack_wdata;
    assign s_spi_wdata     = unpack_wdata;
    assign s_mainmem_wdata = unpack_wdata;

    assign s_clint_wstrb   = unpack_wstrb;
    assign s_plic_wstrb    = unpack_wstrb;
    assign s_uart_wstrb    = unpack_wstrb;
    assign s_gpio_wstrb    = unpack_wstrb;
    assign s_timer_wstrb   = unpack_wstrb;
    assign s_spi_wstrb     = unpack_wstrb;
    assign s_mainmem_wstrb = unpack_wstrb;

    assign s_clint_wlast   = unpack_wlast;
    assign s_plic_wlast    = unpack_wlast;
    assign s_uart_wlast    = unpack_wlast;
    assign s_gpio_wlast    = unpack_wlast;
    assign s_timer_wlast   = unpack_wlast;
    assign s_spi_wlast     = unpack_wlast;
    assign s_mainmem_wlast = unpack_wlast;

    always_comb begin
        s_clint_wvalid   = 1'b0;
        s_plic_wvalid    = 1'b0;
        s_uart_wvalid    = 1'b0;
        s_gpio_wvalid    = 1'b0;
        s_timer_wvalid   = 1'b0;
        s_spi_wvalid     = 1'b0;
        s_mainmem_wvalid = 1'b0;
        w_slave_ready    = 1'b0;

        if ((w_state == W_DATA) && m_l1d_wvalid) begin
            case (w_target_q)
                TGT_CLINT:   begin s_clint_wvalid   = 1'b1; w_slave_ready = s_clint_wready;   end
                TGT_PLIC:    begin s_plic_wvalid    = 1'b1; w_slave_ready = s_plic_wready;    end
                TGT_UART:    begin s_uart_wvalid    = 1'b1; w_slave_ready = s_uart_wready;    end
                TGT_GPIO:    begin s_gpio_wvalid    = 1'b1; w_slave_ready = s_gpio_wready;    end
                TGT_TIMER:   begin s_timer_wvalid   = 1'b1; w_slave_ready = s_timer_wready;   end
                TGT_SPI:     begin s_spi_wvalid     = 1'b1; w_slave_ready = s_spi_wready;     end
                TGT_MAINMEM: begin s_mainmem_wvalid = 1'b1; w_slave_ready = s_mainmem_wready; end
                TGT_ERR:     begin w_slave_ready    = 1'b1; end
                default:     begin w_slave_ready    = 1'b1; end
            endcase
        end
    end

    assign m_l1d_wready = (w_state == W_DATA) && w_slave_ready && w_unpack_phase;

    always_comb begin
        m_l1d_bvalid     = 1'b0;
        m_l1d_bresp      = 2'b00;
        s_clint_bready   = 1'b0;
        s_plic_bready    = 1'b0;
        s_uart_bready    = 1'b0;
        s_gpio_bready    = 1'b0;
        s_timer_bready   = 1'b0;
        s_spi_bready     = 1'b0;
        s_mainmem_bready = 1'b0;

        if (w_state == W_RESP) begin
            case (w_target_q)
                TGT_CLINT:   begin m_l1d_bvalid = s_clint_bvalid;   m_l1d_bresp = s_clint_bresp;   s_clint_bready   = m_l1d_bready; end
                TGT_PLIC:    begin m_l1d_bvalid = s_plic_bvalid;    m_l1d_bresp = s_plic_bresp;    s_plic_bready    = m_l1d_bready; end
                TGT_UART:    begin m_l1d_bvalid = s_uart_bvalid;    m_l1d_bresp = s_uart_bresp;    s_uart_bready    = m_l1d_bready; end
                TGT_GPIO:    begin m_l1d_bvalid = s_gpio_bvalid;    m_l1d_bresp = s_gpio_bresp;    s_gpio_bready    = m_l1d_bready; end
                TGT_TIMER:   begin m_l1d_bvalid = s_timer_bvalid;   m_l1d_bresp = s_timer_bresp;   s_timer_bready   = m_l1d_bready; end
                TGT_SPI:     begin m_l1d_bvalid = s_spi_bvalid;     m_l1d_bresp = s_spi_bresp;     s_spi_bready     = m_l1d_bready; end
                TGT_MAINMEM: begin m_l1d_bvalid = s_mainmem_bvalid; m_l1d_bresp = s_mainmem_bresp; s_mainmem_bready = m_l1d_bready; end
                TGT_ERR:     begin m_l1d_bvalid = 1'b1;             m_l1d_bresp = 2'b11;           end
                default:     begin m_l1d_bvalid = 1'b1;             m_l1d_bresp = 2'b11;           end
            endcase
        end
    end

    assign m_l1i_awready     = 1'b0;
    assign m_l1i_wready      = 1'b0;
    assign m_l1i_bvalid      = 1'b0;
    assign m_l1i_bresp       = 2'b00;

    assign s_bootrom_awvalid = 1'b0;
    assign s_bootrom_awaddr  = '0;
    assign s_bootrom_awlen   = '0;
    assign s_bootrom_wvalid  = 1'b0;
    assign s_bootrom_wdata   = '0;
    assign s_bootrom_wstrb   = '0;
    assign s_bootrom_wlast   = 1'b0;
    assign s_bootrom_bready  = 1'b1;

    // ------------------------------------------------------------------------
    // 4. Sequential State Tracking
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            ar_state       <= AR_IDLE;
            read_in_flight <= 1'b0;
            r_owner        <= MASTER_L1D;
            r_target_q     <= TGT_MAINMEM;
            r_pack_phase   <= 1'b0;
            r_lo_buf       <= 32'h0;
            r_lo_resp      <= 2'b00;
            err_r_len_q    <= 8'd0;
            err_r_beat_q   <= 8'd0;

            w_state        <= W_IDLE;
            w_target_q     <= TGT_MAINMEM;
            w_unpack_phase <= 1'b0;
        end else begin
            ar_state <= ar_next_state;

            if (ar_state == SERVE_L1D_AR && m_l1d_arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_L1D;
                r_target_q     <= ar_target;
                r_pack_phase   <= 1'b0;
                r_lo_resp      <= 2'b00;
                err_r_len_q    <= active_arlen;
                err_r_beat_q   <= 8'd0;
            end else if (ar_state == SERVE_L1I_AR && m_l1i_arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_L1I;
                r_target_q     <= ar_target;
                r_pack_phase   <= 1'b0;
                r_lo_resp      <= 2'b00;
                err_r_len_q    <= active_arlen;
                err_r_beat_q   <= 8'd0;
            end

            if (read_in_flight && active_rvalid && active_rready) begin
                if (r_target_q == TGT_ERR) begin
                    err_r_beat_q <= err_r_beat_q + 8'd1;
                end

                if (r_owner == MASTER_L1D) begin
                    if (!r_pack_phase) begin
                        r_lo_buf     <= active_rdata;
                        r_lo_resp    <= active_rresp;
                        r_pack_phase <= 1'b1;
                    end else begin
                        r_pack_phase <= 1'b0;
                        if (active_rlast) begin
                            read_in_flight <= 1'b0;
                        end
                    end
                end else begin
                    if (active_rlast) begin
                        read_in_flight <= 1'b0;
                    end
                end
            end

            case (w_state)
                W_IDLE: begin
                    if (m_l1d_awvalid && m_l1d_awready) begin
                        w_target_q     <= aw_target;
                        w_unpack_phase <= 1'b0;
                        w_state        <= W_DATA;
                    end
                end

                W_DATA: begin
                    if (m_l1d_wvalid && w_slave_ready) begin
                        w_unpack_phase <= ~w_unpack_phase;
                        if (m_l1d_wlast && w_unpack_phase) begin
                            w_state <= W_RESP;
                        end
                    end
                end

                W_RESP: begin
                    if (m_l1d_bvalid && m_l1d_bready) begin
                        w_state <= W_IDLE;
                    end
                end

                default: w_state <= W_IDLE;
            endcase
        end
    end

`ifdef FORMAL
    // Inductive invariants (internal to AXI_Interconnect_core)
    always @(posedge clk) begin
        if (!reset) begin
            assert(!(read_in_flight && (ar_state != AR_IDLE)));
            if (w_state == W_RESP && w_target_q == TGT_ERR) begin
                assert(m_l1d_bvalid && m_l1d_bresp == 2'b11);
            end
            if (read_in_flight && r_target_q == TGT_ERR && r_pack_phase) begin
                assert(r_lo_resp == 2'b11);
            end
            if (read_in_flight && r_target_q == TGT_ERR && m_l1d_rvalid) begin
                assert(m_l1d_rresp == 2'b11);
            end
            if (read_in_flight && r_target_q == TGT_ERR && m_l1i_rvalid) begin
                assert(m_l1i_rresp == 2'b11);
            end
            if (w_state != W_IDLE && w_target_q == TGT_BOOTROM) begin
                assert(1'b0); // BootROM writes must always map to TGT_ERR
            end
        end
    end
`endif

endmodule

`ifndef FORMAL
// ============================================================================
// AXI_Interconnect - axi4_if Wrapper around AXI_Interconnect_core
// ============================================================================
module AXI_Interconnect (
    input logic clk,
    input logic reset,

    // CPU Masters
    axi4_if.slave m_l1i,
    axi4_if.slave m_l1d,

    // Memory & Peripheral Slaves
    axi4_if.master s_bootrom,
    axi4_if.master s_clint,
    axi4_if.master s_plic,
    axi4_if.master s_uart,
    axi4_if.master s_gpio,
    axi4_if.master s_timer,
    axi4_if.master s_spi,
    axi4_if.master s_mainmem
);

    AXI_Interconnect_core u_core (
        .clk               (clk),
        .reset             (reset),

        .m_l1i_araddr      (m_l1i.araddr),
        .m_l1i_arlen       (m_l1i.arlen),
        .m_l1i_arvalid     (m_l1i.arvalid),
        .m_l1i_arready     (m_l1i.arready),
        .m_l1i_rdata       (m_l1i.rdata),
        .m_l1i_rlast       (m_l1i.rlast),
        .m_l1i_rvalid      (m_l1i.rvalid),
        .m_l1i_rready      (m_l1i.rready),
        .m_l1i_rresp       (m_l1i.rresp),
        .m_l1i_awready     (m_l1i.awready),
        .m_l1i_wready      (m_l1i.wready),
        .m_l1i_bresp       (m_l1i.bresp),
        .m_l1i_bvalid      (m_l1i.bvalid),

        .m_l1d_araddr      (m_l1d.araddr),
        .m_l1d_arlen       (m_l1d.arlen),
        .m_l1d_arvalid     (m_l1d.arvalid),
        .m_l1d_arready     (m_l1d.arready),
        .m_l1d_rdata       (m_l1d.rdata),
        .m_l1d_rlast       (m_l1d.rlast),
        .m_l1d_rvalid      (m_l1d.rvalid),
        .m_l1d_rready      (m_l1d.rready),
        .m_l1d_rresp       (m_l1d.rresp),
        .m_l1d_awaddr      (m_l1d.awaddr),
        .m_l1d_awlen       (m_l1d.awlen),
        .m_l1d_awvalid     (m_l1d.awvalid),
        .m_l1d_awready     (m_l1d.awready),
        .m_l1d_wdata       (m_l1d.wdata),
        .m_l1d_wlast       (m_l1d.wlast),
        .m_l1d_wvalid      (m_l1d.wvalid),
        .m_l1d_wready      (m_l1d.wready),
        .m_l1d_wstrb       (m_l1d.wstrb),
        .m_l1d_bresp       (m_l1d.bresp),
        .m_l1d_bvalid      (m_l1d.bvalid),
        .m_l1d_bready      (m_l1d.bready),

        .s_bootrom_araddr  (s_bootrom.araddr),
        .s_bootrom_arlen   (s_bootrom.arlen),
        .s_bootrom_arvalid (s_bootrom.arvalid),
        .s_bootrom_arready (s_bootrom.arready),
        .s_bootrom_rdata   (s_bootrom.rdata),
        .s_bootrom_rlast   (s_bootrom.rlast),
        .s_bootrom_rvalid  (s_bootrom.rvalid),
        .s_bootrom_rready  (s_bootrom.rready),
        .s_bootrom_rresp   (s_bootrom.rresp),
        .s_bootrom_awaddr  (s_bootrom.awaddr),
        .s_bootrom_awlen   (s_bootrom.awlen),
        .s_bootrom_awvalid (s_bootrom.awvalid),
        .s_bootrom_wdata   (s_bootrom.wdata),
        .s_bootrom_wlast   (s_bootrom.wlast),
        .s_bootrom_wvalid  (s_bootrom.wvalid),
        .s_bootrom_wstrb   (s_bootrom.wstrb),
        .s_bootrom_bready  (s_bootrom.bready),

        .s_clint_araddr    (s_clint.araddr),
        .s_clint_arlen     (s_clint.arlen),
        .s_clint_arvalid   (s_clint.arvalid),
        .s_clint_arready   (s_clint.arready),
        .s_clint_rdata     (s_clint.rdata),
        .s_clint_rlast     (s_clint.rlast),
        .s_clint_rvalid    (s_clint.rvalid),
        .s_clint_rready    (s_clint.rready),
        .s_clint_rresp     (s_clint.rresp),
        .s_clint_awaddr    (s_clint.awaddr),
        .s_clint_awlen     (s_clint.awlen),
        .s_clint_awvalid   (s_clint.awvalid),
        .s_clint_awready   (s_clint.awready),
        .s_clint_wdata     (s_clint.wdata),
        .s_clint_wlast     (s_clint.wlast),
        .s_clint_wvalid    (s_clint.wvalid),
        .s_clint_wready    (s_clint.wready),
        .s_clint_wstrb     (s_clint.wstrb),
        .s_clint_bresp     (s_clint.bresp),
        .s_clint_bvalid    (s_clint.bvalid),
        .s_clint_bready    (s_clint.bready),

        .s_plic_araddr     (s_plic.araddr),
        .s_plic_arlen      (s_plic.arlen),
        .s_plic_arvalid    (s_plic.arvalid),
        .s_plic_arready    (s_plic.arready),
        .s_plic_rdata      (s_plic.rdata),
        .s_plic_rlast      (s_plic.rlast),
        .s_plic_rvalid     (s_plic.rvalid),
        .s_plic_rready     (s_plic.rready),
        .s_plic_rresp      (s_plic.rresp),
        .s_plic_awaddr     (s_plic.awaddr),
        .s_plic_awlen      (s_plic.awlen),
        .s_plic_awvalid    (s_plic.awvalid),
        .s_plic_awready    (s_plic.awready),
        .s_plic_wdata      (s_plic.wdata),
        .s_plic_wlast      (s_plic.wlast),
        .s_plic_wvalid     (s_plic.wvalid),
        .s_plic_wready     (s_plic.wready),
        .s_plic_wstrb      (s_plic.wstrb),
        .s_plic_bresp      (s_plic.bresp),
        .s_plic_bvalid     (s_plic.bvalid),
        .s_plic_bready     (s_plic.bready),

        .s_uart_araddr     (s_uart.araddr),
        .s_uart_arlen      (s_uart.arlen),
        .s_uart_arvalid    (s_uart.arvalid),
        .s_uart_arready    (s_uart.arready),
        .s_uart_rdata      (s_uart.rdata),
        .s_uart_rlast      (s_uart.rlast),
        .s_uart_rvalid     (s_uart.rvalid),
        .s_uart_rready     (s_uart.rready),
        .s_uart_rresp      (s_uart.rresp),
        .s_uart_awaddr     (s_uart.awaddr),
        .s_uart_awlen      (s_uart.awlen),
        .s_uart_awvalid    (s_uart.awvalid),
        .s_uart_awready    (s_uart.awready),
        .s_uart_wdata      (s_uart.wdata),
        .s_uart_wlast      (s_uart.wlast),
        .s_uart_wvalid     (s_uart.wvalid),
        .s_uart_wready     (s_uart.wready),
        .s_uart_wstrb      (s_uart.wstrb),
        .s_uart_bresp      (s_uart.bresp),
        .s_uart_bvalid     (s_uart.bvalid),
        .s_uart_bready     (s_uart.bready),

        .s_gpio_araddr     (s_gpio.araddr),
        .s_gpio_arlen      (s_gpio.arlen),
        .s_gpio_arvalid    (s_gpio.arvalid),
        .s_gpio_arready    (s_gpio.arready),
        .s_gpio_rdata      (s_gpio.rdata),
        .s_gpio_rlast      (s_gpio.rlast),
        .s_gpio_rvalid     (s_gpio.rvalid),
        .s_gpio_rready     (s_gpio.rready),
        .s_gpio_rresp      (s_gpio.rresp),
        .s_gpio_awaddr     (s_gpio.awaddr),
        .s_gpio_awlen      (s_gpio.awlen),
        .s_gpio_awvalid    (s_gpio.awvalid),
        .s_gpio_awready    (s_gpio.awready),
        .s_gpio_wdata      (s_gpio.wdata),
        .s_gpio_wlast      (s_gpio.wlast),
        .s_gpio_wvalid     (s_gpio.wvalid),
        .s_gpio_wready     (s_gpio.wready),
        .s_gpio_wstrb      (s_gpio.wstrb),
        .s_gpio_bresp      (s_gpio.bresp),
        .s_gpio_bvalid     (s_gpio.bvalid),
        .s_gpio_bready     (s_gpio.bready),

        .s_timer_araddr    (s_timer.araddr),
        .s_timer_arlen     (s_timer.arlen),
        .s_timer_arvalid   (s_timer.arvalid),
        .s_timer_arready   (s_timer.arready),
        .s_timer_rdata     (s_timer.rdata),
        .s_timer_rlast     (s_timer.rlast),
        .s_timer_rvalid    (s_timer.rvalid),
        .s_timer_rready    (s_timer.rready),
        .s_timer_rresp     (s_timer.rresp),
        .s_timer_awaddr    (s_timer.awaddr),
        .s_timer_awlen     (s_timer.awlen),
        .s_timer_awvalid   (s_timer.awvalid),
        .s_timer_awready   (s_timer.awready),
        .s_timer_wdata     (s_timer.wdata),
        .s_timer_wlast     (s_timer.wlast),
        .s_timer_wvalid    (s_timer.wvalid),
        .s_timer_wready    (s_timer.wready),
        .s_timer_wstrb     (s_timer.wstrb),
        .s_timer_bresp     (s_timer.bresp),
        .s_timer_bvalid    (s_timer.bvalid),
        .s_timer_bready    (s_timer.bready),

        .s_spi_araddr      (s_spi.araddr),
        .s_spi_arlen       (s_spi.arlen),
        .s_spi_arvalid     (s_spi.arvalid),
        .s_spi_arready     (s_spi.arready),
        .s_spi_rdata       (s_spi.rdata),
        .s_spi_rlast       (s_spi.rlast),
        .s_spi_rvalid      (s_spi.rvalid),
        .s_spi_rready      (s_spi.rready),
        .s_spi_rresp       (s_spi.rresp),
        .s_spi_awaddr      (s_spi.awaddr),
        .s_spi_awlen       (s_spi.awlen),
        .s_spi_awvalid     (s_spi.awvalid),
        .s_spi_awready     (s_spi.awready),
        .s_spi_wdata       (s_spi.wdata),
        .s_spi_wlast       (s_spi.wlast),
        .s_spi_wvalid      (s_spi.wvalid),
        .s_spi_wready      (s_spi.wready),
        .s_spi_wstrb       (s_spi.wstrb),
        .s_spi_bresp       (s_spi.bresp),
        .s_spi_bvalid      (s_spi.bvalid),
        .s_spi_bready      (s_spi.bready),

        .s_mainmem_araddr  (s_mainmem.araddr),
        .s_mainmem_arlen   (s_mainmem.arlen),
        .s_mainmem_arvalid (s_mainmem.arvalid),
        .s_mainmem_arready (s_mainmem.arready),
        .s_mainmem_rdata   (s_mainmem.rdata),
        .s_mainmem_rlast   (s_mainmem.rlast),
        .s_mainmem_rvalid  (s_mainmem.rvalid),
        .s_mainmem_rready  (s_mainmem.rready),
        .s_mainmem_rresp   (s_mainmem.rresp),
        .s_mainmem_awaddr  (s_mainmem.awaddr),
        .s_mainmem_awlen   (s_mainmem.awlen),
        .s_mainmem_awvalid (s_mainmem.awvalid),
        .s_mainmem_awready (s_mainmem.awready),
        .s_mainmem_wdata   (s_mainmem.wdata),
        .s_mainmem_wlast   (s_mainmem.wlast),
        .s_mainmem_wvalid  (s_mainmem.wvalid),
        .s_mainmem_wready  (s_mainmem.wready),
        .s_mainmem_wstrb   (s_mainmem.wstrb),
        .s_mainmem_bresp   (s_mainmem.bresp),
        .s_mainmem_bvalid  (s_mainmem.bvalid),
        .s_mainmem_bready  (s_mainmem.bready)
    );

endmodule
`endif
