`timescale 1ns/1ps

// ============================================================================
// SPI_AXI - Full-Duplex SPI Master Controller (Modes 0-3, AXI4 Slave)
// Address Map (64 KB window @ 0x1003_0000):
//   +0x00 : TXDATA (RW: [7:0] write triggers 8-bit MSB-first transfer if idle)
//   +0x04 : RXDATA (RO: [7:0] last received byte; reading clears STATUS.rx_valid)
//   +0x08 : STATUS (RO: [0]=busy, [1]=tx_empty (!busy), [2]=rx_valid)
//   +0x0C : CTRL   (RW: [0]=cpol, [1]=cpha, [2]=irq_en, [3]=loopback)
//   +0x10 : CLKDIV (RW: [15:0] half-period divider; each SCLK half-cycle = clkdiv + 1)
//   +0x14 : CS     (RW: [0]=cs_active; drives active-low spi_cs_n = ~cs_active)
// ============================================================================
module SPI_AXI #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic clk,
    input  logic reset,

    axi4_if.slave bus,

    output logic spi_sclk,
    output logic spi_mosi,
    input  logic spi_miso,
    output logic spi_cs_n,
    output logic spi_irq
);

    // ------------------------------------------------------------------------
    // Architectural Registers & SPI Engine State
    // ------------------------------------------------------------------------
    typedef enum logic { SPI_IDLE, SPI_RUN } spi_state_t;
    spi_state_t  spi_state;

    logic [3:0]  ctrl_q;       // [0]=cpol, [1]=cpha, [2]=irq_en, [3]=loopback
    logic [15:0] clkdiv_q;
    logic        cs_q;

    logic [7:0]  tx_data_q;
    logic [7:0]  tx_shift_q;
    logic [7:0]  rx_shift_q;
    logic [7:0]  rx_data_q;
    logic        rx_valid_q;

    logic [2:0]  bit_cnt_q;
    logic        half_phase_q; // 0 = before leading edge, 1 = before trailing edge
    logic        sclk_q;
    logic [15:0] div_cnt_q;

    logic ctrl_cpol, ctrl_cpha, ctrl_irq_en, ctrl_loopback;
    assign ctrl_cpol     = ctrl_q[0];
    assign ctrl_cpha     = ctrl_q[1];
    assign ctrl_irq_en   = ctrl_q[2];
    assign ctrl_loopback = ctrl_q[3];

    logic spi_busy;
    assign spi_busy = (spi_state != SPI_IDLE);

    assign spi_sclk = spi_busy ? sclk_q : ctrl_cpol;
    assign spi_mosi = tx_shift_q[7];
    assign spi_cs_n = ~cs_q;
    assign spi_irq  = ctrl_irq_en && rx_valid_q;

    logic miso_in;
    assign miso_in = ctrl_loopback ? spi_mosi : spi_miso;

    // ------------------------------------------------------------------------
    // AXI4 Read Channel FSM (supports single-beat & INCR burst)
    // ------------------------------------------------------------------------
    typedef enum logic { R_IDLE, R_DATA } r_state_t;
    r_state_t r_state;

    logic [ADDR_WIDTH-1:0] r_addr_q;
    logic [7:0]            r_len_q;
    logic [7:0]            r_beat_q;
    logic [31:0]           r_rdata_q;

    assign bus.arready = (r_state == R_IDLE);
    assign bus.rvalid  = (r_state == R_DATA);
    assign bus.rlast   = (r_state == R_DATA) && (r_beat_q == r_len_q);
    assign bus.rresp   = 2'b00; // OKAY
    assign bus.rdata   = r_rdata_q;

    function automatic logic [31:0] read_reg_comb(input logic [13:0] word_off);
        unique case (word_off)
            14'h0000: read_reg_comb = {24'h0, tx_data_q};
            14'h0001: read_reg_comb = {24'h0, rx_data_q};
            14'h0002: read_reg_comb = {29'h0, rx_valid_q, !spi_busy, spi_busy};
            14'h0003: read_reg_comb = {28'h0, ctrl_q};
            14'h0004: read_reg_comb = {16'h0, clkdiv_q};
            14'h0005: read_reg_comb = {31'h0, cs_q};
            default:  read_reg_comb = 32'h0;
        endcase
    endfunction

    // ------------------------------------------------------------------------
    // AXI4 Write Channel FSM (supports single-beat & INCR burst with wstrb)
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { W_IDLE, W_DATA, W_RESP } w_state_t;
    w_state_t w_state;

    logic [ADDR_WIDTH-1:0] w_addr_q;

    assign bus.awready = (w_state == W_IDLE);
    assign bus.wready  = (w_state == W_DATA);
    assign bus.bvalid  = (w_state == W_RESP);
    assign bus.bresp   = 2'b00; // OKAY

    // Unused upper address / burst config bits
    logic _unused_spi;
    assign _unused_spi = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0],
                           bus.awlen, bus.wdata[31:16], bus.wstrb[3:2]};

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------
    logic axi_rx_read;
    logic spi_done;

    assign axi_rx_read = (r_state == R_DATA) && bus.rvalid && bus.rready &&
                         (r_addr_q[15:2] == 14'h0001);
    assign spi_done    = (spi_state == SPI_RUN) && (div_cnt_q == 16'd0) &&
                         half_phase_q && (bit_cnt_q == 3'd7);

    always_ff @(posedge clk) begin
        if (reset) begin
            r_state      <= R_IDLE;
            r_addr_q     <= '0;
            r_len_q      <= 8'd0;
            r_beat_q     <= 8'd0;
            r_rdata_q    <= 32'h0;

            w_state      <= W_IDLE;
            w_addr_q     <= '0;

            spi_state    <= SPI_IDLE;
            ctrl_q       <= 4'h0;
            clkdiv_q     <= 16'd1;
            cs_q         <= 1'b0;

            tx_data_q    <= 8'h0;
            tx_shift_q   <= 8'h0;
            rx_shift_q   <= 8'h0;
            rx_data_q    <= 8'h0;
            rx_valid_q   <= 1'b0;

            bit_cnt_q    <= 3'd0;
            half_phase_q <= 1'b0;
            sclk_q       <= 1'b0;
            div_cnt_q    <= 16'd0;
        end else begin
            // rx_valid update: set on SPI completion, cleared on RXDATA read
            if (spi_done) begin
                rx_valid_q <= 1'b1;
            end else if (axi_rx_read) begin
                rx_valid_q <= 1'b0;
            end

            // SPI Master Shift Engine
            if (spi_state == SPI_RUN) begin
                if (div_cnt_q == 16'd0) begin
                    if (!half_phase_q) begin
                        // Leading edge of SCLK
                        sclk_q       <= ~ctrl_cpol;
                        half_phase_q <= 1'b1;
                        div_cnt_q    <= clkdiv_q;
                        if (!ctrl_cpha) begin
                            rx_shift_q <= {rx_shift_q[6:0], miso_in};
                        end
                    end else begin
                        // Trailing edge of SCLK
                        sclk_q <= ctrl_cpol;
                        if (ctrl_cpha) begin
                            rx_shift_q <= {rx_shift_q[6:0], miso_in};
                        end

                        if (bit_cnt_q == 3'd7) begin
                            rx_data_q <= ctrl_cpha ? {rx_shift_q[6:0], miso_in} : rx_shift_q;
                            spi_state <= SPI_IDLE;
                        end else begin
                            tx_shift_q   <= {tx_shift_q[6:0], 1'b0};
                            bit_cnt_q    <= bit_cnt_q + 3'd1;
                            half_phase_q <= 1'b0;
                            div_cnt_q    <= clkdiv_q;
                        end
                    end
                end else begin
                    div_cnt_q <= div_cnt_q - 16'd1;
                end
            end

            // Read FSM
            case (r_state)
                R_IDLE: begin
                    if (bus.arvalid && bus.arready) begin
                        r_addr_q  <= bus.araddr;
                        r_len_q   <= bus.arlen;
                        r_beat_q  <= 8'd0;
                        r_rdata_q <= read_reg_comb(bus.araddr[15:2]);
                        r_state   <= R_DATA;
                    end
                end
                R_DATA: begin
                    if (bus.rvalid && bus.rready) begin
                        if (r_beat_q == r_len_q) begin
                            r_state <= R_IDLE;
                        end else begin
                            r_beat_q  <= r_beat_q + 8'd1;
                            r_addr_q  <= r_addr_q + 32'd4;
                            r_rdata_q <= read_reg_comb(r_addr_q[15:2] + 14'd1);
                        end
                    end
                end
                default: r_state <= R_IDLE;
            endcase

            // Write FSM
            case (w_state)
                W_IDLE: begin
                    if (bus.awvalid && bus.awready) begin
                        w_addr_q <= bus.awaddr;
                        w_state  <= W_DATA;
                    end
                end
                W_DATA: begin
                    if (bus.wvalid && bus.wready) begin
                        if (|bus.wstrb) begin
                            unique case (w_addr_q[15:2])
                                14'h0000: begin
                                    if (bus.wstrb[0] && (spi_state == SPI_IDLE)) begin
                                        tx_data_q    <= bus.wdata[7:0];
                                        tx_shift_q   <= bus.wdata[7:0];
                                        rx_shift_q   <= 8'h0;
                                        bit_cnt_q    <= 3'd0;
                                        half_phase_q <= 1'b0;
                                        sclk_q       <= ctrl_cpol;
                                        div_cnt_q    <= clkdiv_q;
                                        spi_state    <= SPI_RUN;
                                    end
                                end
                                14'h0003: begin
                                    if (bus.wstrb[0]) ctrl_q <= bus.wdata[3:0];
                                end
                                14'h0004: begin
                                    if (bus.wstrb[0]) clkdiv_q[7:0]  <= bus.wdata[7:0];
                                    if (bus.wstrb[1]) clkdiv_q[15:8] <= bus.wdata[15:8];
                                end
                                14'h0005: begin
                                    if (bus.wstrb[0]) cs_q <= bus.wdata[0];
                                end
                                default: ;
                            endcase
                        end

                        if (bus.wlast) begin
                            w_state <= W_RESP;
                        end else begin
                            w_addr_q <= w_addr_q + 32'd4;
                        end
                    end
                end
                W_RESP: begin
                    if (bus.bvalid && bus.bready) begin
                        w_state <= W_IDLE;
                    end
                end
                default: w_state <= W_IDLE;
            endcase
        end
    end

endmodule
