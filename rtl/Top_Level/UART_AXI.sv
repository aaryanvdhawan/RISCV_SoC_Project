`timescale 1ns/1ps

// ============================================================================
// UART_AXI - Full-Duplex 8N1 UART with TX/RX FIFOs (AXI4 Slave)
// Address Map (64 KB window @ 0x1000_0000):
//   +0x00 : TXDATA   (W: push byte to TX FIFO; R: {tx_full, 31'h0})
//   +0x04 : RXDATA   (R: {rx_empty, 23'h0, rx_byte}, pops RX FIFO on read)
//   +0x08 : STATUS   (R: [0]=tx_full, [1]=tx_empty, [2]=rx_valid,
//                        [3]=rx_full, [4]=tx_busy, [5]=rx_overrun; W1C bit 5)
//   +0x0C : BAUD_DIV (RW: [15:0] cycles-per-bit minus 1; reset 16'd867)
//   +0x10 : CTRL     (RW: [0]=tx_en, [1]=rx_en, [2]=tx_irq_en,
//                         [3]=rx_irq_en, [4]=loopback)
// ============================================================================
module UART_AXI #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int FIFO_DEPTH = 16
) (
    input  logic clk,
    input  logic reset,

    axi4_if.slave bus,

    output logic uart_tx,
    input  logic uart_rx,
    output logic uart_irq
);

    localparam int PTR_W = $clog2(FIFO_DEPTH);

    // ------------------------------------------------------------------------
    // Control, Baud & Status Registers
    // ------------------------------------------------------------------------
    logic [15:0] baud_div_q;
    logic [4:0]  ctrl_q;       // [0]=tx_en, [1]=rx_en, [2]=tx_irq_en, [3]=rx_irq_en, [4]=loopback
    logic        rx_overrun_q;

    logic ctrl_tx_en, ctrl_rx_en, ctrl_tx_irq_en, ctrl_rx_irq_en, ctrl_loopback;
    assign ctrl_tx_en     = ctrl_q[0];
    assign ctrl_rx_en     = ctrl_q[1];
    assign ctrl_tx_irq_en = ctrl_q[2];
    assign ctrl_rx_irq_en = ctrl_q[3];
    assign ctrl_loopback  = ctrl_q[4];

    // ------------------------------------------------------------------------
    // TX & RX FIFOs
    // ------------------------------------------------------------------------
    logic [7:0]     tx_fifo [0:FIFO_DEPTH-1];
    logic [PTR_W:0] tx_wr_ptr_q, tx_rd_ptr_q;
    logic           tx_empty, tx_full;

    assign tx_empty = (tx_wr_ptr_q == tx_rd_ptr_q);
    assign tx_full  = (tx_wr_ptr_q[PTR_W] != tx_rd_ptr_q[PTR_W]) &&
                      (tx_wr_ptr_q[PTR_W-1:0] == tx_rd_ptr_q[PTR_W-1:0]);

    logic [7:0]     rx_fifo [0:FIFO_DEPTH-1];
    logic [PTR_W:0] rx_wr_ptr_q, rx_rd_ptr_q;
    logic           rx_empty, rx_full;

    assign rx_empty = (rx_wr_ptr_q == rx_rd_ptr_q);
    assign rx_full  = (rx_wr_ptr_q[PTR_W] != rx_rd_ptr_q[PTR_W]) &&
                      (rx_wr_ptr_q[PTR_W-1:0] == rx_rd_ptr_q[PTR_W-1:0]);

    // ------------------------------------------------------------------------
    // UART TX Engine (8N1)
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { TX_IDLE, TX_START, TX_DATA, TX_STOP } tx_state_t;
    tx_state_t   tx_state;
    logic [7:0]  tx_shift_q;
    logic [2:0]  tx_bit_cnt_q;
    logic [15:0] tx_clk_cnt_q;
    logic        tx_busy;

    assign tx_busy = (tx_state != TX_IDLE);

    always_comb begin
        case (tx_state)
            TX_START: uart_tx = 1'b0;
            TX_DATA:  uart_tx = tx_shift_q[0];
            default:  uart_tx = 1'b1; // TX_IDLE & TX_STOP
        endcase
    end

    // ------------------------------------------------------------------------
    // UART RX Engine (8N1, 2-FF Synchronizer)
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { RX_IDLE, RX_START, RX_DATA, RX_STOP } rx_state_t;
    rx_state_t   rx_state;
    logic        rx_sync1_q, rx_sync2_q;
    logic [7:0]  rx_shift_q;
    logic [2:0]  rx_bit_cnt_q;
    logic [15:0] rx_clk_cnt_q;
    logic        rx_line_in;

    assign rx_line_in = ctrl_loopback ? uart_tx : uart_rx;

    // Interrupt output
    assign uart_irq = (ctrl_tx_irq_en && tx_empty) || (ctrl_rx_irq_en && !rx_empty);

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
            14'h0000: read_reg_comb = {tx_full, 31'h0};
            14'h0001: read_reg_comb = {rx_empty, 23'h0, (rx_empty ? 8'h0 : rx_fifo[rx_rd_ptr_q[PTR_W-1:0]])};
            14'h0002: read_reg_comb = {26'h0, rx_overrun_q, tx_busy, rx_full, !rx_empty, tx_empty, tx_full};
            14'h0003: read_reg_comb = {16'h0, baud_div_q};
            14'h0004: read_reg_comb = {27'h0, ctrl_q};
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
    logic _unused_uart;
    assign _unused_uart = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0],
                            bus.awlen, bus.wdata[31:16], bus.wstrb[3:2]};

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------
    logic axi_tx_push;
    logic axi_rx_pop;
    logic tx_engine_pop;
    logic rx_engine_push;
    logic [7:0] rx_push_byte;

    assign axi_tx_push = (w_state == W_DATA) && bus.wvalid && bus.wready &&
                         (w_addr_q[15:2] == 14'h0000) && bus.wstrb[0] && !tx_full;
    assign axi_rx_pop  = (r_state == R_DATA) && bus.rvalid && bus.rready &&
                         (r_addr_q[15:2] == 14'h0001) && !rx_empty;
    assign tx_engine_pop = (tx_state == TX_IDLE) && ctrl_tx_en && !tx_empty;
    assign rx_engine_push = (rx_state == RX_STOP) && (rx_clk_cnt_q == 16'd0) && (rx_sync2_q == 1'b1);
    assign rx_push_byte   = rx_shift_q;

    always_ff @(posedge clk) begin
        if (reset) begin
            r_state      <= R_IDLE;
            r_addr_q     <= '0;
            r_len_q      <= 8'd0;
            r_beat_q     <= 8'd0;
            r_rdata_q    <= 32'h0;

            w_state      <= W_IDLE;
            w_addr_q     <= '0;

            baud_div_q   <= 16'd867; // 115200 baud @ 100 MHz
            ctrl_q       <= 5'h0;
            rx_overrun_q <= 1'b0;

            tx_wr_ptr_q  <= '0;
            tx_rd_ptr_q  <= '0;
            rx_wr_ptr_q  <= '0;
            rx_rd_ptr_q  <= '0;

            tx_state     <= TX_IDLE;
            tx_shift_q   <= 8'h0;
            tx_bit_cnt_q <= 3'd0;
            tx_clk_cnt_q <= 16'd0;

            rx_state     <= RX_IDLE;
            rx_sync1_q   <= 1'b1;
            rx_sync2_q   <= 1'b1;
            rx_shift_q   <= 8'h0;
            rx_bit_cnt_q <= 3'd0;
            rx_clk_cnt_q <= 16'd0;
        end else begin
            // 2-FF RX input synchronizer
            rx_sync1_q <= rx_line_in;
            rx_sync2_q <= rx_sync1_q;

            // TX FIFO push/pop
            if (axi_tx_push) begin
                tx_fifo[tx_wr_ptr_q[PTR_W-1:0]] <= bus.wdata[7:0];
                tx_wr_ptr_q <= tx_wr_ptr_q + {{PTR_W{1'b0}}, 1'b1};
`ifdef UART_SIM_PRINT
                $write("%c", bus.wdata[7:0]);
`endif
            end

            if (tx_engine_pop) begin
                tx_rd_ptr_q <= tx_rd_ptr_q + {{PTR_W{1'b0}}, 1'b1};
            end

            // RX FIFO push/pop
            if (rx_engine_push) begin
                if (!rx_full) begin
                    rx_fifo[rx_wr_ptr_q[PTR_W-1:0]] <= rx_push_byte;
                    rx_wr_ptr_q <= rx_wr_ptr_q + {{PTR_W{1'b0}}, 1'b1};
                end else begin
                    rx_overrun_q <= 1'b1;
                end
            end

            if (axi_rx_pop) begin
                rx_rd_ptr_q <= rx_rd_ptr_q + {{PTR_W{1'b0}}, 1'b1};
            end

            // UART TX FSM
            case (tx_state)
                TX_IDLE: begin
                    if (ctrl_tx_en && !tx_empty) begin
                        tx_shift_q   <= tx_fifo[tx_rd_ptr_q[PTR_W-1:0]];
                        tx_bit_cnt_q <= 3'd0;
                        tx_clk_cnt_q <= baud_div_q;
                        tx_state     <= TX_START;
                    end
                end
                TX_START: begin
                    if (tx_clk_cnt_q == 16'd0) begin
                        tx_clk_cnt_q <= baud_div_q;
                        tx_state     <= TX_DATA;
                    end else begin
                        tx_clk_cnt_q <= tx_clk_cnt_q - 16'd1;
                    end
                end
                TX_DATA: begin
                    if (tx_clk_cnt_q == 16'd0) begin
                        tx_shift_q   <= {1'b0, tx_shift_q[7:1]};
                        tx_clk_cnt_q <= baud_div_q;
                        if (tx_bit_cnt_q == 3'd7) begin
                            tx_state <= TX_STOP;
                        end else begin
                            tx_bit_cnt_q <= tx_bit_cnt_q + 3'd1;
                        end
                    end else begin
                        tx_clk_cnt_q <= tx_clk_cnt_q - 16'd1;
                    end
                end
                TX_STOP: begin
                    if (tx_clk_cnt_q == 16'd0) begin
                        tx_state <= TX_IDLE;
                    end else begin
                        tx_clk_cnt_q <= tx_clk_cnt_q - 16'd1;
                    end
                end
                default: tx_state <= TX_IDLE;
            endcase

            // UART RX FSM
            case (rx_state)
                RX_IDLE: begin
                    if (ctrl_rx_en && (rx_sync2_q == 1'b0)) begin
                        rx_bit_cnt_q <= 3'd0;
                        if (baud_div_q == 16'd0) begin
                            rx_clk_cnt_q <= 16'd0;
                            rx_state     <= RX_DATA;
                        end else begin
                            rx_clk_cnt_q <= {1'b0, baud_div_q[15:1]};
                            rx_state     <= RX_START;
                        end
                    end
                end
                RX_START: begin
                    if (rx_clk_cnt_q == 16'd0) begin
                        if (rx_sync2_q == 1'b0) begin
                            rx_clk_cnt_q <= baud_div_q;
                            rx_bit_cnt_q <= 3'd0;
                            rx_state     <= RX_DATA;
                        end else begin
                            rx_state <= RX_IDLE; // False start glitch
                        end
                    end else begin
                        rx_clk_cnt_q <= rx_clk_cnt_q - 16'd1;
                    end
                end
                RX_DATA: begin
                    if (rx_clk_cnt_q == 16'd0) begin
                        rx_shift_q   <= {rx_sync2_q, rx_shift_q[7:1]};
                        rx_clk_cnt_q <= baud_div_q;
                        if (rx_bit_cnt_q == 3'd7) begin
                            rx_state <= RX_STOP;
                        end else begin
                            rx_bit_cnt_q <= rx_bit_cnt_q + 3'd1;
                        end
                    end else begin
                        rx_clk_cnt_q <= rx_clk_cnt_q - 16'd1;
                    end
                end
                RX_STOP: begin
                    if (rx_clk_cnt_q == 16'd0) begin
                        rx_state <= RX_IDLE;
                    end else begin
                        rx_clk_cnt_q <= rx_clk_cnt_q - 16'd1;
                    end
                end
                default: rx_state <= RX_IDLE;
            endcase

            // AXI Read FSM (registers r_rdata_q on AR handshake & non-last beat advance for AXI4 A3.2.1 stability)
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

            // AXI Write FSM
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
                                14'h0002: begin
                                    if (bus.wstrb[0] && bus.wdata[5]) begin
                                        rx_overrun_q <= 1'b0;
                                    end
                                end
                                14'h0003: begin
                                    if (bus.wstrb[0]) baud_div_q[7:0]  <= bus.wdata[7:0];
                                    if (bus.wstrb[1]) baud_div_q[15:8] <= bus.wdata[15:8];
                                end
                                14'h0004: begin
                                    if (bus.wstrb[0]) ctrl_q <= bus.wdata[4:0];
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
