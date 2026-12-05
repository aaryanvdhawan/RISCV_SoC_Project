`timescale 1ns/1ps

// ============================================================================
// GPIO_AXI_core - Flat-Port 32-Bit General-Purpose I/O Controller
// Address Map (64 KB window @ 0x1001_0000):
//   +0x00 : DATA_IN    (RO: 2-FF synchronized gpio_in[31:0])
//   +0x04 : DATA_OUT   (RW: drives gpio_out[31:0])
//   +0x08 : DIR        (RW: 1=output, 0=input; drives gpio_oe[31:0])
//   +0x0C : IRQ_EN     (RW: per-pin interrupt enable mask)
//   +0x10 : IRQ_RISE   (RW: per-pin rising-edge detect enable)
//   +0x14 : IRQ_FALL   (RW: per-pin falling-edge detect enable)
//   +0x18 : IRQ_STATUS (R/W1C: sticky per-pin edge-detected IRQ status)
// ============================================================================
module GPIO_AXI_core #(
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
    input  logic                      s_axi_bready,

    // External GPIO Pins & Interrupt
    input  logic [31:0]               gpio_in,
    output logic [31:0]               gpio_out,
    output logic [31:0]               gpio_oe,
    output logic                      gpio_irq
);

    // ------------------------------------------------------------------------
    // Architectural & Synchronizer Registers
    // ------------------------------------------------------------------------
    logic [31:0] gpio_in_sync1_q;
    logic [31:0] gpio_in_q;
    logic [31:0] gpio_in_prev_q;

    logic [31:0] data_out_q;
    logic [31:0] dir_q;
    logic [31:0] irq_en_q;
    logic [31:0] irq_rise_q;
    logic [31:0] irq_fall_q;
    logic [31:0] irq_status_q;

    logic [31:0] rise_events;
    logic [31:0] fall_events;
    logic [31:0] edge_events;

    assign gpio_out    = data_out_q;
    assign gpio_oe     = dir_q;
    assign rise_events = (gpio_in_q & ~gpio_in_prev_q) & irq_rise_q;
    assign fall_events = (~gpio_in_q & gpio_in_prev_q) & irq_fall_q;
    assign edge_events = rise_events | fall_events;
    assign gpio_irq    = |(irq_status_q & irq_en_q);

    // ------------------------------------------------------------------------
    // AXI4 Read Channel FSM (supports single-beat & INCR burst)
    // ------------------------------------------------------------------------
    typedef enum logic { R_IDLE, R_DATA } r_state_t;
    r_state_t r_state;

    logic [ADDR_WIDTH-1:0] r_addr_q;
    logic [7:0]            r_len_q;
    logic [7:0]            r_beat_q;

    assign s_axi_arready = (r_state == R_IDLE);
    assign s_axi_rvalid  = (r_state == R_DATA);
    assign s_axi_rlast   = (r_state == R_DATA) && (r_beat_q == r_len_q);
    assign s_axi_rresp   = 2'b00; // OKAY

    always_comb begin
        s_axi_rdata = 32'h0;
        if (r_state == R_DATA) begin
            unique case (r_addr_q[15:2])
                14'h0000: s_axi_rdata = gpio_in_q;
                14'h0001: s_axi_rdata = data_out_q;
                14'h0002: s_axi_rdata = dir_q;
                14'h0003: s_axi_rdata = irq_en_q;
                14'h0004: s_axi_rdata = irq_rise_q;
                14'h0005: s_axi_rdata = irq_fall_q;
                14'h0006: s_axi_rdata = irq_status_q;
                default:  s_axi_rdata = 32'h0;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // AXI4 Write Channel FSM (supports single-beat & INCR burst with wstrb)
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { W_IDLE, W_DATA, W_RESP } w_state_t;
    w_state_t w_state;

    logic [ADDR_WIDTH-1:0] w_addr_q;

    assign s_axi_awready = (w_state == W_IDLE);
    assign s_axi_wready  = (w_state == W_DATA);
    assign s_axi_bvalid  = (w_state == W_RESP);
    assign s_axi_bresp   = 2'b00; // OKAY

    function automatic logic [31:0] apply_wstrb(
        input logic [31:0] old_val,
        input logic [31:0] new_val,
        input logic [3:0]  strb
    );
        apply_wstrb = old_val;
        if (strb[0]) apply_wstrb[7:0]   = new_val[7:0];
        if (strb[1]) apply_wstrb[15:8]  = new_val[15:8];
        if (strb[2]) apply_wstrb[23:16] = new_val[23:16];
        if (strb[3]) apply_wstrb[31:24] = new_val[31:24];
    endfunction

    function automatic logic [31:0] w1c_mask(
        input logic [31:0] wdata,
        input logic [3:0]  strb
    );
        w1c_mask = 32'h0;
        if (strb[0]) w1c_mask[7:0]   = wdata[7:0];
        if (strb[1]) w1c_mask[15:8]  = wdata[15:8];
        if (strb[2]) w1c_mask[23:16] = wdata[23:16];
        if (strb[3]) w1c_mask[31:24] = wdata[31:24];
    endfunction

    // Unused upper address / burst config bits
    logic _unused_gpio;
    assign _unused_gpio = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0], s_axi_awlen};

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------
    logic [31:0] clear_mask;

    always_comb begin
        clear_mask = 32'h0;
        if ((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (w_addr_q[15:2] == 14'h0006)) begin
            clear_mask = w1c_mask(s_axi_wdata, s_axi_wstrb);
        end
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            r_state         <= R_IDLE;
            r_addr_q        <= '0;
            r_len_q         <= 8'd0;
            r_beat_q        <= 8'd0;

            w_state         <= W_IDLE;
            w_addr_q        <= '0;

            gpio_in_sync1_q <= 32'h0;
            gpio_in_q       <= 32'h0;
            gpio_in_prev_q  <= 32'h0;

            data_out_q      <= 32'h0;
            dir_q           <= 32'h0;
            irq_en_q        <= 32'h0;
            irq_rise_q      <= 32'h0;
            irq_fall_q      <= 32'h0;
            irq_status_q    <= 32'h0;
        end else begin
            // 2-FF input synchronizer + edge history
            gpio_in_sync1_q <= gpio_in;
            gpio_in_q       <= gpio_in_sync1_q;
            gpio_in_prev_q  <= gpio_in_q;

            // Update sticky IRQ status (W1C clear + latch any new edges)
            irq_status_q    <= (irq_status_q & ~clear_mask) | edge_events;

            // Read FSM
            case (r_state)
                R_IDLE: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        r_addr_q <= s_axi_araddr;
                        r_len_q  <= s_axi_arlen;
                        r_beat_q <= 8'd0;
                        r_state  <= R_DATA;
                    end
                end
                R_DATA: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        if (r_beat_q == r_len_q) begin
                            r_state <= R_IDLE;
                        end else begin
                            r_beat_q <= r_beat_q + 8'd1;
                            r_addr_q <= r_addr_q + 32'd4;
                        end
                    end
                end
                default: r_state <= R_IDLE;
            endcase

            // Write FSM
            case (w_state)
                W_IDLE: begin
                    if (s_axi_awvalid && s_axi_awready) begin
                        w_addr_q <= s_axi_awaddr;
                        w_state  <= W_DATA;
                    end
                end
                W_DATA: begin
                    if (s_axi_wvalid && s_axi_wready) begin
                        if (|s_axi_wstrb) begin
                            unique case (w_addr_q[15:2])
                                14'h0001: data_out_q <= apply_wstrb(data_out_q, s_axi_wdata, s_axi_wstrb);
                                14'h0002: dir_q      <= apply_wstrb(dir_q,      s_axi_wdata, s_axi_wstrb);
                                14'h0003: irq_en_q   <= apply_wstrb(irq_en_q,   s_axi_wdata, s_axi_wstrb);
                                14'h0004: irq_rise_q <= apply_wstrb(irq_rise_q, s_axi_wdata, s_axi_wstrb);
                                14'h0005: irq_fall_q <= apply_wstrb(irq_fall_q, s_axi_wdata, s_axi_wstrb);
                                default: ;
                            endcase
                        end

                        if (s_axi_wlast) begin
                            w_state <= W_RESP;
                        end else begin
                            w_addr_q <= w_addr_q + 32'd4;
                        end
                    end
                end
                W_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        w_state <= W_IDLE;
                    end
                end
                default: w_state <= W_IDLE;
            endcase
        end
    end

`ifdef FORMAL
    // Inductive invariants internal to GPIO_AXI_core
    logic f_past_valid_core;
    initial f_past_valid_core = 1'b0;

    always @(posedge clk) begin
        f_past_valid_core <= 1'b1;
        if (!reset) begin
            // 1. Output & interrupt combinational consistency
            assert(gpio_out == data_out_q);
            assert(gpio_oe  == dir_q);
            assert(gpio_irq == |(irq_status_q & irq_en_q));
            assert(s_axi_rresp == 2'b00);
            assert(s_axi_bresp == 2'b00);

            // 2. FSM encoding validity
            assert(w_state != 2'b11);

            // 3. 1-step transition invariants (inductive at depth 1)
            if (f_past_valid_core && !$past(reset)) begin
                // 2-FF input synchronizer & edge history exactness
                assert(gpio_in_sync1_q == $past(gpio_in));
                assert(gpio_in_q       == $past(gpio_in_sync1_q));
                assert(gpio_in_prev_q  == $past(gpio_in_q));

                // Sticky IRQ status: W1C clear + new edges (new edge wins same-cycle race)
                assert(irq_status_q == (($past(irq_status_q) & ~$past(clear_mask)) | $past(edge_events)));

                // Zero-strobe writes never mutate RW registers or clear IRQ_STATUS
                if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (s_axi_wstrb == 4'h0))) begin
                    assert(data_out_q == $past(data_out_q));
                    assert(dir_q      == $past(dir_q));
                    assert(irq_en_q   == $past(irq_en_q));
                    assert(irq_rise_q == $past(irq_rise_q));
                    assert(irq_fall_q == $past(irq_fall_q));
                end

                // DATA_IN (+0x00) is strictly read-only
                if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (w_addr_q[15:2] == 14'h0000))) begin
                    assert(data_out_q == $past(data_out_q));
                    assert(dir_q      == $past(dir_q));
                    assert(irq_en_q   == $past(irq_en_q));
                end
            end
        end
    end
`endif

endmodule

`ifndef FORMAL
// ============================================================================
// GPIO_AXI - axi4_if.slave Wrapper around GPIO_AXI_core
// ============================================================================
module GPIO_AXI #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic        clk,
    input  logic        reset,

    axi4_if.slave       bus,

    input  logic [31:0] gpio_in,
    output logic [31:0] gpio_out,
    output logic [31:0] gpio_oe,
    output logic        gpio_irq
);

    GPIO_AXI_core #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH)
    ) u_core (
        .clk           (clk),
        .reset         (reset),
        .s_axi_araddr  (bus.araddr),
        .s_axi_arlen   (bus.arlen),
        .s_axi_arvalid (bus.arvalid),
        .s_axi_arready (bus.arready),
        .s_axi_rdata   (bus.rdata),
        .s_axi_rlast   (bus.rlast),
        .s_axi_rvalid  (bus.rvalid),
        .s_axi_rready  (bus.rready),
        .s_axi_rresp   (bus.rresp),
        .s_axi_awaddr  (bus.awaddr),
        .s_axi_awlen   (bus.awlen),
        .s_axi_awvalid (bus.awvalid),
        .s_axi_awready (bus.awready),
        .s_axi_wdata   (bus.wdata),
        .s_axi_wlast   (bus.wlast),
        .s_axi_wvalid  (bus.wvalid),
        .s_axi_wready  (bus.wready),
        .s_axi_wstrb   (bus.wstrb),
        .s_axi_bresp   (bus.bresp),
        .s_axi_bvalid  (bus.bvalid),
        .s_axi_bready  (bus.bready),
        .gpio_in       (gpio_in),
        .gpio_out      (gpio_out),
        .gpio_oe       (gpio_oe),
        .gpio_irq      (gpio_irq)
    );

endmodule
`endif
