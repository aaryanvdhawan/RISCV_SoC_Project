`timescale 1ns/1ps

// ============================================================================
// Timer_AXI_core - Flat-Port 32-Bit General-Purpose Timer / PWM Peripheral
// Address Map (64 KB window @ 0x1002_0000):
//   +0x00 : CTRL      (RW: [0]=en, [1]=auto_reload, [2]=irq_en, [3]=pwm_en)
//   +0x04 : PRESCALER (RW: 32-bit prescaler; ticks every prescaler + 1 cycles)
//   +0x08 : COUNT     (RW: 32-bit up-counter)
//   +0x0C : COMPARE   (RW: 32-bit match/period threshold; reset 0xFFFF_FFFF)
//   +0x10 : STATUS    (R/W1C: [0]=match_flag)
//   +0x14 : PWM_DUTY  (RW: 32-bit PWM duty threshold; pwm_out = en & pwm_en & (count < pwm_duty))
// ============================================================================
module Timer_AXI_core #(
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

    // Timer / PWM Outputs
    output logic                      pwm_out,
    output logic                      timer_irq
);

    // ------------------------------------------------------------------------
    // Architectural Registers
    // ------------------------------------------------------------------------
    logic [3:0]  ctrl_q;         // [0]=en, [1]=auto_reload, [2]=irq_en, [3]=pwm_en
    logic [31:0] prescaler_q;
    logic [31:0] presc_cnt_q;
    logic [31:0] count_q;
    logic [31:0] compare_q;
    logic        status_match_q;
    logic [31:0] pwm_duty_q;

    assign pwm_out   = ctrl_q[3] && ctrl_q[0] && (count_q < pwm_duty_q);
    assign timer_irq = status_match_q && ctrl_q[2];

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
                14'h0000: s_axi_rdata = {28'h0, ctrl_q};
                14'h0001: s_axi_rdata = prescaler_q;
                14'h0002: s_axi_rdata = count_q;
                14'h0003: s_axi_rdata = compare_q;
                14'h0004: s_axi_rdata = {31'h0, status_match_q};
                14'h0005: s_axi_rdata = pwm_duty_q;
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

    // Unused upper address / burst config bits
    logic _unused_timer;
    assign _unused_timer = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0], s_axi_awlen};

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------
    logic timer_tick;
    logic timer_match;
    logic w1c_match;

    assign timer_tick  = ctrl_q[0] && (presc_cnt_q >= prescaler_q);
    assign timer_match = timer_tick && (count_q >= compare_q);
    assign w1c_match   = (w_state == W_DATA) && s_axi_wvalid && s_axi_wready &&
                         (w_addr_q[15:2] == 14'h0004) && s_axi_wstrb[0] && s_axi_wdata[0];

    always_ff @(posedge clk) begin
        if (reset) begin
            r_state        <= R_IDLE;
            r_addr_q       <= '0;
            r_len_q        <= 8'd0;
            r_beat_q       <= 8'd0;

            w_state        <= W_IDLE;
            w_addr_q       <= '0;

            ctrl_q         <= 4'h0;
            prescaler_q    <= 32'h0;
            presc_cnt_q    <= 32'h0;
            count_q        <= 32'h0;
            compare_q      <= 32'hFFFF_FFFF;
            status_match_q <= 1'b0;
            pwm_duty_q     <= 32'h0;
        end else begin
            // Default status update (W1C clear, overridden if match occurs this cycle)
            status_match_q <= (status_match_q && !w1c_match) || timer_match;

            // Timer Prescaler & Counter Update
            if (ctrl_q[0]) begin
                if (presc_cnt_q >= prescaler_q) begin
                    presc_cnt_q <= 32'h0;
                    if (count_q >= compare_q) begin
                        if (ctrl_q[1]) begin
                            count_q <= 32'h0; // Auto-reload
                        end else begin
                            ctrl_q[0] <= 1'b0; // One-shot stop
                        end
                    end else begin
                        count_q <= count_q + 32'd1;
                    end
                end else begin
                    presc_cnt_q <= presc_cnt_q + 32'd1;
                end
            end else begin
                presc_cnt_q <= 32'h0;
            end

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

            // Write FSM (register writes override timer tick updates on same cycle)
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
                                14'h0000: begin
                                    if (s_axi_wstrb[0]) ctrl_q <= s_axi_wdata[3:0];
                                end
                                14'h0001: begin
                                    prescaler_q <= apply_wstrb(prescaler_q, s_axi_wdata, s_axi_wstrb);
                                    presc_cnt_q <= 32'h0;
                                end
                                14'h0002: count_q    <= apply_wstrb(count_q,    s_axi_wdata, s_axi_wstrb);
                                14'h0003: compare_q  <= apply_wstrb(compare_q,  s_axi_wdata, s_axi_wstrb);
                                14'h0005: pwm_duty_q <= apply_wstrb(pwm_duty_q, s_axi_wdata, s_axi_wstrb);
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
    logic f_past_valid_core;
    initial f_past_valid_core = 1'b0;

    always @(posedge clk) begin
        f_past_valid_core <= 1'b1;
        if (!reset) begin
            // 1. Combinational output & FSM invariants
            assert(pwm_out   == (ctrl_q[3] && ctrl_q[0] && (count_q < pwm_duty_q)));
            assert(timer_irq == (status_match_q && ctrl_q[2]));
            assert(s_axi_rresp == 2'b00);
            assert(s_axi_bresp == 2'b00);
            assert(w_state != 2'b11);

            // 2. 1-step inductive transition invariants
            if (f_past_valid_core && !$past(reset)) begin
                // STATUS W1C vs. simultaneous timer_match (match wins collision)
                assert(status_match_q == (($past(status_match_q) && !$past(w1c_match)) || $past(timer_match)));

                // Disabled timer holds presc_cnt at 0 and does not advance count unless written
                if (!$past(ctrl_q[0])) begin
                    assert(presc_cnt_q == 32'h0);
                    if (!$past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (|s_axi_wstrb) && (w_addr_q[15:2] == 14'h0002))) begin
                        assert(count_q == $past(count_q));
                    end
                end

                // Zero-strobe writes never mutate RW registers or clear status_match_q
                if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (s_axi_wstrb == 4'h0))) begin
                    assert(prescaler_q == $past(prescaler_q));
                    assert(compare_q   == $past(compare_q));
                    assert(pwm_duty_q  == $past(pwm_duty_q));
                end

                // PRESCALER write resets presc_cnt_q to 0 and applies wstrb
                if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (|s_axi_wstrb) && (w_addr_q[15:2] == 14'h0001))) begin
                    assert(prescaler_q == apply_wstrb($past(prescaler_q), $past(s_axi_wdata), $past(s_axi_wstrb)));
                    assert(presc_cnt_q == 32'h0);
                end

                // Auto-reload vs. one-shot behavior on match (when no concurrent CTRL/COUNT write)
                if ($past(timer_match) &&
                    !$past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (|s_axi_wstrb) &&
                           ((w_addr_q[15:2] == 14'h0000) || (w_addr_q[15:2] == 14'h0002)))) begin
                    if ($past(ctrl_q[1])) begin
                        assert(count_q == 32'h0);
                        assert(ctrl_q[0] == 1'b1);
                    end else begin
                        assert(ctrl_q[0] == 1'b0);
                    end
                end
            end
        end
    end
`endif

endmodule

`ifndef FORMAL
// ============================================================================
// Timer_AXI - axi4_if.slave Wrapper around Timer_AXI_core
// ============================================================================
module Timer_AXI #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic clk,
    input  logic reset,

    axi4_if.slave bus,

    output logic pwm_out,
    output logic timer_irq
);

    Timer_AXI_core #(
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
        .pwm_out       (pwm_out),
        .timer_irq     (timer_irq)
    );

endmodule
`endif
