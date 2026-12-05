`timescale 1ns/1ps

// ============================================================================
// Timer_AXI - 32-Bit General-Purpose Timer / PWM Peripheral (AXI4 Slave)
// Address Map (64 KB window @ 0x1002_0000):
//   +0x00 : CTRL      (RW: [0]=en, [1]=auto_reload, [2]=irq_en, [3]=pwm_en)
//   +0x04 : PRESCALER (RW: 32-bit prescaler; ticks every prescaler + 1 cycles)
//   +0x08 : COUNT     (RW: 32-bit up-counter)
//   +0x0C : COMPARE   (RW: 32-bit match/period threshold; reset 0xFFFF_FFFF)
//   +0x10 : STATUS    (R/W1C: [0]=match_flag)
//   +0x14 : PWM_DUTY  (RW: 32-bit PWM duty threshold; pwm_out = en & pwm_en & (count < pwm_duty))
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

    assign bus.arready = (r_state == R_IDLE);
    assign bus.rvalid  = (r_state == R_DATA);
    assign bus.rlast   = (r_state == R_DATA) && (r_beat_q == r_len_q);
    assign bus.rresp   = 2'b00; // OKAY

    always_comb begin
        bus.rdata = 32'h0;
        if (r_state == R_DATA) begin
            unique case (r_addr_q[15:2])
                14'h0000: bus.rdata = {28'h0, ctrl_q};
                14'h0001: bus.rdata = prescaler_q;
                14'h0002: bus.rdata = count_q;
                14'h0003: bus.rdata = compare_q;
                14'h0004: bus.rdata = {31'h0, status_match_q};
                14'h0005: bus.rdata = pwm_duty_q;
                default:  bus.rdata = 32'h0;
            endcase
        end
    end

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

    function automatic logic [31:0] apply_wstrb(
        input logic [31:0] old_val,
        input logic [31:0] new_val,
        input logic [3:0]  strb
    );
        logic [31:0] res;
        res = old_val;
        if (strb[0]) res[7:0]   = new_val[7:0];
        if (strb[1]) res[15:8]  = new_val[15:8];
        if (strb[2]) res[23:16] = new_val[23:16];
        if (strb[3]) res[31:24] = new_val[31:24];
        return res;
    endfunction

    // Unused upper address / burst config bits
    logic _unused_timer;
    assign _unused_timer = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0], bus.awlen};

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------
    logic        timer_tick;
    logic        timer_match;
    logic        w1c_match;

    assign timer_tick  = ctrl_q[0] && (presc_cnt_q >= prescaler_q);
    assign timer_match = timer_tick && (count_q >= compare_q);
    assign w1c_match   = (w_state == W_DATA) && bus.wvalid && bus.wready &&
                         (w_addr_q[15:2] == 14'h0004) && bus.wstrb[0] && bus.wdata[0];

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
                    if (bus.arvalid && bus.arready) begin
                        r_addr_q <= bus.araddr;
                        r_len_q  <= bus.arlen;
                        r_beat_q <= 8'd0;
                        r_state  <= R_DATA;
                    end
                end
                R_DATA: begin
                    if (bus.rvalid && bus.rready) begin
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
                                    if (bus.wstrb[0]) ctrl_q <= bus.wdata[3:0];
                                end
                                14'h0001: begin
                                    prescaler_q <= apply_wstrb(prescaler_q, bus.wdata, bus.wstrb);
                                    presc_cnt_q <= 32'h0;
                                end
                                14'h0002: count_q    <= apply_wstrb(count_q,    bus.wdata, bus.wstrb);
                                14'h0003: compare_q  <= apply_wstrb(compare_q,  bus.wdata, bus.wstrb);
                                14'h0005: pwm_duty_q <= apply_wstrb(pwm_duty_q, bus.wdata, bus.wstrb);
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
