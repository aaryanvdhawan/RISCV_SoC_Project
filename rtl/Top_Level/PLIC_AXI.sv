`timescale 1ns/1ps

// ============================================================================
// PLIC_AXI_core - Flat-Port RISC-V Platform-Level Interrupt Controller
// Address Map (16 MB window @ 0x0C00_0000):
//   +0x000004..+0x000020 : Source 1..NUM_SOURCES priority (RW, 3-bit 0..7)
//   +0x001000            : Interrupt pending bitmap (RO, bit i = source i)
//   +0x002000            : Context 0 (M-mode) enable bitmap (RW)
//   +0x002080            : Context 1 (S-mode) enable bitmap (RW)
//   +0x200000            : Context 0 (M-mode) priority threshold (RW, 3-bit)
//   +0x200004            : Context 0 (M-mode) claim (R) / complete (W)
//   +0x201000            : Context 1 (S-mode) priority threshold (RW, 3-bit)
//   +0x201004            : Context 1 (S-mode) claim (R) / complete (W)
// ============================================================================
module PLIC_AXI_core #(
    parameter int NUM_SOURCES = 8,
    parameter int ADDR_WIDTH  = 32,
    parameter int DATA_WIDTH  = 32
) (
    input  logic                   clk,
    input  logic                   reset,

    // Flat AXI4 Slave Interface
    input  logic [ADDR_WIDTH-1:0]  s_axi_araddr,
    input  logic [7:0]             s_axi_arlen,
    input  logic                   s_axi_arvalid,
    output logic                   s_axi_arready,
    output logic [DATA_WIDTH-1:0]  s_axi_rdata,
    output logic                   s_axi_rlast,
    output logic                   s_axi_rvalid,
    input  logic                   s_axi_rready,
    output logic [1:0]             s_axi_rresp,
    input  logic [ADDR_WIDTH-1:0]  s_axi_awaddr,
    input  logic [7:0]             s_axi_awlen,
    input  logic                   s_axi_awvalid,
    output logic                   s_axi_awready,
    input  logic [DATA_WIDTH-1:0]  s_axi_wdata,
    input  logic                   s_axi_wlast,
    input  logic                   s_axi_wvalid,
    output logic                   s_axi_wready,
    input  logic [3:0]             s_axi_wstrb,
    output logic [1:0]             s_axi_bresp,
    output logic                   s_axi_bvalid,
    input  logic                   s_axi_bready,

    input  logic [NUM_SOURCES:1]   irq_src,
    output logic                   meip_irq, // Context 0: Hart 0 M-mode
    output logic                   seip_irq  // Context 1: Hart 0 S-mode
);

    localparam int ID_W = $clog2(NUM_SOURCES + 1);

    // ------------------------------------------------------------------------
    // Architectural Registers
    // ------------------------------------------------------------------------
    logic [2:0]             priority_q  [1:NUM_SOURCES];
    logic [NUM_SOURCES:1]   pending_q;
    logic [NUM_SOURCES:1]   in_flight_q;
    logic [NUM_SOURCES:1]   enable_q    [0:1];
    logic [2:0]             threshold_q [0:1];

    // ------------------------------------------------------------------------
    // Highest-Priority Pending & Enabled Arbitration (per context)
    // Ties break in favor of lowest source ID (1..NUM_SOURCES).
    // ------------------------------------------------------------------------
    logic [ID_W-1:0] best_id   [0:1];
    logic [2:0]      best_prio [0:1];

    always_comb begin
        for (int c = 0; c < 2; c++) begin
            best_id[c]   = '0;
            best_prio[c] = threshold_q[c];
            for (int i = 1; i <= NUM_SOURCES; i++) begin
                if (pending_q[i] && enable_q[c][i] && (priority_q[i] > best_prio[c])) begin
                    best_prio[c] = priority_q[i];
                    best_id[c]   = ID_W'(i);
                end
            end
        end
    end

    assign meip_irq = (best_id[0] != '0);
    assign seip_irq = (best_id[1] != '0);

    // ------------------------------------------------------------------------
    // AXI4 Read Channel FSM
    // ------------------------------------------------------------------------
    typedef enum logic { R_IDLE, R_DATA } r_state_t;
    r_state_t r_state;

    logic [ADDR_WIDTH-1:0] r_addr_q;
    logic [7:0]            r_len_q;
    logic [7:0]            r_beat_q;
    logic [31:0]           r_rdata_q;

    assign s_axi_arready = (r_state == R_IDLE);
    assign s_axi_rvalid  = (r_state == R_DATA);
    assign s_axi_rlast   = (r_state == R_DATA) && (r_beat_q == r_len_q);
    assign s_axi_rresp   = 2'b00; // OKAY
    assign s_axi_rdata   = r_rdata_q;

    logic [23:0] r_off;
    assign r_off = {r_addr_q[23:2], 2'b00};

    function automatic logic [31:0] read_reg_comb(input logic [23:0] off);
        if ((off >= 24'h000004) && (off <= 24'(NUM_SOURCES * 4))) begin
            read_reg_comb = {29'h0, priority_q[off[ID_W+1:2]]};
        end else begin
            case (off)
                24'h001000: read_reg_comb = {{(31-NUM_SOURCES){1'b0}}, pending_q, 1'b0};
                24'h002000: read_reg_comb = {{(31-NUM_SOURCES){1'b0}}, enable_q[0], 1'b0};
                24'h002080: read_reg_comb = {{(31-NUM_SOURCES){1'b0}}, enable_q[1], 1'b0};
                24'h200000: read_reg_comb = {29'h0, threshold_q[0]};
                24'h200004: read_reg_comb = {{(32-ID_W){1'b0}}, best_id[0]};
                24'h201000: read_reg_comb = {29'h0, threshold_q[1]};
                24'h201004: read_reg_comb = {{(32-ID_W){1'b0}}, best_id[1]};
                default:    read_reg_comb = 32'h0;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // AXI4 Write Channel FSM
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { W_IDLE, W_DATA, W_RESP } w_state_t;
    w_state_t w_state;

    logic [ADDR_WIDTH-1:0] w_addr_q;

    assign s_axi_awready = (w_state == W_IDLE);
    assign s_axi_wready  = (w_state == W_DATA);
    assign s_axi_bvalid  = (w_state == W_RESP);
    assign s_axi_bresp   = 2'b00; // OKAY

    logic [23:0] w_off;
    assign w_off = {w_addr_q[23:2], 2'b00};

    logic _unused_plic;
    assign _unused_plic = &{1'b0, r_addr_q[31:24], r_addr_q[1:0], w_addr_q[31:24], w_addr_q[1:0],
                            s_axi_awlen, s_axi_wstrb[3:2], best_prio[0], best_prio[1]};

    // ------------------------------------------------------------------------
    // Sequential State, Gateway & Register Updates
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            r_state   <= R_IDLE;
            r_addr_q  <= '0;
            r_len_q   <= 8'd0;
            r_beat_q  <= 8'd0;
            r_rdata_q <= 32'h0;

            w_state   <= W_IDLE;
            w_addr_q  <= '0;

            for (int i = 1; i <= NUM_SOURCES; i++) begin
                priority_q[i] <= 3'd0;
            end
            pending_q      <= '0;
            in_flight_q    <= '0;
            enable_q[0]    <= '0;
            enable_q[1]    <= '0;
            threshold_q[0] <= 3'd0;
            threshold_q[1] <= 3'd0;
        end else begin
            // 1. Interrupt Gateway: latch active irq_src[i] when not in_flight
            for (int i = 1; i <= NUM_SOURCES; i++) begin
                if (irq_src[i] && !in_flight_q[i]) begin
                    pending_q[i] <= 1'b1;
                end
            end

            // 2. Read FSM & Claim Side-Effect (fires once on rvalid && rready)
            case (r_state)
                R_IDLE: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        r_addr_q  <= s_axi_araddr;
                        r_len_q   <= s_axi_arlen;
                        r_beat_q  <= 8'd0;
                        r_rdata_q <= read_reg_comb({s_axi_araddr[23:2], 2'b00});
                        r_state   <= R_DATA;
                    end
                end
                R_DATA: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        if (((r_off == 24'h200004) || (r_off == 24'h201004)) &&
                            (r_rdata_q[ID_W-1:0] != '0) && (r_rdata_q[31:0] <= 32'(NUM_SOURCES))) begin
                            pending_q[r_rdata_q[ID_W-1:0]]   <= 1'b0;
                            in_flight_q[r_rdata_q[ID_W-1:0]] <= 1'b1;
                        end

                        if (r_beat_q == r_len_q) begin
                            r_state <= R_IDLE;
                        end else begin
                            r_beat_q  <= r_beat_q + 8'd1;
                            r_addr_q  <= r_addr_q + 32'd4;
                            r_rdata_q <= read_reg_comb({r_addr_q[23:2] + 22'd1, 2'b00});
                        end
                    end
                end
                default: r_state <= R_IDLE;
            endcase

            // 3. Write FSM & Complete Side-Effect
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
                            if ((w_off >= 24'h000004) && (w_off <= 24'(NUM_SOURCES * 4))) begin
                                if (s_axi_wstrb[0]) begin
                                    priority_q[w_off[ID_W+1:2]] <= s_axi_wdata[2:0];
                                end
                            end else begin
                                case (w_off)
                                    24'h002000: begin
                                        for (int i = 1; i <= NUM_SOURCES; i++) begin
                                            if (s_axi_wstrb[i / 8]) enable_q[0][i] <= s_axi_wdata[i];
                                        end
                                    end
                                    24'h002080: begin
                                        for (int i = 1; i <= NUM_SOURCES; i++) begin
                                            if (s_axi_wstrb[i / 8]) enable_q[1][i] <= s_axi_wdata[i];
                                        end
                                    end
                                    24'h200000: begin
                                        if (s_axi_wstrb[0]) threshold_q[0] <= s_axi_wdata[2:0];
                                    end
                                    24'h201000: begin
                                        if (s_axi_wstrb[0]) threshold_q[1] <= s_axi_wdata[2:0];
                                    end
                                    24'h200004, 24'h201004: begin
                                        if (s_axi_wstrb[0] && (s_axi_wdata[31:0] >= 32'd1) &&
                                            (s_axi_wdata[31:0] <= 32'(NUM_SOURCES))) begin
                                            in_flight_q[s_axi_wdata[ID_W-1:0]] <= 1'b0;
                                        end
                                    end
                                    default: ;
                                endcase
                            end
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
    always @(posedge clk) begin
        if (!reset) begin
            // 1. Gateway Mutual Exclusion: never both pending and in_flight
            for (int i = 1; i <= NUM_SOURCES; i++) begin
                assert(!(pending_q[i] && in_flight_q[i]));
            end

            // 2. Enable & Threshold Masking
            if (enable_q[0] == '0) assert(!meip_irq);
            if (enable_q[1] == '0) assert(!seip_irq);
            if (threshold_q[0] == 3'd7) assert(!meip_irq);
            if (threshold_q[1] == 3'd7) assert(!seip_irq);

            // 3. Claim ID Bounds
            assert(best_id[0] <= ID_W'(NUM_SOURCES));
            assert(best_id[1] <= ID_W'(NUM_SOURCES));

            // 4. Internal Reachability Covers
            cover(s_axi_rvalid && s_axi_rready && (r_off == 24'h200004) && (s_axi_rdata != 32'h0));
            cover(|in_flight_q && (s_axi_wvalid && s_axi_wready && (w_off == 24'h200004)));
            cover((pending_q[1] && pending_q[2]) && meip_irq);
        end
    end
`endif

endmodule

`ifndef FORMAL
// ============================================================================
// PLIC_AXI - axi4_if Wrapper around PLIC_AXI_core
// ============================================================================
module PLIC_AXI #(
    parameter int NUM_SOURCES = 8,
    parameter int ADDR_WIDTH  = 32,
    parameter int DATA_WIDTH  = 32
) (
    input  logic                   clk,
    input  logic                   reset,

    axi4_if.slave                  bus,

    input  logic [NUM_SOURCES:1]   irq_src,
    output logic                   meip_irq, // Context 0: Hart 0 M-mode
    output logic                   seip_irq  // Context 1: Hart 0 S-mode
);

    PLIC_AXI_core #(
        .NUM_SOURCES(NUM_SOURCES),
        .ADDR_WIDTH (ADDR_WIDTH),
        .DATA_WIDTH (DATA_WIDTH)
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
        .irq_src       (irq_src),
        .meip_irq      (meip_irq),
        .seip_irq      (seip_irq)
    );

endmodule
`endif
