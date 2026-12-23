`timescale 1ns/1ps

// ============================================================================
// CLINT_AXI_core - Flat-Port RISC-V Core-Local Interruptor (AXI4 Slave)
// Address Map (64 KB window @ 0x0200_0000, parameterized NUM_HARTS):
//   +0x0000 + 4*h : msip[h]           (RW, bit 0 drives msip_irq[h])
//   +0x4000 + 8*h : mtimecmp[h][31:0] (RW, reset 0xFFFF_FFFF)
//   +0x4004 + 8*h : mtimecmp[h][63:32](RW, reset 0xFFFF_FFFF)
//   +0xBFF8       : mtime[31:0]       (RW, shared free-running 64-bit counter)
//   +0xBFFC       : mtime[63:32]      (RW, shared free-running 64-bit counter)
// ============================================================================
module CLINT_AXI_core #(
    parameter int NUM_HARTS  = 2,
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

    // Per-Hart Interrupt & Shared Time Outputs
    output logic [NUM_HARTS-1:0]      msip_irq,
    output logic [NUM_HARTS-1:0]      mtip_irq,
    output logic [63:0]               mtime_out
);

    // ------------------------------------------------------------------------
    // Architectural Registers
    // ------------------------------------------------------------------------
    logic [NUM_HARTS-1:0] msip_q;
    logic [63:0]          mtime_q;
    logic [63:0]          mtimecmp_q [0:NUM_HARTS-1];
    logic [63:0]          next_mtime;

    assign msip_irq   = msip_q;
    assign mtime_out  = mtime_q;
    assign next_mtime = mtime_q + 64'd1;

    always_comb begin
        for (int h = 0; h < NUM_HARTS; h++) begin
            mtip_irq[h] = (mtime_q >= mtimecmp_q[h]);
        end
    end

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
            if (r_addr_q[15:2] == 14'h2FFE) begin
                s_axi_rdata = mtime_q[31:0];         // +0xBFF8
            end else if (r_addr_q[15:2] == 14'h2FFF) begin
                s_axi_rdata = mtime_q[63:32];        // +0xBFFC
            end else begin
                for (int h = 0; h < NUM_HARTS; h++) begin
                    if (r_addr_q[15:2] == 14'(h)) begin
                        s_axi_rdata = {31'h0, msip_q[h]};        // +0x0000 + 4*h
                    end else if (r_addr_q[15:2] == (14'h1000 + 14'(2 * h))) begin
                        s_axi_rdata = mtimecmp_q[h][31:0];       // +0x4000 + 8*h
                    end else if (r_addr_q[15:2] == (14'h1001 + 14'(2 * h))) begin
                        s_axi_rdata = mtimecmp_q[h][63:32];      // +0x4004 + 8*h
                    end
                end
            end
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

    // Byte-strobe merge helper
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
    logic _unused_clint;
    assign _unused_clint = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0], s_axi_awlen};

    // ------------------------------------------------------------------------
    // Sequential State & Register Updates
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            r_state    <= R_IDLE;
            r_addr_q   <= '0;
            r_len_q    <= 8'd0;
            r_beat_q   <= 8'd0;

            w_state    <= W_IDLE;
            w_addr_q   <= '0;

            msip_q     <= '0;
            mtime_q    <= 64'h0;
            for (int h = 0; h < NUM_HARTS; h++) begin
                mtimecmp_q[h] <= 64'hFFFF_FFFF_FFFF_FFFF;
            end
        end else begin
            // Free-running 64-bit mtime counter (overridden per-byte below if written)
            mtime_q <= next_mtime;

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
                            if (w_addr_q[15:2] == 14'h2FFE) begin
                                mtime_q[31:0]  <= apply_wstrb(next_mtime[31:0],  s_axi_wdata, s_axi_wstrb);
                            end else if (w_addr_q[15:2] == 14'h2FFF) begin
                                mtime_q[63:32] <= apply_wstrb(next_mtime[63:32], s_axi_wdata, s_axi_wstrb);
                            end else begin
                                for (int h = 0; h < NUM_HARTS; h++) begin
                                    if (w_addr_q[15:2] == 14'(h)) begin
                                        if (s_axi_wstrb[0]) msip_q[h] <= s_axi_wdata[0];
                                    end else if (w_addr_q[15:2] == (14'h1000 + 14'(2 * h))) begin
                                        mtimecmp_q[h][31:0]  <= apply_wstrb(mtimecmp_q[h][31:0],  s_axi_wdata, s_axi_wstrb);
                                    end else if (w_addr_q[15:2] == (14'h1001 + 14'(2 * h))) begin
                                        mtimecmp_q[h][63:32] <= apply_wstrb(mtimecmp_q[h][63:32], s_axi_wdata, s_axi_wstrb);
                                    end
                                end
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
    logic f_past_valid_core;
    initial f_past_valid_core = 1'b0;

    always @(posedge clk) begin
        f_past_valid_core <= 1'b1;
        if (!f_past_valid_core) assume(reset == 1'b1);
        if (!reset) begin
            // 1. Combinational architectural invariants
            assert(msip_irq  == msip_q);
            for (int h = 0; h < NUM_HARTS; h++) begin
                assert(mtip_irq[h] == (mtime_q >= mtimecmp_q[h]));
            end
            assert(mtime_out == mtime_q);
            assert(s_axi_rresp == 2'b00);
            assert(s_axi_bresp == 2'b00);
            assert(w_state != 2'b11);

            // 2. 1-step inductive transition invariants
            if (f_past_valid_core && !$past(reset)) begin
                // Without a write to mtime_lo/hi, mtime increments monotonically by 1
                if (!$past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (|s_axi_wstrb) &&
                           ((w_addr_q[15:2] == 14'h2FFE) || (w_addr_q[15:2] == 14'h2FFF)))) begin
                    assert(mtime_q == ($past(mtime_q) + 64'd1));
                end

                // Zero-strobe writes never mutate msip or mtimecmp
                if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready && (s_axi_wstrb == 4'h0))) begin
                    assert(msip_q == $past(msip_q));
                    for (int h = 0; h < NUM_HARTS; h++) begin
                        assert(mtimecmp_q[h] == $past(mtimecmp_q[h]));
                    end
                    assert(mtime_q == ($past(mtime_q) + 64'd1));
                end

                // Per-hart msip and mtimecmp byte-enable masking & cross-hart isolation
                for (int h = 0; h < NUM_HARTS; h++) begin
                    if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready &&
                              (w_addr_q[15:2] == (14'h1000 + 14'(2 * h))))) begin
                        assert(mtimecmp_q[h][31:0]  == apply_wstrb($past(mtimecmp_q[h][31:0]), $past(s_axi_wdata), $past(s_axi_wstrb)));
                        assert(mtimecmp_q[h][63:32] == $past(mtimecmp_q[h][63:32]));
                    end
                    if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready &&
                              (w_addr_q[15:2] == (14'h1001 + 14'(2 * h))))) begin
                        assert(mtimecmp_q[h][63:32] == apply_wstrb($past(mtimecmp_q[h][63:32]), $past(s_axi_wdata), $past(s_axi_wstrb)));
                        assert(mtimecmp_q[h][31:0]  == $past(mtimecmp_q[h][31:0]));
                    end
                    if ($past((w_state == W_DATA) && s_axi_wvalid && s_axi_wready &&
                              (w_addr_q[15:2] == 14'(h)))) begin
                        if ($past(s_axi_wstrb[0]))
                            assert(msip_q[h] == $past(s_axi_wdata[0]));
                        else
                            assert(msip_q[h] == $past(msip_q[h]));
                    end
                end
            end
        end
    end
`endif

endmodule

`ifndef FORMAL
// ============================================================================
// CLINT_AXI - axi4_if.slave Wrapper around CLINT_AXI_core
// ============================================================================
module CLINT_AXI #(
    parameter int NUM_HARTS  = 2,
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic                 clk,
    input  logic                 reset,

    axi4_if.slave                bus,

    output logic [NUM_HARTS-1:0] msip_irq,
    output logic [NUM_HARTS-1:0] mtip_irq,
    output logic [63:0]          mtime_out
);

    CLINT_AXI_core #(
        .NUM_HARTS (NUM_HARTS),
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
        .msip_irq      (msip_irq),
        .mtip_irq      (mtip_irq),
        .mtime_out     (mtime_out)
    );

endmodule
`endif
