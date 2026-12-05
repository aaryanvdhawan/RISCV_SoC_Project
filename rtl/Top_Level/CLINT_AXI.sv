`timescale 1ns/1ps

// ============================================================================
// CLINT_AXI - RISC-V Core-Local Interruptor (AXI4-Lite / AXI4 Burst Slave)
// Address Map (64 KB window @ 0x0200_0000):
//   +0x0000 : msip          (RW, bit 0 drives msip_irq)
//   +0x4000 : mtimecmp[31:0]  (RW, reset 0xFFFF_FFFF)
//   +0x4004 : mtimecmp[63:32] (RW, reset 0xFFFF_FFFF)
//   +0xBFF8 : mtime[31:0]     (RW, free-running 64-bit counter)
//   +0xBFFC : mtime[63:32]    (RW, free-running 64-bit counter)
// ============================================================================
module CLINT_AXI #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic        clk,
    input  logic        reset,

    axi4_if.slave       bus,

    output logic        msip_irq,
    output logic        mtip_irq,
    output logic [63:0] mtime_out
);

    // ------------------------------------------------------------------------
    // Architectural Registers
    // ------------------------------------------------------------------------
    logic        msip_q;
    logic [63:0] mtime_q;
    logic [63:0] mtimecmp_q;
    logic [63:0] next_mtime;

    assign msip_irq   = msip_q;
    assign mtip_irq   = (mtime_q >= mtimecmp_q);
    assign mtime_out  = mtime_q;
    assign next_mtime = mtime_q + 64'd1;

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
                14'h0000: bus.rdata = {31'h0, msip_q};       // +0x0000
                14'h1000: bus.rdata = mtimecmp_q[31:0];      // +0x4000
                14'h1001: bus.rdata = mtimecmp_q[63:32];     // +0x4004
                14'h2FFE: bus.rdata = mtime_q[31:0];         // +0xBFF8
                14'h2FFF: bus.rdata = mtime_q[63:32];        // +0xBFFC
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

    // Byte-strobe merge helper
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
    logic _unused_clint;
    assign _unused_clint = &{1'b0, r_addr_q[31:16], r_addr_q[1:0], w_addr_q[31:16], w_addr_q[1:0], bus.awlen};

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

            msip_q     <= 1'b0;
            mtime_q    <= 64'h0;
            mtimecmp_q <= 64'hFFFF_FFFF_FFFF_FFFF;
        end else begin
            // Free-running 64-bit mtime counter (overridden per-byte below if written)
            mtime_q <= next_mtime;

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
                                    if (bus.wstrb[0]) msip_q <= bus.wdata[0];
                                end
                                14'h1000: mtimecmp_q[31:0]  <= apply_wstrb(mtimecmp_q[31:0],  bus.wdata, bus.wstrb);
                                14'h1001: mtimecmp_q[63:32] <= apply_wstrb(mtimecmp_q[63:32], bus.wdata, bus.wstrb);
                                14'h2FFE: mtime_q[31:0]     <= apply_wstrb(next_mtime[31:0],  bus.wdata, bus.wstrb);
                                14'h2FFF: mtime_q[63:32]    <= apply_wstrb(next_mtime[63:32], bus.wdata, bus.wstrb);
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
