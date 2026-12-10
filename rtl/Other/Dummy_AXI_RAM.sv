`timescale 1ns/1ps
module Dummy_AXI_RAM #(
    parameter int MEM_WORDS           = 65536, // 256 KB (65536 x 32-bit words)
    parameter int READ_LATENCY_CYCLES = 0      // Configurable DRAM read latency for AMAT benchmarks
) (
    input logic clk,
    input logic reset,
    axi4_if.slave bus
);
    localparam int ADDR_BITS = $clog2(MEM_WORDS);

    // -----------------------------------------
    // Main Memory Array (256 KB default)
    // -----------------------------------------
    logic [31:0] memory [0:MEM_WORDS-1];

    // -----------------------------------------
    // AXI Read State Machine (AR / R Channels)
    // -----------------------------------------
    logic [31:0] r_addr;
    logic [7:0]  r_beats_left;
    logic        r_active;
    int          r_lat_cnt;

    assign bus.arready = !r_active;
    assign bus.rdata   = (r_active && (r_lat_cnt == 0)) ? memory[r_addr[ADDR_BITS-1:0]] : 32'h0;
    assign bus.rresp   = 2'b00;

    always_ff @(posedge clk) begin
        if (reset) begin
            r_active     <= 1'b0;
            r_lat_cnt    <= 0;
            r_addr       <= 32'h0;
            r_beats_left <= 8'd0;
            bus.rvalid   <= 1'b0;
            bus.rlast    <= 1'b0;
        end else begin
            // 1. Accept Read Request
            if (bus.arvalid && bus.arready) begin
                r_addr       <= (bus.araddr & 32'h0FFF_FFFF) >> 2;
                r_beats_left <= bus.arlen;
                r_active     <= 1'b1;
                if (READ_LATENCY_CYCLES > 0) begin
                    r_lat_cnt  <= READ_LATENCY_CYCLES;
                    bus.rvalid <= 1'b0;
                    bus.rlast  <= 1'b0;
                end else begin
                    r_lat_cnt  <= 0;
                    bus.rvalid <= 1'b1;
                    bus.rlast  <= (bus.arlen == 8'd0);
                end
            end else if (r_active && (r_lat_cnt > 0)) begin
                // Count down simulated DRAM access latency
                if (r_lat_cnt == 1) begin
                    r_lat_cnt  <= 0;
                    bus.rvalid <= 1'b1;
                    bus.rlast  <= (r_beats_left == 8'd0);
                end else begin
                    r_lat_cnt <= r_lat_cnt - 1;
                end
            end else if (r_active && bus.rvalid && bus.rready) begin
                // 2. Process the Burst
                if (r_beats_left == 8'd0) begin
                    r_active   <= 1'b0;
                    bus.rvalid <= 1'b0;
                    bus.rlast  <= 1'b0;
                end else begin
                    r_addr       <= r_addr + 32'd1;
                    r_beats_left <= r_beats_left - 8'd1;
                    bus.rlast    <= (r_beats_left == 8'd1);
                end
            end
        end
    end

    // -----------------------------------------
    // AXI Write State Machine (AW / W / B Channels)
    // -----------------------------------------
    typedef enum logic [1:0] {W_IDLE, W_DATA, W_RESP} wstate_t;
    wstate_t wstate;

    logic [31:0] write_addr_reg;

    assign bus.awready = (wstate == W_IDLE);
    assign bus.wready  = (wstate == W_DATA);
    assign bus.bresp   = 2'b00;
    assign bus.bvalid  = (wstate == W_RESP);

    always_ff @(posedge clk) begin
        if (reset) begin
            wstate         <= W_IDLE;
            write_addr_reg <= 32'h0;
            for (int i = 0; i < MEM_WORDS; i++) begin
                memory[i] <= 32'h0000_0000;
            end
        end else begin
            case (wstate)
                W_IDLE: begin
                    if (bus.awvalid && bus.awready) begin
                        write_addr_reg <= bus.awaddr;
                        wstate         <= W_DATA;
                    end
                end

                W_DATA: begin
                    if (bus.wvalid && bus.wready) begin
                        for (int b = 0; b < 4; b++) begin
                            if (bus.wstrb[b]) begin
                                memory[write_addr_reg[ADDR_BITS+1:2]][b*8 +: 8] <= bus.wdata[b*8 +: 8];
                            end
                        end
                        write_addr_reg <= write_addr_reg + 32'd4;
                        if (bus.wlast) begin
                            wstate <= W_RESP;
                        end
                    end
                end

                W_RESP: begin
                    if (bus.bready && bus.bvalid) begin
                        wstate <= W_IDLE;
                    end
                end

                default: wstate <= W_IDLE;
            endcase
        end
    end

endmodule
