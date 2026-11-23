`timescale 1ns/1ps
module Dummy_AXI_RAM (
    input logic clk,
    input logic reset,
    axi4_if.slave bus
);
    // -----------------------------------------
    // 4KB Memory Array (1024 Words)
    // -----------------------------------------
    logic [31:0] memory [0:8191];

    // -----------------------------------------
    // AXI Read State Machine (AR / R Channels)
    // -----------------------------------------
    logic [31:0] r_addr;
    logic [7:0]  r_beats_left;
    logic        r_active;

    // Combinational outputs for zero-latency data updates
    assign bus.arready = !r_active;
    assign bus.rdata   = r_active ? memory[r_addr[12:0]] : 32'h0;
    assign bus.rresp   = 2'b00;

    always_ff @(posedge clk) begin
        if (reset) begin
            r_active   <= 1'b0;
            bus.rvalid <= 1'b0;
            bus.rlast  <= 1'b0;
        end else begin
            // 1. Accept Read Request
            if (bus.arvalid && bus.arready) begin
                r_addr       <= (bus.araddr & 32'h0FFF_FFFF) >> 2; 
                r_beats_left <= bus.arlen;
                r_active     <= 1'b1;
                bus.rvalid   <= 1'b1;
                bus.rlast    <= (bus.arlen == 8'd0); // High immediately if it's a 1-beat burst
            end
            
            // 2. Process the Burst
            else if (r_active && bus.rvalid && bus.rready) begin
                if (r_beats_left == 8'd0) begin
                    // Burst complete, close the channel
                    r_active   <= 1'b0;
                    bus.rvalid <= 1'b0;
                    bus.rlast  <= 1'b0;
                end else begin
                    // Advance to next word in the burst
                    r_addr       <= r_addr + 32'd1;
                    r_beats_left <= r_beats_left - 8'd1;
                    bus.rlast    <= (r_beats_left == 8'd1); // Set rlast for the final beat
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

    // AXI Write Channel Handshakes
    assign bus.awready = (wstate == W_IDLE);
    assign bus.wready  = (wstate == W_DATA);
    assign bus.bresp   = 2'b00; // OKAY response
    assign bus.bvalid  = (wstate == W_RESP);

    always_ff @(posedge clk) begin
        if (reset) begin
            wstate <= W_IDLE;
            write_addr_reg <= 32'h0;
            for (int i = 0; i < 8192; i++) begin
                memory[i] <= 32'h00000000;
            end
        end else begin
            case (wstate)
                W_IDLE: begin
                    // Wait for Cache to request an eviction write
                    if (bus.awvalid && bus.awready) begin
                        write_addr_reg <= bus.awaddr;
                        wstate <= W_DATA;
                    end
                end
                
                W_DATA: begin
                    // Wait for Cache to put data on the bus
                    if (bus.wvalid && bus.wready) begin
                        // Mask the base address (0x8000_XXXX) and shift to a word index
                        memory[write_addr_reg[14:2]] <= bus.wdata;
                        
                        // Auto-increment the byte address for 4-beat cache bursts
                        write_addr_reg <= write_addr_reg + 32'd4; 
                        
                        // If this is the last beat of the burst, send the response
                        if (bus.wlast) begin
                            wstate <= W_RESP;
                        end
                    end
                end
                
                W_RESP: begin
                    // Wait for Cache to accept our OKAY response
                    if (bus.bready && bus.bvalid) begin
                        wstate <= W_IDLE;
                    end
                end
                
                default: wstate <= W_IDLE;
            endcase
        end
    end

endmodule
