module Dummy_AXI_RAM (
    input logic clk,
    input logic reset,
    axi4_if.slave bus
);
    // 4KB Memory Array (1024 Words)
    logic [31:0] memory [0:1023];
    
    // --- Behavioral Read Channel (AR/R) ---
    logic [31:0] r_addr;
    logic [7:0]  r_beats_left;
    logic        r_active;

    // Accept address immediately if not active
    assign bus.arready = !r_active;
    
    always_ff @(posedge clk) begin
        if (reset) begin
            r_active <= 1'b0;
            bus.rvalid <= 1'b0;
        end else begin
            if (bus.arvalid && bus.arready) begin
                // Translate 0x8000_xxxx to array index
                r_addr <= (bus.araddr & 32'h0FFF_FFFF) >> 2; 
                r_beats_left <= bus.arlen;
                r_active <= 1'b1;
            end
            
            if (r_active) begin
                bus.rvalid <= 1'b1;
                bus.rdata  <= memory[r_addr];
                bus.rlast  <= (r_beats_left == 0);
                
                if (bus.rready) begin
                    if (r_beats_left == 0) begin
                        r_active <= 1'b0;
                        bus.rvalid <= 1'b0;
                    end else begin
                        r_addr <= r_addr + 1;
                        r_beats_left <= r_beats_left - 1;
                    end
                end
            end
        end
    end

    // --- Behavioral Write Channel (AW/W/B) ---
    logic [31:0] w_addr;
    logic        w_active;

    assign bus.awready = !w_active;
    assign bus.wready  = w_active;

    always_ff @(posedge clk) begin
        if (reset) begin
            w_active <= 1'b0;
            bus.bvalid <= 1'b0;
        end else begin
            // 1. Accept Write Address
            if (bus.awvalid && bus.awready) begin
                w_addr <= (bus.awaddr & 32'h0FFF_FFFF) >> 2;
                w_active <= 1'b1;
            end
            
            // 2. Accept Write Data
            if (w_active && bus.wvalid && bus.wready) begin
                memory[w_addr] <= bus.wdata;
                w_addr <= w_addr + 1;
                
                // 3. Send Write Response on Last Beat
                if (bus.wlast) begin
                    w_active <= 1'b0;
                    bus.bvalid <= 1'b1;
                    bus.bresp <= 2'b00; // OKAY
                end
            end
            
            // Clear Response
            if (bus.bvalid && bus.bready) begin
                bus.bvalid <= 1'b0;
            end
        end
    end
endmodule