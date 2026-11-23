`timescale 1ns/1ps
module BootROM_AXI #(
    parameter DEPTH = 64, // 64 Words = 256 Bytes
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32
)(
    input logic clk,
    input logic reset,
    axi4_if.slave bus // Clean interface bundling all 5 channels
);

    // Physical ROM Array
    logic [DATA_WIDTH-1:0] rom [0:DEPTH-1];

    // Tie off unused Write Channels (Read-Only Memory)
    assign bus.awready = 1'b0;
    assign bus.wready  = 1'b0;
    assign bus.bvalid  = 1'b0;
    assign bus.bresp   = 2'b00;

    // -----------------------------------------
    // AXI4 Read State Machine
    // -----------------------------------------
    typedef enum logic [1:0] {IDLE, READ_SRAM, SEND_DATA} state_t;
    state_t state;

    logic [ADDR_WIDTH-1:0] addr_reg;
    logic [7:0]            len_reg;
    logic [7:0]            beat_cnt;

    // AR Channel: Ready to accept an address when IDLE
    assign bus.arready = (state == IDLE);

    // R Channel: Data is valid when in SEND_DATA state
    assign bus.rvalid = (state == SEND_DATA);
    assign bus.rresp  = 2'b00; // OKAY Response
    assign bus.rlast  = (beat_cnt == len_reg);

    // State Transition & Counter Logic
    always_ff @(posedge clk) begin
        if (reset) begin
            state    <= IDLE;
            beat_cnt <= 8'd0;
            addr_reg <= 32'd0;
        end else begin
            case (state)
                IDLE: begin
                    if (bus.arvalid && bus.arready) begin
                        addr_reg <= bus.araddr;
                        len_reg  <= bus.arlen;
                        beat_cnt <= 8'd0;
                        state    <= READ_SRAM;
                    end
                end

                READ_SRAM: begin
                    // 1-Cycle delay to simulate synchronous SRAM macro read
                    state <= SEND_DATA;
                end

                SEND_DATA: begin
                    if (bus.rvalid && bus.rready) begin
                        if (bus.rlast) begin
                            state <= IDLE; // Burst Complete
                        end else begin
                            addr_reg <= addr_reg + 32'd4; // Increment Address
                            beat_cnt <= beat_cnt + 8'd1;  // Increment Beat
                            state    <= READ_SRAM;        // Fetch next word
                        end
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

    // Synchronous ROM Data Extraction
    // Fetches based on the requested AXI address and stores it in the R channel
    always_ff @(posedge clk) begin
        if (state == IDLE && bus.arvalid && bus.arready) begin
            bus.rdata <= rom[bus.araddr[$clog2(DEPTH)+1:2]];
        end else if (state == SEND_DATA && bus.rready && !bus.rlast) begin
            bus.rdata <= rom[(addr_reg + 32'd4) >> 2];
        end
    end

    // -----------------------------------------
    // ROM Initialization (Test Program)
    // -----------------------------------------
    initial begin
        // --- 0. Memory Base Setup ---
        rom[0]  = 32'h800000b7; // lui x1, 0x80000       (x1 = 0x8000_0000 Main Mem Base)

        // --- 1. ALU & Data Forwarding Test ---
        rom[1]  = 32'h00a00113; // addi x2, x0, 10       (x2 = 10)
        rom[2]  = 32'h01410193; // addi x3, x2, 20       (x3 = 30, Tests EX->EX forwarding)
        rom[3]  = 32'h40218233; // sub  x4, x3, x2       (x4 = 20, Tests EX->EX forwarding)

        // --- 2. RV32M Divider Test ---
        rom[4]  = 32'h06400293; // addi x5, x0, 100      (x5 = 100)
        rom[5]  = 32'hff900313; // addi x6, x0, -7       (x6 = -7)
        rom[6]  = 32'h0262c3b3; // div  x7, x5, x6       (x7 = -14, stalls pipeline 16 cycles)
        rom[7]  = 32'h0262e433; // rem  x8, x5, x6       (x8 = 2, stalls pipeline 16 cycles)

        // --- 3. Branch & Control Hazard Test ---
        rom[8]  = 32'h00410463; // beq  x2, x4, +8       (10 == 20? False, no jump)
        rom[9]  = 32'h00414463; // blt  x2, x4, +8       (10 < 20? True! Branch taken)
        
        // (This instruction should be flushed/skipped by the branch)
        rom[10] = 32'hfff00113; // addi x2, x0, -1       (fail: x2 becomes -1 if branch breaks)

        // --- 4. 4-Way Cache Eviction / AXI Write Test ---
        // We must write to 5 addresses sharing the exact same index to overflow the 4 ways.
        
        // Write 1: -14 to 0x8000_0000 
        rom[11] = 32'h0070a023; // sw x7, 0x000(x1)      (Miss: Allocates Way 0, Marks Dirty)
        
        // Write 2: 2 to 0x8000_1000
        rom[12] = 32'h800014b7; // lui x9, 0x80001       (x9 = 0x8000_1000)
        rom[13] = 32'h0084a023; // sw  x8, 0x000(x9)     (Miss: Allocates Way 1, Marks Dirty)
        
        // Write 3: 20 to 0x8000_2000
        rom[14] = 32'h80002537; // lui x10, 0x80002      (x10 = 0x8000_2000)
        rom[15] = 32'h00452023; // sw  x4, 0x000(x10)    (Miss: Allocates Way 2, Marks Dirty)

        // Write 4: 30 to 0x8000_3000
        rom[16] = 32'h800035b7; // lui x11, 0x80003      (x11 = 0x8000_3000)
        rom[17] = 32'h0035a023; // sw  x3, 0x000(x11)    (Miss: Allocates Way 3. SET IS NOW FULL!)

        // Write 5: 10 to 0x8000_4000 (THE EVICTION TRIGGER)
        rom[18] = 32'h80004637; // lui x12, 0x80004      (x12 = 0x8000_4000)
        rom[19] = 32'h00262023; // sw  x2, 0x000(x12)    (MISS! Forces Way 0 Eviction -> AXI Write!)

        // --- End of Test ---
        rom[20] = 32'h0000006f; // hang: jal x0, hang    (Infinite loop)
        
        // Fill the rest with NOPs
        for (int i = 21; i < DEPTH; i++) begin
            rom[i] = 32'h00000013; 
        end
    end
endmodule
