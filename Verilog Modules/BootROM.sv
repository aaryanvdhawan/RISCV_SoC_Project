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
    state_t state, next_state;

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
            endcase
        end
    end

    // Synchronous ROM Data Extraction
    // Fetches based on the requested AXI address and stores it in the R channel
    always_ff @(posedge clk) begin
        if (state == IDLE && bus.arvalid && bus.arready) begin
            bus.rdata <= rom[bus.araddr[$clog2(DEPTH)+1:2]];
        end else if (state == SEND_DATA && bus.rready && !bus.rlast) begin
            bus.rdata <= rom[(addr_reg + 4) >> 2];
        end
    end

    // -----------------------------------------
    // ROM Initialization (Test Program)
    // -----------------------------------------
    initial begin
        // 1. Setup: x1 = 0x0000_1000 (Main Mem Base), x2 = 100, x3 = -7
        rom[0] = 32'h800000b7; // lui x1, 0x80000 
        rom[1] = 32'h06400113; // addi x2, x0, 100
        rom[2] = 32'hff900193; // addi x3, x0, -7

        // 2. RV32M Compute
        rom[3] = 32'h02314233; // div x4, x2, x3  (x4 should become -14)
        rom[4] = 32'h023162b3; // rem x5, x2, x3  (x5 should become 2)

        // 3. L1D Cache Store
        rom[5] = 32'h0040a023; // sw x4, 0(x1)
        rom[6] = 32'h0050a223; // sw x5, 4(x1)

        // 4. L1D Cache Load
        rom[7] = 32'h0000a303; // lw x6, 0(x1)

        // 5. Infinite Loop
        rom[8] = 32'h0000006f; // end: jal x0, end
        
        // Initialize the rest to NOPs (0x13) to prevent Illegal Instruction Traps
        for (int i = 9; i < DEPTH; i++) begin
            rom[i] = 32'h00000013; 
        end
    end
endmodule