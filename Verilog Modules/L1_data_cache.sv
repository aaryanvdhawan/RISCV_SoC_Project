module L1D_Cache (
    input  logic        clk,
    input  logic        reset,
    
    input  logic [31:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    input  logic        cpu_we,          // 1 for Store, 0 for Load
    input  logic [3:0]  cpu_wmask,       // Byte enables (for SB, SH, SW)
    input  logic        cpu_req_valid,
    output logic [31:0] cpu_rdata,
    output logic        cpu_stall,

    output logic [31:0]  bus_addr,
    output logic         bus_read_req,
    input  logic         bus_ready,
    input  logic [127:0] bus_read_data,   // Full 16-byte block from bus
    input  logic         bus_read_valid
);

    // Address Slicing
    wire [3:0]  offset = cpu_addr[3:0];
    wire [5:0]  index  = cpu_addr[9:4];  // 64 Sets
    wire [21:0] tag    = cpu_addr[31:10];

    // --- Physical SRAM Arrays (4 Ways) ---
    logic         valid [0:3] [0:63];
    logic         dirty [0:3] [0:63]; // NEW: Tracks if line needs write-back
    logic [21:0]  tags  [0:3] [0:63];
    logic [127:0] data  [0:3] [0:63];

    // --- Tree PLRU Array (3 bits per set) ---
    // [0] = Root, [1] = Left, [2] = Right
    logic [2:0] plru [0:63];

    // --- Hit Detection ---
    wire hit_w0 = valid[0][index] && (tags[0][index] == tag);
    wire hit_w1 = valid[1][index] && (tags[1][index] == tag);
    wire hit_w2 = valid[2][index] && (tags[2][index] == tag);
    wire hit_w3 = valid[3][index] && (tags[3][index] == tag);
    
    wire cache_hit = hit_w0 | hit_w1 | hit_w2 | hit_w3;

    // --- Determine Eviction Target (Combinatorial Read of PLRU) ---
    wire root_bit  = plru[index][0];
    wire left_bit  = plru[index][1];
    wire right_bit = plru[index][2];
    
    wire [1:0] evict_way;
    assign evict_way = (root_bit == 1'b0) ? 
                       ((left_bit == 1'b0) ? 2'd0 : 2'd1) : 
                       ((right_bit == 1'b0) ? 2'd2 : 2'd3);

    // Stall if we have a valid request but no hit
    assign cpu_stall = cpu_req_valid && !cache_hit;

    // --- Synchronous PLRU & Cache Write Logic ---
    // --- 1. The Broadcast (Data Replication) ---
    // We copy the 32-bit CPU data 4 times to fill the 128-bit bus
    wire [127:0] broadcast_wdata = {4{cpu_wdata}};

    // --- 2. The Mask Expansion ---
    // Expand the 4-bit CPU mask to a 16-bit line mask based on the offset[3:2]
    logic [15:0] line_wmask;
    
    always_comb begin
        case (offset[3:2])
            // Target Word 0 (Bytes 3:0)
            2'b00: line_wmask = {12'h000, cpu_wmask};
            // Target Word 1 (Bytes 7:4)
            2'b01: line_wmask = { 8'h00,  cpu_wmask, 4'h0};
            // Target Word 2 (Bytes 11:8)
            2'b10: line_wmask = { 4'h0,   cpu_wmask, 8'h00};
            // Target Word 3 (Bytes 15:12)
            2'b11: line_wmask = {         cpu_wmask, 12'h000};
        endcase
    end

    // --- Determine hit way ---
    // (Assuming hit_w0 through hit_w3 are already calculated as before)
    logic [1:0] hit_way;
    always_comb begin
        if      (hit_w0) hit_way = 2'd0;
        else if (hit_w1) hit_way = 2'd1;
        else if (hit_w2) hit_way = 2'd2;
        else             hit_way = 2'd3; 
    end

    // --- 3. Synchronous Cache Write Logic ---
    always_ff @(posedge clk) begin
        if (cpu_req_valid && cache_hit && cpu_we) begin
            
            // Mark the specific way/index as dirty because we altered it
            dirty[hit_way][index] <= 1'b1;

            // Emulating physical SRAM byte-enables in behavioral RTL
            for (int i = 0; i < 16; i++) begin
                if (line_wmask[i]) begin
                    data[hit_way][index][(i*8) +: 8] <= broadcast_wdata[(i*8) +: 8];
                end
            end
        end
    end

    // --- FSM State Declarations ---
    typedef enum logic [2:0] {
        COMPARE         = 3'b000,
        EVICT_AW_REQ    = 3'b001,  // Send write address
        EVICT_W_DATA    = 3'b010,  // Send 4 beats of dirty data
        EVICT_B_WAIT    = 3'b011,  // Wait for write acknowledgment
        FETCH_AR_REQ    = 3'b100,  // Send read address
        FETCH_R_WAIT    = 3'b101,  // Receive 4 beats of new data
        ALLOCATE        = 3'b110   // Write to SRAM and clear dirty bit
    } state_t;
    
    state_t state, next_state;

    // --- Temporary Buffers ---
    logic [127:0] fetch_buffer; // Catches incoming data
    logic [127:0] evict_buffer; // Holds outgoing dirty data
    logic [1:0]   beat_count;
    
    // Check if the chosen eviction candidate is dirty
    wire is_dirty = dirty[evict_way][index];

    // --- Next State & AXI Combinatorial Logic ---
    always_comb begin
        next_state = state;
        
        // Default AXI Master outputs (Zero out everything to prevent accidental handshakes)
        bus_awvalid = 1'b0; bus_wvalid  = 1'b0; bus_wlast = 1'b0; bus_bready  = 1'b0;
        bus_arvalid = 1'b0; bus_rready  = 1'b0;

        case (state)
            COMPARE: begin
                if (cpu_stall) begin
                    // Cache Miss! Check if we need to evict a dirty line first
                    if (is_dirty) next_state = EVICT_AW_REQ;
                    else          next_state = FETCH_AR_REQ;
                end
            end

            EVICT_AW_REQ: begin
                bus_awvalid = 1'b1;
                if (bus_awready) next_state = EVICT_W_DATA;
            end

            EVICT_W_DATA: begin
                bus_wvalid = 1'b1;
                if (beat_count == 2'b11) bus_wlast = 1'b1; // Flag the final beat
                
                if (bus_wready) begin
                    if (bus_wlast) next_state = EVICT_B_WAIT;
                end
            end

            EVICT_B_WAIT: begin
                bus_bready = 1'b1;
                // Wait for the memory controller to say "Write Complete"
                if (bus_bvalid) next_state = FETCH_AR_REQ;
            end

            FETCH_AR_REQ: begin
                bus_arvalid = 1'b1;
                if (bus_arready) next_state = FETCH_R_WAIT;
            end

            FETCH_R_WAIT: begin
                bus_rready = 1'b1;
                if (bus_rvalid && bus_rlast) next_state = ALLOCATE;
            end

            ALLOCATE: begin
                next_state = COMPARE;
            end
        endcase
    end

    // --- Sequential Logic (State, Counters, and Buffers) ---
    always_ff @(posedge clk) begin
        if (reset) begin
            state <= COMPARE;
            beat_count <= 2'b00;
        end else begin
            state <= next_state;
            // -- Eviction Buffer Load --
            // Grab the dirty line right as we leave COMPARE so it's stable for the AXI burst
            if (state == COMPARE && next_state == EVICT_AW_REQ) begin
                evict_buffer <= data[evict_way][index];
            end
            // -- Burst Counters & Shifting --
            if (state == EVICT_W_DATA && bus_wready) begin
                beat_count <= beat_count + 1'b1;
                // Shift the evict buffer right by 32 bits to expose the next word
                evict_buffer <= {32'h0, evict_buffer[127:32]}; 
            end
        
            if (state == FETCH_R_WAIT && bus_rvalid && bus_rready) begin
                beat_count <= beat_count + 1'b1;
                // Shift the fetch buffer left, bringing in the new 32 bits
                fetch_buffer <= {bus_rdata, fetch_buffer[127:32]};
            end
            // --- SRAM Array Write Logic (Inside the Sequential Block) ---
            if (state == ALLOCATE) begin
                // 1. Update Valid and Tag arrays for the newly allocated way
                valid[evict_way][index] <= 1'b1;
                tags[evict_way][index]  <= tag;

                // 2. Data and Dirty Bit resolution
                if (cpu_we) begin
                    // SCENARIO A: Miss caused by a STORE. 
                    // We must splice the new CPU data into the fetched line.
                    dirty[evict_way][index] <= 1'b1; // Mark immediately as dirty!
                    
                    for (int i = 0; i < 16; i++) begin
                        if (line_wmask[i]) begin
                            // Apply CPU's new byte
                            data[evict_way][index][(i*8) +: 8] <= broadcast_wdata[(i*8) +: 8];
                        end else begin
                            // Keep the fetched byte from main memory
                            data[evict_way][index][(i*8) +: 8] <= fetch_buffer[(i*8) +: 8];
                        end
                    end
                end else begin
                    // SCENARIO B: Miss caused by a LOAD.
                    // Just write the pure fetched data and mark as clean.
                    dirty[evict_way][index] <= 1'b0; 
                    data[evict_way][index]  <= fetch_buffer;
                end
            end
        end
    end

    // --- AXI Continuous Assignments ---
    // Read Address: The address the CPU missed on, aligned to 16 bytes
    assign bus_araddr = {cpu_addr[31:4], 4'b0000}; 
    
    // Write Address: The old tag + current index + aligned to 16 bytes
    assign bus_awaddr = {tags[evict_way][index], index, 4'b0000}; 
    
    // Write Data: Always output the bottom 32 bits of the shift register
    assign bus_wdata  = evict_buffer[31:0];

    // Static Burst settings (INCR burst, 4 beats, 4 bytes per beat)
    assign bus_arlen = 8'd3; assign bus_awlen = 8'd3;
    assign bus_arsize= 3'b010; assign bus_awsize= 3'b010;

endmodule