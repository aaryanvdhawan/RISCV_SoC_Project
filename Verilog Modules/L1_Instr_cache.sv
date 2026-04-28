module L1I_Cache (
    input  logic         clk,
    input  logic         reset,
    
    input  logic [31:0]  cpu_pc,          
    input  logic         cpu_req_valid,   
    output logic [31:0]  cpu_instr_out,   
    output logic         cpu_stall,       

    output logic [31:0]  bus_addr,
    output logic         bus_read_req,
    input  logic         bus_ready,
    input  logic [127:0] bus_read_data,   // Full 16-byte block from bus
    input  logic         bus_read_valid
);

    // Address Slicing
    wire [3:0]  offset = cpu_pc[3:0];
    wire [4:0]  index  = cpu_pc[8:4];
    wire [22:0] tag    = cpu_pc[31:9];

    // The Physical SRAM Arrays 
    // Way 0
    logic         valid_0 [0:31];
    logic [22:0]  tag_0   [0:31];
    logic [127:0] data_0  [0:31];
    
    // Way 1
    logic         valid_1 [0:31];
    logic [22:0]  tag_1   [0:31];
    logic [127:0] data_1  [0:31];

    // 1-bit LRU tracker (0 means replace Way 0, 1 means replace Way 1)
    logic         lru     [0:31]; 

    // Hit Logic 
    wire hit_0 = valid_0[index] && (tag_0[index] == tag);
    wire hit_1 = valid_1[index] && (tag_1[index] == tag);
    wire cache_hit = hit_0 | hit_1;

    // Data Extraction MUX 
    // Select the winning 128-bit block
    wire [127:0] hit_line = hit_0 ? data_0[index] : data_1[index];

    // Select the specific 32-bit instruction based on the offset
    // offset[3:2] determines which of the four words in the block we want
    assign cpu_instr_out = (offset[3:2] == 2'b00) ? hit_line[31:0]   :
                           (offset[3:2] == 2'b01) ? hit_line[63:32]  :
                           (offset[3:2] == 2'b10) ? hit_line[95:64]  :
                                                    hit_line[127:96] ;

    // Stall CPU if there's a valid request but no hit
    assign cpu_stall = cpu_req_valid && !cache_hit;

    // --- 3. LRU Update Logic (Synchronous) ---
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int i = 0; i < 32; i++) begin
                valid_0[i] <= 1'b0;
                valid_1[i] <= 1'b0;
                lru[i]     <= 1'b0;
            end
        end else if (cpu_req_valid && cache_hit) begin
            // On a hit, update LRU to point to the *other* way
            if (hit_0) lru[index] <= 1'b1; // We just used 0, so 1 is now LRU
            if (hit_1) lru[index] <= 1'b0; // We just used 1, so 0 is now LRU
        end
        // NOTE: We will also update valid bits and data here during a Cache Miss fill
    end

    // --- FSM State Declarations ---
    typedef enum logic [1:0] {
        COMPARE     = 2'b00,  // Normal operation: Checking for hit
        AXI_AR_REQ  = 2'b01,  // Miss: Sending address to AXI bus
        AXI_R_WAIT  = 2'b10,  // Waiting: Receiving 4 beats of data
        ALLOCATE    = 2'b11   // Update: Writing 128-bit line to SRAM
    } state_t;
    
    state_t state, next_state;

    // --- Temporary Buffers for Burst Data ---
    logic [127:0] line_buffer;
    logic [1:0]   beat_count;      // Counts from 0 to 3 for the 4 beats
    
    // Target way to evict/allocate into (determined by LRU)
    wire target_way = lru[index];

    // --- Next State Logic ---
    always_comb begin
        next_state = state;
        
        // Default AXI Master outputs
        axi_arvalid = 1'b0;
        axi_rready  = 1'b0;
        
        case (state)
            COMPARE: begin
                // If the CPU wants an instruction and we missed, stall and fetch
                if (cpu_req_valid && !cache_hit) begin
                    next_state = AXI_AR_REQ;
                end
            end
            AXI_AR_REQ: begin
                axi_arvalid = 1'b1;
                // Once the bus accepts the address, move to waiting for data
                if (axi_arready) begin
                    next_state = AXI_R_WAIT;
                end
            end
            AXI_R_WAIT: begin
                axi_rready = 1'b1;
                // Stay here until we get valid data AND it is the last beat (rlast)
                if (axi_rvalid && axi_rlast) begin
                    next_state = ALLOCATE;
                end
            end
            ALLOCATE: begin
                // Takes 1 cycle to write into SRAM, then back to normal
                next_state = COMPARE;
            end
        endcase
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            state <= COMPARE;
            beat_count <= 2'b00;
            line_buffer <= 128'b0;
        end else begin
            state <= next_state;

            // Shift Register: Assemble the 128-bit block as AXI beats arrive
            if (state == AXI_R_WAIT && axi_rvalid && axi_rready) begin
                // Shift existing data left by 32, and bring in new 32-bit beat
                line_buffer <= {axi_rdata, line_buffer[127:32]};
                beat_count <= beat_count + 1'b1;
            end

            // Reset beat count when returning to COMPARE
            if (state == ALLOCATE) begin
                beat_count <= 2'b00;
            end
        end
    end

    // SRAM Array Write Logic 
    always_ff @(posedge clk) begin
        if (state == ALLOCATE) begin
            // We write the fully assembled 128-bit line_buffer into the target way
            if (target_way == 1'b0) begin
                valid_0[index] <= 1'b1;
                tag_0[index]   <= tag;
                data_0[index]  <= line_buffer;
            end else begin
                valid_1[index] <= 1'b1;
                tag_1[index]   <= tag;
                data_1[index]  <= line_buffer;
            end
        end
    end

    // --- Continuous AXI Address Assignments ---
    // Align address to 16-byte boundary by zeroing bottom 4 bits
    assign axi_araddr = {cpu_pc[31:4], 4'b0000}; 
    assign axi_arlen  = 8'd3;   // AXI length is (Beats - 1), so 3 means 4 beats
    assign axi_arsize = 3'b010; // 4 Bytes (32 bits) per beat
    assign axi_arburst = 2'b01; // INCR burst type (address increments automatically)

endmodule