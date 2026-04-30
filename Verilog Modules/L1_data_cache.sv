`timescale 1ns/1ps
module L1_data_cache (
    // --- Global Signals ---
    input  logic        clk,
    input  logic        reset,
    
    // --- CPU Interface (To MEM Stage) ---
    input  logic [31:0] cpu_req_addr,
    input  logic        cpu_req_valid,
    input  logic        cpu_write_en,   // 1 = Store, 0 = Load
    input  logic [3:0]  cpu_write_strb, // Byte enables (sb, sh, sw)
    input  logic [31:0] cpu_write_data,
    output logic [31:0] cpu_read_data,
    output logic        dcache_stall,

    // --- AXI4 Manager Read/Write Interface ---
    // Write Address Channel (AW)
    output logic [31:0] m_axi_awaddr,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    
    // Write Data Channel (W)
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    
    // Write Response Channel (B)
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,
    
    // Read Address Channel (AR)
    output logic [31:0] m_axi_araddr,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    
    // Read Data Channel (R)
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready
);

    // --- Cache Parameters & Address Slicing ---
    // 32-bit PC sliced into: Tag (22 bits), Index (6 bits -> 64 Sets), Offset (4 bits -> 16 Bytes/Line)
    wire [3:0]  offset = cpu_req_addr[3:0];
    wire [5:0]  index  = cpu_req_addr[9:4];
    wire [21:0] tag    = cpu_req_addr[31:10];

    // --- Physical SRAM Arrays (4-Way Set Associative) ---
    logic         valid [0:3][0:63];
    logic         dirty [0:3][0:63];
    logic [21:0]  tags  [0:3][0:63];
    logic [127:0] data  [0:3][0:63];

    // --- Internal State & Buffers ---
    typedef enum logic [3:0] {
        COMPARE, 
        EVICT_READ,
        AXI_AW_REQ, AXI_W_DATA, AXI_B_WAIT,  // Write-back (Eviction) states
        AXI_AR_REQ, AXI_R_WAIT,              // Fetch (Allocation) states
        ALLOCATE
    } state_t;
    
    state_t state, next_state;

    logic [127:0] line_buffer;
    logic [1:0]   beat_count;
    logic [1:0]   target_way; // Pseudo-random replacement way pointer

    // --- Hit/Miss Logic ---
    logic [3:0] hit_ways;
    logic [127:0] modified_line;
    logic       cache_hit, cache_miss;
    
    assign hit_ways[0] = valid[0][index] && (tags[0][index] == tag);
    assign hit_ways[1] = valid[1][index] && (tags[1][index] == tag);
    assign hit_ways[2] = valid[2][index] && (tags[2][index] == tag);
    assign hit_ways[3] = valid[3][index] && (tags[3][index] == tag);
    
    assign cache_hit  = (hit_ways != 4'b0000) && cpu_req_valid;
    assign cache_miss = (hit_ways == 4'b0000) && cpu_req_valid;
    
    logic is_dirty;
    assign is_dirty = dirty[target_way][index] && valid[target_way][index];

    // --- CPU Data Output Multiplexer ---
    logic [127:0] hit_data;
    always_comb begin
        case (1'b1)
            hit_ways[0]: hit_data = data[0][index];
            hit_ways[1]: hit_data = data[1][index];
            hit_ways[2]: hit_data = data[2][index];
            hit_ways[3]: hit_data = data[3][index];
            default:     hit_data = 128'b0;
        endcase
    end

    always_comb begin
        modified_line = hit_data; // Default: keep the old data for the rest of the line
        case (offset[3:2])
            2'b00: modified_line[31:0]   = cpu_write_data;
            2'b01: modified_line[63:32]  = cpu_write_data;
            2'b10: modified_line[95:64]  = cpu_write_data;
            2'b11: modified_line[127:96] = cpu_write_data;
        endcase
    end

    // Extract the correct 32-bit word based on the offset
    always_comb begin
        case (offset[3:2])
            2'b00: cpu_read_data = hit_data[31:0];
            2'b01: cpu_read_data = hit_data[63:32];
            2'b10: cpu_read_data = hit_data[95:64];
            2'b11: cpu_read_data = hit_data[127:96];
        endcase
    end

    // Stall CPU if there is a miss and we aren't done fetching/writing back
    assign dcache_stall = cache_miss || (state != COMPARE);

    // --- FSM Sequential Logic ---
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= COMPARE;
            beat_count <= 2'b00;
            target_way <= 2'b00;
            
            for (int w = 0; w < 4; w++) begin
                for (int i = 0; i < 64; i++) begin
                    valid[w][i] <= 1'b0;
                    dirty[w][i] <= 1'b0;
                end
            end
        end else begin
            state <= next_state;
            // Shift target_way to rotate replacement policy
            if (state == COMPARE && cache_hit) begin
                 target_way <= target_way + 1'b1;
            end
            if (state == EVICT_READ) begin
                // By the time we enter this state, the synchronous SRAM has output the data.
                // Latch the entire 128-bit cache line out of the data RAM into our buffer
                // so the AXI_W_DATA state can burst it out safely.
                line_buffer <= data[target_way][index]; 
            end
            // AXI Read: Assemble 128-bit block as beats arrive
            if (state == AXI_R_WAIT && m_axi_rvalid && m_axi_rready) begin
                line_buffer <= {m_axi_rdata, line_buffer[127:32]};
                beat_count  <= beat_count + 1'b1;
            end
            // AXI Write: Shift line_buffer to send out 32-bit beats
            if (state == AXI_W_DATA && m_axi_wvalid && m_axi_wready) begin
                line_buffer <= {32'b0, line_buffer[127:32]};
                beat_count  <= beat_count + 1'b1;
            end
            // Populate eviction buffer on a miss requiring write-back
            if (state == COMPARE && cache_miss && is_dirty) begin
                line_buffer <= data[target_way][index];
                beat_count  <= 2'b00;
            end
            // Reset beat count when allocation finishes
            if (state == ALLOCATE) beat_count <= 2'b00;
            if (state == COMPARE && cache_hit && cpu_write_en) begin
                // Write hit: Modify existing line with CPU data and mark as dirty
                dirty[hit_ways][index] <= 1'b1;
                data[hit_ways][index]  <= modified_line; // <-- The injected -14 data!
            end
            
            if (state == ALLOCATE) begin
                // Allocate: Write the fully assembled AXI burst into the SRAM
                valid[target_way][index] <= 1'b1;
                tags[target_way][index]  <= tag;         // <-- The Tag fix!
                data[target_way][index]  <= line_buffer; 
                
                // If the CPU requested a write, mark it dirty so it gets modified 
                // when we cycle back to the COMPARE state on the next clock
                if (cpu_write_en) dirty[target_way][index] <= 1'b1;
                else              dirty[target_way][index] <= 1'b0;
            end
        end
    end

    // --- SRAM Array Write Logic (Stores & Allocates) ---
    always_ff @(posedge clk) begin
        if (state == COMPARE && cache_hit && cpu_write_en) begin
            // 1. Write hit: Modify existing line and mark as dirty
            dirty[hit_ways[1] ? 1 : hit_ways[2] ? 2 : hit_ways[3] ? 3 : 0][index] <= 1'b1;
            // Note: In reality, you apply byte-strobes (cpu_write_strb) here to the specific word
        end 
        else if (state == ALLOCATE) begin
            // 2. Allocate: Write fetched data into cache
            valid[target_way][index] <= 1'b1;
            tags[target_way][index]  <= tag;
            data[target_way][index]  <= line_buffer;
            
            // If the CPU requested a write, apply it immediately on allocation
            if (cpu_write_en) dirty[target_way][index] <= 1'b1;
            else              dirty[target_way][index] <= 1'b0;
        end
    end

    // --- FSM Combinational Logic ---
    always_comb begin
        next_state    = state;
        m_axi_arvalid = 1'b0;
        m_axi_rready  = 1'b0;
        m_axi_awvalid = 1'b0;
        m_axi_wvalid  = 1'b0;
        m_axi_bready  = 1'b0;

        case (state)
            COMPARE: begin
                if (cpu_req_valid) begin
                    if (cache_hit) begin
                        next_state = COMPARE; // Hit! Stay in compare
                    end else begin
                        // Cache Miss! Check the dirty bit of the LRU way
                        if (dirty[target_way][index]) begin
                            // WAY IS DIRTY: Go to EVICT_READ to fetch the old data from SRAM
                            next_state = EVICT_READ; 
                        end else begin
                            // WAY IS CLEAN: Safe to overwrite, skip eviction, go to Read request
                            next_state = AXI_AR_REQ; 
                        end
                    end
                end
            end
            EVICT_READ: begin
                // The SRAM was given the address during COMPARE. 
                // We waited 1 cycle, so the old data is now sitting on the SRAM output wires.
                // Move immediately to request the AXI bus.
                next_state = AXI_AW_REQ;
            end
            // --- Write-Back (Eviction) States ---
            AXI_AW_REQ: begin
                m_axi_awvalid = 1'b1;
                if (m_axi_awready) next_state = AXI_W_DATA;
            end
            AXI_W_DATA: begin
                m_axi_wvalid = 1'b1;
                if (m_axi_wready && m_axi_wlast) next_state = AXI_B_WAIT;
            end
            AXI_B_WAIT: begin
                m_axi_bready = 1'b1;
                if (m_axi_bvalid) next_state = AXI_AR_REQ; // Eviction done, now fetch
            end

            // --- Read (Allocation) States ---
            AXI_AR_REQ: begin
                m_axi_arvalid = 1'b1;
                if (m_axi_arready) next_state = AXI_R_WAIT;
            end
            AXI_R_WAIT: begin
                m_axi_rready = 1'b1;
                if (m_axi_rvalid && m_axi_rlast) next_state = ALLOCATE; 
            end

            ALLOCATE: next_state = COMPARE; // Return to resolve the CPU request
            default:  next_state = COMPARE;
        endcase
    end

    // --- Continuous AXI Assignments ---
    // Read Address: Aligned to 16 bytes
    assign m_axi_araddr  = {cpu_req_addr[31:4], 4'b0000};
    
    // Write Address: Use the evicted tag, not the new tag
    assign m_axi_awaddr  = {tags[target_way][index], index, 4'b0000};
    
    // Write Data: Bottom 32 bits of line buffer
    assign m_axi_wdata   = line_buffer[31:0];
    assign m_axi_wlast   = (beat_count == 2'b11);
    assign m_axi_wstrb   = 4'b1111; // Writing full lines back

    // Burst Configurations
    assign m_axi_arlen   = 8'd3;   
    assign m_axi_awlen   = 8'd3;   // 4 Beats
    assign m_axi_arsize  = 3'b010; 
    assign m_axi_awsize  = 3'b010; // 4 Bytes/Beat
    assign m_axi_arburst = 2'b01;  
    assign m_axi_awburst = 2'b01;  // INCR Burst
endmodule