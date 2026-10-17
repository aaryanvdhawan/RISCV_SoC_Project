`timescale 1ns/1ps
module L1_data_cache #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32,
    parameter SETS = 64, // 64 Sets x 4 Ways x 16 Bytes = 4096 Bytes (4KB)
    parameter WAYS = 4
)(
    input  logic        clk,
    input  logic        reset,
    
    // CPU Interface
    input  logic [31:0] cpu_req_addr,
    input  logic        cpu_req_valid,
    input  logic        cpu_write_en,   
    input  logic [3:0]  cpu_write_strb, // Byte enables for SB, SH, SW
    input  logic [31:0] cpu_write_data,
    output logic [31:0] cpu_read_data,
    output logic        dcache_stall,

    // AXI4 Manager Interface
    // Write Address Channel
    output logic [31:0] m_axi_awaddr,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    
    // Write Data Channel
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    
    // Write Response Channel
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,

    // Read Address Channel
    output logic [31:0] m_axi_araddr,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    
    // Read Data Channel
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready
);

    // Internal Constants
    localparam OFFSET_BITS = 4; // 128-bit line = 16 bytes
    localparam INDEX_BITS  = 6; // 64 sets
    localparam TAG_BITS    = 32 - INDEX_BITS - OFFSET_BITS; // 22 bits

    // Cache Storage Arrays
    logic [127:0]          data  [WAYS][SETS];
    logic [TAG_BITS-1:0]   tags  [WAYS][SETS];
    logic                  valid [WAYS][SETS];
    logic                  dirty [WAYS][SETS];
    logic [2:0]            plru  [SETS]; // 3 bits for 4-way tree

    // Address Slicing
    logic [TAG_BITS-1:0]   tag;
    logic [INDEX_BITS-1:0] index;
    logic [1:0]            offset; // Word offset within 128-bit line

    assign tag    = cpu_req_addr[31 : 10];
    assign index  = cpu_req_addr[9 : 4];
    assign offset = cpu_req_addr[3 : 2];

    // Hit/Miss Logic
    logic hit;
    logic [1:0] hit_way_idx;

    always_comb begin
        hit = 1'b0;
        hit_way_idx = 2'b00;
        for (int i = 0; i < WAYS; i++) begin
            if (valid[i][index] && (tags[i][index] == tag)) begin
                hit = 1'b1;
                hit_way_idx = i[1:0];
            end
        end
    end

    // PLRU Victim Selection
    logic [1:0] victim_way;
    always_comb begin
        victim_way = 2'b00;
        if      (!valid[0][index]) victim_way = 2'd0; // Fill invalid ways first
        else if (!valid[1][index]) victim_way = 2'd1;
        else if (!valid[2][index]) victim_way = 2'd2;
        else if (!valid[3][index]) victim_way = 2'd3;
        else begin
            // All ways valid, follow PLRU tree
            if (plru[index][0] == 0) // Pointing Left
                victim_way = (plru[index][1] == 0) ? 2'd0 : 2'd1;
            else                     // Pointing Right
                victim_way = (plru[index][2] == 0) ? 2'd2 : 2'd3;
        end
    end

    // FSM States
    // Note: 'COMPARE' was removed for true 0-cycle hit latency
    typedef enum logic [2:0] {
        IDLE, AXI_AW_START, AXI_W_WAIT, AXI_B_WAIT, AXI_AR_START, AXI_R_WAIT, ALLOCATE
    } state_t;

    state_t state;
    logic [1:0]   beat_count;
    logic [127:0] line_buffer;

    // Main Sequential Block
    always_ff @(posedge clk) begin
        if (reset) begin
            state <= IDLE;
            beat_count <= '0;
            line_buffer <= '0;
            for (int i = 0; i < WAYS; i++) begin
                for (int j = 0; j < SETS; j++) begin
                    valid[i][j] <= 1'b0;
                    dirty[i][j] <= 1'b0;
                end
            end
            for (int j = 0; j < SETS; j++) plru[j] <= 3'b000;
        end else begin
            case (state)
                IDLE: begin
                    if (cpu_req_valid) begin
                        if (hit) begin
                            // 1. HIT: Resolve Immediately
                            if (cpu_write_en) begin
                                // Apply explicit byte-enables for SB, SH, SW
                                if (cpu_write_strb[0]) data[hit_way_idx][index][offset*32 + 0  +: 8] <= cpu_write_data[7:0];
                                if (cpu_write_strb[1]) data[hit_way_idx][index][offset*32 + 8  +: 8] <= cpu_write_data[15:8];
                                if (cpu_write_strb[2]) data[hit_way_idx][index][offset*32 + 16 +: 8] <= cpu_write_data[23:16];
                                if (cpu_write_strb[3]) data[hit_way_idx][index][offset*32 + 24 +: 8] <= cpu_write_data[31:24];
                                dirty[hit_way_idx][index] <= 1'b1;
                            end
                            // Update PLRU tree (point AWAY from hit way)
                            case (hit_way_idx)
                                2'd0: begin plru[index][0] <= 1; plru[index][1] <= 1; end
                                2'd1: begin plru[index][0] <= 1; plru[index][1] <= 0; end
                                2'd2: begin plru[index][0] <= 0; plru[index][2] <= 1; end
                                2'd3: begin plru[index][0] <= 0; plru[index][2] <= 0; end
                            endcase
                        end 
                        else begin
                            // 2. MISS: Trigger Eviction or Refill
                            if (valid[victim_way][index] && dirty[victim_way][index]) begin
                                state <= AXI_AW_START; // Evict dirty line
                            end else begin
                                state <= AXI_AR_START; // Clean/Invalid line, fetch directly
                            end
                        end
                    end
                end

                // WRITE-BACK SEQUENCE (Evicting Dirty Line)
                AXI_AW_START: begin
                    if (m_axi_awready) begin
                        state <= AXI_W_WAIT;
                        beat_count <= 2'b00;
                    end
                end

                AXI_W_WAIT: begin
                    if (m_axi_wready) begin
                        if (beat_count == 2'b11) state <= AXI_B_WAIT;
                        else beat_count <= beat_count + 1'b1;
                    end
                end

                AXI_B_WAIT: begin
                    if (m_axi_bvalid) state <= AXI_AR_START;
                end

                // REFILL SEQUENCE (Fetching New Line)
                AXI_AR_START: begin
                    if (m_axi_arready) begin
                        state <= AXI_R_WAIT;
                        beat_count <= 2'b00;
                    end
                end

                AXI_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        line_buffer[beat_count*32 +: 32] <= m_axi_rdata;
                        if (m_axi_rlast) state <= ALLOCATE;
                        else beat_count <= beat_count + 1'b1;
                    end
                end

                ALLOCATE: begin
                    // Write new line into cache array
                    data[victim_way][index]  <= line_buffer;
                    tags[victim_way][index]  <= tag;
                    valid[victim_way][index] <= 1'b1;
                    dirty[victim_way][index] <= 1'b0; // Freshly loaded line is clean
                    
                    // Update PLRU tree (point AWAY from newly allocated way)
                    case (victim_way)
                        2'd0: begin plru[index][0] <= 1; plru[index][1] <= 1; end
                        2'd1: begin plru[index][0] <= 1; plru[index][1] <= 0; end
                        2'd2: begin plru[index][0] <= 0; plru[index][2] <= 1; end
                        2'd3: begin plru[index][0] <= 0; plru[index][2] <= 0; end
                    endcase
                    
                    // Pipeline remains stalled until we return to IDLE to naturally Hit
                    state <= IDLE; 
                end
            endcase
        end
    end

    // Output Logic
    // Immediately forward data on a hit.
    assign cpu_read_data = hit ? data[hit_way_idx][index][offset*32 +: 32] : 32'h0;
    
    // Stall if there is a miss, OR if the FSM is actively fetching/evicting data.
    assign dcache_stall  = (cpu_req_valid && !hit) || (state != IDLE);

    // AXI Master Static Routing
    // Address Channels (Zero out the lowest 4 bits for 16-byte alignment)
    assign m_axi_araddr  = {cpu_req_addr[31:4], 4'b0000};
    assign m_axi_awaddr  = {tags[victim_way][index], index, 4'b0000}; // MUST use Tag of victim

    // Control Handshakes
    assign m_axi_awvalid = (state == AXI_AW_START);
    assign m_axi_wvalid  = (state == AXI_W_WAIT);
    assign m_axi_bready  = (state == AXI_B_WAIT);
    assign m_axi_arvalid = (state == AXI_AR_START);
    assign m_axi_rready  = (state == AXI_R_WAIT);

    // Burst Configuration
    assign m_axi_awlen   = 8'd3;   // 4 beats
    assign m_axi_awsize  = 3'b010; // 4 bytes (32-bits) per beat
    assign m_axi_awburst = 2'b01;  // INCR
    assign m_axi_arlen   = 8'd3;
    assign m_axi_arsize  = 3'b010;
    assign m_axi_arburst = 2'b01;

    // Write Data Multiplexer (Slices out 32 bits from 128-bit line per beat)
    assign m_axi_wdata   = data[victim_way][index][beat_count*32 +: 32];
    assign m_axi_wstrb   = 4'b1111; // Always write full words to RAM on Write-Back
    assign m_axi_wlast = (state == AXI_W_WAIT) && (beat_count == 2'b11);

endmodule