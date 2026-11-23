`timescale 1ns/1ps
module L1I_Cache (
    input  logic         clk,
    input  logic         reset,
    
    // --- CPU Interface ---
    input  logic [31:0]  cpu_pc,          
    input  logic         cpu_req_valid,   
    output logic [31:0]  cpu_instr_out,   
    output logic         cpu_stall,       

    // --- AXI4 Manager Read Interface ---
    output logic [31:0]  m_axi_araddr,
    output logic         m_axi_arvalid,
    input  logic         m_axi_arready,
    output logic [7:0]   m_axi_arlen,
    output logic [2:0]   m_axi_arsize,
    output logic [1:0]   m_axi_arburst,
    
    input  logic [31:0]  m_axi_rdata,
    input  logic [1:0]   m_axi_rresp,
    input  logic         m_axi_rlast,
    input  logic         m_axi_rvalid,
    output logic         m_axi_rready
);

    // --- Parameters ---
    localparam SETS = 32;
    localparam WAYS = 2;

    // --- Address Slicing ---
    // 32-bit PC sliced into: Tag (23 bits), Index (5 bits -> 32 Sets), Offset (4 bits -> 16 Bytes/Line)
    wire [3:0]  offset = cpu_pc[3:0];
    wire [4:0]  index  = cpu_pc[8:4];
    wire [22:0] tag    = cpu_pc[31:9];

    // --- Physical Storage (Consolidated for single-block driving) ---
    logic         valid [0:WAYS-1][0:SETS-1];
    logic [22:0]  tags  [0:WAYS-1][0:SETS-1];
    logic [127:0] data  [0:WAYS-1][0:SETS-1];

    // --- Internal State & Buffers ---
    typedef enum logic [1:0] {
        COMPARE, 
        AXI_AR_REQ, 
        AXI_R_WAIT, 
        ALLOCATE
    } state_t;
    state_t state;

    logic [127:0] line_buffer;
    logic [1:0]   beat_count;
    logic         target_way; // Pseudo-random replacement way pointer

    // --- Hit/Miss Logic ---
    logic [WAYS-1:0] hit_ways;
    assign hit_ways[0] = valid[0][index] && (tags[0][index] == tag);
    assign hit_ways[1] = valid[1][index] && (tags[1][index] == tag);
    
    wire cache_hit  = (hit_ways != 2'b00) && cpu_req_valid;
    wire cache_miss = (hit_ways == 2'b00) && cpu_req_valid;

    // --- Data Path ---
    logic [127:0] hit_data;
    always_comb begin
        case (1'b1)
            hit_ways[0]: hit_data = data[0][index];
            hit_ways[1]: hit_data = data[1][index];
            default:     hit_data = 128'b0;
        endcase
    end

    // Select the correct 32-bit word from the 128-bit cache line based on offset[3:2]
    assign cpu_instr_out = hit_data[{offset[3:2], 5'b0} +: 32];
    
    // Stall CPU if there is a miss and we aren't done allocating
    assign cpu_stall = cpu_req_valid && (!cache_hit || state != COMPARE);

    // --- Consolidated Control & Memory Logic ---
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state       <= COMPARE;
            beat_count  <= 2'b00;
            target_way  <= 1'b0;
            line_buffer <= {126'b0, m_axi_rresp};
            
            // Clear Valid Bits on Reset
            for (int w = 0; w < WAYS; w++) begin
                for (int i = 0; i < SETS; i++) begin
                    valid[w][i] <= 1'b0;
                end
            end
        end else begin
            case (state)
                COMPARE: begin
                    if (cache_miss) begin
                        state <= AXI_AR_REQ;
                    end else if (cache_hit) begin
                        target_way <= ~target_way; // Simple toggle for replacement policy
                    end
                end

                AXI_AR_REQ: begin
                    if (m_axi_arready) begin
                        state <= AXI_R_WAIT;
                        beat_count <= 2'b00;
                    end
                end

                AXI_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        // Assemble the line buffer dynamically based on beat count
                        line_buffer[{beat_count, 5'b0} +: 32] <= m_axi_rdata; 
                        beat_count <= beat_count + 2'd1;
                        
                        if (m_axi_rlast) begin 
                            state <= ALLOCATE;
                        end
                    end
                end

                ALLOCATE: begin
                    // Write the fully assembled line_buffer into the physical cache
                    valid[target_way][index] <= 1'b1;
                    tags[target_way][index]  <= tag;
                    data[target_way][index]  <= line_buffer;
                    
                    state <= COMPARE; // Return to resolve CPU request
                end
                default: state <= COMPARE;
            endcase
        end
    end

    // --- Continuous AXI Assignments ---
    // Align address to 16-byte boundary by zeroing the bottom 4 bits
    assign m_axi_araddr  = {cpu_pc[31:4], 4'b0000};
    
    // AXI Burst Configurations
    assign m_axi_arlen   = 8'd3;   // 4 beats total (Length is N-1)
    assign m_axi_arsize  = 3'b010; // 4 Bytes (32 bits) per beat
    assign m_axi_arburst = 2'b01;  // INCR (Incrementing) burst type
    
    // Static AXI Handshakes
    assign m_axi_arvalid = (state == AXI_AR_REQ);
    assign m_axi_rready  = (state == AXI_R_WAIT);

endmodule
