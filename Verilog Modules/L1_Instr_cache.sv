`timescale 1ns/1ps
module L1I_Cache (
    input  logic         clk,
    input  logic         reset,
    
    input  logic [31:0]  cpu_pc,          
    input  logic         cpu_req_valid,   
    output logic [31:0]  cpu_instr_out,   
    output logic         cpu_stall,       

    // --- AXI4 Manager Read Interface ---
    // Read Address Channel (AR)
    output logic [31:0]  m_axi_araddr,
    output logic         m_axi_arvalid,
    input  logic         m_axi_arready,
    output logic [7:0]   m_axi_arlen,
    output logic [2:0]   m_axi_arsize,
    output logic [1:0]   m_axi_arburst,
    
    // Read Data Channel (R)
    input  logic [31:0]  m_axi_rdata,
    input  logic [1:0]   m_axi_rresp,
    input  logic         m_axi_rlast,
    input  logic         m_axi_rvalid,
    output logic         m_axi_rready
);

    // --- Cache Parameters & Address Slicing ---
    // 32-bit PC sliced into: Tag (23 bits), Index (5 bits -> 32 Sets), Offset (4 bits -> 16 Bytes/Line)
    wire [3:0]  offset = cpu_pc[3:0];
    wire [4:0]  index  = cpu_pc[8:4];
    wire [22:0] tag    = cpu_pc[31:9];

    // --- Physical SRAM Arrays (2-Way Set Associative) ---
    // Way 0
    logic         valid_0 [0:31];
    logic [22:0]  tag_0   [0:31];
    logic [127:0] data_0  [0:31];
    
    // Way 1
    logic         valid_1 [0:31];
    logic [22:0]  tag_1   [0:31];
    logic [127:0] data_1  [0:31];

    // --- Internal State & Buffers ---
    typedef enum logic [1:0] {COMPARE, AXI_AR_REQ, AXI_R_WAIT, ALLOCATE} state_t;
    state_t state, next_state;

    logic [127:0] line_buffer;
    logic [1:0]   beat_count;
    logic         target_way; // Pseudo-random/LRU replacement way pointer

    // --- Hit/Miss Logic ---
    logic hit_0, hit_1, cache_hit, cache_miss;
    
    assign hit_0      = valid_0[index] && (tag_0[index] == tag);
    assign hit_1      = valid_1[index] && (tag_1[index] == tag);
    assign cache_hit  = (hit_0 | hit_1) && cpu_req_valid;
    assign cache_miss = !cache_hit && cpu_req_valid;

    // --- CPU Data Output Multiplexer ---
    // Select the correct 32-bit word from the 128-bit cache line based on offset[3:2]
    logic [127:0] hit_data;
    assign hit_data = hit_0 ? data_0[index] : data_1[index];

    always_comb begin
        case (offset[3:2])
            2'b00: cpu_instr_out = hit_data[31:0];
            2'b01: cpu_instr_out = hit_data[63:32];
            2'b10: cpu_instr_out = hit_data[95:64];
            2'b11: cpu_instr_out = hit_data[127:96];
        endcase
    end

    // Stall CPU if there is a miss and we aren't done allocating
    assign cpu_stall = cache_miss || (state != COMPARE);


    // --- FSM Sequential Logic ---
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= COMPARE;
            beat_count <= 2'b00;
            target_way <= 1'b0;
            
            // Clear Valid Bits on Reset
            for (int i = 0; i < 32; i++) begin
                valid_0[i] <= 1'b0;
                valid_1[i] <= 1'b0;
            end
        end else begin
            state <= next_state;
            
            // Pseudo-random replacement strategy: toggle way every cycle
            target_way <= ~target_way; 

            // Shift Register: Assemble the 128-bit block as AXI beats arrive
            if (state == AXI_R_WAIT && m_axi_rvalid && m_axi_rready) begin
                // Shift existing data down by 32, bring in new 32-bit beat at the top
                line_buffer <= {m_axi_rdata, line_buffer[127:32]};
                beat_count  <= beat_count + 1'b1;
            end

            if (state == ALLOCATE) begin
                beat_count <= 2'b00; // Reset beat count for next miss
            end
        end
    end

    // --- SRAM Array Write (Allocate) Logic ---
    always_ff @(posedge clk) begin
        if (state == ALLOCATE) begin
            // Write the fully assembled 128-bit line_buffer into the physical cache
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


    // --- FSM Combinational Logic ---
    always_comb begin
        // Defaults
        next_state    = state;
        m_axi_arvalid = 1'b0;
        m_axi_rready  = 1'b0;

        case (state)
            COMPARE: begin
                if (cache_miss) begin
                    next_state = AXI_AR_REQ;
                end
            end

            AXI_AR_REQ: begin
                m_axi_arvalid = 1'b1; // Tell interconnect address is valid
                if (m_axi_arready) begin // Interconnect accepted the address
                    next_state = AXI_R_WAIT;
                end
            end

            AXI_R_WAIT: begin
                m_axi_rready = 1'b1; // Tell interconnect we can accept data
                // Wait for the final beat of the burst
                if (m_axi_rvalid && m_axi_rlast) begin 
                    next_state = ALLOCATE;
                end
            end

            ALLOCATE: begin
                // One cycle to write to SRAM arrays, then return to normal operation
                next_state = COMPARE;
            end
            
            default: next_state = COMPARE;
        endcase
    end

    // --- Continuous AXI Assignments ---
    // Align address to 16-byte boundary by zeroing the bottom 4 bits
    assign m_axi_araddr  = {cpu_pc[31:4], 4'b0000};
    
    // AXI Burst Configurations
    assign m_axi_arlen   = 8'd3;   // 4 beats total (Length is N-1)
    assign m_axi_arsize  = 3'b010; // 4 Bytes (32 bits) per beat
    assign m_axi_arburst = 2'b01;  // INCR (Incrementing) burst type

endmodule