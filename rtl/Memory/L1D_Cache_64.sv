`timescale 1ns/1ps
module L1D_Cache_64 #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 64,  // Configurable: 32 or 64
    parameter SETS = 64,        // 64 Sets x 4 Ways x 16 Bytes = 4096 Bytes (4KB)
    parameter WAYS = 4
)(
    input  logic                  clk,
    input  logic                  reset,
    
    // CPU Interface
    input  logic [ADDR_WIDTH-1:0] cpu_req_addr,
    input  logic                  cpu_req_valid,
    input  logic                  cpu_write_en,   
    input  logic [(DATA_WIDTH/8)-1:0] cpu_write_strb, 
    input  logic [DATA_WIDTH-1:0] cpu_write_data,
    output logic [DATA_WIDTH-1:0] cpu_read_data,
    output logic                  dcache_stall,

    // AXI4 Manager Interface
    // Write Address Channel
    output logic [ADDR_WIDTH-1:0] m_axi_awaddr,
    output logic                  m_axi_awvalid,
    input  logic                  m_axi_awready,
    output logic [7:0]            m_axi_awlen,
    output logic [2:0]            m_axi_awsize,
    output logic [1:0]            m_axi_awburst,
    
    // Write Data Channel
    output logic [DATA_WIDTH-1:0] m_axi_wdata,
    output logic [(DATA_WIDTH/8)-1:0] m_axi_wstrb,
    output logic                  m_axi_wlast,
    output logic                  m_axi_wvalid,
    input  logic                  m_axi_wready,
    
    // Write Response Channel
    input  logic [1:0]            m_axi_bresp,
    input  logic                  m_axi_bvalid,
    output logic                  m_axi_bready,

    // Read Address Channel
    output logic [ADDR_WIDTH-1:0] m_axi_araddr,
    output logic                  m_axi_arvalid,
    input  logic                  m_axi_arready,
    output logic [7:0]            m_axi_arlen,
    output logic [2:0]            m_axi_arsize,
    output logic [1:0]            m_axi_arburst,
    
    // Read Data Channel
    input  logic [DATA_WIDTH-1:0] m_axi_rdata,
    input  logic [1:0]            m_axi_rresp,
    input  logic                  m_axi_rlast,
    input  logic                  m_axi_rvalid,
    output logic                  m_axi_rready
);

    // Derived Constants for Parameterization
    localparam LINE_SIZE_BITS = 128; // Fixed 16-byte line
    localparam DATA_BYTES     = DATA_WIDTH / 8;
    localparam OFFSET_BITS    = $clog2(LINE_SIZE_BITS / 8); 
    localparam INDEX_BITS     = $clog2(SETS);
    localparam TAG_BITS       = ADDR_WIDTH - INDEX_BITS - OFFSET_BITS;
    
    localparam WORD_BITS      = $clog2(DATA_BYTES);
    localparam WORDS_PER_LINE = LINE_SIZE_BITS / DATA_WIDTH;
    localparam OFFSET_W_BITS  = (WORDS_PER_LINE > 1) ? $clog2(WORDS_PER_LINE) : 1;
    
    localparam AXI_BEATS      = LINE_SIZE_BITS / DATA_WIDTH;
    localparam BEAT_BITS      = (AXI_BEATS > 1) ? $clog2(AXI_BEATS) : 1;

    // Cache Storage Arrays
    logic [LINE_SIZE_BITS-1:0] data  [WAYS][SETS];
    logic [TAG_BITS-1:0]       tags  [WAYS][SETS];
    logic                      valid [WAYS][SETS];
    logic                      dirty [WAYS][SETS];
    logic [2:0]                plru  [SETS]; 

    // Address Slicing
    logic [TAG_BITS-1:0]      tag;
    logic [INDEX_BITS-1:0]    index;
    logic [OFFSET_W_BITS-1:0] offset; 

    assign tag    = cpu_req_addr[ADDR_WIDTH-1 : OFFSET_BITS+INDEX_BITS];
    assign index  = cpu_req_addr[OFFSET_BITS+INDEX_BITS-1 : OFFSET_BITS];
    
    // Handle case where line is exactly 1 word 
    generate
        if (WORDS_PER_LINE > 1) begin : gen_word_offset
            assign offset = cpu_req_addr[OFFSET_BITS-1 : WORD_BITS];
        end else begin : gen_single_word_offset
            assign offset = '0;
        end
    endgenerate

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
        if      (!valid[0][index]) victim_way = 2'd0;
        else if (!valid[1][index]) victim_way = 2'd1;
        else if (!valid[2][index]) victim_way = 2'd2;
        else if (!valid[3][index]) victim_way = 2'd3;
        else begin
            if (plru[index][0] == 0) // Pointing Left
                victim_way = (plru[index][1] == 0) ? 2'd0 : 2'd1;
            else                     // Pointing Right
                victim_way = (plru[index][2] == 0) ? 2'd2 : 2'd3;
        end
    end

    // FSM States
    typedef enum logic [2:0] {
        IDLE, AXI_AW_START, AXI_W_WAIT, AXI_B_WAIT, AXI_AR_START, AXI_R_WAIT, ALLOCATE
    } state_t;
    typedef logic [BEAT_BITS-1:0] beat_t;

    state_t state;
    beat_t                     beat_count;
    logic [LINE_SIZE_BITS-1:0] line_buffer;

    // Main Sequential Block
    always_ff @(posedge clk) begin
        if (reset) begin
            state <= IDLE;
            beat_count <= '0;
            line_buffer <= {{(LINE_SIZE_BITS-4){1'b0}}, m_axi_bresp, m_axi_rresp};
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
                                // Apply parameterized byte-enables
                                for (int b = 0; b < DATA_BYTES; b++) begin
                                    if (cpu_write_strb[b]) 
                                        data[hit_way_idx][index][int'(offset)*DATA_WIDTH + b*8 +: 8] <= cpu_write_data[b*8 +: 8];
                                end
                                dirty[hit_way_idx][index] <= 1'b1;
                            end
                            // Update PLRU tree
                            case (hit_way_idx)
                                2'd0: begin plru[index][0] <= 1'b1; plru[index][1] <= 1'b1; end
                                2'd1: begin plru[index][0] <= 1'b1; plru[index][1] <= 1'b0; end
                                2'd2: begin plru[index][0] <= 1'b0; plru[index][2] <= 1'b1; end
                                2'd3: begin plru[index][0] <= 1'b0; plru[index][2] <= 1'b0; end
                                default: ;
                            endcase
                        end 
                        else begin
                            // 2. MISS: Trigger Eviction or Refill
                            if (valid[victim_way][index] && dirty[victim_way][index]) begin
                                state <= AXI_AW_START;
                            end else begin
                                state <= AXI_AR_START;
                            end
                        end
                    end
                end

                // WRITE-BACK SEQUENCE 
                AXI_AW_START: begin
                    if (m_axi_awready) begin
                        state <= AXI_W_WAIT;
                        beat_count <= '0;
                    end
                end

                AXI_W_WAIT: begin
                    if (m_axi_wready) begin
                        if (beat_count == beat_t'(AXI_BEATS - 1)) state <= AXI_B_WAIT;
                        else beat_count <= beat_count + beat_t'(1);
                    end
                end

                AXI_B_WAIT: begin
                    if (m_axi_bvalid) state <= AXI_AR_START;
                end

                // REFILL SEQUENCE 
                AXI_AR_START: begin
                    if (m_axi_arready) begin
                        state <= AXI_R_WAIT;
                        beat_count <= '0;
                    end
                end

                AXI_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        line_buffer[int'(beat_count)*DATA_WIDTH +: DATA_WIDTH] <= m_axi_rdata;
                        if (m_axi_rlast) state <= ALLOCATE;
                        else beat_count <= beat_count + beat_t'(1);
                    end
                end

                ALLOCATE: begin
                    // Write new line into cache array
                    data[victim_way][index]  <= line_buffer;
                    tags[victim_way][index]  <= tag;
                    valid[victim_way][index] <= 1'b1;
                    dirty[victim_way][index] <= 1'b0;
                    
                    // Update PLRU tree
                    case (victim_way)
                        2'd0: begin plru[index][0] <= 1'b1; plru[index][1] <= 1'b1; end
                        2'd1: begin plru[index][0] <= 1'b1; plru[index][1] <= 1'b0; end
                        2'd2: begin plru[index][0] <= 1'b0; plru[index][2] <= 1'b1; end
                        2'd3: begin plru[index][0] <= 1'b0; plru[index][2] <= 1'b0; end
                        default: ;
                    endcase
                    
                    state <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end

    // Output Logic
    assign cpu_read_data = hit ? data[hit_way_idx][index][int'(offset)*DATA_WIDTH +: DATA_WIDTH] : '0;
    assign dcache_stall  = (cpu_req_valid && !hit) || (state != IDLE);

    // AXI Master Static Routing
    assign m_axi_araddr  = {cpu_req_addr[ADDR_WIDTH-1:OFFSET_BITS], {OFFSET_BITS{1'b0}}};
    assign m_axi_awaddr  = {tags[victim_way][index], index, {OFFSET_BITS{1'b0}}};

    // Control Handshakes
    assign m_axi_awvalid = (state == AXI_AW_START);
    assign m_axi_wvalid  = (state == AXI_W_WAIT);
    assign m_axi_bready  = (state == AXI_B_WAIT);
    assign m_axi_arvalid = (state == AXI_AR_START);
    assign m_axi_rready  = (state == AXI_R_WAIT);

    // Burst Configuration
    assign m_axi_awlen   = 8'($unsigned(AXI_BEATS - 1));
    assign m_axi_awsize  = 3'($unsigned($clog2(DATA_BYTES)));
    assign m_axi_awburst = 2'b01; // INCR
    
    assign m_axi_arlen   = 8'($unsigned(AXI_BEATS - 1));
    assign m_axi_arsize  = 3'($unsigned($clog2(DATA_BYTES)));
    assign m_axi_arburst = 2'b01; // INCR

    // Write Data Multiplexer
    assign m_axi_wdata   = data[victim_way][index][int'(beat_count)*DATA_WIDTH +: DATA_WIDTH];
    assign m_axi_wstrb   = {DATA_BYTES{1'b1}}; 
    assign m_axi_wlast   = (state == AXI_W_WAIT) && (beat_count == beat_t'(AXI_BEATS - 1));

endmodule
