`timescale 1ns/1ps
module L1D_Cache_64 #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 64,  // Fixed 64-bit SRAM-backed implementation (4KB = 4 x 128x64b)
    parameter SETS = 64,        // 64 Sets x 4 Ways x 16 Bytes = 4096 Bytes (4KB)
    parameter WAYS = 4
)(
    input  logic                  clk,
    input  logic                  reset,

    // CPU Interface (100% unchanged port list for future LSQ)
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

    // Derived Constants
    localparam LINE_SIZE_BITS = 128; // Fixed 16-byte line
    localparam DATA_BYTES     = DATA_WIDTH / 8;
    localparam OFFSET_BITS    = $clog2(LINE_SIZE_BITS / 8); // 4
    localparam INDEX_BITS     = $clog2(SETS);               // 6
    localparam TAG_BITS       = ADDR_WIDTH - INDEX_BITS - OFFSET_BITS; // 22

    localparam WORD_BITS      = $clog2(DATA_BYTES);         // 3
    localparam WORDS_PER_LINE = LINE_SIZE_BITS / DATA_WIDTH; // 2
    localparam OFFSET_W_BITS  = (WORDS_PER_LINE > 1) ? $clog2(WORDS_PER_LINE) : 1; // 1

    localparam AXI_BEATS      = LINE_SIZE_BITS / DATA_WIDTH; // 2
    localparam BEAT_BITS      = (AXI_BEATS > 1) ? $clog2(AXI_BEATS) : 1; // 1

    // Tag, Metadata & PLRU Arrays (Flip-Flops)
    logic [TAG_BITS-1:0] tags  [WAYS][SETS];
    logic                valid [WAYS][SETS];
    logic                dirty [WAYS][SETS];
    logic [2:0]          plru  [SETS];

    // Address Slicing
    logic [TAG_BITS-1:0]      tag;
    logic [INDEX_BITS-1:0]    index;
    logic [OFFSET_W_BITS-1:0] offset;

    assign tag    = cpu_req_addr[ADDR_WIDTH-1 : OFFSET_BITS+INDEX_BITS];
    assign index  = cpu_req_addr[OFFSET_BITS+INDEX_BITS-1 : OFFSET_BITS];

    generate
        if (WORDS_PER_LINE > 1) begin : gen_word_offset
            assign offset = cpu_req_addr[OFFSET_BITS-1 : WORD_BITS];
        end else begin : gen_single_word_offset
            assign offset = '0;
        end
    endgenerate

    // Unused tie-off for response / sub-word bits
    logic _unused_l1d;
    assign _unused_l1d = &{1'b0, m_axi_bresp, m_axi_rresp, cpu_req_addr[WORD_BITS-1:0]};

    // Hit/Miss Logic
    logic       hit;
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
            if (plru[index][0] == 1'b0)
                victim_way = (plru[index][1] == 1'b0) ? 2'd0 : 2'd1;
            else
                victim_way = (plru[index][2] == 1'b0) ? 2'd2 : 2'd3;
        end
    end

    // FSM States
    typedef enum logic [2:0] {
        IDLE,
        READ_RESP,
        AXI_AW_START,
        AXI_W_WAIT,
        AXI_B_WAIT,
        AXI_AR_START,
        AXI_R_WAIT,
        ALLOCATE
    } state_t;
    typedef logic [BEAT_BITS-1:0] beat_t;

    state_t               state;
    beat_t                beat_count;
    logic [1:0]           hit_way_reg;
    logic [1:0]           victim_way_reg;
    logic [TAG_BITS-1:0]  miss_tag_reg;
    logic [INDEX_BITS-1:0] miss_index_reg;
    logic [TAG_BITS-1:0]  evict_tag_reg;

    // --- Synchronous SRAM Data Arrays (4 Ways x 128 x 64b = 4 KB) ---
    logic        sram_cs_n  [WAYS];
    logic        sram_we_n  [WAYS];
    logic [7:0]  sram_wmask [WAYS];
    logic [6:0]  sram_addr  [WAYS];
    logic [63:0] sram_din   [WAYS];
    logic [63:0] sram_dout  [WAYS];

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            sram_cs_n[w]  = 1'b1;
            sram_we_n[w]  = 1'b1;
            sram_wmask[w] = 8'h00;
            sram_addr[w]  = {index, offset};
            sram_din[w]   = cpu_write_data;
        end

        case (state)
            IDLE: begin
                if (cpu_req_valid) begin
                    if (hit) begin
                        sram_cs_n[hit_way_idx]  = 1'b0;
                        sram_addr[hit_way_idx]  = {index, offset};
                        if (cpu_write_en) begin
                            // Single-cycle Store Hit write directly into SRAM
                            sram_we_n[hit_way_idx]  = 1'b0;
                            sram_wmask[hit_way_idx] = cpu_write_strb;
                            sram_din[hit_way_idx]   = cpu_write_data;
                        end else begin
                            // Cycle 0 of 1-cycle synchronous Load Hit read
                            sram_we_n[hit_way_idx]  = 1'b1;
                        end
                    end else if (valid[victim_way][index] && dirty[victim_way][index]) begin
                        // Pre-read beat 0 of dirty victim line before AXI_AW_START
                        sram_cs_n[victim_way] = 1'b0;
                        sram_we_n[victim_way] = 1'b1;
                        sram_addr[victim_way] = {index, 1'b0};
                    end
                end
            end

            AXI_AW_START: begin
                // Keep beat 0 freshly driven on sram_dout[victim_way_reg]
                sram_cs_n[victim_way_reg] = 1'b0;
                sram_we_n[victim_way_reg] = 1'b1;
                sram_addr[victim_way_reg] = {miss_index_reg, 1'b0};
            end

            AXI_W_WAIT: begin
                // Stream beat 0 while pre-reading beat 1 on handshake; keep beat 1 driven until accepted
                sram_cs_n[victim_way_reg] = 1'b0;
                sram_we_n[victim_way_reg] = 1'b1;
                if (beat_count == 1'b0 && m_axi_wready) begin
                    sram_addr[victim_way_reg] = {miss_index_reg, 1'b1};
                end else begin
                    sram_addr[victim_way_reg] = {miss_index_reg, beat_count};
                end
            end

            AXI_R_WAIT: begin
                // Direct AXI-to-SRAM refill write (eliminates 128-bit line_buffer)
                if (m_axi_rvalid) begin
                    sram_cs_n[victim_way_reg]  = 1'b0;
                    sram_we_n[victim_way_reg]  = 1'b0;
                    sram_wmask[victim_way_reg] = 8'hFF;
                    sram_addr[victim_way_reg]  = {miss_index_reg, beat_count};
                    sram_din[victim_way_reg]   = m_axi_rdata;
                end
            end

            default: ;
        endcase
    end

    genvar g_w;
    generate
        for (g_w = 0; g_w < WAYS; g_w++) begin : gen_way
            sram_sp_64x128_wm u_data_sram (
                .clk   (clk),
                .cs_n  (sram_cs_n[g_w]),
                .we_n  (sram_we_n[g_w]),
                .wmask (sram_wmask[g_w]),
                .addr  (sram_addr[g_w]),
                .din   (sram_din[g_w]),
                .dout  (sram_dout[g_w])
            );
        end
    endgenerate

    // Main Sequential Block
    always_ff @(posedge clk) begin
        if (reset) begin
            state          <= IDLE;
            beat_count     <= '0;
            hit_way_reg    <= 2'd0;
            victim_way_reg <= 2'd0;
            miss_tag_reg   <= '0;
            miss_index_reg <= '0;
            evict_tag_reg  <= '0;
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
                            if (cpu_write_en) begin
                                // Store Hit: single-cycle SRAM write + mark dirty
                                dirty[hit_way_idx][index] <= 1'b1;
                            end else begin
                                // Load Hit: 1-cycle synchronous read response
                                hit_way_reg <= hit_way_idx;
                                state       <= READ_RESP;
                            end
                            // Update PLRU tree
                            case (hit_way_idx)
                                2'd0: begin plru[index][0] <= 1'b1; plru[index][1] <= 1'b1; end
                                2'd1: begin plru[index][0] <= 1'b1; plru[index][1] <= 1'b0; end
                                2'd2: begin plru[index][0] <= 1'b0; plru[index][2] <= 1'b1; end
                                2'd3: begin plru[index][0] <= 1'b0; plru[index][2] <= 1'b0; end
                                default: ;
                            endcase
                        end else begin
                            // Miss: latch miss metadata and trigger eviction or refill
                            victim_way_reg <= victim_way;
                            miss_tag_reg   <= tag;
                            miss_index_reg <= index;
                            evict_tag_reg  <= tags[victim_way][index];
                            if (valid[victim_way][index] && dirty[victim_way][index]) begin
                                state <= AXI_AW_START;
                            end else begin
                                state <= AXI_AR_START;
                            end
                        end
                    end
                end

                READ_RESP: begin
                    state <= IDLE;
                end

                // WRITE-BACK SEQUENCE
                AXI_AW_START: begin
                    if (m_axi_awready) begin
                        state      <= AXI_W_WAIT;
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
                        state      <= AXI_R_WAIT;
                        beat_count <= '0;
                    end
                end

                AXI_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        if (m_axi_rlast) state <= ALLOCATE;
                        else beat_count <= beat_count + beat_t'(1);
                    end
                end

                ALLOCATE: begin
                    tags[victim_way_reg][miss_index_reg]  <= miss_tag_reg;
                    valid[victim_way_reg][miss_index_reg] <= 1'b1;
                    dirty[victim_way_reg][miss_index_reg] <= 1'b0;

                    case (victim_way_reg)
                        2'd0: begin plru[miss_index_reg][0] <= 1'b1; plru[miss_index_reg][1] <= 1'b1; end
                        2'd1: begin plru[miss_index_reg][0] <= 1'b1; plru[miss_index_reg][1] <= 1'b0; end
                        2'd2: begin plru[miss_index_reg][0] <= 1'b0; plru[miss_index_reg][2] <= 1'b1; end
                        2'd3: begin plru[miss_index_reg][0] <= 1'b0; plru[miss_index_reg][2] <= 1'b0; end
                        default: ;
                    endcase

                    state <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end

    // Output Logic
    assign cpu_read_data = (state == READ_RESP) ? sram_dout[hit_way_reg] : '0;
    assign dcache_stall  = (state == IDLE)      ? (cpu_req_valid && (!hit || !cpu_write_en)) :
                           (state == READ_RESP) ? 1'b0 :
                                                  1'b1;

    // AXI Master Static Routing
    assign m_axi_araddr  = {miss_tag_reg, miss_index_reg, {OFFSET_BITS{1'b0}}};
    assign m_axi_awaddr  = {evict_tag_reg, miss_index_reg, {OFFSET_BITS{1'b0}}};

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

    // Write Data Multiplexer (directly from synchronous SRAM dout)
    assign m_axi_wdata   = sram_dout[victim_way_reg];
    assign m_axi_wstrb   = {DATA_BYTES{1'b1}};
    assign m_axi_wlast   = (state == AXI_W_WAIT) && (beat_count == beat_t'(AXI_BEATS - 1));

endmodule
