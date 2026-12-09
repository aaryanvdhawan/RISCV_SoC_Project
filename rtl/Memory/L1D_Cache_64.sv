`timescale 1ns/1ps
module L1D_Cache_64 #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 64,  // Fixed 64-bit SRAM-backed implementation (4KB Data + 704B Tag SRAM)
    parameter SETS = 64,        // 64 Sets x 4 Ways x 16 Bytes = 4096 Bytes (4KB)
    parameter WAYS = 4
)(
    input  logic                  clk,
    input  logic                  reset,

    // CPU Interface (Zero-Synonym VIPT: virtual index, physical PPN tag)
    input  logic [ADDR_WIDTH-1:0] cpu_req_addr,
    input  logic [19:0]           cpu_pa_ppn,      // Physical Page Number from D-TLB (PA[31:12])
    input  logic                  cpu_tlb_hit,     // 1 when D-TLB translation is valid (including Bare mode)
    input  logic                  cpu_page_fault,  // 1 on D-TLB/PTW page or access fault (suppresses op, clears stall)
    input  logic                  cpu_req_valid,
    input  logic                  cpu_uncacheable, // 1 = uncacheable MMIO bypass (non-allocating single-beat AXI4)
    input  logic                  cpu_write_en,
    input  logic [(DATA_WIDTH/8)-1:0] cpu_write_strb,
    input  logic [DATA_WIDTH-1:0] cpu_write_data,
    output logic [DATA_WIDTH-1:0] cpu_read_data,
    output logic                  dcache_stall,
    output logic                  cpu_bus_fault,   // 1-cycle pulse on AXI RRESP/BRESP != OKAY (with dcache_stall=0)
    output logic                  perf_miss_pulse, // 1-cycle registered pulse after a cacheable request misses in TAG_CHECK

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

    // Compact Metadata & PLRU Arrays (Flip-Flops: 704 bits total; bulk 5,632-bit tags live in u_tag_sram)
    logic       valid [WAYS][SETS];
    logic       dirty [WAYS][SETS];
    logic [2:0] plru  [SETS];

    // Address Slicing (VIPT: Virtual Index [9:4] subset of 4KB page offset, Physical Tag [31:10])
    logic [TAG_BITS-1:0]      tag;
    logic [INDEX_BITS-1:0]    index;
    logic [OFFSET_W_BITS-1:0] offset;

    assign tag    = {cpu_pa_ppn, cpu_req_addr[11:10]};
    assign index  = cpu_req_addr[OFFSET_BITS+INDEX_BITS-1 : OFFSET_BITS];

    wire req_translated_valid = cpu_req_valid && cpu_tlb_hit && !cpu_page_fault;

    generate
        if (WORDS_PER_LINE > 1) begin : gen_word_offset
            assign offset = cpu_req_addr[OFFSET_BITS-1 : WORD_BITS];
        end else begin : gen_single_word_offset
            assign offset = '0;
        end
    endgenerate

    // Unused tie-off for upper VA bits (translated via cpu_pa_ppn) & sub-word offsets
    logic _unused_l1d;
    assign _unused_l1d = &{1'b0, cpu_req_addr[ADDR_WIDTH-1:12], cpu_req_addr[WORD_BITS-1:0]};

    // Main Cache, Refill & Uncacheable MMIO Bypass FSM States
    typedef enum logic [3:0] {
        IDLE,
        TAG_CHECK,
        TAG_RESP,
        VB_CAP_0,
        VB_CAP_1,
        VB_COMMIT,
        AXI_AR_START,
        AXI_R_WAIT,
        ALLOCATE,
        UC_AR_START,
        UC_R_WAIT,
        UC_AW_START,
        UC_W_WAIT,
        UC_B_WAIT,
        UC_RESP
    } state_t;

    // Decoupled 1-Entry Writeback Victim Buffer FSM States
    typedef enum logic [1:0] {
        VB_IDLE,
        VB_AW_START,
        VB_W_WAIT,
        VB_B_WAIT
    } vb_state_t;

    typedef logic [BEAT_BITS-1:0] beat_t;

    state_t                   state;
    vb_state_t                vb_state;
    beat_t                    beat_count;
    beat_t                    vb_beat_count;

    // Bus-fault latches, perf counter pulse & uncacheable read buffer
    logic                     refill_err_q;
    logic                     uc_err_q;
    logic                     perf_miss_pulse_q;
    logic [DATA_WIDTH-1:0]    uc_rdata_q;

    // Unreset request & datapath capture registers (strictly gated by FSM states)
    logic [TAG_BITS-1:0]      req_tag_reg;
    logic [INDEX_BITS-1:0]    req_index_reg;
    logic [OFFSET_W_BITS-1:0] req_offset_reg;
    logic                     req_write_en_reg;
    logic [DATA_BYTES-1:0]    req_write_strb_reg;
    logic [DATA_WIDTH-1:0]    req_write_data_reg;
    logic [WAYS-1:0]          req_valid_q;
    logic [WAYS-1:0]          req_dirty_q;
    logic [2:0]               req_plru_q;
    logic [1:0]               hit_way_idx_q;
    logic [DATA_WIDTH-1:0]    hit_rdata_q;
    logic [1:0]               victim_way_reg;
    logic [TAG_BITS-1:0]      evict_tag_reg;

    // 1-Entry Writeback Victim Buffer Storage (128-bit line + aligned line address)
    logic [ADDR_WIDTH-1:0]    vb_addr;
    logic [127:0]             vb_data;

    // Coherency hazard check: stall demand AR refill if targeting the line draining in victim buffer
    logic vb_busy;
    logic vb_addr_conflict;
    assign vb_busy          = (vb_state != VB_IDLE);
    assign vb_addr_conflict = vb_busy && (vb_addr == {req_tag_reg, req_index_reg, {OFFSET_BITS{1'b0}}});

    // --- Synchronous Tag SRAM (1 x 64 x 88b = 4 Ways x 22-bit Tags, per-way masked) ---
    logic        tag_cs_n;
    logic        tag_we_n;
    logic [3:0]  tag_wmask;
    logic [5:0]  tag_addr;
    logic [87:0] tag_din;
    logic [87:0] tag_dout;

    sram_sp_88x64_wm4 u_tag_sram (
        .clk   (clk),
        .cs_n  (tag_cs_n),
        .we_n  (tag_we_n),
        .wmask (tag_wmask),
        .addr  (tag_addr),
        .din   (tag_din),
        .dout  (tag_dout)
    );

    // Unpack 4 way tags from Tag SRAM output
    logic [TAG_BITS-1:0] way_tag [WAYS];
    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            way_tag[w] = tag_dout[w*22 +: 22];
        end
    end

    // Hit/Miss Logic (evaluated in TAG_CHECK against registered Tag SRAM + pre-read valid shadow)
    logic [WAYS-1:0] hit_ways;
    logic            hit;
    logic [1:0]      hit_way_idx;

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            hit_ways[w] = req_valid_q[w] && (way_tag[w] == req_tag_reg);
        end
        hit = |hit_ways;

        hit_way_idx = 2'd0;
        if      (hit_ways[0]) hit_way_idx = 2'd0;
        else if (hit_ways[1]) hit_way_idx = 2'd1;
        else if (hit_ways[2]) hit_way_idx = 2'd2;
        else if (hit_ways[3]) hit_way_idx = 2'd3;
    end

    // PLRU Victim Selection (evaluated in TAG_CHECK using pre-read valid/plru shadows)
    logic [1:0] victim_way;
    always_comb begin
        if      (!req_valid_q[0]) victim_way = 2'd0;
        else if (!req_valid_q[1]) victim_way = 2'd1;
        else if (!req_valid_q[2]) victim_way = 2'd2;
        else if (!req_valid_q[3]) victim_way = 2'd3;
        else begin
            if (req_plru_q[0] == 1'b0)
                victim_way = (req_plru_q[1] == 1'b0) ? 2'd0 : 2'd1;
            else
                victim_way = (req_plru_q[2] == 1'b0) ? 2'd2 : 2'd3;
        end
    end

    // --- Synchronous Data SRAM Arrays (4 Ways x 128 x 64b = 4 KB) ---
    logic        sram_cs_n  [WAYS];
    logic        sram_we_n  [WAYS];
    logic [7:0]  sram_wmask [WAYS];
    logic [6:0]  sram_addr  [WAYS];
    logic [63:0] sram_din   [WAYS];
    logic [63:0] sram_dout  [WAYS];

    always_comb begin
        // Default: Tag SRAM idle
        tag_cs_n  = 1'b1;
        tag_we_n  = 1'b1;
        tag_wmask = 4'b0000;
        tag_addr  = index;
        tag_din   = {4{req_tag_reg}};

        // Default: Data SRAMs idle
        for (int w = 0; w < WAYS; w++) begin
            sram_cs_n[w]  = 1'b1;
            sram_we_n[w]  = 1'b1;
            sram_wmask[w] = 8'h00;
            sram_addr[w]  = {index, offset};
            sram_din[w]   = req_write_data_reg;
        end

        case (state)
            IDLE: begin
                if (req_translated_valid && !cpu_uncacheable) begin
                    // Parallel Tag SRAM + 4-way speculative Data SRAM read
                    tag_cs_n = 1'b0;
                    tag_we_n = 1'b1;
                    tag_addr = index;

                    for (int w = 0; w < WAYS; w++) begin
                        sram_cs_n[w] = 1'b0;
                        sram_we_n[w] = 1'b1;
                        sram_addr[w] = {index, offset};
                    end
                end
            end

            TAG_RESP: begin
                if (req_write_en_reg) begin
                    // Store Hit: masked write into registered hitting way's Data SRAM
                    sram_cs_n[hit_way_idx_q]  = 1'b0;
                    sram_we_n[hit_way_idx_q]  = 1'b0;
                    sram_wmask[hit_way_idx_q] = req_write_strb_reg;
                    sram_addr[hit_way_idx_q]  = {req_index_reg, req_offset_reg};
                    sram_din[hit_way_idx_q]   = req_write_data_reg;
                end
            end

            VB_CAP_0: begin
                // Once victim buffer is free, issue local SRAM read for dirty beat 0
                if (!vb_busy) begin
                    sram_cs_n[victim_way_reg] = 1'b0;
                    sram_we_n[victim_way_reg] = 1'b1;
                    sram_addr[victim_way_reg] = {req_index_reg, 1'b0};
                end
            end

            VB_CAP_1: begin
                // Issue local SRAM read for dirty beat 1 (while beat 0 latches into vb_data[63:0])
                sram_cs_n[victim_way_reg] = 1'b0;
                sram_we_n[victim_way_reg] = 1'b1;
                sram_addr[victim_way_reg] = {req_index_reg, 1'b1};
            end

            AXI_R_WAIT: begin
                // Direct AXI-to-SRAM refill write (eliminates 128-bit refill line_buffer)
                if (m_axi_rvalid) begin
                    sram_cs_n[victim_way_reg]  = 1'b0;
                    sram_we_n[victim_way_reg]  = 1'b0;
                    sram_wmask[victim_way_reg] = 8'hFF;
                    sram_addr[victim_way_reg]  = {req_index_reg, beat_count};
                    sram_din[victim_way_reg]   = m_axi_rdata;
                end
            end

            ALLOCATE: begin
                if (!refill_err_q) begin
                    // Write new 22-bit tag into victim_way_reg slice of Tag SRAM
                    tag_cs_n  = 1'b0;
                    tag_we_n  = 1'b0;
                    tag_wmask = 4'b0001 << victim_way_reg;
                    tag_addr  = req_index_reg;
                    tag_din   = {4{req_tag_reg}};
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

    // Main Control & Metadata Sequential Block (Minimal Synchronous Reset Fanout)
    always_ff @(posedge clk) begin
        if (reset) begin
            state             <= IDLE;
            vb_state          <= VB_IDLE;
            beat_count        <= '0;
            vb_beat_count     <= '0;
            refill_err_q      <= 1'b0;
            uc_err_q          <= 1'b0;
            perf_miss_pulse_q <= 1'b0;
            for (int i = 0; i < WAYS; i++) begin
                for (int j = 0; j < SETS; j++) begin
                    valid[i][j] <= 1'b0;
                    dirty[i][j] <= 1'b0;
                end
            end
            for (int j = 0; j < SETS; j++) plru[j] <= 3'b000;
        end else begin
            // Registered 1-cycle miss pulse (breaks Tag SRAM combinational path out of L1D_Cache_64)
            perf_miss_pulse_q <= (state == TAG_CHECK) && !hit;

            // --- 1. Main Cache, Refill & Uncacheable MMIO FSM ---
            case (state)
                IDLE: begin
                    if (req_translated_valid) begin
                        if (cpu_uncacheable) begin
                            uc_err_q <= 1'b0;
                            state    <= cpu_write_en ? UC_AW_START : UC_AR_START;
                        end else begin
                            state <= TAG_CHECK;
                        end
                    end
                end

                TAG_CHECK: begin
                    if (hit) begin
                        if (req_write_en_reg) begin
                            dirty[hit_way_idx][req_index_reg] <= 1'b1;
                        end
                        case (hit_way_idx)
                            2'd0: begin plru[req_index_reg][0] <= 1'b1; plru[req_index_reg][1] <= 1'b1; end
                            2'd1: begin plru[req_index_reg][0] <= 1'b1; plru[req_index_reg][1] <= 1'b0; end
                            2'd2: begin plru[req_index_reg][0] <= 1'b0; plru[req_index_reg][2] <= 1'b1; end
                            2'd3: begin plru[req_index_reg][0] <= 1'b0; plru[req_index_reg][2] <= 1'b0; end
                            default: ;
                        endcase
                        state <= TAG_RESP;
                    end else begin
                        if (req_valid_q[victim_way] && req_dirty_q[victim_way]) begin
                            state <= VB_CAP_0;
                        end else begin
                            state <= AXI_AR_START;
                        end
                    end
                end

                TAG_RESP: begin
                    state <= IDLE;
                end

                // LOCAL DIRTY VICTIM CAPTURE INTO 1-ENTRY WRITEBACK BUFFER
                VB_CAP_0: begin
                    if (!vb_busy) begin
                        state <= VB_CAP_1;
                    end
                end

                VB_CAP_1: begin
                    state <= VB_COMMIT;
                end

                VB_COMMIT: begin
                    // Evicted line now owned by victim buffer; clear cache metadata immediately
                    valid[victim_way_reg][req_index_reg] <= 1'b0;
                    dirty[victim_way_reg][req_index_reg] <= 1'b0;
                    state <= AXI_AR_START;
                end

                // REFILL SEQUENCE (Read Priority Over Writes, guarded by vb_addr_conflict)
                AXI_AR_START: begin
                    if (!vb_addr_conflict && m_axi_arready) begin
                        state        <= AXI_R_WAIT;
                        beat_count   <= '0;
                        refill_err_q <= 1'b0;
                    end
                end

                AXI_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        if (m_axi_rresp != 2'b00) begin
                            refill_err_q <= 1'b1;
                        end
                        if (m_axi_rlast) state <= ALLOCATE;
                        else beat_count <= beat_count + beat_t'(1);
                    end
                end

                ALLOCATE: begin
                    if (!refill_err_q) begin
                        valid[victim_way_reg][req_index_reg] <= 1'b1;
                        dirty[victim_way_reg][req_index_reg] <= 1'b0;

                        case (victim_way_reg)
                            2'd0: begin plru[req_index_reg][0] <= 1'b1; plru[req_index_reg][1] <= 1'b1; end
                            2'd1: begin plru[req_index_reg][0] <= 1'b1; plru[req_index_reg][1] <= 1'b0; end
                            2'd2: begin plru[req_index_reg][0] <= 1'b0; plru[req_index_reg][2] <= 1'b1; end
                            2'd3: begin plru[req_index_reg][0] <= 1'b0; plru[req_index_reg][2] <= 1'b0; end
                            default: ;
                        endcase
                    end else begin
                        // Invalidate victim way since AXI_R_WAIT overwrote its Data SRAM beats
                        valid[victim_way_reg][req_index_reg] <= 1'b0;
                        dirty[victim_way_reg][req_index_reg] <= 1'b0;
                    end
                    refill_err_q <= 1'b0;
                    state        <= IDLE;
                end

                // UNCACHEABLE MMIO SINGLE-BEAT READ PATH (waits for victim buffer drain)
                UC_AR_START: begin
                    if (!vb_busy && m_axi_arready) begin
                        state <= UC_R_WAIT;
                    end
                end

                UC_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        uc_err_q <= (m_axi_rresp != 2'b00);
                        state    <= UC_RESP;
                    end
                end

                // UNCACHEABLE MMIO SINGLE-BEAT WRITE PATH (waits for victim buffer drain)
                UC_AW_START: begin
                    if (!vb_busy && m_axi_awready) begin
                        state <= UC_W_WAIT;
                    end
                end

                UC_W_WAIT: begin
                    if (m_axi_wready) begin
                        state <= UC_B_WAIT;
                    end
                end

                UC_B_WAIT: begin
                    if (m_axi_bvalid) begin
                        uc_err_q <= (m_axi_bresp != 2'b00);
                        state    <= UC_RESP;
                    end
                end

                UC_RESP: begin
                    uc_err_q <= 1'b0;
                    state    <= IDLE;
                end

                default: state <= IDLE;
            endcase

            // --- 2. Independent Background Writeback Victim Buffer FSM ---
            case (vb_state)
                VB_IDLE: begin
                    if (state == VB_COMMIT) begin
                        vb_state <= VB_AW_START;
                    end
                end

                VB_AW_START: begin
                    if (m_axi_awready) begin
                        vb_state      <= VB_W_WAIT;
                        vb_beat_count <= '0;
                    end
                end

                VB_W_WAIT: begin
                    if (m_axi_wready) begin
                        if (vb_beat_count == beat_t'(AXI_BEATS - 1)) vb_state <= VB_B_WAIT;
                        else vb_beat_count <= vb_beat_count + beat_t'(1);
                    end
                end

                VB_B_WAIT: begin
                    if (m_axi_bvalid) begin
                        vb_state <= VB_IDLE;
                    end
                end

                default: vb_state <= VB_IDLE;
            endcase
        end
    end

    // Unreset Request, Metadata Shadow & Victim Buffer Capture Registers (Gated by FSM States)
    always_ff @(posedge clk) begin
        if (state == IDLE && req_translated_valid) begin
            req_tag_reg        <= tag;
            req_index_reg      <= index;
            req_offset_reg     <= offset;
            req_write_en_reg   <= cpu_write_en;
            req_write_strb_reg <= cpu_write_strb;
            req_write_data_reg <= cpu_write_data;
            for (int w = 0; w < WAYS; w++) begin
                req_valid_q[w] <= valid[w][index];
                req_dirty_q[w] <= dirty[w][index];
            end
            req_plru_q         <= plru[index];
        end

        if (state == TAG_CHECK) begin
            if (hit) begin
                hit_way_idx_q <= hit_way_idx;
                if (!req_write_en_reg) begin
                    case (1'b1)
                        hit_ways[0]: hit_rdata_q <= sram_dout[0];
                        hit_ways[1]: hit_rdata_q <= sram_dout[1];
                        hit_ways[2]: hit_rdata_q <= sram_dout[2];
                        hit_ways[3]: hit_rdata_q <= sram_dout[3];
                        default:     hit_rdata_q <= '0;
                    endcase
                end
            end else begin
                victim_way_reg <= victim_way;
                evict_tag_reg  <= way_tag[victim_way];
            end
        end

        if (state == VB_CAP_1) begin
            vb_data[63:0] <= sram_dout[victim_way_reg];
        end else if (state == VB_COMMIT) begin
            vb_data[127:64] <= sram_dout[victim_way_reg];
            vb_addr         <= {evict_tag_reg, req_index_reg, {OFFSET_BITS{1'b0}}};
        end

        if (state == UC_R_WAIT && m_axi_rvalid) begin
            uc_rdata_q <= m_axi_rdata;
        end
    end

    // Output Logic (registered hit read data or uncacheable read data)
    always_comb begin
        cpu_read_data = '0;
        if (state == TAG_RESP && !req_write_en_reg) begin
            cpu_read_data = hit_rdata_q;
        end else if (state == UC_RESP && !req_write_en_reg && !uc_err_q) begin
            cpu_read_data = uc_rdata_q;
        end
    end

    assign cpu_bus_fault   = ((state == ALLOCATE) && refill_err_q) || ((state == UC_RESP) && uc_err_q);
    assign perf_miss_pulse = perf_miss_pulse_q;

    assign dcache_stall  = (state == IDLE)     ? (cpu_req_valid && !cpu_page_fault) :
                           (state == TAG_RESP) ? 1'b0 :
                           (state == ALLOCATE) ? !refill_err_q :
                           (state == UC_RESP)  ? 1'b0 :
                                                 1'b1;

    // AXI Master Routing (Cacheable 2-beat bursts vs. Uncacheable 1-beat MMIO)
    wire [ADDR_WIDTH-1:0] uc_word_addr = {req_tag_reg, req_index_reg, req_offset_reg, {WORD_BITS{1'b0}}};
    wire                  uc_ar_active = (state == UC_AR_START) && !vb_busy;
    wire                  uc_aw_active = (state == UC_AW_START) && !vb_busy;

    assign m_axi_araddr  = uc_ar_active ? uc_word_addr
                                        : {req_tag_reg, req_index_reg, {OFFSET_BITS{1'b0}}};
    assign m_axi_awaddr  = uc_aw_active ? uc_word_addr : vb_addr;

    // Control Handshakes (VB and UC_AW/W/B are mutually exclusive via !vb_busy)
    assign m_axi_awvalid = (vb_state == VB_AW_START) || uc_aw_active;
    assign m_axi_wvalid  = (vb_state == VB_W_WAIT)   || (state == UC_W_WAIT);
    assign m_axi_bready  = (vb_state == VB_B_WAIT)   || (state == UC_B_WAIT);
    assign m_axi_arvalid = ((state == AXI_AR_START) && !vb_addr_conflict) || uc_ar_active;
    assign m_axi_rready  = (state == AXI_R_WAIT) || (state == UC_R_WAIT);

    // Burst Configuration
    assign m_axi_awlen   = uc_aw_active ? 8'd0 : 8'($unsigned(AXI_BEATS - 1));
    assign m_axi_awsize  = 3'($unsigned($clog2(DATA_BYTES)));
    assign m_axi_awburst = 2'b01; // INCR

    assign m_axi_arlen   = uc_ar_active ? 8'd0 : 8'($unsigned(AXI_BEATS - 1));
    assign m_axi_arsize  = 3'($unsigned($clog2(DATA_BYTES)));
    assign m_axi_arburst = 2'b01; // INCR

    // Write Data Multiplexer (uncacheable single beat vs. decoupled 128-bit victim buffer)
    assign m_axi_wdata   = (state == UC_W_WAIT) ? req_write_data_reg
                                                : ((vb_beat_count == 1'b0) ? vb_data[63:0] : vb_data[127:64]);
    assign m_axi_wstrb   = (state == UC_W_WAIT) ? req_write_strb_reg : {DATA_BYTES{1'b1}};
    assign m_axi_wlast   = (state == UC_W_WAIT) ||
                           ((vb_state == VB_W_WAIT) && (vb_beat_count == beat_t'(AXI_BEATS - 1)));

endmodule
