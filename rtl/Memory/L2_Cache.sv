`timescale 1ns/1ps

// ============================================================================
// L2_Cache — 16 KB 4-Way Set-Associative Unified PIPT Write-Back L2 Cache
// ============================================================================
// Organization:
//   - Capacity    : 16 KB (256 sets x 4 ways x 16-byte lines)
//   - Data Arrays : 8x sram_sp_64x256_wm (4 ways x 2 64-bit word banks)
//                   Bank 0 = line[63:0], Bank 1 = line[127:64], addr = set[7:0]
//   - Tag Array   : 1x sram_sp_88x256_wm4 (256 sets x 4 ways x {coh_state[1:0], tag[19:0]})
//   - Metadata FFs: valid[4][256], dirty[4][256], plru[256] (3b tree-PLRU),
//                   prefetched[4][256] (OBL tagged prefetcher)
//   - Core-Side   : 64-bit AXI4 Slave (accepts 1-beat or 2-beat reads/writes
//                   within a 16-byte cache line; full-line write misses skip
//                   DRAM read refill)
//   - DRAM-Side   : Parameterized 32-bit (default) or 64-bit AXI4 Master with
//                   decoupled 1-entry 128-bit dirty Victim Buffer (read priority
//                   over writebacks, same-address coherency guard)
//   - Prefetcher  : Optional Hardware One-Block-Lookahead (OBL) Tagged Prefetcher
//                   (clamped to 4 KB physical page boundaries: set != 8'hFF)
//   - Coherence   : NINE-ready with reserved 2-bit coh_state in tag SRAM and
//                   snoop invalidation hook (snoop_inval_*) for Phase 5 Dual-Core
// ============================================================================
module L2_Cache #(
    parameter int ADDR_WIDTH          = 32,
    parameter int S_DATA_WIDTH        = 64,
    parameter int M_DATA_WIDTH        = 32,
    parameter bit ENABLE_OBL_PREFETCH = 1'b1
) (
    input  logic                        clk,
    input  logic                        reset,

    // ------------------------------------------------------------------------
    // Core-Side AXI4 Slave Interface (64-bit from AXI_Interconnect)
    // ------------------------------------------------------------------------
    input  logic [1:0]                  s_axi_arid,
    input  logic [ADDR_WIDTH-1:0]       s_axi_araddr,
    input  logic [7:0]                  s_axi_arlen,
    input  logic                        s_axi_arvalid,
    output logic                        s_axi_arready,

    output logic [1:0]                  s_axi_rid,
    output logic [S_DATA_WIDTH-1:0]     s_axi_rdata,
    output logic [1:0]                  s_axi_rresp,
    output logic                        s_axi_rlast,
    output logic                        s_axi_rvalid,
    input  logic                        s_axi_rready,

    input  logic [ADDR_WIDTH-1:0]       s_axi_awaddr,
    input  logic [7:0]                  s_axi_awlen,
    input  logic                        s_axi_awvalid,
    output logic                        s_axi_awready,

    input  logic [S_DATA_WIDTH-1:0]     s_axi_wdata,
    input  logic [(S_DATA_WIDTH/8)-1:0] s_axi_wstrb,
    input  logic                        s_axi_wlast,
    input  logic                        s_axi_wvalid,
    output logic                        s_axi_wready,

    output logic [1:0]                  s_axi_bresp,
    output logic                        s_axi_bvalid,
    input  logic                        s_axi_bready,

    // ------------------------------------------------------------------------
    // DRAM-Side AXI4 Master Interface (32-bit default or 64-bit)
    // ------------------------------------------------------------------------
    output logic [ADDR_WIDTH-1:0]       m_axi_araddr,
    output logic [7:0]                  m_axi_arlen,
    output logic [2:0]                  m_axi_arsize,
    output logic [1:0]                  m_axi_arburst,
    output logic                        m_axi_arvalid,
    input  logic                        m_axi_arready,

    input  logic [M_DATA_WIDTH-1:0]     m_axi_rdata,
    input  logic [1:0]                  m_axi_rresp,
    input  logic                        m_axi_rlast,
    input  logic                        m_axi_rvalid,
    output logic                        m_axi_rready,

    output logic [ADDR_WIDTH-1:0]       m_axi_awaddr,
    output logic [7:0]                  m_axi_awlen,
    output logic [2:0]                  m_axi_awsize,
    output logic [1:0]                  m_axi_awburst,
    output logic                        m_axi_awvalid,
    input  logic                        m_axi_awready,

    output logic [M_DATA_WIDTH-1:0]     m_axi_wdata,
    output logic [(M_DATA_WIDTH/8)-1:0] m_axi_wstrb,
    output logic                        m_axi_wlast,
    output logic                        m_axi_wvalid,
    input  logic                        m_axi_wready,

    input  logic [1:0]                  m_axi_bresp,
    input  logic                        m_axi_bvalid,
    output logic                        m_axi_bready,

    // ------------------------------------------------------------------------
    // Optional Phase 5 Snoop Invalidation Hook (tie snoop_inval_valid=0 in 1-core)
    // ------------------------------------------------------------------------
    input  logic                        snoop_inval_valid,
    input  logic [ADDR_WIDTH-1:0]       snoop_inval_addr,
    output logic                        snoop_inval_ready,

    // ------------------------------------------------------------------------
    // Performance Monitor Pulses (1-cycle registered pulses)
    // ------------------------------------------------------------------------
    output logic                        perf_l2_hit_pulse,
    output logic                        perf_l2_miss_pulse,
    output logic                        perf_l2_prefetch_pulse
);

    // ========================================================================
    // Geometry & Derived Constants
    // ========================================================================
    localparam int SETS       = 256;
    localparam int WAYS       = 4;
    localparam int LINE_BYTES = 16;
    localparam int LINE_BITS  = LINE_BYTES * 8; // 128
    localparam int INDEX_BITS = 8;              // $clog2(256)
    localparam int OFFSET_BITS = 4;             // $clog2(16)
    localparam int TAG_BITS   = 20;             // 32 - 8 - 4

    localparam int M_BEATS    = LINE_BITS / M_DATA_WIDTH; // 4 (32b) or 2 (64b)
    localparam int M_BEAT_W   = (M_BEATS > 1) ? $clog2(M_BEATS) : 1;
    localparam int M_RBEAT_W  = M_BEAT_W + 1;             // +1 bit for optional dual-line (2*M_BEATS) burst
    localparam logic [2:0] M_AXSIZE = (M_DATA_WIDTH == 64) ? 3'b011 : 3'b010;

    // ========================================================================
    // Compact Flip-Flop Metadata Arrays
    // ========================================================================
    logic       valid      [WAYS][SETS];
    logic       dirty      [WAYS][SETS];
    logic       prefetched [WAYS][SETS];
    logic [2:0] plru       [SETS];

    // ========================================================================
    // Main Cache FSM & Request Registers
    // ========================================================================
    typedef enum logic [3:0] {
        S_IDLE,
        S_W_RECV,
        S_TAG_CHECK,
        S_TAG_RESP,
        S_WRITE_HIT,
        S_MISS_PREP,
        S_REFILL_AR,
        S_REFILL_R,
        S_ALLOCATE,
        S_R_RESP,
        S_B_RESP
    } state_t;

    state_t state;

    logic [TAG_BITS-1:0]   req_tag;
    logic [INDEX_BITS-1:0] req_set;
    logic                  req_word_off;    // addr[3]: 0 = lower 64b, 1 = upper 64b
    logic [7:0]            req_len;         // 0 = 1 beat, 1 = 2 beats
    logic [1:0]            req_arid;
    logic                  req_is_write;
    logic                  req_is_prefetch;
    logic                  req_is_snoop;

    // Write receive buffer (128-bit line + 16-bit byte strobe)
    logic [LINE_BITS-1:0]  wr_buf_data;
    logic [LINE_BYTES-1:0] wr_buf_strb;
    logic                  w_beat_idx;

    // Read response buffer (registered 128-bit line -> breaks SRAM-to-AXI path)
    logic [LINE_BITS-1:0]  resp_line;
    logic [1:0]            resp_err;
    logic                  r_beat_cnt;

    // Registered Tag-Check result (breaks Tag-SRAM-to-Data-SRAM & 256:1 FF-mux paths)
    logic [TAG_BITS-1:0]   way_tag_q        [WAYS];
    logic [LINE_BITS-1:0]  data_dout_q      [WAYS];
    logic                  set_valid_q      [WAYS];
    logic                  set_dirty_q      [WAYS];
    logic                  set_prefetched_q [WAYS];
    logic [2:0]            set_plru_q;
    logic [1:0]            sel_way_q;       // hit way (on hit) or victim way (on miss)
    logic [TAG_BITS-1:0]   victim_tag_q;
    logic                  victim_dirty_q;
    logic [LINE_BITS-1:0]  victim_line_q;

    // Refill buffer (DRAM -> L2) & Stride-Gated Dual-Line Next-Line Stream Buffer (Opt B4)
    logic [LINE_BITS-1:0]  refill_buf;
    logic [M_RBEAT_W-1:0]  m_rbeat_cnt;
    logic                  refill_err_q;
    logic [1:0]            refill_rresp_q;
    logic                  refill_is_dual_q;
    logic                  miss_skip_refill_q;
    logic                  req_seq_stream_q;
    logic                  sb_valid_q;
    logic                  sb_err_q;
    logic [TAG_BITS-1:0]   sb_tag_q;
    logic [INDEX_BITS-1:0] sb_set_q;
    logic [LINE_BITS-1:0]  sb_data_q;
    logic                  last_miss_valid_q;
    logic [TAG_BITS-1:0]   last_miss_tag_q;
    logic [INDEX_BITS-1:0] last_miss_set_q;

    // Hardware OBL Tagged Prefetcher pending queue (1-entry, same 4KB page) + 2c idle cooldown (Opt B1)
    logic                  pf_pending;
    logic [TAG_BITS-1:0]   pf_tag;
    logic [INDEX_BITS-1:0] pf_set;
    logic [1:0]            pf_idle_cnt_q;
    logic                  last_was_ar_q;   // Fair AR<->AW alternation in S_IDLE (Opt B2)

    // ========================================================================
    // Decoupled 1-Entry 128-Bit Dirty Victim Buffer FSM
    // ========================================================================
    typedef enum logic [1:0] {
        VB_IDLE,
        VB_AW,
        VB_W,
        VB_B
    } vb_state_t;

    vb_state_t             vb_state;
    logic                  vb_valid;
    logic [ADDR_WIDTH-1:0] vb_addr;
    logic [LINE_BITS-1:0]  vb_data;
    logic [M_BEAT_W-1:0]   vb_wbeat_cnt;

    wire [ADDR_WIDTH-1:0] req_line_addr    = {req_tag, req_set, 4'b0000};
    wire [ADDR_WIDTH-1:0] req_next_addr    = {req_tag, req_set + 8'd1, 4'b0000};
    wire                  vb_addr_conflict = vb_valid && (vb_addr == req_line_addr);
    wire                  vb_next_conflict = vb_valid && (vb_addr == req_next_addr);

    // Fair AR<->AW arbitration and 2-cycle idle cooldown for blocking OBL prefetch in S_IDLE
    wire s_idle_aw_win = !snoop_inval_valid && s_axi_awvalid && (last_was_ar_q || !s_axi_arvalid);
    wire s_idle_ar_win = !snoop_inval_valid && s_axi_arvalid && !s_idle_aw_win;
    wire s_idle_pf_win = !snoop_inval_valid && !s_axi_arvalid && !s_axi_awvalid &&
                         ENABLE_OBL_PREFETCH && pf_pending && (pf_idle_cnt_q >= 2'd2);

    // Stride-gated dual-line burst eligibility and 1-entry Stream Buffer hit detection
    wire req_seq_stream = last_miss_valid_q && (req_tag == last_miss_tag_q) &&
                          (last_miss_set_q != 8'hFF) && (req_set == (last_miss_set_q + 8'd1));
    wire sb_match_req   = sb_valid_q && (sb_tag_q == req_tag) && (sb_set_q == req_set);
    wire sb_hit_read    = sb_match_req && !req_is_snoop && !req_is_prefetch &&
                          !req_is_write && !vb_addr_conflict;
    wire can_dual_now   = ENABLE_OBL_PREFETCH && !req_is_write && !req_is_prefetch &&
                          req_seq_stream && (req_set != 8'hFF) && !vb_next_conflict;

    // Unused tie-offs for sub-64b address bits & non-used AXI bits
    logic _unused_l2;
    assign _unused_l2 = &{1'b0,
                          s_axi_araddr[2:0], s_axi_awaddr[2:0],
                          snoop_inval_addr[3:0],
                          m_axi_bresp,
                          req_len[7:1]};

    // ========================================================================
    // OpenRAM Tag & Data SRAM Instances
    // ========================================================================
    logic                  tag_cs_n;
    logic                  tag_we_n;
    logic [3:0]            tag_wmask;
    logic [INDEX_BITS-1:0] tag_addr;
    logic [87:0]           tag_din;
    logic [87:0]           tag_dout;

    sram_sp_88x256_wm4 u_tag_sram (
        .clk   (clk),
        .cs_n  (tag_cs_n),
        .we_n  (tag_we_n),
        .wmask (tag_wmask),
        .addr  (tag_addr),
        .din   (tag_din),
        .dout  (tag_dout)
    );

    logic                  data_cs_n  [WAYS][2];
    logic                  data_we_n  [WAYS][2];
    logic [7:0]            data_wmask [WAYS][2];
    logic [INDEX_BITS-1:0] data_addr  [WAYS][2];
    logic [63:0]           data_din   [WAYS][2];
    logic [63:0]           data_dout  [WAYS][2];

    genvar gw, gb;
    generate
        for (gw = 0; gw < WAYS; gw++) begin : gen_way
            for (gb = 0; gb < 2; gb++) begin : gen_bank
                sram_sp_64x256_wm u_data_sram (
                    .clk   (clk),
                    .cs_n  (data_cs_n[gw][gb]),
                    .we_n  (data_we_n[gw][gb]),
                    .wmask (data_wmask[gw][gb]),
                    .addr  (data_addr[gw][gb]),
                    .din   (data_din[gw][gb]),
                    .dout  (data_dout[gw][gb])
                );
            end
        end
    endgenerate

    // ========================================================================
    // Combinational Tag Comparison, PLRU Victim Selection & Merge Logic
    // ========================================================================
    logic [WAYS-1:0]     hit_ways;
    logic                tag_hit;
    logic [1:0]          hit_way;
    logic [1:0]          victim_way;

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            hit_ways[w] = set_valid_q[w] && (way_tag_q[w] == req_tag);
        end

        tag_hit = (hit_ways != 4'b0000);
        if (hit_ways[0])      hit_way = 2'd0;
        else if (hit_ways[1]) hit_way = 2'd1;
        else if (hit_ways[2]) hit_way = 2'd2;
        else                  hit_way = 2'd3;

        // Invalid ways take priority over tree-PLRU
        if (!set_valid_q[0])      victim_way = 2'd0;
        else if (!set_valid_q[1]) victim_way = 2'd1;
        else if (!set_valid_q[2]) victim_way = 2'd2;
        else if (!set_valid_q[3]) victim_way = 2'd3;
        else begin
            if (set_plru_q[0] == 1'b0)
                victim_way = (set_plru_q[1] == 1'b0) ? 2'd0 : 2'd1;
            else
                victim_way = (set_plru_q[2] == 1'b0) ? 2'd2 : 2'd3;
        end
    end

    // Helper function: next 3-bit tree-PLRU state after accessing `w`
    function automatic logic [2:0] next_plru(input logic [2:0] cur, input logic [1:0] w);
        logic [2:0] nxt;
        nxt = cur;
        case (w)
            2'd0: begin nxt[0] = 1'b1; nxt[1] = 1'b1; end
            2'd1: begin nxt[0] = 1'b1; nxt[1] = 1'b0; end
            2'd2: begin nxt[0] = 1'b0; nxt[2] = 1'b1; end
            2'd3: begin nxt[0] = 1'b0; nxt[2] = 1'b0; end
        endcase
        return nxt;
    endfunction

    // Merged 128-bit line for S_ALLOCATE (merges wr_buf_data into refill_buf on write miss)
    logic [LINE_BITS-1:0] alloc_line;
    always_comb begin
        if (req_is_write) begin
            for (int b = 0; b < LINE_BYTES; b++) begin
                alloc_line[b*8 +: 8] = wr_buf_strb[b] ? wr_buf_data[b*8 +: 8]
                                                      : refill_buf[b*8 +: 8];
            end
        end else begin
            alloc_line = refill_buf;
        end
    end

    // ========================================================================
    // SRAM Control Multiplexing (Single-Port 1RW per Macro)
    // ========================================================================
    logic                  sram_rd_launch;
    logic [INDEX_BITS-1:0] sram_rd_set;

    always_comb begin
        // Detect cycles that launch a synchronous Tag + Data SRAM lookup
        sram_rd_launch = 1'b0;
        sram_rd_set    = req_set;

        if (state == S_IDLE) begin
            if (snoop_inval_valid) begin
                sram_rd_launch = 1'b1;
                sram_rd_set    = snoop_inval_addr[OFFSET_BITS +: INDEX_BITS];
            end else if (s_idle_ar_win) begin
                sram_rd_launch = 1'b1;
                sram_rd_set    = s_axi_araddr[OFFSET_BITS +: INDEX_BITS];
            end else if (s_idle_pf_win) begin
                sram_rd_launch = 1'b1;
                sram_rd_set    = pf_set;
            end
        end else if (state == S_W_RECV && s_axi_wvalid && s_axi_wlast) begin
            sram_rd_launch = 1'b1;
            sram_rd_set    = req_set;
        end

        // Default: SRAMs deselected
        tag_cs_n  = 1'b1;
        tag_we_n  = 1'b1;
        tag_wmask = 4'b0000;
        tag_addr  = req_set;
        tag_din   = {4{2'b00, req_tag}};

        for (int w = 0; w < WAYS; w++) begin
            for (int b = 0; b < 2; b++) begin
                data_cs_n[w][b]  = 1'b1;
                data_we_n[w][b]  = 1'b1;
                data_wmask[w][b] = 8'h00;
                data_addr[w][b]  = req_set;
                data_din[w][b]   = 64'h0;
            end
        end

        if (sram_rd_launch) begin
            // Parallel synchronous read of Tag SRAM + all 4 ways x 2 data banks
            tag_cs_n = 1'b0;
            tag_we_n = 1'b1;
            tag_addr = sram_rd_set;
            for (int w = 0; w < WAYS; w++) begin
                for (int b = 0; b < 2; b++) begin
                    data_cs_n[w][b] = 1'b0;
                    data_we_n[w][b] = 1'b1;
                    data_addr[w][b] = sram_rd_set;
                end
            end
        end else if (state == S_WRITE_HIT) begin
            // Write hit: write only modified bytes into Bank 0 and/or Bank 1 of sel_way_q
            if (wr_buf_strb[7:0] != 8'h00) begin
                data_cs_n[sel_way_q][0]  = 1'b0;
                data_we_n[sel_way_q][0]  = 1'b0;
                data_wmask[sel_way_q][0] = wr_buf_strb[7:0];
                data_addr[sel_way_q][0]  = req_set;
                data_din[sel_way_q][0]   = wr_buf_data[63:0];
            end
            if (wr_buf_strb[15:8] != 8'h00) begin
                data_cs_n[sel_way_q][1]  = 1'b0;
                data_we_n[sel_way_q][1]  = 1'b0;
                data_wmask[sel_way_q][1] = wr_buf_strb[15:8];
                data_addr[sel_way_q][1]  = req_set;
                data_din[sel_way_q][1]   = wr_buf_data[127:64];
            end
        end else if (state == S_ALLOCATE) begin
            // Allocate full 128-bit line + Tag into sel_way_q in 1 cycle
            tag_cs_n  = 1'b0;
            tag_we_n  = 1'b0;
            tag_wmask = (4'b0001 << sel_way_q);
            tag_addr  = req_set;
            tag_din   = {4{2'b00, req_tag}};

            data_cs_n[sel_way_q][0]  = 1'b0;
            data_we_n[sel_way_q][0]  = 1'b0;
            data_wmask[sel_way_q][0] = 8'hFF;
            data_addr[sel_way_q][0]  = req_set;
            data_din[sel_way_q][0]   = alloc_line[63:0];

            data_cs_n[sel_way_q][1]  = 1'b0;
            data_we_n[sel_way_q][1]  = 1'b0;
            data_wmask[sel_way_q][1] = 8'hFF;
            data_addr[sel_way_q][1]  = req_set;
            data_din[sel_way_q][1]   = alloc_line[127:64];
        end
    end

    // ========================================================================
    // Core-Side AXI4 Slave & Snoop Handshake Outputs
    // ========================================================================
    assign snoop_inval_ready = (state == S_IDLE);
    assign s_axi_arready     = (state == S_IDLE) && !snoop_inval_valid && !(last_was_ar_q && s_axi_awvalid);
    assign s_axi_awready     = (state == S_IDLE) && !snoop_inval_valid && (last_was_ar_q || !s_axi_arvalid);
    assign s_axi_wready      = (state == S_W_RECV);

    // Overlap S_ALLOCATE with beat-0 R response (registered refill_buf -> zero extra comb path)
    wire                 alloc_send_r0 = (state == S_ALLOCATE) && !req_is_write && !req_is_prefetch;
    wire                 resp_bank_sel = alloc_send_r0 ? req_word_off : (req_word_off ^ r_beat_cnt);
    wire [LINE_BITS-1:0] r_active_line = alloc_send_r0 ? refill_buf   : resp_line;
    assign s_axi_rvalid      = (state == S_R_RESP) || alloc_send_r0;
    assign s_axi_rid         = req_arid;
    assign s_axi_rdata       = resp_bank_sel ? r_active_line[127:64] : r_active_line[63:0];
    assign s_axi_rresp       = alloc_send_r0 ? 2'b00 : resp_err;
    assign s_axi_rlast       = ((state == S_R_RESP) && (r_beat_cnt == req_len[0])) ||
                               (alloc_send_r0 && (req_len[0] == 1'b0));

    // Overlap S_WRITE_HIT & write-miss S_ALLOCATE with OKAY B response
    wire   early_send_b      = (state == S_WRITE_HIT) || ((state == S_ALLOCATE) && req_is_write);
    assign s_axi_bvalid      = (state == S_B_RESP) || early_send_b;
    assign s_axi_bresp       = early_send_b ? 2'b00 : resp_err;

    // ========================================================================
    // DRAM-Side AXI4 Master Outputs
    // ========================================================================
    // Read Channel (Refills — single 16B line or stride-gated 32B dual-line burst)
    assign m_axi_araddr      = req_line_addr;
    assign m_axi_arlen       = refill_is_dual_q ? 8'(2 * M_BEATS - 1) : 8'(M_BEATS - 1);
    assign m_axi_arsize      = M_AXSIZE;
    assign m_axi_arburst     = 2'b01; // INCR
    assign m_axi_arvalid     = (state == S_REFILL_AR);
    assign m_axi_rready      = (state == S_REFILL_R);

    // Write Channel (Decoupled Victim Buffer)
    assign m_axi_awaddr      = vb_addr;
    assign m_axi_awlen       = 8'(M_BEATS - 1);
    assign m_axi_awsize      = M_AXSIZE;
    assign m_axi_awburst     = 2'b01; // INCR
    assign m_axi_awvalid     = (vb_state == VB_AW);

    assign m_axi_wdata       = vb_data[int'(vb_wbeat_cnt) * M_DATA_WIDTH +: M_DATA_WIDTH];
    assign m_axi_wstrb       = {(M_DATA_WIDTH/8){1'b1}};
    assign m_axi_wlast       = (vb_state == VB_W) && (vb_wbeat_cnt == M_BEAT_W'(M_BEATS - 1));
    assign m_axi_wvalid      = (vb_state == VB_W);
    assign m_axi_bready      = (vb_state == VB_B);

    // ========================================================================
    // Main Cache FSM + Victim Buffer Sequential Logic
    // ========================================================================
    wire                  victim_is_dirty_now = set_valid_q[victim_way] && set_dirty_q[victim_way];
    wire                  push_vb_snoop_tr    = (state == S_TAG_RESP) && !vb_valid &&
                                                req_is_snoop && tag_hit && set_dirty_q[hit_way];
    wire                  push_vb_miss_tr     = (state == S_TAG_RESP) && !vb_valid &&
                                                !req_is_snoop && !tag_hit &&
                                                !(req_is_prefetch && sb_match_req) &&
                                                victim_is_dirty_now;
    wire                  push_vb_mp          = (state == S_MISS_PREP) && victim_dirty_q && !vb_valid;
    wire                  push_vb_now         = push_vb_snoop_tr || push_vb_miss_tr || push_vb_mp;
    wire [TAG_BITS-1:0]   push_vb_tag         = push_vb_snoop_tr ? way_tag_q[hit_way] :
                                                push_vb_miss_tr  ? way_tag_q[victim_way] :
                                                                   victim_tag_q;
    wire [LINE_BITS-1:0]  push_vb_line        = push_vb_snoop_tr ? data_dout_q[hit_way] :
                                                push_vb_miss_tr  ? data_dout_q[victim_way] :
                                                                   victim_line_q;
    wire [ADDR_WIDTH-1:0] push_vb_addr        = {push_vb_tag, req_set, 4'b0000};

    always_ff @(posedge clk) begin
        if (reset) begin
            state                  <= S_IDLE;
            req_tag                <= '0;
            req_set                <= '0;
            req_word_off           <= 1'b0;
            req_len                <= 8'd0;
            req_is_write           <= 1'b0;
            req_is_prefetch        <= 1'b0;
            req_is_snoop           <= 1'b0;
            wr_buf_data            <= '0;
            wr_buf_strb            <= '0;
            w_beat_idx             <= 1'b0;
            resp_line              <= '0;
            resp_err               <= 2'b00;
            r_beat_cnt             <= 1'b0;
            for (int w = 0; w < WAYS; w++) begin
                way_tag_q[w]        <= '0;
                data_dout_q[w]      <= '0;
                set_valid_q[w]      <= 1'b0;
                set_dirty_q[w]      <= 1'b0;
                set_prefetched_q[w] <= 1'b0;
            end
            set_plru_q             <= 3'b000;
            sel_way_q              <= 2'd0;
            victim_tag_q           <= '0;
            victim_dirty_q         <= 1'b0;
            victim_line_q          <= '0;
            refill_buf             <= '0;
            m_rbeat_cnt            <= '0;
            refill_err_q           <= 1'b0;
            refill_rresp_q         <= 2'b00;
            refill_is_dual_q       <= 1'b0;
            miss_skip_refill_q     <= 1'b0;
            req_seq_stream_q       <= 1'b0;
            sb_valid_q             <= 1'b0;
            sb_err_q               <= 1'b0;
            sb_tag_q               <= '0;
            sb_set_q               <= '0;
            sb_data_q              <= '0;
            last_miss_valid_q      <= 1'b0;
            last_miss_tag_q        <= '0;
            last_miss_set_q        <= '0;
            pf_pending             <= 1'b0;
            pf_tag                 <= '0;
            pf_set                 <= '0;
            pf_idle_cnt_q          <= 2'd0;
            last_was_ar_q          <= 1'b0;
            perf_l2_hit_pulse      <= 1'b0;
            perf_l2_miss_pulse     <= 1'b0;
            perf_l2_prefetch_pulse <= 1'b0;

            vb_state               <= VB_IDLE;
            vb_valid               <= 1'b0;
            vb_addr                <= '0;
            vb_data                <= '0;
            vb_wbeat_cnt           <= '0;

            for (int s = 0; s < SETS; s++) begin
                plru[s] <= 3'b000;
                for (int w = 0; w < WAYS; w++) begin
                    valid[w][s]      <= 1'b0;
                    dirty[w][s]      <= 1'b0;
                    prefetched[w][s] <= 1'b0;
                end
            end
        end else begin
            // Default 1-cycle performance pulses
            perf_l2_hit_pulse      <= 1'b0;
            perf_l2_miss_pulse     <= 1'b0;
            perf_l2_prefetch_pulse <= 1'b0;

            // Invalidate Stream Buffer if a dirty L2 eviction matches its buffered line
            if (push_vb_now && sb_valid_q && ({sb_tag_q, sb_set_q, 4'b0000} == push_vb_addr)) begin
                sb_valid_q <= 1'b0;
            end

            // ----------------------------------------------------------------
            // Independent Victim Buffer FSM (DRAM Writeback Path)
            // ----------------------------------------------------------------
            case (vb_state)
                VB_IDLE: begin
                    if (push_vb_now) begin
                        vb_valid     <= 1'b1;
                        vb_addr      <= push_vb_addr;
                        vb_data      <= push_vb_line;
                        vb_wbeat_cnt <= '0;
                        vb_state     <= VB_AW;
                    end
                end
                VB_AW: begin
                    if (m_axi_awready) begin
                        vb_state <= VB_W;
                    end
                end
                VB_W: begin
                    if (m_axi_wready) begin
                        if (m_axi_wlast) begin
                            vb_state <= VB_B;
                        end else begin
                            vb_wbeat_cnt <= vb_wbeat_cnt + M_BEAT_W'(1);
                        end
                    end
                end
                VB_B: begin
                    if (m_axi_bvalid) begin
                        vb_valid <= 1'b0;
                        vb_state <= VB_IDLE;
                    end
                end
                default: vb_state <= VB_IDLE;
            endcase

            // ----------------------------------------------------------------
            // Main L2 Cache FSM
            // ----------------------------------------------------------------
            case (state)
                S_IDLE: begin
                    r_beat_cnt         <= 1'b0;
                    resp_err           <= 2'b00;
                    refill_err_q       <= 1'b0;
                    refill_rresp_q     <= 2'b00;
                    refill_is_dual_q   <= 1'b0;
                    miss_skip_refill_q <= 1'b0;
                    req_seq_stream_q   <= 1'b0;
                    sb_err_q           <= 1'b0;
                    m_rbeat_cnt        <= '0;

                    if (snoop_inval_valid) begin
                        pf_idle_cnt_q   <= 2'd0;
                        pf_pending      <= 1'b0;
                        req_tag         <= snoop_inval_addr[ADDR_WIDTH-1 : OFFSET_BITS+INDEX_BITS];
                        req_set         <= snoop_inval_addr[OFFSET_BITS +: INDEX_BITS];
                        req_word_off    <= 1'b0;
                        req_len         <= 8'd0;
                        req_is_write    <= 1'b0;
                        req_is_prefetch <= 1'b0;
                        req_is_snoop    <= 1'b1;
                        state           <= S_TAG_CHECK;
                    end else if (s_idle_ar_win) begin
                        pf_idle_cnt_q   <= 2'd0;
                        last_was_ar_q   <= 1'b1;
                        req_arid        <= s_axi_arid;
                        req_tag         <= s_axi_araddr[ADDR_WIDTH-1 : OFFSET_BITS+INDEX_BITS];
                        req_set         <= s_axi_araddr[OFFSET_BITS +: INDEX_BITS];
                        req_word_off    <= s_axi_araddr[3];
                        req_len         <= s_axi_arlen;
                        req_is_write    <= 1'b0;
                        req_is_prefetch <= 1'b0;
                        req_is_snoop    <= 1'b0;
                        state           <= S_TAG_CHECK;
                    end else if (s_idle_aw_win) begin
                        pf_idle_cnt_q   <= 2'd0;
                        last_was_ar_q   <= 1'b0;
                        req_tag         <= s_axi_awaddr[ADDR_WIDTH-1 : OFFSET_BITS+INDEX_BITS];
                        req_set         <= s_axi_awaddr[OFFSET_BITS +: INDEX_BITS];
                        req_word_off    <= s_axi_awaddr[3];
                        req_len         <= s_axi_awlen;
                        req_is_write    <= 1'b1;
                        req_is_prefetch <= 1'b0;
                        req_is_snoop    <= 1'b0;
                        wr_buf_data     <= '0;
                        wr_buf_strb     <= '0;
                        w_beat_idx      <= s_axi_awaddr[3];
                        state           <= S_W_RECV;
                    end else if (s_idle_pf_win) begin
                        pf_idle_cnt_q   <= 2'd0;
                        pf_pending      <= 1'b0;
                        req_tag         <= pf_tag;
                        req_set         <= pf_set;
                        req_word_off    <= 1'b0;
                        req_len         <= 8'd0;
                        req_is_write    <= 1'b0;
                        req_is_prefetch <= 1'b1;
                        req_is_snoop    <= 1'b0;
                        state           <= S_TAG_CHECK;
                    end else if (pf_idle_cnt_q != 2'd2) begin
                        pf_idle_cnt_q   <= pf_idle_cnt_q + 2'd1;
                    end
                end

                S_W_RECV: begin
                    if (s_axi_wvalid) begin
                        if (w_beat_idx == 1'b0) begin
                            wr_buf_data[63:0] <= s_axi_wdata;
                            wr_buf_strb[7:0]  <= s_axi_wstrb;
                        end else begin
                            wr_buf_data[127:64] <= s_axi_wdata;
                            wr_buf_strb[15:8]   <= s_axi_wstrb;
                        end
                        w_beat_idx <= ~w_beat_idx;

                        if (s_axi_wlast) begin
                            // SRAM tag + data read is launched combinationally this cycle
                            state <= S_TAG_CHECK;
                        end
                    end
                end

                S_TAG_CHECK: begin
                    // Half-cycle SRAM capture + pre-mux 256-set FF arrays for req_set
                    for (int w = 0; w < WAYS; w++) begin
                        way_tag_q[w]        <= tag_dout[w*22 +: TAG_BITS];
                        data_dout_q[w]      <= {data_dout[w][1], data_dout[w][0]};
                        set_valid_q[w]      <= valid[w][req_set];
                        set_dirty_q[w]      <= dirty[w][req_set];
                        set_prefetched_q[w] <= prefetched[w][req_set];
                    end
                    set_plru_q <= plru[req_set];
                    state      <= S_TAG_RESP;
                end

                S_TAG_RESP: begin
                    // Invalidate Stream Buffer on any snoop, write, or tag hit matching its line
                    if (sb_match_req && (req_is_snoop || req_is_write || tag_hit)) begin
                        sb_valid_q <= 1'b0;
                    end

                    if (req_is_snoop) begin
                        if (tag_hit) begin
                            valid[hit_way][req_set]      <= 1'b0;
                            prefetched[hit_way][req_set] <= 1'b0;
                            if (set_dirty_q[hit_way]) begin
                                dirty[hit_way][req_set] <= 1'b0;
                                if (!vb_valid) begin
                                    // Direct dirty snoop push into VB (skips S_MISS_PREP)
                                    state <= S_IDLE;
                                end else begin
                                    victim_tag_q   <= way_tag_q[hit_way];
                                    victim_dirty_q <= 1'b1;
                                    victim_line_q  <= data_dout_q[hit_way];
                                    state          <= S_MISS_PREP;
                                end
                            end else begin
                                state <= S_IDLE;
                            end
                        end else begin
                            state <= S_IDLE;
                        end
                    end else if (req_is_prefetch) begin
                        if (tag_hit || sb_match_req) begin
                            // Already present in L2 or Stream Buffer — drop prefetch silently
                            state <= S_IDLE;
                        end else begin
                            sel_way_q          <= victim_way;
                            victim_tag_q       <= way_tag_q[victim_way];
                            victim_line_q      <= data_dout_q[victim_way];
                            miss_skip_refill_q <= 1'b0;
                            refill_is_dual_q   <= 1'b0;
                            if (victim_is_dirty_now) begin
                                if (!vb_valid) begin
                                    victim_dirty_q <= 1'b0;
                                    m_rbeat_cnt    <= '0;
                                    refill_err_q   <= 1'b0;
                                    refill_rresp_q <= 2'b00;
                                    state          <= S_REFILL_AR;
                                end else begin
                                    victim_dirty_q <= 1'b1;
                                    state          <= S_MISS_PREP;
                                end
                            end else if (!vb_addr_conflict) begin
                                victim_dirty_q <= 1'b0;
                                m_rbeat_cnt    <= '0;
                                refill_err_q   <= 1'b0;
                                refill_rresp_q <= 2'b00;
                                state          <= S_REFILL_AR;
                            end else begin
                                victim_dirty_q <= 1'b0;
                                state          <= S_MISS_PREP;
                            end
                        end
                    end else if (tag_hit) begin
                        // Demand Read or Write Hit
                        perf_l2_hit_pulse <= 1'b1;
                        plru[req_set]     <= next_plru(set_plru_q, hit_way);
                        sel_way_q         <= hit_way;

                        // OBL Tagged Prefetch trigger on first demand hit to a prefetched line
                        if (set_prefetched_q[hit_way]) begin
                            prefetched[hit_way][req_set] <= 1'b0;
                            if (ENABLE_OBL_PREFETCH && (req_set != 8'hFF)) begin
                                pf_pending <= 1'b1;
                                pf_tag     <= req_tag;
                                pf_set     <= req_set + 8'd1;
                            end
                        end

                        if (req_is_write) begin
                            dirty[hit_way][req_set] <= 1'b1;
                            state                   <= S_WRITE_HIT;
                        end else begin
                            resp_line  <= data_dout_q[hit_way];
                            resp_err   <= 2'b00;
                            r_beat_cnt <= 1'b0;
                            state      <= S_R_RESP;
                        end
                    end else if (sb_hit_read) begin
                        // Demand Read Hit in 1-Entry Next-Line Stream Buffer (zero DRAM read!)
                        perf_l2_hit_pulse  <= 1'b1;
                        sel_way_q          <= victim_way;
                        victim_tag_q       <= way_tag_q[victim_way];
                        victim_line_q      <= data_dout_q[victim_way];
                        refill_buf         <= sb_data_q;
                        sb_valid_q         <= 1'b0;
                        miss_skip_refill_q <= 1'b1;
                        last_miss_valid_q  <= 1'b1;
                        last_miss_tag_q    <= req_tag;
                        last_miss_set_q    <= req_set;

                        if (!victim_is_dirty_now || !vb_valid) begin
                            victim_dirty_q <= 1'b0;
                            state          <= S_ALLOCATE;
                        end else begin
                            victim_dirty_q <= 1'b1;
                            state          <= S_MISS_PREP;
                        end
                    end else begin
                        // Demand Read or Write Miss
                        perf_l2_miss_pulse <= 1'b1;
                        sel_way_q          <= victim_way;
                        victim_tag_q       <= way_tag_q[victim_way];
                        victim_line_q      <= data_dout_q[victim_way];
                        req_seq_stream_q   <= req_seq_stream;

                        if (!req_is_write) begin
                            last_miss_valid_q <= 1'b1;
                            last_miss_tag_q   <= req_tag;
                            last_miss_set_q   <= req_set;
                        end

                        // Queue background OBL prefetch unless a dual-line burst is about to fetch N+1
                        if (ENABLE_OBL_PREFETCH && (req_set != 8'hFF) && !can_dual_now) begin
                            pf_pending <= 1'b1;
                            pf_tag     <= req_tag;
                            pf_set     <= req_set + 8'd1;
                        end

                        if (req_is_write && (wr_buf_strb == 16'hFFFF)) begin
                            // Full-line write miss: skip DRAM read (fast-path S_ALLOCATE when VB permits)
                            miss_skip_refill_q <= 1'b1;
                            if (victim_is_dirty_now) begin
                                if (!vb_valid) begin
                                    victim_dirty_q <= 1'b0;
                                    state          <= S_ALLOCATE;
                                end else begin
                                    victim_dirty_q <= 1'b1;
                                    state          <= S_MISS_PREP;
                                end
                            end else if (!vb_addr_conflict) begin
                                victim_dirty_q <= 1'b0;
                                state          <= S_ALLOCATE;
                            end else begin
                                victim_dirty_q <= 1'b0;
                                state          <= S_MISS_PREP;
                            end
                        end else begin
                            // DRAM refill needed (fast-path S_REFILL_AR when VB permits)
                            miss_skip_refill_q <= 1'b0;
                            if (victim_is_dirty_now) begin
                                if (!vb_valid) begin
                                    victim_dirty_q   <= 1'b0;
                                    m_rbeat_cnt      <= '0;
                                    refill_err_q     <= 1'b0;
                                    refill_rresp_q   <= 2'b00;
                                    sb_err_q         <= 1'b0;
                                    refill_is_dual_q <= can_dual_now;
                                    state            <= S_REFILL_AR;
                                end else begin
                                    victim_dirty_q <= 1'b1;
                                    state          <= S_MISS_PREP;
                                end
                            end else if (!vb_addr_conflict) begin
                                victim_dirty_q   <= 1'b0;
                                m_rbeat_cnt      <= '0;
                                refill_err_q     <= 1'b0;
                                refill_rresp_q   <= 2'b00;
                                sb_err_q         <= 1'b0;
                                refill_is_dual_q <= can_dual_now;
                                state            <= S_REFILL_AR;
                            end else begin
                                victim_dirty_q <= 1'b0;
                                state          <= S_MISS_PREP;
                            end
                        end
                    end
                end

                S_WRITE_HIT: begin
                    // SRAM write completes on this posedge; overlap OKAY B response
                    resp_err <= 2'b00;
                    if (s_axi_bready) begin
                        state <= S_IDLE;
                    end else begin
                        state <= S_B_RESP;
                    end
                end

                S_MISS_PREP: begin
                    if (victim_dirty_q) begin
                        // Wait until Victim Buffer is free, push dirty victim AND advance immediately
                        if (!vb_valid) begin
                            victim_dirty_q <= 1'b0;
                            if (req_is_snoop) begin
                                state <= S_IDLE;
                            end else if (miss_skip_refill_q) begin
                                state <= S_ALLOCATE;
                            end else begin
                                m_rbeat_cnt      <= '0;
                                refill_err_q     <= 1'b0;
                                refill_rresp_q   <= 2'b00;
                                sb_err_q         <= 1'b0;
                                refill_is_dual_q <= ENABLE_OBL_PREFETCH && !req_is_write &&
                                                    !req_is_prefetch && req_seq_stream_q &&
                                                    (req_set != 8'hFF);
                                state            <= S_REFILL_AR;
                            end
                        end
                    end else if (req_is_snoop) begin
                        state <= S_IDLE;
                    end else if (miss_skip_refill_q) begin
                        // Full-line write miss (or sb_hit): wait only if exact same line is in VB
                        if (!vb_addr_conflict) begin
                            state <= S_ALLOCATE;
                        end
                    end else begin
                        // Need DRAM refill: wait if same line is still draining in VB
                        if (!vb_addr_conflict) begin
                            m_rbeat_cnt      <= '0;
                            refill_err_q     <= 1'b0;
                            refill_rresp_q   <= 2'b00;
                            sb_err_q         <= 1'b0;
                            refill_is_dual_q <= ENABLE_OBL_PREFETCH && !req_is_write &&
                                                !req_is_prefetch && req_seq_stream_q &&
                                                (req_set != 8'hFF) && !vb_next_conflict;
                            state            <= S_REFILL_AR;
                        end
                    end
                end

                S_REFILL_AR: begin
                    if (m_axi_arready) begin
                        // Clear any prior Stream Buffer entry before overwriting sb_data_q in dual-line mode
                        if (refill_is_dual_q) begin
                            sb_valid_q <= 1'b0;
                        end
                        state <= S_REFILL_R;
                    end
                end

                S_REFILL_R: begin
                    if (m_axi_rvalid) begin
                        if (!m_rbeat_cnt[M_BEAT_W]) begin
                            refill_buf[int'(m_rbeat_cnt[M_BEAT_W-1:0]) * M_DATA_WIDTH +: M_DATA_WIDTH] <= m_axi_rdata;
                            if (m_axi_rresp != 2'b00 && !refill_err_q) begin
                                refill_err_q   <= 1'b1;
                                refill_rresp_q <= m_axi_rresp;
                            end
                        end else begin
                            sb_data_q[int'(m_rbeat_cnt[M_BEAT_W-1:0]) * M_DATA_WIDTH +: M_DATA_WIDTH] <= m_axi_rdata;
                            if (m_axi_rresp != 2'b00) begin
                                sb_err_q <= 1'b1;
                            end
                        end

                        if (m_axi_rlast) begin
                            // Evaluate demand-line fault strictly from beats 0..M_BEATS-1
                            if (refill_err_q || (!m_rbeat_cnt[M_BEAT_W] && (m_axi_rresp != 2'b00))) begin
                                // Bus error on demand line: suppress allocation & stream buffer commit
                                sb_valid_q <= 1'b0;
                                resp_err   <= refill_err_q ? refill_rresp_q : m_axi_rresp;
                                if (req_is_prefetch) begin
                                    state <= S_IDLE;
                                end else if (req_is_write) begin
                                    state <= S_B_RESP;
                                end else begin
                                    resp_line  <= '0;
                                    r_beat_cnt <= 1'b0;
                                    state      <= S_R_RESP;
                                end
                            end else begin
                                // Commit second line to Stream Buffer iff dual burst completed cleanly
                                if (refill_is_dual_q && m_rbeat_cnt[M_BEAT_W] &&
                                    !sb_err_q && (m_axi_rresp == 2'b00)) begin
                                    sb_valid_q <= 1'b1;
                                    sb_tag_q   <= req_tag;
                                    sb_set_q   <= req_set + 8'd1;
                                end
                                state <= S_ALLOCATE;
                            end
                        end else begin
                            m_rbeat_cnt <= m_rbeat_cnt + M_RBEAT_W'(1);
                        end
                    end
                end

                S_ALLOCATE: begin
                    // Tag + Data SRAM writes execute on this posedge
                    valid[sel_way_q][req_set]      <= 1'b1;
                    dirty[sel_way_q][req_set]      <= req_is_write;
                    prefetched[sel_way_q][req_set] <= req_is_prefetch;
                    plru[req_set]                  <= next_plru(plru[req_set], sel_way_q);

                    if (req_is_prefetch) begin
                        perf_l2_prefetch_pulse <= 1'b1;
                        state                  <= S_IDLE;
                    end else if (req_is_write) begin
                        resp_err <= 2'b00;
                        if (s_axi_bready) begin
                            state <= S_IDLE;
                        end else begin
                            state <= S_B_RESP;
                        end
                    end else begin
                        // Beat 0 was driven directly from refill_buf this cycle (alloc_send_r0)
                        resp_line <= refill_buf;
                        resp_err  <= 2'b00;
                        if (s_axi_rready) begin
                            if (req_len[0] == 1'b0) begin
                                r_beat_cnt <= 1'b0;
                                state      <= S_IDLE;
                            end else begin
                                r_beat_cnt <= 1'b1;
                                state      <= S_R_RESP;
                            end
                        end else begin
                            r_beat_cnt <= 1'b0;
                            state      <= S_R_RESP;
                        end
                    end
                end

                S_R_RESP: begin
                    if (s_axi_rready) begin
                        if (r_beat_cnt == req_len[0]) begin
                            state <= S_IDLE;
                        end else begin
                            r_beat_cnt <= 1'b1;
                        end
                    end
                end

                S_B_RESP: begin
                    if (s_axi_bready) begin
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
