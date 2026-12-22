`timescale 1ns/1ps
// ============================================================================
// L1D_Cache_64 — 4 KB 4-Way Non-Blocking VIPT L1 Data Cache w/ 4-Entry MSHRs
// ============================================================================
// Phase 4C.1 Upgrade:
//   - Capacity    : 4 KB (64 sets x 4 ways x 16-byte lines = 1 KB/way <= 4 KB
//                   page size -> Zero-Synonym VIPT).
//   - SRAM Macros : 1x sram_sp_88x64_wm4 (Tag SRAM) + 4x sram_sp_64x128_wm
//                   (Data SRAM) — zero new OpenRAM macros.
//   - Hit Pipe    : Preserves Phase 2.5 registered `IDLE -> TAG_CHECK -> TAG_RESP`
//                   SRAM capture pipeline (3-cycle hit, zero combinational paths
//                   from `u_tag_sram.dout` leaving the module or driving writes).
//   - Non-Blocking: 4-entry MSHR table (`NUM_MSHR = 4`, up to `MSHR_SUB_DEPTH = 4`
//                   merged sub-requests per MSHR) supporting hit-under-miss,
//                   miss-under-miss (up to 4 outstanding cache-line fills),
//                   secondary-miss merging on matching PA[31:4] with in-order
//                   FIFO sub-entry drain & store-byte merging, and out-of-order
//                   / beat-interleaved AXI4 `ARID`/`RID` (2-bit) return.
//   - Writeback   : Decoupled 1-entry 128-bit dirty Victim Buffer with per-MSHR
//                   same-address coherency hazard gating (`vb_conflict`).
//   - MMIO Bypass : Uncacheable single-beat AXI4 read/write serialized after all
//                   active MSHRs and Victim Buffer drain (`!mshr_any_active && !vb_busy`).
//   - Coherence   : Reserved `snoop_inval_*` hook (tied off in Phase 4, active
//                   in Phase 6A) supporting clean invalidation & dirty writeback.
// ============================================================================
module L1D_Cache_64 #(
    parameter int ADDR_WIDTH     = 32,
    parameter int DATA_WIDTH     = 64,  // Fixed 64-bit SRAM-backed implementation (4KB Data + 704B Tag SRAM)
    parameter int SETS           = 64,  // 64 Sets x 4 Ways x 16 Bytes = 4096 Bytes (4KB)
    parameter int WAYS           = 4,
    parameter int NUM_MSHR       = 4,   // 4-entry Miss Status Holding Register table (2-bit AXI ARID/RID)
    parameter int MSHR_SUB_DEPTH = 4,   // Max merged requests (1 primary + 3 secondary) per MSHR entry
    parameter int REQ_TAG_W      = 3,   // Caller request/response tag width (matches 8-entry LSQ lq_idx[2:0])
    parameter bit ENABLE_PREFETCH = 1'b1 // 1 = enable 4 KB page-clamped tagged OBL hardware prefetcher
)(
    input  logic                        clk,
    input  logic                        reset,

    // --- CPU / LSQ Request Interface (Zero-Synonym VIPT: virtual index, physical PPN tag) ---
    input  logic [ADDR_WIDTH-1:0]       cpu_req_addr,       // 32-bit byte address (VA[11:0] == PA[11:0])
    input  logic [19:0]                 cpu_pa_ppn,         // Physical Page Number from D-TLB (PA[31:12])
    input  logic                        cpu_tlb_hit,        // 1 when D-TLB translation is valid (including Bare mode)
    input  logic                        cpu_page_fault,     // 1 on D-TLB/PTW page or access fault (suppresses op)
    input  logic                        cpu_req_valid,      // Active-high load or store request
    input  logic                        cpu_uncacheable,    // 1 = uncacheable MMIO bypass (non-allocating single-beat AXI4)
    input  logic                        cpu_write_en,       // 0 = load, 1 = store
    input  logic [(DATA_WIDTH/8)-1:0]   cpu_write_strb,     // 8-bit byte-lane write mask for stores
    input  logic [DATA_WIDTH-1:0]       cpu_write_data,     // 64-bit lane-aligned store data
    input  logic [REQ_TAG_W-1:0]        cpu_req_tag,        // Caller transaction tag (e.g. LSQ lq_idx) echoed on response
    output logic                        cpu_req_ready,      // High when L1D can accept a new translated request this cycle

    // --- CPU / LSQ Out-of-Order Completion Interface ---
    output logic                        cpu_resp_valid,     // 1-cycle completion strobe (hit, MSHR drain, or MMIO)
    output logic                        cpu_resp_is_store,  // 1 = store completion, 0 = load completion
    output logic [REQ_TAG_W-1:0]        cpu_resp_tag,       // Echoed cpu_req_tag of the completing transaction
    output logic [DATA_WIDTH-1:0]       cpu_resp_data,      // 64-bit load data (0 on store or bus fault)
    output logic                        cpu_resp_bus_fault, // 1 on AXI4 RRESP/BRESP != OKAY for this transaction

    // --- Performance & Status ---
    output logic                        perf_miss_pulse,    // 1-cycle registered pulse after a cacheable request misses in TAG_CHECK
    output logic                        mshr_busy,          // High whenever at least 1 MSHR entry is active

    // --- Reserved Phase 6A Snoop Invalidation Hook (tie snoop_inval_valid=0 in Phase 4) ---
    input  logic                        snoop_inval_valid,  // Active-high physical line invalidation request
    input  logic [ADDR_WIDTH-1:0]       snoop_inval_addr,   // 32-bit physical address of cache line to invalidate
    output logic                        snoop_inval_ready,  // High when L1D accepts snoop_inval_valid this cycle

    // --- AXI4 Manager Interface (64-bit RW with 2-bit ARID/RID) ---
    // Write Address Channel
    output logic [ADDR_WIDTH-1:0]       m_axi_awaddr,
    output logic                        m_axi_awvalid,
    input  logic                        m_axi_awready,
    output logic [7:0]                  m_axi_awlen,
    output logic [2:0]                  m_axi_awsize,
    output logic [1:0]                  m_axi_awburst,

    // Write Data Channel
    output logic [DATA_WIDTH-1:0]       m_axi_wdata,
    output logic [(DATA_WIDTH/8)-1:0]   m_axi_wstrb,
    output logic                        m_axi_wlast,
    output logic                        m_axi_wvalid,
    input  logic                        m_axi_wready,

    // Write Response Channel
    input  logic [1:0]                  m_axi_bresp,
    input  logic                        m_axi_bvalid,
    output logic                        m_axi_bready,

    // Read Address Channel
    output logic [$clog2(NUM_MSHR)-1:0] m_axi_arid,         // 2-bit MSHR transaction ID (0..3; 0 for MMIO)
    output logic [ADDR_WIDTH-1:0]       m_axi_araddr,
    output logic                        m_axi_arvalid,
    input  logic                        m_axi_arready,
    output logic [7:0]                  m_axi_arlen,
    output logic [2:0]                  m_axi_arsize,
    output logic [1:0]                  m_axi_arburst,

    // Read Data Channel
    input  logic [$clog2(NUM_MSHR)-1:0] m_axi_rid,          // 2-bit returning MSHR transaction ID (supports OoO/interleaved R)
    input  logic [DATA_WIDTH-1:0]       m_axi_rdata,
    input  logic [1:0]                  m_axi_rresp,
    input  logic                        m_axi_rlast,
    input  logic                        m_axi_rvalid,
    output logic                        m_axi_rready
);

    // ------------------------------------------------------------------------
    // Derived Constants
    // ------------------------------------------------------------------------
    localparam int LINE_SIZE_BITS = 128; // Fixed 16-byte cache line
    localparam int DATA_BYTES     = DATA_WIDTH / 8;
    localparam int OFFSET_BITS    = $clog2(LINE_SIZE_BITS / 8); // 4
    localparam int INDEX_BITS     = $clog2(SETS);               // 6
    localparam int TAG_BITS       = ADDR_WIDTH - INDEX_BITS - OFFSET_BITS; // 22

    localparam int WORD_BITS      = $clog2(DATA_BYTES);         // 3
    localparam int WORDS_PER_LINE = LINE_SIZE_BITS / DATA_WIDTH; // 2
    localparam int OFFSET_W_BITS  = (WORDS_PER_LINE > 1) ? $clog2(WORDS_PER_LINE) : 1; // 1

    localparam int AXI_BEATS      = LINE_SIZE_BITS / DATA_WIDTH; // 2
    localparam int BEAT_BITS      = (AXI_BEATS > 1) ? $clog2(AXI_BEATS) : 1; // 1

    localparam int MSHR_ID_W      = $clog2(NUM_MSHR);           // 2
    localparam int SUB_PTR_W      = $clog2(MSHR_SUB_DEPTH);     // 2
    localparam int SUB_CNT_W      = $clog2(MSHR_SUB_DEPTH + 1); // 3

    typedef logic [BEAT_BITS-1:0]  beat_t;
    typedef logic [MSHR_ID_W-1:0]  mshr_id_t;
    typedef logic [SUB_PTR_W-1:0]  sub_ptr_t;
    typedef logic [SUB_CNT_W-1:0]  sub_cnt_t;

    // ------------------------------------------------------------------------
    // Compact Metadata & PLRU Arrays (960 FFs; bulk 5,632b tags in u_tag_sram)
    // ------------------------------------------------------------------------
    logic       valid      [WAYS][SETS];
    logic       dirty      [WAYS][SETS];
    logic       prefetched [WAYS][SETS];
    logic [2:0] plru       [SETS];

    // ------------------------------------------------------------------------
    // Address Slicing (VIPT: Virtual Index [9:4], Physical Tag {PPN, VA[11:10]})
    // ------------------------------------------------------------------------
    logic [TAG_BITS-1:0]      tag;
    logic [INDEX_BITS-1:0]    index;
    logic [OFFSET_W_BITS-1:0] offset;

    assign tag   = {cpu_pa_ppn, cpu_req_addr[11:10]};
    assign index = cpu_req_addr[OFFSET_BITS+INDEX_BITS-1 : OFFSET_BITS];

    wire req_translated_valid = cpu_req_valid && cpu_tlb_hit && !cpu_page_fault;

    generate
        if (WORDS_PER_LINE > 1) begin : gen_word_offset
            assign offset = cpu_req_addr[OFFSET_BITS-1 : WORD_BITS];
        end else begin : gen_single_word_offset
            assign offset = '0;
        end
    endgenerate

    wire [TAG_BITS-1:0]   snoop_in_tag   = snoop_inval_addr[ADDR_WIDTH-1 : OFFSET_BITS+INDEX_BITS];
    wire [INDEX_BITS-1:0] snoop_in_index = snoop_inval_addr[OFFSET_BITS+INDEX_BITS-1 : OFFSET_BITS];

    // Unused tie-off for upper VA bits (translated via cpu_pa_ppn) & sub-word offsets
    logic _unused_l1d;
    assign _unused_l1d = &{1'b0, cpu_req_addr[ADDR_WIDTH-1:12], cpu_req_addr[WORD_BITS-1:0],
                           snoop_inval_addr[OFFSET_BITS-1:0]};

    // ------------------------------------------------------------------------
    // FSM & MSHR Type Definitions
    // ------------------------------------------------------------------------
    typedef enum logic [4:0] {
        IDLE,         // 0: Arbitrates MSHR fill install > parked UC/retry > snoop > new CPU request
        TAG_CHECK,    // 1: 4-way tag compare only (registered Tag SRAM output; minimal half-cycle fanout)
        TAG_RESP,     // 2: 1-cycle registered hit completion (drives cpu_resp_valid; store/PLRU/dirty update)
        MISS_ALLOC,   // 3: MSHR CAM secondary-miss merge or primary MSHR allocation (full 10ns posedge cycle)
        INST_DRAIN,   // 4: FIFO sub-entry drain & store-byte merge for completed MSHR
        INST_TAG_RD,  // 4: Reads Tag SRAM at inst_index_q + pre-latches metadata for victim selection
        INST_DECIDE,  // 5: Selects PLRU victim way; branches to VB_CAP_0 (dirty) or INST_WRITE_0 (clean)
        VB_CAP_0,     // 6: Waits for !vb_busy, reads dirty victim beat 0 from Data SRAM
        VB_CAP_1,     // 7: Captures beat 0 into vb_data[63:0], reads dirty victim beat 1 from Data SRAM
        VB_COMMIT,    // 8: Captures beat 1 into vb_data[127:64], launches VB FSM, clears victim valid/dirty
        INST_WRITE_0, // 9: Writes mshr_data[63:0] to Data SRAM beat 0 & inst_tag_q to Tag SRAM
        INST_WRITE_1, // 10: Writes mshr_data[127:64] to Data SRAM beat 1, sets valid/dirty/PLRU, frees MSHR
        SNOOP_CHECK,  // 12: Evaluates snoop tag hit (clean -> SNOOP_INVAL; dirty -> VB_CAP_0)
        SNOOP_INVAL,  // 13: Clears clean snoop-hit valid bit on full posedge cycle
        UC_AR_START,  // 12: Uncacheable single-beat AXI AR (guaranteed !mshr_any_active && !vb_busy)
        UC_R_WAIT,    // 13: Uncacheable single-beat AXI R wait
        UC_AW_START,  // 14: Uncacheable single-beat AXI AW (guaranteed !mshr_any_active && !vb_busy)
        UC_W_WAIT,    // 15: Uncacheable single-beat AXI W wait
        UC_B_WAIT,    // 16: Uncacheable single-beat AXI B wait
        UC_RESP,      // 17: Uncacheable 1-cycle completion strobe
        PF_TAG_CHECK, // 18: Prefetch candidate 4-way tag check (reuses snoop_hit comparator)
        PF_ALLOC      // 19: Prefetch MSHR allocation (full 10ns posedge cycle, sub_cnt=0)
    } state_t;

    typedef enum logic [1:0] {
        VB_IDLE,
        VB_AW_START,
        VB_W_WAIT,
        VB_B_WAIT
    } vb_state_t;

    typedef enum logic [1:0] {
        MSHR_FREE,      // Entry available for primary miss allocation
        MSHR_AR_WAIT,   // Waiting to issue AXI4 2-beat AR (subject to !vb_conflict)
        MSHR_R_WAIT,    // AR accepted; collecting 2 AXI4 R beats matching RID
        MSHR_FILL_DONE  // Both R beats collected; awaiting main FSM INST_DRAIN + install
    } mshr_state_t;

    state_t    state;
    vb_state_t vb_state;
    beat_t     vb_beat_count;

    // ------------------------------------------------------------------------
    // 4-Entry MSHR Table & Per-MSHR Sub-Entry Queues (Secondary Miss Merging)
    // ------------------------------------------------------------------------
    mshr_state_t          mshr_state    [NUM_MSHR];
    logic [TAG_BITS-1:0]  mshr_tag      [NUM_MSHR];
    logic [INDEX_BITS-1:0] mshr_index   [NUM_MSHR];
    logic [127:0]         mshr_data     [NUM_MSHR];
    beat_t                mshr_beat     [NUM_MSHR];
    logic                 mshr_err      [NUM_MSHR];
    logic                 mshr_dirty    [NUM_MSHR];
    logic                 mshr_is_pf    [NUM_MSHR];
    sub_cnt_t             mshr_sub_cnt  [NUM_MSHR];

    logic [OFFSET_W_BITS-1:0] sub_offset [NUM_MSHR][MSHR_SUB_DEPTH];
    logic                     sub_write  [NUM_MSHR][MSHR_SUB_DEPTH];
    logic [DATA_BYTES-1:0]    sub_wstrb  [NUM_MSHR][MSHR_SUB_DEPTH];
    logic [DATA_WIDTH-1:0]    sub_wdata  [NUM_MSHR][MSHR_SUB_DEPTH];
    logic [REQ_TAG_W-1:0]     sub_tag    [NUM_MSHR][MSHR_SUB_DEPTH];

    // Background AXI4 AR Issue Lock (guarantees AMBA AXI4 A3.2.1 AR stability)
    logic     ar_busy_q;
    mshr_id_t ar_mshr_id_q;
    mshr_id_t ar_rr_ptr_q;
    mshr_id_t inst_rr_ptr_q;

    // Parked Request & Control Flags
    logic                  pend_req_valid_q;  // Cacheable request parked in req_*_reg due to MSHR/sub-queue full
    logic                  pend_uc_valid_q;   // Uncacheable request parked in req_*_reg awaiting MSHR+VB drain
    logic                  mshr_event_q;      // Sticky flag set whenever an MSHR frees (wakes parked request)
    logic                  req_was_retry_q;   // Suppresses duplicate perf_miss_pulse on parked retry
    logic                  vb_for_snoop_q;    // Routes VB_COMMIT back to IDLE (snoop) vs INST_WRITE_0 (fill)
    logic                  uc_err_q;
    logic                  perf_miss_pulse_q;
    logic [DATA_WIDTH-1:0] uc_rdata_q;

    // 4 KB Page-Clamped Stride-Gated +2 Prefetch Queue (1-entry registered candidate)
    logic                  pf_pend_q;
    logic [TAG_BITS-1:0]   pf_tag_q;
    logic [INDEX_BITS-1:0] pf_index_q;
    logic                  last_miss_valid_q;
    logic [TAG_BITS-1:0]   last_miss_tag_q;
    logic [INDEX_BITS-1:0] last_miss_index_q;

    // Unreset CPU Request Capture Registers (strictly gated by FSM states)
    logic [TAG_BITS-1:0]      req_tag_reg;
    logic [INDEX_BITS-1:0]    req_index_reg;
    logic [OFFSET_W_BITS-1:0] req_offset_reg;
    logic                     req_write_en_reg;
    logic [DATA_BYTES-1:0]    req_write_strb_reg;
    logic [DATA_WIDTH-1:0]    req_write_data_reg;
    logic [REQ_TAG_W-1:0]     req_id_reg;
    logic [WAYS-1:0]          req_valid_q;
    logic [WAYS-1:0]          req_prefetched_q;
    logic [1:0]               hit_way_idx_q;
    logic [DATA_WIDTH-1:0]    data_dout_q [WAYS];

    // Dedicated MSHR Install / Snoop Registers (isolated from parked req_*_reg!)
    mshr_id_t                 inst_mshr_id_q;
    sub_ptr_t                 inst_sub_idx_q;
    logic [TAG_BITS-1:0]      inst_tag_q;
    logic [INDEX_BITS-1:0]    inst_index_q;
    logic [WAYS-1:0]          inst_valid_q;
    logic [WAYS-1:0]          inst_dirty_q;
    logic [2:0]               inst_plru_q;
    logic [1:0]               inst_victim_way_q;
    logic [TAG_BITS-1:0]      inst_evict_tag_q;

    // 1-Entry Writeback Victim Buffer Storage (128-bit line + aligned line address)
    logic [ADDR_WIDTH-1:0]    vb_addr;
    logic [127:0]             vb_data;

    wire vb_busy = (vb_state != VB_IDLE);

    // ------------------------------------------------------------------------
    // MSHR Status, Coherency Hazard, CAM Lookup & Arbiters
    // ------------------------------------------------------------------------
    logic [NUM_MSHR-1:0] mshr_active_vec;
    logic [NUM_MSHR-1:0] mshr_r_wait_vec;
    logic [NUM_MSHR-1:0] mshr_fill_done_vec;
    logic [NUM_MSHR-1:0] mshr_ar_elig_vec;
    logic [NUM_MSHR-1:0] mshr_vb_conflict_vec;
    logic [NUM_MSHR-1:0] mshr_free_vec;
    logic [NUM_MSHR-1:0] mshr_match_vec;
    logic [NUM_MSHR-1:0] pf_mshr_match_vec;

    always_comb begin
        for (int m = 0; m < NUM_MSHR; m++) begin
            mshr_active_vec[m]      = (mshr_state[m] != MSHR_FREE);
            mshr_free_vec[m]        = (mshr_state[m] == MSHR_FREE);
            mshr_r_wait_vec[m]      = (mshr_state[m] == MSHR_R_WAIT);
            mshr_fill_done_vec[m]   = (mshr_state[m] == MSHR_FILL_DONE);
            mshr_vb_conflict_vec[m] = vb_busy &&
                                      (vb_addr == {mshr_tag[m], mshr_index[m], {OFFSET_BITS{1'b0}}});
            mshr_ar_elig_vec[m]     = (mshr_state[m] == MSHR_AR_WAIT) && !mshr_vb_conflict_vec[m];
            mshr_match_vec[m]       = (mshr_state[m] != MSHR_FREE) &&
                                      (mshr_tag[m]   == req_tag_reg) &&
                                      (mshr_index[m] == req_index_reg);
            pf_mshr_match_vec[m]    = (mshr_state[m] != MSHR_FREE) &&
                                      (mshr_tag[m]   == inst_tag_q) &&
                                      (mshr_index[m] == inst_index_q);
        end
    end

    wire mshr_any_active    = |mshr_active_vec;
    wire mshr_any_r_wait    = |mshr_r_wait_vec;
    wire mshr_free_valid    = |mshr_free_vec;
    wire mshr_match_hit     = |mshr_match_vec;
    wire pf_mshr_match_hit  = |pf_mshr_match_vec;
    wire pf_vb_conflict     = vb_busy && (vb_addr == {inst_tag_q, inst_index_q, {OFFSET_BITS{1'b0}}});

    wire [2:0] mshr_free_cnt = {2'b00, mshr_free_vec[0]} + {2'b00, mshr_free_vec[1]} +
                               {2'b00, mshr_free_vec[2]} + {2'b00, mshr_free_vec[3]};

    // Stride-gated +2 lookahead computation strictly clamped within the same 4 KB page
    // (preserves PA PPN! Falls back to +1 at page_line 0xFE so line 0xFF is still covered.)
    wire [7:0]            req_page_line   = {req_tag_reg[1:0], req_index_reg};
    wire [7:0]            last_page_line  = {last_miss_tag_q[1:0], last_miss_index_q};
    wire                  req_seq_stride  = last_miss_valid_q &&
                                            (req_tag_reg[TAG_BITS-1:2] == last_miss_tag_q[TAG_BITS-1:2]) &&
                                            (last_page_line != 8'hFF) &&
                                            (req_page_line == (last_page_line + 8'd1));
    wire                  req_can_pf      = ENABLE_PREFETCH && (req_page_line != 8'hFF);
    wire [7:0]            req_next_pl     = (req_page_line <= 8'hFD) ? (req_page_line + 8'd2) : 8'hFF;
    wire [TAG_BITS-1:0]   req_next_tag    = {req_tag_reg[TAG_BITS-1:2], req_next_pl[7:6]};
    wire [INDEX_BITS-1:0] req_next_index  = req_next_pl[5:0];

    assign mshr_busy = mshr_any_active;

    // Lowest-index free MSHR & one-hot match encoder
    mshr_id_t mshr_free_id;
    mshr_id_t mshr_match_id;
    always_comb begin
        mshr_free_id  = '0;
        mshr_match_id = '0;
        for (int m = NUM_MSHR - 1; m >= 0; m--) begin
            if (mshr_free_vec[m])  mshr_free_id  = mshr_id_t'(m);
            if (mshr_match_vec[m]) mshr_match_id = mshr_id_t'(m);
        end
    end

    // Round-robin picker for MSHR_FILL_DONE (main FSM install)
    logic     mshr_fill_done_valid;
    mshr_id_t mshr_fill_done_id;
    always_comb begin
        mshr_id_t idx;
        mshr_fill_done_valid = 1'b0;
        mshr_fill_done_id    = '0;
        idx                  = '0;
        for (int k = 0; k < NUM_MSHR; k++) begin
            idx = inst_rr_ptr_q + mshr_id_t'(k);
            if (!mshr_fill_done_valid && mshr_fill_done_vec[idx]) begin
                mshr_fill_done_valid = 1'b1;
                mshr_fill_done_id    = idx;
            end
        end
    end

    // Round-robin picker for MSHR_AR_WAIT (background AXI4 AR engine)
    logic     mshr_ar_pick_valid;
    mshr_id_t mshr_ar_pick_id;
    always_comb begin
        mshr_id_t idx;
        mshr_ar_pick_valid = 1'b0;
        mshr_ar_pick_id    = '0;
        idx                = '0;
        for (int k = 0; k < NUM_MSHR; k++) begin
            idx = ar_rr_ptr_q + mshr_id_t'(k);
            if (!mshr_ar_pick_valid && mshr_ar_elig_vec[idx]) begin
                mshr_ar_pick_valid = 1'b1;
                mshr_ar_pick_id    = idx;
            end
        end
    end

    // Handshake readiness (strictly registered-state dependent — zero comb loop from cpu_req_*)
    assign snoop_inval_ready = (state == IDLE) && !mshr_fill_done_valid &&
                               !pend_uc_valid_q && !pend_req_valid_q && !mshr_any_active;
    assign cpu_req_ready     = (state == IDLE) && !mshr_fill_done_valid &&
                               !pend_uc_valid_q && !pend_req_valid_q &&
                               !(snoop_inval_valid && !mshr_any_active);

    wire idle_retry_fire = (state == IDLE) && !mshr_fill_done_valid &&
                           !pend_uc_valid_q && pend_req_valid_q && mshr_event_q;
    wire idle_snoop_fire = snoop_inval_ready && snoop_inval_valid;
    wire idle_cpu_fire   = cpu_req_ready && req_translated_valid;
    wire idle_pf_fire    = ENABLE_PREFETCH && (state == IDLE) && !mshr_fill_done_valid &&
                           !pend_uc_valid_q && !pend_req_valid_q && !snoop_inval_valid &&
                           !req_translated_valid && pf_pend_q && (mshr_free_cnt >= 3'd2);

    // Direct MSHR-install launch triggers (from IDLE or chained from MISS_ALLOC)
    wire inst_launch_from_idle = (state == IDLE) && mshr_fill_done_valid;
    wire inst_launch_from_miss = (state == MISS_ALLOC) && mshr_fill_done_valid &&
                                 (mshr_sub_cnt[mshr_fill_done_id] != '0);
    wire inst_meta_capture     = inst_launch_from_idle || inst_launch_from_miss;

    // ------------------------------------------------------------------------
    // Synchronous Tag SRAM (1 x 64 x 88b = 4 Ways x 22-bit Tags, per-way masked)
    // ------------------------------------------------------------------------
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

    // Snoop Hit Logic (evaluated in SNOOP_CHECK against Tag SRAM + inst_valid_q)
    logic [WAYS-1:0] snoop_hit_ways;
    logic            snoop_hit;
    logic [1:0]      snoop_hit_way_idx;

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            snoop_hit_ways[w] = inst_valid_q[w] && (way_tag[w] == inst_tag_q);
        end
        snoop_hit = |snoop_hit_ways;

        snoop_hit_way_idx = 2'd0;
        if      (snoop_hit_ways[0]) snoop_hit_way_idx = 2'd0;
        else if (snoop_hit_ways[1]) snoop_hit_way_idx = 2'd1;
        else if (snoop_hit_ways[2]) snoop_hit_way_idx = 2'd2;
        else if (snoop_hit_ways[3]) snoop_hit_way_idx = 2'd3;
    end

    // PLRU Victim Selection (evaluated on posedge in INST_DRAIN / INST_TAG_RD using registered FF metadata)
    logic [1:0] inst_victim_way;
    logic       inst_victim_is_dirty;
    always_comb begin
        if      (!inst_valid_q[0]) inst_victim_way = 2'd0;
        else if (!inst_valid_q[1]) inst_victim_way = 2'd1;
        else if (!inst_valid_q[2]) inst_victim_way = 2'd2;
        else if (!inst_valid_q[3]) inst_victim_way = 2'd3;
        else begin
            if (inst_plru_q[0] == 1'b0)
                inst_victim_way = (inst_plru_q[1] == 1'b0) ? 2'd0 : 2'd1;
            else
                inst_victim_way = (inst_plru_q[2] == 1'b0) ? 2'd2 : 2'd3;
        end
        inst_victim_is_dirty = inst_valid_q[inst_victim_way] && inst_dirty_q[inst_victim_way];
    end

    // ------------------------------------------------------------------------
    // Synchronous Data SRAM Arrays (4 Ways x 128 x 64b = 4 KB)
    // ------------------------------------------------------------------------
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
        tag_din   = {4{inst_tag_q}};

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
                if (idle_retry_fire) begin
                    // Re-lookup parked cacheable request in parallel Tag + 4-way Data SRAM
                    tag_cs_n = 1'b0;
                    tag_we_n = 1'b1;
                    tag_addr = req_index_reg;
                    for (int w = 0; w < WAYS; w++) begin
                        sram_cs_n[w] = 1'b0;
                        sram_we_n[w] = 1'b1;
                        sram_addr[w] = {req_index_reg, req_offset_reg};
                    end
                end else if (idle_snoop_fire) begin
                    // Snoop invalidation Tag SRAM read
                    tag_cs_n = 1'b0;
                    tag_we_n = 1'b1;
                    tag_addr = snoop_in_index;
                end else if (idle_cpu_fire && !cpu_uncacheable) begin
                    // New cacheable CPU request: parallel Tag SRAM + 4-way speculative Data SRAM read
                    tag_cs_n = 1'b0;
                    tag_we_n = 1'b1;
                    tag_addr = index;
                    for (int w = 0; w < WAYS; w++) begin
                        sram_cs_n[w] = 1'b0;
                        sram_we_n[w] = 1'b1;
                        sram_addr[w] = {index, offset};
                    end
                end else if (idle_pf_fire) begin
                    // Lowest-priority background prefetch Tag SRAM probe
                    tag_cs_n = 1'b0;
                    tag_we_n = 1'b1;
                    tag_addr = pf_index_q;
                end
            end

            TAG_RESP: begin
                if (req_write_en_reg) begin
                    // Store Hit: byte-masked write into registered hitting way's Data SRAM
                    sram_cs_n[hit_way_idx_q]  = 1'b0;
                    sram_we_n[hit_way_idx_q]  = 1'b0;
                    sram_wmask[hit_way_idx_q] = req_write_strb_reg;
                    sram_addr[hit_way_idx_q]  = {req_index_reg, req_offset_reg};
                    sram_din[hit_way_idx_q]   = req_write_data_reg;
                end
            end

            INST_DRAIN: begin
                // Pre-read Tag SRAM at inst_index_q during sub-entry drain (SRAMs are idle)
                // so dirty victims have way_tag ready immediately in INST_DECIDE.
                tag_cs_n = 1'b0;
                tag_we_n = 1'b1;
                tag_addr = inst_index_q;
            end

            INST_TAG_RD: begin
                // Read Tag SRAM for unmerged prefetch MSHR install victim selection
                tag_cs_n = 1'b0;
                tag_we_n = 1'b1;
                tag_addr = inst_index_q;
            end

            INST_DECIDE: begin
                // Victim is guaranteed dirty and inst_victim_way_q is already registered;
                // launch beat-0 Data SRAM read immediately if Victim Buffer is free (skips VB_CAP_0).
                if (!vb_busy) begin
                    sram_cs_n[inst_victim_way_q] = 1'b0;
                    sram_we_n[inst_victim_way_q] = 1'b1;
                    sram_addr[inst_victim_way_q] = {inst_index_q, 1'b0};
                end
            end

            VB_CAP_0: begin
                // Once victim buffer is free, read dirty victim beat 0
                if (!vb_busy) begin
                    sram_cs_n[inst_victim_way_q] = 1'b0;
                    sram_we_n[inst_victim_way_q] = 1'b1;
                    sram_addr[inst_victim_way_q] = {inst_index_q, 1'b0};
                end
            end

            VB_CAP_1: begin
                // Read dirty victim beat 1 (while beat 0 latches into vb_data[63:0])
                sram_cs_n[inst_victim_way_q] = 1'b0;
                sram_we_n[inst_victim_way_q] = 1'b1;
                sram_addr[inst_victim_way_q] = {inst_index_q, 1'b1};
            end

            INST_WRITE_0: begin
                // Write beat 0 of MSHR line into Data SRAM + write new 22-bit tag into Tag SRAM
                tag_cs_n  = 1'b0;
                tag_we_n  = 1'b0;
                tag_wmask = 4'b0001 << inst_victim_way_q;
                tag_addr  = inst_index_q;
                tag_din   = {4{inst_tag_q}};

                sram_cs_n[inst_victim_way_q]  = 1'b0;
                sram_we_n[inst_victim_way_q]  = 1'b0;
                sram_wmask[inst_victim_way_q] = 8'hFF;
                sram_addr[inst_victim_way_q]  = {inst_index_q, 1'b0};
                sram_din[inst_victim_way_q]   = mshr_data[inst_mshr_id_q][63:0];
            end

            INST_WRITE_1: begin
                // Write beat 1 of MSHR line into Data SRAM
                sram_cs_n[inst_victim_way_q]  = 1'b0;
                sram_we_n[inst_victim_way_q]  = 1'b0;
                sram_wmask[inst_victim_way_q] = 8'hFF;
                sram_addr[inst_victim_way_q]  = {inst_index_q, 1'b1};
                sram_din[inst_victim_way_q]   = mshr_data[inst_mshr_id_q][127:64];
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

    // ------------------------------------------------------------------------
    // Main Control, MSHR Engine & Background Victim Buffer Sequential Block
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            state             <= IDLE;
            vb_state          <= VB_IDLE;
            vb_beat_count     <= '0;
            ar_busy_q         <= 1'b0;
            ar_mshr_id_q      <= '0;
            ar_rr_ptr_q       <= '0;
            inst_rr_ptr_q     <= '0;
            pend_req_valid_q  <= 1'b0;
            pend_uc_valid_q   <= 1'b0;
            mshr_event_q      <= 1'b0;
            req_was_retry_q   <= 1'b0;
            vb_for_snoop_q    <= 1'b0;
            uc_err_q          <= 1'b0;
            perf_miss_pulse_q <= 1'b0;
            pf_pend_q         <= 1'b0;
            pf_tag_q          <= '0;
            pf_index_q        <= '0;
            last_miss_valid_q <= 1'b0;
            last_miss_tag_q   <= '0;
            last_miss_index_q <= '0;

            for (int m = 0; m < NUM_MSHR; m++) begin
                mshr_state[m]   <= MSHR_FREE;
                mshr_beat[m]    <= '0;
                mshr_err[m]     <= 1'b0;
                mshr_dirty[m]   <= 1'b0;
                mshr_is_pf[m]   <= 1'b0;
                mshr_sub_cnt[m] <= '0;
            end

            for (int i = 0; i < WAYS; i++) begin
                for (int j = 0; j < SETS; j++) begin
                    valid[i][j]      <= 1'b0;
                    dirty[i][j]      <= 1'b0;
                    prefetched[i][j] <= 1'b0;
                end
            end
            for (int j = 0; j < SETS; j++) plru[j] <= 3'b000;
        end else begin
            // Registered 1-cycle miss pulse (fires once per cacheable miss, never on retries/MMIO)
            perf_miss_pulse_q <= (state == TAG_CHECK) && !hit && !req_was_retry_q;

            // --- 1. Main Cache, MSHR Install, Snoop & Uncacheable MMIO FSM ---
            case (state)
                IDLE: begin
                    if (mshr_fill_done_valid) begin
                        // Priority 1: Drain & install a completed MSHR fill
                        inst_mshr_id_q <= mshr_fill_done_id;
                        inst_sub_idx_q <= '0;
                        inst_tag_q     <= mshr_tag[mshr_fill_done_id];
                        inst_index_q   <= mshr_index[mshr_fill_done_id];
                        inst_rr_ptr_q  <= mshr_fill_done_id + mshr_id_t'(1);
                        vb_for_snoop_q <= 1'b0;
                        if (mshr_sub_cnt[mshr_fill_done_id] == '0) begin
                            // Unmerged background prefetch fill: silently drop on bus error, else install directly
                            if (mshr_err[mshr_fill_done_id]) begin
                                mshr_state[mshr_fill_done_id] <= MSHR_FREE;
                                mshr_err[mshr_fill_done_id]   <= 1'b0;
                                mshr_dirty[mshr_fill_done_id] <= 1'b0;
                                mshr_is_pf[mshr_fill_done_id] <= 1'b0;
                                mshr_event_q                  <= 1'b1;
                                state                         <= IDLE;
                            end else begin
                                state <= INST_TAG_RD;
                            end
                        end else begin
                            state <= INST_DRAIN;
                        end
                    end else if (pend_uc_valid_q) begin
                        // Priority 2: Launch parked uncacheable MMIO once MSHRs & VB are idle
                        if (!mshr_any_active && !vb_busy) begin
                            pend_uc_valid_q <= 1'b0;
                            uc_err_q        <= 1'b0;
                            state           <= req_write_en_reg ? UC_AW_START : UC_AR_START;
                        end
                    end else if (pend_req_valid_q) begin
                        // Priority 3: Retry parked cacheable request once any MSHR frees
                        if (mshr_event_q) begin
                            pend_req_valid_q <= 1'b0;
                            mshr_event_q     <= 1'b0;
                            req_was_retry_q  <= 1'b1;
                            state            <= TAG_CHECK;
                        end
                    end else if (idle_snoop_fire) begin
                        // Priority 4: Snoop invalidation hook (when MSHRs are idle)
                        inst_tag_q     <= snoop_in_tag;
                        inst_index_q   <= snoop_in_index;
                        vb_for_snoop_q <= 1'b0;
                        pf_pend_q      <= 1'b0;
                        state          <= SNOOP_CHECK;
                    end else if (idle_cpu_fire) begin
                        // Priority 5: Accept new CPU request
                        req_was_retry_q <= 1'b0;
                        if (cpu_uncacheable) begin
                            pf_pend_q <= 1'b0;
                            if (!mshr_any_active && !vb_busy) begin
                                uc_err_q <= 1'b0;
                                state    <= cpu_write_en ? UC_AW_START : UC_AR_START;
                            end else begin
                                pend_uc_valid_q <= 1'b1;
                            end
                        end else begin
                            state <= TAG_CHECK;
                        end
                    end else if (idle_pf_fire) begin
                        // Priority 6: Background 4 KB page-clamped tagged OBL prefetch probe
                        inst_tag_q     <= pf_tag_q;
                        inst_index_q   <= pf_index_q;
                        pf_pend_q      <= 1'b0;
                        state          <= PF_TAG_CHECK;
                    end
                end

                TAG_CHECK: begin
                    // Minimal negedge-SRAM half-cycle logic: branch strictly on hit vs miss.
                    // Dirty/PLRU updates happen in TAG_RESP; MSHR CAM & allocation happen in MISS_ALLOC.
                    if (hit) begin
                        state <= TAG_RESP;
                    end else begin
                        state <= MISS_ALLOC;
                    end
                end

                TAG_RESP: begin
                    // Cache Hit metadata updates on full posedge cycle (using registered hit_way_idx_q)
                    if (req_write_en_reg) begin
                        dirty[hit_way_idx_q][req_index_reg] <= 1'b1;
                    end
                    // Tagged OBL trigger: first demand hit to a prefetched line queues next line
                    if (req_prefetched_q[hit_way_idx_q]) begin
                        prefetched[hit_way_idx_q][req_index_reg] <= 1'b0;
                        if (req_can_pf && !snoop_inval_valid) begin
                            pf_pend_q  <= 1'b1;
                            pf_tag_q   <= req_next_tag;
                            pf_index_q <= req_next_index;
                        end
                    end
                    case (hit_way_idx_q)
                        2'd0: begin plru[req_index_reg][0] <= 1'b1; plru[req_index_reg][1] <= 1'b1; end
                        2'd1: begin plru[req_index_reg][0] <= 1'b1; plru[req_index_reg][1] <= 1'b0; end
                        2'd2: begin plru[req_index_reg][0] <= 1'b0; plru[req_index_reg][2] <= 1'b1; end
                        2'd3: begin plru[req_index_reg][0] <= 1'b0; plru[req_index_reg][2] <= 1'b0; end
                        default: ;
                    endcase
                    state <= IDLE;
                end

                MISS_ALLOC: begin
                    if (mshr_match_hit) begin
                        // Secondary Miss (or late-prefetch demand hit): merge into matching MSHR
                        if (mshr_sub_cnt[mshr_match_id] < sub_cnt_t'(MSHR_SUB_DEPTH)) begin
                            mshr_sub_cnt[mshr_match_id] <= mshr_sub_cnt[mshr_match_id] + sub_cnt_t'(1);
                            if (mshr_is_pf[mshr_match_id]) begin
                                mshr_is_pf[mshr_match_id] <= 1'b0;
                                last_miss_valid_q         <= 1'b1;
                                last_miss_tag_q           <= req_tag_reg;
                                last_miss_index_q         <= req_index_reg;
                                if (req_can_pf && !snoop_inval_valid) begin
                                    pf_pend_q  <= 1'b1;
                                    pf_tag_q   <= req_next_tag;
                                    pf_index_q <= req_next_index;
                                end
                            end
                        end else begin
                            // Sub-entry queue full: park request until an MSHR completes
                            pend_req_valid_q <= 1'b1;
                            mshr_event_q     <= 1'b0;
                        end
                    end else begin
                        // Primary Miss: allocate free MSHR if available
                        if (mshr_free_valid) begin
                            mshr_state[mshr_free_id]   <= MSHR_AR_WAIT;
                            mshr_tag[mshr_free_id]     <= req_tag_reg;
                            mshr_index[mshr_free_id]   <= req_index_reg;
                            mshr_beat[mshr_free_id]    <= '0;
                            mshr_err[mshr_free_id]     <= 1'b0;
                            mshr_dirty[mshr_free_id]   <= 1'b0;
                            mshr_is_pf[mshr_free_id]   <= 1'b0;
                            mshr_sub_cnt[mshr_free_id] <= sub_cnt_t'(1);
                            if (!req_was_retry_q) begin
                                last_miss_valid_q <= 1'b1;
                                last_miss_tag_q   <= req_tag_reg;
                                last_miss_index_q <= req_index_reg;
                                if (req_seq_stride && req_can_pf && !snoop_inval_valid) begin
                                    pf_pend_q  <= 1'b1;
                                    pf_tag_q   <= req_next_tag;
                                    pf_index_q <= req_next_index;
                                end
                            end
                        end else begin
                            // All 4 MSHRs occupied: park request until an MSHR frees
                            pend_req_valid_q <= 1'b1;
                            mshr_event_q     <= 1'b0;
                        end
                    end

                    // Direct MISS_ALLOC -> INST_DRAIN chaining when a completed demand MSHR awaits
                    if (inst_launch_from_miss) begin
                        inst_mshr_id_q <= mshr_fill_done_id;
                        inst_sub_idx_q <= '0;
                        inst_tag_q     <= mshr_tag[mshr_fill_done_id];
                        inst_index_q   <= mshr_index[mshr_fill_done_id];
                        inst_rr_ptr_q  <= mshr_fill_done_id + mshr_id_t'(1);
                        vb_for_snoop_q <= 1'b0;
                        state          <= INST_DRAIN;
                    end else begin
                        state <= IDLE;
                    end
                end

                PF_TAG_CHECK: begin
                    // Reuse snoop_hit 4-way comparator to drop prefetches already present in L1D
                    if (snoop_hit) begin
                        state <= IDLE;
                    end else begin
                        state <= PF_ALLOC;
                    end
                end

                PF_ALLOC: begin
                    // Allocate background prefetch MSHR (sub_cnt=0) only if not already in-flight
                    // and at least 2 MSHRs are free (reserving >=1 MSHR for demand misses)
                    if (!pf_mshr_match_hit && !pf_vb_conflict && (mshr_free_cnt >= 3'd2)) begin
                        mshr_state[mshr_free_id]   <= MSHR_AR_WAIT;
                        mshr_tag[mshr_free_id]     <= inst_tag_q;
                        mshr_index[mshr_free_id]   <= inst_index_q;
                        mshr_beat[mshr_free_id]    <= '0;
                        mshr_err[mshr_free_id]     <= 1'b0;
                        mshr_dirty[mshr_free_id]   <= 1'b0;
                        mshr_is_pf[mshr_free_id]   <= 1'b1;
                        mshr_sub_cnt[mshr_free_id] <= '0;
                    end
                    state <= IDLE;
                end

                // DRAIN MERGED MSHR SUB-ENTRIES IN FIFO ORDER (1/CYCLE) & APPLY STORES
                INST_DRAIN: begin
                    if (sub_write[inst_mshr_id_q][inst_sub_idx_q] && !mshr_err[inst_mshr_id_q]) begin
                        mshr_dirty[inst_mshr_id_q] <= 1'b1;
                    end

                    if (({1'b0, inst_sub_idx_q} + sub_cnt_t'(1)) == mshr_sub_cnt[inst_mshr_id_q]) begin
                        if (mshr_err[inst_mshr_id_q]) begin
                            // AXI refill bus fault: do not allocate/corrupt cache SRAM; free MSHR
                            mshr_state[inst_mshr_id_q]   <= MSHR_FREE;
                            mshr_sub_cnt[inst_mshr_id_q] <= '0;
                            mshr_err[inst_mshr_id_q]     <= 1'b0;
                            mshr_dirty[inst_mshr_id_q]   <= 1'b0;
                            mshr_is_pf[inst_mshr_id_q]   <= 1'b0;
                            mshr_event_q                 <= 1'b1;
                            state                        <= IDLE;
                        end else if (inst_victim_is_dirty) begin
                            // Dirty victim: Tag SRAM already read during INST_DRAIN -> capture tag in INST_DECIDE
                            state <= INST_DECIDE;
                        end else begin
                            // Clean victim: skip INST_TAG_RD & INST_DECIDE entirely (-2 cycles/fill)
                            state <= INST_WRITE_0;
                        end
                    end else begin
                        inst_sub_idx_q <= inst_sub_idx_q + sub_ptr_t'(1);
                    end
                end

                INST_TAG_RD: begin
                    // Unmerged prefetch fill (sub_cnt == 0): clean skips INST_DECIDE; dirty enters INST_DECIDE
                    if (inst_victim_is_dirty) begin
                        state <= INST_DECIDE;
                    end else begin
                        state <= INST_WRITE_0;
                    end
                end

                INST_DECIDE: begin
                    // Guaranteed dirty victim with registered inst_victim_way_q & valid Tag SRAM dout;
                    // if Victim Buffer is free, Data SRAM beat 0 was launched this cycle -> VB_CAP_1.
                    if (!vb_busy) begin
                        state <= VB_CAP_1;
                    end else begin
                        state <= VB_CAP_0;
                    end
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
                    valid[inst_victim_way_q][inst_index_q]      <= 1'b0;
                    dirty[inst_victim_way_q][inst_index_q]      <= 1'b0;
                    prefetched[inst_victim_way_q][inst_index_q] <= 1'b0;
                    if (vb_for_snoop_q) begin
                        vb_for_snoop_q <= 1'b0;
                        state          <= IDLE;
                    end else begin
                        state          <= INST_WRITE_0;
                    end
                end

                INST_WRITE_0: begin
                    state <= INST_WRITE_1;
                end

                INST_WRITE_1: begin
                    valid[inst_victim_way_q][inst_index_q]      <= 1'b1;
                    dirty[inst_victim_way_q][inst_index_q]      <= mshr_dirty[inst_mshr_id_q];
                    prefetched[inst_victim_way_q][inst_index_q] <= mshr_is_pf[inst_mshr_id_q];

                    case (inst_victim_way_q)
                        2'd0: begin plru[inst_index_q][0] <= 1'b1; plru[inst_index_q][1] <= 1'b1; end
                        2'd1: begin plru[inst_index_q][0] <= 1'b1; plru[inst_index_q][1] <= 1'b0; end
                        2'd2: begin plru[inst_index_q][0] <= 1'b0; plru[inst_index_q][2] <= 1'b1; end
                        2'd3: begin plru[inst_index_q][0] <= 1'b0; plru[inst_index_q][2] <= 1'b0; end
                        default: ;
                    endcase

                    mshr_state[inst_mshr_id_q]   <= MSHR_FREE;
                    mshr_sub_cnt[inst_mshr_id_q] <= '0;
                    mshr_dirty[inst_mshr_id_q]   <= 1'b0;
                    mshr_err[inst_mshr_id_q]     <= 1'b0;
                    mshr_is_pf[inst_mshr_id_q]   <= 1'b0;
                    mshr_event_q                 <= 1'b1;
                    state                        <= IDLE;
                end

                // PHASE 6A SNOOP INVALIDATION CHECK (minimal half-cycle cone)
                SNOOP_CHECK: begin
                    if (snoop_hit) begin
                        if (inst_dirty_q[snoop_hit_way_idx]) begin
                            vb_for_snoop_q <= 1'b1;
                            state          <= VB_CAP_0;
                        end else begin
                            state          <= SNOOP_INVAL;
                        end
                    end else begin
                        state <= IDLE;
                    end
                end

                SNOOP_INVAL: begin
                    valid[inst_victim_way_q][inst_index_q]      <= 1'b0;
                    prefetched[inst_victim_way_q][inst_index_q] <= 1'b0;
                    state                                       <= IDLE;
                end

                // UNCACHEABLE MMIO SINGLE-BEAT READ PATH (MSHRs & VB guaranteed idle)
                UC_AR_START: begin
                    if (m_axi_arready) begin
                        state <= UC_R_WAIT;
                    end
                end

                UC_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        uc_err_q <= (m_axi_rresp != 2'b00);
                        state    <= UC_RESP;
                    end
                end

                // UNCACHEABLE MMIO SINGLE-BEAT WRITE PATH (MSHRs & VB guaranteed idle)
                UC_AW_START: begin
                    if (m_axi_awready) begin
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

            // --- 2. Independent Background MSHR AXI4 AR Issue Engine ---
            if (ar_busy_q) begin
                if (m_axi_arready) begin
                    ar_busy_q                <= 1'b0;
                    mshr_state[ar_mshr_id_q] <= MSHR_R_WAIT;
                    mshr_beat[ar_mshr_id_q]  <= '0;
                    ar_rr_ptr_q              <= ar_mshr_id_q + mshr_id_t'(1);
                end
            end else if ((state != UC_AR_START) && (state != VB_COMMIT) && mshr_ar_pick_valid) begin
                ar_busy_q    <= 1'b1;
                ar_mshr_id_q <= mshr_ar_pick_id;
            end

            // --- 3. Independent Background MSHR AXI4 R Reception Engine (OoO & Interleaved RID) ---
            if ((state != UC_R_WAIT) && m_axi_rvalid && mshr_any_r_wait) begin
                if (mshr_state[m_axi_rid] == MSHR_R_WAIT) begin
                    if (m_axi_rresp != 2'b00) begin
                        mshr_err[m_axi_rid] <= 1'b1;
                    end
                    if (m_axi_rlast) begin
                        mshr_state[m_axi_rid] <= MSHR_FILL_DONE;
                    end else begin
                        mshr_beat[m_axi_rid]  <= mshr_beat[m_axi_rid] + beat_t'(1);
                    end
                end
            end

            // --- 4. Independent Background Writeback Victim Buffer FSM ---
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

    // ------------------------------------------------------------------------
    // Unreset Request, MSHR Data/Sub-Entry, Metadata Shadow & Victim Buffer FFs
    // (Strictly gated by FSM/MSHR control state to minimize reset fanout)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // New CPU request capture & pre-read metadata shadow
        if (idle_cpu_fire) begin
            req_tag_reg        <= tag;
            req_index_reg      <= index;
            req_offset_reg     <= offset;
            req_write_en_reg   <= cpu_write_en;
            req_write_strb_reg <= cpu_write_strb;
            req_write_data_reg <= cpu_write_data;
            req_id_reg         <= cpu_req_tag;
            for (int w = 0; w < WAYS; w++) begin
                req_valid_q[w]      <= valid[w][index];
                req_prefetched_q[w] <= prefetched[w][index];
            end
        end else if (idle_retry_fire) begin
            // Refresh metadata shadow for parked retry request
            for (int w = 0; w < WAYS; w++) begin
                req_valid_q[w]      <= valid[w][req_index_reg];
                req_prefetched_q[w] <= prefetched[w][req_index_reg];
            end
        end

        // Snoop or background prefetch metadata shadow capture
        if (idle_snoop_fire) begin
            for (int w = 0; w < WAYS; w++) begin
                inst_valid_q[w] <= valid[w][snoop_in_index];
                inst_dirty_q[w] <= dirty[w][snoop_in_index];
            end
        end else if (idle_pf_fire) begin
            for (int w = 0; w < WAYS; w++) begin
                inst_valid_q[w] <= valid[w][pf_index_q];
            end
        end

        // TAG_CHECK: capture 4-way Data SRAM outputs directly (zero mux logic in negedge half-cycle)
        // and register hit_way_idx_q (2 FFs only) for 4:1 way-select in TAG_RESP.
        if (state == TAG_CHECK) begin
            for (int w = 0; w < WAYS; w++) begin
                data_dout_q[w] <= sram_dout[w];
            end
            if (hit) begin
                hit_way_idx_q <= hit_way_idx;
            end
        end

        // MISS_ALLOC: populate MSHR sub-entry on full posedge cycle
        if (state == MISS_ALLOC) begin
            if (mshr_match_hit) begin
                if (mshr_sub_cnt[mshr_match_id] < sub_cnt_t'(MSHR_SUB_DEPTH)) begin
                    sub_offset[mshr_match_id][mshr_sub_cnt[mshr_match_id][SUB_PTR_W-1:0]] <= req_offset_reg;
                    sub_write [mshr_match_id][mshr_sub_cnt[mshr_match_id][SUB_PTR_W-1:0]] <= req_write_en_reg;
                    sub_wstrb [mshr_match_id][mshr_sub_cnt[mshr_match_id][SUB_PTR_W-1:0]] <= req_write_strb_reg;
                    sub_wdata [mshr_match_id][mshr_sub_cnt[mshr_match_id][SUB_PTR_W-1:0]] <= req_write_data_reg;
                    sub_tag   [mshr_match_id][mshr_sub_cnt[mshr_match_id][SUB_PTR_W-1:0]] <= req_id_reg;
                end
            end else if (mshr_free_valid) begin
                sub_offset[mshr_free_id][0] <= req_offset_reg;
                sub_write [mshr_free_id][0] <= req_write_en_reg;
                sub_wstrb [mshr_free_id][0] <= req_write_strb_reg;
                sub_wdata [mshr_free_id][0] <= req_write_data_reg;
                sub_tag   [mshr_free_id][0] <= req_id_reg;
            end
        end

        // MSHR Install metadata shadow pre-capture (from IDLE or chained from MISS_ALLOC)
        if (inst_meta_capture) begin
            for (int w = 0; w < WAYS; w++) begin
                inst_valid_q[w] <= valid[w][mshr_index[mshr_fill_done_id]];
                inst_dirty_q[w] <= dirty[w][mshr_index[mshr_fill_done_id]];
            end
            inst_plru_q <= plru[mshr_index[mshr_fill_done_id]];
        end

        // Register PLRU victim way on full posedge cycle (before INST_DECIDE / INST_WRITE_0)
        if ((state == INST_DRAIN) || (state == INST_TAG_RD)) begin
            inst_victim_way_q <= inst_victim_way;
        end

        // Minimal half-cycle Tag SRAM capture using already-registered inst_victim_way_q
        if (state == INST_DECIDE) begin
            inst_evict_tag_q <= way_tag[inst_victim_way_q];
        end

        if (state == SNOOP_CHECK && snoop_hit) begin
            inst_victim_way_q <= snoop_hit_way_idx;
            inst_evict_tag_q  <= inst_tag_q;
        end

        // Victim Buffer beat capture
        if (state == VB_CAP_1) begin
            vb_data[63:0] <= sram_dout[inst_victim_way_q];
        end else if (state == VB_COMMIT) begin
            vb_data[127:64] <= sram_dout[inst_victim_way_q];
            vb_addr         <= {inst_evict_tag_q, inst_index_q, {OFFSET_BITS{1'b0}}};
        end

        // MSHR Refill Beat Storage (from AXI R channel) & In-Order Store Merging (during INST_DRAIN)
        // Note: R channel only writes MSHRs in MSHR_R_WAIT, whereas INST_DRAIN only writes inst_mshr_id_q
        // (which is in MSHR_FILL_DONE), so the two MSHR indices are strictly disjoint.
        if ((state != UC_R_WAIT) && m_axi_rvalid && mshr_any_r_wait) begin
            if (mshr_state[m_axi_rid] == MSHR_R_WAIT) begin
                if (mshr_beat[m_axi_rid] == 1'b0)
                    mshr_data[m_axi_rid][63:0]   <= m_axi_rdata;
                else
                    mshr_data[m_axi_rid][127:64] <= m_axi_rdata;
            end
        end

        if (state == INST_DRAIN) begin
            if (sub_write[inst_mshr_id_q][inst_sub_idx_q] && !mshr_err[inst_mshr_id_q]) begin
                for (int b = 0; b < DATA_BYTES; b++) begin
                    if (sub_wstrb[inst_mshr_id_q][inst_sub_idx_q][b]) begin
                        if (sub_offset[inst_mshr_id_q][inst_sub_idx_q] == 1'b0)
                            mshr_data[inst_mshr_id_q][b*8 +: 8]      <= sub_wdata[inst_mshr_id_q][inst_sub_idx_q][b*8 +: 8];
                        else
                            mshr_data[inst_mshr_id_q][64 + b*8 +: 8] <= sub_wdata[inst_mshr_id_q][inst_sub_idx_q][b*8 +: 8];
                    end
                end
            end
        end

        // Uncacheable MMIO read data capture
        if (state == UC_R_WAIT && m_axi_rvalid) begin
            uc_rdata_q <= m_axi_rdata;
        end
    end

    // ------------------------------------------------------------------------
    // CPU / LSQ Response Output Multiplexer (100% Registered Flop Sources)
    // ------------------------------------------------------------------------
    always_comb begin
        cpu_resp_valid     = 1'b0;
        cpu_resp_is_store  = 1'b0;
        cpu_resp_tag       = '0;
        cpu_resp_data      = '0;
        cpu_resp_bus_fault = 1'b0;

        if (state == TAG_RESP) begin
            cpu_resp_valid     = 1'b1;
            cpu_resp_is_store  = req_write_en_reg;
            cpu_resp_tag       = req_id_reg;
            cpu_resp_data      = req_write_en_reg ? '0 : data_dout_q[hit_way_idx_q];
            cpu_resp_bus_fault = 1'b0;
        end else if (state == INST_DRAIN) begin
            cpu_resp_valid     = 1'b1;
            cpu_resp_is_store  = sub_write[inst_mshr_id_q][inst_sub_idx_q];
            cpu_resp_tag       = sub_tag[inst_mshr_id_q][inst_sub_idx_q];
            cpu_resp_bus_fault = mshr_err[inst_mshr_id_q];
            if (!sub_write[inst_mshr_id_q][inst_sub_idx_q] && !mshr_err[inst_mshr_id_q]) begin
                cpu_resp_data = (sub_offset[inst_mshr_id_q][inst_sub_idx_q] == 1'b0)
                                ? mshr_data[inst_mshr_id_q][63:0]
                                : mshr_data[inst_mshr_id_q][127:64];
            end
        end else if (state == UC_RESP) begin
            cpu_resp_valid     = 1'b1;
            cpu_resp_is_store  = req_write_en_reg;
            cpu_resp_tag       = req_id_reg;
            cpu_resp_data      = (!req_write_en_reg && !uc_err_q) ? uc_rdata_q : '0;
            cpu_resp_bus_fault = uc_err_q;
        end
    end

    assign perf_miss_pulse = perf_miss_pulse_q;

    // ------------------------------------------------------------------------
    // AXI4 Manager Channel Routing (MSHR 2-Beat Refills, VB 2-Beat WB, UC 1-Beat MMIO)
    // ------------------------------------------------------------------------
    wire [ADDR_WIDTH-1:0] uc_word_addr = {req_tag_reg, req_index_reg, req_offset_reg, {WORD_BITS{1'b0}}};
    wire                  uc_ar_active = (state == UC_AR_START);
    wire                  uc_aw_active = (state == UC_AW_START);

    // Read Address Channel (ar_busy_q and uc_ar_active are strictly mutually exclusive)
    assign m_axi_arid    = uc_ar_active ? '0 : ar_mshr_id_q;
    assign m_axi_araddr  = uc_ar_active ? uc_word_addr
                                        : {mshr_tag[ar_mshr_id_q], mshr_index[ar_mshr_id_q], {OFFSET_BITS{1'b0}}};
    assign m_axi_arvalid = ar_busy_q || uc_ar_active;
    assign m_axi_arlen   = uc_ar_active ? 8'd0 : 8'($unsigned(AXI_BEATS - 1));
    assign m_axi_arsize  = 3'($unsigned($clog2(DATA_BYTES)));
    assign m_axi_arburst = 2'b01; // INCR

    // Read Data Channel
    assign m_axi_rready  = (state == UC_R_WAIT) || mshr_any_r_wait;

    // Write Address / Data / Response Channels (VB and UC are mutually exclusive via !vb_busy)
    assign m_axi_awaddr  = uc_aw_active ? uc_word_addr : vb_addr;
    assign m_axi_awvalid = (vb_state == VB_AW_START) || uc_aw_active;
    assign m_axi_awlen   = uc_aw_active ? 8'd0 : 8'($unsigned(AXI_BEATS - 1));
    assign m_axi_awsize  = 3'($unsigned($clog2(DATA_BYTES)));
    assign m_axi_awburst = 2'b01; // INCR

    assign m_axi_wvalid  = (vb_state == VB_W_WAIT) || (state == UC_W_WAIT);
    assign m_axi_wdata   = (state == UC_W_WAIT) ? req_write_data_reg
                                                : ((vb_beat_count == 1'b0) ? vb_data[63:0] : vb_data[127:64]);
    assign m_axi_wstrb   = (state == UC_W_WAIT) ? req_write_strb_reg : {DATA_BYTES{1'b1}};
    assign m_axi_wlast   = (state == UC_W_WAIT) ||
                           ((vb_state == VB_W_WAIT) && (vb_beat_count == beat_t'(AXI_BEATS - 1)));

    assign m_axi_bready  = (vb_state == VB_B_WAIT) || (state == UC_B_WAIT);

endmodule
