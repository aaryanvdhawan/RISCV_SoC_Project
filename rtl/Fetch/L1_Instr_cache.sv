`timescale 1ns/1ps
// ============================================================================
// L1I_Cache (L1_Instr_cache.sv) — 4 KB, 2-Way, 128-Bit (4-Wide) VIPT L1 I-Cache
// ============================================================================
// Phase 4A Upgrade:
//   - Capacity: 4 KB (2 ways x 128 sets x 16 B cache lines = 2 KB/way <= 4 KB
//     page size, preserving Zero-Synonym VIPT with virtual index pc[10:4] and
//     21-bit physical tag {cpu_pa_ppn[19:0], cpu_pc[11]}).
//   - Data Arrays: 4x `sram_sp_64x128_wm` (2 ways x 2 64-bit banks), returning
//     a full 128-bit (4 x 32-bit instruction) aligned fetch line (`cpu_fetch_line`)
//     in 0 stall cycles on hit via lookahead SRAM + tag/valid shadow registers.
//   - Backward Compatibility: Retains `cpu_instr_out` (word selected by pc[3:2])
//     so single-issue consumers continue to work unchanged.
// ============================================================================

module L1I_Cache (
    input  logic         clk,
    input  logic         reset,

    // --- CPU Interface (Zero-Synonym VIPT: virtual index pc[10:4], physical PPN tag) ---
    input  logic [31:0]  cpu_pc,
    input  logic [31:0]  cpu_next_pc,     // Lookahead PC for synchronous SRAM & tag read (0-cycle hit)
    input  logic [19:0]  cpu_pa_ppn,      // Physical Page Number from I-TLB (PA[31:12])
    input  logic         cpu_tlb_hit,     // 1 when I-TLB translation is valid (including Bare mode)
    input  logic         cpu_page_fault,  // 1 on I-TLB/PTW page or access fault (suppresses miss, clears stall)
    input  logic         cpu_req_valid,
    input  logic         cache_inv_all,   // Synchronous full cache invalidation strobe (FENCE.I)
    output logic [127:0] cpu_fetch_line,  // Full 128-bit (4-word) aligned cache line {word3..word0}
    output logic [31:0]  cpu_instr_out,   // Word selected by cpu_pc[3:2] (backward-compatible 32-bit output)
    output logic         cpu_stall,
    output logic         cpu_bus_fault,   // 1-cycle pulse on AXI refill error (rresp != OKAY); suppresses allocation
    output logic         perf_miss_pulse, // 1-cycle pulse when an instruction cache miss starts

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
    localparam int SETS = 128; // 128 sets x 16 B = 2 KB per way (<= 4 KB page -> Zero-Synonym VIPT)
    localparam int WAYS = 2;   // 2 ways x 2 KB = 4 KB total L1I

    // --- Address Slicing (VIPT: Virtual Index [10:4] subset of 4KB page offset, Physical Tag [31:11]) ---
    wire [6:0]  index      = cpu_pc[10:4];
    wire [20:0] tag        = {cpu_pa_ppn, cpu_pc[11]};
    wire [6:0]  next_index = cpu_next_pc[10:4];

    // --- Tag & Valid Storage (Flip-Flops) ---
    // Bulk tag array is intentionally unreset (gated by valid bits) to minimize reset tree fanout.
    logic        valid [0:WAYS-1][0:SETS-1];
    logic [20:0] tags  [0:WAYS-1][0:SETS-1];

    // Lookahead pre-read tag/valid shadow registers (removes 128:1 tag mux from COMPARE critical path)
    logic        way_valid_q [0:WAYS-1];
    logic [20:0] way_tag_q   [0:WAYS-1];

    // --- Internal State ---
    typedef enum logic [1:0] {
        COMPARE,
        AXI_AR_REQ,
        AXI_R_WAIT,
        ALLOCATE
    } state_t;
    state_t state;

    logic [1:0]  beat_count;
    logic        target_way;   // Toggle replacement way pointer
    logic [20:0] miss_tag;
    logic [6:0]  miss_index;
    logic        refill_err_q; // Latched non-OKAY AXI RRESP across 4-beat refill

    // Unused tie-off for upper VA bits (translated via cpu_pa_ppn) & sub-line lookahead bits
    logic _unused_l1i;
    assign _unused_l1i = &{1'b0, cpu_pc[31:12], cpu_pc[1:0], cpu_next_pc[31:11], cpu_next_pc[3:0]};

    // --- Hit/Miss Logic (compares physical tag against registered lookahead set tags) ---
    wire tlb_ready = cpu_tlb_hit && !cpu_page_fault;
    logic [WAYS-1:0] hit_ways;
    assign hit_ways[0] = way_valid_q[0] && (way_tag_q[0] == tag);
    assign hit_ways[1] = way_valid_q[1] && (way_tag_q[1] == tag);

    wire cache_hit  = (hit_ways != 2'b00) && cpu_req_valid && tlb_ready;
    wire cache_miss = (hit_ways == 2'b00) && cpu_req_valid && tlb_ready;

    // --- Synchronous Dual-Bank SRAM Data Arrays (2 Ways x 2 Banks x 128 x 64b = 4 KB) ---
    // Bank 0 (lo): words [1:0] = line[63:0]; Bank 1 (hi): words [3:2] = line[127:64]
    logic        sram_lo_cs_n  [0:WAYS-1];
    logic        sram_lo_we_n  [0:WAYS-1];
    logic [7:0]  sram_lo_wmask [0:WAYS-1];
    logic [6:0]  sram_lo_addr  [0:WAYS-1];
    logic [63:0] sram_lo_din   [0:WAYS-1];
    logic [63:0] sram_lo_dout  [0:WAYS-1];

    logic        sram_hi_cs_n  [0:WAYS-1];
    logic        sram_hi_we_n  [0:WAYS-1];
    logic [7:0]  sram_hi_wmask [0:WAYS-1];
    logic [6:0]  sram_hi_addr  [0:WAYS-1];
    logic [63:0] sram_hi_din   [0:WAYS-1];
    logic [63:0] sram_hi_dout  [0:WAYS-1];

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            sram_lo_cs_n[w]  = 1'b1;
            sram_lo_we_n[w]  = 1'b1;
            sram_lo_wmask[w] = 8'h00;
            sram_lo_addr[w]  = next_index;
            sram_lo_din[w]   = {m_axi_rdata, m_axi_rdata};

            sram_hi_cs_n[w]  = 1'b1;
            sram_hi_we_n[w]  = 1'b1;
            sram_hi_wmask[w] = 8'h00;
            sram_hi_addr[w]  = next_index;
            sram_hi_din[w]   = {m_axi_rdata, m_axi_rdata};
        end

        case (state)
            COMPARE, ALLOCATE: begin
                // Lookahead synchronous 128-bit read for next cycle's cpu_pc (0-cycle hit latency)
                for (int w = 0; w < WAYS; w++) begin
                    sram_lo_cs_n[w] = 1'b0;
                    sram_lo_we_n[w] = 1'b1;
                    sram_lo_addr[w] = next_index;

                    sram_hi_cs_n[w] = 1'b0;
                    sram_hi_we_n[w] = 1'b1;
                    sram_hi_addr[w] = next_index;
                end
            end

            AXI_R_WAIT: begin
                // Direct AXI-to-SRAM refill write using per-byte write masks
                if (m_axi_rvalid) begin
                    if (!beat_count[1]) begin
                        // Beats 0 & 1 -> Bank 0 (words 0 & 1)
                        sram_lo_cs_n[target_way]  = 1'b0;
                        sram_lo_we_n[target_way]  = 1'b0;
                        sram_lo_wmask[target_way] = beat_count[0] ? 8'hF0 : 8'h0F;
                        sram_lo_addr[target_way]  = miss_index;
                    end else begin
                        // Beats 2 & 3 -> Bank 1 (words 2 & 3)
                        sram_hi_cs_n[target_way]  = 1'b0;
                        sram_hi_we_n[target_way]  = 1'b0;
                        sram_hi_wmask[target_way] = beat_count[0] ? 8'hF0 : 8'h0F;
                        sram_hi_addr[target_way]  = miss_index;
                    end
                end
            end

            default: ;
        endcase
    end

    genvar g_w;
    generate
        for (g_w = 0; g_w < WAYS; g_w++) begin : gen_way
            sram_sp_64x128_wm u_data_sram_lo (
                .clk   (clk),
                .cs_n  (sram_lo_cs_n[g_w]),
                .we_n  (sram_lo_we_n[g_w]),
                .wmask (sram_lo_wmask[g_w]),
                .addr  (sram_lo_addr[g_w]),
                .din   (sram_lo_din[g_w]),
                .dout  (sram_lo_dout[g_w])
            );

            sram_sp_64x128_wm u_data_sram_hi (
                .clk   (clk),
                .cs_n  (sram_hi_cs_n[g_w]),
                .we_n  (sram_hi_we_n[g_w]),
                .wmask (sram_hi_wmask[g_w]),
                .addr  (sram_hi_addr[g_w]),
                .din   (sram_hi_din[g_w]),
                .dout  (sram_hi_dout[g_w])
            );
        end
    endgenerate

    // --- Output Data Path (128-bit Fetch Line + 32-bit Selected Word) ---
    always_comb begin
        if (cpu_bus_fault || cpu_page_fault || !cpu_tlb_hit || !cpu_req_valid || state != COMPARE) begin
            cpu_fetch_line = 128'b0;
        end else begin
            case (1'b1)
                hit_ways[0]: cpu_fetch_line = {sram_hi_dout[0], sram_lo_dout[0]};
                hit_ways[1]: cpu_fetch_line = {sram_hi_dout[1], sram_lo_dout[1]};
                default:     cpu_fetch_line = 128'b0;
            endcase
        end
    end

    always_comb begin
        case (cpu_pc[3:2])
            2'b00:   cpu_instr_out = cpu_fetch_line[31:0];
            2'b01:   cpu_instr_out = cpu_fetch_line[63:32];
            2'b10:   cpu_instr_out = cpu_fetch_line[95:64];
            2'b11:   cpu_instr_out = cpu_fetch_line[127:96];
            default: cpu_instr_out = 32'b0;
        endcase
    end

    // Bus fault pulse on ALLOCATE when refill encountered non-OKAY RRESP; releases stall for 1 cycle
    assign cpu_bus_fault   = (state == ALLOCATE) && refill_err_q;
    assign cpu_stall       = cpu_req_valid && !cpu_page_fault && (!cache_hit || state != COMPARE) && !cpu_bus_fault;
    assign perf_miss_pulse = (state == COMPARE) && cache_miss && !cache_inv_all;

    // --- Control & Valid FSM (Minimal Synchronous Reset Fanout) ---
    always_ff @(posedge clk) begin
        if (reset) begin
            state        <= COMPARE;
            beat_count   <= 2'b00;
            target_way   <= 1'b0;
            refill_err_q <= 1'b0;

            for (int w = 0; w < WAYS; w++) begin
                way_valid_q[w] <= 1'b0;
                for (int i = 0; i < SETS; i++) begin
                    valid[w][i] <= 1'b0;
                end
            end
        end else begin
            // Lookahead valid shadow tracks cpu_next_pc in COMPARE and ALLOCATE
            if (cache_inv_all) begin
                for (int w = 0; w < WAYS; w++) begin
                    way_valid_q[w] <= 1'b0;
                    for (int i = 0; i < SETS; i++) begin
                        valid[w][i] <= 1'b0;
                    end
                end
            end else if (state == COMPARE || state == ALLOCATE) begin
                for (int w = 0; w < WAYS; w++) begin
                    if (state == ALLOCATE && (w[0] == target_way) && (next_index == miss_index)) begin
                        way_valid_q[w] <= !refill_err_q;
                    end else begin
                        way_valid_q[w] <= valid[w][next_index];
                    end
                end
            end

            case (state)
                COMPARE: begin
                    if (!cache_inv_all && cache_miss) begin
                        state <= AXI_AR_REQ;
                    end
                end

                AXI_AR_REQ: begin
                    if (m_axi_arready) begin
                        state        <= AXI_R_WAIT;
                        beat_count   <= 2'b00;
                        refill_err_q <= 1'b0;
                    end
                end

                AXI_R_WAIT: begin
                    if (m_axi_rvalid) begin
                        if (m_axi_rresp != 2'b00) begin
                            refill_err_q <= 1'b1;
                        end
                        beat_count <= beat_count + 2'd1;
                        if (m_axi_rlast) begin
                            state <= ALLOCATE;
                        end
                    end
                end

                ALLOCATE: begin
                    if (!refill_err_q && !cache_inv_all) begin
                        valid[target_way][miss_index] <= 1'b1;
                        target_way                    <= ~target_way;
                    end else if (refill_err_q) begin
                        // Invalidate victim way since AXI_R_WAIT overwrote its SRAM beats
                        valid[target_way][miss_index] <= 1'b0;
                    end
                    refill_err_q <= 1'b0;
                    state        <= COMPARE;
                end

                default: state <= COMPARE;
            endcase
        end
    end

    // --- Unreset Datapath/Tag Storage (Gated by Valid Bits & FSM State) ---
    always_ff @(posedge clk) begin
        if (state == COMPARE || state == ALLOCATE) begin
            for (int w = 0; w < WAYS; w++) begin
                if (state == ALLOCATE && !refill_err_q && !cache_inv_all && (w[0] == target_way) && (next_index == miss_index)) begin
                    way_tag_q[w] <= miss_tag;
                end else begin
                    way_tag_q[w] <= tags[w][next_index];
                end
            end
        end

        if (state == COMPARE && !cache_inv_all && cache_miss) begin
            miss_tag   <= tag;
            miss_index <= index;
        end else if (state == ALLOCATE && !refill_err_q && !cache_inv_all) begin
            tags[target_way][miss_index] <= miss_tag;
        end
    end

    // --- Continuous AXI Assignments ---
    assign m_axi_araddr  = {miss_tag, miss_index, 4'b0000};
    assign m_axi_arlen   = 8'd3;   // 4 beats total (Length is N-1)
    assign m_axi_arsize  = 3'b010; // 4 Bytes (32 bits) per beat
    assign m_axi_arburst = 2'b01;  // INCR burst

    assign m_axi_arvalid = (state == AXI_AR_REQ);
    assign m_axi_rready  = (state == AXI_R_WAIT);

endmodule
