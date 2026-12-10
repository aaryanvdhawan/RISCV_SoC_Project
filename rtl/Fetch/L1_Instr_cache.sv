`timescale 1ns/1ps
module L1I_Cache (
    input  logic         clk,
    input  logic         reset,

    // --- CPU Interface (Zero-Synonym VIPT: virtual index, physical PPN tag) ---
    input  logic [31:0]  cpu_pc,
    input  logic [31:0]  cpu_next_pc,     // Lookahead PC for synchronous SRAM & tag read (0-cycle hit)
    input  logic [19:0]  cpu_pa_ppn,      // Physical Page Number from I-TLB (PA[31:12])
    input  logic         cpu_tlb_hit,     // 1 when I-TLB translation is valid (including Bare mode)
    input  logic         cpu_page_fault,  // 1 on I-TLB/PTW page or access fault (suppresses miss, clears stall)
    input  logic         cpu_req_valid,
    input  logic         cache_inv_all,   // Synchronous full cache invalidation strobe (FENCE.I)
    output logic [31:0]  cpu_instr_out,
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
    localparam SETS = 32;
    localparam WAYS = 2;

    // --- Address Slicing (VIPT: Virtual Index [8:4] subset of 4KB page offset, Physical Tag [31:9]) ---
    wire [4:0]  index      = cpu_pc[8:4];
    wire [22:0] tag        = {cpu_pa_ppn, cpu_pc[11:9]};
    wire [4:0]  next_index = cpu_next_pc[8:4];
    wire [6:0]  next_addr  = {cpu_next_pc[8:4], cpu_next_pc[3:2]};

    // --- Tag & Valid Storage (Flip-Flops) ---
    // Bulk tag array is intentionally unreset (gated by valid bits) to minimize reset tree fanout.
    logic        valid [0:WAYS-1][0:SETS-1];
    logic [22:0] tags  [0:WAYS-1][0:SETS-1];

    // Lookahead pre-read tag/valid shadow registers (removes 32:1 tag mux from COMPARE critical path)
    logic        way_valid_q [0:WAYS-1];
    logic [22:0] way_tag_q   [0:WAYS-1];

    // --- Internal State ---
    typedef enum logic [1:0] {
        COMPARE,
        AXI_AR_REQ,
        AXI_R_WAIT,
        ALLOCATE
    } state_t;
    state_t state;

    logic [1:0]  beat_count;
    logic        target_way; // Toggle replacement way pointer
    logic [22:0] miss_tag;
    logic [4:0]  miss_index;
    logic        refill_err_q; // Latched non-OKAY AXI RRESP across 4-beat refill

    // Unused tie-off for upper VA bits (translated via cpu_pa_ppn) & sub-word offsets
    logic _unused_l1i;
    assign _unused_l1i = &{1'b0, cpu_pc[31:12], cpu_pc[3:0], cpu_next_pc[31:9], cpu_next_pc[1:0]};

    // --- Hit/Miss Logic (compares physical tag against registered lookahead set tags) ---
    wire tlb_ready = cpu_tlb_hit && !cpu_page_fault;
    logic [WAYS-1:0] hit_ways;
    assign hit_ways[0] = way_valid_q[0] && (way_tag_q[0] == tag);
    assign hit_ways[1] = way_valid_q[1] && (way_tag_q[1] == tag);

    wire cache_hit  = (hit_ways != 2'b00) && cpu_req_valid && tlb_ready;
    wire cache_miss = (hit_ways == 2'b00) && cpu_req_valid && tlb_ready;

    // --- Synchronous SRAM Data Arrays (2 Ways x 128 x 32b = 1 KB) ---
    logic        sram_cs_n [0:WAYS-1];
    logic        sram_we_n [0:WAYS-1];
    logic [6:0]  sram_addr [0:WAYS-1];
    logic [31:0] sram_din  [0:WAYS-1];
    logic [31:0] sram_dout [0:WAYS-1];

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            sram_cs_n[w] = 1'b1;
            sram_we_n[w] = 1'b1;
            sram_addr[w] = next_addr;
            sram_din[w]  = m_axi_rdata;
        end

        case (state)
            COMPARE, ALLOCATE: begin
                // Lookahead synchronous read for next cycle's cpu_pc (0-cycle hit latency)
                for (int w = 0; w < WAYS; w++) begin
                    sram_cs_n[w] = 1'b0;
                    sram_we_n[w] = 1'b1;
                    sram_addr[w] = next_addr;
                end
            end

            AXI_R_WAIT: begin
                // Direct AXI-to-SRAM refill write (eliminates 128-bit line_buffer)
                if (m_axi_rvalid) begin
                    sram_cs_n[target_way] = 1'b0;
                    sram_we_n[target_way] = 1'b0;
                    sram_addr[target_way] = {miss_index, beat_count};
                    sram_din[target_way]  = m_axi_rdata;
                end
            end

            default: ;
        endcase
    end

    genvar g_w;
    generate
        for (g_w = 0; g_w < WAYS; g_w++) begin : gen_way
            sram_sp_32x128 u_data_sram (
                .clk  (clk),
                .cs_n (sram_cs_n[g_w]),
                .we_n (sram_we_n[g_w]),
                .addr (sram_addr[g_w]),
                .din  (sram_din[g_w]),
                .dout (sram_dout[g_w])
            );
        end
    endgenerate

    // --- Output Data Path ---
    always_comb begin
        if (cpu_bus_fault || cpu_page_fault || !cpu_tlb_hit) begin
            cpu_instr_out = 32'b0;
        end else begin
            case (1'b1)
                hit_ways[0]: cpu_instr_out = sram_dout[0];
                hit_ways[1]: cpu_instr_out = sram_dout[1];
                default:     cpu_instr_out = 32'b0;
            endcase
        end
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
