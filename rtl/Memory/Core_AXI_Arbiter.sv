`timescale 1ns/1ps

// ============================================================================
// Core_AXI_Arbiter - Local 3-Master x 2-Slave AXI4 Arbiter inside RISCV_Core
// ============================================================================
// Splits the legacy monolithic AXI_Interconnect into a tile-local arbiter:
//   Masters (Fixed Read Priority: L1D > PTW > L1I):
//     - m_l1d (64-bit RW, 2-bit MSHR ARID/RID)
//     - m_ptw (32-bit RO, Sv32 Hardware Page Table Walker)
//     - m_l1i (32-bit RO, L1 Instruction Cache)
//   Slaves:
//     - m_mem_axi  (64-bit RW, PA[31] == 1'b1 : 0x8000_0000 - 0xFFFF_FFFF -> Private L2_Cache)
//     - m_mmio_axi (32-bit RW, PA[31] == 1'b0 : 0x0000_0000 - 0x7FFF_FFFF -> SoC_Peripherals / Uncore)
//
// Preserves exact AXI_Interconnect_core width-conversion semantics, 2-bit ARID/RID
// passthrough, and 0-bubble AR_IDLE -> SERVE_*_AR re-arbitration on r_finishing_now.
// ============================================================================
module Core_AXI_Arbiter (
    input  logic        clk,
    input  logic        reset,

    // Master: L1I (32-bit, Read-Only)
    input  logic [31:0] m_l1i_araddr,
    input  logic [7:0]  m_l1i_arlen,
    input  logic        m_l1i_arvalid,
    output logic        m_l1i_arready,
    output logic [31:0] m_l1i_rdata,
    output logic        m_l1i_rlast,
    output logic        m_l1i_rvalid,
    input  logic        m_l1i_rready,
    output logic [1:0]  m_l1i_rresp,

    // Master: PTW (32-bit, Read-Only)
    input  logic [31:0] m_ptw_araddr,
    input  logic [7:0]  m_ptw_arlen,
    input  logic        m_ptw_arvalid,
    output logic        m_ptw_arready,
    output logic [31:0] m_ptw_rdata,
    output logic        m_ptw_rlast,
    output logic        m_ptw_rvalid,
    input  logic        m_ptw_rready,
    output logic [1:0]  m_ptw_rresp,

    // Master: L1D (64-bit, Read/Write, 2-bit MSHR ARID/RID)
    input  logic [1:0]  m_l1d_arid,
    input  logic [31:0] m_l1d_araddr,
    input  logic [7:0]  m_l1d_arlen,
    input  logic        m_l1d_arvalid,
    output logic        m_l1d_arready,
    output logic [1:0]  m_l1d_rid,
    output logic [63:0] m_l1d_rdata,
    output logic        m_l1d_rlast,
    output logic        m_l1d_rvalid,
    input  logic        m_l1d_rready,
    output logic [1:0]  m_l1d_rresp,
    input  logic [31:0] m_l1d_awaddr,
    input  logic [7:0]  m_l1d_awlen,
    input  logic        m_l1d_awvalid,
    output logic        m_l1d_awready,
    input  logic [63:0] m_l1d_wdata,
    input  logic        m_l1d_wlast,
    input  logic        m_l1d_wvalid,
    output logic        m_l1d_wready,
    input  logic [7:0]  m_l1d_wstrb,
    output logic [1:0]  m_l1d_bresp,
    output logic        m_l1d_bvalid,
    input  logic        m_l1d_bready,

    // Downstream Slave 0: Private L2 Cache / Cacheable Main Memory (64-bit RW, PA[31]==1)
    output logic [1:0]  m_mem_arid,
    output logic [31:0] m_mem_araddr,
    output logic [7:0]  m_mem_arlen,
    output logic        m_mem_arvalid,
    input  logic        m_mem_arready,
    input  logic [1:0]  m_mem_rid,
    input  logic [63:0] m_mem_rdata,
    input  logic        m_mem_rlast,
    input  logic        m_mem_rvalid,
    output logic        m_mem_rready,
    input  logic [1:0]  m_mem_rresp,
    output logic [31:0] m_mem_awaddr,
    output logic [7:0]  m_mem_awlen,
    output logic        m_mem_awvalid,
    input  logic        m_mem_awready,
    output logic [63:0] m_mem_wdata,
    output logic        m_mem_wlast,
    output logic        m_mem_wvalid,
    input  logic        m_mem_wready,
    output logic [7:0]  m_mem_wstrb,
    input  logic [1:0]  m_mem_bresp,
    input  logic        m_mem_bvalid,
    output logic        m_mem_bready,

    // Downstream Slave 1: Uncacheable MMIO / BootROM / Peripherals (32-bit RW, PA[31]==0)
    output logic [31:0] m_mmio_araddr,
    output logic [7:0]  m_mmio_arlen,
    output logic        m_mmio_arvalid,
    input  logic        m_mmio_arready,
    input  logic [31:0] m_mmio_rdata,
    input  logic        m_mmio_rlast,
    input  logic        m_mmio_rvalid,
    output logic        m_mmio_rready,
    input  logic [1:0]  m_mmio_rresp,
    output logic [31:0] m_mmio_awaddr,
    output logic [7:0]  m_mmio_awlen,
    output logic        m_mmio_awvalid,
    input  logic        m_mmio_awready,
    output logic [31:0] m_mmio_wdata,
    output logic        m_mmio_wlast,
    output logic        m_mmio_wvalid,
    input  logic        m_mmio_wready,
    output logic [3:0]  m_mmio_wstrb,
    input  logic [1:0]  m_mmio_bresp,
    input  logic        m_mmio_bvalid,
    output logic        m_mmio_bready
);

    // ------------------------------------------------------------------------
    // 1. Read Address (AR) Arbiter (L1D > PTW > L1I) & Width Adapters
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        MASTER_L1D = 2'd0,
        MASTER_PTW = 2'd1,
        MASTER_L1I = 2'd2
    } r_owner_t;

    typedef enum logic [1:0] {
        AR_IDLE      = 2'd0,
        SERVE_L1D_AR = 2'd1,
        SERVE_PTW_AR = 2'd2,
        SERVE_L1I_AR = 2'd3
    } ar_state_t;

    ar_state_t   ar_state, ar_next_state;
    r_owner_t    r_owner;
    logic        r_to_mem_q;      // 1 = m_mem_axi (64b), 0 = m_mmio_axi (32b)
    logic        read_in_flight;
    logic        r_finishing_now;

    // 32->64 read packer state (L1D reading 32-bit m_mmio_axi)
    logic        r_pack_phase;
    logic [31:0] r_lo_buf;
    logic [1:0]  r_lo_resp;

    // 64->32 read unpacker state (L1I / PTW reading 64-bit m_mem_axi)
    logic        r_unpack_phase;
    logic        r_32_single_q;
    logic        r_word_sel_q;
    logic [1:0]  r_arid_q;

    logic [31:0] active_araddr;
    logic [7:0]  active_arlen_32;
    logic [7:0]  active_arlen_64;
    logic        ar_to_mem;
    logic        ar_slave_ready;

    always_comb begin
        case (ar_state)
            SERVE_L1D_AR: begin
                active_araddr   = m_l1d_araddr;
                active_arlen_32 = {m_l1d_arlen[6:0], 1'b1}; // 64b -> 2x 32b beats
                active_arlen_64 = m_l1d_arlen;              // 64b -> native 64b
            end
            SERVE_PTW_AR: begin
                active_araddr   = m_ptw_araddr;
                active_arlen_32 = m_ptw_arlen;              // 32b -> native 32b
                active_arlen_64 = {1'b0, m_ptw_arlen[7:1]}; // 32b -> 64b beats
            end
            SERVE_L1I_AR: begin
                active_araddr   = m_l1i_araddr;
                active_arlen_32 = m_l1i_arlen;              // 32b -> native 32b
                active_arlen_64 = {1'b0, m_l1i_arlen[7:1]}; // 32b -> 64b beats
            end
            default: begin
                active_araddr   = 32'h0;
                active_arlen_32 = 8'd0;
                active_arlen_64 = 8'd0;
            end
        endcase
    end

    assign ar_to_mem     = active_araddr[31];
    assign m_mem_arid    = (ar_state == SERVE_L1D_AR) ? m_l1d_arid : 2'd0;
    assign m_mem_araddr  = active_araddr;
    assign m_mem_arlen   = active_arlen_64;
    assign m_mmio_araddr = active_araddr;
    assign m_mmio_arlen  = active_arlen_32;

    always_comb begin
        ar_next_state  = ar_state;
        m_l1i_arready  = 1'b0;
        m_ptw_arready  = 1'b0;
        m_l1d_arready  = 1'b0;
        m_mem_arvalid  = 1'b0;
        m_mmio_arvalid = 1'b0;
        ar_slave_ready = 1'b0;

        case (ar_state)
            AR_IDLE: begin
                if (!read_in_flight || r_finishing_now) begin
                    if (m_l1d_arvalid) begin
                        ar_next_state = SERVE_L1D_AR;
                    end else if (m_ptw_arvalid) begin
                        ar_next_state = SERVE_PTW_AR;
                    end else if (m_l1i_arvalid) begin
                        ar_next_state = SERVE_L1I_AR;
                    end
                end
            end

            SERVE_L1D_AR, SERVE_PTW_AR, SERVE_L1I_AR: begin
                if (ar_to_mem) begin
                    m_mem_arvalid  = 1'b1;
                    ar_slave_ready = m_mem_arready;
                end else begin
                    m_mmio_arvalid = 1'b1;
                    ar_slave_ready = m_mmio_arready;
                end

                if (ar_slave_ready) begin
                    if (ar_state == SERVE_L1D_AR)      m_l1d_arready = 1'b1;
                    else if (ar_state == SERVE_PTW_AR) m_ptw_arready = 1'b1;
                    else                               m_l1i_arready = 1'b1;
                    ar_next_state = AR_IDLE;
                end
            end

            default: ar_next_state = AR_IDLE;
        endcase
    end

    // Unpacked 32-bit view of 64-bit m_mem_axi for 32-bit masters (PTW / L1I)
    wire        r_m32_word_hi   = r_32_single_q ? r_word_sel_q : r_unpack_phase;
    wire [31:0] mainmem_rdata32 = r_m32_word_hi ? m_mem_rdata[63:32] : m_mem_rdata[31:0];
    wire        mainmem_rlast32 = r_32_single_q ? m_mem_rlast : (m_mem_rlast && r_unpack_phase);

    // Master R-Channel Outputs
    assign m_l1d_rid    = r_to_mem_q ? m_mem_rid : r_arid_q;
    assign m_l1d_rdata  = r_to_mem_q ? m_mem_rdata : {m_mmio_rdata, r_lo_buf};
    assign m_l1d_rlast  = r_to_mem_q ? m_mem_rlast : (m_mmio_rlast && r_pack_phase);
    assign m_l1d_rresp  = r_to_mem_q ? m_mem_rresp
                                     : ((r_lo_resp != 2'b00) ? r_lo_resp : m_mmio_rresp);
    assign m_l1d_rvalid = read_in_flight && (r_owner == MASTER_L1D) &&
                          (r_to_mem_q ? m_mem_rvalid : (m_mmio_rvalid && r_pack_phase));

    wire [31:0] m32_rdata  = r_to_mem_q ? mainmem_rdata32 : m_mmio_rdata;
    wire        m32_rlast  = r_to_mem_q ? mainmem_rlast32 : m_mmio_rlast;
    wire [1:0]  m32_rresp  = r_to_mem_q ? m_mem_rresp     : m_mmio_rresp;
    wire        m32_rvalid = r_to_mem_q ? m_mem_rvalid    : m_mmio_rvalid;

    assign m_ptw_rdata  = m32_rdata;
    assign m_ptw_rlast  = m32_rlast;
    assign m_ptw_rresp  = m32_rresp;
    assign m_ptw_rvalid = read_in_flight && (r_owner == MASTER_PTW) && m32_rvalid;

    assign m_l1i_rdata  = m32_rdata;
    assign m_l1i_rlast  = m32_rlast;
    assign m_l1i_rresp  = m32_rresp;
    assign m_l1i_rvalid = read_in_flight && (r_owner == MASTER_L1I) && m32_rvalid;

    // Slave RREADY Generation
    wire m32_rready = (r_owner == MASTER_PTW) ? m_ptw_rready : m_l1i_rready;
    wire active_rready_32 = (r_owner == MASTER_L1D)
                            ? (r_pack_phase ? m_l1d_rready : 1'b1)
                            : m32_rready;

    assign m_mmio_rready = read_in_flight && !r_to_mem_q && active_rready_32;
    assign m_mem_rready  = read_in_flight &&  r_to_mem_q && (
        (r_owner == MASTER_L1D) ? m_l1d_rready :
        r_32_single_q           ? m32_rready :
                                  (r_unpack_phase && m32_rready)
    );

    // Zero-bubble AR re-arbitration trigger
    assign r_finishing_now = read_in_flight && (
        r_to_mem_q ? (
            m_mem_rvalid && m_mem_rready && m_mem_rlast
        ) : (
            m_mmio_rvalid && m_mmio_rready && m_mmio_rlast &&
            ((r_owner != MASTER_L1D) || r_pack_phase)
        )
    );

    // ------------------------------------------------------------------------
    // 2. Write Channels (AW, W, B): 64b Passthrough to L2, 64->32 to MMIO
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] { W_IDLE, W_DATA, W_RESP } w_state_t;
    w_state_t w_state;
    logic     w_to_mem_q;
    logic     w_unpack_phase;

    wire aw_to_mem = m_l1d_awaddr[31];

    assign m_mem_awaddr  = m_l1d_awaddr;
    assign m_mem_awlen   = m_l1d_awlen;
    assign m_mmio_awaddr = m_l1d_awaddr;
    assign m_mmio_awlen  = {m_l1d_awlen[6:0], 1'b1};

    always_comb begin
        m_l1d_awready  = 1'b0;
        m_mem_awvalid  = 1'b0;
        m_mmio_awvalid = 1'b0;

        if ((w_state == W_IDLE) && m_l1d_awvalid) begin
            if (aw_to_mem) begin
                m_mem_awvalid = 1'b1;
                m_l1d_awready = m_mem_awready;
            end else begin
                m_mmio_awvalid = 1'b1;
                m_l1d_awready  = m_mmio_awready;
            end
        end
    end

    assign m_mem_wdata  = m_l1d_wdata;
    assign m_mem_wstrb  = m_l1d_wstrb;
    assign m_mem_wlast  = m_l1d_wlast;

    assign m_mmio_wdata = w_unpack_phase ? m_l1d_wdata[63:32] : m_l1d_wdata[31:0];
    assign m_mmio_wstrb = w_unpack_phase ? m_l1d_wstrb[7:4]   : m_l1d_wstrb[3:0];
    assign m_mmio_wlast = m_l1d_wlast && w_unpack_phase;

    logic w_slave_ready;
    always_comb begin
        m_mem_wvalid  = 1'b0;
        m_mmio_wvalid = 1'b0;
        w_slave_ready = 1'b0;

        if ((w_state == W_DATA) && m_l1d_wvalid) begin
            if (w_to_mem_q) begin
                m_mem_wvalid  = 1'b1;
                w_slave_ready = m_mem_wready;
            end else begin
                m_mmio_wvalid = 1'b1;
                w_slave_ready = m_mmio_wready;
            end
        end
    end

    assign m_l1d_wready = (w_state == W_DATA) && w_slave_ready &&
                          (w_to_mem_q ? 1'b1 : w_unpack_phase);

    always_comb begin
        m_l1d_bvalid  = 1'b0;
        m_l1d_bresp   = 2'b00;
        m_mem_bready  = 1'b0;
        m_mmio_bready = 1'b0;

        if (w_state == W_RESP) begin
            if (w_to_mem_q) begin
                m_l1d_bvalid = m_mem_bvalid;
                m_l1d_bresp  = m_mem_bresp;
                m_mem_bready = m_l1d_bready;
            end else begin
                m_l1d_bvalid  = m_mmio_bvalid;
                m_l1d_bresp   = m_mmio_bresp;
                m_mmio_bready = m_l1d_bready;
            end
        end
    end

    // ------------------------------------------------------------------------
    // 3. Sequential State Tracking (Synchronous Active-High Reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            ar_state       <= AR_IDLE;
            read_in_flight <= 1'b0;
            r_owner        <= MASTER_L1D;
            r_to_mem_q     <= 1'b1;
            r_pack_phase   <= 1'b0;
            r_lo_buf       <= 32'h0;
            r_lo_resp      <= 2'b00;
            r_unpack_phase <= 1'b0;
            r_32_single_q  <= 1'b0;
            r_word_sel_q   <= 1'b0;
            r_arid_q       <= 2'd0;

            w_state        <= W_IDLE;
            w_to_mem_q     <= 1'b1;
            w_unpack_phase <= 1'b0;
        end else begin
            ar_state <= ar_next_state;

            if (ar_state == SERVE_L1D_AR && m_l1d_arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_L1D;
                r_to_mem_q     <= ar_to_mem;
                r_arid_q       <= m_l1d_arid;
                r_pack_phase   <= 1'b0;
                r_lo_resp      <= 2'b00;
                r_unpack_phase <= 1'b0;
                r_32_single_q  <= 1'b0;
                r_word_sel_q   <= 1'b0;
            end else if (ar_state == SERVE_PTW_AR && m_ptw_arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_PTW;
                r_to_mem_q     <= ar_to_mem;
                r_pack_phase   <= 1'b0;
                r_lo_resp      <= 2'b00;
                r_unpack_phase <= 1'b0;
                r_32_single_q  <= (m_ptw_arlen == 8'd0);
                r_word_sel_q   <= m_ptw_araddr[2];
            end else if (ar_state == SERVE_L1I_AR && m_l1i_arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_L1I;
                r_to_mem_q     <= ar_to_mem;
                r_pack_phase   <= 1'b0;
                r_lo_resp      <= 2'b00;
                r_unpack_phase <= 1'b0;
                r_32_single_q  <= (m_l1i_arlen == 8'd0);
                r_word_sel_q   <= m_l1i_araddr[2];
            end

            if (read_in_flight) begin
                if (r_to_mem_q) begin
                    if (r_owner == MASTER_L1D) begin
                        if (m_mem_rvalid && m_l1d_rready && m_mem_rlast) begin
                            read_in_flight <= 1'b0;
                        end
                    end else begin
                        if (m_mem_rvalid && m32_rready) begin
                            if (r_32_single_q) begin
                                if (m_mem_rlast) begin
                                    read_in_flight <= 1'b0;
                                end
                            end else if (!r_unpack_phase) begin
                                r_unpack_phase <= 1'b1;
                            end else begin
                                r_unpack_phase <= 1'b0;
                                if (m_mem_rlast) begin
                                    read_in_flight <= 1'b0;
                                end
                            end
                        end
                    end
                end else if (m_mmio_rvalid && m_mmio_rready) begin
                    if (r_owner == MASTER_L1D) begin
                        if (!r_pack_phase) begin
                            r_lo_buf     <= m_mmio_rdata;
                            r_lo_resp    <= m_mmio_rresp;
                            r_pack_phase <= 1'b1;
                        end else begin
                            r_pack_phase <= 1'b0;
                            if (m_mmio_rlast) begin
                                read_in_flight <= 1'b0;
                            end
                        end
                    end else begin
                        if (m_mmio_rlast) begin
                            read_in_flight <= 1'b0;
                        end
                    end
                end
            end

            case (w_state)
                W_IDLE: begin
                    if (m_l1d_awvalid && m_l1d_awready) begin
                        w_to_mem_q     <= aw_to_mem;
                        w_unpack_phase <= 1'b0;
                        w_state        <= W_DATA;
                    end
                end

                W_DATA: begin
                    if (m_l1d_wvalid && w_slave_ready) begin
                        if (w_to_mem_q) begin
                            if (m_l1d_wlast) begin
                                w_state <= W_RESP;
                            end
                        end else begin
                            w_unpack_phase <= ~w_unpack_phase;
                            if (m_l1d_wlast && w_unpack_phase) begin
                                w_state <= W_RESP;
                            end
                        end
                    end
                end

                W_RESP: begin
                    if (m_l1d_bvalid && m_l1d_bready) begin
                        w_state <= W_IDLE;
                    end
                end

                default: w_state <= W_IDLE;
            endcase
        end
    end

endmodule
