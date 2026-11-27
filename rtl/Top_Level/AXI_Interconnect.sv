`timescale 1ns/1ps
module AXI_Interconnect (
    input logic clk,
    input logic reset,
    
    // CPU Masters
    axi4_if.slave m_l1i,
    axi4_if.slave m_l1d,
    
    // Memory Slaves
    axi4_if.master s_bootrom,
    axi4_if.master s_mainmem
);

    // --- 1. Address Decoder & Outstanding Transaction Tracker ---
    logic target_bootrom, target_mainmem;
    logic [31:0] active_araddr;
    
    // Track who currently owns the Read Data path
    typedef enum logic { MASTER_L1D = 1'b0, MASTER_L1I = 1'b1 } r_owner_t;
    r_owner_t r_owner;
    logic read_in_flight; // Locks the AR channel until R channel finishes

    // 64-bit <-> 32-bit width-conversion phase/buffer registers for L1D
    logic        r_pack_phase;   // 0: capturing lower 32b [31:0], 1: forwarding {upper, lower} to L1D
    logic [31:0] r_lo_buf;       // Holds lower 32-bit word of 64-bit L1D read beat
    logic [1:0]  r_lo_resp;      // Holds lower 32-bit beat response
    logic        w_unpack_phase; // 0: sending lower 32b [31:0], 1: sending upper 32b [63:32] to MainMem

    // Active R-channel signals (declared before always_ff for strict IEEE-1800 slang)
    logic [31:0] active_rdata;
    logic        active_rvalid;
    logic        active_rlast;
    logic [1:0]  active_rresp;
    logic        active_rready;

    assign target_bootrom = (active_araddr[31:28] == 4'h0);
    assign target_mainmem = (active_araddr[31:28] == 4'h8);

    // --- 2. Read Address (AR) Arbiter (Updated with Lockout) ---
    typedef enum logic [1:0] { IDLE, SERVE_L1D_AR, SERVE_L1I_AR } ar_state_t;
    ar_state_t ar_state, ar_next_state;

    always_comb begin
        ar_next_state = ar_state;
        m_l1i.arready = 1'b0; m_l1d.arready = 1'b0;
        s_bootrom.arvalid = 1'b0; s_mainmem.arvalid = 1'b0;
        active_araddr = 32'h0;

        case (ar_state)
            IDLE: begin
                // Strict Priority: L1D wins. ONLY grant if no read is currently in flight.
                if (m_l1d.arvalid && !read_in_flight) begin
                    ar_next_state = SERVE_L1D_AR;
                end else if (m_l1i.arvalid && !read_in_flight) begin
                    ar_next_state = SERVE_L1I_AR;
                end
            end

            SERVE_L1D_AR: begin
                active_araddr = m_l1d.araddr;
                if (target_bootrom) s_bootrom.arvalid = 1'b1;
                else if (target_mainmem) s_mainmem.arvalid = 1'b1;

                if ((target_bootrom && s_bootrom.arready) || (target_mainmem && s_mainmem.arready)) begin
                    m_l1d.arready = 1'b1;
                    ar_next_state = IDLE; 
                end
            end

            SERVE_L1I_AR: begin
                active_araddr = m_l1i.araddr;
                if (target_bootrom) s_bootrom.arvalid = 1'b1;
                else if (target_mainmem) s_mainmem.arvalid = 1'b1;

                if ((target_bootrom && s_bootrom.arready) || (target_mainmem && s_mainmem.arready)) begin
                    m_l1i.arready = 1'b1;
                    ar_next_state = IDLE;
                end
            end

            default: ar_next_state = IDLE;
        endcase
    end

    // --- AR / R Channel State Tracking ---
    always_ff @(posedge clk) begin
        if (reset) begin
            ar_state       <= IDLE;
            read_in_flight <= 1'b0;
            r_owner        <= MASTER_L1D;
            r_pack_phase   <= 1'b0;
            r_lo_buf       <= 32'h0;
            r_lo_resp      <= 2'b00;
            w_unpack_phase <= 1'b0;
        end else begin
            ar_state <= ar_next_state;
            
            // Set the lock when AR is successfully negotiated
            if (ar_state == SERVE_L1D_AR && m_l1d.arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_L1D;
                r_pack_phase   <= 1'b0;
            end else if (ar_state == SERVE_L1I_AR && m_l1i.arready) begin
                read_in_flight <= 1'b1;
                r_owner        <= MASTER_L1I;
                r_pack_phase   <= 1'b0;
            end
            
            // Pack two 32-bit slave R beats into each 64-bit L1D R beat
            if (read_in_flight && (r_owner == MASTER_L1D) && active_rvalid && active_rready) begin
                if (!r_pack_phase) begin
                    r_lo_buf     <= active_rdata;
                    r_lo_resp    <= active_rresp;
                    r_pack_phase <= 1'b1;
                end else begin
                    r_pack_phase <= 1'b0;
                end
            end

            // Release the lock when the LAST data beat is received from the active slave
            if (read_in_flight) begin
                if (s_bootrom.rvalid && s_bootrom.rready && s_bootrom.rlast) begin
                    read_in_flight <= 1'b0;
                end else if (s_mainmem.rvalid && s_mainmem.rready && s_mainmem.rlast) begin
                    read_in_flight <= 1'b0;
                end
            end

            // Unpack each 64-bit L1D W beat into two 32-bit MainMem W beats
            if (m_l1d.awvalid && m_l1d.awready) begin
                w_unpack_phase <= 1'b0;
            end else if (s_mainmem.wvalid && s_mainmem.wready) begin
                w_unpack_phase <= ~w_unpack_phase;
            end
        end
    end

    // Double beat count for 64-bit L1D requests targeting 32-bit slaves:
    // (arlen + 1) 64-bit beats = 2*(arlen + 1) 32-bit beats -> slave arlen = {arlen[6:0], 1'b1}
    logic [7:0] active_arlen;
    assign active_arlen     = (ar_state == SERVE_L1D_AR) ? {m_l1d.arlen[6:0], 1'b1} : m_l1i.arlen;

    assign s_bootrom.araddr = active_araddr;
    assign s_mainmem.araddr = active_araddr;
    assign s_bootrom.arlen  = active_arlen;
    assign s_mainmem.arlen  = active_arlen;

    // --- 3. Read Data (R) Channel Demultiplexer & 32->64 Packer ---
    // Route Slave data back to the correct Master based on r_owner
    // 1. Multiplex the Active Slave Data
    always_comb begin
        // Provide absolute defaults to prevent latches!
        active_rdata  = 32'h0;
        active_rvalid = 1'b0;
        active_rlast  = 1'b0;
        active_rresp  = 2'b00;

        if (s_bootrom.rvalid) begin
            active_rdata  = s_bootrom.rdata;
            active_rvalid = s_bootrom.rvalid;
            active_rlast  = s_bootrom.rlast;
            active_rresp  = s_bootrom.rresp;
        end else if (s_mainmem.rvalid) begin
            active_rdata  = s_mainmem.rdata;
            active_rvalid = s_mainmem.rvalid;
            active_rlast  = s_mainmem.rlast;
            active_rresp  = s_mainmem.rresp;
        end
    end

    // 2. Drive Master R Channels (L1D receives packed 64-bit beats; L1I receives 32-bit beats)
    assign m_l1d.rdata = {active_rdata, r_lo_buf};
    assign m_l1d.rlast = active_rlast && r_pack_phase;
    assign m_l1d.rresp = (r_lo_resp != 2'b00) ? r_lo_resp : active_rresp;
    
    assign m_l1i.rdata = active_rdata;
    assign m_l1i.rlast = active_rlast;
    assign m_l1i.rresp = active_rresp;
    
    // 3. Route RVALID to the correct Master based on r_owner (and pack phase for L1D)
    assign m_l1d.rvalid = (r_owner == MASTER_L1D) ? (active_rvalid && r_pack_phase) : 1'b0; 
    assign m_l1i.rvalid = (r_owner == MASTER_L1I) ? active_rvalid : 1'b0; 

    // 4. Route RREADY down to the Active Slave (always ready on L1D phase 0 to capture lower 32b)
    assign active_rready = (r_owner == MASTER_L1D) ? (r_pack_phase ? m_l1d.rready : 1'b1) : m_l1i.rready;
    
    assign s_bootrom.rready = s_bootrom.rvalid ? active_rready : 1'b0;
    assign s_mainmem.rready = s_mainmem.rvalid ? active_rready : 1'b0;

    // --- 4. Write Channels (AW, W, B) with 64->32 Unpacker ---
    // Because L1I is Read-Only, and BootROM is Read-Only, 
    // ALL write traffic routes directly from L1D to Main Memory.
    
    // Write Address (AW): double beat count from 64-bit to 32-bit
    assign s_mainmem.awvalid = m_l1d.awvalid;
    assign s_mainmem.awaddr  = m_l1d.awaddr;
    assign s_mainmem.awlen   = {m_l1d.awlen[6:0], 1'b1};
    assign m_l1d.awready     = s_mainmem.awready;

    // Write Data (W): unpack 64-bit L1D beat into lower then upper 32-bit MainMem beats
    assign s_mainmem.wvalid  = m_l1d.wvalid;
    assign s_mainmem.wdata   = w_unpack_phase ? m_l1d.wdata[63:32] : m_l1d.wdata[31:0];
    assign s_mainmem.wstrb   = w_unpack_phase ? m_l1d.wstrb[7:4]   : m_l1d.wstrb[3:0];
    assign s_mainmem.wlast   = m_l1d.wlast && w_unpack_phase;
    assign m_l1d.wready      = s_mainmem.wready && w_unpack_phase;

    // Write Response (B)
    assign m_l1d.bvalid      = s_mainmem.bvalid;
    assign m_l1d.bresp       = s_mainmem.bresp;
    assign s_mainmem.bready  = m_l1d.bready;

    // Tie off L1I write channels (Read-Only Master)
    assign m_l1i.awready     = 1'b0;
    assign m_l1i.wready      = 1'b0;
    assign m_l1i.bvalid      = 1'b0;
    assign m_l1i.bresp       = 2'b00;

    // Tie off BootROM write ports (Safety)
    assign s_bootrom.awvalid = 1'b0;
    assign s_bootrom.awaddr  = '0;
    assign s_bootrom.awlen   = '0;
    assign s_bootrom.wvalid  = 1'b0;
    assign s_bootrom.wdata   = '0;
    assign s_bootrom.wstrb   = '0;
    assign s_bootrom.wlast   = 1'b0;
    assign s_bootrom.bready  = 1'b1; // Always ready to absorb accidental responses

endmodule
