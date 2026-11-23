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
            ar_state <= IDLE;
            read_in_flight <= 1'b0;
            r_owner <= MASTER_L1D;
        end else begin
            ar_state <= ar_next_state;
            
            // Set the lock when AR is successfully negotiated
            if (ar_state == SERVE_L1D_AR && m_l1d.arready) begin
                read_in_flight <= 1'b1;
                r_owner <= MASTER_L1D;
            end else if (ar_state == SERVE_L1I_AR && m_l1i.arready) begin
                read_in_flight <= 1'b1;
                r_owner <= MASTER_L1I;
            end
            
            // Release the lock when the LAST data beat is received from the active slave
            if (read_in_flight) begin
                if (s_bootrom.rvalid && s_bootrom.rready && s_bootrom.rlast) begin
                    read_in_flight <= 1'b0;
                end else if (s_mainmem.rvalid && s_mainmem.rready && s_mainmem.rlast) begin
                    read_in_flight <= 1'b0;
                end
            end
        end
    end

    assign s_bootrom.araddr = active_araddr;
    assign s_mainmem.araddr = active_araddr;
    assign s_bootrom.arlen  = (ar_state == SERVE_L1D_AR) ? m_l1d.arlen : m_l1i.arlen;
    assign s_mainmem.arlen  = (ar_state == SERVE_L1D_AR) ? m_l1d.arlen : m_l1i.arlen;

    // --- 3. Read Data (R) Channel Demultiplexer ---
    // Route Slave data back to the correct Master based on r_owner
    // 1. Multiplex the Active Slave Data
    logic [31:0] active_rdata;
    logic        active_rvalid;
    logic        active_rlast;
    logic [1:0]  active_rresp;
    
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

    // 2. Broadcast Data to BOTH Masters (Safe because Valid acts as the gate)
    assign m_l1d.rdata = active_rdata;
    assign m_l1d.rlast = active_rlast;
    assign m_l1d.rresp = active_rresp;
    
    assign m_l1i.rdata = active_rdata;
    assign m_l1i.rlast = active_rlast;
    assign m_l1i.rresp = active_rresp;
    
    // 3. Route RVALID to the correct Master based on r_owner
    assign m_l1d.rvalid = (r_owner == MASTER_L1D) ? active_rvalid : 1'b0; 
    assign m_l1i.rvalid = (r_owner == MASTER_L1I) ? active_rvalid : 1'b0; 

    // 4. Route RREADY down to the Active Slave
    logic active_rready;
    assign active_rready = (r_owner == MASTER_L1D) ? m_l1d.rready : m_l1i.rready;
    
    assign s_bootrom.rready = s_bootrom.rvalid ? active_rready : 1'b0;
    assign s_mainmem.rready = s_mainmem.rvalid ? active_rready : 1'b0;

    // --- 4. Write Channels (AW, W, B) Direct Routing ---
    // Because L1I is Read-Only, and BootROM is Read-Only, 
    // ALL write traffic routes directly from L1D to Main Memory.
    
    // Write Address (AW)
    assign s_mainmem.awvalid = m_l1d.awvalid;
    assign s_mainmem.awaddr  = m_l1d.awaddr;
    assign s_mainmem.awlen   = m_l1d.awlen;
    assign m_l1d.awready     = s_mainmem.awready;

    // Write Data (W)
    assign s_mainmem.wvalid  = m_l1d.wvalid;
    assign s_mainmem.wdata   = m_l1d.wdata[31:0];
    assign s_mainmem.wstrb   = m_l1d.wstrb[3:0];
    assign s_mainmem.wlast   = m_l1d.wlast;
    assign m_l1d.wready      = s_mainmem.wready;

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
