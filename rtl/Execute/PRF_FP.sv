`timescale 1ns/1ps
// ============================================================================
// PRF_FP.sv — 96-Entry, 64-Bit Banked FP Physical Register File (6R / 3W)
// ============================================================================
// Stage 7 (RR) / Stage 9 (WB) IEEE-754 single/double-precision (NaN-boxed
// 64-bit) operand storage for the 4-wide, 10-stage, 2-way SMT OoO RV32IMFD core:
//   - 96 x 64-bit entries (all entries p0..p95 writable; f0 is NOT hardwired 0),
//     physically partitioned into 3x identical 32-entry `PRF_FP_Bank`
//     sub-macros (`p0..p31`, `p32..p63`, `p64..p95`) + a 0-cycle 3:1 output mux.
//   - 6 combinational read ports:
//       * Ports 0..2: FP Issue Port 0 (rs1, rs2, rs3 for FMA/ACU/DIV)
//       * Ports 3..4: FP Issue Port 1 (rs1, rs2 for ACU/DIV)
//       * Port  5   : LSU FP store data (FSW/FSD rs2)
//   - 3 synchronous write ports:
//       * Ports 0..1: FP_ExecCluster 2-wide FP CDB arbiter
//       * Port  2   : LSU FP load return (FLW/FLD)
//   - Same-cycle write-to-read bypass forwarding is handled locally inside each
//     `PRF_FP_Bank` (highest write port index wins on collision).
// ============================================================================

module PRF_FP #(
    parameter int ENTRIES         = 96, // Physical FP register count (p0..p95 for 2-way SMT)
    parameter int NUM_READ_PORTS  = 6,  // Asymmetric 2-wide FP issue (3R + 2R) + 1R LSU FP store
    parameter int NUM_WRITE_PORTS = 3   // 2x FP_ExecCluster CDB + 1x LSU FP load
) (
    input  logic                             clk,   // System clock
    input  logic                             reset, // Synchronous active-high reset (clears p0..p95 to 0)

    // --- 6 Combinational Read Ports (port r at [r*W +: W]) ---
    input  logic [NUM_READ_PORTS*7-1:0]      raddr, // 6 x 7-bit physical FP register read addresses
    output logic [NUM_READ_PORTS*64-1:0]     rdata, // 6 x 64-bit read data (with same-cycle WB bypass)

    // --- 3 Synchronous Write Ports (port w at [w*W +: W]) ---
    input  logic [NUM_WRITE_PORTS-1:0]       we,    // 3 x 1-bit write enables
    input  logic [NUM_WRITE_PORTS*7-1:0]     waddr, // 3 x 7-bit physical FP register write addresses
    input  logic [NUM_WRITE_PORTS*64-1:0]    wdata  // 3 x 64-bit write data
);

    localparam int TAG_W        = 7;
    localparam int NUM_BANKS    = 3;
    localparam int BANK_ENTRIES = 32;
    localparam int BANK_ADDR_W  = 5;

    logic [NUM_READ_PORTS*BANK_ADDR_W-1:0]  bank_raddr;
    logic [NUM_WRITE_PORTS*BANK_ADDR_W-1:0] bank_waddr;
    logic [NUM_WRITE_PORTS-1:0]             bank_we    [0:NUM_BANKS-1];
    logic [NUM_READ_PORTS*64-1:0]           bank_rdata [0:NUM_BANKS-1];

    // --- Bank Address Slicing & Qualified Write Enables (>=ENTRIES gated) ---
    always_comb begin
        logic [TAG_W-1:0] w_idx;
        logic [1:0]       w_bank;
        logic             w_ok;

        for (int b = 0; b < NUM_BANKS; b++) begin
            bank_we[b] = '0;
        end

        for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
            w_idx  = waddr[w*TAG_W +: TAG_W];
            w_bank = w_idx[6:5];
            w_ok   = we[w] && ({25'b0, w_idx} < ENTRIES);

            bank_waddr[w*BANK_ADDR_W +: BANK_ADDR_W] = w_idx[BANK_ADDR_W-1:0];
            for (int b = 0; b < NUM_BANKS; b++) begin
                if (w_ok && (w_bank == 2'(b))) begin
                    bank_we[b][w] = 1'b1;
                end
            end
        end

        for (int r = 0; r < NUM_READ_PORTS; r++) begin
            bank_raddr[r*BANK_ADDR_W +: BANK_ADDR_W] = raddr[r*TAG_W +: BANK_ADDR_W];
        end
    end

    // --- 3x Identical 32-Entry PRF_FP_Bank Sub-Macros ---
    genvar b;
    generate
        for (b = 0; b < NUM_BANKS; b++) begin : gen_bank
            PRF_FP_Bank u_bank (
                .clk   (clk),
                .reset (reset),
                .raddr (bank_raddr),
                .rdata (bank_rdata[b]),
                .we    (bank_we[b]),
                .waddr (bank_waddr),
                .wdata (wdata)
            );
        end
    endgenerate

    // --- 0-Cycle 3:1 Bank Output Mux (with out-of-range gating) ---
    always_comb begin
        logic [TAG_W-1:0] r_idx;
        logic [63:0]      val;

        for (int r = 0; r < NUM_READ_PORTS; r++) begin
            r_idx = raddr[r*TAG_W +: TAG_W];
            if ({25'b0, r_idx} >= ENTRIES) begin
                val = 64'b0;
            end else begin
                case (r_idx[6:5])
                    2'd0:    val = bank_rdata[0][r*64 +: 64];
                    2'd1:    val = bank_rdata[1][r*64 +: 64];
                    2'd2:    val = bank_rdata[2][r*64 +: 64];
                    default: val = 64'b0;
                endcase
            end
            rdata[r*64 +: 64] = val;
        end
    end

endmodule
