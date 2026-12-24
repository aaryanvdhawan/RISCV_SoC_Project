`timescale 1ns/1ps
// ============================================================================
// PRF_INT.sv — 96-Entry, 32-Bit Banked Integer Physical Register File (12R/8W)
// ============================================================================
// Stage 7 (RR) / Stage 9 (WB) integer operand storage for the 4-wide, 10-stage,
// 2-way SMT Out-of-Order RV32IMFD core:
//   - 96 x 32-bit entries (`p0` hardwired to 32'b0; `p1..p95` writable),
//     physically partitioned into 3x identical 32-entry `PRF_INT_Bank`
//     sub-macros (`p0..p31`, `p32..p63`, `p64..p95`) + a 0-cycle 3:1 output mux.
//   - 12 combinational read ports (8x IQ_INT, 2x LSU, 1x FP_INT/SFENCE, 1x ROB serial)
//     and 8 synchronous write ports (4x ALU, 1x RV32M, 1x LSU, 1x FP->INT, 1x CSR).
//   - Same-cycle write-to-read bypass forwarding is handled locally inside each
//     `PRF_INT_Bank` (highest write port index wins on collision; writes to
//     `p0` or `>= ENTRIES` are gated off before bank write enables).
// ============================================================================

module PRF_INT #(
    parameter int ENTRIES         = 96, // Physical integer register count (p0..p95 for 2-way SMT)
    parameter int NUM_READ_PORTS  = 12, // 4x ALU/RV32M (8R) + LSU (2R) + FP0_INT/SFENCE (1R) + ROB serial (1R)
    parameter int NUM_WRITE_PORTS = 8   // 4x ALU + 1x RV32M + 1x LSU load + 1x FP->INT + 1x CSR
) (
    input  logic                             clk,   // System clock
    input  logic                             reset, // Synchronous active-high reset (clears p1..p95 to 0)

    // --- 12 Combinational Read Ports (port r at [r*W +: W]) ---
    input  logic [NUM_READ_PORTS*7-1:0]      raddr, // 12 x 7-bit physical register read addresses
    output logic [NUM_READ_PORTS*32-1:0]     rdata, // 12 x 32-bit read data (with same-cycle WB bypass)

    // --- 8 Synchronous Write Ports (port w at [w*W +: W]) ---
    input  logic [NUM_WRITE_PORTS-1:0]       we,    // 8 x 1-bit write enables
    input  logic [NUM_WRITE_PORTS*7-1:0]     waddr, // 8 x 7-bit physical register write addresses
    input  logic [NUM_WRITE_PORTS*32-1:0]    wdata  // 8 x 32-bit write data
);

    localparam int TAG_W       = 7;
    localparam int NUM_BANKS   = 3;
    localparam int BANK_ENTRIES = 32;
    localparam int BANK_ADDR_W = 5;

    logic [NUM_READ_PORTS*BANK_ADDR_W-1:0]  bank_raddr;
    logic [NUM_WRITE_PORTS*BANK_ADDR_W-1:0] bank_waddr;
    logic [NUM_WRITE_PORTS-1:0]             bank_we    [0:NUM_BANKS-1];
    logic [NUM_READ_PORTS*32-1:0]           bank_rdata [0:NUM_BANKS-1];

    // --- Bank Address Slicing & Qualified Write Enables (p0 & >=ENTRIES gated) ---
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
            w_ok   = we[w] && (w_idx != 7'd0) && ({25'b0, w_idx} < ENTRIES);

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

    // --- 3x Identical 32-Entry PRF_INT_Bank Sub-Macros ---
    genvar b;
    generate
        for (b = 0; b < NUM_BANKS; b++) begin : gen_bank
            PRF_INT_Bank u_bank (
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

    // --- 0-Cycle 3:1 Bank Output Mux (with p0 == 0 & out-of-range gating) ---
    always_comb begin
        logic [TAG_W-1:0] r_idx;
        logic [31:0]      val;

        for (int r = 0; r < NUM_READ_PORTS; r++) begin
            r_idx = raddr[r*TAG_W +: TAG_W];
            if (r_idx == 7'd0 || ({25'b0, r_idx} >= ENTRIES)) begin
                val = 32'b0;
            end else begin
                case (r_idx[6:5])
                    2'd0:    val = bank_rdata[0][r*32 +: 32];
                    2'd1:    val = bank_rdata[1][r*32 +: 32];
                    2'd2:    val = bank_rdata[2][r*32 +: 32];
                    default: val = 32'b0;
                endcase
            end
            rdata[r*32 +: 32] = val;
        end
    end

endmodule
