`timescale 1ns/1ps
// ============================================================================
// PRF_FP_Bank.sv — 32-Entry, 64-Bit FP PRF Bank Sub-Macro (6R / 3W)
// ============================================================================
// Identical 32-entry leaf macro stamped 3x inside `PRF_FP` (96x64) to break
// the flat 96-entry 6R/3W crossbar into three compact Tier-0 `met4_only`
// macros + a 3:1 output mux in `PRF_FP` (`ring_met5`).
//   - 32 x 64-bit writable entries (`0..31`; f0 is NOT hardwired to 0).
//   - 2-copy replicated storage (`bank_a` serves read ports `0..2`; `bank_b`
//     serves read ports `3..5`) to halve read-mux fanout.
//   - Same-cycle write-to-read bypass forwarding (highest write port index
//     wins on same-cycle write address collision).
// ============================================================================

module PRF_FP_Bank #(
    parameter int BANK_ENTRIES    = 32, // 32 x 64-bit entries per bank
    parameter int NUM_READ_PORTS  = 6,  // 6 combinational read ports
    parameter int NUM_WRITE_PORTS = 3   // 3 synchronous write ports
) (
    input  logic                             clk,   // System clock
    input  logic                             reset, // Synchronous active-high reset

    // --- 6 Combinational Read Ports (port r at [r*W +: W]) ---
    input  logic [NUM_READ_PORTS*5-1:0]      raddr, // 6 x 5-bit bank-local read addresses
    output logic [NUM_READ_PORTS*64-1:0]     rdata, // 6 x 64-bit read data (with same-cycle WB bypass)

    // --- 3 Synchronous Write Ports (port w at [w*W +: W]) ---
    input  logic [NUM_WRITE_PORTS-1:0]       we,    // 3 x 1-bit bank-qualified write enables
    input  logic [NUM_WRITE_PORTS*5-1:0]     waddr, // 3 x 5-bit bank-local write addresses
    input  logic [NUM_WRITE_PORTS*64-1:0]    wdata  // 3 x 64-bit write data
);

    localparam int BANK_ADDR_W = 5;
    localparam int BANK_B      = NUM_READ_PORTS / 2;

    // Replicated register arrays (both receive identical writes)
    logic [63:0] bank_a [0:BANK_ENTRIES-1];
    logic [63:0] bank_b [0:BANK_ENTRIES-1];

    // Unpacked write signals
    logic [BANK_ADDR_W-1:0] w_idx [0:NUM_WRITE_PORTS-1];
    logic [63:0]            w_val [0:NUM_WRITE_PORTS-1];

    always_comb begin
        for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
            w_idx[w] = waddr[w*BANK_ADDR_W +: BANK_ADDR_W];
            w_val[w] = wdata[w*64 +: 64];
        end
    end

    // --- Combinational Read + Same-Cycle Write-to-Read Bypass ---
    always_comb begin
        logic [BANK_ADDR_W-1:0] r_idx;
        logic [63:0]            val;

        for (int r = 0; r < NUM_READ_PORTS; r++) begin
            r_idx = raddr[r*BANK_ADDR_W +: BANK_ADDR_W];
            val   = (r < BANK_B) ? bank_a[r_idx] : bank_b[r_idx];

            // Same-cycle WB bypass (highest port index wins on collision)
            for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
                if (we[w] && (w_idx[w] == r_idx)) begin
                    val = w_val[w];
                end
            end

            rdata[r*64 +: 64] = val;
        end
    end

    // --- Synchronous Replicated Bank Writes ---
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int i = 0; i < BANK_ENTRIES; i++) begin
                bank_a[i] <= 64'b0;
                bank_b[i] <= 64'b0;
            end
        end else begin
            for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
                if (we[w]) begin
                    bank_a[w_idx[w]] <= w_val[w];
                    bank_b[w_idx[w]] <= w_val[w];
                end
            end
        end
    end

endmodule
