`timescale 1ns/1ps
// ============================================================================
// PRF_INT.sv — 80-Entry, 32-Bit Integer Physical Register File (12R / 8W)
// ============================================================================
// Stage 7 (RR) / Stage 9 (WB) integer operand storage for the 4-wide, 10-stage
// Out-of-Order RV32IMFD core:
//   - 80 x 32-bit entries (`p0` hardwired to 32'b0; `p1..p79` writable).
//   - 2-copy replicated storage banks (`bank_a` serves lower half read ports;
//     `bank_b` serves upper half read ports) to halve read-mux fanout for 100 MHz
//     Sky130 timing closure.
//   - 12 combinational read ports (8x IQ_INT, 2x LSU, 1x FP_INT/SFENCE, 1x ROB serial)
//     and 8 synchronous write ports (4x ALU, 1x RV32M, 1x LSU, 1x FP->INT, 1x CSR).
//   - Same-cycle write-to-read bypass forwarding (highest write port index wins
//     on same-cycle write address collision; writes to p0 or >= ENTRIES ignored).
// ============================================================================

module PRF_INT #(
    parameter int ENTRIES         = 96, // Physical integer register count (p0..p95 for 2-way SMT)
    parameter int NUM_READ_PORTS  = 12, // 4x ALU/RV32M (8R) + LSU (2R) + FP0_INT/SFENCE (1R) + ROB serial (1R)
    parameter int NUM_WRITE_PORTS = 8   // 4x ALU + 1x RV32M + 1x LSU load + 1x FP->INT + 1x CSR
) (
    input  logic                             clk,   // System clock
    input  logic                             reset, // Synchronous active-high reset (clears p1..p79 to 0)

    // --- 16 Combinational Read Ports (port r at [r*W +: W]) ---
    input  logic [NUM_READ_PORTS*7-1:0]      raddr, // 16 x 7-bit physical register read addresses
    output logic [NUM_READ_PORTS*32-1:0]     rdata, // 16 x 32-bit read data (with same-cycle WB bypass)

    // --- 10 Synchronous Write Ports (port w at [w*W +: W]) ---
    input  logic [NUM_WRITE_PORTS-1:0]       we,    // 10 x 1-bit write enables
    input  logic [NUM_WRITE_PORTS*7-1:0]     waddr, // 10 x 7-bit physical register write addresses
    input  logic [NUM_WRITE_PORTS*32-1:0]    wdata  // 10 x 32-bit write data
);

    localparam int TAG_W  = 7;                    // 7-bit physical register tag width
    localparam int BANK_B = NUM_READ_PORTS / 2;   // Split read ports evenly across replicated banks (8 + 8)

    // Replicated register banks (both receive identical writes; p0 is hardwired 0)
    logic [31:0] bank_a [1:ENTRIES-1];
    logic [31:0] bank_b [1:ENTRIES-1];

    // Unpacked write signals
    logic [TAG_W-1:0] w_idx  [0:NUM_WRITE_PORTS-1];
    logic [31:0]      w_val  [0:NUM_WRITE_PORTS-1];
    logic             w_ok   [0:NUM_WRITE_PORTS-1];

    always_comb begin
        for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
            w_idx[w] = waddr[w*TAG_W +: TAG_W];
            w_val[w] = wdata[w*32 +: 32];
            w_ok[w]  = we[w] && (w_idx[w] != 7'd0) && ({25'b0, w_idx[w]} < ENTRIES);
        end
    end

    // --- Combinational Read + Same-Cycle Write-to-Read Bypass ---
    always_comb begin
        logic [TAG_W-1:0] r_idx;
        logic [31:0]      val;

        for (int r = 0; r < NUM_READ_PORTS; r++) begin
            r_idx = raddr[r*TAG_W +: TAG_W];

            if (r_idx == 7'd0 || ({25'b0, r_idx} >= ENTRIES)) begin
                val = 32'b0;
            end else begin
                val = (r < BANK_B) ? bank_a[r_idx] : bank_b[r_idx];
                // Same-cycle WB bypass (highest port index wins on collision)
                for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
                    if (w_ok[w] && (w_idx[w] == r_idx)) begin
                        val = w_val[w];
                    end
                end
            end

            rdata[r*32 +: 32] = val;
        end
    end

    // --- Synchronous Replicated Bank Writes ---
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int i = 1; i < ENTRIES; i++) begin
                bank_a[i] <= 32'b0;
                bank_b[i] <= 32'b0;
            end
        end else begin
            for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
                if (w_ok[w]) begin
                    bank_a[w_idx[w]] <= w_val[w];
                    bank_b[w_idx[w]] <= w_val[w];
                end
            end
        end
    end

endmodule
