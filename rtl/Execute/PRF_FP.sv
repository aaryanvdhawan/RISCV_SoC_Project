`timescale 1ns/1ps
// ============================================================================
// PRF_FP.sv — 64-Entry, 64-Bit Floating-Point Physical Register File (6R / 3W)
// ============================================================================
// Stage 7 (RR) / Stage 9 (WB) IEEE-754 single/double-precision (NaN-boxed
// 64-bit) operand storage for the 4-wide, 10-stage Out-of-Order RV32IMFD core:
//   - 64 x 64-bit entries (all entries p0..p63 writable; f0 is NOT hardwired 0).
//   - 6 combinational read ports:
//       * Ports 0..2: FP Issue Port 0 (rs1, rs2, rs3 for FMA/ACU/DIV)
//       * Ports 3..4: FP Issue Port 1 (rs1, rs2 for ACU/DIV)
//       * Port  5   : LSU FP store data (FSW/FSD rs2)
//   - 3 synchronous write ports:
//       * Ports 0..1: FP_ExecCluster 2-wide FP CDB arbiter
//       * Port  2   : LSU FP load return (FLW/FLD)
//   - Same-cycle write-to-read bypass forwarding (highest write port index wins
//     on same-cycle write address collision).
// ============================================================================

module PRF_FP #(
    parameter int ENTRIES         = 64, // Physical FP register count (p0..p63, expandable to 96 in Phase 5)
    parameter int NUM_READ_PORTS  = 6,  // Asymmetric 2-wide FP issue (3R + 2R) + 1R LSU FP store
    parameter int NUM_WRITE_PORTS = 3   // 2x FP_ExecCluster CDB + 1x LSU FP load
) (
    input  logic                             clk,   // System clock
    input  logic                             reset, // Synchronous active-high reset (clears p0..p63 to 0)

    // --- 6 Combinational Read Ports (port r at [r*W +: W]) ---
    input  logic [NUM_READ_PORTS*6-1:0]      raddr, // 6 x 6-bit physical FP register read addresses
    output logic [NUM_READ_PORTS*64-1:0]     rdata, // 6 x 64-bit read data (with same-cycle WB bypass)

    // --- 3 Synchronous Write Ports (port w at [w*W +: W]) ---
    input  logic [NUM_WRITE_PORTS-1:0]       we,    // 3 x 1-bit write enables
    input  logic [NUM_WRITE_PORTS*6-1:0]     waddr, // 3 x 6-bit physical FP register write addresses
    input  logic [NUM_WRITE_PORTS*64-1:0]    wdata  // 3 x 64-bit write data
);

    localparam int TAG_W = 6; // 6-bit physical FP register tag width (0..63)

    logic [63:0] reg_mem [0:ENTRIES-1];

    // Unpacked write signals
    logic [TAG_W-1:0] w_idx [0:NUM_WRITE_PORTS-1];
    logic [63:0]      w_val [0:NUM_WRITE_PORTS-1];
    logic             w_ok  [0:NUM_WRITE_PORTS-1];

    always_comb begin
        for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
            w_idx[w] = waddr[w*TAG_W +: TAG_W];
            w_val[w] = wdata[w*64 +: 64];
            w_ok[w]  = we[w] && ({26'b0, w_idx[w]} < ENTRIES);
        end
    end

    // --- Combinational Read + Same-Cycle Write-to-Read Bypass ---
    always_comb begin
        logic [TAG_W-1:0] r_idx;
        logic [63:0]      val;

        for (int r = 0; r < NUM_READ_PORTS; r++) begin
            r_idx = raddr[r*TAG_W +: TAG_W];

            if ({26'b0, r_idx} >= ENTRIES) begin
                val = 64'b0;
            end else begin
                val = reg_mem[r_idx];
                // Same-cycle WB bypass (highest port index wins on collision)
                for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
                    if (w_ok[w] && (w_idx[w] == r_idx)) begin
                        val = w_val[w];
                    end
                end
            end

            rdata[r*64 +: 64] = val;
        end
    end

    // --- Synchronous Writes ---
    always_ff @(posedge clk) begin
        if (reset) begin
            for (int i = 0; i < ENTRIES; i++) begin
                reg_mem[i] <= 64'b0;
            end
        end else begin
            for (int w = 0; w < NUM_WRITE_PORTS; w++) begin
                if (w_ok[w]) begin
                    reg_mem[w_idx[w]] <= w_val[w];
                end
            end
        end
    end

endmodule
