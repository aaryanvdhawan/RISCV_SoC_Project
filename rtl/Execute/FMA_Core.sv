`timescale 1ns/1ps

// ============================================================================
// FMA_Core (Stub — Full IEEE-754 FMUL/FMADD/FMSUB/FNMSUB/FNMADD to follow)
// ============================================================================
module FMA_Core
    import fp_pkg::*;
(
    input  logic        clk,
    input  logic        reset,
    input  logic        start,
    input  logic        fmt,       // 0 = Single, 1 = Double
    input  fp_data_t    opA,
    input  fp_data_t    opB,
    input  fp_data_t    opC,
    input  logic [4:0]  FPUCtrl,
    input  logic [2:0]  rm,        // Resolved IEEE-754 rounding mode
    output logic [63:0] result,
    output logic [4:0]  fflags,    // NV, DZ, OF, UF, NX
    output logic        done
);
    // Unused-signal sink for stub phase
    logic _unused_ok;
    assign _unused_ok = &{1'b0, opA, opB, opC, FPUCtrl, rm};

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            result <= 64'd0;
            fflags <= 5'd0;
            done   <= 1'b0;
        end else begin
            done <= start;
            if (start) begin
                result <= fmt ? CANONICAL_QNAN_D : CANONICAL_QNAN_S;
                fflags <= 5'd0;
            end
        end
    end
endmodule
