`timescale 1ns/1ps

// ============================================================================
// Top-Level Floating-Point Unit (RV32F / RV32D)
//   - Registers unpacked operands & control on start (Option 4B)
//   - Resolves dynamic rounding mode via frm_in (Option 7B)
//   - Dispatches to ACU_Core, FMA_Core, and DIV_SQRT_Core
//   - Holds WRITE_BACK result & flags while stall_mem is asserted
// ============================================================================
module FPU
    import fp_pkg::*;
(
    input  logic        clk,
    input  logic        reset,

    // Operands
    input  logic [63:0] SR_A_fp_EX,
    input  logic [63:0] SR_B_fp_EX,
    input  logic [63:0] SR_C_fp_EX,
    input  logic [31:0] rs1_int_EX,   // 32-bit forwarded integer operand (RV32)

    // Control
    input  logic [4:0]  FPUCtrl,
    input  logic [2:0]  Funct3_EX,
    input  logic        fmt_EX,       // 0 = Single, 1 = Double (dst fmt for FCVT.S.D/D.S)
    input  logic        rs2_subop_EX, // rs2[0]: 0=signed/S-src, 1=unsigned/D-src
    input  logic [2:0]  frm_in,       // Dynamic rounding mode from fcsr.frm
    input  logic        stall_mem,    // Hold WRITE_BACK if L1 cache stalls EX/MEM

    // Outputs
    output logic [63:0] fpu_result_EX,
    output logic        fpu_stall,
    output logic        fpu_valid,
    output logic [4:0]  fpu_flags_EX  // NV, DZ, OF, UF, NX
);

    // Source format for unpacking: FCVT.S.D / FCVT.D.S uses rs2[0] as src format
    logic src_fmt_EX;
    assign src_fmt_EX = (FPUCtrl == FPU_FCVT_SD) ? rs2_subop_EX : fmt_EX;

    fp_data_t opA_in, opB_in, opC_in;
    assign opA_in = unpack_fp(SR_A_fp_EX, src_fmt_EX);
    assign opB_in = unpack_fp(SR_B_fp_EX, fmt_EX);
    assign opC_in = unpack_fp(SR_C_fp_EX, fmt_EX);

    // Effective rounding mode (resolve dynamic 3'b111 using frm_in)
    logic [2:0] rm_in;
    assign rm_in = (Funct3_EX == 3'b111) ? frm_in : Funct3_EX;

    // Latched Operands & Control (Option 4B: stable across EX stall while MEM/WB drain)
    fp_data_t    opA_q, opB_q, opC_q;
    logic [31:0] raw_a_lo_q; // Raw lower 32 bits of SR_A_fp_EX for FMV.X.W (bypasses NaN-box check)
    logic [31:0] rs1_int_q;
    logic [4:0]  FPUCtrl_q;
    logic [2:0]  Funct3_q;
    logic [2:0]  rm_q;
    logic        fmt_q;
    logic        rs2_subop_q;

    // Subcore Signals
    logic        start_acu, start_fma, start_div;
    logic        acu_done,  fma_done,  div_done;
    logic [63:0] acu_res,   fma_res,   div_res;
    logic [4:0]  acu_flags, fma_flags, div_flags;

    // Add/Sub, Sign-Injection, Min/Max, Compare, Convert, Move, Classify Core
    ACU_Core acu_inst (
        .clk      (clk),
        .reset    (reset),
        .start    (start_acu),
        .fmt      (fmt_q),
        .opA      (opA_q),
        .opB      (opB_q),
        .raw_a_lo (raw_a_lo_q),
        .rs1_int  (rs1_int_q),
        .FPUCtrl  (FPUCtrl_q),
        .Funct3   (Funct3_q),
        .rm       (rm_q),
        .rs2_subop(rs2_subop_q),
        .result   (acu_res),
        .fflags   (acu_flags),
        .done     (acu_done)
    );

    // Fused Multiply-Add Core (FMUL, FMADD, FMSUB, FNMSUB, FNMADD)
    FMA_Core fma_inst (
        .clk    (clk),
        .reset  (reset),
        .start  (start_fma),
        .fmt    (fmt_q),
        .opA    (opA_q),
        .opB    (opB_q),
        .opC    (opC_q),
        .FPUCtrl(FPUCtrl_q),
        .rm     (rm_q),
        .result (fma_res),
        .fflags (fma_flags),
        .done   (fma_done)
    );

    // Division and Square Root Core (FDIV, FSQRT)
    DIV_SQRT_Core div_inst (
        .clk    (clk),
        .reset  (reset),
        .start  (start_div),
        .fmt    (fmt_q),
        .opA    (opA_q),
        .opB    (opB_q),
        .FPUCtrl(FPUCtrl_q),
        .rm     (rm_q),
        .result (div_res),
        .fflags (div_flags),
        .done   (div_done)
    );

    // Wrapper FSM: IDLE -> LAUNCH -> (BUSY) -> WRITE_BACK
    typedef enum logic [1:0] { IDLE, LAUNCH, BUSY, WRITE_BACK } state_t;
    state_t      State;
    logic [1:0]  active_core; // 00=ACU, 01=FMA, 10=DIV
    logic [63:0] fpu_result_reg;
    logic [4:0]  fpu_flags_reg;

    // Active subcore completion & result/flag selection (single driver per signal)
    logic        active_done;
    logic [63:0] active_res;
    logic [4:0]  active_flags;

    always_comb begin
        case (active_core)
            2'b00: begin active_done = acu_done; active_res = acu_res; active_flags = acu_flags; end
            2'b01: begin active_done = fma_done; active_res = fma_res; active_flags = fma_flags; end
            2'b10: begin active_done = div_done; active_res = div_res; active_flags = div_flags; end
            default: begin active_done = 1'b0; active_res = 64'd0; active_flags = 5'd0; end
        endcase
    end

    // Sequential State Transitions & Operand/Result Registers
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            State          <= IDLE;
            active_core    <= 2'b00;
            opA_q          <= '0;
            opB_q          <= '0;
            opC_q          <= '0;
            raw_a_lo_q     <= 32'd0;
            rs1_int_q      <= 32'd0;
            FPUCtrl_q      <= FPU_INVALID;
            Funct3_q       <= 3'd0;
            rm_q           <= 3'd0;
            fmt_q          <= 1'b0;
            rs2_subop_q    <= 1'b0;
            fpu_result_reg <= 64'd0;
            fpu_flags_reg  <= 5'd0;
        end else begin
            case (State)
                IDLE: begin
                    if (FPUCtrl != FPU_INVALID) begin
                        // Capture unpacked operands & control cleanly at FPU boundary
                        opA_q       <= opA_in;
                        opB_q       <= opB_in;
                        opC_q       <= opC_in;
                        raw_a_lo_q  <= SR_A_fp_EX[31:0];
                        rs1_int_q   <= rs1_int_EX;
                        FPUCtrl_q   <= FPUCtrl;
                        Funct3_q    <= Funct3_EX;
                        rm_q        <= rm_in;
                        fmt_q       <= fmt_EX;
                        rs2_subop_q <= rs2_subop_EX;

                        // Select target subcore
                        if      (FPUCtrl == FPU_FMUL || FPUCtrl[4:2] == 3'b100) active_core <= 2'b01; // FMUL / FMA*
                        else if (FPUCtrl == FPU_FDIV || FPUCtrl == FPU_FSQRT)   active_core <= 2'b10; // FDIV / FSQRT
                        else                                                    active_core <= 2'b00; // ACU

                        State <= LAUNCH;
                    end
                end

                LAUNCH: begin
                    // Pulse start_* on registered operands; handle 1-cycle fast-path immediately
                    if (active_done) begin
                        fpu_result_reg <= active_res;
                        fpu_flags_reg  <= active_flags;
                        State          <= WRITE_BACK;
                    end else begin
                        State          <= BUSY;
                    end
                end

                BUSY: begin
                    if (active_done) begin
                        fpu_result_reg <= active_res;
                        fpu_flags_reg  <= active_flags;
                        State          <= WRITE_BACK;
                    end
                end

                WRITE_BACK: begin
                    // Hold output & flags stable if L1 cache is stalling EX/MEM
                    if (!stall_mem) begin
                        State <= IDLE;
                    end
                end

                default: State <= IDLE;
            endcase
        end
    end

    // Combinational Handshake & Subcore Start Pulses
    always_comb begin
        start_acu = 1'b0;
        start_fma = 1'b0;
        start_div = 1'b0;
        fpu_stall = 1'b0;
        fpu_valid = 1'b0;

        case (State)
            IDLE: begin
                if (FPUCtrl != FPU_INVALID) begin
                    fpu_stall = 1'b1; // Stall pipeline immediately when an FPU op enters EX
                end
            end

            LAUNCH: begin
                fpu_stall = 1'b1;
                case (active_core)
                    2'b00: start_acu = 1'b1;
                    2'b01: start_fma = 1'b1;
                    2'b10: start_div = 1'b1;
                    default: ;
                endcase
            end

            BUSY: begin
                fpu_stall = 1'b1;
            end

            WRITE_BACK: begin
                fpu_stall = 1'b0; // Release pipeline
                fpu_valid = 1'b1; // Signal valid result & flags
            end

            default: begin
                fpu_stall = 1'b0;
                fpu_valid = 1'b0;
            end
        endcase
    end

    assign fpu_result_EX = fpu_result_reg;
    assign fpu_flags_EX  = fpu_flags_reg;

endmodule
