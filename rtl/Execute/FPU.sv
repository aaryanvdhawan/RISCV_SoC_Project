`timescale 1ns/1ps
// --- Internal FPU Data Structure ---
typedef struct packed {
    logic        sign;
    logic [10:0] exp;  // 11 bits for Double (RV32D), 8 bits for Single (RV32F)
    logic [52:0] frac; // 53 bits (52 fractional + 1 hidden bit)
} fp_data_t;

module FPU (
    input  logic        clk,
    input  logic        reset,
    
    // Operands
    input  logic [63:0] SR_A_fp_EX, 
    input  logic [63:0] SR_B_fp_EX, 
    input  logic [63:0] SR_C_fp_EX,
    input  logic [63:0] rs1_int_EX, // Integer operand
    
    // Control
    input  logic [4:0]  FPUCtrl,
    input  logic [2:0]  Funct3_EX,
    input  logic        fmt_EX,      // 0=Single, 1=Double
    
    // Output
    output logic [63:0] fpu_result_EX,
    output logic        fpu_stall,
    output logic        fpu_valid,
    output logic [4:0]  fpu_flags_EX // NV, DZ, OF, UF, NX (in that order)
);

    fp_data_t opA, opB, opC;
    
    always_comb begin
        if (!fmt_EX) begin
            // Single Precision: Check for NaN-boxing (Upper 32 bits == 1s)
            opA.sign = (SR_A_fp_EX[63:32] == 32'hFFFFFFFF) ? SR_A_fp_EX[31] : 1'b0;
            opA.exp  = (SR_A_fp_EX[63:32] == 32'hFFFFFFFF) ? {3'b001, SR_A_fp_EX[30:23]} : 11'h7FF;
            opA.frac = (SR_A_fp_EX[63:32] == 32'hFFFFFFFF) ? {29'b0, 1'b1, SR_A_fp_EX[22:0]} : 53'h0;
            
            opB.sign = (SR_B_fp_EX[63:32] == 32'hFFFFFFFF) ? SR_B_fp_EX[31] : 1'b0;
            opB.exp  = (SR_B_fp_EX[63:32] == 32'hFFFFFFFF) ? {3'b001, SR_B_fp_EX[30:23]} : 11'h7FF;
            opB.frac = (SR_B_fp_EX[63:32] == 32'hFFFFFFFF) ? {29'b0, 1'b1, SR_B_fp_EX[22:0]} : 53'h0;
            
            opC.sign = (SR_C_fp_EX[63:32] == 32'hFFFFFFFF) ? SR_C_fp_EX[31] : 1'b0;
            opC.exp  = (SR_C_fp_EX[63:32] == 32'hFFFFFFFF) ? {3'b001, SR_C_fp_EX[30:23]} : 11'h7FF;
            opC.frac = (SR_C_fp_EX[63:32] == 32'hFFFFFFFF) ? {29'b0, 1'b1, SR_C_fp_EX[22:0]} : 53'h0;
        end else begin
            // Double Precision: Pass through
            opA = '{SR_A_fp_EX[63], {1'b0, SR_A_fp_EX[62:52]}, {1'b1, SR_A_fp_EX[51:0]}};
            opB = '{SR_B_fp_EX[63], {1'b0, SR_B_fp_EX[62:52]}, {1'b1, SR_B_fp_EX[51:0]}};
            opC = '{SR_C_fp_EX[63], {1'b0, SR_C_fp_EX[62:52]}, {1'b1, SR_C_fp_EX[51:0]}};
        end
    end

    logic start_acu, start_fma, start_div;
    logic acu_done,  fma_done,  div_done;
    logic [63:0] acu_res, fma_res, div_res; // Internal cores pack their own 64-bit raw results
    
    // Comparions, Conversions, and Add/Sub Core
    ACU_Core acu_inst (
        .clk(clk), .reset(reset), .start(start_acu), .fmt(fmt_EX),
        .opA(opA), .opB(opB), .rs1_int(rs1_int_EX),
        .FPUCtrl(FPUCtrl), .Funct3(Funct3_EX),
        .result(acu_res), .fflags(fpu_flags_EX), .done(acu_done)
    );
    // Fused Multiply-Add Core (Handles both FMUL and FMA based on control signals)
    FMA_Core fma_inst (
        .clk(clk), .reset(reset), .start(start_fma), .fmt(fmt_EX),
        .opA(opA), .opB(opB), .opC(opC), .FPUCtrl(FPUCtrl), .Funct3(Funct3_EX),
        .result(fma_res), .fflags(fpu_flags_EX), .done(fma_done)
    );

    // Division and Square Root Core (Handles both FDIV and FSQRT based on control signals)
    DIV_SQRT_Core div_inst (
        .clk(clk), .reset(reset), .start(start_div), .fmt(fmt_EX),
        .opA(opA), .opB(opB), .FPUCtrl(FPUCtrl), .Funct3(Funct3_EX),
        .result(div_res), .fflags(fpu_flags_EX), .done(div_done)
    );

    
    typedef enum logic [1:0] { IDLE, BUSY, WRITE_BACK } state_t;
    state_t State;
    
    logic [1:0] active_core; // 00=ACU, 01=FMA, 10=DIV

    // Sequential State Transitions & Register Updates
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            State <= IDLE;
            active_core <= 2'b00;
        end else begin
            case (State)
                IDLE: begin
                    if (FPUCtrl != 5'b11111) begin
                        State <= BUSY;
                        
                        // Lock in which core is active to route the mux later
                        if      (FPUCtrl == 5'b00010 || FPUCtrl[4:2] == 3'b100) active_core <= 2'b01; // FMUL (00010) / FMA (10000..10011)
                        else if (FPUCtrl == 5'b00011 || FPUCtrl == 5'b01011)    active_core <= 2'b10; // FDIV (00011) / FSQRT (01011)
                        else                                                    active_core <= 2'b00; // ACU
                    end
                end
                
                BUSY: begin
                    // Wait for the active core to drop its done flag
                    if ((active_core == 2'b00 && acu_done) || 
                        (active_core == 2'b01 && fma_done) || 
                        (active_core == 2'b10 && div_done)) begin
                        State <= WRITE_BACK;
                    end
                end
                
                WRITE_BACK: begin
                    State <= IDLE;
                end
                
                default: State <= IDLE;
            endcase
        end
    end

    // Combinational Outputs (Stall, Valid, and Start Pulses)
    always_comb begin
        start_acu = 1'b0; start_fma = 1'b0; start_div = 1'b0;
        fpu_stall = 1'b0; fpu_valid = 1'b0;

        case (State)
            IDLE: begin
                if (FPUCtrl != 5'b11111) begin
                    fpu_stall = 1'b1; // Instantly stall main pipeline
                    
                    // Fire a single-cycle start pulse to the correct core
                    if      (FPUCtrl == 5'b00010 || FPUCtrl[4:2] == 3'b100) start_fma = 1'b1;
                    else if (FPUCtrl == 5'b00011 || FPUCtrl == 5'b01011)    start_div = 1'b1;
                    else                                                    start_acu = 1'b1;
                end
            end
            
            BUSY: begin
                fpu_stall = 1'b1; // Keep stalling while core executes
            end
            
            WRITE_BACK: begin
                fpu_stall = 1'b0; // Release pipeline
                fpu_valid = 1'b1; // Signal valid data to write-back
            end

            default: begin
                fpu_stall = 1'b0;
                fpu_valid = 1'b0;
            end
        endcase
    end

    
    logic [63:0] raw_result;
    
    always_comb begin
        raw_result = 64'b0;
        case (active_core)
            2'b00: raw_result = acu_res;
            2'b01: raw_result = fma_res;
            2'b10: raw_result = div_res;
            default: raw_result = 64'b0;
        endcase
        
        // Final NaN-boxing for Single Precision (Format back to ISA spec)
        fpu_result_EX = (!fmt_EX) ? {32'hFFFFFFFF, raw_result[31:0]} : raw_result;
    end

endmodule

