`timescale 1ns/1ps
module SignExtend #(
    parameter OUT_WIDTH = 32      // Output width (e.g., 32 bits)
) (
    input  logic [31:7]      instr,   // Instruction bits [31:7]
    input  logic [2:0]       ImmSrc,  // 3-bit immediate source selector (Expanded)
    output logic [OUT_WIDTH-1:0] imm_out
);

    always_comb begin
        case(ImmSrc)
            // I-Type: [31:20]
            3'b000: imm_out = {{20{instr[31]}}, instr[31:20]}; 
            
            // S-type: [31:25] (high) and [11:7] (low)
            3'b001: imm_out = {{20{instr[31]}}, instr[31:25], instr[11:7]}; 
            
            // B-type: [31], [7], [30:25], [11:8] << 1
            3'b010: imm_out = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0}; 
            
            // J-type: [31], [19:12], [20], [30:21] << 1
            // Note: Bit 20 is at instr[20], but your input only goes to instr[31:7]
            3'b011: imm_out = {{12{instr[31]}}, instr[19:12], instr[20], instr[30:21], 1'b0}; 
            
            // U-type: [31:12] shifted to the upper bits
            3'b100: imm_out = {instr[31:12], 12'b0}; 
            
            default: imm_out = '0; 
        endcase
    end

endmodule
