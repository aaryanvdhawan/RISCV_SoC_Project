`timescale 1ns/1ps
module ControlUnit (
    input  logic [6:0]  opcode,
    input  logic [6:0]  funct7,
    input  logic [2:0]  funct3,
    input  logic [4:0]  rs1,
    input  logic [4:0]  rs2,
    input  logic [4:0]  rd,
    input  logic [11:0] funct12,
    output logic        regWrite,
    output logic        memWrite,
    output logic        branch,
    output logic [1:0]  aluOp,
    output logic        aluSrc,
    output logic [2:0]  ImmSrc,
    output logic [2:0]  ResultSrc,
    output logic        jump,
    output logic        FpRegWrite,
    output logic        fpuOp,
    output logic        fpPrecision, // 0 = Single, 1 = Double (for OP-FP / FMA instructions)
    // Source-register-file usage flags for exact load-use hazard detection
    output logic        uses_int_rs1,
    output logic        uses_int_rs2,
    output logic        uses_fp_rs1,
    output logic        uses_fp_rs2,
    output logic        uses_fp_rs3,
    // SYSTEM / Zicsr / MISC-MEM decode outputs
    output logic        csr_op_valid,   // Valid CSRRW/RS/RC/RWI/RSI/RCI instruction
    output logic [1:0]  csr_cmd,        // 2'b01=RW, 2'b10=RS, 2'b11=RC
    output logic        csr_use_imm,    // 1 = immediate uimm[4:0] (rs1 field), 0 = rs1 register
    output logic        csr_we,         // 1 = writes CSR (RW/RWI always; RS/RC/RSI/RCI iff rs1!=0)
    output logic        sys_ecall,      // ECALL instruction
    output logic        sys_ebreak,     // EBREAK instruction
    output logic        sys_mret,       // MRET instruction
    output logic        sys_sret,       // SRET instruction
    output logic        sys_wfi,        // WFI instruction
    output logic        sys_sfence_vma, // SFENCE.VMA instruction
    output logic        sys_fence_i,    // FENCE.I instruction
    output logic        illegal_instr   // 1 = illegal/unrecognized RV32IMFD+Priv encoding
);

    logic rm_valid;
    assign rm_valid = (funct3 != 3'b101) && (funct3 != 3'b110);

    always_comb begin
        // Standard default assignments to prevent latches
        regWrite       = 1'b0;
        memWrite       = 1'b0;
        branch         = 1'b0;
        aluOp          = 2'b00;
        aluSrc         = 1'b0;
        ImmSrc         = 3'b000;
        ResultSrc      = 3'b000;
        jump           = 1'b0;
        FpRegWrite     = 1'b0;
        fpuOp          = 1'b0;
        fpPrecision    = 1'b0;
        uses_int_rs1   = 1'b0;
        uses_int_rs2   = 1'b0;
        uses_fp_rs1    = 1'b0;
        uses_fp_rs2    = 1'b0;
        uses_fp_rs3    = 1'b0;
        csr_op_valid   = 1'b0;
        csr_cmd        = 2'b00;
        csr_use_imm    = 1'b0;
        csr_we         = 1'b0;
        sys_ecall      = 1'b0;
        sys_ebreak     = 1'b0;
        sys_mret       = 1'b0;
        sys_sret       = 1'b0;
        sys_wfi        = 1'b0;
        sys_sfence_vma = 1'b0;
        sys_fence_i    = 1'b0;
        illegal_instr  = 1'b0;

        case (opcode)
            7'b0110011: begin // R-type (RV32I + RV32M)
                if ((funct7 == 7'b0000000) ||
                    (funct7 == 7'b0000001) ||
                    ((funct7 == 7'b0100000) && (funct3 == 3'b000 || funct3 == 3'b101))) begin
                    regWrite     = 1'b1;
                    aluOp        = 2'b10;
                    uses_int_rs1 = 1'b1;
                    uses_int_rs2 = 1'b1;
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b0000011: begin // Integer Load (LB/LH/LW/LBU/LHU)
                if (funct3 == 3'b000 || funct3 == 3'b001 || funct3 == 3'b010 ||
                    funct3 == 3'b100 || funct3 == 3'b101) begin
                    regWrite     = 1'b1;
                    aluSrc       = 1'b1;
                    ResultSrc    = 3'b001;
                    uses_int_rs1 = 1'b1;
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b0100011: begin // Integer Store (SB/SH/SW)
                if (funct3 == 3'b000 || funct3 == 3'b001 || funct3 == 3'b010) begin
                    memWrite     = 1'b1;
                    aluSrc       = 1'b1;
                    ImmSrc       = 3'b001; // S-type
                    uses_int_rs1 = 1'b1;
                    uses_int_rs2 = 1'b1;
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b1100011: begin // Branch (BEQ/BNE/BLT/BGE/BLTU/BGEU)
                if (funct3 != 3'b010 && funct3 != 3'b011) begin
                    branch       = 1'b1;
                    aluOp        = 2'b01;
                    ImmSrc       = 3'b010; // B-type
                    uses_int_rs1 = 1'b1;
                    uses_int_rs2 = 1'b1;
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b0010011: begin // I-type ALU
                if ((funct3 == 3'b001 && funct7 != 7'b0000000) ||
                    (funct3 == 3'b101 && funct7 != 7'b0000000 && funct7 != 7'b0100000)) begin
                    illegal_instr = 1'b1;
                end else begin
                    regWrite     = 1'b1;
                    aluSrc       = 1'b1;
                    aluOp        = 2'b10;
                    uses_int_rs1 = 1'b1;
                end
            end
            7'b1101111: begin // JAL
                regWrite  = 1'b1;
                jump      = 1'b1;
                ImmSrc    = 3'b011;
                ResultSrc = 3'b010; // J-type
            end
            7'b1100111: begin // JALR
                if (funct3 == 3'b000) begin
                    regWrite     = 1'b1;
                    jump         = 1'b1;
                    aluSrc       = 1'b1;
                    ImmSrc       = 3'b000;
                    ResultSrc    = 3'b010;
                    uses_int_rs1 = 1'b1;
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b0110111: begin // LUI
                regWrite  = 1'b1;
                aluSrc    = 1'b1;
                ImmSrc    = 3'b100;
                ResultSrc = 3'b011; // U-type
            end
            7'b0010111: begin // AUIPC
                regWrite = 1'b1;
                aluSrc   = 1'b1;
                ImmSrc   = 3'b100; // U-type, ResultSrc 000 (ALU)
            end
            7'b0000111: begin // LOAD-FP (FLW, FLD)
                if (funct3 == 3'b010 || funct3 == 3'b011) begin
                    FpRegWrite   = 1'b1;
                    aluSrc       = 1'b1;   // Use ALU to calculate memory address (rs1 + imm)
                    ImmSrc       = 3'b000; // I-type immediate
                    ResultSrc    = 3'b001; // Read from Memory (FLW/FLD precision from funct3 in WB)
                    uses_int_rs1 = 1'b1;   // Base address is in integer rs1
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b0100111: begin // STORE-FP (FSW, FSD)
                if (funct3 == 3'b010 || funct3 == 3'b011) begin
                    memWrite     = 1'b1;
                    aluSrc       = 1'b1;   // Use ALU to calculate memory address
                    ImmSrc       = 3'b001; // S-type immediate
                    uses_int_rs1 = 1'b1;   // Base address is in integer rs1
                    uses_fp_rs2  = 1'b1;   // Store data is in FP rs2
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b1010011: begin // OP-FP (RV32F / RV32D)
                // Only valid formats for RV32FD are 2'b00 (Single) and 2'b01 (Double)
                if (funct7[1] == 1'b0) begin
                    fpPrecision = (funct7[1:0] == 2'b01);
                    case (funct7[6:2])
                        5'b00000, // FADD
                        5'b00001, // FSUB
                        5'b00010, // FMUL
                        5'b00011: begin // FDIV
                            if (rm_valid) begin
                                fpuOp       = 1'b1;
                                FpRegWrite  = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                                uses_fp_rs2 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b00100: begin // FSGNJ / FSGNJN / FSGNJX
                            if (funct3 == 3'b000 || funct3 == 3'b001 || funct3 == 3'b010) begin
                                fpuOp       = 1'b1;
                                FpRegWrite  = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                                uses_fp_rs2 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b00101: begin // FMIN / FMAX
                            if (funct3 == 3'b000 || funct3 == 3'b001) begin
                                fpuOp       = 1'b1;
                                FpRegWrite  = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                                uses_fp_rs2 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b01000: begin // FCVT.S.D (fmt=00, rs2=00001) / FCVT.D.S (fmt=01, rs2=00000)
                            if (rm_valid &&
                                ((funct7[1:0] == 2'b00 && rs2 == 5'b00001) ||
                                 (funct7[1:0] == 2'b01 && rs2 == 5'b00000))) begin
                                fpuOp       = 1'b1;
                                FpRegWrite  = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b01011: begin // FSQRT (rs2 must be 00000)
                            if (rm_valid && (rs2 == 5'b00000)) begin
                                fpuOp       = 1'b1;
                                FpRegWrite  = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b10100: begin // FLE / FLT / FEQ -> Integer rd
                            if (funct3 == 3'b000 || funct3 == 3'b001 || funct3 == 3'b010) begin
                                fpuOp       = 1'b1;
                                regWrite    = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                                uses_fp_rs2 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b11000: begin // FCVT.W(U).S/D -> Integer rd (rs2 in {00000, 00001})
                            if (rm_valid && (rs2[4:1] == 4'b0000)) begin
                                fpuOp       = 1'b1;
                                regWrite    = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b11100: begin // FMV.X.W (000, Single only) / FCLASS.S/D (001)
                            if ((rs2 == 5'b00000) &&
                                ((funct3 == 3'b000 && funct7[1:0] == 2'b00) || (funct3 == 3'b001))) begin
                                fpuOp       = 1'b1;
                                regWrite    = 1'b1;
                                ResultSrc   = 3'b100;
                                uses_fp_rs1 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b11010: begin // FCVT.S/D.W(U) <- Integer rs1 (rs2 in {00000, 00001})
                            if (rm_valid && (rs2[4:1] == 4'b0000)) begin
                                fpuOp        = 1'b1;
                                FpRegWrite   = 1'b1;
                                ResultSrc    = 3'b100;
                                uses_int_rs1 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        5'b11110: begin // FMV.W.X <- Integer rs1 (RV32 Single only)
                            if ((rs2 == 5'b00000) && (funct3 == 3'b000) && (funct7[1:0] == 2'b00)) begin
                                fpuOp        = 1'b1;
                                FpRegWrite   = 1'b1;
                                ResultSrc    = 3'b100;
                                uses_int_rs1 = 1'b1;
                            end else begin
                                illegal_instr = 1'b1;
                            end
                        end
                        default: illegal_instr = 1'b1; // Invalid OP-FP funct5
                    endcase
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b1000011, // FMADD
            7'b1000111, // FMSUB
            7'b1001011, // FNMSUB
            7'b1001111: begin // FNMADD
                if ((funct7[1] == 1'b0) && rm_valid) begin
                    fpuOp       = 1'b1;
                    FpRegWrite  = 1'b1;
                    ResultSrc   = 3'b100; // Route FPU result
                    fpPrecision = (funct7[1:0] == 2'b01);
                    uses_fp_rs1 = 1'b1;
                    uses_fp_rs2 = 1'b1;
                    uses_fp_rs3 = 1'b1;
                end else begin
                    illegal_instr = 1'b1;
                end
            end
            7'b0001111: begin // MISC-MEM (FENCE / FENCE.I)
                case (funct3)
                    3'b000: ; // FENCE (in-order core treats as legal NOP)
                    3'b001: sys_fence_i = 1'b1; // FENCE.I
                    default: illegal_instr = 1'b1;
                endcase
            end
            7'b1110011: begin // SYSTEM (PRIV & Zicsr)
                case (funct3)
                    3'b000: begin
                        if (funct12 == 12'h000 && rs1 == 5'd0 && rd == 5'd0) begin
                            sys_ecall = 1'b1;
                        end else if (funct12 == 12'h001 && rs1 == 5'd0 && rd == 5'd0) begin
                            sys_ebreak = 1'b1;
                        end else if (funct12 == 12'h302 && rs1 == 5'd0 && rd == 5'd0) begin
                            sys_mret = 1'b1;
                        end else if (funct12 == 12'h102 && rs1 == 5'd0 && rd == 5'd0) begin
                            sys_sret = 1'b1;
                        end else if (funct12 == 12'h105 && rs1 == 5'd0 && rd == 5'd0) begin
                            sys_wfi = 1'b1;
                        end else if (funct7 == 7'b0001001 && rd == 5'd0) begin
                            sys_sfence_vma = 1'b1;
                        end else begin
                            illegal_instr = 1'b1;
                        end
                    end
                    3'b001, // CSRRW
                    3'b010, // CSRRS
                    3'b011, // CSRRC
                    3'b101, // CSRRWI
                    3'b110, // CSRRSI
                    3'b111: begin // CSRRCI
                        csr_op_valid = 1'b1;
                        csr_cmd      = funct3[1:0];
                        csr_use_imm  = funct3[2];
                        csr_we       = (funct3[1:0] == 2'b01) || (rs1 != 5'd0);
                        regWrite     = 1'b1;
                        ResultSrc    = 3'b101;
                        uses_int_rs1 = !funct3[2];
                    end
                    default: illegal_instr = 1'b1; // funct3 == 3'b100 is reserved
                endcase
            end
            default: illegal_instr = 1'b1;
        endcase
    end
endmodule
