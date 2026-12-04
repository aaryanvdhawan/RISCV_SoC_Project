`timescale 1ns/1ps
module RISCV_Core (
    input  logic         clk,
    input  logic         reset,
    input  logic         start,
    
    axi4_if.master       ext_mainmem_bus
);
    localparam NOP = 32'h00000013; // ADDI x0, x0, 0
    // AXI4 Bus Instantiations 
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) l1i_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(64)) l1d_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) bootrom_axi();
    
    logic [31:0] pc_IF, 
                 pc_ID, 
                 pc_EX,
                 
                 pc_plus_4_IF, 
                 pc_plus_4_ID, 
                 pc_plus_4_EX, 
                 pc_plus_4_MEM, 
                 pc_plus_4_WB,
                 
                 pc_target_EX;
    
    logic [31:0] instr_IF, 
                 instr_ID;
    
    logic [6:0]  opcode, opcode_EX;
    
    logic [4:0]  rd_ID, rs1_ID, rs2_ID, rs3_ID,
                 rd_EX, rs1_EX, rs2_EX, rs3_EX,
                 rd_MEM,
                 rd_WB;

    logic [2:0]  funct3_EX, funct3_MEM, funct3_WB;

    logic [31:0] imm_ID, 
                 imm_EX,
                 imm_MEM,
                 imm_WB;
    
    logic [31:0] rs1_data_ID, rs2_data_ID, 
                 rs1_data_EX, rs2_data_EX;
    
    logic [31:0] alu_result_EX, 
                 alu_result_MEM,
                 alu_result_WB;
    
    logic        RegWrite_ID, MemWrite_ID, branch_ID, aluSrc_ID, jump_ID,
                 RegWrite_EX, MemWrite_EX, branch_EX, aluSrc_EX, jump_EX, zero_EX,
                 RegWrite_MEM, MemWrite_MEM,
                 RegWrite_WB;

    logic [2:0]  ResultSrc_ID, 
                 ResultSrc_EX, 
                 ResultSrc_MEM,
                 ResultSrc_WB;

    logic [1:0]  aluOp_ID;
    
    logic [4:0]  ALUCtrl_ID, ALUCtrl_EX;
    logic [4:0]  FPUCtrl_ID, FPUCtrl_EX;

    logic [31:0] SR_A_EX, SR_B_EX, 
                 
                 ResultWB;

    logic [63:0] Write_data_MEM, ReadData_MEM, ReadData_WB ;

    logic [31:0] OperandA, OperandB; 

    logic [2:0]  funct3, ImmSrc_ID;
    logic [6:0]  funct7, funct7_EX;
                 
                 
    
    // Hazard Unit Signals
    logic        stall_IF, stall_ID, stall_EX, stall_MEM, stall_WB, flush_ID, flush_EX, flush_MEM;
    logic        busy_EX; // New signal to indicate if EX stage is busy
    logic        l1i_stall, l1d_stall; 
    logic [1:0]  forwardA_EX, forwardB_EX;
    logic        lt_unsigned_EX; // New signal for unsigned comparison result from ALU
    logic        lt_signed_EX; // New signal for signed comparison result from ALU
    logic branch_taken_EX;
    logic [7:0] cpu_write_strb_MEM; // Pipeline register for write strobe
    logic [63:0] fpu_result_MEM; // Pipeline register for FPU result
    logic [63:0] fpu_ResultWB; // Pipeline register for FPU result in WB stage
    logic fpRegWrite_WB; // Pipeline register for FPU reg write enable in WB
    logic [1:0] forwardA_fp_EX, forwardB_fp_EX, forwardC_fp_EX; // Forwarding control for FPU operands

    

    AXI_Interconnect bus_matrix_inst (
        .clk        (clk),
        .reset      (reset),
        
        // Masters (The L1 Caches)
        .m_l1i      (l1i_axi),
        .m_l1d      (l1d_axi),
        
        // Slaves (Memory targets)
        .s_bootrom  (bootrom_axi),     // Connect to your BootROM module
        .s_mainmem  (ext_mainmem_bus)  // Exits the Core to talk to RAM
    );

    // IF Stage
    assign pc_plus_4_IF = pc_IF + 32'd4;

    // logic pc_redirect;
    // assign pc_redirect = (branch_EX && take_branch) || jump_EX;
    logic PCSrc_EX;
    assign PCSrc_EX = (branch_EX && branch_taken_EX) || jump_EX;

    // PC Next-State Lookahead (shared by PC register and L1I_Cache synchronous SRAM)
    logic [31:0] next_pc_IF;
    always_comb begin
        next_pc_IF = pc_IF;
        if (start) begin
            if (PCSrc_EX) begin
                next_pc_IF = pc_target_EX;
            end
            else if (!stall_IF) begin
                next_pc_IF = pc_plus_4_IF;
            end
        end
    end

    // PC Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_IF <= 32'h0;
        end
        else begin
            pc_IF <= next_pc_IF;
        end
    end

    logic l1_stall;
    logic l1i_bus_fault, l1i_miss_pulse;
    logic l1d_bus_fault, l1d_miss_pulse;
    assign l1_stall = l1i_stall || l1d_stall;
    // --- 1. L1 Instruction Cache ---
    L1I_Cache l1_icache_inst (
        .clk             (clk),
        .reset           (reset),
        
        // CPU Interface
        .cpu_pc          (pc_IF),
        .cpu_next_pc     (next_pc_IF),
        .cpu_req_valid   (1'b1), // Always fetch
        .cache_inv_all   (1'b0), // Connected to FENCE.I in Stage 2.4
        .cpu_instr_out   (instr_IF),
        .cpu_stall       (l1i_stall),
        .cpu_bus_fault   (l1i_bus_fault),
        .perf_miss_pulse (l1i_miss_pulse),

        // AXI4 Interface (Mapping flat ports to SV Interface)
        .m_axi_araddr   (l1i_axi.araddr),
        .m_axi_arlen    (l1i_axi.arlen),
        .m_axi_arvalid  (l1i_axi.arvalid),
        .m_axi_arready  (l1i_axi.arready),
        
        .m_axi_rdata    (l1i_axi.rdata),
        .m_axi_rresp    (l1i_axi.rresp),
        .m_axi_rlast    (l1i_axi.rlast),
        .m_axi_rvalid   (l1i_axi.rvalid),
        .m_axi_rready   (l1i_axi.rready),

        .m_axi_arsize   (l1i_axi.arsize),
        .m_axi_arburst  (l1i_axi.arburst)
    );

    // --- 3. The Boot ROM ---
    BootROM_AXI boot_rom (
        .clk(clk),
        .reset(reset),
        .bus(bootrom_axi.slave)
    );

    // IF/ID Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_ID        <= 32'h0;
            pc_plus_4_ID <= 32'h0;
            instr_ID     <= NOP; // NOP
        end 
        else if (flush_ID) begin
            // Flush 
            pc_ID        <= 32'h0;
            pc_plus_4_ID <= 32'h0;
            instr_ID     <= NOP; // Clear to NOP
        end 
        else if (stall_ID) begin
            // Do Nothing - Hold current values
        end 
        else begin
            pc_ID        <= pc_IF;
            pc_plus_4_ID <= pc_plus_4_IF;
            instr_ID     <= instr_IF;
        end
    end

    // ID Stage
    assign opcode   = instr_ID[6:0];
    assign rd_ID    = instr_ID[11:7];
    assign funct3   = instr_ID[14:12];
    assign rs1_ID   = instr_ID[19:15];
    assign rs2_ID   = instr_ID[24:20];
    assign funct7   = instr_ID[31:25];
    assign rs3_ID   = instr_ID[31:27]; // For future R4-type instructions (e.g., FPU)
     

    // Control Unit
    logic FpRegWrite_ID, fpuOp_ID, fpPrecision_ID;
    logic uses_int_rs1_ID, uses_int_rs2_ID, uses_fp_rs1_ID, uses_fp_rs2_ID, uses_fp_rs3_ID;
    logic        csr_op_valid_ID, csr_use_imm_ID, csr_we_ID;
    logic [1:0]  csr_cmd_ID;
    logic        sys_ecall_ID, sys_ebreak_ID, sys_mret_ID, sys_sret_ID, sys_wfi_ID;
    logic        sys_sfence_vma_ID, sys_fence_i_ID, illegal_instr_ID;
    ControlUnit control_unit (
        .opcode(opcode),
        .funct7(funct7),
        .funct3(funct3),
        .rs1(rs1_ID),
        .rs2(rs2_ID),
        .rd(rd_ID),
        .funct12(instr_ID[31:20]),
        .regWrite(RegWrite_ID),
        .memWrite(MemWrite_ID),
        .branch(branch_ID),
        .aluOp(aluOp_ID),
        .aluSrc(aluSrc_ID),
        .ImmSrc(ImmSrc_ID),
        .ResultSrc(ResultSrc_ID),
        .jump(jump_ID),
        .FpRegWrite(FpRegWrite_ID),
        .fpuOp(fpuOp_ID),
        .fpPrecision(fpPrecision_ID),
        .uses_int_rs1(uses_int_rs1_ID),
        .uses_int_rs2(uses_int_rs2_ID),
        .uses_fp_rs1(uses_fp_rs1_ID),
        .uses_fp_rs2(uses_fp_rs2_ID),
        .uses_fp_rs3(uses_fp_rs3_ID),
        .csr_op_valid(csr_op_valid_ID),
        .csr_cmd(csr_cmd_ID),
        .csr_use_imm(csr_use_imm_ID),
        .csr_we(csr_we_ID),
        .sys_ecall(sys_ecall_ID),
        .sys_ebreak(sys_ebreak_ID),
        .sys_mret(sys_mret_ID),
        .sys_sret(sys_sret_ID),
        .sys_wfi(sys_wfi_ID),
        .sys_sfence_vma(sys_sfence_vma_ID),
        .sys_fence_i(sys_fence_i_ID),
        .illegal_instr(illegal_instr_ID)
    );
    // Stage 2.2/2.3 decoded SYSTEM/illegal & cache fault/perf outputs (connected in Stage 2.4)
    logic _unused_ctrl_stage22;
    assign _unused_ctrl_stage22 = &{1'b0, csr_op_valid_ID, csr_cmd_ID, csr_use_imm_ID, csr_we_ID,
                                    sys_ecall_ID, sys_ebreak_ID, sys_mret_ID, sys_sret_ID,
                                    sys_wfi_ID, sys_sfence_vma_ID, sys_fence_i_ID, illegal_instr_ID,
                                    l1i_bus_fault, l1i_miss_pulse, l1d_bus_fault, l1d_miss_pulse};

    // ALU Control
    ALUControl alu_control (
        .funct7(funct7),
        .funct3(funct3),
        .ALUOp(aluOp_ID),
        .opcode(opcode),
        .fpuOp(fpuOp_ID),
        .ALUCtrl(ALUCtrl_ID),
        .FPUCtrl(FPUCtrl_ID)
    );

    // Suppress register writeback & execution if an OP-FP / FMA encoding is invalid
    logic valid_fpu_op_ID;
    assign valid_fpu_op_ID = fpuOp_ID && (FPUCtrl_ID != 5'b11111);

    // Sign Extend
    SignExtend sign_extend (
        .instr(instr_ID[31:7]),
        .ImmSrc(ImmSrc_ID),
        .imm_out(imm_ID)
    );

    // Register File
    RegFile reg_file (
        .clk(clk),
        .reset(reset),
        .rs1_addr(rs1_ID),
        .rs2_addr(rs2_ID),
        .rd_addr(rd_WB),
        .rd_data(ResultWB),
        .rd_we(RegWrite_WB),
        .rs1_data(rs1_data_ID),
        .rs2_data(rs2_data_ID)
    );

    logic [63:0] fpu_rs1_data_ID, fpu_rs2_data_ID, fpu_rs3_data_ID;
    logic [63:0] fp_ResultWB_final;

    FP_RegFile fp_reg_file (
        .clk(clk),
        .reset(reset),
        .rs1_addr(rs1_ID),
        .rs2_addr(rs2_ID),
        .rs3_addr(rs3_ID),
        .rd_addr(rd_WB),
        .rd_data(fp_ResultWB_final),
        .we(fpRegWrite_WB),
        .rs1_data(fpu_rs1_data_ID),
        .rs2_data(fpu_rs2_data_ID),
        .rs3_data(fpu_rs3_data_ID)
    );

    // --- EX Stage Floating-Point Wires ---
    logic        fpRegWrite_EX;
    logic        fpuOp_EX;
    logic        fpPrecision_EX; // 0 = Single, 1 = Double
    logic [63:0] rs1_data_fp_EX;
    logic [63:0] rs2_data_fp_EX;
    logic [63:0] rs3_data_fp_EX;
    // ID/EX Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_EX           <= 32'h0;
            pc_plus_4_EX    <= 32'h0;
            rd_EX           <= 5'h0;
            rs1_EX          <= 5'h0;
            rs2_EX          <= 5'h0;
            rs3_EX          <= 5'h0;
            imm_EX          <= 32'h0;
            rs1_data_EX     <= 32'h0;
            rs2_data_EX     <= 32'h0;
            RegWrite_EX     <= 1'b0;
            MemWrite_EX     <= 1'b0;
            branch_EX       <= 1'b0;
            aluSrc_EX       <= 1'b0;
            jump_EX         <= 1'b0;
            ALUCtrl_EX      <= 5'b00000;
            FPUCtrl_EX      <= 5'b11111;
            ResultSrc_EX    <= 3'b000;
            funct3_EX       <= 3'b000;
            opcode_EX       <= 7'b0000000;
            funct7_EX       <= 7'b0000000;
            // FPU/FP Register Pipeline
            fpRegWrite_EX   <= 1'b0;
            fpuOp_EX        <= 1'b0;
            rs1_data_fp_EX  <= 64'h0;
            rs2_data_fp_EX  <= 64'h0;
            rs3_data_fp_EX  <= 64'h0;
            fpPrecision_EX  <= 1'b0;
        end
        else if (flush_EX) begin
            pc_EX           <= 32'h0;
            pc_plus_4_EX    <= 32'h0;
            rd_EX           <= 5'h0;
            rs1_EX          <= 5'h0;
            rs2_EX          <= 5'h0;
            rs3_EX          <= 5'h0;
            imm_EX          <= 32'h0;
            rs1_data_EX     <= 32'h0;
            rs2_data_EX     <= 32'h0;
            RegWrite_EX     <= 1'b0;
            MemWrite_EX     <= 1'b0;
            branch_EX       <= 1'b0;
            aluSrc_EX       <= 1'b0;
            jump_EX         <= 1'b0;
            ALUCtrl_EX      <= 5'b00000;
            FPUCtrl_EX      <= 5'b11111;
            ResultSrc_EX    <= 3'b000;
            funct3_EX       <= 3'b000;
            opcode_EX       <= 7'b0000000;
            funct7_EX       <= 7'b0000000;
            // FPU/FP Register Pipeline
            fpRegWrite_EX   <= 1'b0;
            fpuOp_EX        <= 1'b0;
            rs1_data_fp_EX  <= 64'h0;
            rs2_data_fp_EX  <= 64'h0;
            rs3_data_fp_EX  <= 64'h0;
            fpPrecision_EX  <= 1'b0;
        end
        else if (stall_EX) begin
            // Do nothing - hold current values
        end
        else begin
            pc_EX           <= pc_ID;
            pc_plus_4_EX    <= pc_plus_4_ID;
            rd_EX           <= rd_ID;
            rs1_EX          <= rs1_ID;
            rs2_EX          <= rs2_ID;
            rs3_EX          <= rs3_ID;
            imm_EX          <= imm_ID;
            rs1_data_EX     <= rs1_data_ID;
            rs2_data_EX     <= rs2_data_ID;
            RegWrite_EX     <= fpuOp_ID ? (valid_fpu_op_ID && RegWrite_ID) : RegWrite_ID;
            MemWrite_EX     <= MemWrite_ID;
            branch_EX       <= branch_ID;
            aluSrc_EX       <= aluSrc_ID;
            jump_EX         <= jump_ID;
            ALUCtrl_EX      <= ALUCtrl_ID;
            FPUCtrl_EX      <= valid_fpu_op_ID ? FPUCtrl_ID : 5'b11111;
            ResultSrc_EX    <= ResultSrc_ID;
            funct3_EX       <= funct3;
            opcode_EX       <= opcode;
            funct7_EX       <= funct7;
            // FPU/FP Register Pipeline
            fpRegWrite_EX   <= fpuOp_ID ? (valid_fpu_op_ID && FpRegWrite_ID) : FpRegWrite_ID;
            fpuOp_EX        <= valid_fpu_op_ID;
            rs1_data_fp_EX  <= fpu_rs1_data_ID;
            rs2_data_fp_EX  <= fpu_rs2_data_ID;
            rs3_data_fp_EX  <= fpu_rs3_data_ID;
            fpPrecision_EX  <= fpPrecision_ID;
        end
    end

    // EX Stage
    
    // Branch/Jump Target Calculation
    // JALR (7'b1100111) sets PC = (rs1 + imm) & ~1 via alu_result_EX; Branches and JAL set PC = pc_EX + imm_EX
    assign pc_target_EX = (opcode_EX == 7'b1100111) ? {alu_result_EX[31:1], 1'b0} : (pc_EX + imm_EX);

    // MEM Stage
    logic [31:0] Forward_Data_MEM;

    // Forwarding Muxes
    always_comb begin
        case (forwardA_EX)
            2'b00: SR_A_EX   = rs1_data_EX; // No forwarding
            2'b01: SR_A_EX   = ResultWB;    // Forward from WB stage
            2'b10: SR_A_EX   = Forward_Data_MEM; // Forward from MEM stage
            default: SR_A_EX = rs1_data_EX;
        endcase

        case (forwardB_EX)
            2'b00: SR_B_EX   = rs2_data_EX; // No forwarding
            2'b01: SR_B_EX   = ResultWB;    // Forward from WB stage
            2'b10: SR_B_EX   = Forward_Data_MEM; // Forward from MEM stage
            default: SR_B_EX = rs2_data_EX; 
        endcase
    end

    // ALU Operand A/B Muxes (AUIPC uses pc_EX as OperandA)
    assign OperandA = (opcode_EX == 7'b0010111) ? pc_EX : SR_A_EX;
    assign OperandB = aluSrc_EX ? imm_EX : SR_B_EX;

    // ALU
    ALU alu (
        .a(OperandA),
        .b(OperandB),
        .alu_op(ALUCtrl_EX),
        .result(alu_result_EX),
        .lt_signed(lt_signed_EX),
        .lt_unsigned(lt_unsigned_EX),
        .zero(zero_EX)
    );

    // RV32M Instruction Detection
    logic is_rv32m_instr_EX;
    assign is_rv32m_instr_EX = (opcode_EX == 7'b0110011) && (funct7_EX == 7'b0000001);

    // -RV32M Start
    logic m_ext_start; 
    logic m_ext_valid;
    assign m_ext_start = (opcode_EX == 7'b0110011 && funct7_EX == 7'b0000001);

    logic [31:0] m_ext_result_EX;
    // RV32M Unit Instantiation - Multiplication/Divison/Remainder
    RV32M rv32m_unit (
        .clk(clk),
        .reset(reset),
        .start(m_ext_start),     
        .funct3(funct3_EX),
        .rs1(OperandA),
        .rs2(OperandB),
        .result(m_ext_result_EX),
        .busy(busy_EX),
        .valid(m_ext_valid)
    );

    // FPU Forwarding Muxes
    logic [63:0] SR_A_fp_EX, SR_B_fp_EX, SR_C_fp_EX;
    always_comb begin
        case (forwardA_fp_EX)
            2'b00: SR_A_fp_EX = rs1_data_fp_EX;    // No forwarding
            2'b01: SR_A_fp_EX = fp_ResultWB_final; // Forward from WB stage (FPU or FLW/FLD)
            2'b10: SR_A_fp_EX = fpu_result_MEM;    // Forward from MEM stage
            default: SR_A_fp_EX = rs1_data_fp_EX;
        endcase

        case (forwardB_fp_EX)
            2'b00: SR_B_fp_EX = rs2_data_fp_EX;    // No forwarding
            2'b01: SR_B_fp_EX = fp_ResultWB_final; // Forward from WB stage (FPU or FLW/FLD)
            2'b10: SR_B_fp_EX = fpu_result_MEM;    // Forward from MEM stage
            default: SR_B_fp_EX = rs2_data_fp_EX;
        endcase

        case (forwardC_fp_EX)
            2'b00: SR_C_fp_EX = rs3_data_fp_EX;    // No forwarding
            2'b01: SR_C_fp_EX = fp_ResultWB_final; // Forward from WB stage (FPU or FLW/FLD)
            2'b10: SR_C_fp_EX = fpu_result_MEM;    // Forward from MEM stage
            default: SR_C_fp_EX = rs3_data_fp_EX;
        endcase
    end

    // Simplified fcsr stub registers (Option 7B) — ready for full CSR instructions later
    logic [2:0]  frm_csr;
    logic [4:0]  fflags_csr;

    // FPU Instantiation
    logic [63:0] fpu_result_EX;
    logic        fpu_stall;
    logic        fpu_valid;
    logic [4:0]  fpu_flags_EX;

    always_ff @(posedge clk) begin
        if (reset) begin
            frm_csr    <= 3'b000;  // Default RNE (Round to Nearest, ties to Even)
            fflags_csr <= 5'b00000;
        end else if (fpu_valid && !l1_stall) begin
            fflags_csr <= fflags_csr | fpu_flags_EX;
        end
    end

    FPU fpu_unit (
        .clk          (clk),
        .reset        (reset),
        .SR_A_fp_EX   (SR_A_fp_EX),
        .SR_B_fp_EX   (SR_B_fp_EX),
        .SR_C_fp_EX   (SR_C_fp_EX),
        .rs1_int_EX   (SR_A_EX),
        .FPUCtrl      (FPUCtrl_EX),
        .Funct3_EX    (funct3_EX),
        .fmt_EX       (fpPrecision_EX),
        .rs2_subop_EX (rs2_EX[0]),
        .frm_in       (frm_csr),
        .stall_mem    (l1_stall),
        .fpu_result_EX(fpu_result_EX),
        .fpu_stall    (fpu_stall),
        .fpu_valid    (fpu_valid),
        .fpu_flags_EX (fpu_flags_EX)
    );

    // Execute Stage: ALU + RV32M Result Mux
    logic [31:0] final_execute_result;
    assign final_execute_result = (is_rv32m_instr_EX && m_ext_valid) ? m_ext_result_EX : alu_result_EX;
    
    logic [7:0] cpu_write_strb_EX; // Expanded to 8 bits for 64-bit data bus
    always_comb begin
        cpu_write_strb_EX = 8'b00000000; // Default to zero when not writing
        if (MemWrite_EX) begin
            case (funct3_EX)
                3'b000: begin // SB (Store Byte)
                    // Shifts a single byte enable (1) to one of 8 slots
                    cpu_write_strb_EX = 8'b0000_0001 << alu_result_EX[2:0];
                end
                3'b001: begin // SH (Store Halfword)
                    // Shifts a 2-byte enable (3) to slots 0, 2, 4, or 6
                    cpu_write_strb_EX = 8'b0000_0011 << {alu_result_EX[2:1], 1'b0};
                end
                3'b010: begin // SW / FSW (Store Word / Float Single)
                    // Shifts a 4-byte enable (15) to lower (0) or upper (4) half
                    cpu_write_strb_EX = 8'b0000_1111 << {alu_result_EX[2], 2'b00};
                end
                3'b011: begin // SD / FSD (Store Double / Float Double)
                    // Asserts all 8 bytes for a full 64-bit store
                    cpu_write_strb_EX = 8'b1111_1111;
                end
                default: cpu_write_strb_EX = 8'b1111_1111;
            endcase
        end
    end
    
    
    always_comb begin
        case (funct3_EX)
            3'b000:  branch_taken_EX = zero_EX;          // BEQ
            3'b001:  branch_taken_EX = !zero_EX;         // BNE
            3'b100:  branch_taken_EX = lt_signed_EX;     // BLT
            3'b101:  branch_taken_EX = !lt_signed_EX;    // BGE
            3'b110:  branch_taken_EX = lt_unsigned_EX;   // BLTU
            3'b111:  branch_taken_EX = !lt_unsigned_EX;  // BGEU
            default: branch_taken_EX = 1'b0;
        endcase
    end

    // EX/MEM Pipeline Register
    logic fpRegWrite_MEM; // Pipeline register for FPU reg write enable in MEM stage
    always_ff @(posedge clk) begin
        if (reset || flush_MEM) begin
            RegWrite_MEM       <= 1'b0;
            MemWrite_MEM       <= 1'b0;
            ResultSrc_MEM      <= 3'b000;
            rd_MEM             <= 5'd0;
            funct3_MEM         <= 3'b000;
            alu_result_MEM     <= 32'h0;
            Write_data_MEM     <= 64'h0;
            pc_plus_4_MEM      <= 32'h0;
            imm_MEM            <= 32'h0;
            cpu_write_strb_MEM <= 8'h00;
            fpu_result_MEM     <= 64'h0;
            fpRegWrite_MEM     <= 1'b0;
        end
        else if (stall_MEM) begin
            // Freeze everything. In physical hardware, this prevents
            // the control lines to the L1D Cache from "glitching"
            // while the AXI bus is busy.
        end
        else begin
            pc_plus_4_MEM      <= pc_plus_4_EX;
            rd_MEM             <= rd_EX;
            funct3_MEM         <= funct3_EX;
            alu_result_MEM     <= final_execute_result;
            RegWrite_MEM       <= RegWrite_EX;
            MemWrite_MEM       <= MemWrite_EX;
            ResultSrc_MEM      <= ResultSrc_EX;
            imm_MEM            <= imm_EX;
            cpu_write_strb_MEM <= cpu_write_strb_EX;
            fpu_result_MEM     <= fpu_result_EX;
            fpRegWrite_MEM     <= fpRegWrite_EX;

            // Zero-delay lane replication so 64-bit L1D_Cache_64 byte strobes select the exact lane
            if (opcode_EX == 7'b0100111) begin // STORE-FP (FSW / FSD)
                Write_data_MEM <= (funct3_EX == 3'b010) ? {SR_B_fp_EX[31:0], SR_B_fp_EX[31:0]} : SR_B_fp_EX;
            end else begin // Integer Store (SB / SH / SW)
                case (funct3_EX)
                    3'b000:  Write_data_MEM <= {8{SR_B_EX[7:0]}};
                    3'b001:  Write_data_MEM <= {4{SR_B_EX[15:0]}};
                    default: Write_data_MEM <= {SR_B_EX, SR_B_EX};
                endcase
            end
        end
    end

    always_comb begin
        case (ResultSrc_MEM)
            3'b010:  Forward_Data_MEM = pc_plus_4_MEM;        // JAL/JALR
            3'b011:  Forward_Data_MEM = imm_MEM;              // LUI
            3'b100:  Forward_Data_MEM = fpu_result_MEM[31:0]; // Int-destined FPU op (Option 3A)
            default: Forward_Data_MEM = alu_result_MEM;       // ALU result (covers 000 and 001)
        endcase
    end


    // L1 Data Cache
    L1D_Cache_64 l1_dcache_inst (
        .clk             (clk),
        .reset           (reset),
        
        // CPU Interface
        .cpu_req_addr    (alu_result_MEM),
        .cpu_req_valid   (ResultSrc_MEM == 3'b001 || MemWrite_MEM), // High for Loads/Stores
        .cpu_uncacheable (!alu_result_MEM[31]),                     // Uncacheable MMIO below 0x8000_0000
        .cpu_write_en    (MemWrite_MEM),
        .cpu_write_strb  (cpu_write_strb_MEM), // Adjust based on SB/SH/SW decoding logic
        .cpu_write_data  (Write_data_MEM),
        .cpu_read_data   (ReadData_MEM), 
        .dcache_stall    (l1d_stall),
        .cpu_bus_fault   (l1d_bus_fault),
        .perf_miss_pulse (l1d_miss_pulse),

        // AXI4 Interface (Mapping flat ports to SV Interface)
        // AW Channel
        .m_axi_awaddr   (l1d_axi.awaddr),
        .m_axi_awlen    (l1d_axi.awlen),
        .m_axi_awvalid  (l1d_axi.awvalid),
        .m_axi_awready  (l1d_axi.awready),
        // W Channel
        .m_axi_wdata    (l1d_axi.wdata),
        .m_axi_wlast    (l1d_axi.wlast),
        .m_axi_wvalid   (l1d_axi.wvalid),
        .m_axi_wready   (l1d_axi.wready),
        // B Channel
        .m_axi_bresp    (l1d_axi.bresp),
        .m_axi_bvalid   (l1d_axi.bvalid),
        .m_axi_bready   (l1d_axi.bready),
        // AR Channel
        .m_axi_araddr   (l1d_axi.araddr),
        .m_axi_arlen    (l1d_axi.arlen),
        .m_axi_arvalid  (l1d_axi.arvalid),
        .m_axi_arready  (l1d_axi.arready),
        // R Channel
        .m_axi_rdata    (l1d_axi.rdata),
        .m_axi_rresp    (l1d_axi.rresp),
        .m_axi_rlast    (l1d_axi.rlast),
        .m_axi_rvalid   (l1d_axi.rvalid),
        .m_axi_rready   (l1d_axi.rready),

        .m_axi_awsize   (l1d_axi.awsize),
        .m_axi_awburst  (l1d_axi.awburst),
        .m_axi_wstrb    (l1d_axi.wstrb),
        .m_axi_arsize   (l1d_axi.arsize),
        .m_axi_arburst  (l1d_axi.arburst)
    );

    // MEM/WB Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            RegWrite_WB    <= 1'b0;
            ResultSrc_WB   <= 3'b000;
            rd_WB          <= 5'd0;
            funct3_WB      <= 3'b000;
            pc_plus_4_WB   <= 32'h0;
            alu_result_WB  <= 32'h0;
            ReadData_WB    <= 64'h0;
            imm_WB         <= 32'h0;
            fpu_ResultWB   <= 64'h0;
            fpRegWrite_WB  <= 1'b0;
        end
        else if (stall_WB) begin
            // Do nothing - hold current values
        end
        else begin
            // Normal Pipeline Flow
            pc_plus_4_WB   <= pc_plus_4_MEM;
            rd_WB          <= rd_MEM;
            funct3_WB      <= funct3_MEM;
            alu_result_WB  <= alu_result_MEM;
            ReadData_WB    <= ReadData_MEM;
            RegWrite_WB    <= RegWrite_MEM;
            ResultSrc_WB   <= ResultSrc_MEM;
            imm_WB         <= imm_MEM;
            fpu_ResultWB   <= fpu_result_MEM;
            fpRegWrite_WB  <= fpRegWrite_MEM;
        end
    end

    // WB-Stage 64-bit Cache Lane Extraction & NaN-Boxing (Options 2B, 2D, 3A)
    logic [31:0] load_word_WB;
    logic [7:0]  load_byte_WB;
    logic [15:0] load_half_WB;
    logic [31:0] int_load_data_WB;
    logic [63:0] fp_load_data_WB;

    assign load_word_WB = alu_result_WB[2] ? ReadData_WB[63:32] : ReadData_WB[31:0];
    always_comb begin
        case (alu_result_WB[1:0])
            2'b00: load_byte_WB = load_word_WB[7:0];
            2'b01: load_byte_WB = load_word_WB[15:8];
            2'b10: load_byte_WB = load_word_WB[23:16];
            2'b11: load_byte_WB = load_word_WB[31:24];
        endcase
    end
    assign load_half_WB = alu_result_WB[1] ? load_word_WB[31:16] : load_word_WB[15:0];

    always_comb begin
        case (funct3_WB)
            3'b000:  int_load_data_WB = {{24{load_byte_WB[7]}}, load_byte_WB};   // LB
            3'b001:  int_load_data_WB = {{16{load_half_WB[15]}}, load_half_WB};  // LH
            3'b010:  int_load_data_WB = load_word_WB;                            // LW
            3'b100:  int_load_data_WB = {24'b0, load_byte_WB};                   // LBU
            3'b101:  int_load_data_WB = {16'b0, load_half_WB};                   // LHU
            default: int_load_data_WB = load_word_WB;
        endcase
    end

    // FLW (funct3=010): NaN-box 32-bit word into 64-bit FP register; FLD (funct3=011): full 64-bit
    assign fp_load_data_WB   = (funct3_WB == 3'b010) ? {32'hFFFFFFFF, load_word_WB} : ReadData_WB;
    assign fp_ResultWB_final = (ResultSrc_WB == 3'b001) ? fp_load_data_WB : fpu_ResultWB;

    always_comb begin
        case (ResultSrc_WB)
            3'b000:  ResultWB = alu_result_WB;      // ALU / RV32M / AUIPC
            3'b001:  ResultWB = int_load_data_WB;   // Memory Load (LB/LH/LW/LBU/LHU)
            3'b010:  ResultWB = pc_plus_4_WB;       // Jump return
            3'b011:  ResultWB = imm_WB;             // LUI passthrough
            3'b100:  ResultWB = fpu_ResultWB[31:0]; // Int-destined FPU op (FEQ/FLT/FLE, FCVT.W*, FMV.X.W, FCLASS)
            default: ResultWB = alu_result_WB;
        endcase
    end

    // Hazard Unit
    HazardUnit hazard_unit (
        .rs1_ID(rs1_ID),
        .rs2_ID(rs2_ID),
        .rs3_ID(rs3_ID),
        .uses_int_rs1_ID(uses_int_rs1_ID),
        .uses_int_rs2_ID(uses_int_rs2_ID),
        .uses_fp_rs1_ID(uses_fp_rs1_ID),
        .uses_fp_rs2_ID(uses_fp_rs2_ID),
        .uses_fp_rs3_ID(uses_fp_rs3_ID),
        .rd_EX(rd_EX),
        .rs1_EX(rs1_EX),
        .rs2_EX(rs2_EX),
        .rs3_EX(rs3_EX),
        .PCSrc_EX(PCSrc_EX),
        .is_load_EX(ResultSrc_EX == 3'b001),
        .RegWrite_EX(RegWrite_EX),
        .fpRegWrite_EX(fpRegWrite_EX),
        .rd_MEM(rd_MEM),
        .RegWrite_MEM(RegWrite_MEM),
        .fpRegWrite_MEM(fpRegWrite_MEM),
        .rd_WB(rd_WB),
        .RegWrite_WB(RegWrite_WB),
        .fpRegWrite_WB(fpRegWrite_WB),
        .busy_EX(busy_EX),
        .fpu_stall(fpu_stall),
        .l1_stall(l1_stall),
        .stall_IF(stall_IF),
        .stall_ID(stall_ID),
        .stall_EX(stall_EX),
        .stall_MEM(stall_MEM),
        .stall_WB(stall_WB),
        .flush_ID(flush_ID),
        .flush_EX(flush_EX),
        .flush_MEM(flush_MEM),
        .forwardA_EX(forwardA_EX),
        .forwardB_EX(forwardB_EX),
        .forwardA_fp_EX(forwardA_fp_EX),
        .forwardB_fp_EX(forwardB_fp_EX),
        .forwardC_fp_EX(forwardC_fp_EX)
    );
endmodule
