module RISCV_Core (
    input  logic         clk,
    input  logic         reset,
    input  logic         start,
    
    axi4_if.master       ext_mainmem_bus
);
    localparam NOP = 32'h00000013; // ADDI x0, x0, 0
    // AXI4 Bus Instantiations 
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) l1i_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) l1d_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) bootrom_axi();
    
    logic [31:0] pc_IF_next, pc_IF, 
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
    
    logic [4:0]  rd_ID, rs1_ID, rs2_ID, 
                 rd_EX, rs1_EX, rs2_EX, 
                 rd_MEM, 
                 rd_WB;
    
    logic [2:0]  funct3_EX;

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

    logic [1:0]  ResultSrc_ID, 
                 ResultSrc_EX, 
                 ResultSrc_MEM,
                 ResultSrc_WB;

    logic [1:0]  aluOp_ID;
    
    logic [4:0]  ALUCtrl_ID, ALUCtrl_EX;

    logic [31:0] SR_A_EX, SR_B_EX, 
                 ReadData_MEM,
                 ReadData_WB, 
                 ResultWB;

    logic [31:0] Write_data_MEM;

    logic [31:0] OperandA, OperandB; 

    logic [2:0]  funct3, ImmSrc_ID;
    logic [6:0]  funct7, funct7_EX;
                 
                 
    
    // Hazard Unit Signals
    logic        stall_IF, stall_ID, stall_EX, stall_MEM, stall_WB, flush_ID, flush_EX, flush_MEM;
    logic        busy_EX; // New signal to indicate if EX stage is busy
    logic        l1i_stall, l1d_stall; 
    logic [1:0]  forwardA_EX, forwardB_EX;
    logic        mult_div_start; // New signal for RV32M mult/div unit
    logic        lt_unsigned_EX; // New signal for unsigned comparison result from ALU
    logic        lt_signed_EX; // New signal for signed comparison result from ALU

    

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
    assign pc_plus_4_IF = pc_IF + 'd4;

    logic take_branch;
    logic pc_redirect;
    assign pc_redirect = (branch_EX && take_branch) || jump_EX;

    // PC Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_IF <= 32'h0; 
        end 
        else if (start) begin
            if (pc_redirect) begin
                pc_IF <= pc_target_EX;
            end 
            else if (!stall_IF) begin
                pc_IF <= pc_plus_4_IF;
            end
        end
    end

    logic l1_stall;
    assign l1_stall = l1i_stall || l1d_stall;
    // --- 1. L1 Instruction Cache ---
    L1I_Cache l1_icache_inst (
        .clk            (clk),
        .reset          (reset),
        
        // CPU Interface
        .cpu_pc         (pc_IF),
        .cpu_req_valid  (1'b1), // Always fetch
        .cpu_instr_out  (instr_IF),
        .cpu_stall      (l1i_stall),

        // AXI4 Interface (Mapping flat ports to SV Interface)
        .m_axi_araddr   (l1i_axi.araddr),
        .m_axi_arlen    (l1i_axi.arlen),
        .m_axi_arvalid  (l1i_axi.arvalid),
        .m_axi_arready  (l1i_axi.arready),
        
        .m_axi_rdata    (l1i_axi.rdata),
        .m_axi_rresp    (2'b00), // Defaulting if not in interface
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
     

    // Control Unit
    ControlUnit control_unit (
        .opcode(opcode),
        .regWrite(RegWrite_ID),
        .memWrite(MemWrite_ID),
        .branch(branch_ID),
        .aluOp(aluOp_ID),
        .aluSrc(aluSrc_ID),
        .ImmSrc(ImmSrc_ID),
        .ResultSrc(ResultSrc_ID),
        .jump(jump_ID)
    );

    // ALU Control
    ALUControl alu_control (
        .funct7(funct7),
        .funct3(funct3),
        .ALUOp(aluOp_ID),
        .opcode(opcode),
        .ALUCtrl(ALUCtrl_ID)
    );

    // Sign Extend
    SignExtend sign_extend (
        .instr(instr_ID[31:7]),
        .ImmSrc(ImmSrc_ID),
        .imm_out(imm_ID)
    );

    // Register File
    PipelineRegFile reg_file (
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

    // ID/EX Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_EX           <= 32'h0;
            pc_plus_4_EX    <= 32'h0;
            rd_EX           <= 5'h0;
            rs1_EX          <= 5'h0;
            rs2_EX          <= 5'h0;
            imm_EX          <= 32'h0;
            rs1_data_EX     <= 32'h0;
            rs2_data_EX     <= 32'h0;
            RegWrite_EX     <= 1'b0;
            MemWrite_EX     <= 1'b0;
            branch_EX       <= 1'b0;
            aluSrc_EX       <= 1'b0;
            jump_EX         <= 1'b0;
            ALUCtrl_EX      <= 5'b00000;
            ResultSrc_EX    <= 2'b00;
            funct3_EX       <= 3'b000;
            opcode_EX       <= 7'b0000000;
            funct7_EX       <= 7'b0000000;
        end 
        else if (flush_EX) begin
            pc_EX           <= 32'h0;
            pc_plus_4_EX    <= 32'h0;
            rd_EX           <= 5'h0;
            rs1_EX          <= 5'h0;
            rs2_EX          <= 5'h0;
            imm_EX          <= 32'h0;
            rs1_data_EX     <= 32'h0;
            rs2_data_EX     <= 32'h0;
            RegWrite_EX     <= 1'b0; 
            MemWrite_EX     <= 1'b0; 
            branch_EX       <= 1'b0;
            aluSrc_EX       <= 1'b0;
            jump_EX         <= 1'b0;
            ALUCtrl_EX      <= 5'b00000;
            ResultSrc_EX    <= 2'b00;
            funct3_EX       <= 3'b000;
            opcode_EX       <= 7'b0000000;
            funct7_EX       <= 7'b0000000;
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
            imm_EX          <= imm_ID;
            rs1_data_EX     <= rs1_data_ID;
            rs2_data_EX     <= rs2_data_ID;
            RegWrite_EX     <= RegWrite_ID;
            MemWrite_EX     <= MemWrite_ID;
            branch_EX       <= branch_ID;
            aluSrc_EX       <= aluSrc_ID;
            jump_EX         <= jump_ID;
            ALUCtrl_EX      <= ALUCtrl_ID;
            ResultSrc_EX    <= ResultSrc_ID;
            funct3_EX       <= funct3;
            opcode_EX       <= opcode;
            funct7_EX       <= funct7;
        end
    end

    // EX Stage
    
    // Branch/Jump Target Calculation
    assign pc_target_EX = pc_EX + imm_EX;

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

    // ALU Operand B Mux
    assign OperandA = SR_A_EX;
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

    // Execute Stage: ALU + RV32M Result Mux
    logic [31:0] final_execute_result;
    assign final_execute_result = (is_rv32m_instr_EX && m_ext_valid) ? m_ext_result_EX : alu_result_EX;
    
    logic [3:0] cpu_write_strb_EX; // New signal for store byte/halfword/word strobes
    always_comb begin
        if (MemWrite_EX) begin
            case (funct3_EX)
                3'b000: begin // SB (Store Byte)
                    case (alu_result_EX[1:0])
                        2'b00: cpu_write_strb_EX = 4'b0001;
                        2'b01: cpu_write_strb_EX = 4'b0010;
                        2'b10: cpu_write_strb_EX = 4'b0100;
                        2'b11: cpu_write_strb_EX = 4'b1000;
                    endcase
                end
                3'b001: begin // SH (Store Halfword)
                    // Aligned to either the lower 16 bits or upper 16 bits
                    cpu_write_strb_EX = (alu_result_EX[1] == 1'b0) ? 4'b0011 : 4'b1100;
                end
                3'b010: begin // SW (Store Word)
                    cpu_write_strb_EX = 4'b1111;
                end
                default: cpu_write_strb_EX = 4'b1111;
            endcase
        end
    end

    always_comb begin
        case (funct3_EX)
            3'b000:  take_branch = zero_EX;             // BEQ (rs1 == rs2)
            3'b001:  take_branch = !zero_EX;            // BNE (rs1 != rs2)
            3'b100:  take_branch = lt_signed_EX;       // BLT (rs1 < rs2) - checks sign bit
            3'b101:  take_branch = !lt_signed_EX;      // BGE (rs1 >= rs2)
            3'b110:  take_branch = lt_unsigned_EX;      // BLTU (Unsigned)
            3'b111:  take_branch = !lt_unsigned_EX;     // BGEU (Unsigned)
            default: take_branch = 1'b0;
        endcase
    end

    logic [3:0] cpu_write_strb_MEM; // Pipeline register for write strobe
    // EX/MEM Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            RegWrite_MEM   <= 1'b0;
            MemWrite_MEM   <= 1'b0;
            ResultSrc_MEM  <= 2'b00;
            rd_MEM         <= 5'd0;
            alu_result_MEM <= 32'h0;
            Write_data_MEM <= 32'h0;
            pc_plus_4_MEM  <= 32'h0;
            imm_MEM        <= 32'h0;
            // NEW: Reset strobes
            cpu_write_strb_MEM <= 4'b0000; 
        end 
        else if (stall_MEM) begin
            // Freeze everything. In physical hardware, this prevents
            // the control lines to the L1D Cache from "glitching" 
            // while the AXI bus is busy.
        end 
        else begin
            pc_plus_4_MEM  <= pc_plus_4_EX;
            rd_MEM         <= rd_EX;
            alu_result_MEM <= final_execute_result; 
            Write_data_MEM <= SR_B_EX; 
            RegWrite_MEM   <= RegWrite_EX;
            MemWrite_MEM   <= MemWrite_EX;
            ResultSrc_MEM  <= ResultSrc_EX;
            imm_MEM        <= imm_EX;
            // NEW: Capture the aligned strobe from Execute
            cpu_write_strb_MEM <= cpu_write_strb_EX; 
        end
    end

    always_comb begin
        case (ResultSrc_MEM)
            2'b10:   Forward_Data_MEM = pc_plus_4_MEM;  // JAL/JALR
            2'b11:   Forward_Data_MEM = imm_MEM;        // LUI
            default: Forward_Data_MEM = alu_result_MEM; // ALU result (covers 00 and 01)
        endcase
    end

    logic ResultSrc_MEM_is_load;
    assign ResultSrc_MEM_is_load = (ResultSrc_MEM == 2'b01);

    // L1 Data Cache
    L1_data_cache l1_dcache_inst (
        .clk            (clk),
        .reset          (reset),
        
        // CPU Interface
        .cpu_req_addr   (alu_result_MEM),
        .cpu_req_valid  (ResultSrc_MEM_is_load || MemWrite_MEM), // High for Loads/Stores
        .cpu_write_en   (MemWrite_MEM),
        .cpu_write_strb (cpu_write_strb_MEM), // Adjust based on SB/SH/SW decoding logic
        .cpu_write_data (Write_data_MEM),
        .cpu_read_data  (ReadData_MEM), 
        .dcache_stall   (l1d_stall),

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
        .m_axi_rresp    (2'b00),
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
            ResultSrc_WB   <= 2'b00;
            rd_WB          <= 5'd0;
            pc_plus_4_WB   <= 32'h0;
            alu_result_WB  <= 32'h0;
            ReadData_WB    <= 32'h0;
            imm_WB         <= 32'h0;
        end 
        else if (stall_WB) begin
            // Do nothing - hold current values 
        end 
        else begin
            // Priority 2: Normal Pipeline Flow
            pc_plus_4_WB   <= pc_plus_4_MEM;
            rd_WB          <= rd_MEM;
            alu_result_WB  <= alu_result_MEM;
            ReadData_WB    <= ReadData_MEM;
            RegWrite_WB    <= RegWrite_MEM;
            ResultSrc_WB   <= ResultSrc_MEM;
            imm_WB         <= imm_MEM;
        end    
    end

    always_comb begin
        case (ResultSrc_WB)
            2'b00:   ResultWB = alu_result_WB;  // ALU
            2'b01:   ResultWB = ReadData_WB;    // Memory
            2'b10:   ResultWB = pc_plus_4_WB;   // Jump return
            2'b11:   ResultWB = imm_WB;         // LUI passthrough
            default: ResultWB = alu_result_WB;
        endcase
    end

    logic branch_taken_EX;
    always_comb begin
        case (funct3_EX)
            3'b000:  branch_taken_EX = zero_EX;           // BEQ
            3'b001:  branch_taken_EX = !zero_EX;          // BNE
            3'b100:  branch_taken_EX = alu_result_EX[0];  // BLT (ALU result is 1 if true)
            3'b101:  branch_taken_EX = !alu_result_EX[0]; // BGE
            3'b110:  branch_taken_EX = alu_result_EX[0];  // BLTU
            3'b111:  branch_taken_EX = !alu_result_EX[0]; // BGEU
            default: branch_taken_EX = 1'b0;
        endcase
    end

    logic PCSrc_EX;
    assign PCSrc_EX = (branch_EX && branch_taken_EX) || jump_EX;
    
    // Hazard Unit
    HazardUnit hazard_unit (
        .rs1_ID(rs1_ID),
        .rs2_ID(rs2_ID),
        .rd_EX(rd_EX),
        .rs1_EX(rs1_EX),
        .rs2_EX(rs2_EX),
        .PCSrc_EX(PCSrc_EX),
        .ResultSrc_EX(ResultSrc_EX[0]), // Load instruction
        .rd_MEM(rd_MEM),
        .RegWrite_MEM(RegWrite_MEM),
        .rd_WB(rd_WB),
        .RegWrite_WB(RegWrite_WB),
        .busy_EX(busy_EX),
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
        .forwardB_EX(forwardB_EX)
    );
endmodule