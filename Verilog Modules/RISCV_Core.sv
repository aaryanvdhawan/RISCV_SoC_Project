module RISCV_Core (
    input  logic         clk,
    input  logic         reset,
    input  logic         start,
    
    axi4_if.master       ext_mainmem_bus
);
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
    
    logic [6:0]  opcode;
    
    logic [4:0]  rd_ID, rs1_ID, rs2_ID, 
                 rd_EX, rs1_EX, rs2_EX, 
                 rd_MEM, 
                 rd_WB;
    
    logic [2:0]  funct3_EX;

    logic [31:0] imm_ID, 
                 imm_EX,
                 imm_MEM;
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
    logic [6:0]  funct7;
                 
                 
    
    // Hazard Unit Signals
    logic        stall_IF, stall_ID, stall_EX, flush_ID, flush_EX;
    logic        busy_EX; // New signal to indicate if EX stage is busy
    logic        l1i_stall, l1d_stall; 
    logic [1:0]  forwardA_EX, forwardB_EX;
    logic        mult_div_start; // New signal for RV32M mult/div unit

    // --- AXI4 Bus Instantiations ---
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) axi_l1i_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) axi_l1d_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) axi_bootrom_bus();

    AXI_Interconnect bus_arbiter (
        .clk(clk),
        .reset(reset),
        
        // CPU Masters (Connected as Slaves to the Interconnect)
        .m_l1i(axi_l1i_bus.slave),
        .m_l1d(axi_l1d_bus.slave),
        
        // Memory Slaves (Connected as Masters from the Interconnect)
        .s_bootrom(axi_bootrom_bus.master),
        .s_mainmem(ext_mainmem_bus) // Routes directly out of the core!
    );

    // IF Stage
    assign pc_plus_4_IF = pc_IF + 32'd4;

    assign pc_IF_next = ((branch_EX & zero_EX) | jump_EX) ? pc_target_EX : pc_plus_4_IF;

    // PC Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_IF <= 32'h0;
        end else if (start && !stall_IF) begin
            pc_IF <= pc_IF_next;
        end
        else if (start  && stall_IF) begin
            pc_IF <= pc_IF;
        end

    end
    // assign pc_out = pc_IF;

    // --- 1. L1 Instruction Cache ---
    L1I_Cache l1i_cache (
        .clk(clk),
        .reset(reset),
        
        // Native CPU Interface (Fetch Stage)
        .cpu_pc(pc_IF),
        .cpu_req_valid(start && !global_stall_IF), 
        .cpu_instr_out(instr_IF),
        .cpu_stall(l1i_stall),
        
        // AXI4 Master Interface
        .axi(axi_l1i_bus.master)
    );

    // --- 3. The Boot ROM ---
    BootROM_AXI boot_rom (
        .clk(clk),
        .reset(reset),
        .bus(axi_bootrom_bus.slave)
    );

    // IF/ID Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_ID        <= 32'h0;
            pc_plus_4_ID <= 32'h0;
            instr_ID     <= 32'h0;
        end 
        else if (!stall_ID) begin
            pc_ID        <= pc_IF;
            pc_plus_4_ID <= pc_plus_4_IF;
            instr_ID     <= instr_IF;
        end
        else if (flush_ID) begin
            pc_ID        <= 32'h0;
            pc_plus_4_ID <= 32'h0;
            instr_ID     <= 32'h0;
        end
         else begin
            pc_ID        <= pc_ID;
            pc_plus_4_ID <= pc_plus_4_ID;
            instr_ID     <= instr_ID;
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
        .SW(SW),
        .OUT(OUT),
        .rs1_data(rs1_data_ID),
        .rs2_data(rs2_data_ID)
    );

    // ID/EX Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_EX          <= 32'h0;
            pc_plus_4_EX   <= 32'h0;
            rd_EX          <= 5'h0;
            rs1_EX         <= 5'h0;
            rs2_EX         <= 5'h0;
            imm_EX         <= 32'h0;
            rs1_data_EX    <= 32'h0;
            rs2_data_EX    <= 32'h0;
            RegWrite_EX    <= 1'b0;
            MemWrite_EX    <= 1'b0;
            branch_EX      <= 1'b0;
            aluSrc_EX      <= 1'b0;
            jump_EX        <= 1'b0;
            ALUCtrl_EX     <= 5'b00000;
            ResultSrc_EX   <= 2'b00;
            funct3_EX      <= 3'b000;
        end 
        else if (stall_EX) begin
            pc_EX          <= pc_EX;
            pc_plus_4_EX   <= pc_plus_4_EX;
            rd_EX          <= rd_EX;
            rs1_EX         <= rs1_EX;
            rs2_EX         <= rs2_EX;
            imm_EX         <= imm_EX;
            rs1_data_EX    <= rs1_data_EX;
            rs2_data_EX    <= rs2_data_EX;
            RegWrite_EX    <= RegWrite_EX;
            MemWrite_EX    <= MemWrite_EX;
            branch_EX      <= branch_EX;
            aluSrc_EX      <= aluSrc_EX;
            jump_EX        <= jump_EX;
            ALUCtrl_EX     <= ALUCtrl_EX;
            ResultSrc_EX   <= ResultSrc_EX;
            funct3_EX      <= funct3_EX;
        end
        else if (flush_EX) begin
            pc_EX          <= 32'h0;
            pc_plus_4_EX   <= 32'h0;
            rd_EX          <= 5'h0;
            rs1_EX         <= 5'h0;
            rs2_EX         <= 5'h0;
            imm_EX         <= 32'h0;
            rs1_data_EX    <= 32'h0;
            rs2_data_EX    <= 32'h0;
            RegWrite_EX    <= 1'b0;
            MemWrite_EX    <= 1'b0;
            branch_EX      <= 1'b0;
            aluSrc_EX      <= 1'b0;
            jump_EX        <= 1'b0;
            ALUCtrl_EX     <= 5'b00000;
            ResultSrc_EX   <= 2'b00;
            funct3_EX      <= 3'b000;
        end
        else begin
            pc_EX         <= pc_ID;
            pc_plus_4_EX  <= pc_plus_4_ID;
            rd_EX         <= rd_ID;
            rs1_EX        <= rs1_ID;
            rs2_EX        <= rs2_ID;
            imm_EX        <= imm_ID;
            rs1_data_EX   <= rs1_data_ID;
            rs2_data_EX   <= rs2_data_ID;
            RegWrite_EX   <= RegWrite_ID;
            MemWrite_EX   <= MemWrite_ID;
            branch_EX     <= branch_ID;
            aluSrc_EX     <= aluSrc_ID;
            jump_EX       <= jump_ID;
            ALUCtrl_EX    <= ALUCtrl_ID;
            ResultSrc_EX  <= ResultSrc_ID;
            funct3_EX     <= funct3;
        end
    end

    // Add a flip-flop to remember if we've already started this instruction
    logic math_started;

    always_ff @(posedge clk) begin
        if (reset || flush_EX) begin
            math_started <= 1'b0;
        end else if (!stall_EX) begin
            // When a new instruction moves into EX, reset our tracker
            math_started <= 1'b0;
        end else if (m_ext_start) begin
            // Once we send the start pulse, remember it!
            math_started <= 1'b1;
        end
    end

    // Only trigger the start pulse if we haven't already started it for this instruction
    assign m_ext_start = (ALUCtrl_EX[4]) && !busy_EX && !math_started;

    // EX Stage
    
    // Branch/Jump Target Calculation
    assign pc_target_EX = pc_EX + imm_EX;

    // Forwarding Muxes
    always_comb begin
        case (forwardA_EX)
            2'b00: SR_A_EX   = rs1_data_EX; // No forwarding
            2'b01: SR_A_EX   = ResultWB;    // Forward from WB stage
            2'b10: SR_A_EX   = alu_result_MEM; // Forward from MEM stage
            default: SR_A_EX = rs1_data_EX;
        endcase

        case (forwardB_EX)
            2'b00: SR_B_EX   = rs2_data_EX; // No forwarding
            2'b01: SR_B_EX   = ResultWB;    // Forward from WB stage
            2'b10: SR_B_EX   = alu_result_MEM; // Forward from MEM stage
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
        .zero(zero_EX)
    );

    // --- RV32M Extension Unit ---
        logic [31:0] m_ext_result_EX;
        logic        m_ext_valid;
        
        // Start pulse: Only trigger if it's an M-ext instruction AND we aren't already busy
        logic m_ext_start;
        assign m_ext_start = (ALUCtrl_EX[4]) && !busy_EX; 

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

        // --- Execute Stage Output Mux ---
        logic [31:0] final_execute_result;
        // If ALUCtrl_EX[4] is high, it's an M-Extension instruction. Otherwise, standard ALU.
        assign final_execute_result = ALUCtrl_EX[4] ? (m_ext_valid ? m_ext_result_EX : 32'h0) : alu_result_EX;

    // EX/MEM Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_plus_4_MEM  <= 32'h0;
            rd_MEM         <= 5'h0;
            alu_result_MEM <= 32'h0;
            Write_data_MEM <= 32'h0;
            RegWrite_MEM   <= 1'b0;
            MemWrite_MEM   <= 1'b0;
            ResultSrc_MEM  <= 2'b00;
            imm_MEM        <= 32'h0;
        end 
        else if (!stall_EX) begin 
            pc_plus_4_MEM  <= pc_plus_4_EX;
            rd_MEM         <= rd_EX;
            alu_result_MEM <= final_execute_result; 
            Write_data_MEM <= SR_B_EX;
            RegWrite_MEM   <= RegWrite_EX;
            MemWrite_MEM   <= MemWrite_EX;
            ResultSrc_MEM  <= ResultSrc_EX;
            imm_MEM        <= imm_EX;
        end
        else begin
            pc_plus_4_MEM  <= pc_plus_4_MEM;
            rd_MEM         <= rd_MEM;
            alu_result_MEM <= alu_result_MEM;
            Write_data_MEM <= Write_data_MEM;
            RegWrite_MEM   <= RegWrite_MEM;
            MemWrite_MEM   <= MemWrite_MEM;
            ResultSrc_MEM  <= ResultSrc_MEM;
            imm_MEM        <= imm_MEM;
        end
    end

    // MEM Stage

    // L1 Data Cache
    L1D_Cache l1d_cache (
        .clk(clk),
        .reset(reset),
        
        // Native CPU Interface (Memory Stage)
        .cpu_addr(alu_result_MEM),
        .cpu_wdata(Write_data_MEM),
        .cpu_we(MemWrite_MEM),
        .cpu_wmask(4'b1111), // Assuming Word writes for now; link to CPU byte enables later
        .cpu_req_valid(MemWrite_MEM | ResultSrc_MEM[0]), 
        .cpu_rdata(ReadData_MEM),
        .cpu_stall(l1d_stall),
        
        // AXI4 Master Interface
        .bus(axi_l1d_bus.master)
    );

    // MEM/WB Pipeline Register
    always_ff @(posedge clk) begin
        if (reset || l1d_stall) begin
            pc_plus_4_WB   <= 32'h0;
            rd_WB          <= 5'h0;
            alu_result_WB  <= 32'h0;
            ReadData_WB    <= 32'h0;
            RegWrite_WB    <= 1'b0;
            ResultSrc_WB   <= 2'b00;
            imm_WB         <= 32'h0;
        end else begin
            pc_plus_4_WB   <= pc_plus_4_MEM;
            rd_WB          <= rd_MEM;
            alu_result_WB  <= alu_result_MEM;
            ReadData_WB    <= ReadData_MEM;
            RegWrite_WB    <= RegWrite_MEM;
            ResultSrc_WB   <= ResultSrc_MEM;
            imm_WB         <= imm_MEM;
        end
    end

    // WB Stage
    always_comb begin
        case (ResultSrc_WB)
            2'b00: ResultWB = alu_result_WB;      // ALU result
            2'b01: ResultWB = ReadData_WB;        // Memory data
            2'b10: ResultWB = pc_plus_4_WB;       // PC + 4 (for JAL/JALR)
            2'b11: ResultWB = imm_WB;             // Immediate (for LUI)
            default: ResultWB = alu_result_WB;
        endcase
    end
    
    // Hazard Unit
    HazardUnit hazard_unit (
        .rs1_ID(rs1_ID),
        .rs2_ID(rs2_ID),
        .rd_EX(rd_EX),
        .rs1_EX(rs1_EX),
        .rs2_EX(rs2_EX),
        .PCSrc_EX(branch_EX & zero_EX),
        .ResultSrc_EX(ResultSrc_EX[0]), // Load instruction
        .rd_MEM(rd_MEM),
        .RegWrite_MEM(RegWrite_MEM),
        .rd_WB(rd_WB),
        .RegWrite_WB(RegWrite_WB),
        .busy_EX(busy_EX),
        .l1i_stall(l1i_stall),
        .l1d_stall(l1d_stall),
        .stall_IF(stall_IF),
        .stall_ID(stall_ID),
        .stall_EX(stall_EX),
        .stall_MEM(stall_MEM),
        .flush_ID(flush_ID),
        .flush_EX(flush_EX),
        .forwardA_EX(forwardA_EX),
        .forwardB_EX(forwardB_EX),
        .global_stall_IF(global_stall_IF),
        .global_stall_MEM(global_stall_MEM)
    );
endmodule