`timescale 1ns/1ps
module RISCV_Core (
    input  logic         clk,
    input  logic         reset,
    input  logic         start,

    // External Interrupt & Timer Inputs (from CLINT / PLIC)
    input  logic         msip_irq,  // Machine software interrupt pending (CLINT)
    input  logic         mtip_irq,  // Machine timer interrupt pending (CLINT)
    input  logic         meip_irq,  // Machine external interrupt pending (PLIC)
    input  logic         seip_irq,  // Supervisor external interrupt pending (PLIC)
    input  logic [63:0]  mtime_in,  // 64-bit CLINT mtime for RO time/timeh CSRs
    
    axi4_if.master       ext_clint_bus,
    axi4_if.master       ext_plic_bus,
    axi4_if.master       ext_uart_bus,
    axi4_if.master       ext_gpio_bus,
    axi4_if.master       ext_timer_bus,
    axi4_if.master       ext_spi_bus,
    axi4_if.master       ext_mainmem_bus
`ifdef SIMULATION
    ,
    // Simulation-only RVFI-style Commit Port (zero synthesis overhead)
    output logic         rvfi_valid,
    output logic [3:0]   rvfi_hart_id,
    output logic [63:0]  rvfi_order,
    output logic [31:0]  rvfi_insn,
    output logic         rvfi_trap,
    output logic [31:0]  rvfi_trap_cause,
    output logic [1:0]   rvfi_mode,
    output logic [31:0]  rvfi_pc_rdata,
    output logic [31:0]  rvfi_pc_wdata,
    output logic [4:0]   rvfi_rd_addr,
    output logic [63:0]  rvfi_rd_wdata,
    output logic         rvfi_rd_is_fp,
    output logic [31:0]  rvfi_mem_addr,
    output logic [7:0]   rvfi_mem_rmask,
    output logic [7:0]   rvfi_mem_wmask,
    output logic [63:0]  rvfi_mem_rdata,
    output logic [63:0]  rvfi_mem_wdata,
    output logic [31:0]  rvfi_csr_mstatus,
    output logic [4:0]   rvfi_csr_fflags,
    output logic [31:0]  rvfi_csr_satp
`endif
);
    localparam int RVFI_NRET = 1;
    localparam NOP = 32'h00000013; // ADDI x0, x0, 0
    // AXI4 Bus Instantiations 
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) l1i_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) ptw_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(64)) l1d_axi();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) bootrom_axi();

    // Tie off unused write channels of read-only Sv32_PTW AXI4 master
    assign ptw_axi.awaddr  = 32'h0;
    assign ptw_axi.awlen   = 8'd0;
    assign ptw_axi.awsize  = 3'b010;
    assign ptw_axi.awburst = 2'b01;
    assign ptw_axi.awvalid = 1'b0;
    assign ptw_axi.wdata   = 32'h0;
    assign ptw_axi.wstrb   = 4'h0;
    assign ptw_axi.wlast   = 1'b0;
    assign ptw_axi.wvalid  = 1'b0;
    assign ptw_axi.bready  = 1'b1;
    
    logic [31:0] pc_IF, 
                 pc_ID, 
                 pc_EX,
                 pc_MEM,
                 
                 pc_plus_4_IF, 
                 pc_plus_4_ID, 
                 pc_plus_4_EX, 
                 pc_plus_4_MEM, 
                 
                 pc_target_EX;
    
    logic [31:0] instr_IF, 
                 instr_ID,
                 instr_EX,
                 instr_MEM;
    
    logic [6:0]  opcode, opcode_EX;
    
    logic [4:0]  rd_ID, rs1_ID, rs2_ID, rs3_ID,
                 rd_EX, rs1_EX, rs2_EX, rs3_EX,
                 rd_MEM,
                 rd_WB;

    logic [2:0]  funct3_EX, funct3_MEM;

    logic [31:0] imm_ID, 
                 imm_EX,
                 imm_MEM;
    
    logic [31:0] rs1_data_ID, rs2_data_ID, 
                 rs1_data_EX, rs2_data_EX;
    
    logic [31:0] alu_result_EX, 
                 alu_result_MEM;
    
    logic        RegWrite_ID, MemWrite_ID, branch_ID, aluSrc_ID, jump_ID,
                 RegWrite_EX, MemWrite_EX, branch_EX, aluSrc_EX, jump_EX, zero_EX,
                 RegWrite_MEM, MemWrite_MEM,
                 RegWrite_WB;

    logic [2:0]  ResultSrc_ID, 
                 ResultSrc_EX, 
                 ResultSrc_MEM;

    logic [1:0]  aluOp_ID;
    
    logic [4:0]  ALUCtrl_ID, ALUCtrl_EX;
    logic [4:0]  FPUCtrl_ID, FPUCtrl_EX;

    logic [31:0] SR_A_EX, SR_B_EX, 
                 
                 ResultWB;

    logic [63:0] Write_data_MEM, ReadData_MEM_raw, ReadData_MEM;
    logic        uc_done_q, uc_fault_hold_q;
    logic [63:0] uc_rdata_hold_q;

    logic [31:0] OperandA, OperandB; 

    logic [2:0]  funct3, ImmSrc_ID;
    logic [6:0]  funct7, funct7_EX;
                 
                 
    
    // Hazard Unit Signals
    logic        stall_IF, stall_ID, stall_EX, stall_MEM, stall_WB, flush_ID, flush_EX, flush_MEM;
    logic        busy_EX, fpu_stall; // Multi-cycle EX stall signals
    logic        l1i_stall, l1d_stall, l1_stall; 
    logic [1:0]  forwardA_EX, forwardB_EX;
    logic        lt_unsigned_EX; // New signal for unsigned comparison result from ALU
    logic        lt_signed_EX; // New signal for signed comparison result from ALU
    logic branch_taken_EX;
    logic [7:0] cpu_write_strb_MEM; // Pipeline register for write strobe
    logic [63:0] fpu_result_MEM; // Pipeline register for FPU result
    logic fpRegWrite_WB; // Pipeline register for FPU reg write enable in WB
    logic [1:0] forwardA_fp_EX, forwardB_fp_EX, forwardC_fp_EX; // Forwarding control for FPU operands

    // Privileged / Exception / CSR Pipeline Signals
    logic        instr_valid_ID, instr_valid_EX, instr_valid_MEM;
    logic        exc_valid_ID,   exc_valid_EX,   exc_valid_MEM;
    logic [3:0]  exc_cause_ID,   exc_cause_EX,   exc_cause_MEM;
    logic [31:0] exc_tval_ID,    exc_tval_EX,    exc_tval_MEM;

    logic        csr_op_valid_EX, csr_use_imm_EX, csr_we_EX;
    logic [1:0]  csr_cmd_EX;
    logic [11:0] csr_addr_EX;
    logic        sys_ecall_EX, sys_mret_EX, sys_sret_EX, sys_wfi_EX, sys_sfence_vma_EX, sys_fence_i_EX;

    logic        csr_op_valid_MEM, csr_we_MEM;
    logic [1:0]  csr_cmd_MEM;
    logic [11:0] csr_addr_MEM;
    logic [31:0] csr_wdata_MEM;
    logic        sys_ecall_MEM, sys_mret_MEM, sys_sret_MEM, sys_wfi_MEM, sys_sfence_vma_MEM, sys_fence_i_MEM;

    logic        fpu_valid_MEM;
    logic [4:0]  fpu_flags_MEM;

    logic [31:0] csr_rdata_MEM;
    logic        csr_illegal_csr;
    logic [31:0] trap_target_pc_csr, mepc_csr, sepc_csr;
    logic        trap_to_smode_csr;
    logic        irq_pending_csr, irq_to_smode_csr;
    logic [3:0]  irq_cause_csr;
    logic [2:0]  frm_csr;
    logic [1:0]  priv_mode_csr;
    logic [31:0] satp_csr;
    logic        mstatus_sum_csr, mstatus_mxr_csr, mstatus_tvm_csr, mstatus_tw_csr, mstatus_tsr_csr, mstatus_mprv_csr;
    logic [1:0]  mstatus_mpp_csr;

    logic        trap_taken_MEM, trap_is_irq_MEM, trap_flush_MEM;
    logic [3:0]  trap_cause_MEM;
    logic [31:0] trap_tval_MEM, redirect_pc_MEM;
    logic        mret_commit_MEM, sret_commit_MEM, fence_i_commit_MEM, sfence_vma_commit_MEM, csr_commit_MEM;
    logic        fpu_fflags_we_MEM, instret_inc_MEM;

    

    AXI_Interconnect bus_matrix_inst (
        .clk        (clk),
        .reset      (reset),
        
        // Masters (The L1 Caches & Sv32 PTW)
        .m_l1i      (l1i_axi),
        .m_ptw      (ptw_axi),
        .m_l1d      (l1d_axi),
        
        // Slaves (Memory & Peripheral targets)
        .s_bootrom  (bootrom_axi),     // Connect to BootROM module
        .s_clint    (ext_clint_bus),   // Exits Core to CLINT_AXI
        .s_plic     (ext_plic_bus),    // Exits Core to PLIC_AXI
        .s_uart     (ext_uart_bus),    // Exits Core to UART_AXI
        .s_gpio     (ext_gpio_bus),    // Exits Core to GPIO_AXI
        .s_timer    (ext_timer_bus),   // Exits Core to Timer_AXI
        .s_spi      (ext_spi_bus),     // Exits Core to SPI_AXI
        .s_mainmem  (ext_mainmem_bus)  // Exits Core to MainMem / RAM
    );

    // IF Stage
    assign pc_plus_4_IF = pc_IF + 32'd4;

    // logic pc_redirect;
    // assign pc_redirect = (branch_EX && take_branch) || jump_EX;
    logic PCSrc_EX_raw, PCSrc_EX, branch_misalign_EX;
    assign PCSrc_EX_raw       = (branch_EX && branch_taken_EX) || jump_EX;
    assign branch_misalign_EX = PCSrc_EX_raw && (pc_target_EX[1:0] != 2'b00);
    assign PCSrc_EX           = PCSrc_EX_raw && !branch_misalign_EX && !exc_valid_EX;

    // Registered EX -> IF branch/jump redirect (breaks WB/MEM/EX -> ALU -> next_pc_IF -> L1I_Cache path)
    logic        branch_redirect_q;
    logic [31:0] branch_target_q;
    always_ff @(posedge clk) begin
        if (reset) begin
            branch_redirect_q <= 1'b0;
            branch_target_q   <= 32'h0;
        end else if (trap_flush_MEM) begin
            branch_redirect_q <= 1'b0;
        end else if (start) begin
            if (branch_redirect_q) begin
                branch_redirect_q <= 1'b0;
            end else if (PCSrc_EX && !l1_stall && !busy_EX && !fpu_stall) begin
                branch_redirect_q <= 1'b1;
                branch_target_q   <= pc_target_EX;
            end
        end
    end

    // PC Next-State Lookahead (shared by PC register and L1I_Cache synchronous SRAM)
    logic [31:0] next_pc_IF;
    always_comb begin
        next_pc_IF = pc_IF;
        if (start) begin
            if (trap_flush_MEM) begin
                next_pc_IF = redirect_pc_MEM;
            end
            else if (branch_redirect_q) begin
                next_pc_IF = branch_target_q;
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

    logic l1i_bus_fault, l1i_miss_pulse;
    logic l1d_bus_fault_raw, l1d_bus_fault, l1d_miss_pulse;
    assign l1_stall = l1i_stall || l1d_stall;

    // Sv32 Virtual Memory Wires (Split I-TLB & D-TLB + Shared Hardware Sv32_PTW)
    logic        itlb_hit, itlb_miss, itlb_page_fault;
    logic [19:0] itlb_pa_ppn;
    logic        dtlb_hit, dtlb_miss, dtlb_page_fault;
    logic [19:0] dtlb_pa_ppn;

    logic        ptw_itlb_refill_valid, ptw_itlb_page_fault, ptw_itlb_access_fault;
    logic        ptw_dtlb_refill_valid, ptw_dtlb_page_fault, ptw_dtlb_access_fault;
    logic [19:0] ptw_refill_vpn, ptw_refill_ppn;
    logic [8:0]  ptw_refill_asid;
    logic        ptw_refill_superpage, ptw_refill_global;
    logic        ptw_refill_r, ptw_refill_w, ptw_refill_x, ptw_refill_u, ptw_refill_a, ptw_refill_d;
    logic        ptw_busy;

    // Hold latches for 1-cycle PTW fault pulses when IF or MEM is concurrently stalled
    logic        if_ptw_pf_hold_q, if_ptw_af_hold_q;
    logic        mem_ptw_pf_hold_q, mem_ptw_af_hold_q;

    // SFENCE.VMA operands latched into MEM stage
    logic [31:0] sfence_vaddr_MEM;
    logic [8:0]  sfence_asid_MEM;
    wire         sfence_rs1_zero_MEM = (instr_MEM[19:15] == 5'd0);
    wire         sfence_rs2_zero_MEM = (instr_MEM[24:20] == 5'd0);

    always_ff @(posedge clk) begin
        if (reset) begin
            if_ptw_pf_hold_q <= 1'b0;
            if_ptw_af_hold_q <= 1'b0;
        end else if (trap_flush_MEM || branch_redirect_q || !stall_IF) begin
            if_ptw_pf_hold_q <= 1'b0;
            if_ptw_af_hold_q <= 1'b0;
        end else begin
            if (ptw_itlb_page_fault)   if_ptw_pf_hold_q <= 1'b1;
            if (ptw_itlb_access_fault) if_ptw_af_hold_q <= 1'b1;
        end
    end

    wire if_page_fault   = itlb_page_fault || ptw_itlb_page_fault || if_ptw_pf_hold_q;
    wire if_access_fault = l1i_bus_fault   || ptw_itlb_access_fault || if_ptw_af_hold_q;
    wire if_tlb_fault    = if_page_fault   || ptw_itlb_access_fault || if_ptw_af_hold_q;
    wire itlb_req_valid  = start && (pc_IF[1:0] == 2'b00);

    TLB #(
        .ENTRIES (16),
        .IS_ITLB (1'b1)
    ) u_itlb (
        .clk              (clk),
        .reset            (reset),
        .req_valid        (itlb_req_valid),
        .req_is_store     (1'b0),
        .req_va           (pc_IF),
        .satp             (satp_csr),
        .priv_mode        (priv_mode_csr),
        .mstatus_sum      (mstatus_sum_csr),
        .mstatus_mxr      (mstatus_mxr_csr),
        .mstatus_mprv     (mstatus_mprv_csr),
        .mstatus_mpp      (mstatus_mpp_csr),
        .tlb_hit          (itlb_hit),
        .tlb_miss         (itlb_miss),
        .pa_ppn           (itlb_pa_ppn),
        .page_fault       (itlb_page_fault),
        .refill_valid     (ptw_itlb_refill_valid),
        .refill_vpn       (ptw_refill_vpn),
        .refill_asid      (ptw_refill_asid),
        .refill_ppn       (ptw_refill_ppn),
        .refill_superpage (ptw_refill_superpage),
        .refill_global    (ptw_refill_global),
        .refill_r         (ptw_refill_r),
        .refill_w         (ptw_refill_w),
        .refill_x         (ptw_refill_x),
        .refill_u         (ptw_refill_u),
        .refill_a         (ptw_refill_a),
        .refill_d         (ptw_refill_d),
        .sfence_valid     (sfence_vma_commit_MEM),
        .sfence_rs1_zero  (sfence_rs1_zero_MEM),
        .sfence_rs2_zero  (sfence_rs2_zero_MEM),
        .sfence_vaddr     (sfence_vaddr_MEM),
        .sfence_asid      (sfence_asid_MEM)
    );

    // --- 1. L1 Instruction Cache (Zero-Synonym VIPT) ---
    L1I_Cache l1_icache_inst (
        .clk             (clk),
        .reset           (reset),
        
        // CPU Interface (Virtual Index + Physical PPN Tag)
        .cpu_pc          (pc_IF),
        .cpu_next_pc     (next_pc_IF),
        .cpu_pa_ppn      (itlb_pa_ppn),
        .cpu_tlb_hit     (itlb_hit),
        .cpu_page_fault  (if_tlb_fault),
        .cpu_req_valid   (itlb_req_valid),
        .cache_inv_all   (fence_i_commit_MEM),
        .cpu_fetch_line  (),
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

    // IF-stage exception detection (PC Misalign 0 > Instr Page Fault 12 > Instr Access Fault 1)
    logic        if_exc_valid;
    logic [3:0]  if_exc_cause;
    logic [31:0] if_exc_tval;
    assign if_exc_valid = (pc_IF[1:0] != 2'b00) || if_page_fault || if_access_fault;
    assign if_exc_cause = (pc_IF[1:0] != 2'b00) ? 4'd0  :
                          if_page_fault         ? 4'd12 : 4'd1;
    assign if_exc_tval  = pc_IF;

    // IF/ID Pipeline Register
    always_ff @(posedge clk) begin
        if (reset) begin
            pc_ID          <= 32'h0;
            pc_plus_4_ID   <= 32'h0;
            instr_ID       <= NOP;
            instr_valid_ID <= 1'b0;
            exc_valid_ID   <= 1'b0;
            exc_cause_ID   <= 4'd0;
            exc_tval_ID    <= 32'h0;
        end 
        else if (flush_ID || branch_redirect_q) begin
            pc_ID          <= 32'h0;
            pc_plus_4_ID   <= 32'h0;
            instr_ID       <= NOP;
            instr_valid_ID <= 1'b0;
            exc_valid_ID   <= 1'b0;
            exc_cause_ID   <= 4'd0;
            exc_tval_ID    <= 32'h0;
        end 
        else if (stall_ID) begin
            // Do Nothing - Hold current values
        end 
        else begin
            pc_ID          <= pc_IF;
            pc_plus_4_ID   <= pc_plus_4_IF;
            instr_ID       <= if_exc_valid ? NOP : instr_IF;
            instr_valid_ID <= start;
            exc_valid_ID   <= start && if_exc_valid;
            exc_cause_ID   <= if_exc_cause;
            exc_tval_ID    <= if_exc_tval;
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
    // Stage 2.4 unused CSR/VM hook outputs (connected to Step 3 Sv32 TLB/PTW)
    logic _unused_csr_hooks;
    assign _unused_csr_hooks = &{1'b0, trap_to_smode_csr, irq_to_smode_csr, ptw_busy};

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

    // ID-stage exception aggregation (earliest exception wins)
    logic        id_exc_valid;
    logic [3:0]  id_exc_cause;
    logic [31:0] id_exc_tval;
    always_comb begin
        if (exc_valid_ID) begin
            id_exc_valid = 1'b1;
            id_exc_cause = exc_cause_ID;
            id_exc_tval  = exc_tval_ID;
        end else if (instr_valid_ID && (illegal_instr_ID || (fpuOp_ID && !valid_fpu_op_ID))) begin
            id_exc_valid = 1'b1;
            id_exc_cause = 4'd2; // Illegal Instruction
            id_exc_tval  = instr_ID;
        end else if (instr_valid_ID && sys_ebreak_ID) begin
            id_exc_valid = 1'b1;
            id_exc_cause = 4'd3; // Breakpoint
            id_exc_tval  = pc_ID;
        end else begin
            id_exc_valid = 1'b0;
            id_exc_cause = 4'd0;
            id_exc_tval  = 32'h0;
        end
    end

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
            fpRegWrite_EX     <= 1'b0;
            fpuOp_EX          <= 1'b0;
            rs1_data_fp_EX    <= 64'h0;
            rs2_data_fp_EX    <= 64'h0;
            rs3_data_fp_EX    <= 64'h0;
            fpPrecision_EX    <= 1'b0;
            // Privileged / Exception / CSR Pipeline
            instr_EX          <= NOP;
            instr_valid_EX    <= 1'b0;
            exc_valid_EX      <= 1'b0;
            exc_cause_EX      <= 4'd0;
            exc_tval_EX       <= 32'h0;
            csr_op_valid_EX   <= 1'b0;
            csr_cmd_EX        <= 2'b00;
            csr_use_imm_EX    <= 1'b0;
            csr_we_EX         <= 1'b0;
            csr_addr_EX       <= 12'h0;
            sys_ecall_EX      <= 1'b0;
            sys_mret_EX       <= 1'b0;
            sys_sret_EX       <= 1'b0;
            sys_wfi_EX        <= 1'b0;
            sys_sfence_vma_EX <= 1'b0;
            sys_fence_i_EX    <= 1'b0;
        end
        else if (flush_EX) begin
            pc_EX             <= 32'h0;
            pc_plus_4_EX      <= 32'h0;
            rd_EX             <= 5'h0;
            rs1_EX            <= 5'h0;
            rs2_EX            <= 5'h0;
            rs3_EX            <= 5'h0;
            imm_EX            <= 32'h0;
            rs1_data_EX       <= 32'h0;
            rs2_data_EX       <= 32'h0;
            RegWrite_EX       <= 1'b0;
            MemWrite_EX       <= 1'b0;
            branch_EX         <= 1'b0;
            aluSrc_EX         <= 1'b0;
            jump_EX           <= 1'b0;
            ALUCtrl_EX        <= 5'b00000;
            FPUCtrl_EX        <= 5'b11111;
            ResultSrc_EX      <= 3'b000;
            funct3_EX         <= 3'b000;
            opcode_EX         <= 7'b0000000;
            funct7_EX         <= 7'b0000000;
            // FPU/FP Register Pipeline
            fpRegWrite_EX     <= 1'b0;
            fpuOp_EX          <= 1'b0;
            rs1_data_fp_EX    <= 64'h0;
            rs2_data_fp_EX    <= 64'h0;
            rs3_data_fp_EX    <= 64'h0;
            fpPrecision_EX    <= 1'b0;
            // Privileged / Exception / CSR Pipeline
            instr_EX          <= NOP;
            instr_valid_EX    <= 1'b0;
            exc_valid_EX      <= 1'b0;
            exc_cause_EX      <= 4'd0;
            exc_tval_EX       <= 32'h0;
            csr_op_valid_EX   <= 1'b0;
            csr_cmd_EX        <= 2'b00;
            csr_use_imm_EX    <= 1'b0;
            csr_we_EX         <= 1'b0;
            csr_addr_EX       <= 12'h0;
            sys_ecall_EX      <= 1'b0;
            sys_mret_EX       <= 1'b0;
            sys_sret_EX       <= 1'b0;
            sys_wfi_EX        <= 1'b0;
            sys_sfence_vma_EX <= 1'b0;
            sys_fence_i_EX    <= 1'b0;
        end
        else if (stall_EX) begin
            // Do nothing - hold current values
        end
        else begin
            pc_EX             <= pc_ID;
            pc_plus_4_EX      <= pc_plus_4_ID;
            rd_EX             <= rd_ID;
            rs1_EX            <= rs1_ID;
            rs2_EX            <= rs2_ID;
            rs3_EX            <= rs3_ID;
            imm_EX            <= imm_ID;
            rs1_data_EX       <= rs1_data_ID;
            rs2_data_EX       <= rs2_data_ID;
            RegWrite_EX       <= id_exc_valid ? 1'b0 : (fpuOp_ID ? (valid_fpu_op_ID && RegWrite_ID) : RegWrite_ID);
            MemWrite_EX       <= id_exc_valid ? 1'b0 : MemWrite_ID;
            branch_EX         <= id_exc_valid ? 1'b0 : branch_ID;
            aluSrc_EX         <= aluSrc_ID;
            jump_EX           <= id_exc_valid ? 1'b0 : jump_ID;
            ALUCtrl_EX        <= ALUCtrl_ID;
            FPUCtrl_EX        <= (!id_exc_valid && valid_fpu_op_ID) ? FPUCtrl_ID : 5'b11111;
            ResultSrc_EX      <= id_exc_valid ? 3'b000 : ResultSrc_ID;
            funct3_EX         <= funct3;
            opcode_EX         <= opcode;
            funct7_EX         <= funct7;
            // FPU/FP Register Pipeline
            fpRegWrite_EX     <= id_exc_valid ? 1'b0 : (fpuOp_ID ? (valid_fpu_op_ID && FpRegWrite_ID) : FpRegWrite_ID);
            fpuOp_EX          <= !id_exc_valid && valid_fpu_op_ID;
            rs1_data_fp_EX    <= fpu_rs1_data_ID;
            rs2_data_fp_EX    <= fpu_rs2_data_ID;
            rs3_data_fp_EX    <= fpu_rs3_data_ID;
            fpPrecision_EX    <= fpPrecision_ID;
            // Privileged / Exception / CSR Pipeline
            instr_EX          <= instr_ID;
            instr_valid_EX    <= instr_valid_ID;
            exc_valid_EX      <= id_exc_valid;
            exc_cause_EX      <= id_exc_cause;
            exc_tval_EX       <= id_exc_tval;
            csr_op_valid_EX   <= !id_exc_valid && csr_op_valid_ID;
            csr_cmd_EX        <= csr_cmd_ID;
            csr_use_imm_EX    <= csr_use_imm_ID;
            csr_we_EX         <= csr_we_ID;
            csr_addr_EX       <= instr_ID[31:20];
            sys_ecall_EX      <= !id_exc_valid && sys_ecall_ID;
            sys_mret_EX       <= !id_exc_valid && sys_mret_ID;
            sys_sret_EX       <= !id_exc_valid && sys_sret_ID;
            sys_wfi_EX        <= !id_exc_valid && sys_wfi_ID;
            sys_sfence_vma_EX <= !id_exc_valid && sys_sfence_vma_ID;
            sys_fence_i_EX    <= !id_exc_valid && sys_fence_i_ID;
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

    // FPU Instantiation (frm_csr driven by CSR_File; fflags accumulated on non-trapping MEM commit)
    logic [63:0] fpu_result_EX;
    logic        fpu_valid;
    logic [4:0]  fpu_flags_EX;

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

    // EX-stage CSR write operand & Load/Store/Branch Misaligned Exception Check
    logic [31:0] csr_wdata_EX;
    assign csr_wdata_EX = csr_use_imm_EX ? {27'b0, rs1_EX} : SR_A_EX;

    logic is_load_EX, addr_misalign_EX;
    assign is_load_EX = (ResultSrc_EX == 3'b001);
    always_comb begin
        addr_misalign_EX = 1'b0;
        if (is_load_EX || MemWrite_EX) begin
            case (funct3_EX)
                3'b001, 3'b101: addr_misalign_EX = (alu_result_EX[0] != 1'b0);       // LH / LHU / SH
                3'b010:         addr_misalign_EX = (alu_result_EX[1:0] != 2'b00);    // LW / SW / FLW / FSW
                3'b011:         addr_misalign_EX = (alu_result_EX[2:0] != 3'b000);   // FLD / FSD
                default:        addr_misalign_EX = 1'b0;
            endcase
        end
    end

    logic        ex_exc_valid;
    logic [3:0]  ex_exc_cause;
    logic [31:0] ex_exc_tval;
    always_comb begin
        if (exc_valid_EX) begin
            ex_exc_valid = 1'b1;
            ex_exc_cause = exc_cause_EX;
            ex_exc_tval  = exc_tval_EX;
        end else if (instr_valid_EX && branch_misalign_EX) begin
            ex_exc_valid = 1'b1;
            ex_exc_cause = 4'd0; // Instruction Address Misaligned
            ex_exc_tval  = pc_target_EX;
        end else if (instr_valid_EX && addr_misalign_EX) begin
            ex_exc_valid = 1'b1;
            ex_exc_cause = MemWrite_EX ? 4'd6 : 4'd4; // Store / Load Address Misaligned
            ex_exc_tval  = alu_result_EX;
        end else begin
            ex_exc_valid = 1'b0;
            ex_exc_cause = 4'd0;
            ex_exc_tval  = 32'h0;
        end
    end

    // EX/MEM Pipeline Register
    logic fpRegWrite_MEM; // Pipeline register for FPU reg write enable in MEM stage
    always_ff @(posedge clk) begin
        if (reset || flush_MEM) begin
            pc_MEM             <= 32'h0;
            instr_MEM          <= NOP;
            instr_valid_MEM    <= 1'b0;
            exc_valid_MEM      <= 1'b0;
            exc_cause_MEM      <= 4'd0;
            exc_tval_MEM       <= 32'h0;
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
            fpu_valid_MEM      <= 1'b0;
            fpu_flags_MEM      <= 5'b0;
            csr_op_valid_MEM   <= 1'b0;
            csr_cmd_MEM        <= 2'b00;
            csr_we_MEM         <= 1'b0;
            csr_addr_MEM       <= 12'h0;
            csr_wdata_MEM      <= 32'h0;
            sys_ecall_MEM      <= 1'b0;
            sys_mret_MEM       <= 1'b0;
            sys_sret_MEM       <= 1'b0;
            sys_wfi_MEM        <= 1'b0;
            sys_sfence_vma_MEM <= 1'b0;
            sys_fence_i_MEM    <= 1'b0;
            sfence_vaddr_MEM   <= 32'h0;
            sfence_asid_MEM    <= 9'h0;
        end
        else if (stall_MEM) begin
            // Freeze everything. In physical hardware, this prevents
            // the control lines to the L1D Cache from "glitching"
            // while the AXI bus is busy.
        end
        else begin
            pc_MEM             <= pc_EX;
            instr_MEM          <= instr_EX;
            instr_valid_MEM    <= instr_valid_EX;
            exc_valid_MEM      <= ex_exc_valid;
            exc_cause_MEM      <= ex_exc_cause;
            exc_tval_MEM       <= ex_exc_tval;
            pc_plus_4_MEM      <= pc_plus_4_EX;
            rd_MEM             <= rd_EX;
            funct3_MEM         <= funct3_EX;
            alu_result_MEM     <= final_execute_result;
            RegWrite_MEM       <= ex_exc_valid ? 1'b0 : RegWrite_EX;
            MemWrite_MEM       <= ex_exc_valid ? 1'b0 : MemWrite_EX;
            ResultSrc_MEM      <= ex_exc_valid ? 3'b000 : ResultSrc_EX;
            imm_MEM            <= imm_EX;
            cpu_write_strb_MEM <= cpu_write_strb_EX;
            fpu_result_MEM     <= fpu_result_EX;
            fpRegWrite_MEM     <= ex_exc_valid ? 1'b0 : fpRegWrite_EX;
            fpu_valid_MEM      <= !ex_exc_valid && fpu_valid;
            fpu_flags_MEM      <= fpu_flags_EX;
            csr_op_valid_MEM   <= !ex_exc_valid && csr_op_valid_EX;
            csr_cmd_MEM        <= csr_cmd_EX;
            csr_we_MEM         <= csr_we_EX;
            csr_addr_MEM       <= csr_addr_EX;
            csr_wdata_MEM      <= csr_wdata_EX;
            sys_ecall_MEM      <= !ex_exc_valid && sys_ecall_EX;
            sys_mret_MEM       <= !ex_exc_valid && sys_mret_EX;
            sys_sret_MEM       <= !ex_exc_valid && sys_sret_EX;
            sys_wfi_MEM        <= !ex_exc_valid && sys_wfi_EX;
            sys_sfence_vma_MEM <= !ex_exc_valid && sys_sfence_vma_EX;
            sys_fence_i_MEM    <= !ex_exc_valid && sys_fence_i_EX;
            sfence_vaddr_MEM   <= SR_A_EX;
            sfence_asid_MEM    <= SR_B_EX[8:0];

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
            // 3'b101 (CSR read) stalls 1 cycle via is_load_EX and forwards from csr_rdata_WB in WB
            default: Forward_Data_MEM = alu_result_MEM;       // ALU result (covers 000, 001, 101)
        endcase
    end

    // =========================================================================
    // MEM Stage: Single Architectural Commit & Precise Trap Point + CSR_File
    // =========================================================================
    logic priv_illegal_MEM;
    assign priv_illegal_MEM = instr_valid_MEM && !exc_valid_MEM && (
        (sys_mret_MEM       && (priv_mode_csr != 2'b11)) ||
        (sys_sret_MEM       && ((priv_mode_csr == 2'b00) || (priv_mode_csr == 2'b01 && mstatus_tsr_csr))) ||
        (sys_sfence_vma_MEM && ((priv_mode_csr == 2'b00) || (priv_mode_csr == 2'b01 && mstatus_tvm_csr))) ||
        (sys_wfi_MEM        && (priv_mode_csr != 2'b11) && mstatus_tw_csr) ||
        (csr_op_valid_MEM   && csr_illegal_csr)
    );

    logic        sync_exc_MEM;
    logic [3:0]  sync_exc_cause_MEM;
    logic [31:0] sync_exc_tval_MEM;
    wire mem_page_fault   = dtlb_page_fault || ptw_dtlb_page_fault || mem_ptw_pf_hold_q;
    wire mem_access_fault = l1d_bus_fault   || ptw_dtlb_access_fault || mem_ptw_af_hold_q;
    wire mem_tlb_fault    = mem_page_fault  || ptw_dtlb_access_fault || mem_ptw_af_hold_q;

    always_comb begin
        sync_exc_MEM       = 1'b0;
        sync_exc_cause_MEM = 4'd0;
        sync_exc_tval_MEM  = 32'h0;
        if (instr_valid_MEM) begin
            if (exc_valid_MEM) begin
                sync_exc_MEM       = 1'b1;
                sync_exc_cause_MEM = exc_cause_MEM;
                sync_exc_tval_MEM  = exc_tval_MEM;
            end else if (priv_illegal_MEM) begin
                sync_exc_MEM       = 1'b1;
                sync_exc_cause_MEM = 4'd2; // Illegal Instruction (CSR/Priv violation)
                sync_exc_tval_MEM  = instr_MEM;
            end else if (sys_ecall_MEM) begin
                sync_exc_MEM       = 1'b1;
                sync_exc_cause_MEM = (priv_mode_csr == 2'b11) ? 4'd11 :
                                     (priv_mode_csr == 2'b01) ? 4'd9  : 4'd8;
                sync_exc_tval_MEM  = 32'h0;
            end else if (mem_page_fault) begin
                sync_exc_MEM       = 1'b1;
                sync_exc_cause_MEM = MemWrite_MEM ? 4'd15 : 4'd13; // Store / Load Page Fault
                sync_exc_tval_MEM  = alu_result_MEM;
            end else if (mem_access_fault) begin
                sync_exc_MEM       = 1'b1;
                sync_exc_cause_MEM = MemWrite_MEM ? 4'd7 : 4'd5; // Store / Load Access Fault
                sync_exc_tval_MEM  = alu_result_MEM;
            end
        end
    end

    logic irq_take_MEM;
    // Do not interrupt a Load/Store that has already executed its memory/MMIO access in MEM
    assign irq_take_MEM    = irq_pending_csr && instr_valid_MEM && !l1_stall && !sync_exc_MEM && !MemWrite_MEM && (ResultSrc_MEM != 3'b001);
    assign trap_taken_MEM  = !l1_stall && (irq_take_MEM || sync_exc_MEM);
    assign trap_is_irq_MEM = irq_take_MEM;
    assign trap_cause_MEM  = irq_take_MEM ? irq_cause_csr : sync_exc_cause_MEM;
    assign trap_tval_MEM   = irq_take_MEM ? 32'h0 : sync_exc_tval_MEM;

    assign mret_commit_MEM       = !l1_stall && !trap_taken_MEM && instr_valid_MEM && sys_mret_MEM && !priv_illegal_MEM;
    assign sret_commit_MEM       = !l1_stall && !trap_taken_MEM && instr_valid_MEM && sys_sret_MEM && !priv_illegal_MEM;
    assign fence_i_commit_MEM    = !l1_stall && !trap_taken_MEM && instr_valid_MEM && sys_fence_i_MEM;
    assign sfence_vma_commit_MEM = !l1_stall && !trap_taken_MEM && instr_valid_MEM && sys_sfence_vma_MEM && !priv_illegal_MEM;
    assign csr_commit_MEM        = !l1_stall && !trap_taken_MEM && instr_valid_MEM && csr_op_valid_MEM && !csr_illegal_csr;
    assign fpu_fflags_we_MEM     = !l1_stall && !trap_taken_MEM && instr_valid_MEM && fpu_valid_MEM;
    assign instret_inc_MEM       = !l1_stall && !trap_taken_MEM && instr_valid_MEM;

    logic csr_serialize_MEM;
    assign csr_serialize_MEM = csr_commit_MEM && csr_we_MEM && (
        (csr_addr_MEM == 12'h002) || // frm
        (csr_addr_MEM == 12'h003) || // fcsr
        (csr_addr_MEM == 12'h100) || // sstatus
        (csr_addr_MEM == 12'h180) || // satp
        (csr_addr_MEM == 12'h300)    // mstatus
    );

    assign trap_flush_MEM  = trap_taken_MEM || mret_commit_MEM || sret_commit_MEM ||
                             fence_i_commit_MEM || sfence_vma_commit_MEM || csr_serialize_MEM;

    assign redirect_pc_MEM = trap_taken_MEM  ? trap_target_pc_csr :
                             mret_commit_MEM ? mepc_csr :
                             sret_commit_MEM ? sepc_csr :
                                               pc_plus_4_MEM;

    CSR_File csr_file (
        .clk              (clk),
        .reset            (reset),
        .csr_addr         (csr_addr_MEM),
        .csr_req          (instr_valid_MEM && !exc_valid_MEM && csr_op_valid_MEM),
        .csr_we           (csr_we_MEM),
        .csr_cmd          (csr_cmd_MEM),
        .csr_wdata        (csr_wdata_MEM),
        .csr_commit       (csr_commit_MEM),
        .csr_rdata        (csr_rdata_MEM),
        .csr_illegal      (csr_illegal_csr),
        .trap_valid       (trap_taken_MEM),
        .trap_is_irq      (trap_is_irq_MEM),
        .trap_cause       (trap_cause_MEM),
        .trap_pc          (pc_MEM),
        .trap_tval        (trap_tval_MEM),
        .mret_valid       (mret_commit_MEM),
        .sret_valid       (sret_commit_MEM),
        .trap_target_pc   (trap_target_pc_csr),
        .trap_to_smode    (trap_to_smode_csr),
        .mepc_out         (mepc_csr),
        .sepc_out         (sepc_csr),
        .msip_irq         (msip_irq),
        .mtip_irq         (mtip_irq),
        .meip_irq         (meip_irq),
        .seip_irq         (seip_irq),
        .irq_pending      (irq_pending_csr),
        .irq_cause        (irq_cause_csr),
        .irq_to_smode     (irq_to_smode_csr),
        .fpu_fflags_we    (fpu_fflags_we_MEM),
        .fpu_fflags_in    (fpu_flags_MEM),
        .frm_out          (frm_csr),
        .instret_inc      (instret_inc_MEM),
        .l1i_miss_inc     (l1i_miss_pulse),
        .l1d_miss_inc     (l1d_miss_pulse),
        .mtime_in         (mtime_in),
        .priv_mode_out    (priv_mode_csr),
        .satp_out         (satp_csr),
        .mstatus_sum_out  (mstatus_sum_csr),
        .mstatus_mxr_out  (mstatus_mxr_csr),
        .mstatus_tvm_out  (mstatus_tvm_csr),
        .mstatus_tw_out   (mstatus_tw_csr),
        .mstatus_tsr_out  (mstatus_tsr_csr),
        .mstatus_mprv_out (mstatus_mprv_csr),
        .mstatus_mpp_out  (mstatus_mpp_csr)
`ifdef SIMULATION
        ,
        .rvfi_mstatus_out (rvfi_csr_mstatus),
        .rvfi_fflags_out  (rvfi_csr_fflags)
`endif
    );


    // =========================================================================
    // MEM Stage: D-TLB, Shared Sv32_PTW, Uncacheable Hold Latch & VIPT L1D_Cache_64
    // =========================================================================
    wire dtlb_req_valid = (ResultSrc_MEM == 3'b001 || MemWrite_MEM) && !uc_done_q &&
                          instr_valid_MEM && !exc_valid_MEM;

    always_ff @(posedge clk) begin
        if (reset) begin
            mem_ptw_pf_hold_q <= 1'b0;
            mem_ptw_af_hold_q <= 1'b0;
        end else if (!stall_MEM) begin
            mem_ptw_pf_hold_q <= 1'b0;
            mem_ptw_af_hold_q <= 1'b0;
        end else begin
            if (ptw_dtlb_page_fault)   mem_ptw_pf_hold_q <= 1'b1;
            if (ptw_dtlb_access_fault) mem_ptw_af_hold_q <= 1'b1;
        end
    end

    
    TLB #(
        .ENTRIES (16),
        .IS_ITLB (1'b0)
    ) u_dtlb (
        .clk              (clk),
        .reset            (reset),
        .req_valid        (dtlb_req_valid),
        .req_is_store     (MemWrite_MEM),
        .req_va           (alu_result_MEM),
        .satp             (satp_csr),
        .priv_mode        (priv_mode_csr),
        .mstatus_sum      (mstatus_sum_csr),
        .mstatus_mxr      (mstatus_mxr_csr),
        .mstatus_mprv     (mstatus_mprv_csr),
        .mstatus_mpp      (mstatus_mpp_csr),
        .tlb_hit          (dtlb_hit),
        .tlb_miss         (dtlb_miss),
        .pa_ppn           (dtlb_pa_ppn),
        .page_fault       (dtlb_page_fault),
        .refill_valid     (ptw_dtlb_refill_valid),
        .refill_vpn       (ptw_refill_vpn),
        .refill_asid      (ptw_refill_asid),
        .refill_ppn       (ptw_refill_ppn),
        .refill_superpage (ptw_refill_superpage),
        .refill_global    (ptw_refill_global),
        .refill_r         (ptw_refill_r),
        .refill_w         (ptw_refill_w),
        .refill_x         (ptw_refill_x),
        .refill_u         (ptw_refill_u),
        .refill_a         (ptw_refill_a),
        .refill_d         (ptw_refill_d),
        .sfence_valid     (sfence_vma_commit_MEM),
        .sfence_rs1_zero  (sfence_rs1_zero_MEM),
        .sfence_rs2_zero  (sfence_rs2_zero_MEM),
        .sfence_vaddr     (sfence_vaddr_MEM),
        .sfence_asid      (sfence_asid_MEM)
    );

    Sv32_PTW u_ptw (
        .clk               (clk),
        .reset             (reset),
        .itlb_miss         (itlb_miss && !if_ptw_pf_hold_q && !if_ptw_af_hold_q),
        .itlb_va           (pc_IF),
        .itlb_abort        (trap_flush_MEM || branch_redirect_q),
        .itlb_refill_valid (ptw_itlb_refill_valid),
        .itlb_page_fault   (ptw_itlb_page_fault),
        .itlb_access_fault (ptw_itlb_access_fault),
        .dtlb_miss         (dtlb_miss && !mem_ptw_pf_hold_q && !mem_ptw_af_hold_q),
        .dtlb_va           (alu_result_MEM),
        .dtlb_is_store     (MemWrite_MEM),
        .dtlb_refill_valid (ptw_dtlb_refill_valid),
        .dtlb_page_fault   (ptw_dtlb_page_fault),
        .dtlb_access_fault (ptw_dtlb_access_fault),
        .sfence_abort      (sfence_vma_commit_MEM),
        .satp              (satp_csr),
        .priv_mode         (priv_mode_csr),
        .mstatus_sum       (mstatus_sum_csr),
        .mstatus_mxr       (mstatus_mxr_csr),
        .mstatus_mprv      (mstatus_mprv_csr),
        .mstatus_mpp       (mstatus_mpp_csr),
        .refill_vpn        (ptw_refill_vpn),
        .refill_asid       (ptw_refill_asid),
        .refill_ppn        (ptw_refill_ppn),
        .refill_superpage  (ptw_refill_superpage),
        .refill_global     (ptw_refill_global),
        .refill_r          (ptw_refill_r),
        .refill_w          (ptw_refill_w),
        .refill_x          (ptw_refill_x),
        .refill_u          (ptw_refill_u),
        .refill_a          (ptw_refill_a),
        .refill_d          (ptw_refill_d),
        .ptw_busy          (ptw_busy),
        .m_axi_araddr      (ptw_axi.araddr),
        .m_axi_arlen       (ptw_axi.arlen),
        .m_axi_arsize      (ptw_axi.arsize),
        .m_axi_arburst     (ptw_axi.arburst),
        .m_axi_arvalid     (ptw_axi.arvalid),
        .m_axi_arready     (ptw_axi.arready),
        .m_axi_rdata       (ptw_axi.rdata),
        .m_axi_rresp       (ptw_axi.rresp),
        .m_axi_rlast       (ptw_axi.rlast),
        .m_axi_rvalid      (ptw_axi.rvalid),
        .m_axi_rready      (ptw_axi.rready)
    );

    // Strictly-once response hold latch & 1-in-flight bridge for non-blocking L1D_Cache_64
    // (replaced by LSQ in Step 4C.2). Captures any completed L1D response if stall_MEM stays
    // high (e.g. concurrent L1I miss) and suppresses re-issuing cpu_req_valid until MEM advances.
    wire        mem_is_uc_phys = !dtlb_pa_ppn[19]; // Physical address below 0x8000_0000 is uncacheable MMIO
    logic       l1d_req_sent_q;
    logic       l1d_req_ready;
    logic       l1d_resp_valid;
    logic       l1d_resp_is_store_unused;
    logic [2:0] l1d_resp_tag_unused;
    logic [1:0] l1d_axi_arid;
    logic [1:0] l1d_axi_rid_q;
    logic       l1d_mshr_busy_unused;
    logic       l1d_snoop_ready_unused;

    wire l1d_cpu_req_valid = dtlb_req_valid && !l1d_req_sent_q;
    wire l1d_cpu_req_fire  = l1d_cpu_req_valid && dtlb_hit && !mem_tlb_fault && l1d_req_ready;

    always_ff @(posedge clk) begin
        if (reset) begin
            l1d_req_sent_q  <= 1'b0;
            l1d_axi_rid_q   <= 2'd0;
            uc_done_q       <= 1'b0;
            uc_rdata_hold_q <= 64'h0;
            uc_fault_hold_q <= 1'b0;
        end else begin
            if (l1d_axi.arvalid && l1d_axi.arready) begin
                l1d_axi_rid_q <= l1d_axi_arid;
            end

            if (l1d_resp_valid) begin
                l1d_req_sent_q <= 1'b0;
            end else if (l1d_cpu_req_fire) begin
                l1d_req_sent_q <= 1'b1;
            end

            if (!stall_MEM) begin
                uc_done_q <= 1'b0;
            end else if (l1d_resp_valid && !uc_done_q) begin
                uc_done_q       <= 1'b1;
                uc_rdata_hold_q <= ReadData_MEM_raw;
                uc_fault_hold_q <= l1d_bus_fault_raw;
            end
        end
    end

    assign l1d_stall     = dtlb_req_valid && !mem_tlb_fault && !l1d_resp_valid;
    assign ReadData_MEM  = uc_done_q ? uc_rdata_hold_q : ReadData_MEM_raw;
    assign l1d_bus_fault = uc_done_q ? uc_fault_hold_q : l1d_bus_fault_raw;

    logic _unused_l1d_bridge;
    assign _unused_l1d_bridge = &{1'b0, l1d_resp_is_store_unused, l1d_resp_tag_unused,
                                  l1d_mshr_busy_unused, l1d_snoop_ready_unused};

    // L1 Data Cache (Zero-Synonym VIPT, 4-Entry Non-Blocking MSHRs)
    L1D_Cache_64 l1_dcache_inst (
        .clk                (clk),
        .reset              (reset),
        
        // CPU Interface (Virtual Index + Physical PPN Tag)
        .cpu_req_addr       (alu_result_MEM),
        .cpu_pa_ppn         (dtlb_pa_ppn),
        .cpu_tlb_hit        (dtlb_hit),
        .cpu_page_fault     (mem_tlb_fault),
        .cpu_req_valid      (l1d_cpu_req_valid),
        .cpu_uncacheable    (mem_is_uc_phys),
        .cpu_write_en       (MemWrite_MEM),
        .cpu_write_strb     (cpu_write_strb_MEM),
        .cpu_write_data     (Write_data_MEM),
        .cpu_req_tag        (3'd0),
        .cpu_req_ready      (l1d_req_ready),

        // Completion Interface
        .cpu_resp_valid     (l1d_resp_valid),
        .cpu_resp_is_store  (l1d_resp_is_store_unused),
        .cpu_resp_tag       (l1d_resp_tag_unused),
        .cpu_resp_data      (ReadData_MEM_raw),
        .cpu_resp_bus_fault (l1d_bus_fault_raw),

        // Performance, Status & Reserved Snoop Hook
        .perf_miss_pulse    (l1d_miss_pulse),
        .mshr_busy          (l1d_mshr_busy_unused),
        .snoop_inval_valid  (1'b0),
        .snoop_inval_addr   (32'd0),
        .snoop_inval_ready  (l1d_snoop_ready_unused),

        // AXI4 Interface (Mapping flat ports to SV Interface)
        // AW Channel
        .m_axi_awaddr       (l1d_axi.awaddr),
        .m_axi_awlen        (l1d_axi.awlen),
        .m_axi_awvalid      (l1d_axi.awvalid),
        .m_axi_awready      (l1d_axi.awready),
        // W Channel
        .m_axi_wdata        (l1d_axi.wdata),
        .m_axi_wlast        (l1d_axi.wlast),
        .m_axi_wvalid       (l1d_axi.wvalid),
        .m_axi_wready       (l1d_axi.wready),
        // B Channel
        .m_axi_bresp        (l1d_axi.bresp),
        .m_axi_bvalid       (l1d_axi.bvalid),
        .m_axi_bready       (l1d_axi.bready),
        // AR Channel
        .m_axi_arid         (l1d_axi_arid),
        .m_axi_araddr       (l1d_axi.araddr),
        .m_axi_arlen        (l1d_axi.arlen),
        .m_axi_arvalid      (l1d_axi.arvalid),
        .m_axi_arready      (l1d_axi.arready),
        // R Channel
        .m_axi_rid          (l1d_axi_rid_q),
        .m_axi_rdata        (l1d_axi.rdata),
        .m_axi_rresp        (l1d_axi.rresp),
        .m_axi_rlast        (l1d_axi.rlast),
        .m_axi_rvalid       (l1d_axi.rvalid),
        .m_axi_rready       (l1d_axi.rready),

        .m_axi_awsize       (l1d_axi.awsize),
        .m_axi_awburst      (l1d_axi.awburst),
        .m_axi_wstrb        (l1d_axi.wstrb),
        .m_axi_arsize       (l1d_axi.arsize),
        .m_axi_arburst      (l1d_axi.arburst)
    );

    // MEM-Stage 64-bit Cache Lane Extraction, NaN-Boxing & Pre-WB Result Mux
    // Registered directly into ResultWB / fp_ResultWB_final at MEM/WB so WB forwarding is a pure flop output.
    logic [31:0] load_word_MEM;
    logic [7:0]  load_byte_MEM;
    logic [15:0] load_half_MEM;
    logic [31:0] int_load_data_MEM;
    logic [63:0] fp_load_data_MEM;
    logic [31:0] Result_MEM_next;
    logic [63:0] fp_Result_MEM_next;

    assign load_word_MEM = alu_result_MEM[2] ? ReadData_MEM[63:32] : ReadData_MEM[31:0];
    always_comb begin
        case (alu_result_MEM[1:0])
            2'b00: load_byte_MEM = load_word_MEM[7:0];
            2'b01: load_byte_MEM = load_word_MEM[15:8];
            2'b10: load_byte_MEM = load_word_MEM[23:16];
            2'b11: load_byte_MEM = load_word_MEM[31:24];
        endcase
    end
    assign load_half_MEM = alu_result_MEM[1] ? load_word_MEM[31:16] : load_word_MEM[15:0];

    always_comb begin
        case (funct3_MEM)
            3'b000:  int_load_data_MEM = {{24{load_byte_MEM[7]}}, load_byte_MEM};   // LB
            3'b001:  int_load_data_MEM = {{16{load_half_MEM[15]}}, load_half_MEM};  // LH
            3'b010:  int_load_data_MEM = load_word_MEM;                             // LW
            3'b100:  int_load_data_MEM = {24'b0, load_byte_MEM};                    // LBU
            3'b101:  int_load_data_MEM = {16'b0, load_half_MEM};                    // LHU
            default: int_load_data_MEM = load_word_MEM;
        endcase
    end

    // FLW (funct3=010): NaN-box 32-bit word into 64-bit FP register; FLD (funct3=011): full 64-bit
    assign fp_load_data_MEM   = (funct3_MEM == 3'b010) ? {32'hFFFFFFFF, load_word_MEM} : ReadData_MEM;
    assign fp_Result_MEM_next = (ResultSrc_MEM == 3'b001) ? fp_load_data_MEM : fpu_result_MEM;

    always_comb begin
        case (ResultSrc_MEM)
            3'b001:  Result_MEM_next = int_load_data_MEM; // Memory Load (LB/LH/LW/LBU/LHU)
            3'b101:  Result_MEM_next = csr_rdata_MEM;     // CSR read result
            default: Result_MEM_next = Forward_Data_MEM;  // ALU/RV32M/AUIPC, JAL/JALR, LUI, Int-FPU
        endcase
    end

    // MEM/WB Pipeline Register (ResultWB & fp_ResultWB_final are pure flop outputs)
    always_ff @(posedge clk) begin
        if (reset) begin
            RegWrite_WB       <= 1'b0;
            rd_WB             <= 5'd0;
            ResultWB          <= 32'h0;
            fp_ResultWB_final <= 64'h0;
            fpRegWrite_WB     <= 1'b0;
        end
        else if (stall_WB) begin
            // Do nothing - hold current values
        end
        else begin
            // Normal Pipeline Flow (suppress architectural write enables if MEM trapped)
            rd_WB             <= rd_MEM;
            ResultWB          <= Result_MEM_next;
            fp_ResultWB_final <= fp_Result_MEM_next;
            RegWrite_WB       <= trap_taken_MEM ? 1'b0 : RegWrite_MEM;
            fpRegWrite_WB     <= trap_taken_MEM ? 1'b0 : fpRegWrite_MEM;
        end
    end

`ifdef SIMULATION
    // =========================================================================
    // Simulation-Only RVFI Commit Port (1-cycle registered at MEM/WB boundary)
    // =========================================================================
    logic [31:0] rvfi_next_pc_MEM;
    logic [63:0] rvfi_order_q;

    always_ff @(posedge clk) begin
        if (reset || flush_MEM) begin
            rvfi_next_pc_MEM <= 32'h0;
        end else if (!stall_MEM) begin
            rvfi_next_pc_MEM <= PCSrc_EX ? pc_target_EX : pc_plus_4_EX;
        end
    end

    logic        rvfi_fire_MEM;
    logic [7:0]  rvfi_load_rmask_MEM;
    logic [31:0] rvfi_pc_wdata_MEM;

    assign rvfi_fire_MEM = !l1_stall && instr_valid_MEM;

    always_comb begin
        case (funct3_MEM)
            3'b000, 3'b100: rvfi_load_rmask_MEM = 8'h01; // LB / LBU
            3'b001, 3'b101: rvfi_load_rmask_MEM = 8'h03; // LH / LHU
            3'b010:         rvfi_load_rmask_MEM = 8'h0F; // LW / FLW
            3'b011:         rvfi_load_rmask_MEM = 8'hFF; // FLD
            default:        rvfi_load_rmask_MEM = 8'h0F;
        endcase
    end

    assign rvfi_pc_wdata_MEM = trap_taken_MEM  ? trap_target_pc_csr :
                               mret_commit_MEM ? mepc_csr :
                               sret_commit_MEM ? sepc_csr :
                                                 rvfi_next_pc_MEM;

    assign rvfi_hart_id = 4'd0;
    assign rvfi_csr_satp = satp_csr;

    always_ff @(posedge clk) begin
        if (reset) begin
            rvfi_valid      <= 1'b0;
            rvfi_order      <= 64'd0;
            rvfi_order_q    <= 64'd0;
            rvfi_insn       <= 32'h0;
            rvfi_trap       <= 1'b0;
            rvfi_trap_cause <= 32'h0;
            rvfi_mode       <= 2'b11;
            rvfi_pc_rdata   <= 32'h0;
            rvfi_pc_wdata   <= 32'h0;
            rvfi_rd_addr    <= 5'd0;
            rvfi_rd_wdata   <= 64'h0;
            rvfi_rd_is_fp   <= 1'b0;
            rvfi_mem_addr   <= 32'h0;
            rvfi_mem_rmask  <= 8'h0;
            rvfi_mem_wmask  <= 8'h0;
            rvfi_mem_rdata  <= 64'h0;
            rvfi_mem_wdata  <= 64'h0;
        end else if (rvfi_fire_MEM) begin
            rvfi_valid      <= 1'b1;
            rvfi_order      <= rvfi_order_q;
            rvfi_order_q    <= rvfi_order_q + 64'd1;
            rvfi_insn       <= instr_MEM;
            rvfi_trap       <= trap_taken_MEM;
            rvfi_trap_cause <= trap_taken_MEM ? {trap_is_irq_MEM, 27'b0, trap_cause_MEM} : 32'h0;
            rvfi_mode       <= priv_mode_csr;
            rvfi_pc_rdata   <= pc_MEM;
            rvfi_pc_wdata   <= rvfi_pc_wdata_MEM;

            if (!trap_taken_MEM && fpRegWrite_MEM) begin
                rvfi_rd_addr  <= rd_MEM;
                rvfi_rd_wdata <= fp_Result_MEM_next;
                rvfi_rd_is_fp <= 1'b1;
            end else if (!trap_taken_MEM && RegWrite_MEM && (rd_MEM != 5'd0)) begin
                rvfi_rd_addr  <= rd_MEM;
                rvfi_rd_wdata <= {32'h0, Result_MEM_next};
                rvfi_rd_is_fp <= 1'b0;
            end else begin
                rvfi_rd_addr  <= 5'd0;
                rvfi_rd_wdata <= 64'h0;
                rvfi_rd_is_fp <= 1'b0;
            end

            if (!trap_taken_MEM && (ResultSrc_MEM == 3'b001)) begin
                rvfi_mem_addr  <= alu_result_MEM;
                rvfi_mem_rmask <= rvfi_load_rmask_MEM;
                rvfi_mem_wmask <= 8'h0;
                rvfi_mem_rdata <= fpRegWrite_MEM ? fp_load_data_MEM : {32'h0, int_load_data_MEM};
                rvfi_mem_wdata <= 64'h0;
            end else if (!trap_taken_MEM && MemWrite_MEM) begin
                rvfi_mem_addr  <= alu_result_MEM;
                rvfi_mem_rmask <= 8'h0;
                rvfi_mem_wmask <= cpu_write_strb_MEM >> alu_result_MEM[2:0];
                rvfi_mem_rdata <= 64'h0;
                rvfi_mem_wdata <= Write_data_MEM >> {alu_result_MEM[2:0], 3'b000};
            end else begin
                rvfi_mem_addr  <= 32'h0;
                rvfi_mem_rmask <= 8'h0;
                rvfi_mem_wmask <= 8'h0;
                rvfi_mem_rdata <= 64'h0;
                rvfi_mem_wdata <= 64'h0;
            end
        end else begin
            rvfi_valid <= 1'b0;
        end
    end
`endif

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
        .is_load_EX((ResultSrc_EX == 3'b001) || (ResultSrc_EX == 3'b101)),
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
        .trap_flush_MEM(trap_flush_MEM),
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
