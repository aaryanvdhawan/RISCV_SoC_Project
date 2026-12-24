`timescale 1ns/1ps

// =============================================================================
// Module: CSR_File
// Description:
//   RISC-V Privileged Specification v1.12 Control and Status Register (CSR)
//   file for RV32IMFD with M/S/U privilege modes, trap delegation, direct and
//   vectored trap entry, MRET/SRET privilege stack restoration, IEEE-754 fcsr,
//   Sv32 satp, and 64-bit Zicntr/HPM performance counters.
// =============================================================================
module CSR_File #(
    parameter logic [31:0] HART_ID = 32'd0 // Hardware thread ID exposed in mhartid
) (
    input  logic        clk,             // System clock (rising-edge triggered)
    input  logic        reset,           // Active-high synchronous reset
    input  logic [1:0]  core_id = 2'd0,  // Multi-core tile ID (upper bits of mhartid)

    // -------------------------------------------------------------------------
    // CSR Read / Write Interface (Zicsr)
    // -------------------------------------------------------------------------
    input  logic [11:0] csr_addr,        // 12-bit CSR address (instr[31:20])
    input  logic        csr_req,         // Combinational CSR access request (for illegal check)
    input  logic        csr_we,          // Combinational CSR write intent (0 for RS/RC with rs1/uimm==0)
    input  logic [1:0]  csr_cmd,         // CSR op: 2'b01=RW, 2'b10=RS, 2'b11=RC
    input  logic [31:0] csr_wdata,       // CSR write operand (rs1 value or zero-extended uimm[4:0])
    input  logic        csr_commit,      // Synchronous commit strobe (performs CSR write on posedge clk)
    output logic [31:0] csr_rdata,       // Combinational read value of addressed CSR
    output logic        csr_illegal,     // Combinational illegal CSR access flag

    // -------------------------------------------------------------------------
    // Trap Entry & Return Interface (MEM Single Commit Point)
    // -------------------------------------------------------------------------
    input  logic        trap_valid,      // Synchronous trap entry strobe (highest priority)
    input  logic        trap_is_irq,     // 1 = interrupt, 0 = synchronous exception
    input  logic [3:0]  trap_cause,      // 4-bit exception or interrupt cause code
    input  logic [31:0] trap_pc,         // Faulting/interrupted instruction PC (saved to mepc/sepc)
    input  logic [31:0] trap_tval,       // Trap value (saved to mtval/stval)
    input  logic        mret_valid,      // Synchronous MRET commit strobe
    input  logic        sret_valid,      // Synchronous SRET commit strobe
    output logic [31:0] trap_target_pc,  // Combinational trap vector target PC (mtvec/stvec)
    output logic        trap_to_smode,   // Combinational flag: trap delegates to S-mode
    output logic [31:0] mepc_out,        // Current mepc value (MRET return target)
    output logic [31:0] sepc_out,        // Current sepc value (SRET return target)

    // -------------------------------------------------------------------------
    // Hardware Interrupt Inputs & Resolved Interrupt Outputs
    // -------------------------------------------------------------------------
    input  logic        msip_irq,        // Machine software interrupt pending (from CLINT)
    input  logic        mtip_irq,        // Machine timer interrupt pending (from CLINT)
    input  logic        meip_irq,        // Machine external interrupt pending (from PLIC)
    input  logic        seip_irq,        // Supervisor external interrupt pending (from PLIC)
    output logic        irq_pending,     // Combinational: enabled pending interrupt exists
    output logic [3:0]  irq_cause,       // Combinational: highest-priority enabled interrupt cause
    output logic        irq_to_smode,    // Combinational: highest-priority interrupt targets S-mode
    output logic        wfi_wake,        // Combinational: |(mip & mie) wake condition for WFI sleep

    // -------------------------------------------------------------------------
    // Floating-Point Control & Status (fcsr / frm / fflags)
    // -------------------------------------------------------------------------
    input  logic        fpu_fflags_we,   // Synchronous strobe to accumulate retiring FPU flags
    input  logic [4:0]  fpu_fflags_in,   // Retiring FPU exception flags {NV, DZ, OF, UF, NX}
    output logic [2:0]  frm_out,         // Current dynamic FP rounding mode (fcsr[7:5])

    // -------------------------------------------------------------------------
    // Performance Counters & External Time
    // -------------------------------------------------------------------------
    input  logic [2:0]  instret_inc,     // Number of retiring instructions [0..4] to add to 64-bit minstret
    input  logic        l1i_miss_inc,    // Increment 64-bit mhpmcounter3 on L1I cache miss
    input  logic        l1d_miss_inc,    // Increment 64-bit mhpmcounter4 on L1D cache miss
    input  logic [63:0] mtime_in,        // External 64-bit CLINT mtime (exposed via RO time/timeh)

    // -------------------------------------------------------------------------
    // Privilege & Virtual Memory Control Outputs
    // -------------------------------------------------------------------------
    output logic [1:0]  priv_mode_out,   // Current privilege mode (2'b00=U, 2'b01=S, 2'b11=M)
    output logic [31:0] satp_out,        // Sv32 address translation register {MODE, ASID, PPN}
    output logic        mstatus_sum_out, // mstatus.SUM (bit 18)
    output logic        mstatus_mxr_out, // mstatus.MXR (bit 19)
    output logic        mstatus_tvm_out, // mstatus.TVM (bit 20)
    output logic        mstatus_tw_out,  // mstatus.TW  (bit 21)
    output logic        mstatus_tsr_out, // mstatus.TSR (bit 22)
    output logic        mstatus_mprv_out,// mstatus.MPRV (bit 17)
    output logic [1:0]  mstatus_mpp_out  // mstatus.MPP (bits 12:11)
`ifdef SIMULATION
    ,
    output logic [31:0] rvfi_mstatus_out,
    output logic [4:0]  rvfi_fflags_out
`endif
);

    // =========================================================================
    // Constants & CSR Addresses
    // =========================================================================
    localparam logic [1:0] PRIV_U = 2'b00; // User privilege mode
    localparam logic [1:0] PRIV_S = 2'b01; // Supervisor privilege mode
    localparam logic [1:0] PRIV_M = 2'b11; // Machine privilege mode

    localparam logic [1:0] CSR_CMD_RW = 2'b01; // CSRRW / CSRRWI
    localparam logic [1:0] CSR_CMD_RS = 2'b10; // CSRRS / CSRRSI
    localparam logic [1:0] CSR_CMD_RC = 2'b11; // CSRRC / CSRRCI

    // MISA: MXL=1 (RV32, [31:30]=01) | U(20) | S(18) | M(12) | I(8) | F(5) | D(3)
    localparam logic [31:0] MISA_VAL       = 32'h4014_1128;
    // Delegatable exceptions: causes 0..9, 12, 13, 15 (excludes M-mode ECALL=11)
    localparam logic [31:0] MEDELEG_MASK   = 32'h0000_B3FF;
    // Delegatable interrupts: S-mode interrupts only (SSIP=1, STIP=5, SEIP=9)
    localparam logic [31:0] MIDELEG_MASK   = 32'h0000_0222;
    // Supported interrupt enable bits: SSIE(1), MSIE(3), STIE(5), MTIE(7), SEIE(9), MEIE(11)
    localparam logic [31:0] MIE_MASK       = 32'h0000_0AAA;
    // Counter-enable bits: CY(0), TM(1), IR(2), HPM3(3), HPM4(4)
    localparam logic [31:0] COUNTEREN_MASK = 32'h0000_001F;

    // User Floating-Point CSRs
    localparam logic [11:0] CSR_FFLAGS        = 12'h001;
    localparam logic [11:0] CSR_FRM           = 12'h002;
    localparam logic [11:0] CSR_FCSR          = 12'h003;

    // Supervisor Trap Setup, Handling & Protection
    localparam logic [11:0] CSR_SSTATUS       = 12'h100;
    localparam logic [11:0] CSR_SIE           = 12'h104;
    localparam logic [11:0] CSR_STVEC         = 12'h105;
    localparam logic [11:0] CSR_SCOUNTEREN    = 12'h106;
    localparam logic [11:0] CSR_SSCRATCH      = 12'h140;
    localparam logic [11:0] CSR_SEPC          = 12'h141;
    localparam logic [11:0] CSR_SCAUSE        = 12'h142;
    localparam logic [11:0] CSR_STVAL         = 12'h143;
    localparam logic [11:0] CSR_SIP           = 12'h144;
    localparam logic [11:0] CSR_SATP          = 12'h180;

    // Machine Trap Setup & Handling
    localparam logic [11:0] CSR_MSTATUS       = 12'h300;
    localparam logic [11:0] CSR_MISA          = 12'h301;
    localparam logic [11:0] CSR_MEDELEG       = 12'h302;
    localparam logic [11:0] CSR_MIDELEG       = 12'h303;
    localparam logic [11:0] CSR_MIE           = 12'h304;
    localparam logic [11:0] CSR_MTVEC         = 12'h305;
    localparam logic [11:0] CSR_MCOUNTEREN    = 12'h306;
    localparam logic [11:0] CSR_MSTATUSH      = 12'h310;
    localparam logic [11:0] CSR_MSCRATCH      = 12'h340;
    localparam logic [11:0] CSR_MEPC          = 12'h341;
    localparam logic [11:0] CSR_MCAUSE        = 12'h342;
    localparam logic [11:0] CSR_MTVAL         = 12'h343;
    localparam logic [11:0] CSR_MIP           = 12'h344;

    // Machine Counters / Timers (RW)
    localparam logic [11:0] CSR_MCYCLE        = 12'hB00;
    localparam logic [11:0] CSR_MINSTRET      = 12'hB02;
    localparam logic [11:0] CSR_MHPMCOUNTER3  = 12'hB03;
    localparam logic [11:0] CSR_MHPMCOUNTER4  = 12'hB04;
    localparam logic [11:0] CSR_MCYCLEH       = 12'hB80;
    localparam logic [11:0] CSR_MINSTRETH     = 12'hB82;
    localparam logic [11:0] CSR_MHPMCOUNTER3H = 12'hB83;
    localparam logic [11:0] CSR_MHPMCOUNTER4H = 12'hB84;

    // Unprivileged Read-Only Counter Shadows
    localparam logic [11:0] CSR_CYCLE         = 12'hC00;
    localparam logic [11:0] CSR_TIME          = 12'hC01;
    localparam logic [11:0] CSR_INSTRET       = 12'hC02;
    localparam logic [11:0] CSR_HPMCOUNTER3   = 12'hC03;
    localparam logic [11:0] CSR_HPMCOUNTER4   = 12'hC04;
    localparam logic [11:0] CSR_CYCLEH        = 12'hC80;
    localparam logic [11:0] CSR_TIMEH         = 12'hC81;
    localparam logic [11:0] CSR_INSTRETH      = 12'hC82;
    localparam logic [11:0] CSR_HPMCOUNTER3H  = 12'hC83;
    localparam logic [11:0] CSR_HPMCOUNTER4H  = 12'hC84;

    // Machine Information Registers (RO)
    localparam logic [11:0] CSR_MVENDORID     = 12'hF11;
    localparam logic [11:0] CSR_MARCHID       = 12'hF12;
    localparam logic [11:0] CSR_MIMPID        = 12'hF13;
    localparam logic [11:0] CSR_MHARTID       = 12'hF14;

    // =========================================================================
    // Architectural CSR Registers
    // =========================================================================
    logic [1:0]  priv_mode_q;

    // Floating-point CSR state
    logic [4:0]  fflags_q;
    logic [2:0]  frm_q;

    // mstatus fields (sstatus is a masked alias)
    logic        mstatus_sie_q;
    logic        mstatus_mie_q;
    logic        mstatus_spie_q;
    logic        mstatus_mpie_q;
    logic        mstatus_spp_q;
    logic [1:0]  mstatus_mpp_q;
    logic [1:0]  mstatus_fs_q;
    logic        mstatus_mprv_q;
    logic        mstatus_sum_q;
    logic        mstatus_mxr_q;
    logic        mstatus_tvm_q;
    logic        mstatus_tw_q;
    logic        mstatus_tsr_q;

    // M-mode trap CSRs
    logic [31:0] medeleg_q;
    logic [31:0] mideleg_q;
    logic [31:0] mie_q;
    logic [31:0] mtvec_q;
    logic [31:0] mcounteren_q;
    logic [31:0] mscratch_q;
    logic [31:0] mepc_q;
    logic [31:0] mcause_q;
    logic [31:0] mtval_q;

    // Software-writable interrupt pending bits (SSIP, STIP, SEIP_sw)
    logic        mip_ssip_q;
    logic        mip_stip_q;
    logic        mip_seip_sw_q;

    // S-mode trap & VM CSRs
    logic [31:0] stvec_q;
    logic [31:0] scounteren_q;
    logic [31:0] sscratch_q;
    logic [31:0] sepc_q;
    logic [31:0] scause_q;
    logic [31:0] stval_q;
    logic [31:0] satp_q;

    // 64-bit Performance Counters
    logic [63:0] mcycle_q;
    logic [63:0] minstret_q;
    logic [63:0] mhpmcounter3_q;
    logic [63:0] mhpmcounter4_q;

    // =========================================================================
    // Composed Status & Interrupt Views
    // =========================================================================
    logic        mstatus_sd;
    logic [31:0] mstatus_val;
    logic [31:0] sstatus_val;
    logic [31:0] mip_val;
    logic [31:0] sip_val;
    logic [31:0] sie_val;

    assign mstatus_sd = (mstatus_fs_q == 2'b11);

    assign mstatus_val = {
        mstatus_sd,       // [31]    SD
        8'b0,             // [30:23] WPRI
        mstatus_tsr_q,    // [22]    TSR
        mstatus_tw_q,     // [21]    TW
        mstatus_tvm_q,    // [20]    TVM
        mstatus_mxr_q,    // [19]    MXR
        mstatus_sum_q,    // [18]    SUM
        mstatus_mprv_q,   // [17]    MPRV
        2'b00,            // [16:15] XS (read-only 0)
        mstatus_fs_q,     // [14:13] FS
        mstatus_mpp_q,    // [12:11] MPP
        2'b00,            // [10:9]  VS (read-only 0)
        mstatus_spp_q,    // [8]     SPP
        mstatus_mpie_q,   // [7]     MPIE
        1'b0,             // [6]     UBE (little-endian)
        mstatus_spie_q,   // [5]     SPIE
        1'b0,             // [4]     WPRI
        mstatus_mie_q,    // [3]     MIE
        1'b0,             // [2]     WPRI
        mstatus_sie_q,    // [1]     SIE
        1'b0              // [0]     WPRI
    };

    // sstatus exposes SD[31], MXR[19], SUM[18], FS[14:13], SPP[8], SPIE[5], SIE[1]
    assign sstatus_val = mstatus_val & 32'h800C_6122;

    assign mip_val = {
        20'b0,
        meip_irq,                    // [11] MEIP (HW RO)
        1'b0,                        // [10]
        (seip_irq | mip_seip_sw_q),  // [9]  SEIP (HW | SW)
        1'b0,                        // [8]
        mtip_irq,                    // [7]  MTIP (HW RO)
        1'b0,                        // [6]
        mip_stip_q,                  // [5]  STIP (M-mode RW)
        1'b0,                        // [4]
        msip_irq,                    // [3]  MSIP (HW RO)
        1'b0,                        // [2]
        mip_ssip_q,                  // [1]  SSIP (M/S RW)
        1'b0                         // [0]
    };

    assign sip_val = mip_val & mideleg_q;
    assign sie_val = mie_q   & mideleg_q;

    // Direct status outputs
    assign priv_mode_out    = priv_mode_q;
    assign frm_out          = frm_q;
    assign mepc_out         = mepc_q;
    assign sepc_out         = sepc_q;
    assign satp_out         = satp_q;
    assign mstatus_sum_out  = mstatus_sum_q;
    assign mstatus_mxr_out  = mstatus_mxr_q;
    assign mstatus_tvm_out  = mstatus_tvm_q;
    assign mstatus_tw_out   = mstatus_tw_q;
    assign mstatus_tsr_out  = mstatus_tsr_q;
    assign mstatus_mprv_out = mstatus_mprv_q;
    assign mstatus_mpp_out  = mstatus_mpp_q;
`ifdef SIMULATION
    assign rvfi_mstatus_out = mstatus_val;
    assign rvfi_fflags_out  = fflags_q;
`endif

    // =========================================================================
    // CSR Combinational Read Mux & Existence / Illegal Check
    // =========================================================================
    logic csr_exists;
    logic is_u_counter;
    logic counter_denied;

    always_comb begin
        csr_exists   = 1'b1;
        is_u_counter = 1'b0;
        csr_rdata    = 32'h0;

        case (csr_addr)
            // Floating-Point CSRs
            CSR_FFLAGS:        csr_rdata = {27'b0, fflags_q};
            CSR_FRM:           csr_rdata = {29'b0, frm_q};
            CSR_FCSR:          csr_rdata = {24'b0, frm_q, fflags_q};

            // Supervisor CSRs
            CSR_SSTATUS:       csr_rdata = sstatus_val;
            CSR_SIE:           csr_rdata = sie_val;
            CSR_STVEC:         csr_rdata = stvec_q;
            CSR_SCOUNTEREN:    csr_rdata = scounteren_q;
            CSR_SSCRATCH:      csr_rdata = sscratch_q;
            CSR_SEPC:          csr_rdata = sepc_q;
            CSR_SCAUSE:        csr_rdata = scause_q;
            CSR_STVAL:         csr_rdata = stval_q;
            CSR_SIP:           csr_rdata = sip_val;
            CSR_SATP:          csr_rdata = satp_q;

            // Machine CSRs
            CSR_MSTATUS:       csr_rdata = mstatus_val;
            CSR_MISA:          csr_rdata = MISA_VAL;
            CSR_MEDELEG:       csr_rdata = medeleg_q;
            CSR_MIDELEG:       csr_rdata = mideleg_q;
            CSR_MIE:           csr_rdata = mie_q;
            CSR_MTVEC:         csr_rdata = mtvec_q;
            CSR_MCOUNTEREN:    csr_rdata = mcounteren_q;
            CSR_MSTATUSH:      csr_rdata = 32'h0;
            CSR_MSCRATCH:      csr_rdata = mscratch_q;
            CSR_MEPC:          csr_rdata = mepc_q;
            CSR_MCAUSE:        csr_rdata = mcause_q;
            CSR_MTVAL:         csr_rdata = mtval_q;
            CSR_MIP:           csr_rdata = mip_val;

            // Machine Counters
            CSR_MCYCLE:        csr_rdata = mcycle_q[31:0];
            CSR_MCYCLEH:       csr_rdata = mcycle_q[63:32];
            CSR_MINSTRET:      csr_rdata = minstret_q[31:0];
            CSR_MINSTRETH:     csr_rdata = minstret_q[63:32];
            CSR_MHPMCOUNTER3:  csr_rdata = mhpmcounter3_q[31:0];
            CSR_MHPMCOUNTER3H: csr_rdata = mhpmcounter3_q[63:32];
            CSR_MHPMCOUNTER4:  csr_rdata = mhpmcounter4_q[31:0];
            CSR_MHPMCOUNTER4H: csr_rdata = mhpmcounter4_q[63:32];

            // Unprivileged RO Counter Shadows
            CSR_CYCLE:         begin csr_rdata = mcycle_q[31:0];       is_u_counter = 1'b1; end
            CSR_CYCLEH:        begin csr_rdata = mcycle_q[63:32];      is_u_counter = 1'b1; end
            CSR_TIME:          begin csr_rdata = mtime_in[31:0];       is_u_counter = 1'b1; end
            CSR_TIMEH:         begin csr_rdata = mtime_in[63:32];      is_u_counter = 1'b1; end
            CSR_INSTRET:       begin csr_rdata = minstret_q[31:0];     is_u_counter = 1'b1; end
            CSR_INSTRETH:      begin csr_rdata = minstret_q[63:32];    is_u_counter = 1'b1; end
            CSR_HPMCOUNTER3:   begin csr_rdata = mhpmcounter3_q[31:0]; is_u_counter = 1'b1; end
            CSR_HPMCOUNTER3H:  begin csr_rdata = mhpmcounter3_q[63:32];is_u_counter = 1'b1; end
            CSR_HPMCOUNTER4:   begin csr_rdata = mhpmcounter4_q[31:0]; is_u_counter = 1'b1; end
            CSR_HPMCOUNTER4H:  begin csr_rdata = mhpmcounter4_q[63:32];is_u_counter = 1'b1; end

            // Machine Information (RO)
            CSR_MVENDORID:     csr_rdata = 32'h0;
            CSR_MARCHID:       csr_rdata = 32'h0;
            CSR_MIMPID:        csr_rdata = 32'h0000_0001;
            CSR_MHARTID:       csr_rdata = HART_ID | {29'd0, core_id, 1'b0};

            default: begin
                csr_exists = 1'b0;
                csr_rdata  = 32'h0;
            end
        endcase
    end

    // Counter access permission check (mcounteren / scounteren)
    always_comb begin
        counter_denied = 1'b0;
        if (is_u_counter) begin
            if (priv_mode_q == PRIV_S) begin
                counter_denied = !mcounteren_q[{2'b00, csr_addr[2:0]}];
            end else if (priv_mode_q == PRIV_U) begin
                counter_denied = !mcounteren_q[{2'b00, csr_addr[2:0]}] || !scounteren_q[{2'b00, csr_addr[2:0]}];
            end
        end
    end

    // Illegal CSR check:
    //  1. Unimplemented CSR address
    //  2. Insufficient privilege level (priv_mode < csr_addr[9:8])
    //  3. Write attempt to Read-Only CSR (csr_addr[11:10] == 2'b11)
    //  4. TVM trap on S-mode access to satp
    //  5. Counter access denied by mcounteren / scounteren
    assign csr_illegal = csr_req && (
        !csr_exists ||
        (priv_mode_q < csr_addr[9:8]) ||
        (csr_we && (csr_addr[11:10] == 2'b11)) ||
        ((csr_addr == CSR_SATP) && (priv_mode_q == PRIV_S) && mstatus_tvm_q) ||
        counter_denied
    );

    // =========================================================================
    // CSR Write ALU (RW / RS / RC)
    // =========================================================================
    logic [31:0] csr_new_val;
    always_comb begin
        case (csr_cmd)
            CSR_CMD_RW: csr_new_val = csr_wdata;
            CSR_CMD_RS: csr_new_val = csr_rdata | csr_wdata;
            CSR_CMD_RC: csr_new_val = csr_rdata & ~csr_wdata;
            default:    csr_new_val = csr_rdata;
        endcase
    end

    // =========================================================================
    // Interrupt Priority Resolution (RISC-V Priv v1.12 Section 3.1.9)
    // =========================================================================
    logic [31:0] m_irqs_enabled;
    logic [31:0] s_irqs_enabled;
    logic        m_global_ie;
    logic        s_global_ie;

    assign m_global_ie    = (priv_mode_q != PRIV_M) || mstatus_mie_q;
    assign s_global_ie    = (priv_mode_q == PRIV_U) || ((priv_mode_q == PRIV_S) && mstatus_sie_q);
    assign m_irqs_enabled = m_global_ie ? (mip_val & mie_q & ~mideleg_q) : 32'h0;
    assign s_irqs_enabled = s_global_ie ? (mip_val & mie_q &  mideleg_q) : 32'h0;
    assign wfi_wake       = |(mip_val & mie_q);

    always_comb begin
        irq_pending  = 1'b0;
        irq_cause    = 4'd0;
        irq_to_smode = 1'b0;

        // M-mode interrupts take strict priority over S-mode interrupts.
        // Within each mode: External > Software > Timer.
        if (m_irqs_enabled != 32'h0) begin
            irq_pending  = 1'b1;
            irq_to_smode = 1'b0;
            if      (m_irqs_enabled[11]) irq_cause = 4'd11; // MEI
            else if (m_irqs_enabled[3])  irq_cause = 4'd3;  // MSI
            else if (m_irqs_enabled[7])  irq_cause = 4'd7;  // MTI
            else if (m_irqs_enabled[9])  irq_cause = 4'd9;  // SEI (undelegated)
            else if (m_irqs_enabled[1])  irq_cause = 4'd1;  // SSI (undelegated)
            else                         irq_cause = 4'd5;  // STI (undelegated)
        end else if (s_irqs_enabled != 32'h0) begin
            irq_pending  = 1'b1;
            irq_to_smode = 1'b1;
            if      (s_irqs_enabled[9])  irq_cause = 4'd9;  // SEI
            else if (s_irqs_enabled[1])  irq_cause = 4'd1;  // SSI
            else                         irq_cause = 4'd5;  // STI
        end
    end

    // =========================================================================
    // Trap Delegation & Vector Target PC Calculation
    // =========================================================================
    logic [31:0] active_tvec;

    assign trap_to_smode = (priv_mode_q != PRIV_M) &&
                           (trap_is_irq ? mideleg_q[{1'b0, trap_cause}] : medeleg_q[{1'b0, trap_cause}]);

    assign active_tvec = trap_to_smode ? stvec_q : mtvec_q;

    // Direct mode (MODE=2'b00) -> BASE; Vectored mode (MODE=2'b01) -> BASE + 4*cause for IRQs only
    assign trap_target_pc = (trap_is_irq && (active_tvec[1:0] == 2'b01))
                            ? ({active_tvec[31:2], 2'b00} + {26'b0, trap_cause, 2'b00})
                            : {active_tvec[31:2], 2'b00};

    // =========================================================================
    // Sequential CSR State Updates
    // =========================================================================
    logic do_csr_write;
    assign do_csr_write = csr_commit && csr_we && !csr_illegal;

    always_ff @(posedge clk) begin
        if (reset) begin
            priv_mode_q    <= PRIV_M;
            fflags_q       <= 5'b0;
            frm_q          <= 3'b000; // Default RNE

            mstatus_sie_q  <= 1'b0;
            mstatus_mie_q  <= 1'b0;
            mstatus_spie_q <= 1'b0;
            mstatus_mpie_q <= 1'b0;
            mstatus_spp_q  <= 1'b0;
            mstatus_mpp_q  <= PRIV_U;
            mstatus_fs_q   <= 2'b11;  // Dirty/Enabled by default for RV32IMFD boot
            mstatus_mprv_q <= 1'b0;
            mstatus_sum_q  <= 1'b0;
            mstatus_mxr_q  <= 1'b0;
            mstatus_tvm_q  <= 1'b0;
            mstatus_tw_q   <= 1'b0;
            mstatus_tsr_q  <= 1'b0;

            medeleg_q      <= 32'h0;
            mideleg_q      <= 32'h0;
            mie_q          <= 32'h0;
            mtvec_q        <= 32'h0;
            mcounteren_q   <= 32'h0;
            mscratch_q     <= 32'h0;
            mepc_q         <= 32'h0;
            mcause_q       <= 32'h0;
            mtval_q        <= 32'h0;

            mip_ssip_q     <= 1'b0;
            mip_stip_q     <= 1'b0;
            mip_seip_sw_q  <= 1'b0;

            stvec_q        <= 32'h0;
            scounteren_q   <= 32'h0;
            sscratch_q     <= 32'h0;
            sepc_q         <= 32'h0;
            scause_q       <= 32'h0;
            stval_q        <= 32'h0;
            satp_q         <= 32'h0;

            mcycle_q       <= 64'h0;
            minstret_q     <= 64'h0;
            mhpmcounter3_q <= 64'h0;
            mhpmcounter4_q <= 64'h0;
        end else begin
            // -----------------------------------------------------------------
            // 1. Free-running & Event-driven 64-bit Performance Counters
            //    (Overridden below if software explicitly writes the counter)
            // -----------------------------------------------------------------
            mcycle_q <= mcycle_q + 64'd1;
            minstret_q <= minstret_q + {61'd0, instret_inc};
            if (l1i_miss_inc) mhpmcounter3_q <= mhpmcounter3_q + 64'd1;
            if (l1d_miss_inc) mhpmcounter4_q <= mhpmcounter4_q + 64'd1;

            // -----------------------------------------------------------------
            // 2. Retiring FPU Accrued Flags Accumulation
            // -----------------------------------------------------------------
            if (fpu_fflags_we) begin
                fflags_q <= fflags_q | fpu_fflags_in;
            end

            // -----------------------------------------------------------------
            // 3. Trap Entry / MRET / SRET / CSR Commit (Priority Ordered)
            // -----------------------------------------------------------------
            if (trap_valid) begin
                if (trap_to_smode) begin
                    sepc_q         <= {trap_pc[31:2], 2'b00};
                    scause_q       <= {trap_is_irq, 27'b0, trap_cause};
                    stval_q        <= trap_tval;
                    mstatus_spie_q <= mstatus_sie_q;
                    mstatus_sie_q  <= 1'b0;
                    mstatus_spp_q  <= priv_mode_q[0]; // 0=U, 1=S
                    priv_mode_q    <= PRIV_S;
                end else begin
                    mepc_q         <= {trap_pc[31:2], 2'b00};
                    mcause_q       <= {trap_is_irq, 27'b0, trap_cause};
                    mtval_q        <= trap_tval;
                    mstatus_mpie_q <= mstatus_mie_q;
                    mstatus_mie_q  <= 1'b0;
                    mstatus_mpp_q  <= priv_mode_q;
                    priv_mode_q    <= PRIV_M;
                end
            end else if (mret_valid) begin
                priv_mode_q    <= mstatus_mpp_q;
                mstatus_mie_q  <= mstatus_mpie_q;
                mstatus_mpie_q <= 1'b1;
                mstatus_mpp_q  <= PRIV_U;
                if (mstatus_mpp_q != PRIV_M) begin
                    mstatus_mprv_q <= 1'b0;
                end
            end else if (sret_valid) begin
                priv_mode_q    <= {1'b0, mstatus_spp_q};
                mstatus_sie_q  <= mstatus_spie_q;
                mstatus_spie_q <= 1'b1;
                mstatus_spp_q  <= 1'b0;
                mstatus_mprv_q <= 1'b0;
            end else if (do_csr_write) begin
                case (csr_addr)
                    // Floating-Point CSRs (explicit CSR write overrides fpu_fflags_we)
                    CSR_FFLAGS: fflags_q <= csr_new_val[4:0];
                    CSR_FRM:    frm_q    <= csr_new_val[2:0];
                    CSR_FCSR: begin
                        fflags_q <= csr_new_val[4:0];
                        frm_q    <= csr_new_val[7:5];
                    end

                    // Supervisor CSRs
                    CSR_SSTATUS: begin
                        mstatus_sie_q  <= csr_new_val[1];
                        mstatus_spie_q <= csr_new_val[5];
                        mstatus_spp_q  <= csr_new_val[8];
                        mstatus_fs_q   <= csr_new_val[14:13];
                        mstatus_sum_q  <= csr_new_val[18];
                        mstatus_mxr_q  <= csr_new_val[19];
                    end
                    CSR_SIE: begin
                        mie_q <= (mie_q & ~mideleg_q) | (csr_new_val & mideleg_q & MIE_MASK);
                    end
                    CSR_STVEC: begin
                        stvec_q <= {csr_new_val[31:2], (csr_new_val[1:0] == 2'b01) ? 2'b01 : 2'b00};
                    end
                    CSR_SCOUNTEREN: scounteren_q <= csr_new_val & COUNTEREN_MASK;
                    CSR_SSCRATCH:   sscratch_q   <= csr_new_val;
                    CSR_SEPC:       sepc_q       <= {csr_new_val[31:2], 2'b00};
                    CSR_SCAUSE:     scause_q     <= csr_new_val;
                    CSR_STVAL:      stval_q      <= csr_new_val;
                    CSR_SIP: begin
                        if (mideleg_q[1]) begin
                            mip_ssip_q <= csr_new_val[1];
                        end
                    end
                    CSR_SATP: satp_q <= csr_new_val;

                    // Machine CSRs
                    CSR_MSTATUS: begin
                        mstatus_sie_q  <= csr_new_val[1];
                        mstatus_mie_q  <= csr_new_val[3];
                        mstatus_spie_q <= csr_new_val[5];
                        mstatus_mpie_q <= csr_new_val[7];
                        mstatus_spp_q  <= csr_new_val[8];
                        // WARL: 2'b10 is reserved, coerce to PRIV_U (2'b00)
                        mstatus_mpp_q  <= (csr_new_val[12:11] == 2'b10) ? PRIV_U : csr_new_val[12:11];
                        mstatus_fs_q   <= csr_new_val[14:13];
                        mstatus_mprv_q <= csr_new_val[17];
                        mstatus_sum_q  <= csr_new_val[18];
                        mstatus_mxr_q  <= csr_new_val[19];
                        mstatus_tvm_q  <= csr_new_val[20];
                        mstatus_tw_q   <= csr_new_val[21];
                        mstatus_tsr_q  <= csr_new_val[22];
                    end
                    CSR_MISA:     ; // WARL: writes ignored (fixed RV32IMFD+S+U)
                    CSR_MEDELEG:  medeleg_q    <= csr_new_val & MEDELEG_MASK;
                    CSR_MIDELEG:  mideleg_q    <= csr_new_val & MIDELEG_MASK;
                    CSR_MIE:      mie_q        <= csr_new_val & MIE_MASK;
                    CSR_MTVEC: begin
                        mtvec_q <= {csr_new_val[31:2], (csr_new_val[1:0] == 2'b01) ? 2'b01 : 2'b00};
                    end
                    CSR_MCOUNTEREN: mcounteren_q <= csr_new_val & COUNTEREN_MASK;
                    CSR_MSTATUSH:   ; // Hardwired 0 (little-endian)
                    CSR_MSCRATCH:   mscratch_q   <= csr_new_val;
                    CSR_MEPC:       mepc_q       <= {csr_new_val[31:2], 2'b00};
                    CSR_MCAUSE:     mcause_q     <= csr_new_val;
                    CSR_MTVAL:      mtval_q      <= csr_new_val;
                    CSR_MIP: begin
                        mip_ssip_q    <= csr_new_val[1];
                        mip_stip_q    <= csr_new_val[5];
                        mip_seip_sw_q <= csr_new_val[9];
                    end

                    // Machine Performance Counters (software write overrides increment)
                    CSR_MCYCLE:        mcycle_q[31:0]        <= csr_new_val;
                    CSR_MCYCLEH:       mcycle_q[63:32]       <= csr_new_val;
                    CSR_MINSTRET:      minstret_q[31:0]      <= csr_new_val;
                    CSR_MINSTRETH:     minstret_q[63:32]     <= csr_new_val;
                    CSR_MHPMCOUNTER3:  mhpmcounter3_q[31:0]  <= csr_new_val;
                    CSR_MHPMCOUNTER3H: mhpmcounter3_q[63:32] <= csr_new_val;
                    CSR_MHPMCOUNTER4:  mhpmcounter4_q[31:0]  <= csr_new_val;
                    CSR_MHPMCOUNTER4H: mhpmcounter4_q[63:32] <= csr_new_val;

                    default: ;
                endcase
            end
        end
    end

`ifdef FORMAL
    always @(posedge clk) begin
        if (!reset) begin
            assert(priv_mode_q   != 2'b10);
            assert(mstatus_mpp_q != 2'b10);
            assert(mepc_q[1:0]   == 2'b00);
            assert(sepc_q[1:0]   == 2'b00);
            assert((mtvec_q[1:0] == 2'b00) || (mtvec_q[1:0] == 2'b01));
            assert((stvec_q[1:0] == 2'b00) || (stvec_q[1:0] == 2'b01));
            assert((medeleg_q    & ~MEDELEG_MASK)   == 32'h0);
            assert((mideleg_q    & ~MIDELEG_MASK)   == 32'h0);
            assert((mie_q        & ~MIE_MASK)       == 32'h0);
            assert((mcounteren_q & ~COUNTEREN_MASK) == 32'h0);
            assert((scounteren_q & ~COUNTEREN_MASK) == 32'h0);
        end
    end
`endif

endmodule
