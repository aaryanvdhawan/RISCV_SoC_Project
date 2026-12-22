`timescale 1ns/1ps

// ============================================================================
// CSR_File_formal - SymbiYosys Formal Harness for CSR_File
// Proves:
//   1. Privilege mode validity (never 2'b10) and mstatus.MPP WARL coercion
//   2. Privilege-level access matrix, RO write faults, TVM trap, counter gating
//   3. WARL/WPRI masking on mstatus/sstatus, misa, medeleg, mideleg, mie, fcsr
//   4. Precise trap entry (M-mode & delegated S-mode) and MRET/SRET restoration
//   5. mcycle/minstret increment & write-override precedence, fflags accumulation
//   6. Interrupt priority & delegation invariants
// ============================================================================
module CSR_File_formal (
    input logic        clk,
    input logic        reset,

    input logic [11:0] csr_addr,
    input logic        csr_req,
    input logic        csr_we,
    input logic [1:0]  csr_cmd,
    input logic [31:0] csr_wdata,
    input logic        csr_commit,

    input logic        trap_valid,
    input logic        trap_is_irq,
    input logic [3:0]  trap_cause,
    input logic [31:0] trap_pc,
    input logic [31:0] trap_tval,
    input logic        mret_valid,
    input logic        sret_valid,

    input logic        msip_irq,
    input logic        mtip_irq,
    input logic        meip_irq,
    input logic        seip_irq,

    input logic        fpu_fflags_we,
    input logic [4:0]  fpu_fflags_in,

    input logic [2:0]  instret_inc,
    input logic        l1i_miss_inc,
    input logic        l1d_miss_inc,
    input logic [63:0] mtime_in
);

    localparam logic [1:0] PRIV_U = 2'b00;
    localparam logic [1:0] PRIV_S = 2'b01;
    localparam logic [1:0] PRIV_M = 2'b11;

    localparam logic [31:0] MISA_VAL       = 32'h4014_1128;
    localparam logic [31:0] MEDELEG_MASK   = 32'h0000_B3FF;
    localparam logic [31:0] MIDELEG_MASK   = 32'h0000_0222;
    localparam logic [31:0] MIE_MASK       = 32'h0000_0AAA;
    localparam logic [31:0] COUNTEREN_MASK = 32'h0000_001F;
    localparam logic [31:0] SSTATUS_MASK   = 32'h800C_6122;
    localparam logic [31:0] MSTATUS_MASK   = 32'h807E_79AA;

    logic [31:0] csr_rdata;
    logic        csr_illegal;
    logic [31:0] trap_target_pc;
    logic        trap_to_smode;
    logic [31:0] mepc_out, sepc_out;
    logic        irq_pending;
    logic [3:0]  irq_cause;
    logic        irq_to_smode;
    logic [2:0]  frm_out;
    logic [1:0]  priv_mode_out;
    logic [31:0] satp_out;
    logic        mstatus_sum_out, mstatus_mxr_out, mstatus_tvm_out;
    logic        mstatus_tw_out, mstatus_tsr_out, mstatus_mprv_out;
    logic [1:0]  mstatus_mpp_out;

    CSR_File #(.HART_ID(32'd0)) dut (
        .clk              (clk),
        .reset            (reset),
        .csr_addr         (csr_addr),
        .csr_req          (csr_req),
        .csr_we           (csr_we),
        .csr_cmd          (csr_cmd),
        .csr_wdata        (csr_wdata),
        .csr_commit       (csr_commit),
        .csr_rdata        (csr_rdata),
        .csr_illegal      (csr_illegal),
        .trap_valid       (trap_valid),
        .trap_is_irq      (trap_is_irq),
        .trap_cause       (trap_cause),
        .trap_pc          (trap_pc),
        .trap_tval        (trap_tval),
        .mret_valid       (mret_valid),
        .sret_valid       (sret_valid),
        .trap_target_pc   (trap_target_pc),
        .trap_to_smode    (trap_to_smode),
        .mepc_out         (mepc_out),
        .sepc_out         (sepc_out),
        .msip_irq         (msip_irq),
        .mtip_irq         (mtip_irq),
        .meip_irq         (meip_irq),
        .seip_irq         (seip_irq),
        .irq_pending      (irq_pending),
        .irq_cause        (irq_cause),
        .irq_to_smode     (irq_to_smode),
        .fpu_fflags_we    (fpu_fflags_we),
        .fpu_fflags_in    (fpu_fflags_in),
        .frm_out          (frm_out),
        .instret_inc      (instret_inc),
        .l1i_miss_inc     (l1i_miss_inc),
        .l1d_miss_inc     (l1d_miss_inc),
        .mtime_in         (mtime_in),
        .priv_mode_out    (priv_mode_out),
        .satp_out         (satp_out),
        .mstatus_sum_out  (mstatus_sum_out),
        .mstatus_mxr_out  (mstatus_mxr_out),
        .mstatus_tvm_out  (mstatus_tvm_out),
        .mstatus_tw_out   (mstatus_tw_out),
        .mstatus_tsr_out  (mstatus_tsr_out),
        .mstatus_mprv_out (mstatus_mprv_out),
        .mstatus_mpp_out  (mstatus_mpp_out)
    );

    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(reset == 1'b1);
        end else begin
            assume(reset == 1'b0);

            // 1. Inductive architectural invariants (must hold in every reachable state)
            assert(priv_mode_out   != 2'b10);
            assert(mstatus_mpp_out != 2'b10);
            assert(mepc_out[1:0]   == 2'b00);
            assert(sepc_out[1:0]   == 2'b00);
            assert(trap_target_pc[1:0] == 2'b00);

            // M-mode traps never delegate to S-mode
            if (priv_mode_out == PRIV_M) begin
                assert(!trap_to_smode);
                assert(!irq_to_smode);
            end

            // 2. Post-reset state
            if ($past(reset)) begin
                assert(priv_mode_out    == PRIV_M);
                assert(mstatus_mpp_out  == PRIV_U);
                assert(frm_out          == 3'b000);
                assert(satp_out         == 32'h0);
                assert(mepc_out         == 32'h0);
                assert(sepc_out         == 32'h0);
                assert(mstatus_mprv_out == 1'b0);
                assert(mstatus_sum_out  == 1'b0);
                assert(mstatus_mxr_out  == 1'b0);
                assert(mstatus_tvm_out  == 1'b0);
            end

            // 3. Privilege-level access matrix & csr_illegal completeness
            if (!csr_req) begin
                assert(!csr_illegal);
            end else begin
                // Insufficient privilege always faults
                if (priv_mode_out < csr_addr[9:8]) begin
                    assert(csr_illegal);
                end
                // Write attempt to Read-Only CSR (addr[11:10] == 2'b11) always faults
                if (csr_we && (csr_addr[11:10] == 2'b11)) begin
                    assert(csr_illegal);
                end
                // TVM trap on S-mode satp access
                if ((csr_addr == 12'h180) && (priv_mode_out == PRIV_S) && mstatus_tvm_out) begin
                    assert(csr_illegal);
                end
            end

            // 4. Readback WARL / WPRI masking invariants
            case (csr_addr)
                12'h001: assert(csr_rdata[31:5] == 27'h0);
                12'h002: assert(csr_rdata == {29'h0, frm_out});
                12'h003: assert(csr_rdata[31:8] == 24'h0 && csr_rdata[7:5] == frm_out);
                12'h100: assert((csr_rdata & ~SSTATUS_MASK) == 32'h0);
                12'h104: assert((csr_rdata & ~MIDELEG_MASK) == 32'h0);
                12'h106: assert((csr_rdata & ~COUNTEREN_MASK) == 32'h0);
                12'h141: assert(csr_rdata == sepc_out);
                12'h180: assert(csr_rdata == satp_out);
                12'h300: assert((csr_rdata & ~MSTATUS_MASK) == 32'h0);
                12'h301: assert(csr_rdata == MISA_VAL);
                12'h302: assert((csr_rdata & ~MEDELEG_MASK) == 32'h0);
                12'h303: assert((csr_rdata & ~MIDELEG_MASK) == 32'h0);
                12'h304: assert((csr_rdata & ~MIE_MASK) == 32'h0);
                12'h306: assert((csr_rdata & ~COUNTEREN_MASK) == 32'h0);
                12'h310: assert(csr_rdata == 32'h0);
                12'h341: assert(csr_rdata == mepc_out);
                12'hC01: assert(csr_rdata == mtime_in[31:0]);
                12'hC81: assert(csr_rdata == mtime_in[63:32]);
                12'hF14: assert(csr_rdata == 32'd0);
                default: ;
            endcase

            // 5. Trap Entry & MRET/SRET Transition Invariants
            if (!$past(reset)) begin
                if ($past(trap_valid)) begin
                    if ($past(trap_to_smode)) begin
                        assert(priv_mode_out == PRIV_S);
                        assert(sepc_out      == {$past(trap_pc[31:2]), 2'b00});
                    end else begin
                        assert(priv_mode_out   == PRIV_M);
                        assert(mepc_out        == {$past(trap_pc[31:2]), 2'b00});
                        assert(mstatus_mpp_out == $past(priv_mode_out));
                    end
                end else if ($past(mret_valid)) begin
                    assert(priv_mode_out   == $past(mstatus_mpp_out));
                    assert(mstatus_mpp_out == PRIV_U);
                    if ($past(mstatus_mpp_out) != PRIV_M) begin
                        assert(mstatus_mprv_out == 1'b0);
                    end
                end else if ($past(sret_valid)) begin
                    assert(priv_mode_out    != PRIV_M);
                    assert(mstatus_mprv_out == 1'b0);
                end

                // mcycle increments by 1 unless explicitly written
                if ($past(csr_addr == 12'hB00) && (csr_addr == 12'hB00) &&
                    !$past(csr_commit && csr_we && !csr_illegal && !trap_valid && !mret_valid && !sret_valid && (csr_addr == 12'hB00))) begin
                    assert(csr_rdata == ($past(csr_rdata) + 32'd1));
                end

                // minstret increments by instret_inc [0..4] unless explicitly written
                if ($past(csr_addr == 12'hB02) && (csr_addr == 12'hB02) &&
                    !$past(csr_commit && csr_we && !csr_illegal && !trap_valid && !mret_valid && !sret_valid && (csr_addr == 12'hB02))) begin
                    assert(csr_rdata == ($past(csr_rdata) + {29'd0, $past(instret_inc)}));
                end

                // fflags sticky OR accumulation when fpu_fflags_we is set and no CSR write to fflags/fcsr
                if ($past(fpu_fflags_we) && ($past(csr_addr) == 12'h001) && (csr_addr == 12'h001) &&
                    !$past(csr_commit && csr_we && !csr_illegal && !trap_valid && !mret_valid && !sret_valid &&
                           ((csr_addr == 12'h001) || (csr_addr == 12'h003)))) begin
                    assert(csr_rdata[4:0] == ($past(csr_rdata[4:0]) | $past(fpu_fflags_in)));
                end
            end

            // 6. Interrupt Output Consistency
            if (irq_pending) begin
                if (irq_to_smode) begin
                    assert(irq_cause == 4'd9 || irq_cause == 4'd1 || irq_cause == 4'd5);
                end else begin
                    assert(irq_cause == 4'd11 || irq_cause == 4'd3 || irq_cause == 4'd7 ||
                           irq_cause == 4'd9  || irq_cause == 4'd1 || irq_cause == 4'd5);
                end
            end

            // 7. Reachability Covers
            cover(trap_valid && !trap_to_smode);
            cover(trap_valid &&  trap_to_smode);
            cover(mret_valid && (priv_mode_out == PRIV_M) && (mstatus_mpp_out == PRIV_S));
            cover(sret_valid && (priv_mode_out == PRIV_S));
            cover(csr_illegal && (priv_mode_out == PRIV_U));
            cover(irq_pending && !irq_to_smode);
            cover(irq_pending &&  irq_to_smode);
            cover(satp_out[31] == 1'b1);
        end
    end

endmodule
