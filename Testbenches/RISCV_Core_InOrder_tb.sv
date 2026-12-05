`timescale 1ns/1ns
module RISCV_Core_tb;

    // 1. Signals
    logic clk;
    logic reset;
    logic start;

    // 2. AXI Bus Declarations
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) clint_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) plic_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) uart_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) gpio_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) timer_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) spi_bus();
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) mainmem_bus();

    logic        msip_irq, mtip_irq, meip_irq, seip_irq;
    logic [63:0] mtime_val;
    logic        uart_tx, uart_irq, gpio_irq, pwm_out, timer_irq;
    logic [31:0] gpio_out, gpio_oe;
    logic        spi_sclk, spi_mosi, spi_cs_n, spi_irq;

    CLINT_AXI u_clint (
        .clk       (clk),
        .reset     (reset),
        .bus       (clint_bus.slave),
        .msip_irq  (msip_irq),
        .mtip_irq  (mtip_irq),
        .mtime_out (mtime_val)
    );

    PLIC_AXI #(.NUM_SOURCES(8)) u_plic (
        .clk      (clk),
        .reset    (reset),
        .bus      (plic_bus.slave),
        .irq_src  ({4'b0, spi_irq, timer_irq, gpio_irq, uart_irq}),
        .meip_irq (meip_irq),
        .seip_irq (seip_irq)
    );

    UART_AXI u_uart (
        .clk      (clk),
        .reset    (reset),
        .bus      (uart_bus.slave),
        .uart_tx  (uart_tx),
        .uart_rx  (uart_tx),
        .uart_irq (uart_irq)
    );

    GPIO_AXI u_gpio (
        .clk      (clk),
        .reset    (reset),
        .bus      (gpio_bus.slave),
        .gpio_in  (gpio_out & gpio_oe),
        .gpio_out (gpio_out),
        .gpio_oe  (gpio_oe),
        .gpio_irq (gpio_irq)
    );

    Timer_AXI u_timer (
        .clk       (clk),
        .reset     (reset),
        .bus       (timer_bus.slave),
        .pwm_out   (pwm_out),
        .timer_irq (timer_irq)
    );

    SPI_AXI u_spi (
        .clk      (clk),
        .reset    (reset),
        .bus      (spi_bus.slave),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_mosi),
        .spi_cs_n (spi_cs_n),
        .spi_irq  (spi_irq)
    );

    // 3. Instantiations
    RISCV_Core dut (
        .clk(clk),
        .reset(reset),
        .start(start),
        .msip_irq(msip_irq),
        .mtip_irq(mtip_irq),
        .meip_irq(meip_irq),
        .seip_irq(seip_irq),
        .mtime_in(mtime_val),
        .ext_clint_bus(clint_bus.master),
        .ext_plic_bus(plic_bus.master),
        .ext_uart_bus(uart_bus.master),
        .ext_gpio_bus(gpio_bus.master),
        .ext_timer_bus(timer_bus.master),
        .ext_spi_bus(spi_bus.master),
        .ext_mainmem_bus(mainmem_bus.master)
    );

    Dummy_AXI_RAM dummy_ram (
        .clk(clk),
        .reset(reset),
        .bus(mainmem_bus.slave)
    );

    // 4. Clock Generation (100 MHz)
    always #5 clk = ~clk;

    // 5. Simulation Control and Assertion Checks
    initial begin
        // Initialize
        $display("========================================");
        $display("Starting RISC-V SoC Dynamic Verification");
        $display("========================================");
        
        clk = 0;
        reset = 1;
        start = 0;

        // Apply Reset
        #20;
        reset = 0;
        #10;
        start = 1; // Unfreeze the PC
        
        // Let the simulation run. 
        // Our BootROM runs RV32I, RV32M, Cache Eviction, and holistic RV32F/RV32D verification.
        // Allow plenty of cycles for L1I/L1D fills, SRT division, and FPU DIV/SQRT operations.
        #20000; 
        $display("Simulation Complete. Checking Results...");

        $display("----------------------------------------");
        $display("       VERIFYING PIPELINE EXECUTION     ");
        $display("----------------------------------------");

        // --- 1. Verify ALU & Data Forwarding (x3, x4) ---
        // BootROM: addi x3, x2, 20 (10+20=30), sub x4, x3, x2 (30-10=20)
        if (dut.reg_file.regs[3] === 32'd30 && dut.reg_file.regs[4] === 32'd20) begin
            $display("PASS: ALU & Forwarding Verified! x3=30, x4=20.");
        end else begin
            $error("FAIL: ALU/Forwarding error. x3=%0d (Expected 30), x4=%0d (Expected 20)", 
                    dut.reg_file.regs[3], dut.reg_file.regs[4]);
        end

        // --- 2. Verify RV32M Divider (x7, x8) ---
        // BootROM: 100 / -7. Expected div (x7) = -14, rem (x8) = 2.
        if (dut.reg_file.regs[7] === 32'hFFFFFFF2 && dut.reg_file.regs[8] === 32'd2) begin
            $display("PASS: RV32M Divider Verified! div=-14, rem=2.");
        end else begin
            $error("FAIL: Divider error. x7=%0h (Expected FFFFFFF2), x8=%0d (Expected 2)", 
                    dut.reg_file.regs[7], dut.reg_file.regs[8]);
        end

        // --- 3. Verify Branch & Control Hazards (x2) ---
        // BootROM initialized x2 to 10. 
        // Then it executed a 'blt' which should have jumped OVER the 'addi x2, x0, -1' instruction.
        if (dut.reg_file.regs[2] === 32'd10) begin
            $display("PASS: Branch Logic Verified! Pipeline flushed the invalid addi correctly.");
        end else if (dut.reg_file.regs[2] === 32'hFFFFFFFF) begin
            $error("FAIL: Branch Missed! The 'addi x2, x0, -1' was accidentally executed.");
        end else begin
            $error("FAIL: Branch error. x2=%0d (Expected 10)", dut.reg_file.regs[2]);
        end


        $display("----------------------------------------");
        $display("       VERIFYING MEMORY SUBSYSTEM       ");
        $display("----------------------------------------");

        // --- 4. Verify Cache Eviction (Way 0) via AXI RAM ---
        // Address 0x8000_0000 maps to word 0 in dummy RAM.
        // The 5th write should have evicted Way 0, writing -14 to main memory.
        if (dummy_ram.memory[0] === 32'hFFFFFFF2) begin
            $display("PASS: Cache Eviction Successful! -14 written to AXI RAM.");
        end else begin
            $error("FAIL: Eviction missed! Expected FFFFFFF2 at AXI RAM index 0, got %h", dummy_ram.memory[0]);
        end

        // --- 5. Verify Internal Cache State (Ways 1, 2) ---
        if (dut.l1_dcache_inst.gen_way[1].u_data_sram.mem[7'd0][31:0] === 32'd2 && dut.l1_dcache_inst.valid[1][0] && dut.l1_dcache_inst.dirty[1][0]) begin
            $display("PASS: 0x8000_1000 successfully written and held in Cache Way 1.");
        end else begin
            $error("FAIL: Way 1 write failed! Valid: %b, Dirty: %b, Data: %h", 
                    dut.l1_dcache_inst.valid[1][0], dut.l1_dcache_inst.dirty[1][0], dut.l1_dcache_inst.gen_way[1].u_data_sram.mem[7'd0][31:0]);
        end

        if (dut.l1_dcache_inst.gen_way[2].u_data_sram.mem[7'd0][31:0] === 32'd20 && dut.l1_dcache_inst.valid[2][0] && dut.l1_dcache_inst.dirty[2][0]) begin
            $display("PASS: 0x8000_2000 successfully written and held in Cache Way 2.");
        end else begin
            $error("FAIL: Way 2 write failed! Valid: %b, Dirty: %b, Data: %h", 
                    dut.l1_dcache_inst.valid[2][0], dut.l1_dcache_inst.dirty[2][0], dut.l1_dcache_inst.gen_way[2].u_data_sram.mem[7'd0][31:0]);
        end

        // --- 6. Verify Write-Back Safety ---
        if (dummy_ram.memory[1024] !== 32'd2 && dummy_ram.memory[2048] !== 32'd20) begin
            $display("PASS: Write-Back Policy Verified! Data correctly held in cache without leaking to AXI.");
        end else begin
            $error("FAIL: Write-Through detected! Data prematurely leaked to AXI RAM.");
        end

        $display("----------------------------------------");
        $display("    VERIFYING RV32F/RV32D FPU SUITE     ");
        $display("----------------------------------------");

        // --- 7. Verify Int <-> FP Conversions, Raw Moves & f0 Writability ---
        if (dut.fp_reg_file.f_regs[0] === 64'hFFFFFFFF_41200000 &&
            dut.fp_reg_file.f_regs[1] === 64'hFFFFFFFF_C0E00000 &&
            dut.fp_reg_file.f_regs[2] === 64'hFFFFFFFF_4F800000 &&
            dut.fp_reg_file.f_regs[3] === 64'hFFFFFFFF_3FC00000 &&
            dut.reg_file.regs[15]     === 32'h3FC00000) begin
            $display("PASS: Int<->FP Conversions, FMV.W.X/FMV.X.W & f0 Writability Verified!");
        end else begin
            $error("FAIL: Int<->FP Conv/Move mismatch. f0=%h f1=%h f2=%h f3=%h x15=%h",
                    dut.fp_reg_file.f_regs[0], dut.fp_reg_file.f_regs[1],
                    dut.fp_reg_file.f_regs[2], dut.fp_reg_file.f_regs[3],
                    dut.reg_file.regs[15]);
        end

        // --- 8. Verify Single-Precision Arithmetic & Forwarding (ACU, FMA, DIV_SQRT) ---
        if (dut.fp_reg_file.f_regs[4] === 64'hFFFFFFFF_41380000 && // 11.5f
            dut.fp_reg_file.f_regs[5] === 64'hFFFFFFFF_41940000 && // 18.5f
            dut.fp_reg_file.f_regs[6] === 64'hFFFFFFFF_41700000 && // 15.0f
            dut.fp_reg_file.f_regs[7] === 64'hFFFFFFFF_41200000 && // 10.0f
            dut.fp_reg_file.f_regs[8] === 64'hFFFFFFFF_41C80000 && // 25.0f
            dut.fp_reg_file.f_regs[9] === 64'hFFFFFFFF_40A00000) begin // 5.0f
            $display("PASS: Single-Precision Arithmetic (FADD/FSUB/FMUL/FDIV/FSQRT.S) Verified!");
        end else begin
            $error("FAIL: Single-Precision Arith mismatch. f4=%h f5=%h f6=%h f7=%h f8=%h f9=%h",
                    dut.fp_reg_file.f_regs[4], dut.fp_reg_file.f_regs[5],
                    dut.fp_reg_file.f_regs[6], dut.fp_reg_file.f_regs[7],
                    dut.fp_reg_file.f_regs[8], dut.fp_reg_file.f_regs[9]);
        end

        // --- 9. Verify Single-Precision FMA (FMADD/FMSUB/FNMSUB/FNMADD + rs3 Forwarding) ---
        if (dut.fp_reg_file.f_regs[10] === 64'hFFFFFFFF_41A00000 && // +20.0f
            dut.fp_reg_file.f_regs[11] === 64'hFFFFFFFF_41200000 && // +10.0f
            dut.fp_reg_file.f_regs[12] === 64'hFFFFFFFF_C1200000 && // -10.0f
            dut.fp_reg_file.f_regs[13] === 64'hFFFFFFFF_C1A00000) begin // -20.0f
            $display("PASS: Single-Precision FMA (FMADD/FMSUB/FNMSUB/FNMADD.S) Verified!");
        end else begin
            $error("FAIL: Single-Precision FMA mismatch. f10=%h f11=%h f12=%h f13=%h",
                    dut.fp_reg_file.f_regs[10], dut.fp_reg_file.f_regs[11],
                    dut.fp_reg_file.f_regs[12], dut.fp_reg_file.f_regs[13]);
        end

        // --- 10. Verify Sign-Inject, Min/Max, Compare, Classify, Rounding Modes & FP->Branch ---
        if (dut.fp_reg_file.f_regs[14] === 64'hFFFFFFFF_C1200000 && // -10.0f
            dut.fp_reg_file.f_regs[15] === 64'hFFFFFFFF_40E00000 && // +7.0f
            dut.fp_reg_file.f_regs[16] === 64'hFFFFFFFF_41200000 && // +10.0f
            dut.fp_reg_file.f_regs[17] === 64'hFFFFFFFF_C0E00000 && // -7.0f
            dut.fp_reg_file.f_regs[18] === 64'hFFFFFFFF_41200000 && // 10.0f
            dut.reg_file.regs[16]      === 32'd1 &&                 // FEQ.S=1 (and addi 99 flushed!)
            dut.reg_file.regs[17]      === 32'd1 &&                 // FLT.S=1
            dut.reg_file.regs[18]      === 32'd0 &&                 // FLE.S=0
            dut.reg_file.regs[19]      === 32'h00000002 &&          // FCLASS.S(-7.0f) = neg normal
            dut.reg_file.regs[20]      === 32'd11 &&                // RTZ(11.5) = 11
            dut.reg_file.regs[21]      === 32'd12 &&                // RNE(11.5) = 12
            dut.reg_file.regs[22]      === 32'd11 &&                // RDN(11.5) = 11
            dut.reg_file.regs[23]      === 32'd12 &&                // RUP(11.5) = 12
            dut.reg_file.regs[24]      === 32'd12) begin            // DYN(11.5) = 12
            $display("PASS: FSGNJ/FMINMAX/FCMP/FCLASS/Rounding Modes & FP->Branch Verified!");
        end else begin
            $error("FAIL: Single Misc/Cmp/Rounding mismatch. f14=%h f15=%h f16=%h f17=%h f18=%h x16=%0d x17=%0d x18=%0d x19=%h x20..24=%0d,%0d,%0d,%0d,%0d",
                    dut.fp_reg_file.f_regs[14], dut.fp_reg_file.f_regs[15],
                    dut.fp_reg_file.f_regs[16], dut.fp_reg_file.f_regs[17],
                    dut.fp_reg_file.f_regs[18],
                    dut.reg_file.regs[16], dut.reg_file.regs[17], dut.reg_file.regs[18],
                    dut.reg_file.regs[19], dut.reg_file.regs[20], dut.reg_file.regs[21],
                    dut.reg_file.regs[22], dut.reg_file.regs[23], dut.reg_file.regs[24]);
        end

        // --- 11. Verify Double-Precision (RV32D) Arithmetic, FMA, Div/Sqrt, Convert & Classify ---
        if (dut.fp_reg_file.f_regs[19] === 64'h40590000_00000000 && // 100.0
            dut.fp_reg_file.f_regs[20] === 64'h3FF80000_00000000 && // 1.5
            dut.fp_reg_file.f_regs[21] === 64'h40596000_00000000 && // 101.5
            dut.fp_reg_file.f_regs[22] === 64'h4058A000_00000000 && // 98.5
            dut.fp_reg_file.f_regs[23] === 64'h4062C000_00000000 && // 150.0
            dut.fp_reg_file.f_regs[24] === 64'h40590000_00000000 && // 100.0
            dut.fp_reg_file.f_regs[25] === 64'h40240000_00000000 && // 10.0
            dut.fp_reg_file.f_regs[26] === 64'h40390000_00000000 && // 25.0
            dut.fp_reg_file.f_regs[27] === 64'hFFFFFFFF_41C80000 && // 25.0f NaN-boxed
            dut.reg_file.regs[25]      === 32'd101 &&               // FCVT.W.D(101.5)
            dut.reg_file.regs[26]      === 32'd1 &&                 // FEQ.D(100.0, 100.0)
            dut.reg_file.regs[27]      === 32'h00000040) begin      // FCLASS.D(+25.0) = pos normal
            $display("PASS: Double-Precision (RV32D) Arithmetic, FMA, Div/Sqrt, Convert & Classify Verified!");
        end else begin
            $error("FAIL: Double-Precision mismatch. f19=%h f20=%h f21=%h f22=%h f23=%h f24=%h f25=%h f26=%h f27=%h x25=%0d x26=%0d x27=%h",
                    dut.fp_reg_file.f_regs[19], dut.fp_reg_file.f_regs[20],
                    dut.fp_reg_file.f_regs[21], dut.fp_reg_file.f_regs[22],
                    dut.fp_reg_file.f_regs[23], dut.fp_reg_file.f_regs[24],
                    dut.fp_reg_file.f_regs[25], dut.fp_reg_file.f_regs[26],
                    dut.fp_reg_file.f_regs[27],
                    dut.reg_file.regs[25], dut.reg_file.regs[26], dut.reg_file.regs[27]);
        end

        // --- 12. Verify FP Memory (FSW/FLW/FSD/FLD), NaN-Boxing & FP Load-Use Hazards ---
        if (dut.fp_reg_file.f_regs[29] === 64'hFFFFFFFF_C0E00000 && // FLW upper lane (-7.0f) NaN-boxed (reloaded post-eviction)
            dut.fp_reg_file.f_regs[30] === 64'hFFFFFFFF_40900000 && // FLW load-use -> FADD.S = 4.5f
            dut.fp_reg_file.f_regs[31] === 64'h40596000_00000000 && // FLD 101.5 (reloaded post-eviction)
            dut.fp_reg_file.f_regs[28] === 64'h4056E000_00000000 && // FLD load-use -> FSUB.D = 91.5
            dut.csr_file.fflags_q      === 5'b11001 &&              // NV=1, DZ=1, NX=1 accumulated
            (dut.pc_IF >= 32'h000001D4 && dut.pc_IF <= 32'h000001DC)) begin // Spinning in hang loop (rom[117] = 0x1D4)
            $display("PASS: FP Memory (FSW/FLW/FSD/FLD), Load-Use Hazards & fflags_csr (NV|DZ|NX) Verified!");
        end else begin
            $error("FAIL: FP Memory/Hazard/Flags mismatch. f28=%h f29=%h f30=%h f31=%h fflags=%b pc_IF=%h",
                    dut.fp_reg_file.f_regs[28], dut.fp_reg_file.f_regs[29],
                    dut.fp_reg_file.f_regs[30], dut.fp_reg_file.f_regs[31],
                    dut.csr_file.fflags_q, dut.pc_IF);
        end

        // --- 12B. Verify Full 16-Byte (64b<->32b AXI) Eviction & Refill in MainMem (0x8000_0040..4F) ---
        // Word indices 16..19 correspond to byte addresses 0x8000_0040, 0x44, 0x48, 0x4C
        if (dummy_ram.memory[16] === 32'h41380000 && // [0x40] 11.5f (beat 0 low)
            dummy_ram.memory[17] === 32'hC0E00000 && // [0x44] -7.0f (beat 0 high)
            dummy_ram.memory[18] === 32'h00000000 && // [0x48] 101.5 low  (beat 1 low)
            dummy_ram.memory[19] === 32'h40596000) begin // [0x4C] 101.5 high (beat 1 high)
            $display("PASS: Full 16-Byte 64b<->32b AXI Eviction & Refill Verified! RAM[0x40..4C] = %h, %h, %h, %h.",
                    dummy_ram.memory[16], dummy_ram.memory[17], dummy_ram.memory[18], dummy_ram.memory[19]);
        end else begin
            $error("FAIL: 16-Byte AXI Eviction mismatch! RAM[0x40..4C] = %h, %h, %h, %h (Expected 41380000, C0E00000, 00000000, 40596000)",
                    dummy_ram.memory[16], dummy_ram.memory[17], dummy_ram.memory[18], dummy_ram.memory[19]);
        end

        // --- 13. Verify FP Forwarding, Multi-Hazard Stress & Special-Value Suite (Set 5: 0x8000_0050..5F) ---
        if (dut.l1_dcache_inst.valid[0][5] && dut.l1_dcache_inst.dirty[0][5] &&
            dut.l1_dcache_inst.gen_way[0].u_data_sram.mem[{6'd5, 1'b0}][31:0]  === 32'hC2FD8000 && // [0x50] -126.75f (3-op MEM/WB fwd + LW->FMV.W.X->FADD->FSW)
            dut.l1_dcache_inst.gen_way[0].u_data_sram.mem[{6'd5, 1'b0}][63:32] === 32'h00000000 && // [0x54] +0.0f    (exact-zero cancel + WB->EX FSW fwd)
            dut.l1_dcache_inst.gen_way[0].u_data_sram.mem[{6'd5, 1'b1}][31:0]  === 32'hC3004000 && // [0x58] -128.25f (FLW->FSW rs2 load-use on f0)
            dut.l1_dcache_inst.gen_way[0].u_data_sram.mem[{6'd5, 1'b1}][63:32] === 32'h7F800000 && // [0x5C] +Inf     (FLW->FDIV 1.5/+0.0 + DZ)
            dut.reg_file.regs[28]                 === 32'h7FFFFFFF && // FCVT.W.S(+Inf) saturates to INT_MAX
            dut.reg_file.regs[29]                 === 32'hC3004000 && // FMV.X.W(-128.25f)
            dut.reg_file.regs[30]                 === 32'hC3004000 && // FP->Int MEM->EX fwd on rs1
            dut.reg_file.regs[31]                 === 32'hFFFFFF80) begin // FCVT.W.S(-128.25f, rtz) = -128 (+ BGE rs2 fwd)
            $display("PASS: FP Forwarding (MEM/WB 3-op, FSW, FP<->Int), Load-Use (rs2/rs3/FSW/LW) & Special Values Verified!");
        end else begin
            $error("FAIL: FP Hazard/Forwarding Suite mismatch. Set5=%h_%h x28=%h x29=%h x30=%h x31=%h",
                    dut.l1_dcache_inst.gen_way[0].u_data_sram.mem[{6'd5, 1'b1}],
                    dut.l1_dcache_inst.gen_way[0].u_data_sram.mem[{6'd5, 1'b0}],
                    dut.reg_file.regs[28], dut.reg_file.regs[29],
                    dut.reg_file.regs[30], dut.reg_file.regs[31]);
        end

        $display("----------------------------------------");
        $finish;
    end

    // Optional: Dump waves for GTKWave viewing
    initial begin
        $dumpfile("riscv_soc.vcd");
        $dumpvars(0, RISCV_Core_tb);
    end

endmodule
