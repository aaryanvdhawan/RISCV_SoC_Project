`timescale 1ns/1ns
module RISCV_Core_tb;

    // 1. Signals
    logic clk;
    logic reset;
    logic start;

    // 2. AXI Bus Declaration (for External Main Memory)
    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) mainmem_bus();

    // 3. Instantiations
    RISCV_Core dut (
        .clk(clk),
        .reset(reset),
        .start(start),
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
        // Our BootROM does: 100 / -7 = -14 (rem 2), and stores them.
        // It takes roughly ~60 cycles for the cache misses, division, and write-backs.
        // Let the simulation run for enough time to finish the BootROM
        #4000; 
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
        if (dut.l1_dcache_inst.data[1][0][31:0] === 32'd2 && dut.l1_dcache_inst.valid[1][0] && dut.l1_dcache_inst.dirty[1][0]) begin
            $display("PASS: 0x8000_1000 successfully written and held in Cache Way 1.");
        end else begin
            $error("FAIL: Way 1 write failed! Valid: %b, Dirty: %b, Data: %h", 
                    dut.l1_dcache_inst.valid[1][0], dut.l1_dcache_inst.dirty[1][0], dut.l1_dcache_inst.data[1][0][31:0]);
        end

        if (dut.l1_dcache_inst.data[2][0][31:0] === 32'd20 && dut.l1_dcache_inst.valid[2][0] && dut.l1_dcache_inst.dirty[2][0]) begin
            $display("PASS: 0x8000_2000 successfully written and held in Cache Way 2.");
        end else begin
            $error("FAIL: Way 2 write failed! Valid: %b, Dirty: %b, Data: %h", 
                    dut.l1_dcache_inst.valid[2][0], dut.l1_dcache_inst.dirty[2][0], dut.l1_dcache_inst.data[2][0][31:0]);
        end

        // --- 6. Verify Write-Back Safety ---
        if (dummy_ram.memory[1024] !== 32'd2 && dummy_ram.memory[2048] !== 32'd20) begin
            $display("PASS: Write-Back Policy Verified! Data correctly held in cache without leaking to AXI.");
        end else begin
            $error("FAIL: Write-Through detected! Data prematurely leaked to AXI RAM.");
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
