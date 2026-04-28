`timescale 1ns/1ps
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
        #2000; 

        $display("Simulation Timeout/Complete. Checking Results...");

        // Dynamic Assertions: Checking the Dummy RAM array
        // Address 0x8000_0000 maps to index 0. Address 0x8000_0004 maps to index 1.
        
        // Note: -14 in 32-bit Two's Complement is 32'hFFFFFFF2
        if (dummy_ram.memory[0] == 32'hFFFFFFF2) 
            $display("✅ PASS: Division (100 / -7 = -14) successful & written to L2!");
        else 
            $error("❌ FAIL: Division expected FFFFFFF2 (-14), got %h", dummy_ram.memory[0]);

        if (dummy_ram.memory[1] == 32'h00000002) 
            $display("✅ PASS: Remainder (100 %% -7 = 2) successful & written to L2!");
        else 
            $error("❌ FAIL: Remainder expected 00000002 (2), got %h", dummy_ram.memory[1]);

        $display("========================================");
        $finish;
    end

    // Optional: Dump waves for GTKWave viewing
    initial begin
        $dumpfile("riscv_soc.vcd");
        $dumpvars(0, RISCV_Core_tb);
    end

endmodule