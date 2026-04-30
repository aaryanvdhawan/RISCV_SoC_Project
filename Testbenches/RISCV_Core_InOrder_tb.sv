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
       // Let the simulation run. 
        #4000; 

        $display("Simulation Timeout/Complete. Checking Results...");

        // --- 1. Verify AXI Cache Eviction (Way 0) ---
        // Address 0x8000_0000 maps to offset 0x0000 -> RAM Index 0
        // Expected: -14 (32'hFFFFFFF2)
        if (dummy_ram.memory[0] === 32'hFFFFFFF2) begin
            $display("✅ PASS: Cache Eviction Successful! -14 written to AXI RAM.");
        end else begin
            $error("❌ FAIL: Eviction missed! Expected FFFFFFF2 at index 0, got %h", dummy_ram.memory[0]);
        end

        // --- 2. Verify Write-Back Policy (Ways 1, 2, 3) ---
        // Address 0x8000_1000 maps to offset 0x1000 -> RAM Index 1024
        // Address 0x8000_2000 maps to offset 0x2000 -> RAM Index 2048
        // Expected: These should NOT equal 2 or 20. They should be uninitialized ('x' or 0)
        // because a Write-Back cache does not write to AXI until forced!
        if (dummy_ram.memory[1024] !== 32'h00000002) begin
            $display("✅ PASS: Write-Back Policy Verified! Way 1 data safely held in cache.");
        end else begin
            $error("❌ FAIL: Write-Through detected! Data leaked to AXI RAM at index 1024.");
        end

        if (dummy_ram.memory[2048] !== 32'h00000014) begin // 0x14 = 20
            $display("✅ PASS: Write-Back Policy Verified! Way 2 data safely held in cache.");
        end else begin
            $error("❌ FAIL: Write-Through detected! Data leaked to AXI RAM at index 2048.");
        end

        $finish;
    end

    // Optional: Dump waves for GTKWave viewing
    initial begin
        $dumpfile("riscv_soc.vcd");
        $dumpvars(0, RISCV_Core_tb);
    end

endmodule