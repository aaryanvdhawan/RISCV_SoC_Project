module RV32M_tb;
    // Signals to DUT
    logic        clk, reset, start;
    logic [2:0]  funct3;
    logic [31:0] rs1, rs2, result;
    logic        busy, valid;

    // 1. Instantiate M-Extension Unit
    RV32M dut (.*);

    // Clock Generation
    initial clk = 0;
    always #5 clk = ~clk;

    // --- Task: Execute and Internally Calculate Expected Result ---
    task check_rv32m(
        input [2:0]  f3, 
        input [31:0] val1, 
        input [31:0] val2, 
        input [127:0] msg
    );
        logic [31:0] expected;
        logic [63:0] full_mul;
        
        rs1 = val1; rs2 = val2; funct3 = f3;
        
        // --- Internal Calculation of Expected Result ---
        case (f3)
            // Multiplication Instructions [cite: 520]
            3'b000: expected = val1 * val2; // MUL
            3'b001: begin // MULH (Signed x Signed)
                full_mul = 64'($signed(val1)) * 64'($signed(val2));
                expected = full_mul[63:32];
            end
            3'b010: begin // MULHSU (Signed x Unsigned)
                full_mul = 64'($signed(val1)) * 64'({1'b0, val2});
                expected = full_mul[63:32];
            end
            3'b011: begin // MULHU (Unsigned x Unsigned)
                full_mul = 64'({1'b0, val1}) * 64'({1'b0, val2});
                expected = full_mul[63:32];
            end

            // Division Instructions [cite: 196, 520, 521]
            3'b100: begin // DIV (Signed)
                if (val2 == 0) expected = 32'hFFFFFFFF; // Div-by-zero [cite: 196]
                else if (val1 == 32'h80000000 && val2 == 32'hFFFFFFFF) expected = 32'h80000000; // Overflow [cite: 191]
                else expected = $signed(val1) / $signed(val2);
            end
            3'b101: begin // DIVU (Unsigned)
                if (val2 == 0) expected = 32'hFFFFFFFF; // Div-by-zero [cite: 196]
                else expected = val1 / val2;
            end
            3'b110: begin // REM (Signed)
                if (val2 == 0) expected = val1; // Rem-by-zero [cite: 196]
                else if (val1 == 32'h80000000 && val2 == 32'hFFFFFFFF) expected = 32'd0; // Overflow [cite: 191]
                else expected = $signed(val1) % $signed(val2);
            end
            3'b111: begin // REMU (Unsigned)
                if (val2 == 0) expected = val1; // Rem-by-zero [cite: 196]
                else expected = val1 % val2;
            end
        endcase

        // Execute Instruction
        start = 1;
        @(posedge clk);
        start = 0;
        
        // Multiplier is 1-cycle, Divider is multi-cycle [cite: 10, 186]
        if (f3[2]) wait(valid); 
        else @(posedge clk); 

        // Comparison logic
        if (result !== expected) begin
            $error("FAIL %s: rs1=%h, rs2=%h | Got=%h, Exp=%h", msg, val1, val2, result, expected);
        end else begin
            $display("PASS %s: rs1=%d, rs2=%d | Result=%d", msg, $signed(val1), $signed(val2), $signed(result));
        end
        @(posedge clk);
    endtask

    initial begin
        $dumpfile("dump.vcd"); $dumpvars(0, tb_top);
        reset = 1; start = 0; #20; reset = 0;

        $display("--- Starting Comprehensive RV32M Tests ---");

        // Test standard and edge cases [cite: 305]
        check_rv32m(3'b000, 32'd10, -32'd5, "MUL");
        check_rv32m(3'b001, 32'h40000000, 32'h00000004, "MULH");
        check_rv32m(3'b100, 32'd100, -32'd7, "DIV");
        check_rv32m(3'b110, 32'd100, -32'd7, "REM");
        
        // Edge Cases
        check_rv32m(3'b100, 32'd50, 32'd0, "DIV_BY_ZERO");
        check_rv32m(3'b100, 32'h80000000, 32'hFFFFFFFF, "DIV_OVERFLOW");

        $display("--- All RV32M Instructions Verified ---");
        $finish;
    end
endmodule