module HazardUnit (
    input  logic [4:0]  rs1_ID, rs2_ID,
    input  logic [4:0]  rd_EX, rs1_EX, rs2_EX,
    input  logic        PCSrc_EX, ResultSrc_EX,
    input  logic [4:0]  rd_MEM,
    input  logic        RegWrite_MEM,
    input  logic [4:0]  rd_WB,
    input  logic        RegWrite_WB,
    input  logic        busy_EX,    // From RV32M Multiplier/Divider
    input  logic        l1i_stall,  // From IF stage L1I Cache Miss
    input  logic        l1d_stall,  // From MEM stage L1D Cache Miss

    output logic        stall_IF,
    output logic        stall_ID,
    output logic        stall_EX,
    output logic        stall_MEM,
    output logic        flush_ID,
    output logic        flush_EX,
    output logic [1:0]  forwardA_EX,
    output logic [1:0]  forwardB_EX
);

    // Load-use hazard detection
    logic load_use_hazard;
    assign load_use_hazard = ResultSrc_EX && ((rs1_ID == rd_EX) || (rs2_ID == rd_EX));

    // Ripple Stall Logic 
    // A stage stalls if it has a local reason to freeze, OR if a stage ahead of it freezes.
    
    // IF stalls for L1I misses, or if ID/EX/MEM back up.
    assign stall_IF = l1i_stall || load_use_hazard || busy_EX || l1d_stall;
    
    // ID stalls for load-use, or if EX/MEM back up.
    assign stall_ID = load_use_hazard || busy_EX || l1d_stall;
    
    // EX stalls if it's currently computing math, or if MEM backs up.
    assign stall_EX = busy_EX || l1d_stall;

    // MEM stalls if L1D cache misses.
    assign stall_MEM = l1d_stall;

    // Flushing Logic 
    // Note: In physical hardware, a pipeline register's "Enable/Stall" pin usually 
    // overrides its "Clear/Flush" pin. We flush on a branch (PCSrc_EX), or 
    // insert a bubble for a load-use hazard.
    assign flush_ID = PCSrc_EX;
    assign flush_EX = PCSrc_EX || load_use_hazard;

    // Forwarding logic for EX stage
    always_comb begin
        if(rs1_EX == rd_MEM && RegWrite_MEM && (rs1_EX != 0)) begin
            forwardA_EX = 2'b10;
        end else if(rs1_EX == rd_WB && RegWrite_WB && (rs1_EX != 0)) begin
            forwardA_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardA_EX = 2'b00; // No forwarding
        end
    end

    always_comb begin
        if(rs2_EX == rd_MEM && RegWrite_MEM && (rs2_EX != 0)) begin
            forwardB_EX = 2'b10;
        end else if(rs2_EX == rd_WB && RegWrite_WB && (rs2_EX != 0)) begin
            forwardB_EX = 2'b01; // Forward from WB stage
        end else begin
            forwardB_EX = 2'b00; // No forwarding
        end
    end

endmodule
