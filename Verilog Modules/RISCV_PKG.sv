package riscv_pkg;

    // 1. IF/ID Pipeline Register
    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] pc_plus_4;
        logic [31:0] instr;
    } if_id_reg_t;

    // 2. ID/EX Pipeline Register
    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] pc_plus_4;
        logic [31:0] rs1_data;
        logic [31:0] rs2_data;
        logic [31:0] imm;
        logic [4:0]  rs1;
        logic [4:0]  rs2;
        logic [4:0]  rd;
        logic [2:0]  funct3;
        logic [4:0]  ALUCtrl;
        logic [1:0]  ResultSrc;
        logic        RegWrite;
        logic        MemWrite;
        logic        branch;
        logic        aluSrc;
        logic        jump;
    } id_ex_reg_t;

    // 3. EX/MEM Pipeline Register
    typedef struct packed {
        logic [31:0] pc_plus_4;
        logic [31:0] alu_result;
        logic [31:0] Write_data;
        logic [31:0] imm;
        logic [4:0]  rd;
        logic [1:0]  ResultSrc;
        logic        RegWrite;
        logic        MemWrite;
    } ex_mem_reg_t;

    // 4. MEM/WB Pipeline Register
    typedef struct packed {
        logic [31:0] pc_plus_4;
        logic [31:0] alu_result;
        logic [31:0] ReadData;
        logic [31:0] imm;
        logic [4:0]  rd;
        logic [1:0]  ResultSrc;
        logic        RegWrite;
    } mem_wb_reg_t;

endpackage