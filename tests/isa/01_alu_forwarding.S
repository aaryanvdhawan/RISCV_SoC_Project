# 01_alu_forwarding.S
# Verifies ControlUnit, SignExtend, RegFile (x0=0), ALU ops, and EX/MEM/WB forwarding

    # 1. Verify x0 is hardwired to 0
    addi x0, x0, 123
    bnez x0, fail_1

    # 2. SignExtend negative & positive 12-bit immediates
    addi x1, x0, -1
    li   x2, 0xFFFFFFFF
    bne  x1, x2, fail_2

    # 3. EX->EX & MEM->EX forwarding chain
    addi x3, x0, 10        # x3 = 10
    addi x4, x3, 20        # EX->EX fwd: x4 = 30
    sub  x5, x4, x3        # EX->EX & MEM->EX fwd: x5 = 20
    add  x6, x5, x3        # EX->EX & WB->EX fwd: x6 = 30
    li   x7, 30
    bne  x6, x7, fail_3

    # 4. Shifts, comparisons, bitwise ops
    li   x8, -16
    srai x9, x8, 2         # -4
    li   x10, -4
    bne  x9, x10, fail_4

    srli x11, x8, 28       # 0xF
    li   x12, 15
    bne  x11, x12, fail_5

    slti x13, x8, 0        # -16 < 0 -> 1
    li   x14, 1
    bne  x13, x14, fail_6

    sltiu x15, x8, 100     # 0xFFFFFFF0 < 100 (unsigned) -> 0
    bnez x15, fail_7

    # 5. LUI + AUIPC
    lui  x16, 0x12345
    addi x16, x16, 0x678
    li   x17, 0x12345678
    bne  x16, x17, fail_8

    auipc x18, 0
    lui   x19, 0x80000
    bltu  x18, x19, fail_9

    tohost_pass

fail_1: tohost_fail 1
fail_2: tohost_fail 2
fail_3: tohost_fail 3
fail_4: tohost_fail 4
fail_5: tohost_fail 5
fail_6: tohost_fail 6
fail_7: tohost_fail 7
fail_8: tohost_fail 8
fail_9: tohost_fail 9
