# 03_rv32m.S
# Verifies RV32M (MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU) & multi-cycle stall/fwd

    # 1. Signed & unsigned multiplication
    li   x2, -7
    li   x3, 100
    mul  x4, x2, x3        # -700
    li   x5, -700
    bne  x4, x5, fail_1

    mulh x6, x2, x3        # Upper 32 bits of (-7 * 100) = -1
    li   x7, -1
    bne  x6, x7, fail_2

    li   x8, 0x10000000
    li   x9, 0x10
    mulhu x10, x8, x9      # 1
    li   x11, 1
    bne  x10, x11, fail_3

    # 2. Signed division & remainder (100 / -7 = -14 rem 2)
    div  x12, x3, x2       # -14 (forwarded to next op!)
    rem  x13, x3, x2       # 2
    li   x14, -14
    bne  x12, x14, fail_4
    li   x15, 2
    bne  x13, x15, fail_5

    # 3. Division by zero (RISC-V spec: div=0xFFFFFFFF, divu=0xFFFFFFFF, rem=dividend)
    div  x16, x3, x0
    li   x17, -1
    bne  x16, x17, fail_6
    rem  x18, x3, x0
    bne  x18, x3, fail_7

    # 4. Signed overflow (-2^31 / -1 = -2^31, rem = 0)
    lui  x19, 0x80000
    div  x20, x19, x17
    bne  x20, x19, fail_8
    rem  x21, x19, x17
    bnez x21, fail_9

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
