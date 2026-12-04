# 02_branches_hazards.S
# Verifies HazardUnit (load-use stall, branch flush, JAL/JALR, all branch types)

    li   x1, 0x80001000
    li   x2, 42
    sw   x2, 0(x1)

    # 1. Load-use stall followed immediately by ALU consumer
    lw   x3, 0(x1)
    addi x4, x3, 8         # Load-use hazard: must stall 1 cycle, x4 = 50
    li   x5, 50
    bne  x4, x5, fail_1

    # 2. Load-use stall into branch
    lw   x6, 0(x1)
    bne  x6, x2, fail_2    # Load-use into branch

    # 3. Taken branch must flush 2-cycle shadow instructions
    li   x7, 10
    blt  x0, x7, skip_shadow
    addi x7, x0, -1        # Shadow 1: must be flushed!
    addi x7, x0, -2        # Shadow 2: must be flushed!
skip_shadow:
    li   x8, 10
    bne  x7, x8, fail_3

    # 4. Unsigned vs signed branches
    li   x9, -1
    li   x10, 1
    bge  x9, x10, fail_4   # -1 >= 1 (signed) is false
    bltu x9, x10, fail_5   # 0xFFFFFFFF < 1 (unsigned) is false
    bgeu x9, x10, ok_u
    j    fail_6
ok_u:

    # 5. JAL / JALR subroutine call & return
    jal  ra, add_func
    li   x11, 99
    bne  a0, x11, fail_7

    tohost_pass

add_func:
    li   a0, 99
    ret

fail_1: tohost_fail 1
fail_2: tohost_fail 2
fail_3: tohost_fail 3
fail_4: tohost_fail 4
fail_5: tohost_fail 5
fail_6: tohost_fail 6
fail_7: tohost_fail 7
