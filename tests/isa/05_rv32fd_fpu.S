# 05_rv32fd_fpu.S
# Verifies RV32F/RV32D FPU, FP_RegFile (f0 writability), FP forwarding & load-use

    # 1. Int->FP conversion & f0 writability
    li       x2, 10
    fcvt.s.w f0, x2, rne       # f0 = 10.0f (0x41200000)
    fmv.x.w  x3, f0
    li       x4, 0x41200000
    bne      x3, x4, fail_1

    # 2. Single-precision arithmetic & 3-operand MEM->EX forwarding
    li       x5, 0x3FC00000    # 1.5f
    fmv.w.x  f3, x5
    fadd.s   f0, f3, f3, rne   # f0 = 3.0f
    fmadd.s  f0, f0, f0, f0, rne # 3*3 + 3 = 12.0f (0x41400000)
    fmv.x.w  x6, f0
    li       x7, 0x41400000
    bne      x6, x7, fail_2

    # 3. FDIV.S & FSQRT.S
    li       x8, 0x41C80000    # 25.0f
    fmv.w.x  f4, x8
    fsqrt.s  f5, f4, rne       # 5.0f (0x40A00000)
    fmv.x.w  x9, f5
    li       x10, 0x40A00000
    bne      x9, x10, fail_3

    fdiv.s   f6, f4, f5, rne   # 25.0 / 5.0 = 5.0f
    feq.s    x11, f6, f5
    beqz     x11, fail_4

    # 4. FP Load-Use hazard + FSW/FLW
    li       x12, 0x80001000
    fsw      f0, 0(x12)        # Store 12.0f
    flw      f1, 0(x12)
    fadd.s   f2, f1, f3, rne   # FP load-use: 12.0 + 1.5 = 13.5f (0x41580000)
    fmv.x.w  x13, f2
    li       x14, 0x41580000
    bne      x13, x14, fail_5

    # 5. Double-precision (RV32D) conversion, arithmetic, FSD/FLD
    fcvt.d.s f10, f0           # 12.0d
    fcvt.d.s f11, f3           # 1.5d
    fmadd.d  f12, f10, f11, f11, rne # 12.0 * 1.5 + 1.5 = 19.5d
    fsd      f12, 8(x12)
    fld      f13, 8(x12)
    feq.d    x15, f12, f13
    beqz     x15, fail_6
    fcvt.w.d x16, f13, rtz     # trunc(19.5) = 19
    li       x17, 19
    bne      x16, x17, fail_7

    tohost_pass

fail_1: tohost_fail 1
fail_2: tohost_fail 2
fail_3: tohost_fail 3
fail_4: tohost_fail 4
fail_5: tohost_fail 5
fail_6: tohost_fail 6
fail_7: tohost_fail 7
