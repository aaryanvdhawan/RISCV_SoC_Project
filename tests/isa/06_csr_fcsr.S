# =============================================================================
# Test 06: Zicsr Instructions, Real fcsr Dynamic Rounding/Flags & Perf Counters
# =============================================================================

    # 1. Verify M-mode info CSRs (misa = 0x4014_1128, mhartid = 0)
    csrr t0, misa
    li   t1, 0x40141128
    bne  t0, t1, fail_1

    csrr t0, mhartid
    bne  t0, x0, fail_2

    # 2. Verify CSRRW / CSRRS / CSRRC / CSRRWI / CSRRSI / CSRRCI + back-to-back forwarding
    li   t0, 0xA5A55A5A
    csrw mscratch, t0
    csrr t1, mscratch          # Back-to-back read after write
    bne  t1, t0, fail_3

    li   t2, 0x000000FF
    csrrs t3, mscratch, t2     # t3 = old 0xA5A55A5A; mscratch = 0xA5A55AFF
    bne  t3, t0, fail_4
    csrr t4, mscratch
    li   t5, 0xA5A55AFF
    bne  t4, t5, fail_5

    li   t2, 0x0000000F
    csrrc t3, mscratch, t2     # t3 = old 0xA5A55AFF; mscratch = 0xA5A55AF0
    bne  t3, t5, fail_6
    csrr t4, mscratch
    li   t5, 0xA5A55AF0
    bne  t4, t5, fail_7

    # Immediate variants on sscratch
    csrwi sscratch, 0x15       # sscratch = 0x15
    csrrsi t0, sscratch, 0x0A  # old=0x15, new=0x1F
    li   t1, 0x15
    bne  t0, t1, fail_8
    csrrci t0, sscratch, 0x05  # old=0x1F, new=0x1A
    li   t1, 0x1F
    bne  t0, t1, fail_9
    csrr t0, sscratch
    li   t1, 0x1A
    bne  t0, t1, fail_10

    # 3. Verify Real fcsr: dynamic frm switching (RNE, RTZ, RDN, RUP) + fflags
    # Load +11.5f (0x41380000) into f1
    li      t0, 0x41380000
    fmv.w.x f1, t0

    # Clear fflags and set frm = RNE (0)
    csrwi fcsr, 0
    fcvt.w.s t1, f1, dyn       # RNE(11.5) = 12, NX=1
    li   t2, 12
    bne  t1, t2, fail_11
    csrr t3, fflags
    li   t4, 1                 # NX bit
    bne  t3, t4, fail_12

    # Set frm = RTZ (1), clear fflags
    csrwi frm, 1
    csrwi fflags, 0
    fcvt.w.s t1, f1, dyn       # RTZ(11.5) = 11, NX=1
    li   t2, 11
    bne  t1, t2, fail_13

    # Set frm = RDN (2) on -11.5f (0xC1380000) -> -12
    li      t0, 0xC1380000
    fmv.w.x f2, t0
    csrwi frm, 2
    fcvt.w.s t1, f2, dyn       # RDN(-11.5) = -12
    li   t2, -12
    bne  t1, t2, fail_14

    # Set frm = RUP (3) on -11.5f -> -11
    csrwi frm, 3
    fcvt.w.s t1, f2, dyn       # RUP(-11.5) = -11
    li   t2, -11
    bne  t1, t2, fail_15

    # Verify fcsr combined read ({frm=3, fflags=1} = 0x61)
    csrr t0, fcsr
    li   t1, 0x61
    bne  t0, t1, fail_16

    # 4. Verify FENCE and FENCE.I execute cleanly
    fence
    fence.i

    # 5. Verify mcycle and minstret strictly advance
    csrr s0, mcycle
    csrr s1, minstret
    addi t0, x0, 1
    addi t0, t0, 1
    addi t0, t0, 1
    addi t0, t0, 1
    csrr s2, mcycle
    csrr s3, minstret

    sub  t1, s2, s0
    blt  t1, x0, fail_17
    beq  t1, x0, fail_17

    # Exact retired instruction count between the two csrr minstret reads:
    # 4x addi + csrr mcycle + csrr minstret = 6 instructions
    sub  t2, s3, s1
    li   t3, 6
    bne  t2, t3, fail_18

    tohost_pass

fail_1:  tohost_fail 1
fail_2:  tohost_fail 2
fail_3:  tohost_fail 3
fail_4:  tohost_fail 4
fail_5:  tohost_fail 5
fail_6:  tohost_fail 6
fail_7:  tohost_fail 7
fail_8:  tohost_fail 8
fail_9:  tohost_fail 9
fail_10: tohost_fail 10
fail_11: tohost_fail 11
fail_12: tohost_fail 12
fail_13: tohost_fail 13
fail_14: tohost_fail 14
fail_15: tohost_fail 15
fail_16: tohost_fail 16
fail_17: tohost_fail 17
fail_18: tohost_fail 18
