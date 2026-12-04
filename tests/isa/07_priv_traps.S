# =============================================================================
# Test 07: Precise Exceptions, M/S/U Privilege Modes, Delegation & TVM Trap
# =============================================================================

    # Install M-mode trap handler (mtvec Direct mode)
    la   t0, m_trap_handler
    csrw mtvec, t0

    # Install S-mode trap handler (stvec Direct mode)
    la   t0, s_trap_handler
    csrw stvec, t0

    # -------------------------------------------------------------------------
    # Test 1: Precise Illegal Instruction Trap (cause = 2) + Younger Flush
    # -------------------------------------------------------------------------
    li   s0, 0                 # Trap count
    li   s1, 0x12345678        # Canary register (must NOT be clobbered by flushed addi!)
    li   s2, 0                 # Last mcause
    li   s3, 0                 # Last mtval

ill_pc:
    .word 0xFFFFFFFF           # Guaranteed illegal instruction
    addi s1, x0, 99            # Younger instruction: MUST be flushed on trap!
    addi s1, s1, 1             # Younger instruction: MUST be flushed on trap!

    # Handler advances mepc by 4 and returns here (actually skips the 2 flushed adds? No:
    # handler sets mepc = ill_pc + 12 via s4 target!)
after_ill:
    li   t0, 1
    bne  s0, t0, fail_1        # Must have taken exactly 1 trap
    li   t0, 2
    bne  s2, t0, fail_2        # mcause == 2 (Illegal Instruction)
    li   t0, 0xFFFFFFFF
    bne  s3, t0, fail_3        # mtval == 0xFFFFFFFF
    li   t0, 0x12345678
    bne  s1, t0, fail_4        # Canary s1 untouched!

    # -------------------------------------------------------------------------
    # Test 2: Precise Load Misaligned (cause = 4) & Store Misaligned (cause = 6)
    # -------------------------------------------------------------------------
    li   t6, 0x80001002        # Unaligned word address (addr[1:0] = 2)
    la   s4, after_ld_mis
    lw   s1, 0(t6)             # Misaligned LW -> cause 4, mtval = 0x80001002
    addi s1, x0, 77            # Must be flushed!
after_ld_mis:
    li   t0, 4
    bne  s2, t0, fail_5        # mcause == 4
    bne  s3, t6, fail_6        # mtval == 0x80001002
    li   t0, 0x12345678
    bne  s1, t0, fail_7        # s1 untouched!

    li   t6, 0x80001001        # Unaligned store address (addr[1:0] = 1)
    la   s4, after_st_mis
    sw   s1, 0(t6)             # Misaligned SW -> cause 6, mtval = 0x80001001
    addi s1, x0, 88            # Must be flushed!
after_st_mis:
    li   t0, 6
    bne  s2, t0, fail_8        # mcause == 6
    bne  s3, t6, fail_9        # mtval == 0x80001001
    li   t0, 0x12345678
    bne  s1, t0, fail_10       # s1 untouched!

    # -------------------------------------------------------------------------
    # Test 3: EBREAK (cause = 3)
    # -------------------------------------------------------------------------
    la   s4, after_ebreak
ebreak_pc:
    ebreak
    addi s1, x0, 66            # Must be flushed!
after_ebreak:
    li   t0, 3
    bne  s2, t0, fail_11
    la   t0, ebreak_pc
    bne  s3, t0, fail_12       # mtval == ebreak_pc
    li   t0, 0x12345678
    bne  s1, t0, fail_13

    # -------------------------------------------------------------------------
    # Test 4: M -> S -> U Privilege Transitions & Trap Delegation (medeleg)
    # -------------------------------------------------------------------------
    # Delegate U-mode ECALL (cause 8) to S-mode
    li   t0, 0x00000100        # bit 8
    csrw medeleg, t0

    # Set mstatus.MPP = S (01 << 11 = 0x800) and MRET into s_entry
    li   t0, 0x00001800
    csrc mstatus, t0
    li   t0, 0x00000800
    csrs mstatus, t0
    la   t0, s_entry
    csrw mepc, t0
    mret                       # Enter S-mode!

s_entry:
    # Now in S-mode! Clear sstatus.SPP (0 = U-mode) and SRET into u_entry
    li   t0, 0x00000100
    csrc sstatus, t0
    la   t0, u_entry
    csrw sepc, t0
    sret                       # Enter U-mode!

u_entry:
    # Now in U-mode!
    # 4a. Trigger ECALL -> must delegate to S-mode s_trap_handler (scause = 8)
    ecall
u_after_ecall:
    # Verify S-mode handler set s5 = 0xCAFE0008
    li   t0, 0xCAFE0008
    bne  s5, t0, fail_14

    # 4b. Attempt MRET from U-mode -> must trap to M-mode (mcause = 2, NOT delegated)
    la   s4, back_in_m_mode
    mret                       # Illegal in U-mode!
    addi s1, x0, 55            # Must be flushed!

back_in_m_mode:
    # Handler returned to M-mode (it sets MPP=M on this test via s6 flag? No, even simpler:
    # m_trap_handler checks if we trapped from U-mode on MRET and keeps us in M-mode by setting MPP=M!)
    li   t0, 2
    bne  s2, t0, fail_15       # mcause == 2 (Illegal Instruction)
    li   t0, 0x12345678
    bne  s1, t0, fail_16       # Canary untouched!

    # -------------------------------------------------------------------------
    # Test 5: S-mode TVM Trap (mstatus.TVM = 1 traps satp access in S-mode)
    # -------------------------------------------------------------------------
    # Set mstatus.TVM (bit 20 = 0x0010_0000) and MPP = S (0x800)
    li   t0, 0x00001800
    csrc mstatus, t0
    li   t0, 0x00100800
    csrs mstatus, t0
    la   t0, s_tvm_test
    csrw mepc, t0
    la   s4, after_tvm
    mret                       # Enter S-mode with TVM=1

s_tvm_test:
    csrr t0, satp              # Must trap to M-mode with mcause=2!
    addi s1, x0, 44            # Must be flushed!

after_tvm:
    li   t0, 2
    bne  s2, t0, fail_17       # mcause == 2 (TVM trap)
    li   t0, 0x12345678
    bne  s1, t0, fail_18       # Canary untouched!

    tohost_pass

# =============================================================================
# S-Mode Trap Handler (handles delegated U-mode ECALL)
# =============================================================================
s_trap_handler:
    csrr t0, scause
    li   t1, 8
    bne  t0, t1, fail_19
    li   s5, 0xCAFE0008        # Record delegated S-mode ECALL handled!
    csrr t0, sepc
    addi t0, t0, 4             # Advance past ECALL
    csrw sepc, t0
    sret                       # Return to U-mode!

# =============================================================================
# M-Mode Trap Handler
# =============================================================================
m_trap_handler:
    addi s0, s0, 1
    csrr s2, mcause
    csrr s3, mtval
    # If s0 == 1 (first illegal instr test), jump directly to after_ill
    li   t0, 1
    beq  s0, t0, m_ret_ill
    # Otherwise jump to s4 and force MPP = M (2'b11) so test continues in M-mode
    li   t0, 0x00001800
    csrs mstatus, t0
    csrw mepc, s4
    mret

m_ret_ill:
    la   t0, after_ill
    csrw mepc, t0
    mret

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
fail_19: tohost_fail 19
