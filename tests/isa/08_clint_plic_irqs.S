# =============================================================================
# Test 08: CLINT (msip, mtime, mtimecmp), PLIC MMIO, and Unmapped DECERR Faults
# =============================================================================

    # Install M-mode trap handler (mtvec Direct mode)
    la   t0, m_trap_handler
    csrw mtvec, t0

    # -------------------------------------------------------------------------
    # Test 1: CLINT mtime & time CSR advancing
    # -------------------------------------------------------------------------
    li   t1, 0x0200BFF8        # CLINT mtime_lo
    lw   t2, 0(t1)
    csrr t3, time
    nop
    nop
    nop
    lw   t4, 0(t1)
    bgeu t2, t4, fail_1        # mtime must advance
    beqz t3, fail_2            # time CSR must be non-zero

    # -------------------------------------------------------------------------
    # Test 2: CLINT Software Interrupt (msip -> mcause = 0x80000003)
    # -------------------------------------------------------------------------
    li   s0, 0                 # IRQ/trap count
    li   s1, 0                 # Last mcause
    li   s2, 0                 # Last mtval

    li   t0, 0x8               # mie.MSIE (bit 3)
    csrw mie, t0
    li   t0, 0x8               # mstatus.MIE (bit 3)
    csrs mstatus, t0

    li   t1, 0x02000000        # CLINT msip
    li   t2, 1
    sw   t2, 0(t1)             # Trigger MSIP

    # Wait for interrupt delivery
    li   t3, 32
wait_msip:
    bnez s0, check_msip
    addi t3, t3, -1
    bnez t3, wait_msip
    j    fail_2

check_msip:
    li   t0, 1
    bne  s0, t0, fail_2
    li   t0, 0x80000003
    bne  s1, t0, fail_2

    # -------------------------------------------------------------------------
    # Test 3: CLINT Timer Interrupt (mtime >= mtimecmp -> mcause = 0x80000007)
    # -------------------------------------------------------------------------
    li   s0, 0
    li   s1, 0

    li   t1, 0x02004000        # CLINT mtimecmp_lo
    li   t2, 0x02004004        # CLINT mtimecmp_hi
    li   t3, 0xFFFFFFFF
    sw   t3, 0(t2)             # Prevent spurious match while updating lo

    li   t4, 0x0200BFF8        # CLINT mtime_lo
    lw   t5, 0(t4)
    addi t5, t5, 48            # Fire ~48 cycles from now
    sw   t5, 0(t1)
    sw   x0, 0(t2)             # Arm mtimecmp_hi = 0

    li   t0, 0x80              # mie.MTIE (bit 7)
    csrw mie, t0
    li   t0, 0x8               # mstatus.MIE (bit 3)
    csrs mstatus, t0

    li   t3, 200
wait_mtip:
    bnez s0, check_mtip
    addi t3, t3, -1
    bnez t3, wait_mtip
    j    fail_3

check_mtip:
    li   t0, 1
    bne  s0, t0, fail_3
    li   t0, 0x80000007
    bne  s1, t0, fail_3

    # Disable interrupts before synchronous fault tests
    csrw mie, x0
    li   t0, 0x8
    csrc mstatus, t0

    # -------------------------------------------------------------------------
    # Test 4: PLIC MMIO Register RW & Claim=0
    # -------------------------------------------------------------------------
    li   t1, 0x0C000004        # Source 1 priority
    li   t2, 5
    sw   t2, 0(t1)
    lw   t3, 0(t1)
    bne  t3, t2, fail_4

    li   t1, 0x0C002000        # Context 0 enable
    li   t2, 0x2               # Enable source 1
    sw   t2, 0(t1)
    lw   t3, 0(t1)
    bne  t3, t2, fail_4

    li   t1, 0x0C200000        # Context 0 threshold
    li   t2, 2
    sw   t2, 0(t1)

    li   t1, 0x0C200004        # Context 0 claim (no pending -> 0)
    lw   t3, 0(t1)
    bnez t3, fail_4

    # -------------------------------------------------------------------------
    # Test 5: Unmapped MMIO & BootROM-Write DECERR Bus Faults
    # -------------------------------------------------------------------------
    li   s0, 0
    li   s1, 0
    li   s2, 0
    li   t6, 0x20000000        # Unmapped address
    la   s4, after_decerr_ld
    lw   t0, 0(t6)             # Load Access Fault (cause = 5)
    j    fail_5
after_decerr_ld:
    li   t0, 5
    bne  s1, t0, fail_5
    bne  s2, t6, fail_5

    li   s0, 0
    li   s1, 0
    li   s2, 0
    la   s4, after_decerr_st
    sw   t0, 0(t6)             # Store Access Fault (cause = 7)
    j    fail_6
after_decerr_st:
    li   t0, 7
    bne  s1, t0, fail_6
    bne  s2, t6, fail_6

    li   s0, 0
    li   s1, 0
    li   s2, 0
    li   t6, 0x00000000        # BootROM (Read-Only)
    la   s4, after_rom_st
    sw   t0, 0(t6)             # Store Access Fault (cause = 7)
    j    fail_7
after_rom_st:
    li   t0, 7
    bne  s1, t0, fail_7
    bne  s2, t6, fail_7

    # -------------------------------------------------------------------------
    # All Tests Passed -> Write 1 to tohost (via cache-evicting tohost_pass)
    # -------------------------------------------------------------------------
    tohost_pass

    # -------------------------------------------------------------------------
    # M-mode Trap Handler
    # -------------------------------------------------------------------------
m_trap_handler:
    addi s0, s0, 1
    csrr s1, mcause
    csrr s2, mtval

    # Check if interrupt (MSB of mcause == 1)
    blt  s1, x0, handle_irq

    # Synchronous exception: redirect mepc to s4
    csrw mepc, s4
    mret

handle_irq:
    li   t0, 0x80000003
    beq  s1, t0, clr_msip
    li   t0, 0x80000007
    beq  s1, t0, clr_mtip
    mret

clr_msip:
    li   t0, 0x02000000
    sw   x0, 0(t0)
    mret

clr_mtip:
    li   t0, 0x02004004
    li   t1, 0xFFFFFFFF
    sw   t1, 0(t0)
    mret

    # -------------------------------------------------------------------------
    # Failure Exit Codes
    # -------------------------------------------------------------------------
fail_1: tohost_fail 1
fail_2: tohost_fail 2
fail_3: tohost_fail 3
fail_4: tohost_fail 4
fail_5: tohost_fail 5
fail_6: tohost_fail 6
fail_7: tohost_fail 7
