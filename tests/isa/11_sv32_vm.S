# 11_sv32_vm.S
# Sub-Phase 3B: Full Sv32 OS-Style Virtual Memory & Zero-Synonym VIPT System Test
#
# Verifies:
#   1. 2-level Sv32 Page Table Walk (4 KB pages) & 1-level 4 MB Superpage Walk
#   2. M-mode -> S-mode (MRET) -> U-mode (SRET) under satp.MODE=1 (Sv32)
#   3. Zero-Synonym VIPT Coherence: store via VA1=0x5000_0000, load via VA2=0x5000_2000
#      (both mapped to PA=0x8003_0000) -> bit-exact hit with zero aliasing
#   4. 4 MB Superpage execution (U-mode runs at VA 0x6000_xxxx -> PA 0x8000_xxxx) & data access
#   5. Precise Store Page Fault (Cause 15) delegated to S-mode on RO page 0x5000_1000
#      with stval == 0x5000_1000 and unmodified physical memory
#   6. Dynamic PTE Remap (0x5000_3000: PA 0x8003_2000 -> PA 0x8003_3000) + selective SFENCE.VMA

    # =========================================================================
    # 1. M-Mode Bootloader: Initialize test pages & build 2-level Sv32 tables
    # =========================================================================
    # Seed physical pages before enabling paging:
    #   PA 0x8003_1000 (RO page):        0xA5A55A5A
    #   PA 0x8003_2000 (initial remap):  0x1111AAAA
    #   PA 0x8003_3000 (updated remap):  0x2222BBBB
    li   x1, 0x80031000
    li   x2, 0xA5A55A5A
    sw   x2, 0(x1)

    li   x1, 0x80032000
    li   x2, 0x1111AAAA
    sw   x2, 0(x1)

    li   x1, 0x80033000
    li   x2, 0x2222BBBB
    sw   x2, 0(x1)

    # Root L1 Page Table at PA 0x8001_0000 (PPN = 0x80010)
    #   L1[0x200] (offset 0x800): 4 MB Identity Superpage 0x8000_0000 -> 0x8000_0000 (S-mode RWX+G+A+D, U=0)
    #     PTE = (0x80000 << 10) | 0xEF = 0x2000_00EF
    li   x1, 0x80010800
    li   x2, 0x200000EF
    sw   x2, 0(x1)

    #   L1[0x180] (offset 0x600): 4 MB U-mode Superpage 0x6000_0000 -> 0x8000_0000 (U-mode RWX+A+D)
    #     PTE = (0x80000 << 10) | 0xDF = 0x2000_00DF
    li   x1, 0x80010600
    li   x2, 0x200000DF
    sw   x2, 0(x1)

    #   L1[0x140] (offset 0x500): Non-leaf Pointer to L2 table at PA 0x8001_1000 (PPN = 0x80011)
    #     PTE = (0x80011 << 10) | 0x01 = 0x2000_4401
    li   x1, 0x80010500
    li   x2, 0x20004401
    sw   x2, 0(x1)

    # L2 Page Table at PA 0x8001_1000 (for VA 0x5000_xxxx):
    #   L2[0] (VA 0x5000_0000 -> PA 0x8003_0000, RW+U+A+D): (0x80030 << 10) | 0xD7 = 0x2000_C0D7
    #   L2[1] (VA 0x5000_1000 -> PA 0x8003_1000, R+U+A, W=0): (0x80031 << 10) | 0x53 = 0x2000_C453
    #   L2[2] (VA 0x5000_2000 -> PA 0x8003_0000, RW+U+A+D, VIPT synonym!): 0x2000_C0D7
    #   L2[3] (VA 0x5000_3000 -> PA 0x8003_2000, RW+U+A+D): (0x80032 << 10) | 0xD7 = 0x2000_C8D7
    li   x1, 0x80011000
    li   x2, 0x2000C0D7
    sw   x2, 0(x1)
    li   x2, 0x2000C453
    sw   x2, 4(x1)
    li   x2, 0x2000C0D7
    sw   x2, 8(x1)
    li   x2, 0x2000C8D7
    sw   x2, 12(x1)
    fence

    # Flush dirty page-table lines from 4-way L1D -> L2_Cache so Sv32_PTW sees them!
    # L1D sets to clean: 0x80010800 (set 0), 0x80010600 (set 32), 0x80010500 (set 16), 0x80011000 (set 0)
    # 4 conflicting loads at +0x1000 stride evict each dirty L1D line cleanly into L2_Cache.
    li   x3, 0x80040800
    lw   x0, 0(x3)
    li   x3, 0x80041800
    lw   x0, 0(x3)
    li   x3, 0x80042800
    lw   x0, 0(x3)
    li   x3, 0x80043800
    lw   x0, 0(x3)

    li   x3, 0x80040600
    lw   x0, 0(x3)
    li   x3, 0x80041600
    lw   x0, 0(x3)
    li   x3, 0x80042600
    lw   x0, 0(x3)
    li   x3, 0x80043600
    lw   x0, 0(x3)

    li   x3, 0x80040500
    lw   x0, 0(x3)
    li   x3, 0x80041500
    lw   x0, 0(x3)
    li   x3, 0x80042500
    lw   x0, 0(x3)
    li   x3, 0x80043500
    lw   x0, 0(x3)

    li   x3, 0x80040000
    lw   x0, 0(x3)
    li   x3, 0x80041000
    lw   x0, 0(x3)
    li   x3, 0x80042000
    lw   x0, 0(x3)
    li   x3, 0x80043000
    lw   x0, 0(x3)

    # Set up trap vectors & delegation:
    #   mtvec = m_trap_handler (handles S-mode ECALL Cause 9 for final pass/fail)
    #   stvec = s_trap_handler (handles U-mode Store Page Fault 15 & U-mode ECALL 8)
    #   medeleg = (1<<15) | (1<<13) | (1<<12) | (1<<8) = 0xB100
    la   x1, m_trap_handler
    csrw mtvec, x1

    la   x1, s_trap_handler
    csrw stvec, x1

    li   x1, 0xB100
    csrw medeleg, x1

    # Enable Sv32 paging: satp = MODE(1)<<31 | ASID(1)<<22 | PPN(0x80010) = 0x8048_0010
    li   x1, 0x80480010
    csrw satp, x1
    sfence.vma x0, x0

    # Clear test-progress tracking registers:
    #   x25 = Store Page Fault seen flag
    #   x26 = Remap done flag
    li   x25, 0
    li   x26, 0

    # Drop M-mode -> S-mode (mstatus.MPP = 01, mepc = s_mode_entry)
    li   x1, 0x00000800
    csrw mstatus, x1
    la   x1, s_mode_entry
    csrw mepc, x1
    mret

    # =========================================================================
    # 2. S-Mode Kernel Entry (running under Sv32 identity 4 MB superpage)
    # =========================================================================
s_mode_entry:
    # Compute U-mode entry VA in the 4 MB superpage: (u_mode_entry - 0x8000_0000) + 0x6000_0000
    la   x1, u_mode_entry
    li   x2, 0x20000000
    sub  x1, x1, x2
    csrw sepc, x1

    # sstatus.SPP = 0 (U-mode)
    csrw sstatus, x0
    sret

    # =========================================================================
    # 3. U-Mode Program (running at VA 0x6000_xxxx via 4 MB Superpage!)
    # =========================================================================
u_mode_entry:
    # --- Test 1: Zero-Synonym VIPT Coherence ---
    # Store 0xCAFEBABE via VA1 = 0x5000_0000, load via VA2 = 0x5000_2000 (same PA 0x8003_0000)
    li   x10, 0x50000000
    li   x11, 0x50002000
    li   x12, 0xCAFEBABE
    sw   x12, 0(x10)
    lw   x13, 0(x11)
    bne  x13, x12, u_fail_1

    # Also test reverse direction at offset +4
    li   x14, 0x12345678
    sw   x14, 4(x11)
    lw   x15, 4(x10)
    bne  x15, x14, u_fail_2

    # --- Test 2: 4 MB Superpage Data R/W (VA 0x6003_4000 -> PA 0x8003_4000) ---
    li   x10, 0x60034000
    li   x12, 0xFEEDFACE
    sw   x12, 0(x10)
    lw   x13, 0(x10)
    bne  x13, x12, u_fail_3

    # --- Test 3: Precise Store Page Fault (Cause 15) on RO page 0x5000_1000 ---
    li   x10, 0x50001000
    li   x12, 0xDEADBEEF
    sw   x12, 0(x10)       # MUST trap to s_trap_handler (Cause 15, stval=0x5000_1000)

    # Verify handler ran (x25 == 1) AND RO page was NOT modified (still 0xA5A55A5A)
    li   x14, 1
    bne  x25, x14, u_fail_4
    lw   x13, 0(x10)
    li   x14, 0xA5A55A5A
    bne  x13, x14, u_fail_5

    # --- Test 4: Dynamic PTE Remap + Selective SFENCE.VMA ---
    li   x10, 0x50003000
    lw   x13, 0(x10)       # Populates D-TLB with initial PA 0x8003_2000 -> 0x1111AAAA
    li   x14, 0x1111AAAA
    bne  x13, x14, u_fail_6

    # Request S-mode to remap 0x5000_3000 -> PA 0x8003_3000 and run SFENCE.VMA
    li   x17, 1            # syscall 1 = remap page
    ecall

    # Reload 0x5000_3000 -> MUST see 0x2222BBBB after SFENCE.VMA!
    lw   x13, 0(x10)
    li   x14, 0x2222BBBB
    bne  x13, x14, u_fail_7

    # All U-mode tests passed! Syscall 0 = PASS
    li   x17, 0
    ecall

u_fail_1:
    li x17, 11
    ecall
u_fail_2:
    li x17, 12
    ecall
u_fail_3:
    li x17, 13
    ecall
u_fail_4:
    li x17, 14
    ecall
u_fail_5:
    li x17, 15
    ecall
u_fail_6:
    li x17, 16
    ecall
u_fail_7:
    li x17, 17
    ecall

    # =========================================================================
    # 4. S-Mode Trap Handler (Store Page Fault 15 & U-mode ECALL 8)
    # =========================================================================
s_trap_handler:
    csrr x20, scause
    li   x21, 15
    beq  x20, x21, s_handle_store_pf

    li   x21, 8
    beq  x20, x21, s_handle_ucall

    # Unexpected S-mode trap -> signal fail via M-mode ECALL
    li   x17, 99
    ecall

s_handle_store_pf:
    # Verify stval == 0x5000_1000
    csrr x22, stval
    li   x23, 0x50001000
    bne  x22, x23, s_fail_pf
    li   x25, 1
    # Advance sepc past faulting SW instruction (+4) and return to U-mode
    csrr x22, sepc
    addi x22, x22, 4
    csrw sepc, x22
    sret

s_fail_pf:
    li   x17, 20
    ecall

s_handle_ucall:
    # x17 == 1: Remap L2[3] (0x8001_100C) -> PA 0x8003_3000 (0x2000_CCD7), flush L1D, selective SFENCE.VMA
    li   x21, 1
    beq  x17, x21, s_do_remap

    # Otherwise forward pass/fail code in x17 to M-mode via S-mode ECALL (Cause 9)
    ecall

s_do_remap:
    li   x22, 0x8001100C
    li   x23, 0x2000CCD7   # (0x80033 << 10) | 0xD7
    sw   x23, 0(x22)
    fence

    # Flush dirty L1D Set 0 line (0x8001_1000) to L2_Cache for PTW visibility
    li   x22, 0x80044000
    lw   x0, 0(x22)
    li   x22, 0x80045000
    lw   x0, 0(x22)
    li   x22, 0x80046000
    lw   x0, 0(x22)
    li   x22, 0x80047000
    lw   x0, 0(x22)

    # Selective SFENCE.VMA for VA = 0x5000_3000, ASID = 1
    li   x22, 0x50003000
    li   x23, 1
    sfence.vma x22, x23
    li   x26, 1

    # Advance sepc past ECALL (+4) and return to U-mode
    csrr x22, sepc
    addi x22, x22, 4
    csrw sepc, x22
    sret

    # =========================================================================
    # 5. M-Mode Trap Handler (receives S-mode ECALL Cause 9 with code in x17)
    # =========================================================================
m_trap_handler:
    # Disable paging for clean tohost writeback
    csrw satp, x0
    sfence.vma x0, x0

    bne  x17, x0, m_fail
    tohost_pass

m_fail:
    tohost_exit x17
