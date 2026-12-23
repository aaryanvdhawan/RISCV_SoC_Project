# =============================================================================
# 14_smt_dual_hart.S — Phase 5: 2-Way SMT Dual-Hart System Verification & Perf
# =============================================================================
# Verifies end-to-end 2-way SMT execution on RISCV_Core + CLINT + PLIC + Sv32:
#   Phase A — Boot, mhartid & Bidirectional CLINT.msip Inter-Hart Signaling:
#     1. Hart 0 (mhartid=0) initializes shared RAM & dual Sv32 page tables,
#        then wakes parked Hart 1 (mhartid=1) from BootROM WFI via CLINT.msip[1].
#     2. Hart 1 verifies mhartid==1, checks shared mailbox, writes ack + fence,
#        and sends a live Machine Software Interrupt to Hart 0 via CLINT.msip[0].
#     3. Hart 0 services MSI (mcause=0x80000003), clears msip[0], checks ack.
#
#   Phase B — Independent Sv32 Page Tables (satp0 != satp1) & Concurrent Faults:
#     1. Hart 0 uses satp0 (ASID=1, root=0x8001_0000):
#          VA 0x5000_0000 -> PA 0x8003_0000 (RW+U+A+D)
#          VA 0x5000_1000 -> PA 0x8003_2000 (R+U+A, W=0 -> READ-ONLY!)
#     2. Hart 1 uses satp1 (ASID=2, root=0x8001_2000):
#          VA 0x5000_0000 -> PA 0x8003_1000 (RW+U+A+D)
#          VA 0x5000_1000 -> PA 0x8003_3000 (RW+U+A+D -> WRITABLE!)
#     3. Both harts synchronize at a barrier in U-mode (VA 0x6000_xxxx).
#     4. Hart 0 deliberately triggers 8 Store Page Faults (Cause 15) on VA
#        0x5000_1000 + 8 U-mode ECALLs (Cause 8) + branch mispredicts while
#        Hart 1 simultaneously runs 32 undisturbed iterations writing/reading
#        VA 0x5000_0000 & VA 0x5000_1000 + INT/FP ops with zero traps!
#     5. Both exit U->S->M; Hart 0 verifies all 4 physical pages, pf_cnt==8,
#        ecall_cnt==8, zero Hart 1 traps, and exact Hart 1 checksum.
#
#   Phase C — 2-Hart Aggregate SMT Throughput vs. Single-Hart Baseline:
#     1. Hart 1 sleeps cleanly in WFI while Hart 0 runs smt_work_kernel TWICE
#        (2 x 48 = 96 iterations of mixed dependent INT/MUL/FP latency chain).
#        Records cycles_1h, instret_1h.
#     2. Hart 0 wakes Hart 1 via CLINT.msip[1]; both synchronize and run
#        smt_work_kernel ONCE EACH concurrently (48 + 48 = 96 identical iters).
#        Records cycles_2h, instret_2h = instret_h0 + instret_h1.
#     3. Verifies exact kernel checksums on both harts AND cycles_2h < cycles_1h
#        (strictly positive SMT throughput speedup).
#     4. Writes 8-word telemetry block at PA 0x800F_0000 and flushes to DRAM:
#          [0]=0x534D5432 ("SMT2"), [1]=cycles_1h, [2]=instret_1h,
#          [3]=cycles_2h, [4]=instret_2h, [5]=h0_pf_cnt, [6]=h1_vm_chk, [7]=1
# =============================================================================

    # =========================================================================
    # Common Entry Point (0x8000_0000): Dispatch by mhartid
    # =========================================================================
    csrr t0, mhartid
    bnez t0, hart1_entry

    # =========================================================================
    # HART 0 — PHASE A: Init Shared RAM, Page Tables & Wake Hart 1
    # =========================================================================
    # Zero shared mailbox / barrier region (PA 0x8002_0000 .. 0x8002_003F)
    li   s0, 0x80020000
    li   t0, 0
h0_zero_mbox:
    add  t1, s0, t0
    sw   x0, 0(t1)
    addi t0, t0, 4
    li   t2, 64
    blt  t0, t2, h0_zero_mbox

    # Seed physical data pages for Phase B
    #   PA 0x8003_0000 (H0 VA 0x5000_0000): 0x00000000
    #   PA 0x8003_1000 (H1 VA 0x5000_0000): 0x00000000
    #   PA 0x8003_2000 (H0 RO VA 0x5000_1000): 0x5555AAAA (must remain untouched!)
    #   PA 0x8003_3000 (H1 RW VA 0x5000_1000): 0x00000000
    li   t0, 0x80030000
    sw   x0, 0(t0)
    li   t0, 0x80031000
    sw   x0, 0(t0)
    li   t0, 0x80032000
    li   t1, 0x5555AAAA
    sw   t1, 0(t0)
    li   t0, 0x80033000
    sw   x0, 0(t0)

    # -------------------------------------------------------------------------
    # Build Hart 0 Sv32 Page Tables (Root PA 0x8001_0000, L2 PA 0x8001_1000)
    # -------------------------------------------------------------------------
    # L1[0x200] (0x8001_0800): 4 MB S-mode identity 0x8000_0000 -> 0x8000_0000 (RWX+A+D, U=0, G=0)
    li   t0, 0x80010800
    li   t1, 0x200000CF
    sw   t1, 0(t0)
    # L1[0x180] (0x8001_0600): 4 MB U-mode superpage 0x6000_0000 -> 0x8000_0000 (RWX+U+A+D, G=0)
    li   t0, 0x80010600
    li   t1, 0x200000DF
    sw   t1, 0(t0)
    # L1[0x140] (0x8001_0500): pointer to L2 at PA 0x8001_1000 (PPN 0x80011)
    li   t0, 0x80010500
    li   t1, 0x20004401
    sw   t1, 0(t0)
    # L2[0] (0x8001_1000): VA 0x5000_0000 -> PA 0x8003_0000 (RW+U+A+D)
    # L2[1] (0x8001_1004): VA 0x5000_1000 -> PA 0x8003_2000 (R+U+A, W=0 READ-ONLY)
    li   t0, 0x80011000
    li   t1, 0x2000C0D7
    sw   t1, 0(t0)
    li   t1, 0x2000C853
    sw   t1, 4(t0)

    # -------------------------------------------------------------------------
    # Build Hart 1 Sv32 Page Tables (Root PA 0x8001_2000, L2 PA 0x8001_3000)
    # -------------------------------------------------------------------------
    # L1[0x200] (0x8001_2800): 4 MB S-mode identity 0x8000_0000 -> 0x8000_0000 (RWX+A+D, U=0, G=0)
    li   t0, 0x80012800
    li   t1, 0x200000CF
    sw   t1, 0(t0)
    # L1[0x180] (0x8001_2600): 4 MB U-mode superpage 0x6000_0000 -> 0x8000_0000 (RWX+U+A+D, G=0)
    li   t0, 0x80012600
    li   t1, 0x200000DF
    sw   t1, 0(t0)
    # L1[0x140] (0x8001_2500): pointer to L2 at PA 0x8001_3000 (PPN 0x80013)
    li   t0, 0x80012500
    li   t1, 0x20004C01
    sw   t1, 0(t0)
    # L2[0] (0x8001_3000): VA 0x5000_0000 -> PA 0x8003_1000 (RW+U+A+D)
    # L2[1] (0x8001_3004): VA 0x5000_1000 -> PA 0x8003_3000 (RW+U+A+D WRITABLE!)
    li   t0, 0x80013000
    li   t1, 0x2000C4D7
    sw   t1, 0(t0)
    li   t1, 0x2000CCD7
    sw   t1, 4(t0)
    fence

    # Evict ALL 4 ways + Victim Buffer for page-table sets (L1D sets 0, 16, 32)
    # from 4-way Tree-PLRU L1D -> L2_Cache so Sv32_PTW observes both harts' PTEs.
    # (6+ distinct tags per set guarantees every Tree-PLRU way is evicted.)
    li   t4, 0                  # 8 conflicting 4KB-strided addresses per set
h0_flush_pt_loop:
    li   t3, 0x80040000
    add  t3, t3, t4
    lw   x0, 0(t3)              # Set 0  (0x8001_0000/0800/1000/2000/2800/3000)
    lw   x0, 0x500(t3)          # Set 16 (0x8001_0500/2500)
    lw   x0, 0x600(t3)          # Set 32 (0x8001_0600/2600)
    li   t5, 0x1000
    add  t4, t4, t5
    li   t5, 0x8000
    blt  t4, t5, h0_flush_pt_loop
    fence

    # Install Hart 0 M-mode & S-mode trap handlers; enable MSI reception for Phase A
    la   t0, h0_m_trap_handler
    csrw mtvec, t0
    la   t0, h0_s_trap_handler
    csrw stvec, t0
    li   t0, 0xB100             # Delegate PF (12,13,15) + U-ECALL (8) to S-mode
    csrw medeleg, t0

    li   s10, 0                 # s10 = Hart 0 received CLINT.msip[0] IRQ count
    li   t0, 8                  # mie.MSIE = 1
    csrw mie, t0
    li   t0, 8                  # mstatus.MIE = 1
    csrs mstatus, t0

    # Publish mailbox ready flag and wake Hart 1 via CLINT.msip[1] (0x0200_0004)
    li   t0, 0xCAFE0001
    sw   t0, 0(s0)
    fence

    li   t1, 0x02000004         # CLINT.msip[1]
    li   t2, 1
    sw   t2, 0(t1)

    # Wait for Hart 1 to send live CLINT.msip[0] interrupt back to Hart 0
    li   t3, 4000
h0_wait_msip0:
    bnez s10, h0_got_msip0
    addi t3, t3, -1
    bnez t3, h0_wait_msip0
    j    fail_1

h0_got_msip0:
    # Disable interrupts before entering Phase B Sv32
    csrw mie, x0
    li   t0, 8
    csrc mstatus, t0

    fence
    lw   t0, 4(s0)              # Check Hart 1 ack word == 0xBEEF1111
    li   t1, 0xBEEF1111
    bne  t0, t1, fail_2
    li   t0, 1
    bne  s10, t0, fail_2

    # =========================================================================
    # HART 0 — PHASE B: Enable Sv32 (satp0) & Drop M -> S -> U
    # =========================================================================
    csrw sscratch, x0           # sscratch tracks H0 Store Page Fault count
    li   a6, 0                  # a6 tracks H0 U-mode ECALL stress count

    # satp0 = MODE(1)<<31 | ASID(1)<<22 | PPN(0x80010) = 0x8048_0010
    li   t0, 0x80480010
    csrw satp, t0
    sfence.vma

    # Drop M -> S (mstatus.MPP = 1 [S], MPIE = 0)
    li   t0, 0x1880
    csrc mstatus, t0
    li   t0, 0x0800
    csrs mstatus, t0
    la   t0, h0_smode_entry
    csrw mepc, t0
    mret

h0_smode_entry:
    # Drop S -> U (sstatus.SPP = 0 [U], SPIE = 0) into VA 0x6000_xxxx
    li   t0, 0x0120
    csrc sstatus, t0
    la   t0, h0_umode_entry
    li   t1, 0x20000000
    sub  t0, t0, t1             # Map PA 0x8000_xxxx -> U-mode VA 0x6000_xxxx
    csrw sepc, t0
    sret

h0_umode_entry:
    # U-mode shared mailbox VA = 0x6002_0000
    li   s0, 0x60020000
    li   t0, 1
    sw   t0, 8(s0)              # h0_in_vm = 1
    fence

    # Wait for Hart 1 to also enter U-mode Sv32 so both overlap maximally
h0_wait_h1_vm:
    lw   t1, 12(s0)             # h1_in_vm
    beqz t1, h0_wait_h1_vm
    fence

    # Concurrent Sv32 + Fault Stress Loop on Hart 0 (8 iterations):
    #   - Writes 0xAAAA_0000+i to VA 0x5000_0000 (PA 0x8003_0000)
    #   - Deliberately stores to RO VA 0x5000_1000 -> Store Page Fault (Cause 15)
    #   - Triggers U-mode ECALL (Cause 8, a0=0x100) -> S-mode trap & SRET
    #   - Verifies VA 0x5000_0000 untouched by Hart 1's concurrent writes to same VA!
    li   s1, 0x50000000
    li   s2, 0x50001000
    li   s3, 0                  # i = 0..7
    li   s4, 8
h0_vm_loop:
    li   s5, 0xAAAA0000
    add  s5, s5, s3
    sw   s5, 0(s1)              # Valid store to H0 PA 0x8003_0000

    # Intentional Store Page Fault on H0 RO page (while H1 writes same VA!)
    li   t1, 0xDEADBAD0
    sw   t1, 0(s2)              # Faults (Cause 15, stval=0x5000_1000); handler advances sepc+4

    # Intentional U-mode ECALL flush stress
    li   a0, 0x100
    ecall

    # Read back VA 0x5000_0000 -> must equal 0xAAAA_0000 + i (strict hart TLB isolation!)
    lw   t2, 0(s1)
    bne  t2, s5, h0_umode_fail

    addi s3, s3, 1
    blt  s3, s4, h0_vm_loop

    # Wait for Hart 1 to finish its 32-iter Sv32 loop
h0_wait_h1_vm_done:
    lw   t0, 16(s0)             # h1_vm_done
    beqz t0, h0_wait_h1_vm_done
    fence

    # Exit U-mode -> S-mode -> M-mode cleanly (a0 = 0x200)
    li   a0, 0x200
    ecall

h0_umode_fail:
    li   a0, 0x300
    ecall

    # =========================================================================
    # HART 0 — PHASE B VERIFICATION (Back in M-Mode, Bare Addressing)
    # =========================================================================
h0_phase_b_done:
    li   s0, 0x80020000
    fence

    # Verify Hart 1 reported no errors
    lw   t0, 24(s0)             # h1_vm_err
    bnez t0, fail_3

    # Verify Hart 0 took exactly 8 Store Page Faults and 8 stress ECALLs
    csrr s6, sscratch           # s6 = h0_pf_cnt
    li   t0, 8
    bne  s6, t0, fail_4
    bne  a6, t0, fail_4

    # Verify all 4 physical pages independently:
    #   PA 0x8003_0000 == 0xAAAA_0007 (H0 final write)
    #   PA 0x8003_1000 == 0x1111_001F (H1 final write to same VA 0x5000_0000!)
    #   PA 0x8003_2000 == 0x5555_AAAA (H0 RO page untouched despite 8 faulting stores!)
    #   PA 0x8003_3000 == 0x2222_001F (H1 final write to same VA 0x5000_1000!)
    li   t0, 0x80030000
    lw   t1, 0(t0)
    li   t2, 0xAAAA0007
    bne  t1, t2, fail_5

    li   t0, 0x80031000
    lw   t1, 0(t0)
    li   t2, 0x1111001F
    bne  t1, t2, fail_5

    li   t0, 0x80032000
    lw   t1, 0(t0)
    li   t2, 0x5555AAAA
    bne  t1, t2, fail_5

    li   t0, 0x80033000
    lw   t1, 0(t0)
    li   t2, 0x2222001F
    bne  t1, t2, fail_5

    # Verify Hart 1 checksum (sum_{i=0..31} ((0x11110000+i) ^ (0x22220000+i)) + i)
    # Notice for i in 0..31: (0x11110000+i)^(0x22220000+i) == 0x33330000!
    # Wait: (0x11110000+i) ^ (0x22220000+i) = 0x33330000 for all i < 65536!
    # Sum over 32 iters of (0x33330000 + i) = 32 * 0x33330000 + 496 = 0x666001F0
    lw   s7, 20(s0)             # s7 = h1_vm_checksum
    li   t0, 0x666001F0
    bne  s7, t0, fail_6

    # =========================================================================
    # HART 0 — PHASE C: 2-Hart Aggregate SMT Throughput vs. Single-Hart Baseline
    # =========================================================================
    # Wait until Hart 1 signals it is entering WFI sleep for Phase C1
h0_wait_h1_sleep:
    lw   t0, 28(s0)             # h1_c1_sleeping
    beqz t0, h0_wait_h1_sleep
    fence

    # Brief settle window so Hart 1 is parked in WFI (0 bandwidth contention)
    li   t0, 32
h0_settle_c1:
    addi t0, t0, -1
    bnez t0, h0_settle_c1

    # Warm up L1I / BTB with 1 call (discarded)
    jal  ra, smt_work_kernel
    mv   s11, a0                # Save expected exact kernel checksum in s11

    # --- Phase C1: Single-Hart Baseline (Hart 0 runs 2 x smt_work_kernel) ---
    csrr s2, mcycle
    csrr s3, minstret
    jal  ra, smt_work_kernel
    bne  a0, s11, fail_7
    jal  ra, smt_work_kernel
    bne  a0, s11, fail_7
    csrr t0, mcycle
    csrr t1, minstret
    sub  s4, t0, s2             # s4 = cycles_1h
    sub  s5, t1, s3             # s5 = instret_1h

    # --- Phase C2: 2-Hart SMT Concurrent Execution (H0 + H1 each run 1x kernel) ---
    # Wake Hart 1 via CLINT.msip[1]
    li   t0, 0x02000004
    li   t1, 1
    sw   t1, 0(t0)

    # Wait for Hart 1 to clear msip[1] and arrive at Phase C2 start barrier
h0_wait_h1_c2_rdy:
    lw   t0, 32(s0)             # h1_c2_ready
    beqz t0, h0_wait_h1_c2_rdy
    fence

    # Release Hart 1 & start timer simultaneously
    li   t0, 1
    sw   t0, 36(s0)             # h0_c2_go = 1
    fence

    csrr s2, mcycle
    csrr s3, minstret
    jal  ra, smt_work_kernel
    bne  a0, s11, fail_7
    csrr t1, minstret
    sub  s9, t1, s3             # s9 = instret_h0

    # Wait for Hart 1 to complete its concurrent kernel execution
h0_wait_h1_c2_done:
    lw   t0, 40(s0)             # h1_c2_done
    beqz t0, h0_wait_h1_c2_done
    fence
    csrr t0, mcycle
    sub  s8, t0, s2             # s8 = cycles_2h

    # Verify Hart 1 produced identical kernel checksum
    lw   t0, 48(s0)             # h1_c2_checksum
    bne  t0, s11, fail_7

    # Aggregate 2-hart retired instructions = instret_h0 + instret_h1
    lw   t0, 44(s0)             # h1_c2_instret
    add  s9, s9, t0             # s9 = instret_2h

    # Assert strict SMT throughput speedup: cycles_2h < cycles_1h!
    bgeu s8, s4, fail_8

    # =========================================================================
    # Write 8-Word Telemetry Block to PA 0x800F_0000 & Flush to DRAM
    # =========================================================================
    li   t6, 0x800F0000
    li   t0, 0x534D5432         # "SMT2"
    sw   t0, 0(t6)
    sw   s4, 4(t6)              # [1] cycles_1h
    sw   s5, 8(t6)              # [2] instret_1h
    sw   s8, 12(t6)             # [3] cycles_2h
    sw   s9, 16(t6)             # [4] instret_2h
    sw   s6, 20(t6)             # [5] h0_pf_cnt (8)
    sw   s7, 24(t6)             # [6] h1_vm_checksum (0x666001F0)
    li   t0, 1
    sw   t0, 28(t6)             # [7] done flag
    fence

    # Flush 2 telemetry cache lines (0x800F_0000 & 0x800F_0010) from L1D + L2 to DRAM
    li   t0, 0
h0_flush_telem_line:
    li   t1, 0x80100000
    add  t1, t1, t0
    li   t2, 8
h0_flush_telem_way:
    sw   x0, 0(t1)
    li   t3, 0x1000
    add  t1, t1, t3
    addi t2, t2, -1
    bnez t2, h0_flush_telem_way
    addi t0, t0, 16
    li   t4, 32
    blt  t0, t4, h0_flush_telem_line

    tohost_pass

# =============================================================================
# HART 0 TRAP HANDLERS
# =============================================================================
h0_m_trap_handler:
    csrr t0, mcause
    li   t1, 0x80000003         # Machine Software Interrupt (from Hart 1)
    beq  t0, t1, h0_handle_msi
    li   t1, 9                  # S-mode ECALL (Phase B clean exit)
    beq  t0, t1, h0_handle_smode_exit
    j    fail_9

h0_handle_msi:
    li   t2, 0x02000000         # Clear CLINT.msip[0]
    sw   x0, 0(t2)
    addi s10, s10, 1
    mret

h0_handle_smode_exit:
    csrw satp, x0
    sfence.vma
    li   t0, 0x200
    bne  a0, t0, fail_10        # Escalated S-mode/U-mode error
    li   t0, 0x1800             # mstatus.MPP = M (3)
    csrs mstatus, t0
    la   t0, h0_phase_b_done
    csrw mepc, t0
    mret

h0_s_trap_handler:
    csrr t0, scause
    li   t1, 15                 # Store Page Fault
    beq  t0, t1, h0_handle_spf
    li   t1, 8                  # U-mode ECALL
    beq  t0, t1, h0_handle_uecall
    li   a0, 0x301
    ecall                       # Escalate error to M-mode for tohost_fail

h0_handle_spf:
    csrr t0, stval
    li   t1, 0x50001000
    beq  t0, t1, h0_spf_ok
    li   a0, 0x302
    ecall
h0_spf_ok:
    csrr t0, sscratch
    addi t0, t0, 1
    csrw sscratch, t0
    csrr t0, sepc
    addi t0, t0, 4
    csrw sepc, t0
    sret

h0_handle_uecall:
    li   t1, 0x100              # Stress ECALL
    beq  a0, t1, h0_uecall_stress
    li   t1, 0x200              # Exit U-mode -> S-mode -> M-mode
    beq  a0, t1, h0_uecall_exit
    ecall                       # Escalate error (a0=0x300) to M-mode

h0_uecall_stress:
    addi a6, a6, 1
    csrr t0, sepc
    addi t0, t0, 4
    csrw sepc, t0
    sret

h0_uecall_exit:
    ecall                       # S-mode ECALL -> h0_m_trap_handler (Cause 9)

# =============================================================================
# HART 1 — FULL EXECUTION FLOW (Phases A, B, C)
# =============================================================================
hart1_entry:
    # Verify mhartid == 1
    csrr t0, mhartid
    li   t1, 1
    bne  t0, t1, fail_11

    # Install Hart 1 trap handlers (independent from Hart 0!)
    la   t0, h1_m_trap_handler
    csrw mtvec, t0
    la   t0, h1_s_trap_handler
    csrw stvec, t0
    li   t0, 0xB100
    csrw medeleg, t0

    # --- Phase A: Check mailbox, send ack & live CLINT.msip[0] to Hart 0 ---
    li   s0, 0x80020000
h1_wait_mbox:
    lw   t0, 0(s0)
    li   t1, 0xCAFE0001
    bne  t0, t1, h1_wait_mbox
    fence

    li   t0, 0xBEEF1111
    sw   t0, 4(s0)              # mbox_h1_ack
    fence

    li   t1, 0x02000000         # CLINT.msip[0] -> interrupt Hart 0!
    li   t2, 1
    sw   t2, 0(t1)

    # --- Phase B: Independent Sv32 (satp1 != satp0) & Undisturbed U-Mode Loop ---
    # satp1 = MODE(1)<<31 | ASID(2)<<22 | PPN(0x80012) = 0x8088_0012
    li   t0, 0x80880012
    csrw satp, t0
    sfence.vma

    # Drop M -> S -> U into VA 0x6000_xxxx
    li   t0, 0x1880
    csrc mstatus, t0
    li   t0, 0x0800
    csrs mstatus, t0
    la   t0, h1_smode_entry
    csrw mepc, t0
    mret

h1_smode_entry:
    li   t0, 0x0120
    csrc sstatus, t0
    la   t0, h1_umode_entry
    li   t1, 0x20000000
    sub  t0, t0, t1
    csrw sepc, t0
    sret

h1_umode_entry:
    li   s0, 0x60020000
    li   t0, 1
    sw   t0, 12(s0)             # h1_in_vm = 1
    fence

h1_wait_h0_vm:
    lw   t1, 8(s0)              # h0_in_vm
    beqz t1, h1_wait_h0_vm
    fence

    # Undisturbed 32-iteration U-mode loop using SAME VAs as Hart 0:
    #   VA 0x5000_0000 -> PA 0x8003_1000 (RW)
    #   VA 0x5000_1000 -> PA 0x8003_3000 (RW! While Hart 0 faults on same VA!)
    li   s1, 0x50000000
    li   s2, 0x50001000
    li   s3, 0                  # i = 0..31
    li   s4, 32
    li   s5, 0                  # checksum
h1_vm_loop:
    li   t0, 0x11110000
    add  t0, t0, s3
    sw   t0, 0(s1)

    li   t1, 0x22220000
    add  t1, t1, s3
    sw   t1, 0(s2)

    lw   t2, 0(s1)
    lw   t3, 0(s2)
    bne  t2, t0, h1_umode_fail
    bne  t3, t1, h1_umode_fail

    xor  t4, t2, t3
    add  t4, t4, s3
    add  s5, s5, t4

    addi s3, s3, 1
    blt  s3, s4, h1_vm_loop

    # Publish checksum & done flag to Hart 0
    sw   s5, 20(s0)             # h1_vm_checksum
    fence
    li   t0, 1
    sw   t0, 16(s0)             # h1_vm_done = 1
    fence

    # Exit U-mode -> S-mode -> M-mode cleanly (a0 = 0x200)
    li   a0, 0x200
    ecall

h1_umode_fail:
    li   a0, 0x300
    ecall

h1_phase_b_done:
    # --- Phase C1: Sleep cleanly in WFI while Hart 0 measures 1-hart baseline ---
    li   s0, 0x80020000
    li   t0, 8                  # mie.MSIE = 1 (mstatus.MIE stays 0 -> WFI falls through)
    csrw mie, t0
    li   t0, 1
    sw   t0, 28(s0)             # h1_c1_sleeping = 1
    fence

h1_c1_wfi_loop:
    wfi
    csrr t1, mip
    andi t1, t1, 8
    beqz t1, h1_c1_wfi_loop

    # Clear CLINT.msip[1] and mie
    li   t0, 0x02000004
    sw   x0, 0(t0)
    csrw mie, x0

    # --- Phase C2: Signal ready, wait for Hart 0 go, run concurrent kernel ---
    li   t0, 1
    sw   t0, 32(s0)             # h1_c2_ready = 1
    fence

h1_wait_c2_go:
    lw   t0, 36(s0)             # h0_c2_go
    beqz t0, h1_wait_c2_go
    fence

    csrr s2, minstret
    jal  ra, smt_work_kernel
    csrr s3, minstret
    sub  s4, s3, s2             # h1_c2_instret

    sw   s4, 44(s0)             # h1_c2_instret
    sw   a0, 48(s0)             # h1_c2_checksum
    fence
    li   t0, 1
    sw   t0, 40(s0)             # h1_c2_done = 1
    fence

    # Park Hart 1 cleanly in WFI until Hart 0 finishes tohost_pass
    csrw mie, x0
h1_park_forever:
    wfi
    j    h1_park_forever

# =============================================================================
# HART 1 TRAP HANDLERS
# =============================================================================
h1_m_trap_handler:
    csrr t0, mcause
    li   t1, 9                  # Expected S-mode ECALL exiting Phase B
    beq  t0, t1, h1_handle_smode_exit
    li   t2, 0x80020000
    li   t3, 12
    sw   t3, 24(t2)
    j    fail_12

h1_handle_smode_exit:
    csrw satp, x0
    sfence.vma
    li   t0, 0x1800             # mstatus.MPP = M (3)
    csrs mstatus, t0
    la   t0, h1_phase_b_done
    csrw mepc, t0
    mret

h1_s_trap_handler:
    csrr t0, scause
    li   t1, 8                  # Only expected U-mode ECALL (a0 == 0x200)
    bne  t0, t1, h1_unexpected_strap
    li   t1, 0x200
    bne  a0, t1, h1_unexpected_strap
    ecall                       # Escalate to h1_m_trap_handler (Cause 9)

h1_unexpected_strap:
    li   t2, 0x80020000
    li   t3, 13
    sw   t3, 24(t2)
    j    fail_13

# =============================================================================
# SHARED BENCHMARK SUBROUTINE: smt_work_kernel
#   48 iterations of a latency-bound dependent INT/MUL/FP chain.
#   Single-hart execution stalls on serial RAW dependencies; 2-way SMT overlaps
#   Hart 0 and Hart 1 across 4x ALU + 2x RV32M + 3x ACU + 2x FMA subcores!
#   Clobbers: a0-a5, t0-t4, f1-f5. Returns deterministic checksum in a0.
# =============================================================================
smt_work_kernel:
    li   a0, 0x12345678
    li   a1, 3
    li   a2, 5
    li   a3, 7
    li   a4, 48                 # 48 iterations

    # Initialize exact binary FP operands: f1 = 1.0f, f2 = 0.5f, f3 = 0.25f, f4 = 1.5f
    li   t0, 0x3F800000         # 1.0f
    fmv.w.x f1, t0
    li   t0, 0x3F000000         # 0.5f
    fmv.w.x f2, t0
    li   t0, 0x3E800000         # 0.25f
    fmv.w.x f3, t0
    li   t0, 0x3FC00000         # 1.5f
    fmv.w.x f4, t0

smt_kern_loop:
    # Dependent INT + RV32M latency chain
    mul  a0, a0, a1
    add  a0, a0, a2
    mul  a0, a0, a3
    xor  a0, a0, a4
    mul  a0, a0, a2
    add  a0, a0, a1
    # Dependent IEEE-754 FP latency chain (ACU + FMA)
    fadd.s f1, f1, f2           # f1 += 0.5f (exact)
    fmul.s f5, f1, f2           # f5 = f1 * 0.5f (exact)
    fadd.s f4, f4, f3           # f4 += 0.25f (exact)
    fmul.s f5, f5, f2           # f5 *= 0.5f (exact)
    fadd.s f1, f1, f3           # f1 += 0.25f (exact)
    addi a4, a4, -1
    bnez a4, smt_kern_loop

    # Fold FP bits into final integer checksum in a0
    fmv.x.w t0, f1
    fmv.x.w t1, f4
    fmv.x.w t2, f5
    xor  a0, a0, t0
    xor  a0, a0, t1
    xor  a0, a0, t2
    ret

# =============================================================================
# Failure Exit Codes
# =============================================================================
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
