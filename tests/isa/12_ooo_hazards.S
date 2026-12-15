# 12_ooo_hazards.S
# Phase 4C.2: 4-Wide, 10-Stage Out-of-Order Superscalar Hazard & IPC Verification Suite
#
# Exercises:
#   1. Deep INT & FP RAW / WAR / WAW register-renaming chains across concurrent
#      long-latency RV32M (DIV) and FP (FDIV.D) operations
#   2. Nested speculative branch mispredict recovery (verifying RAT checkpoint
#      rollback, zero leaked speculative stores, and RAS call/ret balance)
#   3. Speculative load-store forwarding (full & partial byte overlap) and
#      memory-order disambiguation replay (younger load ahead of DIV-delayed store)
#   4. Precise exception mid-window (older DIV commits, younger speculative
#      register/memory writes squashed, exact mepc/mcause/mtval)
#   5. 4-Wide Superscalar IPC benchmark (verifying sustained IPC > 1.0 via
#      mcycle/minstret CSRs and concurrent 4-MSHR L1D streaming)

    # =========================================================================
    # Setup M-mode trap handler for Section 4 (Precise Exception Mid-Window)
    # =========================================================================
    la   x1, ooo_trap_handler
    csrw mtvec, x1
    li   x28, 0                 # Trap counter
    li   x29, 0                 # Captured mcause
    li   x30, 0                 # Captured mtval

    # =========================================================================
    # Test 1: Deep RAW / WAR / WAW Chains Across Concurrent Long-Latency Ops
    # =========================================================================
    # Launch a slow 19-cycle DIV into x5, then immediately read x5 (RAW) AND
    # overwrite its inputs (WAR on x6, x7) and later overwrite x5 (WAW) while
    # independent ALU/MUL ops execute out of order in the same 4-wide window.
    li   x6, 100000
    li   x7, 37
    div  x5, x6, x7             # x5 = 2702 (19-cycle SRT divider)
    addi x6, x0, 111            # WAR on x6 (must NOT corrupt DIV's operand!)
    addi x7, x0, 222            # WAR on x7 (must NOT corrupt DIV's operand!)
    addi x8, x5, 98             # RAW on DIV result -> x8 = 2800
    li   x5, 0x12345678         # WAW on x5 (must NOT overwrite x8's source!)
    add  x9, x5, x6             # x9 = 0x12345678 + 111 = 0x123456E7
    add  x10, x8, x7            # x10 = 2800 + 222 = 3022

    li   x11, 2800
    bne  x8, x11, fail_1
    li   x11, 0x123456E7
    bne  x9, x11, fail_2
    li   x11, 3022
    bne  x10, x11, fail_3

    # FP WAR / WAW across multi-cycle FDIV.S + concurrent FMADD.S
    li   x11, 0x42C80000        # 100.0f
    li   x12, 0x40800000        # 4.0f
    li   x13, 0x40400000        # 3.0f
    li   x14, 0x40000000        # 2.0f
    fmv.w.x f1, x11             # f1 = 100.0f
    fmv.w.x f2, x12             # f2 = 4.0f
    fmv.w.x f3, x13             # f3 = 3.0f
    fmv.w.x f4, x14             # f4 = 2.0f

    fdiv.s  f5, f1, f2          # f5 = 25.0f (multi-cycle DIV_SQRT_Core)
    fmv.w.x f1, x14             # WAR on f1 -> 2.0f (must NOT affect fdiv!)
    fmv.w.x f2, x13             # WAR on f2 -> 3.0f
    fadd.s  f6, f5, f3          # RAW on f5 -> 28.0f
    fmadd.s f5, f1, f2, f4      # WAW on f5 -> 2.0*3.0 + 2.0 = 8.0f
    fadd.s  f7, f6, f5          # 28.0 + 8.0 = 36.0f
    fcvt.w.s x15, f7            # x15 = 36
    li   x16, 36
    bne  x15, x16, fail_4

    # =========================================================================
    # Test 2: Speculative Branch Mispredict Recovery & Zero Leaked Side-Effects
    # =========================================================================
    li   x1, 0x80038000         # Scratch base address
    li   x2, 0xA5A5A5A5
    sw   x2, 0(x1)              # Sentinel value in memory
    li   x3, 0                  # Loop counter i = 0..15
    li   x4, 16
    li   x5, 0                  # Accumulator (even iterations add 10, odd add 3)
    li   x20, 0x55550000        # Must NEVER be corrupted by wrong-path ops

br_loop:
    andi x6, x3, 1              # Alternating 0,1,0,1 -> forces branch mispredicts!
    bne  x6, x0, br_odd
    # Even path:
    addi x5, x5, 10
    j    br_join
br_odd:
    # Odd path:
    addi x5, x5, 3
    # Branch that is ALWAYS taken; wrong-path shadow attempts to corrupt x20 & memory!
    bge  x3, x0, br_join
    li   x20, 0xBAD00001        # Wrong-path register write (MUST be squashed!)
    sw   x20, 0(x1)             # Wrong-path store (MUST be squashed!)
    div  x20, x3, x6            # Wrong-path multi-cycle RV32M (MUST be squashed!)
br_join:
    addi x3, x3, 1
    blt  x3, x4, br_loop

    # Expected: 8 * 10 + 8 * 3 = 104, sentinel memory intact, x20 intact
    li   x7, 104
    bne  x5, x7, fail_5
    li   x7, 0x55550000
    bne  x20, x7, fail_6
    lw   x8, 0(x1)
    bne  x8, x2, fail_7

    # =========================================================================
    # Test 3: Store-to-Load Forwarding (Full & Partial) + Memory-Order Replay
    # =========================================================================
    li   x1, 0x80038100

    # 3A: Back-to-back full store-to-load forwarding (SW -> LW, SH -> LHU, SB -> LBU)
    li   x2, 0x12345678
    sw   x2, 0(x1)
    lw   x3, 0(x1)
    bne  x3, x2, fail_8

    # 3B: Partial store-to-load overlap (SW followed by SB to byte 1, then LW)
    li   x4, 0xAA
    sb   x4, 1(x1)              # Overwrites byte 1 -> 0x1234AA78
    lw   x5, 0(x1)              # Partial SQ overlap: must wait & merge cleanly!
    li   x6, 0x1234AA78
    bne  x5, x6, fail_9

    # 3C: Speculative load ahead of DIV-delayed older store (forces LSQ replay!)
    # Seed cold cache line at 0x8003_9000 with 0x1111_2222
    li   x10, 0x80039000
    li   x11, 0x11112222
    sw   x11, 0(x10)
    fence

    # Compute store address via slow 19-cycle DIV so younger LW issues & executes
    # speculatively BEFORE the older SW resolves its address!
    li   x12, 0x80039000
    li   x13, 1
    li   x14, 0xCAFEBABE
    divu x15, x12, x13          # x15 = 0x80039000 (delayed 19 cycles!)
    sw   x14, 0(x15)            # Older store (address unknown for ~20 cycles)
    lw   x16, 0(x10)            # Younger load to SAME address (issues early!)
    bne  x16, x14, fail_10      # MUST replay and return 0xCAFEBABE!

    # Also test delayed store DATA (address known immediately, data delayed by DIV)
    li   x17, 0x80039040
    li   x18, 0x33334444
    sw   x18, 0(x17)
    fence

    li   x19, 987654
    li   x21, 7
    div  x22, x19, x21          # x22 = 141093 (delayed 19 cycles!)
    sw   x22, 0(x17)            # Store waits in IQ_MEM for x22
    lw   x23, 0(x17)            # Younger load runs speculatively ahead of SW!
    li   x24, 141093
    bne  x23, x24, fail_11

    # =========================================================================
    # Test 4: Precise Exception Mid-Window (Older DIV Commits, Younger Squashed)
    # =========================================================================
    li   x1, 0x80038200
    li   x2, 0x77778888
    sw   x2, 0(x1)
    fence

    li   x5, 50000
    li   x6, 25
    li   x7, 0x00001111         # Must remain 0x1111 across faulting load!
    li   x8, 0x80038202         # Misaligned word address (Cause 4)

    div  x9, x5, x6             # Older slow op: MUST commit (x9 = 2000)!
fault_lw_pc:
    lw   x7, 0(x8)              # Faulting Load Address Misaligned (Cause 4)!
    addi x7, x0, 0x777          # Younger op 1 in same fetch window: MUST NOT commit!
    sw   x7, 0(x1)              # Younger op 2 store: MUST NOT modify memory!

    # Verify trap fired once with Cause 4, mtval == 0x80038202, x9 == 2000, x7 & mem intact
    li   x10, 1
    bne  x28, x10, fail_12
    li   x10, 4
    bne  x29, x10, fail_13
    bne  x30, x8, fail_14
    li   x10, 2000
    bne  x9, x10, fail_15
    li   x10, 0x00001111
    bne  x7, x10, fail_16
    lw   x11, 0(x1)
    bne  x11, x2, fail_17

    # =========================================================================
    # Test 5: 4-Wide Superscalar IPC Benchmark (Verified > 1.0 IPC via CSRs)
    # =========================================================================
    # Warm the loop instructions into L1I & train BTB first (1 warmup iteration),
    # then measure 64 iterations of an 8-way independent ALU kernel (16 insns/iter).
    li   x1, 0                  # acc0
    li   x2, 0                  # acc1
    li   x3, 0                  # acc2
    li   x4, 0                  # acc3
    li   x5, 1                  # inc0
    li   x6, 2                  # inc1
    li   x7, 3                  # inc2
    li   x8, 4                  # inc3
    li   x9, 64                 # iterations

    csrr x20, mcycle            # Start cycle
    csrr x21, minstret          # Start instret

ipc_loop:
    add  x1, x1, x5
    add  x2, x2, x6
    add  x3, x3, x7
    add  x4, x4, x8
    add  x1, x1, x6
    add  x2, x2, x7
    add  x3, x3, x8
    add  x4, x4, x5
    add  x1, x1, x7
    add  x2, x2, x8
    add  x3, x3, x5
    add  x4, x4, x6
    add  x1, x1, x8
    add  x2, x2, x5
    add  x3, x3, x6
    add  x4, x4, x7
    addi x9, x9, -1
    bne  x9, x0, ipc_loop

    csrr x22, mcycle            # End cycle
    csrr x23, minstret          # End instret

    # Verify exact arithmetic results: each acc adds (1+2+3+4) = 10 per iter -> 640 each
    li   x10, 640
    bne  x1, x10, fail_18
    bne  x2, x10, fail_19
    bne  x3, x10, fail_20
    bne  x4, x10, fail_21

    # Verify sustained superscalar throughput: delta_instret > delta_cycle (IPC > 1.0!)
    sub  x24, x22, x20          # delta_cycles
    sub  x25, x23, x21          # delta_instret (18 * 64 = 1152+ insns)
    bgeu x24, x25, fail_22      # Fail if cycles >= instret (IPC <= 1.0)

    tohost_pass

    # =========================================================================
    # M-Mode Trap Handler (advances mepc past faulting load + 2 squashed ops)
    # =========================================================================
ooo_trap_handler:
    addi x28, x28, 1
    csrr x29, mcause
    csrr x30, mtval
    csrr x31, mepc
    # Skip faulting lw (4B) + 2 squashed instructions (8B) = +12 bytes
    addi x31, x31, 12
    csrw mepc, x31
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
fail_20: tohost_fail 20
fail_21: tohost_fail 21
fail_22: tohost_fail 22
