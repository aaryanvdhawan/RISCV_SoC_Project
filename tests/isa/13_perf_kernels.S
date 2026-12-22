# 13_perf_kernels.S
# Phase 4.5A: Pure-Kernel Microbenchmark Suite (mcycle / minstret bracketed)
#
# Portable across both In-Order (`main`) and Out-of-Order (`ipc_opt`) cores.
# Isolates steady-state kernel IPC, ALU wakeup latency, FP+INT concurrency,
# L1D/L2/DRAM AMAT, and branch prediction / mispredict recovery penalty from
# BootROM and cold-start noise.
#
# Writes a 36-word (144 B = 9 x 16 B cache lines) telemetry table at 0x800F0000:
#   0x800F0000: [0x50455246 ("PERF"), num_kernels (8), 0, 0]
#   0x800F0010 + (k-1)*16: [kernel_id (1..8), delta_cycles, delta_instret, op_count]
#
# Kernels:
#   1. Dependent ALU Chain (512 serial ADD ops)       -> measures ALU wakeup latency
#   2. Wide Independent ALU ILP (1,024 4-way ADDs)    -> measures peak INT superscalar IPC
#   3. Mixed INT + FP Throughput (512 ops: 256+256)   -> measures INT+FP cluster overlap
#   4. L1D Hit Pointer-Chase (2 KB, 512 dep loads)    -> measures L1D load-to-use latency
#   5. L2 Hit Streaming AMAT (8 KB warm L2, 512 lds)  -> measures L1D-miss -> L2-hit AMAT
#   6. DRAM Miss Streaming AMAT (24 KB > L2, 512 lds) -> measures full L1D->L2->DRAM AMAT
#   7. Predictable Branch Loop (256 taken branches)   -> baseline branch loop throughput
#   8. Unpredictable LFSR Branch Loop (256 branches)  -> branch mispredict recovery penalty

    # Telemetry table base pointer (preserved in x27 throughout)
    li   x27, 0x800F0000
    li   x1,  0x50455246        # "PERF" magic
    sw   x1,  0(x27)
    li   x1,  8                 # 8 kernels
    sw   x1,  4(x27)
    sw   x0,  8(x27)
    sw   x0,  12(x27)

    # =========================================================================
    # Kernel 1: Dependent ALU Chain (64 iters x 8 dependent ADDs = 512 ops)
    # =========================================================================
    li   x1, 0                  # serial accumulator
    li   x2, 1                  # step = 1
    li   x3, 64                 # iterations

    # 1 warmup iteration to load L1I & train BTB
    li   x4, 1
k1_warm:
    add  x1, x1, x2
    addi x4, x4, -1
    bne  x4, x0, k1_warm
    li   x1, 0

    csrr x20, mcycle
    csrr x21, minstret
k1_loop:
    add  x1, x1, x2
    add  x1, x1, x2
    add  x1, x1, x2
    add  x1, x1, x2
    add  x1, x1, x2
    add  x1, x1, x2
    add  x1, x1, x2
    add  x1, x1, x2
    addi x3, x3, -1
    bne  x3, x0, k1_loop
    csrr x22, mcycle
    csrr x23, minstret

    li   x5, 512
    bne  x1, x5, fail_1

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 1
    sw   x6,  16(x27)
    sw   x24, 20(x27)
    sw   x25, 24(x27)
    sw   x5,  28(x27)

    # =========================================================================
    # Kernel 2: Wide Independent ALU ILP (64 iters x 16 ADDs = 1,024 ops)
    # =========================================================================
    li   x1, 0
    li   x2, 0
    li   x3, 0
    li   x4, 0
    li   x5, 1
    li   x6, 2
    li   x7, 3
    li   x8, 4
    li   x9, 64

    csrr x20, mcycle
    csrr x21, minstret
k2_loop:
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
    bne  x9, x0, k2_loop
    csrr x22, mcycle
    csrr x23, minstret

    # Each accumulator adds (1+2+3+4) = 10 per iter -> 640 each
    li   x10, 640
    bne  x1, x10, fail_2
    bne  x2, x10, fail_2
    bne  x3, x10, fail_2
    bne  x4, x10, fail_2

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 2
    li   x7, 1024
    sw   x6,  32(x27)
    sw   x24, 36(x27)
    sw   x25, 40(x27)
    sw   x7,  44(x27)

    # =========================================================================
    # Kernel 3: Mixed INT + FP Throughput (32 iters x (8 INT + 8 FP) = 512 ops)
    # =========================================================================
    li   x10, 0x3F800000        # 1.0f
    li   x11, 0x40000000        # 2.0f
    li   x12, 0x00000000        # 0.0f
    fmv.w.x f10, x10            # f10 = 1.0f
    fmv.w.x f11, x11            # f11 = 2.0f
    fmv.w.x f1,  x12            # fp acc0 = 0.0f
    fmv.w.x f2,  x12            # fp acc1 = 0.0f
    fmv.w.x f3,  x12            # fp acc2 = 0.0f
    fmv.w.x f4,  x12            # fp acc3 = 0.0f

    li   x1, 0                  # int acc0
    li   x2, 0                  # int acc1
    li   x3, 0                  # int acc2
    li   x4, 0                  # int acc3
    li   x5, 1
    li   x6, 2
    li   x9, 32

    csrr x20, mcycle
    csrr x21, minstret
k3_loop:
    fmadd.s f1, f10, f10, f1    # f1 += 1.0f
    add     x1, x1, x5
    fadd.s  f2, f2, f10         # f2 += 1.0f
    add     x2, x2, x6
    fmadd.s f3, f10, f11, f3    # f3 += 2.0f
    add     x3, x3, x5
    fadd.s  f4, f4, f11         # f4 += 2.0f
    add     x4, x4, x6
    fmadd.s f1, f10, f10, f1    # f1 += 1.0f
    add     x1, x1, x5
    fadd.s  f2, f2, f10         # f2 += 1.0f
    add     x2, x2, x6
    fmadd.s f3, f10, f11, f3    # f3 += 2.0f
    add     x3, x3, x5
    fadd.s  f4, f4, f11         # f4 += 2.0f
    add     x4, x4, x6
    addi    x9, x9, -1
    bne     x9, x0, k3_loop
    csrr x22, mcycle
    csrr x23, minstret

    # Verify INT: x1=x3=64, x2=x4=128; FP: f1=f2=64.0f, f3=f4=128.0f -> sum = 384.0f
    li   x10, 64
    li   x11, 128
    bne  x1, x10, fail_3
    bne  x2, x11, fail_3
    bne  x3, x10, fail_3
    bne  x4, x11, fail_3
    fadd.s   f5, f1, f2
    fadd.s   f6, f3, f4
    fadd.s   f7, f5, f6
    fcvt.w.s x12, f7
    li   x13, 384
    bne  x12, x13, fail_3

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 3
    li   x7, 512
    sw   x6,  48(x27)
    sw   x24, 52(x27)
    sw   x25, 56(x27)
    sw   x7,  60(x27)

    # =========================================================================
    # Kernel 4: L1D Hit Pointer-Chase (2 KB = 128 lines, 512 dependent loads)
    # =========================================================================
    # Build cyclic linked list across 128 x 16 B lines at 0x80040000..0x800407F0
    li   x1, 0x80040000         # base
    li   x2, 127                # i = 0..126 link to +16
    mv   x3, x1
k4_init:
    addi x4, x3, 16
    sw   x4, 0(x3)
    mv   x3, x4
    addi x2, x2, -1
    bne  x2, x0, k4_init
    sw   x1, 0(x3)              # tail wraps back to base (128-node ring)

    # Warm all 128 lines into 4 KB L1D (1 full pass)
    mv   x5, x1
    li   x2, 128
k4_warm:
    lw   x5, 0(x5)
    addi x2, x2, -1
    bne  x2, x0, k4_warm
    bne  x5, x1, fail_4

    # Measure 4 full passes = 64 iters x 8 dependent loads = 512 serial L1D hits
    mv   x5, x1
    li   x2, 64
    csrr x20, mcycle
    csrr x21, minstret
k4_loop:
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    lw   x5, 0(x5)
    addi x2, x2, -1
    bne  x2, x0, k4_loop
    csrr x22, mcycle
    csrr x23, minstret

    bne  x5, x1, fail_4

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 4
    li   x7, 512
    sw   x6,  64(x27)
    sw   x24, 68(x27)
    sw   x25, 72(x27)
    sw   x7,  76(x27)

    # =========================================================================
    # Kernel 5: L2 Hit Streaming AMAT (8 KB = 512 lines, warm L2, 100% L1D miss)
    # =========================================================================
    li   x1, 0x80050000
    li   x2, 512
    li   x3, 1
    mv   x4, x1
k5_init:
    sw   x3, 0(x4)
    addi x4, x4, 16
    addi x3, x3, 1
    ble  x3, x2, k5_init

    # At this point, lines 256..511 sit in 4 KB L1D and lines 0..255 were
    # evicted to 16 KB L2; streaming 0..511 misses L1D on every single line
    # while hitting 100% in 16 KB L2!
    mv   x4, x1
    li   x3, 512
    li   x5, 0
    csrr x20, mcycle
    csrr x21, minstret
k5_loop:
    lw   x7, 0(x4)
    add  x5, x5, x7
    addi x4, x4, 16
    addi x3, x3, -1
    bne  x3, x0, k5_loop
    csrr x22, mcycle
    csrr x23, minstret

    # Checksum = 512 * 513 / 2 = 131328
    li   x8, 131328
    bne  x5, x8, fail_5

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 5
    li   x7, 512
    sw   x6,  80(x27)
    sw   x24, 84(x27)
    sw   x25, 88(x27)
    sw   x7,  92(x27)

    # =========================================================================
    # Kernel 6: DRAM Miss Streaming AMAT (24 KB init > 16 KB L2 -> 512 DRAM lds)
    # =========================================================================
    # L2 is 16 KB (4 ways x 4 KB). Writing 24 KB (1,536 x 16 B lines) at
    # 0x80060000..0x80065FF0 guarantees lines 0..511 (0x80060000..0x80061FF0)
    # are evicted from both L1D and L2 to external DRAM.
    li   x1, 0x80060000
    li   x2, 1536
    li   x3, 1
    mv   x4, x1
k6_init:
    sw   x3, 0(x4)
    addi x4, x4, 16
    addi x3, x3, 1
    ble  x3, x2, k6_init

    # Stream 512 lines (0x80060000..0x80061FF0): 100% L1D miss + 100% L2 miss -> DRAM
    mv   x4, x1
    li   x3, 512
    li   x5, 0
    csrr x20, mcycle
    csrr x21, minstret
k6_loop:
    lw   x7, 0(x4)
    add  x5, x5, x7
    addi x4, x4, 16
    addi x3, x3, -1
    bne  x3, x0, k6_loop
    csrr x22, mcycle
    csrr x23, minstret

    li   x8, 131328
    bne  x5, x8, fail_6

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 6
    li   x7, 512
    sw   x6,  96(x27)
    sw   x24, 100(x27)
    sw   x25, 104(x27)
    sw   x7,  108(x27)

    # =========================================================================
    # Kernel 7: Predictable Branch Loop (256 iterations, 0 data-dep mispredicts)
    # =========================================================================
    # Same ALU work per iteration as K8 (branchless LFSR step + always-taken br)
    # so (K8 - K7) cleanly isolates pure branch mispredict penalty.
    li   x1, 0xACE1             # LFSR state
    li   x2, 0xB400             # Galois LFSR polynomial mask
    li   x3, 256
    li   x4, 0                  # accumulator
    li   x5, 1                  # always non-zero -> always taken

    csrr x20, mcycle
    csrr x21, minstret
k7_loop:
    andi x6, x1, 1
    srli x1, x1, 1
    sub  x7, x0, x6             # 0 or -1 mask (branchless!)
    and  x7, x7, x2
    xor  x1, x1, x7
    bne  x5, x0, k7_taken       # 100% predictable always-taken branch
    addi x4, x4, 7
k7_taken:
    addi x4, x4, 1
    addi x3, x3, -1
    bne  x3, x0, k7_loop
    csrr x22, mcycle
    csrr x23, minstret

    li   x8, 256
    bne  x4, x8, fail_7

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 7
    li   x7, 256
    sw   x6,  112(x27)
    sw   x24, 116(x27)
    sw   x25, 120(x27)
    sw   x7,  124(x27)

    # =========================================================================
    # Kernel 8: Unpredictable LFSR Branch Loop (256 pseudo-random branches)
    # =========================================================================
    li   x1, 0xACE1             # Same 16-bit maximal-length Galois LFSR
    li   x2, 0xB400
    li   x3, 256
    li   x4, 0                  # accumulator (counts 1s and 0s)
    li   x5, 0                  # count of taken branches

    csrr x20, mcycle
    csrr x21, minstret
k8_loop:
    andi x6, x1, 1
    srli x1, x1, 1
    beq  x6, x0, k8_bit0
    xor  x1, x1, x2
    addi x4, x4, 3              # bit=1 branch
    addi x5, x5, 1
    j    k8_next
k8_bit0:
    addi x4, x4, 1              # bit=0 branch
k8_next:
    addi x3, x3, -1
    bne  x3, x0, k8_loop
    csrr x22, mcycle
    csrr x23, minstret

    # Verify exact LFSR invariant: x4 == 256 + 2 * x5 (and 96 < x5 < 160)
    add  x8, x5, x5
    addi x8, x8, 256
    bne  x4, x8, fail_8
    li   x9, 96
    blt  x5, x9, fail_8
    li   x9, 160
    blt  x9, x5, fail_8

    sub  x24, x22, x20
    sub  x25, x23, x21
    li   x6, 8
    li   x7, 256
    sw   x6,  128(x27)
    sw   x24, 132(x27)
    sw   x25, 136(x27)
    sw   x7,  140(x27)

    # =========================================================================
    # Flush 9 Telemetry Cache Lines (0x800F0000..0x800F008F) out of L1D & L2
    # =========================================================================
    # L1D is 4-way (1 KB/way) and L2 is 4-way (4 KB/way). Writing 8 conflicting
    # 4 KB-strided lines (0x80100000 + w*0x1000 + line*16) per set evicts all
    # 9 dirty telemetry lines to external Axi4SparseMemory before tohost fires.
    li   x1, 0                  # line offset = 0, 16, ..., 128
    li   x2, 144
flush_line_loop:
    li   x3, 0x80100000
    add  x3, x3, x1
    li   x4, 8                  # 8 ways (evicts 4-way L1D + 4-way L2)
flush_way_loop:
    sw   x0, 0(x3)
    li   x5, 0x1000
    add  x3, x3, x5
    addi x4, x4, -1
    bne  x4, x0, flush_way_loop
    addi x1, x1, 16
    blt  x1, x2, flush_line_loop

    tohost_pass

fail_1: tohost_fail 1
fail_2: tohost_fail 2
fail_3: tohost_fail 3
fail_4: tohost_fail 4
fail_5: tohost_fail 5
fail_6: tohost_fail 6
fail_7: tohost_fail 7
fail_8: tohost_fail 8
