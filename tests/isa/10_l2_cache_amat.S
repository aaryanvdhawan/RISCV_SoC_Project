# 10_l2_cache_amat.S
# Sub-Phase 3A: Unified PIPT L2_Cache functional eviction/writeback + 8 KB working-set AMAT benchmark
#
# Part 1: 6-way conflict across L1D Set 0 AND L2 Set 0 (0x1000 = 4 KB stride)
#         Forces dirty evictions L1D -> L2 -> DRAM, then reloads all 6 and verifies data.
# Part 2: 8 KB streaming array (512 lines x 16 B at 0x8002_0000..0x8002_1FFF)
#         Larger than 4 KB L1D (100% L1D capacity miss per pass), fits in 16 KB L2.
#         Initializes 512 words (i = 1..512), then runs 3 full summation passes and
#         verifies exact checksum = 3 * (512 * 513 / 2) = 3 * 131328 = 393984.

    # ------------------------------------------------------------------
    # Part 1: L1D -> L2 -> DRAM 6-way Set-0 dirty eviction & reload
    # ------------------------------------------------------------------
    li   x1, 0x80010000
    li   x2, 0x11110001
    sw   x2, 0(x1)

    li   x3, 0x80011000
    li   x4, 0x22220002
    sw   x4, 0(x3)

    li   x5, 0x80012000
    li   x6, 0x33330003
    sw   x6, 0(x5)

    li   x7, 0x80013000
    li   x8, 0x44440004
    sw   x8, 0(x7)

    li   x9, 0x80014000
    li   x10, 0x55550005
    sw   x10, 0(x9)        # Evicts 0x80010000 from L1D -> L2

    li   x11, 0x80015000
    li   x12, 0x66660006
    sw   x12, 0(x11)       # Evicts 0x80011000 from L1D -> L2

    li   x13, 0x80016000
    li   x14, 0x77770007
    sw   x14, 0(x13)       # Evicts further -> forces L2 -> DRAM dirty victim writeback

    li   x15, 0x80017000
    li   x16, 0x88880008
    sw   x16, 0(x15)

    # Reload all 8 lines and verify exact values (some from L1D, some from L2, some from DRAM)
    lw   x20, 0(x1)
    bne  x20, x2, fail_1
    lw   x20, 0(x3)
    bne  x20, x4, fail_2
    lw   x20, 0(x5)
    bne  x20, x6, fail_3
    lw   x20, 0(x7)
    bne  x20, x8, fail_4
    lw   x20, 0(x9)
    bne  x20, x10, fail_5
    lw   x20, 0(x11)
    bne  x20, x12, fail_6
    lw   x20, 0(x13)
    bne  x20, x14, fail_7
    lw   x20, 0(x15)
    bne  x20, x16, fail_8

    # ------------------------------------------------------------------
    # Part 2: 8 KB Working-Set Streaming Loop (512 lines x 16 B)
    # ------------------------------------------------------------------
    li   x1, 0x80020000    # Base address
    li   x2, 512           # Number of 16-byte cache lines (8 KB)
    li   x3, 1             # Value counter i = 1..512
    mv   x4, x1            # Current pointer

init_loop:
    sw   x3, 0(x4)
    addi x4, x4, 16        # Next cache line (+16 B)
    addi x3, x3, 1
    ble  x3, x2, init_loop

    # 3 full summation passes over the 8 KB array
    li   x5, 0             # Total checksum
    li   x6, 3             # Pass count = 3

pass_loop:
    mv   x4, x1
    li   x3, 1
sum_loop:
    lw   x7, 0(x4)
    add  x5, x5, x7
    addi x4, x4, 16
    addi x3, x3, 1
    ble  x3, x2, sum_loop

    addi x6, x6, -1
    bne  x6, x0, pass_loop

    # Verify exact checksum: 3 * (512 * 513 / 2) = 393984
    li   x8, 393984
    bne  x5, x8, fail_9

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
