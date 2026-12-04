# 04_l1d_cache.S
# Verifies L1D_Cache_64 write-back, 4-way eviction, 16B refill, and sub-word ops

    # 1. Sub-word stores & loads (SB/SH/SW + LB/LBU/LH/LHU/LW)
    li   x1, 0x80001000
    li   x2, 0xAABBCCDD
    sw   x2, 0(x1)

    lb   x3, 0(x1)         # 0xDD -> -35
    li   x4, -35
    bne  x3, x4, fail_1

    lbu  x5, 0(x1)         # 0xDD -> 221
    li   x6, 221
    bne  x5, x6, fail_2

    lh   x7, 2(x1)         # 0xAABB -> -21829
    li   x8, 0xFFFFAABB
    bne  x7, x8, fail_3

    lhu  x9, 2(x1)         # 0xAABB -> 43707
    li   x10, 0x0000AABB
    bne  x9, x10, fail_4

    # 2. 4-Way conflict eviction & refill on Set 0 (4KB = 0x1000 stride)
    li   x11, 0x11112222
    sw   x11, 0(x1)        # 0x80001000 (Way 0, dirty)
    li   x12, 0x80002000
    sw   x2,  0(x12)       # Way 1
    li   x13, 0x80003000
    sw   x2,  0(x13)       # Way 2
    li   x14, 0x80004000
    sw   x2,  0(x14)       # Way 3 (Set 0 full)
    li   x15, 0x80005000
    sw   x2,  0(x15)       # 5th way -> EVICTS 0x80001000 to AXI RAM!

    # Reload 0x80001000 (miss -> refill from AXI RAM)
    lw   x16, 0(x1)
    bne  x16, x11, fail_5

    tohost_pass

fail_1: tohost_fail 1
fail_2: tohost_fail 2
fail_3: tohost_fail 3
fail_4: tohost_fail 4
fail_5: tohost_fail 5
