# boot.S - RISC-V Bare-Metal Bootloader
.section .text
.global _start

_start:
    # 1. Trap Delegation
    # Delegate all exceptions and interrupts to S-Mode
    li t0, 0xFFFF           # Load mask
    csrw medeleg, t0        # Machine Exception Delegation
    csrw mideleg, t0        # Machine Interrupt Delegation

    # 2. Physical Memory Protection (PMP)
    # Grant S-Mode and U-Mode read/write/execute access to all memory
    li t0, -1               # All 1s (Max Address)
    csrw pmpaddr0, t0       # Set PMP Address 0
    li t0, 0x1F             # Set config: TOR mode | X | W | R
    csrw pmpcfg0, t0        # Set PMP Configuration 0

    # 3. Setup the mstatus CSR
    # Set the MPP (Machine Previous Privilege) field to 01 (S-Mode)
    # MPP is located at bits [12:11] of mstatus. (0x0800 = 01 in MPP)
    li t0, 0x0800           
    csrw mstatus, t0

    # 4. Set the OS Entry Point
    # Tell the CPU where to jump when we execute mret
    # We will assume your AXI RAM is mapped to 0x8000_0000
    lui t0, 0x80000         # t0 = 0x80000000
    csrw mepc, t0           # Set Machine Exception Program Counter

    # 5. Drop Privilege and Jump
    # This instruction looks at mstatus.MPP, changes the CPU privilege
    # to S-Mode, and jumps the PC to the address inside mepc.
    mret                    

    # Fallback infinite loop (Should never reach here)
hang:
    j hang