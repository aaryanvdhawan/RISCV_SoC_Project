# =============================================================================
# Test 09: Baseline MMIO Peripherals (UART, GPIO, Timer, SPI) + PLIC IRQs
# =============================================================================

    # Install M-mode trap handler (mtvec Direct mode)
    la   t0, m_trap_handler
    csrw mtvec, t0

    # Global PLIC threshold = 0 (Context 0 = Hart 0 M-mode)
    li   t1, 0x0C200000
    sw   x0, 0(t1)

    # Enable mie.MEIE (bit 11) and mstatus.MIE (bit 3)
    li   t0, 0x800
    csrw mie, t0
    li   t0, 0x8
    csrs mstatus, t0

    # -------------------------------------------------------------------------
    # Test 1: UART_AXI (0x1000_0000) TX->RX via external pin loopback + PLIC ID 1
    # -------------------------------------------------------------------------
    li   s0, 0                 # IRQ count
    li   s1, 0                 # Last mcause
    li   s2, 0                 # Last claimed PLIC ID
    li   s3, 0                 # Captured RX byte

    # PLIC Source 1 priority = 5, Context 0 enable = bit 1 (0x2)
    li   t1, 0x0C000004
    li   t2, 5
    sw   t2, 0(t1)
    li   t1, 0x0C002000
    li   t2, 0x2
    sw   t2, 0(t1)

    # UART: BAUD_DIV=1, CTRL=0x0B (tx_en=1, rx_en=1, rx_irq_en=1, loopback=0)
    li   t1, 0x10000000
    li   t2, 1
    sw   t2, 0x0C(t1)          # BAUD_DIV = 1
    li   t2, 0x0B
    sw   t2, 0x10(t1)          # CTRL = tx_en | rx_en | rx_irq_en
    li   t2, 0x41              # 'A'
    sw   t2, 0x00(t1)          # TXDATA = 'A'

    li   t3, 300
wait_uart:
    bnez s0, check_uart
    addi t3, t3, -1
    bnez t3, wait_uart
    j    fail_1

check_uart:
    li   t0, 0x8000000B
    bne  s1, t0, fail_1b       # mcause == MEI
    li   t0, 1
    bne  s2, t0, fail_1c       # PLIC claim ID == 1
    li   t0, 0x41
    bne  s3, t0, fail_1d       # RX byte == 'A'

    # Disable UART IRQs
    li   t1, 0x10000000
    sw   x0, 0x10(t1)

    # -------------------------------------------------------------------------
    # Test 2: GPIO_AXI (0x1001_0000) DIR/OUT->IN Rising-Edge IRQ + PLIC ID 2
    # -------------------------------------------------------------------------
    li   s0, 0
    li   s1, 0
    li   s2, 0

    # PLIC Source 2 priority = 5, Context 0 enable = bit 2 (0x4)
    li   t1, 0x0C000008
    li   t2, 5
    sw   t2, 0(t1)
    li   t1, 0x0C002000
    li   t2, 0x4
    sw   t2, 0(t1)

    # GPIO: DIR=0xFF, IRQ_RISE=0x01, IRQ_EN=0x01, DATA_OUT=0x55
    li   t1, 0x10010000
    li   t2, 0x000000FF
    sw   t2, 0x08(t1)          # DIR
    li   t2, 0x00000001
    sw   t2, 0x10(t1)          # IRQ_RISE
    sw   t2, 0x0C(t1)          # IRQ_EN
    li   t2, 0x00000055
    sw   t2, 0x04(t1)          # DATA_OUT -> drives gpio_in = 0x55

    li   t3, 200
wait_gpio:
    bnez s0, check_gpio
    addi t3, t3, -1
    bnez t3, wait_gpio
    j    fail_2

check_gpio:
    li   t0, 0x8000000B
    bne  s1, t0, fail_2
    li   t0, 2
    bne  s2, t0, fail_2        # PLIC claim ID == 2
    li   t1, 0x10010000
    lw   t4, 0x00(t1)          # DATA_IN
    li   t0, 0x55
    bne  t4, t0, fail_2
    sw   x0, 0x0C(t1)          # Disable GPIO IRQ_EN

    # -------------------------------------------------------------------------
    # Test 3: Timer_AXI (0x1002_0000) One-Shot Compare Match IRQ + PLIC ID 3
    # -------------------------------------------------------------------------
    li   s0, 0
    li   s1, 0
    li   s2, 0

    # PLIC Source 3 priority = 5, Context 0 enable = bit 3 (0x8)
    li   t1, 0x0C00000C
    li   t2, 5
    sw   t2, 0(t1)
    li   t1, 0x0C002000
    li   t2, 0x8
    sw   t2, 0(t1)

    # Timer: PRESCALER=1, COUNT=0, COMPARE=10, PWM_DUTY=5, CTRL=0x0D (en|irq_en|pwm_en)
    li   t1, 0x10020000
    li   t2, 1
    sw   t2, 0x04(t1)          # PRESCALER = 1
    sw   x0, 0x08(t1)          # COUNT = 0
    li   t2, 10
    sw   t2, 0x0C(t1)          # COMPARE = 10
    li   t2, 5
    sw   t2, 0x14(t1)          # PWM_DUTY = 5
    li   t2, 0x0D
    sw   t2, 0x00(t1)          # CTRL = en | irq_en | pwm_en (one-shot)

    li   t3, 200
wait_timer:
    bnez s0, check_timer
    addi t3, t3, -1
    bnez t3, wait_timer
    j    fail_3

check_timer:
    li   t0, 0x8000000B
    bne  s1, t0, fail_3
    li   t0, 3
    bne  s2, t0, fail_3        # PLIC claim ID == 3
    li   t1, 0x10020000
    lw   t4, 0x00(t1)          # CTRL: bit 0 (en) must have auto-cleared on one-shot
    andi t4, t4, 1
    bnez t4, fail_3

    # -------------------------------------------------------------------------
    # Test 4: SPI_AXI (0x1003_0000) Mode 0 MOSI->MISO Transfer + PLIC ID 4
    # -------------------------------------------------------------------------
    li   s0, 0
    li   s1, 0
    li   s2, 0
    li   s3, 0

    # PLIC Source 4 priority = 5, Context 0 enable = bit 4 (0x10)
    li   t1, 0x0C000010
    li   t2, 5
    sw   t2, 0(t1)
    li   t1, 0x0C002000
    li   t2, 0x10
    sw   t2, 0(t1)

    # SPI: CLKDIV=1, CS=1, CTRL=0x04 (Mode 0, irq_en=1, loopback=0), TXDATA=0xA5
    li   t1, 0x10030000
    li   t2, 1
    sw   t2, 0x10(t1)          # CLKDIV = 1
    sw   t2, 0x14(t1)          # CS = 1 (spi_cs_n = 0)
    li   t2, 0x04
    sw   t2, 0x0C(t1)          # CTRL = irq_en
    li   t2, 0xA5
    sw   t2, 0x00(t1)          # TXDATA = 0xA5

    li   t3, 250
wait_spi:
    bnez s0, check_spi
    addi t3, t3, -1
    bnez t3, wait_spi
    j    fail_4

check_spi:
    li   t0, 0x8000000B
    bne  s1, t0, fail_4
    li   t0, 4
    bne  s2, t0, fail_4        # PLIC claim ID == 4
    li   t0, 0xA5
    bne  s3, t0, fail_4        # SPI RX byte == 0xA5
    li   t1, 0x10030000
    sw   x0, 0x14(t1)          # CS = 0 (spi_cs_n = 1)
    sw   x0, 0x0C(t1)          # Disable SPI irq_en

    # -------------------------------------------------------------------------
    # Test 5: Unmapped Peripheral Window (0x1004_0000) -> DECERR Load Fault (5)
    # -------------------------------------------------------------------------
    csrw mie, x0
    li   t0, 0x8
    csrc mstatus, t0

    li   s0, 0
    li   s1, 0
    li   t1, 0x10040000
    lw   t2, 0(t1)             # Must fault with mcause = 5

    li   t0, 1
    bne  s0, t0, fail_5
    li   t0, 5
    bne  s1, t0, fail_5

    # All tests passed -> Write 1 to tohost (via cache-evicting tohost_pass)
    tohost_pass

# -----------------------------------------------------------------------------
# M-Mode Trap Handler (handles PLIC MEI for IDs 1..4 and sync DECERR fault)
# -----------------------------------------------------------------------------
m_trap_handler:
    addi s0, s0, 1
    csrr s1, mcause
    li   t0, 0x8000000B
    bne  s1, t0, handle_sync_fault

    # Claim PLIC Context 0
    li   t4, 0x0C200004
    lw   s2, 0(t4)

    li   t5, 1
    beq  s2, t5, svc_uart
    li   t5, 2
    beq  s2, t5, svc_gpio
    li   t5, 3
    beq  s2, t5, svc_timer
    li   t5, 4
    beq  s2, t5, svc_spi
    j    plic_complete

svc_uart:
    li   t6, 0x10000004        # UART RXDATA (pop byte -> clears rx_irq)
    lw   s3, 0(t6)
    andi s3, s3, 0xFF
    j    plic_complete

svc_gpio:
    li   t6, 0x10010018        # GPIO IRQ_STATUS (W1C)
    li   t5, 0xFFFFFFFF
    sw   t5, 0(t6)
    j    plic_complete

svc_timer:
    li   t6, 0x10020010        # Timer STATUS (W1C bit 0)
    li   t5, 1
    sw   t5, 0(t6)
    j    plic_complete

svc_spi:
    li   t6, 0x10030004        # SPI RXDATA (read clears rx_valid -> clears spi_irq)
    lw   s3, 0(t6)
    andi s3, s3, 0xFF
    j    plic_complete

plic_complete:
    li   t4, 0x0C200004
    sw   s2, 0(t4)             # Complete claimed ID
    mret

handle_sync_fault:
    csrr t5, mepc
    addi t5, t5, 4
    csrw mepc, t5
    mret

# Failure exits
fail_1:  tohost_fail 1
fail_1b: tohost_fail 11
fail_1c:      tohost_fail 12
fail_1c_zero: tohost_fail 22
fail_1d: tohost_fail 13
fail_2:  tohost_fail 2
fail_3:  tohost_fail 3
fail_4:  tohost_fail 4
fail_5:  tohost_fail 5
