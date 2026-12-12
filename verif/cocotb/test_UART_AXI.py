"""cocotb verification suite for UART_AXI (8N1 AXI4 UART peripheral)."""

from __future__ import annotations

import random
from typing import List

import cocotb
from cocotb.triggers import RisingEdge

from common.axi4_helpers import Axi4Helper, get_test_seed

# Register offsets
REG_TXDATA = 0x00
REG_RXDATA = 0x04
REG_STATUS = 0x08
REG_BAUD_DIV = 0x0C
REG_CTRL = 0x10

# CTRL bit masks
CTRL_TX_EN = 1 << 0
CTRL_RX_EN = 1 << 1
CTRL_TX_IRQ_EN = 1 << 2
CTRL_RX_IRQ_EN = 1 << 3
CTRL_LOOPBACK = 1 << 4

# STATUS bit masks
ST_TX_FULL = 1 << 0
ST_TX_EMPTY = 1 << 1
ST_RX_VALID = 1 << 2
ST_RX_FULL = 1 << 3
ST_TX_BUSY = 1 << 4
ST_RX_OVERRUN = 1 << 5


async def init_uart(dut) -> Axi4Helper:
    dut.uart_rx.value = 1
    axi = Axi4Helper(dut, dut.clk, dut.reset)
    await axi.start_clock_and_reset()
    return axi


async def drive_uart_rx_frame(
    dut,
    byte_val: int,
    baud_div: int,
    stop_bit: int = 1,
) -> None:
    """Drive one 8N1 frame (LSB-first) onto uart_rx at (baud_div + 1) cycles/bit."""
    bit_cycles = baud_div + 1
    bits = [0] + [(byte_val >> i) & 1 for i in range(8)] + [stop_bit]
    for bit in bits:
        dut.uart_rx.value = bit
        for _ in range(bit_cycles):
            await RisingEdge(dut.clk)
    dut.uart_rx.value = 1


async def capture_uart_tx_frame(dut, baud_div: int, timeout_cycles: int = 500) -> int:
    """Wait for a start bit on uart_tx and verify exact (baud_div + 1)-cycle 8N1 framing."""
    bit_cycles = baud_div + 1
    for _ in range(timeout_cycles):
        await RisingEdge(dut.clk)
        if int(dut.uart_tx.value) == 0:
            break
    else:
        raise AssertionError("Timed out waiting for UART TX start bit")

    # Remaining cycles of start bit must stay 0
    for c in range(1, bit_cycles):
        await RisingEdge(dut.clk)
        assert int(dut.uart_tx.value) == 0, f"Start bit glitched high at sub-cycle {c}"

    # 8 data bits LSB-first
    val = 0
    for bit_idx in range(8):
        await RisingEdge(dut.clk)
        bit = int(dut.uart_tx.value)
        val |= bit << bit_idx
        for c in range(1, bit_cycles):
            await RisingEdge(dut.clk)
            assert int(dut.uart_tx.value) == bit, f"TX data bit {bit_idx} changed mid-bit"

    # Stop bit must be 1 for the entire bit period
    for c in range(bit_cycles):
        await RisingEdge(dut.clk)
        assert int(dut.uart_tx.value) == 1, f"TX stop bit low at sub-cycle {c}"

    return val


@cocotb.test()
async def test_reset_defaults_and_register_access(dut):
    axi = await init_uart(dut)

    assert int(dut.uart_tx.value) == 1
    assert int(dut.uart_irq.value) == 0
    assert await axi.read32(REG_TXDATA) == 0x00000000
    assert await axi.read32(REG_RXDATA) == 0x80000000
    assert await axi.read32(REG_STATUS) == ST_TX_EMPTY
    assert await axi.read32(REG_BAUD_DIV) == 867
    assert await axi.read32(REG_CTRL) == 0

    # Zero-strobe writes must be ignored
    await axi.write32(REG_BAUD_DIV, 0x1234, wstrb=0x0)
    assert await axi.read32(REG_BAUD_DIV) == 867
    await axi.write32(REG_CTRL, 0x1F, wstrb=0x0)
    assert await axi.read32(REG_CTRL) == 0

    # Byte-strobed BAUD_DIV (wstrb=0x1, 0x2, 0x3, 0xC)
    await axi.write32(REG_BAUD_DIV, 0xAABB005A, wstrb=0x1)
    assert await axi.read32(REG_BAUD_DIV) == ((867 & 0xFF00) | 0x5A)
    await axi.write32(REG_BAUD_DIV, 0xCCDD12FF, wstrb=0x2)
    assert await axi.read32(REG_BAUD_DIV) == 0x125A
    await axi.write32(REG_BAUD_DIV, 0xFFFF9999, wstrb=0xC)
    assert await axi.read32(REG_BAUD_DIV) == 0x125A
    await axi.write32(REG_BAUD_DIV, 0xDEAD0003, wstrb=0x3)
    assert await axi.read32(REG_BAUD_DIV) == 0x0003

    # CTRL bit-masking [4:0] and non-byte-0 strobe ignore
    await axi.write32(REG_CTRL, 0xFFFFFFFF, wstrb=0xE)
    assert await axi.read32(REG_CTRL) == 0
    await axi.write32(REG_CTRL, 0xFFFFFFFF, wstrb=0x1)
    assert await axi.read32(REG_CTRL) == 0x1F
    await axi.write32(REG_CTRL, 0x00, wstrb=0x1)

    # RXDATA writes ignored; unmapped offsets RAZ/WI
    await axi.write32(REG_RXDATA, 0xCAFEBABE)
    assert await axi.read32(REG_RXDATA) == 0x80000000
    for unmapped in (0x14, 0x20, 0xFFFC):
        await axi.write32(unmapped, 0xA5A55A5A)
        assert await axi.read32(unmapped) == 0


@cocotb.test()
async def test_tx_fifo_depth_and_8n1_framing(dut):
    axi = await init_uart(dut)

    # Fill 16-entry TX FIFO with tx_en=0; 17th push must be dropped
    corner_bytes = [
        0x00, 0xFF, 0x55, 0xAA, 0x01, 0x80, 0x0F, 0xF0,
        0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0x42,
    ]
    await axi.write32(REG_BAUD_DIV, 0)
    await axi.write32(REG_CTRL, 0)

    for idx, b in enumerate(corner_bytes):
        await axi.write32(REG_TXDATA, b)
        status = await axi.read32(REG_STATUS)
        if idx < 15:
            assert (status & ST_TX_FULL) == 0
        else:
            assert (status & ST_TX_FULL) != 0
            assert (await axi.read32(REG_TXDATA)) == 0x80000000

    # 17th push dropped while full
    await axi.write32(REG_TXDATA, 0xEE)

    # Enable TX and verify all 16 bytes serialize bit-exact at baud_div=0
    received: List[int] = []

    async def collector():
        for _ in range(len(corner_bytes)):
            received.append(await capture_uart_tx_frame(dut, baud_div=0))

    col_task = cocotb.start_soon(collector())
    await axi.write32(REG_CTRL, CTRL_TX_EN)
    await col_task
    assert received == corner_bytes

    # Verify non-zero baud_div=2 exact bit timing
    await axi.wait_cycles(4)
    await axi.write32(REG_BAUD_DIV, 2)
    cap_task = cocotb.start_soon(capture_uart_tx_frame(dut, baud_div=2))
    await axi.write32(REG_TXDATA, 0xA5)
    assert await cap_task == 0xA5


@cocotb.test()
async def test_rx_external_glitch_framing_overrun_w1c(dut):
    axi = await init_uart(dut)

    # rx_en=0 must ignore incoming frames
    await axi.write32(REG_BAUD_DIV, 2)
    await axi.write32(REG_CTRL, 0)
    await drive_uart_rx_frame(dut, 0x5A, baud_div=2)
    await axi.wait_cycles(6)
    assert (await axi.read32(REG_STATUS) & ST_RX_VALID) == 0

    # Enable RX with baud_div=4: inject false-start glitch (< half-bit low)
    await axi.write32(REG_BAUD_DIV, 4)
    await axi.write32(REG_CTRL, CTRL_RX_EN)
    await axi.wait_cycles(4)
    dut.uart_rx.value = 0
    await axi.wait_cycles(1)
    dut.uart_rx.value = 1
    await axi.wait_cycles(20)
    assert (await axi.read32(REG_STATUS) & ST_RX_VALID) == 0

    # Framing error (stop bit = 0) must be dropped
    await drive_uart_rx_frame(dut, 0x3C, baud_div=4, stop_bit=0)
    await axi.wait_cycles(10)
    assert (await axi.read32(REG_STATUS) & ST_RX_VALID) == 0

    # Receive 16 valid bytes at baud_div=1 to fill RX FIFO, then 17th triggers rx_overrun
    await axi.write32(REG_BAUD_DIV, 1)
    expected = [(0x10 + i * 7) & 0xFF for i in range(16)]
    for b in expected:
        await drive_uart_rx_frame(dut, b, baud_div=1)
        await axi.wait_cycles(4)

    st = await axi.read32(REG_STATUS)
    assert (st & ST_RX_FULL) != 0 and (st & ST_RX_OVERRUN) == 0

    # 17th byte overflows RX FIFO and sets STATUS.rx_overrun
    await drive_uart_rx_frame(dut, 0xFF, baud_div=1)
    await axi.wait_cycles(6)
    assert (await axi.read32(REG_STATUS) & ST_RX_OVERRUN) != 0

    # Non-W1C and zero-strobe writes must NOT clear rx_overrun
    await axi.write32(REG_STATUS, 0x0, wstrb=0x1)
    assert (await axi.read32(REG_STATUS) & ST_RX_OVERRUN) != 0
    await axi.write32(REG_STATUS, ST_RX_OVERRUN, wstrb=0x0)
    assert (await axi.read32(REG_STATUS) & ST_RX_OVERRUN) != 0

    # W1C clear
    await axi.write32(REG_STATUS, ST_RX_OVERRUN, wstrb=0x1)
    assert (await axi.read32(REG_STATUS) & ST_RX_OVERRUN) == 0

    # Drain all 16 bytes in exact FIFO order
    popped = [await axi.read32(REG_RXDATA) for _ in range(16)]
    assert popped == expected
    assert await axi.read32(REG_RXDATA) == 0x80000000


@cocotb.test()
async def test_internal_loopback_and_irq_matrix(dut):
    axi = await init_uart(dut)

    # Enable loopback before driving conflicting external uart_rx=0 so the 2-FF
    # synchronizer only ever sees uart_tx (confirming external uart_rx is ignored)
    for baud in (0, 2):
        await axi.write32(REG_BAUD_DIV, baud)
        await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_LOOPBACK)
        await axi.wait_cycles(3)
        dut.uart_rx.value = 0
        await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)
        await axi.wait_cycles(4)

        payload = [0x00, 0x55, 0xAA, 0xFF, 0xC3]
        for b in payload:
            await axi.write32(REG_TXDATA, b)

        # Wait until all bytes arrive in RX FIFO
        for _ in range(300):
            if (await axi.read32(REG_STATUS) & ST_TX_BUSY) == 0 and (await axi.read32(REG_STATUS) & ST_TX_EMPTY):
                break
            await axi.wait_cycles(2)
        await axi.wait_cycles(12)

        got = [await axi.read32(REG_RXDATA) for _ in payload]
        assert got == payload

    dut.uart_rx.value = 1

    # Interrupt matrix: TX empty IRQ and RX available IRQ
    await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)
    await axi.wait_cycles(2)
    assert int(dut.uart_irq.value) == 0  # IRQs disabled

    await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK | CTRL_TX_IRQ_EN)
    await axi.wait_cycles(2)
    assert int(dut.uart_irq.value) == 1  # tx_empty && tx_irq_en

    await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK | CTRL_RX_IRQ_EN)
    await axi.wait_cycles(2)
    assert int(dut.uart_irq.value) == 0  # rx_empty

    await axi.write32(REG_TXDATA, 0x7E)
    for _ in range(100):
        if int(dut.uart_irq.value) == 1:
            break
        await axi.wait_cycles(1)
    assert int(dut.uart_irq.value) == 1  # rx_valid && rx_irq_en
    assert await axi.read32(REG_RXDATA) == 0x7E
    await axi.wait_cycles(2)
    assert int(dut.uart_irq.value) == 0


@cocotb.test()
async def test_axi4_bursts_backpressure_and_concurrent_rw(dut):
    axi = await init_uart(dut)
    rng = random.Random(get_test_seed(1))

    # Enable backpressure on R, B, and W channels
    axi.set_backpressure(
        rready_pause=axi.random_pause_gen(rng, 0.5),
        bready_pause=axi.random_pause_gen(rng, 0.5),
        wvalid_pause=axi.random_pause_gen(rng, 0.4),
    )

    # 2-beat INCR write burst to BAUD_DIV (+0x0C) and CTRL (+0x10)
    await axi.write_burst32(REG_BAUD_DIV, [0x0005, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK])

    # 5-beat INCR read burst across +0x00..+0x10
    regs = await axi.read_burst32(REG_TXDATA, 5)
    assert regs[0] == 0x00000000
    assert regs[1] == 0x80000000
    assert regs[2] == ST_TX_EMPTY
    assert regs[3] == 0x0005
    assert regs[4] == (CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)

    # Concurrent AXI Read + AXI Write while UART is active (stresses R-channel stability!)
    for i in range(8):
        r_task = cocotb.start_soon(axi.read_burst32(REG_TXDATA, 4))
        w_task = cocotb.start_soon(axi.write32(REG_TXDATA, (0x40 + i) & 0xFF))
        await r_task
        await w_task

    assert axi.monitor.r_stalls > 0, "Expected rready stalls to exercise AXI4 R-channel stability"
    assert axi.monitor.b_stalls > 0, "Expected bready stalls to exercise AXI4 B-channel stability"
    axi.clear_backpressure()


@cocotb.test()
async def test_randomized_full_duplex_and_midflight_reset(dut):
    axi = await init_uart(dut)
    rng = random.Random(get_test_seed(2))

    axi.set_backpressure(
        rready_pause=axi.random_pause_gen(rng, 0.3),
        bready_pause=axi.random_pause_gen(rng, 0.3),
    )

    for trial in range(4):
        baud = rng.choice([0, 1, 2, 3])
        n_bytes = rng.randint(4, 10)
        tx_bytes = [rng.randint(0, 255) for _ in range(n_bytes)]

        await axi.write32(REG_BAUD_DIV, baud)
        await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)
        await axi.wait_cycles(3)

        for b in tx_bytes:
            await axi.write32(REG_TXDATA, b)

        got: List[int] = []
        for _ in range(600):
            if len(got) == n_bytes:
                break
            if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
                got.append(await axi.read32(REG_RXDATA) & 0xFF)
            await axi.wait_cycles(2)
        assert got == tx_bytes, f"Trial {trial} loopback mismatch: {got} != {tx_bytes}"

    # Mid-flight synchronous reset during active transmission and post-reset recovery
    axi.clear_backpressure()
    await axi.write32(REG_BAUD_DIV, 4)
    await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)
    await axi.write32(REG_TXDATA, 0xA5)
    await axi.wait_cycles(10)
    await axi.pulse_reset(3)

    assert await axi.read32(REG_BAUD_DIV) == 867
    assert await axi.read32(REG_CTRL) == 0
    assert await axi.read32(REG_STATUS) == ST_TX_EMPTY
    assert int(dut.uart_tx.value) == 1

    # Confirm normal operation resumes cleanly after mid-flight reset
    await axi.write32(REG_BAUD_DIV, 1)
    await axi.write32(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)
    await axi.wait_cycles(3)
    await axi.write32(REG_TXDATA, 0x5A)
    for _ in range(100):
        if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
            break
        await axi.wait_cycles(2)
    assert await axi.read32(REG_RXDATA) == 0x5A
