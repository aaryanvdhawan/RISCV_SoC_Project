"""cocotb verification suite for SPI_AXI (full-duplex Modes 0-3 AXI4 SPI master)."""

from __future__ import annotations

import random

import cocotb
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common.axi4_helpers import Axi4Helper, get_test_seed

# Register offsets
REG_TXDATA = 0x00
REG_RXDATA = 0x04
REG_STATUS = 0x08
REG_CTRL = 0x0C
REG_CLKDIV = 0x10
REG_CS = 0x14

# STATUS bits
ST_BUSY = 1 << 0
ST_TX_EMPTY = 1 << 1
ST_RX_VALID = 1 << 2

# CTRL bits
CTRL_CPOL = 1 << 0
CTRL_CPHA = 1 << 1
CTRL_IRQ_EN = 1 << 2
CTRL_LOOPBACK = 1 << 3


async def init_spi(dut) -> Axi4Helper:
    dut.spi_miso.value = 0
    axi = Axi4Helper(dut, dut.clk, dut.reset)
    await axi.start_clock_and_reset()
    return axi


async def run_virtual_spi_slave(
    dut,
    miso_byte: int,
    cpol: int,
    cpha: int,
) -> int:
    """Mode-aware virtual SPI slave exchanging 1 MSB-first byte with SPI_AXI.

    Samples spi_mosi using pre-edge values on RisingEdge(dut.clk) so simultaneous
    SCLK+MOSI flop updates on the trailing edge (CPHA=1) never race.
    """
    leading_level = 1 - cpol
    trailing_level = cpol
    mosi_captured = 0

    if cpha == 0:
        dut.spi_miso.value = (miso_byte >> 7) & 1

    for bit_idx in range(8):
        # Wait for leading edge of spi_sclk
        while True:
            await RisingEdge(dut.clk)
            pre_sclk = int(dut.spi_sclk.value)
            pre_mosi = int(dut.spi_mosi.value)
            await ReadOnly()
            post_sclk = int(dut.spi_sclk.value)
            if pre_sclk != leading_level and post_sclk == leading_level:
                break

        if cpha == 0:
            mosi_captured = (mosi_captured << 1) | pre_mosi
        else:
            await FallingEdge(dut.clk)
            dut.spi_miso.value = (miso_byte >> (7 - bit_idx)) & 1

        # Wait for trailing edge of spi_sclk
        while True:
            await RisingEdge(dut.clk)
            pre_sclk = int(dut.spi_sclk.value)
            pre_mosi = int(dut.spi_mosi.value)
            await ReadOnly()
            post_sclk = int(dut.spi_sclk.value)
            if pre_sclk != trailing_level and post_sclk == trailing_level:
                break

        if cpha == 1:
            mosi_captured = (mosi_captured << 1) | pre_mosi
        elif bit_idx < 7:
            await FallingEdge(dut.clk)
            dut.spi_miso.value = (miso_byte >> (6 - bit_idx)) & 1

    return mosi_captured & 0xFF


@cocotb.test()
async def test_reset_defaults_and_register_access(dut):
    axi = await init_spi(dut)

    assert int(dut.spi_cs_n.value) == 1
    assert int(dut.spi_sclk.value) == 0
    assert int(dut.spi_irq.value) == 0
    assert await axi.read32(REG_TXDATA) == 0
    assert await axi.read32(REG_RXDATA) == 0
    assert await axi.read32(REG_STATUS) == ST_TX_EMPTY
    assert await axi.read32(REG_CTRL) == 0
    assert await axi.read32(REG_CLKDIV) == 1
    assert await axi.read32(REG_CS) == 0

    # Zero-strobe writes ignored
    await axi.write32(REG_CLKDIV, 0xABCD, wstrb=0x0)
    assert await axi.read32(REG_CLKDIV) == 1
    await axi.write32(REG_CTRL, 0xF, wstrb=0x0)
    assert await axi.read32(REG_CTRL) == 0
    await axi.write32(REG_CS, 0x1, wstrb=0x0)
    assert int(dut.spi_cs_n.value) == 1

    # Partial byte strobes on CLKDIV
    await axi.write32(REG_CLKDIV, 0xDEAD0034, wstrb=0x1)
    assert await axi.read32(REG_CLKDIV) == 0x0034
    await axi.write32(REG_CLKDIV, 0xBEEF12FF, wstrb=0x2)
    assert await axi.read32(REG_CLKDIV) == 0x1234
    await axi.write32(REG_CLKDIV, 0xFFFF9999, wstrb=0xC)
    assert await axi.read32(REG_CLKDIV) == 0x1234

    # Reserved bit masking on CTRL [3:0] and CS [0]
    await axi.write32(REG_CTRL, 0xFFFFFFFF, wstrb=0x1)
    assert await axi.read32(REG_CTRL) == 0xF
    await axi.write32(REG_CS, 0xFFFFFFFF, wstrb=0x1)
    assert await axi.read32(REG_CS) == 0x1
    assert int(dut.spi_cs_n.value) == 0
    await axi.write32(REG_CS, 0x0)
    assert int(dut.spi_cs_n.value) == 1
    await axi.write32(REG_CTRL, 0x0)

    # Read-only RXDATA/STATUS writes ignored; unmapped offsets RAZ/WI
    await axi.write32(REG_RXDATA, 0xDEADBEEF)
    await axi.write32(REG_STATUS, 0xFFFFFFFF)
    assert await axi.read32(REG_RXDATA) == 0
    assert await axi.read32(REG_STATUS) == ST_TX_EMPTY
    for unmapped in (0x18, 0x24, 0xFFFC):
        await axi.write32(unmapped, 0x5A5AA5A5)
        assert await axi.read32(unmapped) == 0


@cocotb.test()
async def test_all_four_spi_modes_and_clkdiv_timing(dut):
    axi = await init_spi(dut)

    corner_pairs = [
        (0x00, 0xFF),
        (0xFF, 0x00),
        (0xAA, 0x55),
        (0x55, 0xAA),
        (0x81, 0x42),
    ]
    clkdivs = [0, 1, 3, 7]

    for mode in range(4):
        cpol = mode & 1
        cpha = (mode >> 1) & 1
        clkdiv = clkdivs[mode]

        await axi.write32(REG_CLKDIV, clkdiv)
        await axi.write32(REG_CTRL, (cpol * CTRL_CPOL) | (cpha * CTRL_CPHA) | CTRL_IRQ_EN)
        await axi.write32(REG_CS, 1)
        await axi.wait_cycles(2)
        assert int(dut.spi_cs_n.value) == 0
        assert int(dut.spi_sclk.value) == cpol

        for tx_byte, miso_byte in corner_pairs:
            slave_task = cocotb.start_soon(run_virtual_spi_slave(dut, miso_byte, cpol, cpha))
            await axi.write32(REG_TXDATA, tx_byte)

            # Verify transfer runs and completes
            for _ in range(16 * (clkdiv + 1) + 40):
                if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
                    break
                await axi.wait_cycles(1)

            mosi_got = await slave_task
            assert mosi_got == tx_byte, f"Mode {mode} MOSI mismatch: 0x{mosi_got:02x} != 0x{tx_byte:02x}"
            assert int(dut.spi_irq.value) == 1
            assert (await axi.read32(REG_TXDATA)) == tx_byte
            rx_got = await axi.read32(REG_RXDATA)
            assert rx_got == miso_byte, f"Mode {mode} MISO mismatch: 0x{rx_got:02x} != 0x{miso_byte:02x}"
            await axi.wait_cycles(1)
            assert int(dut.spi_irq.value) == 0
            assert (await axi.read32(REG_STATUS)) == ST_TX_EMPTY

        await axi.write32(REG_CS, 0)
        assert int(dut.spi_cs_n.value) == 1


@cocotb.test()
async def test_internal_loopback_and_corner_cases(dut):
    axi = await init_spi(dut)

    # 1. Internal MOSI->MISO loopback ignores external spi_miso
    dut.spi_miso.value = 1
    await axi.write32(REG_CLKDIV, 1)
    for mode in range(4):
        cpol = mode & 1
        cpha = (mode >> 1) & 1
        await axi.write32(REG_CTRL, (cpol * CTRL_CPOL) | (cpha * CTRL_CPHA) | CTRL_LOOPBACK)
        await axi.write32(REG_TXDATA, 0xA5 ^ (mode * 0x11))
        for _ in range(100):
            if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
                break
            await axi.wait_cycles(1)
        assert int(dut.spi_irq.value) == 0  # irq_en=0 masks IRQ
        assert await axi.read32(REG_RXDATA) == (0xA5 ^ (mode * 0x11))

    # 2. TXDATA write while SPI_RUN is ignored
    await axi.write32(REG_CLKDIV, 4)
    await axi.write32(REG_CTRL, CTRL_LOOPBACK | CTRL_IRQ_EN)
    await axi.write32(REG_TXDATA, 0x3C)
    assert (await axi.read32(REG_STATUS) & ST_BUSY) != 0
    await axi.write32(REG_TXDATA, 0xFF)  # must be ignored while busy
    assert await axi.read32(REG_TXDATA) == 0x3C
    for _ in range(120):
        if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
            break
        await axi.wait_cycles(1)
    assert await axi.read32(REG_RXDATA) == 0x3C

    # 3. Mid-flight synchronous reset during SPI_RUN and recovery
    await axi.write32(REG_TXDATA, 0x99)
    await axi.wait_cycles(12)
    assert (await axi.read32(REG_STATUS) & ST_BUSY) != 0
    await axi.pulse_reset(3)
    assert await axi.read32(REG_STATUS) == ST_TX_EMPTY
    assert await axi.read32(REG_CLKDIV) == 1
    assert int(dut.spi_cs_n.value) == 1

    # Confirm normal loopback transfer succeeds after mid-flight reset
    await axi.write32(REG_CTRL, CTRL_LOOPBACK)
    await axi.write32(REG_TXDATA, 0x6B)
    for _ in range(80):
        if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
            break
        await axi.wait_cycles(1)
    assert await axi.read32(REG_RXDATA) == 0x6B


@cocotb.test()
async def test_axi4_bursts_backpressure_and_concurrent_rw(dut):
    axi = await init_spi(dut)
    rng = random.Random(get_test_seed(11))

    axi.set_backpressure(
        rready_pause=axi.random_pause_gen(rng, 0.5),
        bready_pause=axi.random_pause_gen(rng, 0.5),
        wvalid_pause=axi.random_pause_gen(rng, 0.4),
    )

    # 3-beat INCR write burst to CTRL (+0x0C), CLKDIV (+0x10), CS (+0x14)
    await axi.write_burst32(REG_CTRL, [CTRL_LOOPBACK | CTRL_IRQ_EN, 0x0002, 0x0001])

    # 6-beat INCR read burst across +0x00..+0x14
    regs = await axi.read_burst32(REG_TXDATA, 6)
    assert regs[2] == ST_TX_EMPTY
    assert regs[3] == (CTRL_LOOPBACK | CTRL_IRQ_EN)
    assert regs[4] == 0x0002
    assert regs[5] == 0x0001
    assert int(dut.spi_cs_n.value) == 0

    # Concurrent AXI Read + Write
    for i in range(6):
        r_task = cocotb.start_soon(axi.read_burst32(REG_TXDATA, 4))
        w_task = cocotb.start_soon(axi.write32(REG_CS, i & 1))
        await r_task
        await w_task

    assert axi.monitor.r_stalls > 0, "Expected rready stalls to exercise AXI4 R-channel stability"
    assert axi.monitor.b_stalls > 0, "Expected bready stalls to exercise AXI4 B-channel stability"
    axi.clear_backpressure()


@cocotb.test()
async def test_randomized_spi_stress(dut):
    axi = await init_spi(dut)
    rng = random.Random(get_test_seed(12))

    axi.set_backpressure(
        rready_pause=axi.random_pause_gen(rng, 0.3),
        bready_pause=axi.random_pause_gen(rng, 0.3),
    )

    for _ in range(16):
        mode = rng.randint(0, 3)
        cpol = mode & 1
        cpha = (mode >> 1) & 1
        loopback = rng.randint(0, 1)
        irq_en = rng.randint(0, 1)
        clkdiv = rng.choice([0, 1, 2, 3, 5, 10])
        cs_val = rng.randint(0, 1)
        tx_byte = rng.randint(0, 255)
        miso_byte = rng.randint(0, 255)

        await axi.write32(REG_CLKDIV, clkdiv)
        await axi.write32(
            REG_CTRL,
            (cpol * CTRL_CPOL) | (cpha * CTRL_CPHA) | (irq_en * CTRL_IRQ_EN) | (loopback * CTRL_LOOPBACK),
        )
        await axi.write32(REG_CS, cs_val)
        await axi.wait_cycles(1)
        assert int(dut.spi_cs_n.value) == (1 - cs_val)

        slave_task = None
        if not loopback:
            slave_task = cocotb.start_soon(run_virtual_spi_slave(dut, miso_byte, cpol, cpha))
        else:
            dut.spi_miso.value = rng.randint(0, 1)

        await axi.write32(REG_TXDATA, tx_byte)
        for _ in range(16 * (clkdiv + 1) + 40):
            if (await axi.read32(REG_STATUS)) & ST_RX_VALID:
                break
            await axi.wait_cycles(1)

        assert int(dut.spi_irq.value) == irq_en
        expected_rx = tx_byte if loopback else miso_byte
        if slave_task is not None:
            assert await slave_task == tx_byte
        assert await axi.read32(REG_RXDATA) == expected_rx

    axi.clear_backpressure()
