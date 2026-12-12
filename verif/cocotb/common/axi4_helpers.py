"""Shared AXI4 cocotb helpers and continuous per-cycle protocol stability monitor.

Provides:
  - Axi4ProtocolMonitor: passive per-cycle checker enforcing AMBA AXI4 Section A3.2.1
    payload stability rules across AR, R, AW, W, and B channels whenever VALID && !READY.
  - Axi4Helper: ergonomic 32-bit register/burst read & write wrapper over cocotbext-axi
    plus direct single-beat strobe writes (including wstrb == 0x0 and non-contiguous masks)
    and configurable channel backpressure.
"""

from __future__ import annotations

import logging
import os
import random
from typing import Iterable, List, Optional

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ReadOnly, RisingEdge
from cocotbext.axi import AxiBus, AxiMaster, AxiResp


def get_test_seed(salt: int = 0) -> int:
    """Return a deterministic per-test RNG seed derived from COCOTB_RANDOM_SEED."""
    base = int(os.environ.get("COCOTB_RANDOM_SEED", "1"), 0)
    return (base ^ (salt * 0x9E3779B9)) & 0xFFFFFFFF


class Axi4ProtocolMonitor:
    """Passive per-cycle AXI4 protocol stability monitor (AMBA AXI4 A3.2.1).

    Observes the flattened AXI4 pins on every rising clock edge while reset == 0
    and asserts that valid signals and channel payloads remain stable whenever
    VALID == 1 and READY == 0.
    """

    def __init__(self, dut, clk, reset, prefix: str = "s_axi"):
        self.dut = dut
        self.clk = clk
        self.reset = reset
        self.prefix = prefix

        def sig(name: str):
            return getattr(dut, f"{prefix}_{name}")

        self.arvalid = sig("arvalid")
        self.arready = sig("arready")
        self.araddr = sig("araddr")
        self.arlen = sig("arlen")

        self.rvalid = sig("rvalid")
        self.rready = sig("rready")
        self.rdata = sig("rdata")
        self.rresp = sig("rresp")
        self.rlast = sig("rlast")

        self.awvalid = sig("awvalid")
        self.awready = sig("awready")
        self.awaddr = sig("awaddr")
        self.awlen = sig("awlen")

        self.wvalid = sig("wvalid")
        self.wready = sig("wready")
        self.wdata = sig("wdata")
        self.wstrb = sig("wstrb")
        self.wlast = sig("wlast")

        self.bvalid = sig("bvalid")
        self.bready = sig("bready")
        self.bresp = sig("bresp")

        self.checked_cycles = 0
        self.r_stalls = 0
        self.b_stalls = 0
        self.w_stalls = 0
        self.violations: List[str] = []
        self._task = None
        self._stop = False

    def start(self):
        if self._task is None:
            self._stop = False
            self._task = cocotb.start_soon(self._run())
        return self._task

    def stop(self):
        self._stop = True
        if self._task is not None:
            self._task.cancel()
            self._task = None

    async def _run(self):
        prev_r_hold = None
        prev_b_hold = None
        prev_ar_hold = None
        prev_aw_hold = None
        prev_w_hold = None

        while not self._stop:
            await RisingEdge(self.clk)
            await ReadOnly()

            if int(self.reset.value):
                prev_r_hold = None
                prev_b_hold = None
                prev_ar_hold = None
                prev_aw_hold = None
                prev_w_hold = None
                continue

            self.checked_cycles += 1

            # --- Read Data Channel (R) stability ---
            rv = int(self.rvalid.value)
            rr = int(self.rready.value)
            r_payload = (int(self.rdata.value), int(self.rresp.value), int(self.rlast.value))
            if prev_r_hold is not None:
                if rv != 1 or r_payload != prev_r_hold:
                    msg = (
                        f"AXI4 R-channel stability violation while rready=0: "
                        f"prev(rvalid=1, rdata=0x{prev_r_hold[0]:08x}, rresp={prev_r_hold[1]}, rlast={prev_r_hold[2]}) -> "
                        f"curr(rvalid={rv}, rdata=0x{r_payload[0]:08x}, rresp={r_payload[1]}, rlast={r_payload[2]})"
                    )
                    self.violations.append(msg)
                    raise AssertionError(msg)
            if rv == 1 and rr == 0:
                self.r_stalls += 1
                prev_r_hold = r_payload
            else:
                prev_r_hold = None

            # --- Write Response Channel (B) stability ---
            bv = int(self.bvalid.value)
            br = int(self.bready.value)
            b_payload = int(self.bresp.value)
            if prev_b_hold is not None:
                if bv != 1 or b_payload != prev_b_hold:
                    msg = (
                        f"AXI4 B-channel stability violation while bready=0: "
                        f"prev(bvalid=1, bresp={prev_b_hold}) -> curr(bvalid={bv}, bresp={b_payload})"
                    )
                    self.violations.append(msg)
                    raise AssertionError(msg)
            if bv == 1 and br == 0:
                self.b_stalls += 1
                prev_b_hold = b_payload
            else:
                prev_b_hold = None

            # --- Read Address Channel (AR) stability ---
            arv = int(self.arvalid.value)
            arr = int(self.arready.value)
            ar_payload = (int(self.araddr.value), int(self.arlen.value))
            if prev_ar_hold is not None:
                if arv != 1 or ar_payload != prev_ar_hold:
                    msg = f"AXI4 AR-channel stability violation: {prev_ar_hold} -> ({arv}, {ar_payload})"
                    self.violations.append(msg)
                    raise AssertionError(msg)
            prev_ar_hold = ar_payload if (arv == 1 and arr == 0) else None

            # --- Write Address Channel (AW) stability ---
            awv = int(self.awvalid.value)
            awr = int(self.awready.value)
            aw_payload = (int(self.awaddr.value), int(self.awlen.value))
            if prev_aw_hold is not None:
                if awv != 1 or aw_payload != prev_aw_hold:
                    msg = f"AXI4 AW-channel stability violation: {prev_aw_hold} -> ({awv}, {aw_payload})"
                    self.violations.append(msg)
                    raise AssertionError(msg)
            prev_aw_hold = aw_payload if (awv == 1 and awr == 0) else None

            # --- Write Data Channel (W) stability ---
            wv = int(self.wvalid.value)
            wr = int(self.wready.value)
            w_payload = (int(self.wdata.value), int(self.wstrb.value), int(self.wlast.value))
            if prev_w_hold is not None:
                if wv != 1 or w_payload != prev_w_hold:
                    msg = f"AXI4 W-channel stability violation: {prev_w_hold} -> ({wv}, {w_payload})"
                    self.violations.append(msg)
                    raise AssertionError(msg)
            if wv == 1 and wr == 0:
                self.w_stalls += 1
                prev_w_hold = w_payload
            else:
                prev_w_hold = None


class Axi4Helper:
    """32-bit AXI4 peripheral verification helper wrapping cocotbext-axi."""

    def __init__(self, dut, clk, reset, prefix: str = "s_axi"):
        self.dut = dut
        self.clk = clk
        self.reset = reset
        self.prefix = prefix
        self.bus = AxiBus.from_prefix(dut, prefix)
        # cocotb-bus may bind absent optional AXI4 signals (e.g. awid, awuser) to None;
        # remove None attributes so cocotbext-axi 0.1.28 treats them as absent.
        for ch in (
            self.bus.write.aw,
            self.bus.write.w,
            self.bus.write.b,
            self.bus.read.ar,
            self.bus.read.r,
        ):
            for attr in list(vars(ch).keys()):
                if getattr(ch, attr) is None:
                    delattr(ch, attr)
        self.master = AxiMaster(self.bus, clk, reset, reset_active_level=True)
        # Keep cocotbext-axi per-beat logging quiet unless verbose debugging is requested
        self.master.write_if.log.setLevel(logging.WARNING)
        self.master.read_if.log.setLevel(logging.WARNING)
        self.monitor = Axi4ProtocolMonitor(dut, clk, reset, prefix=prefix)

        # Direct pin handles for arbitrary wstrb (including wstrb=0x0) single-beat writes
        self._awaddr = getattr(dut, f"{prefix}_awaddr")
        self._awlen = getattr(dut, f"{prefix}_awlen")
        self._awsize = getattr(dut, f"{prefix}_awsize")
        self._awburst = getattr(dut, f"{prefix}_awburst")
        self._awvalid = getattr(dut, f"{prefix}_awvalid")
        self._awready = getattr(dut, f"{prefix}_awready")
        self._wdata = getattr(dut, f"{prefix}_wdata")
        self._wstrb = getattr(dut, f"{prefix}_wstrb")
        self._wlast = getattr(dut, f"{prefix}_wlast")
        self._wvalid = getattr(dut, f"{prefix}_wvalid")
        self._wready = getattr(dut, f"{prefix}_wready")
        self._bvalid = getattr(dut, f"{prefix}_bvalid")
        self._bresp = getattr(dut, f"{prefix}_bresp")
        self._bready = getattr(dut, f"{prefix}_bready")

    async def start_clock_and_reset(self, period_ns: int = 10, reset_cycles: int = 4):
        """Start the system clock, assert synchronous active-high reset, and start protocol monitor."""
        cocotb.start_soon(Clock(self.clk, period_ns, unit="ns").start())
        self.reset.value = 1
        self.monitor.start()
        for _ in range(reset_cycles):
            await RisingEdge(self.clk)
        self.reset.value = 0
        await RisingEdge(self.clk)

    async def pulse_reset(self, cycles: int = 3):
        """Assert synchronous active-high reset for `cycles` rising edges."""
        self.reset.value = 1
        for _ in range(cycles):
            await RisingEdge(self.clk)
        self.reset.value = 0
        await RisingEdge(self.clk)

    async def wait_cycles(self, n: int):
        for _ in range(n):
            await RisingEdge(self.clk)

    def set_backpressure(
        self,
        rready_pause: Optional[Iterable[int]] = None,
        bready_pause: Optional[Iterable[int]] = None,
        wvalid_pause: Optional[Iterable[int]] = None,
    ):
        """Configure cocotbext-axi pause generators on R, B, and W channels."""
        self.master.read_if.r_channel.set_pause_generator(rready_pause)
        self.master.write_if.b_channel.set_pause_generator(bready_pause)
        self.master.write_if.w_channel.set_pause_generator(wvalid_pause)

    def clear_backpressure(self):
        for ch in (
            self.master.read_if.r_channel,
            self.master.write_if.b_channel,
            self.master.write_if.w_channel,
        ):
            ch.clear_pause_generator()
            ch.pause = False

    @staticmethod
    def random_pause_gen(rng: random.Random, stall_prob: float = 0.35):
        while True:
            yield 1 if rng.random() < stall_prob else 0

    async def read32(self, addr: int) -> int:
        resp = await self.master.read(addr, 4)
        assert resp.resp == AxiResp.OKAY, f"Expected OKAY on read 0x{addr:08x}, got {resp.resp}"
        return int.from_bytes(resp.data, "little")

    async def read_burst32(self, addr: int, beats: int) -> List[int]:
        resp = await self.master.read(addr, 4 * beats)
        assert resp.resp == AxiResp.OKAY, f"Expected OKAY on burst read 0x{addr:08x}, got {resp.resp}"
        return [
            int.from_bytes(resp.data[4 * i : 4 * (i + 1)], "little")
            for i in range(beats)
        ]

    async def write32(self, addr: int, value: int, wstrb: int = 0xF) -> None:
        wstrb &= 0xF
        if wstrb == 0xF:
            resp = await self.master.write(addr, int(value & 0xFFFFFFFF).to_bytes(4, "little"))
            assert resp.resp == AxiResp.OKAY, f"Expected OKAY on write 0x{addr:08x}, got {resp.resp}"
            return
        # If wstrb is a contiguous non-zero byte slice, drive it natively through AxiMaster
        if wstrb != 0:
            set_bits = [i for i in range(4) if (wstrb >> i) & 1]
            lo, hi = set_bits[0], set_bits[-1]
            if set_bits == list(range(lo, hi + 1)):
                word_bytes = int(value & 0xFFFFFFFF).to_bytes(4, "little")
                resp = await self.master.write((addr & ~0x3) + lo, word_bytes[lo : hi + 1])
                assert resp.resp == AxiResp.OKAY, f"Expected OKAY on partial write 0x{addr:08x}, got {resp.resp}"
                return
        await self.raw_write32(addr, value, wstrb)

    async def write_burst32(self, addr: int, words: List[int]) -> None:
        payload = b"".join(int(w & 0xFFFFFFFF).to_bytes(4, "little") for w in words)
        resp = await self.master.write(addr, payload)
        assert resp.resp == AxiResp.OKAY, f"Expected OKAY on burst write 0x{addr:08x}, got {resp.resp}"

    async def raw_write32(
        self,
        addr: int,
        value: int,
        wstrb: int,
        w_delay: int = 0,
        b_delay: int = 0,
    ) -> int:
        """Issue a single-beat AXI4 write with arbitrary 4-bit wstrb (including 0x0)."""
        b_ch = self.master.write_if.b_channel
        b_ch._handle_reset(True)
        try:
            await RisingEdge(self.clk)
            self._awaddr.value = addr & 0xFFFFFFFF
            self._awlen.value = 0
            self._awsize.value = 2
            self._awburst.value = 1
            self._awvalid.value = 1
            self._bready.value = 0

            while True:
                await RisingEdge(self.clk)
                if int(self._awready.value):
                    break
            self._awvalid.value = 0

            for _ in range(w_delay):
                await RisingEdge(self.clk)

            self._wdata.value = value & 0xFFFFFFFF
            self._wstrb.value = wstrb & 0xF
            self._wlast.value = 1
            self._wvalid.value = 1
            while True:
                await RisingEdge(self.clk)
                if int(self._wready.value):
                    break
            self._wvalid.value = 0
            self._wlast.value = 0

            for _ in range(b_delay):
                await RisingEdge(self.clk)

            self._bready.value = 1
            while True:
                await RisingEdge(self.clk)
                if int(self._bvalid.value):
                    bresp = int(self._bresp.value)
                    break
            self._bready.value = 0
            await RisingEdge(self.clk)
            assert bresp == 0, f"Expected OKAY (0) on raw_write32 0x{addr:08x}, got {bresp}"
            return bresp
        finally:
            b_ch._handle_reset(False)
