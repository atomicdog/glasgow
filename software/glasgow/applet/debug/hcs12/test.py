import unittest
import logging as py_logging

from glasgow.applet import GlasgowAppletV2TestCase, synthesis_test

from . import (DebugS12Applet, DebugS12Interface, S12Error, _HW, _FW,
               BDMPPR_addr, _DELAY_HW)


class _StubPipe:
    """A pipe that records each flushed request and replays a scripted response for it."""

    def __init__(self, responses):
        self._responses = list(responses)
        self._pending = bytearray()
        self._current = b""
        self.sent = []

    async def send(self, data):
        self._pending += data

    async def flush(self):
        self.sent.append(bytes(self._pending))
        self._pending = bytearray()
        if not self._responses:
            raise AssertionError(f"unexpected request #{len(self.sent)}: {self.sent[-1].hex()}")
        self._current = self._responses.pop(0)

    async def recv(self, length):
        assert length == len(self._current), \
            f"expected to read {len(self._current)} bytes, asked for {length}"
        return self._current


def _make_iface(responses, *, ack=True):
    """Build a DebugS12Interface wired to a stub pipe, bypassing the assembly."""
    iface = object.__new__(DebugS12Interface)
    iface._logger = py_logging.getLogger("test.s12")
    iface._level = py_logging.DEBUG
    iface._pipe = _StubPipe(responses)
    iface._sys_clk_period = 1 / 48e6
    iface._divisor = 4
    iface._has_reset = True
    iface._ack = ack
    return iface


class DebugS12AppletTestCase(GlasgowAppletV2TestCase, applet=DebugS12Applet):
    @synthesis_test
    def test_build(self):
        self.assertBuilds()


# The protocol-framing tests below drive the interface against a stub pipe, so they check the
# exact byte stream the gateware would see without needing a device or a simulated target.
class S12ProtocolTestCase(unittest.IsolatedAsyncioTestCase):
    async def test_read_byte_even_ack(self):
        # Even address: the valid byte is the high half of the returned word.
        iface = _make_iface([bytes([0x01, 0x12, 0x34])])
        value = await iface.read_byte(0x3000)
        self.assertEqual(value, 0x12)
        self.assertEqual(iface._pipe.sent, [bytes(
            [0x02, _HW.READ_BYTE, 0x02, 0x30, 0x02, 0x00, 0x07, 0x03, 0x03])])

    async def test_read_byte_odd_noack(self):
        # Odd address: the valid byte is the low half; no-ack mode appends a Delay (512 = 0x0200).
        iface = _make_iface([bytes([0x12, 0x34])], ack=False)
        value = await iface.read_byte(0x3001)
        self.assertEqual(value, 0x34)
        self.assertEqual(iface._pipe.sent, [bytes(
            [0x02, _HW.READ_BYTE, 0x02, 0x30, 0x02, 0x01,
             0x04, _DELAY_HW & 0xFF, _DELAY_HW >> 8, 0x03, 0x03])])

    async def test_write_byte_even_ack(self):
        iface = _make_iface([bytes([0x01])])
        await iface.write_byte(0x3000, 0x5A)
        self.assertEqual(iface._pipe.sent, [bytes(
            [0x02, _HW.WRITE_BYTE, 0x02, 0x30, 0x02, 0x00, 0x02, 0x5A, 0x02, 0xFF, 0x07])])

    async def test_read_word_span(self):
        # A two-byte aligned read uses a single READ_WORD.
        iface = _make_iface([bytes([0x01, 0xAB, 0xCD])])
        data = await iface.read(0x2000, 2)
        self.assertEqual(data, bytes([0xAB, 0xCD]))
        self.assertEqual(iface._pipe.sent, [bytes(
            [0x02, _HW.READ_WORD, 0x02, 0x20, 0x02, 0x00, 0x07, 0x03, 0x03])])

    async def test_read_pc(self):
        iface = _make_iface([bytes([0x01, 0x80, 0x00])])
        self.assertEqual(await iface.read_pc(), 0x8000)
        self.assertEqual(iface._pipe.sent, [bytes(
            [0x02, _FW.READ_PC, 0x07, 0x03, 0x03])])

    async def test_ack_timeout_raises(self):
        iface = _make_iface([bytes([0x00, 0x00, 0x00])])
        with self.assertRaises(S12Error):
            await iface.read_byte(0x3000)

    async def test_read_global_paging(self):
        # read_global saves BDMPPR, selects page 0x08 for global 0x020000, reads the window, and
        # restores BDMPPR. Scripted responses, in request order:
        responses = [
            bytes([0x01, 0x00, 0x00]), # read_bd_byte(BDMPPR) -> saved = 0x00
            bytes([0x01]),             # write_bd_byte(BDMPPR, 0x88)
            bytes([0x01, 0xDE, 0xAD]), # READ_WORD 0x8000
            bytes([0x01, 0xBE, 0xEF]), # READ_WORD 0x8002
            bytes([0x01]),             # write_bd_byte(BDMPPR, saved)
        ]
        iface = _make_iface(responses)
        data = await iface.read_global(0x020000, 4)
        self.assertEqual(data, bytes([0xDE, 0xAD, 0xBE, 0xEF]))
        # The page select writes BPAE|0x08 = 0x88 into the high half of BDMPPR (even address).
        self.assertEqual(iface._pipe.sent[1], bytes(
            [0x02, _HW.WRITE_BD_BYTE,
             0x02, (BDMPPR_addr >> 8) & 0xFF, 0x02, BDMPPR_addr & 0xFF,
             0x02, 0x88, 0x02, 0xFF, 0x07]))
