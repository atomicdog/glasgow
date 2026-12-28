import unittest
import logging as py_logging

from glasgow.applet import GlasgowAppletV2TestCase, synthesis_test

from glasgow.protocol.gdb_remote import GDBRemoteError

from . import (DebugS12Applet, DebugS12Interface, S12Error, _HW, _FW,
               BDMPPR_addr, _DELAY_HW, _DBG_COMPARATORS)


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
    iface._gdb_halted = True
    iface._gdb_breakpts = [None] * _DBG_COMPARATORS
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


def _wb(reg, value):
    """The exact ACK-mode WRITE_BYTE frame for a register write, as the stub pipe records it."""
    word = (value << 8) | 0xFF if (reg & 1) == 0 else 0xFF00 | value
    return bytes([0x02, _HW.WRITE_BYTE, 0x02, (reg >> 8) & 0xFF, 0x02, reg & 0xFF,
                  0x02, (word >> 8) & 0xFF, 0x02, word & 0xFF, 0x07])


class S12BreakpointTestCase(unittest.IsolatedAsyncioTestCase):
    async def test_dbg_program_one_breakpoint(self):
        iface = _make_iface([bytes([0x01])] * 14) # every DBG register write ACKs
        iface._gdb_breakpts[0] = 0x2026
        self.assertTrue(await iface._dbg_program())
        sent = iface._pipe.sent
        # Comparator A tagged with COMPE: DBGACTL (0x0028) = TAG|COMPE = 0x21.
        self.assertIn(_wb(0x0028, 0x21), sent)
        # Match address 0x02026 split across XAH/XAM/XAL (0x0029/0x002A/0x002B).
        self.assertIn(_wb(0x0029, 0x00), sent)
        self.assertIn(_wb(0x002A, 0x20), sent)
        self.assertIn(_wb(0x002B, 0x26), sent)
        # The module is armed last: DBGC1 (0x0020) = ARM|BDM|DBGBRK = 0x98.
        self.assertEqual(sent[-1], _wb(0x0020, 0x98))

    async def test_dbg_program_none_disabled(self):
        iface = _make_iface([bytes([0x01])] * 12) # no arm write when nothing is enabled
        self.assertFalse(await iface._dbg_program())
        # With no breakpoints the module is left disarmed (last write clears DBGC1).
        self.assertEqual(iface._pipe.sent[-1], _wb(0x0020, 0x00))

    async def test_breakpoint_slot_allocation(self):
        iface = _make_iface([]) # no I/O: these only mutate the breakpoint table
        for address in (0x1000, 0x2000, 0x3000):
            await iface.target_set_instr_breakpt(address, 0)
        self.assertEqual(iface._gdb_breakpts, [0x1000, 0x2000, 0x3000])
        # A fourth breakpoint has no free comparator.
        with self.assertRaises(GDBRemoteError):
            await iface.target_set_instr_breakpt(0x4000, 0)
        # Setting an address already present is idempotent, not an error.
        await iface.target_set_instr_breakpt(0x2000, 0)
        await iface.target_clear_instr_breakpt(0x2000, 0)
        self.assertEqual(iface._gdb_breakpts, [0x1000, None, 0x3000])
        self.assertEqual(_DBG_COMPARATORS, 3)


class S12GDBTargetTestCase(unittest.TestCase):
    def test_target_description_parses(self):
        import xml.etree.ElementTree as ET
        iface = _make_iface([])
        xml = iface.target_features()["target.xml"]
        root = ET.fromstring(xml)
        regs = {reg.get("name"): reg for reg in root.iter("reg")}
        self.assertEqual(set(regs), {"d", "x", "y", "sp", "pc", "ccr"})
        self.assertEqual(regs["pc"].get("generic"), "pc")
        self.assertEqual(regs["sp"].get("generic"), "sp")
        self.assertEqual(iface.target_word_size(), 2)
        self.assertEqual(iface.target_endianness(), "big")
