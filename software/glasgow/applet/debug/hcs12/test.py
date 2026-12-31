import asyncio
import argparse
import unittest
import logging as py_logging

from glasgow.applet import GlasgowAppletV2TestCase, synthesis_test

from glasgow.protocol.gdb_remote import GDBRemoteError

from . import (DebugS12Applet, DebugS12Interface, S12Error, _HW, _FW,
               BDMPPR_addr, _DELAY_HW, _DBG_COMPARATORS, TraceMode, BDMStatus,
               decode_change_of_flow, decode_pure_pc, local_to_global)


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
    iface._link_lock = asyncio.Lock()
    iface._divisor = 4
    iface._has_reset = True
    iface._ack = ack
    iface._stop_sites = []
    iface.stops_skipped = 0
    iface.resets_recovered = 0
    iface._gdb_halted = True
    iface._gdb_breakpts = [None] * _DBG_COMPARATORS
    iface._armed_breakpts = []
    iface._dbg_loaded = None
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
        with self.assertRaises(S12Error) as caught:
            await iface.read_byte(0x3000)
        # Fixed delays read all ones on the MC9S12P128, so they are no remedy to suggest.
        self.assertNotIn("--no-ack", str(caught.exception))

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


class _DelayedPipe:
    """A pipe whose replies arrive a little after each request is flushed, as they do over USB.

    It carries one transaction at a time, as the BDM link does: starting a request while an earlier
    reply is still unread is an error, since that reply would then be taken for the new one's.
    """

    def __init__(self, replies, *, delay=0.02):
        self._replies = list(replies)
        self._delay = delay
        self._buffer = bytearray()
        self._unread = 0 # bytes of replies requested but not yet read
        self._arrived = asyncio.Event()
        self._arrivals = set()

    async def send(self, data):
        assert self._unread == 0, \
            f"request sent while {self._unread} byte(s) of an earlier reply are unread"

    async def flush(self):
        reply = self._replies.pop(0)
        self._unread += len(reply)
        async def arrive():
            await asyncio.sleep(self._delay)
            self._buffer += reply
            self._arrived.set()
        task = asyncio.create_task(arrive())
        self._arrivals.add(task)
        task.add_done_callback(self._arrivals.discard)

    async def recv(self, length):
        while len(self._buffer) < length:
            self._arrived.clear()
            await self._arrived.wait()
        data = bytes(self._buffer[:length])
        del self._buffer[:length]
        self._unread -= length
        return data


class S12LinkCancellationTestCase(unittest.IsolatedAsyncioTestCase):
    # A debugger interrupt or disconnect cancels the run-control loop wherever it is, and while it
    # steps over STOP sites that is inside a BDM transaction about half the time. A reply left in
    # flight would be read as the reply to the next command, shifting every one after it.

    _STATUS = bytes([0x01, 0x00, 0xC0]) # ACK, then BDMSTS 0xC0 in the low (odd-address) half
    _PC     = bytes([0x01, 0x12, 0x34]) # ACK, then PC 0x1234

    async def test_cancelled_transaction_keeps_replies_in_step(self):
        iface = _make_iface([])
        iface._pipe = _DelayedPipe([self._STATUS, self._PC])
        task = asyncio.create_task(iface.read_status())
        await asyncio.sleep(0.005) # request sent, reply still in flight
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        self.assertEqual(await iface.read_pc(), 0x1234)

    async def test_next_transaction_waits_for_a_cancelled_one(self):
        # A new debugger session can issue its first command while the abandoned one is still
        # finishing its transaction; the new command must wait its turn.
        iface = _make_iface([])
        iface._pipe = _DelayedPipe([self._STATUS, self._PC])
        task = asyncio.create_task(iface.read_status())
        await asyncio.sleep(0.005)
        task.cancel()
        self.assertEqual(await iface.read_pc(), 0x1234)
        with self.assertRaises(asyncio.CancelledError):
            await task


class S12BreakpointTestCase(unittest.IsolatedAsyncioTestCase):
    async def test_dbg_program_one_breakpoint(self):
        iface = _make_iface([bytes([0x01])] * 14) # every DBG register write ACKs
        iface._gdb_breakpts[0] = 0x2026
        self.assertTrue(await iface._dbg_program())
        sent = iface._pipe.sent
        # Comparator A tagged with COMPE: DBGACTL (0x0028) = TAG|COMPE = 0x21.
        self.assertIn(_wb(0x0028, 0x21), sent)
        # Local 0x2026 is unpaged P-flash, global 0x3_2026, split across XAH/XAM/XAL
        # (0x0029/0x002A/0x002B).
        self.assertIn(_wb(0x0029, 0x03), sent)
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


class S12ResetVectorTestCase(unittest.IsolatedAsyncioTestCase):
    # reset_into_bdm parks the CPU in the BDM firmware ROM; it must then load the application's
    # reset vector into PC so that `go`/`step` boots the user program. The pin/SYNC/read/write
    # primitives are covered elsewhere, so these stub them and check only the vector handling.
    def _wire(self, iface, vector_bytes):
        order = []
        async def set_bkgd(level): order.append(("bkgd", level))
        async def set_reset(asserted): order.append(("reset", asserted))
        async def sync(): order.append(("sync",)); return 8e6
        async def ack_enable(): order.append(("ack_enable",))
        async def read(address, length):
            order.append(("read", address, length))
            return vector_bytes
        written = []
        async def write_pc(value): order.append(("pc", value)); written.append(value)
        iface.set_bkgd, iface.set_reset, iface.sync = set_bkgd, set_reset, sync
        iface.ack_enable, iface.read, iface.write_pc = ack_enable, read, write_pc
        return order, written

    async def test_reset_into_bdm_loads_reset_vector(self):
        iface = _make_iface([])
        order, written = self._wire(iface, bytes([0xC8, 0x5E]))
        await iface.reset_into_bdm()
        self.assertEqual(written, [0xC85E])
        # The vector is read (from 0xFFFE) only after SYNC, and PC is written after that.
        self.assertEqual(order[-2:], [("read", 0xFFFE, 2), ("pc", 0xC85E)])
        self.assertLess(order.index(("sync",)), order.index(("read", 0xFFFE, 2)))

    async def test_reset_into_bdm_leaves_erased_vector_alone(self):
        iface = _make_iface([])
        order, written = self._wire(iface, bytes([0xFF, 0xFF]))
        await iface.reset_into_bdm()
        self.assertEqual(written, [])  # blank flash: no application to enter, PC stays parked
        self.assertNotIn(("pc", 0xFFFF), order)


class S12AddressMapTestCase(unittest.TestCase):
    # MC9S12P128RMV1 Table 1-3 / Figure 1-2, for the 6 KB-RAM parts.
    def test_local_to_global(self):
        self.assertEqual(local_to_global(0x0020), 0x00020)   # registers
        self.assertEqual(local_to_global(0x0400), 0x04400)   # D-flash
        self.assertEqual(local_to_global(0x13FF), 0x053FF)
        self.assertEqual(local_to_global(0x1400), 0x31400)   # unpaged P-flash below RAM
        self.assertEqual(local_to_global(0x2800), 0x02800)   # RAM
        self.assertEqual(local_to_global(0x3FFF), 0x03FFF)
        self.assertEqual(local_to_global(0x4000), 0x34000)   # fixed page 0x0D
        self.assertEqual(local_to_global(0xC85E), 0x3C85E)   # fixed page 0x0F (reset vector)
        self.assertEqual(local_to_global(0xFFFE), 0x3FFFE)
        # The paged window follows PPAGE: the keylock firmware's STOP at PPAGE 09:9563.
        self.assertEqual(local_to_global(0x9563, 0x09), 0x25563)
        self.assertEqual(local_to_global(0x8000, 0x08), 0x20000)
        with self.assertRaises(ValueError):
            local_to_global(0x10000)


class S12StopSiteTestCase(unittest.IsolatedAsyncioTestCase):
    # A STOP site takes a DBG comparator so the CPU halts before executing STOP; the host steps
    # over the two-byte instruction and resumes. CCR.S cannot be used instead: firmware that uses
    # STOP clears S itself (`ANDCC #$7F; STOP`) right before it.
    def test_stop_sites_take_comparators(self):
        iface = _make_iface([])
        iface.set_stop_sites([0x25563, 0x25563]) # duplicates collapse
        self.assertEqual(iface._stop_sites, [0x25563])
        self.assertEqual(len(iface._gdb_breakpts), _DBG_COMPARATORS - 1)
        with self.assertRaises(S12Error):
            iface.set_stop_sites([0x30000, 0x30002, 0x30004, 0x30006])

    async def test_breakpoint_capacity_shrinks(self):
        iface = _make_iface([])
        iface.set_stop_sites([0x25563])
        await iface.target_set_instr_breakpt(0x1000, 0)
        await iface.target_set_instr_breakpt(0x2000, 0)
        with self.assertRaises(GDBRemoteError):
            await iface.target_set_instr_breakpt(0x3000, 0)

    async def test_dbg_program_stop_site_then_translated_breakpoint(self):
        iface = _make_iface([bytes([0x01])] * 18)
        iface.set_stop_sites([0x25563])
        iface._gdb_breakpts[0] = 0xC85E # GDB's 16-bit local address in fixed flash
        self.assertTrue(await iface._dbg_program())
        sent = iface._pipe.sent
        # Comparator A (COMRV=00) holds the STOP site 0x2_5563 ...
        a = sent.index(_wb(0x0029, 0x02))
        self.assertEqual(sent[a:a + 4], [_wb(0x0029, 0x02), _wb(0x002A, 0x55),
                                         _wb(0x002B, 0x63), _wb(0x0028, 0x21)])
        # ... comparator B (COMRV=01) the breakpoint, translated to global 0x3_C85E.
        b = sent.index(_wb(0x0020, 0x01))
        self.assertEqual(sent[b:b + 5], [_wb(0x0020, 0x01), _wb(0x0029, 0x03), _wb(0x002A, 0xC8),
                                         _wb(0x002B, 0x5E), _wb(0x0028, 0x21)])
        self.assertEqual(iface._armed_breakpts, [0x3C85E])
        self.assertEqual(sent[-1], _wb(0x0020, 0x98))

    def _wire(self, iface, pc, ppage, pc_reads=()):
        written = []
        state = {"pc": pc, "reads": list(pc_reads)}
        async def read_pc():
            return state["reads"].pop(0) if state["reads"] else state["pc"]
        async def read_byte(address):
            assert address == 0x0015, f"PPAGE is at 0x0015, not {address:#06x}"
            return ppage
        async def write_pc(value): written.append(value); state["pc"] = value
        iface.read_pc, iface.read_byte, iface.write_pc = read_pc, read_byte, write_pc
        return written

    async def test_skip_survives_a_slipped_pc_read(self):
        # 0x9563 received one bit late reads as 0xCAB1; that one read must not decide the skip.
        iface = _make_iface([])
        iface.set_stop_sites([0x25563])
        written = self._wire(iface, pc=0x9563, ppage=0x09, pc_reads=[0xCAB1])
        self.assertTrue(await iface._skip_stop_at_pc())
        self.assertEqual(written, [0x9565])

    async def test_dbg_rearm_only_when_unchanged(self):
        iface = _make_iface([bytes([0x01])] * 15)
        iface.set_stop_sites([0x25563])
        self.assertTrue(await iface._dbg_program())
        loaded = len(iface._pipe.sent)
        self.assertTrue(await iface._dbg_program())
        # The second call only re-arms: a single DBGC1 write.
        self.assertEqual(iface._pipe.sent[loaded:], [_wb(0x0020, 0x98)])

    async def test_skip_stop_at_site(self):
        iface = _make_iface([])
        iface.set_stop_sites([0x25563])
        written = self._wire(iface, pc=0x9563, ppage=0x09)
        self.assertTrue(await iface._skip_stop_at_pc())
        self.assertEqual(written, [0x9565])
        self.assertEqual(iface.stops_skipped, 1)

    async def test_no_skip_on_other_page(self):
        # Same local address, different page: a different instruction, so not skipped.
        iface = _make_iface([])
        iface.set_stop_sites([0x25563])
        written = self._wire(iface, pc=0x9563, ppage=0x0A)
        self.assertFalse(await iface._skip_stop_at_pc())
        self.assertEqual(written, [])

    async def test_no_skip_when_debugger_breaks_there(self):
        iface = _make_iface([])
        iface.set_stop_sites([0x25563])
        iface._armed_breakpts = [0x25563]
        written = self._wire(iface, pc=0x9563, ppage=0x09)
        self.assertFalse(await iface._skip_stop_at_pc())
        self.assertEqual(written, [])

    async def test_step_skips_a_stop_site_the_debugger_breaks_on(self):
        # GDB steps off a breakpoint before resuming from it. On a STOP site that step must still
        # skip the STOP, since tracing it would stop the BDM clock; the breakpoint only decides
        # whether a halt there is reported.
        iface = _make_iface([]) # any BDM command, such as TRACE1, fails the test
        iface.set_stop_sites([0x25563])
        iface._armed_breakpts = [0x25563]
        written = self._wire(iface, pc=0x9563, ppage=0x09)
        async def require_active(): pass
        async def read_registers(): return {"PC": 0x9565}
        iface._require_active, iface.read_registers = require_active, read_registers
        self.assertEqual((await iface.step())["PC"], 0x9565)
        self.assertEqual(written, [0x9565])
        self.assertEqual(iface.stops_skipped, 1)


class S12HaltPollTestCase(unittest.IsolatedAsyncioTestCase):
    # During the firmware's PLL relock a status read has come back bit-slipped on silicon (0x80
    # ENBDM read as 0x40 BDMACT), which used to be taken as a halt.
    def _wire(self, iface, statuses):
        statuses = list(statuses)
        async def read_status():
            value = statuses.pop(0)
            if isinstance(value, Exception):
                raise value
            return BDMStatus(value)
        iface.read_status = read_status
        return statuses

    async def test_glitched_status_is_not_a_halt(self):
        iface = _make_iface([])
        self._wire(iface, [0x40])
        self.assertFalse(await iface.is_halted())

    async def test_halt_needs_two_agreeing_reads(self):
        iface = _make_iface([])
        self._wire(iface, [0xC0, 0x80])
        self.assertFalse(await iface.is_halted())
        self._wire(iface, [0xC0, 0xC0])
        self.assertTrue(await iface.is_halted())

    async def test_wait_halted_retries_a_missed_ack(self):
        iface = _make_iface([])
        left = self._wire(iface, [0x80, S12Error("no ACK"), 0x40, 0xC0, 0xC0])
        relinks = []
        async def relink(): relinks.append(1); return "ok"
        iface._relink = relink
        self.assertTrue(await iface.wait_halted(timeout=2.0))
        self.assertEqual(left, [])
        self.assertEqual(relinks, [1]) # the missed ACK was followed by a SYNC

    def _wire_relink(self, iface, *, sync_ok, status):
        calls = []
        async def sync():
            calls.append("sync")
            if not sync_ok:
                raise S12Error("no SYNC")
            return 8e6
        async def ack_enable(): calls.append("ack")
        async def read_status(): return BDMStatus(status)
        iface.sync, iface.ack_enable, iface.read_status = sync, ack_enable, read_status
        return calls

    async def test_relink_classifies(self):
        # Not even SYNC answers: the BDM clock is stopped (STOP, or no power).
        iface = _make_iface([])
        self._wire_relink(iface, sync_ok=False, status=0x80)
        self.assertEqual(await iface._relink(), "lost")
        # Answers with ENBDM still set: only the timing/handshake needed restoring.
        iface = _make_iface([])
        calls = self._wire_relink(iface, sync_ok=True, status=0x80)
        self.assertEqual(await iface._relink(), "ok")
        self.assertEqual(calls, ["sync", "ack"])
        # Answers with ENBDM clear: the target reset, which also cleared the DBG module.
        iface = _make_iface([])
        iface._dbg_loaded = (0x25563, None, None)
        self._wire_relink(iface, sync_ok=True, status=0x00)
        self.assertEqual(await iface._relink(), "reset")
        self.assertIsNone(iface._dbg_loaded)

    def _wire_reset(self, iface):
        calls = []
        state = {"reset": True}
        async def is_halted():
            if state["reset"]:
                raise S12Error("no ACK")
            return True
        async def relink(): calls.append("relink"); return "reset"
        async def enable_bdm(): calls.append("halt")
        async def resume(): calls.append("resume"); state["reset"] = False
        iface.is_halted, iface._relink = is_halted, relink
        iface.enable_bdm, iface.resume = enable_bdm, resume
        return calls

    async def test_wait_halted_rearms_after_reset(self):
        iface = _make_iface([])
        calls = self._wire_reset(iface)
        self.assertTrue(await iface.wait_halted(timeout=2.0, rearm=True))
        self.assertEqual(calls, ["relink", "halt", "resume"])
        self.assertEqual(iface.resets_recovered, 1)

    async def test_wait_halted_reports_reset_without_rearm(self):
        iface = _make_iface([])
        self._wire_reset(iface)
        with self.assertRaisesRegex(S12Error, "reset"):
            await iface.wait_halted(timeout=2.0)

    async def test_wait_halted_reports_a_dead_link(self):
        iface = _make_iface([])
        async def is_halted(): raise S12Error("no ACK")
        async def relink(): return "lost"
        iface.is_halted, iface._relink = is_halted, relink
        with self.assertRaisesRegex(S12Error, "does not answer SYNC"):
            await iface.wait_halted(timeout=5.0)


class S12TraceDecodeTestCase(unittest.TestCase):
    def test_change_of_flow(self):
        # line = field2<<16 | PC[15:0]; field2 bit3=CSD (dest), bit2=CVA (vector), 1:0=PC[17:16].
        lines = [
            0x1_1234, # field2=0x1 -> PC=0x11234, source
            0x8_ABCD, # field2=0x8 -> CSD set, PC=0x0ABCD, destination
            0x4_0400, # field2=0x4 -> CVA set, PC=0x00400, vector
        ]
        entries = decode_change_of_flow(lines)
        self.assertEqual([e["pc"] for e in entries], [0x11234, 0x0ABCD, 0x00400])
        self.assertEqual([e["csd"] for e in entries], [False, True, False])
        self.assertEqual([e["cva"] for e in entries], [False, False, True])

    def test_pure_pc(self):
        # field3 (bits19:18) selects base vs 1/2/3 increments; increments are 6-bit offsets into
        # the base's 64-address range (low six bits of PC).
        base = 0x02_040          # 18-bit base PC; base-zero range = 0x02040 & ~0x3F = 0x02040
        lines = [
            (0b00 << 18) | base,                               # full base -> 0x02040
            (0b01 << 18) | 0x05,                               # +1 incr   -> 0x02045
            (0b11 << 18) | (0x0A << 12) | (0x09 << 6) | 0x08,  # +3 incrs  -> ...08,...09,...0A
        ]
        self.assertEqual(decode_pure_pc(lines),
                         [0x02040, 0x02045, 0x02048, 0x02049, 0x0204A])

    def test_pure_pc_drops_increments_before_first_base(self):
        # After a wrap the oldest base can be gone; leading increments are dropped.
        lines = [(0b01 << 18) | 0x05, (0b00 << 18) | 0x02040, (0b01 << 18) | 0x01]
        self.assertEqual(decode_pure_pc(lines, tbf=True), [0x02040, 0x02041])

    def test_pure_pc_silicon_capture(self):
        # Raw lines captured on an MC9S12P128 running a four-instruction RAM loop
        # (NOP NOP NOP BRA $) at 0x3F00 in Compressed Pure PC mode. The decode must
        # reconstruct the continuous 0x3F00..0x3F03 execution stream.
        lines = [0x03f00, 0xc3081, 0xc2040, 0xc1003, 0xc00c2]
        self.assertEqual(decode_pure_pc(lines),
                         [0x3f00, 0x3f01, 0x3f02, 0x3f03] * 3 + [0x3f00])

    def test_change_of_flow_silicon_capture(self):
        # Raw lines captured on an MC9S12P128 running a RAM loop (LDX #$3F06;
        # JMP 0,X; BNE) at 0x3F00 in Normal mode. The indexed JMP stores a
        # destination (CSD set) and the taken BNE stores a source (CSD clear),
        # both at 0x3F06; the two must alternate with no spurious vector entries.
        lines = [0x83f06, 0x03f06, 0x83f06, 0x03f06]
        entries = decode_change_of_flow(lines)
        self.assertEqual([e["pc"] for e in entries], [0x3f06] * 4)
        self.assertEqual([e["csd"] for e in entries], [True, False, True, False])
        self.assertTrue(all(not e["cva"] for e in entries))


class S12TraceReadTestCase(unittest.IsolatedAsyncioTestCase):
    async def test_trace_read_raw_framing(self):
        responses = [
            bytes([0x01]),             # _dbg_disarm: write DBGC1 = 0
            bytes([0x01, 0x02, 0x00]), # trace_count: read DBGCNT -> MSB 0x02 (2 lines, TBF clear)
            bytes([0x01]),             # unlock: WRITE_WORD DBGTB
            bytes([0x01, 0x12, 0x34]), # line 0 word0 = 0x1234
            bytes([0x01, 0x00, 0x01]), # line 0 word1 = 0x0001 (field2=1)
            bytes([0x01, 0xAB, 0xCD]), # line 1 word0 = 0xABCD
            bytes([0x01, 0x00, 0x08]), # line 1 word1 = 0x0008 (field2=8 -> CSD)
        ]
        iface = _make_iface(responses)
        tbf, lines = await iface.trace_read_raw()
        self.assertFalse(tbf)
        self.assertEqual(lines, [0x1_1234, 0x8_ABCD])
        # The unlock is an aligned WORD write to DBGTB (0x0024).
        self.assertEqual(iface._pipe.sent[2], bytes(
            [0x02, _HW.WRITE_WORD, 0x02, 0x00, 0x02, 0x24, 0x02, 0x00, 0x02, 0x00, 0x07]))
        self.assertEqual(TraceMode.NORMAL, 0)


class S12GDBTargetTestCase(unittest.IsolatedAsyncioTestCase):
    def test_target_description_declares_arch(self):
        import xml.etree.ElementTree as ET
        iface = _make_iface([])
        root = ET.fromstring(iface.target_features()["target.xml"])
        # GDB's m68hc12 gdbarch ignores target-supplied registers, so the description only names the
        # architecture; GDB then selects its own built-in register set.
        self.assertEqual(root.findtext("architecture"), "m68hc12")
        self.assertEqual(list(root.iter("reg")), [])
        self.assertEqual(iface.target_word_size(), 2)
        self.assertEqual(iface.target_endianness(), "big")

    def test_gdb_register_layout_matches_gdb(self):
        # GDB's built-in m68hc12 `g`-packet order and widths (gdb/m68hc11-tdep.c), as reported by
        # `maint print remote-registers`: x d y sp pc (16-bit), a b ccr page (8-bit).
        iface = _make_iface([])
        self.assertEqual([name for name, _ in iface._GDB_REGISTERS],
                         ["x", "d", "y", "sp", "pc", "a", "b", "ccr", "page"])
        self.assertEqual(iface.target_register_sizes(), [2, 2, 2, 2, 2, 1, 1, 1, 1])

    # Scripted BDM reads in the order target_get_registers() issues them: D, X, Y, SP, PC, CCR
    # (BDMCCR, an even BDM address so the high byte is valid), then PPAGE (0x0015, odd -> low
    # byte).
    _REG_RESPONSES = [
        bytes([0x01, 0x12, 0x34]), # D   = 0x1234
        bytes([0x01, 0xAA, 0xBB]), # X   = 0xAABB
        bytes([0x01, 0xCC, 0xDD]), # Y   = 0xCCDD
        bytes([0x01, 0x3F, 0xF0]), # SP  = 0x3FF0
        bytes([0x01, 0xC8, 0x5E]), # PC  = 0xC85E
        bytes([0x01, 0xD8, 0x00]), # CCR = 0xD8
        bytes([0x01, 0x00, 0x0E]), # PPAGE = 0x0E
    ]

    async def test_target_get_registers_order_and_derivation(self):
        iface = _make_iface(list(self._REG_RESPONSES))
        regs = await iface.target_get_registers()
        # [x, d, y, sp, pc, a, b, ccr, page]; A and B are the halves of D.
        self.assertEqual(regs,
            [0xAABB, 0x1234, 0xCCDD, 0x3FF0, 0xC85E, 0x12, 0x34, 0xD8, 0x0E])

    async def test_gdb_g_packet_mixed_widths(self):
        # End-to-end through the GDB-remote layer: the `g` reply must pack the 16-bit registers as
        # two bytes and the 8-bit registers (a, b, ccr, page) as one byte each -- 14 bytes total.
        iface = _make_iface(list(self._REG_RESPONSES))
        iface._GDBRemote__quirk_byteorder = False
        iface._GDBRemote__error_strings = None
        packet = await iface._gdb_process(b"g", None)
        self.assertEqual(packet, b"aabb1234ccdd3ff0c85e1234d80e")


class S12BankedGDBTestCase(unittest.IsolatedAsyncioTestCase):
    # With a banked (E_M68HC12_BANKS) executable GDB addresses page P offset O as
    # 0x1000000 + (P << 14) + O, i.e. 0x1000000 + the global address; below 0x10000 is local.
    def _wire(self, iface):
        calls = []
        async def read(address, length): calls.append(("local", address, length)); return b"L"
        async def read_global(address, length):
            calls.append(("global", address, length))
            return b"G"
        async def write(address, data): calls.append(("write", address, bytes(data)))
        iface.read, iface.read_global, iface.write = read, read_global, write
        return calls

    async def test_banked_read_goes_global(self):
        iface = _make_iface([])
        calls = self._wire(iface)
        self.assertEqual(await iface.target_read_memory(0x1025563, 4), b"G")
        self.assertEqual(await iface.target_read_memory(0xC85E, 2), b"L")
        self.assertEqual(calls, [("global", 0x25563, 4), ("local", 0xC85E, 2)])

    async def test_out_of_map_reads_are_errors(self):
        iface = _make_iface([])
        self._wire(iface)
        with self.assertRaises(GDBRemoteError):
            await iface.target_read_memory(0x103FFFE, 4)  # runs off the 256 KB global map
        with self.assertRaises(GDBRemoteError):
            await iface.target_read_memory(0xFFFE, 4)     # runs off the 64 KB local map

    async def test_banked_writes_only_reach_registers_and_ram(self):
        iface = _make_iface([])
        calls = self._wire(iface)
        await iface.target_write_memory(0x1003F00, b"\x12")  # RAM, global = local
        self.assertEqual(calls, [("write", 0x3F00, b"\x12")])
        for address in (0x1025563, 0x1001000):  # flash; unimplemented (local 0x1000 is D-flash)
            with self.assertRaises(GDBRemoteError):
                await iface.target_write_memory(address, b"\x00")

    async def test_banked_breakpoint_maps_to_global(self):
        iface = _make_iface([])
        await iface.target_set_instr_breakpt(0x1025563, 0)
        self.assertEqual(await iface._breakpoint_globals(), [0x25563, None, None])

    async def test_software_breakpoint_uses_a_comparator(self):
        iface = _make_iface([])
        await iface.target_set_software_breakpt(0x1025563, 0)
        self.assertEqual(iface._gdb_breakpts, [0x1025563, None, None])
        await iface.target_clear_software_breakpt(0x1025563, 0)
        self.assertEqual(iface._gdb_breakpts, [None, None, None])


class S12BankedELFTestCase(unittest.TestCase):
    def test_banked_elf_layout(self):
        import struct
        from .banked_elf import regions, build_elf, BANKED_BASE
        # A fake 128 KB part: each byte is its page number, so a window shows where it came from.
        memory = {address: address >> 14 for address in range(0x20000, 0x40000)}
        sections = regions(memory, 0x08, 0x0F)
        elf = build_elf(sections, [("idle_stop", 0x1025563)], 0xC85E)

        self.assertEqual(elf[:6], b"\x7fELF\x01\x02") # ELF32, big-endian
        (e_type, e_machine, _, e_entry, _, e_shoff, e_flags, _, _, _, e_shentsize, e_shnum,
         e_shstrndx) = struct.unpack_from(">HHIIIIIHHHHHH", elf, 16)
        self.assertEqual((e_type, e_machine, e_entry), (2, 53, 0xC85E))
        self.assertEqual(e_flags, 0x24) # E_M68HC12_BANKS | EF_M68HCS12_MACH

        def section(index):
            return struct.unpack_from(">IIIIIIIIII", elf, e_shoff + index * e_shentsize)
        names = section(e_shstrndx)
        def name(header):
            start = names[4] + header[0]
            return elf[start:elf.index(b"\0", start)].decode()
        found = {name(section(i)): section(i) for i in range(1, e_shnum)}

        # Unpaged windows: local 0x4000 is page 0x0D, local 0xC000 is page 0x0F.
        for window, address, page in (("flash_4000", 0x4000, 0x0D), ("flash_c000", 0xC000, 0x0F)):
            header = found["." + window]
            self.assertEqual(header[3], address)
            self.assertEqual(elf[header[4]], page)
        # Every page sits at the banked base plus its global address.
        for page in range(0x08, 0x10):
            header = found[f".ppage_{page:02x}"]
            self.assertEqual((header[3], header[5]), (BANKED_BASE + (page << 14), 0x4000))
            self.assertEqual(elf[header[4]], page)
        # The symbol lands in the page-09 section.
        symtab = found[".symtab"]
        _, value, _, _, _, shndx = struct.unpack_from(">IIIBBH", elf, symtab[4] + 16) # skip null
        self.assertEqual(value, 0x1025563)
        self.assertEqual(name(section(shndx)), ".ppage_09")


class S12NoAckSetupTestCase(unittest.IsolatedAsyncioTestCase):
    # Without the handshake an unanswered status read is 0xFF, which looks halted, so the operations
    # that wait for a halt refuse --no-ack before touching the target.

    def _applet(self):
        applet = object.__new__(DebugS12Applet)
        applet.s12_iface = None # any use of the interface would fail the test
        return applet

    async def test_refused_with_skip_stop(self):
        args = argparse.Namespace(no_ack=True, skip_stop=[0x25563], reset_into_bdm=True,
                                  operation="run")
        with self.assertRaisesRegex(S12Error, "--skip-stop"):
            await self._applet().setup(args)

    async def test_refused_with_waiting_operations(self):
        for operation in ("gdb", "trace"):
            with self.subTest(operation=operation):
                args = argparse.Namespace(no_ack=True, skip_stop=[], reset_into_bdm=False,
                                          operation=operation)
                with self.assertRaisesRegex(S12Error, f"`{operation}`"):
                    await self._applet().setup(args)

    async def test_allowed_elsewhere(self):
        calls = []
        class Iface:
            def set_stop_sites(self, sites): calls.append(("stop_sites", sites))
            async def sync(self): calls.append("sync")
            async def ack_disable(self): calls.append("ack_disable")
        applet = object.__new__(DebugS12Applet)
        applet.s12_iface = Iface()
        # A script or repl session has no `operation` at all.
        args = argparse.Namespace(no_ack=True, skip_stop=[], reset_into_bdm=False)
        await applet.setup(args)
        self.assertEqual(calls, [("stop_sites", []), "sync", "ack_disable"])


class S12RunUntilHaltTestCase(unittest.IsolatedAsyncioTestCase):
    async def test_timeout_spans_stop_sites(self):
        # A firmware idle loop re-enters STOP every few milliseconds; the timeout must still run
        # out rather than restart at each stepped-over STOP.
        iface = _make_iface([])
        async def resume(): pass
        async def wait_halted(timeout=None, *, rearm=False):
            # Like the real poll: yields, and reports no halt once the time left is used up.
            await asyncio.sleep(0.001)
            return timeout is None or timeout > 0
        async def skip(): return True # always halted on a STOP site
        iface.resume, iface.wait_halted, iface._skip_stop_at_pc = resume, wait_halted, skip
        self.assertFalse(await asyncio.wait_for(iface.run_until_halt(timeout=0.05), 2.0))
