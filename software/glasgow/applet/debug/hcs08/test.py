import asyncio
import logging as py_logging

from amaranth import *
from amaranth.lib import io
from amaranth.sim import Simulator

from glasgow.gateware.ports import PortGroup
from glasgow.gateware.bdm import (Command as _Command, BackgroundDebugComponent,
                                  _BIT_CYCLES, _RX_SAMPLE, _TX_ONE_RELEASE, _TX_ZERO_HOLD,
                                  _ACK_GUARD)
from glasgow.applet import (GlasgowAppletV2TestCase, synthesis_test, applet_v2_hardware_test)

from . import (DebugHCS08Applet, DebugHCS08Interface, HCS08Error, BDCStatus,
               _BDC, _SYNC_RESPONSE, _DVF_RETRIES,
               parse_srecord, coalesce,
               FCMD_addr, FCMD_MASS_ERASE, FCMD_BLANK_CHECK, FCMD_BURST_PROGRAM,
               LLVMDisassembler, fixup_branch_target)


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


DIVISOR = 4 # sys clock cycles per simulated target BDC clock cycle

# Recorded against an MC9S08AW60 with BKGD on A0 and RESET on A1, Glasgow supplying 3.3 V.
HW_ARGS = "-V A=3.3 --bkgd A0 --reset A1"

# A scratch program executed from RAM, so the run-control tests do not depend on whatever firmware
# happens to be resident:
#   0400  A6 5A     LDA  #$5A
#   0402  AB 03     ADD  #$03        -> A = 0x5D
#   0404  C7 04 20  STA  $0420       -> observable side effect
#   0407  20 FE     BRA  *           -> spin
CODE_ADDR = 0x0400
CODE      = bytes([0xA6, 0x5A, 0xAB, 0x03, 0xC7, 0x04, 0x20, 0x20, 0xFE])
SPIN_ADDR = 0x0407
STA_ADDR  = 0x0404
RESULT_ADDR = 0x0420
SOPT_addr = 0x1802


async def _halt_and_load(iface):
    """Halt the target, defuse the watchdog, and load the scratch program into RAM."""
    # `setup` does not run in replay mode, so the bit timing has to be established here, inside
    # the recorded region, rather than relied upon from the applet's own setup.
    await iface.reset_into_bdm()
    await iface.ack_disable()
    # SOPT resets with the COP watchdog enabled, which would reset the part part-way through a GO.
    # COPE is write-once per reset so this only lands before the firmware runs, and bit 1 (BKGDPE)
    # must stay set or the BKGD pin stops responding altogether.
    await iface.write_byte(SOPT_addr, 0x02)
    await iface.write(CODE_ADDR, CODE)
    await iface.write_byte(RESULT_ADDR, 0x00)


class _Harness(Elaboratable):
    """The BDC component wired to a pseudo-open-drain BKGD net with a target model attached."""

    def __init__(self):
        self.bkgd = io.SimulationPort("io", 1)
        self.target_low = Signal() # when high, the modelled target pulls BKGD low
        # A short sys clock period keeps the SYNC request (fixed at 1 ms) cheap to simulate.
        self.dut = BackgroundDebugComponent(
            PortGroup(bkgd=self.bkgd, reset=None), sys_clk_period=1e-5)

    def elaborate(self, platform):
        m = Module()
        m.submodules.dut = self.dut
        # Both ends are open-drain with a pullup: the net is low if either side pulls it low.
        host_low = self.bkgd.oe[0] & ~self.bkgd.o[0]
        m.d.comb += self.bkgd.i.eq(~(host_low | self.target_low))
        return m


async def _send(ctx, dut, data):
    ctx.set(dut.i_stream.valid, 1)
    for byte in data:
        ctx.set(dut.i_stream.payload, byte)
        while not ctx.get(dut.i_stream.ready):
            await ctx.tick()
        await ctx.tick() # complete the transfer
    ctx.set(dut.i_stream.valid, 0)


async def _recv(ctx, dut, count):
    result = []
    ctx.set(dut.o_stream.ready, 1)
    for _ in range(count):
        while not ctx.get(dut.o_stream.valid):
            await ctx.tick()
        # Sample the payload while it is still being offered; ticking first would read back
        # whatever the component drives in the state it moves to once the transfer completes.
        result.append(ctx.get(dut.o_stream.payload))
        await ctx.tick()
    ctx.set(dut.o_stream.ready, 0)
    return result


# Once `_send` returns, the component has just entered the state that executes the command, so
# the next simulated cycle is cycle 0 of that command. Host-side bit timing is fully determined
# by the divisor from there on, so the testbenches below count cycles rather than chase edges:
# a receiving target has no edges of its own to synchronise against anyway.


class DebugHCS08AppletTestCase(GlasgowAppletV2TestCase, applet=DebugHCS08Applet):
    @synthesis_test
    def test_build(self):
        self.assertBuilds()

    def _simulate(self, testbench):
        harness = _Harness()
        sim = Simulator(harness)
        sim.add_clock(1e-5)

        async def wrapper(ctx):
            await testbench(ctx, harness)

        sim.add_testbench(wrapper)
        sim.run()

    def test_transmit_bit_timing(self):
        """The target must see each transmitted bit at its sampling point, 10 cycles in."""
        trace = []

        async def testbench(ctx, harness):
            dut = harness.dut
            await _send(ctx, dut, [_Command.SetDivisor.value, DIVISOR, 0x00,
                                   _Command.Transmit.value, 0xA5])
            for _ in range(8 * _BIT_CYCLES * DIVISOR):
                trace.append(ctx.get(harness.bkgd.i))
                await ctx.tick()

        self._simulate(testbench)

        bits, low_cycles = [], []
        for index in range(8):
            start = index * _BIT_CYCLES * DIVISOR
            # What the target sees when it samples, about 10 BDC cycles into the bit time.
            bits.append(trace[start + _RX_SAMPLE * DIVISOR])
            # How long the host held the net low, in whole BDC cycles.
            held = [trace[start + cycle * DIVISOR] for cycle in range(_BIT_CYCLES)]
            low_cycles.append(held.index(1) if 1 in held else _BIT_CYCLES)

        self.assertEqual(bits, [1, 0, 1, 0, 0, 1, 0, 1]) # 0xA5, MSB first
        # A one is a short low pulse and a zero a long one, both straddling cycle 10.
        self.assertEqual(low_cycles, [_TX_ONE_RELEASE if bit else _TX_ZERO_HOLD for bit in bits])

    def test_receive_bit_timing(self):
        """A target driving per HCS08RMV1 Figure 7-3/7-4 must be received correctly."""
        received = []

        async def testbench(ctx, harness):
            dut = harness.dut
            await _send(ctx, dut, [_Command.SetDivisor.value, DIVISOR, 0x00,
                                   _Command.Receive.value])

            async def drive_bit(bit):
                if bit:
                    # Logic 1: the target drives only a brief speedup pulse at cycle 7, which on
                    # a pulled-up net is indistinguishable from leaving it released.
                    for _ in range(_BIT_CYCLES * DIVISOR):
                        await ctx.tick()
                else:
                    # Logic 0: the target holds the net low for 13 cycles, then releases.
                    ctx.set(harness.target_low, 1)
                    for _ in range(13 * DIVISOR):
                        await ctx.tick()
                    ctx.set(harness.target_low, 0)
                    for _ in range(3 * DIVISOR):
                        await ctx.tick()

            for bit in [0, 1, 0, 1, 1, 0, 1, 0]: # 0x5A, MSB first
                await drive_bit(bit)
            received.extend(await _recv(ctx, dut, 1))

        self._simulate(testbench)
        self.assertEqual(received, [0x5A])

    def test_sync_measurement(self):
        """SYNC must measure the length of the target's 128-cycle response pulse."""
        measured = []

        async def testbench(ctx, harness):
            dut = harness.dut
            await _send(ctx, dut, [_Command.Sync.value])
            # Wait out the host's own low pulse and its speedup pulse, then let the net settle.
            while not ctx.get(harness.bkgd.i):
                await ctx.tick()
            # The target waits for BKGD to return high and delays 16 cycles before answering.
            for _ in range(_BIT_CYCLES * DIVISOR):
                await ctx.tick()
            # Respond with a 128 BDC-cycle low pulse.
            ctx.set(harness.target_low, 1)
            for _ in range(_SYNC_RESPONSE * DIVISOR):
                await ctx.tick()
            ctx.set(harness.target_low, 0)
            low, high = await _recv(ctx, dut, 2)
            measured.append(low | (high << 8))

        self._simulate(testbench)
        count, = measured
        # The measurement is bounded by the input synchroniser latency at either end.
        self.assertAlmostEqual(count, _SYNC_RESPONSE * DIVISOR, delta=4)
        self.assertEqual(max(1, round(count / _SYNC_RESPONSE)), DIVISOR)

    def test_sync_no_target(self):
        """SYNC must report 0 rather than hang when nothing answers."""
        measured = []

        async def testbench(ctx, harness):
            dut = harness.dut
            await _send(ctx, dut, [_Command.Sync.value])
            low, high = await _recv(ctx, dut, 2)
            measured.append(low | (high << 8))

        self._simulate(testbench)
        self.assertEqual(measured, [0])

    # AwaitAck is a feature of the shared component (used by the S12 applet, not HCS08); it is
    # exercised here because this is where the component's simulation harness lives.

    def test_await_ack_ignores_transmit_residual_low(self):
        """AwaitAck must wait out the command's residual low before timing the ACK pulse.

        A command often ends in a logic 0, which the host holds low on BKGD as AwaitAck begins;
        the target drives its real ACK pulse only after the line has returned high. The gateware
        must not mistake the residual low for the ACK, or it reports success before the target
        has executed the command.
        """
        seen = []

        async def testbench(ctx, harness):
            dut = harness.dut
            # Residual low from the final (logic 0) command bit is already present, and has been
            # for the whole command transmit, as AwaitAck starts: settle it through the input
            # synchronizer before issuing the command.
            ctx.set(harness.target_low, 1)
            for _ in range(2 * DIVISOR):
                await ctx.tick()
            await _send(ctx, dut, [_Command.AwaitAck.value])
            for _ in range(8 * DIVISOR):
                await ctx.tick()
            # The line settles high; only now may a real ACK be recognized.
            ctx.set(harness.target_low, 0)
            for _ in range(8 * DIVISOR):
                await ctx.tick()
            # The target drives the ACK: a low pulse, then release back high.
            ctx.set(harness.target_low, 1)
            for _ in range(16 * DIVISOR):
                await ctx.tick()
            ctx.set(harness.target_low, 0)
            seen.extend(await _recv(ctx, dut, 1))

        self._simulate(testbench)
        self.assertEqual(seen, [1])

    def test_await_ack_guards_the_speedup_pulse(self):
        """AwaitAck must not report the ACK until the target's speedup pulse is over.

        A receive queued behind the AwaitAck starts its first bit time as soon as the result is
        out. If that edge lands on the target's post-ACK speedup pulse the target misses it and the
        received word arrives one bit late, so the result is held for a guard after the pulse.
        """
        delay = []

        async def testbench(ctx, harness):
            dut = harness.dut
            await _send(ctx, dut, [_Command.SetDivisor.value, DIVISOR, 0x00,
                                   _Command.AwaitAck.value])
            for _ in range(8 * DIVISOR):
                await ctx.tick()
            ctx.set(harness.target_low, 1)
            for _ in range(16 * DIVISOR):
                await ctx.tick()
            ctx.set(harness.target_low, 0)
            cycles = 0
            while not ctx.get(dut.o_stream.valid):
                await ctx.tick()
                cycles += 1
            delay.append(cycles)
            await _recv(ctx, dut, 1)

        self._simulate(testbench)
        cycles, = delay
        self.assertGreaterEqual(cycles, _ACK_GUARD * DIVISOR)
        self.assertLess(cycles, (_ACK_GUARD + 2) * DIVISOR)

    def test_await_ack_times_out_without_pulse(self):
        """AwaitAck reports 0 when no ACK pulse follows, even after an initial residual low.

        This is the regression guard for the false positive: the old code saw the residual low
        and reported an ACK that never happened.
        """
        seen = []

        async def testbench(ctx, harness):
            dut = harness.dut
            ctx.set(harness.target_low, 1)
            for _ in range(2 * DIVISOR):
                await ctx.tick()
            await _send(ctx, dut, [_Command.AwaitAck.value])
            for _ in range(8 * DIVISOR):
                await ctx.tick()
            # Line settles high and stays high: the target never drives an ACK.
            ctx.set(harness.target_low, 0)
            seen.extend(await _recv(ctx, dut, 1))

        self._simulate(testbench)
        self.assertEqual(seen, [0])

    def test_flash_divider(self):
        """FCDIV must be chosen so the FLASH clock lands within 150..200 kHz."""
        for bus_frequency in (1e6, 2e6, 4e6, 8e6, 10e6, 20e6):
            prdiv8, div = DebugHCS08Interface._flash_divider(bus_frequency)
            fclk = bus_frequency / ((8 if prdiv8 else 1) * (div + 1))
            self.assertTrue(150e3 <= fclk <= 200e3,
                            f"bus={bus_frequency} gives fclk={fclk}")
        # Table 4-7 of MC9S08AW60 gives these exact settings.
        self.assertEqual(DebugHCS08Interface._flash_divider(10e6), (False, 49))
        self.assertEqual(DebugHCS08Interface._flash_divider(8e6), (False, 39))
        self.assertEqual(DebugHCS08Interface._flash_divider(4e6), (False, 19))
        # Beyond bus/(8*64) the slowest available divider still overshoots 200 kHz.
        with self.assertRaises(HCS08Error):
            DebugHCS08Interface._flash_divider(200e6)

    def test_parse_srecord(self):
        # S1 record: length 0x07, address 0x1860, data 01 02 03 04, checksum.
        memory = parse_srecord("S10718600102030476\nS9030000FC\n")
        self.assertEqual(memory, {0x1860: 1, 0x1861: 2, 0x1862: 3, 0x1863: 4})

    def test_parse_srecord_rejects_bad_checksum(self):
        with self.assertRaises(HCS08Error):
            parse_srecord("S10718600102030477\n")

    def test_parse_srecord_rejects_empty(self):
        with self.assertRaises(HCS08Error):
            parse_srecord("S9030000FC\n")

    # === Hardware tests (recorded against an MC9S08AW60) ===

    @applet_v2_hardware_test(mocks=["hcs08_iface._pipe"], args=HW_ARGS)
    async def test_cpu_registers(self, applet: DebugHCS08Applet):
        iface = applet.hcs08_iface
        await iface.reset_into_bdm()
        await iface.ack_disable()

        # Resetting into active background mode enables BDM and clocks the BDC from the bus.
        status = await iface.read_status()
        assert status.bdmact and status.enbdm and status.clksw, status

        await iface.write_a(0x3C)
        await iface.write_hx(0x1234)
        await iface.write_sp(0x085F)
        await iface.write_pc(0x1881)
        await iface.write_ccr(0x08)

        assert await iface.read_a() == 0x3C
        assert await iface.read_hx() == 0x1234
        assert await iface.read_sp() == 0x085F
        assert await iface.read_pc() == 0x1881
        # CCR bits 6 and 5 are permanently 1 (MC9S08AW60 §7.2.5), so 0x08 reads back as 0x68.
        assert await iface.read_ccr() == 0x68

    @applet_v2_hardware_test(mocks=["hcs08_iface._pipe"], args=HW_ARGS)
    async def test_single_step(self, applet: DebugHCS08Applet):
        iface = applet.hcs08_iface
        await _halt_and_load(iface)
        assert await iface.read(CODE_ADDR, len(CODE)) == CODE

        await iface.write_pc(CODE_ADDR)
        await iface.write_a(0x00)

        await iface.trace1() # LDA #$5A
        assert await iface.read_pc() == 0x0402
        assert await iface.read_a() == 0x5A

        await iface.trace1() # ADD #$03
        assert await iface.read_pc() == STA_ADDR
        assert await iface.read_a() == 0x5D

        # The store must not have happened yet: this is what distinguishes stepping from running.
        assert await iface.read_byte(RESULT_ADDR) == 0x00
        await iface.trace1() # STA $0420
        assert await iface.read_pc() == SPIN_ADDR
        assert await iface.read_byte(RESULT_ADDR) == 0x5D

    @applet_v2_hardware_test(mocks=["hcs08_iface._pipe"], args=HW_ARGS)
    async def test_step_wrapper(self, applet: DebugHCS08Applet):
        """`step` traces one instruction and reports the state it lands in, on real silicon."""
        iface = applet.hcs08_iface
        await _halt_and_load(iface)
        await iface.write_pc(CODE_ADDR)
        await iface.write_a(0x00)

        registers = await iface.step() # LDA #$5A
        assert registers["PC"] == 0x0402 and registers["A"] == 0x5A, registers

        registers = await iface.step() # ADD #$03
        assert registers["PC"] == STA_ADDR and registers["A"] == 0x5D, registers

        # The store must not have happened yet: this is what distinguishes stepping from running.
        assert await iface.read_byte(RESULT_ADDR) == 0x00
        registers = await iface.step() # STA $0420
        assert registers["PC"] == SPIN_ADDR, registers
        assert await iface.read_byte(RESULT_ADDR) == 0x5D

        # BRA * branches to itself, so stepping the spin loop leaves the PC where it was.
        registers = await iface.step()
        assert registers["PC"] == SPIN_ADDR, registers

    @applet_v2_hardware_test(mocks=["hcs08_iface._pipe"], args=HW_ARGS)
    async def test_go_and_background(self, applet: DebugHCS08Applet):
        iface = applet.hcs08_iface
        await _halt_and_load(iface)
        await iface.write_pc(CODE_ADDR)
        await iface.write_a(0x00)

        assert (await iface.read_status()).bdmact
        await iface.go()
        assert not (await iface.read_status()).bdmact

        await iface.background()
        assert (await iface.read_status()).bdmact
        # The program runs to its spin loop and leaves its side effect behind.
        assert await iface.read_pc() == SPIN_ADDR
        assert await iface.read_byte(RESULT_ADDR) == 0x5D

    @applet_v2_hardware_test(mocks=["hcs08_iface._pipe"], args=HW_ARGS)
    async def test_hardware_breakpoint(self, applet: DebugHCS08Applet):
        iface = applet.hcs08_iface
        await _halt_and_load(iface)

        await iface.write_bkpt(STA_ADDR)
        assert await iface.read_bkpt() == STA_ADDR
        # FTS clear selects tag mode, which enters background mode *before* executing the opcode
        # at the match address rather than at the next instruction boundary.
        await iface.write_control(BDCStatus.ENBDM | BDCStatus.BKPTEN | BDCStatus.CLKSW)
        assert (await iface.read_status()) & BDCStatus.BKPTEN

        await iface.write_pc(CODE_ADDR)
        await iface.write_a(0x00)
        await iface.go()
        for _ in range(100): # bounded so a fixture recorded elsewhere fails rather than hangs
            if (await iface.read_status()).bdmact:
                break
        else:
            raise AssertionError("breakpoint did not halt the CPU")

        assert await iface.read_pc() == STA_ADDR
        assert await iface.read_a() == 0x5D # the two instructions before the breakpoint ran
        assert await iface.read_byte(RESULT_ADDR) == 0x00 # the tagged store did not

        await iface.write_control(BDCStatus.ENBDM | BDCStatus.CLKSW)

    # === DVF recovery ===
    #
    # DVF only arises when the BDC's bus-cycle steal loses a race with a running target CPU, which
    # cannot be provoked on demand, so the recovery is exercised against a scripted pipe instead.

    def _stub_interface(self, responses):
        """An interface wired to a fake pipe replaying `responses`, recording what was sent."""
        iface = object.__new__(DebugHCS08Interface)
        iface._logger = py_logging.getLogger(__name__)
        iface._level = py_logging.DEBUG
        iface._divisor = 6
        iface._pipe = _StubPipe(responses)
        return iface

    def test_dvf_read_is_reissued(self):
        """A read reporting DVF is retried until it succeeds, and returns the retried data."""
        iface = self._stub_interface([
            bytes([BDCStatus.DVF, 0x00]),   # first attempt: access did not happen
            bytes([BDCStatus.DVF, 0x00]),   # second attempt: still lost the race
            bytes([0x00, 0xA5]),            # third attempt: succeeded
        ])
        value = asyncio.run(iface.read(0x1234, 1))
        self.assertEqual(value, b"\xa5")
        # Every attempt must re-send the original address, since READ_LAST cannot be used here.
        self.assertEqual(len(iface._pipe.sent), 3)
        for request in iface._pipe.sent:
            self.assertEqual(request[1], _BDC.READ_BYTE_WS)
            self.assertEqual(request[3], 0x12)
            self.assertEqual(request[5], 0x34)

    def test_dvf_write_is_not_reissued(self):
        """A write reporting DVF is waited out with READ_STATUS, never repeated.

        Reissuing would program a FLASH byte twice, which is forbidden without an erase.
        """
        iface = self._stub_interface([
            bytes([BDCStatus.DVF]),  # the write itself: latched, but not yet complete
            bytes([BDCStatus.DVF]),  # READ_STATUS: still outstanding
            bytes([0x00]),           # READ_STATUS: latched write has completed
        ])
        asyncio.run(iface.write(0x1234, b"\xa5"))
        opcodes = [request[1] for request in iface._pipe.sent]
        self.assertEqual(opcodes, [_BDC.WRITE_BYTE_WS, _BDC.READ_STATUS, _BDC.READ_STATUS])
        self.assertEqual(sum(1 for op in opcodes if op == _BDC.WRITE_BYTE_WS), 1)

    def test_dvf_read_gives_up(self):
        """Persistent DVF raises rather than looping forever."""
        iface = self._stub_interface([bytes([BDCStatus.DVF, 0x00])] * (_DVF_RETRIES + 1))
        with self.assertRaisesRegex(HCS08Error, "DVF"):
            asyncio.run(iface.read(0x1234, 1))

    def test_batch_retries_only_failed_accesses(self):
        """Only the accesses that reported DVF are reissued, not the whole batch."""
        first = bytes([0x00, 0x11]) + bytes([BDCStatus.DVF, 0x00]) + bytes([0x00, 0x33])
        iface = self._stub_interface([first, bytes([0x00, 0x22])])
        self.assertEqual(asyncio.run(iface.read(0x2000, 3)), b"\x11\x22\x33")
        # The retry carries exactly one command, for the middle address only: a Transmit-prefixed
        # opcode and two address bytes (6 bytes), a Delay with its u16 cycle count (3 bytes), then
        # two Receive opcodes (2 bytes).
        retry = iface._pipe.sent[1]
        self.assertEqual(len(retry), 11)
        self.assertEqual((retry[1], retry[3], retry[5]), (_BDC.READ_BYTE_WS, 0x20, 0x01))

    # === Single stepping ===
    #
    # `trace1` is covered against real silicon by `test_single_step`; what is scripted here is the
    # bookkeeping `step` wraps around it, including the failure paths that hardware will not
    # produce on demand.

    _ACTIVE = BDCStatus.ENBDM | BDCStatus.BDMACT

    def test_step_reports_registers(self):
        """A step checks for active background mode, traces one instruction, then reads out."""
        iface = self._stub_interface([
            bytes([self._ACTIVE]),  # the target is halted, so stepping is permitted
            b"",                    # TRACE1 returns nothing of its own
            bytes([self._ACTIVE]),  # the instruction retired back into background mode
            b"\x04\x02",            # PC
            b"\x08\x5f",            # SP
            b"\x12\x34",            # H:X
            b"\x5a",                # A
            b"\x68",                # CCR
        ])
        registers = asyncio.run(iface.step())
        self.assertEqual(registers, {
            "PC": 0x0402, "SP": 0x085F, "H:X": 0x1234, "A": 0x5A, "CCR": 0x68,
        })
        self.assertEqual([request[1] for request in iface._pipe.sent], [
            _BDC.READ_STATUS, _BDC.TRACE1, _BDC.READ_STATUS,
            _BDC.READ_PC, _BDC.READ_SP, _BDC.READ_HX, _BDC.READ_A, _BDC.READ_CCR,
        ])

    def test_step_requires_active_background_mode(self):
        """A running target is refused rather than stepped, since TRACE1 would be ignored."""
        iface = self._stub_interface([bytes([BDCStatus.ENBDM])])
        with self.assertRaisesRegex(HCS08Error, "not in active background mode"):
            asyncio.run(iface.step())
        # The refusal happens before TRACE1 is sent, not after.
        self.assertEqual([request[1] for request in iface._pipe.sent], [_BDC.READ_STATUS])

    def test_step_detects_wait_or_stop(self):
        """Stepping a WAIT or STOP puts the CPU beyond the BDC's reach, and says so."""
        iface = self._stub_interface([
            bytes([self._ACTIVE]),
            b"",
            bytes([BDCStatus.ENBDM | BDCStatus.WS]), # WS: the CPU is in wait or stop mode
        ])
        with self.assertRaisesRegex(HCS08Error, "wait or stop mode"):
            asyncio.run(iface.step())

    def test_step_detects_lost_background_mode(self):
        """If the target is running after a step, no registers are read back from it."""
        iface = self._stub_interface([
            bytes([self._ACTIVE]),
            b"",
            bytes([BDCStatus.ENBDM]), # neither halted nor in wait/stop: it simply ran away
        ])
        with self.assertRaisesRegex(HCS08Error, "did not return to active background mode"):
            asyncio.run(iface.step())
        self.assertEqual(len(iface._pipe.sent), 3)

    # === Disassembly ===
    #
    # `llvm-mc` needs an out-of-tree HCS08 backend, so it cannot be a test dependency. What is
    # tested here is the part that is ours: rebasing the branch target llvm-mc resolves against
    # address 0. The sample output strings below were produced by a real `llvm-mc -triple=hcs08
    # --disassemble` run over the corresponding encodings.

    def test_fixup_leaves_absolute_operands_alone(self):
        """Immediate, direct and extended operands mean the same wherever the instruction is."""
        for text, expected in (
            ("lda\t#$5a",    "lda #$5a"),
            ("sta\t$0420",   "sta $0420"),
            ("bset\t3,$50",  "bset 3,$50"),
            ("nop",          "nop"),
        ):
            self.assertEqual(fixup_branch_target(text, 0x0407), expected)

    def test_fixup_ignores_non_relative_b_mnemonics(self):
        """`bit`, `bset` and `bclr` start with a b but are not relative-mode instructions."""
        self.assertEqual(fixup_branch_target("bit\t#$0004", 0x0400), "bit #$0004")
        self.assertEqual(fixup_branch_target("bclr\t0,$04", 0x0400), "bclr 0,$04")

    def test_fixup_rebases_branch_target(self):
        """A branch target is the printed one plus the address the instruction was fetched at."""
        # BRA * (20 FE) at 0x0407 branches to itself; llvm-mc resolves it against address 0.
        self.assertEqual(fixup_branch_target("bra\t$0000", 0x0407), "bra $0407")
        # 20 02, a two-byte forward branch: 0x0400 + 2 + 2.
        self.assertEqual(fixup_branch_target("bra\t$0004", 0x0400), "bra $0404")

    def test_fixup_wraps_backward_branch(self):
        """A backward branch decodes as a negative displacement and must wrap within 64K."""
        # 20 F0 at 0x0407: 0x0407 + 2 - 16 = 0x03F9, which is 0xFFF2 + 0x0407 truncated to 16 bits.
        self.assertEqual(fixup_branch_target("bra\t$fff2", 0x0407), "bra $03f9")
        # A forward branch near the top of memory wraps the other way.
        self.assertEqual(fixup_branch_target("bra\t$0004", 0xFFFE), "bra $0002")

    def test_fixup_rebases_only_the_last_operand(self):
        """The displacement is the last operand; the direct address before it must not move."""
        self.assertEqual(
            fixup_branch_target("brset\t0,$50,$0004", 0x0400), "brset 0,$50,$0404")
        self.assertEqual(
            fixup_branch_target("dbnz\t$50,$0004", 0x0400), "dbnz $50,$0404")
        # An indexed form whose only hexadecimal operand is the target.
        self.assertEqual(fixup_branch_target("cbeq\t,x+,$0004", 0x0400), "cbeq ,x+,$0404")

    def test_disassembler_reports_a_missing_tool(self):
        """A missing llvm-mc is a clear error, not a traceback."""
        with self.assertRaisesRegex(HCS08Error, "not found"):
            LLVMDisassembler("llvm-mc-that-does-not-exist").check()

    # === FLASH security ===

    # FSTAT with the command buffer empty and the last command complete.
    _IDLE = 0xC0

    def _blank_check_responses(self, fstat_final):
        """Scripted replies for one `flash_blank_check`, ending with `fstat_final`."""
        return [
            bytes([0x00, self._IDLE]),   # _flash_clear_errors: no error flags set
            bytes([0x00, self._IDLE]),   # _flash_ready: FCBEF set
            bytes([0x00, 0x00, 0x00]),   # the three latching writes, batched
            bytes([0x00, fstat_final]),  # _flash_wait: FCCF set
            bytes([0x00, fstat_final]),  # the FBLANK sample
        ]

    def test_flash_blank_check_erased(self):
        iface = self._stub_interface(self._blank_check_responses(self._IDLE | 0x04))
        self.assertTrue(asyncio.run(iface.flash_blank_check()))
        # The blank check command code must be the one the BDC accepts while secured.
        launch = iface._pipe.sent[2]
        self.assertIn(0x05, launch)

    def test_flash_blank_check_not_erased(self):
        iface = self._stub_interface(self._blank_check_responses(self._IDLE))
        self.assertFalse(asyncio.run(iface.flash_blank_check()))

    def _mass_erase_responses(self):
        return [
            bytes([0x00]),               # flash_unprotect, called again by flash_mass_erase
            bytes([0x00, self._IDLE]),   # _flash_clear_errors
            bytes([0x00, self._IDLE]),   # _flash_ready
            bytes([0x00, 0x00, 0x00]),   # the three latching writes, batched
            bytes([0x00, self._IDLE]),   # _flash_wait
        ]

    def test_unsecure_refuses_when_not_blank(self):
        """If the array does not verify blank, security has not been disengaged."""
        iface = self._stub_interface([
            bytes([0x00, 0x80]),                        # flash_init: FCDIV already loaded (DIVLD)
            bytes([0x00]),                              # flash_unprotect
            *self._mass_erase_responses(),
            *self._blank_check_responses(self._IDLE),   # FBLANK clear: not erased
        ])
        with self.assertRaisesRegex(HCS08Error, "not blank"):
            asyncio.run(iface.unsecure())
        # NVOPT must not have been touched: while the part is still secured the BDC accepts only
        # blank check and mass erase, so launching a burst program would merely set FACCERR.
        traffic = b"".join(iface._pipe.sent)
        self.assertIn(self._write_of(FCMD_addr, FCMD_MASS_ERASE), traffic)
        self.assertIn(self._write_of(FCMD_addr, FCMD_BLANK_CHECK), traffic)
        self.assertNotIn(self._write_of(FCMD_addr, FCMD_BURST_PROGRAM), traffic)

    @staticmethod
    def _write_of(address, value):
        """The gateware opcodes for one WRITE_BYTE_WS of `value` to `address`."""
        return bytes([_Command.Transmit.value, _BDC.WRITE_BYTE_WS,
                      _Command.Transmit.value, (address >> 8) & 0xFF,
                      _Command.Transmit.value, address & 0xFF,
                      _Command.Transmit.value, value])

    def test_nvopt_constant_selects_unsecured_state(self):
        """The NVOPT written by `unsecure` must decode to SEC01:SEC00 = 1:0."""
        from . import NVOPT_UNSECURED, SEC_MASK, SEC_UNSECURED
        self.assertEqual(NVOPT_UNSECURED & SEC_MASK, SEC_UNSECURED)
        # Programming can only clear bits, so it has to be reachable from the erased state.
        self.assertEqual(NVOPT_UNSECURED & 0xFF, NVOPT_UNSECURED)
        self.assertEqual(NVOPT_UNSECURED | 0xFF, 0xFF)

    def test_coalesce(self):
        self.assertEqual(
            coalesce({0x10: 0xAA, 0x11: 0xBB, 0x20: 0xCC}),
            [(0x10, b"\xaa\xbb"), (0x20, b"\xcc")])
