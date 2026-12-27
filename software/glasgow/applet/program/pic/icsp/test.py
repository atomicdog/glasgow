import struct
import tempfile
import types

from amaranth import *

from glasgow.support import logging
from glasgow.applet import GlasgowAppletV2TestCase, synthesis_test, applet_v2_simulation_test

from . import (ProgramPICICSPApplet, PIC24EInterface, PIC24EDevice, ICSPError, ICSPCommands,
               _Opcode)


DEVID     = 0x1D24 # dsPIC33EP64MC504
DEVREV    = 0x4002
FLASH_END = 0x00B000


class _TargetCPU:
    """The CPU as seen through ICSP. Instructions are decoded, not looked up by their opcode."""

    def __init__(self, memory, *, default=0):
        self.memory  = memory # {address: 24-bit word}
        self.default = default
        self.reset()

    def reset(self):
        self.w       = bytearray(32) # W0..W15 are memory mapped at address 0
        self.tblpag  = 0
        self.visi    = 0
        self.history = []
        self.need_nop = False
        self.goto_ext = False

    def get_w(self, reg):
        return int.from_bytes(self.w[reg * 2:reg * 2 + 2], "little")

    def set_w(self, reg, value):
        self.w[reg * 2:reg * 2 + 2] = (value & 0xffff).to_bytes(2, "little")

    def _effective(self, reg, mode, size):
        match mode:
            case 0b001: # [Wn]
                return self.get_w(reg)
            case 0b011: # [Wn++]
                address = self.get_w(reg)
                self.set_w(reg, address + size)
                return address
            case 0b101: # [++Wn]
                self.set_w(reg, self.get_w(reg) + size)
                return self.get_w(reg)
        raise AssertionError(f"unexpected addressing mode {mode:03b}")

    def six(self, opcode):
        self.history.append(opcode)
        if self.goto_ext:
            assert opcode == 0, "bad second word of GOTO"
            self.goto_ext = False
            return
        if self.need_nop:
            assert opcode == 0, "table read not followed by a NOP"
            self.need_nop = False
        if opcode == 0x000000: # NOP
            pass
        elif opcode >> 16 == 0x04: # GOTO
            assert opcode & 0xffff == 0x0200
            self.goto_ext = True
        elif opcode >> 20 == 0x2: # MOV #lit16, Wnd
            self.set_w(opcode & 0xf, (opcode >> 4) & 0xffff)
        elif opcode >> 19 == 0b10001: # MOV Wns, f
            address, value = ((opcode >> 4) & 0x7fff) << 1, self.get_w(opcode & 0xf)
            match address:
                case 0x054: self.tblpag = value
                case 0xF88: self.visi   = value
                case _: raise AssertionError(f"write to unexpected register {address:#x}")
        elif opcode >> 16 == 0xEB: # CLR Wd
            assert opcode & 0xf87f == 0
            self.set_w((opcode >> 7) & 0xf, 0)
        elif opcode >> 16 == 0xBA: # TBLRDL/TBLRDH
            high, byte = (opcode >> 15) & 1, (opcode >> 14) & 1
            size    = 1 if byte else 2
            source  = self._effective(opcode & 0xf, (opcode >> 4) & 0b111, size)
            dest    = self._effective((opcode >> 7) & 0xf, (opcode >> 11) & 0b111, size)
            word    = self.memory.get(self.tblpag << 16 | source & ~1, self.default)
            half    = word >> 16 if high else word & 0xffff
            if byte:
                self.w[dest] = (half >> 8 if source & 1 else half) & 0xff
            else:
                self.w[dest:dest + 2] = half.to_bytes(2, "little")
            self.need_nop = True
        else:
            raise AssertionError(f"unexpected instruction {opcode:06x}")


class _TargetPins:
    """The ICSP state machine. ``step()`` is called once per ``sync`` clock cycle, i.e. once per
    simulated microsecond.
    """

    KEY = [int(bit) for bit in f"{0x4D434851:032b}"]

    def __init__(self, cpu):
        self.cpu      = cpu
        self.active   = False
        self.entries  = 0
        self.drive    = None # level the target drives onto PGED
        self.time     = 0
        self.mclr     = 1
        self.mclr_at  = 0
        self.pulse    = None # length of the last MCLR high pulse
        self.pgec     = 0
        self.key      = []
        self.bits     = []
        self.pged_high = None
        self.state    = None

    def step(self, mclr, pgec, pged, pged_driven):
        self.time += 1
        elapsed = self.time - self.mclr_at
        if mclr != self.mclr:
            if mclr:
                self.active = self.key == self.KEY and self.pulse is not None and self.pulse <= 500
                if self.active:
                    self.entries += 1
                    self.cpu.reset()
                    self.state, self.bits = "first", []
            else:
                self.pulse  = elapsed
                self.active = False
                self.drive  = None
                self.key    = []
            self.mclr, self.mclr_at = mclr, self.time
        assert not (self.drive is not None and pged_driven), "contention on PGED"
        if pgec and not self.pgec:
            self.rising(pged, elapsed)
        if not pgec and self.pgec:
            self.falling(pged, elapsed)
        self.pgec = pgec

    def rising(self, pged, elapsed):
        self.pged_high = pged
        if self.active and self.state == "regout":
            self.count += 1
            if self.count > 8:
                self.drive = (self.cpu.visi >> (self.count - 9)) & 1

    def falling(self, pged, elapsed):
        # DS70663D does not make it clear which edge PGED is sampled on, so require it to be
        # the same on both.
        if self.drive is None:
            assert pged == self.pged_high, "PGED changed while PGEC was high"
        if not self.mclr:
            if self.pulse is not None and len(self.key) < 32:
                assert elapsed >= 1000, "P18 violated"
                self.key.append(pged)
        elif self.active:
            assert elapsed >= 50000, "P7 violated"
            if self.state == "regout":
                if self.count == 24:
                    self.drive = None
                    self.state, self.bits = "command", []
                return
            self.bits.append(pged)
            value = sum(bit << index for index, bit in enumerate(self.bits))
            match self.state, len(self.bits):
                case "first", 9:
                    assert value == 0
                    self.state, self.bits = "six", []
                case "command", 4:
                    assert value in (0b0000, 0b0001), f"reserved command {value:04b}"
                    self.state, self.bits = "regout" if value else "six", []
                    self.count = 0
                case "six", 24:
                    self.cpu.six(value)
                    self.state, self.bits = "command", []


class _FakeICSP:
    """Stands in for `ICSPInterface`, and runs whole instructions instead of single clock cycles."""

    def __init__(self, cpu, *, fail_after=None):
        self.cpu        = cpu
        self.batches    = 0
        self.fail_after = fail_after # number of batches

    async def execute(self, commands: ICSPCommands):
        data, result, offset, phase = commands.data, bytearray(), 0, "command"
        while offset < len(data):
            opcode, count = _Opcode(data[offset] >> 5), (data[offset] & 0x1f) + 1
            offset += 1
            match opcode:
                case _Opcode.ShiftOut:
                    length  = (count + 7) // 8
                    value   = int.from_bytes(data[offset:offset + length], "little")
                    offset += length
                    if count == 4:
                        assert phase == "command"
                        phase = "regout" if value else "six"
                    elif count == 24:
                        assert phase == "six"
                        self.cpu.six(value)
                        phase = "command"
                case _Opcode.Idle:
                    assert phase == "regout" and count == 8
                case _Opcode.ShiftIn:
                    if count == 16:
                        assert phase == "regout"
                        result += self.cpu.visi.to_bytes(2, "little")
                        phase = "command"
                    else:
                        result.append(0)
                case _Opcode.Delay:
                    offset += 2
        self.batches += 1
        if self.fail_after is not None and self.batches > self.fail_after:
            result = bytearray(len(result))
        assert len(result) == commands.result
        assert len(result) <= 512
        return memoryview(result)


def _make_memory():
    memory = {addr: (addr * 0x9E3779) & 0xffffff for addr in range(0, FLASH_END, 2)}
    memory[FLASH_END - 6] = 0xffffff # FGS
    memory[0xFF0000] = DEVID
    memory[0xFF0002] = DEVREV
    memory.update({0x800FF8 + index * 2: 0xff1100 + index for index in range(4)})
    return memory


class ProgramPICICSPAppletTestCase(GlasgowAppletV2TestCase, applet=ProgramPICICSPApplet):
    @synthesis_test
    def test_build(self):
        self.assertBuilds()

    # Tests of the gateware and the bit-level protocol

    def prepare_target(self, assembly):
        self.cpu    = _TargetCPU(_make_memory())
        self.target = _TargetPins(self.cpu)
        mclr, pged, pgec = (assembly.get_pin(name) for name in ("A0", "A1", "A2"))

        async def testbench(ctx):
            ctx.set(pged.i, 0)
            while True:
                _, _, mclr_o, mclr_oe, pgec_o, pgec_oe, pged_o, pged_oe = await ctx.tick().sample(
                    mclr.o, mclr.oe, pgec.o, pgec.oe, pged.o, pged.oe)
                self.target.step(
                    mclr=mclr_o if mclr_oe else 1,
                    pgec=pgec_o if pgec_oe else 0,
                    pged=pged_o if pged_oe else 0,
                    pged_driven=bool(pged_oe))
                self.pins_driven = (mclr_oe, pgec_oe, pged_oe)
                if self.target.drive is not None:
                    ctx.set(pged.i, self.target.drive)
                else:
                    ctx.set(pged.i, 0)

        assembly.add_testbench(testbench, background=True)

    # The simulated clock is 1 MHz, and the synchronizer needs a few cycles per PGEC phase.
    simulation_args = "--mclr A0 --pged A1 --pgec A2 -f 50"

    @applet_v2_simulation_test(prepare=prepare_target, args=simulation_args)
    async def test_enter_read_exit(self, applet, ctx):
        # Unlike the simulated pipe, the hardware one does not allow empty reads.
        pipe = applet.icsp_iface._pipe
        pipe_recv = pipe.recv
        async def checked_recv(length):
            assert length > 0
            return await pipe_recv(length)
        pipe.recv = checked_recv

        self.assertEqual(self.pins_driven, (0, 0, 0))
        await applet.pic24_iface.enter()
        self.assertTrue(self.target.active)
        self.assertIn(self.target.pulse, range(100, 500)) # P21 <= 500 us

        self.assertEqual(await applet.pic24_iface.read_devid(), (DEVID, DEVREV))
        self.assertEqual(self.cpu.history[:7],
            [0x000000] * 3 + [0x040200] + [0x000000] * 3)
        self.assertEqual(await applet.pic24_iface.read_words(0x1234, 3),
            [self.cpu.memory[addr] for addr in (0x1234, 0x1236, 0x1238)])

        await applet.pic24_iface.exit()
        await ctx.tick().repeat(10)
        self.assertFalse(self.target.active)
        self.assertEqual(self.pins_driven, (0, 0, 0))

    # Tests of the host side

    def make_iface(self, *args, **kwargs):
        cpu = _TargetCPU(*args, **kwargs)
        return PIC24EInterface(logging.getLogger(__name__), _FakeICSP(cpu))

    def run_async(self, coro):
        # Nothing here ever waits for an event, so an event loop is not necessary.
        try:
            coro.send(None)
        except StopIteration as stop:
            return stop.value
        raise AssertionError("coroutine has yielded")

    def test_device_ids(self):
        # A sample from DS70663D Table 7-1 that covers every size, series, and package.
        for devid, name, flash_end in (
            (0x1C19, "PIC24EP32GP202",    0x005800),
            (0x1C0E, "dsPIC33EP32GP503",  0x005800),
            (0x1C00, "dsPIC33EP32MC204",  0x005800),
            (0x1D24, "dsPIC33EP64MC504",  0x00B000),
            (0x1D33, "PIC24EP64MC206",    0x00B000),
            (0x1D2F, "dsPIC33EP64GP506",  0x00B000),
            (0x1E4D, "dsPIC33EP128GP502", 0x015800),
            (0x1F61, "dsPIC33EP256MC202", 0x02B000),
            (0x1784, "dsPIC33EP512MC504", 0x055800),
            (0x179B, "PIC24EP512GP206",   0x055800),
        ):
            self.assertEqual(PIC24EDevice.from_devid(devid), PIC24EDevice(name, flash_end))
        for devid in (0x0000, 0xffff, 0x1D28, 0x1D34, 0x1D3C, 0x1D00):
            self.assertIsNone(PIC24EDevice.from_devid(devid))

    def test_read_words(self):
        memory = {addr: addr ^ 0xA50000 for addr in range(0xFF00, 0x10100, 2)}
        iface  = self.make_iface(memory)
        for address, count in ((0xFF00, 0), (0xFF00, 1), (0xFF02, 3), (0xFF04, 4), (0xFF00, 129),
                               (0xFFFE, 2), (0xFFFA, 9), (0xFF00, 256)):
            with self.subTest(address=address, count=count):
                self.assertEqual(self.run_async(iface.read_words(address, count)),
                    [memory[address + index * 2] for index in range(count)])
        with self.assertRaises(ValueError):
            self.run_async(iface.read_words(0x0001, 1))
        with self.assertRaises(ValueError):
            self.run_async(iface.read_words(0xFFFFFE, 2))

    def run_applet(self, iface, *args):
        """Run the applet's command-line interface against ``iface``."""
        parsed_args = self._parse_args(["--mclr", "A0", "--pged", "A1", "--pgec", "A2", *args],
            mode="run")
        applet = types.SimpleNamespace(logger=ProgramPICICSPApplet.logger, pic24_iface=iface)
        try:
            self.run_async(ProgramPICICSPApplet.run(applet, parsed_args))
        finally:
            if hasattr(parsed_args, "file"):
                parsed_args.file.close()

    def read_flash(self, iface):
        with tempfile.NamedTemporaryFile() as file:
            self.run_applet(iface, "read-flash", file.name)
            return file.read()

    def test_read_flash(self):
        memory = _make_memory()
        data   = self.read_flash(self.make_iface(memory))
        self.assertEqual(len(data), FLASH_END * 2)
        for address in range(0, FLASH_END, 2):
            self.assertEqual(struct.unpack_from("<L", data, address * 2)[0], memory[address])

    def test_read_flash_protected(self):
        iface = self.make_iface({0xFF0000: DEVID, 0xFF0002: DEVREV})
        with self.assertRaisesRegex(ICSPError, r"code-protected"):
            self.read_flash(iface)

    def test_read_flash_no_target(self):
        for default in (0x000000, 0xffffff):
            with self.assertRaisesRegex(ICSPError, r"no response from target"):
                self.read_flash(self.make_iface({}, default=default))

    def test_read_flash_unknown_device(self):
        with self.assertRaisesRegex(ICSPError, r"unknown device with DEVID 0x1234"):
            self.read_flash(self.make_iface({0xFF0000: 0x1234}))

    def test_read_flash_lost_connection(self):
        iface = self.make_iface(_make_memory())
        iface._icsp.fail_after = 50
        with self.assertRaisesRegex(ICSPError, r"lost connection"):
            self.read_flash(iface)

    def test_identify(self):
        with self.assertLogs(ProgramPICICSPApplet.logger, "INFO") as logs:
            self.run_applet(self.make_iface(_make_memory()), "identify")
        output = "\n".join(logs.output)
        self.assertIn("dsPIC33EP64MC504", output)
        self.assertIn("1100 1101 1102 1103", output)
        self.assertIn("code protection is disabled", output)
