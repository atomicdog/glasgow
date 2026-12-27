# Ref: dsPIC33E/PIC24E Flash Programming Specification for Devices with Volatile Configuration Bits
# Document Number: DS70663D
# Ref: dsPIC33EPXXXGP50X, dsPIC33EPXXXMC20X/50X and PIC24EPXXXGP/MC20X Families Data Sheet
# Document Number: DS70000657J

# ICSP is a two-wire synchronous interface (PGEC, PGED) plus MCLR. The host always drives the clock.
# On 16-bit devices, clocking a key while MCLR is low makes the next MCLR rising edge enter
# Program/Verify mode, in which the CPU is clocked from PGEC and executes whatever instructions
# the host shifts in (`SIX`); the only way to get data out is via the VISI register (`REGOUT`).
# There is no "read memory" command: the host makes the CPU run table reads, one by one.
#
# DS70663D disagrees with itself about the PGEC edge on which the device samples PGED: the note in
# §3.3.2 says it is the rising edge, but P2 and P3 in Table 9-1 are setup and hold times relative
# to the falling edge. The gateware holds PGED stable around both edges, so it does not matter.
#
# The gateware knows only how to shift bits, wait, and drive MCLR. Everything that is specific to
# the 16-bit devices is done on the host, since other PICs use the same wires with other framing.

import argparse
import dataclasses
import struct

from amaranth import *
from amaranth.lib import io, cdc, data, enum, wiring, stream
from amaranth.lib.wiring import In, Out

from glasgow.support import logging
from glasgow.support.progress import Progress
from glasgow.abstract import AbstractAssembly, GlasgowPin, ClockDivisor
from glasgow.applet import GlasgowAppletV2, GlasgowAppletError


__all__ = ["ICSPError", "ICSPComponent", "ICSPInterface", "PIC24EDevice", "PIC24EInterface"]


class ICSPError(GlasgowAppletError):
    pass


class _Opcode(enum.Enum, shape=3):
    ShiftOut = 0 # + ceil(count/8) bytes; clock out `count` bits, LSB first
    ShiftIn  = 1 # -> ceil(count/8) bytes; clock in `count` bits, LSB first
    Idle     = 2 # clock `count` cycles with PGED released
    SetMCLR  = 3 # `count` is a `_MCLR` value
    Delay    = 4 # + u16le: microseconds


class _MCLR(enum.Enum, shape=2):
    Low     = 0
    High    = 1
    Release = 2


class _Command(data.Struct):
    count:  5 # biased by one for operations that shift bits
    opcode: _Opcode


class ICSPComponent(wiring.Component):
    i_stream: In(stream.Signature(8))
    o_stream: Out(stream.Signature(8))
    divisor:  In(16) # PGEC period is `4 * (divisor + 1)` cycles

    def __init__(self, ports, *, us_cycles: int):
        self._ports     = ports
        self._us_cycles = us_cycles

        super().__init__()

    def elaborate(self, platform):
        m = Module()

        # Register every output, so that PGEC (and MCLR, which is just as edge sensitive while
        # the key is being received) never glitches.
        m.submodules.pgec_buffer = pgec_buffer = io.Buffer("o", self._ports.pgec)
        m.submodules.pged_buffer = pged_buffer = io.Buffer("io", self._ports.pged)
        m.submodules.mclr_buffer = mclr_buffer = io.Buffer("o", self._ports.mclr)
        pgec_o, pged_o, pged_oe, mclr_o, mclr_oe = Signal(), Signal(), Signal(), Signal(), Signal()
        m.d.comb += [
            pgec_buffer.o.eq(pgec_o),
            # Once MCLR is released, the firmware is running and may be using PGEC as an output.
            pgec_buffer.oe.eq(mclr_oe),
            pged_buffer.o.eq(pged_o),
            pged_buffer.oe.eq(pged_oe),
            mclr_buffer.o.eq(mclr_o),
            mclr_buffer.oe.eq(mclr_oe),
        ]
        pged_i = Signal()
        m.submodules += cdc.FFSynchronizer(pged_buffer.i, pged_i)

        command   = Signal(_Command)
        i_command = _Command(self.i_stream.payload)
        shreg     = Signal(8)
        bits_left = Signal(5) # not including the current one
        bit_index = Signal(3) # within the current byte
        quarter   = Signal(2)
        timer     = Signal(16)
        us_delay  = Signal(16)
        us_timer  = Signal(range(self._us_cycles))

        with m.FSM():
            with m.State("Command"):
                m.d.comb += self.i_stream.ready.eq(1)
                m.d.sync += command.eq(i_command)
                m.d.sync += bits_left.eq(i_command.count)
                m.d.sync += bit_index.eq(0)
                m.d.sync += quarter.eq(0)
                m.d.sync += timer.eq(self.divisor)
                with m.If(self.i_stream.valid):
                    with m.Switch(i_command.opcode):
                        with m.Case(_Opcode.ShiftOut):
                            m.next = "Load"
                        with m.Case(_Opcode.ShiftIn, _Opcode.Idle):
                            m.d.sync += pged_oe.eq(0)
                            m.next = "Shift"
                        with m.Case(_Opcode.SetMCLR):
                            m.d.sync += mclr_o.eq(i_command.count == _MCLR.High.value)
                            m.d.sync += mclr_oe.eq(i_command.count != _MCLR.Release.value)
                        with m.Case(_Opcode.Delay):
                            m.next = "Delay Low"

            with m.State("Load"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += pged_o.eq(self.i_stream.payload[0])
                    m.d.sync += pged_oe.eq(1)
                    m.d.sync += shreg.eq(self.i_stream.payload >> 1)
                    m.next = "Shift"

            # Each bit takes four equal phases: PGEC is low, high, high, low. PGED changes only
            # between bits, a quarter period away from either edge. The device changes PGED after
            # the rising edge; it is sampled just before the falling edge, since DS70663D does not
            # say whether the device keeps driving the last bit past that point.
            with m.State("Shift"):
                m.d.sync += timer.eq(timer - 1)
                with m.If(timer == 0):
                    m.d.sync += timer.eq(self.divisor)
                    m.d.sync += quarter.eq(quarter + 1)
                    m.d.sync += pgec_o.eq((quarter == 0) | (quarter == 1))
                    with m.If((quarter == 2) & (command.opcode == _Opcode.ShiftIn)):
                        m.d.sync += shreg.bit_select(bit_index, 1).eq(pged_i)
                    with m.If(quarter == 3):
                        m.d.sync += bits_left.eq(bits_left - 1)
                        m.d.sync += bit_index.eq(bit_index + 1)
                        with m.Switch(command.opcode):
                            with m.Case(_Opcode.ShiftOut):
                                m.d.sync += shreg.eq(shreg >> 1)
                                with m.If(bits_left == 0):
                                    m.next = "Command"
                                with m.Elif(bit_index == 7):
                                    m.next = "Load"
                                with m.Else():
                                    m.d.sync += pged_o.eq(shreg[0])
                            with m.Case(_Opcode.ShiftIn):
                                with m.If((bits_left == 0) | (bit_index == 7)):
                                    m.next = "Store"
                            with m.Default():
                                with m.If(bits_left == 0):
                                    m.next = "Command"

            with m.State("Store"):
                m.d.comb += self.o_stream.payload.eq(shreg)
                m.d.comb += self.o_stream.valid.eq(1)
                with m.If(self.o_stream.ready):
                    m.d.sync += shreg.eq(0)
                    # `bits_left` has wrapped around if the last bit has been received.
                    with m.If(bits_left == 31):
                        m.next = "Command"
                    with m.Else():
                        m.next = "Shift"

            with m.State("Delay Low"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += us_delay[0:8].eq(self.i_stream.payload)
                    m.next = "Delay High"

            with m.State("Delay High"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += us_delay[8:16].eq(self.i_stream.payload)
                    m.d.sync += us_timer.eq(self._us_cycles - 1)
                    m.next = "Delay"

            with m.State("Delay"):
                with m.If(us_delay == 0):
                    m.next = "Command"
                with m.Elif(us_timer == 0):
                    m.d.sync += us_timer.eq(self._us_cycles - 1)
                    m.d.sync += us_delay.eq(us_delay - 1)
                with m.Else():
                    m.d.sync += us_timer.eq(us_timer - 1)

        return m


class ICSPCommands:
    """A sequence of operations on the ICSP pins, executed by the gateware without interruption."""

    def __init__(self):
        self.data   = bytearray()
        self.result = 0 # bytes returned

    def _command(self, opcode: _Opcode, count: int):
        self.data.append(opcode.value << 5 | count)

    def shift_out(self, value: int, count: int):
        assert 1 <= count <= 32
        self._command(_Opcode.ShiftOut, count - 1)
        self.data += value.to_bytes((count + 7) // 8, "little")

    def shift_in(self, count: int):
        assert 1 <= count <= 32
        self._command(_Opcode.ShiftIn, count - 1)
        self.result += (count + 7) // 8

    def idle(self, count: int):
        assert 1 <= count <= 32
        self._command(_Opcode.Idle, count - 1)

    def set_mclr(self, state: _MCLR):
        self._command(_Opcode.SetMCLR, state.value)

    def delay_us(self, duration: int):
        self._command(_Opcode.Delay, 0)
        self.data += struct.pack("<H", duration)


class ICSPInterface:
    """Device-independent part of the ICSP interface."""

    def __init__(self, logger: logging.Logger, assembly: AbstractAssembly, *,
                 mclr: GlasgowPin, pgec: GlasgowPin, pged: GlasgowPin):
        self._logger = logger
        self._level  = logging.DEBUG if self._logger.name == __name__ else logging.TRACE

        # Pull PGEC and PGED low, so that a missing target reads as zeros.
        # Pull MCLR high, so that a target without its own pull-up runs once MCLR is released.
        assembly.use_pulls({mclr: "high", pgec: "low", pged: "low"})
        ports = assembly.add_port_group(mclr=mclr, pgec=pgec, pged=pged)
        component = assembly.add_submodule(ICSPComponent(ports,
            us_cycles=max(1, round(1e-6 / assembly.sys_clk_period))))
        self._pipe = assembly.add_inout_pipe(component.o_stream, component.i_stream)
        self._clock = assembly.add_clock_divisor(component.divisor,
            ref_period=assembly.sys_clk_period * 4, name="pgec")

    def _log(self, message: str, *args):
        self._logger.log(self._level, "ICSP: " + message, *args)

    @property
    def clock(self) -> ClockDivisor:
        """PGEC clock divisor."""
        return self._clock

    async def execute(self, commands: ICSPCommands) -> memoryview:
        """Execute ``commands`` and return the data they have shifted in."""
        self._log("execute send=%d recv=%d", len(commands.data), commands.result)
        await self._pipe.send(commands.data)
        await self._pipe.flush()
        if commands.result == 0: # the hardware pipe does not allow empty reads
            return memoryview(b"")
        return await self._pipe.recv(commands.result)


@dataclasses.dataclass(frozen=True)
class PIC24EDevice:
    """A dsPIC33E/PIC24E device with volatile Configuration bits."""

    name: str
    flash_end: int # program memory address one past the end of Flash

    @property
    def fgs_addr(self) -> int:
        """Address of the FGS Configuration byte."""
        return self.flash_end - 6

    @classmethod
    def from_devid(cls, devid: int) -> "PIC24EDevice | None":
        """Find a device by its ``DEVID``.

        Table 7-1 is very regular: the upper bits of the ID select the amount of Flash, and
        the lower five bits select the peripherals and the package, in the same way each time.
        """
        match devid & ~0x1f:
            case 0x1C00: size, flash_end =  32, 0x005800
            case 0x1D20: size, flash_end =  64, 0x00B000
            case 0x1E40: size, flash_end = 128, 0x015800
            case 0x1F60: size, flash_end = 256, 0x02B000
            case 0x1780: size, flash_end = 512, 0x055800
            case _: return None
        match (devid & 0x1f) >> 2:
            case 0b000: prefix, suffix = "dsPIC33EP", "MC20"
            case 0b001: prefix, suffix = "dsPIC33EP", "MC50"
            case 0b011: prefix, suffix = "dsPIC33EP", "GP50"
            case 0b100: prefix, suffix = "PIC24EP",   "MC20"
            case 0b110: prefix, suffix = "PIC24EP",   "GP20"
            case _: return None
        package = (4, 2, 3, 6)[devid & 0b11]
        return cls(f"{prefix}{size}{suffix}{package}", flash_end)


# Most significant bit first, unlike everything else.
_ENTRY_KEY     = 0x4D434851
_ENTRY_KEY_LSB = int(f"{_ENTRY_KEY:032b}"[::-1], 2)

_MAX_FREQUENCY = 5_000_000 # §3.1, Note 1

_DEVID_ADDR    = 0xFF0000
_USERID_ADDR   = 0x800FF8

_FGS_GCP       = 0x02

# Each block is four instruction words, and returns 12 bytes. Keep the total under the size of one
# FX2 endpoint buffer (512 bytes).
_BLOCK_WORDS   = 4
_BATCH_BLOCKS  = 32

_OP_NOP            = 0x000000
_OP_GOTO_200       = 0x040200 # GOTO 0x200 (first word; the second is a NOP)
_OP_MOV_W0_TBLPAG  = 0x8802A0
_OP_CLR_W7         = 0xEB0380


def _op_mov_lit(value: int, reg: int) -> int:
    return 0x200000 | value << 4 | reg


def _op_mov_visi(reg: int) -> int:
    return 0x887C40 | reg


class PIC24EInterface:
    """ICSP interface of the dsPIC33E/PIC24E devices with volatile Configuration bits.

    All addresses are program memory addresses as used by the CPU: each instruction word has 24 bits
    and takes up two addresses, so valid instruction word addresses are always even.
    """

    def __init__(self, logger: logging.Logger, icsp: ICSPInterface):
        self._logger = logger
        self._level  = logging.DEBUG if self._logger.name == __name__ else logging.TRACE
        self._icsp   = icsp

    def _log(self, message: str, *args):
        self._logger.log(self._level, "PIC24E: " + message, *args)

    @staticmethod
    def _six(commands: ICSPCommands, *opcodes: int):
        for opcode in opcodes:
            commands.shift_out(0b0000, 4)
            commands.shift_out(opcode, 24)

    @staticmethod
    def _regout(commands: ICSPCommands):
        commands.shift_out(0b0001, 4)
        commands.idle(8)
        commands.shift_in(16)

    @classmethod
    def _reset_pc(cls, commands: ICSPCommands):
        cls._six(commands, *[_OP_NOP] * 3, _OP_GOTO_200, *[_OP_NOP] * 3)

    @classmethod
    def _set_pointer(cls, commands: ICSPCommands, address: int):
        cls._six(commands,
            _op_mov_lit(address >> 16, 0),
            _OP_MOV_W0_TBLPAG,
            _op_mov_lit(address & 0xffff, 6))

    @classmethod
    def _read_block(cls, commands: ICSPCommands):
        """Table 3-8, steps 3 to 5; reads four instruction words at W6 and advances it."""
        cls._six(commands, _OP_CLR_W7, _OP_NOP)
        for opcode in (
            0xBA1B96, # TBLRDL   [W6], [W7++]
            0xBADBB6, # TBLRDH.B [W6++], [W7++]
            0xBADBD6, # TBLRDH.B [++W6], [W7++]
            0xBA1BB6, # TBLRDL   [W6++], [W7++]
            0xBA1B96, # TBLRDL   [W6], [W7++]
            0xBADBB6, # TBLRDH.B [W6++], [W7++]
            0xBADBD6, # TBLRDH.B [++W6], [W7++]
            0xBA0BB6, # TBLRDL   [W6++], [W7]
        ):
            cls._six(commands, opcode, *[_OP_NOP] * 5)
        for reg in range(6):
            cls._six(commands, _op_mov_visi(reg), _OP_NOP)
            cls._regout(commands)
            cls._six(commands, _OP_NOP)
        cls._reset_pc(commands)

    @staticmethod
    def _unpack_words(data: bytes | memoryview) -> list[int]:
        words = []
        for low0, high, low1 in struct.iter_unpack("<HHH", data):
            words.append((high & 0xff) << 16 | low0)
            words.append((high >> 8)   << 16 | low1)
        return words

    async def enter(self):
        """Reset the device into Program/Verify mode.

        This lets the firmware run for up to 100 us before it is stopped.
        """
        self._log("enter")
        commands = ICSPCommands()
        # Figure 3-2. The first MCLR pulse may not be longer than 500 us (P21), and so it must be
        # timed by the gateware.
        commands.set_mclr(_MCLR.Low)
        commands.delay_us(1000)
        commands.set_mclr(_MCLR.High)
        commands.delay_us(100)
        commands.set_mclr(_MCLR.Low)
        commands.delay_us(2000) # P18 >= 1 ms
        commands.shift_out(_ENTRY_KEY_LSB, 32)
        commands.delay_us(1) # P19 >= 25 ns
        commands.set_mclr(_MCLR.High)
        commands.delay_us(60000) # P7 >= 50 ms
        # Figure 3-4. The first SIX command code takes 9 cycles instead of 4.
        commands.shift_out(0, 5)
        self._reset_pc(commands)
        await self._icsp.execute(commands)

    async def exit(self):
        """Reset the device and let it run."""
        self._log("exit")
        commands = ICSPCommands()
        commands.set_mclr(_MCLR.Low)
        commands.delay_us(1000)
        # Release PGED, and return a (meaningless) byte so that `execute()` waits for the delay.
        # Otherwise, the applet could be torn down before the target has been reset.
        commands.shift_in(1)
        commands.set_mclr(_MCLR.Release)
        await self._icsp.execute(commands)

    async def read_words(self, address: int, count: int) -> list[int]:
        """Read ``count`` 24-bit instruction words starting at ``address``."""
        if address % 2 != 0:
            raise ValueError(f"program memory address {address:#08x} is not even")
        if address < 0 or count < 0 or address + count * 2 > 0x1000000:
            raise ValueError("read is outside of program memory")
        self._log("read addr=%06x count=%d", address, count)

        words = []
        for chunk in Progress.chunks(range(address, address + count * 2, 2),
                _BATCH_BLOCKS * _BLOCK_WORDS, action="reading", item="word"):
            # W6 is a 16-bit register, and incrementing it does not carry into TBLPAG.
            page_left = (0x10000 - (chunk.start & 0xffff)) // 2
            for part in (chunk[:page_left], chunk[page_left:]):
                if not part:
                    continue
                commands = ICSPCommands()
                self._set_pointer(commands, part.start)
                for _ in range(0, len(part), _BLOCK_WORDS):
                    self._read_block(commands)
                # A block may extend past the last wanted word. The surplus is discarded.
                words += self._unpack_words(await self._icsp.execute(commands))[:len(part)]
        return words

    async def read_devid(self) -> tuple[int, int]:
        """Read the device ID and the device revision. Works even if code protection is enabled."""
        devid, devrev = await self.read_words(_DEVID_ADDR, 2)
        self._log("devid=%06x devrev=%06x", devid, devrev)
        return devid & 0xffff, devrev & 0xffff

    async def identify(self) -> tuple[int, int, PIC24EDevice | None]:
        """Read the device ID and revision, and look up the device.

        Raises :exc:`ICSPError` if there is no response.
        """
        devid, devrev = await self.read_devid()
        if devid in (0x0000, 0xffff):
            raise ICSPError(
                f"no response from target (DEVID reads as {devid:#06x}); check power, ground, "
                f"MCLR, and that PGEC and PGED are from the same pair and not swapped")
        return devid, devrev, PIC24EDevice.from_devid(devid)

    async def read_user_id(self) -> list[int]:
        """Read the four User ID words."""
        return [word & 0xffff for word in await self.read_words(_USERID_ADDR, 4)]

    async def is_code_protected(self, device: PIC24EDevice) -> bool:
        """Check whether code protection is enabled.

        If it is, all of Flash reads as zeros, including the FGS Configuration byte, whose GCP bit
        is active low.
        """
        fgs, = await self.read_words(device.fgs_addr, 1)
        self._log("fgs=%06x", fgs)
        return not fgs & _FGS_GCP

    async def read_flash(self, device: PIC24EDevice) -> list[int]:
        """Read all of program Flash, including the Configuration bytes at the end.

        Raises :exc:`ICSPError` if code protection is enabled, or if the target has stopped
        responding by the end of the read.
        """
        if await self.is_code_protected(device):
            raise ICSPError(
                "target is code-protected (FGS.GCP is 0); its Flash reads only as zeros")
        words = await self.read_words(0, device.flash_end // 2)
        # There are no checksums or acknowledgements in this protocol. A target that lost power or
        # was reset halfway through looks just like one that has zeros in its Flash.
        devid, _devrev = await self.read_devid()
        if PIC24EDevice.from_devid(devid) != device:
            raise ICSPError(f"lost connection to target during read (DEVID is now {devid:#06x})")
        return words


class ProgramPICICSPApplet(GlasgowAppletV2):
    logger = logging.getLogger(__name__)
    help = "read Microchip dsPIC33E/PIC24E microcontrollers via ICSP"
    description = """
    Identify, and read the Flash memory of, Microchip dsPIC33E and PIC24E microcontrollers using
    In-Circuit Serial Programming (ICSP). Erasing and programming is not implemented.

    The supported devices are dsPIC33EPxxxGP50x, dsPIC33EPxxxMC20x, dsPIC33EPxxxMC50x,
    PIC24EPxxxGP20x, and PIC24EPxxxMC20x.

    The usual connector (PICkit pin numbers) is:

    ::

        1 MCLR   2 VDD   3 VSS   4 PGED   5 PGEC   6 NC

    Any one of the PGECn/PGEDn pairs can be used, regardless of the target's Configuration bits. VDD
    must be 3.0 to 3.6 V, and AVDD must be powered as well. The target is reset when the applet
    starts and once more when it finishes, after which it runs normally.

    If code protection is enabled, it is not possible to read the Flash memory.
    """
    # MCLR and PGED change direction; the revA/B level shifters interfere with that.
    required_revision = "C0"
    icsp_iface:  ICSPInterface
    pic24_iface: PIC24EInterface

    @classmethod
    def add_build_arguments(cls, parser, access):
        access.add_voltage_argument(parser)
        access.add_pins_argument(parser, "mclr", required=True, default=True)
        access.add_pins_argument(parser, "pged", required=True, default=True)
        access.add_pins_argument(parser, "pgec", required=True, default=True)

    def build(self, args):
        with self.assembly.add_applet(self):
            self.assembly.use_voltage(args.voltage)
            self.icsp_iface = ICSPInterface(self.logger, self.assembly,
                mclr=args.mclr, pgec=args.pgec, pged=args.pged)
            self.pic24_iface = PIC24EInterface(self.logger, self.icsp_iface)

    @classmethod
    def add_setup_arguments(cls, parser):
        def frequency(arg):
            value = int(arg)
            if not 0 < value * 1000 <= _MAX_FREQUENCY:
                raise argparse.ArgumentTypeError(
                    f"{arg} is not between 1 and {_MAX_FREQUENCY // 1000} kHz")
            return value

        parser.add_argument(
            "-f", "--frequency", metavar="FREQ", type=frequency, default=1000,
            help="set PGEC frequency to FREQ kHz (default: %(default)s, maximum: 5000)")

    async def setup(self, args):
        await self.icsp_iface.clock.set_frequency(args.frequency * 1000)

    @classmethod
    def add_run_arguments(cls, parser):
        p_operation = parser.add_subparsers(dest="operation", metavar="OPERATION", required=True)

        p_operation.add_parser(
            "identify", help="identify the device and check whether it is code-protected")

        p_read_flash = p_operation.add_parser(
            "read-flash", help="read all of program Flash, including Configuration bytes",
            description="""
            Read all of program Flash, including the Configuration bytes, into a binary file.
            Each 24-bit instruction word is stored as four bytes, in little-endian order, with
            the last byte always zero. The offset in the file is thus twice the program memory
            address, which is the same layout as in the HEX files used by Microchip tools.
            """)
        p_read_flash.add_argument(
            "file", metavar="FILE", type=argparse.FileType("wb"),
            help="write binary data to FILE")

    async def run(self, args):
        iface = self.pic24_iface
        await iface.enter()
        try:
            devid, devrev, device = await iface.identify()
            self.logger.info("found %s (DEVID %#06x, DEVREV %#06x)",
                device.name if device else "unknown device", devid, devrev)

            match args.operation:
                case "identify":
                    self.logger.info("user ID: %s",
                        " ".join(f"{word:04x}" for word in await iface.read_user_id()))
                    if device:
                        self.logger.info("code protection is %s",
                            "enabled" if await iface.is_code_protected(device) else "disabled")

                case "read-flash":
                    if device is None:
                        raise ICSPError(f"cannot read unknown device with DEVID {devid:#06x}")
                    words = await iface.read_flash(device)
                    args.file.write(struct.pack(f"<{len(words)}L", *words))
                    self.logger.info("read %d instruction words (%06x..%06x)",
                        len(words), 0, device.flash_end - 2)
        finally:
            await iface.exit()

    @classmethod
    def tests(cls):
        from . import test
        return test.ProgramPICICSPAppletTestCase
