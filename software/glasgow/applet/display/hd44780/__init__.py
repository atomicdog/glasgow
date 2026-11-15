# Ref: https://www.sparkfun.com/datasheets/LCD/HD44780.pdf
# Accession: G00008
# Ref: http://ecee.colorado.edu/~mcclurel/SED1278F_Technical_Manual.pdf
# Accession: G00009
# Ref: https://www.openhacks.com/uploadsproductos/eone-1602a1.pdf
# Accession: G00010
# Note: HD44780's bus is *asynchronous*. Setup/hold timings are referenced
# to E falling edge, and BF/AC can and will change while E is high.
# We make use of it by waiting on BF falling edge when polling the IC.

import math
import asyncio

from amaranth import *
from amaranth.lib import io, cdc, wiring, stream
from amaranth.lib.wiring import In, Out

from glasgow.support import logging
from glasgow.abstract import AbstractAssembly, GlasgowPin, GlasgowVio
from glasgow.applet import GlasgowAppletV2, GlasgowAppletError


__all__ = ["DisplayHD44780Error", "DisplayHD44780Interface"]


# FPGA commands
XFER_BIT_DATA = 0b0001
XFER_BIT_READ = 0b0010
XFER_BIT_HALF = 0b0100
XFER_BIT_WAIT = 0b1000
XFER_BIT_SYNC = 0b10000

XFER_COMMAND  = 0
XFER_POLL     = XFER_BIT_READ
XFER_WRITE    = XFER_BIT_DATA
XFER_READ     = XFER_BIT_DATA|XFER_BIT_READ
XFER_INIT     = XFER_BIT_HALF
XFER_WAIT     = XFER_BIT_WAIT
XFER_SYNC     = XFER_BIT_SYNC

# HD44780 commands
CMD_CLEAR_DISPLAY  = 0b00000001

CMD_CURSOR_HOME    = 0b00000010

CMD_ENTRY_MODE     = 0b00000100
BIT_CURSOR_INC_POS =       0b10
BIT_DISPLAY_SHIFT  =       0b01

CMD_DISPLAY_ON_OFF = 0b00001000
BIT_DISPLAY_ON     =      0b100
BIT_CURSOR_ON      =      0b010
BIT_CURSOR_BLINK   =      0b001

CMD_SHIFT          = 0b00010000
BIT_SHIFT_DISPLAY  = 0b00001000
BIT_SHIFT_RIGHT    = 0b00000100

CMD_FUNCTION_SET   = 0b00100000
BIT_IFACE_8BIT     =    0b10000
BIT_DISPLAY_2_LINE =    0b01000
BIT_FONT_5X10_DOTS =    0b00100

CMD_CGRAM_ADDRESS  = 0b01000000

CMD_DDRAM_ADDRESS  = 0b10000000


class HD44780Component(wiring.Component):
    i_stream: In(stream.Signature(8))
    o_stream: Out(stream.Signature(8))

    def __init__(self, ports, *, sys_clk_freq):
        self._ports = ports
        self._sys_clk_freq = sys_clk_freq

        super().__init__()

    def elaborate(self, platform):
        m = Module()

        di = Signal(4)

        m.submodules.rs_buffer = rs_buffer = io.Buffer("o", self._ports.rs)
        m.submodules.rw_buffer = rw_buffer = io.Buffer("o", self._ports.rw)
        m.submodules.e_buffer = e_buffer = io.Buffer("o", self._ports.e)
        m.submodules.d_buffer = d_buffer = io.Buffer("io", self._ports.d)
        m.d.comb += d_buffer.oe.eq(~rw_buffer.o)
        m.submodules += cdc.FFSynchronizer(d_buffer.i, di)

        rx_setup_cyc = math.ceil(60e-9 * self._sys_clk_freq)
        e_pulse_cyc  = math.ceil(500e-9 * self._sys_clk_freq)
        e_wait_cyc   = math.ceil(700e-9 * self._sys_clk_freq)
        cmd_wait_cyc = math.ceil(1.52e-3 * self._sys_clk_freq)
        timer        = Signal(range(max([rx_setup_cyc, e_pulse_cyc, e_wait_cyc, cmd_wait_cyc])))

        cmd  = Signal(8)
        rdata = Signal(8)
        wdata = Signal(8)
        msb  = Signal()

        with m.FSM():
            with m.State("IDLE"):
                m.d.sync += e_buffer.o.eq(0)
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += cmd.eq(self.i_stream.payload)
                    m.next = "COMMAND"

            with m.State("COMMAND"):
                m.d.sync += [
                    msb.eq((cmd & XFER_BIT_HALF) == 0),
                    rs_buffer.o.eq((cmd & XFER_BIT_DATA) != 0),
                    rw_buffer.o.eq((cmd & XFER_BIT_READ) != 0),
                ]
                with m.If(cmd & XFER_BIT_SYNC):
                    m.next = "SYNC"
                with m.Elif(cmd & XFER_BIT_WAIT):
                    m.d.sync += timer.eq(cmd_wait_cyc)
                    m.next = "WAIT"
                with m.Elif(cmd & XFER_BIT_READ):
                    m.d.sync += timer.eq(rx_setup_cyc)
                    m.next = "READ-SETUP"
                with m.Else():
                    m.d.comb += self.i_stream.ready.eq(1)
                    with m.If(self.i_stream.valid):
                        m.d.sync += wdata.eq(self.i_stream.payload)
                        m.next = "WRITE"

            with m.State("WRITE"):
                with m.If(timer == 0):
                    m.d.sync += [
                        e_buffer.o.eq(1),
                        d_buffer.o.eq(Mux(msb, wdata[4:], wdata[:4])),
                        timer.eq(e_pulse_cyc),
                    ]
                    m.next = "WRITE-HOLD"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("WRITE-HOLD"):
                with m.If(timer == 0):
                    m.d.sync += [
                        e_buffer.o.eq(0),
                        msb.eq(0),
                        timer.eq(e_wait_cyc),
                    ]
                    with m.If(msb):
                        m.next = "WRITE"
                    with m.Else():
                        m.next = "WAIT"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("READ-SETUP"):
                with m.If(timer == 0):
                    m.d.sync += [
                        e_buffer.o.eq(1),
                        timer.eq(e_pulse_cyc),
                    ]
                    m.next = "READ"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("READ"):
                with m.If(timer == 0):
                    with m.If(((cmd & XFER_BIT_DATA) == 0) & msb & di[3]):
                        # BF=1, wait until it goes low
                        pass
                    with m.Else():
                        m.d.sync += [
                            e_buffer.o.eq(0),
                            msb.eq(0),
                            timer.eq(e_wait_cyc),
                        ]
                        with m.If(msb):
                            m.d.sync += rdata[4:].eq(di)
                            m.next = "READ-SETUP"
                        with m.Else():
                            m.d.sync += rdata[:4].eq(di)
                            m.next = "READ-PROCESS"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("READ-PROCESS"):
                with m.If(cmd & XFER_BIT_DATA):
                    m.d.comb += [
                        self.o_stream.payload.eq(rdata),
                        self.o_stream.valid.eq(1),
                    ]
                    with m.If(self.o_stream.ready):
                        m.next = "WAIT"
                with m.Else():
                    # done reading status register, ignore it and continue
                    m.next = "WAIT"

            with m.State("SYNC"):
                # Commands run in order, so reaching this one means every earlier command has
                # completed on the bus; tell the host so.
                m.d.comb += [
                    self.o_stream.payload.eq(0),
                    self.o_stream.valid.eq(1),
                ]
                with m.If(self.o_stream.ready):
                    m.next = "IDLE"

            with m.State("WAIT"):
                with m.If(timer == 0):
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

        return m


class DisplayHD44780Error(GlasgowAppletError):
    pass


class DisplayHD44780Interface:
    def __init__(self, logger: logging.Logger, assembly: AbstractAssembly, *,
                 rs: GlasgowPin, rw: GlasgowPin, e: GlasgowPin, d, timeout: float = 1.0):
        self._logger  = logger
        self._level   = logging.DEBUG if self._logger.name == __name__ else logging.TRACE
        self._timeout = timeout

        ports = assembly.add_port_group(rs=rs, rw=rw, e=e, d=d)
        component = assembly.add_submodule(
            HD44780Component(ports, sys_clk_freq=1.0 / assembly.sys_clk_period))
        self._pipe = assembly.add_inout_pipe(component.o_stream, component.i_stream)

    def _log(self, message: str, *args):
        self._logger.log(self._level, "HD44780: " + message, *args)

    async def init(self, *, lines: int = 2, font_5x10: bool = False):
        """Reset the controller into 4-bit mode and apply default modes.

        Performs the documented power-on initialization sequence: forces 4-bit interface mode
        from any prior state, configures ``lines`` and the font, enables the display with a
        blinking cursor, clears the display, and sets entry mode to auto-incrementing cursor
        position.

        The line count and font can only be chosen here: the HD44780 does not accept a function
        set instruction after initialization, except to change the interface width.
        """
        self._log("init")
        # HD44780 may be in either 4-bit or 8-bit mode and we don't know which.
        # The following sequence brings it to 4-bit mode regardless of which one it was in.
        await self._pipe.send([
            XFER_INIT, 0x03, XFER_WAIT,  # CMD_FUNCTION_SET|BIT_IFACE_8BIT, CMD_CURSOR_HOME, or
                                         # the second nibble of an unknown command/data
            XFER_INIT, 0x03, XFER_WAIT,  # CMD_FUNCTION_SET|BIT_IFACE_8BIT, CMD_CURSOR_HOME, or
                                         # the second nibble of CMD_FUNCTION_SET (set bits ignored)
            XFER_INIT, 0x03, XFER_WAIT,  # CMD_FUNCTION_SET|BIT_IFACE_8BIT
            XFER_INIT, 0x02, XFER_POLL,  # CMD_FUNCTION_SET (now in 4-bit mode)
        ])
        await self.set_function(lines=lines, font_5x10=font_5x10)
        await self.set_display(on=True, blink=True)
        await self.clear()
        await self.set_entry_mode(increment=True)
        await self.synchronize()

    async def synchronize(self):
        """Synchronization barrier.

        Ensures that once this method returns, all previously submitted operations have completed
        on the bus. Flushing the pipe is not enough: it only hands the commands to the device, and
        any that are still queued there when the applet exits are discarded.

        Raises :class:`DisplayHD44780Error` if the operations do not complete within the timeout
        given to the constructor. Every command waits for the busy flag to clear, so this happens
        when the display is not powered, not connected, or I/O voltage is off; the interface is
        unusable afterwards.
        """
        async def barrier():
            await self._pipe.send([XFER_SYNC])
            await self._pipe.flush()
            await self._pipe.recv(1)

        self._log("sync-o")
        try:
            await asyncio.wait_for(barrier(), timeout=self._timeout)
        except TimeoutError:
            raise DisplayHD44780Error(
                f"display did not respond within {self._timeout} s; check that it is powered "
                f"and connected, and that I/O voltage is on (see -V)") from None
        self._log("sync-i")

    async def command(self, byte: int):
        """Queue a single command byte, followed by waiting for the busy flag to clear.

        The command is not guaranteed to have been executed until :meth:`write`, :meth:`read`, or
        :meth:`synchronize` is called.
        """
        assert byte in range(0x100)
        await self._pipe.send([XFER_COMMAND, byte, XFER_POLL])

    async def write(self, data: bytes):
        """Write ``data`` to the current DDRAM/CGRAM address, polling busy after each byte.

        Returns once the data (and any previously queued commands) has been written.
        """
        self._log("write %r", bytes(data))
        opcodes = bytearray()
        for byte in data:
            opcodes += bytes([XFER_WRITE, byte, XFER_POLL])
        await self._pipe.send(opcodes)
        await self.synchronize()

    async def read(self, count: int) -> bytes:
        """Read ``count`` bytes from the current DDRAM/CGRAM address."""
        opcodes = bytearray()
        for _ in range(count):
            opcodes += bytes([XFER_READ, XFER_POLL])
        await self._pipe.send(opcodes)
        await self._pipe.flush()
        data = bytes(await self._pipe.recv(count))
        self._log("read %r", data)
        return data

    async def clear(self):
        """Clear the display and return the cursor to the home position."""
        await self.command(CMD_CLEAR_DISPLAY)

    async def home(self):
        """Return the cursor to the home position without clearing the display."""
        await self.command(CMD_CURSOR_HOME)

    async def set_cursor(self, address: int):
        """Move the cursor to DDRAM ``address``."""
        assert address in range(0x80)
        await self.command(CMD_DDRAM_ADDRESS | address)

    async def move_cursor(self, line: int, column: int = 0):
        """Move the cursor to ``column`` of ``line`` (0-indexed) on a 1- or 2-line display."""
        assert line in (0, 1)
        await self.set_cursor((0x40 if line else 0x00) | column)

    async def set_entry_mode(self, *, increment: bool = True, shift: bool = False):
        """Configure cursor advance direction and display shift on write."""
        await self.command(CMD_ENTRY_MODE |
            (BIT_CURSOR_INC_POS if increment else 0) |
            (BIT_DISPLAY_SHIFT  if shift     else 0))

    async def set_display(self, *, on: bool = True, cursor: bool = False, blink: bool = False):
        """Configure display power, cursor visibility, and blink."""
        await self.command(CMD_DISPLAY_ON_OFF |
            (BIT_DISPLAY_ON   if on     else 0) |
            (BIT_CURSOR_ON    if cursor else 0) |
            (BIT_CURSOR_BLINK if blink  else 0))

    async def set_function(self, *, lines: int = 2, font_5x10: bool = False):
        """Configure line count (1 or 2) and font (5x8 or 5x10) in 4-bit interface mode."""
        assert lines in (1, 2)
        await self.command(CMD_FUNCTION_SET |
            (BIT_DISPLAY_2_LINE if lines == 2 else 0) |
            (BIT_FONT_5X10_DOTS if font_5x10  else 0))


class DisplayHD44780Applet(GlasgowAppletV2):
    preview = True
    logger = logging.getLogger(__name__)
    help = "display characters on HD44780-compatible LCDs"
    description = """
    Control HD44780/SED1278/ST7066/KS0066-compatible displays via a 4-bit bus.

    Port pins should be connected to display pins as follows: RS->4, RW->5, E->6,
    D->11,12,13,14.

    I/O voltage defaults to 5.0 V on ports A and B, since most such displays need it. Override it
    with ``-V``; for example, ``-V A=SA`` follows a display that has its own supply, sensed on
    port A's Vsense pin.
    """
    # The revA/B level shifters interact very badly with the input cascade of most such displays,
    # causing severe glitching.
    required_revision = "C0"
    display_iface: DisplayHD44780Interface

    @classmethod
    def add_build_arguments(cls, parser, access):
        access.add_voltage_argument(parser)
        parser.set_defaults(voltage=GlasgowVio.parse("5.0"))
        access.add_pins_argument(parser, "rs", default=True)
        access.add_pins_argument(parser, "rw", default=True)
        access.add_pins_argument(parser, "e",  default=True)
        access.add_pins_argument(parser, "d",  width=4, default=True)

    def build(self, args):
        with self.assembly.add_applet(self):
            self.assembly.use_voltage(args.voltage)
            self.display_iface = DisplayHD44780Interface(
                self.logger, self.assembly,
                rs=args.rs, rw=args.rw, e=args.e, d=args.d)

    @classmethod
    def add_setup_arguments(cls, parser):
        parser.add_argument(
            "--tall", default=False, action="store_true",
            help="use 1-line mode with the 5x10 font (shows the descenders of codes 0xE0-0xFF; "
                 "changes multiplex duty, so V0 likely needs retuning)")

    async def setup(self, args):
        await asyncio.sleep(0.040)
        if args.tall:
            await self.display_iface.init(lines=1, font_5x10=True)
        else:
            await self.display_iface.init()

    @classmethod
    def add_run_arguments(cls, parser):
        mode = parser.add_mutually_exclusive_group()
        mode.add_argument(
            "message", metavar="MESSAGE", nargs="?", default="Hello, World!",
            help="text to display; a newline starts the second line, e.g. $'one\\ntwo' in bash "
                 "(default: %(default)r)")
        mode.add_argument(
            "--fill", metavar="BYTE", nargs="?", const=0xFF, default=None,
            type=lambda value: int(value, 0),
            help="fill every DDRAM position with BYTE (default: 0xFF, a solid block) "
                 "instead of showing a message")
        mode.add_argument(
            "--charset", metavar="PAGE", default=None, type=int,
            help="show character codes PAGE*40 .. PAGE*40+39 (20 per line, pages 0-6; with "
                 "--tall, 20 codes per page on line 1, pages 0-12) instead of showing a message")

    async def run(self, args):
        if args.fill is not None:
            await self._run_fill(args.fill)
        elif args.charset is not None:
            await self._run_charset(args.charset, tall=args.tall)
        else:
            await self._run_message(args.message, tall=args.tall)

    async def _run_message(self, message, *, tall):
        lines = message.split("\n")
        # In 1-line mode the second DDRAM line is not displayed.
        max_lines = 1 if tall else 2
        if len(lines) > max_lines:
            raise GlasgowAppletError(
                f"message has {len(lines)} lines, but the display shows {max_lines}")
        for index, line in enumerate(lines):
            # A DDRAM line is 40 characters long; writing past its end spills into the next one.
            if len(line) > 40:
                raise GlasgowAppletError(
                    f"line {index + 1} is {len(line)} characters long, but at most 40 fit")
        await self.display_iface.clear()
        for index, line in enumerate(lines):
            if index > 0:
                await self.display_iface.move_cursor(index)
            await self.display_iface.write(line.encode("ascii", errors="replace"))

    async def _setup_static(self):
        # Cursor and blink off, so neither masks a character cell.
        await self.display_iface.set_display(on=True)
        await self.display_iface.clear()
        await self.display_iface.set_entry_mode(increment=True)

    async def _run_fill(self, byte):
        if byte not in range(0x100):
            raise GlasgowAppletError(f"fill byte {byte:#x} is out of range 0x00..0xFF")
        await self._setup_static()
        # Write all 40 addresses of each line, not just 20, so every visible position is
        # covered even if this display maps its characters unusually.
        for line_address in (0x00, 0x40):
            await self.display_iface.set_cursor(line_address)
            await self.display_iface.write(bytes([byte]) * 40)
        self.logger.info("filled display with %#04x", byte)

    async def _run_charset(self, page, *, tall):
        # In 1-line mode only the first line is visible, so a page is half as long.
        lines = (0x00,) if tall else (0x00, 0x40)
        page_size = 20 * len(lines)
        last_page = 0xFF // page_size
        if page not in range(last_page + 1):
            raise GlasgowAppletError(f"charset page {page} is out of range 0..{last_page}")
        await self._setup_static()
        first = page * page_size
        for index, line_address in enumerate(lines):
            start = first + index * 20
            codes = bytes(range(start, min(start + 20, 0x100)))
            if not codes:
                continue
            await self.display_iface.set_cursor(line_address)
            await self.display_iface.write(codes)
            self.logger.info("line %d: codes %#04x..%#04x (left to right)",
                             index + 1, codes[0], codes[-1])
        if first < 0x10:
            self.logger.info("codes 0x00..0x0f show CGRAM (user-defined, random at "
                             "power-up), not the character ROM")

    @classmethod
    def tests(cls):
        from . import test
        return test.DisplayHD44780AppletTestCase
