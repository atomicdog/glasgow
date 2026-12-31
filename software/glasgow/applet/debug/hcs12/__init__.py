# Ref: MC9S12P128 Reference Manual, Rev. 1.13 (MC9S12P128RMV1)
# Document Number: MC9S12P128RMV1
#   Chapter 5  Background Debug Module (S12SBDMV1)
#   Chapter 6  S12S Debug Module (S12SDBGV2)   -- hardware breakpoints and trace
#   Chapter 13 128 KByte Flash Module (S12FTMRC128K1V1) -- D-flash program/erase
#
# The S12SBDM is a single-wire background-debug interface on the BKGD pin, electrically the same
# as the HCS08 BDC, so the physical layer is shared (glasgow.gateware.bdm). The command set above
# that wire is different: every memory access transfers 16 bits (the valid byte of a byte access
# sits in the high half for an even address and the low half for an odd one), there are no status-
# returning command variants, and completion is signalled either by fixed bus-clock delays or by
# the target's hardware-handshake ACK pulse. This applet uses the ACK pulse by default.
#
# CPU registers are D (A:B), X, Y, SP, PC and CCR; CPU12 is big-endian. The part is 256 KB global
# behind a 16-bit CPU local map; the BDM program page register (BDMPPR) redirects hardware
# accesses in the 0x8000..0xBFFF window to any 16 KB global page, which is how full flash is read.

import time
import struct
import asyncio
import argparse
import enum as py_enum

from glasgow.support import logging as glasgow_logging
from glasgow.support.endpoint import ServerEndpoint
from glasgow.abstract import AbstractAssembly, GlasgowPin
from glasgow.applet import GlasgowAppletV2, GlasgowAppletError
from glasgow.protocol.gdb_remote import GDBRemote, GDBRemoteError
from glasgow.gateware.bdm import Command, BackgroundDebugComponent


__all__ = ["DebugS12Interface", "S12Error", "BDMStatus", "TraceMode",
           "decode_change_of_flow", "decode_pure_pc"]


# BDM registers, reached with the READ_BD/WRITE_BD hardware commands using their 16-bit local
# address (the BDM resources are mapped into the top of the local map for the access cycle).
BDMSTS_addr = 0xFF01 # BDM status register
BDMCCR_addr = 0xFF06 # BDM CCR holding register
BDMPPR_addr = 0xFF08 # BDM program page index register

# S12S DBG module registers (local register space); see MC9S12P128RMV1 §6.3. Used for hardware
# (comparator) breakpoints. The three comparators A/B/C share the 0x0028..0x002B window, selected
# by the COMRV field of DBGC1.
DBGC1_addr   = 0x0020 # ARM (0x80), TRIG (0x40), BDM (0x10), DBGBRK (0x08), COMRV[1:0]
DBGSR_addr   = 0x0021 # TBF (0x80), SSF[2:0]
DBGTCR_addr  = 0x0022 # trace control; 0 disables tracing so a match breaks immediately
DBGTBH_addr  = 0x0024 # trace buffer read window, high; read/unlocked as an aligned word at 0x0024
DBGCNT_addr  = 0x0026 # TBF (0x80), CNT[5:0]: number of valid 20-bit trace lines
DBGSCR_addr  = 0x0027 # state control (DBGSCR1 when COMRV=00): 0 = any match to final state
DBGACTL_addr = 0x0028 # comparator control (selected by COMRV): COMPE (0x01), TAG (0x20)
DBGXAH_addr  = 0x0029 # comparator match address bits 17:16
DBGXAM_addr  = 0x002A # comparator match address bits 15:8
DBGXAL_addr  = 0x002B # comparator match address bits 7:0

# CPU/MMC registers in the local register space.
PPAGE_addr   = 0x0015 # program page index register (MC9S12P128RMV1 §3.3.2.3; GDB's "page")

# S12FTMRC flash module registers (local register space; MC9S12P128RMV1 §13.3). Program and erase
# run through the memory-controller command interface at these registers, not by direct writes.
FCLKDIV_addr = 0x0100 # clock divider: FDIVLD (0x80), FDIVLCK (0x40), FDIV[5:0]
FCCOBIX_addr = 0x0102 # FCCOB parameter index (0..5)
FSTAT_addr   = 0x0106 # CCIF (0x80), ACCERR (0x20), FPVIOL (0x10), MGBUSY (0x08), MGSTAT[1:0]
DFPROT_addr  = 0x0109 # D-flash protection: DPOPEN (0x80, 1 = unprotected), DPS[3:0]
FCCOBHI_addr = 0x010A # FCCOB high byte of the word at the current index (word-writable as 0x010A)

FCLKDIV_FDIVLD = 0x80
FSTAT_CCIF     = 0x80
FSTAT_ACCERR   = 0x20
FSTAT_FPVIOL   = 0x10
FSTAT_MGSTAT   = 0x03
DFPROT_DPOPEN  = 0x80

# D-flash geometry (MC9S12P128): global 0x0_4400..0x0_53FF, 4 KB. Erased a 256-byte sector (four
# 64-byte rows) at a time, programmed up to four words at a time, word-aligned; a word must be in
# the erased state (0xFFFF) before it is programmed.
DFLASH_GLOBAL_BASE = 0x4400
DFLASH_SIZE        = 0x1000
DFLASH_SECTOR      = 0x100
DFLASH_PROG_WORDS  = 4
FCMD_PROGRAM_DFLASH      = 0x11
FCMD_ERASE_DFLASH_SECTOR = 0x12

STOP_LENGTH = 2 # the CPU12 STOP instruction is the two-byte opcode 18 3E

# GDB's m68hc12 support, when the executable is flagged E_M68HC12_BANKS, works in 32-bit addresses
# and shows the 0x8000..0xBFFF window at page P as 0x1000000 + (P << 14) + offset -- that is, the
# banked address of a paged location is this base plus its 18-bit global address. Addresses below
# 0x10000 remain CPU local addresses (gdb/m68hc11-tdep.c, m68hc11_pseudo_register_read).
GDB_BANKED_BASE = 0x1000000
GLOBAL_SIZE     = 0x40000

DBGC1_ARM      = 0x80
DBGC1_TRIG     = 0x40
DBGC1_BDM      = 0x10
DBGC1_DBGBRK   = 0x08
DBGACTL_TAG    = 0x20
DBGACTL_COMPE  = 0x01
DBGTCR_TSOURCE = 0x40
DBGTCR_TALIGN  = 0x01

_DBG_COMPARATORS = 3 # comparators A, B, C -> up to three hardware instruction breakpoints


def local_to_global(address: int, ppage: int = 0) -> int:
    """Translate a 16-bit CPU local address to the 18-bit global address the DBG comparators match.

    Follows the S12P map (MC9S12P128RMV1 Table 1-3, Figure 1-2) for the 6 KB-RAM derivatives
    (MC9S12P96/P128, RAM_LOW = 0x2800): registers and RAM map one to one, D-flash sits 0x4000
    higher, the unpaged P-flash windows are in the top 64 KB of the global map, and the
    0x8000..0xBFFF window is whichever 16 KB page PPAGE selects. ``ppage`` is only consulted for an
    address in that window.
    """
    if not 0 <= address <= 0xFFFF:
        raise ValueError(f"local address {address:#x} is not 16-bit")
    if address < 0x0400:            # registers
        return address
    if address < 0x1400:            # D-flash, global 0x0_4400..0x0_53FF
        return address + 0x4000
    if address < 0x2800:            # unpaged P-flash, global 0x3_1400..0x3_27FF
        return 0x30000 | address
    if address < 0x4000:            # RAM
        return address
    if 0x8000 <= address < 0xC000:  # paged P-flash window
        return ((ppage & 0x0F) << 14) | (address & 0x3FFF)
    return 0x30000 | address        # unpaged P-flash 0x4000..0x7FFF and 0xC000..0xFFFF


class TraceMode(py_enum.IntEnum):
    """S12S DBG trace modes; see MC9S12P128RMV1 Table 6-8."""

    NORMAL  = 0 # change-of-flow addresses (source and destination)
    LOOP1   = 1 # like Normal but consecutive duplicate source addresses are suppressed
    DETAIL  = 2 # address and data of every memory/register access (half the entries)
    PURE_PC = 3 # the PC of every executed instruction, compressed


def decode_change_of_flow(lines: list[int]) -> list[dict]:
    """Decode Normal/Loop1 trace lines into change-of-flow program-counter entries.

    Each 20-bit line is one address: PC[15:0] in fields 1:0 and PC[17:16] plus the source/vector
    information bits in field 2; see MC9S12P128RMV1 §6.4.5.3.
    """
    entries = []
    for line in lines:
        field2 = (line >> 16) & 0xF
        entries.append({
            "pc":  ((field2 & 0x3) << 16) | (line & 0xFFFF),
            "csd": bool(field2 & 0x8), # destination (vs source) address
            "cva": bool(field2 & 0x4), # vector address
        })
    return entries


def decode_pure_pc(lines: list[int], *, tbf: bool = False) -> list[int]:
    """Decode Compressed Pure PC trace lines into the sequence of executed PC addresses.

    A base line (field 3 = 00) carries a full 18-bit PC; subsequent lines carry 1..3 six-bit
    increments relative to the base's 64-address range; see MC9S12P128RMV1 §6.4.5.4 Table 6-41.
    After a rollover (``tbf``) the oldest base may have been overwritten, so increments seen before
    the first base are dropped, as the reference manual prescribes.
    """
    pcs = []
    base_zero = None
    for line in lines:
        inf = (line >> 18) & 0x3
        if inf == 0b00:
            base = line & 0x3FFFF
            base_zero = base & 0x3FFC0 # low six bits form the increment range
            pcs.append(base)
        elif base_zero is not None:
            fields = [line & 0x3F, (line >> 6) & 0x3F, (line >> 12) & 0x3F]
            count = {0b01: 1, 0b10: 2, 0b11: 3}[inf]
            for inc in fields[:count]:
                pcs.append(base_zero | inc)
    return pcs


# Completion delays used when the hardware handshake (ACK) is disabled, in target clock cycles.
# The S12 reference quotes these in *bus* clocks (150 for a hardware access, 48/36 for firmware
# read/write, 76 for GO/TRACE1); the bus clock is a few times the BDM clock, so counting a
# generous number of BDM cycles covers them without needing to know the bus frequency.
_DELAY_HW       = 512
_DELAY_FW_READ  = 128
_DELAY_FW_WRITE = 96
_DELAY_RUN      = 128


class S12Error(GlasgowAppletError):
    pass


class BDMStatus(int):
    """Contents of the S12SBDM status register (BDMSTS); see MC9S12P128RMV1 §5.3.2.1."""

    ENBDM  = 0x80
    BDMACT = 0x40
    SDV    = 0x10
    TRACE  = 0x08
    UNSEC  = 0x02

    @property
    def enbdm(self) -> bool:
        return bool(self & self.ENBDM)

    @property
    def bdmact(self) -> bool:
        return bool(self & self.BDMACT)

    @property
    def sdv(self) -> bool:
        return bool(self & self.SDV)

    @property
    def trace(self) -> bool:
        return bool(self & self.TRACE)

    @property
    def unsec(self) -> bool:
        return bool(self & self.UNSEC)

    def __str__(self):
        flags = [name for name in ("ENBDM", "BDMACT", "SDV", "TRACE", "UNSEC")
                 if self & getattr(self, name)]
        return f"{int(self):#04x} [{' '.join(flags) or '-'}]"


class _HW(py_enum.IntEnum):
    """S12SBDM hardware command opcodes; see MC9S12P128RMV1 Table 5-4."""

    BACKGROUND    = 0x90
    ACK_ENABLE    = 0xD5
    ACK_DISABLE   = 0xD6
    READ_BD_BYTE  = 0xE4
    READ_BYTE     = 0xE0
    READ_WORD     = 0xE8
    WRITE_BD_BYTE = 0xC4
    WRITE_BYTE    = 0xC0
    WRITE_WORD    = 0xC8


class _FW(py_enum.IntEnum):
    """S12SBDM standard firmware command opcodes; see MC9S12P128RMV1 Table 5-5."""

    READ_NEXT = 0x62
    READ_PC   = 0x63
    READ_D    = 0x64
    READ_X    = 0x65
    READ_Y    = 0x66
    READ_SP   = 0x67
    WRITE_NEXT = 0x42
    WRITE_PC   = 0x43
    WRITE_D    = 0x44
    WRITE_X    = 0x45
    WRITE_Y    = 0x46
    WRITE_SP   = 0x47
    GO        = 0x08
    GO_UNTIL  = 0x0C
    TRACE1    = 0x10


class DebugS12Interface(GDBRemote):
    def __init__(self, logger: glasgow_logging.Logger, assembly: AbstractAssembly, *,
                 bkgd: GlasgowPin, reset: GlasgowPin | None = None):
        self._logger = logger
        self._level  = glasgow_logging.DEBUG if self._logger.name == __name__ \
            else glasgow_logging.TRACE

        # BKGD has an on-chip pullup on the target, but holding it high here too keeps the line
        # defined when no target is attached.
        assembly.use_pulls({bkgd: "high"})
        if reset is not None:
            assembly.use_pulls({reset: "high"})
        ports = assembly.add_port_group(bkgd=bkgd, reset=reset)
        component = assembly.add_submodule(
            BackgroundDebugComponent(ports, sys_clk_period=assembly.sys_clk_period))
        self._pipe = assembly.add_inout_pipe(component.o_stream, component.i_stream)
        self._link_lock = asyncio.Lock() # one BDM transaction on the pipe at a time; see _exec
        self._sys_clk_period = assembly.sys_clk_period
        self._has_reset = reset is not None
        self._divisor = None
        self._ack = True # use the hardware handshake unless ack_disable() is called
        self._stop_sites: list[int] = [] # global addresses of STOP instructions to step over
        self.stops_skipped = 0           # how many times a STOP site has been stepped over
        self.resets_recovered = 0        # how many target resets a run has re-armed after

        # GDB server state; see the "GDB remote protocol" section below.
        self._gdb_halted   = True
        self._gdb_breakpts = [None] * _DBG_COMPARATORS # comparator slot -> match address
        self._armed_breakpts: list[int] = [] # global addresses of the breakpoints last armed
        self._dbg_loaded: tuple | None = None # comparator contents as last loaded, if still valid

    def _log(self, message: str, *args):
        self._logger.log(self._level, "S12: " + message, *args)

    @property
    def bdc_clock_period(self) -> float | None:
        """Period of the target BDM clock, in seconds, or :py:`None` if :meth:`sync` has not run."""
        if self._divisor is None:
            return None
        return self._divisor * self._sys_clk_period

    # === Link layer ===

    async def _exec(self, seq: bytes, recv_len: int) -> bytes:
        # A sequence and its reply are one transaction. Once the sequence is sent, its reply arrives
        # whether or not anything still waits for it, and left in the pipe it would be taken for the
        # reply to the next sequence, shifting every reply after it. A cancellation (a debugger
        # interrupt or disconnect, Ctrl-C) is therefore held until the transaction in progress has
        # finished, and the lock keeps a transaction issued meanwhile from overlapping it. The wait
        # is bounded: the gateware answers every sequence within its ACK timeout.
        transaction = asyncio.ensure_future(self._transact(seq, recv_len))
        try:
            return await asyncio.shield(transaction)
        except asyncio.CancelledError:
            while not transaction.done():
                try:
                    await asyncio.wait([transaction])
                except asyncio.CancelledError:
                    pass
            if not transaction.cancelled():
                transaction.exception() # retrieved, so a failure is not reported as unhandled
            raise

    async def _transact(self, seq: bytes, recv_len: int) -> bytes:
        async with self._link_lock:
            await self._pipe.send(seq)
            await self._pipe.flush()
            if recv_len == 0:
                return b""
            return bytes(await self._pipe.recv(recv_len))

    def _wait(self, cycles: int) -> tuple[bytes, int]:
        """Encode the per-command completion wait, returning its ops and response-byte count."""
        if self._ack:
            return bytes([Command.AwaitAck.value]), 1
        return struct.pack("<BH", Command.Delay.value, cycles), 0

    def _check_ack(self, byte: int):
        if not byte:
            raise S12Error("no ACK pulse from target within the timeout; the command may not have "
                           "completed (the target may be in STOP or WAIT mode, have reset, or have "
                           "lost power)")

    async def sync(self) -> float:
        """Determine the target BDM communication speed.

        Drives the SYNC request and measures the target's 128-cycle response pulse, then configures
        the gateware bit timing to match. Returns the recovered BDM clock frequency, in Hz.
        """
        count, = struct.unpack("<H", await self._exec(bytes([Command.Sync.value]), 2))
        if count == 0:
            raise S12Error("no SYNC response from target; check BKGD wiring and target power")
        if count == 0xFFFF:
            raise S12Error("SYNC response too long to measure; target clock is implausibly slow")
        divisor = max(1, round(count / 128))
        self._divisor = divisor
        await self._exec(struct.pack("<BH", Command.SetDivisor.value, divisor), 0)
        frequency = 1.0 / (divisor * self._sys_clk_period)
        self._log(f"sync count={count} divisor={divisor} freq={frequency/1e6:.3f}MHz")
        return frequency

    def _require_sync(self):
        if self._divisor is None:
            raise S12Error("BDM bit timing is not configured; call sync() first")

    async def ack_enable(self):
        """Enable the hardware handshake protocol, so completion is signalled by an ACK pulse."""
        # Issue the command itself with a fixed delay, since ACK is not yet known to be on.
        self._ack = False
        await self._exec(bytes([Command.Transmit.value, _HW.ACK_ENABLE]) +
                         struct.pack("<BH", Command.Delay.value, _DELAY_RUN), 0)
        self._ack = True
        self._log("ACK handshake enabled")

    async def ack_disable(self):
        """Disable the hardware handshake protocol and use fixed delays instead."""
        await self._exec(bytes([Command.Transmit.value, _HW.ACK_DISABLE]) +
                         struct.pack("<BH", Command.Delay.value, _DELAY_RUN), 0)
        self._ack = False
        self._log("ACK handshake disabled")

    # === Hardware commands (memory and BDM registers) ===

    async def _hw_read(self, opcode: int, address: int) -> int:
        """Issue a 16-bit hardware read and return the word."""
        self._require_sync()
        seq = bytes([Command.Transmit.value, opcode,
                     Command.Transmit.value, (address >> 8) & 0xFF,
                     Command.Transmit.value, address & 0xFF])
        wait, ackn = self._wait(_DELAY_HW)
        seq += wait + bytes([Command.Receive.value, Command.Receive.value])
        data = await self._exec(seq, ackn + 2)
        if ackn:
            self._check_ack(data[0])
            data = data[1:]
        return (data[0] << 8) | data[1]

    async def _hw_write(self, opcode: int, address: int, word: int):
        """Issue a 16-bit hardware write."""
        self._require_sync()
        seq = bytes([Command.Transmit.value, opcode,
                     Command.Transmit.value, (address >> 8) & 0xFF,
                     Command.Transmit.value, address & 0xFF,
                     Command.Transmit.value, (word >> 8) & 0xFF,
                     Command.Transmit.value, word & 0xFF])
        wait, ackn = self._wait(_DELAY_HW)
        seq += wait
        data = await self._exec(seq, ackn)
        if ackn:
            self._check_ack(data[0])

    @staticmethod
    def _byte_of_word(address: int, word: int) -> int:
        # An even address presents its byte in the high half, an odd address in the low half.
        return (word >> 8) & 0xFF if (address & 1) == 0 else word & 0xFF

    @staticmethod
    def _word_for_byte(address: int, value: int) -> int:
        # Place the byte in the half the address selects; the other half is a don't-care.
        return (value << 8) | 0xFF if (address & 1) == 0 else 0xFF00 | value

    async def read_byte(self, address: int) -> int:
        word = await self._hw_read(_HW.READ_BYTE, address)
        value = self._byte_of_word(address, word)
        self._log(f"read {address:#06x}={value:#04x}")
        return value

    async def write_byte(self, address: int, value: int):
        assert value in range(0x100)
        self._log(f"write {address:#06x}={value:#04x}")
        await self._hw_write(_HW.WRITE_BYTE, address, self._word_for_byte(address, value))

    async def read(self, address: int, length: int) -> bytes:
        """Read ``length`` bytes of target memory starting at a 16-bit local ``address``."""
        self._log(f"read {address:#06x} length={length}")
        out = bytearray()
        addr, remaining = address, length
        if (addr & 1) and remaining:
            out.append(await self.read_byte(addr))
            addr += 1
            remaining -= 1
        while remaining >= 2:
            word = await self._hw_read(_HW.READ_WORD, addr)
            out += bytes([(word >> 8) & 0xFF, word & 0xFF])
            addr += 2
            remaining -= 2
        if remaining:
            out.append(await self.read_byte(addr))
        return bytes(out)

    async def write(self, address: int, data: bytes):
        """Write ``data`` to target memory (RAM or registers) starting at ``address``."""
        self._log(f"write {address:#06x} length={len(data)}")
        addr, offset = address, 0
        if (addr & 1) and offset < len(data):
            await self.write_byte(addr, data[offset])
            addr += 1
            offset += 1
        while len(data) - offset >= 2:
            await self._hw_write(_HW.WRITE_WORD, addr, (data[offset] << 8) | data[offset + 1])
            addr += 2
            offset += 2
        if offset < len(data):
            await self.write_byte(addr, data[offset])

    async def read_bd_byte(self, address: int) -> int:
        word = await self._hw_read(_HW.READ_BD_BYTE, address)
        return self._byte_of_word(address, word)

    async def write_bd_byte(self, address: int, value: int):
        await self._hw_write(_HW.WRITE_BD_BYTE, address, self._word_for_byte(address, value))

    # === Global (paged) memory ===

    async def read_global(self, global_address: int, length: int) -> bytes:
        """Read ``length`` bytes of the 18-bit global map using the BDM program page register.

        Redirects the 0x8000..0xBFFF hardware-access window to each 16 KB global page in turn, so
        the full 256 KB space (all flash pages) is reachable without disturbing the target's own
        PPAGE. The previous BDMPPR value is restored afterwards.
        """
        self._log(f"read global {global_address:#08x} length={length}")
        out = bytearray()
        addr, remaining = global_address, length
        saved = await self.read_bd_byte(BDMPPR_addr)
        try:
            while remaining:
                page = (addr >> 14) & 0x0F
                offset = addr & 0x3FFF
                chunk = min(remaining, 0x4000 - offset)
                await self.write_bd_byte(BDMPPR_addr, 0x80 | page) # BPAE | page
                out += await self.read(0x8000 + offset, chunk)
                addr += chunk
                remaining -= chunk
        finally:
            await self.write_bd_byte(BDMPPR_addr, saved)
        return bytes(out)

    # === D-Flash programming (S12FTMRC) ===
    #
    # The flash array is not written by direct memory writes: each program or erase is a
    # memory-controller command. Load the FCCOB parameter words (an index register selects each),
    # launch by writing 1 to CCIF, then poll CCIF for completion and read back the error flags. The
    # command timebase is the flash clock, divided from the bus clock to about 1 MHz by FCLKDIV,
    # which must be set once after each reset. A running target's firmware has already set it to
    # match the live bus clock, so it is reused when present; after a reset straight into BDM it is
    # unset and the bus clock must be supplied. D-flash is erased a 256-byte sector at a time and
    # programmed up to four words at a time, word-aligned, each word erased (0xFFFF) beforehand.

    @staticmethod
    def _fdiv_for_bus_clock(bus_clock_mhz: float) -> int:
        # RM Table 13-7: FDIV divides the bus clock to the ~1 MHz flash timebase. Row n covers up to
        # (n + 1.6) MHz inclusive, so FDIV is the smallest n with (n + 1.6) >= the bus clock. Work
        # in integer tenths of a MHz, so a boundary like 16.6 is not lost to float representation.
        if bus_clock_mhz < 1.0:
            raise S12Error("the bus clock must be at least 1 MHz to program or erase flash")
        tenths = round(bus_clock_mhz * 10)
        fdiv = max(0, (tenths - 17) // 10 + 1)
        if fdiv > 0x3F:
            raise S12Error("the bus clock is above 64.6 MHz, too high for the flash timebase")
        return fdiv

    async def flash_prepare(self, bus_clock_mhz: float | None = None):
        """Ensure the flash clock divider is set, as program and erase timing depend on it.

        The divider the target firmware already programmed matches the running bus clock and is
        reused; after a reset into BDM the firmware has not run, so ``bus_clock_mhz`` is required.
        """
        fclkdiv = await self.read_byte(FCLKDIV_addr)
        if fclkdiv & FCLKDIV_FDIVLD:
            self._log(f"flash clock divider already set (FCLKDIV={fclkdiv:#04x})")
            return
        if bus_clock_mhz is None:
            raise S12Error("the flash clock divider is unset: the target was reset into BDM and "
                           "its firmware never ran. Pass the target bus clock with --bus-clock, "
                           "or attach to a running target, whose firmware sets the divider")
        fdiv = self._fdiv_for_bus_clock(bus_clock_mhz)
        await self.write_byte(FCLKDIV_addr, fdiv)
        fclkdiv = await self.read_byte(FCLKDIV_addr)
        if not (fclkdiv & FCLKDIV_FDIVLD) or (fclkdiv & 0x3F) != fdiv:
            raise S12Error(f"could not set the flash clock divider (FCLKDIV read back "
                           f"{fclkdiv:#04x}); it may be locked (FDIVLCK)")
        self._log(f"set flash clock divider FDIV={fdiv:#04x} for a {bus_clock_mhz:g} MHz bus")

    async def dflash_writable(self) -> bool:
        """Whether D-flash program/erase is unprotected (DPOPEN set in DFPROT)."""
        return bool(await self.read_byte(DFPROT_addr) & DFPROT_DPOPEN)

    async def _flash_wait_ready(self, timeout: float = 2.0) -> int:
        """Poll FSTAT until the memory controller is idle (CCIF set); return the FSTAT value."""
        deadline = time.monotonic() + timeout
        while True:
            stat = await self.read_byte(FSTAT_addr)
            if stat & FSTAT_CCIF:
                return stat
            if time.monotonic() > deadline:
                raise S12Error("the flash command did not complete (CCIF stayed clear); the clock "
                               "divider may be wrong, or the target has no running bus clock")

    async def _flash_command(self, params: list[int]):
        """Run one memory-controller command; ``params`` are the FCCOB words from index 0 up."""
        stat = await self._flash_wait_ready()
        if stat & (FSTAT_ACCERR | FSTAT_FPVIOL):
            await self.write_byte(FSTAT_addr, FSTAT_ACCERR | FSTAT_FPVIOL) # write 1 to clear
        for index, word in enumerate(params):
            await self.write_byte(FCCOBIX_addr, index)
            await self.write(FCCOBHI_addr, bytes([(word >> 8) & 0xFF, word & 0xFF]))
        await self.write_byte(FSTAT_addr, FSTAT_CCIF) # launch: writing 1 to CCIF clears it to 0
        stat = await self._flash_wait_ready()
        if stat & FSTAT_ACCERR:
            raise S12Error("flash access error (ACCERR): a bad command, address or alignment, or "
                           "the clock divider was never set")
        if stat & FSTAT_FPVIOL:
            raise S12Error("flash protection violation (FPVIOL): this D-flash area is protected "
                           "(DPOPEN clear); protection cannot be lifted without a reset")
        if stat & FSTAT_MGSTAT:
            raise S12Error(f"flash verify failed (MGSTAT={stat & FSTAT_MGSTAT}): the cells did not "
                           f"reach the target state -- erase before programming; a worn or failing "
                           f"sector also shows here")

    def _dflash_global(self, address: int) -> int:
        """Map a D-flash address given as local (0x0400..0x13FF) or global (0x4400..0x53FF)."""
        if DFLASH_GLOBAL_BASE <= address < DFLASH_GLOBAL_BASE + DFLASH_SIZE:
            return address
        if 0x0400 <= address < 0x1400:
            return address + 0x4000
        raise S12Error(f"{address:#x} is not in the D-flash (local 0x0400..0x13FF or global "
                       f"0x4400..0x53FF)")

    async def erase_dflash(self, address: int, length: int) -> int:
        """Erase every 256-byte D-flash sector touching ``length`` bytes from ``address``.

        Erase granularity is a whole sector, so a range not aligned to 256 bytes still clears the
        surrounding sector(s). ``address`` is local or global. Returns the number of sectors erased.
        """
        if length < 1:
            raise S12Error("the erase length must be at least one byte")
        start = self._dflash_global(address)
        last = self._dflash_global(address + length - 1)
        sec_start = start & ~(DFLASH_SECTOR - 1)
        sec_end = (last & ~(DFLASH_SECTOR - 1)) + DFLASH_SECTOR
        for sector in range(sec_start, sec_end, DFLASH_SECTOR):
            self._log(f"erase D-flash sector at global {sector:#07x}")
            await self._flash_command([
                (FCMD_ERASE_DFLASH_SECTOR << 8) | ((sector >> 16) & 0x03),
                sector & 0xFFFF,
            ])
        return (sec_end - sec_start) // DFLASH_SECTOR

    async def program_dflash(self, address: int, data: bytes):
        """Program ``data`` into D-flash from ``address`` (local or global, word-aligned).

        Each targeted word must already be erased. Programs up to four words per command and never
        crosses an eight-byte phrase boundary, then reads the array back and confirms it took.
        """
        if not data:
            return
        start = self._dflash_global(address)
        self._dflash_global(address + len(data) - 1) # the final byte must also be in D-flash
        if start & 1:
            raise S12Error(f"D-flash programming must start on a word boundary; "
                           f"{address:#x} is odd")
        buf = bytearray(data)
        if len(buf) & 1:
            buf.append(0xFF) # pad an odd tail: the low half stays erased, so it is left unchanged
        offset = 0
        while offset < len(buf):
            global_addr = start + offset
            phrase_room = 8 - (global_addr & 7) # bytes to the next eight-byte phrase boundary
            words = min(DFLASH_PROG_WORDS, phrase_room // 2, (len(buf) - offset) // 2)
            params = [(FCMD_PROGRAM_DFLASH << 8) | ((global_addr >> 16) & 0x03),
                      global_addr & 0xFFFF]
            for word in range(words):
                params.append((buf[offset + 2 * word] << 8) | buf[offset + 2 * word + 1])
            self._log(f"program {words} word(s) at global {global_addr:#07x}")
            await self._flash_command(params)
            offset += 2 * words
        written = await self.read_global(start, len(data))
        if written != data:
            bad = next(i for i in range(len(data)) if written[i] != data[i])
            raise S12Error(f"D-flash verify failed at global {start + bad:#07x}: wrote "
                           f"{data[bad]:#04x}, read {written[bad]:#04x}")

    # === BDM status and activation ===

    async def read_status(self) -> BDMStatus:
        status = BDMStatus(await self.read_bd_byte(BDMSTS_addr))
        self._log(f"read status={status}")
        return status

    async def write_status(self, value: int):
        self._log(f"write status={BDMStatus(value)}")
        await self.write_bd_byte(BDMSTS_addr, value)

    async def background(self):
        """Request entry into active background mode (halt). Requires ENBDM set."""
        self._log("background")
        wait, ackn = self._wait(_DELAY_RUN)
        data = await self._exec(bytes([Command.Transmit.value, _HW.BACKGROUND]) + wait, ackn)
        if ackn:
            self._check_ack(data[0])

    async def enable_bdm(self):
        """Enable active background mode and halt the target."""
        status = await self.read_status()
        if not status.enbdm:
            await self.write_status(status | BDMStatus.ENBDM)
        if not (await self.read_status()).bdmact:
            await self.background()

    async def _require_active(self):
        if not (await self.read_status()).bdmact:
            raise S12Error("target is not in active background mode; use `halt` first")

    async def is_halted(self) -> bool:
        """Return whether the target is in active background mode, tolerating a corrupted read.

        While the target program reprograms its PLL the BDM clock wanders as the loop relocks, and
        a status read in that window can come back bit-slipped (0x80 ENBDM read as 0x40 BDMACT has
        been seen on silicon). A halt is only reported when two consecutive reads agree and are
        self-consistent (BDMACT cannot be set without ENBDM), so one bad read cannot be mistaken
        for one.
        """
        first = await self.read_status()
        if not (first.bdmact and first.enbdm):
            return False
        second = await self.read_status()
        return second.bdmact and second.enbdm

    async def _relink(self) -> str:
        """Re-establish the link after a missed ACK, and say what had happened to it.

        ``"lost"``: SYNC goes unanswered, so the BDM clock is stopped -- the target executed STOP
        or lost power. ``"reset"``: the target answers but ENBDM is clear, which only a reset does
        (a reset also disarms the DBG module and turns the ACK handshake off; waking from STOP turns
        the handshake off too, but leaves ENBDM alone). ``"ok"``: the link only needed retiming.
        """
        try:
            await self.sync()
        except S12Error:
            return "lost"
        if self._ack:
            await self.ack_enable()
        if (await self.read_status()).enbdm:
            return "ok"
        self._dbg_loaded = None
        return "reset"

    async def wait_halted(self, timeout: float | None = None, *, rearm: bool = False) -> bool:
        """Poll until the running target halts. Returns :py:`False` if ``timeout`` expires first.

        A missed ACK is followed at once by a SYNC to find out why (see :meth:`_relink`). A link
        that only needed retiming is simply polled again. A target that has reset is, with
        ``rearm``, halted and resumed with the STOP sites and breakpoints armed again before its
        program gets far -- the keylock firmware this was brought up on reaches its STOP 0.55 s
        after a reset, and without its STOP site armed it would go dark -- and is otherwise
        reported. Only a sustained silence, where not even SYNC is answered, ends the wait with an
        error. 10 ms per poll is well below human reaction time and costs one or two USB round
        trips.
        """
        loop = asyncio.get_running_loop()
        deadline = None if timeout is None else loop.time() + timeout
        lost_since = None
        while deadline is None or loop.time() < deadline:
            await asyncio.sleep(0.01)
            try:
                if await self.is_halted():
                    return True
                lost_since = None
                continue
            except S12Error:
                pass
            try:
                state = await self._relink()
            except S12Error:
                state = "lost"
            if state == "reset":
                if not rearm:
                    raise S12Error("target reset while running")
                self.resets_recovered += 1
                self._logger.warning("target reset while running; halting it and re-arming "
                                     "STOP sites and breakpoints (reset #%d)",
                                     self.resets_recovered)
                await self.enable_bdm()
                await self.resume()
                lost_since = None
            elif state == "ok":
                lost_since = None
            else:
                now = loop.time()
                if lost_since is None:
                    lost_since = now
                elif now - lost_since > 1.0:
                    raise S12Error(
                        "target stopped responding while running and does not answer SYNC, so "
                        "its BDM clock is stopped: it has executed STOP (use --skip-stop ADDRESS "
                        "to step over the STOP instruction) or lost power; reset the target to "
                        "regain control")
        return False

    # === Firmware commands (CPU registers and run control) ===

    async def _fw_read(self, opcode: int) -> int:
        seq = bytes([Command.Transmit.value, opcode])
        wait, ackn = self._wait(_DELAY_FW_READ)
        seq += wait + bytes([Command.Receive.value, Command.Receive.value])
        data = await self._exec(seq, ackn + 2)
        if ackn:
            self._check_ack(data[0])
            data = data[1:]
        return (data[0] << 8) | data[1]

    async def _fw_write(self, opcode: int, word: int):
        seq = bytes([Command.Transmit.value, opcode,
                     Command.Transmit.value, (word >> 8) & 0xFF,
                     Command.Transmit.value, word & 0xFF])
        wait, ackn = self._wait(_DELAY_FW_WRITE)
        seq += wait
        data = await self._exec(seq, ackn)
        if ackn:
            self._check_ack(data[0])

    async def read_pc(self) -> int:
        return await self._fw_read(_FW.READ_PC)

    async def read_d(self) -> int:
        return await self._fw_read(_FW.READ_D)

    async def read_x(self) -> int:
        return await self._fw_read(_FW.READ_X)

    async def read_y(self) -> int:
        return await self._fw_read(_FW.READ_Y)

    async def read_sp(self) -> int:
        return await self._fw_read(_FW.READ_SP)

    async def write_pc(self, value: int):
        await self._fw_write(_FW.WRITE_PC, value)

    async def write_d(self, value: int):
        await self._fw_write(_FW.WRITE_D, value)

    async def write_x(self, value: int):
        await self._fw_write(_FW.WRITE_X, value)

    async def write_y(self, value: int):
        await self._fw_write(_FW.WRITE_Y, value)

    async def write_sp(self, value: int):
        await self._fw_write(_FW.WRITE_SP, value)

    async def read_ccr(self) -> int:
        # CCR has no firmware opcode; it lives in the BDMCCR holding register.
        return await self.read_bd_byte(BDMCCR_addr)

    async def write_ccr(self, value: int):
        await self.write_bd_byte(BDMCCR_addr, value)

    async def read_registers(self) -> dict[str, int]:
        """Read all CPU registers. Requires active background mode."""
        await self._require_active()
        return {
            "PC":  await self.read_pc(),
            "D":   await self.read_d(),
            "X":   await self.read_x(),
            "Y":   await self.read_y(),
            "SP":  await self.read_sp(),
            "CCR": await self.read_ccr(),
        }

    async def go(self):
        """Resume execution of the user program.

        This does not arm the DBG module; use :meth:`resume` to run with breakpoints and STOP
        sites in effect.
        """
        await self._require_active()
        self._log("go")
        wait, ackn = self._wait(_DELAY_RUN)
        data = await self._exec(bytes([Command.Transmit.value, _FW.GO]) + wait, ackn)
        if ackn:
            self._check_ack(data[0])

    async def step(self) -> dict[str, int]:
        """Execute one instruction and return the CPU registers at the resulting PC.

        A STOP site (see :meth:`set_stop_sites`) is stepped over without executing it, since
        tracing a STOP would stop the BDM clock and drop the link.
        """
        await self._require_active()
        if await self._skip_stop_at_pc(report_breakpoints=False):
            return await self.read_registers()
        self._log("trace1")
        wait, ackn = self._wait(_DELAY_RUN)
        data = await self._exec(bytes([Command.Transmit.value, _FW.TRACE1]) + wait, ackn)
        if ackn:
            self._check_ack(data[0])
        return await self.read_registers()

    # === Target control ===

    async def set_reset(self, asserted: bool):
        """Drive the target RESET pin low, or release it."""
        if not self._has_reset:
            raise S12Error("no RESET pin was assigned; pass --reset to use target reset")
        await self._exec(bytes([Command.SetReset.value, 0 if asserted else 1]), 0)

    async def set_bkgd(self, level: int | None):
        """Hold BKGD at ``level`` (0 or 1), or release it if ``level`` is :py:`None`."""
        await self._exec(bytes([Command.SetBkgd.value, 2 if level is None else level]), 0)

    async def reset_into_bdm(self):
        """Reset the target into active background mode.

        Holds BKGD low across the rising edge of RESET, which selects special single-chip mode, in
        which background debug is enabled and active out of reset. This is the way to gain control
        of a target whose flash is blank or whose program does not enable the BDM.

        Out of reset the CPU is parked in the BDM firmware ROM (PC in 0xFF00..), not at the
        application entry, so a bare ``go`` would resume the firmware rather than boot the program.
        Load the reset vector (the word at 0xFFFE) into PC so that ``go``/``step`` begins the user
        program at its first instruction. An erased vector (0xFFFF, i.e. blank flash) is left alone,
        since there is no application to enter.

        The target's ACK handshake is off coming out of reset, so enable it before the vector load:
        ACK is the reliable completion mechanism, and the load must read memory and write PC before
        the applet has had a chance to configure the handshake. A caller that wants fixed delays can
        still switch the handshake off afterwards.
        """
        if not self._has_reset:
            raise S12Error("no RESET pin was assigned; pass --reset to use target reset")
        self._log("reset into BDM")
        self._dbg_loaded = None # reset clears the DBG module
        await self.set_bkgd(0)
        await self.set_reset(True)
        await asyncio.sleep(0.01)
        await self.set_reset(False)
        await asyncio.sleep(0.01)
        await self.set_bkgd(None)
        await asyncio.sleep(0.001)
        await self.sync()
        await self.ack_enable()
        vector = await self.read(0xFFFE, 2)
        reset_pc = (vector[0] << 8) | vector[1]
        if reset_pc == 0xFFFF:
            self._log("reset vector is erased (0xFFFF); leaving PC parked in BDM firmware")
        else:
            await self.write_pc(reset_pc)
            self._log(f"loaded reset vector: PC={reset_pc:#06x}")

    async def reset_into_user(self):
        """Reset the target into the normal user program."""
        if not self._has_reset:
            raise S12Error("no RESET pin was assigned; pass --reset to use target reset")
        self._log("reset into user mode")
        self._dbg_loaded = None # reset clears the DBG module
        await self.set_bkgd(None)
        await self.set_reset(True)
        await asyncio.sleep(0.01)
        await self.set_reset(False)
        await asyncio.sleep(0.01)

    # === Hardware breakpoints and STOP sites (S12S DBG module) ===
    #
    # A STOP instruction stops the clocks the BDM runs on, so once the target executes one the link
    # is gone until an interrupt wakes it. Setting CCR.S (which turns STOP into a NOP) cannot
    # prevent this: S is set out of reset, so firmware that uses STOP must clear it itself, and
    # does so right before the STOP (the keylock firmware this was brought up on uses
    # `ANDCC #$7F; STOP`). Instead a STOP site takes one DBG comparator, tagged on the STOP opcode,
    # so the CPU halts into BDM before executing it; the host then moves PC past the two-byte
    # instruction and resumes. To the program this looks like a STOP that was woken at once. The
    # comparators left over are what GDB gets for hardware breakpoints.

    def set_stop_sites(self, addresses: list[int]):
        """Configure the STOP instructions to step over, as 18-bit global addresses.

        Each site takes one of the three DBG comparators away from hardware breakpoints. Must be
        called before any breakpoint is set.
        """
        sites = list(dict.fromkeys(addresses))
        if len(sites) > _DBG_COMPARATORS:
            raise S12Error(f"at most {_DBG_COMPARATORS} STOP sites can be skipped (one DBG "
                           f"comparator each); got {len(sites)}")
        if any(address is not None for address in self._gdb_breakpts):
            raise S12Error("STOP sites must be configured before any breakpoint is set")
        self._stop_sites = sites
        self._gdb_breakpts = [None] * (_DBG_COMPARATORS - len(sites))

    # Right around a STOP site the target firmware is switching its clock source (it drops to the
    # oscillator before STOP and returns to the PLL on wake), and a word received in that window
    # occasionally comes back slipped by one bit (seen on silicon: PC 0x9563 read as 0xCAB1, i.e.
    # shifted right with an idle 1 entering at the top). The values the skip decision rests on are
    # therefore read until two consecutive reads agree, and the PC write is read back.

    async def _read_stable(self, read, what: str) -> int:
        value = await read()
        for _ in range(4):
            again = await read()
            if again == value:
                return value
            value = again
        raise S12Error(f"repeated reads of {what} disagree; the BDM link is unreliable")

    async def _write_pc_verified(self, value: int):
        for _ in range(3):
            await self.write_pc(value)
            if await self.read_pc() == value:
                return
        raise S12Error(f"PC did not read back as {value:#06x}; the BDM link is unreliable")

    async def _global_pc(self) -> tuple[int, int]:
        """Return ``(local_pc, global_pc)`` for the halted CPU."""
        pc = await self._read_stable(self.read_pc, "PC")
        ppage = 0
        if 0x8000 <= pc < 0xC000:
            ppage = await self._read_stable(lambda: self.read_byte(PPAGE_addr), "PPAGE")
        return pc, local_to_global(pc, ppage)

    async def _skip_stop_at_pc(self, *, report_breakpoints: bool = True) -> bool:
        """If the halted CPU is at a STOP site, move PC past it and return :py:`True`.

        With ``report_breakpoints``, a site that also carries a debugger breakpoint is not skipped,
        so that a halt there reaches the debugger. A single step passes :py:`False`: it has to move
        past the STOP either way, and executing it would stop the BDM clock. (A debugger steps off
        a breakpoint before resuming from it, so this is the step that follows such a halt.)
        """
        if not self._stop_sites:
            return False
        pc, global_pc = await self._global_pc()
        self._log(f"halted at PC={pc:#06x} (global {global_pc:#07x})")
        if global_pc not in self._stop_sites:
            return False
        if report_breakpoints and global_pc in self._armed_breakpts:
            return False
        await self._write_pc_verified((pc + STOP_LENGTH) & 0xFFFF)
        self.stops_skipped += 1
        self._log(f"stepped over STOP at {global_pc:#07x} (#{self.stops_skipped})")
        return True

    async def resume(self):
        """Arm the DBG module with the STOP sites and breakpoints, then resume the target."""
        await self._dbg_program()
        await self.go()

    async def run_until_halt(self, timeout: float | None = None) -> bool:
        """Resume, stepping over STOP sites, until the target halts for any other reason.

        Returns :py:`False` if ``timeout`` expires first, leaving the target running with the DBG
        module armed. The timeout covers the whole run, STOP sites included. On a halt the module
        is disarmed.
        """
        loop = asyncio.get_running_loop()
        deadline = None if timeout is None else loop.time() + timeout
        await self.resume()
        while True:
            remaining = None if deadline is None else max(0.0, deadline - loop.time())
            if not await self.wait_halted(remaining, rearm=True):
                return False
            if not await self._skip_stop_at_pc():
                await self._dbg_disarm()
                return True
            await self.resume()

    async def _dbg_disarm(self):
        """Clear the ARM bit so the comparator and control registers become writable again."""
        await self.write_byte(DBGC1_addr, 0x00)

    async def _breakpoint_globals(self) -> list[int | None]:
        """The debugger breakpoints as global addresses, one per remaining comparator slot.

        A banked GDB address (see ``GDB_BANKED_BASE``) names its page and maps straight to the
        global address. An address below 0x10000 is a CPU local address and is translated; the
        paged window is then taken to mean the page currently in PPAGE. Anything else is already
        global.
        """
        ppage = None
        result = []
        for address in self._gdb_breakpts:
            if address is not None and address >= GDB_BANKED_BASE:
                address -= GDB_BANKED_BASE
            elif address is not None and address < 0x10000:
                if 0x8000 <= address < 0xC000 and ppage is None:
                    ppage = await self.read_byte(PPAGE_addr)
                address = local_to_global(address, ppage or 0)
            result.append(address)
        return result

    async def _dbg_program(self) -> bool:
        """Load the STOP sites and breakpoints into the comparators and arm the module.

        Each enabled comparator is set to tag the opcode at its (global) match address; a tag hit
        takes the single-state sequencer straight to its final state, which (with tracing
        disabled) raises a breakpoint into BDM before that instruction executes. Returns whether any
        comparator is active. The module must be disarmed before the comparator registers can be
        written, so this disarms first.

        A breakpoint hit only clears ARM; the comparators keep their contents. So when nothing has
        changed since the last load, as on every resume past a STOP site, only DBGC1 is rewritten,
        which keeps traffic down in the clock-switch window around a STOP.
        """
        breakpts = await self._breakpoint_globals()
        self._armed_breakpts = [address for address in breakpts if address is not None]
        comparators = tuple(self._stop_sites + breakpts)
        any_enabled = any(address is not None for address in comparators)
        if comparators == self._dbg_loaded:
            await self.write_byte(DBGC1_addr,
                DBGC1_ARM | DBGC1_BDM | DBGC1_DBGBRK if any_enabled else 0x00)
            return any_enabled
        self._dbg_loaded = None
        await self.write_byte(DBGC1_addr, 0x00)   # disarm; COMRV = 00
        await self.write_byte(DBGTCR_addr, 0x00)  # tracing off -> break immediately on final state
        await self.write_byte(DBGSCR_addr, 0x00)  # DBGSCR1: any match in State1 -> final state
        for slot, address in enumerate(comparators):
            await self.write_byte(DBGC1_addr, slot) # COMRV selects this comparator's window
            if address is None:
                await self.write_byte(DBGACTL_addr, 0x00) # COMPE = 0: comparator disabled
            else:
                await self.write_byte(DBGXAH_addr, (address >> 16) & 0x03)
                await self.write_byte(DBGXAM_addr, (address >> 8) & 0xFF)
                await self.write_byte(DBGXAL_addr, address & 0xFF)
                await self.write_byte(DBGACTL_addr, DBGACTL_COMPE | DBGACTL_TAG)
        await self.write_byte(DBGC1_addr, 0x00)   # COMRV back to 00
        self._dbg_loaded = comparators
        if any_enabled:
            await self.write_byte(DBGC1_addr, DBGC1_ARM | DBGC1_BDM | DBGC1_DBGBRK)
        return any_enabled

    # === Execution trace (S12S DBG module) ===

    async def trace_start(self, mode: TraceMode = TraceMode.NORMAL, *,
                          until: int | None = None):
        """Arm a tracing session and begin capturing.

        With ``until`` unset the trigger fires immediately (begin alignment), so the buffer fills
        with execution from the point the target next resumes. With ``until`` set, comparator A
        tags that address and the session uses end alignment, so the buffer holds the run-up to
        the first time execution reaches it. Either way a breakpoint into BDM is generated when the
        session completes, so the caller resumes the target and waits for it to halt.
        """
        begin = until is None
        self._dbg_loaded = None # the trace session reprograms DBGTCR and comparator A
        await self._dbg_disarm()
        await self.write_byte(DBGTCR_addr,
            DBGTCR_TSOURCE | (int(mode) << 2) | (DBGTCR_TALIGN if begin else 0))
        await self.write_byte(DBGSCR_addr, 0x00) # any match in State1 -> final state
        if until is not None:
            await self.write_byte(DBGC1_addr, 0x00) # COMRV = 00 (comparator A)
            await self.write_byte(DBGXAH_addr, (until >> 16) & 0x03)
            await self.write_byte(DBGXAM_addr, (until >> 8) & 0xFF)
            await self.write_byte(DBGXAL_addr, until & 0xFF)
            await self.write_byte(DBGACTL_addr, DBGACTL_COMPE | DBGACTL_TAG)
        armed = DBGC1_ARM | DBGC1_BDM | DBGC1_DBGBRK
        await self.write_byte(DBGC1_addr, armed)
        if begin:
            # Request an immediate trigger so storage starts at once under begin alignment.
            await self.write_byte(DBGC1_addr, armed | DBGC1_TRIG)

    async def trace_wait(self, timeout: float = 5.0) -> bool:
        """Poll until the target halts (the trace session completed). Returns whether it did."""
        return await self.wait_halted(timeout)

    async def trace_count(self) -> tuple[bool, int]:
        """Return ``(buffer_full, line_count)`` from the trace count register."""
        count = await self.read_byte(DBGCNT_addr)
        tbf = bool(count & 0x80)
        return tbf, (64 if tbf else (count & 0x3F))

    async def trace_read_raw(self) -> tuple[bool, list[int]]:
        """Read the raw 20-bit trace lines. The module must be halted; it is disarmed here.

        Each line is read as two aligned words through the DBGTB window: the first carries fields
        1:0 (the low 16 bits), the second carries field 2 in its low nibble. An aligned word write
        to DBGTB first unlocks the buffer and resets the read pointer to the oldest line.
        """
        await self._dbg_disarm()
        tbf, count = await self.trace_count()
        await self._hw_write(_HW.WRITE_WORD, DBGTBH_addr, 0x0000) # unlock + rewind pointer
        lines = []
        for _ in range(count):
            word0 = await self._hw_read(_HW.READ_WORD, DBGTBH_addr)
            word1 = await self._hw_read(_HW.READ_WORD, DBGTBH_addr)
            lines.append(((word1 & 0xF) << 16) | word0)
        return tbf, lines

    # === GDB remote protocol ===
    #
    # The `g`-packet layout matches GDB's own built-in m68hc12 register file (gdb/m68hc11-tdep.c),
    # verified against m68hc11-elf-gdb (GDB 18.1, `maint print remote-registers`):
    #
    #     nr 0 x(2) 1 d(2) 2 y(2) 3 sp(2) 4 pc(2) 5 a(1) 6 b(1) 7 ccr(1) 8 page(1)   = 14 bytes
    #
    # GDB's m68hc11/m68hc12 gdbarch does NOT honour target-supplied register descriptions ("Target-
    # supplied registers are not supported by the current architecture"), so we must serve exactly
    # this order and these widths; the target description below only selects the architecture, which
    # lets GDB pick its built-in register set without the user running `set architecture`. A and B
    # are the halves of D; `page` is the PPAGE register. The mixed 16-/8-bit widths are reported to
    # the GDB-remote layer through target_register_sizes().
    #
    # Breakpoints map onto the DBG module's three comparators, so this target offers three hardware
    # instruction breakpoints and declines software breakpoints (which would mean rewriting flash).

    _GDB_REGISTERS = [
        # (name, size in bytes), in GDB's m68hc12 `g`-packet order.
        ("x",    2),
        ("d",    2),
        ("y",    2),
        ("sp",   2),
        ("pc",   2),
        ("a",    1),
        ("b",    1),
        ("ccr",  1),
        ("page", 1),
    ]

    def gdb_log(self, level, message, *args):
        self._logger.log(level, "GDB: " + message, *args)

    def target_word_size(self) -> int:
        return 2

    def target_endianness(self) -> str:
        return "big"

    def target_triple(self) -> str:
        return "m68hc12-unknown-none-elf"

    def target_register_sizes(self) -> list[int]:
        return [size for _name, size in self._GDB_REGISTERS]

    def target_features(self) -> dict[str, bytes]:
        # Only the architecture is supplied: GDB's m68hc12 gdbarch ignores target-described
        # registers, so declaring them is pointless (and warns). Naming the architecture lets GDB
        # select its built-in m68hc12 register set automatically, so `set architecture` is optional.
        return {
            "target.xml": b"""
                <?xml version="1.0"?>
                <!DOCTYPE target SYSTEM "gdb-target.dtd">
                <target version="1.0">
                    <architecture>m68hc12</architecture>
                </target>
            """.strip()
        }

    def target_running(self) -> bool:
        return not self._gdb_halted

    async def target_stop(self):
        await self.enable_bdm()
        status = await self.read_status()
        if not status.bdmact:
            raise S12Error(f"target did not halt on request (status {status})")
        await self._dbg_disarm()
        self._gdb_halted = True

    async def target_continue(self):
        # The caller expects this to return only once the target has stopped again, and cancels it
        # if the debugger interrupts first. There is nothing to wait on but the BDM status, so this
        # polls (see wait_halted). A halt on a STOP site is stepped over without involving GDB.
        await self.resume()
        self._gdb_halted = False
        while True:
            await self.wait_halted(rearm=True)
            if not await self._skip_stop_at_pc():
                break
            await self.resume()
        await self._dbg_disarm()
        self._gdb_halted = True

    async def target_single_step(self):
        await self._dbg_disarm()
        await self.step()

    async def target_detach(self):
        for slot in range(len(self._gdb_breakpts)):
            self._gdb_breakpts[slot] = None
        await self._dbg_disarm()
        if self._gdb_halted:
            await self.go()
            self._gdb_halted = False

    async def target_get_registers(self) -> list[int]:
        # D is read once; A and B are its high and low halves, so they need no separate read.
        d = await self.read_d()
        values = {
            "x":    await self.read_x(),
            "d":    d,
            "y":    await self.read_y(),
            "sp":   await self.read_sp(),
            "pc":   await self.read_pc(),
            "a":    (d >> 8) & 0xFF,
            "b":    d & 0xFF,
            "ccr":  await self.read_ccr(),
            "page": await self.read_byte(PPAGE_addr),
        }
        return [values[name] for name, _size in self._GDB_REGISTERS]

    async def target_set_registers(self, values: list[int]):
        for number, value in enumerate(values):
            await self.target_set_register(number, value)

    async def target_get_register(self, number: int) -> int:
        name, _size = self._GDB_REGISTERS[number]
        match name:
            case "x":    return await self.read_x()
            case "d":    return await self.read_d()
            case "y":    return await self.read_y()
            case "sp":   return await self.read_sp()
            case "pc":   return await self.read_pc()
            case "a":    return ((await self.read_d()) >> 8) & 0xFF
            case "b":    return (await self.read_d()) & 0xFF
            case "ccr":  return await self.read_ccr()
            case "page": return await self.read_byte(PPAGE_addr)

    async def target_set_register(self, number: int, value: int):
        name, _size = self._GDB_REGISTERS[number]
        match name:
            case "x":    await self.write_x(value)
            case "d":    await self.write_d(value)
            case "y":    await self.write_y(value)
            case "sp":   await self.write_sp(value)
            case "pc":   await self.write_pc(value)
            case "a":    await self.write_d(((value & 0xFF) << 8) | ((await self.read_d()) & 0xFF))
            case "b":    await self.write_d(((await self.read_d()) & 0xFF00) | (value & 0xFF))
            case "ccr":  await self.write_ccr(value)
            case "page": await self.write_byte(PPAGE_addr, value & 0xFF)

    @staticmethod
    def _gdb_global_span(address: int, length: int) -> int | None:
        """The global address of a banked GDB access, or :py:`None` for a local one."""
        if address >= GDB_BANKED_BASE:
            global_address = address - GDB_BANKED_BASE
            if global_address + length > GLOBAL_SIZE:
                raise GDBRemoteError(f"{address:#x}+{length:#x} is outside the 256 KB global map")
            return global_address
        if address + length > 0x10000:
            raise GDBRemoteError(f"{address:#x}+{length:#x} is outside the 64 KB local map")
        return None

    async def target_read_memory(self, address: int, length: int) -> bytes:
        if (global_address := self._gdb_global_span(address, length)) is not None:
            return await self.read_global(global_address, length)
        return await self.read(address, length)

    async def target_write_memory(self, address: int, data: bytes):
        # A debugger writing memory means a variable or scratch buffer, so this lands RAM writes;
        # it is deliberately not routed through any flash path, which would have to erase a page.
        # Of the global map only the registers and RAM appear one to one in the local map; a banked
        # write anywhere else is flash (or unimplemented) and is refused.
        if (global_address := self._gdb_global_span(address, len(data))) is not None:
            end = global_address + len(data)
            if not (end <= 0x0400 or (global_address >= 0x2800 and end <= 0x4000)):
                raise GDBRemoteError(f"{address:#x} is not registers or RAM, so it cannot be "
                                     f"written here")
            address = global_address
        await self.write(address, data)

    async def target_set_instr_breakpt(self, address: int, kind: int):
        if address in self._gdb_breakpts:
            return
        try:
            slot = self._gdb_breakpts.index(None)
        except ValueError:
            raise GDBRemoteError(
                f"the DBG module has {_DBG_COMPARATORS} comparators, all already in use "
                f"({len(self._stop_sites)} by --skip-stop)")
        self._gdb_breakpts[slot] = address

    async def target_clear_instr_breakpt(self, address: int, kind: int):
        if address in self._gdb_breakpts:
            self._gdb_breakpts[self._gdb_breakpts.index(address)] = None

    # A software breakpoint would mean rewriting flash, and declining Z0 does not make GDB fall
    # back to hardware breakpoints: it tries to write a BGND into memory instead, which fails. So
    # plain `break` is served by a DBG comparator, exactly like `hbreak`.

    async def target_set_software_breakpt(self, address: int, kind: int):
        await self.target_set_instr_breakpt(address, kind)

    async def target_clear_software_breakpt(self, address: int, kind: int):
        await self.target_clear_instr_breakpt(address, kind)


class DebugS12Applet(GlasgowAppletV2):
    logger = glasgow_logging.getLogger(__name__)
    help = "debug NXP S12 (CPU12) MCUs via S12SBDM"
    description = """
    Debug S12/S12P (CPU12) microcontrollers through the single-wire background debug mode (BDM)
    interface on the BKGD pin.

    The BDM has no clock line; bit timing is referenced to the target's own BDM clock (the VCO
    clock divided by 8). The applet recovers that clock automatically with a SYNC request at
    startup, so no frequency needs to be specified.

    Connect BKGD to pin 1 of the standard 6-pin BDM header and ground to pin 2. Connecting RESET
    (pin 4) is optional but required to halt a target whose flash is blank or whose program does
    not enable the BDM, since that needs BKGD held low across the rising edge of RESET to enter
    special single-chip mode.

    This applet covers run control (halt, resume, single step), CPU register access, memory
    read/write (including full 256 KB global-map reads through the BDM program page register),
    hardware breakpoints and execution trace through the S12S DBG module, and a GDB server. It can
    also erase and program the 4 KB D-flash (`erase-dflash`, `program-dflash`); P-flash programming
    is not implemented. Program and erase need the flash clock divider set: a running target's
    firmware has already set it, and the applet reuses it, but a target freshly reset into BDM needs
    its bus clock given with `--bus-clock`.

    A STOP instruction stops the BDM clock, so a program that idles in STOP drops the debug link.
    Pass the global address of each such STOP with `--skip-stop`; the applet then halts on it and
    steps over it, so the program behaves as if woken at once. Each site uses one of the three DBG
    comparators that are otherwise available for breakpoints. A target reset while running (from a
    watchdog, a brown-out or the reset line) clears the DBG module; the `run` and `gdb` operations
    notice it at once, halt the target and re-arm the STOP sites and breakpoints before the program
    gets far, then let it run on from its reset vector.

    The GDB server understands GDB's banked m68hc12 addressing, in which paged flash at page P,
    offset O is the address 0x1000000 + (P << 14) + O, so breakpoints and memory accesses can name
    any page regardless of the current PPAGE. GDB only uses it for an ELF flagged for memory banks;
    for a raw flash dump, make one with `python -m glasgow.applet.debug.hcs12.banked_elf` and load
    it with `file` before `target remote`. Without one, addresses are 16-bit and the 0x8000..0xBFFF
    window means whatever page is selected when the target resumes. Both `break` and `hbreak` use
    the DBG comparators, since flash cannot be patched.

    Verified against the MC9S12P128 (S12SBDMV1). Other S12 derivatives with the same BDM block are
    expected to work; S12X/XGATE parts are not covered.
    """
    # BKGD is a pseudo-open-drain signal; the revA/B level shifters interfere with it.
    required_revision = "C0"
    s12_iface: DebugS12Interface

    @classmethod
    def add_build_arguments(cls, parser, access):
        access.add_voltage_argument(parser)
        access.add_pins_argument(parser, "bkgd", required=True, default=True)
        access.add_pins_argument(parser, "reset")

    def build(self, args):
        with self.assembly.add_applet(self):
            self.assembly.use_voltage(args.voltage)
            self.s12_iface = DebugS12Interface(self.logger, self.assembly,
                bkgd=args.bkgd, reset=args.reset)

    @classmethod
    def add_setup_arguments(cls, parser):
        parser.add_argument(
            "--reset-into-bdm", default=False, action="store_true",
            help="reset the target into active background mode on startup (requires --reset)")
        parser.add_argument(
            "--no-ack", default=False, action="store_true",
            help="use fixed delays instead of the hardware-handshake ACK pulse (not with "
                 "--skip-stop, `gdb` or `trace`, which need the handshake to see a halt)")
        def stop_site(value):
            address = int(value, 0)
            if address >= 0x40000:
                raise argparse.ArgumentTypeError(f"{value} is outside the 256 KB global map")
            if address < 0x10000:
                if 0x8000 <= address < 0xC000:
                    raise argparse.ArgumentTypeError(
                        f"{value} is in the paged window; give the 18-bit global address "
                        f"((PPAGE << 14) | (address & 0x3FFF))")
                address = local_to_global(address)
            return address
        parser.add_argument(
            "--skip-stop", metavar="ADDRESS", type=stop_site, action="append", default=[],
            help="halt on the STOP instruction at ADDRESS (global, or local outside the paged "
                 "window) and step over it, so an idle loop cannot drop the BDM link; uses one DBG "
                 "comparator, may be given up to three times")

    async def setup(self, args):
        # Waiting for a halt relies on the handshake. Without it, a command the target does not
        # answer reads as all ones (BKGD idles high), and a BDMSTS of 0xFF has ENBDM and BDMACT
        # set, so the poll would report a halt at once; and there is no missed ACK left to notice a
        # STOP or a reset by. Refuse the combinations that wait, before touching the target.
        if args.no_ack:
            if args.skip_stop:
                raise S12Error("--no-ack cannot be used with --skip-stop: stepping over a STOP "
                               "means waiting for the target to halt, which needs the ACK "
                               "handshake to tell a halt from no answer")
            # `operation` is a run argument, absent under `script` and `repl`.
            operation = getattr(args, "operation", None)
            if operation in ("gdb", "trace"):
                raise S12Error(f"--no-ack cannot be used with `{operation}`: it waits for the "
                               f"target to halt, which needs the ACK handshake to tell a halt "
                               f"from no answer")
            if operation in ("program-dflash", "erase-dflash"):
                raise S12Error(f"--no-ack cannot be used with `{operation}`: flash program and "
                               f"erase poll the controller status over BDM, which needs the ACK "
                               f"handshake for reliable reads")
        self.s12_iface.set_stop_sites(args.skip_stop)
        if args.reset_into_bdm:
            await self.s12_iface.reset_into_bdm()
        else:
            await self.s12_iface.sync()
        if args.no_ack:
            await self.s12_iface.ack_disable()
        else:
            await self.s12_iface.ack_enable()

    @classmethod
    def add_run_arguments(cls, parser):
        def address(value):
            return int(value, 0)
        def length(value):
            return int(value, 0)
        def count(value):
            if (result := int(value, 0)) < 1:
                raise argparse.ArgumentTypeError(f"{value} is not a positive integer")
            return result

        p_operation = parser.add_subparsers(dest="operation", metavar="OPERATION", required=True)

        p_operation.add_parser(
            "status", help="report BDM status and, if halted, CPU registers")
        p_operation.add_parser(
            "halt", help="enable BDM and halt the target")
        p_operation.add_parser(
            "run", help="resume execution of the user program")
        p_operation.add_parser(
            "reset-user", help="reset the target into the normal user program (BKGD released, so "
                               "BDM stays inactive and ENBDM clear; requires --reset)")

        p_step = p_operation.add_parser(
            "step", help="execute one instruction at a time, reporting registers after each")
        p_step.add_argument(
            "count", metavar="COUNT", type=count, nargs="?", default=1,
            help="number of instructions to execute (default: %(default)s)")

        p_read = p_operation.add_parser(
            "read", help="read target memory (address >= 0x10000 is read from the global map)")
        p_read.add_argument(
            "address", metavar="ADDRESS", type=address,
            help="starting address (16-bit local, or 18-bit global if >= 0x10000)")
        p_read.add_argument(
            "length", metavar="LENGTH", type=length,
            help="number of bytes to read")
        p_read.add_argument(
            "-f", "--file", metavar="FILE", type=argparse.FileType("wb"),
            help="write data to FILE instead of displaying it")

        p_write = p_operation.add_parser(
            "write", help="write target memory (RAM and registers only)")
        p_write.add_argument(
            "address", metavar="ADDRESS", type=address,
            help="starting address (16-bit local)")
        p_write.add_argument(
            "data", metavar="DATA", type=lambda value: bytes.fromhex(value),
            help="hexadecimal data to write")

        def bus_clock(value):
            if (mhz := float(value)) <= 0:
                raise argparse.ArgumentTypeError(f"{value} is not a positive bus clock in MHz")
            return mhz

        p_erase_dflash = p_operation.add_parser(
            "erase-dflash", help="erase D-flash sectors (256-byte granularity)")
        p_erase_dflash.add_argument(
            "address", metavar="ADDRESS", type=address,
            help="a D-flash address (local 0x0400..0x13FF or global 0x4400..0x53FF)")
        p_erase_dflash.add_argument(
            "length", metavar="LENGTH", type=length, nargs="?", default=DFLASH_SECTOR,
            help="bytes to cover, rounded up to whole sectors (default: one %(default)s-byte "
                 "sector)")
        p_erase_dflash.add_argument(
            "--bus-clock", metavar="MHZ", type=bus_clock, default=None,
            help="target bus clock in MHz, needed only after --reset-into-bdm (otherwise the "
                 "firmware's divider is reused)")

        p_program_dflash = p_operation.add_parser(
            "program-dflash",
            help="program D-flash from a file (word-aligned; erase sectors first)")
        p_program_dflash.add_argument(
            "address", metavar="ADDRESS", type=address,
            help="a word-aligned D-flash start address (local or global)")
        p_program_dflash.add_argument(
            "-f", "--file", metavar="FILE", type=argparse.FileType("rb"), required=True,
            help="file of raw bytes to program")
        p_program_dflash.add_argument(
            "--erase", default=False, action="store_true",
            help="erase the covered sectors first (required unless they are already blank)")
        p_program_dflash.add_argument(
            "--bus-clock", metavar="MHZ", type=bus_clock, default=None,
            help="target bus clock in MHz, needed only after --reset-into-bdm")

        p_gdb = p_operation.add_parser(
            "gdb", help="start a GDB remote protocol server (hardware breakpoints via the DBG "
                        "module; connect with an m68hc11-elf-gdb, which selects m68hc12 itself)")
        ServerEndpoint.add_argument(p_gdb, "gdb_endpoint", default="tcp::1234")

        p_trace = p_operation.add_parser(
            "trace", help="capture an execution trace with the DBG module")
        p_trace.add_argument(
            "--mode", choices=["normal", "loop1", "pure-pc"], default="normal",
            help="normal/loop1 record change-of-flow addresses; pure-pc records every PC "
                 "(default: %(default)s)")
        p_trace.add_argument(
            "--until", metavar="ADDRESS", type=address, default=None,
            help="capture the run-up to the first time PC reaches ADDRESS, instead of forward "
                 "from the current PC")
        p_trace.add_argument(
            "--timeout", metavar="SECONDS", type=float, default=5.0,
            help="how long to wait for the trace to complete before forcing a halt "
                 "(default: %(default)s)")

    @staticmethod
    def _format_registers(registers: dict[str, int]) -> str:
        return ("PC={PC:04X} D={D:04X} X={X:04X} Y={Y:04X} SP={SP:04X} CCR={CCR:02X}"
                .format(**registers))

    async def run(self, args):
        iface = self.s12_iface

        match args.operation:
            case "status":
                status = await iface.read_status()
                self.logger.info("BDM status: %s", status)
                self.logger.info("BDM clock: %.3f MHz", 1e-6 / iface.bdc_clock_period)
                if status.bdmact:
                    self.logger.info("%s", self._format_registers(await iface.read_registers()))
                else:
                    self.logger.info("target is running; use `halt` to stop it")

            case "halt":
                await iface.enable_bdm()
                self.logger.info("halted at %s",
                                 self._format_registers(await iface.read_registers()))

            case "reset-user":
                # Normal single-chip reset with BKGD released, so the user program boots with BDM
                # inactive and ENBDM clear. As long as nothing issues a BDM command afterward, the
                # part stays out of debug mode -- needed to run code (e.g. a BGND in a guarded
                # range) that would otherwise halt into active BDM.
                await iface.reset_into_user()
                self.logger.info("target reset into user mode; BDM is inactive (ENBDM clear)")

            case "run":
                if not args.skip_stop:
                    await iface.go()
                    self.logger.info("target resumed")
                    return
                # Stepping over a STOP needs the host, so stay attached until the target halts for
                # some other reason or the user interrupts.
                self.logger.info("target resumed; stepping over STOP at %s; press Ctrl-C to detach",
                                 ", ".join(f"{address:#07x}" for address in args.skip_stop))
                try:
                    await iface.run_until_halt()
                except asyncio.CancelledError:
                    await iface._dbg_disarm()
                    if await iface.is_halted():
                        await iface._skip_stop_at_pc()
                        await iface.go()
                    self.logger.info("detached after stepping over %d STOP(s) and %d target "
                                     "reset(s); the target will drop the BDM link at its next "
                                     "STOP", iface.stops_skipped, iface.resets_recovered)
                    raise
                self.logger.info("halted at %s after stepping over %d STOP(s) and %d target "
                                 "reset(s)", self._format_registers(await iface.read_registers()),
                                 iface.stops_skipped, iface.resets_recovered)

            case "step":
                if not (await iface.read_status()).bdmact:
                    raise S12Error("target is running; use `halt` to stop it before stepping")
                for _ in range(args.count):
                    registers = await iface.step()
                    self.logger.info("stepped to %s", self._format_registers(registers))

            case "read":
                if args.address >= 0x10000 or args.address + args.length > 0x10000:
                    data = await iface.read_global(args.address, args.length)
                else:
                    data = await iface.read(args.address, args.length)
                if args.file:
                    args.file.write(data)
                else:
                    for offset in range(0, len(data), 16):
                        row = data[offset:offset + 16]
                        hexed = " ".join(f"{byte:02x}" for byte in row)
                        ascii_ = "".join(chr(b) if 0x20 <= b < 0x7F else "." for b in row)
                        print(f"{args.address + offset:06x}  {hexed:<47}  {ascii_}")

            case "write":
                await iface.write(args.address, args.data)
                self.logger.info("wrote %d byte(s) at %#06x", len(args.data), args.address)

            case "erase-dflash":
                await iface.enable_bdm()
                await iface.flash_prepare(args.bus_clock)
                if not await iface.dflash_writable():
                    raise S12Error("D-flash is protected (DPOPEN clear in DFPROT); it cannot be "
                                   "erased until a reset loads an unprotected configuration")
                sectors = await iface.erase_dflash(args.address, args.length)
                self.logger.info("erased %d D-flash sector(s)", sectors)

            case "program-dflash":
                data = args.file.read()
                if not data:
                    raise S12Error("the file to program is empty")
                await iface.enable_bdm()
                await iface.flash_prepare(args.bus_clock)
                if not await iface.dflash_writable():
                    raise S12Error("D-flash is protected (DPOPEN clear in DFPROT); it cannot be "
                                   "programmed until a reset loads an unprotected configuration")
                if args.erase:
                    sectors = await iface.erase_dflash(args.address, len(data))
                    self.logger.info("erased %d D-flash sector(s)", sectors)
                await iface.program_dflash(args.address, data)
                self.logger.info("programmed and verified %d byte(s) at %#x",
                                 len(data), iface._dflash_global(args.address))

            case "gdb":
                # Halt first so the debugger attaches to a stopped target it can inspect.
                await iface.enable_bdm()
                await iface._dbg_disarm()
                endpoint = await ServerEndpoint("GDB socket", self.logger, args.gdb_endpoint)
                while True:
                    await iface.gdb_run(endpoint)

            case "trace":
                if not (await iface.read_status()).bdmact:
                    raise S12Error("target is running; use `halt` to stop it before tracing")
                mode = {"normal": TraceMode.NORMAL, "loop1": TraceMode.LOOP1,
                        "pure-pc": TraceMode.PURE_PC}[args.mode]
                if args.skip_stop:
                    self.logger.warning("--skip-stop is not applied while tracing; the trace "
                                        "session uses the DBG module itself")
                await iface.trace_start(mode, until=args.until)
                await iface.go()
                if not await iface.trace_wait(args.timeout):
                    self.logger.warning("trace did not complete within %.1fs; forcing a halt",
                                        args.timeout)
                    await iface.enable_bdm()
                tbf, lines = await iface.trace_read_raw()
                self.logger.info("captured %d trace line(s)%s",
                                 len(lines), " (buffer wrapped)" if tbf else "")
                if mode is TraceMode.PURE_PC:
                    for pc in decode_pure_pc(lines, tbf=tbf):
                        print(f"{pc:05x}")
                else:
                    for entry in decode_change_of_flow(lines):
                        kind = "vector" if entry["cva"] else \
                               ("dest" if entry["csd"] else "source")
                        print(f"{entry['pc']:05x}  {kind}")

    @classmethod
    def tests(cls):
        from . import test
        return test.DebugS12AppletTestCase
