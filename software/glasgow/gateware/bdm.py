# Single-wire background-debug physical layer on the BKGD pin.
#
# Freescale/NXP single-wire background debug (the HCS08 BDC and the S12 S12SBDM) has no clock
# line: bit timing is referenced to the *target's* own debug clock, whose frequency the host does
# not know a priori. The host recovers it with the SYNC command, which asks the target to emit a
# 128-cycle low pulse that the host measures.
#
# Every bit time is started by a host-driven falling edge and lasts 16 target clock cycles. Within
# a bit time the target samples (host-to-target) or drives (target-to-host) around cycle 10, so
# this component works in units of target clock cycles throughout, with `divisor` giving the
# number of sys clock cycles per target clock cycle.
#
# This layer is purely electrical: it shifts bytes, measures SYNC, idles for a requested number of
# target cycles, waits for the target's hardware-handshake ACK pulse, and drives RESET/BKGD. The
# command *set* layered on top (opcodes, addressing, timing rules) differs between the HCS08 BDC
# and the S12 S12SBDM and lives in the respective applet.

from amaranth import *
from amaranth.lib import io, cdc, enum, wiring, stream
from amaranth.lib.wiring import In, Out


__all__ = ["Command", "BackgroundDebugComponent"]


class Command(enum.Enum, shape=8):
    """Opcodes of the command stream consumed by :class:`BackgroundDebugComponent`."""

    SetDivisor = 0x00 # + u16le: sys clock cycles per target clock cycle
    Sync       = 0x01 # -> u16le: measured low time of the sync response, in sys clock cycles
    Transmit   = 0x02 # + u8: byte to shift out, MSB first
    Receive    = 0x03 # -> u8: byte shifted in, MSB first
    Delay      = 0x04 # + u16le: number of target clock cycles to idle before the next command
    SetReset   = 0x05 # + u8: 0 drives RESET low, 1 releases it
    SetBkgd    = 0x06 # + u8: 0 drives BKGD low, 1 drives it high, 2 releases it
    AwaitAck   = 0x07 # -> u8: 1 if the target's ACK pulse was seen, 0 on timeout


# Bit times, in target clock cycles. The target samples a host-driven bit at cycle 10 and drives a
# target-to-host bit until cycle 13 (logic 0) or from cycle 7 (logic 1 speedup pulse). These hold
# for both the HCS08 BDC and the S12 S12SBDM.
_BIT_CYCLES     = 16
_TX_ONE_RELEASE = 4  # drive low for cycles 0..3, then high: target sees 1 at cycle 10
_TX_ZERO_HOLD   = 13 # drive low for cycles 0..12, then high: target sees 0 at cycle 10
_RX_DRIVE       = 3  # host must hold low >=2 cycles, then release before the target drives
_RX_SAMPLE      = 10 # host samples about 10 cycles after it started the bit time
_SYNC_RESPONSE  = 128 # the target's sync response pulse is 128 target cycles long
# After the ACK pulse the target drives a brief speedup pulse high, and the earliest start of the
# next bit is some time after that (MC9S12P128RMV1 Figure 5-10). A host bit edge that lands on the
# speedup pulse is not seen by the target, so it answers the next bit time instead: received data
# then arrives one bit late, with an idle 1 at the top (seen on silicon, e.g. 0x80 read as 0x40).
_ACK_GUARD      = 16 # target cycles to wait after the ACK pulse before the next bit time


class BackgroundDebugComponent(wiring.Component):
    i_stream: In(stream.Signature(8))
    o_stream: Out(stream.Signature(8))

    def __init__(self, ports, *, sys_clk_period):
        self._ports = ports
        # The SYNC request must be low for at least 128 cycles of the slowest target clock we could
        # ever face. 1 ms covers a target clock down to 128 kHz, well below any real part.
        self._sync_low_cyc = int(1e-3 / sys_clk_period)
        # Give the target 4x the request length to begin its response before declaring failure.
        self._sync_wait_cyc = self._sync_low_cyc * 4
        # How long AwaitAck waits for the target's handshake pulse before reporting a timeout. The
        # ACK follows command execution at the bus rate, so this must cover a slow bus completing a
        # memory access; 50 ms is far beyond any single non-run-control command.
        self._ack_timeout_cyc = int(50e-3 / sys_clk_period)

        super().__init__()

    def elaborate(self, platform):
        m = Module()

        m.submodules.bkgd_buffer = bkgd_buffer = io.Buffer("io", self._ports.bkgd)
        bkgd_i = Signal(init=1)
        m.submodules += cdc.FFSynchronizer(bkgd_buffer.i, bkgd_i, init=1)

        if self._ports.reset is not None:
            m.submodules.reset_buffer = reset_buffer = io.Buffer("io", self._ports.reset)
            # RESET is an open-drain signal: drive low, or release and let the target pull up.
            reset_assert = Signal()
            m.d.comb += reset_buffer.o.eq(0)
            m.d.comb += reset_buffer.oe.eq(reset_assert)
        else:
            reset_assert = Signal()

        divisor = Signal(16, init=1)

        # Level driven onto BKGD whenever no transfer is in progress. Released by default, so
        # the target's on-chip pullup defines the idle level, but the host can hold BKGD low
        # across a reset to select active background mode.
        idle_o  = Signal()
        idle_oe = Signal()
        m.d.comb += bkgd_buffer.o.eq(idle_o)
        m.d.comb += bkgd_buffer.oe.eq(idle_oe)

        # `tick` pulses once per target clock cycle.
        tick_ctr = Signal(16)
        tick     = Signal()
        tick_rst = Signal()
        m.d.comb += tick.eq(tick_ctr == 0)
        with m.If(tick_rst | tick):
            m.d.sync += tick_ctr.eq(divisor - 1)
        with m.Else():
            m.d.sync += tick_ctr.eq(tick_ctr - 1)

        bit_ctr   = Signal(range(_BIT_CYCLES)) # position within the current bit time
        bit_index = Signal(range(8))
        shreg     = Signal(8)
        is_rx     = Signal()

        timer   = Signal(range(max(self._sync_wait_cyc, self._sync_low_cyc) + 1))
        measure = Signal(16)

        delay_ctr = Signal(16)
        ack_timer = Signal(range(self._ack_timeout_cyc + 1))
        ack_seen  = Signal()

        # Drive levels during a bit time. Outside of shifting the pin is released and held high by
        # the target's on-chip pullup.
        tx_bit    = shreg[7]
        tx_thresh = Mux(tx_bit, _TX_ONE_RELEASE, _TX_ZERO_HOLD)

        with m.FSM():
            with m.State("Read Command"):
                m.d.comb += self.i_stream.ready.eq(1)
                # Keep the bit clock primed so the first bit time is full length.
                m.d.comb += tick_rst.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += bit_ctr.eq(0)
                    m.d.sync += bit_index.eq(0)
                    with m.Switch(self.i_stream.payload):
                        with m.Case(Command.SetDivisor):
                            m.next = "Divisor Low"
                        with m.Case(Command.Sync):
                            m.d.sync += timer.eq(self._sync_low_cyc - 1)
                            m.next = "Sync Low"
                        with m.Case(Command.Transmit):
                            m.next = "Transmit Data"
                        with m.Case(Command.Receive):
                            m.d.sync += is_rx.eq(1)
                            m.next = "Shift"
                        with m.Case(Command.Delay):
                            m.next = "Delay Low"
                        with m.Case(Command.SetReset):
                            m.next = "Reset Data"
                        with m.Case(Command.SetBkgd):
                            m.next = "Bkgd Data"
                        with m.Case(Command.AwaitAck):
                            m.d.sync += ack_timer.eq(self._ack_timeout_cyc - 1)
                            m.d.sync += ack_seen.eq(0)
                            m.next = "Ack Wait Idle"

            with m.State("Divisor Low"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += divisor[0:8].eq(self.i_stream.payload)
                    m.next = "Divisor High"

            with m.State("Divisor High"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += divisor[8:16].eq(self.i_stream.payload)
                    m.next = "Read Command"

            with m.State("Reset Data"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += reset_assert.eq(self.i_stream.payload == 0)
                    m.next = "Read Command"

            with m.State("Bkgd Data"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += idle_o.eq(self.i_stream.payload == 1)
                    m.d.sync += idle_oe.eq(self.i_stream.payload != 2)
                    m.next = "Read Command"

            with m.State("Transmit Data"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += shreg.eq(self.i_stream.payload)
                    m.d.sync += is_rx.eq(0)
                    m.next = "Shift"

            # One state shifts a whole byte, in either direction, MSB first.
            with m.State("Shift"):
                with m.If(is_rx):
                    m.d.comb += bkgd_buffer.o.eq(0)
                    m.d.comb += bkgd_buffer.oe.eq(bit_ctr < _RX_DRIVE)
                with m.Else():
                    m.d.comb += bkgd_buffer.o.eq(bit_ctr >= tx_thresh)
                    m.d.comb += bkgd_buffer.oe.eq(1)

                with m.If(tick):
                    with m.If(is_rx & (bit_ctr == _RX_SAMPLE)):
                        m.d.sync += shreg.eq(Cat(bkgd_i, shreg[0:7]))
                    with m.If(bit_ctr == _BIT_CYCLES - 1):
                        m.d.sync += bit_ctr.eq(0)
                        with m.If(~is_rx):
                            m.d.sync += shreg.eq(Cat(C(0, 1), shreg[0:7]))
                        m.d.sync += bit_index.eq(bit_index + 1)
                        with m.If(bit_index == 7):
                            with m.If(is_rx):
                                m.next = "Receive Data"
                            with m.Else():
                                m.next = "Read Command"
                    with m.Else():
                        m.d.sync += bit_ctr.eq(bit_ctr + 1)

            with m.State("Receive Data"):
                m.d.comb += self.o_stream.payload.eq(shreg)
                m.d.comb += self.o_stream.valid.eq(1)
                with m.If(self.o_stream.ready):
                    m.next = "Read Command"

            # A delay element: idle for a host-specified number of target clock cycles, to let the
            # target complete an operation when the hardware handshake is not in use.
            with m.State("Delay Low"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += delay_ctr[0:8].eq(self.i_stream.payload)
                    m.next = "Delay High"

            with m.State("Delay High"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += delay_ctr[8:16].eq(self.i_stream.payload)
                    m.next = "Delay Run"

            with m.State("Delay Run"):
                with m.If(delay_ctr == 0):
                    m.next = "Read Command"
                with m.Elif(tick):
                    m.d.sync += delay_ctr.eq(delay_ctr - 1)

            # Wait for the target's hardware-handshake ACK pulse: a low pulse the target drives on
            # BKGD when it has executed the preceding command. BKGD is released so the target can
            # drive it; a timeout reports 0 so the host can fall back to fixed delays.
            #
            # First let the line settle high. The final bit of the preceding command may be a
            # logic 0, which the host holds low into this state; the target drives the real ACK no
            # earlier than 32 serial-clock cycles after the command, so the residual low must be
            # skipped or it is mistaken for the ACK pulse (a false positive on every command whose
            # last transmitted bit is 0).
            with m.State("Ack Wait Idle"):
                m.d.comb += bkgd_buffer.oe.eq(0)
                with m.If(bkgd_i):
                    m.next = "Ack Wait Low"
                with m.Elif(ack_timer == 0):
                    m.next = "Ack Result" # line stuck low: no clean ACK, report not seen
                with m.Else():
                    m.d.sync += ack_timer.eq(ack_timer - 1)

            with m.State("Ack Wait Low"):
                m.d.comb += bkgd_buffer.oe.eq(0)
                with m.If(~bkgd_i):
                    m.next = "Ack Wait High"
                with m.Elif(ack_timer == 0):
                    m.next = "Ack Result"
                with m.Else():
                    m.d.sync += ack_timer.eq(ack_timer - 1)

            with m.State("Ack Wait High"):
                m.d.comb += bkgd_buffer.oe.eq(0)
                with m.If(bkgd_i):
                    # Saw the full pulse: low then released back high. Let the speedup pulse end
                    # before anything else can start a bit time.
                    m.d.sync += ack_seen.eq(1)
                    m.d.sync += delay_ctr.eq(_ACK_GUARD)
                    m.next = "Ack Guard"
                with m.Elif(ack_timer == 0):
                    # Stuck low past the timeout: still an ACK edge, report it as seen.
                    m.d.sync += ack_seen.eq(1)
                    m.next = "Ack Result"
                with m.Else():
                    m.d.sync += ack_timer.eq(ack_timer - 1)

            with m.State("Ack Guard"):
                m.d.comb += bkgd_buffer.oe.eq(0)
                with m.If(delay_ctr == 0):
                    m.next = "Ack Result"
                with m.Elif(tick):
                    m.d.sync += delay_ctr.eq(delay_ctr - 1)

            with m.State("Ack Result"):
                m.d.comb += bkgd_buffer.oe.eq(0)
                m.d.comb += self.o_stream.payload.eq(ack_seen)
                m.d.comb += self.o_stream.valid.eq(1)
                with m.If(self.o_stream.ready):
                    m.next = "Read Command"

            # SYNC: drive a long low, release, then measure the target's 128-cycle response.
            with m.State("Sync Low"):
                m.d.comb += bkgd_buffer.o.eq(0)
                m.d.comb += bkgd_buffer.oe.eq(1)
                m.d.sync += timer.eq(timer - 1)
                with m.If(timer == 0):
                    m.next = "Sync Speedup"

            with m.State("Sync Speedup"):
                # One cycle of active high to force a fast rise before going high-impedance.
                m.d.comb += bkgd_buffer.o.eq(1)
                m.d.comb += bkgd_buffer.oe.eq(1)
                m.d.sync += timer.eq(self._sync_wait_cyc - 1)
                m.d.sync += measure.eq(0)
                m.next = "Sync Release"

            with m.State("Sync Release"):
                # The input synchroniser still reports our own low drive for a couple of cycles
                # after the pin is released. Wait for it to catch up with the released line,
                # otherwise the stale low reads as a zero-length response from the target.
                m.d.sync += timer.eq(timer - 1)
                with m.If(bkgd_i):
                    m.next = "Sync Wait"
                with m.Elif(timer == 0):
                    m.d.sync += measure.eq(0)
                    m.next = "Sync Result Low"

            with m.State("Sync Wait"):
                m.d.sync += timer.eq(timer - 1)
                with m.If(~bkgd_i):
                    m.next = "Sync Measure"
                with m.Elif(timer == 0):
                    # No response: report 0, which the host reads as "no target".
                    m.d.sync += measure.eq(0)
                    m.next = "Sync Result Low"

            with m.State("Sync Measure"):
                with m.If(bkgd_i):
                    m.next = "Sync Result Low"
                with m.Elif(measure.all()):
                    # Saturate rather than wrap, so an absurdly slow target reads as an error.
                    m.next = "Sync Result Low"
                with m.Else():
                    m.d.sync += measure.eq(measure + 1)

            with m.State("Sync Result Low"):
                m.d.comb += self.o_stream.payload.eq(measure[0:8])
                m.d.comb += self.o_stream.valid.eq(1)
                with m.If(self.o_stream.ready):
                    m.next = "Sync Result High"

            with m.State("Sync Result High"):
                m.d.comb += self.o_stream.payload.eq(measure[8:16])
                m.d.comb += self.o_stream.valid.eq(1)
                with m.If(self.o_stream.ready):
                    m.next = "Read Command"

        return m
