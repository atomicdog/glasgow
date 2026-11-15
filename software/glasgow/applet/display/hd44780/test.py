from unittest import mock

from ... import *
from . import DisplayHD44780Applet


class DisplayHD44780AppletTestCase(GlasgowAppletV2TestCase, applet=DisplayHD44780Applet):
    @synthesis_test
    def test_build(self):
        self.assertBuilds()

    def setup_busy_display(self, assembly):
        # Model a display that stays busy for `self.busy_cycles` cycles once the test sets it.
        self.busy_cycles = 0
        busy_flag = assembly.get_pin("A6").i # D7, read in the upper nibble of a status read
        async def display(ctx):
            while True:
                await ctx.tick()
                if self.busy_cycles > 0:
                    self.busy_cycles -= 1
                ctx.set(busy_flag, self.busy_cycles > 0)
        assembly.add_testbench(display, background=True)

    # `setup` waits 40 ms of wall-clock time for the display to power up, and `synchronize` times
    # out in wall-clock time; neither works under the simulator, which has no event loop.
    @mock.patch("asyncio.sleep", new=mock.AsyncMock())
    @mock.patch("asyncio.wait_for", new=lambda awaitable, timeout: awaitable)
    @applet_v2_simulation_test(prepare=setup_busy_display)
    async def test_write_completes(self, applet, ctx):
        # `write` must not return until the display has finished with every byte: the CLI resets
        # the pipes as soon as the applet returns, discarding anything still queued in gateware.
        await applet.display_iface.write(b"A")
        await ctx.tick().repeat(1_000) # let the first write settle, even if `write` returned early
        self.busy_cycles = 10_000
        await applet.display_iface.write(b"B")
        self.assertEqual(self.busy_cycles, 0)

    def setup_bus_monitor(self, assembly):
        # Record every nibble the display latches (on E falling edge, while writing).
        self.nibbles = []
        rs, rw, e = (assembly.get_pin(f"A{index}").o for index in range(3))
        d = [assembly.get_pin(f"A{3 + index}").o for index in range(4)]
        async def monitor(ctx):
            e_prev = 0
            while True:
                _clk, _rst, e_value, rs_value, rw_value, *d_value = \
                    await ctx.tick().sample(e, rs, rw, *d)
                if e_prev and not e_value and not rw_value:
                    self.nibbles.append((rs_value, sum(bit << n for n, bit in enumerate(d_value))))
                e_prev = e_value
        assembly.add_testbench(monitor, background=True)

    def bus_writes(self):
        # Pair up nibbles (high first) into (rs, byte) writes.
        nibbles, self.nibbles = self.nibbles, []
        self.assertEqual(len(nibbles) % 2, 0)
        return [(rs, (high << 4) | low)
                for (rs, high), (_, low) in zip(nibbles[0::2], nibbles[1::2])]

    @mock.patch("asyncio.sleep", new=mock.AsyncMock())
    @mock.patch("asyncio.wait_for", new=lambda awaitable, timeout: awaitable)
    @applet_v2_simulation_test(prepare=setup_bus_monitor)
    async def test_message_newline(self, applet, ctx):
        self.nibbles.clear() # drop the init sequence, which starts with single nibbles
        await applet._run_message("AB\nCD", tall=False)
        self.assertEqual(self.bus_writes(), [
            (0, 0x01),                  # clear display
            (1, ord("A")), (1, ord("B")),
            (0, 0x80 | 0x40),           # DDRAM address of line 2
            (1, ord("C")), (1, ord("D")),
        ])

    @mock.patch("asyncio.sleep", new=mock.AsyncMock())
    @mock.patch("asyncio.wait_for", new=lambda awaitable, timeout: awaitable)
    @applet_v2_simulation_test()
    async def test_message_too_many_lines(self, applet, ctx):
        with self.assertRaisesRegex(GlasgowAppletError, r"message has 3 lines"):
            await applet._run_message("a\nb\nc", tall=False)
        with self.assertRaisesRegex(GlasgowAppletError, r"message has 2 lines"):
            await applet._run_message("a\nb", tall=True)
        with self.assertRaisesRegex(GlasgowAppletError, r"line 1 is 41 characters"):
            await applet._run_message("x" * 41, tall=False)
