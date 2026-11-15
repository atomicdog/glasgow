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
