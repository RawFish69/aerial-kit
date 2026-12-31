"""The reader against a joystick the kernel made. Opt in: ``AK_TEST_UINPUT=1``.

Off by default because it creates an input device on the machine running the
tests. Needs write access to ``/dev/uinput``.
"""

from __future__ import annotations

import os
import sys
import time

import pytest

pytestmark = pytest.mark.skipif(
    not (sys.platform == "linux" and os.environ.get("AK_TEST_UINPUT") == "1"
         and os.access("/dev/uinput", os.W_OK)),
    reason="set AK_TEST_UINPUT=1 (needs /dev/uinput)")


def test_find_read_and_unplug_a_kernel_joystick() -> None:
    from aerial_kit.joystick import LinkState, RadioLink, default_profile
    from aerial_kit.joystick.evdev import find_joysticks, open_joystick

    from sim_py.tests.uinput_radio import NAME, VirtualRadio, wait_for

    radio = VirtualRadio()
    try:
        found = wait_for(lambda: [f for f in find_joysticks() if f.name == NAME and f.readable])
        assert found, "the virtual joystick did not appear (or is not readable)"
        device = open_joystick(found[0].path)
        assert device.info.is_edgetx and len(device.info.axes) == 8 and len(device.info.buttons) == 24
        link = RadioLink(device, default_profile(device.info))
        assert not link.read(time.monotonic()).link          # nothing reported yet

        before = time.monotonic()
        radio.channels(ch1=0.5, ch3=-1.0, ch5=1.0, ch6=1.0, ch9=1.0)
        frame = wait_for(lambda: (f := link.read(time.monotonic())).link and f)
        assert frame.roll == pytest.approx(0.5, abs=0.02) and frame.throttle == 0.0
        assert frame.arm and device.buttons[0x130]
        assert before <= frame.event_time <= time.monotonic()  # the monotonic clock

        radio.unplug()
        lost = wait_for(lambda: not (f := link.read(time.monotonic())).link and f)
        assert lost and not lost.arm and lost.throttle == 0.0
        assert device.poll(time.monotonic()) is LinkState.GONE
    finally:
        radio.unplug()
