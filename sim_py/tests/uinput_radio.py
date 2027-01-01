"""A virtual EdgeTX-like joystick made by the Linux kernel itself (``/dev/uinput``).

The closest thing to plugging a radio in without one: the kernel creates a real
event node, udev tags it and the reader goes through the same ioctls. It
carries the same axis ranges and filtering as a HID joystick. It is not on the
USB bus, so there is no transfer counter to use as a heartbeat.
"""

from __future__ import annotations

import fcntl
import os
import struct
import time

UINPUT = "/dev/uinput"
_EV_SYN, _EV_KEY, _EV_ABS = 0, 1, 3
_SET_EVBIT, _SET_KEYBIT, _SET_ABSBIT = 0x40045564, 0x40045565, 0x40045567
_DEV_CREATE, _DEV_DESTROY, _DEV_SETUP, _ABS_SETUP = 0x5501, 0x5502, 0x405C5503, 0x401C5504
_EVENT = struct.Struct("llHHi")
BUTTONS = tuple(range(0x130, 0x140)) + tuple(range(0x2C0, 0x2C8))
NAME = "EdgeTX Virtual Test Joystick"


class VirtualRadio:
    def __init__(self, name: str = NAME) -> None:
        self.fd = os.open(UINPUT, os.O_WRONLY)
        for kind in (_EV_KEY, _EV_ABS):
            fcntl.ioctl(self.fd, _SET_EVBIT, kind)
        for code in BUTTONS:
            fcntl.ioctl(self.fd, _SET_KEYBIT, code)
        for code in range(8):
            fcntl.ioctl(self.fd, _SET_ABSBIT, code)
            # value, minimum, maximum, fuzz, flat, resolution: what hid-input sets
            fcntl.ioctl(self.fd, _ABS_SETUP, struct.pack("H2x6i", code, 0, 0, 2047, 8, 127, 0))
        fcntl.ioctl(self.fd, _DEV_SETUP,
                    struct.pack("4H80sI", 0x06, 0x1209, 0x4F54, 1, name.encode(), 0))
        fcntl.ioctl(self.fd, _DEV_CREATE)
        self.name = name

    def _write(self, kind: int, code: int, value: int) -> None:
        os.write(self.fd, _EVENT.pack(0, 0, kind, code, value))

    def channels(self, **values: float) -> None:
        """``ch1=0.5, ch5=1``: one report with these channels (-1..1) changed."""
        for key, value in values.items():
            number = int(key.removeprefix("ch"))
            if number <= 8:
                self._write(_EV_ABS, number - 1, min(2047, max(0, 1024 + round(value * 1024))))
            else:
                self._write(_EV_KEY, BUTTONS[number - 9], int(value > 0))
        self._write(_EV_SYN, 0, 0)

    def unplug(self) -> None:
        if self.fd >= 0:
            fcntl.ioctl(self.fd, _DEV_DESTROY)
            os.close(self.fd)
            self.fd = -1


def wait_for(find, seconds: float = 3.0):
    """Call ``find()`` until it returns something (udev takes a moment)."""
    deadline = time.monotonic() + seconds
    while True:
        found = find()
        if found or time.monotonic() > deadline:
            return found
        time.sleep(0.02)
