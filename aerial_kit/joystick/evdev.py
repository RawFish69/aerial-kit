"""Linux evdev joystick reader, standard library only.

Why evdev and not the older joystick interface (``/dev/input/js*``) or a
library such as pygame/SDL or python-evdev:

* the ``js`` interface applies the kernel's default correction, which puts a
  dead zone in the middle of a HID joystick's axes (throttle included) unless
  the correction is rewritten; evdev reports the values the device sent;
* reading it needs only ``struct`` and ``fcntl``, so there is nothing to build
  or install;
* the logged-in desktop user can already open a joystick's event node (udev
  tags it ``uaccess``).

The device is opened read-only. Nothing is ever written to it.

**Radio heartbeat.** evdev says nothing while the values do not change, so
silence cannot tell a still stick from a dead radio. An EdgeTX radio sends a
USB report every mixer cycle whether or not anything moved, and Linux counts
completed transfers per USB device in ``/sys/.../urbnum``. Once that counter is
seen advancing while no input changes, a counter that stops means the radio
stopped sending (:class:`UsbHeartbeat`). Devices that only report changes are
left alone: for them only unplugging can be detected.
"""

from __future__ import annotations

import errno
import os
import struct
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

from .device import EDGETX_USB_ID, AxisRange, DeviceInfo, Joystick, LinkState

EV_SYN, EV_KEY, EV_ABS = 0x00, 0x01, 0x03
SYN_REPORT, SYN_DROPPED = 0, 3
BUS_USB = 0x03
CLOCK_MONOTONIC = 1
#: struct input_event: timeval (two longs), type, code, value.
EVENT = struct.Struct("llHHi")
_ABSINFO = struct.Struct("6i")
_INPUT_ID = struct.Struct("4H")
_KEY_BYTES = 0x300 // 8
_ABS_BYTES = 0x40 // 8

SYS_INPUT = Path("/sys/class/input")
DEV_INPUT = Path("/dev/input")


class Transport(Protocol):
    """The few things the reader asks of the kernel (replaced in tests)."""

    def read(self) -> bytes: ...
    def name(self) -> str: ...
    def ids(self) -> tuple[int, int, int]: ...
    def abs_codes(self) -> list[int]: ...
    def key_codes(self) -> list[int]: ...
    def absinfo(self, code: int) -> tuple[int, int, int]: ...
    def keys_down(self) -> set[int]: ...
    def close(self) -> None: ...


def _bits(data: bytes) -> list[int]:
    return [i * 8 + b for i, byte in enumerate(data) for b in range(8) if byte >> b & 1]


class DeviceTransport:
    """A real ``/dev/input/event*`` node, opened read-only."""

    def __init__(self, path: str) -> None:
        import fcntl

        self._fcntl = fcntl
        self._fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        try:
            # Event time stamps on the same clock as time.monotonic().
            fcntl.ioctl(self._fd, self._request(1, 0xA0, 4), struct.pack("i", CLOCK_MONOTONIC))
        except OSError:  # pragma: no cover - very old kernels
            pass

    @staticmethod
    def _request(direction: int, number: int, size: int) -> int:
        """Linux ``_IOC`` for the evdev ioctls (direction 1 = write, 2 = read)."""
        return direction << 30 | size << 16 | ord("E") << 8 | number

    def _get(self, number: int, size: int) -> bytes:
        buf = bytearray(size)
        self._fcntl.ioctl(self._fd, self._request(2, number, size), buf, True)
        return bytes(buf)

    def read(self) -> bytes:
        try:
            return os.read(self._fd, EVENT.size * 64)
        except BlockingIOError:
            return b""

    def name(self) -> str:
        return self._get(0x06, 256).split(b"\0", 1)[0].decode(errors="replace")

    def ids(self) -> tuple[int, int, int]:
        bus, vendor, product, _ = _INPUT_ID.unpack(self._get(0x02, _INPUT_ID.size))
        return bus, vendor, product

    def abs_codes(self) -> list[int]:
        return _bits(self._get(0x20 + EV_ABS, _ABS_BYTES))

    def key_codes(self) -> list[int]:
        return _bits(self._get(0x20 + EV_KEY, _KEY_BYTES))

    def absinfo(self, code: int) -> tuple[int, int, int]:
        value, minimum, maximum, *_ = _ABSINFO.unpack(self._get(0x40 + code, _ABSINFO.size))
        return value, minimum, maximum

    def keys_down(self) -> set[int]:
        return set(_bits(self._get(0x18, _KEY_BYTES)))

    def close(self) -> None:
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1


class UsbHeartbeat:
    """Watch a USB transfer counter for a radio that reports continuously."""

    #: A window with no input change in which the device must keep reporting.
    QUIET_WINDOW_S = 0.3
    #: Reports in that window that mark it as continuous (>= 100 Hz).
    MIN_REPORTS = 30
    #: A continuous device silent this long has stopped.
    STALL_S = 0.25

    def __init__(self, read_count: Callable[[], int | None], *, known_continuous: bool = False) -> None:
        self._read = read_count
        self._known = known_continuous
        self._first: int | None = None
        self._count = 0
        self._changed_at = 0.0
        self._quiet_since = 0.0
        self._quiet_count = 0
        #: Reports seen since the first call.
        self.reports = 0
        #: True once the device is known to report without being touched.
        self.continuous = False

    def update(self, now: float, had_events: bool) -> bool:
        """Record what the counter says; True if a continuous device has stopped."""
        count = self._read()
        if count is None:
            return False
        if self._first is None:
            self._first = self._count = self._quiet_count = count
            self._changed_at = self._quiet_since = now
            return False
        if count != self._count:
            self._count = count
            self._changed_at = now
        self.reports = count - self._first
        if not self.continuous:
            if self._known and self.reports >= self.MIN_REPORTS:
                self.continuous = True
            elif had_events:
                self._quiet_since, self._quiet_count = now, count
            elif now - self._quiet_since >= self.QUIET_WINDOW_S:
                if count - self._quiet_count >= self.MIN_REPORTS:
                    self.continuous = True
                else:
                    self._quiet_since, self._quiet_count = now, count
        return self.continuous and now - self._changed_at > self.STALL_S


def usb_report_counter(path: str, sys_input: Path = SYS_INPUT) -> Callable[[], int | None] | None:
    """The ``urbnum`` reader of the USB device behind an event node, or None."""
    node = sys_input / os.path.basename(os.path.realpath(path)) / "device"
    try:
        resolved = node.resolve(strict=True)
    except OSError:
        return None
    for parent in (resolved, *resolved.parents):
        counter = parent / "urbnum"
        if counter.is_file():
            def read(counter: Path = counter) -> int | None:
                try:
                    return int(counter.read_text())
                except (OSError, ValueError):
                    return None
            return read
    return None


class EvdevJoystick(Joystick):
    """A joystick read through evdev.

    The kernel only knows an axis value once a report has arrived; before that
    it says 0, which on a transmitter would read as "throttle down, switch
    off". The state is therefore :attr:`LinkState.WAITING` until a report has
    been seen since opening.
    """

    #: USB transfers that show a report has arrived even though nothing changed.
    REPORTS_BEFORE_TRUST = 5

    def __init__(self, transport: Transport, path: str,
                 heartbeat: UsbHeartbeat | None = None) -> None:
        super().__init__()
        self._transport = transport
        self.heartbeat = heartbeat
        _, vendor, product = transport.ids()
        axes: dict[int, AxisRange] = {}
        for code in transport.abs_codes():
            _, minimum, maximum = transport.absinfo(code)
            axes[code] = AxisRange(minimum, maximum)
        buttons = tuple(sorted(transport.key_codes()))
        self.info = DeviceInfo(path, transport.name(), vendor, product, axes, buttons)
        self._buffer = b""
        self._reported = False
        self._dropping = False
        self._gone = False
        self._resync()

    def _resync(self) -> None:
        """Read the whole current state (at open, and after lost events)."""
        self.axes = {code: self._transport.absinfo(code)[0] for code in self.info.axes}
        down = self._transport.keys_down()
        self.buttons = {code: code in down for code in self.info.buttons}

    def _handle(self, seconds: int, micros: int, kind: int, code: int, value: int) -> None:
        if kind == EV_SYN:
            if code == SYN_DROPPED:
                self._dropping = True
            elif code == SYN_REPORT:
                if self._dropping:
                    self._dropping = False
                    self._resync()
                self._reported = True
            return
        if self._dropping:
            return
        if kind == EV_ABS and code in self.axes:
            self.axes[code] = value
        elif kind == EV_KEY and code in self.buttons:
            self.buttons[code] = bool(value)
        else:
            return
        self.last_event_time = seconds + micros * 1e-6

    def poll(self, now: float) -> LinkState:
        if self._gone:
            return LinkState.GONE
        had_events = False
        try:
            while True:
                chunk = self._transport.read()
                if not chunk:
                    break
                had_events = True
                self._buffer += chunk
                whole = len(self._buffer) - len(self._buffer) % EVENT.size
                for event in EVENT.iter_unpack(self._buffer[:whole]):
                    self._handle(*event)
                self._buffer = self._buffer[whole:]
            stalled = False
            if self.heartbeat is not None:
                stalled = self.heartbeat.update(now, had_events)
                if not self._reported and self.heartbeat.reports >= self.REPORTS_BEFORE_TRUST:
                    # Reports arrive but carry nothing new: the kernel's values are current.
                    self._resync()
                    self._reported = True
        except OSError as exc:
            if exc.errno not in (errno.ENODEV, errno.EIO, errno.EBADF):
                raise
            self._gone = True
            return LinkState.GONE
        if stalled:
            return LinkState.STALLED
        return LinkState.OK if self._reported else LinkState.WAITING

    def close(self) -> None:
        self._transport.close()


def open_joystick(path: str) -> EvdevJoystick:
    """Open an event node read-only, with a heartbeat when it is a USB device."""
    transport = DeviceTransport(path)
    try:
        bus, vendor, product = transport.ids()
        heartbeat = None
        counter = usb_report_counter(path) if bus == BUS_USB else None
        if counter is not None:
            heartbeat = UsbHeartbeat(counter, known_continuous=(vendor, product) == EDGETX_USB_ID)
        return EvdevJoystick(transport, path, heartbeat)
    except BaseException:
        transport.close()
        raise


# --------------------------------------------------------------------- discovery

#: Keys that mean "this is something else": mouse, pen, finger, touch screen.
_NOT_JOYSTICK_KEYS = (0x110, 0x140, 0x145, 0x14A)
_INPUT_PROP_ACCELEROMETER = 0x06


@dataclass(frozen=True)
class Found:
    path: str
    name: str
    vendor: int
    product: int
    readable: bool

    @property
    def is_edgetx(self) -> bool:
        return (self.vendor, self.product) == EDGETX_USB_ID


def _sysfs_bitmap(path: Path) -> int:
    """A sysfs capability bitmap: hex longs, most significant first."""
    value = 0
    bits = 8 * struct.calcsize("l")
    for word in path.read_text().split():
        value = value << bits | int(word, 16)
    return value


def _looks_like_joystick(device: Path) -> bool:
    try:
        abs_bits = _sysfs_bitmap(device / "capabilities" / "abs")
        key_bits = _sysfs_bitmap(device / "capabilities" / "key")
        properties = _sysfs_bitmap(device / "properties")
    except (OSError, ValueError):
        return False
    if not (abs_bits & 1 and abs_bits & 2):          # ABS_X and ABS_Y
        return False
    if properties >> _INPUT_PROP_ACCELEROMETER & 1:
        return False
    if any(key_bits >> code & 1 for code in _NOT_JOYSTICK_KEYS):
        return False
    has_buttons = any(key_bits >> code & 1 for code in range(0x120, 0x140))
    return has_buttons or bin(abs_bits & 0xFF).count("1") >= 4


def find_joysticks(sys_input: Path = SYS_INPUT, dev_input: Path = DEV_INPUT) -> list[Found]:
    """Joysticks plugged in now, transmitters first.

    Reads only sysfs, so no device is opened (and nothing that is not a
    joystick is ever touched).
    """
    found = []
    nodes = sorted(
        (p for p in sys_input.glob("event*") if p.name[5:].isdigit()),
        key=lambda p: int(p.name[5:]),
    )
    for node in nodes:
        device = node / "device"
        if not _looks_like_joystick(device):
            continue
        try:
            name = (device / "name").read_text().strip()
            vendor = int((device / "id" / "vendor").read_text(), 16)
            product = int((device / "id" / "product").read_text(), 16)
        except (OSError, ValueError):
            continue
        path = str(dev_input / node.name)
        found.append(Found(path, name, vendor, product, os.access(path, os.R_OK)))
    return sorted(found, key=lambda f: not f.is_edgetx)
