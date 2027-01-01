"""The joystick as the rest of the input layer sees it.

A *control* is named ``"axis:<code>"`` or ``"button:<code>"`` with the Linux
input event code, which stays the same across reconnects. Values are the raw
integers the device reports; turning them into stick positions is the
calibration profile's job.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum

#: EdgeTX's USB identity (and OpenTX's before it).
EDGETX_USB_ID = (0x1209, 0x4F54)

#: Names of the absolute axis codes a joystick is likely to report.
AXIS_NAMES = {
    0x00: "X", 0x01: "Y", 0x02: "Z", 0x03: "RX", 0x04: "RY", 0x05: "RZ",
    0x06: "THROTTLE", 0x07: "RUDDER", 0x08: "WHEEL", 0x09: "GAS", 0x0A: "BRAKE",
    0x10: "HAT0X", 0x11: "HAT0Y",
}


class LinkState(Enum):
    """Whether what the device last said can be acted on."""

    OK = "ok"
    #: Open, but it has not sent a report yet, so the values are not known.
    WAITING = "waiting"
    #: Still enumerated, but it stopped sending reports.
    STALLED = "stalled"
    #: Unplugged.
    GONE = "gone"


@dataclass(frozen=True)
class AxisRange:
    minimum: int
    maximum: int


@dataclass(frozen=True)
class DeviceInfo:
    path: str
    name: str
    vendor: int
    product: int
    axes: Mapping[int, AxisRange]
    buttons: tuple[int, ...]

    @property
    def usb_id(self) -> str:
        return f"{self.vendor:04x}:{self.product:04x}"

    @property
    def is_edgetx(self) -> bool:
        return (self.vendor, self.product) == EDGETX_USB_ID


def axis_control(code: int) -> str:
    return f"axis:{int(code)}"


def button_control(code: int) -> str:
    return f"button:{int(code)}"


def parse_control(control: str) -> tuple[str, int]:
    kind, _, code = str(control).partition(":")
    if kind not in ("axis", "button") or not code.isdigit():
        raise ValueError(f"not a control name: {control!r}")
    return kind, int(code)


def control_label(control: str, info: DeviceInfo | None = None) -> str:
    """``axis:2`` -> ``axis Z``; a button gets its number on the device."""
    kind, code = parse_control(control)
    if kind == "axis":
        return f"axis {AXIS_NAMES.get(code, code)}"
    if info is not None and code in info.buttons:
        return f"button {info.buttons.index(code) + 1}"
    return f"button code {code}"


class Joystick(ABC):
    """An open joystick. Call :meth:`poll` often; then read ``axes`` and ``buttons``."""

    info: DeviceInfo

    def __init__(self) -> None:
        self.axes: dict[int, int] = {}
        self.buttons: dict[int, bool] = {}
        #: ``time.monotonic()`` of the newest input event, if any has arrived.
        self.last_event_time: float | None = None

    @abstractmethod
    def poll(self, now: float) -> LinkState:
        """Take in everything the device has sent since the last call."""

    def close(self) -> None:
        """Release the device."""

    def values(self) -> dict[str, int]:
        """Every control's raw value, keyed by control name."""
        out = {axis_control(c): v for c, v in self.axes.items()}
        out.update({button_control(c): int(v) for c, v in self.buttons.items()})
        return out
