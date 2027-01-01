"""A joystick made of Python, for tests and for trying the code without hardware."""

from __future__ import annotations

from collections.abc import Mapping

from .device import EDGETX_USB_ID, AxisRange, DeviceInfo, Joystick, LinkState, parse_control


def edgetx_info(path: str = "simulated") -> DeviceInfo:
    """What an EdgeTX radio in classic joystick mode looks like to Linux.

    CH1..CH8 are eight 11-bit axes and CH9..CH32 are 24 buttons.
    """
    axes = {code: AxisRange(0, 2047) for code in range(8)}
    buttons = tuple(range(0x130, 0x140)) + tuple(range(0x2C0, 0x2C8))
    return DeviceInfo(path, "EdgeTX Simulated Joystick", *EDGETX_USB_ID, axes, buttons)


#: EdgeTX channel number (1-based) -> control, classic mode.
def edgetx_channel(channel: int) -> str:
    if 1 <= channel <= 8:
        return f"axis:{channel - 1}"
    if 9 <= channel <= 32:
        return f"button:{edgetx_info().buttons[channel - 9]}"
    raise ValueError(f"EdgeTX has channels 1..32, not {channel}")


class SimulatedJoystick(Joystick):
    """A joystick a test moves by hand."""

    def __init__(self, info: DeviceInfo | None = None,
                 initial: Mapping[str, int] | None = None) -> None:
        super().__init__()
        self.info = info or edgetx_info()
        self.axes = {code: (r.minimum + r.maximum + 1) // 2 for code, r in self.info.axes.items()}
        self.buttons = {code: False for code in self.info.buttons}
        self.state = LinkState.OK
        self.closed = False
        for control, value in (initial or {}).items():
            self.set(control, value)

    def set(self, control: str, value: int, *, at: float | None = None) -> None:
        kind, code = parse_control(control)
        if kind == "axis":
            if code not in self.axes:
                raise ValueError(f"no {control} on this device")
            self.axes[code] = int(value)
        else:
            if code not in self.buttons:
                raise ValueError(f"no {control} on this device")
            self.buttons[code] = bool(value)
        if at is not None:
            self.last_event_time = at

    def channel(self, number: int, value: float, *, at: float | None = None) -> None:
        """Set an EdgeTX channel, -1..+1, the way the radio reports it."""
        control = edgetx_channel(number)
        if control.startswith("axis"):
            self.set(control, min(2047, max(0, 1024 + round(value * 1024))), at=at)
        else:
            self.set(control, int(value > 0), at=at)

    def unplug(self) -> None:
        self.state = LinkState.GONE

    def freeze(self) -> None:
        """Stay plugged in but stop sending, as a hung radio would."""
        self.state = LinkState.STALLED

    def poll(self, now: float) -> LinkState:
        return self.state

    def close(self) -> None:
        self.closed = True
