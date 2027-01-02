"""Which control does what, and how raw values become stick positions.

A profile is made by :mod:`~aerial_kit.joystick.calibration` and saved per
device under ``~/.config/aerial-kit/joystick/`` (``AERIAL_KIT_CONFIG_DIR`` or
``XDG_CONFIG_HOME`` move it). An EdgeTX radio also has a built-in default for
USB joystick *classic* mode with AETR channel order.

Stick signs: roll +1 right, pitch +1 stick forward, yaw +1 right, throttle 0
(down) to 1 (up).
"""

from __future__ import annotations

import json
import os
import re
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from .device import DeviceInfo, axis_control, parse_control

VERSION = 1
STICK_NAMES = ("roll", "pitch", "throttle", "yaw")
#: A switch is on past this fraction of its travel: the firmware's arm and mode
#: threshold (1300 of the 172..1811 receiver counts).
SWITCH_ON = 0.69


@dataclass(frozen=True)
class Axis:
    """A calibrated analog control. ``low`` is the raw value at -1 (throttle: 0),
    ``high`` at +1 (throttle: 1); a reversed channel simply has ``low > high``."""

    code: int
    low: int
    center: int
    high: int

    def stick(self, raw: int) -> float:
        """-1..1 about the centre."""
        offset = raw - self.center
        if offset == 0:
            return 0.0
        toward_high = (offset > 0) == (self.high > self.center)
        span = abs((self.high if toward_high else self.low) - self.center)
        if span == 0:
            return 0.0
        value = min(1.0, abs(offset) / span)
        return value if toward_high else -value

    def throttle(self, raw: int) -> float:
        """0..1 from ``low`` to ``high``; the centre plays no part."""
        if self.high == self.low:
            return 0.0
        return min(1.0, max(0.0, (raw - self.low) / (self.high - self.low)))


@dataclass(frozen=True)
class Switch:
    """A switch on an axis (channels 1-8) or a button (channels 9-32)."""

    control: str
    off: int
    on: int

    def travel(self, raw: int) -> float:
        """0 at the off position, 1 at the on position."""
        if self.on == self.off:
            return 0.0
        return (raw - self.off) / (self.on - self.off)

    def is_on(self, raw: int) -> bool:
        return self.travel(raw) > SWITCH_ON


def deadband_expo(value: float, deadband: float, expo: float) -> float:
    """Dead zone around the centre, then the usual cubic expo; keeps the ends at +/-1."""
    magnitude = abs(value)
    if magnitude <= deadband:
        return 0.0
    magnitude = (magnitude - deadband) / (1.0 - deadband)
    magnitude = (1.0 - expo) * magnitude + expo * magnitude ** 3
    return magnitude if value > 0 else -magnitude


@dataclass(frozen=True)
class Profile:
    roll: Axis
    pitch: Axis
    throttle: Axis
    yaw: Axis
    arm: Switch
    #: On position = angle (self-level), off = acro, between = the third mode.
    mode: Switch | None = None
    reset: Switch | None = None
    deadband: float = 0.01
    #: Radio-style expo on roll, pitch and yaw. The firmware keeps its own rates.
    expo: float = 0.0
    #: False for a built-in default that nobody has checked on this radio.
    calibrated: bool = True

    def __post_init__(self) -> None:
        if not 0.0 <= self.deadband < 0.5:
            raise ValueError("deadband must be between 0 and 0.5")
        if not 0.0 <= self.expo <= 1.0:
            raise ValueError("expo must be between 0 and 1")

    def controls(self) -> dict[str, str]:
        """Function name -> control name."""
        out = {n: axis_control(getattr(self, n).code) for n in STICK_NAMES}
        for name in ("arm", "mode", "reset"):
            switch = getattr(self, name)
            if switch is not None:
                out[name] = switch.control
        return out

    def missing_on(self, info: DeviceInfo) -> list[str]:
        """Functions whose control this device does not have."""
        missing = []
        for name, control in self.controls().items():
            kind, code = parse_control(control)
            if code not in (info.axes if kind == "axis" else info.buttons):
                missing.append(name)
        return missing

    def sticks(self, values: dict[str, int]) -> tuple[float, float, float, float]:
        """(roll, pitch, throttle, yaw) after calibration, dead zone and expo."""
        def centred(axis: Axis) -> float:
            return deadband_expo(axis.stick(values[axis_control(axis.code)]), self.deadband, self.expo)

        throttle = self.throttle.throttle(values[axis_control(self.throttle.code)])
        # Dead zone at both ends, so a jittery bottom still reads zero.
        span = 1.0 - 2.0 * self.deadband
        throttle = min(1.0, max(0.0, (throttle - self.deadband) / span))
        return centred(self.roll), centred(self.pitch), throttle, centred(self.yaw)

    def with_shaping(self, deadband: float | None = None, expo: float | None = None) -> "Profile":
        return replace(self, deadband=self.deadband if deadband is None else deadband,
                       expo=self.expo if expo is None else expo)

    def to_dict(self) -> dict:
        return {"version": VERSION, **asdict(self)}

    @classmethod
    def from_dict(cls, data: dict) -> "Profile":
        if not isinstance(data, dict):
            raise ValueError("profile must be a JSON object")
        if data.get("version") != VERSION:
            raise ValueError(f"profile version {data.get('version')!r}, expected {VERSION}")
        try:
            sticks = {n: Axis(**{k: int(v) for k, v in data[n].items()}) for n in STICK_NAMES}
            switches = {}
            for name in ("arm", "mode", "reset"):
                entry = data.get(name)
                if entry is not None:
                    parse_control(entry["control"])
                    switches[name] = Switch(str(entry["control"]), int(entry["off"]), int(entry["on"]))
            if "arm" not in switches:
                raise ValueError("profile has no arm switch")
            return cls(roll=sticks["roll"], pitch=sticks["pitch"], throttle=sticks["throttle"],
                       yaw=sticks["yaw"], arm=switches["arm"], mode=switches.get("mode"),
                       reset=switches.get("reset"), deadband=float(data.get("deadband", 0.01)),
                       expo=float(data.get("expo", 0.0)), calibrated=bool(data.get("calibrated", True)))
        except (KeyError, TypeError, AttributeError) as exc:
            raise ValueError(f"profile is incomplete: {exc}") from exc


def default_profile(info: DeviceInfo) -> Profile | None:
    """EdgeTX classic mode, AETR: CH1-4 sticks, CH5 arm, CH6 mode. None for other devices."""
    if not info.is_edgetx or any(code not in info.axes for code in range(6)):
        return None

    def axis(code: int) -> Axis:
        r = info.axes[code]
        return Axis(code, r.minimum, (r.minimum + r.maximum + 1) // 2, r.maximum)

    def switch(code: int) -> Switch:
        r = info.axes[code]
        return Switch(axis_control(code), r.minimum, r.maximum)

    return Profile(roll=axis(0), pitch=axis(1), throttle=axis(2), yaw=axis(3),
                   arm=switch(4), mode=switch(5), calibrated=False)


def config_dir() -> Path:
    override = os.environ.get("AERIAL_KIT_CONFIG_DIR")
    if override:
        return Path(override)
    base = os.environ.get("XDG_CONFIG_HOME") or os.path.join(os.path.expanduser("~"), ".config")
    return Path(base) / "aerial-kit"


def profile_path(info: DeviceInfo) -> Path:
    """One file per device: USB ids and name."""
    name = re.sub(r"[^A-Za-z0-9]+", "-", info.name).strip("-").lower() or "joystick"
    return config_dir() / "joystick" / f"{info.vendor:04x}-{info.product:04x}-{name}.json"


def save_profile(profile: Profile, info: DeviceInfo) -> Path:
    path = profile_path(info)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps({"device": info.name, **profile.to_dict()}, indent=2) + "\n")
    os.replace(temporary, path)
    return path


def load_profile(info: DeviceInfo) -> Profile | None:
    """The saved calibration for this device, or None. ValueError if it is damaged."""
    path = profile_path(info)
    try:
        text = path.read_text()
    except FileNotFoundError:
        return None
    try:
        return Profile.from_dict(json.loads(text))
    except (ValueError, json.JSONDecodeError) as exc:
        raise ValueError(f"{path}: {exc}. Run 'ak joystick calibrate' again.") from exc
