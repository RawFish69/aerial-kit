"""Guided calibration: move one thing at a time and see which control moved.

No assumption is made about the channel order or the radio's mixer: each step
takes the control that moved most, and the first direction it moved gives the
sign. :class:`Calibrator` is fed raw values and told when the pilot confirms a
step, so a test can run it without a terminal.
"""

from __future__ import annotations

from dataclasses import dataclass

from .device import DeviceInfo, control_label, parse_control
from .profile import Axis, Profile, Switch

#: Part of an axis's range that counts as a deliberate movement.
MOVED = 0.3
#: A stick must be swept at least this far each way from where it rests.
SWEPT = 0.3


@dataclass(frozen=True)
class Step:
    key: str
    prompt: str
    optional: bool = False


STEPS = (
    Step("rest", "Centre both sticks, pull the throttle fully DOWN, arm switch OFF, "
                 "mode switch in the ACRO position. Do not touch."),
    Step("throttle", "Move the THROTTLE fully UP, then fully down again."),
    Step("roll", "Move ROLL fully RIGHT first, then fully left, then let go."),
    Step("pitch", "Move PITCH fully FORWARD (up) first, then fully back, then let go."),
    Step("yaw", "Move YAW fully RIGHT first, then fully left, then let go."),
    Step("arm", "Flip the ARM switch ON, then OFF again."),
    Step("mode", "Flip the MODE switch to ANGLE (self-level) and leave it there.", optional=True),
    Step("reset", "Press the switch to use for RESET after a crash, then release it.",
         optional=True),
)


class CalibrationError(ValueError):
    """The step did not see what it needs; do it again."""


class Calibrator:
    def __init__(self, info: DeviceInfo) -> None:
        self.info = info
        self.index = 0
        self.rest: dict[str, int] = {}
        self._latest: dict[str, int] = {}
        self._results: dict[str, Axis | Switch] = {}
        self._used: dict[str, str] = {}          # control -> function
        self._begin()

    @property
    def step(self) -> Step | None:
        return STEPS[self.index] if self.index < len(STEPS) else None

    def _begin(self) -> None:
        self._low: dict[str, int] = {}
        self._high: dict[str, int] = {}
        self._first: dict[str, int] = {}          # control -> +1 / -1

    def _span(self, control: str) -> float:
        kind, code = parse_control(control)
        if kind == "button":
            return 1.0
        axis = self.info.axes[code]
        return max(1, axis.maximum - axis.minimum)

    def feed(self, values: dict[str, int]) -> None:
        """Take the device's current raw values."""
        self._latest = dict(values)
        step = self.step
        if step is None or step.key == "rest":
            return
        for control, value in values.items():
            self._low[control] = min(value, self._low.get(control, value))
            self._high[control] = max(value, self._high.get(control, value))
            offset = value - self.rest.get(control, value)
            if control not in self._first and abs(offset) >= MOVED * self._span(control):
                self._first[control] = 1 if offset > 0 else -1

    def moved(self) -> str | None:
        """The control that has moved most during this step (for live feedback)."""
        candidates = [(self._excursion(c), c) for c in self._first if c not in self._used]
        return max(candidates)[1] if candidates else None

    def _excursion(self, control: str) -> float:
        rest = self.rest.get(control, 0)
        return max(self._high[control] - rest, rest - self._low[control]) / self._span(control)

    def confirm(self) -> str:
        """Finish the current step. Returns what was found; raises to repeat it."""
        step = self.step
        if step is None:
            raise CalibrationError("calibration is already complete")
        if step.key == "rest":
            if not self._latest:
                raise CalibrationError("nothing has been read from the device yet")
            self.rest = dict(self._latest)
            found = "centre positions recorded"
        else:
            control = self.moved()
            if control is None:
                taken = [self._used[c] for c in self._first if c in self._used]
                self._begin()
                if taken:
                    raise CalibrationError(
                        f"only the control already used for {taken[0]} moved; move another one")
                raise CalibrationError("no movement seen; move it all the way")
            try:
                found = self._record(step.key, control)
            except CalibrationError:
                self._begin()
                raise
        self.index += 1
        self._begin()
        return found

    def skip(self) -> None:
        step = self.step
        if step is None or not step.optional:
            raise CalibrationError("this step cannot be skipped")
        self.index += 1
        self._begin()

    def _record(self, key: str, control: str) -> str:
        kind, code = parse_control(control)
        rest = self.rest[control]
        sign = self._first[control]
        label = control_label(control, self.info)
        if key in ("throttle", "roll", "pitch", "yaw"):
            if kind != "axis":
                raise CalibrationError(f"{key} must be an axis, but {label} moved")
            span = self._span(control)
            low, high = self._low[control], self._high[control]
            if key == "throttle":
                if high - low < 2 * SWEPT * span:
                    raise CalibrationError("move the throttle through its whole travel")
                bottom, top = (low, high) if sign > 0 else (high, low)
                self._results[key] = Axis(code, bottom, (low + high + 1) // 2, top)
            else:
                if high - rest < SWEPT * span or rest - low < SWEPT * span:
                    raise CalibrationError(f"move {key} fully in both directions")
                positive, negative = (high, low) if sign > 0 else (low, high)
                self._results[key] = Axis(code, negative, rest, positive)
            reversed_ = self._results[key].high < self._results[key].low  # type: ignore[union-attr]
            found = f"{label}{', reversed' if reversed_ else ''}"
        else:
            if kind == "button":
                on = 1 - rest
            elif key == "mode":
                on = self._latest[control]        # left in the angle position
                if abs(on - rest) < MOVED * self._span(control):
                    raise CalibrationError("leave the switch in the ANGLE position, then press Enter")
            else:
                on = self._high[control] if sign > 0 else self._low[control]
            self._results[key] = Switch(control, rest, on)
            found = label
        self._used[control] = key
        return found

    def profile(self, *, deadband: float = 0.01, expo: float = 0.0) -> Profile:
        if self.step is not None:
            raise CalibrationError("calibration is not finished")
        results = dict(self._results)
        return Profile(deadband=deadband, expo=expo, **results)  # type: ignore[arg-type]
