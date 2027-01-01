"""A joystick and its profile, seen as a radio link.

:class:`RadioLink` turns the device into :class:`PilotInput`. When the device
is unplugged, has stopped reporting or has not reported yet, ``link`` is False
and the input carries no stick positions at all: whatever flies the aircraft
must treat that as a lost radio, never as the last position held. An unplugged
device is looked for again.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from .device import Joystick, LinkState
from .profile import Profile


@dataclass(frozen=True)
class PilotInput:
    """One sample of what the pilot is asking for."""

    link: bool
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    throttle: float = 0.0
    #: The arm switch position (not whether anything is armed).
    arm: bool = False
    #: "angle", "acro" or "mid" (the third position).
    mode: str = "angle"
    reset: bool = False
    #: Why there is no link.
    note: str = ""
    #: ``time.monotonic()`` of the newest input event behind this sample.
    event_time: float | None = None


_NOTES = {
    LinkState.WAITING: "waiting for the radio (move a stick)",
    LinkState.STALLED: "radio stopped sending",
    LinkState.GONE: "joystick unplugged",
}


class RadioLink:
    #: How often an unplugged joystick is looked for.
    RETRY_S = 0.5

    def __init__(self, device: Joystick, profile: Profile,
                 reopen: Callable[[], Joystick | None] | None = None) -> None:
        missing = profile.missing_on(device.info)
        if missing:
            raise ValueError(f"{device.info.name} has no control for {', '.join(missing)}; "
                             "run 'ak joystick calibrate'")
        self.device: Joystick | None = device
        self.info = device.info
        self.profile = profile
        self._reopen = reopen
        self._retry_at = 0.0
        self.state = LinkState.WAITING

    def read(self, now: float) -> PilotInput:
        if self.device is None:
            self._try_reopen(now)
        if self.device is None:
            return PilotInput(link=False, note=_NOTES[LinkState.GONE])
        self.state = self.device.poll(now)
        device = self.device
        if self.state is LinkState.GONE:
            device.close()
            self.device = None
            self._retry_at = now + self.RETRY_S
        if self.state is not LinkState.OK:
            return PilotInput(link=False, note=_NOTES[self.state])

        profile, values = self.profile, device.values()
        roll, pitch, throttle, yaw = profile.sticks(values)
        mode = "angle"
        if profile.mode is not None:
            travel = profile.mode.travel(values[profile.mode.control])
            mode = "angle" if travel > 0.69 else "acro" if travel < 0.31 else "mid"
        return PilotInput(
            link=True, roll=roll, pitch=pitch, yaw=yaw, throttle=throttle,
            arm=profile.arm.is_on(values[profile.arm.control]), mode=mode,
            reset=profile.reset is not None and profile.reset.is_on(values[profile.reset.control]),
            event_time=device.last_event_time)

    def _try_reopen(self, now: float) -> None:
        if self._reopen is None or now < self._retry_at:
            return
        self._retry_at = now + self.RETRY_S
        try:
            device = self._reopen()
        except OSError:
            return          # still settling (permissions arrive a moment after the node)
        if device is None:
            return
        if self.profile.missing_on(device.info):
            device.close()  # same radio, different joystick layout: recalibrate
            return
        self.device = device

    def close(self) -> None:
        if self.device is not None:
            self.device.close()
            self.device = None
