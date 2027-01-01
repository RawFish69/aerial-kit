"""The two ways to fly, both producing :class:`~aerial_kit.joystick.PilotInput`."""

from __future__ import annotations

from aerial_kit.joystick import PilotInput, RadioLink
from sim_py.teleop import input_state as ks


class JoystickInput:
    name = "joystick"

    def __init__(self, link: RadioLink, note: str = "") -> None:
        self.link = link
        self.describe = link.info.name
        #: Shown on screen, e.g. that the mapping is an unchecked default.
        self.warning = note

    def read(self, now: float) -> PilotInput:
        return self.link.read(now)

    def close(self) -> None:
        self.link.close()


class KeyboardInput:
    """The keyboard as a radio: sticks spring back, throttle stays where it was left.

    Held keys come from the teleop's :class:`~sim_py.teleop.input_state.KeyboardState`
    (WASD / arrows, Q/E, Space/Shift); Enter is the arm switch and M the mode
    switch. It never loses the link.
    """

    name = "keyboard"
    describe = "keyboard"
    warning = ""
    #: Fraction of full stick a held key gives.
    AUTHORITY = 0.5
    #: Throttle travel per second while Space or Shift is held.
    THROTTLE_RATE = 0.45

    def __init__(self, keyboard: ks.KeyboardState | None = None,
                 modes: tuple[str, ...] = ("angle", "acro")) -> None:
        self.keyboard = keyboard or ks.KeyboardState()
        self.modes = modes
        self.reset()

    def reset(self) -> None:
        self.arm = False
        self.throttle = 0.0
        self._mode = 0
        self._last: float | None = None

    def toggle_arm(self) -> None:
        self.arm = not self.arm

    def next_mode(self) -> None:
        self._mode = (self._mode + 1) % len(self.modes)

    def read(self, now: float) -> PilotInput:
        dt = 0.0 if self._last is None else min(0.1, max(0.0, now - self._last))
        self._last = now
        held = self.keyboard.is_active

        def axis(positive: str, negative: str) -> float:
            return self.AUTHORITY * (float(held(positive)) - float(held(negative)))

        climb = float(held(ks.CLIMB)) - float(held(ks.DESCEND))
        self.throttle = min(1.0, max(0.0, self.throttle + climb * self.THROTTLE_RATE * dt))
        return PilotInput(
            link=True,
            roll=axis(ks.RIGHT, ks.LEFT),
            pitch=axis(ks.FORWARD, ks.BACKWARD),
            yaw=axis(ks.YAW_RIGHT, ks.YAW_LEFT),
            throttle=self.throttle,
            arm=self.arm,
            mode=self.modes[self._mode],
        )

    def close(self) -> None:
        pass
