"""When an arm switch may arm, the same rule as the flight controller's.

The switch must first be seen **off** on a live link, then switched on with the
throttle low. A lost link disarms, and the switch must be seen off again. The
AK firmware enforces this itself; the simulator's own controllers, which have
no firmware behind them, use this.
"""

from __future__ import annotations

import math

#: The firmware's ``throttle_low``.
THROTTLE_LOW = 0.05


class ArmGate:
    def __init__(self, throttle_low: float = THROTTLE_LOW) -> None:
        self.throttle_low = float(throttle_low)
        self.reset()

    def reset(self) -> None:
        self.armed = False
        #: The switch has been off since the link came up.
        self.seen_off = False
        #: The link dropped while armed and the pilot has not taken back control.
        self.failsafe = False
        #: Why the switch is not arming, for the screen; "" when nothing is wrong.
        self.reason = ""

    def update(self, *, link: bool, switch: bool, throttle: float) -> bool:
        """Feed one input sample; returns whether the motors may run."""
        if not link:
            self.failsafe = self.failsafe or self.armed
            self.armed = self.seen_off = False
            self.reason = "no radio link"
        elif not math.isfinite(throttle):
            self.armed = False
            self.reason = "throttle not valid"
        elif not switch:
            self.armed = False
            self.seen_off = True
            if self.failsafe and throttle > self.throttle_low:
                self.reason = "lower the throttle to clear the failsafe"
            else:
                self.failsafe = False
                self.reason = ""
        elif not self.armed:
            if self.failsafe or not self.seen_off:
                self.reason = "turn the arm switch OFF first"
            elif not (throttle <= self.throttle_low):
                self.reason = "throttle not low"
            else:
                self.armed = True
                self.reason = ""
        return self.armed
