"""Keep an aircraft flying in real time from a pilot input. No window here.

:meth:`FlySession.advance` is called often. It reads the input, hands it to the
aircraft and simulates up to the present in slices of a few milliseconds,
reading the input again between slices. A simulation that cannot keep up is
slowed down (and says so), never allowed to run further and further behind.
"""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Callable

from .vehicles import Vehicle

#: Longest stretch simulated between two looks at the input.
SLICE_S = 0.004
#: Simulated time owed beyond this is dropped.
MAX_BACKLOG_S = 0.1
#: One call never simulates for longer than this in wall time, so the screen is drawn.
MAX_BUSY_S = 0.03


def percentile(samples, fraction: float) -> float:
    ordered = sorted(samples)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))] if ordered else float("nan")


class FlySession:
    def __init__(self, make_vehicle: Callable[[], Vehicle], source,
                 clock: Callable[[], float] = time.monotonic,
                 log: Callable[[str], None] | None = None) -> None:
        self._make = make_vehicle
        #: Told about arming, failsafe, link and crash changes.
        self._log = log
        self._said: tuple[str, str, str] = ("disarmed", "", "")
        self.source = source
        self.clock = clock
        self.paused = False
        self.reset_requested = False
        self.resets = 0
        self.dropped_s = 0.0
        #: Input event -> first simulation step that used it, seconds.
        self.input_delays: deque[float] = deque(maxlen=4000)
        self._reset_held = False
        self._last_event: float | None = None
        self._window: deque[tuple[float, float]] = deque()
        self.sim_time_s = 0.0
        self.vehicle = make_vehicle()
        self._last: float | None = None
        self._debt = 0.0

    def reset(self) -> None:
        """A fresh, disarmed aircraft on the ground (or in the hand)."""
        self.vehicle.close()
        self.vehicle = self._make()
        reset = getattr(self.source, "reset", None)
        if reset is not None:
            reset()
        self.resets += 1
        self.reset_requested = False
        self._last, self._debt = None, 0.0
        self._window.clear()
        self._say("reset: a fresh aircraft")
        self._said = ("disarmed", "", "")

    def _say(self, text: str) -> None:
        if self._log is not None:
            self._log(f"[{self.sim_time_s:7.1f} s] {text}")

    def _report_changes(self) -> None:
        vehicle = self.vehicle
        pilot = vehicle.pilot
        now = (vehicle.status, "" if pilot.link else pilot.note or "no input", vehicle.crashed)
        if now == self._said:
            return
        status, lost, crashed = now
        if lost != self._said[1]:
            self._say(f"radio link lost: {lost}" if lost else "radio link up")
        if status != self._said[0]:
            self._say(status)
        if crashed:
            self._say(f"crashed: {crashed}")
        self._said = now

    def _read(self):
        pilot = self.source.read(self.clock())
        self.vehicle.apply(pilot)
        return pilot

    def advance(self) -> float:
        """Catch the simulation up with the clock; returns the seconds simulated."""
        now = self.clock()
        if self._last is None:
            self._last = now
        self._debt += now - self._last
        self._last = now
        if self._debt > MAX_BACKLOG_S:
            self.dropped_s += self._debt - MAX_BACKLOG_S
            self._debt = MAX_BACKLOG_S

        pilot = self._read()
        pressed = pilot.link and pilot.reset
        if self.reset_requested or (pressed and not self._reset_held):
            self._reset_held = pressed
            self.reset()
            return 0.0
        self._reset_held = pressed

        if self.paused or self.vehicle.crashed:
            self._debt = 0.0
            self._report_changes()
            return 0.0

        done = 0.0
        step = max(0.001, self.vehicle.dt)
        while self._debt >= step:
            chunk = step * int(min(self._debt, SLICE_S) / step + 1e-9)
            event = pilot.event_time
            self.vehicle.advance(chunk)
            if event is not None and event != self._last_event:
                self._last_event = event
                self.input_delays.append(self.clock() - event)
            self._debt -= chunk
            done += chunk
            if self.vehicle.crashed or self.clock() - now > MAX_BUSY_S:
                break
            if self._debt >= step:
                pilot = self._read()

        self.sim_time_s += done
        self._report_changes()
        self._window.append((self.clock(), done))
        while len(self._window) > 2 and self._window[-1][0] - self._window[0][0] > 1.0:
            self._window.popleft()
        return done

    @property
    def realtime_factor(self) -> float:
        """Simulated seconds per wall second over the last second (1.0 = real time)."""
        if len(self._window) < 2:
            return 1.0
        span = self._window[-1][0] - self._window[0][0]
        if span < 0.2:
            return 1.0
        return sum(d for _, d in list(self._window)[1:]) / span

    def close(self) -> None:
        self.vehicle.close()
        self.source.close()
