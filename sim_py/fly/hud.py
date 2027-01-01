"""What the screen says, as plain data (the viewer only draws it)."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .session import FlySession

RED = (0.75, 0.12, 0.10)
AMBER = (0.70, 0.45, 0.05)
GREEN = (0.10, 0.45, 0.20)

HELP_JOYSTICK = "R reset   C swap camera   P pause   H help   Esc quit"
HELP_KEYBOARD = ("Enter arm switch   M mode   Space/Shift throttle\n"
                 "W/S pitch   A/D roll   Q/E yaw   X centre\n"
                 "R reset   C swap camera   P pause   H help   Esc quit")


@dataclass(frozen=True)
class Hud:
    #: (label, value) rows for the top left corner.
    rows: tuple[tuple[str, str], ...]
    #: (text, colour) across the top, or None.
    banner: tuple[str, tuple[float, float, float]] | None
    #: (roll, pitch, throttle, yaw) for the stick monitor; None with no link.
    sticks: tuple[float, float, float, float] | None
    help: str = ""


def banner_for(session: FlySession) -> tuple[str, tuple[float, float, float]] | None:
    vehicle = session.vehicle
    pilot = vehicle.pilot
    if vehicle.crashed:
        return f"CRASHED: {vehicle.crashed}. Press R to reset.", RED
    if not pilot.link:
        state = "" if vehicle.status == "disarmed" else f" ({vehicle.status})"
        return f"NO RADIO LINK: {pilot.note or 'no input'}{state}", RED
    if vehicle.status in ("failsafe", "circling down"):
        return f"FAILSAFE ({vehicle.status}): arm switch OFF, throttle down", RED
    if session.paused:
        return "PAUSED", AMBER
    if vehicle.not_arming:
        return f"NOT ARMING: {vehicle.not_arming}", AMBER
    if vehicle.waiting_for_launch:
        if vehicle.armed:
            return "ARMED in the hand: raise the throttle to launch", GREEN
        return "Held in the hand: throttle down, then arm", GREEN
    return None


def _slow(realtime_factor: float, controller: str) -> str:
    if realtime_factor >= 0.95:
        return ""
    return "  SLOW" + (" (try --loop-hz 500)" if controller == "firmware" else "")


def build_hud(session: FlySession, *, show_help: bool = True) -> Hud:
    vehicle = session.vehicle
    pilot = vehicle.pilot
    state = vehicle.state()
    velocity = np.asarray(state.velocity, dtype=float)
    if vehicle.waiting_for_launch:          # held still, whatever the launch speed will be
        speed = "0.0 m/s"
    else:
        speed = f"{float(np.linalg.norm(velocity)):.1f} m/s"
        if vehicle.is_wing and state.airspeed_mps is not None:
            speed += f"  (air {state.airspeed_mps:.1f})"
    rtf = session.realtime_factor
    rows = [
        ("state", vehicle.status.upper()),
        ("mode", vehicle.mode_label),
        ("throttle", f"{pilot.throttle:.0%}" if pilot.link else "--"),
        ("speed", speed),
        ("height", f"{vehicle.on_ground_height_m:.1f} m"),
        ("aircraft", f"{vehicle.airframe}  [{vehicle.controller}]"),
        ("input", session.source.describe[:40]),
        ("sim", f"{rtf:.2f}x real time" + _slow(rtf, vehicle.controller)),
    ]
    if session.source.warning:
        rows.append(("mapping", session.source.warning))
    sticks = (pilot.roll, pilot.pitch, pilot.throttle, pilot.yaw) if pilot.link else None
    text = HELP_KEYBOARD if session.source.name == "keyboard" else HELP_JOYSTICK
    return Hud(tuple(rows), banner_for(session), sticks, text if show_help else "")
