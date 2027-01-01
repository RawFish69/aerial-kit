"""The single wing in a climbing turn, with the path it has flown.

    python examples/showcase/single_climb.py

The aircraft flies itself: the MuJoCo single-wing backend, L1/TECS guidance up
a 60 m radius helix and the airframe's elevon and motor allocation. The orange
line is the simulated position over the last few seconds. Every mass,
aerodynamic and propulsion value in ``single_2205.yaml`` is a placeholder
estimate, so this is not a prediction of how the real aircraft will fly.

Writes ``docs/showcase/single_climb.webp``.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from scenery import make_terrain, scatter
from studio import MEDIA, Shot, Studio, save_still, trail, world_xml
from wings import Circle, fly, pose, vehicle_xml

PATH = Circle(radius_m=60.0, altitude_m=20.0, climb_mps=0.9, speed_mps=19.0, lead_m=16.0)
STILL_AT_S, TRAIL_S = 21.0, 6.0


def view(flight, i: int) -> Shot:
    """Ahead and to one side, looking back down the climb."""
    heading = math.degrees(flight.heading(i))
    return Shot(flight.position[i], 0.98, heading + 212.0, -16.0, 42.0)


def build(width: int = 1920, height: int = 1080):
    terrain = make_terrain(7)
    flight = fly("single", PATH, STILL_AT_S + 0.1)
    i = int(round(STILL_AT_S / flight.dt))
    # The line stops short of the tail so it never runs into the aircraft.
    flown = flight.position[int(round((STILL_AT_S - TRAIL_S) / flight.dt)):i + 1]
    behind = np.linalg.norm(flown - flight.position[i], axis=1) > 0.16     # stop at the tail
    path = flown[behind]
    assets, body = vehicle_xml("single")
    scenery = scatter(terrain, 11, lambda x, y: abs(y + 1) < 9 and -44 < x < 40, count=380)
    scenery += trail(path, 0.004, (1.0, 0.45, 0.05), alpha=(0.15, 0.9), dash=(2, 1))
    xml, files = world_xml(terrain, scenery, body, assets, width, height)
    return Studio(xml, files, terrain, width, height), flight, i


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=lambda s: Path(s).resolve(), default=MEDIA)
    args = parser.parse_args()

    studio, flight, i = build()
    pose(studio, flight, i, "single")
    climb = float(np.diff(flight.position[i - 100:i + 1:100, 2])[0]) / (100 * flight.dt)
    print(f"still: {STILL_AT_S:g} s, {flight.airspeed[i]:.1f} m/s, bank {abs(flight.bank_deg(i)):.0f} deg, "
          f"climbing {climb:.1f} m/s")
    save_still(studio.render(view(flight, i)), "single_climb", args.out)


if __name__ == "__main__":
    main()
