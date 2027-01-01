"""The twin wing in a banked turn, seen from a chase camera.

    python examples/showcase/twin_turn.py

The aircraft flies itself: the MuJoCo fixed-wing backend, L1/TECS guidance
round a 34 m circle and the airframe's elevon and motor allocation. The camera
follows the simulated position and heading. Mass, inertia and aerodynamics in
``twin_1104.yaml`` are design estimates, so this is not a prediction of how the
real aircraft will fly.

Writes ``docs/showcase/twin_turn.webp`` (still) and ``twin_turn_loop.webp``.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from PIL import Image

from scenery import make_terrain, scatter
from studio import MEDIA, Shot, Studio, save_clip, save_still, seamless, world_xml
from wings import Circle, fly, pose, vehicle_xml

PATH = Circle(radius_m=34.0, altitude_m=12.0, speed_mps=16.0, lead_m=10.0)
STILL_AT_S = 16.5
CLIP_FROM_S, CLIP_SECONDS, CLIP_FPS, FADE_FRAMES = 14.6, 4.0, 15, 10


def chase(flight, i: int) -> Shot:
    """Behind and a little outside the turn, slightly above."""
    return Shot(flight.position[i], 0.58, math.degrees(flight.heading(i)) - 22.0, -14.0, 40.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--stills-only", action="store_true", help="skip the looping clip")
    parser.add_argument("--out", type=lambda s: Path(s).resolve(), default=MEDIA)
    args = parser.parse_args()

    terrain = make_terrain(7)
    assets, body = vehicle_xml("twin")
    trees = scatter(terrain, 11, lambda x, y: abs(y + 1) < 9 and -44 < x < 40, count=380)
    xml, files = world_xml(terrain, trees, body, assets, 1920, 1080)
    studio = Studio(xml, files, terrain, 1920, 1080)
    end = max(STILL_AT_S, CLIP_FROM_S + CLIP_SECONDS + FADE_FRAMES / CLIP_FPS) + 0.1
    flight = fly("twin", PATH, end)

    i = int(round(STILL_AT_S / flight.dt))
    pose(studio, flight, i, "twin")
    print(f"still: {STILL_AT_S:g} s, {flight.airspeed[i]:.1f} m/s, bank {abs(flight.bank_deg(i)):.0f} deg")
    save_still(studio.render(chase(flight, i)), "twin_turn", args.out)
    if args.stills_only:
        return

    frames = []
    for k in range(int(CLIP_SECONDS * CLIP_FPS) + FADE_FRAMES):
        i = int(round((CLIP_FROM_S + k / CLIP_FPS) / flight.dt))
        pose(studio, flight, i, "twin")
        frames.append(studio.render(chase(flight, i)).resize((960, 540), Image.LANCZOS))
    save_clip(seamless(frames, FADE_FRAMES), "twin_turn_loop", CLIP_FPS, args.out)


if __name__ == "__main__":
    main()
