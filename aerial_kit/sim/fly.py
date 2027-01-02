"""``ak fly``: live MuJoCo flying with a transmitter or the keyboard, without ROS."""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence

KEYBOARD_HELP = """\
keyboard (without a joystick, or with --keyboard):
  Enter arm switch    M mode          Space/Shift throttle up/down
  W/S pitch           A/D roll        Q/E yaw         X centre the sticks
in every case:
  R reset             C swap camera   P pause         H help          Esc quit
"""


def build_parser(prog: str = "ak fly") -> argparse.ArgumentParser:
    from sim_py.fly.vehicles import AIRFRAMES, CONTROLLERS

    parser = argparse.ArgumentParser(
        prog=prog, formatter_class=argparse.RawDescriptionHelpFormatter,
        description="Fly the MuJoCo simulator live. Starts disarmed: arm with the throttle down.",
        epilog=KEYBOARD_HELP)
    parser.add_argument("--airframe", choices=AIRFRAMES, default="fpv_quad_5in")
    parser.add_argument("--controller", choices=CONTROLLERS, default="auto",
                        help="auto: the AK firmware where it can fly the airframe")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--joystick", nargs="?", const="", metavar="DEVICE",
                        help="use a joystick (event node or part of its name); without this "
                             "one is used if it is plugged in, else the keyboard")
    source.add_argument("--keyboard", action="store_true", help="ignore any joystick")
    parser.add_argument("--deadband", type=float, help="stick dead zone (default: the calibration's)")
    parser.add_argument("--expo", type=float, help="stick expo 0..1 (default: the calibration's)")
    parser.add_argument("--loop-hz", type=float, default=1000.0,
                        help="firmware loop rate; 500 halves the CPU needed")
    parser.add_argument("--wind", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                        metavar=("E", "N", "UP"), help="wind, m/s")
    parser.add_argument("--elevon-throw-deg", type=float, default=12.0,
                        help="full-stick elevon travel for --controller direct")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--no-shadows", action="store_true", help="faster drawing")
    parser.add_argument("--headless", action="store_true", help="no window (needs --seconds)")
    parser.add_argument("--seconds", type=float, help="stop after this long")
    return parser


def open_source(args: argparse.Namespace, keyboard, say=print):
    """The joystick if there is one to use, else the keyboard (and say which)."""
    from aerial_kit.joystick import RadioLink
    from aerial_kit.joystick.cli import open_found, resolve_profile, select_device
    from sim_py.fly.inputs import JoystickInput, KeyboardInput

    if not args.keyboard:
        named = args.joystick or None
        try:
            if sys.platform != "linux":
                raise LookupError("joystick input is Linux-only")
            found = select_device(named)
            device = open_found(found)
            try:
                profile, description = resolve_profile(device)
            except (LookupError, ValueError):
                device.close()
                raise
        except (LookupError, ValueError, OSError) as exc:
            # A device named on the command line must be the one that flies.
            if named is not None:
                raise
            say(f"no joystick: {exc}\nflying with the keyboard (Enter is the arm switch).")
        else:
            profile = profile.with_shaping(args.deadband, args.expo)
            name = device.info.name

            def reopen():
                return open_found(select_device(name))

            say(f"joystick: {name} ({device.info.usb_id}); {description}")
            warning = "" if profile.calibrated else "UNCALIBRATED default"
            return JoystickInput(RadioLink(device, profile, _quietly(reopen)), warning)
    return KeyboardInput(keyboard)


def _quietly(reopen):
    """A reconnect attempt that finds nothing is not an error."""

    def attempt():
        try:
            return reopen()
        except (LookupError, ValueError, OSError):
            return None

    return attempt


def _report(session, frame_delays=(), frames: int = 0, wall: float = 0.0) -> None:
    from sim_py.fly.session import percentile

    rate = f"{session.sim_time_s / wall:.2f}x real time" if wall > 0 else "0.00x real time"
    print(f"simulated {session.sim_time_s:.1f} s in {wall:.1f} s "
          f"({rate}), dropped {session.dropped_s:.2f} s"
          + (f", {frames / wall:.0f} frames/s" if frames and wall > 0 else ""))
    for label, samples in (("input to simulation", session.input_delays),
                           ("input to screen", frame_delays)):
        if samples:
            print(f"{label}: median {1000 * percentile(samples, 0.5):.1f} ms, "
                  f"95% {1000 * percentile(samples, 0.95):.1f} ms ({len(samples)} events)")


def main(argv: Sequence[str] | None = None, *, prog: str = "ak fly") -> int:
    try:
        from sim_py.fly.inputs import KeyboardInput
        from sim_py.fly.session import FlySession
        from sim_py.fly.vehicles import make_vehicle
        from sim_py.teleop.input_state import KeyboardState

        parser = build_parser(prog)
        args = parser.parse_args(argv)
        import mujoco  # noqa: F401
    except ImportError as exc:
        print(f"{prog} needs the fly extra ({exc}). Install it with: pip install 'aerial-kit[fly]'",
              file=sys.stderr)
        return 1
    if args.headless and args.seconds is None:
        parser.error("--headless needs --seconds")
    if args.seconds is not None and not (math.isfinite(args.seconds) and args.seconds > 0):
        parser.error("--seconds must be a positive number of seconds")
    if not (math.isfinite(args.loop_hz) and args.loop_hz > 0):
        parser.error("--loop-hz must be a positive number")

    keyboard = KeyboardState()
    try:
        source = open_source(args, keyboard)

        def build():
            vehicle = make_vehicle(args.airframe, args.controller, loop_hz=args.loop_hz,
                                   wind_mps=tuple(args.wind), elevon_throw_deg=args.elevon_throw_deg)
            # Keys cannot hold a hover on a raw throttle: give them a thrust-linear one.
            if isinstance(source, KeyboardInput):
                curve = getattr(vehicle, "use_thrust_throttle", None)
                if curve is not None:
                    curve()
            return vehicle

        print("building the aircraft...", flush=True)
        session = FlySession(build, source, log=lambda line: print(line, flush=True))
    except (LookupError, ValueError, RuntimeError, OSError) as exc:
        print(f"{prog}: {exc}", file=sys.stderr)
        return 1
    vehicle = session.vehicle
    if vehicle.notice:
        print(vehicle.notice)
    if isinstance(source, KeyboardInput) and vehicle.controller == "builtin":
        source.modes = ("angle", "mid", "acro")
    print(f"flying {vehicle.airframe} with the {vehicle.controller} controller. Disarmed.")

    start = time.monotonic()
    window = None
    try:
        if args.headless:
            while time.monotonic() - start < args.seconds:
                session.advance()
                time.sleep(0.001)
        else:
            from sim_py.fly.viewer import FlyWindow

            window = FlyWindow(session, keyboard, width=args.width, height=args.height,
                               shadows=not args.no_shadows)
            start = time.monotonic()
            window.run(args.seconds)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        print(f"{prog}: {exc}", file=sys.stderr)
        return 1
    finally:
        wall = time.monotonic() - start
        session.close()
    _report(session, window.frame_delays if window else (), window.frames if window else 0, wall)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
