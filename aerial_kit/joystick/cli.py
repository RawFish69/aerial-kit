"""``ak joystick``: list devices, show live values, calibrate. Read-only on the device."""

from __future__ import annotations

import argparse
import math
import select
import sys
import time
from collections.abc import Sequence

from .calibration import CalibrationError, Calibrator
from .device import Joystick, LinkState, control_label, parse_control
from .evdev import Found, find_joysticks, open_joystick
from .profile import Profile, default_profile, load_profile, profile_path, save_profile

PERMISSION_HELP = (
    "No permission to read it. Log in on the machine's own desktop (not over SSH), or add\n"
    "yourself to the 'input' group and log in again:  sudo usermod -aG input $USER")


def select_device(wanted: str | None = None) -> Found:
    """The device to use: ``wanted`` (a path or part of a name), else the first found."""
    found = find_joysticks()
    if wanted:
        import os

        real = os.path.realpath(wanted)
        matches = [f for f in found if f.path == real or wanted.lower() in f.name.lower()]
    else:
        matches = found
    if not matches:
        what = f"no joystick matching {wanted!r}" if wanted else "no joystick found"
        raise LookupError(f"{what}. Plug the radio in and choose 'USB Joystick (HID)' on its screen.")
    return matches[0]


def open_found(found: Found) -> Joystick:
    try:
        return open_joystick(found.path)
    except PermissionError as exc:
        raise LookupError(f"{found.path} ({found.name}): {PERMISSION_HELP}") from exc


def resolve_profile(joystick: Joystick) -> tuple[Profile, str]:
    """The saved calibration, else the EdgeTX default. LookupError if neither."""
    saved = load_profile(joystick.info)
    if saved is not None:
        missing = saved.missing_on(joystick.info)
        if not missing:
            return saved, f"calibration {profile_path(joystick.info)}"
        raise LookupError(f"the saved calibration no longer fits ({', '.join(missing)} missing); "
                          "run 'ak joystick calibrate'")
    default = default_profile(joystick.info)
    if default is None:
        raise LookupError(f"{joystick.info.name} is not calibrated; run 'ak joystick calibrate'")
    return default, "UNCALIBRATED EdgeTX AETR default (CH5 arm, CH6 mode)"


def _bar(fraction: float, width: int = 21) -> str:
    position = int(round(min(1.0, max(0.0, fraction)) * (width - 1)))
    return "[" + "".join("#" if i == position else "-" for i in range(width)) + "]"


def cmd_list(_args: argparse.Namespace) -> int:
    found = find_joysticks()
    if not found:
        print("No joystick found. Plug the radio in and choose 'USB Joystick (HID)' on its screen.")
        return 1
    for f in found:
        print(f"{f.path}  {f.vendor:04x}:{f.product:04x}  {f.name}"
              + ("  (EdgeTX)" if f.is_edgetx else "")
              + ("" if f.readable else "  [no permission]"))
    return 0


def _print_values(joystick: Joystick, profile: Profile | None) -> list[str]:
    info, lines = joystick.info, []
    functions = {c: n for n, c in profile.controls().items()} if profile else {}
    values = joystick.values()
    for code in sorted(info.axes):
        control = f"axis:{code}"
        r = info.axes[code]
        fraction = (values[control] - r.minimum) / max(1, r.maximum - r.minimum)
        lines.append(f"  {control_label(control, info):14s} {values[control]:6d} {_bar(fraction)} "
                     f"{functions.get(control, '')}")
    down = [control_label(f"button:{c}", info) for c in info.buttons if joystick.buttons[c]]
    named = [f"{n}={values[c]}" for c, n in functions.items() if parse_control(c)[0] == "button"]
    lines.append("  buttons down: " + (", ".join(down) if down else "none")
                 + (f"   ({', '.join(named)})" if named else ""))
    if profile is not None:
        roll, pitch, throttle, yaw = profile.sticks(values)
        lines.append(f"  roll {roll:+.2f}  pitch {pitch:+.2f}  yaw {yaw:+.2f}  "
                     f"throttle {throttle:4.0%}  arm {'ON ' if profile.arm.is_on(values[profile.arm.control]) else 'off'}")
    return lines


def cmd_monitor(args: argparse.Namespace) -> int:
    joystick = open_found(select_device(args.device))
    try:
        try:
            profile, source = resolve_profile(joystick)
        except LookupError as exc:
            profile, source = None, str(exc)
        print(f"{joystick.info.name} ({joystick.info.usb_id}) at {joystick.info.path}")
        print(f"mapping: {source}")
        print("Ctrl-C to stop.")
        interactive = sys.stdout.isatty()
        end = time.monotonic() + args.seconds if args.seconds else None
        drawn = 0
        while True:
            now = time.monotonic()
            state = joystick.poll(now)
            lines = [f"  link: {state.value}"] + _print_values(joystick, profile)
            if interactive:
                sys.stdout.write((f"\x1b[{drawn}F" if drawn else "")
                                 + "".join(f"\x1b[2K{line}\n" for line in lines))
                sys.stdout.flush()
                drawn = len(lines)
            else:
                print("\n".join(lines), flush=True)
            if state is LinkState.GONE:
                print("unplugged")
                return 1
            if end is not None and now >= end:
                return 0
            time.sleep(0.05 if interactive else 0.5)
    finally:
        joystick.close()


def _wait_for_enter(joystick: Joystick, calibrator: Calibrator) -> str:
    """Feed the calibrator until the user presses Enter (or types s / q)."""
    shown: str | None = None
    quiet_since: float | None = time.monotonic()
    while True:
        now = time.monotonic()
        state = joystick.poll(now)
        if state is LinkState.GONE:
            raise LookupError("the joystick was unplugged")
        if state is LinkState.WAITING and quiet_since is not None and now - quiet_since > 1.0:
            print("    nothing heard yet: move a stick and let it go", flush=True)
            quiet_since = None
        if state is LinkState.OK:
            calibrator.feed(joystick.values())
            moved = calibrator.moved()
            if moved != shown and moved is not None:
                shown = moved
                print(f"    seeing {control_label(moved, joystick.info)}", flush=True)
        if select.select([sys.stdin], [], [], 0.005)[0]:
            line = sys.stdin.readline()
            if not line:
                raise LookupError("input closed")
            return line.strip().lower()


def cmd_calibrate(args: argparse.Namespace) -> int:
    if not (math.isfinite(args.deadband) and 0.0 <= args.deadband < 0.5):
        raise ValueError("deadband must be between 0 and 0.5")
    if not (math.isfinite(args.expo) and 0.0 <= args.expo <= 1.0):
        raise ValueError("expo must be between 0 and 1")
    joystick = open_found(select_device(args.device))
    try:
        print(f"Calibrating {joystick.info.name} ({joystick.info.usb_id}).")
        print("Press Enter after each step; q quits without saving.\n")
        calibrator = Calibrator(joystick.info)
        while calibrator.step is not None:
            step = calibrator.step
            print(f"{calibrator.index + 1}. {step.prompt}"
                  + (" [s + Enter to skip]" if step.optional else ""))
            answer = _wait_for_enter(joystick, calibrator)
            if answer == "q":
                print("Not saved.")
                return 1
            try:
                if answer == "s":
                    calibrator.skip()
                    continue
                print(f"    -> {calibrator.confirm()}")
            except CalibrationError as exc:
                print(f"    {exc}. Try this step again.")
        profile = calibrator.profile(deadband=args.deadband, expo=args.expo)
        path = save_profile(profile, joystick.info)
        print(f"\nSaved {path}")
        print("Check it with 'ak joystick monitor', then fly with 'ak fly --joystick'.")
        return 0
    finally:
        joystick.close()


def build_parser(prog: str = "ak joystick") -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog=prog, description="Set up a USB joystick or RC transmitter (Linux). Reads only.")
    commands = parser.add_subparsers(dest="action", metavar="ACTION", required=True)
    commands.add_parser("list", help="joysticks plugged in now").set_defaults(run=cmd_list)
    monitor = commands.add_parser("monitor", help="show live axis, button and mapped values")
    monitor.add_argument("--device", help="event node or part of the device name")
    monitor.add_argument("--seconds", type=float, default=0.0, help="stop after this long")
    monitor.set_defaults(run=cmd_monitor)
    calibrate = commands.add_parser("calibrate", help="guided setup, saved per device")
    calibrate.add_argument("--device", help="event node or part of the device name")
    calibrate.add_argument("--deadband", type=float, default=0.01, help="stick dead zone, 0..0.5")
    calibrate.add_argument("--expo", type=float, default=0.0, help="stick expo, 0..1")
    calibrate.set_defaults(run=cmd_calibrate)
    return parser


def main(argv: Sequence[str] | None = None, *, prog: str = "ak joystick") -> int:
    parser = build_parser(prog)
    args = parser.parse_args(argv)
    if getattr(args, "action", None) == "monitor" and not (
        math.isfinite(args.seconds) and args.seconds >= 0.0
    ):
        parser.error("--seconds must be a non-negative finite number")
    if sys.platform != "linux":
        print(f"{prog}: joystick input is Linux-only; 'ak fly' works with the keyboard.", file=sys.stderr)
        return 1
    try:
        return int(args.run(args))
    except (LookupError, ValueError, OSError) as exc:
        print(f"{prog}: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print()
        return 0
