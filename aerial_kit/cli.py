"""Canonical ``ak`` command dispatcher.

The protocol families are implemented by :mod:`aerial_kit.comms.cli`; the
simulator and teleoperation commands retain their original argument parsers.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from importlib.metadata import PackageNotFoundError, version


def build_parser(prog: str = "ak") -> argparse.ArgumentParser:
    """Return the top-level command-family help.

    Subcommand parsers stay with their implementations. This parser exists so
    ``ak --help`` advertises every family without duplicating hundreds of
    protocol and simulation options in the dispatcher.
    """
    parser = argparse.ArgumentParser(
        prog=prog,
        description=(
            "Aerial Kit radios, flight controllers, MAVLink vehicles, "
            "simulation, and teleoperation."
        ),
        epilog=(
            "Run '<command> --help' for command-specific options. "
            "For radio, fc and mavlink, --port, --host, --baud and --timeout may "
            "go before or after the command. "
            "Radio and flight-controller writes require --write; arm-capable "
            "commands add their own explicit confirmation. "
            "'help <command>' works too."
        ),
    )
    parser.add_argument(
        "-V", "--version", action="store_true", help="show the installed version and exit"
    )
    commands = parser.add_subparsers(dest="command", metavar="COMMAND")
    commands.add_parser(
        "radio",
        help="ELRS/CRSF radio status, identity, parameters, bench and teleop",
    )
    commands.add_parser(
        "fc",
        help="Aerial Kit AKP or Betaflight MSP flight-controller access",
    )
    commands.add_parser(
        "mavlink",
        help="PX4/ArduPilot MAVLink vehicle access",
    )
    commands.add_parser(
        "doctor",
        help="list serial endpoints and optionally identify a connected device",
    )
    commands.add_parser(
        "sim",
        help="run the Python simulation",
    )
    commands.add_parser(
        "teleop",
        help="fly the simulated vehicle with the keyboard",
    )
    commands.add_parser(
        "fly",
        help="live MuJoCo flying with an RC transmitter or the keyboard, no ROS",
    )
    commands.add_parser(
        "joystick",
        help="list, monitor and calibrate a USB joystick or transmitter",
    )
    return parser


def _exit_code(value: int | None) -> int:
    return 0 if value is None else value


def _installed_version() -> str:
    try:
        return version("aerial-kit")
    except PackageNotFoundError:
        return "unknown (not installed)"


def main(argv: Sequence[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if not args:
        build_parser().print_help(sys.stderr)
        return 2
    if args[0] == "help" and len(args) > 1 and args[1] != "help":
        return main([*args[1:], "--help"])
    if args[0] in {"-V", "--version"}:
        print(f"aerial-kit {_installed_version()}")
        return 0
    if args[0] in {"-h", "--help", "help"}:
        build_parser().print_help()
        return 0
    if args[0] == "doctor":
        from .doctor import main as doctor_main

        return _exit_code(doctor_main(args[1:]))
    if args and args[0] == "sim":
        from .sim.cli import main as sim_main

        return _exit_code(sim_main(args[1:], prog="ak sim"))
    if args and args[0] == "teleop":
        from .sim.teleop import main as teleop_main

        return _exit_code(teleop_main(args[1:], prog="ak teleop"))
    if args and args[0] == "fly":
        from .sim.fly import main as fly_main

        return _exit_code(fly_main(args[1:], prog="ak fly"))
    if args and args[0] == "joystick":
        from .joystick.cli import main as joystick_main

        return _exit_code(joystick_main(args[1:], prog="ak joystick"))
    if not args[0].startswith("-") and args[0] not in {"radio", "fc", "mavlink"}:
        build_parser().error(
            f"unknown command {args[0]!r}; choose from "
            "radio, fc, mavlink, doctor, sim, teleop, fly, joystick"
        )
    from .comms.cli import main as comms_main

    return comms_main(args, prog="ak")


if __name__ == "__main__":
    raise SystemExit(main())
