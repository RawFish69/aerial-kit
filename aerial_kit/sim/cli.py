"""Command-line entry point for the optional aerial-kit simulator."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import math
from dataclasses import replace
from importlib.util import find_spec
from importlib.resources import as_file, files
from pathlib import Path
import sys

from aerial_kit.visualization import plot_simulation

from .api import load_config, run_simulation


def _parser(prog: str | None = None) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog=prog, description="Run an aerial-kit simulation.")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--config", type=Path, help="Simulation YAML file.")
    source.add_argument(
        "--example",
        choices=["quadrotor", "fixed-wing"],
        default="quadrotor",
        help="Bundled scenario to run when --config is not supplied.",
    )
    parser.add_argument(
        "--planner",
        choices=["straight", "astar", "rrt", "rrtstar", "rrt*", "dubins"],
        help="Override path planner (default: path.planner_type from the config).",
    )
    parser.add_argument("--controller", help="Override controller type.")
    parser.add_argument("--backend", help="Override dynamics backend.")
    parser.add_argument("--airframe", help="Override airframe.")
    parser.add_argument("--terrain", choices=["forest", "mountains", "plains"], help="Override terrain type.")
    parser.add_argument("--sim-time", type=float, help="Override duration in seconds.")
    parser.add_argument("--dt", type=float, help="Override integration timestep.")
    parser.add_argument("--save", type=Path, help="Save the resulting plot.")
    parser.add_argument("--no-show", action="store_true", help="Do not open a plot window.")
    parser.add_argument("--teleop", action="store_true", help="Fly interactively with the keyboard.")
    return parser


def main(argv: Sequence[str] | None = None, *, prog: str | None = None) -> None:
    parser = _parser(prog)
    args = parser.parse_args(argv)
    if args.dt is not None and not (math.isfinite(args.dt) and args.dt > 0):
        parser.error("--dt must be a positive number of seconds")
    if args.sim_time is not None and not (
        math.isfinite(args.sim_time)
        # Teleop reads 0 as "until the pilot exits".
        and (args.sim_time > 0 or (args.teleop and args.sim_time == 0))
    ):
        parser.error("--sim-time must be a positive number of seconds")
    try:
        _run(args, parser.prog)
    except _user_errors() as exc:
        raise SystemExit(f"{parser.prog}: {exc}") from None


def _user_errors() -> tuple[type[Exception], ...]:
    """Failures caused by the arguments, config file or missing extras."""
    errors: tuple[type[Exception], ...] = (ImportError, OSError, RuntimeError, ValueError)
    try:
        import yaml
    except ImportError:
        return errors
    return (*errors, yaml.YAMLError)


def _window_backend_problem() -> str | None:
    """Name of the Matplotlib backend if it cannot open a window."""
    try:
        import matplotlib
        import matplotlib.pyplot  # noqa: F401  (selects the backend)
    except ImportError:
        return None  # plot_simulation reports the missing extra
    name = str(matplotlib.get_backend())
    file_only = {"agg", "cairo", "pdf", "pgf", "ps", "svg", "template"}
    return name if name.lower() in file_only else None


def _run(args: argparse.Namespace, prog: str) -> None:
    example_file = "fixed_wing.yaml" if args.example == "fixed-wing" else "quadrotor.yaml"
    default_resource = files("aerial_kit.sim.defaults").joinpath(example_file)
    with as_file(default_resource) as default_path:
        config = load_config(args.config or default_path)

    # The planner is read from path_cfg at plan time, so override it in place
    # rather than adding a competing top-level field.
    path_cfg = config.path_cfg
    if args.planner:
        path_cfg = {**path_cfg, "planner_type": args.planner}

    config = replace(
        config,
        path_cfg=path_cfg,
        controller_name=args.controller or config.controller_name,
        backend_name=args.backend or config.backend_name,
        airframe_name=args.airframe or config.airframe_name,
        terrain_override=args.terrain or config.terrain_override,
        sim_time=(
            args.sim_time
            if args.sim_time is not None
            else (0.0 if args.teleop else config.sim_time)
        ),
        dt=args.dt if args.dt is not None else config.dt,
    )
    if str(config.backend_name).lower().startswith("mujoco") and find_spec("mujoco") is None:
        raise RuntimeError(
            'the mujoco backend needs MuJoCo. Install "aerial-kit[mujoco]".'
        )
    if args.teleop:
        import logging

        from sim_py.teleop.session import run_teleop_cli

        logging.basicConfig(level=logging.INFO, format="%(message)s")
        run_teleop_cli(config)
        return

    result = run_simulation(config)
    show = not args.no_show
    if show and (backend := _window_backend_problem()):
        show = False
        print(
            f"{prog}: no plot window, the Matplotlib backend {backend!r} cannot open one; "
            "use --save PATH to keep the plot",
            file=sys.stderr,
        )
    figure = plot_simulation(result, show=show)
    if args.save:
        args.save.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(args.save, dpi=160, bbox_inches="tight")

    final = result.trajectory[-1]
    print(
        f"final_position=[{final[0]:.2f}, {final[1]:.2f}, {final[2]:.2f}] "
        f"goal_error={result.distance_to_goal:.2f}m "
        f"collisions={result.collisions_detected}"
    )


if __name__ == "__main__":
    main()
