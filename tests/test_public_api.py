from pathlib import Path

import numpy as np
import pytest

import aerial_kit
from aerial_kit import (
    Controller,
    DynamicsBackend,
    Planner,
    SimState,
    Waypoint,
    create_airframe,
    create_controller,
    register_builtin_components,
)


def test_top_level_exports_are_exactly_the_documented_public_api() -> None:
    assert aerial_kit.__all__ == [
        "Capabilities",
        "CommandKind",
        "Controller",
        "ControlMode",
        "ControlTarget",
        "DynamicsBackend",
        "Planner",
        "SimState",
        "TrajectoryLog",
        "Waypoint",
        "Wrench",
        "create_airframe",
        "create_backend",
        "create_controller",
        "create_planner",
        "register_airframe",
        "register_backend",
        "register_builtin_components",
        "register_controller",
        "register_planner",
    ]
    assert all(hasattr(aerial_kit, name) for name in aerial_kit.__all__)


def test_public_interfaces_and_registry_work_together() -> None:
    register_builtin_components()
    airframe = create_airframe("quad")
    controller = create_controller("pid")
    assert isinstance(controller, Controller)
    assert not isinstance(airframe, DynamicsBackend)
    assert not isinstance(airframe, Planner)
    target = controller.compute(
        SimState(position=np.zeros(3), velocity=np.zeros(3)),
        Waypoint(position=np.array([1.0, 0.0, 1.0])),
        {},
    )
    assert target.accel_cmd.shape == (3,)


def test_registry_exposes_all_builtins_and_nmpc_r_yaw_rate() -> None:
    from aerial_kit.registry import AIRFRAMES, CONTROLLERS

    register_builtin_components()
    expected_controllers = {
        "pid",
        "lqr",
        "mpc",
        "mppi",
        "constrained_mpc",
        "warm_mppi",
        "geometric",
        "nmpc",
        "cascade",
        "l1_tecs",
        "single_wing_l1_tecs",
    }
    expected_airframes = {"quad", "hex", "octo", "twin_wing", "single_wing"}
    assert expected_controllers <= set(CONTROLLERS)
    assert expected_airframes <= set(AIRFRAMES)

    ctrl = create_controller("nmpc")
    assert isinstance(ctrl, Controller)
    cfg = {
        "controller": {
            "nmpc": {"mass_kg": 1.0, "horizon": 4, "max_iter": 2, "r_yaw_rate": 0.05}
        }
    }
    target = ctrl.compute(
        SimState(
            position=np.array([0.0, 0.0, 2.0]),
            velocity=np.zeros(3),
            attitude_quat=np.array([1.0, 0.0, 0.0, 0.0]),
            body_rates=np.zeros(3),
        ),
        Waypoint(position=np.array([0.0, 0.0, 2.0])),
        cfg,
    )
    assert target.wrench is not None
    assert np.all(np.isfinite(target.wrench.force_body))
    assert np.all(np.isfinite(target.wrench.moment_body))
    assert ctrl.planner is not None
    assert ctrl.planner.R[3, 3] == pytest.approx(0.05)


def test_readme_quickstart_runs() -> None:
    readme = Path(__file__).resolve().parents[1] / "aerial_kit" / "README.md"
    text = readme.read_text(encoding="utf-8")
    section = text.split("## Quick start", 1)[1].split("```python", 1)[1].split("```", 1)[0]
    namespace = {"__name__": "__readme_quickstart__"}
    exec(compile(section, str(readme), "exec"), namespace)
    assert "target" in namespace
    assert namespace["target"].accel_cmd.shape == (3,)
    assert namespace["airframe"].capabilities.n_actuators == 4
