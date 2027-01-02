import numpy as np

from aerial_kit.benchmarks import (
    ACCEL_CONTROLLERS,
    WING_CONTROLLERS,
    WRENCH_CONTROLLERS,
    Scenario,
    _controller_config,
    _run_wrench,
    benchmark_scenarios,
    markdown_table,
    run_controller_benchmarks,
)
from aerial_kit.registry import CONTROLLERS, register_builtin_components


def test_benchmark_harness_reports_a_controller_matrix() -> None:
    scenario = benchmark_scenarios()[1:2]  # step
    results = run_controller_benchmarks(("pid", "cascade", "l1_tecs"), scenario)
    assert {(r.controller, r.scenario) for r in results} == {
        ("pid", "step"),
        ("cascade", "step"),
        ("l1_tecs", "step"),
    }
    assert all(r.finite for r in results), [(r.controller, r.error) for r in results]
    table = markdown_table(results)
    assert "| Controller | Family | Scenario |" in table
    assert table.count("\n") == 5


def test_all_benchmark_controllers_are_registered() -> None:
    register_builtin_components()
    expected = set(ACCEL_CONTROLLERS + WRENCH_CONTROLLERS + WING_CONTROLLERS)
    assert expected <= set(CONTROLLERS)


def test_nmpc_benchmark_integrates_with_registry_and_r_yaw_rate() -> None:
    nmpc_cfg = _controller_config("nmpc")["controller"]["nmpc"]
    assert nmpc_cfg["r_yaw_rate"] == 1.0
    short = (Scenario("short_step", 0.2, lambda t: np.array([1.0, 0.0, 2.0]), lambda _: np.zeros(3)),)
    results = run_controller_benchmarks(("nmpc",), short)
    assert len(results) == 1
    assert results[0].controller == "nmpc"
    assert results[0].family == "wrench"
    assert results[0].finite, results[0].error


def test_wrench_benchmark_maps_enu_wind_to_ned_without_flipping_axes(monkeypatch) -> None:
    seen: list[tuple[float, float, float]] = []
    from aerial_kit.dynamics.multirotor_actuator import ActuatorPlant

    orig_step = ActuatorPlant.step

    def spy_step(self, dt: float) -> None:
        seen.append(self.params.wind_ned_mps)
        orig_step(self, dt)

    monkeypatch.setattr(ActuatorPlant, "step", spy_step)
    register_builtin_components()
    scenario = Scenario(
        "wind_check",
        0.02,
        lambda _: np.array([0.0, 0.0, 2.0]),
        lambda _: np.array([2.5, 1.0, -0.5]),
    )
    result = _run_wrench("cascade", scenario)
    assert result.finite
    assert seen
    # ENU (east=2.5, north=1.0, up=-0.5) -> NED (north=1.0, east=2.5, down=0.5)
    np.testing.assert_allclose(seen[0], (1.0, 2.5, 0.5))
