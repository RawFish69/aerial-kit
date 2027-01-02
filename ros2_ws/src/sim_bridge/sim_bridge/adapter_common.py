"""Pure-Python validation, control-source arbitration and helper logic for sim_bridge."""

from __future__ import annotations

import math
import os
import subprocess
import sys
from pathlib import Path
from typing import Any

import numpy as np

from aerial_kit.airframes.multirotor_specs import available_airframes
from aerial_kit.controllers.multirotor_manual import StickInput

# Fixed-wing constants
BACKENDS = ("analytic", "mujoco")
AIRFRAMES = ("twin_wing", "single_wing")
SOURCE_MANUAL = "manual"
SOURCE_NAV = "airspeed_nav"
SOURCE_FALLBACK = "fallback"

# Multirotor constants
SOURCE_TWIST = "cmd_twist"
SOURCE_HOLD = "hold"
SOURCE_LAND = "auto_land"
SOURCE_IDLE = "idle"
IDLE_BELOW_AGL_M = 0.5
LAND_RATE_MPS = 0.7
MODE_NAMES = {0: "velocity", 1: "angle", 2: "acro"}

# Viewer camera constants
VIEWER_CAMERA_TOPIC = "/uav/sim/viewer_camera"
ONBOARD_CAMERAS = ("fpv", "payload_cam", "nav_cam")
VIEWS = ("chase", "onboard")

_TRUE = ("true", "1", "yes", "on")
_FALSE = ("false", "0", "no", "off", "")

_VIEWER_PROBE = r"""
import sys
import glfw
if not glfw.init():
    sys.exit(2)
glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
window = glfw.create_window(64, 64, 'aerial-kit-probe', None, None)
if window is None:
    sys.exit(3)
glfw.make_context_current(window)
glfw.destroy_window(window)
glfw.terminate()
"""


def state_for_control(estimator: Any, estimated_state: Any, truth_state: Any) -> Any:
    """Choose the state guidance sees without freezing the truth-backed path."""
    return estimated_state if estimator is not None else truth_state


def validate_estimator_mode(value: Any) -> str:
    mode = str(value).lower()
    if mode not in ("truth", "ekf"):
        raise ValueError(f"estimator_mode must be 'truth' or 'ekf', got {value!r}")
    return mode


def single_wing_manual_command(msg: Any, spec: Any) -> tuple[np.ndarray, bool]:
    """[thrust, elevon_L, elevon_R] for the single-motor wing from ActuatorCommand."""
    raw = np.array(
        [msg.thrust_left_n + msg.thrust_right_n, msg.elevon_left_rad, msg.elevon_right_rad],
        dtype=float,
    )
    if not np.all(np.isfinite(raw)):
        raise ValueError("actuator command contains a non-finite value")
    out = raw.copy()
    out[0] = float(np.clip(out[0], 0.0, spec.max_thrust_n))
    out[1:] = np.clip(out[1:], -spec.max_elevon_rad, spec.max_elevon_rad)
    return out, bool(np.any(out != raw))


def manual_actuator_from_msg(msg: Any, spec: Any, max_thrust_n: float) -> tuple[np.ndarray, bool]:
    """Validate and clamp an ActuatorCommand into the backend's actuator order."""
    raw = np.array(
        [msg.thrust_left_n, msg.thrust_right_n, msg.elevon_left_rad, msg.elevon_right_rad],
        dtype=float,
    )
    return spec.clamp_actuator_command(raw, max_thrust_n)


def _is_fresh_time(now: float, stamp: float | None, timeout_s: float) -> bool:
    if stamp is None:
        return False
    if not (math.isfinite(now) and math.isfinite(stamp) and math.isfinite(timeout_s)):
        return False
    return 0.0 <= now - stamp <= timeout_s


def select_control_source(
    now: float,
    *,
    enabled: bool,
    manual_active: bool,
    manual_time: float | None,
    manual_timeout_s: float,
    nav_valid: bool,
    nav_time: float | None,
    nav_timeout_s: float,
) -> str:
    """Precedence: fresh active manual > fresh valid AirspeedNav > fallback."""
    if enabled and manual_active and _is_fresh_time(now, manual_time, manual_timeout_s):
        return SOURCE_MANUAL
    if enabled and nav_valid and _is_fresh_time(now, nav_time, nav_timeout_s):
        return SOURCE_NAV
    return SOURCE_FALLBACK


def _as_bool(name: str, value: Any) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in _TRUE:
        return True
    if text in _FALSE:
        return False
    raise ValueError(f"{name} must be a boolean, got {value!r}")


def _finite(name: str, value: Any, *, positive: bool = False, non_negative: bool = False) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a number, got {value!r}")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number, got {value!r}") from None
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if positive and number <= 0.0:
        raise ValueError(f"{name} must be positive, got {value!r}")
    if non_negative and number < 0.0:
        raise ValueError(f"{name} must be non-negative, got {value!r}")
    return number


def _strict_int(name: str, value: Any) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be an integer, got {value!r}")
    if isinstance(value, float) and not value.is_integer():
        raise ValueError(f"{name} must be an integer, got {value!r}")
    try:
        return int(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be an integer, got {value!r}") from None


def validate_launch_parameters(values: dict[str, Any]) -> dict[str, Any]:
    """Check every launch-facing fixed-wing parameter before anything is built."""
    out = dict(values)
    backend = str(values.get("backend", "analytic")).strip().lower()
    if backend not in BACKENDS:
        raise ValueError(
            f"backend must be 'analytic' or 'mujoco', got {values.get('backend')!r}"
        )
    out["backend"] = backend
    airframe = str(values.get("airframe", "twin_wing")).strip().lower()
    if airframe not in AIRFRAMES:
        raise ValueError(
            f"airframe must be 'twin_wing' or 'single_wing', got {values.get('airframe')!r}"
        )
    out["airframe"] = airframe
    out["estimator_mode"] = validate_estimator_mode(values.get("estimator_mode", "truth"))
    out["mujoco_viewer"] = _as_bool("mujoco_viewer", values.get("mujoco_viewer", False))
    for name in (
        "sim_rate_hz",
        "nav_timeout_sec",
        "manual_timeout_sec",
        "max_thrust_n",
        "cruise_airspeed_mps",
        "mujoco_timestep",
    ):
        if name in values:
            out[name] = _finite(name, values[name], positive=True)
    for name in ("mujoco_thrust_tau_s",):
        if name in values:
            out[name] = _finite(name, values[name], non_negative=True)
    for name in (
        "wind_x_mps",
        "wind_y_mps",
        "wind_z_mps",
        "start_x_m",
        "start_y_m",
        "start_z_m",
        "start_speed_mps",
        "start_heading_rad",
    ):
        if name in values:
            out[name] = _finite(name, values[name])
    if "estimator_seed" in values:
        out["estimator_seed"] = _strict_int("estimator_seed", values["estimator_seed"])
    model_path = str(values.get("mujoco_model_path", "") or "")
    if model_path and not Path(model_path).expanduser().is_file():
        raise ValueError(f"mujoco_model_path does not exist: {model_path}")
    spec_path = str(values.get("airframe_spec", "") or "")
    if spec_path and not Path(spec_path).expanduser().is_file():
        raise ValueError(f"airframe_spec does not exist: {spec_path}")
    return out


def validate_multirotor_parameters(values: dict[str, Any]) -> dict[str, Any]:
    """Check launch-facing multirotor parameters before any plant or viewer exists."""
    out = dict(values)
    airframe = str(values.get("airframe", "fpv_quad_5in"))
    if not (airframe in available_airframes() or Path(airframe).expanduser().is_file()):
        raise ValueError(
            f"airframe must be one of {', '.join(available_airframes())} or a YAML path, "
            f"got {airframe!r}"
        )
    out["airframe"] = airframe
    out["viewer"] = _as_bool("viewer", values.get("viewer", False))
    fc = str(values.get("flight_controller", "sim")).strip().lower()
    if fc not in ("sim", "firmware"):
        raise ValueError(
            f"flight_controller must be 'sim' or 'firmware', got {values.get('flight_controller')!r}"
        )
    out["flight_controller"] = fc
    for name in ("sim_rate_hz", "cmd_timeout_sec", "manual_timeout_sec", "mujoco_timestep"):
        if name in values:
            out[name] = _finite(name, values[name], positive=True)
    for name in ("start_x_m", "start_y_m", "start_z_m", "start_yaw_rad", "wind_x_mps", "wind_y_mps"):
        if name in values:
            out[name] = _finite(name, values[name])
    if out.get("start_z_m", 0.0) < 0.0:
        raise ValueError("start_z_m must be >= 0 (the ground is z = 0)")
    return out


def manual_from_msg(msg: Any) -> tuple[str, StickInput]:
    """(mode name, StickInput) from a manual message; ValueError if unusable."""
    mode = MODE_NAMES.get(int(msg.mode))
    if mode is None:
        raise ValueError(f"unknown manual mode {msg.mode}")
    sticks = StickInput(float(msg.roll), float(msg.pitch), float(msg.yaw), float(msg.throttle))
    return mode, sticks.clipped()


def select_source(
    now: float,
    *,
    enabled: bool,
    manual_active: bool,
    manual_time: float | None,
    manual_timeout_s: float,
    twist_time: float | None,
    twist_timeout_s: float,
    on_ground: bool,
    height_agl_m: float,
) -> str:
    """Precedence and fallback for the multirotor adapter."""
    if enabled and manual_active and _is_fresh_time(now, manual_time, manual_timeout_s):
        return SOURCE_MANUAL
    if enabled and _is_fresh_time(now, twist_time, twist_timeout_s):
        return SOURCE_TWIST
    if enabled:
        return SOURCE_HOLD
    if on_ground or height_agl_m < IDLE_BELOW_AGL_M:
        return SOURCE_IDLE
    return SOURCE_LAND


def yaw_quat(yaw: float) -> np.ndarray:
    return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)])


def next_view(current: str, request: str) -> str:
    """'next' toggles chase <-> onboard; 'chase' / 'onboard' select directly."""
    request = str(request).strip().lower()
    if request == "next":
        return VIEWS[(VIEWS.index(current) + 1) % len(VIEWS)] if current in VIEWS else "chase"
    if request in VIEWS:
        return request
    raise ValueError(
        f"viewer camera request must be 'next', 'chase' or 'onboard', got {request!r}"
    )


def viewer_unavailable_reason(
    env: dict[str, str] | None = None,
    timeout_s: float = 15.0,
    runner: Any = subprocess.run,
) -> str | None:
    """Return None when a GLFW window can be opened, else a reason string."""
    env = dict(os.environ if env is None else env)
    if sys.platform.startswith("linux") and not (
        env.get("DISPLAY") or env.get("WAYLAND_DISPLAY")
    ):
        return "no DISPLAY or WAYLAND_DISPLAY is set"
    if env.get("MUJOCO_GL", "").lower() in ("egl", "osmesa"):
        return f"MUJOCO_GL={env['MUJOCO_GL']} is headless-only"
    try:
        result = runner(
            [sys.executable, "-c", _VIEWER_PROBE],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            timeout=timeout_s,
            check=False,
        )
    except Exception as exc:
        return f"OpenGL probe failed: {exc}"
    if result.returncode != 0:
        detail = (result.stderr or b"").decode(errors="replace").strip()
        tail = detail.splitlines()[-1] if detail else ""
        return f"OpenGL probe exited with {result.returncode} {tail}".strip()
    return None
