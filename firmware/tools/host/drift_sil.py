#!/usr/bin/env python3
"""Long-flight attitude drift of the real AK flight core with a biased gyro.

Flies the MuJoCo airframes with ``sim_py.fc_sil`` (unmodified firmware/src/core,
compiled with ``cc``) and adds a constant bias to the gyro the firmware sees.
A simulated pilot who can see the aircraft (true state) flies it; the number
reported is the roll/pitch error of the firmware's estimate against truth.

    python3 firmware/tools/host/drift_sil.py quad-hover --bias 0.5 --seconds 300

Simulation only. Needs mujoco and a C compiler.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from aerial_kit.dynamics.rotations import quat_to_rotmat  # noqa: E402
from sim_py.fc_sil import FirmwareInTheLoop, WingFirmwareInTheLoop  # noqa: E402

SCENARIOS = ("quad-hover", "quad-manoeuvre", "twin-wing", "single-wing")
PILOT_DT = 0.02


def add_gps(sim) -> None:
    """Fly the wing as a board with GPS does: velocity reaches the estimator."""

    def with_gps(gyro, accel, ch, rc_valid, rc_ms, now_us, now_ms):
        v = sim.state.velocity
        return sim.fc.step_nav(gyro, accel, ch, rc_valid, rc_ms, now_us, now_ms,
                               sim.launched, float(v[0]), -float(v[1]), 100.0 + sim.state.position[2])

    sim.fc.set_velocity_channel(None)
    sim.fc.step = with_gps


def add_bias(sim, bias: list) -> None:
    """Every gyro sample the firmware gets from now on carries ``bias[0]`` (rad/s)."""
    step = sim.fc.step

    def biased(gyro, *rest):
        return step(np.asarray(gyro, dtype=float) + bias[0], *rest)

    sim.fc.step = biased


def quad_pilot(sim, target_v: np.ndarray, home: np.ndarray) -> None:
    """Angle-mode sticks from the true state: hold a velocity (and height)."""
    s = sim.state
    r = quat_to_rotmat(s.attitude_quat)
    yaw = math.atan2(r[1, 0], r[0, 0])
    accel = 0.8 * (target_v - s.velocity[:2])
    if not target_v.any():
        accel += 0.4 * (home - s.position[:2])
    forward = accel[0] * math.cos(yaw) + accel[1] * math.sin(yaw)
    left = -accel[0] * math.sin(yaw) + accel[1] * math.cos(yaw)
    full = 9.81 * math.radians(35.0)
    throttle = 0.337 + 0.02 * (8.0 - s.position[2]) - 0.04 * s.velocity[2]
    sim.set_sticks(pitch=float(np.clip(forward / full, -0.5, 0.5)),
                   roll=float(np.clip(-left / full, -0.5, 0.5)),
                   throttle=float(np.clip(throttle, 0.2, 0.6)))


def wing_angles(quat):
    r = quat_to_rotmat(quat)
    y, z, x = r[:, 1], r[:, 2], r[:, 0]
    return math.atan2(-y[2], -z[2]), math.asin(float(np.clip(x[2], -1.0, 1.0)))


def quad_angles(quat):
    r = quat_to_rotmat(quat)
    # FLU truth to the firmware's FRD signs: roll as is, nose-up pitch positive.
    return math.atan2(r[2, 1], r[2, 2]), math.asin(float(np.clip(r[2, 0], -1.0, 1.0)))


def run(scenario: str, bias_dps: float, seconds: float, onset: str, gps: bool = False,
        report_every: float = 30.0, cruise: float | None = None, speeds: list | None = None):
    """``onset``: 'boot' (bias from power-up) or 'arm' (appears after arming).

    ``cruise``: a wing's ``wing_cruise_mps`` (None = the firmware default).
    ``speeds``: a list to collect the true speed in, m/s (there is no wind, so
    it is the air speed).
    """
    bias = math.radians(bias_dps) * np.array([1.0, -1.0, 1.0])
    live = [bias if onset == "boot" else np.zeros(3)]
    wing = scenario.endswith("wing")
    if wing:
        sim = WingFirmwareInTheLoop(scenario.replace("-", "_"))
    else:
        sim = FirmwareInTheLoop("fpv_quad_5in")
    if wing and cruise is not None:
        sim.fc.set_wing_cruise(cruise)
    if wing and gps:
        add_gps(sim)
    add_bias(sim, live)
    sim.set_sticks(arm=False, throttle=0.0)
    sim.step(10.0 if onset == "boot" else 2.0)   # on the ground, disarmed
    sim.set_sticks(arm=True)
    sim.step(1.5)
    if sim.fc.state != "armed":
        raise RuntimeError(f"did not arm: {sim.fc.state}")
    live[0] = bias
    if wing:
        sim.set_sticks(throttle=0.6)
        sim.step(0.3)
        sim.launch()
    else:
        sim.set_sticks(throttle=0.45)
        sim.step(1.2)
    home = np.array(sim.state.position[:2], dtype=float)

    rows, window, t, crashed = [], [], 0.0, False
    next_report = report_every
    while t < seconds - 1e-9:
        if wing:
            roll, pitch = wing_angles(sim.state.attitude_quat)
            # 40 s straight, 20 s of turn, height held by the pilot throughout.
            bank = math.radians(25.0) if (t % 60.0) >= 40.0 else 0.0
            climb = sim.state.velocity[2]
            want_pitch = np.clip(0.02 * (60.0 - sim.state.position[2]) - 0.04 * climb, -0.25, 0.25)
            sim.set_sticks(roll=float(np.clip(0.6 * (bank - roll) / 0.6 + bank / 0.8, -0.8, 0.8)),
                           pitch=float(np.clip(-(want_pitch / 0.6 + 0.5 * (want_pitch - pitch)), -0.6, 0.6)),
                           throttle=0.6)
        else:
            if scenario == "quad-manoeuvre":
                # 10 s legs: out, stop, sideways, stop ... at 4 m/s.
                legs = ((4, 0), (0, 0), (0, 4), (0, 0), (-4, 0), (0, 0), (0, -4), (0, 0))
                target = np.array(legs[int(t // 10.0) % len(legs)], dtype=float)
                if not target.any():
                    home = np.array(sim.state.position[:2], dtype=float)
            else:
                target = np.zeros(2)
            quad_pilot(sim, target, home)
        sim.step(PILOT_DT)
        t += PILOT_DT
        truth = wing_angles(sim.state.attitude_quat) if wing else quad_angles(sim.state.attitude_quat)
        est = sim.fc.attitude()
        err = max(abs(truth[0] - est[0]), abs(truth[1] - est[1]))
        window.append(math.degrees(err))
        if speeds is not None:
            speeds.append(float(np.linalg.norm(sim.state.velocity)))
        if sim.state.position[2] < 0.3:
            crashed = True
        if t >= next_report - 1e-9 or crashed or t >= seconds - 1e-9:
            rows.append((round(t), float(np.sqrt(np.mean(np.square(window)))), float(max(window))))
            window = []
            next_report += report_every
        if crashed:
            break
    sim.close()
    return rows, crashed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=SCENARIOS)
    parser.add_argument("--bias", type=float, default=0.5, help="deg/s on every axis")
    parser.add_argument("--seconds", type=float, default=300.0)
    parser.add_argument("--onset", choices=("boot", "arm"), default="arm")
    parser.add_argument("--gps", action="store_true", help="wings only: feed GPS velocity")
    parser.add_argument("--cruise", type=float,
                        help="wings only: set wing_cruise_mps, m/s (default: the firmware's 20)")
    args = parser.parse_args()
    speeds: list = []
    rows, crashed = run(args.scenario, args.bias, args.seconds, args.onset, args.gps,
                        cruise=args.cruise, speeds=speeds)
    set_to = "" if args.cruise is None else f" cruise={args.cruise} m/s"
    print(f"{args.scenario} bias={args.bias} deg/s onset={args.onset}{' gps' if args.gps else ''}{set_to}")
    if args.scenario.endswith("wing"):
        print(f"  true speed: mean {np.mean(speeds):.1f} m/s, "
              f"5-95 % {np.percentile(speeds, 5):.1f}-{np.percentile(speeds, 95):.1f} m/s")
    for t, rms, peak in rows:
        print(f"  t<={t:4d} s  rms {rms:6.2f} deg  peak {peak:6.2f} deg")
    worst = max(r[2] for r in rows)
    print(f"  worst {worst:.2f} deg{'  CRASHED' if crashed else ''}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
