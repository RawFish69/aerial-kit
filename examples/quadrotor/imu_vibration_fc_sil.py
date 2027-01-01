#!/usr/bin/env python3
"""Firmware-in-the-loop attitude error against IMU vibration level (quad and both wings).

Each flight runs the unmodified AK flight core on a MuJoCo airframe with the
error model of ``aerial_kit.dynamics.imu_errors``: noise, accelerometer bias,
drift, a gyro bias that appears at arming, and motor vibration. A pilot who
sees the true state flies it. Reported: the worst and RMS roll/pitch error of
the firmware's estimate, with its in-flight accelerometer correction and with
it held off (a comparison instrument in the shim).

A level is the RMS accelerometer vibration at hover (quad) or cruise throttle
(wings), in m/s^2. Simulation only; needs mujoco and a C compiler.

    python3 examples/quadrotor/imu_vibration_fc_sil.py --jobs 2
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from aerial_kit.dynamics.imu_errors import G, ImuErrorModel, ImuErrorParams  # noqa: E402
from aerial_kit.dynamics.rotations import quat_to_rotmat  # noqa: E402
from sim_py.fc_sil import FirmwareInTheLoop, WingFirmwareInTheLoop  # noqa: E402

LEVELS = (0.0, 3.0, 10.0, 30.0, 60.0, 100.0)
CASES = ("quad", "twin_wing", "single_wing", "twin_wing+gps", "single_wing+gps")
#: deg/s of gyro tone per g of accelerometer tone. Assumed; no measurement.
GYRO_PER_G = 20.0
NOMINAL_SPEED = {"quad": 0.335, "wing": 0.6}
PILOT_DT = 0.02


def amplitude_for(sim, level_m_s2: float, speed: float) -> float:
    """The full-speed 1x amplitude (g) that gives this RMS at ``speed``."""
    n = sim.imu_errors.full_speed_hz.size
    probe = ImuErrorModel(ImuErrorParams(vibration_accel_g=1.0), sim.imu_errors.full_speed_hz,
                          shaft_axis=sim.imu_errors.shaft_axis)
    for _ in range(2000):
        probe.apply(np.zeros(3), np.zeros(3), np.full(n, speed), 0.001)
    return level_m_s2 / probe.vibration_rms["accel_m_s2"]


def quad_pilot(sim, home) -> None:
    s = sim.state
    r = quat_to_rotmat(s.attitude_quat)
    yaw = math.atan2(r[1, 0], r[0, 0])
    accel = -0.8 * s.velocity[:2] + 0.4 * (home - s.position[:2])
    forward = accel[0] * math.cos(yaw) + accel[1] * math.sin(yaw)
    left = -accel[0] * math.sin(yaw) + accel[1] * math.cos(yaw)
    full = G * math.radians(35.0)
    sim.set_sticks(pitch=float(np.clip(forward / full, -0.5, 0.5)),
                   roll=float(np.clip(-left / full, -0.5, 0.5)),
                   throttle=float(np.clip(0.337 + 0.02 * (18.0 - s.position[2]) - 0.04 * s.velocity[2],
                                          0.2, 0.6)))


def wing_pilot(sim, t: float) -> None:
    """40 s straight, 20 s of 25 degree turn, height held."""
    roll, pitch = angles(sim, wing=True)
    bank = math.radians(25.0) if (t % 60.0) >= 40.0 else 0.0
    want = float(np.clip(0.02 * (60.0 - sim.state.position[2]) - 0.04 * sim.state.velocity[2], -0.25, 0.25))
    sim.set_sticks(roll=float(np.clip((bank - roll) + bank / 0.8, -0.8, 0.8)),
                   pitch=float(np.clip(-(want / 0.6 + 0.5 * (want - pitch)), -0.6, 0.6)),
                   throttle=0.6)


def angles(sim, wing: bool):
    """True (roll, pitch) in the firmware's signs, rad."""
    r = quat_to_rotmat(sim.state.attitude_quat)
    if wing:
        y, z, x = r[:, 1], r[:, 2], r[:, 0]
        return math.atan2(-y[2], -z[2]), math.asin(float(np.clip(x[2], -1.0, 1.0)))
    return math.atan2(r[2, 1], r[2, 2]), math.asin(float(np.clip(r[2, 0], -1.0, 1.0)))


def add_gps(sim) -> None:
    """Velocity reaches the estimator, as on a wing with a GPS."""
    sim.fc.set_velocity_channel(None)

    def with_gps(gyro, accel, ch, rc_valid, rc_ms, now_us, now_ms):
        v = sim.state.velocity
        return sim.fc.step_nav(gyro, accel, ch, rc_valid, rc_ms, now_us, now_ms,
                               sim.launched, float(v[0]), -float(v[1]), 100.0 + sim.state.position[2])

    sim.fc.step = with_gps


def fly(job: dict) -> dict:
    """One flight. ``job``: case, level, correction, seconds, seed, variant."""
    case, level, variant = job["case"], job["level"], job.get("variant", "base")
    wing = case != "quad"
    extra = {}
    if variant == "antialias250":
        extra["antialias_hz"] = 250.0
    params = ImuErrorParams.assumed_mems(**extra)
    if wing:
        sim = WingFirmwareInTheLoop(case.split("+")[0], imu_errors=params, imu_seed=job["seed"])
    else:
        sim = FirmwareInTheLoop("fpv_quad_5in", imu_errors=params, imu_seed=job["seed"])
    if case.endswith("+gps"):
        add_gps(sim)
    model = sim.imu_errors
    nominal = NOMINAL_SPEED["wing" if wing else "quad"]
    if variant in ("near_dc", "near_dc_accel"):
        # Synthetic worst case, not a real motor: the 1x tone at nominal speed
        # sits 1 Hz from the sample rate and aliases to 1 Hz.
        model.full_speed_hz = np.full_like(model.full_speed_hz, (1.0 / sim.dt + 1.0) / nominal)
    amp = amplitude_for(sim, level, nominal) if level else 0.0
    object.__setattr__(model.params, "vibration_accel_g", amp)
    object.__setattr__(model.params, "vibration_gyro_dps",
                       0.0 if variant in ("accel_only", "near_dc_accel") else GYRO_PER_G * amp)

    bias = model.gyro_bias.copy()
    model.gyro_bias = np.zeros(3)              # appears at arming
    sim.set_sticks(arm=False, throttle=0.0)
    sim.step(5.0)
    sim.set_sticks(arm=True)
    sim.step(1.5)
    out = dict(job, amp_g_full=round(amp, 3))
    if sim.fc.state != "armed":
        sim.close()
        return dict(out, armed=False)
    model.gyro_bias = model.gyro_bias + bias
    if wing:
        sim.set_sticks(throttle=0.6)
        sim.step(0.3)
        sim.launch()
    if not job["correction"]:
        sim.fc.hold_accel_correction()
    if not wing:
        sim.set_sticks(throttle=0.45)
        sim.step(1.2)
    home = np.array(sim.state.position[:2], dtype=float)
    model._vib_sq[:] = 0.0                     # report the in-flight level only
    model.samples = 0

    errors, t, crashed = [], 0.0, False
    while t < job["seconds"] - 1e-9 and not crashed:
        if wing:
            wing_pilot(sim, t)
        else:
            quad_pilot(sim, home)
        sim.step(PILOT_DT)
        t += PILOT_DT
        truth, est = angles(sim, wing), sim.fc.attitude()
        errors.append(math.degrees(max(abs(truth[0] - est[0]), abs(truth[1] - est[1]))))
        crashed = sim.state.position[2] < 0.3
    rms = model.vibration_rms
    sim.close()
    return dict(out, armed=True, worst_deg=round(max(errors), 2),
                rms_deg=round(float(np.sqrt(np.mean(np.square(errors)))), 2),
                measured_accel_m_s2=round(rms["accel_m_s2"], 1), measured_gyro_dps=round(rms["gyro_dps"], 1),
                crashed_at_s=round(t, 1) if crashed else None)


def jobs_for(args) -> list:
    jobs = [dict(case=c, level=lv, correction=on, seconds=args.seconds, seed=args.seed, variant="base")
            for c, lv, on in itertools.product(args.cases, args.levels, (True, False))]
    for c, variant, level, on in itertools.product(args.cases, args.variants, args.variant_level, (True, False)):
        if c.endswith("+gps"):
            continue
        jobs.append(dict(case=c, level=level, correction=on, seconds=args.seconds,
                         seed=args.seed, variant=variant))
    return jobs


def table(rows: list) -> str:
    """Markdown: one line per case, level and variant, correction on beside off."""
    base = {(r["case"], r["correction"]): r for r in rows if r["level"] == 0 and r["variant"] == "base"}

    def cell(r):
        if r is None:
            return "-"
        if not r["armed"]:
            return "did not arm"
        text = f"{r['worst_deg']:.1f} ({r['rms_deg']:.1f})"
        return text + (f", crashed {r['crashed_at_s']:.0f} s" if r["crashed_at_s"] else "")

    lines = ["| case | variant | level m/s2 | in flight m/s2 | correction on: worst (rms) deg "
             "| change from level 0 | correction off: worst (rms) deg |", "|---|---|---|---|---|---|---|"]
    keys = dict.fromkeys((r["case"], r["variant"], r["level"]) for r in rows)
    for case, variant, level in keys:
        pair = {r["correction"]: r for r in rows if (r["case"], r["variant"], r["level"]) == (case, variant, level)}
        on, zero = pair.get(True), base.get((case, True))
        change = (f"{on['worst_deg'] - zero['worst_deg']:+.1f}"
                  if on and zero and on["armed"] and zero["armed"] else "-")
        measured = f"{on['measured_accel_m_s2']:.1f}" if on and on["armed"] else "-"
        lines.append(f"| {case} | {variant} | {level:g} | {measured} | {cell(on)} | {change} | {cell(pair.get(False))} |")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    ap.add_argument("--levels", nargs="*", type=float, default=list(LEVELS))
    ap.add_argument("--variants", nargs="*", choices=("accel_only", "antialias250", "near_dc", "near_dc_accel"),
                    default=["accel_only", "antialias250", "near_dc"])
    ap.add_argument("--variant-level", nargs="+", type=float, default=[30.0])
    ap.add_argument("--seconds", type=float, default=150.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=1, help="flights at once")
    ap.add_argument("--json", type=Path, help="also write the raw rows here")
    args = ap.parse_args()
    jobs = jobs_for(args)
    rows = []
    with Pool(args.jobs) as pool:
        for i, row in enumerate(pool.imap(fly, jobs), 1):
            rows.append(row)
            print(f"[{i}/{len(jobs)}] {row}", file=sys.stderr, flush=True)
    if args.json:
        args.json.write_text(json.dumps(rows, indent=1))
    print(table(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
