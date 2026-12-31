"""Fly the AK firmware through the opt-in battery/ESC model and print what happens.

Simulation only. Needs ``mujoco`` and a C compiler; run from a source checkout::

    python3 examples/quadrotor/powertrain_fc_sil.py [--airframe fpv_quad_5in]

Three experiments, all with the firmware's velocity hold on channel 7 (it holds
climb *rate*; the firmware has no hold on height):

* hover after taking off on packs at several states of charge;
* a discharge from full with the pack capacity shrunk so it runs out in about a
  minute (a real discharge is much slower);
* one motor stopping, or losing sync for a set time, about 10 m up.

The velocity, altitude and ground track the firmware gets are the plant's true
values, so GPS and barometer errors are not in these numbers.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.dynamics.powertrain import Powertrain  # noqa: E402
from aerial_kit.dynamics.rotations import quat_to_rotmat  # noqa: E402


def tilt_deg(sim) -> float:
    r = quat_to_rotmat(sim.state.attitude_quat)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(r[2, 2])))))


def take_off(airframe: str, climb_s: float = 2.0, **kwargs):
    """Arm on the ground, climb under velocity hold, then ask for zero climb."""
    from sim_py.fc_sil import FirmwareInTheLoop

    sim = FirmwareInTheLoop(airframe, velocity_channel=7, powertrain=True, **kwargs)
    sim.set_sticks(arm=False, throttle=0.0)
    sim.step(0.5)
    sim.set_sticks(arm=True)
    sim.step(1.0)
    if sim.fc.state != "armed":
        raise RuntimeError(f"firmware did not arm: {sim.fc.state}")
    sim.set_sticks(throttle=0.75, velocity=True)
    sim.step(climb_s)
    sim.set_sticks(throttle=0.5)
    return sim


def sample(sim) -> dict:
    r = sim.backend.rotor_state()
    return dict(z_m=float(sim.state.position[2]), vz_mps=float(sim.state.velocity[2]),
                throttle=float(np.mean(sim.motors[:4])), climb_i=sim.fc.nav_climb_integral,
                soc=float(r["battery_soc"]), volts=float(r["battery_v"]),
                amps=float(r["battery_a"]), rpm=float(np.mean(r["motor_rpm"])))


def full_throttle(airframe: str) -> list[dict]:
    """Settled full-throttle thrust, voltage and current against charge (no firmware)."""
    spec = load_multirotor_spec(airframe)
    out = []
    for soc in (1.0, 0.8, 0.5, 0.2, 0.1, 0.0):
        pt = Powertrain(spec)
        pt.reset(soc)
        for _ in range(500):
            pt.step(np.ones(pt.n), 0.001)
        out.append(dict(soc=soc, volts=pt.voltage, amps=pt.current, rpm=float(pt.rpm.mean()),
                        thrust_to_weight=float(pt.thrust_n.sum()) / (spec.total_mass_kg * 9.81)))
    return out


def hover_by_charge(airframe: str) -> list[dict]:
    out = []
    for soc in (1.0, 0.5, 0.2, 0.05):
        sim = take_off(airframe, battery_soc=soc)
        start = sample(sim)
        lowest = start["z_m"]
        for _ in range(80):
            sim.step(0.1)
            lowest = min(lowest, float(sim.state.position[2]))
        out.append(dict(start_soc=soc, z_at_zero_climb_m=start["z_m"], lowest_z_m=lowest, after_8s=sample(sim)))
        sim.close()

        # Fixed sticks (velocity hold off) at the full-charge hover throttle.
        from sim_py.fc_sil import hover_throttle

        sim = take_off(airframe, climb_s=5.0, battery_soc=soc)    # high enough not to reach the ground
        sim.step(2.0)

        sim.set_sticks(velocity=False, throttle=hover_throttle(sim.spec))
        sim.step(0.2)
        v0 = float(sim.state.velocity[2])
        sim.step(1.0)
        out[-1]["fixed_throttle_accel_mps2"] = float(sim.state.velocity[2]) - v0
        out[-1]["fixed_throttle_end_z_m"] = float(sim.state.position[2])
        sim.close()
    return out


def compressed_discharge(airframe: str, seconds: float = 60.0) -> list[dict]:
    import yaml

    spec = load_multirotor_spec(airframe)
    data = dict(spec.data)
    hover = Powertrain(spec)
    hover.reset(1.0, omega=np.sqrt(spec.hover_thrusts() / spec.allocator.t_max))
    data["battery"] = dict(data["battery"], capacity_mah=hover.current * seconds / 3.6)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / f"{airframe}_small_pack.yaml"
        path.write_text(yaml.safe_dump(data), encoding="utf-8")
        if "cad" in data:
            raise SystemExit(f"{airframe}: CAD paths do not survive a copied spec; use another airframe")
        sim = take_off(str(path))
    rows = [dict(t_s=0.0, **sample(sim))]
    for k in range(1, int(seconds / 5) + 1):
        sim.step(5.0)
        rows.append(dict(t_s=5.0 * k, **sample(sim)))
    sim.close()
    return rows


def motor_fault(airframe: str, kind: str, duration_s: float | None, motor: int = 0) -> dict:
    sim = take_off(airframe, climb_s=4.0)
    sim.step(4.0)
    before = sample(sim)
    sim.backend.inject_motor_fault(motor, kind, duration_s=duration_s)
    worst_tilt, lowest, peak_amps, ground_s, t = 0.0, before["z_m"], 0.0, None, 0.0
    while t < 8.0:
        sim.step(0.01)
        t += 0.01
        worst_tilt = max(worst_tilt, tilt_deg(sim))
        lowest = min(lowest, float(sim.state.position[2]))
        peak_amps = max(peak_amps, float(sim.backend.rotor_state()["battery_a"]))
        if float(sim.state.position[2]) < 0.15:
            ground_s = t
            break
    out = dict(kind=kind, duration_s=duration_s, height_before_m=before["z_m"],
               worst_tilt_deg=worst_tilt, height_lost_m=before["z_m"] - lowest,
               ground_after_s=ground_s, end_tilt_deg=tilt_deg(sim),
               end_vz_mps=float(sim.state.velocity[2]), peak_amps=peak_amps, fc_state=sim.fc.state)
    sim.close()
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--airframe", default="fpv_quad_5in", help="a quad the firmware can fly")
    args = parser.parse_args()
    report = dict(
        airframe=args.airframe,
        full_throttle=full_throttle(args.airframe),
        hover_by_charge=hover_by_charge(args.airframe),
        motor_faults=[motor_fault(args.airframe, "stop", None)]
        + [motor_fault(args.airframe, "desync", d) for d in (0.05, 0.1, 0.2, 0.4, 0.8)],
    )
    if "cad" not in load_multirotor_spec(args.airframe).data:
        report["compressed_discharge"] = compressed_discharge(args.airframe)
    print(json.dumps(report, indent=1, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
