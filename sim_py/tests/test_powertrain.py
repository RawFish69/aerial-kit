"""The opt-in battery/ESC model: its books, its limits, its faults, and the default left alone."""

from __future__ import annotations

import copy
import importlib.util
import math
import shutil
import unittest

import numpy as np

from aerial_kit.airframes.multirotor_specs import available_airframes, load_multirotor_spec
from aerial_kit.dynamics.powertrain import Powertrain
from aerial_kit.types import ControlTarget, SimState

HAVE_MUJOCO = importlib.util.find_spec("mujoco") is not None
HAVE_CC = (shutil.which("cc") or shutil.which("gcc")) is not None


def _make(airframe="fpv_quad_5in", soc=1.0, **overrides):
    pt = Powertrain(load_multirotor_spec(airframe), overrides)
    pt.reset(soc)
    return pt


def _run(pt, throttle, seconds, h=0.001):
    for _ in range(int(round(seconds / h))):
        pt.step(np.full(pt.n, throttle) if np.isscalar(throttle) else throttle, h)
    return pt


class TestBooks(unittest.TestCase):
    def test_every_bundled_airframe_has_parameters(self) -> None:
        for name in available_airframes():
            with self.subTest(airframe=name):
                pt = _run(_make(name), 0.5, 0.2)
                self.assertTrue(np.all(pt.rpm > 0.0))
                self.assertGreater(pt.current, 0.0)

    def test_energy_charge_and_current_balance(self) -> None:
        pt = _make()
        rng = np.random.default_rng(0)
        h, delivered, charge, soc0 = 0.001, 0.0, 0.0, pt.soc
        for k in range(3000):
            if k % 100 == 0:
                u = rng.uniform(0.0, 1.0, 4)
            voc = pt.open_circuit()
            pt.step(u, h)
            # Kirchhoff at the pack terminals, every step.
            self.assertAlmostEqual(pt.voltage, voc - pt.current * pt.r_ohm, delta=2e-3)
            self.assertAlmostEqual(pt.current, pt.motor_current.sum() + pt.avionics_w / pt.voltage, places=9)
            delivered += pt.voltage * (pt.motor_current.sum() * h) + pt.avionics_w * h
            charge += pt.current * h
        self.assertAlmostEqual(pt.chemical_j, pt.resistive_j + pt.delivered_j, delta=1e-4 * pt.chemical_j)
        self.assertAlmostEqual(pt.delivered_j, delivered, delta=1e-9 * delivered)
        self.assertAlmostEqual(pt.charge_c, charge, places=9)
        self.assertAlmostEqual((soc0 - pt.soc) * pt.capacity_c, charge, places=6)

    def test_power_includes_what_it_takes_to_spin_the_rotor_up(self) -> None:
        pt = _make()
        _run(pt, 0.6, 0.5)
        steady = float(np.sum(pt.k_steady * pt.omega ** 3)) + pt.avionics_w
        self.assertAlmostEqual(pt.voltage * pt.current, steady, delta=0.01 * steady)
        pt.step(np.full(4, 0.9), 0.001)
        self.assertGreater(pt.voltage * pt.current, 1.5 * float(np.sum(pt.k_steady * pt.omega ** 3)))

    def test_a_pack_at_its_limit_still_balances(self) -> None:
        spec = copy.deepcopy(load_multirotor_spec("fpv_quad_5in"))  # the loader's result is shared
        spec.data["battery"]["internal_resistance_ohm"] = 1.0
        pt = Powertrain(spec)
        _run(pt, 1.0, 0.5)
        self.assertAlmostEqual(pt.voltage, 0.5 * pt.open_circuit(), delta=0.05)
        self.assertAlmostEqual(pt.voltage * pt.current, pt.voltage * pt.motor_current.sum() + pt.avionics_w,
                               delta=1.0)
        self.assertAlmostEqual(pt.chemical_j, pt.resistive_j + pt.delivered_j, delta=1e-3 * pt.chemical_j)


class TestSag(unittest.TestCase):
    def test_voltage_rpm_and_thrust_fall_with_charge(self) -> None:
        rows = []
        for soc in (1.0, 0.8, 0.6, 0.4, 0.2, 0.1, 0.0):
            pt = _run(_make(soc=soc), 1.0, 0.3)
            rows.append((pt.voltage, float(pt.rpm.mean()), float(pt.thrust_n.sum())))
        self.assertTrue(np.all(np.diff(np.array(rows), axis=0) < 0.0), rows)

    def test_a_discharge_never_recovers(self) -> None:
        pt = _make()
        _run(pt, 0.6, 0.5)
        volts, rpm = [], []
        for _ in range(40):
            _run(pt, 0.6, 5.0, h=0.01)
            volts.append(pt.voltage)
            rpm.append(float(pt.rpm.mean()))
        self.assertTrue(np.all(np.diff(volts) <= 1e-9))
        self.assertTrue(np.all(np.diff(rpm) <= 1e-6))
        self.assertLess(volts[-1], volts[0])

    def test_more_load_means_more_drop(self) -> None:
        drops = []
        for u in (0.2, 0.5, 0.8, 1.0):
            pt = _run(_make(), u, 0.3)
            drops.append(pt.open_circuit() - pt.voltage)
        self.assertTrue(np.all(np.diff(drops) > 0.0), drops)


class TestEsc(unittest.TestCase):
    def test_current_limit_holds_each_motor(self) -> None:
        pt = _make(esc_current_limit_a=10.0)
        for _ in range(500):
            pt.step(np.ones(4), 0.001)
            self.assertLessEqual(float(pt.motor_current.max()), 10.0 * 1.001)
        self.assertGreater(float(pt.motor_current.max()), 9.9)
        self.assertLess(float(pt.omega.max()), float(_run(_make(), 1.0, 0.5).omega.max()))

    def test_spin_up_and_spin_down_are_slew_limited(self) -> None:
        pt = _make(spinup_limit_per_s=2.0, spindown_limit_per_s=1.0)
        _run(pt, 1.0, 0.1)
        np.testing.assert_allclose(pt.omega, 0.2, atol=1e-9)
        _run(pt, 0.0, 0.1)
        np.testing.assert_allclose(pt.omega, 0.1, atol=1e-9)

    def test_stopped_motor_coasts_down_and_stays_down(self) -> None:
        pt = _run(_make(), 0.5, 0.3)
        before = pt.omega.copy()
        pt.inject_fault(2, "stop")
        _run(pt, 0.5, 1.0)
        self.assertLess(pt.omega[2], 0.01)
        self.assertEqual(pt.motor_current[2], 0.0)
        np.testing.assert_allclose(np.delete(pt.omega, 2), np.delete(before, 2), rtol=0.02)

    def test_desync_restarts_after_its_duration(self) -> None:
        pt = _run(_make(), 0.5, 0.3)
        before = pt.omega.copy()
        pt.inject_fault(0, "desync", duration_s=0.2)
        _run(pt, 0.5, 0.15)
        self.assertLess(pt.omega[0], 0.5 * before[0])
        self.assertFalse(pt.driven()[0])
        _run(pt, 0.5, 0.5)
        self.assertTrue(pt.driven().all())
        np.testing.assert_allclose(pt.omega, before, rtol=0.02)

    def test_bad_requests_are_refused(self) -> None:
        pt = _make()
        for kwargs in (dict(motor=4), dict(motor=0, kind="smoke"), dict(motor=0, kind="stop", duration_s=1.0),
                       dict(motor=0, kind="desync", duration_s=0.0)):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                pt.inject_fault(**kwargs)
        with self.assertRaises(ValueError):
            _make(esc_current_limit=1.0)                             # misspelt key
        with self.assertRaises(ValueError):
            _make(ocv_curve=[[0.0, 4.0], [1.0, 3.0]])
        with self.assertRaises(ValueError):
            pt.step(np.full(4, np.nan), 0.001)


def _backend(z=3.0, **settings):
    from sim_py.backends.mujoco_multirotor_backend import MujocoMultirotorBackend

    b = MujocoMultirotorBackend()
    b.reset(SimState(position=np.array([0.0, 0.0, z]), velocity=np.zeros(3), t=0.0), {},
            {"simulation": {"mujoco_multirotor": settings}})
    return b


def _hold(b, thrusts, steps, dt=0.01):
    for _ in range(steps):
        b.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"rotor_thrust_n": thrusts}), dt)


@unittest.skipUnless(HAVE_MUJOCO, "needs mujoco")
class TestInMujoco(unittest.TestCase):
    def test_default_trajectory_is_unchanged(self) -> None:
        # Recorded after aligning fpv_quad_5in.yaml to the AK Q5 Mk1 CAD manifest
        # (powertrain disabled by default).
        b = _backend()
        h = b.spec.hover_thrusts()
        for k in range(100):
            _hold(b, h * np.array([1.6, 1.62, 1.6, 1.58]) if k < 50 else h, 1)
        s, r = b.state(), b.rotor_state()
        np.testing.assert_allclose(s.position, [0.032412126894, 1.302440257859, 4.659640381303], atol=1e-6)
        np.testing.assert_allclose(s.velocity, [0.161342288076, 4.187554281289, 0.899024774913], atol=1e-6)
        np.testing.assert_allclose(
            s.attitude_quat, [0.818764778593, -0.572673943777, 0.013513826116, -0.038550848998], atol=1e-6)
        self.assertAlmostEqual(r["battery_v"], 25.099366000874344, places=6)
        self.assertAlmostEqual(r["battery_soc"], 0.998783759317895, places=9)
        self.assertIsNone(b.powertrain)
        self.assertNotIn("motor_rpm", r)

    def test_hover_reports_voltage_current_and_rpm(self) -> None:
        for airframe in available_airframes():
            with self.subTest(airframe=airframe):
                b = _backend(airframe=airframe, powertrain=True)
                _hold(b, b.spec.hover_thrusts(), 100)
                self.assertAlmostEqual(float(b.state().position[2]), 3.0, delta=0.05)
                r = b.rotor_state()
                self.assertGreater(r["battery_a"], 0.0)
                self.assertLess(r["battery_v"], b.powertrain.open_circuit())
                self.assertEqual(r["motor_rpm"].shape, (b.spec.n_rotors,))
                np.testing.assert_allclose(r["actual_n"], b.spec.hover_thrusts(), rtol=0.02)

    def test_a_stopped_motor_tips_and_drops_the_quad(self) -> None:
        b = _backend(z=10.0, powertrain=True, faults=[{"motor": 0, "kind": "stop", "t_s": 0.2}])
        _hold(b, b.spec.hover_thrusts(), 15)
        self.assertLess(float(np.linalg.norm(b.state().body_rates)), 0.05)
        _hold(b, b.spec.hover_thrusts(), 40)
        self.assertGreater(float(np.linalg.norm(b.state().body_rates)), 5.0)
        self.assertLess(float(b.state().position[2]), 9.9)

    def test_faults_need_the_powertrain(self) -> None:
        with self.assertRaises(ValueError):
            _backend(faults=[{"motor": 0, "kind": "stop", "t_s": 0.0}])
        with self.assertRaises(RuntimeError):
            _backend().inject_motor_fault(0)

    def test_the_simulation_result_carries_the_history(self) -> None:
        from aerial_kit.sim import run_simulation

        cfg = {"simulation": {"backend": "mujoco_multirotor", "dt": 0.02, "sim_time": 0.4,
                              "mujoco_multirotor": {"powertrain": True}},
               "controller": {"type": "cascade"}, "airframe": {"type": "quad"}}
        result = run_simulation(cfg)
        self.assertEqual(len(result.powertrain["battery_v"]), len(result.trajectory))
        self.assertEqual(result.powertrain["motor_rpm"].shape, (len(result.trajectory), 4))
        cfg["simulation"]["mujoco_multirotor"] = {}
        self.assertIsNone(run_simulation(cfg).powertrain)


@unittest.skipUnless(HAVE_MUJOCO and HAVE_CC, "needs mujoco and a C compiler")
class TestFirmwareOnASaggingPack(unittest.TestCase):
    def _hover(self, soc):
        from sim_py.fc_sil import FirmwareInTheLoop

        sim = FirmwareInTheLoop(velocity_channel=7, powertrain=True, battery_soc=soc)
        sim.set_sticks(arm=False, throttle=0.0)
        sim.step(0.5)
        sim.set_sticks(arm=True)
        sim.step(1.0)
        self.assertEqual(sim.fc.state, "armed")
        sim.set_sticks(throttle=0.75, velocity=True)
        sim.step(2.0)
        sim.set_sticks(throttle=0.5)
        sim.step(4.0)
        return sim

    def test_velocity_hold_adds_throttle_as_the_pack_sags(self) -> None:
        full, low = self._hover(1.0), self._hover(0.2)
        try:
            self.assertGreater(float(low.motors[:4].mean()), float(full.motors[:4].mean()) + 0.02)
            self.assertLess(float(low.state.position[2]), float(full.state.position[2]))
            self.assertLess(abs(float(low.state.velocity[2])), 0.15)
        finally:
            full.close()
            low.close()


if __name__ == "__main__":
    unittest.main()
