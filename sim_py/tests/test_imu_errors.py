"""The opt-in IMU error model and its place in the firmware loop."""

from __future__ import annotations

import importlib.util
import math
import shutil
import unittest

import numpy as np

from aerial_kit.dynamics.imu_errors import ImuErrorModel, ImuErrorParams

HAVE = (importlib.util.find_spec("mujoco") is not None
        and (shutil.which("cc") or shutil.which("gcc")) is not None)
requires = unittest.skipUnless(HAVE, "needs mujoco and a C compiler")

LEVEL = np.array([0.0, 0.0, 1.0])


def _run(model, n=1000, speed=0.5, dt=0.001):
    speeds = np.full(model.full_speed_hz.size, speed)
    samples = [model.apply(np.zeros(3), LEVEL, speeds, dt) for _ in range(n)]
    return np.array([s[0] for s in samples]), np.array([s[1] for s in samples])


def _peak_hz(signal, dt):
    spectrum = np.abs(np.fft.rfft(signal - signal.mean()))
    return np.fft.rfftfreq(signal.size, dt)[int(np.argmax(spectrum))]


class TestImuErrorModel(unittest.TestCase):
    def test_default_changes_nothing(self) -> None:
        gyro, accel = _run(ImuErrorModel(ImuErrorParams(), [500.0] * 4), n=50)
        np.testing.assert_array_equal(gyro, np.zeros((50, 3)))
        np.testing.assert_array_equal(accel, np.tile(LEVEL, (50, 1)))

    def test_seed_repeats_and_differs(self) -> None:
        params = ImuErrorParams.assumed_mems(vibration_accel_g=1.0, vibration_gyro_dps=20.0)
        first = _run(ImuErrorModel(params, [500.0] * 4, seed=3), n=200)
        again = ImuErrorModel(params, [500.0] * 4, seed=3)
        _run(again, n=77)
        again.reset()
        for a, b in zip(first, _run(again, n=200)):
            np.testing.assert_array_equal(a, b)
        self.assertFalse(np.array_equal(first[1], _run(ImuErrorModel(params, [500.0] * 4, seed=4), n=200)[1]))

    def test_noise_bias_and_drift_have_the_asked_size(self) -> None:
        model = ImuErrorModel(ImuErrorParams(gyro_noise_dps=0.2, gyro_bias_dps=(1.0, -1.0, 0.5),
                                             accel_noise_g=0.01, accel_bias_g=(0.02, 0.0, -0.02)), [500.0])
        gyro, accel = _run(model, n=20000, speed=0.0)
        np.testing.assert_allclose(np.degrees(gyro.mean(0)), [1.0, -1.0, 0.5], atol=0.01)
        np.testing.assert_allclose(np.degrees(gyro.std(0)), 0.2, rtol=0.03)
        np.testing.assert_allclose(accel.mean(0), [0.02, 0.0, 0.98], atol=0.001)
        np.testing.assert_allclose(accel.std(0), 0.01, rtol=0.03)
        walkers = [ImuErrorModel(ImuErrorParams(gyro_bias_walk_dps=0.1), [500.0], seed=s) for s in range(60)]
        for walker in walkers:
            _run(walker, n=400, speed=0.0, dt=0.01)          # 4 s: sigma = 0.1 * sqrt(4)
        ends = np.degrees([w.gyro_bias for w in walkers])
        self.assertAlmostEqual(float(ends.std()), 0.2, delta=0.05)

    def test_vibration_is_at_rotor_frequency_and_scales_with_speed_squared(self) -> None:
        params = ImuErrorParams(vibration_accel_g=1.0, harmonics=(1.0,))
        rms = {}
        for speed in (0.3, 0.6):
            model = ImuErrorModel(params, [400.0], shaft_axis=0)
            _, accel = _run(model, n=2000, speed=speed)
            self.assertAlmostEqual(_peak_hz(accel[:, 1], 0.001), 400.0 * speed, delta=0.6)
            rms[speed] = model.vibration_rms["accel_m_s2"]
        self.assertAlmostEqual(rms[0.6] / rms[0.3], 4.0, places=2)
        second = ImuErrorModel(ImuErrorParams(vibration_accel_g=1.0, harmonics=(0.0, 1.0)), [400.0])
        _, accel = _run(second, n=2000, speed=0.3)
        self.assertAlmostEqual(_peak_hz(accel[:, 0], 0.001), 240.0, delta=0.6)

    def test_tones_above_half_the_sample_rate_alias_and_the_filter_takes_them_down(self) -> None:
        params = ImuErrorParams(vibration_accel_g=1.0, harmonics=(1.0,))
        _, raw = _run(ImuErrorModel(params, [900.0]), n=2000, speed=1.0)
        self.assertAlmostEqual(_peak_hz(raw[:, 0], 0.001), 100.0, delta=0.6)
        filtered_params = ImuErrorParams(vibration_accel_g=1.0, harmonics=(1.0,), antialias_hz=225.0)
        _, filtered = _run(ImuErrorModel(filtered_params, [900.0]), n=2000, speed=1.0)
        self.assertAlmostEqual(float(filtered[:, 0].std() / raw[:, 0].std()), 1.0 / math.sqrt(257.0), places=3)

    def test_output_clips_at_the_sensor_range_and_bad_input_raises(self) -> None:
        model = ImuErrorModel(ImuErrorParams(vibration_accel_g=100.0), [500.0])
        _, accel = _run(model, n=200, speed=1.0)
        self.assertLessEqual(float(np.abs(accel).max()), 16.0)
        with self.assertRaises(ValueError):
            model.apply(np.zeros(3), LEVEL, [0.5, 0.5], 0.001)
        with self.assertRaises(ValueError):
            ImuErrorModel({"vibraton_accel_g": 1.0}, [500.0])


@requires
class TestFirmwareReadsTheErrors(unittest.TestCase):
    def _hover(self, **kw):
        from sim_py.fc_sil import FirmwareInTheLoop

        sim = FirmwareInTheLoop("fpv_quad_5in", **kw)
        sim.step(0.3)
        sim.set_sticks(arm=True)
        sim.step(0.9)
        sim.set_sticks(throttle=0.45)
        sim.step(0.8)
        return sim

    def test_all_zero_errors_fly_the_same_flight_as_none(self) -> None:
        clean = self._hover()
        zero = self._hover(imu_errors=ImuErrorParams())
        np.testing.assert_array_equal(clean.backend.data.qpos, zero.backend.data.qpos)
        np.testing.assert_array_equal(clean.fc.attitude(), zero.fc.attitude())

    def test_the_hold_stops_the_in_flight_correction(self) -> None:
        # The flight core alone, on a made-up sample: armed, still, gravity 4 deg to one side.
        from sim_py.fc_sil import AkFlightCore

        roll = []
        for hold in (False, True):
            fc = AkFlightCore()
            for ms in range(5000):
                if ms == 2000:
                    self.assertEqual(fc.state, "armed")
                    if hold:
                        fc.hold_accel_correction()
                accel = (0.0, 0.07, 1.0) if ms >= 2000 else (0.0, 0.0, 1.0)
                channels = fc.channels_from_sticks(0.0, 0.0, 0.0, 0.0, arm=ms >= 500)
                fc.step(np.zeros(3), accel, channels, True, ms, ms * 1000, ms)
            roll.append(math.degrees(fc.attitude()[0]))
            fc.close()
        self.assertGreater(abs(roll[0]), 0.5)       # in use: pulled toward the accelerometer
        self.assertLess(abs(roll[1]), 0.05)         # held: the accelerometer is not read


if __name__ == "__main__":
    unittest.main()
