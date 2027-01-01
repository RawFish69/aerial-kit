"""IMU errors: white noise, bias, bias drift and motor vibration.

Opt-in and seeded. Every term is zero by default, and a model with every term
zero returns its input unchanged. Units follow the firmware's IMU sample: gyro
in rad/s, accelerometer in g, body axes. ``gyro_noise_dps`` and
``accel_noise_g`` are the two terms :class:`~aerial_kit.dynamics.multirotor_actuator.ActuatorPlant`
already had; both use :func:`add_white_noise`.

**Vibration** is a rotating-imbalance tone set per motor: harmonic ``h`` of
that motor's rotation frequency, amplitude ``level * weight[h] * s**2`` where
``s`` is motor speed as a fraction of full speed. The tone rotates in the
propeller disc and has a smaller part along the shaft. Phases come from the
seed. Vibration is added to the sensor only; it does not move the airframe.

**Sampling.** Each tone's phase is integrated at the motor's frequency and read
at the instant of the sample, so a tone above half the sample rate aliases as it
would in a part with no filter before its sampler. ``antialias_hz`` scales each
tone by the magnitude of a Butterworth low-pass at the tone's true frequency
before it is sampled (no phase lag). White noise is per sample and is not
filtered.

Not modelled: vibration rectification in the sensor, structural resonances,
temperature, scale-factor and cross-axis error, quantisation, sample-clock
jitter and drift against the flight loop, and delay.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Any, Mapping

import numpy as np

G = 9.80665


def add_white_noise(rng, gyro, accel, gyro_noise_dps: float, accel_noise_g: float):
    """Per-sample Gaussian noise. Draws gyro first, and nothing for a zero sigma."""
    if gyro_noise_dps:
        gyro = gyro + np.radians(rng.normal(0.0, gyro_noise_dps, size=3))
    if accel_noise_g:
        accel = accel + rng.normal(0.0, accel_noise_g, size=3)
    return gyro, accel


@dataclass(frozen=True)
class ImuErrorParams:
    """All zero (off) by default. No value here was measured on this aircraft.

    :meth:`assumed_mems` and ``docs/IMU_ERRORS.md`` give starting values and
    where each comes from.
    """

    gyro_noise_dps: float = 0.0            # one sigma per sample
    accel_noise_g: float = 0.0             # one sigma per sample
    gyro_bias_dps: tuple = (0.0, 0.0, 0.0)
    accel_bias_g: tuple = (0.0, 0.0, 0.0)
    gyro_bias_walk_dps: float = 0.0        # random walk, dps per sqrt(second)
    accel_bias_walk_g: float = 0.0         # random walk, g per sqrt(second)
    vibration_accel_g: float = 0.0         # 1x in-plane amplitude per motor at full speed
    vibration_gyro_dps: float = 0.0        # the same for the gyro
    harmonics: tuple = (1.0, 0.5, 0.25)    # weights of 1x, 2x, 3x rotation frequency (assumed)
    axial_ratio: float = 0.5               # amplitude along the shaft / in the disc (assumed)
    antialias_hz: float | None = None      # None: no filter before sampling (assumed worst case)
    antialias_order: int = 2
    accel_range_g: float = 16.0            # the firmware configures +-16 g and +-2000 dps
    gyro_range_dps: float = 2000.0

    def __post_init__(self):
        for name in ("gyro_bias_dps", "accel_bias_g", "harmonics"):
            value = tuple(float(v) for v in getattr(self, name))
            if name != "harmonics" and len(value) != 3:
                raise ValueError(f"{name} needs 3 values")
            object.__setattr__(self, name, value)
        for name in ("gyro_noise_dps", "accel_noise_g", "gyro_bias_walk_dps", "accel_bias_walk_g",
                     "vibration_accel_g", "vibration_gyro_dps", "axial_ratio"):
            if not (math.isfinite(getattr(self, name)) and getattr(self, name) >= 0.0):
                raise ValueError(f"{name} must be finite and not negative")
        if self.antialias_hz is not None and not self.antialias_hz > 0.0:
            raise ValueError("antialias_hz must be positive or None")
        if not (self.accel_range_g > 0.0 and self.gyro_range_dps > 0.0):
            raise ValueError("ranges must be positive")

    @classmethod
    def assumed_mems(cls, **overrides) -> "ImuErrorParams":
        """Noise, bias and drift for a consumer MEMS IMU; vibration stays off."""
        values = dict(gyro_noise_dps=0.07, accel_noise_g=0.002,
                      gyro_bias_dps=(0.5, -0.5, 0.5), accel_bias_g=(0.02, -0.02, 0.02),
                      gyro_bias_walk_dps=0.005, accel_bias_walk_g=0.0001)
        values.update(overrides)
        return cls(**values)

    @classmethod
    def from_mapping(cls, mapping: Mapping[str, Any]) -> "ImuErrorParams":
        unknown = set(mapping) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown IMU error setting(s): {sorted(unknown)}")
        return cls(**dict(mapping))


class ImuErrorModel:
    """Adds :class:`ImuErrorParams` to clean samples, one :meth:`apply` per sample."""

    def __init__(self, params, full_speed_hz, shaft_axis: int = 2, seed: int = 0):
        """``full_speed_hz``: rotation frequency of each motor at full speed.
        ``shaft_axis``: the body axis the shafts lie along (2 for a quad, 0 for a wing)."""
        self.params = params if isinstance(params, ImuErrorParams) else ImuErrorParams.from_mapping(params)
        self.full_speed_hz = np.asarray(full_speed_hz, dtype=float).reshape(-1)
        if not (self.full_speed_hz.size and np.all(self.full_speed_hz > 0.0)):
            raise ValueError("full_speed_hz must be positive, one per motor")
        if shaft_axis not in (0, 1, 2):
            raise ValueError("shaft_axis must be 0, 1 or 2")
        self.shaft_axis = int(shaft_axis)
        self.seed = int(seed)
        self.reset()

    def reset(self) -> None:
        p, n, m = self.params, self.full_speed_hz.size, len(self.params.harmonics)
        # Separate streams, so turning one term on does not reshuffle another.
        noise, walk, phase = np.random.SeedSequence(self.seed).spawn(3)
        self._noise_rng = np.random.default_rng(noise)
        self._walk_rng = np.random.default_rng(walk)
        rng = np.random.default_rng(phase)
        self.gyro_bias = np.radians(p.gyro_bias_dps)     # rad/s, writable
        self.accel_bias = np.array(p.accel_bias_g)       # g, writable
        self._turns = rng.uniform(0.0, 1.0, size=n)      # shaft angle, turns
        # Per sensor, harmonic and motor: phase of the in-disc pair and of the shaft part.
        self._phase_disc, self._phase_axial = rng.uniform(0.0, 2.0 * math.pi, size=(2, 2, m, n))
        self._order = np.arange(1.0, m + 1.0)[:, None]
        self._weight = np.array(self.params.harmonics)[:, None]
        self.samples = 0
        self._vib_sq = np.zeros(2)

    @property
    def vibration_rms(self) -> dict:
        """RMS length of the vibration vector added so far: m/s^2 and deg/s."""
        a, w = np.sqrt(self._vib_sq / max(self.samples, 1))
        return {"accel_m_s2": float(a) * G, "gyro_dps": float(w)}

    def _vibration(self, speed: np.ndarray):
        p = self.params
        out = np.zeros((2, 3))                           # accel (g), gyro (dps)
        if not (p.vibration_accel_g or p.vibration_gyro_dps):
            return out
        order = self._order                              # (harmonics, 1)
        hz = order * (self.full_speed_hz * speed)        # (harmonics, motors)
        gain = self._weight * speed ** 2
        if p.antialias_hz is not None:
            gain = gain / np.sqrt(1.0 + (hz / p.antialias_hz) ** (2 * p.antialias_order))
        angle = 2.0 * math.pi * order * self._turns
        disc = angle + self._phase_disc                  # (sensors, harmonics, motors)
        u, v = [a for a in (0, 1, 2) if a != self.shaft_axis]
        out[:, u] = np.einsum("shm,hm->s", np.cos(disc), gain)
        out[:, v] = np.einsum("shm,hm->s", np.sin(disc), gain)
        out[:, self.shaft_axis] = p.axial_ratio * np.einsum("shm,hm->s", np.cos(angle + self._phase_axial), gain)
        out[0] *= p.vibration_accel_g
        out[1] *= p.vibration_gyro_dps
        return out

    def apply(self, gyro, accel, motor_speed, dt: float):
        """One sample: ``motor_speed`` is each motor's speed over full speed (0..1)."""
        p = self.params
        speed = np.clip(np.asarray(motor_speed, dtype=float).reshape(-1), 0.0, None)
        if speed.shape != self.full_speed_hz.shape or not np.all(np.isfinite(speed)):
            raise ValueError(f"motor_speed needs {self.full_speed_hz.size} finite values")
        if not dt > 0.0:
            raise ValueError("dt must be positive")
        gyro = np.array(gyro, dtype=float)
        accel = np.array(accel, dtype=float)
        root = math.sqrt(dt)
        if p.gyro_bias_walk_dps:
            self.gyro_bias = self.gyro_bias + np.radians(
                self._walk_rng.normal(0.0, p.gyro_bias_walk_dps * root, size=3))
        if p.accel_bias_walk_g:
            self.accel_bias = self.accel_bias + self._walk_rng.normal(0.0, p.accel_bias_walk_g * root, size=3)
        self._turns = (self._turns + self.full_speed_hz * speed * dt) % 1.0
        vib_accel, vib_gyro = self._vibration(speed)
        self._vib_sq += (float(vib_accel @ vib_accel), float(vib_gyro @ vib_gyro))
        self.samples += 1
        gyro, accel = add_white_noise(self._noise_rng, gyro, accel, p.gyro_noise_dps, p.accel_noise_g)
        gyro = gyro + self.gyro_bias + np.radians(vib_gyro)
        accel = accel + self.accel_bias + vib_accel
        limit = math.radians(p.gyro_range_dps)
        return np.clip(gyro, -limit, limit), np.clip(accel, -p.accel_range_g, p.accel_range_g)
