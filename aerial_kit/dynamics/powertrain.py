"""Battery, ESC and rotor model for a multirotor: throttle in, speed and thrust out.

Opt-in. The default ``rpm`` propulsion model of the MuJoCo backend does not use
this module. It is pure numpy, so its energy and charge books can be checked
without a physics engine.

State per motor is speed as a fraction ``w`` of the full-charge maximum
(``rotor.physical_max_speed_rad_s``); thrust is ``T_max * w**2``. Each step:

* the ESC asks for ``throttle * V / V_full`` (duty on a sagging pack), through
  the motor's first-order lag and the spin-up and spin-down slew limits;
* the current limit caps the speed reached, so the bus current of one motor
  (electrical power / pack voltage) stays at or below the ESC's limit;
* electrical power is momentum-theory rotor power over figure of merit and
  drive efficiency, plus the power that accelerates the rotor's inertia;
* the pack solves ``V = Voc(soc) - I R`` with ``I = P / V``, and charge is
  counted out of it.

Parameters come from the airframe spec's ``battery`` and ``powertrain``
sections. **Every number in them is assumed**: none was measured on a pack, an
ESC or a motor.

Not modelled: temperature, voltage recovery, battery cutoff, ESC timing and
switching, regenerative braking, motor winding resistance, and the current
spike of a real loss of sync.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

import numpy as np

FAULT_KINDS = ("stop", "desync")
_REQUIRED = ("ocv_curve", "esc_current_limit_a", "spinup_limit_per_s",
             "spindown_limit_per_s", "coast_tau_s", "desync_restart_s")
_RHO = 1.225


@dataclass(frozen=True)
class MotorFault:
    """One motor losing drive at ``t_s`` (powertrain time).

    ``stop`` never comes back. ``desync`` loses drive for ``duration_s`` and
    then restarts from whatever speed the rotor has coasted down to.
    """

    motor: int
    kind: str
    t_s: float
    duration_s: float = math.inf

    def active(self, t_s: float) -> bool:
        return self.t_s - 1e-9 <= t_s < self.t_s + self.duration_s - 1e-9


class Powertrain:
    """Pack, ESCs and rotors of one vehicle. ``step()`` advances all of them."""

    def __init__(self, spec, overrides: Mapping[str, Any] | None = None):
        overrides = dict(overrides or {})
        cfg = dict(spec.data.get("powertrain", {}) or {})
        unknown = set(overrides) - set(_REQUIRED)
        if unknown:
            raise ValueError(f"unknown powertrain setting(s): {sorted(unknown)}")
        cfg.update(overrides)
        missing = [k for k in _REQUIRED if k not in cfg]
        if missing or "battery" not in spec.data:
            raise ValueError(
                f"{spec.source}: the powertrain model needs a battery section and "
                f"powertrain keys {', '.join(_REQUIRED)}; missing: {', '.join(missing) or 'battery'}")
        batt = spec.data["battery"]
        self.cells = int(batt["cells"])
        self.capacity_c = float(batt["capacity_mah"]) * 3.6
        self.r_ohm = float(batt["internal_resistance_ohm"])
        self.avionics_w = float(batt.get("avionics_w", 3.0))
        drive = float(batt.get("figure_of_merit", 0.6)) * float(batt.get("drive_efficiency", 0.8))
        self.eta = float(batt.get("drive_efficiency", 0.8))

        curve = np.asarray(cfg["ocv_curve"], dtype=float)
        if (curve.ndim != 2 or curve.shape[1] != 2 or len(curve) < 2
                or np.any(np.diff(curve[:, 0]) <= 0.0) or np.any(np.diff(curve[:, 1]) < 0.0)
                or np.any(curve[:, 1] <= 0.0)):
            raise ValueError("powertrain.ocv_curve is [[soc, volts per cell], ...] with soc "
                             "increasing and volts positive and not decreasing")
        self._soc_points, self._cell_volts = curve[:, 0], curve[:, 1]
        self.i_limit = float(cfg["esc_current_limit_a"])
        self.spinup = float(cfg["spinup_limit_per_s"])
        self.spindown = float(cfg["spindown_limit_per_s"])
        self.coast_tau = float(cfg["coast_tau_s"])
        self.restart_s = float(cfg["desync_restart_s"])
        for name, value in (("esc_current_limit_a", self.i_limit), ("spinup_limit_per_s", self.spinup),
                            ("spindown_limit_per_s", self.spindown), ("coast_tau_s", self.coast_tau),
                            ("desync_restart_s", self.restart_s)):
            if not value > 0.0:
                raise ValueError(f"powertrain.{name} must be positive")
        if self.cells < 1 or self.capacity_c <= 0.0 or self.r_ohm < 0.0:
            raise ValueError("battery needs cells >= 1, capacity > 0, resistance >= 0")

        self.n = spec.n_rotors
        self.t_max = np.array([r.max_thrust_n for r in spec.rotors])
        self.motor_tau = np.array([r.motor_tau_s for r in spec.rotors])
        disk = math.pi * spec.prop_radius_m ** 2
        # Steady electrical power of one motor is k_steady * w**3.
        self.k_steady = self.t_max ** 1.5 / (math.sqrt(2.0 * _RHO * disk) * drive)
        self.omega_max = float(spec.rotor_cfg["physical_max_speed_rad_s"])
        self.rotor_inertia = float(spec.rotor_cfg["physical_inertia_kg_m2"])
        self.full_voltage = self.cells * float(self._cell_volts[-1])
        self.faults: list[MotorFault] = []
        self.reset(float(batt.get("initial_soc", 1.0)))

    # ------------------------------------------------------------- state
    def reset(self, soc: float = 1.0, omega=None) -> None:
        """Restart the clock and the books; ``omega`` starts the motors spinning."""
        self.soc = float(np.clip(soc, 0.0, 1.0))
        self.time_s = 0.0
        self.omega = np.zeros(self.n) if omega is None else np.clip(np.asarray(omega, float), 0.0, 1.0)
        self.voltage, self.current = self._solve(float(np.sum(self.k_steady * self.omega ** 3))
                                                 + self.avionics_w)[:2]
        self.motor_current = self.k_steady * self.omega ** 3 / self.voltage
        self.chemical_j = self.resistive_j = self.delivered_j = self.charge_c = 0.0

    def open_circuit(self) -> float:
        return self.cells * float(np.interp(self.soc, self._soc_points, self._cell_volts))

    @property
    def rpm(self) -> np.ndarray:
        return self.omega * self.omega_max * 30.0 / math.pi

    @property
    def thrust_n(self) -> np.ndarray:
        """Static thrust per motor, out of ground effect."""
        return self.t_max * self.omega ** 2

    # ------------------------------------------------------------ faults
    def inject_fault(self, motor: int, kind: str = "stop", t_s: float | None = None,
                     duration_s: float | None = None) -> MotorFault:
        """Schedule a fault; ``t_s`` defaults to now."""
        motor = int(motor)
        if not 0 <= motor < self.n:
            raise ValueError(f"motor must be 0..{self.n - 1}, got {motor}")
        if kind not in FAULT_KINDS:
            raise ValueError(f"fault kind must be one of {FAULT_KINDS}, got {kind!r}")
        if duration_s is None:
            duration_s = math.inf if kind == "stop" else self.restart_s
        elif kind == "stop":
            raise ValueError("a stopped motor does not come back; use kind='desync' for a timed fault")
        if not duration_s > 0.0:
            raise ValueError("duration_s must be positive")
        fault = MotorFault(motor, kind, self.time_s if t_s is None else float(t_s), float(duration_s))
        self.faults.append(fault)
        return fault

    def driven(self) -> np.ndarray:
        """Which motors have drive now."""
        on = np.ones(self.n, dtype=bool)
        for f in self.faults:
            if f.active(self.time_s):
                on[f.motor] = False
        return on

    # ------------------------------------------------------- integration
    def _solve(self, power_w: float) -> tuple[float, float, float]:
        """Terminal voltage, current and power delivered for a demanded power."""
        voc = self.open_circuit()
        if self.r_ohm == 0.0:
            return voc, power_w / voc, power_w
        power = min(power_w, voc * voc / (4.0 * self.r_ohm))    # the most a pack can give
        v = 0.5 * (voc + math.sqrt(max(voc * voc - 4.0 * self.r_ohm * power, 0.0)))
        return v, power / v, power

    def _motor_power(self, w: np.ndarray, w_from: np.ndarray, h: float) -> np.ndarray:
        """Electrical power to end a step of ``h`` at speed ``w``, starting at ``w_from``."""
        steady = self.k_steady * w ** 3
        # Kinetic energy gained by the rotor. Slowing down returns nothing.
        gain = 0.5 * self.rotor_inertia * self.omega_max ** 2 * np.clip(w ** 2 - w_from ** 2, 0.0, None)
        return steady + gain / (self.eta * h)

    def _limit(self, w: np.ndarray, w_from: np.ndarray, watts: float, h: float) -> np.ndarray:
        """Each motor's speed, reduced until its power is at most ``watts``."""
        over = self._motor_power(w, w_from, h) > watts
        if not np.any(over):
            return w
        lo, hi = np.zeros(self.n), w.copy()
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            fits = self._motor_power(mid, w_from, h) <= watts
            lo, hi = np.where(fits, mid, lo), np.where(fits, hi, mid)
        return np.where(over, lo, w)

    def step(self, throttle, h: float) -> None:
        """Advance ``h`` seconds with per-motor ESC throttle in 0..1."""
        u = np.clip(np.asarray(throttle, dtype=float), 0.0, 1.0)
        if u.shape != (self.n,) or not np.all(np.isfinite(u)):
            raise ValueError(f"throttle must be {self.n} finite values")
        h = float(h)
        if not h > 0.0:
            raise ValueError("h must be > 0")
        on = self.driven()
        before = self.omega
        target = u * min(self.voltage / self.full_voltage, 1.0)
        lagged = before + (target - before) * (1.0 - np.exp(-h / self.motor_tau))
        driven = before + np.clip(lagged - before, -self.spindown * h, self.spinup * h)
        wanted = np.where(on, driven, before * math.exp(-h / self.coast_tau))

        voltage = self.voltage
        for _ in range(3):      # the current limit and the pack voltage depend on each other
            omega = np.where(on, self._limit(wanted, before, self.i_limit * voltage, h), wanted)
            motor_w = np.where(on, self._motor_power(omega, before, h), 0.0)
            demand = float(np.sum(motor_w)) + self.avionics_w
            voltage, current, delivered = self._solve(demand)
        if delivered < demand:  # the pack is at its limit: the avionics first, motors share the rest
            share = max(delivered - self.avionics_w, 0.0) / max(float(np.sum(motor_w)), 1e-12)
            omega = np.where(on, omega * share ** (1.0 / 3.0), omega)
            motor_w = motor_w * share

        self.omega = omega
        self.voltage, self.current = voltage, current
        self.motor_current = motor_w / voltage
        voc = self.open_circuit()
        self.chemical_j += voc * current * h
        self.resistive_j += current * current * self.r_ohm * h
        self.delivered_j += voltage * current * h
        self.charge_c += current * h
        self.soc = max(0.0, self.soc - current * h / self.capacity_c)
        self.time_s += h
