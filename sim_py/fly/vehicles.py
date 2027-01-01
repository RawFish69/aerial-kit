"""The aircraft ``ak fly`` can fly, behind one interface.

``firmware``
    The unmodified AK flight core (:mod:`sim_py.fc_sil`) with receiver counts
    in: its arming, angle and acro modes and failsafe. Four-rotor multirotors
    and both wings.
``builtin``
    The simulator's own multirotor pilot modes
    (:class:`~aerial_kit.controllers.multirotor_manual.MultirotorPilot`).
``direct``
    A wing's motors and elevons straight from the sticks, no stabilisation.

Without firmware, arming and the lost-link behaviour follow
:class:`~aerial_kit.joystick.ArmGate`: a quad stops its motors, a wing cuts the
motor and holds its trim.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from collections.abc import Callable

import numpy as np

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec
from aerial_kit.dynamics.rotations import quat_to_rotmat
from aerial_kit.joystick import ArmGate, PilotInput
from aerial_kit.joystick.arming import THROTTLE_LOW
from aerial_kit.types import ControlTarget, SimState
from sim_py.backends.mujoco_guard import SimulationDiverged

MULTIROTORS = ("fpv_quad_5in", "micro_lr_quad", "swarm_quad", "research_hex", "research_octo")
WINGS = ("twin_wing", "single_wing")
AIRFRAMES = MULTIROTORS + WINGS
CONTROLLERS = ("auto", "firmware", "builtin", "direct")

#: Throttle above which a wing held in the hand is thrown.
LAUNCH_THROTTLE = 0.3
#: Height and speed of the hand launch.
LAUNCH_HEIGHT_M = 30.0
LAUNCH_SPEED_MPS = {"twin_wing": 15.0, "single_wing": 14.0}


def make_vehicle(airframe: str, controller: str = "auto", *, loop_hz: float = 1000.0,
                 wind_mps=(0.0, 0.0, 0.0), elevon_throw_deg: float = 12.0) -> "Vehicle":
    """Build the aircraft. ``auto`` prefers the firmware and says when it cannot."""
    if airframe not in AIRFRAMES:
        raise ValueError(f"unknown airframe {airframe!r}; choose one of {', '.join(AIRFRAMES)}")
    if controller not in CONTROLLERS:
        raise ValueError(f"unknown controller {controller!r}; choose one of {', '.join(CONTROLLERS)}")
    wing = airframe in WINGS
    quad = not wing and load_multirotor_spec(airframe).n_rotors == 4
    if controller == "firmware" and not (wing or quad):
        raise ValueError(f"the AK firmware flies four rotors; {airframe} needs --controller builtin")
    if controller == "builtin" and wing:
        raise ValueError("wings fly with --controller firmware or direct")
    if controller == "direct" and not wing:
        raise ValueError("--controller direct is for the wings")

    notice = ""
    if controller == "auto":
        controller = "firmware" if wing or quad else "builtin"
        if controller == "firmware":
            try:
                from sim_py.fc_sil.build import build

                build()
            except RuntimeError as exc:
                controller = "direct" if wing else "builtin"
                notice = f"flying without the firmware: {str(exc).splitlines()[0]}"

    vehicle: Vehicle
    if controller == "firmware":
        if wing:
            vehicle = FirmwareWing(airframe, loop_hz=loop_hz, wind_mps=wind_mps)
        else:
            vehicle = FirmwareMultirotor(airframe, loop_hz=loop_hz, wind_mps=wind_mps)
    elif controller == "builtin":
        vehicle = BuiltinMultirotor(airframe, wind_mps=wind_mps)
    else:
        vehicle = DirectWing(airframe, wind_mps=wind_mps, elevon_throw_deg=elevon_throw_deg)
    vehicle.notice = notice
    return vehicle


class Vehicle(ABC):
    airframe: str
    controller: str
    is_wing = False
    onboard_camera = "fpv"
    chase_distance_m = 3.0
    #: Seconds per control step; :meth:`advance` takes multiples of it.
    dt = 0.001
    #: MuJoCo backend the aircraft lives in.
    backend = None

    def __init__(self) -> None:
        self.gate = ArmGate()
        self.pilot = PilotInput(link=False)
        #: Why the aircraft stopped, once it has crashed.
        self.crashed = ""
        self.notice = ""

    @property
    def model(self):
        return self.backend.model

    @property
    def data(self):
        return self.backend.data

    def state(self) -> SimState:
        return self.backend.state()

    @property
    def on_ground_height_m(self) -> float:
        return float(self.state().position[2])

    @property
    @abstractmethod
    def armed(self) -> bool: ...

    @property
    @abstractmethod
    def status(self) -> str:
        """The flight state for the screen: armed, disarmed, failsafe, ..."""

    @property
    def mode_label(self) -> str:
        return self.pilot.mode

    @property
    def not_arming(self) -> str:
        """Why the arm switch is on and nothing happens, or ""."""
        if self.armed or not self.pilot.arm or not self.pilot.link:
            return ""
        return self.gate.reason

    @property
    def waiting_for_launch(self) -> bool:
        return False

    @abstractmethod
    def apply(self, pilot: PilotInput) -> None:
        """Take the newest pilot input; it holds until the next call."""

    @abstractmethod
    def _step(self, seconds: float) -> None: ...

    def advance(self, seconds: float) -> None:
        """Simulate ``seconds`` (a few ms), then look for a crash."""
        if self.crashed:
            return
        before = self.state()
        try:
            self._step(seconds)
        except SimulationDiverged:
            self.crashed = "the simulation diverged"
            return
        self._check_crash(before)

    def _up_z(self, state: SimState) -> float:
        """World-up component of the aircraft's own up axis (body z down for the wings)."""
        up = float(quat_to_rotmat(state.attitude_quat)[2, 2])
        return -up if self.is_wing else up

    def _touching_ground(self) -> bool:
        model, data = self.model, self.data
        for i in range(data.ncon):
            contact = data.contact[i]
            if (model.geom_bodyid[contact.geom1] == 0) != (model.geom_bodyid[contact.geom2] == 0):
                return True
        return False

    def _check_crash(self, before: SimState) -> None:
        if not self._touching_ground():
            return
        velocity = np.asarray(before.velocity, dtype=float)
        sink, along = -float(velocity[2]), float(np.linalg.norm(velocity[:2]))
        if sink > (3.0 if self.is_wing else 2.5):
            self.crashed = f"hit the ground at {sink:.1f} m/s"
        elif not self.is_wing and along > 4.0:      # a flying wing lands on its belly at speed
            self.crashed = f"hit the ground sliding at {along:.1f} m/s"
        elif self._up_z(self.state()) < 0.4:
            self.crashed = "ended up on its side or back"

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------- firmware


class _Firmware(Vehicle):
    """Shared by the quad and wing firmware loops."""

    controller = "firmware"
    #: Optional mapping from the input's throttle to the receiver's (keyboard).
    throttle_curve: Callable[[float], float] | None = None

    def __init__(self, sil) -> None:
        super().__init__()
        self.sil = sil
        self.backend = sil.backend
        self.dt = sil.dt

    @property
    def armed(self) -> bool:
        return self.sil.fc.state not in ("disarmed", "failsafe")

    @property
    def status(self) -> str:
        return self.sil.fc.state

    @property
    def mode_label(self) -> str:
        return "angle" if self.pilot.mode == "angle" else "acro"

    @property
    def not_arming(self) -> str:
        if not (self.pilot.link and self.pilot.arm) or self.sil.fc.state != "disarmed":
            return ""
        if not self.gate.seen_off:
            return "turn the arm switch OFF first"
        if self.pilot.throttle > THROTTLE_LOW:
            return "throttle not low"
        return ""

    def apply(self, pilot: PilotInput) -> None:
        self.pilot = pilot
        sil = self.sil
        self.gate.update(link=pilot.link, switch=pilot.arm, throttle=pilot.throttle)
        if not pilot.link:
            # The receiver has gone quiet: the firmware's own failsafe takes it.
            sil.set_sticks(roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0, arm=False, angle_mode=True)
            sil.rc_alive = False
            return
        # A radio that (re)appears with its arm switch already on does not arm:
        # the firmware sees the switch only after it has been off once. In a
        # failsafe the true position goes through, so only the pilot clears it.
        switch = pilot.arm and (self.gate.seen_off or sil.fc.state != "disarmed")
        throttle = pilot.throttle if self.throttle_curve is None else self.throttle_curve(pilot.throttle)
        sil.set_sticks(roll=pilot.roll, pitch=pilot.pitch, yaw=pilot.yaw, throttle=throttle,
                       arm=switch, angle_mode=pilot.mode == "angle")
        sil.rc_alive = True

    def _step(self, seconds: float) -> None:
        self.sil.step(seconds)

    def close(self) -> None:
        self.sil.close()


class FirmwareMultirotor(_Firmware):
    def __init__(self, airframe: str, *, loop_hz: float = 1000.0, wind_mps=(0.0, 0.0, 0.0)) -> None:
        from sim_py.fc_sil import FirmwareInTheLoop

        super().__init__(FirmwareInTheLoop(airframe, loop_hz=loop_hz, wind_mps=wind_mps))
        self.airframe = airframe
        spec = self.sil.spec
        self.onboard_camera = spec.camera["name"]
        self.chase_distance_m = max(1.6, 6.0 * (spec.arm_radius_m() + spec.prop_radius_m) * 2.0)

    def use_thrust_throttle(self) -> None:
        """For keys: 0 idle, 0.5 hover, 1 twice hover thrust, instead of raw throttle."""
        from sim_py.fc_sil import FirmwareRadio, hover_throttle

        self.throttle_curve = FirmwareRadio(hover_throttle(self.sil.spec)).firmware_throttle


class FirmwareWing(_Firmware):
    is_wing = True
    chase_distance_m = 4.5

    def __init__(self, airframe: str, *, loop_hz: float = 1000.0, wind_mps=(0.0, 0.0, 0.0)) -> None:
        from sim_py.fc_sil import WingFirmwareInTheLoop

        super().__init__(WingFirmwareInTheLoop(
            airframe, start_z=LAUNCH_HEIGHT_M, start_speed=LAUNCH_SPEED_MPS[airframe],
            wind_mps=wind_mps, loop_hz=loop_hz))
        self.airframe = airframe

    @property
    def waiting_for_launch(self) -> bool:
        return not self.sil.launched

    def apply(self, pilot: PilotInput) -> None:
        super().apply(pilot)
        if (not self.sil.launched and pilot.link and self.sil.fc.state == "armed"
                and pilot.throttle > LAUNCH_THROTTLE):
            self.sil.launch()

    def _check_crash(self, before: SimState) -> None:
        if self.sil.launched:
            super()._check_crash(before)


# ------------------------------------------------------------- without firmware


class BuiltinMultirotor(Vehicle):
    """The simulator's pilot modes: angle (climb-rate throttle), acro, velocity."""

    controller = "builtin"
    dt = 0.002

    def __init__(self, airframe: str, *, wind_mps=(0.0, 0.0, 0.0)) -> None:
        from aerial_kit.controllers.cascade import CascadeGains
        from aerial_kit.controllers.multirotor_manual import ManualLimits, MultirotorPilot
        from sim_py.backends.mujoco_multirotor_backend import MujocoMultirotorBackend

        super().__init__()
        self.airframe = airframe
        self.backend = MujocoMultirotorBackend()
        self.backend.reset(
            SimState(position=np.array([0.0, 0.0, 0.4]), velocity=np.zeros(3), t=0.0,
                     attitude_quat=np.array([1.0, 0.0, 0.0, 0.0]), body_rates=np.zeros(3)), {},
            {"simulation": {"mujoco_multirotor": {
                "airframe": airframe, "wind_mps": list(wind_mps), "start_motors": "idle"}}})
        spec = self.backend.spec
        self.spec = spec
        self.onboard_camera = spec.camera["name"]
        self.chase_distance_m = max(1.6, 6.0 * (spec.arm_radius_m() + spec.prop_radius_m) * 2.0)
        self.controller_pilot = MultirotorPilot(
            CascadeGains(**self.backend.controller_defaults("cascade")), ManualLimits.from_spec(spec))
        self._motors_off()
        for _ in range(int(1.0 / self.dt)):     # settle on the gear
            self._step(self.dt)

    @property
    def armed(self) -> bool:
        return self.gate.armed

    @property
    def status(self) -> str:
        return "failsafe" if self.gate.failsafe else "armed" if self.gate.armed else "disarmed"

    @property
    def mode_label(self) -> str:
        return "velocity" if self.pilot.mode == "mid" else self.pilot.mode

    def apply(self, pilot: PilotInput) -> None:
        was_armed = self.gate.armed
        self.pilot = pilot
        self.gate.update(link=pilot.link, switch=pilot.arm, throttle=pilot.throttle)
        if self.gate.armed and not was_armed:
            self.controller_pilot.reset_yaw(None)

    def _motors_off(self) -> None:
        self._off = ControlTarget(accel_cmd=np.zeros(3),
                                  metadata={"rotor_thrust_n": np.zeros(self.spec.n_rotors)})

    def _step(self, seconds: float) -> None:
        from aerial_kit.controllers.multirotor_manual import StickInput

        for _ in range(max(1, int(round(seconds / self.dt)))):
            pilot, target = self.pilot, self._off
            # Idle on the ground until the throttle is raised.
            if self.gate.armed and not (pilot.throttle < THROTTLE_LOW and self.backend.on_ground()):
                sticks = StickInput(pilot.roll, pilot.pitch, pilot.yaw, pilot.throttle)
                wrench = self.controller_pilot.stick_wrench(
                    self.backend.state(), self.mode_label, sticks, self.dt)
                target = ControlTarget(accel_cmd=np.zeros(3), wrench=wrench)
            self.backend.step(target, self.dt)


class DirectWing(Vehicle):
    """Motors and elevons from the sticks, on top of the trim for level cruise."""

    controller = "direct"
    is_wing = True
    dt = 0.002
    chase_distance_m = 4.5
    #: Differential thrust at full yaw stick (twin only), fraction of the throttle.
    YAW_THRUST = 0.3

    def __init__(self, airframe: str, *, wind_mps=(0.0, 0.0, 0.0), elevon_throw_deg: float = 12.0) -> None:
        from aerial_kit.dynamics.fixed_wing import level_attitude_quat

        super().__init__()
        self.airframe = airframe
        speed = LAUNCH_SPEED_MPS[airframe]
        state = SimState(position=np.array([0.0, 0.0, LAUNCH_HEIGHT_M]),
                         velocity=np.array([speed, 0.0, 0.0]), t=0.0,
                         attitude_quat=level_attitude_quat(0.0), body_rates=np.zeros(3))
        wind = [float(w) for w in wind_mps]
        if airframe == "single_wing":
            from aerial_kit.airframes.single_wing import load_single_wing_spec
            from sim_py.backends.mujoco_single_wing_backend import MujocoSingleWingBackend

            spec = load_single_wing_spec()
            self.backend = MujocoSingleWingBackend()
            self.backend.reset(state, {}, {"simulation": {"singlewing": {"wind_mps": wind}, "mujoco": {}}})
            self.n_motors = 1
        else:
            from aerial_kit.airframes.twin_wing import load_twin_wing_spec
            from sim_py.backends.mujoco_fixedwing_backend import MujocoFixedWingBackend

            spec = load_twin_wing_spec()
            self.backend = MujocoFixedWingBackend()
            self.backend.reset(state, {}, {"simulation": {
                "fixedwing": {"wind_mps": wind, **spec.fixed_wing_param_overrides(),
                              "max_thrust_n": float(spec.propulsion["max_thrust_n"])},
                "mujoco": {}}})
            self.n_motors = 2
        self.max_thrust_n = float(spec.propulsion["max_thrust_n"])
        self.travel_rad = float(spec.max_elevon_rad)
        self.throw_rad = min(self.travel_rad, math.radians(float(elevon_throw_deg)))
        self.trim_rad = np.asarray(self.backend._aero.compute_trim(speed), dtype=float)[-2:]
        self.launched = False

    @property
    def armed(self) -> bool:
        return self.gate.armed

    @property
    def status(self) -> str:
        return "failsafe" if self.gate.failsafe else "armed" if self.gate.armed else "disarmed"

    @property
    def mode_label(self) -> str:
        return "direct surfaces"

    @property
    def waiting_for_launch(self) -> bool:
        return not self.launched

    def actuators(self) -> np.ndarray:
        """``[thrust..., elevon_left, elevon_right]`` in N and rad (trailing edge up +)."""
        pilot = self.pilot
        roll, pitch, yaw = (pilot.roll, pilot.pitch, pilot.yaw) if pilot.link else (0.0, 0.0, 0.0)
        throttle = pilot.throttle if self.gate.armed else 0.0
        if self.n_motors == 2:
            bias = self.YAW_THRUST * yaw
            thrusts = [throttle * (1.0 + bias), throttle * (1.0 - bias)]
        else:
            thrusts = [throttle]
        # Stick forward (pitch +) is nose down: both trailing edges down.
        elevons = self.trim_rad + self.throw_rad * np.array([-pitch - roll, -pitch + roll])
        return np.concatenate([self.max_thrust_n * np.clip(thrusts, 0.0, 1.0),
                               np.clip(elevons, -self.travel_rad, self.travel_rad)])

    def apply(self, pilot: PilotInput) -> None:
        self.pilot = pilot
        self.gate.update(link=pilot.link, switch=pilot.arm, throttle=pilot.throttle)
        if not self.launched and self.gate.armed and pilot.throttle > LAUNCH_THROTTLE:
            self.launched = True

    def _step(self, seconds: float) -> None:
        if not self.launched:
            return
        for _ in range(max(1, int(round(seconds / self.dt)))):
            self.backend.step(ControlTarget(accel_cmd=np.zeros(3),
                                            metadata={"actuator_cmd": self.actuators()}), self.dt)

    def _check_crash(self, before: SimState) -> None:
        if self.launched:
            super()._check_crash(before)
