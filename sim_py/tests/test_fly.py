"""``ak fly`` without a window: a simulated radio flies the real aircraft models.

The firmware cases run the unmodified flight controller, so the arming rule and
the lost-link behaviour asserted here are the firmware's own.
"""

from __future__ import annotations

import math
import shutil

import numpy as np
import pytest

from aerial_kit.joystick import RadioLink, default_profile
from aerial_kit.joystick.simulated import SimulatedJoystick
from sim_py.fly.inputs import JoystickInput, KeyboardInput
from sim_py.fly.session import FlySession

try:
    import mujoco  # noqa: F401

    HAVE_MUJOCO = True
except ImportError:
    HAVE_MUJOCO = False
HAVE_CC = bool(shutil.which("cc") or shutil.which("gcc"))

pytestmark = pytest.mark.skipif(not HAVE_MUJOCO, reason="needs mujoco")
firmware = pytest.mark.skipif(not HAVE_CC, reason="needs a C compiler")


class Clock:
    """Time passes only when a test says so, so a slow machine changes nothing."""

    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


class Flight:
    def __init__(self, airframe: str = "fpv_quad_5in", controller: str = "auto", **switches) -> None:
        from sim_py.fly.vehicles import make_vehicle

        self.clock = Clock()
        self.radios = [SimulatedJoystick()]
        self.radio = self.radios[0]
        self.stick(throttle=0.0, arm=False, mode="angle")
        for name, value in switches.items():
            self.stick(**{name: value})
        self.plugged: list = []
        link = RadioLink(self.radio, default_profile(self.radio.info),
                         lambda: self.plugged.pop(0) if self.plugged else None)
        self.session = FlySession(lambda: make_vehicle(airframe, controller),
                                  JoystickInput(link), clock=self.clock)
        self.run(0.3)

    def stick(self, *, roll=None, pitch=None, yaw=None, throttle=None, arm=None, mode=None) -> None:
        for channel, value in ((1, roll), (2, pitch), (4, yaw)):
            if value is not None:
                self.radio.channel(channel, value)
        if throttle is not None:
            self.radio.channel(3, 2.0 * throttle - 1.0)
        if arm is not None:
            self.radio.channel(5, 1.0 if arm else -1.0)
        if mode is not None:
            self.radio.channel(6, {"angle": 1.0, "acro": -1.0, "mid": 0.0}[mode])

    def run(self, seconds: float) -> None:
        for _ in range(int(round(seconds / 0.02))):
            self.clock.now += 0.02
            self.session.advance()

    def arm(self) -> None:
        self.stick(throttle=0.0, arm=False)
        self.run(0.2)
        self.stick(arm=True)
        self.run(0.8)

    def replug(self, **switches) -> None:
        self.radio = SimulatedJoystick()
        self.stick(throttle=0.0, arm=False, mode="angle")
        for name, value in switches.items():
            self.stick(**{name: value})
        self.plugged.append(self.radio)
        self.run(1.2)

    @property
    def vehicle(self):
        return self.session.vehicle

    @property
    def height(self) -> float:
        return float(self.vehicle.state().position[2])

    def banner(self) -> str:
        from sim_py.fly.hud import build_hud

        banner = build_hud(self.session).banner
        return banner[0] if banner else ""

    def tilt_deg(self) -> tuple[float, float]:
        """(bank right, nose up) of the aircraft, degrees."""
        from aerial_kit.dynamics.rotations import quat_to_rotmat

        r = quat_to_rotmat(self.vehicle.state().attitude_quat)
        flip = 1.0 if self.vehicle.is_wing else -1.0       # FRD wings, FLU multirotors
        nose_up = math.degrees(math.asin(np.clip(r[2, 0], -1.0, 1.0)))
        bank = math.degrees(math.asin(np.clip(-flip * r[2, 1], -1.0, 1.0)))
        return bank, nose_up


# ---------------------------------------------------------- quad on firmware


@firmware
def test_quad_starts_disarmed_and_will_not_arm_from_a_switch_left_on() -> None:
    f = Flight(arm=True)
    f.run(1.5)
    assert f.vehicle.controller == "firmware" and f.vehicle.status == "disarmed"
    assert "OFF first" in f.banner()
    f.stick(throttle=0.5, arm=False)
    f.run(0.2)
    f.stick(arm=True)
    f.run(1.0)
    assert f.vehicle.status == "disarmed" and "throttle not low" in f.banner()
    assert float(f.vehicle.sil.motors.sum()) == 0.0
    f.arm()
    assert f.vehicle.status == "armed"


@firmware
def test_quad_flies_and_unplugging_runs_the_firmware_failsafe() -> None:
    f = Flight()
    f.arm()
    f.stick(throttle=0.42, pitch=0.2)
    f.run(1.0)
    assert f.height > 1.0 and f.vehicle.status == "armed"
    assert float(f.vehicle.state().position[0]) > 0.2 and f.tilt_deg()[1] < -2.0   # forward, nose down
    f.radio.unplug()
    f.run(0.1)
    sil = f.vehicle.sil
    assert f.vehicle.status == "failsafe"
    assert not sil.rc_alive and sil.sticks["throttle"] == 0.0 and sil.sticks["pitch"] == 0.0
    assert float(sil.motors.sum()) == 0.0
    assert "NO RADIO LINK" in f.banner()

    f.replug(arm=True)                        # the radio returns with the switch still on
    assert f.vehicle.status == "failsafe" and float(f.vehicle.sil.motors.sum()) == 0.0
    f.stick(arm=False, throttle=0.0)
    f.run(0.2)
    assert f.vehicle.status == "disarmed"


@firmware
def test_quad_radio_that_stops_sending_is_also_a_failsafe() -> None:
    f = Flight()
    f.arm()
    f.stick(throttle=0.42)
    f.run(0.5)
    f.radio.freeze()
    f.run(0.1)
    assert f.vehicle.status == "failsafe" and float(f.vehicle.sil.motors.sum()) == 0.0


@firmware
def test_a_radio_that_reappears_switched_on_does_not_arm_a_disarmed_quad() -> None:
    f = Flight()
    f.arm()
    f.stick(arm=False)
    f.run(0.3)
    f.radio.unplug()
    f.run(0.2)
    f.replug(arm=True)
    f.run(1.0)
    assert f.vehicle.status == "disarmed" and "OFF first" in f.banner()


@firmware
def test_crash_is_detected_and_reset_gives_a_fresh_disarmed_quad() -> None:
    f = Flight()
    f.arm()
    f.stick(throttle=0.6)
    f.run(1.0)
    f.stick(arm=False, throttle=0.0)         # cut the motors high up
    f.run(4.0)
    assert f.vehicle.crashed and "CRASHED" in f.banner()
    frozen = f.height
    f.run(0.2)
    assert f.height == frozen
    f.stick(arm=True)                         # still on when R is pressed
    f.session.reset_requested = True
    f.run(1.0)
    assert f.session.resets == 1 and not f.vehicle.crashed
    assert f.vehicle.status == "disarmed" and f.height < 0.3
    f.arm()
    assert f.vehicle.status == "armed"


@firmware
def test_reset_from_a_radio_button_fires_once() -> None:
    from dataclasses import replace

    from aerial_kit.joystick.profile import Switch

    f = Flight()
    f.session.source.link.profile = replace(f.session.source.link.profile,
                                            reset=Switch("button:304", 0, 1))
    f.radio.set("button:304", 1)
    f.run(0.5)
    assert f.session.resets == 1


# ----------------------------------------------------------------------- wings


@firmware
@pytest.mark.parametrize("airframe", ["twin_wing", "single_wing"])
def test_wing_on_firmware_is_thrown_after_arming_and_circles_down_on_link_loss(airframe) -> None:
    f = Flight(airframe)
    f.stick(throttle=0.6)
    f.run(0.3)
    assert f.vehicle.waiting_for_launch and f.height == 30.0     # disarmed: stays in the hand
    f.arm()
    assert f.vehicle.status == "armed" and f.vehicle.waiting_for_launch
    f.stick(throttle=0.6)
    f.run(1.5)
    assert not f.vehicle.waiting_for_launch and f.height > 15.0
    f.radio.unplug()
    f.run(3.0)
    assert f.vehicle.status == "circling down"
    assert float(f.vehicle.sil.motors.sum()) > 0.05                # a wing keeps flying
    assert abs(f.tilt_deg()[0]) > 10.0


@firmware
def test_wing_firmware_stick_directions() -> None:
    f = Flight("twin_wing")
    f.arm()
    f.stick(throttle=0.6)
    f.run(1.0)
    f.stick(roll=0.5)
    f.run(0.8)
    assert f.tilt_deg()[0] > 8.0


@pytest.mark.parametrize("airframe", ["twin_wing", "single_wing"])
def test_wing_direct_sticks_move_the_surfaces_the_right_way(airframe) -> None:
    f = Flight(airframe, "direct")
    f.arm()
    f.stick(throttle=0.6)
    f.run(0.3)
    trim = f.vehicle.actuators()[-2:]
    f.stick(roll=1.0)
    f.run(0.04)
    left, right = f.vehicle.actuators()[-2:] - trim
    assert right > 0.1 and left < -0.1                      # trailing edges: right up, left down
    f.stick(roll=0.0, pitch=1.0)
    f.run(0.04)
    assert np.all(f.vehicle.actuators()[-2:] - trim < -0.1)  # stick forward: both down
    f.stick(pitch=0.0, roll=0.3)
    f.run(0.3)
    assert f.tilt_deg()[0] > 5.0

    f.radio.unplug()
    f.run(0.2)
    command = f.vehicle.actuators()
    assert f.vehicle.status == "failsafe" and float(command[:-2].sum()) == 0.0
    np.testing.assert_allclose(command[-2:], trim)


# ------------------------------------------------------------ built-in control


def test_builtin_multirotor_follows_the_same_arming_and_link_rules() -> None:
    f = Flight("research_hex", arm=True)
    assert f.vehicle.controller == "builtin" and not f.vehicle.armed
    f.arm()
    assert f.vehicle.armed
    f.stick(throttle=0.8)
    f.run(1.5)
    assert f.height > 1.0
    f.radio.unplug()
    f.run(0.3)
    assert f.vehicle.status == "failsafe"
    np.testing.assert_array_equal(f.vehicle.backend.last_command, 0.0)


@pytest.mark.parametrize("airframe, controller", [
    ("research_hex", "firmware"), ("twin_wing", "builtin"), ("fpv_quad_5in", "direct")])
def test_impossible_combinations_are_refused(airframe, controller) -> None:
    from sim_py.fly.vehicles import make_vehicle

    with pytest.raises(ValueError):
        make_vehicle(airframe, controller)


# -------------------------------------------------------- keyboard and session


@firmware
def test_keyboard_arms_and_takes_off() -> None:
    from sim_py.fly.vehicles import make_vehicle

    clock, keys = Clock(), KeyboardInput()

    def build():
        vehicle = make_vehicle("fpv_quad_5in")
        vehicle.use_thrust_throttle()
        return vehicle

    session = FlySession(build, keys, clock=clock)

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            clock.now += 0.02
            session.advance()

    run(0.3)
    keys.toggle_arm()
    run(1.0)
    assert session.vehicle.status == "armed"
    keys.keyboard.press("space")
    run(1.6)                                    # to about 70 %: a little over hover
    keys.keyboard.release("space")
    run(1.0)
    assert session.vehicle.state().position[2] > 1.0
    assert keys.throttle == pytest.approx(0.72, abs=0.03)          # stays where it was left
    session.reset()
    assert keys.arm is False and keys.throttle == 0.0


class StillVehicle:
    """A vehicle that costs a chosen amount of clock time to simulate."""

    dt = 0.001
    crashed = ""
    status = "disarmed"

    def __init__(self, clock: Clock, cost: float) -> None:
        self.clock, self.cost, self.simulated = clock, cost, 0.0

    def apply(self, pilot) -> None:
        self.pilot = pilot

    def advance(self, seconds: float) -> None:
        self.simulated += seconds
        self.clock.now += self.cost * seconds

    def close(self) -> None:
        pass


@pytest.mark.parametrize("cost, factor", [(0.3, 1.0), (2.0, 0.5)])
def test_session_keeps_real_time_or_says_it_cannot(cost, factor) -> None:
    clock = Clock()
    radio = SimulatedJoystick()
    source = JoystickInput(RadioLink(radio, default_profile(radio.info)))
    session = FlySession(lambda: StillVehicle(clock, cost), source, clock=clock)
    for i in range(400):
        radio.channel(1, (i % 10) / 10.0, at=clock.now)
        session.advance()
        clock.now += 0.004
    assert session.realtime_factor == pytest.approx(factor, abs=0.08)
    assert (session.dropped_s > 0.5) is (cost > 1.0)
    assert max(session.input_delays) < 0.02       # the newest sticks reach the next slice


def test_pause_stops_time_but_not_the_radio() -> None:
    f = Flight("research_hex")
    f.session.paused = True
    before = f.session.sim_time_s
    f.stick(arm=True)
    f.run(0.5)
    assert f.session.sim_time_s == before and f.vehicle.pilot.arm


# ---------------------------------------------------------------- screen, CLI


@firmware
def test_the_picture_renders_off_screen() -> None:
    f = Flight()
    from sim_py.fly.hud import build_hud
    from sim_py.fly.viewer import render_rgb

    try:
        image = render_rgb(f.vehicle, build_hud(f.session), 640, 360)
    except Exception as exc:  # no OpenGL here (a headless machine without EGL or OSMesa)
        pytest.skip(f"cannot render: {exc}")
    assert image.shape == (360, 640, 3)
    assert image.std() > 20.0                                  # not blank
    top_left, sky = image[4:150, 4:150].mean(), image[4:60, 560:636].mean()
    assert top_left < sky - 30                                 # the data box darkens the sky


@firmware
def test_headless_command_runs_and_reports(capsys) -> None:
    from aerial_kit.cli import main

    assert main(["fly", "--keyboard", "--headless", "--seconds", "0.5"]) == 0
    out = capsys.readouterr().out
    assert "Disarmed" in out and "real time" in out


def test_a_named_joystick_that_is_not_there_is_an_error(capsys, monkeypatch) -> None:
    from aerial_kit.cli import main

    monkeypatch.setattr("aerial_kit.joystick.cli.find_joysticks", lambda: [])
    assert main(["fly", "--joystick", "/dev/input/event999", "--headless", "--seconds", "1"]) == 1
    assert "no joystick matching" in capsys.readouterr().err


def test_no_joystick_falls_back_to_the_keyboard(monkeypatch) -> None:
    from aerial_kit.sim.fly import build_parser, open_source
    from sim_py.teleop.input_state import KeyboardState

    monkeypatch.setattr("aerial_kit.joystick.cli.find_joysticks", lambda: [])
    said: list[str] = []
    for argv in ([], ["--joystick"]):
        source = open_source(build_parser().parse_args(argv), KeyboardState(), said.append)
        assert source.name == "keyboard"
    assert all("no joystick" in line for line in said)
