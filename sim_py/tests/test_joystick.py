"""The joystick input layer, with no hardware, viewer or simulator.

The Linux reader is fed the bytes the kernel would send, through a stand-in for
the few ioctls it makes, so its parsing runs as it does against a real radio.
"""

from __future__ import annotations

import errno
import json
from pathlib import Path

import pytest

from aerial_kit.joystick import ArmGate, LinkState, Profile, RadioLink, default_profile
from aerial_kit.joystick import cli as joystick_cli
from aerial_kit.joystick import evdev
from aerial_kit.joystick.calibration import STEPS, CalibrationError, Calibrator
from aerial_kit.joystick.device import AxisRange, DeviceInfo
from aerial_kit.joystick.profile import Axis, Switch, deadband_expo, load_profile, profile_path, save_profile
from aerial_kit.joystick.simulated import SimulatedJoystick, edgetx_channel, edgetx_info


@pytest.fixture(autouse=True)
def config_dir(tmp_path, monkeypatch) -> Path:
    monkeypatch.setenv("AERIAL_KIT_CONFIG_DIR", str(tmp_path / "config"))
    return tmp_path / "config"


def radio(**channels: float) -> SimulatedJoystick:
    """A simulated EdgeTX radio: sticks centred, throttle down, switches off."""
    device = SimulatedJoystick()
    for number in (3, 5, 6):
        device.channel(number, -1.0)
    for name, value in channels.items():
        device.channel(int(name.removeprefix("ch")), value)
    return device


# ------------------------------------------------------------------- mapping


def test_edgetx_default_is_aetr_with_arm_on_ch5_and_mode_on_ch6() -> None:
    device = radio(ch1=0.5, ch2=1.0, ch3=0.0, ch4=-1.0, ch5=1.0, ch6=1.0)
    frame = RadioLink(device, default_profile(device.info)).read(0.0)
    assert frame.link
    assert frame.roll == pytest.approx(0.5, abs=0.01)
    assert frame.pitch == pytest.approx(1.0)
    assert frame.throttle == pytest.approx(0.5, abs=0.01)
    assert frame.yaw == pytest.approx(-1.0)
    assert frame.arm and frame.mode == "angle"


def test_throttle_runs_from_zero_to_one_and_does_not_centre() -> None:
    device = radio()
    link = RadioLink(device, default_profile(device.info))
    for channel, throttle in ((-1.0, 0.0), (-0.5, 0.25), (0.0, 0.5), (1.0, 1.0)):
        device.channel(3, channel)
        assert link.read(0.0).throttle == pytest.approx(throttle, abs=0.01)


@pytest.mark.parametrize("position, mode", [(-1.0, "acro"), (0.0, "mid"), (1.0, "angle")])
def test_mode_switch_positions(position, mode) -> None:
    device = radio(ch6=position)
    assert RadioLink(device, default_profile(device.info)).read(0.0).mode == mode


def test_arm_switch_needs_to_be_well_past_the_middle() -> None:
    device = radio(ch5=0.0)          # an unassigned channel sits at 0 %
    link = RadioLink(device, default_profile(device.info))
    assert not link.read(0.0).arm
    device.channel(5, 0.5)
    assert link.read(0.0).arm


def test_no_default_for_an_unknown_device() -> None:
    info = DeviceInfo("x", "Some Gamepad", 1, 2, {0: AxisRange(0, 255), 1: AxisRange(0, 255)}, ())
    assert default_profile(info) is None


def test_reversed_axis_is_low_above_high() -> None:
    axis = Axis(code=0, low=2047, center=1024, high=0)
    assert axis.stick(0) == pytest.approx(1.0)
    assert axis.stick(2047) == pytest.approx(-1.0)
    assert axis.stick(1024) == 0.0
    assert Axis(2, low=1800, center=1000, high=200).throttle(200) == 1.0


def test_off_centre_stick_uses_each_side_of_its_travel() -> None:
    axis = Axis(code=0, low=100, center=1200, high=2000)
    assert axis.stick(1600) == pytest.approx(0.5)
    assert axis.stick(650) == pytest.approx(-0.5)


def test_deadband_and_expo() -> None:
    assert deadband_expo(0.04, 0.05, 0.0) == 0.0
    assert deadband_expo(1.0, 0.05, 0.6) == pytest.approx(1.0)
    assert deadband_expo(-1.0, 0.05, 0.6) == pytest.approx(-1.0)
    assert deadband_expo(0.5, 0.0, 1.0) == pytest.approx(0.125)
    assert deadband_expo(0.0500001, 0.05, 0.0) == pytest.approx(0.0, abs=1e-5)   # no step at the edge


def test_profile_round_trip_and_damage(config_dir) -> None:
    info = edgetx_info()
    profile = default_profile(info).with_shaping(deadband=0.03, expo=0.4)
    path = save_profile(profile, info)
    assert path == profile_path(info) and path.is_relative_to(config_dir)
    assert "1209-4f54" in path.name
    assert load_profile(info) == profile
    data = json.loads(path.read_text())
    del data["arm"]
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="calibrate"):
        load_profile(info)
    path.write_text("{ not json")
    with pytest.raises(ValueError, match="calibrate"):
        load_profile(info)


# ---------------------------------------------------------------- the link


def test_unplugging_is_a_lost_link_with_no_held_sticks_and_it_reconnects() -> None:
    device = radio(ch1=1.0, ch3=0.6, ch5=1.0)
    replacement = radio()
    available: list = [None, replacement]
    link = RadioLink(device, default_profile(device.info), lambda: available.pop(0))
    assert link.read(0.0).roll == pytest.approx(1.0)
    device.unplug()
    lost = link.read(0.1)
    assert not lost.link and device.closed
    assert (lost.roll, lost.pitch, lost.yaw, lost.throttle, lost.arm) == (0.0, 0.0, 0.0, 0.0, False)
    assert not link.read(0.2).link                  # too soon to look again
    assert not link.read(0.7).link                  # looked, not there yet
    assert link.read(1.3).link                      # back


def test_a_radio_that_stops_sending_is_a_lost_link() -> None:
    device = radio(ch3=0.6)
    link = RadioLink(device, default_profile(device.info))
    assert link.read(0.0).link
    device.freeze()
    frame = link.read(0.1)
    assert not frame.link and frame.throttle == 0.0 and "stopped" in frame.note


def test_a_profile_for_controls_the_device_lacks_is_refused() -> None:
    info = DeviceInfo("x", "Small", 0x1209, 0x4F54, {0: AxisRange(0, 2047)}, ())
    with pytest.raises(ValueError, match="calibrate"):
        RadioLink(SimulatedJoystick(info), default_profile(edgetx_info()))


# ------------------------------------------------------------------ arming


def test_arm_gate_needs_switch_seen_off_then_throttle_low() -> None:
    gate = ArmGate()
    assert not gate.update(link=True, switch=True, throttle=0.0)       # on at start
    assert "OFF" in gate.reason
    assert not gate.update(link=True, switch=False, throttle=0.5)
    assert not gate.update(link=True, switch=True, throttle=0.5)       # throttle up
    assert gate.reason == "throttle not low"
    assert gate.update(link=True, switch=True, throttle=0.02)
    assert gate.update(link=True, switch=True, throttle=0.9)           # armed stays armed
    assert not gate.update(link=True, switch=False, throttle=0.9)


def test_arm_gate_after_a_lost_link() -> None:
    gate = ArmGate()
    gate.update(link=True, switch=False, throttle=0.0)
    assert gate.update(link=True, switch=True, throttle=0.0)
    assert not gate.update(link=False, switch=False, throttle=0.0)
    assert gate.failsafe
    assert not gate.update(link=True, switch=True, throttle=0.0)       # back with the switch on
    assert not gate.update(link=True, switch=False, throttle=0.6)      # throttle must come down too
    assert gate.failsafe
    assert not gate.update(link=True, switch=False, throttle=0.0)
    assert not gate.failsafe
    assert gate.update(link=True, switch=True, throttle=0.0)


# ------------------------------------------------------------- calibration


def calibrate(device: SimulatedJoystick, moves: dict) -> Calibrator:
    """Run every step; ``moves[key]`` is the list of values the control goes through."""
    calibrator = Calibrator(device.info)
    for step in STEPS:
        if step.key != "rest" and step.key not in moves:
            calibrator.feed(device.values())
            calibrator.skip()
            continue
        for control, value in moves.get(step.key, []):
            device.set(control, value)
            calibrator.feed(device.values())
        calibrator.feed(device.values())
        calibrator.confirm()
    return calibrator


def sweep(control: str, *values: int) -> list:
    return [(control, v) for v in values]


def test_calibration_finds_any_channel_order_and_direction() -> None:
    # TAER with a reversed elevator, arm on a button (CH9), mode on CH7.
    arm = edgetx_channel(9)
    device = SimulatedJoystick(initial={"axis:0": 0, "axis:6": 0})
    calibrator = calibrate(device, {
        "throttle": sweep("axis:0", 900, 2047, 1000, 0),
        "roll": sweep("axis:1", 1600, 2047, 1024, 0, 1024) + sweep("axis:2", 1100, 1024),
        "pitch": sweep("axis:2", 400, 0, 1024, 2047, 1024),        # forward reads low
        "yaw": sweep("axis:3", 1500, 2047, 0, 1024),
        "arm": sweep(arm, 1, 0),
        "mode": sweep("axis:6", 2047),
    })
    profile = calibrator.profile()
    assert profile.throttle.code == 0 and profile.roll.code == 1
    assert profile.pitch == Axis(2, low=2047, center=1024, high=0)
    assert profile.arm == Switch(arm, 0, 1)
    assert profile.mode == Switch("axis:6", 0, 2047)
    assert profile.reset is None
    device.set("axis:2", 0)
    device.set(arm, 1)
    frame = RadioLink(device, profile).read(0.0)
    assert frame.pitch == pytest.approx(1.0) and frame.arm and frame.mode == "angle"


def test_calibration_refuses_what_it_cannot_use() -> None:
    device = SimulatedJoystick(initial={"axis:2": 0})
    calibrator = Calibrator(device.info)
    calibrator.feed(device.values())
    calibrator.confirm()
    with pytest.raises(CalibrationError, match="no movement"):
        calibrator.confirm()
    with pytest.raises(CalibrationError, match="cannot be skipped"):
        calibrator.skip()
    device.set(edgetx_channel(9), 1)
    calibrator.feed(device.values())
    with pytest.raises(CalibrationError, match="must be an axis"):
        calibrator.confirm()
    device.set(edgetx_channel(9), 0)
    for value in (900, 0):                                    # only part of the travel
        device.set("axis:2", value)
        calibrator.feed(device.values())
    with pytest.raises(CalibrationError, match="whole travel"):
        calibrator.confirm()
    for value in (2047, 0):
        device.set("axis:2", value)
        calibrator.feed(device.values())
    calibrator.confirm()                                      # throttle
    for value in (2047, 0):                                   # the throttle again, for roll
        device.set("axis:2", value)
        calibrator.feed(device.values())
    with pytest.raises(CalibrationError, match="already used for throttle"):
        calibrator.confirm()
    for value in (2047, 1024):                                # one direction only
        device.set("axis:0", value)
        calibrator.feed(device.values())
    with pytest.raises(CalibrationError, match="both directions"):
        calibrator.confirm()
    with pytest.raises(CalibrationError, match="not finished"):
        calibrator.profile()


# ------------------------------------------------------------ evdev reader


def event(kind: int, code: int, value: int, seconds: float = 5.0) -> bytes:
    return evdev.EVENT.pack(int(seconds), int(seconds % 1 * 1e6), kind, code, value)


REPORT = event(evdev.EV_SYN, evdev.SYN_REPORT, 0)


class FakeKernel:
    """The ioctls and reads of one event node."""

    def __init__(self) -> None:
        self.values = {0: 0, 1: 0, 2: 0}
        self.down: set[int] = set()
        self.pending: list[bytes] = []
        self.gone = False
        self.closed = False

    def send(self, *events: bytes) -> None:
        self.pending.append(b"".join(events))

    def read(self) -> bytes:
        if self.gone:
            raise OSError(errno.ENODEV, "No such device")
        return self.pending.pop(0) if self.pending else b""

    def name(self) -> str:
        return "EdgeTX Fake Joystick"

    def ids(self):
        return evdev.BUS_USB, 0x1209, 0x4F54

    def abs_codes(self):
        return list(self.values)

    def key_codes(self):
        return [0x130, 0x131]

    def absinfo(self, code):
        return self.values[code], 0, 2047

    def keys_down(self):
        return set(self.down)

    def close(self) -> None:
        self.closed = True


def test_values_are_not_trusted_until_a_report_has_arrived() -> None:
    kernel = FakeKernel()
    device = evdev.EvdevJoystick(kernel, "fake")
    assert device.poll(0.0) is LinkState.WAITING          # zeros would read "throttle down"
    kernel.send(event(evdev.EV_ABS, 0, 1024), event(evdev.EV_KEY, 0x131, 1), REPORT)
    assert device.poll(0.1) is LinkState.OK
    assert device.axes[0] == 1024 and device.buttons[0x131] is True
    assert device.last_event_time == pytest.approx(5.0)


def test_a_split_read_is_reassembled() -> None:
    kernel = FakeKernel()
    device = evdev.EvdevJoystick(kernel, "fake")
    data = event(evdev.EV_ABS, 1, 77) + REPORT
    kernel.pending = [data[:10], data[10:]]
    assert device.poll(0.0) is LinkState.OK and device.axes[1] == 77


def test_lost_events_are_recovered_from_the_device_state() -> None:
    kernel = FakeKernel()
    device = evdev.EvdevJoystick(kernel, "fake")
    kernel.values = {0: 10, 1: 20, 2: 30}
    kernel.down = {0x130}
    kernel.send(event(evdev.EV_SYN, evdev.SYN_DROPPED, 0), event(evdev.EV_ABS, 0, 999), REPORT)
    device.poll(0.0)
    assert device.axes == {0: 10, 1: 20, 2: 30} and device.buttons == {0x130: True, 0x131: False}


def test_a_removed_device_is_gone() -> None:
    kernel = FakeKernel()
    device = evdev.EvdevJoystick(kernel, "fake")
    kernel.gone = True
    assert device.poll(0.0) is LinkState.GONE
    assert device.poll(0.1) is LinkState.GONE
    device.close()
    assert kernel.closed


class Counter:
    def __init__(self) -> None:
        self.value = 500

    def __call__(self) -> int:
        return self.value


def run(heartbeat, counter, start: float, seconds: float, per_tick: int, had_events: bool = False) -> list:
    out = []
    for i in range(int(round(seconds / 0.01))):
        counter.value += per_tick
        out.append(heartbeat.update(start + i * 0.01, had_events))
    return out


def test_heartbeat_notices_a_radio_that_stops_reporting() -> None:
    counter = Counter()
    heartbeat = evdev.UsbHeartbeat(counter)
    assert not any(run(heartbeat, counter, 0.0, 0.5, 5))
    assert heartbeat.continuous
    stopped = run(heartbeat, counter, 0.5, 0.5, 0)
    assert not stopped[10] and stopped[-1]
    counter.value += 5
    assert heartbeat.update(1.02, False) is False         # reports again


def test_heartbeat_leaves_devices_that_only_report_changes_alone() -> None:
    counter = Counter()
    heartbeat = evdev.UsbHeartbeat(counter)
    run(heartbeat, counter, 0.0, 1.0, 5, had_events=True)     # being moved
    assert not any(run(heartbeat, counter, 1.0, 2.0, 0))      # then left alone
    assert not heartbeat.continuous


def test_heartbeat_knows_an_edgetx_radio_reports_even_while_moved() -> None:
    counter = Counter()
    heartbeat = evdev.UsbHeartbeat(counter, known_continuous=True)
    run(heartbeat, counter, 0.0, 0.2, 5, had_events=True)
    assert heartbeat.continuous


def test_unchanged_reports_make_the_state_current_and_silence_stalls_it() -> None:
    kernel = FakeKernel()
    kernel.values = {0: 1024, 1: 1024, 2: 0}                  # cached from an earlier session
    counter = Counter()
    device = evdev.EvdevJoystick(kernel, "fake", evdev.UsbHeartbeat(counter, known_continuous=True))
    assert device.poll(0.0) is LinkState.WAITING
    kernel.values[2] = 1500
    counter.value += 50
    assert device.poll(0.05) is LinkState.OK
    assert device.axes[2] == 1500                             # read again once reports arrived
    assert device.poll(0.1) is LinkState.OK
    assert device.poll(0.5) is LinkState.STALLED


# --------------------------------------------------------------- discovery


def sysfs_device(root: Path, number: int, name: str, abs_bits: int, keys=(), properties: int = 0,
                 ids=(0x1209, 0x4F54)) -> None:
    device = root / f"event{number}" / "device"
    (device / "capabilities").mkdir(parents=True)
    (device / "id").mkdir()
    word = 8 * __import__("struct").calcsize("l")

    def bitmap(value: int) -> str:
        words = []
        while True:
            words.append(f"{value & ((1 << word) - 1):x}")
            value >>= word
            if not value:
                return " ".join(reversed(words))

    (device / "name").write_text(name + "\n")
    (device / "id" / "vendor").write_text(f"{ids[0]:04x}\n")
    (device / "id" / "product").write_text(f"{ids[1]:04x}\n")
    (device / "capabilities" / "abs").write_text(bitmap(abs_bits) + "\n")
    (device / "capabilities" / "key").write_text(bitmap(sum(1 << k for k in keys)) + "\n")
    (device / "properties").write_text(bitmap(properties) + "\n")


def test_only_joysticks_are_listed_and_transmitters_come_first(tmp_path) -> None:
    sysfs_device(tmp_path, 1, "Mouse", 0x3, keys=[0x110], ids=(1, 1))
    sysfs_device(tmp_path, 2, "Keyboard", 0, keys=[30, 31])
    sysfs_device(tmp_path, 3, "Touchpad", 0x3, keys=[0x14A, 0x145], ids=(2, 2))
    sysfs_device(tmp_path, 4, "Accelerometer", 0x3F, properties=1 << 6, ids=(3, 3))
    sysfs_device(tmp_path, 5, "Camera button", 0, keys=[212], ids=(0x5986, 0x06B0))
    sysfs_device(tmp_path, 6, "Gamepad", 0x3F, keys=[0x130, 0x131], ids=(0x045E, 0x028E))
    sysfs_device(tmp_path, 10, "EdgeTX Radio Joystick", 0xFF, keys=[0x130, 0x2C0])
    found = evdev.find_joysticks(tmp_path, tmp_path / "dev")
    assert [f.name for f in found] == ["EdgeTX Radio Joystick", "Gamepad"]
    assert found[0].is_edgetx and found[0].path.endswith("event10") and not found[0].readable


def test_usb_report_counter_is_the_usb_device_above_the_node(tmp_path) -> None:
    usb = tmp_path / "devices" / "usb1" / "1-2"
    node = usb / "1-2:1.0" / "0003:1209:4F54.0001" / "input" / "input9" / "event7"
    node.mkdir(parents=True)
    (usb / "urbnum").write_text("1234\n")
    classdir = tmp_path / "class"
    (classdir / "event7").mkdir(parents=True)
    (classdir / "event7" / "device").symlink_to(node.parent)
    read = evdev.usb_report_counter("/dev/input/event7", classdir)
    assert read is not None and read() == 1234
    assert evdev.usb_report_counter("/dev/input/event8", classdir) is None


# ---------------------------------------------------------------- commands


def test_list_and_monitor_commands(monkeypatch, capsys) -> None:
    monkeypatch.setattr(joystick_cli.sys, "platform", "linux")
    monkeypatch.setattr(joystick_cli, "find_joysticks", lambda: [])
    assert joystick_cli.main(["list"]) == 1
    assert "USB Joystick" in capsys.readouterr().out

    found = evdev.Found("/dev/input/event9", "EdgeTX Simulated Joystick", 0x1209, 0x4F54, True)
    device = radio(ch1=1.0, ch3=0.0)
    monkeypatch.setattr(joystick_cli, "find_joysticks", lambda: [found])
    monkeypatch.setattr(joystick_cli, "open_joystick", lambda _path: device)
    assert joystick_cli.main(["list"]) == 0
    assert "1209:4f54" in capsys.readouterr().out
    assert joystick_cli.main(["monitor", "--seconds", "0.01"]) == 0
    output = capsys.readouterr().out
    assert "UNCALIBRATED" in output and "roll +1.00" in output and "throttle  50%" in output


def test_calibrate_command_saves_a_profile(monkeypatch, capsys) -> None:
    monkeypatch.setattr(joystick_cli.sys, "platform", "linux")
    found = evdev.Found("/dev/input/event9", "EdgeTX Simulated Joystick", 0x1209, 0x4F54, True)
    device = SimulatedJoystick(initial={"axis:2": 0, "axis:4": 0, "axis:5": 0})
    monkeypatch.setattr(joystick_cli, "find_joysticks", lambda: [found])
    monkeypatch.setattr(joystick_cli, "open_joystick", lambda _path: device)
    script = [[], sweep("axis:2", 2047, 0), sweep("axis:0", 2047, 0, 1024), sweep("axis:1", 2047, 0, 1024),
              sweep("axis:3", 2047, 0, 1024), sweep("axis:4", 2047, 0), sweep("axis:5", 2047), None]

    def operate(joystick, calibrator):
        moves = script.pop(0)
        calibrator.feed(joystick.values())
        for control, value in moves or []:
            joystick.set(control, value)
            calibrator.feed(joystick.values())
        return "s" if moves is None else ""

    monkeypatch.setattr(joystick_cli, "_wait_for_enter", operate)
    assert joystick_cli.main(["calibrate", "--expo", "0.2"]) == 0
    assert "Saved" in capsys.readouterr().out
    saved = load_profile(device.info)
    assert saved is not None and saved.calibrated and saved.expo == 0.2
    assert saved.arm.control == "axis:4" and device.closed


def test_a_device_without_calibration_says_how_to_get_one() -> None:
    info = DeviceInfo("x", "Pad", 1, 2, {0: AxisRange(0, 255)}, ())
    with pytest.raises(LookupError, match="ak joystick calibrate"):
        joystick_cli.resolve_profile(SimulatedJoystick(info))


def test_profile_rejects_bad_shaping() -> None:
    with pytest.raises(ValueError):
        default_profile(edgetx_info()).with_shaping(expo=2.0)
    with pytest.raises(ValueError):
        Profile.from_dict({"version": 99})
