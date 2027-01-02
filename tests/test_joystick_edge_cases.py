from __future__ import annotations

from pathlib import Path

import pytest

from aerial_kit.joystick.arming import ArmGate
from aerial_kit.joystick.evdev import find_joysticks
from aerial_kit.joystick.link import RadioLink
from aerial_kit.joystick.profile import Profile, default_profile, load_profile, profile_path
from aerial_kit.joystick.simulated import SimulatedJoystick, edgetx_info


@pytest.mark.parametrize("bad_throttle", [float("nan"), float("inf"), float("-inf")])
def test_arm_gate_fails_closed_on_non_finite_throttle(bad_throttle: float) -> None:
    gate = ArmGate()
    assert gate.update(link=True, switch=False, throttle=0.0) is False
    assert gate.update(link=True, switch=True, throttle=bad_throttle) is False
    assert gate.armed is False
    assert "valid" in gate.reason


def test_load_profile_rejects_non_object_json(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("AERIAL_KIT_CONFIG_DIR", str(tmp_path))
    info = edgetx_info()
    path = profile_path(info)
    path.parent.mkdir(parents=True, exist_ok=True)
    for bad in ("[]", "null", '"oops"', "123"):
        path.write_text(bad, encoding="utf-8")
        with pytest.raises(ValueError, match="JSON object"):
            load_profile(info)
    with pytest.raises(ValueError, match="JSON object"):
        Profile.from_dict([])  # type: ignore[arg-type]


def test_find_joysticks_ignores_non_numeric_event_nodes(tmp_path: Path) -> None:
    sys_input = tmp_path / "sys"
    dev_input = tmp_path / "dev"
    sys_input.mkdir()
    dev_input.mkdir()
    (sys_input / "event_extra").mkdir()
    assert find_joysticks(sys_input=sys_input, dev_input=dev_input) == []


def test_radio_link_closes_device_on_unplug_and_on_incompatible_reopen() -> None:
    info = edgetx_info()
    profile = default_profile(info)
    assert profile is not None
    first = SimulatedJoystick(info)
    incompatible_info = edgetx_info("reopened")
    incompatible = SimulatedJoystick(
        type(incompatible_info)(
            path=incompatible_info.path,
            name=incompatible_info.name,
            vendor=incompatible_info.vendor,
            product=incompatible_info.product,
            axes={0: incompatible_info.axes[0]},
            buttons=(),
        )
    )
    reopens = iter([incompatible])
    link = RadioLink(first, profile, reopen=lambda: next(reopens, None))
    first.unplug()
    sample = link.read(0.0)
    assert sample.link is False
    assert first.closed is True

    sample2 = link.read(1.0)
    assert sample2.link is False
    assert incompatible.closed is True
    link.close()
