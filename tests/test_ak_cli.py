from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
from types import SimpleNamespace

import pytest

from aerial_kit import cli, doctor
from aerial_kit.comms import cli as comms_cli
from aerial_kit.comms.crsf import CrsfParameter


def test_ak_dispatches_protocol_commands_to_comms(monkeypatch) -> None:
    captured: dict[str, object] = {}

    def fake_main(argv, *, prog):
        captured.update(argv=argv, prog=prog)
        return 7

    monkeypatch.setattr("aerial_kit.comms.cli.main", fake_main)
    assert cli.main(["radio", "uid", "--port", "/dev/null"]) == 7
    assert captured == {
        "argv": ["radio", "uid", "--port", "/dev/null"],
        "prog": "ak",
    }


def test_ak_sim_strips_the_family_word(monkeypatch) -> None:
    captured: list[list[str]] = []

    def fake_main(argv, **_kwargs):
        captured.append(list(argv))

    monkeypatch.setattr("aerial_kit.sim.cli.main", fake_main)
    assert cli.main(["sim", "--example", "quadrotor", "--no-show"]) == 0
    assert captured == [["--example", "quadrotor", "--no-show"]]


def test_ak_propagates_a_sim_failure(monkeypatch) -> None:
    monkeypatch.setattr("aerial_kit.sim.cli.main", lambda _argv, **_kwargs: 5)
    assert cli.main(["sim", "--no-show"]) == 5


def test_ak_teleop_strips_the_family_word(monkeypatch) -> None:
    captured: list[list[str]] = []

    def fake_main(argv, **_kwargs):
        captured.append(list(argv))

    monkeypatch.setattr("aerial_kit.sim.teleop.main", fake_main)
    assert cli.main(["teleop", "--airframe", "quad"]) == 0
    assert captured == [["--airframe", "quad"]]


def test_ak_propagates_a_teleop_failure(monkeypatch) -> None:
    monkeypatch.setattr("aerial_kit.sim.teleop.main", lambda _argv, **_kwargs: 6)
    assert cli.main(["teleop", "--airframe", "quad"]) == 6


def test_ak_help_lists_all_command_families(capsys) -> None:
    assert cli.main(["--help"]) == 0
    output = capsys.readouterr().out
    for command in ("radio", "fc", "mavlink", "doctor", "sim", "teleop", "fly", "joystick"):
        assert command in output
    assert "arm-capable" in output


def test_ak_help_alias_and_no_argument_exit(capsys) -> None:
    assert cli.main(["help"]) == 0
    assert "usage: ak" in capsys.readouterr().out

    assert cli.main([]) == 2
    assert "usage: ak" in capsys.readouterr().err


def test_ak_fly_and_joystick_strip_family_word_and_propagate_exit(monkeypatch) -> None:
    fly_captured: list[tuple[list[str], str]] = []
    joystick_captured: list[tuple[list[str], str]] = []

    def fake_fly(argv, *, prog):
        fly_captured.append((list(argv), prog))
        return 8

    def fake_joystick(argv, *, prog):
        joystick_captured.append((list(argv), prog))
        return 9

    monkeypatch.setattr("aerial_kit.sim.fly.main", fake_fly)
    monkeypatch.setattr("aerial_kit.joystick.cli.main", fake_joystick)
    assert cli.main(["fly", "--headless", "--seconds", "1"]) == 8
    assert cli.main(["joystick", "list"]) == 9
    assert fly_captured == [(["--headless", "--seconds", "1"], "ak fly")]
    assert joystick_captured == [(["list"], "ak joystick")]


def test_ak_doctor_dispatches_and_propagates_its_result(monkeypatch) -> None:
    captured: list[list[str]] = []

    def fake_main(argv, **_kwargs):
        captured.append(list(argv))
        return 4

    monkeypatch.setattr("aerial_kit.doctor.main", fake_main)
    assert cli.main(["doctor", "--json", "-"]) == 4
    assert captured == [["--json", "-"]]


# Missing or wrong input, without hardware.


def _exit_code(argv: list[str]) -> int:
    try:
        return cli.main(argv)
    except SystemExit as exc:
        if isinstance(exc.code, str):  # the interpreter prints it and exits 1
            print(exc.code, file=sys.stderr)
            return 1
        return int(exc.code or 0)


def test_unknown_command_lists_every_family(capsys) -> None:
    assert _exit_code(["bogus"]) == 2
    error = capsys.readouterr().err
    for command in ("radio", "fc", "mavlink", "doctor", "sim", "teleop", "fly", "joystick"):
        assert command in error


@pytest.mark.parametrize("command", ["sim", "teleop", "doctor", "fly", "joystick"])
def test_subcommand_usage_names_the_subcommand(command, capsys) -> None:
    assert _exit_code([command, "--help"]) == 0
    assert f"usage: ak {command}" in capsys.readouterr().out


@pytest.mark.parametrize(
    "argv",
    [
        ["fly", "--headless", "--seconds", "0"],
        ["fly", "--headless", "--seconds", "nan"],
        ["fly", "--loop-hz", "0"],
        ["fly", "--loop-hz", "inf"],
    ],
)
def test_fly_rejects_bad_durations_and_loop_rates(argv, capsys) -> None:
    pytest.importorskip("mujoco")
    assert _exit_code(argv) == 2
    assert "must be" in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [
        ["radio", "status", "--port", "/dev/does-not-exist"],
        ["fc", "status", "--port", "/dev/does-not-exist"],
        ["mavlink", "status", "--port", "/dev/does-not-exist"],
    ],
)
def test_missing_device_is_one_line_on_stderr(argv, capsys) -> None:
    pytest.importorskip("serial")
    assert _exit_code(argv) == 1
    error = capsys.readouterr().err
    assert error.startswith("ak: ") and "/dev/does-not-exist" in error
    assert len(error.strip().splitlines()) == 1


def test_missing_pyserial_says_which_extra(monkeypatch, capsys) -> None:
    monkeypatch.setitem(sys.modules, "serial", None)
    assert _exit_code(["radio", "status", "--port", "/dev/x"]) == 1
    assert "aerial-kit[radio]" in capsys.readouterr().err


def test_doctor_probe_without_pyserial_still_reports(monkeypatch, capsys) -> None:
    monkeypatch.setitem(sys.modules, "serial", None)
    monkeypatch.setattr(doctor.importlib.util, "find_spec", lambda _name: None)
    assert _exit_code(["doctor", "--probe", "/dev/x", "--json", "-"]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["probe"]["kind"] == "unknown"
    assert "aerial-kit[radio]" in report["probe"]["attempts"][0]["detail"]


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf"])
def test_doctor_rejects_a_bad_timeout(value, capsys) -> None:
    assert _exit_code(["doctor", "--timeout", value]) == 2
    assert "--timeout" in capsys.readouterr().err


def test_doctor_reports_an_unwritable_json_path(tmp_path, capsys) -> None:
    assert _exit_code(["doctor", "--json", str(tmp_path / "no" / "x.json")]) == 1
    assert "cannot write" in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [
        ["--port", "/dev/a", "mavlink", "status", "--host", "127.0.0.1:1"],
        ["--radio", "/dev/a", "mavlink", "status"],
    ],
)
def test_conflicting_connection_options_are_usage_errors(argv, capsys) -> None:
    assert _exit_code(argv) == 2
    assert "--" in capsys.readouterr().err


@pytest.mark.parametrize("family", [["mavlink", "status"], ["radio", "uid"]])
def test_connection_options_work_after_the_command(family, capsys) -> None:
    # Nothing listens on this port, so reaching the connect attempt is enough.
    with socket.socket() as unused:
        unused.bind(("127.0.0.1", 0))
        address = f"127.0.0.1:{unused.getsockname()[1]}"
        assert _exit_code([*family, "--host", address, "--timeout", "0.1"]) == 1
    assert capsys.readouterr().err.startswith("ak: ")


@pytest.mark.parametrize(
    "argv",
    [["uid"], ["params"], ["get", "1"], ["set", "1", "2", "--write"],
     ["bind", "--write"]],
)
def test_radio_json_is_the_only_thing_on_stdout(argv, monkeypatch, capsys) -> None:
    parameter = CrsfParameter(id=1, parent=0, type="uint8", hidden=False, name="Rate")
    client = SimpleNamespace(
        destination=0xEE,
        read_uid=lambda **_kwargs: bytes(range(6)),
        read_parameter_tree=lambda **_kwargs: {1: parameter},
        read_parameter=lambda _field: parameter,
        write_parameter=lambda *_args, **_kwargs: None,
        bind=lambda **_kwargs: None,
    )
    link = SimpleNamespace(transport=None, close=lambda: None)
    monkeypatch.setattr("aerial_kit.comms.cli._radio_link", lambda _args: link)
    for factory in ("_uid_client", "_parameter_client"):
        monkeypatch.setattr(f"aerial_kit.comms.cli.{factory}", lambda *_a, **_k: client)
    monkeypatch.setattr(
        "aerial_kit.comms.cli.CrsfParameterClient", lambda *_a, **_k: client
    )
    assert _exit_code(["radio", *argv, "--port", "/dev/x", "--json", "-"]) == 0
    assert json.loads(capsys.readouterr().out)


def test_mavlink_status_json(monkeypatch, capsys) -> None:
    from aerial_kit.comms.mavlink.client import MavlinkIdentity

    vehicle = SimpleNamespace(
        send_heartbeat=lambda: None,
        identify=lambda: MavlinkIdentity(3, 2, 1, 1, 4, None),
        close=lambda: None,
    )
    monkeypatch.setattr("aerial_kit.comms.cli.MavlinkVehicle", lambda *_a, **_k: vehicle)
    monkeypatch.setattr("aerial_kit.comms.cli._transport_from_args", lambda _args: None)
    assert _exit_code(["mavlink", "status", "--json", "-"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["protocol"] == "mavlink" and data["vehicle_type"] == 2


@pytest.mark.parametrize(
    "argv",
    [["--dt", "0"], ["--dt", "nan"], ["--sim-time", "-1"], ["--sim-time", "0"]],
)
def test_sim_rejects_bad_durations_instead_of_hanging(argv, capsys) -> None:
    assert _exit_code(["sim", "--no-show", *argv]) == 2
    assert argv[0] in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [["--config", "/does-not-exist.yaml"], ["--controller", "bogus"],
     ["--airframe", "bogus"], ["--backend", "bogus"]],
)
def test_sim_argument_mistakes_are_messages(argv, capsys) -> None:
    pytest.importorskip("yaml")
    assert _exit_code(["sim", "--no-show", *argv]) == 1
    assert "ak sim: " in capsys.readouterr().err


def test_teleop_without_the_sim_extra_says_so(monkeypatch, capsys) -> None:
    monkeypatch.setitem(sys.modules, "yaml", None)
    assert _exit_code(["teleop"]) == 1
    assert "aerial-kit[sim]" in capsys.readouterr().err


def test_help_command_shows_that_commands_help(capsys):
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["help", "fc"])
    assert exit_info.value.code == 0
    assert "usage: ak fc" in capsys.readouterr().out


@pytest.mark.parametrize("flag", ["--version", "-V"])
def test_version_flag(flag, capsys):
    assert cli.main([flag]) == 0
    assert capsys.readouterr().out.startswith("aerial-kit ")


@pytest.mark.parametrize(
    "argv",
    [
        ["mavlink", "status", "--host", "udp://127.0.0.1:9", "--timeout", "inf"],
        ["fc", "status", "--host", "udp://127.0.0.1:9", "--timeout", "0"],
        ["fc", "status", "--host", "udp://127.0.0.1:9", "--timeout", "nan"],
        ["fc", "status", "--port", "unused", "--baud", "0"],
        ["fc", "monitor", "--port", "unused", "--hz", "nan"],
        ["fc", "monitor", "--port", "unused", "--duration", "inf"],
        ["fc", "set", "x", "--port", "unused", "--write", "--value", "nan"],
        ["radio", "diag", "--port", "unused", "--duration", "inf"],
        ["radio", "diag", "--port", "unused", "--duration", "0"],
        ["radio", "diag", "--port", "unused", "--duration", "-1"],
        ["radio", "bind-phrase", "p", "--port", "unused", "--write", "--reboot-wait", "inf"],
        ["radio", "bind-phrase", "p", "--port", "unused", "--write", "--reboot-wait", "-1"],
        ["joystick", "monitor", "--seconds", "-1"],
        ["joystick", "monitor", "--seconds", "nan"],
    ],
)
def test_impossible_numbers_are_usage_errors(argv, capsys):
    with pytest.raises(SystemExit) as exit_info:
        cli.main(argv)
    assert exit_info.value.code == 2
    assert "must " in capsys.readouterr().err


def test_every_connection_command_option_has_help():
    parsers = [comms_cli.build_parser(prog="ak")]
    for parser in parsers:
        for action in parser._actions:
            if isinstance(action, argparse._SubParsersAction):
                parsers.extend(action.choices.values())
            else:
                assert action.help, f"{parser.prog}: {action.dest} has no help"


def test_doctor_and_sim_options_have_help(capsys):
    from aerial_kit.sim.cli import _parser

    for action in _parser("ak sim")._actions:
        assert action.help, action.dest
    with pytest.raises(SystemExit):
        cli.main(["doctor", "--help"])
    out = capsys.readouterr().out
    assert "seconds to wait" in out and "write JSON" in out


def test_doctor_says_port_listing_is_linux_only(monkeypatch, tmp_path):
    monkeypatch.setattr(doctor.platform, "system", lambda: "Darwin")
    notes = doctor.build_report(dev_root=tmp_path).notes
    assert any("Linux only" in note for note in notes)


@pytest.mark.parametrize("backend", ["mujoco", "mujoco_multirotor"])
def test_sim_missing_mujoco_names_the_pip_extra(backend, monkeypatch):
    pytest.importorskip("yaml")
    pytest.importorskip("matplotlib")
    from aerial_kit.sim import cli as sim_cli

    monkeypatch.setattr(sim_cli, "find_spec", lambda name: None)
    with pytest.raises(SystemExit) as exit_info:
        cli.main(["sim", "--no-show", "--backend", backend])
    assert "aerial-kit[mujoco]" in str(exit_info.value)


def test_sim_without_a_display_says_no_window_opens(capsys, monkeypatch):
    pytest.importorskip("yaml")
    matplotlib = pytest.importorskip("matplotlib")
    matplotlib.use("Agg")
    from aerial_kit.sim import cli as sim_cli

    assert cli.main(["sim", "--sim-time", "0.1"]) == 0
    captured = capsys.readouterr()
    assert "no plot window" in captured.err
    assert "final_position=" in captured.out


def test_package_readme_python_blocks_run_outside_the_repository(tmp_path):
    pytest.importorskip("yaml")
    pytest.importorskip("matplotlib")
    readme = Path(__file__).resolve().parents[1] / "aerial_kit" / "README.md"
    blocks = re.findall(r"```python\n(.*?)```", readme.read_text(encoding="utf-8"), re.S)
    assert blocks
    env = {**os.environ, "MPLBACKEND": "Agg", "PYTHONPATH": str(readme.parents[1])}
    for block in blocks:
        subprocess.run(
            [sys.executable, "-c", block], cwd=tmp_path, env=env, check=True, timeout=120
        )


def test_connect_fc_closes_transport_when_handshake_fails(monkeypatch) -> None:
    closed: list[str] = []

    class FakeTransport:
        def __init__(self, tag: str) -> None:
            self.tag = tag

        def read(self, _size: int = -1, _timeout: float | None = None) -> bytes:
            return b""

        def read_exact(self, _size: int, _timeout: float | None = None) -> bytes:
            return b""

        def write(self, _data: bytes) -> int:
            return 0

        def close(self) -> None:
            closed.append(self.tag)

    monkeypatch.setattr(comms_cli, "_transport_from_args", lambda _args: FakeTransport("akp"))
    monkeypatch.setattr(
        comms_cli.AkClient,
        "hello",
        lambda _self: (_ for _ in ()).throw(TimeoutError("silent")),
    )
    args_akp = comms_cli.build_parser().parse_args(
        ["fc", "status", "--port", "/dev/fake", "--protocol", "akp"]
    )
    with pytest.raises(TimeoutError):
        comms_cli._connect_fc(args_akp)

    monkeypatch.setattr(comms_cli, "_transport_from_args", lambda _args: FakeTransport("msp"))
    monkeypatch.setattr(
        comms_cli,
        "identify_msp",
        lambda _client: (_ for _ in ()).throw(TimeoutError("silent")),
    )
    args_bf = comms_cli.build_parser().parse_args(
        ["fc", "status", "--port", "/dev/fake", "--protocol", "betaflight"]
    )
    with pytest.raises(TimeoutError):
        comms_cli._connect_fc(args_bf)

    assert closed == ["akp", "msp"]


def test_joystick_calibrate_rejects_bad_shaping_before_opening_device(monkeypatch, capsys) -> None:
    monkeypatch.setattr(
        "aerial_kit.joystick.cli.select_device",
        lambda _wanted: pytest.fail("device was opened before validating shaping options"),
    )
    assert cli.main(["joystick", "calibrate", "--deadband", "0.9"]) == 1
    assert "deadband" in capsys.readouterr().err
    assert cli.main(["joystick", "calibrate", "--expo", "nan"]) == 1
    assert "expo" in capsys.readouterr().err


def test_fc_monitor_rejects_overflowing_sample_count(monkeypatch, capsys) -> None:
    monkeypatch.setattr(
        comms_cli,
        "_connect_fc",
        lambda _args: SimpleNamespace(
            protocol="akp",
            client=None,
            transport=SimpleNamespace(close=lambda: None),
            identity=None,
        ),
    )
    assert comms_cli.main(
        ["fc", "monitor", "--port", "/dev/fake", "--duration", "1e308", "--hz", "1e308"]
    ) == 1
    assert "finite" in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [
        ["radio", "monitor", "--port", "/dev/x", "--hz", "0"],
        ["radio", "monitor", "--port", "/dev/x", "--duration", "-1"],
        ["radio", "drive", "--port", "/dev/x", "--write", "--arm-hold", "-0.5"],
        ["radio", "teleop", "--port", "/dev/x", "--write", "--confirm-arm", "--stick-step", "0"],
    ],
)
def test_radio_rejects_non_positive_or_negative_numeric_flags(argv, capsys) -> None:
    assert _exit_code(argv) == 2
    assert "must be" in capsys.readouterr().err


def test_mavlink_params_and_mission_json_schemas(monkeypatch, capsys) -> None:
    from aerial_kit.comms.mavlink.client import MavlinkMissionItem, MavlinkParameter

    param = MavlinkParameter(name="RATE_RLL_P", value=0.15, param_type=9, index=0, count=1)
    item = MavlinkMissionItem(
        target_system=1, target_component=1, sequence=0, frame=6, command=16,
        current=1, autocontinue=1, param1=0.0, param2=0.0, param3=0.0, param4=0.0,
        x=470_000_000, y=-1_220_000_000, z=20.0, mission_type=0,
    )
    vehicle = SimpleNamespace(
        send_heartbeat=lambda: None,
        parameters=lambda: (param,),
        mission_download=lambda: (item,),
        close=lambda: None,
    )
    monkeypatch.setattr("aerial_kit.comms.cli.MavlinkVehicle", lambda *_a, **_k: vehicle)
    monkeypatch.setattr("aerial_kit.comms.cli._transport_from_args", lambda _args: None)

    assert _exit_code(["mavlink", "params", "--json", "-"]) == 0
    params_json = json.loads(capsys.readouterr().out)
    assert params_json["protocol"] == "mavlink"
    assert set(params_json["parameters"][0]) == {"name", "value", "param_type", "index", "count"}

    assert _exit_code(["mavlink", "mission", "--json", "-"]) == 0
    mission_json = json.loads(capsys.readouterr().out)
    assert mission_json["protocol"] == "mavlink"
    assert mission_json["items"][0]["sequence"] == 0
    assert mission_json["items"][0]["command"] == 16


def test_radio_bench_and_inject_validate_args_before_opening_ports(monkeypatch, capsys) -> None:
    monkeypatch.setattr(
        "aerial_kit.comms.cli._radio_link",
        lambda _args: pytest.fail("radio port opened before validating --file"),
    )
    monkeypatch.setattr(
        "aerial_kit.comms.cli.SerialTransport",
        lambda *_a, **_k: pytest.fail("serial port opened before validating --tx/--rx"),
    )
    assert _exit_code(["radio", "inject", "--port", "/dev/fake", "--write"]) == 1
    assert "--file" in capsys.readouterr().err

    assert _exit_code(["radio", "bench", "--tx", "/dev/same", "--rx", "/dev/same", "--write"]) == 1
    assert "distinct" in capsys.readouterr().err


def test_fc_betaflight_save_and_empty_params_json_schemas(monkeypatch, capsys) -> None:
    from aerial_kit.comms.cli import _FcSession
    from aerial_kit.comms.msp import MspClient

    saved: list[bool] = []
    client = MspClient(lambda _n, _t: b"", lambda _b: None)
    monkeypatch.setattr(client, "save", lambda *, allow_write: saved.append(allow_write))
    monkeypatch.setattr(
        comms_cli,
        "_connect_fc",
        lambda _args: _FcSession("betaflight", client, SimpleNamespace(close=lambda: None), {"variant": "BTFL"}),
    )
    monkeypatch.setattr(comms_cli, "_fc_state", lambda _s: {"armed": 0})

    assert _exit_code(["fc", "params", "--port", "/dev/fake", "--protocol", "betaflight", "--json", "-"]) == 0
    params_data = json.loads(capsys.readouterr().out)
    assert params_data["protocol"] == "betaflight"
    assert params_data["settings"] == []
    assert "note" in params_data

    assert _exit_code(["fc", "save", "--port", "/dev/fake", "--protocol", "betaflight", "--write", "--json", "-"]) == 0
    save_data = json.loads(capsys.readouterr().out)
    assert save_data["protocol"] == "betaflight"
    assert save_data["saved"] is True
    assert saved == [True]


def test_fc_akp_logs_and_preflight_json_schemas(monkeypatch, capsys) -> None:
    from aerial_kit.comms.akp import AkClient
    from aerial_kit.comms.cli import _FcSession
    from aerial_kit.comms.transport import MemoryTransport

    client = AkClient(MemoryTransport(timeout=0.0))
    monkeypatch.setattr(client, "log_info", lambda: SimpleNamespace(count=3))
    monkeypatch.setattr(client, "log_record", lambda idx: SimpleNamespace(values=(idx, 1.5)))
    monkeypatch.setattr(client, "preflight", lambda: [SimpleNamespace(name="imu", verdict=0, detail="bad")])
    monkeypatch.setattr(
        comms_cli,
        "_connect_fc",
        lambda _args: _FcSession("akp", client, SimpleNamespace(close=lambda: None), {}),
    )
    assert _exit_code(["fc", "logs", "--port", "/dev/fake", "--protocol", "akp", "--index", "2", "--json", "-"]) == 0
    logs_data = json.loads(capsys.readouterr().out)
    assert logs_data == {"protocol": "akp", "records": 3, "record": [2, 1.5]}

    assert _exit_code(["fc", "preflight", "--port", "/dev/fake", "--protocol", "akp", "--json", "-"]) == 1
    pf_data = json.loads(capsys.readouterr().out)
    assert pf_data == {"protocol": "akp", "lines": [{"name": "imu", "verdict": 0, "detail": "bad"}]}
