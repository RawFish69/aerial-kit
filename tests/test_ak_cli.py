from __future__ import annotations

import json
import socket
import sys
from types import SimpleNamespace

import pytest

from aerial_kit import cli, doctor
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
    for command in ("radio", "fc", "mavlink", "doctor", "sim", "teleop"):
        assert command in output
    assert "arm-capable" in output


def test_ak_help_alias_and_no_argument_exit(capsys) -> None:
    assert cli.main(["help"]) == 0
    assert "usage: ak" in capsys.readouterr().out

    assert cli.main([]) == 2
    assert "usage: ak" in capsys.readouterr().err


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
    for command in ("radio", "fc", "mavlink", "doctor", "sim", "teleop"):
        assert command in error


@pytest.mark.parametrize("command", ["sim", "teleop", "doctor"])
def test_subcommand_usage_names_the_subcommand(command, capsys) -> None:
    assert _exit_code([command, "--help"]) == 0
    assert f"usage: ak {command}" in capsys.readouterr().out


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
