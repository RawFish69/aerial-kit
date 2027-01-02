from __future__ import annotations

import json
import struct
from pathlib import Path

import pytest

from aerial_kit.comms.akp import (
    AkClient,
    AkProtocolError,
    AkWriteRefused,
    CALIBRATE_GYRO,
    MISSION_START,
    OUTPUT_TEST_HOLD,
    build,
)
from aerial_kit.comms.akp import codec
from aerial_kit.comms.transport import MemoryTransport


class RoutingTransport(MemoryTransport):
    def __init__(self, responses: dict[int, bytes]) -> None:
        super().__init__(timeout=0)
        self.responses = responses
        self.requests: list[tuple[int, bytes]] = []

    def _write(self, data: bytes) -> int:
        request = data
        assert request[:2] == b"\xAA\x55"
        command = request[3]
        payload = request[5:-2]
        self.requests.append((command, payload))
        response = self.responses.get(command)
        if response is not None:
            self.feed(build(command | 0x80, response))
        return len(data)


def status_payload() -> bytes:
    return (
        bytes((1, 1, 3, 12))
        + struct.pack("<hhh", 100, -200, 300)
        + struct.pack("<ii", 37_000_000, -122_000_000)
        + bytes((10, 20, 30, 40))
    )


def parameter_entry(name: str = "rate_kp_roll") -> bytes:
    return (
        name.encode()
        + b"\0"
        + bytes((codec.PARAM_FLOAT, 1, 3, 0))
        + b"0.000\0"
        + b"3.000\0"
        + b"0.250\0"
    )


def test_client_reads_identity_status_and_parameter_values() -> None:
    hello = (
        bytes((1,))
        + b"aerialkit-f405\0"
        + (46).to_bytes(2, "little")
        + b"2 changed\0"
        + (0x2FFF).to_bytes(4, "little")
        + (0x12345678).to_bytes(4, "little")
    )
    responses = {
        codec.HELLO: hello,
        codec.STATUS: status_payload(),
        codec.PARAM_GET: b"\0" + b"rate_kp_roll\0" + b"0.250\0",
    }
    client = AkClient(RoutingTransport(responses))
    identity = client.hello()
    assert identity.product == "aerialkit-f405"
    assert identity.parameter_count == 46
    assert "PARAM_INFO" in identity.feature_names
    status = client.status()
    assert status.roll_deg == 10.0
    assert status.motors == (10, 20, 30, 40)
    parameter = client.get_parameter(0)
    assert parameter.name == "rate_kp_roll"
    assert parameter.value == "0.250"


class ReplyTransport(MemoryTransport):
    def __init__(
        self,
        reply_for: dict[int, bytes],
        *,
        extra_after_write: list[bytes] | None = None,
    ) -> None:
        super().__init__(timeout=0)
        self.reply_for = reply_for
        self.requests: list[tuple[int, bytes]] = []
        self.extra_after_write = list(extra_after_write or [])

    def _write(self, data: bytes) -> int:
        command = data[3]
        payload = data[5:-2]
        self.requests.append((command, payload))
        if command in self.reply_for:
            self.feed(build(command | 0x80, self.reply_for[command]))
        if self.extra_after_write:
            self.feed(self.extra_after_write.pop(0))
        return len(data)


def test_all_command_families_are_typed_and_reachable() -> None:
    calibration = (
        bytes((0, CALIBRATE_GYRO, 0, 0xFF, 0))
        + (0).to_bytes(4, "little")
        + (0).to_bytes(4, "little")
        + b"".join((0).to_bytes(4, "little", signed=True) for _ in range(6))
    )
    mission = (
        bytes((0, MISSION_START, 1, 1, 1, 0, 7))
        + (0).to_bytes(2, "little")
        + (1).to_bytes(2, "little")
        + (0).to_bytes(2, "little")
        + (10_000).to_bytes(4, "little", signed=True)
    )
    perf = bytearray(59)
    perf[0] = 0
    struct.pack_into("<I", perf, 1, 1000)
    struct.pack_into("<I", perf, 5, 990)
    struct.pack_into("<H", perf, 9, 1000)
    struct.pack_into("<III", perf, 11, 1000, 999, 1100)
    struct.pack_into("<I", perf, 23, 9)
    struct.pack_into("<HHH", perf, 27, 5, 10, 40)
    struct.pack_into("<I", perf, 33, 3)
    struct.pack_into("<HHHHH", perf, 37, 10, 20, 30, 40, 50)
    struct.pack_into("<HHHHH", perf, 47, 100, 200, 300, 400, 500)
    struct.pack_into("<H", perf, 57, 123)
    replies = {
        codec.PARAM_SET: b"\0ok\0",
        codec.PARAM_SAVE: b"\0saved\0",
        codec.PARAM_DEFAULT: b"\0reset\0",
        codec.LOG_INFO: (3).to_bytes(2, "little"),
        codec.LOG_GET: b"\0" + bytes(codec.LOG_RECORD_BYTES),
        codec.LOG_SOURCE: b"\0\x00" + (4).to_bytes(2, "little"),
        codec.PARAM_INFO: b"\0\x00\x01" + parameter_entry(),
        codec.PARAM_HELP: b"\0\x00\x00\x00\x05\x00\x05help!",
        codec.RC_CHANNELS: b"\x01",
        codec.SENSOR_INFO: b"\0\x00\x00",
        codec.OUTPUT_INFO: b"\0\x01\x01\x00\x0f" + bytes((0, 0, 0, 0, 0, 0, 0)),
        codec.OUTPUT_TEST: bytes((0, OUTPUT_TEST_HOLD, 0, 0, 10)) + (100).to_bytes(2, "little"),
        codec.LOG_STREAM: b"\0\x00\x00\x00\x01\x00\x0a",
        codec.PREFLIGHT: b"\x02",
        codec.MOTOR_TELEMETRY: b"\x01",
        codec.MISSION: mission,
        codec.CALIBRATE: calibration,
        codec.PERF: perf,
    }
    transport = ReplyTransport(replies)
    client = AkClient(transport)
    assert client.set_parameter(0, "1.0", allow_write=True).ok
    assert client.save_parameters(allow_write=True).ok
    assert client.default_parameters(index=0, allow_write=True).ok
    assert client.log_info().count == 3
    assert len(client.log_record(0).values) > 10
    assert client.log_source(0).count == 4
    assert client.parameter_info(0, 1)[0].name == "rate_kp_roll"
    assert client.parameter_help(0) == "help!"
    assert client.rc_channels().status_name == "no receiver input"
    assert not client.sensor_info(0).present
    assert client.output_info().count == 1
    assert client.output_test(allow_write=True).level_pct == 10
    assert client.start_log_stream(0, 0, 1, 10) == (0, 0, 1, 10)
    assert client.preflight() == ()
    assert client.motor_telemetry().status_name == "no motor telemetry"
    assert client.mission(MISSION_START, allow_write=True).active
    assert client.calibrate(CALIBRATE_GYRO, allow_write=True).verb == CALIBRATE_GYRO
    assert client.performance().loops == 1000


def test_mutations_are_refused_before_writing() -> None:
    transport = MemoryTransport()
    client = AkClient(transport)
    for operation in (
        lambda: client.set_parameter(0, "1"),
        lambda: client.save_parameters(),
        lambda: client.default_parameters(),
        lambda: client.output_test(),
        lambda: client.mission(MISSION_START),
        lambda: client.calibrate(CALIBRATE_GYRO),
    ):
        with pytest.raises(AkWriteRefused):
            operation()
    assert transport.drain_tx() == b""


def test_telemetry_subscription_and_stream_frame_are_typed() -> None:
    telemetry = struct.pack("<i", 1234) + status_payload()
    transport = ReplyTransport(
        {codec.TELEMETRY: b"\x0a"},
        extra_after_write=[build(codec.TELEMETRY, telemetry)],
    )
    client = AkClient(transport)
    assert client.telemetry_subscribe(10) == 10
    frame = client.telemetry_next()
    assert frame.uptime_ms == 1234
    assert frame.status.gps_satellites == 12


def test_protocol_error_is_typed() -> None:
    transport = ReplyTransport({codec.HELLO: b"\x01bad"})
    client = AkClient(transport, timeout=0.01)
    with pytest.raises((AkProtocolError, OSError)):
        client.hello()


def test_configurator_capture_is_consumed_by_the_typed_client() -> None:
    fixture = json.loads(
        (Path(__file__).resolve().parents[1] / "apps/configurator/tests/fixtures/aerialkit.json").read_text()
    )["frames"]

    def payload(name: str) -> bytes:
        return bytes.fromhex(fixture[name]["reply"])[5:-2]

    client = AkClient(
        RoutingTransport(
            {
                codec.HELLO: payload("hello"),
                codec.STATUS: payload("status"),
                codec.PARAM_GET: payload("param_get_0"),
            }
        )
    )
    assert client.hello().product == "aerialkit-f405"
    assert client.status().flight_state == 1
    assert client.get_parameter(0).value == "0.250"


def test_log_info_uses_two_byte_wire_reply_and_rejects_wrong_length() -> None:
    for count in (0, 3, 5040):
        client = AkClient(
            RoutingTransport({codec.LOG_INFO: count.to_bytes(2, "little")})
        )
        assert client.log_info().count == count
    for bad in (b"", b"\x00", b"\x00\x03\x00"):
        client = AkClient(RoutingTransport({codec.LOG_INFO: bad}))
        with pytest.raises(AkProtocolError):
            client.log_info()


def test_set_parameter_omits_trailing_nul_for_max_length_text() -> None:
    value = "a" * 63
    transport = RoutingTransport({codec.PARAM_SET: b"\0ok\0"})
    client = AkClient(transport)
    assert client.set_parameter(2, value, allow_write=True).ok
    assert transport.requests == [(codec.PARAM_SET, bytes((2,)) + value.encode("ascii"))]


def test_status_and_telemetry_expose_arm_flags_and_legacy_absence() -> None:
    flags = (1 << 5) | (1 << 7) | (1 << 10)
    full_status = status_payload() + struct.pack("<IBBh", flags, 1, 42, 31)
    telemetry = struct.pack("<i", 2500) + full_status
    transport = RoutingTransport({codec.STATUS: full_status})
    status = AkClient(transport).status()
    assert status.arm_flags == flags
    assert status.arm_requested is True
    assert status.arm_throttle_pct == 42
    assert status.arm_tilt_deg == 31
    assert status.arm_reasons == ("throttle", "not level", "controller")

    telemetry_transport = ReplyTransport(
        {codec.TELEMETRY: b"\x0a"},
        extra_after_write=[build(codec.TELEMETRY, telemetry)],
    )
    telemetry_client = AkClient(telemetry_transport)
    assert telemetry_client.telemetry_subscribe(10) == 10
    frame = telemetry_client.telemetry_next()
    assert frame.status.arm_flags == flags
    assert frame.status.arm_reasons == ("throttle", "not level", "controller")

    legacy = AkClient(RoutingTransport({codec.STATUS: status_payload()})).status()
    assert legacy.arm_flags is None
    assert legacy.arm_requested is None
    assert legacy.arm_throttle_pct is None
    assert legacy.arm_tilt_deg is None
    assert legacy.arm_reasons is None

    for short in (status_payload()[:-1], status_payload() + b"\x00\x00\x00\x00"):
        with pytest.raises(AkProtocolError):
            AkClient(RoutingTransport({codec.STATUS: short})).status()


def test_log_record_decodes_v5_and_marks_v4_tail_absent() -> None:
    record = bytearray(codec.LOG_RECORD_BYTES)
    record[87] = 2 | (5 << 2)
    record[88:91] = struct.pack("<bbb", -128, 127, -21)
    client = AkClient(RoutingTransport({codec.LOG_GET: b"\0" + bytes(record)}))
    v5 = client.log_record(0).values
    assert len(v5) == len(codec.LOG_FIELDS)
    assert v5[-5:] == (2, 5, -128, 127, -21)

    v4_client = AkClient(
        RoutingTransport({codec.LOG_GET: b"\0" + bytes(record[:codec.LOG_RECORD_V4_BYTES])})
    )
    v4 = v4_client.log_record(0).values
    assert len(v4) == len(codec.LOG_FIELDS)
    assert v4[-5:] == ("", "", "", "", "")


def test_output_info_supports_600us_servo_trim() -> None:
    motor = struct.pack("<BBBhH", codec.OUTPUT_MOTOR, 0, 0, 0, 0)
    servo = struct.pack("<BBBhH", codec.OUTPUT_SERVO, 0, 1, -600, 300)
    reply = bytes((codec.OUTPUT_INFO_OK, 2, 1, 1, 15)) + motor + servo
    info = AkClient(RoutingTransport({codec.OUTPUT_INFO: reply})).output_info()
    assert info.outputs[0]["trim_us"] is None
    assert info.outputs[0]["travel_us"] is None
    assert info.outputs[1]["reversed"] is True
    assert info.outputs[1]["trim_us"] == -600
    assert info.outputs[1]["travel_us"] == 300


def test_codec_cli_log_defaults_to_streaming_and_pull_uses_round_trips(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[str] = []

    def fake_stream(_client, write, source=0):
        calls.append(f"stream:{source}")
        write("stream\n")
        return (1, 0)

    def fake_pull(_client, write, source=0):
        calls.append(f"pull:{source}")
        write("pull\n")
        return 1

    monkeypatch.setattr(codec, "open_client", lambda _args: object())
    monkeypatch.setattr(codec, "fetch_log_streamed", fake_stream)
    monkeypatch.setattr(codec, "fetch_log", fake_pull)

    monkeypatch.setattr("sys.argv", ["akproto", "log"])
    assert codec.main() == 0
    monkeypatch.setattr("sys.argv", ["akproto", "log", "--pull"])
    assert codec.main() == 0
    assert calls == ["stream:0", "pull:0"]


def test_codec_cli_log_falls_back_to_pull_when_streaming_is_unsupported(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[str] = []

    def fake_stream(_client, _write, source=0):
        calls.append(f"stream:{source}")
        raise codec.LogStreamUnsupported("no stream on serial console")

    def fake_pull(_client, write, source=0):
        calls.append(f"pull:{source}")
        write("pull\n")
        return 1

    monkeypatch.setattr(codec, "open_client", lambda _args: object())
    monkeypatch.setattr(codec, "fetch_log_streamed", fake_stream)
    monkeypatch.setattr(codec, "fetch_log", fake_pull)

    monkeypatch.setattr("sys.argv", ["akproto", "log"])
    assert codec.main() == 0
    assert calls == ["stream:0", "pull:0"]


def test_configurator_pull_log_handles_absent_columns_from_v4_records() -> None:
    from aerial_kit.comms.akp.config_cli import Configurator

    record = bytes(codec.LOG_RECORD_V4_BYTES)
    transport = RoutingTransport({
        codec.LOG_SOURCE: b"\0\x00" + (1).to_bytes(2, "little"),
        codec.LOG_GET: b"\0" + record,
    })
    ak = AkClient(transport)
    rows = Configurator(ak._client).pull_log(0)
    assert rows is not None
    assert len(rows) == 1
    assert len(rows[0]) == len(codec.LOG_FIELDS)
    assert rows[0][-5:] == [None, None, None, None, None]


def test_configurator_connect_delegates_to_parse_hello() -> None:
    from aerial_kit.comms.akp.config_cli import Configurator

    modern_hello = (
        bytes((1,))
        + b"aerialkit-f405\0"
        + (84).to_bytes(2, "little")
        + b"3\0"
        + (0x41C1).to_bytes(4, "little")
        + (0xAABBCCDD).to_bytes(4, "little")
    )
    modern = Configurator(AkClient(RoutingTransport({codec.HELLO: modern_hello}))._client).connect()
    assert modern.protocol == 1
    assert modern.product == "aerialkit-f405"
    assert modern.count == 84
    assert modern.changed == 3
    assert modern.features == 0x41C1
    assert modern.config_hash == 0xAABBCCDD

    legacy_hello = bytes((1,)) + b"aerialkit-f405\0" + (46).to_bytes(2, "little") + b"0\0"
    legacy = Configurator(AkClient(RoutingTransport({codec.HELLO: legacy_hello}))._client).connect()
    assert legacy.count == 46
    assert legacy.changed == 0
    assert legacy.features is None
    assert legacy.config_hash is None


def test_window_fill_status_surfaces_arm_reasons() -> None:
    from types import SimpleNamespace
    from aerial_kit.comms.akp.config_cli import Window

    class FakeLabel:
        def __init__(self) -> None:
            self.text = ""

        def configure(self, *, text: str) -> None:
            self.text = text

    label = FakeLabel()
    fake_window = SimpleNamespace(status=label)

    blocked = codec.parse_status(
        status_payload() + struct.pack("<IBBh", (1 << 5) | (1 << 7), 1, 42, 31)
    )
    Window.fill_status(fake_window, blocked)
    assert "arming     throttle, not level" in label.text

    ready = codec.parse_status(status_payload() + struct.pack("<IBBh", 0, 1, 0, 0))
    Window.fill_status(fake_window, ready)
    assert "arming     ready" in label.text

    switch_off = codec.parse_status(status_payload() + struct.pack("<IBBh", 0, 0, 0, 0))
    Window.fill_status(fake_window, switch_off)
    assert "arming     clear (switch off)" in label.text

    legacy = codec.parse_status(status_payload())
    Window.fill_status(fake_window, legacy)
    assert "arming     ?" in label.text


def test_write_refusal_uses_set_status_when_board_sends_no_message() -> None:
    assert codec.SET_STATUS[5] == "refused: the aircraft is armed"
    client = AkClient(
        RoutingTransport(
            {
                codec.PARAM_SAVE: bytes((5,)),
                codec.PARAM_DEFAULT: bytes((5,)),
                codec.PARAM_SET: bytes((5,)),
            }
        )
    )
    with pytest.raises(AkWriteRefused, match="refused: the aircraft is armed"):
        client.save_parameters(allow_write=True)
    with pytest.raises(AkWriteRefused, match="refused: the aircraft is armed"):
        client.default_parameters(allow_write=True)
    with pytest.raises(AkWriteRefused, match="refused: the aircraft is armed"):
        client.set_parameter(0, "1.0", allow_write=True)


@pytest.mark.parametrize("bad_timeout", [0.0, -1.0, float("nan"), float("inf")])
def test_client_rejects_non_positive_or_non_finite_timeout(bad_timeout: float) -> None:
    with pytest.raises(ValueError, match="timeout"):
        AkClient(MemoryTransport(), timeout=bad_timeout)


def test_empty_replies_raise_protocol_error_not_index_error() -> None:
    client = AkClient(
        RoutingTransport(
            {
                codec.PARAM_GET: b"",
                codec.PARAM_SAVE: b"",
                codec.PARAM_DEFAULT: b"",
                codec.LOG_GET: b"",
            }
        )
    )
    with pytest.raises(AkProtocolError, match="empty"):
        client.get_parameter(0)
    with pytest.raises(AkProtocolError, match="empty"):
        client.save_parameters(allow_write=True)
    with pytest.raises(AkProtocolError, match="empty"):
        client.default_parameters(allow_write=True)
    with pytest.raises(AkProtocolError, match="empty"):
        client.log_record(0)


def test_truncated_and_empty_codec_replies_raise_protocol_error() -> None:
    for fn, bad in (
        (codec.set_reply, b""),
        (codec.parse_hello, b""),
        (codec.parse_hello, b"\x01unterminated"),
        (codec.parse_hello, b"\x01ok\0\x01"),
        (codec.parse_rc_channels, b""),
        (codec.parse_rc_channels, b"\x00\x01"),
        (codec.parse_sensor_info, b""),
        (codec.parse_output_info, b""),
        (codec.parse_output_test, b""),
        (codec.parse_preflight_page, b""),
        (codec.parse_preflight_page, bytes((codec.PREFLIGHT_NO_INDEX, 0))),
        (codec.parse_preflight_page, bytes((codec.PREFLIGHT_OK, 0, 1))),
        (codec.parse_motor_telemetry, b""),
    ):
        with pytest.raises(IOError):
            fn(bad)

    client = AkClient(
        RoutingTransport(
            {
                codec.HELLO: b"\x01unterminated",
                codec.PARAM_SET: b"",
                codec.LOG_SOURCE: b"\x00\x00",
                codec.LOG_STREAM: b"\x00\x00\x00",
                codec.PARAM_INFO: b"\x00",
                codec.PARAM_HELP: b"\x00\x00\x00",
                codec.RC_CHANNELS: b"\x00\x01",
                codec.SENSOR_INFO: b"",
                codec.OUTPUT_INFO: b"",
                codec.OUTPUT_TEST: b"",
                codec.PREFLIGHT: b"",
                codec.MOTOR_TELEMETRY: b"",
            }
        )
    )
    for call in (
        lambda: client.hello(),
        lambda: client.set_parameter(0, "1.0", allow_write=True),
        lambda: client.log_source(0),
        lambda: client.start_log_stream(0, 0, 1, 10),
        lambda: client.parameter_info(0),
        lambda: client.parameter_help(0),
        lambda: client.rc_channels(),
        lambda: client.sensor_info(0),
        lambda: client.output_info(),
        lambda: client.output_test(allow_write=True),
        lambda: client.preflight(),
        lambda: client.motor_telemetry(),
    ):
        with pytest.raises(AkProtocolError):
            call()


def test_next_log_frame_rejects_truncated_and_non_log_flood() -> None:
    short_transport = MemoryTransport(timeout=0)
    short_transport.feed(build(codec.LOG_STREAM, b"\x00\x01"))
    client = AkClient(short_transport)
    with pytest.raises(AkProtocolError, match="at least 4 bytes"):
        client.next_log_frame()

    flood_transport = MemoryTransport(timeout=0)
    for _ in range(501):
        flood_transport.feed(build(codec.STATUS, status_payload()))
    with pytest.raises(AkProtocolError, match="500"):
        AkClient(flood_transport).next_log_frame()
