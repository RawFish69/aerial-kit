"""Typed client for the Aerial Kit configuration protocol."""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from typing import Any, cast

from ..transport import Transport
from . import codec


class AkError(RuntimeError):
    """Base class for Aerial Kit client failures."""


class AkProtocolError(AkError):
    """The peer returned bytes that do not describe a valid reply."""


class AkWriteRefused(AkError):
    """A mutation was not requested explicitly or was refused by the board."""


@dataclass(frozen=True)
class AkHello:
    version: int
    product: str
    parameter_count: int
    changed: str
    features: int | None
    config_hash: int | None
    feature_names: tuple[str, ...]


@dataclass(frozen=True)
class AkStatus:
    flight_state: int
    link_live: int
    gps_fix_type: int
    gps_satellites: int
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    latitude: float
    longitude: float
    motors: tuple[int, ...]
    arm_flags: int | None = None
    arm_requested: bool | None = None
    arm_throttle_pct: int | None = None
    arm_tilt_deg: int | None = None
    raw: dict[str, Any] = field(default_factory=dict, compare=False)

    @property
    def arm_reasons(self) -> tuple[str, ...] | None:
        if self.arm_flags is None:
            return None
        return tuple(codec.arm_reasons(self.arm_flags))


def _status_from_dict(data: dict[str, Any]) -> AkStatus:
    arm_flags_raw = data.get("arm_flags")
    arm_requested_raw = data.get("arm_requested")
    arm_throttle_raw = data.get("arm_throttle_pct")
    arm_tilt_raw = data.get("arm_tilt_deg")
    return AkStatus(
        flight_state=int(data["flight_state"]),
        link_live=int(data["link_live"]),
        gps_fix_type=int(data["gps_fix_type"]),
        gps_satellites=int(data["gps_satellites"]),
        roll_deg=float(data["roll_deg"]),
        pitch_deg=float(data["pitch_deg"]),
        yaw_deg=float(data["yaw_deg"]),
        latitude=float(data["lat"]),
        longitude=float(data["lon"]),
        motors=tuple(int(motor) for motor in data["motors"]),
        arm_flags=None if arm_flags_raw is None else int(arm_flags_raw),
        arm_requested=None if arm_requested_raw is None else bool(arm_requested_raw),
        arm_throttle_pct=None if arm_throttle_raw is None else int(arm_throttle_raw),
        arm_tilt_deg=None if arm_tilt_raw is None else int(arm_tilt_raw),
        raw=data,
    )


@dataclass(frozen=True)
class AkTelemetry:
    uptime_ms: int
    status: AkStatus


@dataclass(frozen=True)
class AkParameterValue:
    status: int
    name: str
    value: str


@dataclass(frozen=True)
class AkWriteResult:
    status: int
    message: str

    @property
    def ok(self) -> bool:
        return self.status == 0


@dataclass(frozen=True)
class AkLogInfo:
    count: int


@dataclass(frozen=True)
class AkLogSource:
    source: int
    name: str | None
    count: int | None


@dataclass(frozen=True)
class AkLogRecord:
    values: tuple[int | float, ...]


@dataclass(frozen=True)
class AkParamInfo:
    index: int
    name: str | None
    type: int | None
    group: int | None
    group_name: str | None
    decimals: int | None
    flags: int | None
    secret: bool
    minimum: str | None
    maximum: str | None
    default: str | None
    max_len: int | None
    unavailable: str | None = None


@dataclass(frozen=True)
class AkRcState:
    status: int
    status_name: str
    flags: int
    flag_names: tuple[str, ...]
    protocol: int | None
    protocol_name: str | None
    channels: tuple[int, ...]
    sticks: tuple[int, ...]
    switches: int
    switch_names: tuple[str, ...]
    counters: dict[str, int]


@dataclass(frozen=True)
class AkSensorInfo:
    status: int
    topic: int
    topic_name: str | None
    present: bool
    body: dict[str, Any]


@dataclass(frozen=True)
class AkOutputInfo:
    status: int
    status_name: str
    count: int
    motors: int
    servos: int
    cap_pct: int
    outputs: tuple[dict[str, Any], ...]


@dataclass(frozen=True)
class AkOutputTest:
    status: int
    status_name: str
    op: int
    op_name: str | None
    kind: int
    kind_name: str | None
    index: int
    level_pct: int
    remaining_ms: int


@dataclass(frozen=True)
class AkLogStreamFrame:
    status: int
    source: int
    index: int
    record: AkLogRecord | None


@dataclass(frozen=True)
class AkPreflightLine:
    name: str
    verdict: int
    detail: str


@dataclass(frozen=True)
class AkMissionState:
    status: int
    op: int
    verb: str | None
    active: bool
    requested: bool
    count: int
    index: int
    channel: int
    reached: int
    started: int
    cancelled: int
    hold_alt_mm: int


@dataclass(frozen=True)
class AkCalibrationState:
    status: int
    status_name: str
    verb: int
    verb_name: str | None
    active: bool
    step: int
    faces: int
    samples: int
    rejected: int
    results: tuple[int, ...]
    result_names: tuple[str, ...]


@dataclass(frozen=True)
class AkPerformance:
    status: int
    loops: int
    samples: int
    nominal_us: int
    period_last_us: int
    period_min_us: int
    period_max_us: int
    late: int
    jitter_p50_us: int
    jitter_p99_us: int
    jitter_max_us: int
    jitter_over: int
    section_avg_us_x10: tuple[int, ...]
    section_max_us: tuple[int, ...]
    load_permille: int


@dataclass(frozen=True)
class AkMotorTelemetry:
    status: int
    status_name: str
    count: int
    poles: int
    motors: tuple[dict[str, Any], ...]


class AkClient:
    """Request/response client shared by serial, TCP, UDP and memory transports.

    Read operations may time out. Mutating operations never retry: a board that
    refuses a write has answered, and transmitting it again is not a recovery.
    """

    def __init__(self, transport: Transport, *, timeout: float = 2.0) -> None:
        if not (math.isfinite(timeout) and timeout > 0):
            raise ValueError("timeout must be positive")
        self.transport = transport
        self.timeout = float(timeout)
        self._client = codec.Client(
            lambda _size: transport.read_exact(1, self.timeout),
            transport.write,
        )

    def close(self) -> None:
        self.transport.close()

    def _request(self, command: int, payload: bytes = b"") -> bytes:
        try:
            return cast(bytes, self._client.request(command, payload))
        except (IOError, OSError) as exc:
            raise AkProtocolError(str(exc)) from exc

    def hello(self) -> AkHello:
        try:
            data = codec.parse_hello(self._request(codec.HELLO))
        except (IOError, OSError, struct.error, IndexError, KeyError, ValueError) as exc:
            raise AkProtocolError(f"invalid hello reply: {exc}") from exc
        return AkHello(
            version=int(data["version"]),
            product=str(data["product"]),
            parameter_count=int(data["count"]),
            changed=str(data["changed"]),
            features=data["features"],
            config_hash=data["config_hash"],
            feature_names=tuple(codec.feature_names(data["features"])),
        )

    def status(self) -> AkStatus:
        try:
            data = codec.parse_status(self._request(codec.STATUS))
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid status reply: {exc}") from exc
        return _status_from_dict(data)

    def get_parameter(self, index: int) -> AkParameterValue:
        payload = self._request(codec.PARAM_GET, bytes((index,)))
        if not payload:
            raise AkProtocolError("empty parameter reply")
        status = payload[0]
        if len(payload) == 1:
            return AkParameterValue(status=status, name="", value="")
        try:
            name = codec.c_string(payload, 1)
            value = codec.c_string(payload, 2 + len(name))
        except (IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid parameter reply: {exc}") from exc
        return AkParameterValue(status=status, name=name, value=value)

    def set_parameter(
        self,
        index: int,
        value: str,
        *,
        allow_write: bool = False,
    ) -> AkWriteResult:
        if not allow_write:
            raise AkWriteRefused("AKP parameter writes require allow_write=True")
        payload = self._request(
            codec.PARAM_SET,
            bytes((index,)) + value.encode("ascii"),
        )
        try:
            status, message = codec.set_reply(payload)
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid parameter set reply: {exc}") from exc
        if status != 0:
            reason = message or codec.SET_STATUS.get(status, f"status {status}")
            raise AkWriteRefused(f"parameter write refused: {reason}")
        return AkWriteResult(status=status, message=message)

    def save_parameters(self, *, allow_write: bool = False) -> AkWriteResult:
        if not allow_write:
            raise AkWriteRefused("AKP save requires allow_write=True")
        payload = self._request(codec.PARAM_SAVE)
        if not payload:
            raise AkProtocolError("empty parameter save reply")
        status = payload[0]
        message = codec.c_string(payload, 1) if len(payload) > 1 else ""
        if status != 0:
            reason = message or codec.SET_STATUS.get(status, f"status {status}")
            raise AkWriteRefused(f"parameter save refused: {reason}")
        return AkWriteResult(status=status, message=message)

    def default_parameters(
        self,
        *,
        index: int | None = None,
        allow_write: bool = False,
    ) -> AkWriteResult:
        if not allow_write:
            raise AkWriteRefused("AKP defaults require allow_write=True")
        payload = bytes((1, index & 0xFF)) if index is not None else bytes((2,))
        reply = self._request(codec.PARAM_DEFAULT, payload)
        if not reply:
            raise AkProtocolError("empty parameter defaults reply")
        status = reply[0]
        message = codec.c_string(reply, 1) if len(reply) > 1 else ""
        if status != 0:
            reason = message or codec.SET_STATUS.get(status, f"status {status}")
            raise AkWriteRefused(f"parameter defaults refused: {reason}")
        return AkWriteResult(status=status, message=message)

    def log_info(self) -> AkLogInfo:
        payload = self._request(codec.LOG_INFO)
        if len(payload) != 2:
            raise AkProtocolError(
                f"log info reply must be 2 bytes, got {len(payload)}"
            )
        return AkLogInfo(count=int.from_bytes(payload[0:2], "little"))

    def log_record(self, index: int) -> AkLogRecord:
        payload = self._request(codec.LOG_GET, struct.pack("<H", index))
        if not payload:
            raise AkProtocolError(f"empty log record {index} reply")
        if payload[0] != 0:
            raise AkProtocolError(f"log record {index} refused")
        try:
            values = tuple(codec.parse_log_record(payload))
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid log record {index} reply: {exc}") from exc
        return AkLogRecord(values=values)

    def log_source(self, source: int = 0) -> AkLogSource:
        try:
            count = codec.select_log(self._client, source)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid log source reply: {exc}") from exc
        return AkLogSource(
            source=source,
            name=codec.LOG_SOURCE_NAMES.get(source),
            count=count,
        )

    def telemetry_subscribe(self, hz: int) -> int:
        try:
            return int(codec.subscribe(self._client, hz))
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid telemetry subscribe reply: {exc}") from exc

    def telemetry_next(self) -> AkTelemetry:
        try:
            data = codec.next_telemetry(self._client)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid telemetry frame: {exc}") from exc
        return AkTelemetry(
            uptime_ms=int(data["uptime_ms"]),
            status=_status_from_dict(data),
        )

    def parameter_info(self, first: int = 0, limit: int | None = None) -> tuple[AkParamInfo, ...]:
        try:
            entries = codec.fetch_param_info(self._client, first, limit)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid parameter info reply: {exc}") from exc
        return tuple(
            AkParamInfo(
                index=int(entry["index"]),
                name=entry.get("name"),
                type=entry.get("type"),
                group=entry.get("group"),
                group_name=entry.get("group_name"),
                decimals=entry.get("decimals"),
                flags=entry.get("flags"),
                secret=bool(entry.get("secret", False)),
                minimum=entry.get("min"),
                maximum=entry.get("max"),
                default=entry.get("default"),
                max_len=entry.get("max_len"),
                unavailable=entry.get("unavailable"),
            )
            for entry in entries
        )

    def parameter_help(self, index: int) -> str:
        try:
            return cast(str, codec.fetch_param_help(self._client, index))
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid parameter help reply: {exc}") from exc

    def rc_channels(self) -> AkRcState:
        try:
            data = codec.parse_rc_channels(self._request(codec.RC_CHANNELS))
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid rc channels reply: {exc}") from exc
        return AkRcState(
            status=data["status"],
            status_name=data["status_name"],
            flags=data["flags"],
            flag_names=tuple(data["flag_names"]),
            protocol=data["protocol"],
            protocol_name=data["protocol_name"],
            channels=tuple(data["channels"]),
            sticks=tuple(data["sticks"]),
            switches=data["switches"],
            switch_names=tuple(data["switch_names"]),
            counters={
                name: int(data[name])
                for name in ("bytes", "frames", "crc_errors", "rejected",
                             "lost", "failsafe_frames", "dropped")
            },
        )

    def sensor_info(self, topic: int) -> AkSensorInfo:
        try:
            data = codec.sensor_info(self._client, topic)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid sensor info reply: {exc}") from exc
        return AkSensorInfo(
            status=data["status"],
            topic=data["topic"],
            topic_name=data["topic_name"],
            present=bool(data["present"]),
            body=dict(data["body"] or {}),
        )

    def output_info(self) -> AkOutputInfo:
        try:
            data = codec.output_info(self._client)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid output info reply: {exc}") from exc
        return AkOutputInfo(
            status=data["status"],
            status_name=data["status_name"],
            count=data["count"],
            motors=data["motors"],
            servos=data["servos"],
            cap_pct=data["cap_pct"],
            outputs=tuple(data["outputs"]),
        )

    def output_test(
        self,
        *,
        stop: bool = False,
        kind: int = codec.OUTPUT_MOTOR,
        index: int = 0,
        level_pct: int = 0,
        allow_write: bool = False,
    ) -> AkOutputTest:
        if not allow_write:
            raise AkWriteRefused("output tests require allow_write=True")
        op = codec.OUTPUT_TEST_STOP if stop else codec.OUTPUT_TEST_HOLD
        try:
            data = codec.output_test(self._client, op, kind, index, level_pct)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid output test reply: {exc}") from exc
        return AkOutputTest(**data)

    def start_log_stream(
        self, source: int, start: int, count: int, hz: int
    ) -> tuple[int, int, int, int] | None:
        try:
            return cast(
                tuple[int, int, int, int] | None,
                codec.start_log_stream(self._client, source, start, count, hz),
            )
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid log stream reply: {exc}") from exc

    def next_log_frame(self) -> AkLogStreamFrame:
        try:
            status, source, index, record = codec.next_log_frame(self._client)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid log stream frame: {exc}") from exc
        return AkLogStreamFrame(
            status=status,
            source=source,
            index=index,
            record=AkLogRecord(tuple(record)) if record is not None else None,
        )

    def preflight(self) -> tuple[AkPreflightLine, ...]:
        try:
            lines = codec.fetch_preflight(self._client)
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid preflight reply: {exc}") from exc
        return tuple(
            AkPreflightLine(name=name, verdict=verdict, detail=detail)
            for name, verdict, detail in lines
        )

    def mission(self, verb: int = codec.MISSION_STATUS, *, allow_write: bool = False) -> AkMissionState:
        if verb != codec.MISSION_STATUS and not allow_write:
            raise AkWriteRefused("mission mutations require allow_write=True")
        try:
            data = codec.fetch_mission(self._client, verb)
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid mission reply: {exc}") from exc
        return AkMissionState(**data)

    def calibration_state(self) -> AkCalibrationState:
        try:
            data = codec.calibration_state(self._client)
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid calibration state reply: {exc}") from exc
        return AkCalibrationState(**data)

    def calibrate(
        self,
        verb: int,
        *,
        face: int = 0,
        millivolts: int = 0,
        allow_write: bool = False,
    ) -> AkCalibrationState:
        if not allow_write:
            raise AkWriteRefused("calibration requires allow_write=True")
        try:
            data = codec.calibrate(self._client, verb, face, millivolts)
        except (IOError, OSError, struct.error, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid calibration reply: {exc}") from exc
        return AkCalibrationState(**data)

    def performance(self) -> AkPerformance:
        try:
            data = codec.parse_perf(self._request(codec.PERF))
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid performance reply: {exc}") from exc
        return AkPerformance(
            status=data["status"],
            loops=data["loops"],
            samples=data["samples"],
            nominal_us=data["nominal_us"],
            period_last_us=data["period_last_us"],
            period_min_us=data["period_min_us"],
            period_max_us=data["period_max_us"],
            late=data["late"],
            jitter_p50_us=data["jitter_p50_us"],
            jitter_p99_us=data["jitter_p99_us"],
            jitter_max_us=data["jitter_max_us"],
            jitter_over=data["jitter_over"],
            section_avg_us_x10=tuple(data["section_avg_x10"]),
            section_max_us=tuple(data["section_max_us"]),
            load_permille=data["load_permille"],
        )

    def motor_telemetry(self) -> AkMotorTelemetry:
        try:
            data = codec.parse_motor_telemetry(self._request(codec.MOTOR_TELEMETRY))
        except (IOError, OSError, IndexError, ValueError) as exc:
            raise AkProtocolError(f"invalid motor telemetry reply: {exc}") from exc
        return AkMotorTelemetry(
            status=data["status"],
            status_name=data["status_name"],
            count=data["count"],
            poles=data["poles"],
            motors=tuple(data["motors"]),
        )
