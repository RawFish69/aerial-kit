"""Command-line access to the Aerial Kit communication clients.

The console never opens a device until a subcommand runs. Mutating commands
also require the explicit ``--write`` flag; parsing or ``--help`` has no side
effects.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
import re
import sys
import time
from pathlib import Path
from typing import cast
from urllib.parse import urlsplit

from .akp import AkClient, AkError, AkHello
from .crsf import (
    CRSF_BAUD,
    CRSF_ADDRESS_BROADCAST,
    CRSF_ADDRESS_CRSF_TRANSMITTER,
    CRSF_ADDRESS_ELRS_LUA,
    CRSF_ADDRESS_RADIO_TRANSMITTER,
    CRSF_ADDRESS_RECEIVER,
    CRSF_RX_FC_BAUD,
    CrsfAkpTunnel,
    CaptureReport,
    CrsfChannelMap,
    DriveReport,
    CrsfLink,
    CrsfParameter,
    CrsfParameterClient,
    CrsfError,
    CrsfProtocolError,
    MonitorReport,
    RcSticks,
    SerialTransport,
    capture_link,
    drive_link,
    inject_frames,
    load_crsf_frames_file,
    monitor_link,
    radio_status,
    run_two_board_bench,
    binding_uid,
    format_uid,
    parse_uid,
    unpack_channels,
)
from .mavlink import MavlinkError, MavlinkVehicle
from .msp import (
    ARMING_DISABLE_FAILSAFE_MASK,
    MspClient,
    MspError,
    arming_disable_names,
    identify as identify_msp,
    describe as describe_msp,
    state as msp_state,
)
from .teleop import KEY_HELP, KeyboardTeleopReport, run_keyboard_teleop
from .transport import TcpTransport, UdpTransport
from .transport import Transport


def _transport_from_args(args: argparse.Namespace) -> Transport:
    if args.port:
        return SerialTransport(
            args.port,
            baudrate=args.baud if args.baud is not None else 115_200,
            timeout=args.timeout,
        )
    if not args.host:
        raise ValueError("one of --port, --host or --radio is required")
    parsed = urlsplit(args.host if "://" in args.host else f"tcp://{args.host}")
    if not parsed.hostname or not parsed.port:
        raise ValueError("--host must include host and port, e.g. tcp://127.0.0.1:5760")
    if parsed.scheme == "udp":
        return UdpTransport.connect(
            parsed.hostname, parsed.port, timeout=args.timeout
        )
    if parsed.scheme == "tcp":
        return TcpTransport.connect(
            parsed.hostname, parsed.port, timeout=args.timeout
        )
    raise ValueError(f"unsupported transport scheme {parsed.scheme!r}")


def _radio_link(args: argparse.Namespace) -> CrsfLink:
    if args.radio:
        raise ValueError("--radio is for the fc command, not the radio command")
    if args.port and args.host:
        raise ValueError("choose only one of --port or --host")
    if args.port and args.baud is None:
        args.baud = (
            CRSF_RX_FC_BAUD
            if (
                getattr(args, "radio_action", None) in {"capture", "inject"}
                or (
                    getattr(args, "radio_action", None)
                    in {"uid", "set-uid", "bind-phrase"}
                    and getattr(args, "role", "auto") == "rx"
                )
            )
            else CRSF_BAUD
        )
    if not args.port and not args.host:
        raise ValueError("radio requires --port or --host")
    transport = _transport_from_args(args)
    return CrsfLink(transport)


def _write_json(path: str | None, value: object) -> None:
    text = json.dumps(value, indent=2, sort_keys=True) + "\n"
    if path == "-":
        sys.stdout.write(text)
    elif path:
        Path(path).write_text(text, encoding="utf-8")


def _print_monitor(report: MonitorReport) -> None:
    print(
        f"status={report.status} duration={report.duration_sec:.3f}s "
        f"bytes={report.bytes_read} frames={report.frames} "
        f"crc_errors={report.crc_errors} resyncs={report.resyncs} "
        f"framing_errors={report.framing_errors}"
    )
    for name, count in report.frames_by_type.items():
        age = report.last_seen_seconds.get(name)
        print(f"{name:20s} {count:8d} last_seen={age:.3f}s")


def _print_capture(report: CaptureReport) -> None:
    channels = (
        " ".join(str(value) for value in report.channels)
        if report.channels is not None
        else "none"
    )
    print(
        f"status={report.status} duration={report.duration_sec:.3f}s "
        f"frames={report.frames} rc_frames={report.rc_frames} "
        f"cadence={report.rc_cadence_hz or 0:.3f}Hz "
        f"missed={report.missed_intervals} crc_errors={report.crc_errors} "
        f"resyncs={report.resyncs} framing_errors={report.framing_errors}"
    )
    print(f"channels={channels}")


def _print_drive(report: DriveReport) -> None:
    print(
        f"pattern={report.pattern} sent={report.frames_sent} "
        f"rate={report.actual_hz:.3f}Hz requested={report.requested_hz:.3f}Hz "
        f"arm_hold_completed={str(report.arm_hold_completed).lower()} "
        f"disarmed_at_end={str(report.disarmed_at_end).lower()} "
        f"link_statistics={report.link_statistics_frames} "
        f"telemetry={','.join(sorted(report.telemetry)) or 'none'}"
    )
    if report.error:
        print(f"error={report.error}")


def _print_keyboard_teleop(report: KeyboardTeleopReport) -> None:
    print(
        f"sent={report.frames_sent} rate={report.actual_hz:.3f}Hz "
        f"stop={report.stop_reason} "
        f"arm_hold_completed={str(report.arm_hold_completed).lower()} "
        f"disarmed_at_end={str(report.disarmed_at_end).lower()} "
        f"link_statistics={report.link_statistics_frames} "
        f"telemetry={','.join(sorted(report.telemetry)) or 'none'}"
    )
    if report.error:
        print(f"error={report.error}")


def _radio_status(args: argparse.Namespace) -> int:
    if not args.port:
        raise ValueError("radio status currently requires --port")
    baud = args.baud if args.baud is not None else CRSF_BAUD
    transport = SerialTransport(args.port, baudrate=baud, timeout=args.timeout)
    try:
        report = radio_status(
            transport,
            path=args.port,
            logical_baud=baud,
            role=args.role,
            timeout=args.timeout,
        )
    finally:
        transport.close()
    if args.json:
        _write_json(args.json, report.to_dict())
    if args.json != "-":
        print(
            f"path={report.path} usb_serial={report.usb_serial or 'unknown'} "
            f"logical_baud={report.logical_baud} role={report.role}"
        )
        print(
            f"product={report.product} origin=0x{report.origin:02x} "
            f"destination=0x{report.destination:02x} "
            f"firmware={report.firmware_string} "
            f"firmware_raw=0x{report.firmware_version:08x} "
            f"parameters={report.parameter_count} "
            f"parameter_version={report.parameter_version}"
        )
    return 0


def _uid_client(
    link: CrsfLink,
    *,
    role: str,
    timeout: float,
) -> CrsfParameterClient:
    if role == "auto":
        probe = CrsfParameterClient(
            link,
            destination=CRSF_ADDRESS_BROADCAST,
            origin=CRSF_ADDRESS_ELRS_LUA,
            timeout=timeout,
        )
        info = probe.ping(timeout=max(3.0, timeout))
        destination = (
            CRSF_ADDRESS_RECEIVER
            if info.origin == CRSF_ADDRESS_RECEIVER
            else CRSF_ADDRESS_CRSF_TRANSMITTER
        )
    else:
        destination = (
            CRSF_ADDRESS_RECEIVER
            if role == "rx"
            else CRSF_ADDRESS_CRSF_TRANSMITTER
        )
    return CrsfParameterClient(
        link,
        destination=destination,
        origin=CRSF_ADDRESS_ELRS_LUA,
        timeout=timeout,
    )


def _parameter_client(
    link: CrsfLink,
    *,
    role: str,
    timeout: float,
) -> CrsfParameterClient:
    if role == "rx":
        destination = CRSF_ADDRESS_RECEIVER
    elif role == "tx":
        destination = CRSF_ADDRESS_CRSF_TRANSMITTER
    else:
        info = CrsfParameterClient(
            link,
            destination=CRSF_ADDRESS_BROADCAST,
            origin=CRSF_ADDRESS_RADIO_TRANSMITTER,
            timeout=timeout,
        ).ping(timeout=max(3.0, timeout))
        destination = (
            CRSF_ADDRESS_RECEIVER
            if info.origin == CRSF_ADDRESS_RECEIVER
            else CRSF_ADDRESS_CRSF_TRANSMITTER
        )
    return CrsfParameterClient(
        link,
        destination=destination,
        # The RX OTA connector already claims the normal handset address
        # (0xEA), which would steer parameter replies onto RF instead of USB.
        # ELRS Lua is the host-management origin and resolves to the USB
        # connector on both roles.
        origin=CRSF_ADDRESS_ELRS_LUA,
        timeout=timeout,
    )


def _role_for_uid(client: CrsfParameterClient) -> str:
    return "rx" if client.destination == CRSF_ADDRESS_RECEIVER else "tx"


def _read_uid_for_link(
    link: CrsfLink,
    *,
    role: str,
    timeout: float,
) -> tuple[CrsfParameterClient, bytes]:
    client = _uid_client(link, role=role, timeout=timeout)
    return client, client.read_uid(attempts=2, timeout=max(4.0, timeout))


def _radio_uid(args: argparse.Namespace) -> int:
    link = _radio_link(args)
    try:
        client, uid = _read_uid_for_link(
            link,
            role=args.role,
            timeout=args.timeout,
        )
        if args.json != "-":
            print(
                f"role={_role_for_uid(client)} uid={format_uid(uid)} "
                f"unbound={str(uid == bytes(6)).lower()}"
            )
        if args.json:
            _write_json(
                args.json,
                {
                    "role": _role_for_uid(client),
                    "uid": format_uid(uid),
                    "unbound": uid == bytes(6),
                },
            )
    finally:
        link.close()
    return 0


def _radio_diag(args: argparse.Namespace) -> int:
    if not args.port:
        raise ValueError("radio diag requires --port")
    baud = args.baud
    if baud is None:
        baud = CRSF_RX_FC_BAUD if args.role == "rx" else CRSF_BAUD
    transport = SerialTransport(
        args.port,
        baudrate=baud,
        timeout=0.1,
        dtr=False,
        rts=False,
    )
    deadline = time.monotonic() + max(0.5, args.duration)
    raw = bytearray()
    try:
        while (remaining := deadline - time.monotonic()) > 0:
            raw.extend(transport.read(4096, min(0.2, remaining)))
            text = raw.decode("ascii", "ignore")
            if "AK-BOOT " in text and not getattr(args, "watch_rf", False):
                break
    finally:
        transport.close()

    text = raw.decode("ascii", "ignore")
    boot_line = next(
        (line for line in text.splitlines() if line.startswith("AK-BOOT ")),
        None,
    )
    if boot_line is None:
        raise TimeoutError(
            f"no AK-BOOT diagnostic line arrived from {args.port} "
            f"within {max(0.5, args.duration):g}s"
        )
    fields = {
        key: value
        for key, value in re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", boot_line)
    }
    rf_lines = [
        line for line in text.splitlines() if line.startswith("AK-RF ")
    ]
    result = {
        "path": args.port,
        "logical_baud": baud,
        "line": boot_line,
        "fields": fields,
        "rf_lines": rf_lines,
        "last_rf_fields": (
            {
                key: value
                for key, value in re.findall(
                    r"([A-Za-z0-9_]+)=([^\s]+)", rf_lines[-1]
                )
            }
            if rf_lines
            else None
        ),
    }
    if args.json:
        _write_json(args.json, result)
    if args.json != "-":
        print(boot_line)
    return 0


def _radio_identity_write(
    args: argparse.Namespace,
    *,
    phrase: str | None,
    uid_text: str | None,
) -> int:
    _require_write(args)
    if phrase is None and uid_text is None:
        raise ValueError("radio set-uid requires a UID")
    expected = binding_uid(phrase) if phrase is not None else parse_uid(uid_text or "")
    # With --json - the progress lines go to stderr so stdout stays JSON.
    progress = sys.stderr if args.json == "-" else sys.stdout
    first = _radio_link(args)
    try:
        client, before = _read_uid_for_link(
            first,
            role=args.role,
            timeout=args.timeout,
        )
        role = _role_for_uid(client)
        print(
            f"before role={role} uid={format_uid(before)} "
            f"unbound={str(before == bytes(6)).lower()}",
            file=progress,
        )
        if phrase is None:
            client.write_uid(expected, allow_write=True)
            operation = "set-uid"
        else:
            client.write_binding_phrase(phrase, allow_write=True)
            operation = "bind-phrase"
        print(
            f"operation={operation} write_sent=true expected_uid={format_uid(expected)}",
            file=progress,
        )
    finally:
        first.close()

    time.sleep(max(0.0, args.reboot_wait))
    second = _radio_link(args)
    try:
        client, after = _read_uid_for_link(
            second,
            role=role,
            timeout=args.timeout,
        )
        if after != expected:
            raise CrsfProtocolError(
                f"UID readback mismatch after {operation}: "
                f"expected {format_uid(expected)}, got {format_uid(after)}"
            )
        print(
            f"verified role={_role_for_uid(client)} uid={format_uid(after)}",
            file=progress,
        )
        if args.json:
            _write_json(
                args.json,
                {
                    "operation": operation,
                    "role": _role_for_uid(client),
                    "before_uid": format_uid(before),
                    "uid": format_uid(after),
                    "verified": True,
                },
            )
    finally:
        second.close()
    return 0


def _pair_uid(
    path: str,
    *,
    role: str,
    timeout: float,
) -> bytes:
    transport = SerialTransport(
        path,
        baudrate=CRSF_BAUD if role == "tx" else CRSF_RX_FC_BAUD,
        timeout=timeout,
    )
    link = CrsfLink(transport)
    try:
        _, uid = _read_uid_for_link(link, role=role, timeout=timeout)
        return uid
    finally:
        link.close()


def _pair_write_phrase(
    path: str,
    *,
    role: str,
    phrase: str,
    timeout: float,
    reboot_wait: float,
) -> tuple[bytes, bytes]:
    transport = SerialTransport(
        path,
        baudrate=CRSF_BAUD if role == "tx" else CRSF_RX_FC_BAUD,
        timeout=timeout,
    )
    link = CrsfLink(transport)
    try:
        client, before = _read_uid_for_link(link, role=role, timeout=timeout)
        client.write_binding_phrase(phrase, allow_write=True)
    finally:
        link.close()
    time.sleep(max(0.0, reboot_wait))
    after = _pair_uid(path, role=role, timeout=timeout)
    return before, after


def _radio_pair(args: argparse.Namespace) -> int:
    _require_write(args)
    if not args.tx or not args.rx:
        raise ValueError("radio pair requires --tx and --rx")
    if args.tx == args.rx:
        raise ValueError("--tx and --rx must be distinct USB endpoints")
    phrase = getattr(args, "phrase", None)
    if phrase is None and getattr(args, "field", None) is not None:
        phrase = str(args.field)
    if phrase is None:
        raise ValueError("radio pair requires a binding phrase")

    started_at = datetime.now(timezone.utc).isoformat()
    expected = binding_uid(phrase)
    tx_before, tx_after = _pair_write_phrase(
        args.tx,
        role="tx",
        phrase=phrase,
        timeout=args.timeout,
        reboot_wait=args.reboot_wait,
    )
    rx_before, rx_after = _pair_write_phrase(
        args.rx,
        role="rx",
        phrase=phrase,
        timeout=args.timeout,
        reboot_wait=args.reboot_wait,
    )
    if tx_after != expected or rx_after != expected or tx_after != rx_after:
        raise CrsfProtocolError(
            "pair readback mismatch: "
            f"expected {format_uid(expected)}, TX {format_uid(tx_after)}, "
            f"RX {format_uid(rx_after)}"
        )
    if tx_after == bytes(6):
        raise CrsfProtocolError("pair readback is all zero; the endpoints are unbound")

    tx_transport = SerialTransport(args.tx, baudrate=CRSF_BAUD, timeout=0.05)
    rx_transport = SerialTransport(args.rx, baudrate=CRSF_RX_FC_BAUD, timeout=0.05)
    try:
        bench = run_two_board_bench(
            tx_transport,
            rx_transport,
            tx_path=args.tx,
            rx_path=args.rx,
            duration=args.duration,
            hz=args.hz,
            channel_map=_radio_channel_map(args),
        )
    finally:
        tx_transport.close()
        rx_transport.close()

    result = {
        "started_at": started_at,
        "ended_at": datetime.now(timezone.utc).isoformat(),
        "tx_path": args.tx,
        "rx_path": args.rx,
        "expected_uid": format_uid(expected),
        "tx_before_uid": format_uid(tx_before),
        "rx_before_uid": format_uid(rx_before),
        "tx_uid": format_uid(tx_after),
        "rx_uid": format_uid(rx_after),
        "uids_match": True,
        "bench": bench.to_dict(),
        "overall": bench.overall,
    }
    if args.json:
        _write_json(args.json, result)
    if args.json != "-":
        print(f"uid_binding=verified uid={format_uid(tx_after)}")
        for name, status in bench.requirements.items():
            print(f"{name}={status}")
        print(f"overall={bench.overall}")
    return 0 if bench.overall == "PASS" else 1


def _radio_bench(args: argparse.Namespace) -> int:
    _require_write(args)
    if not args.tx or not args.rx:
        raise ValueError("radio bench requires --tx and --rx")
    if args.tx == args.rx:
        raise ValueError("--tx and --rx must be distinct USB endpoints")
    tx_transport = SerialTransport(args.tx, baudrate=CRSF_BAUD, timeout=0.05)
    rx_transport = SerialTransport(args.rx, baudrate=CRSF_RX_FC_BAUD, timeout=0.05)
    try:
        tx_link = CrsfLink(tx_transport)
        rx_link = CrsfLink(rx_transport)
        _, tx_uid = _read_uid_for_link(
            tx_link,
            role="tx",
            timeout=args.timeout,
        )
        _, rx_uid = _read_uid_for_link(
            rx_link,
            role="rx",
            timeout=args.timeout,
        )
        if tx_uid != rx_uid:
            raise CrsfProtocolError(
                "refusing the two-board RF test: TX UID "
                f"{format_uid(tx_uid)} does not match RX UID {format_uid(rx_uid)}"
            )
        if tx_uid == bytes(6):
            raise CrsfProtocolError(
                "refusing the two-board RF test: both endpoints are unbound"
            )
        print(
            f"binding=verified uid={format_uid(tx_uid)}",
            file=sys.stderr if args.json == "-" else sys.stdout,
        )
        report = run_two_board_bench(
            tx_transport,
            rx_transport,
            tx_path=args.tx,
            rx_path=args.rx,
            duration=args.duration,
            hz=args.hz,
            channel_map=_radio_channel_map(args),
        )
    finally:
        tx_transport.close()
        rx_transport.close()
    if args.json:
        _write_json(args.json, report.to_dict())
    if args.json != "-":
        for name, status in report.requirements.items():
            print(f"{name}={status}")
        print(f"overall={report.overall}")
    return 0 if report.overall == "PASS" else 1


def _require_write(args: argparse.Namespace) -> None:
    if not args.write:
        raise PermissionError("this command changes a device; pass --write explicitly")


def _radio_channel_map(args: argparse.Namespace) -> CrsfChannelMap:
    profile = getattr(args, "profile", "aerial-kit")
    defaults = (
        {"arm": 5, "mode": 7}
        if profile == "betaflight"
        else {"arm": 6, "mode": 5}
    )
    arm = getattr(args, "arm_channel", None)
    mode = getattr(args, "mode_channel", None)
    velocity = getattr(args, "velocity_channel", None)
    return CrsfChannelMap(
        arm=int(defaults["arm"] if arm is None else arm),
        mode=int(defaults["mode"] if mode is None else mode),
        velocity=int(0 if velocity is None else velocity),
    )


def _radio_sticks(text: str | None) -> RcSticks | None:
    if text is None:
        return None
    parts = text.split(",")
    if len(parts) != 4:
        raise ValueError("--sticks requires roll,pitch,yaw,throttle")
    try:
        roll, pitch, yaw, throttle = (float(part) for part in parts)
    except ValueError as exc:
        raise ValueError("--sticks values must be numeric") from exc
    if any(not -1.0 <= value <= 1.0 for value in (roll, pitch, yaw)):
        raise ValueError("roll, pitch and yaw sticks must be in -1..1")
    if not 0.0 <= throttle <= 1.0:
        raise ValueError("throttle stick must be in 0..1")
    return RcSticks(roll=roll, pitch=pitch, yaw=yaw, throttle=throttle)


def _print_parameter(parameter: CrsfParameter) -> None:
    value = "" if parameter.value is None else parameter.value
    print(
        f"{parameter.id:3d} {parameter.name:24s} {str(value):16s} "
        f"{parameter.type}"
    )


def _radio(args: argparse.Namespace) -> int:
    if args.radio_action in {"get", "set"}:
        if args.field is None:
            raise ValueError(f"radio {args.radio_action} requires FIELD")
        try:
            args.field = int(args.field)
        except (TypeError, ValueError) as exc:
            raise ValueError("radio field must be an integer") from exc
    if args.radio_action == "set":
        if args.value is None:
            raise ValueError("radio set requires FIELD and VALUE")
        try:
            args.value = int(args.value)
        except (TypeError, ValueError) as exc:
            raise ValueError("radio value must be an integer") from exc
    if args.radio_action in {"set", "bind", "drive", "teleop", "inject", "bench"}:
        _require_write(args)
    requested_sticks = _radio_sticks(getattr(args, "sticks", None))
    if requested_sticks is not None and not getattr(args, "confirm_arm", False):
        raise PermissionError(
            "a custom stick command can arm; pass --confirm-arm explicitly"
        )
    if args.radio_action == "teleop" and not getattr(args, "confirm_arm", False):
        raise PermissionError("radio teleop requires --confirm-arm explicitly")
    if args.radio_action == "bench":
        return _radio_bench(args)
    if args.radio_action == "pair":
        return _radio_pair(args)
    if args.radio_action == "status":
        return _radio_status(args)
    if args.radio_action == "uid":
        return _radio_uid(args)
    if args.radio_action == "diag":
        return _radio_diag(args)
    if args.radio_action == "set-uid":
        value = args.uid if getattr(args, "uid", None) is not None else args.field
        return _radio_identity_write(args, phrase=None, uid_text=value)
    if args.radio_action == "bind-phrase":
        value = args.phrase if getattr(args, "phrase", None) is not None else args.field
        if value is None:
            raise ValueError("radio bind-phrase requires a phrase")
        return _radio_identity_write(args, phrase=str(value), uid_text=None)
    if args.radio_action == "teleop":
        link = _radio_link(args)
        instructions = (
            f"{KEY_HELP}. Press Enter to arm. Bound duration: "
            f"{args.duration:.1f}s."
        )
        print(
            instructions,
            file=sys.stderr if args.json == "-" else sys.stdout,
        )
        try:
            report = run_keyboard_teleop(
                link.transport,
                hz=args.hz,
                duration=args.duration,
                arm_hold_sec=args.arm_hold,
                allow_write=True,
                confirm_arm=True,
                channel_map=_radio_channel_map(args),
                stick_step=args.stick_step,
                status=lambda message: print(
                    message,
                    file=sys.stderr if args.json == "-" else sys.stdout,
                ),
            )
        finally:
            link.transport.close()
        if args.json:
            _write_json(args.json, report.to_dict())
        if args.json != "-":
            _print_keyboard_teleop(report)
        return 0 if report.passed else 1
    if args.radio_action == "inject" and not args.file:
        raise ValueError("radio inject requires --file")
    link = _radio_link(args)
    transport = link.transport
    try:
        client = (
            _parameter_client(link, role=args.role, timeout=args.timeout)
            if args.radio_action in {"params", "get", "set"}
            else CrsfParameterClient(link, timeout=args.timeout)
        )
        if args.radio_action == "params":
            def parameter_progress(parameter: CrsfParameter) -> None:
                print(
                    f"field={parameter.id} parent={parameter.parent} "
                    f"type={parameter.type} name={parameter.name}",
                    file=sys.stderr,
                    flush=True,
                )

            parameters = list(
                client.read_parameter_tree(on_parameter=parameter_progress).values()
            )
            if args.json != "-":
                for parameter in parameters:
                    _print_parameter(parameter)
            if args.json:
                _write_json(
                    args.json,
                    {"parameters": [asdict(item) for item in parameters]},
                )
        elif args.radio_action == "get":
            parameter = client.read_parameter(args.field)
            if args.json != "-":
                _print_parameter(parameter)
            if args.json:
                _write_json(args.json, {"parameter": asdict(parameter)})
        elif args.radio_action == "set":
            result = client.write_parameter(args.field, args.value, allow_write=True)
            if args.json != "-":
                if result is None:
                    print("parameter write sent")
                else:
                    _print_parameter(result)
            if args.json:
                _write_json(
                    args.json,
                    {
                        "write_sent": True,
                        "parameter": None if result is None else asdict(result),
                    },
                )
        elif args.radio_action == "bind":
            client.bind(allow_write=True)
            if args.json != "-":
                print("bind command sent")
            if args.json:
                _write_json(args.json, {"bind_sent": True})
        elif args.radio_action == "channels":
            frames = link.poll(512, timeout=args.timeout)
            for frame in frames:
                if frame.frame_type == 0x16 and len(frame.payload) == 22:
                    channels = list(unpack_channels(frame.payload))
                    if args.json != "-":
                        print(" ".join(map(str, channels)))
                    if args.json:
                        _write_json(args.json, {"channels": channels})
                    return 0
            raise TimeoutError("no RC_CHANNELS_PACKED frame arrived")
        elif args.radio_action == "monitor":
            monitor_report = monitor_link(transport, duration=args.duration)
            if args.json:
                _write_json(args.json, monitor_report.to_dict())
            if args.json != "-":
                _print_monitor(monitor_report)
            return 0 if monitor_report.passed else 1
        elif args.radio_action == "drive":
            drive_report = drive_link(
                transport,
                hz=args.hz,
                duration=args.duration,
                pattern=args.pattern,
                arm_hold_sec=args.arm_hold,
                allow_write=True,
                channel_map=_radio_channel_map(args),
                sticks=requested_sticks,
            )
            if args.json:
                _write_json(args.json, drive_report.to_dict())
            if args.json != "-":
                _print_drive(drive_report)
            return 0 if drive_report.passed else 1
        elif args.radio_action == "capture":
            capture_report = capture_link(transport, duration=args.duration)
            if args.json:
                _write_json(args.json, capture_report.to_dict())
            if args.json != "-":
                _print_capture(capture_report)
            return 0 if capture_report.passed else 1
        elif args.radio_action == "inject":
            if not args.file:
                raise ValueError("radio inject requires --file")
            raw_frames = load_crsf_frames_file(args.file)
            inject_report = inject_frames(transport, raw_frames, allow_write=True)
            if args.json:
                _write_json(args.json, inject_report.to_dict())
            if args.json != "-":
                print(
                    f"injected={inject_report.frames} duration={inject_report.duration_sec:.3f}s "
                    f"types={','.join(f'0x{value:02x}' for value in inject_report.frame_types)}"
                )
            return 0 if inject_report.passed else 1
    finally:
        link.close()
    return 0


def _akp_client(args: argparse.Namespace) -> AkClient:
    if args.radio:
        link = CrsfLink(
            SerialTransport(args.radio, baudrate=CRSF_BAUD, timeout=args.timeout)
        )
        return AkClient(CrsfAkpTunnel(link), timeout=args.timeout)
    return AkClient(_transport_from_args(args), timeout=args.timeout)


@dataclass
class _FcSession:
    protocol: str
    client: AkClient | MspClient
    transport: Transport
    identity: AkHello | dict[str, object]


def _connect_fc(args: argparse.Namespace) -> _FcSession:
    requested = getattr(args, "protocol", "auto")
    if args.radio:
        if requested == "betaflight":
            raise ValueError("MSP/Betaflight is not carried over the AKP radio tunnel")
        link = CrsfLink(
            SerialTransport(args.radio, baudrate=CRSF_BAUD, timeout=args.timeout)
        )
        client = AkClient(CrsfAkpTunnel(link), timeout=args.timeout)
        try:
            hello = client.hello()
        except BaseException:
            link.transport.close()
            raise
        return _FcSession("akp", client, link.transport, hello)

    transport = _transport_from_args(args)
    if requested == "akp":
        client = AkClient(transport, timeout=args.timeout)
        try:
            hello = client.hello()
        except BaseException:
            transport.close()
            raise
        return _FcSession("akp", client, transport, hello)

    msp_client = MspClient(
        transport.read,
        transport.write,
        timeout=args.timeout,
    )
    if requested == "betaflight":
        try:
            identity = identify_msp(msp_client)
        except BaseException:
            transport.close()
            raise
        return _FcSession("betaflight", msp_client, transport, identity)

    akp_client = AkClient(transport, timeout=args.timeout)
    try:
        return _FcSession("akp", akp_client, transport, akp_client.hello())
    except (AkError, OSError, TimeoutError) as akp_error:
        try:
            identity = identify_msp(msp_client)
        except (MspError, OSError, TimeoutError) as msp_error:
            transport.close()
            raise TimeoutError(
                "no Aerial Kit or Betaflight reply; "
                f"AKP: {akp_error}; MSP: {msp_error}"
            ) from msp_error
        return _FcSession("betaflight", msp_client, transport, identity)


def _fc_identity_line(session: _FcSession) -> str:
    if session.protocol == "akp":
        assert isinstance(session.identity, AkHello)
        hello = session.identity
        return (
            f"protocol=akp product={hello.product} firmware={hello.version} "
            f"parameters={hello.parameter_count} changed={hello.changed}"
        )
    identity = session.identity
    assert isinstance(identity, dict)
    return f"protocol=betaflight {describe_msp(identity)}"


def _fc_identity_data(session: _FcSession) -> dict[str, object]:
    if session.protocol == "akp":
        assert isinstance(session.identity, AkHello)
        return {"protocol": "akp", **asdict(session.identity)}
    assert isinstance(session.identity, dict)
    return {"protocol": "betaflight", **session.identity}


def _fc_state(session: _FcSession) -> dict[str, object]:
    if session.protocol == "akp":
        assert isinstance(session.client, AkClient)
        status = session.client.status()
        reasons = status.arm_reasons
        return {
            "armed": int(status.flight_state),
            "link_live": status.link_live,
            "roll_deg": status.roll_deg,
            "pitch_deg": status.pitch_deg,
            "yaw_deg": status.yaw_deg,
            "gps_fix_type": status.gps_fix_type,
            "gps_satellites": status.gps_satellites,
            "latitude": status.latitude,
            "longitude": status.longitude,
            "motors": list(status.motors),
            "arm_flags": status.arm_flags,
            "arm_reasons": None if reasons is None else list(reasons),
            "arm_requested": status.arm_requested,
            "arm_throttle_pct": status.arm_throttle_pct,
            "arm_tilt_deg": status.arm_tilt_deg,
        }
    assert isinstance(session.client, MspClient)
    state = dict(msp_state(session.client))
    state["armed"] = state.get("flight_state")
    return state


def _print_fc_state(state: dict[str, object]) -> None:
    link_value = state.get("link_live")
    link = (
        "unknown"
        if link_value is None
        else "live"
        if _as_int(link_value) != 0
        else "down"
    )
    fields = [
        f"armed={_as_int(state.get('armed', 0))}",
        f"link={link}",
        f"roll_deg={_as_float(state.get('roll_deg', 0.0)):.1f}",
        f"pitch_deg={_as_float(state.get('pitch_deg', 0.0)):.1f}",
        f"yaw_deg={_as_float(state.get('yaw_deg', 0.0)):.1f}",
    ]
    if state.get("vbat_v") is not None:
        fields.append(f"vbat_v={_as_float(state['vbat_v']):.2f}")
    if state.get("mah") is not None:
        fields.append(f"mah={_as_int(state['mah'])}")
    if state.get("gps_fix_type") is not None:
        fields.append(f"gps_fix={state['gps_fix_type']}")
        fields.append(f"sats={state.get('gps_satellites')}")
    arm_reasons = state.get("arm_reasons")
    if isinstance(arm_reasons, list) and arm_reasons:
        fields.append("arm_blocked=" + ",".join(str(r) for r in arm_reasons))
    print(" ".join(fields))


def _as_int(value: object) -> int:
    if isinstance(value, (bool, int, float, str, bytes, bytearray)):
        return int(value)
    raise ValueError(f"{value!r} is not an integer value")


def _as_float(value: object) -> float:
    if isinstance(value, (bool, int, float, str, bytes, bytearray)):
        return float(value)
    raise ValueError(f"{value!r} is not a numeric value")


def _require_fc_disarmed(session: _FcSession) -> None:
    state = _fc_state(session)
    armed = state.get("armed")
    if armed is None:
        raise PermissionError("the flight controller did not report an armed state")
    if _as_int(armed) != 0:
        raise PermissionError("the flight controller is armed; refusing the operation")


def _fc_argument_value(args: argparse.Namespace) -> object | None:
    positional = cast(object | None, getattr(args, "fc_value", None))
    if positional is not None:
        return positional
    return cast(object | None, args.value)


def _fc_selected_name(args: argparse.Namespace) -> str | None:
    named = cast(object, args.name)
    if isinstance(named, list) and named:
        return str(named[0])
    if isinstance(named, str) and named:
        return named
    field = cast(object, getattr(args, "field", None))
    return field if isinstance(field, str) and field else None


def _akp_index_for_name(client: AkClient, name: str) -> int:
    for item in client.parameter_info():
        if item.name == name:
            return int(item.index)
    raise ValueError(f"Aerial Kit has no parameter named {name!r}")


def _fc_index(args: argparse.Namespace, client: AkClient) -> int:
    if args.index is not None:
        return int(args.index)
    name = _fc_selected_name(args)
    if not name:
        raise ValueError("fc get/set requires --index or a parameter/setting name")
    if name.isdigit():
        return int(name)
    return _akp_index_for_name(client, name)


def _fc_msp_setting_name(args: argparse.Namespace) -> str:
    name = _fc_selected_name(args)
    if not name:
        raise ValueError("Betaflight settings are selected by name, not by index")
    return name


def _fc(session: _FcSession, args: argparse.Namespace) -> int:
    action = args.fc_action
    if action in {"hello", "info"}:
        if args.json != "-":
            print(_fc_identity_line(session))
        if args.json:
            _write_json(args.json, _fc_identity_data(session))
        return 0

    if action == "status":
        state = _fc_state(session)
        identity = _fc_identity_line(session)
        if args.json != "-":
            print(identity)
            _print_fc_state(state)
        if args.json:
            _write_json(args.json, {"identity": identity, "state": state})
        return 0

    if action == "params":
        if session.protocol == "akp":
            assert isinstance(session.client, AkClient)
            items = session.client.parameter_info()
            if args.json != "-":
                for item in items:
                    print(
                        f"{item.index:3d} {item.name or '':24s} "
                        f"{item.type if item.type is not None else ''} "
                        f"{item.group_name or ''}"
                    )
            if args.json:
                _write_json(
                    args.json,
                    {
                        "protocol": "akp",
                        "parameters": [asdict(item) for item in items],
                    },
                )
            return 0
        assert isinstance(session.client, MspClient)
        names = args.name or []
        if not names:
            message = (
                "Betaflight does not enumerate settings; use "
                "`--name NAME` (repeatable) or `ak fc get NAME`."
            )
            if args.json != "-":
                print(message)
            if args.json:
                _write_json(
                    args.json,
                    {
                        "protocol": "betaflight",
                        "settings": [],
                        "note": message,
                    },
                )
            return 0
        settings = [
            {"name": name, "setting": session.client.setting(name)}
            for name in names
        ]
        if args.json != "-":
            for setting_item in settings:
                print(setting_item["setting"])
        if args.json:
            _write_json(
                args.json,
                {"protocol": "betaflight", "settings": settings},
            )
        return 0

    if action == "get":
        if session.protocol == "akp":
            assert isinstance(session.client, AkClient)
            value = session.client.get_parameter(_fc_index(args, session.client))
            if args.json != "-":
                print(f"{value.name}={value.value} status={value.status}")
            if args.json:
                _write_json(
                    args.json,
                    {"protocol": "akp", "parameter": asdict(value)},
                )
        else:
            assert isinstance(session.client, MspClient)
            name = _fc_msp_setting_name(args)
            setting_text = session.client.setting(name)
            if args.json != "-":
                print(setting_text)
            if args.json:
                _write_json(
                    args.json,
                    {"protocol": "betaflight", "name": name, "setting": setting_text},
                )
        return 0

    if action == "set":
        _require_write(args)
        raw_value = _fc_argument_value(args)
        if raw_value is None:
            raise ValueError("fc set requires a value")
        _require_fc_disarmed(session)
        if session.protocol == "akp":
            assert isinstance(session.client, AkClient)
            result = session.client.set_parameter(
                _fc_index(args, session.client),
                str(raw_value),
                allow_write=True,
            )
            if args.json != "-":
                print(f"status={result.status} {result.message}")
            if args.json:
                _write_json(
                    args.json,
                    {"protocol": "akp", "result": asdict(result)},
                )
        else:
            assert isinstance(session.client, MspClient)
            value_text = session.client.set_setting(
                _fc_msp_setting_name(args),
                raw_value,
                allow_write=True,
            )
            if args.json != "-":
                print(value_text)
            if args.json:
                _write_json(
                    args.json,
                    {
                        "protocol": "betaflight",
                        "name": _fc_msp_setting_name(args),
                        "setting": value_text,
                    },
                )
        return 0

    if action == "save":
        _require_write(args)
        _require_fc_disarmed(session)
        if session.protocol == "akp":
            assert isinstance(session.client, AkClient)
            result = session.client.save_parameters(allow_write=True)
            if args.json != "-":
                print(f"status={result.status} {result.message}")
            if args.json:
                _write_json(
                    args.json,
                    {"protocol": "akp", "result": asdict(result)},
                )
        else:
            assert isinstance(session.client, MspClient)
            session.client.save(allow_write=True)
            message = "save acknowledged by the flight controller"
            if args.json != "-":
                print(message)
            if args.json:
                _write_json(
                    args.json,
                    {
                        "protocol": "betaflight",
                        "saved": True,
                        "message": message,
                    },
                )
        return 0

    if action in {"telemetry", "monitor"}:
        product = args.duration * args.hz
        if not math.isfinite(product):
            raise ValueError("duration * hz must be finite")
        samples = 1 if action == "telemetry" else max(1, int(round(product)))
        interval = 0.0 if action == "telemetry" else 1.0 / max(1.0, args.hz)
        rows: list[dict[str, object]] = []
        for number in range(samples):
            state = _fc_state(session)
            rows.append({"time": time.time(), "state": state})
            if args.json != "-":
                _print_fc_state(state)
            if number + 1 < samples:
                time.sleep(interval)
        if args.json:
            _write_json(args.json, rows)
        return 0

    if action == "rc":
        if session.protocol == "akp":
            assert isinstance(session.client, AkClient)
            rc = session.client.rc_channels()
            output = {
                "protocol": "akp",
                "status": rc.status_name,
                "protocol_name": rc.protocol_name,
                "link_live": "link" in rc.flag_names,
                "flags": list(rc.flag_names),
                "channels": list(rc.channels),
                "counters": rc.counters,
                "observed_at": time.time(),
            }
            if args.json != "-":
                print(
                    f"status={rc.status_name} protocol={rc.protocol_name or ''} "
                    f"link={'link' in rc.flag_names} "
                    f"channels={','.join(map(str, rc.channels)) or 'none'}"
                )
        else:
            assert isinstance(session.client, MspClient)
            channels = session.client.rc_channels()
            output = {
                "protocol": "betaflight",
                "link_live": None,
                "channels": list(channels),
                "observed_at": time.time(),
                "note": (
                    "fresh MSP_RC observation; MSP_STATUS does not expose "
                    "receiver-link state"
                ),
            }
            if args.json != "-":
                print("channels=" + ",".join(map(str, channels)))
        if args.json:
            _write_json(args.json, output)
        return 0

    if action == "preflight":
        preflight_output: dict[str, object]
        if session.protocol == "akp":
            assert isinstance(session.client, AkClient)
            lines = session.client.preflight()
            preflight_output = {
                "protocol": "akp",
                "lines": [
                    {
                        "name": line.name,
                        "verdict": line.verdict,
                        "detail": line.detail,
                    }
                    for line in lines
                ],
            }
            if args.json != "-":
                for line in lines:
                    print(f"{line.name} verdict={line.verdict} {line.detail}")
            if args.json:
                _write_json(args.json, preflight_output)
            return 1 if any(line.verdict == 0 for line in lines) else 0
        else:
            state = _fc_state(session)
            armed = _as_int(state.get("armed", 0))
            raw_flags = state.get("arming_disable_flags")
            if raw_flags is None:
                verdict = "unknown"
                flag_names: tuple[str, ...] = ()
                flags_text = "unknown"
            else:
                flags = _as_int(raw_flags)
                flag_names = arming_disable_names(flags)
                flags_text = f"0x{flags:x}"
                if armed or flags & ARMING_DISABLE_FAILSAFE_MASK:
                    verdict = "fail"
                elif flags:
                    verdict = "blocked"
                else:
                    verdict = "pass"
            preflight_output = {
                "protocol": "betaflight",
                "verdict": verdict,
                "armed": armed,
                "arming_disable_flags": raw_flags,
                "arming_disable_names": list(flag_names),
                "receiver_link": "not_represented_by_msp",
                "receiver_link_command": "ak fc rc",
            }
            if args.json != "-":
                names = ",".join(flag_names) or "none"
                print(
                    f"verdict={verdict} armed={armed} "
                    f"arming_disable_flags={flags_text} flags={names}"
                )
                print(
                    "receiver_link=not_represented_by_msp "
                    "observe=fresh-ak-fc-rc"
                )
            if args.json:
                _write_json(args.json, preflight_output)
            return 0 if verdict == "pass" else 1

    if action == "logs":
        if session.protocol != "akp":
            raise ValueError("MSP/Betaflight does not expose the Aerial Kit log store")
        assert isinstance(session.client, AkClient)
        info = session.client.log_info()
        log_output: dict[str, object] = {
            "protocol": "akp",
            "records": info.count,
        }
        if args.json != "-":
            print(f"records={info.count}")
        if args.index is not None:
            record = session.client.log_record(args.index)
            log_output["record"] = list(record.values)
            if args.json != "-":
                print(record)
        if args.json:
            _write_json(args.json, log_output)
        return 0

    raise ValueError(f"unknown flight-controller action {action!r}")


def _fc_command(args: argparse.Namespace) -> int:
    if args.fc_action in {"set", "save"}:
        _require_write(args)
    if args.fc_action in {"get", "set"} and (
        args.index is None and _fc_selected_name(args) is None
    ):
        raise ValueError("fc get/set requires --index or a parameter/setting name")
    if args.fc_action == "set" and _fc_argument_value(args) is None:
        raise ValueError("fc set requires a value")
    if args.duration < 0:
        raise ValueError("fc duration must not be negative")
    if args.hz <= 0:
        raise ValueError("fc hz must be positive")
    session = _connect_fc(args)
    try:
        return _fc(session, args)
    finally:
        session.transport.close()


def _mavlink(args: argparse.Namespace) -> None:
    vehicle = MavlinkVehicle(_transport_from_args(args), timeout=args.timeout)
    try:
        # A vehicle streams once it has heard a ground station heartbeat.
        vehicle.send_heartbeat()
        output: dict[str, object] = {"protocol": "mavlink"}
        lines: list[str] = []
        if args.mav_action == "status":
            identity = vehicle.identify()
            output.update(asdict(identity))
            lines = [str(identity)]
        elif args.mav_action == "params":
            parameters = vehicle.parameters()
            output["parameters"] = [asdict(item) for item in parameters]
            lines = [
                f"{item.index:3d} {item.name:24s} {item.value}"
                for item in parameters
            ]
        elif args.mav_action == "mission":
            items = vehicle.mission_download()
            output["items"] = [asdict(item) for item in items]
            lines = [str(item) for item in items]
        if args.json != "-":
            for line in lines:
                print(line)
        if args.json:
            _write_json(args.json, output)
    finally:
        vehicle.close()


_BAUD_HELP = "serial baud rate (default depends on the command)"
_TIMEOUT_HELP = "seconds to wait for a reply (default: 2)"
_JSON_HELP = "write JSON to this file, or - for stdout"


def build_parser(prog: str = "aerial-kit-link") -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog=prog)
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--port", help="serial port")
    transport.add_argument("--host", help="tcp://host:port or udp://host:port")
    transport.add_argument(
        "--radio",
        metavar="PORT",
        help="serial port connected to an ELRS transmitter module",
    )
    parser.add_argument("--baud", type=int, default=None, help=_BAUD_HELP)
    parser.add_argument("--timeout", type=float, default=2.0, help=_TIMEOUT_HELP)
    parser.add_argument("--write", action="store_true", help="allow a device mutation")

    commands = parser.add_subparsers(dest="command", required=True)
    radio = commands.add_parser("radio", help="query an ELRS/CRSF radio")
    radio.add_argument(
        "radio_action",
        help="what to do with the radio",
        choices=(
            "status",
            "uid",
            "diag",
            "params",
            "get",
            "set",
            "set-uid",
            "bind-phrase",
            "bind",
            "channels",
            "monitor",
            "drive",
            "teleop",
            "capture",
            "inject",
            "bench",
            "pair",
        ),
    )
    radio.add_argument(
        "field",
        nargs="?",
        help="parameter number for get/set; UID for set-uid; phrase for bind-phrase",
    )
    radio.add_argument("value", nargs="?", help="new parameter value for set")
    radio.add_argument(
        "--write", action="store_true", default=argparse.SUPPRESS,
        help="allow a device mutation",
    )
    radio.add_argument("--port", default=argparse.SUPPRESS, help="serial port")
    radio.add_argument(
        "--host", default=argparse.SUPPRESS, help="tcp://host:port or udp://host:port"
    )
    radio.add_argument("--timeout", type=float, default=argparse.SUPPRESS, help=_TIMEOUT_HELP)
    radio.add_argument("--baud", type=int, default=argparse.SUPPRESS, help=_BAUD_HELP)
    radio.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="seconds for diag, monitor, drive, teleop, capture, bench and pair (default: 10)",
    )
    radio.add_argument("--hz", type=float, default=150.0, help="frame rate to send (default: 150)")
    radio.add_argument(
        "--pattern",
        choices=("disarmed", "arm-test", "channel-test"),
        default="disarmed",
        help="what radio drive sends (default: disarmed)",
    )
    radio.add_argument(
        "--arm-hold",
        type=float,
        default=0.75,
        help="seconds of disarmed low throttle before arming (default: 0.75)",
    )
    radio.add_argument(
        "--stick-step",
        type=float,
        default=0.1,
        help="normalised stick change per teleop keypress",
    )
    radio.add_argument(
        "--sticks",
        metavar="ROLL,PITCH,YAW,THROTTLE",
        help="hold one normalised stick command after the arm sequence",
    )
    radio.add_argument(
        "--confirm-arm",
        action="store_true",
        default=argparse.SUPPRESS,
        help="required with --write for --sticks and radio teleop",
    )
    radio.add_argument(
        "--profile",
        choices=("aerial-kit", "betaflight"),
        default="aerial-kit",
        help="switch defaults: Aerial Kit arm CH6/mode CH5; Betaflight arm CH5/mode CH7",
    )
    radio.add_argument("--arm-channel", type=int, help="override the profile's arm channel")
    radio.add_argument("--mode-channel", type=int, help="override the profile's mode channel")
    radio.add_argument(
        "--velocity-channel",
        type=int,
        default=0,
        help="Aerial Kit velocity-hold AUX channel; 0 disables it",
    )
    radio.add_argument(
        "--role",
        choices=("auto", "tx", "rx"),
        default="auto",
        help="which end of the link is connected (default: auto)",
    )
    radio.add_argument("--file", help="CRSF frames to send with radio inject")
    radio.add_argument("--uid", help="UID for set-uid, instead of the positional value")
    radio.add_argument("--phrase", help="binding phrase for bind-phrase and pair")
    radio.add_argument(
        "--reboot-wait",
        type=float,
        default=1.0,
        help="seconds to wait before reconnecting after an identity write",
    )
    radio.add_argument("--tx", metavar="PORT", help="transmitter port for bench and pair")
    radio.add_argument("--rx", metavar="PORT", help="receiver port for bench and pair")
    radio.add_argument("--json", help=_JSON_HELP)
    radio.add_argument(
        "--watch-rf",
        action="store_true",
        default=argparse.SUPPRESS,
        help="keep reading after AK-BOOT and collect periodic AK-RF diagnostics",
    )
    radio.set_defaults(handler=_radio)

    fc = commands.add_parser("fc", help="query Aerial Kit or Betaflight")
    fc_transport = fc.add_mutually_exclusive_group()
    fc_transport.add_argument("--port", default=argparse.SUPPRESS, help="serial port")
    fc_transport.add_argument(
        "--host", default=argparse.SUPPRESS, help="tcp://host:port or udp://host:port"
    )
    fc_transport.add_argument(
        "--radio",
        metavar="PORT",
        default=argparse.SUPPRESS,
        help="carry Aerial Kit AKP over an ELRS transmitter module",
    )
    fc.add_argument("--baud", type=int, default=argparse.SUPPRESS, help=_BAUD_HELP)
    fc.add_argument("--timeout", type=float, default=argparse.SUPPRESS, help=_TIMEOUT_HELP)
    fc.add_argument(
        "fc_action",
        help="what to do with the flight controller",
        choices=(
            "hello",
            "info",
            "status",
            "params",
            "get",
            "set",
            "save",
            "telemetry",
            "monitor",
            "rc",
            "preflight",
            "logs",
        ),
    )
    fc.add_argument(
        "field",
        nargs="?",
        help="parameter index or Betaflight setting name",
    )
    fc.add_argument("fc_value", nargs="?", help="new value for set")
    fc.add_argument(
        "--protocol",
        choices=("auto", "akp", "betaflight"),
        default="auto",
        help="flight-controller protocol (default: auto-detect)",
    )
    fc.add_argument("--index", type=int, help="AKP parameter index, or log record for logs")
    fc.add_argument(
        "--name",
        action="append",
        help="Betaflight setting name; repeatable for `fc params`",
    )
    fc.add_argument("--value", type=float, help="numeric value for set")
    fc.add_argument("--hz", type=float, default=5.0, help="monitor sample rate (default: 5)")
    fc.add_argument(
        "--duration", type=float, default=1.0, help="monitor length in seconds (default: 1)"
    )
    fc.add_argument("--json", help=_JSON_HELP)
    fc.add_argument(
        "--write", action="store_true", default=argparse.SUPPRESS,
        help="allow a device mutation",
    )
    fc.set_defaults(handler=_fc_command)

    mav = commands.add_parser("mavlink", help="query a PX4 or ArduPilot vehicle")
    mav.add_argument(
        "mav_action",
        choices=("status", "params", "mission"),
        help="read the vehicle's identity, parameters or mission",
    )
    mav_transport = mav.add_mutually_exclusive_group()
    mav_transport.add_argument("--port", default=argparse.SUPPRESS, help="serial port")
    mav_transport.add_argument(
        "--host", default=argparse.SUPPRESS, help="tcp://host:port or udp://host:port"
    )
    mav.add_argument("--baud", type=int, default=argparse.SUPPRESS, help=_BAUD_HELP)
    mav.add_argument("--timeout", type=float, default=argparse.SUPPRESS, help=_TIMEOUT_HELP)
    mav.add_argument("--json", help=_JSON_HELP)
    mav.set_defaults(handler=_mavlink)
    return parser


def _check_numbers(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    """Reject numbers that would hang, overflow or reach a device as nonsense."""
    if not (math.isfinite(args.timeout) and args.timeout > 0):
        parser.error("--timeout must be a positive number of seconds")
    if args.baud is not None and args.baud <= 0:
        parser.error("--baud must be a positive integer")
    for name in ("duration", "hz", "arm_hold", "stick_step", "reboot_wait", "value"):
        number = getattr(args, name, None)
        # radio keeps a second positional in `value`, which is still text here.
        if isinstance(number, float) and not math.isfinite(number):
            parser.error(f"--{name.replace('_', '-')} must be a finite number")
    reboot_wait = getattr(args, "reboot_wait", None)
    if reboot_wait is not None and reboot_wait < 0:
        parser.error("--reboot-wait must be non-negative")
    if args.command == "radio":
        if args.radio_action == "diag" and args.duration <= 0:
            parser.error("--duration must be a positive number of seconds")
        if args.duration < 0:
            parser.error("--duration must be non-negative")
        if args.hz <= 0:
            parser.error("--hz must be a positive number")
        if args.arm_hold < 0:
            parser.error("--arm-hold must be non-negative")
        if args.stick_step <= 0:
            parser.error("--stick-step must be a positive number")


def main(argv: list[str] | None = None, *, prog: str = "aerial-kit-link") -> int:
    parser = build_parser(prog=prog)
    args = parser.parse_args(argv)
    # argparse only checks exclusivity within one parser, not across the
    # options given before and after the command.
    given = [name for name in ("port", "host", "radio") if getattr(args, name, None)]
    if len(given) > 1:
        parser.error(f"choose only one of {', '.join('--' + name for name in given)}")
    if args.command != "fc" and args.radio:
        parser.error("--radio is for the fc command; use --port or --host")
    _check_numbers(parser, args)
    try:
        result = args.handler(args)
    except KeyboardInterrupt:
        print(f"{prog}: interrupted; outputs were left disarmed", file=sys.stderr)
        return 130
    except (
        ImportError,
        OSError,
        TimeoutError,
        ValueError,
        PermissionError,
        AkError,
        CrsfError,
        MavlinkError,
        MspError,
    ) as exc:
        print(f"{prog}: {exc}", file=sys.stderr)
        return 1
    return 0 if result is None else int(result)


if __name__ == "__main__":
    raise SystemExit(main())
