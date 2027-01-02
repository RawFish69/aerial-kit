import json
import math
from pathlib import Path

import pytest

from protocols import check_vectors

VECTORS = Path(__file__).resolve().parents[1] / "protocols" / "vectors"


def _cases_by_name(filename: str) -> dict[str, dict]:
    document = json.loads((VECTORS / filename).read_text())
    return {case["name"]: case for case in document["cases"]}


def test_shared_protocol_vectors() -> None:
    assert check_vectors.main() == 0


def test_checker_rejects_a_bad_crsf_checksum() -> None:
    document = json.loads((VECTORS / "crsf.json").read_text())
    raw = bytearray.fromhex(document["cases"][0]["raw_hex"])
    raw[-1] ^= 1
    document["cases"][0]["raw_hex"] = raw.hex()
    with pytest.raises(AssertionError):
        check_vectors.check_crsf(document)


def test_checker_rejects_a_bad_tunnel_msp_crc() -> None:
    document = json.loads((VECTORS / "akp-over-crsf.json").read_text())
    raw = bytearray.fromhex(document["cases"][0]["crsf_frames_hex"][0])
    raw[-2] ^= 1  # inner MSP CRC8
    raw[-1] = check_vectors.crc8_dvb_s2(raw[2:-1])  # keep outer CRSF CRC valid
    document["cases"][0]["crsf_frames_hex"][0] = raw.hex()
    with pytest.raises(AssertionError):
        check_vectors.check_tunnel(document)


def test_current_crsf_codec_consumes_the_shared_vectors() -> None:
    from aerial_kit.comms.crsf import CrsfParser, unpack_channels

    document = json.loads((VECTORS / "crsf.json").read_text())
    parser = CrsfParser()
    for case in document["cases"]:
        frames = parser.feed(bytes.fromhex(case["raw_hex"]))
        assert len(frames) == 1, case["name"]
        frame = frames[0]
        assert frame.frame_type == case["frame_type"]
        if frame.frame_type == 0x16:
            assert list(unpack_channels(frame.payload)) == case["decoded"]["channels"]


def test_current_akp_codec_consumes_the_shared_vectors() -> None:
    from aerial_kit.comms.akp import codec

    cases = _cases_by_name("akp.json")

    param_set = cases["request_param_set"]
    assert not bytes.fromhex(param_set["payload_hex"]).endswith(b"\x00")

    hello = codec.parse_hello(bytes.fromhex(cases["captured_hello_reply"]["payload_hex"]))
    assert hello["product"] == "aerialkit-f405"
    assert hello["count"] == 84

    captured_status = codec.parse_status(
        bytes.fromhex(cases["captured_status_reply"]["payload_hex"])
    )
    assert captured_status["arm_flags"] == 0
    assert captured_status["arm_requested"] is False

    arm_case = cases["reply_status_arm_flags"]
    arm_status = codec.parse_status(bytes.fromhex(arm_case["payload_hex"]))
    decoded = arm_case["decoded"]
    assert arm_status["flight_state"] == decoded["flight_state"]
    assert arm_status["link_live"] == decoded["link_live"]
    assert arm_status["gps_fix_type"] == decoded["gps_fix_type"]
    assert arm_status["gps_satellites"] == decoded["gps_satellites"]
    assert math.isclose(arm_status["roll_deg"], decoded["roll_deg"], abs_tol=1e-6)
    assert math.isclose(arm_status["pitch_deg"], decoded["pitch_deg"], abs_tol=1e-6)
    assert math.isclose(arm_status["yaw_deg"], decoded["yaw_deg"], abs_tol=1e-6)
    assert math.isclose(arm_status["lat"], decoded["lat"], abs_tol=1e-7)
    assert math.isclose(arm_status["lon"], decoded["lon"], abs_tol=1e-7)
    assert arm_status["motors"] == decoded["motors"]
    assert arm_status["arm_flags"] == decoded["arm_flags"]
    assert arm_status["arm_requested"] == decoded["arm_requested"]
    assert arm_status["arm_throttle_pct"] == decoded["arm_throttle_pct"]
    assert arm_status["arm_tilt_deg"] == decoded["arm_tilt_deg"]
    assert codec.arm_reasons(arm_status["arm_flags"]) == decoded["arm_reasons"]

    log_info_payload = bytes.fromhex(cases["reply_log_info"]["payload_hex"])
    assert len(log_info_payload) == 2
    assert int.from_bytes(log_info_payload, "little") == cases["reply_log_info"]["decoded"]["count"]

    for name in ("captured_log_get_reply", "reply_log_get"):
        payload = bytes.fromhex(cases[name]["payload_hex"])
        assert len(payload) == 92
        values = codec.parse_log_record(payload)
        assert len(values) == len(codec.LOG_FIELDS)
        if name == "reply_log_get":
            by_field = dict(zip(codec.LOG_FIELDS, values))
            for key in ("time_ms", "state", "flags", "sup_state", "sup_reason",
                        "shadow_roll", "shadow_pitch", "shadow_yaw"):
                assert by_field[key] == cases[name]["decoded"][key]


def test_current_crsf_akp_tunnel_consumes_the_shared_vectors() -> None:
    from aerial_kit.comms.crsf import (
        AkpTunnelIncomplete,
        AkpTunnelReassembler,
        AkpTunnelSegment,
        CrsfParser,
        decode_msp_request,
        decode_msp_response,
    )

    cases = _cases_by_name("akp-over-crsf.json")
    for case in cases.values():
        parser = CrsfParser()
        decoded_segments: list[bytes] = []
        for raw_hex, expected_hex, frame_type in zip(
            case["crsf_frames_hex"],
            case["segments_hex"],
            case["crsf_frame_types"],
        ):
            frames = parser.feed(bytes.fromhex(raw_hex))
            assert len(frames) == 1
            frame = frames[0]
            assert frame.frame_type == frame_type
            segment = (
                decode_msp_request(frame)
                if frame_type in (0x7A, 0x7C)
                else decode_msp_response(frame)
            )
            assert segment.hex() == expected_hex
            parsed = AkpTunnelSegment.decode(segment)
            assert parsed.session == case["session"]
            decoded_segments.append(segment)

        reassembler = AkpTunnelReassembler()
        result = None
        for index in case["delivery_order"]:
            result = reassembler.feed(decoded_segments[index])
        if "expected_error" in case:
            assert result is None
            with pytest.raises(AkpTunnelIncomplete):
                reassembler.finish()
        else:
            assert result is not None
            assert result.hex() == case["reassembled_hex"]
