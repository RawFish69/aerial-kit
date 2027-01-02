#!/usr/bin/env python3
"""Offline AK-Link 2.4 link-quality and tunnel-latency bench analyzer.

Consumes simulated or captured JSON/JSONL telemetry event logs produced by the
AK-Link 2.4 host stack (never opens serial/USB hardware) and outputs a sorted
JSON PASS/FAIL/NOT_TESTED report with link-quality, RSSI/SNR, AKP tunnel RTT,
and Rev A3 RFX2401C/GPIO4 safety summaries.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any


DEFAULT_MIN_LQ = 85.0
DEFAULT_MAX_TUNNEL_RTT_MS = 500.0
DEFAULT_MAX_POWER_DBM = 5
DEFAULT_MAX_CRC_RATE = 0.25


def percentile(values: list[float], pct: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    rank = max(0, min(len(ordered) - 1, math.ceil((pct / 100.0) * len(ordered)) - 1))
    return round(ordered[rank], 3)


def summarize_numeric(values: list[float]) -> dict[str, float]:
    if not values:
        return {}
    return {
        "max": round(max(values), 3),
        "mean": round(sum(values) / len(values), 3),
        "min": round(min(values), 3),
        "p50": percentile(values, 50.0),
        "p95": percentile(values, 95.0),
    }


def load_telemetry_payload(raw_text: str) -> tuple[str, list[dict[str, Any]]]:
    stripped = raw_text.strip()
    if not stripped:
        return "unknown", []
    try:
        parsed = json.loads(stripped)
    except json.JSONDecodeError:
        events: list[dict[str, Any]] = []
        for lineno, line in enumerate(stripped.splitlines(), start=1):
            item = line.strip()
            if not item:
                continue
            obj = json.loads(item)
            if not isinstance(obj, dict):
                raise ValueError(f"JSONL line {lineno} must be an object")
            events.append(obj)
        return "unknown", events

    if isinstance(parsed, dict):
        hw_status = str(parsed.get("hardware_status", "host_simulation_only"))
        raw_events = parsed.get("events", [])
        if not isinstance(raw_events, list):
            raise ValueError("'events' field must be a list")
        return hw_status, [ev for ev in raw_events if isinstance(ev, dict)]
    if isinstance(parsed, list):
        return "unknown", [ev for ev in parsed if isinstance(ev, dict)]
    raise ValueError("telemetry input must be a JSON object, list, or JSONL")


def analyze_telemetry(
    events: list[dict[str, Any]],
    *,
    hardware_status: str = "host_simulation_only",
    min_lq: float = DEFAULT_MIN_LQ,
    max_tunnel_rtt_ms: float = DEFAULT_MAX_TUNNEL_RTT_MS,
    max_power_dbm: int = DEFAULT_MAX_POWER_DBM,
    max_crc_rate: float = DEFAULT_MAX_CRC_RATE,
    expect_role_fault: bool = False,
) -> dict[str, Any]:
    uplink_lq: list[float] = []
    downlink_lq: list[float] = []
    rssi_vals: list[float] = []
    snr_vals: list[float] = []
    power_vals: list[int] = []

    started_msgs: dict[Any, float] = {}
    tunnel_rtts: list[float] = []
    tunnel_retries = 0
    tunnel_aborted = 0
    completed_msgs: set[Any] = set()

    rc_frames = 0
    failsafe_events = 0
    crc_errors = 0
    fem_violations = 0
    pa_clamp_rejects = 0
    role_faults = 0

    for ev in events:
        ev_type = ev.get("type")
        if ev_type == "link_stats":
            if "uplink_lq" in ev:
                uplink_lq.append(float(ev["uplink_lq"]))
            if "downlink_lq" in ev:
                downlink_lq.append(float(ev["downlink_lq"]))
            if "rssi_dbm" in ev:
                rssi_vals.append(float(ev["rssi_dbm"]))
            if "snr_db" in ev:
                snr_vals.append(float(ev["snr_db"]))
            if "tx_drive_dbm" in ev:
                power_vals.append(int(ev["tx_drive_dbm"]))
        elif ev_type == "akp_tx":
            msg_id = ev.get("msg_id")
            if msg_id is not None:
                started_msgs[msg_id] = float(ev.get("t_ms", 0.0))
        elif ev_type == "akp_done":
            msg_id = ev.get("msg_id")
            if msg_id is not None:
                completed_msgs.add(msg_id)
            if "rtt_ms" in ev:
                tunnel_rtts.append(float(ev["rtt_ms"]))
            elif msg_id in started_msgs and "t_ms" in ev:
                tunnel_rtts.append(float(ev["t_ms"]) - started_msgs[msg_id])
            tunnel_retries += int(ev.get("retries", 0))
        elif ev_type == "akp_abort":
            tunnel_aborted += 1
        elif ev_type == "rc_rx":
            rc_frames += 1
            if ev.get("failsafe"):
                failsafe_events += 1
        elif ev_type == "crc_error":
            crc_errors += 1
        elif ev_type == "fem_violation":
            fem_violations += 1
        elif ev_type == "pa_clamp_reject":
            pa_clamp_rejects += 1
        elif ev_type == "role_fault":
            role_faults += 1
        elif ev_type == "safety_summary":
            fem_violations += int(ev.get("fem_violations", 0))
            pa_clamp_rejects += int(ev.get("pa_clamp_rejects", 0))
            role_faults += int(ev.get("role_faults", 0))

    checks: dict[str, str] = {}
    failures: list[str] = []

    def record(name: str, present: bool, ok: bool, reason: str) -> None:
        if not present:
            checks[name] = "NOT_TESTED"
        elif ok:
            checks[name] = "PASS"
        else:
            checks[name] = "FAIL"
            failures.append(reason)

    lq_present = bool(uplink_lq or downlink_lq)
    min_observed_lq = min(uplink_lq + downlink_lq) if lq_present else 0.0
    record(
        "link_quality_ok",
        lq_present,
        min_observed_lq >= min_lq,
        f"minimum observed LQ {min_observed_lq:.1f}% < threshold {min_lq:.1f}%",
    )

    power_present = bool(power_vals)
    max_observed_power = max(power_vals) if power_present else 0
    record(
        "tx_power_limit_ok",
        power_present,
        max_observed_power <= max_power_dbm,
        f"TX drive {max_observed_power} dBm exceeded RFX2401C limit +{max_power_dbm} dBm",
    )

    tunnel_started_count = len(started_msgs)
    tunnel_completed_count = max(len(completed_msgs), len(tunnel_rtts))
    tunnel_present = bool(tunnel_started_count or tunnel_rtts or tunnel_aborted)
    max_rtt = max(tunnel_rtts) if tunnel_rtts else 0.0
    record(
        "tunnel_latency_ok",
        bool(tunnel_rtts),
        max_rtt <= max_tunnel_rtt_ms,
        f"max AKP tunnel RTT {max_rtt:.1f} ms > threshold {max_tunnel_rtt_ms:.1f} ms",
    )
    record(
        "tunnel_completion_ok",
        tunnel_present,
        tunnel_aborted == 0 and tunnel_completed_count >= tunnel_started_count,
        f"AKP tunnel incomplete (started={tunnel_started_count} completed={tunnel_completed_count} aborted={tunnel_aborted})",
    )

    total_rx_attempts = rc_frames + crc_errors
    crc_rate = (crc_errors / total_rx_attempts) if total_rx_attempts > 0 else 0.0
    record(
        "crc_error_rate_ok",
        total_rx_attempts > 0,
        crc_rate <= max_crc_rate,
        f"CRC error rate {crc_rate:.3f} > threshold {max_crc_rate:.3f}",
    )

    has_safety = any(
        ev.get("type") in ("safety_summary", "fem_violation", "role_fault", "pa_clamp_reject")
        for ev in events
    )
    record(
        "fem_safety_ok",
        has_safety,
        fem_violations == 0,
        f"observed {fem_violations} RFX2401C FEM safety violation(s)",
    )
    role_ok = (role_faults > 0) if expect_role_fault else (role_faults == 0)
    record(
        "role_switch_ok",
        has_safety,
        role_ok,
        f"role_faults={role_faults} (expect_role_fault={expect_role_fault})",
    )

    if failures:
        overall = "FAIL"
    elif any(val == "PASS" for val in checks.values()):
        overall = "PASS"
    else:
        overall = "NOT_TESTED"

    completion_rate = (
        round((tunnel_completed_count / tunnel_started_count) * 100.0, 2)
        if tunnel_started_count > 0
        else (100.0 if tunnel_completed_count > 0 and tunnel_aborted == 0 else 0.0)
    )

    return {
        "checks": checks,
        "event_count": len(events),
        "failures": failures,
        "hardware_status": hardware_status,
        "link_quality": {
            "downlink_lq_pct": summarize_numeric(downlink_lq),
            "rssi_dbm": summarize_numeric(rssi_vals),
            "samples": max(len(uplink_lq), len(downlink_lq), len(rssi_vals)),
            "snr_db": summarize_numeric(snr_vals),
            "tx_drive_dbm_max": max_observed_power if power_present else None,
            "uplink_lq_pct": summarize_numeric(uplink_lq),
        },
        "overall": overall,
        "rc_and_safety": {
            "crc_error_rate": round(crc_rate, 4),
            "crc_errors": crc_errors,
            "failsafe_events": failsafe_events,
            "fem_violations": fem_violations,
            "pa_clamp_rejects": pa_clamp_rejects,
            "rc_frames": rc_frames,
            "role_faults": role_faults,
        },
        "thresholds": {
            "max_crc_rate": max_crc_rate,
            "max_power_dbm": max_power_dbm,
            "max_tunnel_rtt_ms": max_tunnel_rtt_ms,
            "min_lq": min_lq,
        },
        "tunnel_latency": {
            "aborted": tunnel_aborted,
            "completion_rate_pct": completion_rate,
            "messages_completed": tunnel_completed_count,
            "messages_started": tunnel_started_count,
            "retries": tunnel_retries,
            "rtt_ms": summarize_numeric(tunnel_rtts),
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Analyze offline AK-Link 2.4 JSON/JSONL telemetry into a PASS/FAIL report."
    )
    parser.add_argument(
        "input",
        help="path to telemetry JSON/JSONL file, or '-' for stdin",
    )
    parser.add_argument("--min-lq", type=float, default=DEFAULT_MIN_LQ)
    parser.add_argument(
        "--max-tunnel-rtt-ms", type=float, default=DEFAULT_MAX_TUNNEL_RTT_MS
    )
    parser.add_argument("--max-power-dbm", type=int, default=DEFAULT_MAX_POWER_DBM)
    parser.add_argument("--max-crc-rate", type=float, default=DEFAULT_MAX_CRC_RATE)
    parser.add_argument(
        "--expect-role-fault",
        action="store_true",
        help="require at least one role_fault event (for fault-injection fixtures)",
    )
    parser.add_argument(
        "--json",
        dest="json_out",
        metavar="PATH",
        help="write sorted JSON report to PATH, or '-' for stdout",
    )
    args = parser.parse_args(argv)

    if args.input == "-":
        raw_text = sys.stdin.read()
    else:
        path = Path(args.input)
        if not path.is_file():
            print(f"telemetry file not found: {path}", file=sys.stderr)
            return 1
        raw_text = path.read_text(encoding="utf-8", errors="replace")

    try:
        hw_status, events = load_telemetry_payload(raw_text)
    except (json.JSONDecodeError, ValueError) as exc:
        print(f"invalid telemetry input: {exc}", file=sys.stderr)
        return 1

    report = analyze_telemetry(
        events,
        hardware_status=hw_status,
        min_lq=args.min_lq,
        max_tunnel_rtt_ms=args.max_tunnel_rtt_ms,
        max_power_dbm=args.max_power_dbm,
        max_crc_rate=args.max_crc_rate,
        expect_role_fault=args.expect_role_fault,
    )
    encoded = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if args.json_out == "-":
        sys.stdout.write(encoded)
    else:
        if args.json_out:
            Path(args.json_out).write_text(encoded, encoding="utf-8")
        print(f"overall={report['overall']} hardware_status={report['hardware_status']}")
        for key, status in sorted(report["checks"].items()):
            print(f"  {key}: {status}")
        for failure in report["failures"]:
            print(f"  FAIL: {failure}")

    return 0 if report["overall"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
