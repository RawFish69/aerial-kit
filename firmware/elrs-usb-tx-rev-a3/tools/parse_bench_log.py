#!/usr/bin/env python3
"""Offline parser and pass/fail evaluator for Rev A3 diagnostic and bench logs.

Reads captured serial output (from diagnostic firmware, usb_crsf_bench.py, or
manual bench sessions) from a file or stdin ('-') and produces a structured
summary with explicit PASS, FAIL, or NOT_TESTED verdicts. Never opens hardware.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import sys
from typing import Any


KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")


def parse_kv_tokens(line: str) -> dict[str, str]:
    return {match.group(1): match.group(2) for match in KV_RE.finditer(line)}


def strip_timestamp_prefix(line: str) -> str:
    # Matches optional '[  0.123] text: ' prefix emitted by usb_crsf_bench.py.
    cleaned = line.strip()
    match = re.match(r"^\[\s*\d+(?:\.\d+)?\]\s*(?:text:\s*)?(.*)$", cleaned)
    return match.group(1).strip() if match else cleaned


def evaluate_log(
    text: str,
    *,
    mode: str = "auto",
    expected_role: str | None = None,
) -> dict[str, Any]:
    diag_lines: list[str] = []
    ak_boot: list[dict[str, str]] = []
    ak_rf: list[dict[str, str]] = []
    ak_faults: list[str] = []
    ak_ledtest: list[str] = []
    ak_ledperm: list[str] = []

    for raw_line in text.splitlines():
        line = strip_timestamp_prefix(raw_line)
        if not line:
            continue
        if line.startswith("DIAG "):
            diag_lines.append(line)
        elif line.startswith("AK-BOOT "):
            ak_boot.append(parse_kv_tokens(line[len("AK-BOOT "):]))
        elif line.startswith("AK-RF "):
            ak_rf.append(parse_kv_tokens(line[len("AK-RF "):]))
        elif line.startswith("AK-FAULT"):
            ak_faults.append(line)
        elif line.startswith("AK-LEDTEST"):
            ak_ledtest.append(line)
        elif line.startswith("AK-LEDPERM"):
            ak_ledperm.append(line)

    checks: dict[str, str] = {}
    failures: list[str] = []

    has_diag = bool(diag_lines)
    has_boot = bool(ak_boot)
    resolved_mode = mode
    if resolved_mode == "auto":
        if has_boot and not has_diag:
            resolved_mode = "boot"
        elif has_diag and not has_boot:
            resolved_mode = "diagnostic"
        elif has_diag and has_boot:
            resolved_mode = "combined"
        else:
            resolved_mode = "none"

    if ak_faults:
        checks["ak_faults"] = "FAIL"
        failures.append(f"observed {len(ak_faults)} AK-FAULT line(s)")
    else:
        checks["ak_faults"] = "PASS" if (has_diag or has_boot or ak_rf) else "NOT_TESTED"

    # Evaluate DIAG lines when present or explicitly requested.
    diag_kv: dict[str, str] = {}
    if has_diag or resolved_mode in ("diagnostic", "combined"):
        for line in diag_lines:
            diag_kv.update(parse_kv_tokens(line))

        def check_diag(name: str, ok: bool, present: bool, reason: str) -> None:
            if not present:
                checks[name] = "NOT_TESTED"
            elif ok:
                checks[name] = "PASS"
            else:
                checks[name] = "FAIL"
                failures.append(reason)

        check_diag(
            "diag_usb_uart",
            diag_kv.get("usb") == "ok"
            and diag_kv.get("uart0_tx") == "43"
            and diag_kv.get("uart0_rx") == "44",
            "usb" in diag_kv,
            "DIAG usb/uart0 pins did not match ok/43/44",
        )
        check_diag(
            "diag_fem_shutdown",
            diag_kv.get("txen") == "0"
            and diag_kv.get("rxen") == "0"
            and diag_kv.get("final") == "shutdown",
            "final" in diag_kv,
            "DIAG FEM shutdown check failed",
        )
        version = diag_kv.get("version", "").upper()
        check_diag(
            "diag_sx1280_spi",
            diag_kv.get("spi") == "ok"
            and bool(version)
            and version not in ("0X0000", "0XFFFF")
            and diag_kv.get("busy") == "0"
            and diag_kv.get("dio1") == "0",
            "spi" in diag_kv,
            f"DIAG SX1280 SPI/idle check failed (spi={diag_kv.get('spi')} version={version} busy={diag_kv.get('busy')} dio1={diag_kv.get('dio1')})",
        )
        check_diag(
            "diag_busy_dio1_isolation",
            diag_kv.get("busy_dio1") == "ok",
            "busy_dio1" in diag_kv,
            f"DIAG RADIO_BUSY/RADIO_DIO1 isolation failed ({diag_kv.get('busy_dio1')})",
        )
        check_diag(
            "diag_j5_isolation",
            diag_kv.get("status") == "ok",
            "p35_36" in diag_kv,
            f"DIAG J5 pin isolation failed ({diag_kv.get('status')})",
        )
        check_diag(
            "diag_ws2812",
            "gpio21" in diag_kv,
            any("ws2812" in line for line in diag_lines),
            "DIAG WS2812 check missing gpio21",
        )
        if "overall" in diag_kv:
            check_diag(
                "diag_firmware_summary",
                diag_kv["overall"] == "PASS",
                True,
                f"DIAG firmware summary reported {diag_kv['overall']}",
            )

    # Evaluate AK-BOOT lines when present or explicitly requested.
    if has_boot or resolved_mode in ("boot", "combined"):
        if not ak_boot:
            checks["ak_boot_present"] = "FAIL"
            failures.append("no AK-BOOT line found")
        else:
            checks["ak_boot_present"] = "PASS"
            last_boot = ak_boot[-1]
            role = last_boot.get("role")
            gpio4 = last_boot.get("gpio4")
            expect_gpio4 = last_boot.get("expect_gpio4")
            expected_level = "high" if role == "tx" else "low" if role == "rx" else None

            if role in ("tx", "rx") and gpio4 == expect_gpio4 == expected_level:
                checks["boot_role_polarity"] = "PASS"
            else:
                checks["boot_role_polarity"] = "FAIL"
                failures.append(
                    f"AK-BOOT role/GPIO4 mismatch (role={role} gpio4={gpio4} expect={expect_gpio4})"
                )

            if expected_role is not None:
                if role == expected_role:
                    checks["boot_expected_role"] = "PASS"
                else:
                    checks["boot_expected_role"] = "FAIL"
                    failures.append(
                        f"AK-BOOT role {role!r} != expected {expected_role!r}"
                    )

            led_ok = (
                last_boot.get("led") == "rmt-ok"
                and last_boot.get("led_failures") == "0"
                and last_boot.get("led_error") in ("0x0", "0x00")
            )
            if "led" not in last_boot:
                checks["boot_led_driver"] = "NOT_TESTED"
            elif led_ok:
                checks["boot_led_driver"] = "PASS"
            else:
                checks["boot_led_driver"] = "FAIL"
                failures.append(
                    f"AK-BOOT LED driver unhealthy (led={last_boot.get('led')} "
                    f"failures={last_boot.get('led_failures')} error={last_boot.get('led_error')})"
                )

            timing_ok = (
                last_boot.get("ws2812_t0h") == "300ns"
                and last_boot.get("t1h") == "750ns"
                and last_boot.get("latch") == "300us"
            )
            if "ws2812_t0h" not in last_boot:
                checks["boot_ws2812_timing"] = "NOT_TESTED"
            elif timing_ok:
                checks["boot_ws2812_timing"] = "PASS"
            else:
                checks["boot_ws2812_timing"] = "FAIL"
                failures.append("AK-BOOT WS2812B-2020 timing parameters unexpected")

    rf_summary: dict[str, Any] = {"samples": len(ak_rf)}
    if ak_rf:
        rf_summary["max_usb_frames"] = max(int(s.get("usb_frames", "0")) for s in ak_rf)
        rf_summary["max_usb_rc"] = max(int(s.get("usb_rc", "0")) for s in ak_rf)
        rf_summary["max_tx_rise"] = max(int(s.get("tx_rise", "0")) for s in ak_rf)
        rf_summary["max_rx_rise"] = max(int(s.get("rx_rise", "0")) for s in ak_rf)
        rf_summary["conn_states"] = sorted({int(s["conn"]) for s in ak_rf if "conn" in s})

    if ak_ledtest:
        if any("done led=ok" in line for line in ak_ledtest):
            checks["led_selftest"] = "PASS"
        elif any("done led=error" in line for line in ak_ledtest):
            checks["led_selftest"] = "FAIL"
            failures.append("AK-LEDTEST reported led=error")

    if failures:
        overall = "FAIL"
    elif any(v == "PASS" for v in checks.values()):
        overall = "PASS"
    else:
        overall = "NOT_TESTED"

    return {
        "mode": resolved_mode,
        "overall": overall,
        "checks": checks,
        "failures": failures,
        "diag_fields": diag_kv,
        "ak_boot": ak_boot,
        "ak_rf": rf_summary,
        "ak_faults": ak_faults,
        "ak_ledtest": ak_ledtest,
        "ak_ledperm": ak_ledperm,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Parse Rev A3 diagnostic/AK-BOOT/AK-RF logs into a PASS/FAIL report."
    )
    parser.add_argument(
        "log",
        help="path to captured serial log file, or '-' to read from stdin",
    )
    parser.add_argument(
        "--mode",
        choices=("auto", "diagnostic", "boot", "combined"),
        default="auto",
        help="which evidence class to require (default: auto)",
    )
    parser.add_argument(
        "--expected-role",
        choices=("tx", "rx"),
        help="require AK-BOOT to report this role",
    )
    parser.add_argument(
        "--json",
        dest="json_out",
        metavar="PATH",
        help="write sorted JSON report to PATH, or '-' for stdout",
    )
    args = parser.parse_args(argv)

    if args.log == "-":
        text = sys.stdin.read()
    else:
        path = Path(args.log)
        if not path.is_file():
            print(f"log file not found: {path}", file=sys.stderr)
            return 1
        text = path.read_text(encoding="utf-8", errors="replace")

    report = evaluate_log(text, mode=args.mode, expected_role=args.expected_role)
    encoded = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if args.json_out == "-":
        sys.stdout.write(encoded)
    else:
        if args.json_out:
            Path(args.json_out).write_text(encoded, encoding="utf-8")
        print(f"overall={report['overall']} mode={report['mode']}")
        for key, status in sorted(report["checks"].items()):
            print(f"  {key}: {status}")
        for failure in report["failures"]:
            print(f"  FAIL: {failure}")

    return 0 if report["overall"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
