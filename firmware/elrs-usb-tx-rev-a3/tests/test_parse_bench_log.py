"""Offline unit tests for tools/parse_bench_log.py."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import parse_bench_log as parser_tool


HEALTHY_DIAG_LOG = """
DIAG usb=ok uart0_tx=43 uart0_rx=44
DIAG fem txen=0 rxen=0 final=shutdown
DIAG radio_pin_isolation busy_dio1=ok up=1,1 down=0,0 ab=1,0 ba=0,1
DIAG sx1280 spi=ok version=0xA9B7 busy=0 dio1=0
DIAG j5_pin_isolation p35_36=ok p36_37=ok p37_38=ok status=ok
DIAG ws2812 gpio21=red at 26/255
DIAG summary overall=PASS fem=ok spi=ok version=0xA9B7 busy_dio1=ok j5=ok
"""

HEALTHY_BOOT_LOG = """
[  0.102] text: AK-BOOT role=tx slot=tx_0 gpio4=high expect_gpio4=high reset=poweron(1) elf=f53d1168 uid=1073a11fa80f seed=0xa11fa80b crc=0xac0f rate_idx=6 rate_enum=27 interval_us=4000 fhss0=40 freq=12302619 domain=ISM2G4 conn=5 txen=0 rxen=0 led=rmt-ok led_failures=0 led_error=0x0 ws2812_t0h=300ns t1h=750ns latch=300us
[  1.200] text: AK-RF role=tx conn=3 rate_idx=6 rate_enum=27 linkmode=0 usb_avail_max=52 usb_reads=150 usb_bytes=3900 usb_frames=150 usb_rc=148 last_usb_type=0x16 txen=1 rxen=0 tx_high=100 rx_high=0 tx_rise=95 rx_rise=0 rssi_inst=-90 last_rssi=-29 last_snr=13 irq=0x0000
[  4.500] text: AK-LEDTEST done led=ok
"""


class ParseBenchLogTests(unittest.TestCase):
    def test_historical_diagnostic_record_passes_and_marks_new_probes_not_tested(self) -> None:
        text = (ROOT / "docs" / "diagnostic-2026-11-17.md").read_text(encoding="utf-8")
        report = parser_tool.evaluate_log(text)
        self.assertEqual(report["overall"], "PASS")
        self.assertEqual(report["mode"], "diagnostic")
        self.assertEqual(report["checks"]["diag_sx1280_spi"], "PASS")
        self.assertEqual(report["checks"]["diag_fem_shutdown"], "PASS")
        self.assertEqual(report["checks"]["diag_busy_dio1_isolation"], "NOT_TESTED")
        self.assertEqual(report["checks"]["diag_j5_isolation"], "NOT_TESTED")

    def test_full_diagnostic_log_pass_and_bridged_fail(self) -> None:
        ok = parser_tool.evaluate_log(HEALTHY_DIAG_LOG)
        self.assertEqual(ok["overall"], "PASS")
        self.assertEqual(ok["checks"]["diag_busy_dio1_isolation"], "PASS")
        self.assertEqual(ok["checks"]["diag_j5_isolation"], "PASS")
        self.assertEqual(ok["checks"]["diag_firmware_summary"], "PASS")

        bridged = parser_tool.evaluate_log(
            HEALTHY_DIAG_LOG.replace("busy_dio1=ok", "busy_dio1=bridged").replace(
                "overall=PASS", "overall=FAIL"
            )
        )
        self.assertEqual(bridged["overall"], "FAIL")
        self.assertEqual(bridged["checks"]["diag_busy_dio1_isolation"], "FAIL")

    def test_boot_and_rf_log_evaluation(self) -> None:
        ok = parser_tool.evaluate_log(HEALTHY_BOOT_LOG, expected_role="tx")
        self.assertEqual(ok["overall"], "PASS")
        self.assertEqual(ok["checks"]["boot_role_polarity"], "PASS")
        self.assertEqual(ok["checks"]["boot_expected_role"], "PASS")
        self.assertEqual(ok["checks"]["boot_led_driver"], "PASS")
        self.assertEqual(ok["checks"]["boot_ws2812_timing"], "PASS")
        self.assertEqual(ok["checks"]["led_selftest"], "PASS")
        self.assertEqual(ok["ak_rf"]["max_usb_rc"], 148)
        self.assertEqual(ok["ak_rf"]["max_tx_rise"], 95)

        wrong_role = parser_tool.evaluate_log(HEALTHY_BOOT_LOG, expected_role="rx")
        self.assertEqual(wrong_role["overall"], "FAIL")
        self.assertEqual(wrong_role["checks"]["boot_expected_role"], "FAIL")

        led_fail = parser_tool.evaluate_log(
            HEALTHY_BOOT_LOG.replace("led=rmt-ok", "led=rmt-fail")
        )
        self.assertEqual(led_fail["overall"], "FAIL")
        self.assertEqual(led_fail["checks"]["boot_led_driver"], "FAIL")

        faulted = parser_tool.evaluate_log(
            HEALTHY_BOOT_LOG + "\nAK-FAULT GPIO4 role mismatch; FEM enables held low\n"
        )
        self.assertEqual(faulted["overall"], "FAIL")
        self.assertEqual(faulted["checks"]["ak_faults"], "FAIL")

    def test_empty_log_is_not_tested(self) -> None:
        report = parser_tool.evaluate_log("no diagnostic lines here\n")
        self.assertEqual(report["overall"], "NOT_TESTED")

    def test_cli_json_and_stdin(self) -> None:
        script = ROOT / "tools" / "parse_bench_log.py"
        with tempfile.TemporaryDirectory() as temporary:
            log_path = Path(temporary) / "boot.log"
            json_path = Path(temporary) / "report.json"
            log_path.write_text(HEALTHY_BOOT_LOG, encoding="utf-8")
            result = subprocess.run(
                [sys.executable, str(script), str(log_path), "--expected-role", "tx", "--json", str(json_path)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            payload = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(payload["overall"], "PASS")

        stdin_result = subprocess.run(
            [sys.executable, str(script), "-", "--json", "-"],
            input=HEALTHY_DIAG_LOG,
            capture_output=True,
            text=True,
        )
        self.assertEqual(stdin_result.returncode, 0, stdin_result.stderr)
        self.assertEqual(json.loads(stdin_result.stdout)["overall"], "PASS")


if __name__ == "__main__":
    unittest.main()
