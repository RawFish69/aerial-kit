"""Host C++17 tests and offline telemetry checks for AK-Link 2.4 (ak-lora)."""

from __future__ import annotations

import csv
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest


FW_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = FW_ROOT.parents[1]
PIN_MAP = REPO_ROOT / "hardware" / "overlays" / "elrs-usb-tx" / "rev-a3" / "data" / "esp32-pin-map.csv"
FIXTURE_PATH = Path(__file__).resolve().parent / "fixtures" / "ak_lora_telemetry_sample.json"
ANALYZER_PATH = Path(__file__).resolve().parent / "ak_lora_bench_analyzer.py"

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ak_lora_bench_analyzer as analyzer  # noqa: E402

AK_LORA_CONST_NETS = {
    "kPinBootButton": "ESP_IO0",
    "kPinRoleSelect": "ROLE_SEL",
    "kPinFemTxEnable": "PA_TXEN",
    "kPinFemRxEnable": "PA_RXEN",
    "kPinRadioDio1": "RADIO_DIO1",
    "kPinRadioBusy": "RADIO_BUSY",
    "kPinRadioNss": "RADIO_NSS",
    "kPinRadioMosi": "RADIO_MOSI",
    "kPinRadioSck": "RADIO_SCK",
    "kPinRadioMiso": "RADIO_MISO",
    "kPinRadioReset": "RADIO_NRESET",
    "kPinUsbDn": "USB_MCU_DN",
    "kPinUsbDp": "USB_MCU_DP",
    "kPinLedData": "LED_DATA",
    "kPinI2cSda": "I2C_SDA",
    "kPinUartTx": "U0TXD",
    "kPinUartRx": "U0RXD",
    "kPinI2cScl": "I2C_SCL",
}


class AkLoraHostTests(unittest.TestCase):
    def _run_native_test(
        self, source_name: str, binary_name: str, args: tuple[str, ...] = ()
    ) -> str:
        compiler = shutil.which("g++") or shutil.which("c++")
        if compiler is None:
            self.skipTest("no host C++ compiler")
        with tempfile.TemporaryDirectory() as temporary:
            binary = Path(temporary) / binary_name
            subprocess.run(
                [
                    compiler,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(FW_ROOT / "ak-lora" / "include"),
                    str(FW_ROOT / "tests" / "native_ak_lora" / source_name),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            result = subprocess.run([str(binary), *args], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout

    def test_ak_lora_link_host_program(self) -> None:
        self.assertIn("OK", self._run_native_test("test_ak_lora_link.cpp", "test_ak_lora_link"))

    def test_ak_sx1280_drv_host_program(self) -> None:
        self.assertIn("OK", self._run_native_test("test_ak_sx1280_drv.cpp", "test_ak_sx1280_drv"))

    def test_ak_lora_e2e_host_program(self) -> None:
        self.assertIn("OK", self._run_native_test("test_ak_lora_e2e.cpp", "test_ak_lora_e2e"))

    def test_ak_lora_esp32s3_hal_host_program(self) -> None:
        self.assertIn(
            "OK",
            self._run_native_test("test_ak_lora_esp32s3_hal.cpp", "test_ak_lora_esp32s3_hal"),
        )

    def test_ak_lora_stress_host_program(self) -> None:
        self.assertIn(
            "OK",
            self._run_native_test("test_ak_lora_stress.cpp", "test_ak_lora_stress"),
        )

    def test_ak_lora_app_golden_vectors_host_program(self) -> None:
        akp_doc = json.loads((REPO_ROOT / "protocols" / "vectors" / "akp.json").read_text(encoding="utf-8"))
        crsf_doc = json.loads((REPO_ROOT / "protocols" / "vectors" / "crsf.json").read_text(encoding="utf-8"))
        lines: list[str] = []
        for case in crsf_doc["cases"]:
            if case["frame_type"] == 0x16:
                lines.append(f"CRSF_RC {case['name']} {case['raw_hex']}")
        for case in akp_doc["cases"]:
            kind = "AKP_RSP" if case["response"] else "AKP_REQ"
            lines.append(f"{kind} {case['name']} {case['raw_hex']}")
        with tempfile.TemporaryDirectory() as temporary:
            vec_path = Path(temporary) / "golden_vectors.txt"
            vec_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
            self.assertIn(
                "OK",
                self._run_native_test(
                    "test_ak_lora_app.cpp",
                    "test_ak_lora_app",
                    args=("--vectors", str(vec_path)),
                ),
            )

    def test_ak_lora_esp32s3_hal_telemetry_summary(self) -> None:
        raw_json = self._run_native_test(
            "test_ak_lora_esp32s3_hal.cpp",
            "test_ak_lora_esp32s3_hal",
            args=("--dump-telemetry",),
        )
        hw_status, events = analyzer.load_telemetry_payload(raw_json)
        self.assertEqual(hw_status, "host_simulation_only")
        # This run deliberately injects 1 uplink drop and 1 CRC error in the
        # first ~9 slots (transient LQ dips to ~77% before recovering >90% mean).
        report = analyzer.analyze_telemetry(
            events, hardware_status=hw_status, min_lq=70.0
        )
        self.assertEqual(report["overall"], "PASS", json.dumps(report, indent=2))
        self.assertGreaterEqual(report["link_quality"]["uplink_lq_pct"]["mean"], 90.0)
        self.assertEqual(report["link_quality"]["downlink_lq_pct"]["min"], 100.0)
        self.assertEqual(report["checks"]["link_quality_ok"], "PASS")
        self.assertEqual(report["checks"]["tx_power_limit_ok"], "PASS")
        self.assertEqual(report["checks"]["tunnel_latency_ok"], "PASS")
        self.assertEqual(report["checks"]["tunnel_completion_ok"], "PASS")
        self.assertEqual(report["checks"]["crc_error_rate_ok"], "PASS")
        self.assertEqual(report["checks"]["fem_safety_ok"], "PASS")
        self.assertEqual(report["checks"]["role_switch_ok"], "PASS")
        self.assertEqual(report["link_quality"]["tx_drive_dbm_max"], 5)
        self.assertEqual(report["tunnel_latency"]["messages_completed"], 1)
        self.assertGreaterEqual(report["tunnel_latency"]["retries"], 1)
        self.assertEqual(report["rc_and_safety"]["fem_violations"], 0)
        self.assertEqual(report["rc_and_safety"]["role_faults"], 0)

    def test_ak_lora_rev_a3_pins_match_hardware_pin_map(self) -> None:
        net_pins: dict[str, int] = {}
        with PIN_MAP.open(encoding="utf-8-sig", newline="") as handle:
            for row in csv.DictReader(handle):
                sig = row["module_signal"].strip()
                if sig.startswith("IO"):
                    net_pins[row["net"].strip()] = int(sig[2:])

        header = (FW_ROOT / "ak-lora" / "include" / "ak_lora_rev_a3.h").read_text(encoding="utf-8")
        consts = {
            name: int(val)
            for name, val in re.findall(r"constexpr uint8_t (kPin\w+)\s*=\s*(\d+);", header)
        }
        hal_header = (
            FW_ROOT / "ak-lora" / "include" / "ak_lora_esp32s3_hal.h"
        ).read_text(encoding="utf-8")
        hal_asserts = {
            name: int(val)
            for name, val in re.findall(r"static_assert\((kPin\w+)\s*==\s*(\d+)u,", hal_header)
        }
        for name, net in AK_LORA_CONST_NETS.items():
            self.assertEqual(consts[name], net_pins[net], f"{name} vs {net}")
            self.assertEqual(hal_asserts[name], net_pins[net], f"hal static_assert {name} vs {net}")
        self.assertIn("constexpr int8_t kSx1280MaxDriveDbm = 5;", header)


class AkLoraBenchAnalyzerTests(unittest.TestCase):
    def test_fixture_telemetry_passes_with_expected_metrics(self) -> None:
        hw_status, events = analyzer.load_telemetry_payload(
            FIXTURE_PATH.read_text(encoding="utf-8")
        )
        report = analyzer.analyze_telemetry(events, hardware_status=hw_status)
        self.assertEqual(report["overall"], "PASS")
        self.assertEqual(report["hardware_status"], "host_simulation_only")
        self.assertEqual(report["tunnel_latency"]["messages_started"], 2)
        self.assertEqual(report["tunnel_latency"]["messages_completed"], 2)
        self.assertEqual(report["tunnel_latency"]["completion_rate_pct"], 100.0)
        self.assertEqual(report["tunnel_latency"]["retries"], 1)
        self.assertEqual(report["tunnel_latency"]["rtt_ms"]["min"], 32.0)
        self.assertEqual(report["tunnel_latency"]["rtt_ms"]["max"], 95.0)
        self.assertEqual(report["link_quality"]["tx_drive_dbm_max"], 5)
        self.assertEqual(report["rc_and_safety"]["crc_errors"], 1)

    def test_degraded_and_unsafe_events_fail(self) -> None:
        bad_events = [
            {"type": "link_stats", "uplink_lq": 60, "downlink_lq": 98, "rssi_dbm": -95, "snr_db": -2, "tx_drive_dbm": 6},
            {"type": "akp_tx", "t_ms": 10, "msg_id": 1},
            {"type": "akp_done", "t_ms": 900, "msg_id": 1, "rtt_ms": 890, "retries": 5},
            {"type": "rc_rx", "t_ms": 20, "failsafe": False},
            {"type": "crc_error", "t_ms": 25},
            {"type": "safety_summary", "fem_violations": 1, "pa_clamp_rejects": 1, "role_faults": 1},
        ]
        report = analyzer.analyze_telemetry(bad_events)
        self.assertEqual(report["overall"], "FAIL")
        self.assertEqual(report["checks"]["link_quality_ok"], "FAIL")
        self.assertEqual(report["checks"]["tx_power_limit_ok"], "FAIL")
        self.assertEqual(report["checks"]["tunnel_latency_ok"], "FAIL")
        self.assertEqual(report["checks"]["crc_error_rate_ok"], "FAIL")
        self.assertEqual(report["checks"]["fem_safety_ok"], "FAIL")
        self.assertEqual(report["checks"]["role_switch_ok"], "FAIL")

        role_ok = analyzer.analyze_telemetry(
            [{"type": "safety_summary", "fem_violations": 0, "pa_clamp_rejects": 0, "role_faults": 1}],
            expect_role_fault=True,
        )
        self.assertEqual(role_ok["overall"], "PASS")
        self.assertEqual(role_ok["checks"]["role_switch_ok"], "PASS")

    def test_empty_input_is_not_tested_and_cli_handles_json_and_errors(self) -> None:
        report = analyzer.analyze_telemetry([])
        self.assertEqual(report["overall"], "NOT_TESTED")

        with tempfile.TemporaryDirectory() as temporary:
            out_path = Path(temporary) / "report.json"
            ok = subprocess.run(
                [sys.executable, str(ANALYZER_PATH), str(FIXTURE_PATH), "--json", str(out_path)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(ok.returncode, 0, ok.stderr)
            self.assertEqual(json.loads(out_path.read_text(encoding="utf-8"))["overall"], "PASS")

            jsonl = "\n".join(
                json.dumps(ev)
                for ev in (
                    {"type": "link_stats", "uplink_lq": 100, "downlink_lq": 100, "rssi_dbm": -40, "snr_db": 9, "tx_drive_dbm": 0},
                    {"type": "safety_summary", "fem_violations": 0, "pa_clamp_rejects": 0, "role_faults": 0},
                )
            )
            stdin_res = subprocess.run(
                [sys.executable, str(ANALYZER_PATH), "-", "--json", "-"],
                input=jsonl,
                capture_output=True,
                text=True,
            )
            self.assertEqual(stdin_res.returncode, 0, stdin_res.stderr)
            self.assertEqual(json.loads(stdin_res.stdout)["overall"], "PASS")

            missing = subprocess.run(
                [sys.executable, str(ANALYZER_PATH), str(Path(temporary) / "missing.json")],
                capture_output=True,
                text=True,
            )
            self.assertEqual(missing.returncode, 1)
            self.assertNotIn("Traceback", missing.stderr)


if __name__ == "__main__":
    unittest.main()
