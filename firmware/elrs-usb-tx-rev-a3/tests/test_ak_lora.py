"""Host C++17 tests for the AK-Link 2.4 (ak-lora) protocol module."""

from __future__ import annotations

import csv
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest


FW_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = FW_ROOT.parents[1]
PIN_MAP = REPO_ROOT / "hardware" / "overlays" / "elrs-usb-tx" / "rev-a3" / "data" / "esp32-pin-map.csv"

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
    def _run_native_test(self, source_name: str, binary_name: str) -> None:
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
            result = subprocess.run([str(binary)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("OK", result.stdout)

    def test_ak_lora_link_host_program(self) -> None:
        self._run_native_test("test_ak_lora_link.cpp", "test_ak_lora_link")

    def test_ak_sx1280_drv_host_program(self) -> None:
        self._run_native_test("test_ak_sx1280_drv.cpp", "test_ak_sx1280_drv")

    def test_ak_lora_e2e_host_program(self) -> None:
        self._run_native_test("test_ak_lora_e2e.cpp", "test_ak_lora_e2e")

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
        for name, net in AK_LORA_CONST_NETS.items():
            self.assertEqual(consts[name], net_pins[net], f"{name} vs {net}")
        self.assertIn("constexpr int8_t kSx1280MaxDriveDbm = 5;", header)


if __name__ == "__main__":
    unittest.main()
