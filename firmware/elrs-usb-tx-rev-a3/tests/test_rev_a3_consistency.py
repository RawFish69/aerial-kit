"""Offline cross-verification for Rev A3 hardware, firmware, and radio docs.

Checks pinout agreement across EAGLE-verified CSVs, Markdown docs, firmware
sources, and target JSONs; release/manifest/BOM/partition consistency; local
links and product naming; and CLI syntax/help/error handling for shell and
Python tools without touching USB or serial hardware.
"""

from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path
import py_compile
import re
import subprocess
import sys
import tempfile
import unittest


FW_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = FW_ROOT.parents[1]
HW_ROOT = REPO_ROOT / "hardware"
REV_A3_DIR = HW_ROOT / "overlays" / "elrs-usb-tx" / "rev-a3"
DATA_DIR = REV_A3_DIR / "data"
RADIO_BENCH = REPO_ROOT / "docs" / "RADIO-BENCH.md"
RELEASES_DIR = FW_ROOT / "releases"
CURRENT_RELEASE = "9b48f01f"

TARGET_JSON_PINS = {
    "serial_rx": "U0RXD",
    "serial_tx": "U0TXD",
    "radio_miso": "RADIO_MISO",
    "radio_mosi": "RADIO_MOSI",
    "radio_sck": "RADIO_SCK",
    "radio_busy": "RADIO_BUSY",
    "radio_dio1": "RADIO_DIO1",
    "radio_rst": "RADIO_NRESET",
    "radio_nss": "RADIO_NSS",
    "power_rxen": "PA_RXEN",
    "power_txen": "PA_TXEN",
    "led_rgb": "LED_DATA",
    "button": "ESP_IO0",
    "i2c_sda": "I2C_SDA",
    "i2c_scl": "I2C_SCL",
}

DIAGNOSTIC_CONST_PINS = {
    "kFemTxEnable": "PA_TXEN",
    "kFemRxEnable": "PA_RXEN",
    "kRoleSelect": "ROLE_SEL",
    "kUartTx": "U0TXD",
    "kUartRx": "U0RXD",
    "kLedData": "LED_DATA",
    "kRadioNss": "RADIO_NSS",
    "kRadioMosi": "RADIO_MOSI",
    "kRadioSck": "RADIO_SCK",
    "kRadioMiso": "RADIO_MISO",
    "kRadioReset": "RADIO_NRESET",
    "kRadioDio1": "RADIO_DIO1",
    "kRadioBusy": "RADIO_BUSY",
    "kI2cSda": "I2C_SDA",
    "kI2cScl": "I2C_SCL",
}

HARDWARE_MD_SIGNALS = {
    "BOOT/BIND": (0,),
    "Role select": (4,),
    "FEM TX enable": (6,),
    "FEM RX enable": (7,),
    "SX1280 DIO1 / IRQ": (8,),
    "SX1280 BUSY": (9,),
    "SX1280 NSS": (10,),
    "SX1280 MOSI": (11,),
    "SX1280 SCK": (12,),
    "SX1280 MISO": (13,),
    "SX1280 reset": (14,),
    "USB D− / D+": (19, 20),
    "Addressable RGB LED": (21,),
    "I²C SDA / SCL": (34, 48),
    "UART0 TX / RX": (43, 44),
    "Breakout GPIO": (35, 36, 37, 38),
    "JTAG TCK / TDO / TDI / TMS": (39, 40, 41, 42),
}

FW_README_SIGNALS = {
    "UART0 RX / TX": (44, 43),
    "SX1280 NSS / MOSI / SCK / MISO": (10, 11, 12, 13),
    "SX1280 RESET / BUSY / DIO1": (14, 9, 8),
    "RFX2401C TXEN / RXEN": (6, 7),
    "Role select": (4,),
    "WS2812 data": (21,),
    "I2C SDA / SCL": (34, 48),
}

EXPECTED_BOM_VALUES = {
    "C1": "100n",
    "C2": "4.7n DNP",
    "C3": "12p DNP",
    "C4": "12p DNP",
    "C6": "4.7u",
    "C7": "100n",
    "C8": "6.8p",
    "C9": "22u",
    "C19": "1u",
    "C30": "100p",
    "C33": "0.3p",
    "D1": "USBLC6-2SC6",
    "F1": "0.5A hold",
    "J1": "USB4105-GF-A",
    "J2": "U.FL-R-SMT-1",
    "L1": "2.2uH",
    "L2": "15uH",
    "LED1": "WS2812B-2020",
    "R1": "5.1k",
    "R2": "5.1k",
    "R3": "0R",
    "R4": "22R",
    "R5": "22R",
    "R9": "453k",
    "R10": "100k",
    "R11": "10k",
    "R12": "10k",
    "R13": "10k",
    "R14": "10k",
    "R15": "33R",
    "R16": "0R",
    "R17": "1k",
    "R18": "1k",
    "R19": "100k",
    "R20": "100k",
    "R22": "4.7k",
    "R23": "4.7k",
    "R24": "0R",
    "R26": "10k",
    "R27": "10k",
    "R28": "10k",
    "U2": "TLV62569DBVR",
    "U3": "ESP32-S3-MINI-1U-N8",
    "U4": "SX1280IMLTRT",
    "U5": "RFX2401C",
    "Y1": "52MHz 10pF",
}


def load_pin_map_by_net() -> dict[str, int]:
    pins: dict[str, int] = {}
    with (DATA_DIR / "esp32-pin-map.csv").open(encoding="utf-8-sig", newline="") as handle:
        for row in csv.DictReader(handle):
            signal = row["module_signal"].strip()
            if signal.startswith("IO"):
                pins[row["net"].strip()] = int(signal[2:])
    return pins


def load_components() -> dict[str, dict[str, str]]:
    with (DATA_DIR / "components.csv").open(encoding="utf-8-sig", newline="") as handle:
        return {row["ref"].strip(): row for row in csv.DictReader(handle)}


def parse_markdown_table(text: str, heading: str) -> dict[str, tuple[int, ...]]:
    pattern = re.compile(
        rf"^{re.escape(heading)}\s*\n+\|[^\n]+\n\|[^\n]+\n((?:\|[^\n]+\n?)+)",
        re.MULTILINE,
    )
    match = pattern.search(text)
    if not match:
        raise AssertionError(f"table under {heading!r} not found")
    rows: dict[str, tuple[int, ...]] = {}
    for line in match.group(1).strip().splitlines():
        cells = [cell.strip() for cell in line.strip("|").split("|")]
        rows[cells[0]] = tuple(int(n) for n in re.findall(r"\d+", cells[1]))
    return rows


def heading_slugs(path: Path) -> set[str]:
    slugs: set[str] = set()
    for heading in re.findall(r"^#{1,6}\s+(.*)$", path.read_text(encoding="utf-8"), re.M):
        slug = re.sub(r"[^a-z0-9\s-]", "", heading.lower()).strip()
        slugs.add(re.sub(r"\s+", "-", slug))
    return slugs


class PinoutConsistencyTests(unittest.TestCase):
    def setUp(self) -> None:
        self.net_pins = load_pin_map_by_net()

    def test_target_jsons_match_pin_map_and_power_limits(self) -> None:
        tx = json.loads((FW_ROOT / "targets" / "TX" / "AerialKit ELRS USB TX Rev A3.json").read_text())
        rx = json.loads((FW_ROOT / "targets" / "RX" / "AerialKit ELRS USB TX Rev A3.json").read_text())
        self.assertEqual(tx, rx)
        for key, net in TARGET_JSON_PINS.items():
            self.assertEqual(tx[key], self.net_pins[net], f"{key} vs {net}")
        self.assertTrue(tx["radio_dcdc"])
        self.assertTrue(tx["led_rgb_isgrb"])
        self.assertEqual(tx["power_values"], [-18, -14, -10, -6, 5])
        self.assertEqual(tx["power_default"], 0)
        self.assertEqual(max(tx["power_values"]), 5)

    def test_diagnostic_and_overlay_sources_match_pin_map(self) -> None:
        diag = (FW_ROOT / "diagnostic" / "src" / "main.cpp").read_text(encoding="utf-8")
        consts = {
            name: int(value)
            for name, value in re.findall(r"constexpr uint8_t (k\w+)\s*=\s*(\d+);", diag)
        }
        for name, net in DIAGNOSTIC_CONST_PINS.items():
            self.assertEqual(consts[name], self.net_pins[net], f"{name} vs {net}")
        self.assertEqual(consts["kLedBrightness"], 26)
        for gpio in (0, 3, 35, 36, 37, 38, 45, 46):
            self.assertIn(f"pinMode({gpio},", diag)

        boot_diag = (
            FW_ROOT / "expresslrs-overlay" / "src" / "aerialkit_boot_diagnostics.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn(f"constexpr int ROLE_PIN = {self.net_pins['ROLE_SEL']};", boot_diag)
        self.assertIn(f"constexpr int TX_ENABLE_PIN = {self.net_pins['PA_TXEN']};", boot_diag)
        self.assertIn(f"constexpr int RX_ENABLE_PIN = {self.net_pins['PA_RXEN']};", boot_diag)
        self.assertIn("RX_ROLE ? 420000 : 400000", boot_diag)

        ws2812 = (
            FW_ROOT / "expresslrs-overlay" / "src" / "aerialkit_ws2812.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn(f"constexpr gpio_num_t LED_PIN = GPIO_NUM_{self.net_pins['LED_DATA']};", ws2812)

        led_hdr = (
            FW_ROOT / "expresslrs-overlay" / "include" / "aerialkit_led_state_machine.h"
        ).read_text(encoding="utf-8")
        self.assertRegex(
            led_hdr,
            r"AERIALKIT_WS2812_OPERATIONAL_ORDER\s*=\s*\{\s*1,\s*// green\s*0,\s*// red\s*2,\s*// blue",
        )

        selector = (FW_ROOT / "bootloader" / "selector.c").read_text(encoding="utf-8")
        self.assertIn(f"(1U << {self.net_pins['ROLE_SEL']})", selector)

        patch = (FW_ROOT / "patches" / "expresslrs-4.1.0-aerialkit.patch").read_text(encoding="utf-8")
        self.assertEqual(
            patch.count(f"-D AERIALKIT_ROLE_SELECT_PIN={self.net_pins['ROLE_SEL']}"),
            2,
        )
        self.assertEqual(patch.count("-D WS2812_BRIGHTNESS=26"), 2)

    def test_markdown_pin_tables_and_radio_bench_match_pin_map(self) -> None:
        hw_md = (REV_A3_DIR / "HARDWARE.md").read_text(encoding="utf-8")
        hw_table = parse_markdown_table(hw_md, "## Firmware-facing signals")
        self.assertEqual(hw_table, HARDWARE_MD_SIGNALS)
        self.assertEqual(hw_table["SX1280 DIO1 / IRQ"], (self.net_pins["RADIO_DIO1"],))
        self.assertEqual(hw_table["SX1280 BUSY"], (self.net_pins["RADIO_BUSY"],))
        self.assertEqual(hw_table["USB D− / D+"], (self.net_pins["USB_MCU_DN"], self.net_pins["USB_MCU_DP"]))
        self.assertEqual(hw_table["I²C SDA / SCL"], (self.net_pins["I2C_SDA"], self.net_pins["I2C_SCL"]))
        self.assertEqual(hw_table["UART0 TX / RX"], (self.net_pins["U0TXD"], self.net_pins["U0RXD"]))
        self.assertEqual(
            hw_table["JTAG TCK / TDO / TDI / TMS"],
            (
                self.net_pins["JTAG_TCK"],
                self.net_pins["JTAG_TDO"],
                self.net_pins["JTAG_TDI"],
                self.net_pins["JTAG_TMS"],
            ),
        )

        fw_md = (FW_ROOT / "README.md").read_text(encoding="utf-8")
        fw_table = parse_markdown_table(fw_md, "## Hardware mapping")
        self.assertEqual(fw_table, FW_README_SIGNALS)

        ubuntu_md = re.sub(
            r"\s+", " ", (REV_A3_DIR / "UBUNTU-BRINGUP.md").read_text(encoding="utf-8")
        )
        self.assertIn("J3.3 (board TX GPIO43)", ubuntu_md)
        self.assertIn("J3.4 (board RX GPIO44)", ubuntu_md)
        self.assertIn("GPIO4 high starts TX", ubuntu_md)
        self.assertIn("GPIO4 low starts RX", ubuntu_md)
        self.assertIn("8 MiB (8,388,608 bytes)", ubuntu_md)

        bench_md = (REV_A3_DIR / "BENCH-CHECKLIST.md").read_text(encoding="utf-8")
        self.assertIn("`TP7` `BUSY`", bench_md)
        self.assertIn("`TP8` `IRQ`", bench_md)
        self.assertIn("TP1 (bottom side, `RST`)", bench_md)

        radio_md = RADIO_BENCH.read_text(encoding="utf-8")
        self.assertIn("TX logical host rate: 400000 baud.", radio_md)
        self.assertIn("RX logical FC-facing rate: 420000 baud.", radio_md)
        self.assertIn("`GPIO4` high = TX", radio_md)
        self.assertIn("`GPIO4` low = RX", radio_md)
        self.assertIn("GPIO6/7", radio_md)


class ReleaseAndBomConsistencyTests(unittest.TestCase):
    def test_upstream_lock_matches_bootstrap(self) -> None:
        lock = dict(
            line.split("=", 1)
            for line in (FW_ROOT / "upstream.lock").read_text(encoding="utf-8").splitlines()
            if "=" in line
        )
        bootstrap = (FW_ROOT / "scripts" / "bootstrap.sh").read_text(encoding="utf-8")
        self.assertIn(lock["EXPRESSLRS_COMMIT"], bootstrap)
        self.assertIn(lock["TARGETS_COMMIT"], bootstrap)
        self.assertIn(f"--branch {lock['EXPRESSLRS_TAG']}", bootstrap)

    def test_all_release_directories_are_self_consistent(self) -> None:
        csv_parts: dict[str, tuple[str, int]] = {}
        with (FW_ROOT / "partitions" / "dual-role.csv").open(encoding="utf-8") as handle:
            for row in csv.reader(line for line in handle if line.strip() and not line.lstrip().startswith("#")):
                csv_parts[row[0].strip()] = (hex(int(row[3].strip(), 0)), int(row[4].strip(), 0))

        release_dirs = sorted(path for path in RELEASES_DIR.iterdir() if path.is_dir())
        self.assertTrue(release_dirs)
        for rdir in release_dirs:
            manifest_path = rdir / "manifest.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            self.assertEqual(manifest["sha256"][:8], rdir.name)
            self.assertEqual(manifest["flash_size"], 8388608)
            self.assertEqual(manifest["flash_offset"], "0x0")
            self.assertEqual(
                {k: (v["offset"], v["size"]) for k, v in manifest["partitions"].items()},
                csv_parts,
            )
            self.assertEqual(
                manifest["role_state"]["offset"],
                int(manifest["partitions"]["role_state"]["offset"], 0),
            )
            self.assertEqual(
                manifest["littlefs"]["offset"],
                int(manifest["partitions"]["spiffs"]["offset"], 0),
            )
            self.assertEqual(
                manifest["littlefs"]["size"],
                manifest["partitions"]["spiffs"]["size"],
            )
            self.assertEqual(
                manifest["image_size"],
                manifest["littlefs"]["offset"] + manifest["littlefs"]["size"],
            )
            self.assertLessEqual(manifest["image_size"], manifest["flash_size"])

            sums = {}
            for line in (rdir / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
                if line.strip():
                    digest, name = line.split(maxsplit=1)
                    sums[name] = digest
            self.assertEqual(sums["aerialkit-rev-a3-elrs-dual-role.bin"], manifest["sha256"])
            self.assertEqual(
                sums["aerialkit-rev-a3-elrs-dual-role.json"],
                hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
                f"{rdir.name}: manifest.json SHA256SUMS mismatch",
            )

            app_elf = {}
            for line in (rdir / "APP-ELF-SHA256SUMS").read_text(encoding="utf-8").splitlines():
                if line.strip():
                    digest, name = line.split(maxsplit=1)
                    app_elf[name] = digest
            self.assertEqual(len(app_elf), 4)
            self.assertEqual(
                app_elf["AERIALKIT_ELRS_USB_TX_REV_A3_via_UART/firmware.bin"],
                manifest["applications"]["tx"]["sha256"],
            )
            self.assertEqual(
                app_elf["AERIALKIT_ELRS_USB_TX_REV_A3_RX_via_UART/firmware.bin"],
                manifest["applications"]["rx"]["sha256"],
            )
            self.assertIn("AERIALKIT_ELRS_USB_TX_REV_A3_via_UART/firmware.elf", app_elf)
            self.assertIn("AERIALKIT_ELRS_USB_TX_REV_A3_RX_via_UART/firmware.elf", app_elf)

    def test_current_release_metadata_matches_docs(self) -> None:
        rdir = RELEASES_DIR / CURRENT_RELEASE
        manifest = json.loads((rdir / "manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest["roles"], {"gpio4_low": "rx", "gpio4_high": "tx"})
        self.assertEqual(manifest["bootloader"]["elf"], "bootloader_qio_80m.elf")
        self.assertEqual(manifest["bootloader"]["sdk_memory_type"], "qio_qspi")

        release_readme = (rdir / "README.md").read_text(encoding="utf-8")
        self.assertIn(manifest["sha256"], release_readme)
        self.assertIn(str(manifest["image_size"]), release_readme)
        self.assertIn(manifest["applications"]["tx"]["sha256"], release_readme)
        self.assertIn(manifest["applications"]["rx"]["sha256"], release_readme)

        radio_bench = RADIO_BENCH.read_text(encoding="utf-8")
        self.assertIn(manifest["sha256"], radio_bench)
        self.assertIn(f"size: {manifest['image_size']} bytes", radio_bench)
        self.assertIn(f"releases/{CURRENT_RELEASE}/README.md", radio_bench)

        fw_readme = (FW_ROOT / "README.md").read_text(encoding="utf-8")
        self.assertIn(manifest["sha256"], fw_readme)
        self.assertIn(f"releases/{CURRENT_RELEASE}/", fw_readme)

    def test_overlay_bom_design_rules_and_silkscreen(self) -> None:
        sys.path.insert(0, str(HW_ROOT / "tools"))
        import check_overlays

        self.assertEqual(check_overlays.check_overlay(REV_A3_DIR), [])

        components = load_components()
        self.assertEqual(len(components), 87)
        for ref, expected_value in EXPECTED_BOM_VALUES.items():
            self.assertEqual(components[ref]["schematic_value"], expected_value, ref)
            self.assertEqual(components[ref]["pcb_value"], expected_value, ref)
        dnp_refs = sorted(
            ref for ref, row in components.items() if row["population_designation"] == "DNP"
        )
        self.assertEqual(dnp_refs, ["C2", "C3", "C4"])
        self.assertEqual(components["SW2"]["device"], "SSSS810701")
        self.assertEqual(components["SW2"]["rotation"], "R180")
        self.assertEqual(components["J3"]["side"], "bottom")
        self.assertEqual(components["J5"]["side"], "top")
        self.assertEqual(components["J2"]["side"], "bottom")

        with (DATA_DIR / "design-rules.csv").open(encoding="utf-8-sig", newline="") as handle:
            rules = {row["parameter"]: row["value"] for row in csv.DictReader(handle)}
        self.assertEqual(rules["layerSetup"], "(1*2*15*16)")
        self.assertEqual(rules["msWidth"], "5mil")
        self.assertEqual(rules["mdWireWire"], "5mil")
        self.assertEqual(rules["msDrill"], "0.2mm")

        with (DATA_DIR / "layout-silkscreen.csv").open(encoding="utf-8-sig", newline="") as handle:
            silk = {row["text"] for row in csv.DictReader(handle)}
        for token in ("AERIAL KIT", "REV A3", "2.4GHz", "TRANSCEIVER", "TX/RX", "BOOT", "RF ANT", "BUSY", "IRQ", "RST", "IO0"):
            self.assertIn(token, silk)

        errata_path = REV_A3_DIR.parent / "REV-A4-ERRATA.md"
        self.assertTrue(errata_path.is_file())
        errata = errata_path.read_text(encoding="utf-8")
        self.assertIn("AerialKit 2.4GHz LoRa Transceiver", errata)
        for ref in ("SW2", "R26", "TP5", "TP6", "U4", "TP7", "TP8", "J3", "J5", "C2", "C3", "C4", "R24", "U5", "J2", "LED1", "R15", "J1", "F1", "U2", "L1", "C9", "C11", "C12"):
            self.assertIn(f"`{ref}`", errata)
            self.assertIn(ref, components, f"errata ref {ref} missing from components.csv")


class DocsAndToolCliTests(unittest.TestCase):
    def test_markdown_links_and_local_refs_resolve(self) -> None:
        md_files = (
            sorted(HW_ROOT.rglob("*.md"))
            + sorted(FW_ROOT.rglob("*.md"))
            + [RADIO_BENCH]
        )
        link_re = re.compile(r"\[[^\]]*\]\(([^)]+)\)")
        for md in md_files:
            text = md.read_text(encoding="utf-8")
            for match in link_re.finditer(text):
                url = match.group(1).strip()
                if url.startswith(("http://", "https://", "mailto:", "#")):
                    continue
                path_part, _, anchor = url.partition("#")
                target = (md.parent / path_part).resolve()
                self.assertTrue(target.exists(), f"broken link in {md}: {url}")
                if anchor and target.suffix == ".md":
                    self.assertIn(anchor, heading_slugs(target), f"broken anchor in {md}: {url}")

        for md in (FW_ROOT / "README.md", FW_ROOT / "docs" / "HOST-LINK.md"):
            text = md.read_text(encoding="utf-8")
            for match in re.finditer(r"`((?:\.\.?/)+[^`\s]+)`", text):
                ref = match.group(1)
                if any(ch in ref for ch in "*<>{}"):
                    continue
                self.assertTrue((md.parent / ref).exists(), f"broken ref in {md}: {ref}")

        for doc in (HW_ROOT / "README.md", FW_ROOT / "README.md", FW_ROOT / "docs" / "HOST-LINK.md", RADIO_BENCH):
            normalized = re.sub(r"\s+", " ", doc.read_text(encoding="utf-8"))
            self.assertIn("AerialKit 2.4GHz LoRa Transceiver", normalized, str(doc))

    def test_shell_and_python_syntax(self) -> None:
        for script in sorted((FW_ROOT / "scripts").glob("*.sh")):
            result = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, f"{script}: {result.stderr}")

        with tempfile.TemporaryDirectory() as temp:
            for py_file in sorted((HW_ROOT / "tools").glob("*.py")) + sorted((FW_ROOT / "tools").glob("*.py")):
                cfile = Path(temp) / f"{py_file.stem}.pyc"
                py_compile.compile(str(py_file), cfile=str(cfile), doraise=True)

    def test_tool_help_and_clean_errors(self) -> None:
        help_cmds = (
            [sys.executable, str(HW_ROOT / "tools" / "check_overlays.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "usb_crsf_bench.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "parse_bench_log.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "assemble_dual_role.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "apply_targets.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "apply_rf_defaults.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "apply_rf_probe.py"), "--help"],
            [sys.executable, str(FW_ROOT / "tools" / "apply_usb_rx_probe.py"), "--help"],
            ["bash", str(FW_ROOT / "scripts" / "bootstrap.sh"), "--help"],
            ["bash", str(FW_ROOT / "scripts" / "build.sh"), "--help"],
            ["bash", str(FW_ROOT / "scripts" / "flash.sh"), "--help"],
        )
        for cmd in help_cmds:
            result = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, f"{cmd}: {result.stdout}{result.stderr}")
            self.assertIn("usage:", (result.stdout + result.stderr).lower(), str(cmd))

        error_cmds = (
            ([sys.executable, str(FW_ROOT / "tools" / "apply_targets.py")], 2),
            ([sys.executable, str(FW_ROOT / "tools" / "apply_rf_defaults.py")], 2),
            ([sys.executable, str(FW_ROOT / "tools" / "apply_rf_probe.py")], 2),
            ([sys.executable, str(FW_ROOT / "tools" / "apply_usb_rx_probe.py")], 2),
            (["bash", str(FW_ROOT / "scripts" / "bootstrap.sh"), "extra"], 2),
            (["bash", str(FW_ROOT / "scripts" / "build.sh"), "bogus"], 2),
            (["bash", str(FW_ROOT / "scripts" / "flash.sh")], 2),
            (["bash", str(FW_ROOT / "scripts" / "flash.sh"), "bogus", "/dev/null"], 2),
            (["bash", str(FW_ROOT / "scripts" / "flash.sh"), "dual", "/dev/null"], 2),
        )
        for cmd, expected_rc in error_cmds:
            result = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(result.returncode, expected_rc, f"{cmd}: {result.stdout}{result.stderr}")
            self.assertNotIn("Traceback", result.stdout + result.stderr, str(cmd))

        with tempfile.TemporaryDirectory() as temp:
            missing = Path(temp) / "missing"
            for tool in ("apply_targets.py", "apply_rf_defaults.py", "apply_rf_probe.py", "apply_usb_rx_probe.py", "parse_bench_log.py"):
                result = subprocess.run(
                    [sys.executable, str(FW_ROOT / "tools" / tool), str(missing)],
                    capture_output=True,
                    text=True,
                )
                self.assertEqual(result.returncode, 1, f"{tool}: {result.stderr}")
                self.assertNotIn("Traceback", result.stdout + result.stderr, tool)

            targets_dir = Path(temp) / "targets"
            targets_dir.mkdir()
            (targets_dir / "targets.json").write_text("{}\n", encoding="utf-8")
            result = subprocess.run(
                [sys.executable, str(FW_ROOT / "tools" / "apply_targets.py"), str(targets_dir)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            installed = json.loads((targets_dir / "targets.json").read_text(encoding="utf-8"))
            self.assertIn("aerialkit", installed)
            for role in ("TX", "RX"):
                self.assertTrue((targets_dir / role / "AerialKit ELRS USB TX Rev A3.json").is_file())


if __name__ == "__main__":
    unittest.main()
