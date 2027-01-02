"""Host tests for Rev A3 diagnostic pin-bridge detection and summary gating."""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class DiagnosticChecksHostTest(unittest.TestCase):
    def test_diag_checks_host_program(self) -> None:
        compiler = shutil.which("g++") or shutil.which("c++")
        if compiler is None:
            self.skipTest("no host C++ compiler")
        with tempfile.TemporaryDirectory() as temporary:
            binary = Path(temporary) / "test_diag_checks"
            subprocess.run(
                [
                    compiler,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(ROOT / "diagnostic" / "include"),
                    str(ROOT / "tests" / "native_diag" / "test_diag_checks.cpp"),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            result = subprocess.run([str(binary)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("OK", result.stdout)

    def test_diagnostic_firmware_uses_weak_pulls_only_and_holds_rf_off(self) -> None:
        main_cpp = (ROOT / "diagnostic" / "src" / "main.cpp").read_text(encoding="utf-8")
        self.assertIn('#include "aerialkit_diag_checks.h"', main_cpp)
        self.assertIn("probePinPair(kRadioDio1, kRadioBusy)", main_cpp)
        self.assertIn("DIAG radio_pin_isolation busy_dio1=", main_cpp)
        self.assertIn("DIAG j5_pin_isolation", main_cpp)
        self.assertIn("DIAG summary overall=", main_cpp)
        self.assertNotIn("pinMode(kRadioDio1, OUTPUT)", main_cpp)
        self.assertNotIn("pinMode(kRadioBusy, OUTPUT)", main_cpp)


if __name__ == "__main__":
    unittest.main()
