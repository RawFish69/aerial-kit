"""Host C/C++ tests for bootloader/selector.c and aerialkit_dual_role.cpp."""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
NATIVE_DIR = ROOT / "tests" / "native_bootloader"


class BootloaderAndOtaHostTests(unittest.TestCase):
    def test_bootloader_selector_c_program(self) -> None:
        compiler = shutil.which("gcc") or shutil.which("cc")
        if compiler is None:
            self.skipTest("no host C compiler")
        with tempfile.TemporaryDirectory() as temporary:
            binary = Path(temporary) / "test_selector"
            subprocess.run(
                [
                    compiler,
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(ROOT / "bootloader"),
                    str(NATIVE_DIR / "test_selector.c"),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            result = subprocess.run([str(binary)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("OK", result.stdout)

    def test_dual_role_ota_integration_program(self) -> None:
        c_compiler = shutil.which("gcc") or shutil.which("cc")
        cxx_compiler = shutil.which("g++") or shutil.which("c++")
        if c_compiler is None or cxx_compiler is None:
            self.skipTest("no host C/C++ compiler")
        with tempfile.TemporaryDirectory() as temporary:
            temp = Path(temporary)
            selector_shim = temp / "selector_shim.c"
            selector_shim.write_text(
                "#include <stdint.h>\n"
                "extern volatile uint32_t mock_gpio_in;\n"
                "extern volatile uint32_t mock_io_mux_gpio4;\n"
                "#define AERIALKIT_HOST_TEST 1\n"
                "#define AERIALKIT_GPIO_IN_REG (mock_gpio_in)\n"
                "#define AERIALKIT_IO_MUX_GPIO4_REG (mock_io_mux_gpio4)\n"
                '#include "selector.c"\n',
                encoding="utf-8",
            )
            selector_obj = temp / "selector_shim.o"
            subprocess.run(
                [
                    c_compiler,
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(ROOT / "bootloader"),
                    "-c",
                    str(selector_shim),
                    "-o",
                    str(selector_obj),
                ],
                check=True,
            )
            binary = temp / "test_dual_role_ota"
            subprocess.run(
                [
                    cxx_compiler,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(NATIVE_DIR / "stubs"),
                    "-I",
                    str(ROOT / "expresslrs-overlay" / "include"),
                    str(ROOT / "expresslrs-overlay" / "src" / "aerialkit_dual_role.cpp"),
                    str(NATIVE_DIR / "test_dual_role_ota.cpp"),
                    str(selector_obj),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            result = subprocess.run([str(binary)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("OK", result.stdout)


if __name__ == "__main__":
    unittest.main()
