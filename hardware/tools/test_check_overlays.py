"""Tests for check_overlays.py.

    python3 -m unittest discover -s hardware/tools -v
"""

from __future__ import annotations

import hashlib
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import check_overlays as check  # noqa: E402

SCH = """<eagle><drawing><schematic>
<libraries><library name="l"><devicesets>
 <deviceset name="R"><devices><device name="0402" package="R0402"><connects>
  <connect gate="G$1" pin="1" pad="1"/><connect gate="G$1" pin="2" pad="2"/>
 </connects></device></devices></deviceset>
</devicesets></library></libraries>
<parts><part name="R1" library="l" deviceset="R" device="0402" value="1k"/></parts>
<sheets><sheet><nets>
 <net name="A"><segment><pinref part="R1" gate="G$1" pin="1"/></segment></net>
 <net name="B"><segment><pinref part="R1" gate="G$1" pin="2"/></segment></net>
</nets></sheet></sheets>
</schematic></drawing></eagle>"""

BRD = """<eagle><drawing><board>
<elements><element name="R1" package="R0402" value="1k" x="1.5" y="2" rot="MR0"/></elements>
<signals>
 <signal name="A"><contactref element="R1" pad="1"/></signal>
 <signal name="B"><contactref element="R1" pad="2"/></signal>
</signals>
</board></drawing></eagle>"""

COMPONENTS = ("ref,schematic_value,pcb_value,device_set,device,footprint,"
              "x_mm,y_mm,rotation,side\n"
              "R1,1k,1k,R,0402,R0402,1.5,2,MR0,bottom\n")


class OverlayFixture(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name) / "board" / "rev"
        self.write("README.md", "# fixture\n")
        self.write("pin-map.csv", "pin,port,signal\n1,PA0,A\n2,PA1,B\n")
        self.write("bom.csv", "ref,qty\nR1,1\n")

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def sum_all(self):
        lines = [f"{hashlib.sha256(p.read_bytes()).hexdigest()}  "
                 f"{p.relative_to(self.root).as_posix()}"
                 for p in sorted(self.root.rglob("*"))
                 if p.is_file() and p.name != "SHA256SUMS"]
        self.write("SHA256SUMS", "\n".join(lines) + "\n")

    def findings(self):
        return "\n".join(check.check_overlay(self.root))

    def add_eagle(self):
        self.write("eagle/x.sch", SCH)
        self.write("eagle/x.brd", BRD)
        self.write("data/components.csv", COMPONENTS)
        self.write("data/pcb-nets.csv", "net,ref,pad\nA,R1,1\nB,R1,2\n")
        self.write("data/schematic-nets.csv",
                   "net,sheet,ref,gate,pin\nA,1,R1,G$1,1\nB,1,R1,G$1,2\n")


class GenericChecks(OverlayFixture):
    def test_clean_overlay(self):
        self.sum_all()
        self.assertEqual(self.findings(), "")

    def test_missing_required_files(self):
        (self.root / "README.md").unlink()
        (self.root / "pin-map.csv").unlink()
        found = self.findings()
        for text in ("README.md", "SHA256SUMS", "pin map"):
            self.assertIn(text, found)

    def test_changed_missing_and_unlisted_files(self):
        self.sum_all()
        self.write("README.md", "changed\n")
        (self.root / "bom.csv").unlink()
        self.write("extra.csv", "a\n1\n")
        found = self.findings()
        self.assertIn("checksum mismatch: README.md", found)
        self.assertIn("lists a missing file: bom.csv", found)
        self.assertIn("not listed in SHA256SUMS: extra.csv", found)

    def test_sum_path_may_not_leave_overlay(self):
        self.write("SHA256SUMS", f"{'0' * 64}  ../outside\n")
        self.assertIn("outside the overlay", self.findings())

    def test_bad_csv(self):
        self.write("bom.csv", "ref,qty\nR1,1,extra\n")
        self.sum_all()
        self.assertIn("row 2 has 3 fields", self.findings())

    def test_duplicate_assignments(self):
        self.write("pin-map.csv", "pin,port,signal\n1,PA0,A\n1,PA0,A\n")
        self.sum_all()
        found = self.findings()
        for column in ("pin '1'", "port 'PA0'", "signal 'A'"):
            self.assertIn(column, found)

    def test_duplicate_pad_inside_a_list(self):
        rows = [{"module_pad": "1 2", "module_signal": "X"},
                {"module_pad": "2", "module_signal": "Y"}]
        self.assertEqual(check.check_pin_map(rows),
                         ["module_pad '2' is assigned 2 times"])


class EagleChecks(OverlayFixture):
    def setUp(self):
        super().setUp()
        self.add_eagle()

    def test_matching_exports(self):
        self.sum_all()
        self.assertEqual(self.findings(), "")

    def test_wrong_net_in_csv(self):
        self.write("data/pcb-nets.csv", "net,ref,pad\nA,R1,1\nA,R1,2\n")
        self.sum_all()
        found = self.findings()
        self.assertIn("in the CSV but not in the XML: A R1 2", found)
        self.assertIn("in the XML but not in the CSV: B R1 2", found)

    def test_wrong_component_value_and_position(self):
        self.write("data/components.csv",
                   COMPONENTS.replace("R1,1k,1k", "R1,2k,1k").replace(",1.5,", ",9,"))
        self.sum_all()
        found = self.findings()
        self.assertIn("R1 schematic_value", found)
        self.assertIn("R1 x_mm", found)

    def test_schematic_and_board_disagree(self):
        self.write("eagle/x.brd", BRD.replace('name="B"', 'name="C"'))
        self.sum_all()
        self.assertIn("on the board but not the schematic: C R1 2", self.findings())


class RevA3(unittest.TestCase):
    """Mutate a copy of the real files so the comparison is known to bite."""

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name) / "rev-a3"
        shutil.copytree(check.OVERLAYS / "elrs-usb-tx" / "rev-a3", self.root,
                        ignore=shutil.ignore_patterns("previews", "fusion-cache"))

    def eagle(self):
        return check.check_eagle(self.root)

    def mutate(self, name, old, new):
        path = self.root / name
        text = path.read_text(encoding="utf-8")
        self.assertIn(old, text)
        path.write_text(text.replace(old, new, 1), encoding="utf-8")

    def test_shipped_nets_and_components_agree(self):
        self.assertEqual(self.eagle(), [])

    def test_changed_component_is_found(self):
        self.mutate("data/components.csv", "C1,100n,100n", "C1,1u,100n")
        self.assertTrue(any("C1 schematic_value" in e for e in self.eagle()))

    def test_changed_net_is_found(self):
        self.mutate("data/pcb-nets.csv", "VBUS_IN,J1,A4B9", "VBUS,J1,A4B9")
        self.assertTrue(any("pcb-nets.csv" in e for e in self.eagle()))

    def test_changed_module_pad_is_found(self):
        self.mutate("data/esp32-pin-map.csv", "EN,45,", "EN,44,")
        self.assertTrue(any("ESP_EN module_pad" in e for e in self.eagle()))


class CommandLineTests(unittest.TestCase):
    def test_help_exits_zero(self):
        script = Path(__file__).resolve().parent / "check_overlays.py"
        result = subprocess.run(
            [sys.executable, str(script), "--help"],
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("usage:", result.stdout)

    def test_missing_directory_reports_finding(self):
        script = Path(__file__).resolve().parent / "check_overlays.py"
        with tempfile.TemporaryDirectory() as temp:
            missing = Path(temp) / "does-not-exist"
            result = subprocess.run(
                [sys.executable, str(script), str(missing)],
                capture_output=True,
                text=True,
            )
        self.assertEqual(result.returncode, 1)
        self.assertIn("not a directory", result.stdout)
        self.assertNotIn("Traceback", result.stderr)


if __name__ == "__main__":
    unittest.main()
