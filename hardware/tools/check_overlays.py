#!/usr/bin/env python3
"""Check the hardware overlays (standard library only, read-only).

    python3 hardware/tools/check_overlays.py            # every overlay
    python3 hardware/tools/check_overlays.py DIR ...    # chosen overlays

For each ``hardware/overlays/<board>/<revision>/``: required files exist,
``SHA256SUMS`` matches, CSVs parse and pin maps assign nothing twice. Where an
overlay holds an EAGLE schematic/board pair and ``data/`` exports, the nets and
components in the XML are compared with the CSVs. Exit status 1 on any finding.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import sys
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

OVERLAYS = Path(__file__).resolve().parents[1] / "overlays"

#: Extra files an overlay is known to ship, keyed by "<board>/<revision>".
EXTRA_REQUIRED = {
    "elrs-usb-tx/rev-a3": (
        "eagle/ELRS_USB_TX.sch", "eagle/ELRS_USB_TX.brd",
        "data/components.csv", "data/esp32-pin-map.csv",
        "data/pcb-nets.csv", "data/schematic-nets.csv",
    ),
}

#: Pin-map columns whose values may appear only once. ``module_pad`` cells hold
#: space-separated pad lists.
UNIQUE_PIN_COLUMNS = ("pin", "port", "signal", "module_signal", "module_pad")

#: Files that must be covered by SHA256SUMS, not only matched when listed.
SUMMED_SUFFIXES = {".csv", ".sch", ".brd", ".py"}


def check_required(root: Path, key: str) -> list[str]:
    errors = [f"missing required file {name}"
              for name in ("README.md", "SHA256SUMS", *EXTRA_REQUIRED.get(key, ()))
              if not (root / name).is_file()]
    if not list(root.rglob("*pin-map*.csv")):
        errors.append("missing a pin map (*pin-map*.csv)")
    if not ((root / "bom.csv").is_file() or (root / "data/components.csv").is_file()):
        errors.append("missing a parts list (bom.csv or data/components.csv)")
    if (root / "eagle").is_dir():
        for suffix in (".sch", ".brd"):
            if not list((root / "eagle").glob(f"*{suffix}")):
                errors.append(f"eagle/ has no {suffix} file")
    return errors


def check_sums(root: Path) -> list[str]:
    path = root / "SHA256SUMS"
    if not path.is_file():
        return []                                   # reported by check_required
    errors, listed = [], set()
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        parts = line.split(maxsplit=1)
        if len(parts) != 2 or len(parts[0]) != 64:
            errors.append(f"SHA256SUMS line {number} is not '<sha256>  <file>'")
            continue
        digest, name = parts[0].lower(), parts[1].lstrip("*")
        target = (root / name).resolve()
        if not target.is_relative_to(root.resolve()):
            errors.append(f"SHA256SUMS lists a file outside the overlay: {name}")
            continue
        listed.add(target)
        if not target.is_file():
            errors.append(f"SHA256SUMS lists a missing file: {name}")
        elif hashlib.sha256(target.read_bytes()).hexdigest() != digest:
            errors.append(f"checksum mismatch: {name}")
    for file in sorted(root.rglob("*")):
        if (file.is_file() and file.suffix in SUMMED_SUFFIXES
                and file.resolve() not in listed):
            errors.append(f"not listed in SHA256SUMS: {file.relative_to(root)}")
    return errors


def read_csv(path: Path) -> tuple[list[dict[str, str]], list[str]]:
    """Return (rows, problems); rows of the wrong width are left out."""
    try:
        with open(path, encoding="utf-8-sig", newline="") as handle:
            table = list(csv.reader(handle, strict=True))
    except (csv.Error, UnicodeDecodeError) as exc:
        return [], [f"cannot parse: {exc}"]
    if len(table) < 2:
        return [], ["has no data rows"]
    header, problems, rows = table[0], [], []
    if len(set(header)) != len(header) or not all(header):
        problems.append("header has empty or repeated column names")
    for number, values in enumerate(table[1:], 2):
        if len(values) != len(header):
            problems.append(f"row {number} has {len(values)} fields, "
                            f"header has {len(header)}")
        else:
            rows.append(dict(zip(header, values)))
    return rows, problems


def check_pin_map(rows: list[dict[str, str]]) -> list[str]:
    if not rows:
        return []
    if not {"pin", "module_pad"} & set(rows[0]):
        return ["pin map has neither a 'pin' nor a 'module_pad' column"]
    errors = []
    for column in UNIQUE_PIN_COLUMNS:
        if column not in rows[0]:
            continue
        values: list[str] = []
        for row in rows:
            cell = row[column].strip()
            values += cell.split() if column == "module_pad" else [cell]
        for value, count in Counter(v for v in values if v).items():
            if count > 1:
                errors.append(f"{column} {value!r} is assigned {count} times")
    return errors


def check_csvs(root: Path) -> list[str]:
    errors = []
    for path in sorted(root.rglob("*.csv")):
        rows, problems = read_csv(path)
        if "pin-map" in path.name:
            problems += check_pin_map(rows)
        errors += [f"{path.relative_to(root)}: {p}" for p in problems]
    return errors


# --- EAGLE -------------------------------------------------------------------

def load_schematic(path: Path):
    """Parts, their pin-to-pad maps and every (net, sheet, ref, gate, pin)."""
    tree = ET.parse(path).getroot()
    devices = {}
    for library in tree.iter("library"):
        for deviceset in library.iter("deviceset"):
            for device in deviceset.iter("device"):
                key = (library.get("name"), library.get("urn"),
                       deviceset.get("name"), device.get("name", ""))
                pads = {(c.get("gate"), c.get("pin")): c.get("pad").split()
                        for c in device.iter("connect")}
                devices[key] = (device.get("package"), pads)
    parts = {}
    for part in tree.iter("part"):
        key = (part.get("library"), part.get("library_urn"),
               part.get("deviceset"), part.get("device", ""))
        package, pads = devices.get(key, (None, {}))
        parts[part.get("name")] = dict(
            value=part.get("value"), deviceset=part.get("deviceset"),
            device=part.get("device", ""), package=package, pads=pads)
    pins = set()
    for number, sheet in enumerate(tree.iter("sheet"), 1):
        for net in sheet.iter("net"):
            for ref in net.iter("pinref"):
                pins.add((net.get("name"), str(number), ref.get("part"),
                          ref.get("gate"), ref.get("pin")))
    return parts, pins


def load_board(path: Path):
    """Elements and every (signal, ref, pad)."""
    tree = ET.parse(path).getroot()
    elements = {e.get("name"): e.attrib for e in tree.iter("element")}
    pads = {(s.get("name"), c.get("element"), c.get("pad"))
            for s in tree.iter("signal") for c in s.findall("contactref")}
    return elements, pads


def diff(label: str, csv_items: list, xml_items: set) -> list[str]:
    errors = [f"{label}: listed {count} times: {' '.join(item)}"
              for item, count in sorted(Counter(csv_items).items()) if count > 1]
    for name, items in (("in the CSV but not in the XML", set(csv_items) - xml_items),
                        ("in the XML but not in the CSV", xml_items - set(csv_items))):
        errors += [f"{label}: {name}: {' '.join(i)}" for i in sorted(items)]
    return errors


def check_components(rows, parts, elements) -> list[str]:
    errors = diff("components.csv refs", [(r["ref"],) for r in rows],
                  {(name,) for name in elements})
    for row in rows:
        ref = row["ref"]
        element, part = elements.get(ref), parts.get(ref)
        if element is None:
            continue
        if part is None:
            errors.append(f"{ref}: on the board but not in the schematic")
            continue
        rotation = element.get("rot", "R0")
        expected = {
            # EAGLE omits a part's value when it is the device name.
            "schematic_value": part["value"] or part["deviceset"] + part["device"],
            "pcb_value": element.get("value", ""),
            "device_set": part["deviceset"], "device": part["device"],
            "footprint": element.get("package"),
            "rotation": rotation,
            "side": "bottom" if "M" in rotation else "top",
        }
        for column, value in expected.items():
            if row[column] != value:
                errors.append(f"components.csv {ref} {column}: "
                              f"CSV {row[column]!r}, XML {value!r}")
        for column, attr in (("x_mm", "x"), ("y_mm", "y")):
            try:
                same = abs(float(row[column]) - float(element.get(attr))) < 1e-3
            except ValueError:
                same = False
            if not same:
                errors.append(f"components.csv {ref} {column}: "
                              f"CSV {row[column]!r}, XML {element.get(attr)!r}")
        if part["package"] != element.get("package"):
            errors.append(f"{ref}: schematic package {part['package']!r}, "
                          f"board package {element.get('package')!r}")
    for ref, part in parts.items():
        if part["package"] and ref not in elements:
            errors.append(f"{ref}: in the schematic but not on the board")
    return errors


def check_pad_connectivity(parts, pins, pads) -> list[str]:
    """Schematic pins, mapped to pads, must equal the board's contacts."""
    mapped = {(net, ref, pad)
              for net, _, ref, gate, pin in pins
              for pad in parts.get(ref, {}).get("pads", {}).get((gate, pin), ())}
    return ([f"on the schematic but not the board: {' '.join(i)}"
             for i in sorted(mapped - pads)]
            + [f"on the board but not the schematic: {' '.join(i)}"
               for i in sorted(pads - mapped)])


def check_module_pin_map(rows, parts, pins, pads) -> list[str]:
    modules = [ref for ref, p in parts.items() if "ESP32" in p["deviceset"].upper()]
    if len(modules) != 1:
        return [f"expected one ESP32 module in the schematic, found {modules}"]
    module = modules[0]
    errors = diff("esp32-pin-map.csv nets", [(r["net"],) for r in rows],
                  {(net,) for net, ref, _ in pads if ref == module})
    for row in rows:
        net = row["net"]
        xml_pads = {pad for n, ref, pad in pads if n == net and ref == module}
        csv_pads = set(row["module_pad"].split())
        if xml_pads and csv_pads != xml_pads:
            errors.append(f"esp32-pin-map.csv {net} module_pad: CSV "
                          f"{sorted(csv_pads)}, board {sorted(xml_pads)}")
        others = {f"{ref}:{pin}" for n, _, ref, _, pin in pins
                  if n == net and ref != module and parts.get(ref, {}).get("package")}
        listed = set(row["other_schematic_endpoints"].split())
        if xml_pads and listed != others:
            errors.append(f"esp32-pin-map.csv {net} endpoints: only in CSV "
                          f"{sorted(listed - others)}, only in schematic "
                          f"{sorted(others - listed)}")
    return errors


def check_eagle(root: Path) -> list[str]:
    schematics = sorted(root.glob("eagle/*.sch"))
    if not schematics:
        return []
    errors: list[str] = []
    for sch in schematics:
        brd = sch.with_suffix(".brd")
        if not brd.is_file():
            errors.append(f"{sch.name} has no matching .brd")
            continue
        try:
            parts, pins = load_schematic(sch)
            elements, pads = load_board(brd)
        except ET.ParseError as exc:
            errors.append(f"cannot parse EAGLE XML for {sch.stem}: {exc}")
            continue
        errors += check_pad_connectivity(parts, pins, pads)

        def table(name: str, columns: set[str]):
            path = root / "data" / name
            if not path.is_file():
                return None
            rows = read_csv(path)[0]
            if rows and columns <= set(rows[0]):
                return rows
            errors.append(f"data/{name}: lacks columns {sorted(columns)}")
            return None

        rows = table("components.csv", {
            "ref", "schematic_value", "pcb_value", "device_set", "device",
            "footprint", "x_mm", "y_mm", "rotation", "side"})
        if rows is not None:
            errors += check_components(rows, parts, elements)
        rows = table("pcb-nets.csv", {"net", "ref", "pad"})
        if rows is not None:
            errors += diff("pcb-nets.csv",
                           [(r["net"], r["ref"], r["pad"]) for r in rows], pads)
        rows = table("schematic-nets.csv", {"net", "sheet", "ref", "gate", "pin"})
        if rows is not None:
            errors += diff("schematic-nets.csv",
                           [(r["net"], r["sheet"], r["ref"], r["gate"], r["pin"])
                            for r in rows], pins)
        rows = table("esp32-pin-map.csv", {
            "net", "module_pad", "other_schematic_endpoints"})
        if rows is not None:
            errors += check_module_pin_map(rows, parts, pins, pads)
    return errors


def check_overlay(root: Path, key: str | None = None) -> list[str]:
    root = Path(root)
    key = key or f"{root.resolve().parent.name}/{root.resolve().name}"
    return (check_required(root, key) + check_sums(root)
            + check_csvs(root) + check_eagle(root))


def find_overlays(base: Path = OVERLAYS) -> list[Path]:
    return sorted(p for p in base.glob("*/*") if p.is_dir())


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Check hardware overlays (standard library only, read-only)."
    )
    parser.add_argument(
        "overlays",
        nargs="*",
        type=Path,
        help="overlay directories to check (default: every overlay under hardware/overlays)",
    )
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    overlays = args.overlays or find_overlays()
    if not overlays:
        print("no overlays found")
        return 1
    failed = False
    for root in overlays:
        errors = check_overlay(root) if root.is_dir() else ["not a directory"]
        name = f"{root.resolve().parent.name}/{root.resolve().name}"
        print(f"{name}: {'OK' if not errors else f'{len(errors)} finding(s)'}")
        for error in errors:
            print(f"  - {error}")
        failed |= bool(errors)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
