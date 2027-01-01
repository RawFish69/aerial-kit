#!/usr/bin/env python3
"""Does the Feather F405's pin map page agree with its board header and its header pads?

`docs/34-feather-pinmap.md` is the page a person wires the fixed wing from:
which Feather pad takes the ESC, the servos, the receiver, the IMU. It is a
claim about two other things, and this checks it against both:

  1. **The board header** (`src/boards/FEATHER_F405/board.h`) is the single
     source of truth for every pin the firmware drives. Every pin macro the
     header defines - read with `tools/board_resources.py`'s parser, which
     stops on anything it cannot reduce rather than skipping it - must appear
     in the page's table on the same MCU pin, and every macro the page names
     must exist in the header on that pin. A pin moved in the header and not on
     the page, or the other way round, fails here.

  2. **The pads Adafruit brought out.** `tools/board_resources.py` says in as
     many words that it does not check "whether the pin reaches the pad". This
     does, for this one board: every pin the header assigns must be one of the
     Feather's header pads or one of the few on-board connections the firmware
     uses (the USB connector, the battery divider). The pad list below is
     transcribed from the board's own variant file in ST's Arduino core,

        stm32duino/Arduino_Core_STM32,
        variants/STM32F4xx/F405RGT_F415RGT/variant_FEATHER_F405.h
        sha1 bf039d9b5fda50e8e7e105a16803cebde6d4baea

     and the page's pad column must match it, so a page that invents a pad
     fails too.

And it checks the page against itself: no two rows that are in use (or
reserved) share an MCU pin unless both are lines of the same I2C bus, and no
row the page calls spare is a pin the header assigns.

The table is the block between `<!-- pinmap:begin -->` and
`<!-- pinmap:end -->`; each row is

    | pad | MCU pin | function | `MACRO` or - | peripheral | status |

with status one of `used`, `reserved`, `spare`, `on-board`.

    python3 tools/feather_pinmap_check.py             # the tree
    python3 tools/feather_pinmap_check.py --self-test # and that it can fail

Exit code: 0 when the page, the header and the pads agree; 1 otherwise.
"""

import os
import pathlib
import re
import shutil
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import board_resources  # noqa: E402

BOARD = "src/boards/FEATHER_F405/board.h"
PAGE = "docs/34-feather-pinmap.md"

# The Feather's header pads, label -> MCU pin, from the variant file above.
HEADER_PADS = {
    "D0": "PB11", "D1": "PB10", "D5": "PC7", "D6": "PC6",
    "D9": "PB8", "D10": "PB9", "D11": "PC3", "D12": "PC2", "D13": "PC1",
    "SDA": "PB7", "SCL": "PB6",
    "A0": "PA4", "A1": "PA5", "A2": "PA6", "A3": "PA7", "A4": "PC4",
    "A5": "PC5",
    "SCK": "PB13", "MISO": "PB14", "MOSI": "PB15",
}

# On-board connections the firmware drives that are not header pads: the USB
# connector's data lines and the battery divider (`VDIV`, the variant's A6).
ON_BOARD = {"USB D-": "PA11", "USB D+": "PA12", "VDIV": "PA3"}

STATUSES = ("used", "reserved", "spare", "on-board")


def mcu_name(key):
    """('GPIOB_BASE', 6) -> 'PB6'."""
    port, pin = key
    m = re.fullmatch(r"GPIO([A-K])_BASE", port)
    if not m:
        raise ValueError("not an STM32 port: %r" % (port,))
    return "P%s%d" % (m.group(1), pin)


def header_pins(root):
    """Every pin macro the board header defines, fitted or not, -> MCU pin."""
    path = str(root / BOARD)
    pins = {}
    for _, overrides in board_resources.configurations(path):
        macros = board_resources.parse(path, overrides)
        for p in board_resources.resources(macros, path):
            pins[p.macro] = mcu_name(p.key)
    return pins


def spare_pins(root):
    """Physical unassigned GPIO pad labels from the board header, not literals."""
    path = str(root / BOARD)
    macros = board_resources.parse(path, {})
    return {name.removeprefix("AK_FEATHER_PAD_"):
            mcu_name(board_resources.pin_key(value, name))
            for name, value in macros.items() if name.startswith("AK_FEATHER_PAD_")}


def page_rows(root):
    text = (root / PAGE).read_text()
    m = re.search(r"<!-- pinmap:begin -->(.*?)<!-- pinmap:end -->", text, re.S)
    if not m:
        return None, ["%s has no pinmap:begin/pinmap:end block" % PAGE]
    rows, problems = [], []
    for line in m.group(1).splitlines():
        line = line.strip()
        if not line.startswith("|") or re.fullmatch(r"\|[\s\-|:]+\|", line):
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        if cells[0].lower() == "pad":
            continue
        if len(cells) != 6:
            problems.append("a row with %d cells, not 6: %s" % (len(cells), line))
            continue
        pad, mcu, function, macro, periph, status = cells
        macro = macro.strip("`")
        rows.append({"pad": pad, "mcu": mcu, "function": function,
                     "macro": None if macro in ("-", "") else macro,
                     "periph": periph, "status": status, "line": line})
    return rows, problems


def is_i2c(row):
    return re.search(r"\bI2C\d\b", row["periph"]) is not None


def check(root):
    problems = []
    try:
        pins = header_pins(root)
    except (board_resources.Refused, ValueError) as err:
        return ["the board header could not be read: %s" % err]
    rows, problems = page_rows(root)
    if rows is None:
        return problems

    known_pads = dict(HEADER_PADS)
    known_pads.update(ON_BOARD)

    for row in rows:
        where = "%s row %r" % (PAGE, row["line"])
        if row["status"] not in STATUSES:
            problems.append("%s: status %r is not one of %s"
                            % (where, row["status"], ", ".join(STATUSES)))
        want = known_pads.get(row["pad"])
        if want is None:
            problems.append("%s: %r is not a Feather header pad or a known "
                            "on-board connection" % (where, row["pad"]))
        elif want != row["mcu"]:
            problems.append("%s: pad %s is %s on the board (variant file), "
                            "not %s" % (where, row["pad"], want, row["mcu"]))
        if row["macro"] is not None:
            if row["macro"] not in pins:
                problems.append("%s: %s is not a pin macro in %s"
                                % (where, row["macro"], BOARD))
            elif pins[row["macro"]] != row["mcu"]:
                problems.append("%s: %s is %s in %s, not %s"
                                % (where, row["macro"], pins[row["macro"]],
                                   BOARD, row["mcu"]))
        if row["status"] == "spare" and row["macro"] is not None:
            problems.append("%s: a spare pad cannot name a macro" % where)

    on_page = {row["macro"] for row in rows if row["macro"]}
    for macro, mcu in sorted(pins.items()):
        if macro not in on_page:
            problems.append("%s assigns %s to %s and the page does not say so"
                            % (BOARD, mcu, macro))
        if mcu not in known_pads.values():
            problems.append("%s assigns %s to %s, which does not reach a "
                            "Feather pad" % (BOARD, mcu, macro))

    # A header may also name its unassigned pads (AK_FEATHER_PAD_*). When it
    # does, the page's spare rows must be exactly those.
    physical_spares = spare_pins(root)
    page_spares = {row["pad"]: row["mcu"] for row in rows if row["status"] == "spare"}
    if physical_spares and physical_spares != page_spares:
        problems.append("physical spare definitions in board.h disagree with the page: "
                        + repr(physical_spares) + " versus " + repr(page_spares))
    assigned = set(pins.values())
    for row in rows:
        if row["status"] == "spare" and row["mcu"] in assigned:
            problems.append("%s row %r calls %s spare and %s assigns it"
                            % (PAGE, row["line"], row["mcu"], BOARD))

    by_pin = {}
    for row in rows:
        if row["status"] in ("used", "reserved", "on-board"):
            by_pin.setdefault(row["mcu"], []).append(row)
    for mcu, group in sorted(by_pin.items()):
        if len(group) < 2:
            continue
        buses = {re.search(r"\bI2C\d\b", r["periph"]).group(0)
                 if is_i2c(r) else None for r in group}
        if None in buses or len(buses) != 1:
            problems.append("%s: %s is claimed by %s" % (
                PAGE, mcu, " and ".join(r["function"] for r in group)))
    return problems


def self_test():
    """Four edits, each of which must fail; the tree itself must pass."""
    failures = []
    if check(ROOT):
        failures.append("the tree itself does not pass")

    def mutated(edit_header=None, edit_page=None):
        tmp = pathlib.Path(tempfile.mkdtemp())
        try:
            for rel in (BOARD, PAGE):
                (tmp / rel).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy(ROOT / rel, tmp / rel)
            if edit_header:
                p = tmp / BOARD
                p.write_text(edit_header(p.read_text()))
            if edit_page:
                p = tmp / PAGE
                p.write_text(edit_page(p.read_text()))
            return check(tmp)
        finally:
            shutil.rmtree(tmp)

    # 1. The first ESC moved in the header to PB0 - TIM3 CH3, a real timer
    #    channel and the WeAct board's motor 3, and not on this header.
    got = mutated(edit_header=lambda t: t.replace(
        "#define AK_BOARD_MOTOR1_PIN AK_PIN(GPIOA_BASE, 6)",
        "#define AK_BOARD_MOTOR1_PIN AK_PIN(GPIOB_BASE, 0)"))
    if not any("does not reach a Feather pad" in g for g in got):
        failures.append("a motor moved to a pad the header lacks was not caught")

    # 2. The page's servo row deleted.
    got = mutated(edit_page=lambda t: re.sub(
        r"\n\|[^\n]*`AK_BOARD_SERVO1_PIN`[^\n]*", "", t))
    if not any("AK_BOARD_SERVO1_PIN" in g and "does not say so" in g
               for g in got):
        failures.append("a pin missing from the page was not caught")

    # 3. A spare row claiming the receiver's input pad.
    got = mutated(edit_page=lambda t: t.replace(
        "<!-- pinmap:end -->",
        "| D0 | PB11 | spare | - | - | spare |\n<!-- pinmap:end -->"))
    if not any("calls PB11 spare" in g for g in got):
        failures.append("a used pad listed as spare was not caught")

    # 4. A pad label the board does not have.
    got = mutated(edit_page=lambda t: t.replace(
        "<!-- pinmap:end -->",
        "| D7 | PC8 | spare | - | - | spare |\n<!-- pinmap:end -->"))
    if not any("not a Feather header pad" in g for g in got):
        failures.append("an invented pad was not caught")

    for f in failures:
        print("feather-pinmap self-test: FAILED - %s" % f)
    if not failures:
        print("feather-pinmap self-test: 4 edits, 4 caught, and the tree passes")
    return 1 if failures else 0


def main(argv):
    if "--self-test" in argv:
        return self_test()
    problems = check(ROOT)
    for p in problems:
        print("feather-pinmap: %s" % p)
    if problems:
        print("feather-pinmap: FAILED (%d problem(s))" % len(problems))
        return 1
    pins = header_pins(ROOT)
    rows, _ = page_rows(ROOT)
    print("feather-pinmap: %d pins in %s, %d rows on the page, every pin on a "
          "Feather pad and every row agreeing with the header"
          % (len(pins), BOARD, len(rows)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
