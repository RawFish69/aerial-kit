#!/usr/bin/env python3
"""Does a page still state the I2C address the board header defines?

`tools/docs_check.py` asks this question about the console's *command table*,
because a page describing a feature as missing after it landed is worse than no
page. This asks it about the one other thing in these documents that is a claim
about another file and a number a person reads: **the address a part answers
at.**

It exists because a board header's address can change and leave pages still
describing the old one as current. Each such sentence was true when written,
so reading the page does not show it.

The addresses are derived, never restated here: every `#define
AK_BOARD_*ADDRESS` in `src/boards/*/board.h` is the set of values that are true,
and a document claiming any other two-digit hex address in the same breath as
the word "address" fails, naming file, line and the sentence. The proximity is
deliberately short (forty characters, stopping at a full stop) because these
pages are full of register numbers - `0x0F` for a who-am-i, `0x00` for a
distance - and a check that flagged those would be turned off within a week.

And it is two-directional, which is the half that keeps it alive: a page that
*stops* making the claim fails too. Deleting the sentence is the easy way to
make a sweeper green, and it is the failure `docs_check.py` was written after —
"a check that read the table and nothing else reported 17 of 17 ok". So each of
the pages that must state an address must still state one.

**What this check does not catch.** The pattern needs the word "address" before
the number. Matching "at 0xNN" instead was tried and flags mostly register
numbers.

"""

import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

# "address", then up to forty characters that are not a full stop, then the
# number. The direction matters: these pages say "address 0x6B", "at its own
# address (`0x52`" and "`AK_BOARD_BARO_ADDRESS` is 0x77" - never "0x6B, which
# is the address". A number *before* the word is in a sentence that is about
# something else more often than not, and a check that guessed would be wrong
# in the direction that matters, which is silence.
#
# The narrowness is deliberate and its cost is measured in the module docstring
# above: "at 0x6A" is not matched. A page that states a placement must state it
# as an address, which is what `MUST_STATE` below holds the three pages to.
CLAIM = re.compile(r"address[^.\n]{0,40}?0x([0-9A-Fa-f]{2})\b", re.IGNORECASE)

# The pages that must go on stating an address: the one that prints the bus and
# both parts on it, and the page about that bus.
MUST_STATE = ("docs/02-hardware.md", "docs/20-i2c.md")

# A page has to be able to say what a value *used to be*, or it cannot record
# how it went wrong - and the record of how it went wrong is the whole reason
# the corrected sentence is worth reading. The markers are looked for
# in the same forty characters that precede the number, so "the address was
# 0x6A until the board changed" is a history and "the firmware probes address 0x6A" is
# a claim; the second has no past tense anywhere before the digits.
PAST_MARKERS = ("until", "used to", "no longer", "was", "said", "before",
                "earlier", "ago")


def quoting_the_past(window):
    lowered = window.lower()
    return any(marker in lowered for marker in PAST_MARKERS)


def header_addresses(root):
    """Every AK_BOARD_*ADDRESS a board header defines, and where each came from."""
    found = {}
    for header in sorted(root.glob("src/boards/*/board.h")):
        text = header.read_text(errors="replace")
        for match in re.finditer(
                r"#define\s+(AK_BOARD_\w*ADDRESS)\s+(0x[0-9A-Fa-f]{2})u?",
                text):
            name = match.group(1)
            value = int(match.group(2), 16)
            line = text.count("\n", 0, match.start()) + 1
            # The directory too: eight boards each have a `board.h`, and a
            # failure naming `board.h:198` names nothing a person can open.
            found.setdefault(value, []).append(
                f"{header.parent.name}/board.h:{line} {name}")
    return found


def board_headers(root):
    """Every board header, whether or not it defines an address.

    Returned separately because a board with an IMU on SPI defines no I2C
    address at all, and that is not a failure - but a tree that has stopped
    defining *any* is, and the sweep below cannot tell the two apart.
    """
    return sorted(root.glob("src/boards/*/board.h"))


def claims(root):
    """Every (path, line number, sentence, before, value) that states an address."""
    out = []
    for page in sorted(root.glob("docs/*.md")):
        text = page.read_text(errors="replace")
        for match in CLAIM.finditer(text):
            line = text.count("\n", 0, match.start()) + 1
            # A window, not the line. One of these claims is in a markdown
            # table row four hundred characters long, and printing the whole
            # row buries the four words that are the evidence.
            line_start = text.rfind("\n", 0, match.start()) + 1
            line_end = text.find("\n", match.start())
            if line_end == -1:
                line_end = len(text)
            start = max(match.start() - 40, line_start)
            end = min(match.end() + 60, line_end)
            # What the past-quoting exemption reads: the forty characters
            # before the word "address" and the words up to the number, and
            # nothing after it. Both ends of that are load-bearing. The first
            # version tested the markers against the whole printed window,
            # which runs sixty characters *past* the number - so
            # "probes address 0x6A, but ... the reply was" was excused by a
            # `was` that had nothing to do with the address, and the check
            # passed on the very line it was written for. The second version
            # stopped at the word, and so missed "address was 0x6A", which is
            # how the sentence that records the history is actually written.
            before = " ".join(text[start:match.end()].split())
            sentence = " ".join(text[start:end].split())
            out.append((page.relative_to(root), line, sentence, before,
                        int(match.group(1), 16)))
    return out


def check(root):
    failures = []

    defined = header_addresses(root)
    if not board_headers(root):
        failures.append(
            "src/boards/*/board.h matched no file: this check derives every "
            "address it allows from those headers, and a sweep that allows "
            "nothing because it found nothing is a sweep that passes on a "
            "tree it never read.")
    if not defined:
        failures.append(
            "no board header defines an AK_BOARD_*ADDRESS, so every claim "
            "below would be unchecked rather than correct.")

    stated = claims(root)

    for path, line, sentence, before, value in stated:
        if value in defined:
            continue
        if quoting_the_past(before):
            continue
        failures.append(
            f"{path}:{line}: states address 0x{value:02X} and no board header "
            f"defines it. The headers define "
            f"{', '.join(f'0x{v:02X} ({defined[v][0]})' for v in sorted(defined))}"
            f"\n    {sentence}")

    for name in MUST_STATE:
        if not any(str(path) == name for path, _, _, _, _ in stated):
            failures.append(
                f"{name} states no I2C address at all. The sweep above passes "
                "just as well on a page that deleted the sentence, so the "
                "pages that have to make the claim are named here rather than "
                "left to the sweep to notice.")

    return failures, defined, stated


def self_test(root):
    """The check against a page it should fail.

    Two lies and one omission, because those are the three ways this can be
    wrong: an address no header defines, an address that is right for a
    different part, and a page that stopped saying anything. The first is a
    stale page; the second is what a fix looks like when
    it is written from a remembered number rather than a derived one.
    """
    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        fake = pathlib.Path(tmp)
        (fake / "src/boards").mkdir(parents=True)
        (fake / "docs").mkdir()
        (fake / "src/boards/BOARD/board.h").parent.mkdir()
        (fake / "src/boards/BOARD/board.h").write_text(
            "#define AK_BOARD_IMU_ADDRESS  0x6Bu\n"
            "#define AK_BOARD_BARO_ADDRESS 0x77u\n")
        (fake / "docs/a.md").write_text("the part answers at address 0x6A\n")
        for name in MUST_STATE:
            (fake / "docs" / pathlib.Path(name).name).write_text(
                "address 0x77\n")

        failures, _, _ = check(fake)
        wrong = [f for f in failures if "0x6A" in f]
        if not wrong:
            print("board-address: self-test FAILED - a page stating 0x6A "
                  "against a header defining 0x6B was not caught")
            return 1

        (fake / "docs/a.md").write_text("the part answers at address 0x6B\n")
        failures, _, _ = check(fake)
        if failures:
            print("board-address: self-test FAILED - a correct page failed:")
            for f in failures:
                print("   ", f)
            return 1

        # And a page that records the history instead of claiming the value.
        # The exemption is not a courtesy: without it the one sentence that
        # explains why the address moved is the sentence that fails the build,
        # and the next person deletes the explanation.
        (fake / "docs/a.md").write_text(
            "the address was 0x6A until the board changed and is 0x6B now\n")
        failures, _, _ = check(fake)
        if failures:
            print("board-address: self-test FAILED - a page recording what the "
                  "address used to be was flagged:")
            for f in failures:
                print("   ", f)
            return 1

        # But the exemption must not swallow the claim itself. Same numbers,
        # no past tense before them.
        (fake / "docs/a.md").write_text(
            "the part sits on the bus; the firmware probes address 0x6A\n")
        failures, _, _ = check(fake)
        if not any("0x6A" in f for f in failures):
            print("board-address: self-test FAILED - a past-quoting mention "
                  "elsewhere on the line excused a live claim")
            return 1

        (fake / "docs/a.md").write_text("the part answers at address 0x6B\n")

        # And the omission: the sentence goes, and the check has to notice.
        (fake / "docs" / pathlib.Path(MUST_STATE[0]).name).write_text(
            "the bus is two wires\n")
        failures, _, _ = check(fake)
        if not any("states no I2C address" in f for f in failures):
            print("board-address: self-test FAILED - a page that stopped "
                  "stating an address was not caught")
            return 1

        # And the same for the page whose only claim is a part placement: it is
        # the one the word "address" pattern does not reach by itself, so the
        # named-page half is the only thing standing between it and silence.
        (fake / "docs" / pathlib.Path(MUST_STATE[-1]).name).write_text(
            "| IMU | BMI270 on SPI2 | LSM6DSO on I2C1, at 0x6B |\n")
        failures, _, _ = check(fake)
        if not any(MUST_STATE[-1] in f and "states no I2C address" in f
                   for f in failures):
            print("board-address: self-test FAILED - the placement page was "
                  "allowed to stop stating an address")
            return 1

    print("board-address: self-test ok - 0x6A against a 0x6B header is "
          "caught, the corrected page passes, a page that drops the claim is "
          "caught, and the placement page's claim is required too")
    return 0


def main(argv):
    root = ROOT
    if "--self-test" in argv:
        return self_test(root)
    if "--root" in argv:
        root = pathlib.Path(argv[argv.index("--root") + 1])

    failures, defined, stated = check(root)
    if failures:
        print("board-address: a page states an address the firmware does not.")
        print("")
        for failure in failures:
            print(f"  {failure}")
        print("")
        print("  The addresses are derived from src/boards/*/board.h. Either "
              "the page is")
        print("  stale, or the header moved and the part is not where the "
              "page says.")
        return 1

    where = ", ".join(f"0x{v:02X}" for v in sorted(defined))
    print(f"board-address: {len(stated)} claim(s) across "
          f"{len({p for p, _, _, _, _ in stated})} page(s) agree with the board "
          f"headers ({where}), across {len(board_headers(root))} board(s), and "
          f"every page that has to state one still does")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
