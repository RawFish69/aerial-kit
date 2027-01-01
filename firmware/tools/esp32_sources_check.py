#!/usr/bin/env python3
"""The ESP32 port's source list, held to the linker's own answer.

    make esp32-sources-check            # reads build-host
    make esp32-sources-check HOST_OUT=build-cov

`ports/esp32/main/CMakeLists.txt` lists the firmware's sources one path at a
time rather than globbing them, for a reason its own header gives: CMake
evaluates a glob when it configures, so a file that appears in a globbed
directory is not in the build until something forces a re-configure. An explicit
list is the right answer to that, and it is also a hand-maintained claim about
what the firmware is made of - the one kind of claim this repository checks
rather than remembers.

It has already been wrong. `ak_console_link.c` was absent from the list while
`main.c` called `ak_console_link_feed()`, and six more core files - the DShot
GCR/EDT/capture trio and the filter chain - were absent with them. Nothing about
that is visible from reading the list; it is visible when someone with the IDF
links the port, and the IDF is not installed on this machine. So the question
"is every core file this port needs on the list?" is answered here from the
*objects* instead: `nm` over `build-host/src/core/**/*.o`, the port's own
`main.c` as the root, and the transitive closure of undefined symbols. A core
file the closure reaches and the list does not name is a file the port would
fail to link, and it is reported with the symbol that reached it.

**One-directional, deliberately.** This says "missing"; it never says
"unnecessary". A file on the list that nothing reaches costs a compile and
nothing else, and calling it out would make the check argue with working
configurations. What it does report, as a note and not a failure, is the core
files that are neither listed nor reached - because that set is the answer to
"what is the flight core carrying that this port does not?", which is a
question someone will ask and should not have to re-derive.

**Two things this cannot see, and they are named rather than left implied.**

  * A core file referenced only from the port's *own* sources -
    `src/arch/esp32/*.c`, or a board file. Those do not compile on this host
    (the IDF headers are absent) so there is no object to read the reference
    out of. The gap is real: `ak_ring.c` is on the list and no object under
    `src/core` reaches it; it is reached from the ARM UART layers, and the
    ESP32's own would be read from an object this machine cannot make.
  * A core file with no host object at all. `src/core/mem.c` is one today.
    A file that cannot be compiled here cannot be measured here, and the check
    says so instead of counting it as reached.

The build directory is an argument because the two aggregate targets build
into directories of their own: `make test` is what reaches this check from
`coverage` and `sanitize`, and it is handed `$(HOST_OUT)` so that it reads the
objects the run in front of it has just made. A check that silently read a
stale `build-host` while the tree compiled elsewhere would be answering a
question about a tree nobody is looking at.

The allow-list is one entry. `src/core/time.c` is the port's own documented
exclusion - it busy-waits, which starves FreeRTOS - and `src/arch/esp32/time.c`
supplies the same symbols. Anything else that turns up missing is a real
omission, and the fix is to add it to the list rather than to this file.
"""

import collections
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
CMAKE = ROOT / "ports" / "esp32" / "main" / "CMakeLists.txt"
# Where the objects are by default. `make coverage` and `make sanitize` build
# into directories of their own and pass theirs, because the answer this check
# gives has to be about the objects the build in front of it just made - a check
# that silently read a stale `build-host` while the tree compiled elsewhere
# would be answering a question about a tree nobody is looking at.
BUILD_DEFAULT = ROOT / "build-host"

# The port's one deliberate exclusion, with the reason `docs/17-esp32-port.md`
# gives: `core/time.c` busy-waits and starves FreeRTOS, so the port supplies its
# own clock and delay in `src/arch/esp32/time.c`. Everything else the closure
# reaches has to be on the list.
EXCLUDED = {
    "src/core/time.c": "the port supplies its own clock and delay",
}


def parse_sources(text):
    """The `AK_SOURCES` entries, as paths relative to the repository root.

    Scoped to the `set(AK_SOURCES ...)` block rather than read out of the whole
    file, because `idf_component_register` names *directories* with the same
    prefix and a regex over the file cannot tell an include path from a source.
    An entry that interpolates a variable - the board file,
    `${AK_ROOT}/src/boards/${AK_BOARD}/board.c` - is kept in the list, so that
    the "does it exist" check skips it, but it is never a seed: what this check
    is about is the portable core, the part that compiles the same everywhere
    and therefore the part whose omission is silent on this machine.
    """
    start = text.find("set(AK_SOURCES")
    if start < 0:
        return []
    end = text.find("\n)", start)
    block = text[start:end if end > 0 else len(text)]
    listed = []
    for entry in re.findall(r'"\$\{AK_ROOT\}/([^"]+)"', block):
        listed.append(entry)
    return listed


def nm(path, args):
    out = subprocess.run(["nm"] + args + [str(path)],
                         capture_output=True, text=True).stdout
    return {line.split()[-1] for line in out.splitlines() if line.strip()}


def load_objects(build_dir):
    """Every core object in a host build, with what it defines and what it wants.

    The source path is the object's path with its extension changed, which is
    the convention every HOST_OUT in this repository keeps: `build-x/src/core/
    ak_nav.o` is `src/core/ak_nav.c`. The *build* directory is what gets
    stripped rather than the object one, so that a build in `build-cov` and a
    build in `build-host` produce the same list of source paths.
    """
    objects = {}
    for obj in sorted((build_dir / "src" / "core").rglob("*.o")):
        rel = str(obj.relative_to(build_dir)).replace(".o", ".c")
        objects[obj] = (rel,
                        nm(obj, ["--defined-only", "-g"]),
                        nm(obj, ["-u"]))
    return objects


def closure(objects, seeds):
    """What the seeds reach, following undefined symbols to their definitions.

    Returns the reached objects and, for each one the walk *pulled in*, the
    (file, symbol) that wanted it. A file is reached because something wanted a
    symbol it defines, and the useful half of the answer is which symbol and who
    wanted it - that is what turns "ak_console_link.c is missing" into a
    sentence someone can act on.
    """
    by_symbol = collections.defaultdict(list)
    for obj, (_, defined, _) in objects.items():
        for symbol in defined:
            by_symbol[symbol].append(obj)

    seen = set()
    wanters = {}
    queue = []
    for obj in seeds:
        if obj in objects and obj not in seen:
            seen.add(obj)
            queue.append(obj)

    while queue:
        obj = queue.pop()
        for symbol in objects[obj][2]:
            for definer in by_symbol.get(symbol, []):
                if definer not in seen:
                    seen.add(definer)
                    queue.append(definer)
                    wanters[definer] = (objects[obj][0], symbol)
    return seen, wanters


def check(cmake_text, objects, build_dir):
    """The list against the closure. Returns (failures, notes, counted)."""
    listed = parse_sources(cmake_text)
    core_listed = [p for p in listed if p.startswith("src/core/")]

    failures = []

    # 1. Every path the list names exists. A rename, a typo or a file that moved
    #    directories leaves CMake failing at generate time on a machine with the
    #    IDF and saying nothing at all on this one.
    for path in listed:
        if "$" in path:
            continue          # the board file, named per board at configure time
        if not (ROOT / path).is_file():
            failures.append("the list names %s, which is not in the tree" % path)

    if not objects:
        return (["there are no objects under %s - run `make host` first, "
                 "because this check reads the linker's answer and there is "
                 "nothing to read"
                 % build_dir.relative_to(ROOT)], [], {})

    root_object = build_dir / "src" / "core" / "main.o"
    if root_object not in objects:
        return (["there is no %s - this check walks from the port's own main.c, "
                 "and the host build is what puts it there"
                 % root_object.relative_to(ROOT)], [], {})

    have = {objects[o][0] for o in objects}
    seeds = [o for o in objects if objects[o][0] in core_listed]
    reached, wanters = closure(objects, seeds)

    # A second walk, from the port's own main.c alone. The list is the right
    # seed for "is anything missing" - every listed file is something the port
    # compiles and therefore something whose references the port will have to
    # satisfy - but it cannot answer "does the core reach this file", because a
    # seed is trivially reached. That distinction is the note below, and it is
    # where the arch-side references this check cannot see would show up.
    from_main = {objects[o][0]
                 for o in closure(objects, [root_object])[0]}

    counted = {
        "listed": len(core_listed),
        "reached": len([p for p in core_listed if p in from_main]),
    }

    # 2. Everything reached is listed. This is the check.
    for obj in sorted(reached, key=lambda o: objects[o][0]):
        rel = objects[obj][0]
        if rel in core_listed or rel in EXCLUDED:
            continue
        source, symbol = wanters.get(obj) or ("?", "?")
        failures.append(
            "%s is reached and is not on the list - %s wants %s, which only "
            "this file defines; the port would fail to link"
            % (rel, source, symbol))

    # 3. The excluded file is still a real omission, so its exclusion has to be
    #    earning its place: if nothing reaches it, the entry above is stale and
    #    saying so is the difference between an allow-list and a blindfold.
    for path, reason in EXCLUDED.items():
        if path in core_listed:
            failures.append(
                "%s is on the list *and* allow-listed (%s) - one of the two is "
                "now wrong" % (path, reason))
        elif path not in {objects[o][0] for o in reached}:
            failures.append(
                "%s is allow-listed (%s) and nothing reaches it any more, so "
                "the entry is stale" % (path, reason))

    # Notes, not failures: the core files this port does not carry, and the
    # files it carries that no core object reaches.
    notes = {
        "not carried": sorted(p for p in have
                              if p.startswith("src/core/")
                              and p not in core_listed
                              and p not in from_main),
        "listed, no core object reaches it from main.c": sorted(
            p for p in core_listed if p in have and p not in from_main),
        "listed, no host object to read": sorted(
            p for p in core_listed if p not in have),
    }
    return failures, notes, counted


def build_dir_of(argv):
    """The host build named on the command line, or `build-host`.

    A positional argument rather than a flag, because there is one of them and
    the Makefile has to be able to pass `$(HOST_OUT)` to it without a quoting
    argument. A relative path is taken from the repository root, which is where
    every HOST_OUT in this repository is expressed from.
    """
    for arg in argv:
        if arg.startswith("-"):
            continue
        path = pathlib.Path(arg)
        return path if path.is_absolute() else ROOT / path
    return BUILD_DEFAULT


def main(argv):
    build_dir = build_dir_of(argv)
    if not CMAKE.is_file():
        print("esp32 sources: no %s" % CMAKE.relative_to(ROOT))
        return 1
    failures, notes, counted = check(CMAKE.read_text(), load_objects(build_dir),
                                     build_dir)
    if not counted:
        for line in failures:
            print("  FAILED   %s" % line)
        return 1

    print("esp32 sources: %d core files listed, %d of them reached from main.c, "
          "%d missing" % (counted["listed"], counted["reached"], len(failures)))
    if failures:
        for line in failures:
            print("  FAILED   %s" % line)
        return 1

    print("  ok       every path the list names is in the tree")
    print("  ok       every core file the port reaches is on the list")
    for heading, paths in notes.items():
        if paths:
            print("  note     %s: %s" % (heading, ", ".join(paths)))
    return 0


def self_test(build_dir):
    """Remove a file the closure reaches, and see the check name it.

    The tree's own list is the fixture, and the fault is planted in the text
    rather than in the file - so the test edits nothing and can run on a
    checkout that is mid-change. Each planted file is one the closure genuinely
    reaches, established here rather than assumed: a file that nothing reached
    would be a fault this check is *not* supposed to find, and a self-test built
    on one would pass while proving nothing.
    """
    text = CMAKE.read_text()
    objects = load_objects(build_dir)
    if not objects:
        print("  FAILED   there are no objects under %s - run `make host` first"
              % (build_dir / "src" / "core").relative_to(ROOT))
        return 1

    listed = [p for p in parse_sources(text) if p.startswith("src/core/")]
    have = {objects[o][0] for o in objects}
    seeds = [o for o in objects if objects[o][0] in listed]
    reached = {objects[o][0] for o in closure(objects, seeds)[0]}

    planted = [p for p in sorted(reached)
               if p in listed and p not in EXCLUDED][:3]
    if not planted:
        print("  FAILED   the closure reaches nothing that the list also "
              "names, so there is nothing to plant a fault in")
        return 1

    failed = 0
    for path in planted:
        line = '\n    "${AK_ROOT}/%s"' % path
        if line not in text:
            print("  FAILED   %s is not the shape this test edits" % path)
            failed = 1
            continue
        failures, _, _ = check(text.replace(line, "", 1), objects, build_dir)
        named = [f for f in failures if f.startswith(path + " ")]
        if len(failures) != 1 or not named:
            print("  FAILED   taking %s off the list produced %d failure(s), "
                  "and %s it" % (path, len(failures),
                                 "named" if named else "did not name"))
            for f in failures:
                print("           %s" % f)
            failed = 1
        else:
            print("  ok       it fails, and names %s" % path)
            print("           %s" % named[0])

    # And the other half: a list the closure agrees with passes, so the check is
    # not simply reporting every file it is shown.
    failures, _, _ = check(text, objects, build_dir)
    if failures:
        print("  FAILED   the repository's own list does not pass its own "
              "check, so the fixture is not the shape this test assumes")
        for f in failures:
            print("           %s" % f)
        failed = 1
    else:
        print("  ok       the repository's own list passes")
    return failed


if __name__ == "__main__":
    if "--self-test" in sys.argv[1:]:
        sys.exit(1 if self_test(build_dir_of(sys.argv[1:])) else 0)
    sys.exit(main(sys.argv[1:]))
