#!/usr/bin/env python3
"""imu_orient_check - the IMU orientation page's server, with no board.

    python3 tools/imu_orient_check.py

Starts `imu_orient/server.py --simulate` on a free local port and asks it what a
browser would. Then reads the alignment rows through a stand-in for the protocol
client, to show the page's real-board path only ever reads. The page's maths has
its own suite, run here too when node is installed. The 3D view itself is not
exercised.
"""

import json
import os
import shutil
import struct
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "imu_orient")
sys.path.insert(0, PAGE)
sys.dont_write_bytecode = True

import server  # noqa: E402
import akproto  # noqa: E402  (server puts the tools directory on the path)

FAILED = []


def expect(name, ok, detail=""):
    print("  %-7s %s%s" % ("ok" if ok else "FAILED", name,
                           ("  " + str(detail)) if detail else ""))
    if not ok:
        FAILED.append(name)


def get(base, route):
    with urllib.request.urlopen(base + route, timeout=5) as reply:
        return reply.read()


def settle(base, pose, seconds=4.0):
    get(base, "/api/sim?pose=" + pose)
    time.sleep(seconds)
    return json.loads(get(base, "/api/state"))


def simulated(extra):
    process = subprocess.Popen(
        [sys.executable, "-B", "-u", os.path.join(PAGE, "server.py"),
         "--simulate", "--http-port", "0"] + extra,
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    line = process.stdout.readline()
    address = line.split()[1] if line.startswith("imu_orient: http://") else None
    return process, address


def check_server():
    print("the server, with a simulated board")
    process, base = simulated([])
    try:
        expect("it starts, on this machine only by default",
               base is not None and base.startswith("http://127.0.0.1:"), base)
        if base is None:
            return
        for route, marker in (("/", b"IMU orientation check"),
                              ("/app.js", b"accelConvention"),
                              ("/orient_math.js", b"export function")):
            expect("serves " + route, marker in get(base, route))
        try:
            get(base, "/%2e%2e/akproto.py")
            outside = True
        except urllib.error.HTTPError as error:
            outside = error.code != 404
        expect("does not serve a file outside its own folder", not outside)
    finally:
        process.terminate()
        process.wait(timeout=5)

    # The mounting the simulated chip has: x forward, y left, z up.
    process, base = simulated(["--sim-align", "180,0,0"])
    try:
        state = settle(base, "level", 1.0)
        expect("level: the accelerometer reads the gravity direction, z = +1",
               state["accel_convention"] == "gravity"
               and abs(state["imu"]["accel_g"][2] - 1.0) < 0.02,
               state["imu"]["accel_g"])
        state = settle(base, "nose")
        status = state["status"]
        expect("with the right alignment, nose up reads as positive pitch",
               status["pitch"] > 20 and abs(status["roll"]) < 3, status)
    finally:
        process.terminate()
        process.wait(timeout=5)


class ReadOnlyClient:
    """Answers PARAM_GET as the firmware does, and records what was asked."""

    NAMES = ("rate_p",) + server.ALIGN_NAMES
    VALUES = ("0.1", "180.0", "0.0", "-90.0")

    def __init__(self):
        self.commands = []

    def request(self, command, payload=b""):
        self.commands.append(command)
        index = payload[0]
        return (struct.pack("<B", 0) + self.NAMES[index].encode() + b"\0"
                + self.VALUES[index].encode() + b"\0")


def check_board_path():
    print("the real-board path")
    client = ReadOnlyClient()
    values = server.Board(None).read_align(client, {"count": len(client.NAMES)})
    expect("reads the three alignment rows by name", values == [180.0, 0.0, -90.0],
           values)
    expect("and asks nothing but PARAM_GET",
           set(client.commands) == {akproto.PARAM_GET})


def check_maths():
    node = shutil.which("node")
    if node is None:
        print("the page's maths: skipped, node is not installed")
        return
    print("the page's maths")
    result = subprocess.run(
        [node, "--test", os.path.join(PAGE, "orient_math.test.mjs")],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=120)
    expect("orient_math.test.mjs passes", result.returncode == 0,
           "" if result.returncode == 0 else result.stdout[-2000:])


def main():
    check_server()
    check_board_path()
    check_maths()
    print("imu_orient_check: %d failed" % len(FAILED))
    return 1 if FAILED else 0


if __name__ == "__main__":
    sys.exit(main())
