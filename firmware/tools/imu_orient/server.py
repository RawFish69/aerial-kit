#!/usr/bin/env python3
"""A read-only web page that shows what a board's IMU is really doing.

    python3 tools/imu_orient/server.py                  # finds the board itself
    python3 tools/imu_orient/server.py --port /dev/ttyACM0 --http-port 8765

Then open http://127.0.0.1:8765 (add `--host 0.0.0.0` to look from another machine).

What it is for: a person turns a breakout board in their hand and wants the
screen to turn the same way. The page computes the board's orientation itself,
from the chip's raw gyro and accelerometer, and draws it next to what the
firmware reports - so a mismatch says *whose* fault it is (the alignment, the
firmware's conventions, or the viewer).

**It only reads.** The board is asked three things - `status`, `sensor info` for
the IMU, and `param get` for the three `align_*` rows - and nothing else: no
parameter is set, nothing is saved, no output is touched. The page offers the
`set` commands as text to paste into the console or the configurator.

**It holds the serial port.** Close the configurator's USB connection (Chrome's
Web Serial takes the port exclusively) before starting this, or the other way
round. It gives the port back, with the terminal as it found it (see
akproto.leave_port_as_found), when it stops.
"""
import argparse
import atexit
import glob
import json
import mimetypes
import os
import pathlib
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import akproto  # noqa: E402  (the tools directory, put on the path above)
sys.path.insert(0, str(HERE))

ALIGN_NAMES = ("align_roll_deg", "align_pitch_deg", "align_yaw_deg")
POLL_HZ = 40.0


def find_three():
    """Where this checkout's three.js lives, or None. The configurator's
    node_modules has it; `npm ci` in apps/configurator puts it there."""
    repo = HERE.parents[2]
    candidate = repo / "apps" / "configurator" / "node_modules" / "three"
    return candidate if (candidate / "build" / "three.module.js").exists() else None


class Board:
    """One reader thread that keeps the latest answer and wakes the listeners."""

    def __init__(self, port_path):
        self.port_path = port_path
        self.cond = threading.Condition()
        self.seq = 0
        self.latest = {"connected": False, "message": "starting"}
        self._port = None
        self._stop = False
        self.align_index = {}
        self.align = None
        self.align_read_at = 0.0

    # -- publishing --------------------------------------------------------------

    def publish(self, **fields):
        with self.cond:
            self.seq += 1
            self.latest = dict(fields, seq=self.seq, wall=time.time(), mono=time.monotonic())
            self.cond.notify_all()

    def wait_for(self, last_seq, timeout):
        with self.cond:
            if self.seq == last_seq:
                self.cond.wait(timeout)
            return self.seq, self.latest

    # -- the port --------------------------------------------------------------------

    def candidates(self):
        if self.port_path:
            return [self.port_path]
        by_id = sorted(glob.glob("/dev/serial/by-id/*"))
        return by_id + sorted(glob.glob("/dev/ttyACM*"))

    def close_port(self):
        if self._port is not None:
            try:
                akproto.leave_port_as_found(self._port)
                self._port.close()
            except Exception:
                pass
            self._port = None

    def connect(self):
        import serial

        last = "no serial port found (is the board plugged in?)"
        for path in self.candidates():
            try:
                port = serial.Serial(path, 115200, timeout=0.5)
            except (OSError, serial.SerialException) as error:
                last = "%s: %s" % (path, error)
                if "busy" in str(error).lower() or "Errno 16" in str(error):
                    last += " - something else has the port: close the configurator's USB connection"
                continue
            client = akproto.Client(port.read, port.write)
            try:
                port.reset_input_buffer()
                hello = akproto.parse_hello(client.request(akproto.HELLO))
            except Exception as error:
                last = "%s: not an AerialKit board (%s)" % (path, error)
                akproto.leave_port_as_found(port)
                port.close()
                continue
            self._port = port
            self.port_name = path
            return client, hello
        raise IOError(last)

    def read_align(self, client, hello):
        """The three alignment rows, by name. Read-only: PARAM_GET only."""
        if not self.align_index:
            for index in range(hello["count"]):
                payload = client.request(akproto.PARAM_GET, bytes([index]))
                if payload[0] != 0:
                    continue
                name = akproto.c_string(payload, 1)
                if name in ALIGN_NAMES:
                    self.align_index[name] = index
                if len(self.align_index) == len(ALIGN_NAMES):
                    break
        values = []
        for name in ALIGN_NAMES:
            index = self.align_index.get(name)
            if index is None:
                return None
            payload = client.request(akproto.PARAM_GET, bytes([index]))
            values.append(float(akproto.c_string(payload, 2 + len(name))))
        return values

    # -- the loop -----------------------------------------------------------------------

    def run(self):
        while not self._stop:
            try:
                client, hello = self.connect()
            except Exception as error:
                self.publish(connected=False, message=str(error))
                time.sleep(1.0)
                continue
            self.align = None
            self.align_index = {}
            try:
                self.poll(client, hello)
            except Exception as error:
                self.publish(connected=False, message="lost the board: %s" % error)
            self.close_port()
            time.sleep(0.7)

    def poll(self, client, hello):
        period = 1.0 / POLL_HZ
        count = 0
        started = time.monotonic()
        while not self._stop:
            cycle = time.monotonic()
            if self.align is None or cycle - self.align_read_at > 2.0:
                values = self.read_align(client, hello)
                if values is not None:
                    self.align = values
                self.align_read_at = cycle

            status = akproto.parse_status(client.request(akproto.STATUS))
            imu = akproto.sensor_info(client, akproto.SENSOR_IMU)
            count += 1
            elapsed = max(1e-3, time.monotonic() - started)
            body = imu["body"]
            self.publish(
                connected=True,
                message="connected",
                port=self.port_name,
                product=hello["product"],
                status={
                    "roll": status["roll_deg"],
                    "pitch": status["pitch_deg"],
                    "yaw": status["yaw_deg"],
                    "state": status["flight_state"],
                    "link": status["link_live"],
                },
                imu=None if body is None else {
                    "driver": body["driver"],
                    "accel_g": [v / 1000.0 for v in body["accel"]],
                    "gyro_rad_s": [v / 1000.0 for v in body["gyro"]],
                    "align_reported": body["align"],
                    "samples": body["samples"],
                    "errors": body["errors"],
                    "absent": body["absent"],
                },
                imu_present=bool(imu["present"]),
                align=self.align,
                hz=count / elapsed,
            )
            spare = period - (time.monotonic() - cycle)
            if spare > 0:
                time.sleep(spare)

    def stop(self):
        self._stop = True
        self.close_port()


BOARD = None
THREE = None


class Handler(BaseHTTPRequestHandler):
    server_version = "imu-orient"

    def log_message(self, fmt, *args):  # quiet: the board's state is the log
        pass

    def send_bytes(self, body, ctype, status=200):
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_file(self, root, relative):
        path = (root / relative).resolve()
        if root.resolve() not in path.parents and path != root.resolve():
            return self.send_bytes(b"not found", "text/plain", 404)
        if not path.is_file():
            return self.send_bytes(b"not found", "text/plain", 404)
        ctype = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
        if path.suffix in (".js", ".mjs"):
            ctype = "text/javascript"
        self.send_bytes(path.read_bytes(), ctype)

    def do_GET(self):
        route = self.path.split("?")[0]
        if route in ("/", "/index.html"):
            return self.send_file(HERE, "index.html")
        if route == "/events":
            return self.stream()
        if route == "/api/sim" and hasattr(BOARD, "set_pose"):
            query = self.path.partition("?")[2]
            pose = dict(p.partition("=")[::2] for p in query.split("&") if p).get("pose", "level")
            BOARD.set_pose(pose)
            return self.send_bytes(json.dumps({"pose": pose}).encode(), "application/json")
        if route == "/api/state":
            return self.send_bytes(json.dumps(BOARD.latest).encode(), "application/json")
        if route.startswith("/vendor/three/"):
            if THREE is None:
                return self.send_bytes(
                    b"three.js is not installed: run `npm ci` in apps/configurator", "text/plain", 404)
            return self.send_file(THREE, route[len("/vendor/three/"):])
        if route.startswith("/") and route.count("/") == 1:
            return self.send_file(HERE, route[1:])
        return self.send_bytes(b"not found", "text/plain", 404)

    def stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        seq = -1
        try:
            while True:
                seq, state = BOARD.wait_for(seq, 10.0)
                self.wfile.write(b"data: " + json.dumps(state).encode() + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


def main():
    global BOARD, THREE
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--port", help="serial port (default: look for the board)")
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--host", default="127.0.0.1",
                        help="address to serve on (default: this machine only; 0.0.0.0 lets another machine look)")
    parser.add_argument("--simulate", action="store_true",
                        help="a pretend board, to try the page without hardware")
    parser.add_argument("--sim-align", default="0,0,0",
                        help="the pretend firmware's alignment: roll,pitch,yaw degrees")
    parser.add_argument("--sim-wrong-sign", action="store_true",
                        help="the pretend firmware forgets to flip the accelerometer's sign")
    parser.add_argument("--three", help="path to a three.js package (default: apps/configurator/node_modules/three)")
    args = parser.parse_args()

    THREE = pathlib.Path(args.three) if args.three else find_three()
    if THREE is None:
        print("warning: three.js not found - the 3D view needs `npm ci` in apps/configurator", file=sys.stderr)

    if args.simulate:
        from sim_board import SimBoard
        BOARD = SimBoard([float(v) for v in args.sim_align.split(",")], not args.sim_wrong_sign)
    else:
        BOARD = Board(args.port)
    thread = threading.Thread(target=BOARD.run, daemon=True)
    thread.start()
    atexit.register(BOARD.stop)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    httpd = ThreadingHTTPServer((args.host, args.http_port), Handler)
    httpd.daemon_threads = True
    print("imu_orient: http://%s:%d  (read-only; Ctrl-C to stop)" % (
        os.uname().nodename if args.host == "0.0.0.0" and hasattr(os, "uname") else args.host,
        httpd.server_address[1]), flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        BOARD.stop()


if __name__ == "__main__":
    main()
