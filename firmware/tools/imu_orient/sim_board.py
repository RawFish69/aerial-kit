"""A pretend board for trying the page without hardware.

    python3 tools/imu_orient/server.py --simulate
    python3 tools/imu_orient/server.py --simulate --sim-align 180,0,0

It models a chip soldered with x forward, y left, z up (a breakout lying flat,
face up, with its x toward the nose) on an airframe, and the firmware's attitude
estimator as ak_estimator.c writes it: the gyro propagates a quaternion, and the
accelerometer, read as the DOWN direction in the body, levels it.

The drivers negate what the chip measures, and so does this board.
`--sim-wrong-sign` leaves the negation out, which is the fault the page is built
to name. Move the pretend board with
`GET /api/sim?pose=level|nose|right|spin` or `?pose=<roll>,<pitch>`.
"""
import math
import threading
import time

from server import Board  # noqa: E402  (same directory)

D2R = math.pi / 180.0


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def transpose(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def rot_x(a):
    return [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]


def rot_y(a):
    return [[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]


def rot_z(a):
    return [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]


def align_matrix(roll, pitch, yaw):
    """ak_align.c: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return mat_mul(rot_z(yaw * D2R), mat_mul(rot_y(pitch * D2R), rot_x(roll * D2R)))


def quat_mul(a, b):
    return [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]


def quat_norm(q):
    n = math.sqrt(sum(x * x for x in q)) or 1.0
    return [x / n for x in q]


def quat_conj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def mat_from_quat(q):
    w, x, y, z = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


POSES = {"level": (0.0, 0.0), "nose": (0.0, 35.0), "right": (30.0, 0.0)}
SLEW_DEG_S = 45.0


class SimBoard(Board):
    def __init__(self, align=(0.0, 0.0, 0.0), fixed=True):
        super().__init__(None)
        self.mount = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]  # chip x fwd, y left, z up: sensor -> body
        self.align = list(align)
        self.fixed = fixed
        self.target = (0.0, 0.0)
        self.spin = False
        self.truth = [1.0, 0.0, 0.0, 0.0]  # body -> NED
        self.fw = [1.0, 0.0, 0.0, 0.0]
        self.lock = threading.Lock()
        self.samples = 0
        self.port_name = "simulated"

    def set_pose(self, name):
        with self.lock:
            self.spin = name == "spin"
            if name in POSES:
                self.target = POSES[name]
            elif "," in name:
                roll, pitch = (float(x) for x in name.split(","))
                self.target = (roll, pitch)

    def run(self):
        dt = 1.0 / 40.0
        t = 0.0
        roll, pitch, yaw = 0.0, 0.0, 0.0
        previous = self.truth
        started = time.monotonic()
        count = 0
        R_align = align_matrix(*self.align)
        while not self._stop:
            t += dt
            with self.lock:
                spin, target = self.spin, self.target
            if spin:
                roll = 30.0 * math.sin(0.9 * t)
                pitch = 25.0 * math.sin(0.6 * t + 1.0)
                yaw += 20.0 * dt
            else:
                step = SLEW_DEG_S * dt
                roll += max(-step, min(step, target[0] - roll))
                pitch += max(-step, min(step, target[1] - pitch))
            self.truth = quat_norm(quat_from_euler(roll * D2R, pitch * D2R, yaw * D2R))

            # Body rates from the change of attitude.
            dq = quat_mul(quat_conj(previous), self.truth)
            omega_body = [2.0 * dq[1] / dt, 2.0 * dq[2] / dt, 2.0 * dq[3] / dt]
            previous = self.truth

            R_nb = mat_from_quat(self.truth)
            up_body = [-R_nb[2][0], -R_nb[2][1], -R_nb[2][2]]  # specific force, in the body
            f_sensor = mat_vec(transpose(self.mount), up_body)
            w_sensor = mat_vec(transpose(self.mount), omega_body)
            a_aligned = mat_vec(R_align, f_sensor)
            w_aligned = mat_vec(R_align, w_sensor)

            # The firmware: gyro propagates, the accelerometer levels it.
            accel_in = [-v for v in a_aligned] if self.fixed else a_aligned
            q = self.fw
            q = quat_norm(quat_mul(q, [1.0, 0.5 * w_aligned[0] * dt, 0.5 * w_aligned[1] * dt, 0.5 * w_aligned[2] * dt]))
            mag = math.sqrt(sum(v * v for v in accel_in))
            if 0.7 < mag < 1.3:
                m = [v / mag for v in accel_in]
                R = mat_from_quat(q)
                p = R[2]
                gain = dt / (0.5 + dt)
                d = [
                    (m[1] * p[2] - m[2] * p[1]) * gain,
                    (m[2] * p[0] - m[0] * p[2]) * gain,
                    (m[0] * p[1] - m[1] * p[0]) * gain,
                ]
                w, x, y, z = q
                q = quat_norm([
                    w - 0.5 * (x * d[0] + y * d[1] + z * d[2]),
                    x + 0.5 * (w * d[0] + y * d[2] - z * d[1]),
                    y + 0.5 * (w * d[1] - x * d[2] + z * d[0]),
                    z + 0.5 * (w * d[2] + x * d[1] - y * d[0]),
                ])
            self.fw = q
            R = mat_from_quat(q)
            fw_roll = math.degrees(math.atan2(R[2][1], R[2][2]))
            fw_pitch = math.degrees(-math.asin(max(-1.0, min(1.0, R[2][0]))))
            fw_yaw = math.degrees(math.atan2(R[1][0], R[0][0]))

            self.samples += 1
            count += 1
            self.publish(
                connected=True,
                message="connected (simulated)",
                port="simulated",
                product="aerialkit-sim",
                status={"roll": round(fw_roll, 1), "pitch": round(fw_pitch, 1),
                        "yaw": round(fw_yaw, 1), "state": 0, "link": 0},
                imu={"driver": "lsm6dso",
                     "accel_g": [round(v, 3) for v in accel_in],
                     "gyro_rad_s": [round(v, 3) for v in w_aligned],
                     "align_reported": [int(v) for v in self.align],
                     "samples": self.samples, "errors": 0, "absent": 0},
                imu_present=True,
                # What the pretend firmware's `accel` holds: the estimator's input.
                accel_convention="gravity" if self.fixed else "specific",
                align=self.align,
                hz=count / max(1e-3, time.monotonic() - started),
            )
            time.sleep(dt)
