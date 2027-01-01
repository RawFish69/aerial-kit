#!/usr/bin/env python3
"""sysid - a per-axis model of the aircraft from its own blackbox log.

    python3 tools/sysid.py flight.csv                 # prints the model
    python3 tools/sysid.py flight.csv -o model.json   # and writes it
    python3 tools/sysid.py flight.csv --axes roll,pitch --filtered

The input is the CSV the firmware's `log` command dumps, or the one
`tools/akproto.py ... log FILE` pulls over the protocol: the same header, the
same columns, read by *name*, so a record that grew at the end still reads
(versions 3, 4 and 5 all do). See docs/36-system-id.md.

The model, per axis, is first order plus dead time from the controller's torque
to the body rate:

    tau * d(rate)/dt = K * torque(t - delay) - rate

which is the shape of both airframes this firmware flies, near trim: a wing's
roll and pitch are damped by the air and a quadrotor's by its propellers, and
in both the torque reaches the rate through a lag. What the three numbers mean:

    gain  K      rad/s of steady rate per unit of torque (torque is -1..1, the
                 record's percent / 100). On a wing this is control effectiveness
                 over aerodynamic damping; on a quad, thrust authority over
                 drag. It is a property of the airframe at the speed it was
                 flown at - a wing's K grows with airspeed squared over
                 airspeed, roughly linearly - so it is not one number for all
                 flight.
    tau          the lag, in seconds: actuator and airframe together. The
                 record cannot tell a slow servo from a heavy wing, and this
                 does not pretend to.
    delay        dead time, in seconds, at the log's own sample interval: the
                 loop's latency, the servo's dead band, the filter's group
                 delay when --filtered is used.

The fit is least squares on the discrete form

    rate[k+1] = a * rate[k] + b0 * torque[k - d] + b1 * torque[k - d - 1]

for every whole d up to --max-delay, taking the d with the smallest residual,
then `tau = -T / ln(a)`, `K = (b0 + b1) / (1 - a)` and the delay `d + b1 / (b0
+ b1)` rows. The second torque term is there for the dead time that falls
between two rows - a 10 ms servo logged at 4 ms is two and a half rows - which
a single term can only round, and the rounding then lands in tau: on the
closed-loop check that was a tau 2-8 % long, and it is gone with the fraction.
It is ARX(1,2) with a dead time, and deliberately the smallest model that has
all three numbers in it.

Validation is the model *simulated* on the logged torque, from the logged
rate at each segment's start and never corrected again, against the logged
rate: `fit = 100 * (1 - |y - y_model| / |y - mean(y)|)`, the normalised fit a
system-identification tool reports. One-step prediction would score almost any
model near 100 on a slow plant; simulation is the honest number. It is reported
twice: on the samples the model was fitted to, and with the model fitted to the
first half of every segment and scored on the second half, which is what says
whether it describes the airframe or the particular minute it was fitted to.

What is left out, and why each is left out rather than zeroed:

  - rows that are not armed and flying (`state` 1) - the torque is zero and the
    rate is whatever the hand holding it did;
  - rows where the axis' torque sits at the limit (|percent| >= `--sat`): the
    mixer clipped it, so the record's torque is not what reached the airframe;
  - a step in time longer than twice the log's median interval: the log is
    contiguous segments, and a model is fitted across none of the gaps.

And it refuses rather than guesses when an axis has too few samples, when the
torque never moved (no excitation: any K fits a constant), or when the fitted
`a` is outside (0, 1), which is not a stable first-order response and has no
tau. Each refusal names itself in the output.

Standard library only; no numpy.
"""

import argparse
import json
import math
import os
import statistics
import sys

AXES = ("roll", "pitch", "yaw")
# The record's units: gyro in 0.1 deg/s, torque in percent.
GYRO_UNIT_RAD_S = math.radians(0.1)
TORQUE_UNIT = 0.01

MIN_SAMPLES = 200
MIN_EXCITATION = 0.02        # torque's standard deviation, in -1..1
DEFAULT_MAX_DELAY_S = 0.06
DEFAULT_SAT_PERCENT = 98


class SysidError(Exception):
    pass


def read_log(path_or_lines):
    """The column names and the rows of a blackbox CSV, as dicts of ints."""
    if isinstance(path_or_lines, str):
        with open(path_or_lines) as handle:
            lines = handle.read().splitlines()
    else:
        lines = list(path_or_lines)
    header = None
    rows = []
    for line in lines:
        if not line.strip() or line.startswith("#"):
            continue
        if header is None:
            if not line.startswith("time_ms"):
                raise SysidError("the first line that is not a comment is not "
                                 "the column line: %r" % line[:60])
            header = [name.strip() for name in line.split(",")]
            continue
        parts = line.split(",")
        if len(parts) != len(header):
            raise SysidError("a row has %d columns where the header names %d"
                             % (len(parts), len(header)))
        row = {}
        for name, text in zip(header, parts):
            text = text.strip()
            try:
                row[name] = int(text) if text else None
            except ValueError:
                raise SysidError("column %s holds %r, not an integer"
                                 % (name, text[:20]))
        rows.append(row)
    if header is None:
        raise SysidError("no column line: this is not a blackbox log")
    return header, rows


def gyro_column(axis, filtered):
    index = AXES.index(axis)
    return ("gyro_f" if filtered else "gyro_") + "xyz"[index]


def torque_column(axis):
    return "torque_" + axis


def time_seconds(header, rows):
    """Each row's time. `time_us` (log version 4 on) is the IMU sample's own
    stamp, unwrapped here; before it there is only the millisecond clock."""
    if "time_us" in header and all(r.get("time_us") is not None for r in rows):
        out = []
        offset = 0
        last = None
        for r in rows:
            t = r["time_us"]
            if last is not None and t + offset < last:
                offset += 1 << 32
            last = t + offset
            out.append(last / 1e6)
        return out, "time_us"
    return [r["time_ms"] / 1e3 for r in rows], "time_ms"


def segments(times, keep):
    """Runs of consecutive kept rows with no gap longer than twice the median
    interval. Returns (median interval, [[row index, ...], ...])."""
    steps = [b - a for a, b in zip(times, times[1:]) if b > a]
    if not steps:
        raise SysidError("the log has no two rows at different times")
    dt = statistics.median(steps)
    runs = []
    current = []
    for i, ok in enumerate(keep):
        if ok and current and times[i] - times[current[-1]] > 2.0 * dt:
            runs.append(current)
            current = []
        if ok:
            current.append(i)
        elif current:
            runs.append(current)
            current = []
    if current:
        runs.append(current)
    return dt, [run for run in runs if len(run) >= 4]


def solve(m, v):
    """Gaussian elimination with partial pivoting, for the normal equations."""
    n = len(v)
    a = [row[:] + [v[i]] for i, row in enumerate(m)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[pivot][col]) < 1e-15:
            return None
        a[col], a[pivot] = a[pivot], a[col]
        for r in range(col + 1, n):
            f = a[r][col] / a[col][col]
            for c in range(col, n + 1):
                a[r][c] -= f * a[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (a[r][n] - sum(a[r][c] * x[c] for c in range(r + 1, n))) / a[r][r]
    return x


def span(run, part):
    lo, hi = 0, len(run)
    if part is not None:
        mid = len(run) // 2
        lo, hi = (0, mid) if part == 0 else (mid, len(run))
    return lo, hi


def arx_fit(runs, y, u, d, part=None):
    """Least squares for rate[k+1] = a rate[k] + b0 u[k-d] + b1 u[k-d-1]
    over the runs. `part` is None for whole runs, 0 for each run's first half,
    1 for the second. Returns ((a, b0, b1), residual sum of squares, samples)."""
    m = [[0.0] * 3 for _ in range(3)]
    v = [0.0] * 3
    rows = []
    for run in runs:
        lo, hi = span(run, part)
        for k in range(lo + d + 1, hi - 1):
            x = (y[run[k]], u[run[k - d]], u[run[k - d - 1]])
            target = y[run[k + 1]]
            rows.append((x, target))
            for i in range(3):
                v[i] += x[i] * target
                for j in range(3):
                    m[i][j] += x[i] * x[j]
    theta = solve(m, v)
    if theta is None:
        return None
    rss = sum((t - sum(c * xi for c, xi in zip(theta, x))) ** 2
              for x, t in rows)
    return tuple(theta), rss, len(rows)


def simulate_fit(runs, y, u, theta, d, part=None):
    """The model run open loop on the logged torque, from the logged rate at
    the start of each run (or half run), scored as the normalised fit."""
    a, b0, b1 = theta
    measured = []
    modelled = []
    for run in runs:
        lo, hi = span(run, part)
        if hi - lo < d + 3:
            continue
        state = y[run[lo + d + 1]]
        for k in range(lo + d + 1, hi - 1):
            state = a * state + b0 * u[run[k - d]] + b1 * u[run[k - d - 1]]
            measured.append(y[run[k + 1]])
            modelled.append(state)
    if len(measured) < 2:
        return None
    mean = sum(measured) / len(measured)
    err = math.sqrt(sum((m - s) ** 2 for m, s in zip(measured, modelled)))
    spread = math.sqrt(sum((m - mean) ** 2 for m in measured))
    if spread == 0.0:
        return None
    return 100.0 * (1.0 - err / spread)


def identify_axis(header, rows, times, axis, filtered=False,
                  max_delay_s=DEFAULT_MAX_DELAY_S, sat=DEFAULT_SAT_PERCENT):
    gyro = gyro_column(axis, filtered)
    torque = torque_column(axis)
    for name in (gyro, torque, "state"):
        if name not in header:
            return {"refused": "the log has no %s column" % name}
    keep = []
    for r in rows:
        t = r[torque]
        keep.append(r["state"] == 1 and t is not None and r[gyro] is not None
                    and abs(t) < sat)
    dt, runs = segments(times, keep)
    used = sum(len(run) for run in runs)
    if used < MIN_SAMPLES:
        return {"refused": "%d usable samples, fewer than %d (armed, flying, "
                           "torque off its limit)" % (used, MIN_SAMPLES)}
    y = [None if r[gyro] is None else r[gyro] * GYRO_UNIT_RAD_S for r in rows]
    u = [None if r[torque] is None else r[torque] * TORQUE_UNIT for r in rows]
    us = [u[i] for run in runs for i in run]
    excitation = statistics.pstdev(us)
    if excitation < MIN_EXCITATION:
        return {"refused": "the torque hardly moved (standard deviation %.4f "
                           "of full scale, below %.2f): with no excitation "
                           "any gain fits" % (excitation, MIN_EXCITATION),
                "excitation": excitation}

    max_d = max(0, int(round(max_delay_s / dt)))
    best = None
    for d in range(max_d + 1):
        fit = arx_fit(runs, y, u, d)
        if fit is None:
            continue
        if best is None or fit[1] < best[1][1]:
            best = (d, fit)
    if best is None:
        return {"refused": "the least-squares problem is singular"}
    d, (theta, rss, n) = best
    a, b0, b1 = theta
    if not 0.0 < a < 1.0:
        return {"refused": "the fitted pole is %.4f, outside (0, 1): not a "
                           "stable first-order response" % a}
    if b0 + b1 == 0.0:
        return {"refused": "the torque has no effect on the rate in this log"}
    tau = -dt / math.log(a)
    gain = (b0 + b1) / (1.0 - a)
    # The fraction of a row the dead time runs past d. Outside 0..1 the
    # two terms are not a split delay but a shape the model does not have,
    # and it is clamped and said rather than reported as a delay.
    fraction = b1 / (b0 + b1)
    clamped = not 0.0 <= fraction <= 1.0
    fraction = min(1.0, max(0.0, fraction))

    holdout = None
    first = arx_fit(runs, y, u, d, part=0)
    if first is not None and 0.0 < first[0][0] < 1.0:
        holdout = simulate_fit(runs, y, u, first[0], d, part=1)

    out = {
        "gain_rad_s": gain,
        "tau_s": tau,
        "delay_s": (d + fraction) * dt,
        "delay_rows": d + fraction,
        "fit_pct": simulate_fit(runs, y, u, theta, d),
        "holdout_fit_pct": holdout,
        "samples": n,
        "segments": len(runs),
        "excitation": excitation,
        "a": a,
        "b": [b0, b1],
    }
    if clamped:
        out["note"] = ("the two torque terms did not split one delay "
                       "(fraction %.2f before clamping)" % (b1 / (b0 + b1)))
    return out


def identify(path_or_lines, axes=("roll", "pitch"), filtered=False,
             max_delay_s=DEFAULT_MAX_DELAY_S, sat=DEFAULT_SAT_PERCENT):
    header, rows = read_log(path_or_lines)
    if "time_ms" not in header or any(r["time_ms"] is None for r in rows):
        raise SysidError("a row has no time_ms")
    times, clock = time_seconds(header, rows)
    steps = [b - a for a, b in zip(times, times[1:]) if b > a]
    if not steps:
        raise SysidError("the log has no two rows at different times")
    model = {
        "model": "first order plus dead time, torque (-1..1) to body rate "
                 "(rad/s), per axis",
        "equation": "tau * d(rate)/dt = gain * torque(t - delay) - rate",
        "rate_column": "gyro_f*" if filtered else "gyro_*",
        "clock": clock,
        "dt_s": statistics.median(steps),
        "rows": len(rows),
        "axes": {},
    }
    for axis in axes:
        model["axes"][axis] = identify_axis(header, rows, times, axis,
                                            filtered, max_delay_s, sat)
    return model


def describe(model):
    lines = ["sysid: %d rows, %s at %.1f ms, rate from %s"
             % (model["rows"], model["clock"], model["dt_s"] * 1e3,
                model["rate_column"])]
    for axis, m in model["axes"].items():
        if "refused" in m:
            lines.append("  %-5s refused: %s" % (axis, m["refused"]))
            continue
        hold = ("%.1f %%" % m["holdout_fit_pct"]
                if m["holdout_fit_pct"] is not None else "n/a")
        lines.append("  %-5s gain %.3f rad/s per unit torque, tau %.1f ms, "
                     "delay %.1f ms; fit %.1f %%, held out %s (%d samples, "
                     "%d segments)"
                     % (axis, m["gain_rad_s"], m["tau_s"] * 1e3,
                        m["delay_s"] * 1e3, m["fit_pct"], hold, m["samples"],
                        m["segments"]))
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("log", help="a blackbox CSV (`log` or akproto.py)")
    parser.add_argument("-o", "--output", help="write model.json here")
    parser.add_argument("--axes", default="roll,pitch",
                        help="comma-separated, of roll,pitch,yaw")
    parser.add_argument("--filtered", action="store_true",
                        help="fit against gyro_f* (what the loop flew on) "
                             "instead of the driver's gyro_*")
    parser.add_argument("--max-delay", type=float, default=DEFAULT_MAX_DELAY_S,
                        help="largest dead time searched, seconds")
    parser.add_argument("--sat", type=int, default=DEFAULT_SAT_PERCENT,
                        help="torque percent at or past which a row is left "
                             "out as clipped")
    args = parser.parse_args(argv)
    axes = tuple(a.strip() for a in args.axes.split(",") if a.strip())
    for axis in axes:
        if axis not in AXES:
            parser.error("unknown axis %r" % axis)
    try:
        model = identify(args.log, axes, args.filtered, args.max_delay,
                         args.sat)
    except (SysidError, OSError, UnicodeDecodeError) as exc:
        print("sysid: %s" % exc, file=sys.stderr)
        return 1
    model["source"] = os.path.basename(args.log)
    print(describe(model))
    if args.output:
        with open(args.output, "w") as handle:
            json.dump(model, handle, indent=2)
            handle.write("\n")
        print("wrote %s" % args.output)
    refused = [a for a, m in model["axes"].items() if "refused" in m]
    return 2 if refused and len(refused) == len(model["axes"]) else 0


if __name__ == "__main__":
    sys.exit(main())
