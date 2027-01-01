#!/usr/bin/env python3
"""sysid_check - tools/sysid.py against plants whose parameters are known.

    python3 tools/sysid_check.py

Three parts, no board. Needs the aerial-kit package (for the column names). Nothing here is a measurement of an
aircraft.

  1. Synthetic logs in the blackbox's CSV shape and units (0.1 dps gyro, percent
     torque, integer columns) from a first-order-plus-dead-time plant driven open
     loop, and the logs sysid has to refuse.

  2. Closed loop, which is what a flight log is: a small PI rate controller
     written here (not the flight core) flies the plant at 500 Hz with a pilot's
     stick as the excitation, logged every second step (250 Hz).

  3. The column names: sysid reads the header the firmware's own log writer
     prints, and a log with more columns appended (version 5) gives the same
     model.
"""

import math
import os
import random
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import sysid  # noqa: E402
from akproto import LOG_FIELDS  # noqa: E402

FAILED = []
CHECKS = [0]

# The record's units, stated here rather than taken from sysid.py: a check that
# wrote its logs with the reader's own constant would agree with any unit the
# reader chose (it did, until a gyro read as whole degrees passed every line).
# These are the firmware's header's words: "gyro 0.1 dps", "torque percent".
GYRO_UNIT_RAD_S = math.pi / 1800.0
TORQUE_PERCENT = 100.0


def expect(name, ok, detail=""):
    CHECKS[0] += 1
    print("  %-7s %s%s" % ("ok" if ok else "FAILED", name,
                           ("  " + detail) if detail else ""))
    if not ok:
        FAILED.append(name)


def within(estimate, truth, fraction):
    return abs(estimate - truth) <= fraction * abs(truth)


def csv_lines(rows):
    """Rows (dicts by LOG_FIELDS name, missing = 0) as the firmware's CSV."""
    out = ["# aerialkit blackbox, synthetic (tools/sysid_check.py)",
           ",".join(LOG_FIELDS)]
    for r in rows:
        out.append(",".join(str(int(r.get(name, 0))) for name in LOG_FIELDS))
    return out


def record(t_s, gyro_rad_s, torque, state=1):
    """One row in the record's units."""
    row = {"time_ms": int(t_s * 1e3), "time_us": int(round(t_s * 1e6)),
           "state": state}
    for i, axis in enumerate("xyz"):
        g = gyro_rad_s[i] / GYRO_UNIT_RAD_S
        row["gyro_" + axis] = int(round(g))
        row["gyro_f" + axis] = int(round(g))
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        row["torque_" + axis] = int(round(max(-1.0, min(1.0, torque[i]))
                                          * TORQUE_PERCENT))
    return row


def prbs(rng, n, dt, amplitude, hold_lo, hold_hi):
    """A pilot's kind of excitation: a level held for a random time, then the
    other sign."""
    out = []
    level = amplitude
    left = 0.0
    for _ in range(n):
        if left <= 0.0:
            level = -level if rng.random() < 0.8 else level
            left = rng.uniform(hold_lo, hold_hi)
        out.append(level)
        left -= dt
    return out


# --- 1. synthetic, open loop ------------------------------------------------

def synthetic_flight(gain, tau, delay_s, dt=0.004, seconds=20.0, noise=0.0,
                     seed=1, amplitude=0.3, excite=True):
    rng = random.Random(seed)
    n = int(seconds / dt)
    d = int(round(delay_s / dt))
    a = math.exp(-dt / tau)
    u = prbs(rng, n, dt, amplitude, 0.05, 0.4) if excite else [0.1] * n
    # The record holds the torque at percent resolution, and the plant is
    # driven by what the record says, so the quantisation is not a model error.
    u = [round(v * 100) / 100 for v in u]
    rate = 0.0
    rows = []
    for k in range(n):
        measured = rate + (rng.gauss(0.0, noise) if noise else 0.0)
        rows.append(record(k * dt, (measured, 0.0, 0.0), (u[k], 0.0, 0.0)))
        drive = u[k - d] if k >= d else 0.0
        rate = a * rate + gain * (1.0 - a) * drive
    return csv_lines(rows)


def check_synthetic():
    print("the estimator, open loop, on a plant it is told nothing about")
    for gain, tau, delay, noise in ((8.0, 0.09, 0.012, 0.0),
                                    (5.0, 0.15, 0.020, 0.01),
                                    (12.0, 0.04, 0.0, 0.02)):
        model = sysid.identify(synthetic_flight(gain, tau, delay, noise=noise),
                               axes=("roll",))
        m = model["axes"]["roll"]
        ok = "refused" not in m
        detail = (m.get("refused") if not ok else
                  "gain %.3f (%.2f), tau %.1f ms (%.0f), delay %.0f ms (%.0f), "
                  "fit %.1f %%" % (m["gain_rad_s"], gain, m["tau_s"] * 1e3,
                                   tau * 1e3, m["delay_s"] * 1e3, delay * 1e3,
                                   m["fit_pct"]))
        expect("K %.0f, tau %.0f ms, delay %.0f ms, gyro noise %.2f rad/s: "
               "recovered within 10 %% and the delay to the sample"
               % (gain, tau * 1e3, delay * 1e3, noise),
               ok and within(m["gain_rad_s"], gain, 0.10)
               and within(m["tau_s"], tau, 0.10)
               and abs(m["delay_s"] - delay) <= model["dt_s"] / 2 + 1e-9,
               detail)
        if ok and noise == 0.0:
            # Noise-free and open loop, the only error left is the record's
            # quantisation, so the bound is tight: an approximation in the
            # arithmetic (tau = T / (1 - a) for -T / ln(a) is 2 % here) would
            # pass a 10 % bound and fails this.
            expect("  and with no noise, within 1 % - only the record's "
                   "quantisation is left",
                   within(m["gain_rad_s"], gain, 0.01)
                   and within(m["tau_s"], tau, 0.01))
        if ok:
            expect("  and the model simulated on the logged torque fits it "
                   "(fit and held-out fit above 90 %)",
                   m["fit_pct"] > 90.0 and m["holdout_fit_pct"] is not None
                   and m["holdout_fit_pct"] > 90.0,
                   "fit %.1f %%, held out %.1f %%"
                   % (m["fit_pct"], m["holdout_fit_pct"] or float("nan")))

    m = sysid.identify(synthetic_flight(8.0, 0.09, 0.0, excite=False),
                       axes=("roll",))["axes"]["roll"]
    expect("a torque that never moved is refused, not fitted",
           "refused" in m and "excitation" in m["refused"],
           m.get("refused", "fitted"))

    short = synthetic_flight(8.0, 0.09, 0.0, seconds=0.5)
    m = sysid.identify(short, axes=("roll",))["axes"]["roll"]
    expect("a log too short to say anything is refused",
           "refused" in m and "samples" in m["refused"],
           m.get("refused", "fitted"))

    # A response that grows: the plant's pole outside the unit circle.
    rng = random.Random(3)
    rows = []
    rate = 0.0
    for k in range(1500):
        u = rng.choice((-0.2, 0.2))
        rows.append(record(k * 0.004, (rate, 0.0, 0.0), (u, 0.0, 0.0)))
        rate = 1.004 * rate + 0.02 * u
    m = sysid.identify(csv_lines(rows), axes=("roll",))["axes"]["roll"]
    expect("an unstable response is refused: it has no time constant",
           "refused" in m and "pole" in m["refused"],
           m.get("refused", "fitted"))

    # Disarmed rows and clipped torque are left out, not fitted.
    lines = synthetic_flight(8.0, 0.09, 0.0)
    header = lines[1].split(",")
    state_at = header.index("state")
    doctored = lines[:2]
    for i, line in enumerate(lines[2:]):
        cells = line.split(",")
        if i % 500 < 50:
            cells[state_at] = "0"
        doctored.append(",".join(cells))
    m = sysid.identify(doctored, axes=("roll",))["axes"]["roll"]
    expect("disarmed rows are left out and the log split around them, "
           "with the model unchanged",
           "refused" not in m and m["segments"] == 10
           and within(m["gain_rad_s"], 8.0, 0.02),
           "%s segments, gain %s" % (m.get("segments"), m.get("gain_rad_s")))

    try:
        sysid.identify(["# nothing", "1,2,3"])
        refused = False
    except sysid.SysidError:
        refused = True
    expect("a file with no column line is not a log", refused)


# --- 2. closed loop -----------------------------------------------------------

DT_S = 0.002
LOG_EVERY = 2                 # 250 Hz rows against a 500 Hz loop
PLANT = {"roll": (8.0, 0.09), "pitch": (5.0, 0.12)}   # rad/s per torque, s
DELAY_STEPS = 5               # 10 ms of dead time
KP, KI = 0.25, 0.8            # the rate controller flying the plant


def closed_loop_flight(seconds=24.0, seed=7, noise=0.004):
    rng = random.Random(seed)
    steps = int(round(seconds / DT_S))
    sticks = [prbs(rng, steps, DT_S, 1.0, 0.15, 0.6) for _ in PLANT]
    rate = [0.0, 0.0]
    integral = [0.0, 0.0]
    pending = [(0.0, 0.0)] * DELAY_STEPS
    rows = []
    for k in range(steps):
        gyro = [r + rng.gauss(0.0, noise) for r in rate]
        torque = []
        for i in range(2):
            error = sticks[i][k] - gyro[i]          # a 1 rad/s stick
            integral[i] += error * DT_S
            u = max(-1.0, min(1.0, KP * error + KI * integral[i]))
            torque.append(round(u * 100) / 100)     # what the record can hold
        if k % LOG_EVERY == 0:
            rows.append(record(k * DT_S, (gyro[0], gyro[1], 0.0),
                               (torque[0], torque[1], 0.0)))
        pending.append(tuple(torque))
        drive = pending.pop(0)
        for i, axis in enumerate(PLANT):
            gain, tau = PLANT[axis]
            a = math.exp(-DT_S / tau)
            rate[i] = a * rate[i] + gain * (1.0 - a) * drive[i]
    return rows


def check_closed_loop():
    print("closed loop: a rate controller and a pilot's stick")
    rows = closed_loop_flight()
    delay = DELAY_STEPS * DT_S
    for label, window in (("24 s", rows), ("the last 384 rows, 1.5 s",
                                            rows[-384:])):
        model = sysid.identify(csv_lines(window), axes=("roll", "pitch"))
        for axis, (gain, tau) in PLANT.items():
            m = model["axes"][axis]
            if "refused" in m:
                expect("%s, %s: identified" % (axis, label), False,
                       m["refused"])
                continue
            expect("%s, %s: gain and tau within 10 %%, dead time within 2 ms"
                   % (axis, label),
                   within(m["gain_rad_s"], gain, 0.10)
                   and within(m["tau_s"], tau, 0.10)
                   and abs(m["delay_s"] - delay) <= 0.002,
                   "gain %+.1f %%, tau %+.1f %%, delay %.1f ms, fit %.1f %%"
                   % (100 * (m["gain_rad_s"] / gain - 1),
                      100 * (m["tau_s"] / tau - 1), m["delay_s"] * 1e3,
                      m["fit_pct"]))


# --- 3. the columns -------------------------------------------------------------

LOG_C = os.path.join(HERE, "..", "src", "core", "flight", "ak_log.c")
# What log version 5 appends.
V5_TAIL = ["sup_state", "sup_reason", "shadow_roll", "shadow_pitch",
           "shadow_yaw"]


def firmware_columns():
    """The column line ak_log_write_header() prints, from its source."""
    with open(LOG_C) as handle:
        source = handle.read()
    start = source.index('out("time_ms,')
    end = source.index(");", start)
    text = "".join(re.findall(r'"((?:[^"\\]|\\.)*)"', source[start:end]))
    return text.replace("\\n", "").split(",")


def check_columns():
    print("the log's columns")
    columns = firmware_columns()
    needed = ["time_ms", "time_us", "state"]
    for axis in sysid.AXES:
        needed += [sysid.torque_column(axis), sysid.gyro_column(axis, False),
                   sysid.gyro_column(axis, True)]
    missing = [name for name in needed if name not in columns]
    expect("the firmware's log header has every column sysid reads", not missing,
           "missing %s" % missing if missing else "%d columns" % len(columns))
    expect("akproto.py writes the same columns as the console's dump",
           list(LOG_FIELDS) == columns)
    lines = synthetic_flight(8.0, 0.09, 0.012)
    base = sysid.identify(lines, axes=("roll",))["axes"]["roll"]
    extra = [name for name in V5_TAIL if name not in LOG_FIELDS]
    longer = [lines[0], ",".join([lines[1]] + extra)]
    longer += [line + ",0" * len(extra) for line in lines[2:]]
    m = sysid.identify(longer, axes=("roll",))["axes"]["roll"]
    expect("a version 5 log, with columns appended, gives the same model",
           m == base)


def main():
    check_synthetic()
    check_closed_loop()
    check_columns()
    print("sysid_check: %d checks, %d failed" % (CHECKS[0], len(FAILED)))
    return 1 if FAILED else 0


if __name__ == "__main__":
    sys.exit(main())
