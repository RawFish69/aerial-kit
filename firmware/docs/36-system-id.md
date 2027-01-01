# 36 - System identification

A per-axis model of the aircraft, from its own blackbox log.

    python3 tools/sysid.py flight.csv -o model.json
    python3 tools/sysid_check.py                      # against known plants

Neither needs a board. `sysid.py` is standard-library Python; the check also
imports the aerial-kit package for the column names.

## The model

Per axis, first order plus dead time from the controller's torque to the body
rate:

    tau * d(rate)/dt = gain * torque(t - delay) - rate

| Number | Unit | What it is |
| --- | --- | --- |
| `gain_rad_s` | rad/s per unit torque | the steady rate one unit of torque (the record's percent / 100) holds |
| `tau_s` | seconds | the lag: actuator and airframe together. The record cannot tell a slow servo from a heavy wing |
| `delay_s` | seconds | dead time, to a fraction of a row, plus the filter's delay with `--filtered` |

It is fitted by least squares on

    rate[k+1] = a * rate[k] + b0 * torque[k - d] + b1 * torque[k - d - 1]

for every whole `d` up to `--max-delay`, keeping the smallest residual. Then
`tau = -T / ln(a)`, `gain = (b0 + b1) / (1 - a)` and the delay is
`d + b1 / (b0 + b1)` rows. The second torque term covers a dead time that falls
between two rows.

## What it reads, and what it leaves out

The CSV that the console's `log` command dumps, or the one
`tools/akproto.py ... log FILE` pulls. Columns are read by name, so log versions
3, 4 and 5 all read. The rate is `gyro_*` unless `--filtered` asks for
`gyro_f*`. The clock is `time_us` when the record has it.

Left out: rows not armed and flying (`state` 1), rows where the axis' torque is
at the limit (`--sat`, 98 %), and the joins across a gap in time longer than
twice the median interval.

Refused, with the reason in the output: fewer than 200 usable rows; torque whose
standard deviation is under 0.02 of full scale; a fitted pole outside (0, 1).

## How good a model is

The model is simulated on the logged torque, starting from the logged rate at
each segment's first row and never corrected again:

    fit = 100 * (1 - |y - y_model| / |y - mean(y)|)

`fit_pct` scores the rows the model was fitted to. `holdout_fit_pct` fits the
first half of every segment and scores the second.

## What the check covers

`tools/sysid_check.py` runs synthetic open-loop logs (with the refusals), a
closed loop at 500 Hz logged at 250 Hz, and a comparison of the column names
with the ones `src/core/flight/ak_log.c` prints. The closed loop uses a PI rate
controller written in the check, **not the flight core**, so it tests the
estimator under feedback and says nothing about this firmware's control loop.

## Limits

- **Which log.** The fast ring holds 384 rows at 250 Hz, 1.5 seconds, which is
  enough on the check's plant. Pull it right after the manoeuvre. The long ring
  is 25 Hz, too coarse for a lag near 100 ms, and the 5 Hz flash log is no use.
- **A wing's gain changes with airspeed**, and the record carries no airspeed.
- **Mixer clipping is invisible.** When roll and pitch together saturate an
  elevon, the record's torque is not what reached the airframe.
- **Closed loop with a noisy gyro** biases the estimate by a few percent.
- **Yaw** is fitted only with `--axes roll,pitch,yaw`.
- No log from a real board has been read. Every check uses made-up plants.
