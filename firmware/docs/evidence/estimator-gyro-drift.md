# Attitude drift with a biased gyro, armed

Date: 2026-12-31. Simulation only; no hardware result and no flight-readiness
claim. Follows `estimator-quad-accel-2026-11-18.txt`.

## The problem, reproduced

Armed, the estimator integrated the gyro and nothing else. With 0.5 deg/s of
bias on every axis, appearing at arming, on the firmware before this change
(MuJoCo, a pilot holding station or height from the true state):

| case | end | roll/pitch error at the end |
|---|---|---|
| quad hover | ground at 109 s | 67 deg peak |
| quad manoeuvring at 4 m/s | ground at 110 s | 67 deg peak |
| twin wing | ground at 76 s | 34 deg peak |
| single wing | ground at 81 s | 34 deg peak |

With no bias all four stayed within 0.2 deg.

## What changed

Disarmed levelling is as before, plus it now learns roll and pitch gyro bias
while the aircraft rests. Armed (`ak_estimator.c`):

- the accelerometer corrects with a 10 s time constant and learns the bias,
  on an error limited to 5 deg, so a false "down" moves the attitude at
  0.5 deg/s plus a slow walk of the bias;
- only when the low-passed specific force is within 0.1 g of 1 g and the rate
  is below 10 deg/s;
- multirotor: not while turning faster than 3 deg/s about the vertical;
- fixed wing: the turn's `omega x V` is subtracted, with the GPS air speed or,
  without one, an assumed 20 m/s (since made the parameter `wing_cruise_mps`,
  default 20 - see the last section);
- fixed wing: nothing for 15 s after the motors come up, because a wing that
  is still gaining speed reads nose-up.

No parameter was added. A gyro calibration that changes resets the learned
bias (`main.c`).

## After

`python3 firmware/tools/host/drift_sil.py <scenario> --bias <dps> [--onset boot] [--gps]`,
300 s each, none reached the ground. "worst" is the largest roll or pitch
error in the flight, degrees. "arm": bias appears at arming, nothing learned
beforehand. "boot": present from power-up.

| scenario | no bias | 0.5 boot | 0.5 arm | 1.0 arm |
|---|---|---|---|---|
| quad hover | 0.0 | 0.3 | 2.8 | 9.2 |
| quad manoeuvre | 1.0 | 1.3 | 3.9 | 10.2 |
| twin wing, no GPS | 9.8 | 10.8 | 12.1 | 25.2 |
| single wing, no GPS | 4.1 | 3.5 | 9.6 | 23.7 |
| twin wing, GPS | 2.4 | 3.4 | 9.2 | 23.3 |
| single wing, GPS | 0.4 | 1.9 | 9.7 | 23.0 |

RMS error over the last 30 s was at most 0.8 deg for the quad, 3.4 deg for a
wing with GPS or the single wing, and 6.5 deg for the twin wing without GPS.

`make -C firmware check-estimator` runs the same estimator against a small
plant with vibration noise: 10 minutes at 0.5 and 1 deg/s of bias peak at 7.5
and 13.5 deg (gyro only: 65 deg within 2 minutes).

## What this costs, and what it does not do

- A wing without GPS is **worse than before when the gyro has no bias**: up to
  10 deg where it was 0.2. The simulated twin holds a sideslip and flies at
  33-38 m/s against the assumed 20. Setting `wing_cruise_mps` addresses the
  speed part of this: see the last section.
- The large wing figures at "1.0 arm" are the 15 s hold plus the time to learn
  the bias.
- Yaw bias is not observable from the accelerometer. On a wing it also enters
  the turn compensation: 1 deg/s at 20 m/s reads as about 2 deg of bank.
- A multirotor held in a long acceleration still has its estimate pulled: about
  3 to 4 deg in 5 s at 17.5 deg in the host test.
- The multirotor does not use GPS acceleration, which would remove most of
  that. It is the natural next step.
- The gates were not tried against recorded vibration from a real airframe.
  Heavy vibration that biases the accelerometer would bias the attitude, and
  one that keeps it outside 0.1 g of 1 g would switch the correction off.

## The assumed air speed of a wing without GPS (`wing_cruise_mps`)

Added 2026-12-31. Simulation only. The 20 m/s above is now a stored parameter for
each aircraft (5 to 60 m/s, default 20). No real aircraft's cruise speed has been
measured, so none is set anywhere.

`python3 firmware/tools/host/drift_sil.py <wing> --bias <dps> [--cruise <m/s>]`,
300 s each, no GPS, bias appearing at arming, no wind. The simulated twin flies
at 36.9 m/s on average (5-95 %: 33 to 39) and the single at 25.0 m/s. "Right"
is that speed rounded; "low" and "high" are about 30 % either side of it. Worst
roll or pitch error, degrees; none reached the ground.

| twin wing, assumed speed | no bias | 0.1 deg/s | 0.5 deg/s |
|---|---|---|---|
| 20 (default, 46 % low) | 9.8 | 10.1 | 12.1 |
| 37 (right) | 2.2 | 2.3 | 8.9 |
| 26 (low) | 8.7 | 8.7 | 9.1 |
| 48 (high) | 6.7 | 7.1 | 8.7 |

| single wing, assumed speed | no bias | 0.1 deg/s | 0.5 deg/s |
|---|---|---|---|
| 20 (default, 20 % low) | 4.1 | 4.1 | 9.6 |
| 25 (right) | 0.4 | 1.6 | 9.4 |
| 17.5 (low) | 5.6 | 5.2 | 9.6 |
| 32.5 (high) | 5.4 | 5.6 | 9.3 |

RMS error over the last 30 s:

| assumed speed | no bias | 0.1 deg/s | 0.5 deg/s |
|---|---|---|---|
| twin, 20 (default) | 5.7 | 5.8 | 6.3 |
| twin, 37 (right) | 1.6 | 1.8 | 2.4 |
| single, 20 (default) | 2.4 | 2.4 | 2.5 |
| single, 25 (right) | 0.2 | 0.3 | 0.9 |

- The right speed helps on both wings at no bias and at 0.1 deg/s.
- At 0.5 deg/s it barely changes the single wing's worst error (9.6 to 9.4) and
  only partly the twin's (12.1 to 8.9). Except for the twin at the default, the
  worst is in the first 30 s, while a bias that appeared at arming is still
  being learned, and the speed has no part in that. Later error is much smaller
  with the right speed.
- **A wrong value can be worse than leaving the default.** On the single wing,
  30 % off either way gave 5.2 to 5.6 deg at 0 and 0.1 deg/s against 4.1 at 20,
  which happens to be closer to its speed. On the twin, where 20 is far off, both 30 % errors still
  beat it. So set it from a measurement
  ([06-console.md](../06-console.md)), not from a guess or a stall speed.
- The twin keeps about 2 deg with the right speed and a clean gyro. It holds a
  sideslip, which one forward speed does not describe; that this is the cause
  has not been isolated.
