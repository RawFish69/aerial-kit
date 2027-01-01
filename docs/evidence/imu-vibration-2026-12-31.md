# Attitude error against IMU vibration, firmware in the loop (2026-12-31)

Simulation only: the unmodified `firmware/src/core` on MuJoCo airframes, with
the [IMU error model](../IMU_ERRORS.md). The firmware is that of commit
`18e3989`. Nothing here was measured on hardware.

## What was flown

- `quad` (fpv_quad_5in), `twin_wing`, `single_wing`; the wings also with a GPS
  velocity channel (`+gps`). 150 s per flight.
- A pilot that sees the true state: the quad holds position at 18 m, a wing
  flies 40 s straight and 20 s of 25 degree turn.
- Every flight has the assumed noise, bias and drift of `assumed_mems()`; the
  gyro bias appears at arming, so the boot calibration cannot remove it. Level 0
  therefore is "no vibration", not "perfect IMU".
- A level is the target RMS accelerometer vibration at nominal motor speed. The
  `in flight` column is what the flight actually saw, which is often higher.
  The gyro tone is 20 deg/s per g of accelerometer tone. **That ratio is an
  assumption with no measurement, and the results depend on it.**
- Each flight is flown twice: with the in-flight accelerometer correction, and
  with it held off (`akfc_hold_accel_correction`, a test instrument).
- Error is the larger of the roll and pitch errors of the firmware's estimate,
  in degrees: worst, then RMS in brackets. A crashed flight's figures cover only
  the time up to the crash.

## Summary

| airframe | does the correction still help? | notes |
|---|---|---|
| single wing | yes, up to 100 m/s2 | 15 deg worst at 100, against 34 with it off (one seed) |
| quad | yes up to 30; unclear from 60 | at 30 it helps in all three seeds, but the worst error is 18 to 44 deg against 4.5 at level 0. At 60 it is better in two seeds and worse in one (94 against 79), and the error is too large to fly in any of them |
| twin wing | yes up to 30; unclear from 60 | unchanged up to 30. At 60: two seeds are bad with or without it (63 against 70, 53 against 53) and one is good only with it (17 against 189) |

No level was found where the correction reliably made things worse.

With the gyro tone removed, accelerometer vibration alone left the error
unchanged up to 60 m/s2 on all three airframes. At 100 the quad was no better
than with the correction off, and the twin wing still crashed (later than with
it off). So, in seed 0, most of the loss above comes from the gyro tone, not from the
accelerometer the correction relies on.

## Seed 0, all levels

| case | variant | level m/s2 | in flight m/s2 | correction on: worst (rms) deg | change from level 0 | correction off: worst (rms) deg |
|---|---|---|---|---|---|---|
| quad | base | 0 | 0.0 | 4.5 (1.9) | +0.0 | 79.2 (43.0), crashed 126 s |
| quad | base | 3 | 8.3 | 5.0 (2.0) | +0.5 | 79.0 (41.6), crashed 129 s |
| quad | base | 10 | 19.4 | 7.5 (2.9) | +2.9 | 79.6 (42.8), crashed 131 s |
| quad | base | 30 | 28.6 | 25.6 (17.3) | +21.1 | 68.1 (53.4) |
| quad | base | 60 | 99.3 | 34.4 (14.3) | +29.8 | 90.8 (46.6), crashed 92 s |
| quad | base | 100 | 185.8 | 45.4 (28.5) | +40.8 | 55.7 (35.4), crashed 135 s |
| twin_wing | base | 0 | 0.0 | 13.2 (8.4) | +0.0 | 38.0 (24.7), crashed 74 s |
| twin_wing | base | 3 | 5.2 | 12.7 (8.2) | -0.5 | 38.1 (24.7), crashed 74 s |
| twin_wing | base | 10 | 17.0 | 12.5 (8.5) | -0.7 | 39.2 (24.9), crashed 76 s |
| twin_wing | base | 30 | 42.4 | 12.6 (7.3) | -0.6 | 33.6 (20.6) |
| twin_wing | base | 60 | 81.5 | 63.5 (40.9), crashed 42 s | +50.3 | 70.3 (43.9), crashed 39 s |
| twin_wing | base | 100 | 121.1 | 64.8 (42.2), crashed 33 s | +51.6 | 64.8 (42.8), crashed 32 s |
| single_wing | base | 0 | 0.0 | 9.6 (4.4) | +0.0 | 34.5 (23.7), crashed 79 s |
| single_wing | base | 3 | 3.0 | 9.6 (4.4) | +0.0 | 34.5 (23.7), crashed 79 s |
| single_wing | base | 10 | 10.0 | 9.7 (4.4) | +0.0 | 34.4 (23.7), crashed 79 s |
| single_wing | base | 30 | 30.0 | 9.7 (4.6) | +0.1 | 34.4 (23.8), crashed 79 s |
| single_wing | base | 60 | 60.0 | 10.2 (5.1) | +0.6 | 34.1 (25.6) |
| single_wing | base | 100 | 99.9 | 15.3 (7.5) | +5.7 | 33.6 (26.2) |
| twin_wing+gps | base | 0 | 0.0 | 11.0 (4.8) | +0.0 | 40.8 (26.1), crashed 74 s |
| twin_wing+gps | base | 3 | 5.1 | 9.9 (4.1) | -1.1 | 38.1 (24.7), crashed 74 s |
| twin_wing+gps | base | 10 | 16.9 | 10.5 (4.4) | -0.5 | 39.1 (25.0), crashed 75 s |
| twin_wing+gps | base | 30 | 42.2 | 13.0 (5.2) | +2.1 | 33.7 (20.5) |
| twin_wing+gps | base | 60 | 80.0 | 65.8 (41.3), crashed 44 s | +54.8 | 74.6 (44.3), crashed 41 s |
| twin_wing+gps | base | 100 | 121.1 | 64.9 (42.8), crashed 32 s | +54.0 | 64.9 (42.9), crashed 32 s |
| single_wing+gps | base | 0 | 0.0 | 11.9 (4.4) | +0.0 | 36.9 (25.1), crashed 74 s |
| single_wing+gps | base | 3 | 3.0 | 9.4 (3.6) | -2.5 | 34.3 (23.7), crashed 79 s |
| single_wing+gps | base | 10 | 10.0 | 9.7 (3.7) | -2.3 | 34.4 (23.8), crashed 79 s |
| single_wing+gps | base | 30 | 30.0 | 9.7 (3.8) | -2.2 | 34.4 (23.8), crashed 79 s |
| single_wing+gps | base | 60 | 60.0 | 10.1 (4.5) | -1.8 | 34.0 (25.7) |
| single_wing+gps | base | 100 | 99.9 | 15.4 (7.2) | +3.5 | 33.7 (26.2) |

## Seeds 1 and 2

Seed 1:

| case | variant | level m/s2 | in flight m/s2 | correction on: worst (rms) deg | change from level 0 | correction off: worst (rms) deg |
|---|---|---|---|---|---|---|
| quad | base | 0 | 0.0 | 4.4 (1.9) | +0.0 | 79.3 (42.3), crashed 119 s |
| quad | base | 30 | 47.9 | 17.6 (10.0) | +13.2 | 87.4 (42.8), crashed 58 s |
| quad | base | 60 | 172.2 | 75.2 (49.8), crashed 144 s | +70.8 | 139.1 (54.1), crashed 78 s |
| twin_wing | base | 0 | 0.0 | 13.4 (8.5) | +0.0 | 38.2 (24.8), crashed 75 s |
| twin_wing | base | 30 | 54.5 | 15.1 (8.9) | +1.7 | 38.9 (27.1), crashed 69 s |
| twin_wing | base | 60 | 115.4 | 52.8 (35.7) | +39.4 | 52.8 (35.9) |

Seed 2:

| case | variant | level m/s2 | in flight m/s2 | correction on: worst (rms) deg | change from level 0 | correction off: worst (rms) deg |
|---|---|---|---|---|---|---|
| quad | base | 0 | 0.0 | 4.5 (1.9) | +0.0 | 78.9 (42.3), crashed 130 s |
| quad | base | 30 | 57.5 | 44.0 (28.5) | +39.6 | 85.6 (44.9), crashed 80 s |
| quad | base | 60 | 153.8 | 94.3 (44.4), crashed 65 s | +89.9 | 79.4 (33.9), crashed 44 s |
| twin_wing | base | 0 | 0.0 | 13.7 (8.5) | +0.0 | 37.6 (24.3), crashed 77 s |
| twin_wing | base | 30 | 43.9 | 12.6 (7.3) | -1.1 | 40.1 (27.4), crashed 104 s |
| twin_wing | base | 60 | 109.9 | 16.9 (7.9) | +3.2 | 189.1 (74.0) |

The spread between seeds at 30 and 60 is large. Read the thresholds above as
rough, not as limits.

## Variants (seed 0)

- `accel_only`: no gyro tone.
- `antialias250`: a 250 Hz second-order magnitude filter before sampling.
- `near_dc`: **synthetic**, not a real motor. The 1x tone at nominal speed sits
  1 Hz from the sample rate and aliases to 1 Hz. `near_dc_accel` is the same
  without the gyro tone.

| case | variant | level m/s2 | in flight m/s2 | correction on: worst (rms) deg | correction off: worst (rms) deg |
|---|---|---|---|---|---|
| quad | antialias250 | 30 | 18.6 | 9.3 (6.8) | 77.6 (57.6), crashed 144 s |
| quad | near_dc | 30 | 60.5 | 50.7 (33.1) | 83.3 (39.2), crashed 140 s |
| twin_wing | antialias250 | 30 | 38.4 | 11.0 (7.3) | 34.5 (21.3) |
| twin_wing | near_dc | 30 | 45.4 | 48.4 (27.9), crashed 24 s | 48.4 (27.9), crashed 24 s |
| single_wing | antialias250 | 30 | 27.2 | 9.7 (4.6) | 34.4 (23.8), crashed 79 s |
| single_wing | near_dc | 30 | 29.8 | 54.1 (35.8), crashed 19 s | 54.1 (35.8), crashed 19 s |
| quad | accel_only | 30 | 51.1 | 4.6 (2.0) | 79.2 (43.0), crashed 126 s |
| quad | accel_only | 60 | 102.4 | 4.9 (2.1) | 79.2 (43.0), crashed 126 s |
| quad | accel_only | 100 | 251.3 | 80.9 (44.1), crashed 131 s | 79.2 (43.0), crashed 126 s |
| quad | near_dc_accel | 30 | 37.5 | 28.0 (19.3) | 79.2 (43.0), crashed 126 s |
| quad | near_dc_accel | 60 | 99.7 | 46.0 (24.4) | 79.2 (43.0), crashed 126 s |
| quad | near_dc_accel | 100 | 136.5 | 36.0 (23.7) | 79.2 (43.0), crashed 126 s |
| twin_wing | accel_only | 30 | 52.2 | 12.4 (8.2) | 38.0 (24.7), crashed 74 s |
| twin_wing | accel_only | 60 | 104.5 | 12.7 (8.6) | 38.0 (24.7), crashed 74 s |
| twin_wing | accel_only | 100 | 158.5 | 30.4 (14.6), crashed 90 s | 38.0 (24.7), crashed 74 s |
| twin_wing | near_dc_accel | 30 | 51.8 | 13.7 (9.3) | 38.0 (24.7), crashed 74 s |
| twin_wing | near_dc_accel | 60 | 103.5 | 13.8 (10.4) | 38.0 (24.7), crashed 74 s |
| twin_wing | near_dc_accel | 100 | 151.1 | 30.0 (17.1), crashed 87 s | 38.0 (24.7), crashed 74 s |
| single_wing | accel_only | 30 | 30.0 | 9.6 (4.4) | 34.5 (23.7), crashed 79 s |
| single_wing | accel_only | 60 | 60.0 | 9.6 (4.4) | 34.5 (23.7), crashed 79 s |
| single_wing | accel_only | 100 | 99.9 | 9.7 (4.6) | 34.5 (23.7), crashed 79 s |
| single_wing | near_dc_accel | 30 | 30.0 | 34.5 (23.7), crashed 79 s | 34.5 (23.7), crashed 79 s |
| single_wing | near_dc_accel | 60 | 60.0 | 34.5 (23.7), crashed 79 s | 34.5 (23.7), crashed 79 s |
| single_wing | near_dc_accel | 100 | 100.0 | 34.5 (23.7), crashed 79 s | 34.5 (23.7), crashed 79 s |

On the single wing, `near_dc_accel` gave the same figures as the correction held
off at every level, so the correction did nothing; its gates rejecting the
accelerometer is the likely reason.

## Reproduce

Needs MuJoCo and a C compiler. The first command took about an hour at two
flights at once on an 8-core machine.

```bash
python3 examples/quadrotor/imu_vibration_fc_sil.py --jobs 2
python3 examples/quadrotor/imu_vibration_fc_sil.py --jobs 2 --cases quad twin_wing single_wing \
    --levels --variants accel_only near_dc_accel --variant-level 30 60 100
python3 examples/quadrotor/imu_vibration_fc_sil.py --jobs 2 --cases quad twin_wing \
    --levels 0 30 60 --variants --seed 1   # and --seed 2
```

## Not tested

- Any real IMU, airframe or vibration measurement; the board's filter bandwidth.
- A gyro tone without the accelerometer tone, and other gyro-to-accel ratios.
- Why the gyro tone does its damage (estimate, rate loop, or both).
- `micro_lr_quad`, wind, and seeds beyond the three above.
- Rectification, resonance, temperature and the other items the model omits.
