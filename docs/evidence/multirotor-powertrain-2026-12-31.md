# Multirotor battery sag and motor faults, firmware in the loop (2026-12-31)

Simulation only. No hardware, and no flight-readiness claim. The firmware is the
one on `main` at 6badbfe, compiled unmodified by `sim_py/fc_sil`; an estimator
change under way on another branch is not included.

Reproduce:

```bash
python3 examples/quadrotor/powertrain_fc_sil.py --airframe fpv_quad_5in
```

```bash
python3 examples/quadrotor/powertrain_fc_sil.py --airframe swarm_quad
```

Run with MuJoCo 4.2.0, NumPy 2.6.0, Python 3.12.3. Every battery and ESC
parameter is **assumed** (see the specs' `battery` and `powertrain` sections).
The firmware was given the plant's true velocity, altitude and track.

## Full throttle against charge (model only, no firmware)

| charge | 5in: V / A / thrust:weight | swarm quad: V / A / thrust:weight |
|---|---|---|
| 100 % | 23.1 / 81 / 7.39 | 11.6 / 33 / 3.11 |
| 50 % | 21.3 / 69 / 6.26 | 10.7 / 28 / 2.63 |
| 20 % | 20.8 / 65 / 5.97 | 10.4 / 27 / 2.51 |
| 0 % | 18.5 / 52 / 4.73 | 9.3 / 21 / 1.98 |

## Velocity hold at zero climb, after taking off at each charge

Heights are from the moment zero climb was asked for, over the next 8 s.

| start charge | 5in: throttle / height lost | swarm quad: throttle / height lost |
|---|---|---|
| 100 % | 0.339 / 0.27 m | 0.531 / 0.12 m |
| 50 % | 0.372 / 0.28 m | 0.582 / 0.04 m |
| 20 % | 0.382 / 0.29 m | 0.598 / 0.06 m |
| 5 % | 0.414 / 0.35 m | 0.653 / 0.18 m |

The firmware's vertical integral takes up the extra throttle, so the climb rate
settles near zero at every charge. The 8 s window starts while the aircraft is
still braking from its 1.5 m/s climb, so these losses mix braking with sag.

## Fixed throttle (velocity hold off), at the full-charge hover throttle

Change in vertical speed over 1 s, measured from about 4 to 8 m up:

| start charge | 5in | swarm quad |
|---|---|---|
| 100 % | -0.09 m/s | -0.22 m/s |
| 50 % | -1.50 m/s | -1.44 m/s |
| 20 % | -1.86 m/s | -1.76 m/s |
| 5 % | -2.84 m/s | -2.64 m/s |

In angle mode the pilot has to supply what sag takes away.

## Compressed discharge in velocity hold

Capacity shrunk so the pack empties in about a minute. A real discharge is some
ten to twenty times slower.

| time | 5in: charge / V / throttle / height | swarm quad: charge / V / throttle / height |
|---|---|---|
| 5 s | 87 % / 24.4 / 0.348 / 2.86 m | 87 % / 12.1 / 0.545 / 2.81 m |
| 20 s | 60 % / 23.1 / 0.368 / 2.16 m | 60 % / 11.4 / 0.576 / 2.10 m |
| 40 s | 23 % / 22.4 / 0.379 / 1.25 m | 23 % / 11.1 / 0.595 / 1.18 m |
| 50 s | 4 % / 20.7 / 0.411 / 0.71 m | 4 % / 10.2 / 0.643 / 0.53 m |
| 55 s | 0 % / 19.7 / 0.431 / 0.40 m | 0 % / 9.7 / 0.676 / 0.11 m (on the ground) |

**The height drifts down about 0.045 m/s for the whole run.** The firmware's
velocity hold holds climb rate, not height, and does not integrate errors under
`AK_QUAD_CLIMB_DEADBAND` (0.05 m/s). The same drift (0.04 m/s) appears with the
default `rpm` model, so it is not caused by the new option. Once the pack is
low and the voltage falls fast, the sink briefly reaches 0.09 to 0.14 m/s.

## One motor (rear right) lost about 6 m up

| event | 5in: worst tilt / height lost | swarm quad: worst tilt / height lost |
|---|---|---|
| desync 0.05 s | 0.6° / 0.04 m | 1.0° / 0.05 m |
| desync 0.1 s | 2.0° / 0.10 m | 3.3° / 0.13 m |
| desync 0.2 s | 6.0° / 0.26 m | 16° / 0.32 m |
| desync 0.4 s | 27° / 0.70 m | 153° (flipped, recovered) / 2.5 m |
| desync 0.8 s | 171° / hit the ground after 1.3 s | 155° / hit the ground after 1.3 s |
| stopped | 168° / hit the ground after 1.3 s | 155° / hit the ground after 1.4 s |

The firmware stayed in its flying state throughout, including after impact: this
loop gives it no motor telemetry and it has no other way to notice. The
recovery limits depend directly on the assumed coast and spin-up figures and on
the starting height; treat the trend as the result, not the milliseconds.

## Checks

`sim_py/tests/test_powertrain.py`: energy, charge and current balance;
monotonic sag; current and slew limits; stop and desync; refusal of bad
settings; a default-model trajectory recorded from `main` before the change;
and the firmware adding throttle on a low pack.
