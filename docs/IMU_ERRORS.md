# IMU errors in the firmware-in-the-loop simulation

`aerial_kit/dynamics/imu_errors.py` adds noise, bias, slow bias drift and motor
vibration to what the flight firmware reads. It is opt-in: without it, and with
every term zero, the loop gets the clean IMU as before.

```python
from aerial_kit.dynamics.imu_errors import ImuErrorParams
from sim_py.fc_sil import FirmwareInTheLoop, WingFirmwareInTheLoop

params = ImuErrorParams.assumed_mems(vibration_accel_g=2.0, vibration_gyro_dps=40.0)
quad = FirmwareInTheLoop("fpv_quad_5in", imu_errors=params, imu_seed=0)
wing = WingFirmwareInTheLoop("twin_wing", imu_errors=params, imu_seed=0)
```

The same seed, settings and flight give the same samples. `gyro_noise_dps` and
`accel_noise_g` are the same terms, in the same units, as in `ActuatorPlant`.
`ActuatorPlant` has no bias or vibration.

## Terms and values

Every term defaults to **zero**. `assumed_mems()` gives the starting values
below. **None was measured on this aircraft.** The ICM-42688-P datasheet was not
checked against them (TDK's site was down for maintenance on 2026-12-31), so
read them as orders of magnitude.

| setting | `assumed_mems()` | source |
|---|---|---|
| `gyro_noise_dps` | 0.07 per sample | assumption |
| `accel_noise_g` | 0.002 per sample | assumption |
| `gyro_bias_dps` | 0.5, -0.5, 0.5 | assumption; the size `firmware/tools/host/drift_sil.py` uses by default |
| `accel_bias_g` | 0.02, -0.02, 0.02 | assumption |
| `gyro_bias_walk_dps` | 0.005 per √s | assumption, no measurement |
| `accel_bias_walk_g` | 0.0001 per √s | assumption, no measurement |
| `vibration_accel_g`, `vibration_gyro_dps` | 0 | no measurement; set a level |
| `harmonics` (1x, 2x, 3x) | 1, 0.5, 0.25 | assumption, no measurement |
| `axial_ratio` | 0.5 | assumption, no measurement |
| amplitude against motor speed | speed² | the centrifugal force of an imbalance; the frame's response is not modelled |
| `antialias_hz` | none | assumption: the worst case |
| `accel_range_g`, `gyro_range_dps` | 16, 2000 | what the firmware's ICM-42688 driver configures |

A published yardstick for accelerometer vibration is ArduPilot's: below
30 m/s² is normally acceptable, and above 60 m/s² nearly always causes position
or altitude hold problems
([Measuring Vibration](https://ardupilot.org/copter/docs/common-measuring-vibration.html)).
Its VIBE figure is a filtered standard deviation per axis; `vibration_rms` here
is the RMS length of the added vector, so the two are close in kind, not equal.

## Sampling and aliasing

Rotor tones reach several hundred hertz (the 5-inch quad turns 525 Hz at full
speed; 3x at hover is about 530 Hz) and the flight loop samples at 1 kHz. Each
tone's phase is integrated at the motor's frequency and read at the sample
instant, so anything above 500 Hz folds back, as in a part with no filter before
its sampler. `antialias_hz` scales each tone by a second-order Butterworth
magnitude at its true frequency first. White noise is not filtered.

The firmware's ICM-42688 driver asks for the low-latency filter setting. What
bandwidth a real board then has was not established here.

## Not modelled

Vibration rectification in the sensor (a DC shift that grows with vibration),
structural resonances, temperature, scale-factor and cross-axis error,
quantisation, sample-clock jitter and drift against the loop, and delay.
Vibration is added to the sensor only and does not move the airframe.

Measured results: [`evidence/imu-vibration-2026-12-31.md`](evidence/imu-vibration-2026-12-31.md).
