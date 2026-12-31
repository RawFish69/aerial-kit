# AK ESC design, first milestone

Status: host simulation only. No target, never run on a motor.

## Architecture

```
  captured DShot edges ─┐                      ┌─> bridge: leg states + duty
  comparator samples  ──┤                      ├─> comparator phase select
  one shot timer      ──┼──> ak_esc_t (core) ──┼─> one shot timer
  V / I / temperature ──┤                      └─> DShot reply levels
  1 kHz tick          ──┘
  hardware trip       ──>
```

The core is plain integer C11 with no allocation and no registers. The compiler
asks for `memcpy`, `memset` and libgcc's division helpers, which a port must
link. A port supplies the four outputs in `ak_esc_hal.h` and calls the
entry points in `ak_esc.h`. All entry points must run at one interrupt priority.

## State machine

| State | Bridge | Leaves when |
| --- | --- | --- |
| DISARMED | off | zero throttle for `arm_ms` with good supply, temperature and measurements → IDLE |
| IDLE | off | throttle ≥ 48 → ALIGN |
| ALIGN | driven | after `align_ms` (two steps, `align_duty`) → START |
| START | driven | `handover_crossings` consistent crossings → RUN; `start_timeout_ms` → retry |
| RUN | driven | zero throttle → IDLE; rotor lost → retry |
| RETRY_WAIT | off | after `restart_delay_ms` → ALIGN |
| FAULT | off | cause gone and zero throttle for `arm_ms` → IDLE |

Zero throttle returns any armed state to IDLE and clears the retry count.

## Commutation

Six sectors, each driving one phase with PWM, holding one low and floating the
third. The floating phase's back-EMF crosses the neutral in the middle of the
sector; commutation follows 30 degrees later, less `advance_deg` (a fixed
angle, 0 to 25).

A comparator sample counts only after a blanking time (a fifth of a sector in
RUN). A crossing is accepted when the phase has first been seen on the near
side and then `zc_samples` times in a row on the far side. The first condition
matters: just after commutation the winding current clamps the floating phase
to the far-side rail through a body diode.

**Start.** The field is stepped at a rising rate. Below `listen_erpm` the
comparator is ignored, because the back-EMF is smaller than the noise. Above
it, crossings pull the commutation forward, and a phase that reads steadily on
the far side (rotor ahead of the field) advances the field at once. Handover
needs `handover_crossings` in a row whose spacing agrees within a factor of two.

**Rotor lost.** In RUN the timer forces a commutation if no crossing arrives in
two sectors. Misses, and crossings outside half to double the expected spacing,
add to a score that good crossings pay down. A high score, four misses in a row
or a speed below `min_erpm` turns the bridge off. After `max_restarts` retries
the fault latches. The count clears after one second of running.

## Duty and current

Duty follows throttle between `min_duty` and `max_duty`, limited in rate each
way. Above `current_limit_ma` the duty ceiling is cut on every measurement.

**Braking.** While braking current exceeds `brake_limit_ma`, or the supply
exceeds `overvoltage_mv`, the duty stops falling. It may be given back, but
only while the motor is still losing speed, and never above the duty it was
last settled at, scaled down by the speed lost since. A commanded increase is
still followed. If the condition lasts `brake_fault_ms` without a break, the
bridge turns off and the fault latches: by then the reading is wrong, or
something outside is turning the motor. Turning off means no more braking, but
also no drive, including when a windmilling propeller is the cause.

This limits braking; it does not absorb energy. A supply that cannot take
current back can still rise, so the power stage needs its own margin.

## A stuck measurement

No single stuck reading can raise the duty above what the throttle asks for, or
above what the motor was already running at.

| Stuck reading | Effect |
| --- | --- |
| Current at zero, or any value inside both limits | **The software current limit and overcurrent trip are lost.** Only the hardware trip covers this. |
| Current high | Duty is cut, or the fault trips |
| Current negative beyond `brake_limit_ma` | Duty held within the bound above, then fault |
| Supply high | The same, then overvoltage fault; no arming |
| Supply low | Undervoltage fault; no arming |
| Supply at a normal value | Undervoltage and overvoltage protection are lost |
| Temperature high | Overtemperature fault |
| Temperature normal | Overtemperature protection is lost |

## Safety behaviour

The bridge is off after `ak_esc_init()`, in every non-driving state and on every
fault.

| Condition | Response |
| --- | --- |
| No valid frame for `signal_timeout_ms` | off, DISARMED |
| Supply below `undervoltage_mv` for `undervoltage_ms` | off, latched |
| Current at or above `overcurrent_ma` for two samples | off, latched |
| Braking current or supply over its limit for `brake_fault_ms` | off, latched |
| Temperature at or above `overtemp_c` | off, latched until below `overtemp_clear_c` |
| No measurements for `sense_timeout_ms` | off, latched |
| Port's hardware trip | off, latched |
| Rotor lost or never found, retries spent | off, latched |
| Rejected configuration | off, permanently |

A latched fault clears only by re-arming with zero throttle. Direction (DShot
commands 7, 8, 20, 21) and extended telemetry (13, 14) change only with the
motor stopped, the telemetry bit set and six identical frames.

## DShot

Frames arrive as 32 edge timestamps, so signal polarity does not matter.
Bidirectional mode expects the inverted checksum and answers every valid frame
with 21 levels at five quarters of the frame's bit rate. The eRPM value is the
period of one electrical revolution in microseconds as a 3-bit exponent and
9-bit mantissa, always normalised, which also keeps it distinct from extended
telemetry. Above 65 ms per revolution it reads as stopped.

## Timing budget

Arithmetic from the settings, not measurements on any MCU.

| Electrical speed | One sector | 30° | Comment |
| --- | --- | --- | --- |
| 1 200 eRPM (`min_erpm`) | 8.3 ms | 4.2 ms | |
| 100 000 eRPM | 100 µs | 50 µs | |
| 300 000 eRPM | 33 µs | 17 µs | 1 µs time step is 1.8° |
| 500 000 eRPM (`max_erpm`) | 20 µs | 10 µs | |

- Comparator samples: several are needed in the clean part of each sector. The
  tests sample every 2 µs, and every 21 µs (once per 48 kHz PWM period) only at
  low throttle. High speed needs sampling much faster than the PWM, or a
  comparator edge interrupt with the port doing the confirmation.
- Timer to bridge update: the delay adds directly to commutation angle; aim
  under 2 µs.
- DShot600 frame: 27 µs, and the reply starts about 30 µs after it, so decode
  and reply encoding must finish inside that gap.
- Code size for Cortex-M0+ (`make size`, `-Os`): about 4.1 KB of text, no static
  data; one `ak_esc_t` is 292 bytes of RAM. Cycle counts are unknown
  until there is a target.

## What the MCU and power stage must provide

- Three complementary PWM pairs with hardware dead time and a hardware break
  input that disables all gates without software.
- Gate driver inputs that are off while the MCU is in reset or unprogrammed.
- An independent watchdog: if the core stops being called, the outputs must
  turn off. The core cannot do this for itself.
- Three back-EMF comparators or a fast ADC with a virtual neutral, sampled
  where the PWM makes the reading valid.
- A 1 MHz free running time base and a one shot compare.
- DShot input capture at 8 MHz or finer with DMA, and the same pin usable as a
  timed output for replies.
- Signed current sense (both directions), supply voltage and temperature.
- A hardware overcurrent trip. The software limits are too slow for a shorted
  winding, and they do nothing if the current reading sticks.

## Known gaps

- Restarting a motor that is still spinning goes through alignment, which
  brakes it. There is no catch-spinning.
- No demagnetisation-time adaptation, variable PWM frequency, braking mode or
  stored configuration.
- A duty falling much faster than the default can lose the rotor in the
  simulation; the retry logic then restarts it.
- The default `overvoltage_mv` (29 V) suits packs up to 6S. A lower voltage
  design needs its own value.
- The simulation has no switching effects, so blanking and filtering figures
  must be revisited on hardware.

## Later

Field oriented control, sinusoidal start, a bootloader with firmware update
over the signal wire, stored and host-editable configuration, speed dependent
advance, catch-spinning.

## References

- Brushless Whoop, "DSHOT - the missing handbook":
  <https://brushlesswhoop.com/dshot-and-bidirectional-dshot/> (frame, checksum,
  reply coding).
- The flight controller's decoder, `firmware/src/core/flight/ak_dshot_*.c`.
- Six-step sensorless commutation is textbook material; see Microchip AN857,
  "Brushless DC Motor Control Made Easy".

No code was taken from AM32, BLHeli or Bluejay.
