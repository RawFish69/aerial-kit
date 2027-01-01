# Fly the simulator with your transmitter

`ak fly` opens a live MuJoCo window and flies it from an RC transmitter plugged
in over USB, or from the keyboard. No ROS. The joystick reader is Linux only;
the keyboard works wherever MuJoCo does.

## Set up once

From a source checkout (the flight-controller firmware is compiled from it, so
you also need a C compiler):

```bash
pip install -e ".[fly]"
```

An installed wheel has no firmware sources. It flies the multirotors with the
simulator's own modes and the wings with direct sticks, and says so.
`micro_lr_quad` needs the checkout: its model file is not in the package.

## 1. Put the radio in USB joystick mode

These notes are for EdgeTX (RadioMaster and others).

1. Connect the radio's **data** USB port to the computer with a data cable.
2. Choose **Joystick** when the radio asks. To stop it asking, set
   *Radio settings → USB mode → Joystick*.
3. Switch the model's internal and external RF modules **off**. EdgeTX then runs
   its mixer at 1000 Hz in joystick mode, and nothing is transmitted.
4. In the model's mixer put the sticks on CH1–CH4 as **AETR**, the arm switch on
   **CH5** and a flight-mode switch on **CH6**. That is the usual ELRS layout.

EdgeTX has two joystick modes (*Model → USB joystick*). **Classic**, the
default, sends CH1–CH8 as eight axes and CH9–CH32 as 24 buttons. **Advanced**
lets each channel be an axis, a button or nothing, in any combination.
Calibration works with either, because it detects what moves. After changing
anything there, press *Apply changes*, then unplug and replug the cable.

## 2. Check and calibrate

```bash
ak joystick list
```

```bash
ak joystick calibrate
```

Move one thing at a time as it asks and press Enter after each step. It records
which control is which, its direction, range and centre, the arm switch, the
mode switch and (optionally) a reset switch. The result is saved per device in
`~/.config/aerial-kit/joystick/`.

```bash
ak joystick monitor
```

Stick right, forward (up) and yaw right should read positive; throttle should
read 0 % at the bottom and 100 % at the top.

An EdgeTX radio that has not been calibrated flies with the AETR defaults above,
and the screen says `UNCALIBRATED default`. Other devices must be calibrated.

`--deadband` (default 0.01) and `--expo` (default 0) can be given to
`calibrate` or to `fly`. Rates are the flight controller's own.

## 3. Fly

```bash
ak fly --airframe fpv_quad_5in --joystick
```

Arm with the throttle down. Flip the mode switch for angle (self-level) or acro.

| `--airframe` | Flown by (default) | Also |
|---|---|---|
| `fpv_quad_5in`, `micro_lr_quad`, `swarm_quad` | AK firmware: angle, acro | `--controller builtin` |
| `research_hex`, `research_octo` | simulator modes: angle, velocity (mid switch), acro | |
| `twin_wing`, `single_wing` | AK firmware: angle, acro | `--controller direct` |

On the firmware the throttle stick is raw motor throttle, as on the aircraft:
`fpv_quad_5in` hovers near 34 %, `swarm_quad` near 52 %, `micro_lr_quad` near
58 %. In the simulator's angle and velocity modes the throttle is a climb rate
(middle holds height). A wing starts held in the hand 30 m up: arm, then raise
the throttle above 30 % to throw it.

| Key | |
|---|---|
| `R` | reset to a fresh, disarmed aircraft (also after a crash) |
| `C` | swap the chase and onboard views |
| `P` / `H` / `Esc` | pause / hide help / quit |

The coloured posts are scenery; you fly through them.

### Keyboard

Used when no joystick is found, or with `--keyboard`. `Enter` is the arm switch,
`M` the mode switch, `Space`/`Shift` move the throttle (it stays where you leave
it), `W`/`S` pitch, `A`/`D` roll, `Q`/`E` yaw, `X` centres the sticks. On a
quad with the firmware the middle of the keyboard throttle is hover thrust.

## Safety behaviour

The same rules as a real setup:

- It starts disarmed. It arms only after the arm switch has been seen **off**,
  then switched on with the throttle below 5 %.
- Unplugging the radio, or an EdgeTX radio that stops sending, is a **lost radio
  link**. No stick position is held: the firmware runs its own failsafe (a quad
  stops its motors, a wing circles down). Without firmware, a quad stops its
  motors and a wing cuts its motor and holds trim.
- When the radio comes back, turn the arm switch off and the throttle down
  before it will arm again.

A radio that stays plugged in but stops sending is noticed by watching its USB
transfer count, which only works for devices that report continuously, as EdgeTX
does. For other joysticks only unplugging is detected. `ak joystick` and `ak fly`
open the device read-only.

`ak teleop` and the ROS 2 teleop nodes do not read joysticks.

## When it does not work

| Symptom | Fix |
|---|---|
| `ak joystick list` finds nothing | The radio is in **Storage** or **Serial** mode, or the cable only charges. Unplug, replug, choose **Joystick**. `lsusb` should show `1209:4f54`. |
| `no permission` | Log in on the computer's own desktop (udev grants joysticks to that user), not only over SSH. Otherwise run `sudo usermod -aG input $USER` and log in again. |
| `waiting for the radio (move a stick)` | Linux has not received a report yet. Move a stick. |
| Sticks control the wrong things | Channel order is not AETR, or advanced mode remapped it: run `ak joystick calibrate`. |
| One channel works backwards | Calibrate again and move in the direction asked **first** (right, forward, up). |
| `the saved calibration no longer fits` | The joystick layout changed on the radio. Calibrate again. |
| `NOT ARMING: turn the arm switch OFF first` | Switch off, then on. |
| `NOT ARMING: throttle not low` | Pull the throttle right down. If `monitor` shows more than 5 % at the bottom, calibrate again (check throttle trim). |
| The arm switch does nothing | The radio's model does not send it. Put the switch on a channel and calibrate. |
| `SLOW` next to `sim` | The computer cannot keep up, so time runs slow. Close other work, try `--loop-hz 500` (firmware) or `--no-shadows`. |
| No window can be opened | `ak fly` needs a desktop session. `--headless --seconds N` runs without one. |

## Tests

`sim_py/tests/test_joystick.py` and `test_fly.py` use a simulated radio and need
no hardware or display. `AK_TEST_UINPUT=1` also runs the reader against a virtual
joystick made by the kernel (needs write access to `/dev/uinput`).
