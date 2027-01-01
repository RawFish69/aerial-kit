# IMU orientation check

A read-only web page for answering one question: *when I turn the real board, does the
screen turn the same way, and if not, whose fault is it?*

```bash
cd firmware
python3 tools/imu_orient/server.py            # finds the board; serves on :8765
# open http://127.0.0.1:8765 (--host 0.0.0.0 to look from another machine)
```

It needs the board's USB console free (close the configurator's USB connection first: Chrome's
Web Serial holds the port exclusively), `pyserial`, and three.js, which the page takes from
`apps/configurator/node_modules` (`npm ci` there once).

## What it shows

* **The real board**, in solid colour, worked out in the page from the chip's *raw* gyro and
  accelerometer (the firmware's alignment is undone first). It does not use the firmware's attitude.
* **What the firmware believes**, as an orange outline: its own roll/pitch/yaw, combined with the
  alignment it applies, drawn onto the same board. They coincide when the firmware is right.
* **The aircraft as the configurator draws it**, with the configurator's exact formula, so a
  backwards-looking configurator can be told apart from backwards numbers.
* **Three poses** (level, nose up, right side down). From them the page works out how the chip is
  mounted, the `align_*` values that turn its axes into forward/right/down, and checks the
  firmware's roll and pitch against what you physically did.

## What it sends

Three read-only requests: `status`, `sensor info` (IMU) and `param get` for the three `align_*`
rows. It never sets a parameter, saves, or touches an output. Fixes are printed as text to paste.

## Without a board

```bash
python3 tools/imu_orient/server.py --simulate                   # this firmware
python3 tools/imu_orient/server.py --simulate --sim-align 180,0,0
python3 tools/imu_orient/server.py --simulate --sim-wrong-sign   # the fault the page names
```

`GET /api/sim?pose=level|nose|right|spin` moves the pretend board.

## Tests

```bash
node --test firmware/tools/imu_orient/orient_math.test.mjs
python3 firmware/tools/imu_orient_check.py
```

They check the alignment matrix against `ak_align.c`, the mounting solver on all 24 square
mountings, the independent filter, and that the configurator's mesh matrix equals the contract's.
