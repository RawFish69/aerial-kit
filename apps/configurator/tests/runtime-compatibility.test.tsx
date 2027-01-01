import { render, screen } from '@testing-library/react';
import { readFileSync, readdirSync } from 'node:fs';
import { join } from 'node:path';
import { describe, expect, it } from 'vitest';

import { Sensor, SensorStatus } from '../src/protocol/constants';
import { parseStatus, parseTelemetry } from '../src/protocol/messages';
import type { LogRecord } from '../src/protocol/messages';
import type { LiveView } from '../src/session/types';
import { SensorsPanel } from '../src/ui/panels';
import { motorLevel } from '../src/ui/units';
import { SERIES } from '../src/ui/views/Blackbox';
import { OutputsView } from '../src/ui/views/Controls';

/**
 * The wire facts this app must not re-learn: one case per thing it has already
 * got wrong once, so that getting it wrong again fails the suite.
 *
 * Both of these were live in this tree and neither had a test, which is why
 * they survived — the tests that existed checked the *shape* of a reading and
 * not its *units*.
 *
 * The name is the public repository's, which grew a file of this name when the
 * same two faults were found there. **Its `PERF` cases are deliberately
 * absent.** This app does not read `PERF`, and says so and says why in
 * `src/protocol/features.ts` and `src/protocol/constants.ts`; a test that
 * decoded it would be testing a parser this tree does not have.
 */

/**
 * A STATUS body: four bytes of state, three i16 tenths of a degree, two i32
 * e-7 degrees, then one byte per motor. 22 bytes, which is exactly what
 * `parseStatus` reads.
 */
function statusBody(motors: readonly number[]): Uint8Array {
  const bytes = new Uint8Array(22);
  const view = new DataView(bytes.buffer);
  bytes[1] = 1; /* link live */
  view.setInt16(4, -123, true); /* roll, tenths of a degree */
  view.setInt32(12, -345678901, true); /* latitude, e-7 degrees */
  motors.forEach((value, index) => {
    bytes[18 + index] = value;
  });
  return bytes;
}

/**
 * Does this line of source do arithmetic on a single motor's value?
 *
 * An element access or a map, plus a division or a `Math.` call. Deliberately
 * narrow: `status.motors.join(' · ')` and `motors={snapshot.motors}` both
 * mention motors and neither is a conversion.
 */
function convertsAMotor(line: string): boolean {
  return /motors\s*\[[^\]]*\]|motors\s*\.\s*map\b/.test(line) && /\/|\bMath\./.test(line);
}

describe('the wire as the firmware writes it', () => {
  it('carries a motor output as the 0-254 byte the flight core scales to', () => {
    // The firmware writes `motor[i] * 254.0f + 0.5f`, clamped at 254
    // (`src/core/main.c`). A screen that divides this by 1000 draws full scale
    // as 25%, which is what the outputs map did until 2026-10-07.
    const status = parseStatus(statusBody([254, 0, 0, 0]));
    expect(status.motors).toEqual([254, 0, 0, 0]);

    const live: LiveView = {
      status,
      telemetry: null,
      armed: 'disarmed',
      lastSeenMs: 0,
      stale: false,
    };
    render(<OutputsView live={live} airframe={0} onWatch={() => {}} />);

    // Full scale is 100%. The old arithmetic renders the same byte as 25%,
    // so the second line is the half that fails if the fix is reverted.
    // The map and the bars both print the level.
    expect(screen.getAllByText('100%').length).toBeGreaterThan(0);
    expect(screen.queryByText('25%')).toBeNull();
  });

  it('reads the telemetry uptime unsigned, because the board sends a u32', () => {
    // `ak_proto_telemetry_frame` takes a `uint32_t now_ms`, and
    // `docs/16-protocol.md` spells the field `u32 uptime_ms`. Read as signed it
    // goes negative after 2^31 ms — about 24.8 days of uptime — and every screen
    // showing it would report an aircraft three weeks into a flight as one
    // whose clock has run backwards.
    const bytes = new Uint8Array(26);
    new DataView(bytes.buffer).setUint32(0, 0xf1234567, true);
    bytes.set(statusBody([0, 0, 0, 0]), 4);

    expect(parseTelemetry(bytes).uptimeMs).toBe(0xf1234567);
    expect(parseTelemetry(bytes).uptimeMs).toBeGreaterThan(0);
  });

  it('carries the gyro bias in degrees per second, not radians', () => {
    // `proto_sensor_state` sends `gyro_bias_dps[i] * 1000.0f`, and the console
    // prints the same array as `"gyro bias: %d %d %d mdps"` (`main.c`). The
    // number is milli-*degrees*, so the screen must say so: a bias of 30 °/s
    // divided by 57.3 is a plausible-looking 0.52, and the Sensors tab called it
    // "rad/s" until 2026-10-07.
    render(
      <SensorsPanel
        sensors={{
          answers: {
            [Sensor.IMU]: {
              status: SensorStatus.OK,
              topic: Sensor.IMU,
              topicName: 'imu',
              present: true,
              body: {
                topic: Sensor.IMU,
                driver: 'bno055',
                absent: 0,
                absentReason: null,
                whoami: 0xa0,
                accel: [0, 0, 1000],
                gyro: [0, 0, 0],
                align: [0, 0, 0],
                gyroBias: [30000, -1500, 0], /* 30.000, -1.500 degrees per second */
                samples: 1234,
                errors: 0,
              },
            },
          },
          error: null,
          atMs: 0,
          watching: false,
          rounds: 1,
          failed: 0,
        }}
        nowMs={0}
        busy={false}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );

    // The `<dd>` beside the term, not the whole list: the rotation row above it
    // prints "rad/s" per axis and is right to, so a negative assertion on the
    // list would pass for the wrong reason.
    const row = screen.getByText('gyro bias').nextElementSibling as HTMLElement;
    expect(row.textContent).toContain('30.0000');
    expect(row.textContent).toContain('-1.5000');
    expect(row.textContent).toContain('°/s');
    expect(row.textContent).not.toContain('rad/s');
  });

  it('reads the accelerometer row as the airframe’s axes, which is what the board sends', () => {
    // The board applies `ak_align_apply` before the sample reaches the wire
    // (`main.c` reads the aligned global), so the numbers are in the airframe's
    // frame and the alignment row below them has *already* been applied. The row
    // said "the board's own frame" until 2026-10-07, which reads as "these still
    // need the alignment applied" and would make a person doubt a correct board.
    render(
      <SensorsPanel
        sensors={{
          answers: {
            [Sensor.IMU]: {
              status: SensorStatus.OK,
              topic: Sensor.IMU,
              topicName: 'imu',
              present: true,
              body: {
                topic: Sensor.IMU,
                driver: 'bno055',
                absent: 0,
                absentReason: null,
                whoami: 0xa0,
                accel: [0, 0, 1000],
                gyro: [0, 0, 0],
                align: [0, 0, 90], /* a real alignment, so "already applied" is not vacuous */
                gyroBias: [0, 0, 0],
                samples: 1234,
                errors: 0,
              },
            },
          },
          error: null,
          atMs: 0,
          watching: false,
          rounds: 1,
          failed: 0,
        }}
        nowMs={0}
        busy={false}
        onWatch={() => {}}
        onRead={() => {}}
      />,
    );

    const row = screen.getByText('acceleration').nextElementSibling as HTMLElement;
    expect(row.textContent).toContain('already applied');
    expect(row.textContent).toContain('airframe');
    expect(row.textContent).not.toContain("board's own frame");
  });
});

describe('one conversion, one implementation', () => {
  /**
   * The fault this file exists for was not arithmetic — it was *duplication*.
   * The STATUS motor byte was divided by 1000, correctly, in the Controls tab;
   * the same byte was divided by 1000, wrongly, in the 3D view; and the same
   * byte was called "thousandths" in the Blackbox tab. Three views, one number,
   * three scales, and the two that disagreed were each individually plausible.
   *
   * A test can pin one conversion's arithmetic. It cannot pin the *next* view
   * somebody writes from getting it wrong in a fresh way. What it can do is
   * refuse to let a second implementation exist: every file that reads a motor
   * byte either goes through the one helper, or is on the list below with a
   * reason, and adding a file to that list is a deliberate act.
   */
  const UI = join(__dirname, '..', 'src', 'ui');

  /** Charts plot the raw byte on a wire-units axis, as they do for the gyro's
   *  raw counts; a chart is not a level and must not be normalised. */
  const RAW_BY_DESIGN: Readonly<Record<string, string>> = {
    'views/Blackbox.tsx': 'charts the stored byte on an axis in the record’s own units',
  };

  function sources(dir: string, prefix = ''): string[] {
    return readdirSync(dir, { withFileTypes: true }).flatMap((entry) => {
      const path = join(dir, entry.name);
      if (entry.isDirectory()) return sources(path, `${prefix}${entry.name}/`);
      return entry.name.endsWith('.tsx') || entry.name.endsWith('.ts') ? [`${prefix}${entry.name}`] : [];
    });
  }

  it('has the helper’s arithmetic right, at both ends and past them', () => {
    // Pinned against the firmware's own line: `motor[i] * 254.0f + 0.5f`,
    // clamped at 254. Full scale is 1, and it is not 0.254.
    expect(motorLevel(254)).toBe(1);
    expect(motorLevel(0)).toBe(0);
    expect(motorLevel(127)).toBeCloseTo(0.5, 2);
    // A byte cannot exceed 254, but a caller passing a decoded number must not
    // produce a prop that spins faster than full or backwards.
    expect(motorLevel(1000)).toBe(1);
    expect(motorLevel(-5)).toBe(0);
  });

  it('lets no second view convert a motor byte its own way', () => {
    // The needle is *arithmetic on one motor*: an element access (`motors[i]`,
    // the shape both historical faults took) or a map, together with a division
    // or a `Math.` call on the same line. Merely mentioning the array — passing
    // it to a view, or joining it for display — is not a conversion and must not
    // be flagged, or the list below would grow until nobody read it.
    //
    // And the line must go *through the helper*. Checking only that the file
    // imports it is not enough: the fault this file is named for can come back
    // as an inline `/1000` in a file whose import line is still sitting at the
    // top, which is exactly how it looked the first time.
    const offenders: string[] = [];
    for (const file of sources(UI)) {
      if (file === 'units.ts') continue;
      if (file in RAW_BY_DESIGN) continue;
      const text = readFileSync(join(UI, file), 'utf8');
      const bad = text
        .split('\n')
        .filter((line) => {
          const code = line.trimStart();
          return !code.startsWith('*') && !code.startsWith('//');
        })
        .filter((line) => convertsAMotor(line) && !line.includes('motorLevel('));
      if (bad.length > 0) offenders.push(`${file}: ${bad[0]!.trim()}`);
    }
    expect(offenders).toEqual([]);
  });

  it('would catch the two faults it exists for, if either came back', () => {
    // The guard above is only worth having if it fires. Both of the lines this
    // file is named for are tried against its own needle, so a rewrite that
    // quietly stops matching fails here rather than passing silently.
    expect(convertsAMotor('        const level = Math.max(0, Math.min(1000, t.motors[i] ?? 0)) / 1000;')).toBe(true);
    expect(convertsAMotor('        const level = (motors[i] ?? 0) / 1000;')).toBe(true);
    expect(convertsAMotor('        const l = motors.map((m) => m / 1000);')).toBe(true);
    // And does not fire on the things that are not conversions.
    expect(convertsAMotor("            <dd>{status.motors.join(' · ')}</dd>")).toBe(false);
    expect(convertsAMotor('          motors={snapshot.motors}')).toBe(false);
    // Nor on a conversion already routed through the helper.
    expect(convertsAMotor('        const level = motorLevel(t.motors[i] ?? 0);')).toBe(false);
  });

  it('names, in the record’s own bytes, the scale the Blackbox motor chart draws', () => {
    // `main.c` stores a motor in the record with the very same expression STATUS
    // uses: `out->motor[i] * 254.0f + 0.5f`, clamped at 254. The chart
    // auto-scales to its data, so the wrong *unit* is the whole fault and it is
    // invisible in the picture: a byte pinned to the top of a chart labelled
    // "0 to 1000" reads as a saturated mixer when the byte is 254, and a person
    // comparing the log to the Motors tab would find them disagreeing by 4x.
    const motors = SERIES.find((series) => series.id === 'motors');
    expect(motors).toBeDefined();
    // The `unit` is what the chart prints beside its traces, so it is the field
    // that must name the scale. The note may *contrast* the two scales in
    // passing, which is why the negative assertion is scoped to the unit.
    expect(motors!.unit).toContain('254');
    expect(motors!.unit).not.toMatch(/thousandths|1000/);
  });

  it('draws the Blackbox motor trace from the byte, not from a converted level', () => {
    // The allowlist entry above claims the chart plots the raw byte. If somebody
    // ever routes this series through `motorLevel`, the entry is a lie and the
    // trace would be a fraction where its own axis says 0..254.
    const motors = SERIES.find((series) => series.id === 'motors')!;
    const record = { motors: [254, 127, 0, 64] } as unknown as LogRecord;
    expect(motors.axes.map((axis) => axis.of(record))).toEqual([254, 127, 0, 64]);
  });
});
