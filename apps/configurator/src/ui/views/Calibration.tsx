import { Button, FormGroup, InputGroup } from '@blueprintjs/core';
import { Fragment, useEffect, useState } from 'react';
import {
  CALIBRATE_ALL_FACES,
  CALIBRATE_FACES,
  CALIBRATE_STATUS_TEXT,
  CALIBRATE_VERB_NAMES,
  CalibrateStatus,
  CalibrateVerb,
} from '../../protocol/constants';
import type { CalibrationView as CalibrationReading } from '../../session/types';
import { formatDuration, Notice, Panel } from '../panels';

/**
 * The calibration wizard.
 *
 * **This is the one panel in the app from which a number can end up wrong in a
 * way that costs an aircraft**, and the whole shape of it follows from that.
 * `docs/06-console.md` calls the calibrations part of the bring-up checklist and
 * does *not* list them among the things the console deliberately withholds —
 * what it withholds is arming and setting an output to a value of your choosing
 * — so a calibration is a thing the project has decided belongs on a bench, done
 * by a person who can see the aircraft. This tab is that, with the instructions
 * where the buttons are.
 *
 * ## A session, drawn while it runs
 *
 * `CALIBRATE`'s reply is a *reading*, not an acknowledgement: `main.c` advances
 * a session a sample at a time from the flight loop, so `gyro` comes back with
 * the session already running and this page watches it by asking `status` on a
 * timer. That is what `watching` in the session's view means, and why the
 * progress bar is drawn from the board's own `samples` rather than from a
 * client-side timer: a bar that filled on its own schedule would show a session
 * that had finished over a board still sampling.
 *
 * **Every calibration ends in a parameter write**, which is why the write gate
 * closes this opcode and why the panel says where the numbers go. The board
 * re-applies its configuration when they land, and `param save` is what makes
 * them survive losing the battery — a separate act, on the Parameters tab, and
 * the sentence at the bottom says so rather than leaving a person to assume.
 *
 * ## The refusals that are not failures
 *
 * `NO_SAMPLES`, `IMPLAUSIBLE` and `ARMED` are all answers, and each is drawn in
 * the board's own words because each names something different to go and do. In
 * particular **an implausible six-face measurement discards the faces**: the
 * accumulator is cleared, so the wizard drops back to zero of six and the person
 * starts the flow again rather than believing a finished-looking screen.
 */
export function CalibrationView({
  calibration,
  nowMs,
  busy,
  reason,
  disarmed,
  isDemo = false,
  onCalibrate,
  onAbort,
  onRead,
  onWatch,
}: {
  calibration: CalibrationReading;
  nowMs: number;
  busy: boolean;
  /** Why this board cannot be asked, or `null` when it can. From `reasonFor`,
   *  so the sentence is the same one the rail and every other panel uses. */
  reason: string | null;
  /** Whether the last status frame said disarmed. `false` covers both "armed"
   *  and "unknown", because unknown is not disarmed — and this panel is the one
   *  where that matters most. */
  disarmed: boolean;
  /** True for the in-page demo board, which reports simulated readings without
   *  writing any parameters. */
  isDemo?: boolean;
  onCalibrate: (verb: CalibrateVerb, face?: number, mv?: number) => void;
  onAbort: () => void;
  onRead: () => void;
  /** Whether this tab should be following the board's session. On the props
   *  rather than inside the panel for the same reason as the Receiver's: only
   *  the caller knows whether the tab is on screen. */
  onWatch: (on: boolean) => void;
}) {
  const [packMv, setPackMv] = useState('');

  // Follow the session while this tab is open, and stop when it is not. The
  // session itself ends the follow when the board reports the session over —
  // see `AerialKitSession.followCalibration` — so this is the *other* end of the
  // same switch, not a second one that could disagree with it.
  useEffect(() => {
    onWatch(true);
    return () => onWatch(false);
  }, [onWatch]);

  const state = calibration.state;
  const active = state?.active === true;
  const age = calibration.atMs === null ? null : Math.max(0, nowMs - calibration.atMs);

  // A calibration is a parameter write, so it is refused while the aircraft is
  // armed. The board says so itself (`ARMED`) and this is the same reading one
  // step earlier, so a person is told before a frame is spent — not instead of
  // the board's answer, which is still drawn when it comes.
  const armed = !disarmed;
  const mayRun = reason === null && !armed && !busy;

  return (
    <Panel
      title="Calibration"
      note={noteFor(calibration, active, age)}
      actions={
        <Button minimal icon="refresh" onClick={onRead} disabled={busy || reason !== null}>
          Read the session
        </Button>
      }
    >
      {reason !== null && (
        <Notice intent="warning" style={{ marginBottom: 12 }}>
          <p style={{ margin: 0 }}>{reason}.</p>
        </Notice>
      )}

      {calibration.error !== null && (
        <Notice intent="danger" style={{ marginBottom: 12 }}>
          {calibration.error}
        </Notice>
      )}

      {isDemo && (
        <Notice intent="none" style={{ marginBottom: 12 }}>
          <p style={{ margin: 0 }}>
            <strong>Demo board:</strong> readings are simulated and no parameters are written.
          </p>
        </Notice>
      )}

      {/* The board's answer, in the board's words. A refusal is drawn as a
          reading rather than as an error: `NO_SAMPLES` and `IMPLAUSIBLE` are
          things the aircraft said about itself, and a red box would send a
          person looking for a fault in a link that is working. */}
      {state !== null && state.status !== CalibrateStatus.OK && (
        <Notice intent="warning" style={{ marginBottom: 12 }}>
          <p style={{ margin: 0 }}>{CALIBRATE_STATUS_TEXT[state.status]}.</p>
          {state.status === CalibrateStatus.NO_SAMPLES && (
            <p className="small" style={{ margin: '6px 0 0' }}>
              Samples were missing or not still. Put the aircraft somewhere steady and start again.
            </p>
          )}
          {state.status === CalibrateStatus.IMPLAUSIBLE && (
            <p className="small" style={{ margin: '6px 0 0' }}>
              {state.verb === CalibrateVerb.ACCEL
                ? 'The six faces did not agree. Nothing was written; start again from face 1.'
                : 'The board refused the measurement as out of range. Nothing was written; check the aircraft and try again.'}
            </p>
          )}
          {state.status === CalibrateStatus.ARMED && (
            <p className="small" style={{ margin: '6px 0 0' }}>
              Calibration writes parameters, so disarm first.
            </p>
          )}
          {state.status === CalibrateStatus.NO_FACE && (
            <p className="small" style={{ margin: '6px 0 0' }}>
              There are only six faces.
            </p>
          )}
        </Notice>
      )}

      <SessionReading calibration={calibration} />

      {/* The one-shot calibrations. Each is a button here rather than a wizard
          with a next-step, because each is one command on the wire: the board
          holds the session and this page only watches it. */}
      <h3 className="sub-head">Gyroscope</h3>
      <p className="muted small">
        Level and still, props off. Writes <code>gyro_bias_roll</code>,{' '}
        <code>gyro_bias_pitch</code> and <code>gyro_bias_yaw</code>; about half a second.
      </p>
      <Button
        intent="primary"
        icon="rig"
        disabled={!mayRun || active}
        onClick={() => onCalibrate(CalibrateVerb.GYRO)}
      >
        Calibrate the gyroscope
      </Button>

      <h3 className="sub-head">Receiver</h3>
      <p className="muted small">
        Transmitter on, sticks centred, throttle down. Writes <code>rc_mid</code> and reports roll,
        pitch and yaw offsets off centre.
      </p>
      <Button
        intent="primary"
        icon="feed"
        disabled={!mayRun || active}
        onClick={() => onCalibrate(CalibrateVerb.RC)}
      >
        Centre the receiver
      </Button>

      <h3 className="sub-head">Accelerometer</h3>
      <AccelFlow calibration={calibration} mayRun={mayRun} onCalibrate={onCalibrate} />

      <h3 className="sub-head">Pack voltage</h3>
      <VbatPanel
        calibration={calibration}
        mayRun={mayRun}
        packMv={packMv}
        setPackMv={setPackMv}
        onCalibrate={onCalibrate}
      />

      {active && (
        <div style={{ marginTop: 18 }}>
          <Button intent="danger" icon="stop" disabled={busy} onClick={onAbort}>
            Stop the session
          </Button>
          <p className="muted small">
            {state?.verb === CalibrateVerb.ACCEL
              ? 'Writes nothing. Faces already measured are discarded.'
              : 'Writes nothing.'}
          </p>
        </div>
      )}

      <p className="muted small">
        {isDemo ? (
          <>
            <strong>Demo board:</strong> nothing is written here. On hardware, calibrations are lost
            at power-off until you save on the Parameters tab.
          </>
        ) : (
          <>
            <strong>Calibrations are lost at power-off until you save</strong> on the Parameters
            tab.
          </>
        )}
      </p>
    </Panel>
  );
}

/**
 * What the session is doing, as the board reports it.
 *
 * **The verb shown is the session's, never the last thing asked for**, which is
 * the one subtlety of this opcode: a `status` poll during a gyro calibration
 * reports `gyro`, and a board that has never calibrated anything reports no
 * session at all rather than a session of the `status` verb. The readout draws
 * *that* distinction, because it is the difference between "the board measured
 * these numbers" and "the slots are zero because nothing filled them".
 */
function SessionReading({ calibration }: { calibration: CalibrationReading }) {
  const state = calibration.state;

  if (state === null) {
    return (
      <p className="muted">
        Nothing read yet. The board has not been asked what its calibration is doing.
      </p>
    );
  }

  const verbName = state.verb === null ? null : CALIBRATE_VERB_NAMES[state.verb];
  const target = state.verb === CalibrateVerb.RC ? 50 : 500;
  const names = state.resultNames;
  const accelDone = binCount(state.faces & CALIBRATE_ALL_FACES);
  const accelComplete =
    state.verb !== CalibrateVerb.ACCEL ||
    (state.faces & CALIBRATE_ALL_FACES) === CALIBRATE_ALL_FACES;
  const measured =
    state.status === CalibrateStatus.OK && !state.active && names.length > 0 && accelComplete;

  return (
    <div style={{ marginBottom: 18 }}>
      <dl className="kv">
        <dt>Session</dt>
        <dd className="plain">
          {state.active
            ? `sampling — ${verbName ?? 'no verb'}`
            : verbName === null
              ? 'no session — this board has not calibrated anything'
              : `idle — the last session was ${verbName}`}
        </dd>
        <dt>State</dt>
        <dd className="plain">{CALIBRATE_STATUS_TEXT[state.status]}</dd>
        {state.active && (
          <>
            <dt>Samples</dt>
            <dd>
              {state.samples} of {target}, {state.rejected} refused
            </dd>
            <dt>Face</dt>
            <dd className="plain">
              {state.step === null
                ? 'none — this verb has no faces'
                : `face ${state.step + 1} of ${CALIBRATE_FACES}`}
            </dd>
          </>
        )}
      </dl>

      {state.active && (
        <>
          <div
            className="meter"
            role="progressbar"
            aria-valuenow={state.samples}
            aria-valuemin={0}
            aria-valuemax={target}
            style={{ marginTop: 10 }}
          >
            <div
              className="meter-fill"
              style={{ width: `${Math.min(100, (state.samples / Math.max(1, target)) * 100)}%` }}
            />
          </div>
        </>
      )}

      {measured && (
        <dl className="kv" style={{ marginTop: 10 }}>
          {names.map((name, at) => (
            <Fragment key={name}>
              <dt>{name}</dt>
              <dd>{state.results[at] ?? 0}</dd>
            </Fragment>
          ))}
        </dl>
      )}

      {!measured && verbName !== null && !state.active && (
        <p className="muted small">
          {state.verb === CalibrateVerb.ACCEL &&
          state.status === CalibrateStatus.OK &&
          accelDone > 0
            ? `Accelerometer calibration in progress (${accelDone} of ${CALIBRATE_FACES} faces measured).`
            : (
              <>
                The last session, <code>{verbName}</code>, did not finish.
              </>
            )}
        </p>
      )}

      {calibration.watching && (
        <p className="muted small">Checking progress…</p>
      )}
    </div>
  );
}

/**
 * The six-face accelerometer flow.
 *
 * **Six commands, one face each, and the accumulator lives on the board.** The
 * faces already banked are `state.faces`, a bitmask the board computes from its
 * own calibration — not a counter this page keeps, which would go wrong the
 * moment two tabs were open or the page was reloaded. So the flow draws the
 * board's bitmask and offers the next face; nothing here is remembered between
 * renders except which face the button last asked for.
 *
 * The instruction per face is the console's own, and it is the one place a
 * person can get this wrong: face 1 is level and upright, and so on round the
 * aircraft. Drawing them as a numbered list with the direction spelled out is
 * the whole value of doing this on a screen rather than at a console.
 */
function AccelFlow({
  calibration,
  mayRun,
  onCalibrate,
}: {
  calibration: CalibrationReading;
  mayRun: boolean;
  onCalibrate: (verb: CalibrateVerb, face?: number, mv?: number) => void;
}) {
  const state = calibration.state;
  const faces = state?.verb === CalibrateVerb.ACCEL ? state.faces : 0;
  const done = binCount(faces & CALIBRATE_ALL_FACES);
  const next = nextFace(faces);
  const active = state?.active === true;

  return (
    <>
      <p className="muted small">Six faces, one at a time, aircraft still on each. You can stop and resume.</p>

      <div
        className="meter"
        role="progressbar"
        aria-valuenow={done}
        aria-valuemin={0}
        aria-valuemax={CALIBRATE_FACES}
      >
        <div className="meter-fill" style={{ width: `${(done / CALIBRATE_FACES) * 100}%` }} />
      </div>
      <p className="small muted" style={{ marginTop: 4 }}>
        {done} of {CALIBRATE_FACES} faces measured
        {done > 0 && done < CALIBRATE_FACES
          ? ' — the board is holding these, and a start from a face it already has would be refused.'
          : done === CALIBRATE_FACES
            ? ' — the flow is complete and the biases and scales are above.'
            : '.'}
      </p>

      <dl className="kv" style={{ marginBottom: 10 }}>
        {FACE_POSITIONS.map((where, face) => {
          const have = (faces & (1 << face)) !== 0;
          const sampling = active && state?.step === face;
          return (
            <Fragment key={where}>
              <dt>{`Face ${face + 1}`}</dt>
              <dd className="plain">
                {where}
                <span className="small muted" style={{ marginLeft: 8 }}>
                  {sampling ? 'sampling now' : have ? 'measured' : 'not yet'}
                </span>
              </dd>
            </Fragment>
          );
        })}
      </dl>

      <Button
        intent="primary"
        icon="cube"
        disabled={!mayRun || active || next === null}
        onClick={() => next !== null && onCalibrate(CalibrateVerb.ACCEL, next)}
      >
        {next === null
          ? 'All six faces measured'
          : `Measure face ${next + 1} — ${FACE_POSITIONS[next]}`}
      </Button>
      {done > 0 && done < CALIBRATE_FACES && (
        <p className="muted small">
          {active
            ? 'Stop the running session to start over — that discards the faces measured so far.'
            : 'Measure the remaining faces to finish. Stop is available only while a face is sampling (and discards the faces measured so far).'}
        </p>
      )}
    </>
  );
}

/**
 * `calibrate vbat`, and the one place this app asks a person for a number.
 *
 * **The number is theirs, read off a multimeter, and the panel says so.** The
 * board has no way to know the pack voltage — that is the thing being
 * calibrated — so it divides the figure it is given by what its own divider pin
 * reads and writes the ratio. A client that presented that ratio as the board's
 * own measurement of the pack would be dressing up a person's typing as an
 * instrument reading, which is the exact thing this app exists not to do.
 */
function VbatPanel({
  calibration,
  mayRun,
  packMv,
  setPackMv,
  onCalibrate,
}: {
  calibration: CalibrationReading;
  mayRun: boolean;
  packMv: string;
  setPackMv: (value: string) => void;
  onCalibrate: (verb: CalibrateVerb, face?: number, mv?: number) => void;
}) {
  const state = calibration.state;
  // Only the digits, and only when there is something to parse. `Number('')` is
  // zero, so an empty box is refused explicitly rather than becoming "0 V" —
  // the rule the mission's `degrees()` follows, in the one place here where the
  // number decides a parameter that says when the aircraft comes home.
  const text = packMv.trim();
  const mv = text === '' ? null : Math.round(Number(text));
  const usable = mv !== null && Number.isFinite(mv) && mv >= 1000 && mv <= 60000;

  const lasted = state?.status === CalibrateStatus.OK && state.verb === CalibrateVerb.VBAT;

  return (
    <>
      <p className="muted small"><strong>Needs a multimeter.</strong> Enter the measured pack voltage; writes <code>vbat_ratio</code>.</p>
      <FormGroup
        label="Pack voltage, as measured (mV)"
        helperText={
          text === ''
            ? 'Nothing typed yet — the board needs the number you read off the meter.'
            : usable
              ? `The board will be told the pack is ${(mv! / 1000).toFixed(3)} V.`
              : 'A pack outside 1.000–60.000 V is not one this aircraft flies, and the board will refuse it.'
        }
        style={{ maxWidth: 320 }}
      >
        <InputGroup
          value={packMv}
          onChange={(event) => setPackMv(event.target.value.replace(/[^0-9]/g, ''))}
          placeholder="12600"
          rightElement={
            <span className="bp5-text-muted small" style={{ padding: '6px 8px' }}>
              mV
            </span>
          }
        />
      </FormGroup>
      <Button
        intent="primary"
        icon="flash"
        disabled={!mayRun || !usable}
        onClick={() => mv !== null && onCalibrate(CalibrateVerb.VBAT, 0, mv)}
      >
        Measure the divider
      </Button>
      {lasted && (
        <p className="muted small">The ratio comes from the voltage you typed.</p>
      )}
    </>
  );
}

/** The console's own face list, in `calibrate accel`'s order: face 1 level and
 *  the rest round the aircraft. Copied rather than invented, because a person
 *  following the console's instructions and a person following this page's must
 *  be doing the same thing. */
const FACE_POSITIONS = [
  'level, upright',
  'on its left side',
  'nose down',
  'on its right side',
  'nose up',
  'upside down',
] as const;

function nextFace(faces: number): number | null {
  for (let face = 0; face < CALIBRATE_FACES; face += 1) {
    if ((faces & (1 << face)) === 0) return face;
  }
  return null;
}

function binCount(mask: number): number {
  let count = 0;
  for (let bit = 0; bit < 8; bit += 1) {
    if ((mask & (1 << bit)) !== 0) count += 1;
  }
  return count;
}

function noteFor(calibration: CalibrationReading, active: boolean, age: number | null): string {
  if (calibration.reading) return 'asking the board';
  if (calibration.atMs === null) return 'not read';
  const when = `${formatDuration(age ?? 0)} ago`;
  if (active) return `sampling, last heard ${when}`;
  return `no session running, read ${when}`;
}
