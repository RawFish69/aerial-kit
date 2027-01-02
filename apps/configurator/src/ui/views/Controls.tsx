import { Button, Checkbox, HTMLTable } from '@blueprintjs/core';
import { useEffect, useRef, useState } from 'react';
import {
  MotorStatus,
  OUTPUT_KIND_NAMES,
  OUTPUT_TEST_MAX_MS,
  OUTPUT_TEST_MAX_PCT,
  OUTPUT_TEST_STATUS_TEXT,
  OutputKind,
  OutputTestOp,
  OutputTestStatus,
  RcFlag,
  flagSet,
} from '../../protocol/constants';
import type { OutputTestAnswer, OutputTestRequest } from '../../protocol/messages';
import { motorLevel } from '../units';
import type { LiveView, MotorView, OutputView, RcView } from '../../session/types';
import { formatDuration, Notice, Panel } from '../panels';
import { AIRFRAME_NAMES } from './airframes';

/**
 * How often a hold is renewed while the pointer is down.
 *
 * A fraction of the board's own window, and the fraction is the point: a
 * renewal delayed by a slow link has to land inside the window it is renewing,
 * or the hold lapses under a hand that is still holding. The two numbers are
 * read against each other rather than both being written down — a test asserts
 * the relationship, because a firmware that shortened its window would
 * otherwise turn this into a control that stutters instead of one that fails.
 */
export const RENEW_MS = Math.floor(OUTPUT_TEST_MAX_MS / 3);

/**
 * The two gimbals, drawn as a handset shows them (Mode 2: throttle and yaw on
 * the left stick, pitch and roll on the right). Positions are the firmware's
 * decoded sticks, per-mille — not the raw channels — so what moves here is
 * what the flight core would act on.
 */
export function Sticks({ rc }: { rc: RcView }) {
  const state = rc.state;
  const decoded = state !== null && flagSet(state.flags, RcFlag.DECODED);
  const [roll = 0, pitch = 0, yaw = 0, throttle = 0] = decoded ? state!.sticks : [];
  // Throttle is 0..1000; the gimbal's vertical axis is centred, so map it.
  const throttleY = throttle / 500 - 1;

  return (
    <div className="sticks">
      <Gimbal label="Throttle and yaw" x={yaw / 1000} y={throttleY} live={decoded} />
      <Gimbal label="Pitch and roll" x={roll / 1000} y={pitch / 1000} live={decoded} />
      {!decoded && (
        <p className="muted small sticks-note">
          {state === null
            ? 'Waiting for the board to answer.'
            : 'The board has not decoded a frame from a receiver, so there are no stick positions to draw.'}
        </p>
      )}
    </div>
  );
}

function Gimbal({ label, x, y, live }: { label: string; x: number; y: number; live: boolean }) {
  const size = 150;
  const c = size / 2;
  const px = c + Math.max(-1, Math.min(1, x)) * (c - 12);
  const py = c - Math.max(-1, Math.min(1, y)) * (c - 12);
  const pctX = (x * 100).toFixed(0);
  const pctY = (y * 100).toFixed(0);
  return (
    <figure
      className="gimbal"
      role="img"
      aria-label={`${label}: ${live ? `x ${pctX}%, y ${pctY}%` : 'no input'}`}
    >
      <svg viewBox={`0 0 ${size} ${size}`} width={size} height={size} aria-hidden="true">
        <rect x="1" y="1" width={size - 2} height={size - 2} rx="10" fill="var(--sunken)" stroke="var(--rule)" />
        <line x1={c} x2={c} y1="10" y2={size - 10} stroke="var(--rule)" />
        <line y1={c} y2={c} x1="10" x2={size - 10} stroke="var(--rule)" />
        {live && (
          <>
            <line x1={c} y1={c} x2={px} y2={py} stroke="var(--select)" strokeOpacity="0.4" strokeWidth="2" />
            <circle cx={px} cy={py} r="9" fill="var(--select)" />
          </>
        )}
      </svg>
      <figcaption>{label}</figcaption>
      <span className="small mono muted gimbal-readout">
        {live ? `x ${pctX}% · y ${pctY}%` : 'no decoded input'}
      </span>
    </figure>
  );
}

/**
 * The outputs as the board reports them in STATUS, laid out where they sit on
 * the airframe.
 *
 * The map and the bars are read-only: they show what the flight core is
 * *writing*. Driving one is the separate hold-to-run test below, which is gated
 * on the board's own armed state and bounded by the board's own constants — a
 * configurator that spun props from a guess is how fingers get cut.
 */
export function OutputsView({
  live,
  airframe,
  onWatch,
}: {
  live: LiveView;
  airframe: number | null;
  onWatch: (on: boolean) => void;
}) {
  useEffect(() => {
    onWatch(true);
    return () => onWatch(false);
  }, [onWatch]);

  const motors = live.status?.motors ?? [];
  const layout = motorLayout(airframe, motors.length);
  const armed = live.armed === 'armed';

  return (
    <div className="outputs">
      <section className="outputs-map" aria-label="Motor outputs on the airframe, seen from above">
        <svg viewBox="-130 -130 260 260" width="100%" aria-hidden="true">
          <path d="M 0 -118 l -9 16 h 18 z" fill="var(--caution)" />
          <text x="0" y="-92" textAnchor="middle" className="map-label">front</text>
          {layout.map(({ x, y }, i) => {
            const hasReading = i < motors.length;
            const level = hasReading ? motorLevel(motors[i] ?? 0) : 0;
            const r = 30;
            const circumference = 2 * Math.PI * r;
            return (
              <g key={i} transform={`translate(${x} ${y})`}>
                <line x1={-x} y1={-y} x2="0" y2="0" stroke="var(--rule-strong)" strokeWidth="6" />
                <circle r={r} fill="var(--surface)" stroke="var(--rule)" strokeWidth="6" />
                {hasReading && (
                  <circle
                    r={r}
                    fill="none"
                    stroke={armed ? 'var(--warning)' : 'var(--select)'}
                    strokeWidth="6"
                    strokeDasharray={`${level * circumference} ${circumference}`}
                    transform="rotate(-90)"
                  />
                )}
                <text y="-2" textAnchor="middle" className="map-num">
                  {hasReading ? `${Math.round(level * 100)}%` : '—'}
                </text>
                <text y="14" textAnchor="middle" className="map-label">M{i + 1}</text>
              </g>
            );
          })}
          <rect x="-20" y="-20" width="40" height="40" rx="6" fill="var(--raised)" stroke="var(--rule-strong)" />
        </svg>
      </section>

      <section className="outputs-bars" aria-label="Motor outputs as bars">
        {motors.length === 0 ? (
          <p className="muted">The board has not reported its outputs yet — waiting for a status frame.</p>
        ) : (
          motors.map((value, i) => {
            const pct = Math.round(motorLevel(value) * 100);
            return (
              <div className="vbar" key={i}>
                <div
                  className="vbar-track"
                  role="meter"
                  aria-label={`Motor ${i + 1} output`}
                  aria-valuemin={0}
                  aria-valuemax={100}
                  aria-valuenow={pct}
                >
                  <div className={`vbar-fill ${armed ? 'armed' : ''}`} style={{ height: `${motorLevel(value) * 100}%` }} />
                </div>
                <span className="vbar-value">{pct}%</span>
                <span className="vbar-label">Motor {i + 1}</span>
              </div>
            );
          })
        )}
        <div className="outputs-note">
          <p>
            <strong>{airframe === null ? 'Airframe not read yet' : AIRFRAME_NAMES[airframe] ?? `Airframe ${airframe}`}</strong>
            <span className="muted"> · motor outputs</span>
          </p>
          <Notice intent="warning">What the flight core is writing now. The motor test is its own panel; <strong>props off</strong> for it.</Notice>
        </div>
      </section>
    </div>
  );
}

/**
 * How fast each motor is turning, from the one opcode that carries a speed.
 *
 * **The number on this panel is a reading of the motor, and the panel's whole
 * job is to keep it apart from the number above it.** The map and the bars show
 * what the flight core is *writing* — a command, in thousandths. This shows
 * what an ESC *answered*, in eRPM. On an aircraft that is holding a hover and
 * flying into a headwind the two differ, and a screen that drew them as one
 * number would be describing neither.
 *
 * **It draws no speed the board did not report.** Where the board could not
 * turn eRPM into RPM — a pole count of zero, which is what every board in this
 * tree would report if it could report at all — the RPM column says so in
 * words rather than dividing by a number this app picked.
 *
 * And on every firmware board the answer is `NONE`: no board has a DShot
 * capture port, so `reason` is non-null and this panel is a sentence naming the
 * opcode the firmware would need. The demo board is the only peer that answers.
 */
export function MotorSpeedPanel({
  motors,
  nowMs,
  busy,
  reason,
  onWatch,
  onRead,
}: {
  motors: MotorView;
  nowMs: number;
  busy: boolean;
  /** Why this board cannot be asked, or `null` when it can. */
  reason: string | null;
  onWatch: (on: boolean) => void;
  onRead: () => void;
}) {
  useEffect(() => {
    // Nothing is asked of a board that cannot answer, and the session's
    // `watchMotors` already refuses for the same reason — this is the second
    // half of one decision, not a separate one.
    if (reason !== null) return;
    onWatch(true);
    return () => onWatch(false);
  }, [onWatch, reason]);

  const state = motors.state;
  const age = motors.atMs === null ? null : Math.max(0, nowMs - motors.atMs);

  if (reason !== null) {
    return (
      <Panel title="Motor speed" note="not available on this board">
        <Notice intent="none">
          {reason} No board can read its ESCs yet.
        </Notice>
      </Panel>
    );
  }

  const measured = state?.status === MotorStatus.OK ? state.motors : [];

  return (
    <Panel
      title="Motor speed"
      note={
        state === null
          ? motors.watching
            ? 'asking the board'
            : 'not reading the motors'
          : `${motors.polls} reading${motors.polls === 1 ? '' : 's'}, the last ${formatDuration(age ?? 0)} ago`
      }
      actions={
        <Button minimal onClick={onRead} disabled={busy}>
          Read it again
        </Button>
      }
    >
      {motors.error !== null && (
        <Notice intent="danger" role="alert" style={{ marginBottom: 12 }}>
          {motors.error}
          {motors.failed > 1 && ` — ${motors.failed} reads in a row have failed.`}
        </Notice>
      )}

      {state === null ? (
        <p className="muted">
          {motors.error === null
            ? 'Nothing read yet. The board has not answered `motor telemetry`.'
            : 'There is no reading to show. What the board said is above.'}
        </p>
      ) : state.status !== MotorStatus.OK ? (
        // The board answered, and the answer is that it has no telemetry path.
        // A different sentence from the one above and from an unread panel:
        // this is a fact about the build, and the thing to do about it is
        // update the firmware rather than go looking at the aircraft.
        <p className="muted">
          The board answered <code>NONE</code>: it cannot read its ESCs. This does not mean the motors
          are stopped.
        </p>
      ) : measured.length === 0 ? (
        <p className="muted">The board reported OK with 0 ESC telemetry channels.</p>
      ) : (
        <>
          <div className="table-scroll" tabIndex={0} role="region" aria-label="Measured motor speed">
            <HTMLTable compact striped className="w-full">
              <thead>
                <tr>
                  <th>Motor</th>
                  <th>eRPM</th>
                  <th>RPM</th>
                  <th>Temperature</th>
                  <th>Voltage</th>
                  <th>Current</th>
                </tr>
              </thead>
              <tbody>
                {measured.map((motor) => (
                  <tr key={motor.index}>
                    <td>Motor {motor.index + 1}</td>
                    {!motor.measured ? (
                      // No MEASURED flag: this ESC has never answered. Every
                      // number in the reply is zero and none of them is a
                      // reading, so one sentence stands in for all of them.
                      <td colSpan={5} className="muted">
                        no telemetry heard from this ESC
                      </td>
                    ) : (
                      <>
                        <td>{motor.erpm.toLocaleString()}</td>
                        <td>
                          {motor.rpm === null ? (
                            <span className="muted small">
                              not reported — the board knows no pole count
                            </span>
                          ) : (
                            motor.rpm.toLocaleString()
                          )}
                        </td>
                        <td>
                          {motor.temperature === null
                            ? '—'
                            : `${motor.temperature} °C (max ${motor.maxTemperature} °C)`}
                        </td>
                        <td>
                          {motor.millivolts === null
                            ? '—'
                            : `${(motor.millivolts / 1000).toFixed(2)} V`}
                        </td>
                        <td>
                          {motor.milliamps === null ? '—' : `${motor.milliamps} mA`}
                        </td>
                      </>
                    )}
                  </tr>
                ))}
              </tbody>
            </HTMLTable>
          </div>

          <div className="outputs-note">
            <p className="muted small">
              Measured by the ESCs.{' '}
              {state.poles === 0
                ? 'No pole count is set, so there is no RPM.'
                : `RPM uses ${state.poles} poles.`}
            </p>
          </div>
        </>
      )}
    </Panel>
  );
}

/**
 * The board's own description of its outputs, and the one control in this app
 * that makes an aircraft do something.
 *
 * **This panel is a deliberate overturn of a recorded decision and says so on
 * screen**, because the alternative is a reader finding a motor test here and
 * concluding that `docs/27-configurator.md`'s refusal was forgotten rather than
 * revised. The refusal was written for the Tk configurator and it was about the
 * *console*, where a command typed at a prompt has no bound on how long it runs
 * or how far it goes. This is a different thing: a typed opcode with the
 * ceiling in the firmware, gated on the aircraft being disarmed, checked at the
 * moment of every request rather than at connect.
 *
 * Every rule below is a safety property rather than a style, and each is
 * visible on screen because a person about to spin a motor should be able to
 * read the terms:
 *
 *  - **Hold to run.** The hold is sent on pointer down and the stop on pointer
 *    up, so releasing the button is what stops it. A click-to-start control can
 *    be left running by a person who walks away, and on a bench with props on
 *    that is the whole accident.
 *  - **The level and the ceiling are the firmware's.** The number asked for
 *    cannot exceed `OUTPUT_TEST_MAX_PCT`, and the reply carries the number the
 *    board is actually driving. A label reading the request would be counting
 *    a number nobody clamped.
 *  - **The gate is stated before it is hit.** A board that is armed, or whose
 *    armed state this app cannot establish, gets a disabled button and the
 *    sentence — not a button that fails on press, which teaches a person the
 *    control is broken rather than that the aircraft is armed.
 *  - **One output at a time.** There is no "all motors" control and there will
 *    not be one: the reply names one output, and the panel draws that one.
 */
export function OutputTestPanel({
  outputs,
  busy,
  reason,
  disarmed,
  onRefresh,
  onTest,
  onStop,
}: {
  outputs: OutputView;
  busy: boolean;
  /** Why this board cannot be asked, or `null` when it can. From `reasonFor`
   *  on both capability bits, so a board missing one of the two names the one
   *  it is missing. */
  reason: string | null;
  /** Whether the last status frame said disarmed. `false` covers both "armed"
   *  and "unknown", because unknown is not disarmed. */
  disarmed: boolean;
  onRefresh: () => void;
  onTest: (request: { op: OutputTestOp; kind: OutputKind; index: number; levelPct: number }) => void;
  onStop: () => void;
}) {
  const [levelPct, setLevelPct] = useState(5);
  // Which pad the pointer is currently down on, and the request that started
  // it, or `null`. Tracked here rather than in the session because it is a fact
  // about the pointer, not about the board: the session knows what the board
  // accepted, this knows what the hand is doing, and the two are different the
  // moment a request is refused.
  const [pressing, setPressing] = useState<OutputTestRequest | null>(null);

  const list = outputs.list;
  const held = outputs.holding;

  // The last answer, for the renewal below to read without restarting its
  // timer. The effect cannot depend on `outputs.test`: an answer arrives about
  // once a renewal period, so re-creating the interval each time would restart
  // it before it ever fired, and the hold would lapse while the hand was still
  // down.
  const lastTest = useRef<OutputTestAnswer | null>(null);
  lastTest.current = outputs.test;

  // Releasing the button anywhere — off the button, off the window — has to
  // stop it. A pointerup that landed elsewhere would otherwise leave the pad
  // named by `pressing` spinning with nothing left to release.
  useEffect(() => {
    if (pressing === null) return;
    const release = () => {
      setPressing(null);
      onStop();
    };
    window.addEventListener('pointerup', release);
    // A touch the browser takes over for a scroll ends in `pointercancel`, with
    // no `pointerup` after it. Missing it would leave the motor being renewed
    // with no finger on the button.
    window.addEventListener('pointercancel', release);
    window.addEventListener('blur', release);
    return () => {
      window.removeEventListener('pointerup', release);
      window.removeEventListener('pointercancel', release);
      window.removeEventListener('blur', release);
    };
  }, [pressing, onStop]);

  // …and a hold that is still wanted has to be renewed inside the board's own
  // window, because the board ends one it has not heard about again.
  //
  // **Without this the control is 500 ms long and then lies.** `output test`
  // stops the output `OUTPUT_TEST_MAX_MS` after the last request naming it, so a
  // single press would drive a pad for one window and leave the button reading
  // "Running — release to stop" over an output the board had already let go.
  // The firmware's own account of the timeout is that it "only ever fires for a
  // client that has stopped talking" — a screen under a held button is meant to
  // keep asking, and this is that. The period is a fraction of the window, so a
  // renewal lost to a slow link is still inside it.
  //
  // A renewal answered with anything but OK is the board saying it is not
  // driving this output — the aircraft armed, or the pad went away — and the
  // hand is down on a button whose hold has ended. Continuing to renew would be
  // this page driving a control the board refused, so the pointer's claim is
  // dropped instead and the board's own sentence is left on screen.
  useEffect(() => {
    if (pressing === null) return;
    // The answer on screen when this press began belongs to the *previous*
    // press - after any release it is the STOP's reply, whose status is not
    // OK - so it is not this hold's answer. Judging it as one dropped the
    // press on the first renewal whenever the new HOLD's reply had not yet
    // rendered (a slow link, a poll queued ahead), leaving the button saying
    // "Running" over an output the board then let go.
    const before = lastTest.current;
    const timer = setInterval(() => {
      const answer = lastTest.current;
      if (answer !== null && answer !== before && answer.status !== OutputTestStatus.OK) {
        setPressing(null);
        return;
      }
      onTest(pressing);
    }, RENEW_MS);
    return () => clearInterval(timer);
  }, [pressing, onTest]);

  // And a panel taken off the screen mid-press stops what it was holding,
  // rather than leaving it to the board's own 500 ms bound.
  const pressingRef = useRef<OutputTestRequest | null>(null);
  pressingRef.current = pressing;
  const onStopRef = useRef(onStop);
  onStopRef.current = onStop;
  useEffect(
    () => () => {
      if (pressingRef.current !== null) onStopRef.current();
    },
    [],
  );

  const mayDrive = reason === null && disarmed && !busy;

  return (
    <Panel
      title="Motors and servos"
      note={
        list === null
          ? outputs.listing
            ? 'asking the board'
            : 'the board has not been asked'
          : `${list.count} output${list.count === 1 ? '' : 's'}`
      }
      actions={
        <Button minimal onClick={onRefresh} disabled={busy || reason !== null}>
          Read the outputs
        </Button>
      }
    >
      {reason !== null && (
        <Notice intent="warning" style={{ marginBottom: 12 }}>
          {reason} — so nothing here can drive an output, and this app has not sent the opcode.
        </Notice>
      )}

      {reason === null && !disarmed && (
        <Notice intent="warning" style={{ marginBottom: 12 }}>
          Outputs are locked until the board reports disarmed (the aircraft is armed or its state is unknown).
        </Notice>
      )}

      {outputs.error !== null && (
        <Notice intent="danger" role="alert" style={{ marginBottom: 12 }}>
          {outputs.error}
        </Notice>
      )}

      {outputs.testError !== null && (
        <Notice intent="danger" role="alert" style={{ marginBottom: 12 }}>
          {outputs.testError}
        </Notice>
      )}

      {list !== null && list.status !== 0 && (
        // The two non-OK answers, each in its own words. NONE is "there is no
        // list", which is not an empty list, and a panel that drew a blank
        // table for it would be showing a flight controller with no pads — a
        // thing that does not exist.
        <Notice intent="warning" style={{ marginBottom: 12 }}>
          {list.status === 1
            ? 'The board has no output list: it drives nothing, or is not ready.'
            : `The board drives more outputs than one reply carries (${list.count}), more than this page can show.`}
        </Notice>
      )}

      {list !== null && list.status === 0 && list.outputs.length === 0 && (
        <p className="muted" style={{ marginBottom: 12 }}>
          The board reported an empty output list (0 outputs).
        </p>
      )}

      {list !== null && list.outputs.length > 0 && (
        <div className="table-scroll" tabIndex={0} role="region" aria-label="Outputs" style={{ marginBottom: 14 }}>
        <table className="grid">
          <thead>
            <tr>
              <th>Output</th>
              <th>Linkage</th>
              <th>Centre</th>
              <th>Travel</th>
              <th>Test</th>
            </tr>
          </thead>
          <tbody>
            {list.outputs.map((output) => {
              const key = `${output.kind}:${output.index}`;
              const labelId = `output-label-${output.kind}-${output.index}`;
              const isHeld = held !== null && held.kind === output.kind && held.index === output.index;
              return (
                <tr key={key} className={isHeld ? 'output-held' : undefined}>
                  <td id={labelId}>
                    {output.kindName ?? `kind ${output.kind}`} {output.index + 1}
                  </td>
                  <td>
                    {output.trimUs === null
                      ? '—'
                      : output.reversed
                        ? 'reversed'
                        : 'normal'}
                  </td>
                  <td>{output.trimUs === null ? '—' : `${output.trimUs > 0 ? '+' : ''}${output.trimUs} µs`}</td>
                  <td>{output.travelUs === null ? '—' : `${output.travelUs} µs`}</td>
                  <td>
                    <Button
                      small
                      intent={isHeld ? 'warning' : 'none'}
                      aria-describedby={labelId}
                      title={
                        reason !== null
                          ? reason
                          : !disarmed
                            ? 'Disabled until the board reports disarmed'
                            : undefined
                      }
                      // Hold to run: down sends the hold, up sends the stop.
                      // The button never becomes a toggle, because a toggle can
                      // be left on.
                      onPointerDown={(event) => {
                        event.preventDefault();
                        if (!mayDrive) return;
                        // The level is read once, here, and every renewal of
                        // this hold repeats it. A hold is one act: the field
                        // changing under a pad that is already being driven
                        // must not silently re-level it, and the board's reply
                        // names the level it accepted for the same reason.
                        const request: OutputTestRequest = {
                          op: OutputTestOp.HOLD,
                          kind: output.kind as OutputKind,
                          index: output.index,
                          levelPct,
                        };
                        setPressing(request);
                        onTest(request);
                      }}
                      // The actual stop is the window listener above, so a
                      // release anywhere lands in one place; this only stops the
                      // button from also being clicked into a hover state.
                      onPointerUp={(event) => event.preventDefault()}
                      disabled={!mayDrive}
                    >
                      {isHeld ? 'Running — release to stop' : 'Hold to run'}
                    </Button>
                  </td>
                </tr>
              );
            })}
          </tbody>
        </table>
        </div>
      )}

      {list !== null && list.outputs.length > 0 && (
        <div className="row" style={{ marginBottom: 10 }}>
          <label htmlFor="level">level</label>
          <input
            id="level"
            type="number"
            min={0}
            max={OUTPUT_TEST_MAX_PCT}
            value={levelPct}
            aria-describedby="level-hint"
            style={{ width: 80 }}
            onChange={(event) => {
              const wanted = Number(event.target.value);
              setLevelPct(Number.isFinite(wanted) ? Math.max(0, Math.min(OUTPUT_TEST_MAX_PCT, wanted)) : 0);
            }}
          />
          <span id="level-hint" className="muted small">
            percent of full range — the board caps this at {OUTPUT_TEST_MAX_PCT}% and runs a hold for at
            most {OUTPUT_TEST_MAX_MS} ms, both of which are its constants and not this page's
          </span>
        </div>
      )}

      <Checkbox checked disabled label="props off before you press anything" />

      {outputs.test !== null && (
        <p className="small" role="status" style={{ marginTop: 8 }}>
          <strong>{OUTPUT_TEST_STATUS_TEXT[outputs.test.status as OutputTestStatus] ?? 'unknown answer'}</strong>
          {outputs.test.status === OutputTestStatus.OK && (
            <>
              {` — the board is driving ${OUTPUT_KIND_NAMES[outputs.test.kind] ?? `kind ${outputs.test.kind}`} ` +
                `${outputs.test.index + 1} at ${outputs.test.levelPct}%`}
              {held !== null &&
                `, and stops it ${OUTPUT_TEST_MAX_MS} ms after the last request unless this page asks again`}
            </>
          )}
          {outputs.test.status !== OutputTestStatus.OK &&
            outputs.test.status !== OutputTestStatus.STOPPED &&
            ' — nothing was started, and nothing that was already running was left running.'}
        </p>
      )}

      <p className="muted small">Stop works in any state, armed or not.</p>

      <p className="muted small"><strong>This spins motors. Props off.</strong> The firmware limits level and run time and refuses when armed.</p>
    </Panel>
  );
}

/** Top-down motor positions in the firmware's mixer order. */
function motorLayout(airframe: number | null, count: number): ReadonlyArray<{ x: number; y: number }> {
  const d = 78;
  switch (airframe) {
    case 1:
      return [{ x: -60, y: 70 }, { x: 60, y: 70 }].slice(0, Math.max(count, 2));
    case 7:
      return [{ x: 0, y: 80 }];
    case 2:
      return [{ x: -d, y: -d }, { x: d, y: -d }, { x: d, y: d }, { x: -d, y: d }];
    case 3:
      return [{ x: 0, y: 95 }, { x: 95, y: 0 }, { x: -95, y: 0 }, { x: 0, y: -95 }];
    case 4:
      return [{ x: 0, y: 56 }, { x: d, y: -60 }, { x: 0, y: 96 }, { x: -d, y: -60 }];
    case 6:
      return [{ x: 0, y: 95 }, { x: d, y: -60 }, { x: -d, y: -60 }];
    default:
      return [{ x: d, y: d }, { x: d, y: -d }, { x: -d, y: d }, { x: -d, y: -d }];
  }
}
