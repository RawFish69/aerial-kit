import { Button, Tag } from '@blueprintjs/core';
import { Fragment, useState } from 'react';
import {
  FLIGHT_STATE_NAMES,
  LOG_SOURCE_NAMES,
  LogSource,
} from '../../protocol/constants';
import type { LogRecord } from '../../protocol/messages';
import type { LogView } from '../../session/types';
import { Notice, Panel } from '../panels';

/**
 * The blackbox.
 *
 * The first view in this app that shows something that is **not happening now**,
 * and almost every decision here follows from that one difference.
 *
 *  - **Nothing polls.** Every other tab asks the board on a timer, because the
 *    thing it draws moves. A recording has already stopped moving; asking again
 *    would return the same bytes. Reading is a button, not an interval.
 *  - **The transcript outlives the cable.** A hundred records pulled out of a
 *    log are still exactly as true after the port closes as before it, so this
 *    view does not clear when the link drops (`LogView` keeps them) — it stops
 *    claiming to be reading, because the rest is not coming.
 *  - **The denominator is the board's.** `count` comes from the board's own
 *    reply and is the only total drawn against. A percentage of a number this
 *    app made up would look identical and mean nothing.
 *  - **A gap is drawn as a gap.** `log get` answers a refusal with a status byte
 *    and no body. Splicing the records either side of one together would draw a
 *    curve that looks continuous and is not, so the chart is broken at every
 *    index in `holes` and the indices are listed underneath.
 *
 * **Two ways to ask, and the panel says which one produced what is on screen.**
 * `log get` is one round trip per record: the app asks for an index and gets a
 * record or a refusal, so a gap in the transcript is a *missing reply*. `log
 * stream` is a range the board pushes: the app asks once, and each frame after
 * that carries its own index and status, so a gap is something the **board
 * said**. Those are different kinds of evidence about the same memory, and a
 * panel that drew them identically would be claiming the stronger one from the
 * weaker — which is exactly the thing a person looking at a suspicious gap
 * needs to be able to tell apart. `log.mode` is that fact, and it is written
 * into the progress line, the last-read line and the holes notice.
 *
 * A board that does not answer the stream is not broken: reading it a record at
 * a time still works, and the button says so in the board's own terms
 * (`streamReason`) rather than vanishing. On the flash ring — 5 040 records —
 * one record per exchange is the difference between slow and unusable, which is
 * why the stream exists at all; on the fast and long rings, 384 each, it is
 * merely slower.
 */

/** One plotted quantity, and the record field it is read from.
 *
 *  `of` returns null for a record that does not carry the field — which is not
 *  an error and not a zero. Roadmap 2.4 appended the filtering fields, so a log
 *  read off a firmware that predates them has no filtered column at all, and a
 *  chart that drew it as zero would show a gyro that never moves. */
interface Axis {
  readonly label: string;
  readonly color: string;
  readonly of: (record: LogRecord) => number | null;
}

/**
 * Exported for the suite, which checks the *unit each series claims* against
 * the firmware that writes the field. A chart auto-scales to its data, so a
 * wrong unit is the whole error: it is invisible in the picture and wrong in
 * the reading.
 */
export interface Series {
  readonly id: string;
  readonly label: string;
  readonly unit: string;
  /** What the numbers are, in the board's terms — scale and sign included,
   *  because a chart of raw counts that does not say it is raw is a chart a
   *  person will read as degrees. */
  readonly note: string;
  readonly axes: readonly Axis[];
}

const A = 'var(--select)';
const B = 'var(--caution)';
const C = 'var(--normal)';
const D = 'var(--target)';

export const SERIES: readonly Series[] = [
  {
    id: 'attitude',
    label: 'Attitude',
    unit: 'degrees',
    note: 'Roll, pitch and yaw, in degrees.',
    axes: [
      { label: 'roll', color: A, of: (r) => r.rollDeg },
      { label: 'pitch', color: B, of: (r) => r.pitchDeg },
      { label: 'yaw', color: C, of: (r) => r.yawDeg },
    ],
  },
  {
    id: 'gyro',
    label: 'Gyro',
    unit: 'raw counts',
    note: 'Gyro, raw sensor units.',
    axes: [
      { label: 'x', color: A, of: (r) => r.gyro[0] },
      { label: 'y', color: B, of: (r) => r.gyro[1] },
      { label: 'z', color: C, of: (r) => r.gyro[2] },
    ],
  },
  {
    id: 'accel',
    label: 'Accelerometer',
    unit: 'raw counts',
    note: 'Accelerometer, raw sensor units.',
    axes: [
      { label: 'x', color: A, of: (r) => r.accel[0] },
      { label: 'y', color: B, of: (r) => r.accel[1] },
      { label: 'z', color: C, of: (r) => r.accel[2] },
    ],
  },
  {
    id: 'altitude',
    label: 'Altitude',
    unit: 'mm',
    note: 'Height above the start point, in mm.',
    axes: [{ label: 'altitude', color: A, of: (r) => r.altMm }],
  },
  {
    id: 'sticks',
    label: 'Sticks',
    unit: 'per-mille',
    note: 'Stick positions: roll, pitch, yaw, throttle.',
    axes: [
      { label: 'roll', color: A, of: (r) => r.stick[0] },
      { label: 'pitch', color: B, of: (r) => r.stick[1] },
      { label: 'yaw', color: C, of: (r) => r.stick[2] },
      { label: 'throttle', color: D, of: (r) => r.stick[3] },
    ],
  },
  {
    id: 'motors',
    label: 'Motor outputs',
    unit: '0 to 254, as a record stores it',
    note: 'Mixer output per motor, 0 to 254.',
    axes: [
      { label: 'M1', color: A, of: (r) => r.motors[0] },
      { label: 'M2', color: B, of: (r) => r.motors[1] },
      { label: 'M3', color: C, of: (r) => r.motors[2] },
      { label: 'M4', color: D, of: (r) => r.motors[3] },
    ],
  },
  {
    id: 'torque',
    label: 'Controller torque',
    unit: 'the board’s own units',
    note: 'Controller output before mixing, unitless.',
    axes: [
      { label: 'roll', color: A, of: (r) => r.torque[0] },
      { label: 'pitch', color: B, of: (r) => r.torque[1] },
      { label: 'yaw', color: C, of: (r) => r.torque[2] },
    ],
  },
  {
    id: 'filtering',
    label: 'Gyro filtering',
    unit: 'tenths of a degree per second',
    note: 'Gyro before and after filtering, in tenths of a degree per second.',
    axes: [
      { label: 'gyro x, unfiltered', color: A, of: (r) => r.gyro[0] },
      { label: 'gyro x, filtered', color: B, of: (r) => (r.gyroFiltered === null ? null : r.gyroFiltered[0]) },
      { label: 'gyro y, unfiltered', color: C, of: (r) => r.gyro[1] },
      { label: 'gyro y, filtered', color: D, of: (r) => (r.gyroFiltered === null ? null : r.gyroFiltered[1]) },
    ],
  },
  {
    id: 'tracking',
    label: 'Rate tracking',
    unit: 'tenths of a degree per second',
    note: 'Roll setpoint and filtered gyro.',
    axes: [
      { label: 'roll setpoint', color: A, of: (r) => (r.rateSetpoint === null ? null : r.rateSetpoint[0]) },
      { label: 'roll gyro, filtered', color: B, of: (r) => (r.rateSetpoint === null || r.gyroFiltered === null ? null : r.gyroFiltered[0]) },
      { label: 'pitch setpoint', color: C, of: (r) => (r.rateSetpoint === null ? null : r.rateSetpoint[1]) },
      { label: 'pitch gyro, filtered', color: D, of: (r) => (r.rateSetpoint === null || r.gyroFiltered === null ? null : r.gyroFiltered[1]) },
    ],
  },
  {
    id: 'pid',
    label: 'PID terms, roll',
    unit: 'percent of full torque',
    note: 'Roll P, I and D terms. ±127 means saturated.',
    axes: [
      { label: 'P', color: A, of: (r) => (r.pidP === null ? null : r.pidP[0]) },
      { label: 'I', color: B, of: (r) => (r.pidI === null ? null : r.pidI[0]) },
      { label: 'D', color: C, of: (r) => (r.pidD === null ? null : r.pidD[0]) },
    ],
  },
  {
    id: 'battery',
    label: 'Pack voltage',
    unit: 'millivolts',
    note: 'Battery voltage. Blank where the board had no reading.',
    axes: [{ label: 'pack', color: A, of: (r) => r.vbatMv }],
  },
  {
    id: 'shadow',
    label: 'Shadow controller',
    unit: 'percent of full torque',
    note: 'Shadow controller beside the active one. The shadow is never flown.',
    axes: [
      { label: 'roll, active', color: A, of: (r) => (r.shadowTorque === null ? null : r.torque[0]) },
      { label: 'roll, shadow', color: B, of: (r) => (r.shadowTorque === null ? null : r.shadowTorque[0]) },
      { label: 'pitch, active', color: C, of: (r) => (r.shadowTorque === null ? null : r.torque[1]) },
      { label: 'pitch, shadow', color: D, of: (r) => (r.shadowTorque === null ? null : r.shadowTorque[1]) },
    ],
  },
  {
    id: 'supervisor',
    label: 'Supervisor',
    unit: 'state and reason codes',
    note: 'Supervisor state (0 idle, 1 supervising, 2 tripped) and trip reason.',
    axes: [
      { label: 'state', color: A, of: (r) => r.supervisorState },
      { label: 'reason', color: B, of: (r) => r.supervisorReason },
    ],
  },
];

export function BlackboxView({
  log,
  busy,
  nowMs,
  streamReason,
  onSelect,
  onRefreshCount,
  onRead,
  onStream,
  onStop,
}: {
  log: LogView;
  busy: boolean;
  nowMs: number;
  /** Why the board cannot be asked to stream, or null when it can.
   *
   *  Not a boolean, because "this firmware does not answer `log stream`" and
   *  "this board does" are different readings and the button has to say which
   *  one it is looking at. `reasonFor` produces the sentence; this view only
   *  has to put it somewhere a person will read it. */
  streamReason: string | null;
  onSelect: (source: LogSource) => void;
  onRefreshCount: () => void;
  onRead: (count: number) => void;
  onStream: (count: number) => void;
  onStop: () => void;
}) {
  const [wanted, setWanted] = useState<Series['id']>('attitude');
  const [howMany, setHowMany] = useState('');

  const series = SERIES.find((entry) => entry.id === wanted) ?? SERIES[0]!;
  const age = log.atMs === null ? null : Math.max(0, nowMs - log.atMs);
  const requested = howMany.trim() === '' ? null : Number(howMany);
  const askable = requested === null || (Number.isFinite(requested) && requested > 0);
  const canRead = log.count !== null && log.count > 0 && askable && !log.reading && !busy;
  // Which kind of evidence the transcript is. Only meaningful once something has
  // been read; before that `log.mode` is null and nothing below is drawn.
  const streamed = log.mode === 'stream';

  return (
    <div className="stack" style={{ marginTop: 0 }}>
      <Panel
        title="Blackbox"
        note={
          log.atMs === null
            ? 'nothing has been asked of the board yet'
            : `the board answered ${formatAge(age ?? 0)} ago`
        }
        actions={
          <Button minimal onClick={onRefreshCount} disabled={log.source === null || busy}>
            Ask the count again
          </Button>
        }
      >
        <div className="row" role="group" aria-label="Log source" style={{ gap: 8, marginBottom: 12 }}>
          {([LogSource.FAST, LogSource.LONG, LogSource.FLASH] as const).map((source) => (
            <Button
              key={source}
              // Selected by what the *board* confirmed, not by what was asked
              // for: a device without the flash ring refuses it, and a picker
              // that lit the requested button would show a log that is not
              // selected — the one thing this panel exists to get right.
              active={log.source === source}
              aria-pressed={log.source === source}
              outlined={log.wanted === source && log.source !== source}
              onClick={() => onSelect(source)}
              disabled={busy}
            >
              {LOG_SOURCE_NAMES[source]}
            </Button>
          ))}
        </div>

        <p className="muted small" style={{ marginBottom: 12 }}>
          Fast and long logs are in RAM; the flash log survives power-off. A board may not have all three.
        </p>

        {log.error !== null && (
          <Notice intent="danger" role="alert" style={{ marginBottom: 12 }}>
            {log.error}
          </Notice>
        )}

        <dl className="kv">
          <dt>selected</dt>
          <dd>
            {log.source === null ? (
              <span className="muted">— none</span>
            ) : (
              <>
                <Tag minimal>{LOG_SOURCE_NAMES[log.source]}</Tag>
                {log.wanted !== null && log.wanted !== log.source
                  ? ` asked for ${LOG_SOURCE_NAMES[log.wanted]}`
                  : ''}
              </>
            )}
          </dd>
          <dt>records</dt>
          <dd>{log.count === null ? '—' : log.count}</dd>
        </dl>

        {log.source === null && (
          <p className="muted small" style={{ marginTop: 8 }}>
            {log.wanted === null
              ? 'Nothing has been selected, so a read would have no log to read. Pick one above.'
              : 'The board has not confirmed a log, so there is nothing to read and no count to read against.'}
          </p>
        )}

        {log.source !== null && log.count === null && (
          <p className="muted small">The board has not reported a record count.</p>
        )}
      </Panel>

      <Panel title="Read" note={`${log.records.length} record${log.records.length === 1 ? '' : 's'} held`}>
        <div className="row" style={{ gap: 8, marginBottom: 10 }}>
          <label htmlFor="log-how-many">records to read</label>
          <input
            id="log-how-many"
            type="number"
            min={1}
            style={{ width: 110 }}
            placeholder={log.count === null ? 'the whole log' : String(log.count)}
            value={howMany}
            aria-invalid={!askable}
            aria-describedby={!askable ? 'log-how-many-hint' : undefined}
            onChange={(event) => setHowMany(event.target.value)}
            disabled={log.reading}
          />
          <Button
            intent="primary"
            disabled={!canRead}
            onClick={() => onRead(requested ?? log.count ?? 0)}
          >
            Read {requested === null ? (log.count === null ? 'the log' : `all ${log.count}`) : `${requested}`}
          </Button>
          <Button
            // Enabled by the board's own capability, not by this app's wish: a
            // firmware that does not answer `log stream` leaves the read above
            // as the only way through, and the sentence below says so.
            disabled={!canRead || streamReason !== null}
            title={streamReason ?? undefined}
            onClick={() => onStream(requested ?? log.count ?? 0)}
          >
            Stream {requested === null ? (log.count === null ? 'the log' : `all ${log.count}`) : `${requested}`}
          </Button>
          {log.reading && (
            <Button intent="danger" onClick={onStop}>
              Stop
            </Button>
          )}
        </div>

        {!askable && (
          <p id="log-how-many-hint" className="small caution-text" role="alert" style={{ display: 'inline-block', marginBottom: 8 }}>
            Enter a positive record count (or leave blank to read the whole log).
          </p>
        )}

        <p className="muted small">
              {streamReason === null ? (
                <>
                  <strong>Read</strong> asks record by record; <strong>Stream</strong> has the board push them.
                </>
              ) : (
                <>
                  <strong>Read</strong> only on this board: {streamReason}.
                </>
              )}
            </p>

        {log.reading && log.total !== null && (
          <>
            <div
              className="meter"
              role="progressbar"
              aria-label="Log read progress"
              aria-valuenow={log.done}
              aria-valuemin={0}
              aria-valuemax={log.total}
            >
              <div className="meter-fill" style={{ width: `${(log.done / Math.max(1, log.total)) * 100}%` }} />
            </div>
            <p className="small muted">
              {log.done} of {log.total} {streamed ? 'pushed by the board' : 'asked for'}, of{' '}
              {log.count} the board holds.
            </p>
          </>
        )}

        {!log.reading && log.total !== null && (
          <p className="small muted" role="status">
            Last {streamed ? 'stream' : 'read'}: {log.done} of {log.total}{' '}
            {streamed ? 'pushed by the board' : 'asked for'}
            {log.holes.length > 0
              ? streamed
                ? `, and the board reported ${log.holes.length} of them as holes.`
                : `, and the board refused ${log.holes.length} of them.`
              : streamed
                ? ', and the board pushed every one.'
                : ', and the board answered every one.'}
          </p>
        )}

        {log.holes.length > 0 && (
          <Notice intent="warning" role="status">
            {streamed ? (
              <>
                The board reported {log.holes.length} hole
                {log.holes.length === 1 ? '' : 's'} in this range, at{' '}
                {log.holes.slice(0, 24).map((index) => `#${index}`).join(', ')}
                {log.holes.length > 24 ? ` and ${log.holes.length - 24} more` : ''}. It has no record
              at those indices.
              </>
            ) : (
              <>
                The board refused {log.holes.length} record{log.holes.length === 1 ? '' : 's'} in
                this range, at{' '}
                {log.holes.slice(0, 24).map((index) => `#${index}`).join(', ')}
                {log.holes.length > 24 ? ` and ${log.holes.length - 24} more` : ''}. They are drawn
              as breaks.
              </>
            )}
          </Notice>
        )}

        <p className="muted small">Records stay on this page until you pick another log. A full flash ring reads much faster with Stream.</p>
      </Panel>

      <Panel
        title={series.label}
        note={`${series.axes.length} trace${series.axes.length === 1 ? '' : 's'}, ${series.unit}`}
      >
        <div className="row" role="group" aria-label="Trace series" style={{ gap: 6, marginBottom: 12, flexWrap: 'wrap' }}>
          {SERIES.map((entry) => (
            <Button
              key={entry.id}
              small
              active={entry.id === series.id}
              aria-pressed={entry.id === series.id}
              onClick={() => setWanted(entry.id)}
            >
              {entry.label}
            </Button>
          ))}
        </div>

        <p className="muted small" style={{ marginBottom: 12 }}>{series.note}</p>

        {log.records.length === 0 ? (
          <p className="muted">
            {log.source === null
              ? 'Nothing has been read yet — pick a log above to plot traces.'
              : log.count === 0
                ? 'The selected log is empty (0 records), so there is nothing to draw.'
                : streamReason === null
                  ? 'Nothing has been read yet — click Read or Stream above to plot traces.'
                  : 'Nothing has been read yet — click Read above to plot traces.'}
          </p>
        ) : (
          <Chart records={log.records} holes={log.holes} series={series} />
        )}
      </Panel>

      <Notch records={log.records} />

      <Panel title="Records" note="oldest first, as the board gave them">
        {log.records.length === 0 ? (
          <p className="muted">Nothing has been read yet.</p>
        ) : (
          <>
            <div className="table-scroll" tabIndex={0} role="region" aria-label="Blackbox records">
              <table className="bp5-html-table bp5-html-table-bordered bp5-compact" style={{ width: '100%' }}>
                <thead>
                  <tr>
                    <th>#</th>
                    <th>t</th>
                    <th>roll</th>
                    <th>pitch</th>
                    <th>yaw</th>
                    <th>alt mm</th>
                    <th>M1–M4</th>
                    <th>state</th>
                  </tr>
                </thead>
                <tbody>
                  {log.records.slice(0, ROWS).map((record) => (
                    <tr key={record.index}>
                      <td>{record.index}</td>
                      <td>{record.timeMs}</td>
                      <td>{record.rollDeg.toFixed(1)}</td>
                      <td>{record.pitchDeg.toFixed(1)}</td>
                      <td>{record.yawDeg.toFixed(1)}</td>
                      <td>{record.altMm}</td>
                      <td>{record.motors.join(' ')}</td>
                      <td>{FLIGHT_STATE_NAMES[record.state] ?? record.state}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
            {log.records.length > ROWS && (
              <p className="muted small">Showing the first {ROWS} of {log.records.length}. The chart has all of them.</p>
            )}
          </>
        )}
      </Panel>
    </div>
  );
}

/** How many records the table draws before it stops. */
const ROWS = 200;

/**
 * Where the notches were sitting, from the last record read.
 *
 * A separate panel from the chart, and not a trace on it, because the unit is
 * different: the centres are hertz and the gyro is tenths of a degree per
 * second, and two quantities drawn against one scale is a chart that says one
 * of them is bigger than the other. What is worth seeing here is a *step* —
 * the bank finds a peak and moves onto it — and a step is a number with the
 * time it happened, not a curve.
 *
 * **The last record, not an average.** A tracking filter's whole job is to
 * move, and a mean centre over a flight is a number no notch ever sat at.
 *
 * Three readings are kept apart, and they are the reason this panel quotes the
 * board rather than computing anything:
 *
 *  - a centre of zero with nothing engaged means no *measurement* has put a
 *    slot in place — the bank is running and has not finished a window, and a
 *    slot with no measurement behind it is bypassed, so it filters nothing and
 *    has no centre to report. Zero here is a reading, not a placeholder.
 *  - a centre above zero with nothing engaged cannot happen on a board that
 *    speaks this record, and is shown as the contradiction it is.
 *  - both fields absent is a record from a firmware that predates them.
 */
function Notch({ records }: { records: readonly LogRecord[] }) {
  const last = records[records.length - 1];
  if (last === undefined) return null;

  if (last.notchHz === null || last.notchEngaged === null) {
    return (
      <Panel title="Notch centres" note="not in these records">
        <p className="muted small">No notch fields in these records: the firmware is older than them.</p>
      </Panel>
    );
  }

  const axes = ['x', 'y', 'z'] as const;
  return (
    <Panel
      title="Notch centres"
      note={`from record #${last.index}, t=${last.timeMs} ms — the last one read, not an average`}
    >
      <dl className="kv">
        {axes.map((axis, i) => {
          const hz = last.notchHz![i]!;
          const engaged = last.notchEngaged![i]!;
          return (
            <Fragment key={axis}>
              <dt>{axis}</dt>
              <dd>
                {hz === 0 && engaged === 0 ? (
                  <span className="muted">
                    0 Hz, no notch engaged yet
                  </span>
                ) : (
                  <>
                    <Tag minimal>{hz} Hz</Tag> {engaged} slot{engaged === 1 ? '' : 's'} engaged
                    {hz === 0 && engaged > 0 ? (
                      <span className="muted">
                        {' '}
                        — engaged with a centre of zero, which this firmware should not produce
                      </span>
                    ) : (
                      ''
                    )}
                  </>
                )}
              </dd>
            </Fragment>
          );
        })}
      </dl>
      <p className="muted small">One centre per axis: the lowest peak being tracked.</p>
    </Panel>
  );
}

/**
 * The traces, drawn on one pair of axes.
 *
 * The board's own scale, unnormalised: every axis shares the frame, and the
 * frame is the range the data actually spans — not one padded to look tidy. The
 * extremes are printed underneath because a chart with no numbers on it is a
 * shape, and a person reading a flight log wants to know whether that spike was
 * 2 degrees or 20.
 */
function Chart({
  records,
  holes,
  series,
}: {
  records: readonly LogRecord[];
  holes: readonly number[];
  series: Series;
}) {
  const width = 720;
  const height = 216;
  const padLeft = 56;
  const padRight = 18;
  const padTop = 18;
  const padBottom = 26;

  const first = records[0]!.index;
  const last = records[records.length - 1]!.index;
  const span = Math.max(1, last - first);
  // The axis key is read from the record the hole follows, so a refused record
  // is still a place on the x axis rather than a discontinuity the eye reads as
  // time compressing.
  const isHole = new Set(holes);

  const values = series.axes
    .flatMap((axis) => records.map((record) => axis.of(record)))
    .filter((value): value is number => value !== null);
  // Every axis absent is not a chart with a flat line in it — it is a chart of
  // a field this board's records do not carry, and there is nothing honest to
  // draw. Reported before the frame is drawn rather than after.
  if (values.length === 0) {
    const older =
      records.every((record) => record.gyroFiltered === null) ||
      records.every((record) => record.timeUs === null) ||
      records.every((record) => record.pidP === null) ||
      records.every((record) => record.shadowTorque === null) ||
      records.every((record) => record.supervisorState === null);
    return (
      <p className="muted">
        None of this series’ fields are in the records that were read, so there is nothing to draw.
        {older ? ' This board’s firmware is older than these fields.' : ''}
      </p>
    );
  }
  const min = Math.min(...values);
  const max = Math.max(...values);
  // A flat trace has a range of zero, and dividing by it would put every point
  // at NaN — which renders as an empty chart that looks like a broken read.
  const range = max - min || 1;
  const showZero = min < 0 && max > 0;
  const fmtTick = (value: number) => (Number.isInteger(value) ? String(value) : value.toFixed(1));

  const x = (index: number) => padLeft + ((index - first) / span) * (width - padLeft - padRight);
  const y = (value: number) => height - padBottom - ((value - min) / range) * (height - padTop - padBottom);

  return (
    <>
      <svg
        className="bb-chart-svg"
        viewBox={`0 0 ${width} ${height}`}
        width="100%"
        role="img"
        aria-label={`${series.label} over records #${first} to #${last}, range ${fmtTick(min)} to ${fmtTick(max)} ${series.unit}`}
      >
        <rect x="0" y="0" width={width} height={height} fill="var(--sunken)" stroke="var(--rule-strong)" />
        <line x1={padLeft} x2={width - padRight} y1={y(min)} y2={y(min)} stroke="var(--rule)" />
        <line x1={padLeft} x2={width - padRight} y1={y(max)} y2={y(max)} stroke="var(--rule)" />
        {showZero && (
          <>
            <line
              x1={padLeft}
              x2={width - padRight}
              y1={y(0)}
              y2={y(0)}
              stroke="var(--rule-strong)"
              strokeDasharray="2 4"
            />
            <text x={padLeft - 6} y={y(0) + 4} textAnchor="end" className="bb-chart-axis-text">
              0
            </text>
          </>
        )}
        <text x={padLeft - 6} y={y(max) + 4} textAnchor="end" className="bb-chart-axis-text">
          {fmtTick(max)}
        </text>
        <text x={padLeft - 6} y={y(min) + 4} textAnchor="end" className="bb-chart-axis-text">
          {fmtTick(min)}
        </text>
        <text x={padLeft} y={height - 8} textAnchor="start" className="bb-chart-axis-text">
          #{first}
        </text>
        {last !== first && (
          <text x={width - padRight} y={height - 8} textAnchor="end" className="bb-chart-axis-text">
            #{last}
          </text>
        )}
        {series.axes.map((axis) => (
          <g key={axis.label}>
            {runs(records, axis).map((run, i) =>
              run.length === 1 ? (
                <circle
                  key={i}
                  cx={x(run[0]!.index)}
                  cy={y(axis.of(run[0]!)!)}
                  r="3"
                  fill={axis.color}
                />
              ) : (
                <polyline
                  key={i}
                  fill="none"
                  stroke={axis.color}
                  strokeWidth="1.75"
                  strokeLinejoin="round"
                  strokeLinecap="round"
                  points={run
                    .map((record) => `${x(record.index)},${y(axis.of(record)!)}`)
                    .join(' ')}
                />
              ),
            )}
          </g>
        ))}
        {[...isHole].map((index) => (
          <line
            key={index}
            x1={x(index)}
            x2={x(index)}
            y1={padTop}
            y2={height - padBottom}
            stroke="var(--warning)"
            strokeWidth="1.25"
            strokeDasharray="3 3"
          >
            <title>Gap at record #{index}</title>
          </line>
        ))}
      </svg>

      <div className="row" style={{ gap: 16, marginTop: 8, flexWrap: 'wrap' }}>
        {series.axes.map((axis) => {
          const own = records
            .map((record) => axis.of(record))
            .filter((value): value is number => value !== null);
          return (
            <span key={axis.label} className="small">
              <span className="chart-swatch" style={{ background: axis.color }} aria-hidden="true" />
              {axis.label}{' '}
              <span className="muted mono">
                {own.length === 0
                  ? 'not in these records'
                  : `${Math.min(...own)} … ${Math.max(...own)}`}
              </span>
            </span>
          );
        })}
        <span className="small muted">
          record #{first} to #{last}
          {holes.length > 0 ? `, ${holes.length} refused` : ''}
        </span>
      </div>
    </>
  );
}

/**
 * The records an axis can actually draw, split into runs that are consecutive.
 *
 * This is the whole of "drawn as breaks", and there are two reasons a run ends.
 * The first is a refused record: a polyline joins its points in order, so one
 * left in the middle would be a straight line across a gap the board declined
 * to fill — a curve that looks like flight data and is not. The gap is found
 * from the indices rather than from `holes` because a refusal is *absent* from
 * `records`: `logGet` returns null for one, so there is no element to mark, and
 * the index it would have had is the only trace it leaves.
 *
 * The second is a record that does not carry the field at all — a version-2
 * record's filtering columns. That is a break for the same reason and a
 * different one: not "the board would not say" but "this firmware has no such
 * field", and the run ends either way because joining across it would draw a
 * value the record never held.
 */
function runs(records: readonly LogRecord[], axis: Axis): LogRecord[][] {
  const out: LogRecord[][] = [];
  let current: LogRecord[] = [];
  for (const record of records) {
    const absent = axis.of(record) === null;
    const jumped =
      current.length > 0 && record.index !== current[current.length - 1]!.index + 1;
    if ((absent || jumped) && current.length > 0) {
      out.push(current);
      current = [];
    }
    if (!absent) current.push(record);
  }
  if (current.length > 0) out.push(current);
  return out;
}

function formatAge(ms: number): string {
  if (ms < 1000) return `${ms} ms`;
  if (ms < 60_000) return `${(ms / 1000).toFixed(1)} s`;
  return `${Math.floor(ms / 60_000)} min ${Math.round((ms % 60_000) / 1000)} s`;
}
