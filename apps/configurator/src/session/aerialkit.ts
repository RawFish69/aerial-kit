import { Feature, has, reasonFor } from '../protocol/features';
import {
  CalibrateVerb,
  LOG_SOURCE_NAMES,
  LOG_STREAM_MAX_HZ,
  LogSource,
  LogStreamStatus,
  MissionVerb,
  OutputKind,
  OutputTestOp,
  OutputTestStatus,
  PreflightStatus,
  PreflightVerdict,
  PREFLIGHT_MAX_LINES,
  SENSOR_TOPICS_ORDERED,
  SetStatus,
  setStatusName,
} from '../protocol/constants';
import {
  AerialKitClient,
  CorrelationError,
  LinkClosedError,
  TimeoutError,
  type ParamDescriptor,
} from '../protocol/client';
import type {
  CalibrationState,
  LogRecord,
  LogSourceReply,
  LogStreamFrame,
  MissionState,
  OutputTestAnswer,
  OutputTestRequest,
  ParameterValue,
  Status,
  Telemetry,
} from '../protocol/messages';
import { ProtocolError } from '../protocol/messages';
import { DEMO_PRODUCT, type Transport } from '../transport/types';
import { limitationsFor } from './limitations';
import type {
  ArmedState,
  CalibrationView,
  Identity,
  Limitation,
  LogView,
  MissionView,
  OutputView,
  ParameterRow,
  Permission,
  PreflightLineView,
  PreflightView,
  SensorAnswer,
  Session,
  SessionEvent,
  SessionSnapshot,
  WriteRecord,
} from './types';

/**
 * The armed state is read from frames, so it is only ever as fresh as the last
 * one. A board that armed since would look exactly like one that had not, so
 * past this bound the state is `unknown` and unknown is not disarmed.
 */
export const DEFAULT_STALE_AFTER_MS = 2000;

/** How often STATUS is asked for when no telemetry is arriving. */
export const DEFAULT_POLL_MS = 500;

/**
 * How often `rc channels` is asked for while a view is watching.
 *
 * Faster than the status poll because the two answer different questions: a
 * status frame says whether the aircraft is armed, which does not need to be
 * smooth, and this one is a person moving a stick and watching a bar. Twenty a
 * second looks like movement, and its replies leave most of a 115200 link free
 * for the parameter reads happening beside it.
 */
export const DEFAULT_RC_POLL_MS = 50;

/**
 * How often the sensor round is asked for while a view is watching.
 *
 * Much slower than the receiver, because the two are not the same kind of
 * reading. A sensor round is **five** round trips rather than one, and what it
 * returns is mostly things that do not change — a driver name, an alignment, a
 * set of pack thresholds. The numbers that do move are a pressure and a pack
 * voltage, which a person reads as "16.4 volts" and not as a trace. Once a
 * second is faster than anybody reads those and slow enough that the five
 * exchanges do not crowd the parameter reads sharing the link.
 */
export const DEFAULT_SENSOR_POLL_MS = 1000;

/**
 * How often `motor telemetry` is asked for while a view is watching.
 *
 * Slower than the receiver and faster than the sensors, and neither number is
 * arbitrary. A motor's speed follows a throttle stick, so it moves on the scale
 * of a person's hand — five a second is smooth enough to watch a number climb
 * and slow enough to leave the link alone. It is deliberately not the
 * receiver's ten: the two are never wanted at once (one is read with a
 * transmitter in hand and the other with the props off), so there is no reason
 * for this one to compete with a parameter read at that rate.
 */
export const DEFAULT_MOTOR_POLL_MS = 200;

/**
 * How often a running calibration session is asked how it is getting on.
 *
 * Faster than the sensors and slower than the receiver, and the number is set
 * by what the panel draws. A calibration is a *progress bar over a session that
 * ends*: the console's own client polls it four times a second so a person
 * waiting on a gyro calibration sees the sample count climb rather than a blank
 * page, and `main.c` advances the session a sample at a time from the flight
 * loop, so there is something new to read most times it is asked. A second
 * would make a five-hundred-sample session look like it was doing nothing for
 * long stretches; ten a second would spend the link on a bar chart.
 */
export const DEFAULT_CALIBRATION_POLL_MS = 250;

/**
 * How many records are read between two progress publishes.
 *
 * Not every record: the flash ring holds 5 040 on the F405, and a React
 * update per record would spend more time rendering a progress bar than the
 * link spends fetching what it is a progress bar for. Not every fifty either —
 * on a 115200 cable a record is a few milliseconds, so a bar that moved once a
 * second would look like a read that had stalled.
 */
export const LOG_PROGRESS_EVERY = 10;
/** How long a running stream may go without a frame before it is called
 *  stalled. Frames come at LOG_STREAM_HZ (tens a second), so three seconds is
 *  dozens missed in a row. */
const LOG_STREAM_QUIET_MS = 3000;

/**
 * The rate a pushed log read asks for, which is the fastest the firmware will
 * send.
 *
 * A log is already recorded, so the question is not "how fast can this be
 * followed" but "how quickly can this be got out of the way" — which is the
 * fastest rate the board will agree to, not a rate chosen here. The firmware
 * clamps it and answers with what it will actually send, so asking for the cap
 * is asking for the board's own number rather than this app's opinion of it.
 */
const LOG_STREAM_HZ = LOG_STREAM_MAX_HZ;

/** The status poll while a view draws the attitude live: 20 Hz, which is what
 *  a 3D model needs to move rather than jump, and one round trip at a time. */
export const DEFAULT_ATTITUDE_POLL_MS = 50;

/** How long a non-zero telemetry agreement may go without a frame before the
 *  app says so. Long enough that a slow board is not accused. */
export const STREAM_GRACE_MS = 1500;

const MAX_EVENTS = 200;

export interface AerialKitSessionOptions {
  readonly now?: () => number;
  readonly staleAfterMs?: number;
  readonly pollMs?: number;
  /** How often `rc channels` is polled while something is watching. */
  readonly rcPollMs?: number;
  /** How often `motor telemetry` is polled while something is watching. */
  readonly motorPollMs?: number;
  /** How often the sensor round is polled while something is watching. */
  readonly sensorPollMs?: number;
  /** How often a running calibration session is polled while a view follows
   *  it. */
  readonly calibrationPollMs?: number;
  /** The status poll's period while a view watches the attitude. */
  readonly attitudePollMs?: number;
  readonly streamGraceMs?: number;
  /**
   * Whether to read every row's help text after the table is usable.
   *
   * On by default, and off in tests that are about something else and should
   * not have to account for ninety-two extra round trips. It is *not* a way to
   * turn metadata off: the `param info` walk is part of `refresh()` and always
   * runs when the board claims the capability.
   */
  readonly readHelp?: boolean;
  /**
   * The link is already open.
   *
   * Set when something had to talk to the board *before* deciding what board it
   * was — which is exactly what firmware detection is. Opening an already-open
   * port twice is a hazard on a real device, so rather than hope every
   * transport is idempotent, the caller says so.
   */
  readonly linkAlreadyOpen?: boolean;
}

/**
 * AerialKit, from the configurator's side.
 *
 * The whole class exists to keep four facts apart that a simpler client would
 * merge: what was requested, what the board echoed, what the running firmware
 * applied, and what will survive a power cycle. The class is written so that a
 * write cannot quietly read as "done" — `WriteRecord.echoed` is set only from a
 * status byte, `applied` is three-valued with `null` meaning "this firmware
 * cannot establish it", and every construction site that leaves `applied` at
 * something other than `true` also supplies `notAppliedBecause`. So the one
 * claim the wire supports is the one claim the interface shows.
 */
export class AerialKitSession implements Session {
  private readonly now: () => number;
  private readonly staleAfterMs: number;
  private readonly pollMs: number;
  private readonly rcPollMs: number;
  private readonly attitudePollMs: number;
  /** Whether a view is drawing the attitude, which speeds the status poll up. */
  private attitudeWatchers = 0;
  /** One status exchange at a time: at 20 Hz a slow answer would otherwise
   *  stack requests in the client's queue behind it. */
  private pollBusy = false;
  private readonly sensorPollMs: number;
  private readonly motorPollMs: number;
  private readonly calibrationPollMs: number;
  private readonly streamGraceMs: number;
  private readonly linkAlreadyOpen: boolean;
  private readonly readHelp: boolean;
  /** Guards the help pass against a second `refresh()` starting one while the
   *  first is still walking, which on a slow link is easy to trigger by
   *  reconnecting. */
  private helpPassRunning = false;

  private client: AerialKitClient | null = null;
  private pollTimer: ReturnType<typeof setInterval> | null = null;
  private rcTimer: ReturnType<typeof setInterval> | null = null;
  private motorTimer: ReturnType<typeof setInterval> | null = null;
  private sensorTimer: ReturnType<typeof setInterval> | null = null;
  /** One receiver or sensor round at a time. Without this a board slower than
   *  the interval collects a queue of them, and the picture falls further
   *  behind the sticks the longer the tab is open. */
  private rcBusy = false;
  private sensorBusy = false;
  private motorBusy = false;
  private calBusy = false;
  private calTimer: ReturnType<typeof setInterval> | null = null;
  private streamGraceTimer: ReturnType<typeof setTimeout> | null = null;
  private readonly listeners = new Set<() => void>();

  private state: SessionSnapshot;
  /** The live snapshot object. React reads this by identity, so it is replaced
   *  rather than mutated — a mutated snapshot is a render that never happens. */
  private rows: ParameterRow[] = [];
  private events: SessionEvent[] = [];
  private writesInFlight = false;
  /** Set by `stopLog`, cleared at the start of every read. A flag rather than a
   *  timer handle because a read is one long awaited loop, not an interval: the
   *  loop is what has to notice, and it notices between records. */
  private logAbort = false;
  /**
   * The range a pushed stream is filling, or null when none is running.
   *
   * The accumulator has to live here rather than inside the request, because
   * the frames arrive on the client's push route *after* the request has been
   * answered and outside any promise this class is holding. A stream ends when
   * a frame says `DONE`, not when an await returns, so there is nothing for a
   * `try`/`finally` to unwind — which is exactly why the `DONE` frame exists.
   */
  private logStream: {
    readonly total: number;
    readonly records: LogRecord[];
    readonly holes: number[];
    done: number;
    /** The log this range belongs to; a frame for another is not ours. */
    readonly source: LogSource;
    /** Set once the board has acknowledged *this* request. Frames before that
     *  are from a stream an earlier request left running: the board answers
     *  requests in order, so everything the old stream pushed is on the wire
     *  before this request's reply. */
    accepted: boolean;
    /** Indices already filed, so a frame that arrives twice counts once. */
    readonly seen: Set<number>;
  } | null = null;
  /** A stream that has gone quiet: no frame for LOG_STREAM_QUIET_MS. */
  private logStreamWatchdog: ReturnType<typeof setTimeout> | null = null;

  constructor(
    private readonly transport: Transport,
    options: AerialKitSessionOptions = {},
  ) {
    this.now = options.now ?? (() => Date.now());
    this.staleAfterMs = options.staleAfterMs ?? DEFAULT_STALE_AFTER_MS;
    this.pollMs = options.pollMs ?? DEFAULT_POLL_MS;
    this.rcPollMs = options.rcPollMs ?? DEFAULT_RC_POLL_MS;
    this.attitudePollMs = options.attitudePollMs ?? DEFAULT_ATTITUDE_POLL_MS;
    this.sensorPollMs = options.sensorPollMs ?? DEFAULT_SENSOR_POLL_MS;
    this.motorPollMs = options.motorPollMs ?? DEFAULT_MOTOR_POLL_MS;
    this.calibrationPollMs = options.calibrationPollMs ?? DEFAULT_CALIBRATION_POLL_MS;
    this.streamGraceMs = options.streamGraceMs ?? STREAM_GRACE_MS;
    this.readHelp = options.readHelp ?? true;
    this.linkAlreadyOpen = options.linkAlreadyOpen ?? false;
    this.state = this.blank();
  }

  // ---- the snapshot -------------------------------------------------------

  private blank(): SessionSnapshot {
    return {
      phase: 'closed',
      failure: null,
      openedAtMs: null,
      transport: this.transport.info,
      identity: null,
      parameters: [],
      readError: null,
      readProgress: null,
      live: { status: null, telemetry: null, armed: 'unknown', lastSeenMs: null, stale: true },
      telemetry: { agreedHz: null, received: 0, lastFrameMs: null },
      rc: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
      motors: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
      sensors: { answers: {}, error: null, atMs: null, watching: false, rounds: 0, failed: 0 },
      outputs: blankOutputs(),
      preflight: blankPreflight(),
      calibration: blankCalibration(),
      mission: blankMission(),
      log: blankLog(),
      unsaved: null,
      permission: {
        allowed: false,
        reason: 'not connected — there is nothing to write to yet',
      },
      limitations: [],
      events: [],
      counts: { frames: 0, telemetry: 0, issues: 0, writes: 0 },
    };
  }

  get snapshot(): SessionSnapshot {
    return this.state;
  }

  subscribe(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Replaces state without telling anyone. Used to get a new live view into
   *  place *before* anything derived from it is computed — the write
   *  permission, the limitation list. Computing those from the previous state
   *  is a bug that reads as a correct answer, which is the worst kind. */
  private set(patch: Partial<SessionSnapshot>): void {
    this.state = { ...this.state, ...patch };
  }

  private publish(patch: Partial<SessionSnapshot>): void {
    this.set(patch);
    for (const listener of this.listeners) listener();
  }

  /** Republish everything that follows from the current state. Called after
   *  `set()`, never instead of it. */
  private publishDerived(): void {
    this.publish({
      permission: this.permission(),
      counts: this.counts(),
      limitations: this.limitations(),
      events: this.events,
    });
  }

  /** Appends to the log *and* publishes it. An event that only lands on the
   *  next unrelated publish is an event that can be lost, and the log is where
   *  a person goes when something has already gone wrong. */
  private event(level: SessionEvent['level'], text: string): void {
    this.events = [...this.events, { atMs: this.now(), level, text }].slice(-MAX_EVENTS);
    this.publish({ events: this.events });
  }

  // ---- connecting ---------------------------------------------------------

  async open(): Promise<void> {
    if (this.client !== null) return;
    this.publish({ phase: 'opening', failure: null });
    this.event('info', `opening ${this.transport.info.label} — ${this.transport.info.detail}`);

    try {
      if (!this.linkAlreadyOpen) await this.transport.open();
    } catch (error) {
      this.fail(message(error));
      return;
    }

    const client = new AerialKitClient(this.transport, {
      onTelemetry: (frame) => this.onTelemetry(frame),
      onLogFrame: (frame) => this.onLogFrame(frame),
      onClosed: (reason) => this.onClosed(reason),
      onDecodeIssue: (issue) => {
        this.event('warn', issue);
        this.publish({ counts: this.counts() });
      },
    });
    this.client = client;
    this.publish({ phase: 'identifying', openedAtMs: this.now() });
    this.startPolling();
  }

  private fail(text: string): void {
    this.event('error', text);
    this.publish({ phase: 'failed', failure: text, permission: deny(text) });
  }

  private counts() {
    const stats = this.client?.stats;
    return {
      frames: stats?.frames ?? 0,
      telemetry: stats?.telemetry ?? 0,
      issues: stats?.issues ?? 0,
      writes: stats?.writes ?? 0,
    };
  }

  private onClosed(reason: string): void {
    this.stopTimers();
    this.event('warn', `the link closed: ${reason}`);
    // The armed state is not merely old now — there is no link to refresh it
    // from, so it is unknown and stays unknown.
    this.set({
      live: { ...this.state.live, armed: 'unknown', stale: true },
      // The channel list goes the same way, and for a stronger reason: a bar
      // chart is read as *now* in a way a label is not. A frozen set of sticks
      // on a closed port would say a person is still holding a transmitter.
      rc: { ...this.state.rc, state: null, atMs: null, watching: false, error: reason },
      // The motor speeds go with the channel list, and for the strongest
      // version of the same reason: of everything on this screen a stale speed
      // is the one somebody could act on. A frozen "0 rpm" left over a closed
      // port reads as a motor that is not turning, which is exactly the thing a
      // person checks before putting a hand near a prop.
      motors: { ...this.state.motors, state: null, atMs: null, watching: false, error: reason },
      // The sensors go with them, and this one is not a matter of taste: a
      // voltage is read as the pack in front of you and a driver name as the
      // hardware fitted. Keeping either on screen after the port closed would
      // have the app describe an aircraft it is no longer hearing, which is the
      // same lie as a frozen bar chart with a stronger consequence — somebody
      // might go looking for a sensor that the *next* board does not have.
      sensors: { ...this.state.sensors, answers: {}, atMs: null, watching: false, error: reason },
      // The outputs go with the sensors, and the hold is the sharpest case on
      // this screen. The list is a fact about the board that was just
      // unplugged, so it is dropped rather than left for the next board to
      // contradict. The hold is dropped for a reason of its own: a hold is the
      // one thing here that made the aircraft do something, the board's own
      // timeout is what ends it now, and this app has no way left to ask — so a
      // panel still counting down would be counting down from a number nobody
      // is enforcing.
      outputs: blankOutputs(reason),
      // The blackbox goes the *other* way, and the difference is the point. A
      // bar chart is read as "now", so a frozen one lies about a person holding
      // a transmitter; a log record is read as "what happened", and the records
      // already back are still exactly as true after the cable is pulled. Only
      // the read stops, because the rest of it is not coming — and that is said
      // in the error rather than by emptying the chart.
      log: { ...this.state.log, reading: false, error: reason },
    });
    // And the range a stream was filling is dropped, because no more of it is
    // coming. The records already back stay in the state above — they are a
    // recording of something that happened — but the accumulator is a claim
    // about a read still in flight, and this one is not.
    this.logStream = null;
    this.disarmLogWatchdog();
    this.publish({
      phase: 'failed',
      failure: reason,
      permission: deny('the link is closed, so nothing can be sent'),
      counts: this.counts(),
      limitations: this.limitations(),
    });
  }

  private onTelemetry(frame: Telemetry): void {
    const at = this.now();
    this.lastFrameAt = at;
    this.streamStarved = false;
    if (this.streamGraceTimer !== null) {
      clearTimeout(this.streamGraceTimer);
      this.streamGraceTimer = null;
    }
    this.set({
      live: {
        ...this.state.live,
        status: frame,
        telemetry: frame,
        armed: armedFrom(frame),
        lastSeenMs: 0,
        stale: false,
      },
      telemetry: {
        ...this.state.telemetry,
        received: this.state.telemetry.received + 1,
        lastFrameMs: at,
      },
    });
    this.publishDerived();
  }

  private limitations(): Limitation[] {
    return limitationsFor({
      noPersistence: this.noPersistence,
      // Not "agreed to a rate and nothing yet" — a board is allowed a moment to
      // start. Only after the grace has passed with nothing arriving is that a
      // fact worth telling someone.
      streamPromisedNotDelivered: this.streamStarved,
      // Read off the identity rather than kept in a field of its own, so there
      // is one copy of the board's answer. Before `hello` returns there is no
      // identity, and `null` is the right reading then too: this app does not
      // yet know what the board supports, which is what null means.
      capabilities: this.state.identity?.features ?? null,
    });
  }

  private noPersistence = false;
  private streamStarved = false;

  // ---- reading ------------------------------------------------------------

  async refresh(): Promise<void> {
    const client = this.client;
    if (client === null) return;
    this.publish({ phase: this.state.identity === null ? 'identifying' : 'reading' });

    let identity: Identity;
    let unsaved: number | null;
    try {
      const hello = await client.hello();
      identity = {
        product: hello.product,
        protocolVersion: hello.protocolVersion,
        parameterCount: hello.parameterCount,
        changedSinceSaved: hello.changedSinceSaved,
        features: hello.features,
        configHash: hello.configHash,
        isDemo: hello.product === DEMO_PRODUCT,
      };
      // The board's own count of what differs from flash, which is the only
      // trustworthy starting point: a page that assumed zero would tell someone
      // their board had nothing unsaved when it had.
      const changed = Number(hello.changedSinceSaved);
      unsaved =
        hello.changedSinceSaved.trim() !== '' && Number.isFinite(changed) ? changed : null;
    } catch (error) {
      this.fail(`the board did not answer hello: ${message(error)}`);
      return;
    }

    this.event(
      identity.isDemo ? 'warn' : 'info',
      identity.isDemo
        ? `identified as ${identity.product} — a simulated board in this page, not hardware`
        : `identified as ${identity.product}, protocol ${identity.protocolVersion}, ` +
          `${identity.parameterCount} parameters`,
    );
    this.publish({ identity, phase: 'reading', unsaved });

    const read: ParameterValue[] = [];
    try {
      const items = await client.paramList(identity.parameterCount, (done, total) => {
        this.publish({ readProgress: { done, total } });
      });
      read.push(...items);
    } catch (error) {
      this.publish({
        readError: `the table stopped after ${read.length} of ${identity.parameterCount}: ${message(error)}`,
      });
      this.event('error', `reading the parameter table failed: ${message(error)}`);
    }

    // Keyed by the board's own index, and nothing is joined by name. A name the
    // board's two walks disagree about is a fact about the board and is
    // reported as one, below — it must not silently borrow its neighbour's
    // range, which is what the previous name-keyed lookup did.
    this.rows = read.map((item) => ({
      index: item.index,
      name: item.name,
      boardValue: item.value,
      edited: null,
      meta: null,
      metaUnavailable: null,
      write: null,
      changedFromBoot: false,
    }));

    this.event('info', `read ${this.rows.length} of ${identity.parameterCount} parameters`);
    // Ready before the descriptions arrive. The values are what a person came
    // for and they are all here; the ranges and groupings are a second pass, so
    // that a slow board shows its table rather than an empty one.
    this.publish({
      parameters: this.rows,
      phase: 'ready',
      readProgress: null,
      readError: this.state.readError,
      permission: this.permission(),
      limitations: this.limitations(),
    });

    await this.readMetadata(client, identity);
    // Deliberately not awaited: help is prose, the table is already usable, and
    // ninety-two more round trips should not hold up the end of `refresh()`.
    if (this.readHelp) void this.readHelpText(client);

    await this.pollOnce();
  }

  /**
   * The board's description of each row, from `param info`.
   *
   * This is a reading, not a lookup, and every way it can fail produces a
   * sentence on the rows rather than a silent gap:
   *
   *  - the board has no `PARAM_INFO` bit, or no capability word at all, and the
   *    rows say which;
   *  - a row the board said is too large for one frame gets the board's reason;
   *  - a row the board's *two* walks disagree about — described at an index that
   *    the value walk gave a different name — is marked as a disagreement, which
   *    is the one failure a name-keyed join could never have shown.
   *
   * Nothing here falls back to a file. The build-time snapshot this replaces was
   * 32 rows against a 92-parameter board, and its staleness was invisible
   * *because* the join was by name and a missing name looked like a parameter
   * with no range.
   */
  private async readMetadata(client: AerialKitClient, identity: Identity): Promise<void> {
    const served = await this.fetchMetadata(client, identity);
    if ('why' in served) {
      const why = served.why;
      this.rows = this.rows.map((row) => ({ ...row, meta: null, metaUnavailable: why }));
      this.event('warn', `parameter descriptions are not available: ${why}`);
      this.publish({ parameters: this.rows, limitations: this.limitations() });
      return;
    }

    const byIndex = new Map<number, ParamDescriptor>();
    for (const descriptor of served.descriptors) byIndex.set(descriptor.index, descriptor);

    this.rows = this.rows.map((row) => {
      const descriptor = byIndex.get(row.index);
      if (descriptor === undefined) {
        return {
          ...row,
          meta: null,
          metaUnavailable:
            `the board described ${served.descriptors.length} parameters and said ` +
            'nothing about this one',
        };
      }
      if (descriptor.meta !== null && descriptor.meta.name !== row.name) {
        // Both walks came off the same board, so a disagreement is the board
        // contradicting itself rather than the app misreading it. Show the
        // board's value-walk name (that is the one the writes address) and say
        // what the description walk called it.
        return {
          ...row,
          meta: null,
          metaUnavailable:
            `the board's description of index ${row.index} is named ` +
            `\`${descriptor.meta.name}\` and its value is named \`${row.name}\` — ` +
            'the two walks disagree, so this app will not put one row\'s range beside the other\'s name',
        };
      }
      return { ...row, meta: descriptor.meta, metaUnavailable: descriptor.unavailable };
    });

    const described = this.rows.filter((row) => row.meta !== null).length;
    this.event(
      described === this.rows.length ? 'info' : 'warn',
      `the board described ${described} of ${this.rows.length} parameters`,
    );
    this.publish({
      parameters: this.rows,
      readProgress: null,
      limitations: this.limitations(),
    });
  }

  private async fetchMetadata(
    client: AerialKitClient,
    identity: Identity,
  ): Promise<{ descriptors: readonly ParamDescriptor[] } | { why: string }> {
    const capabilities = identity.features;
    if (capabilities !== null && !has(capabilities, Feature.PARAM_INFO)) {
      // The board answered the capability word and left this bit clear, which is
      // an explicit "no". Asking anyway would be asking a question that has been
      // answered.
      const why = reasonFor(capabilities, Feature.PARAM_INFO, 'param info');
      if (why !== null) return { why };
    }
    // `capabilities === null` reaches here: the reply ended before the word, so
    // nothing on the wire says whether this board answers `param info`. One
    // round trip settles it — a board that predates the command replies 0x7F,
    // which is a readable answer and not a timeout — and a measured "it answered
    // 0x7F" is worth more to a person than "this app cannot tell" repeated
    // ninety-two times.
    try {
      const descriptors = await client.paramInfoList(identity.parameterCount, (done, total) => {
        this.publish({ readProgress: { done, total } });
      });
      return { descriptors };
    } catch (error) {
      const heard =
        capabilities === null
          ? "this board's `hello` carried no capability word, so this app asked `param info` " +
            'once to find out'
          : 'this board claims `param info` in its capability word, so this app asked';
      return { why: `${heard}, and ${message(error)}` };
    }
  }

  /**
   * Every row's prose, one `param help` walk each.
   *
   * One row failing does not stop the pass — a board that refuses one index has
   * not stopped having help for the others — but it does get recorded, on the
   * event log and by leaving that row's `help` at null, which the panel renders
   * as "not read" rather than as "this board has none".
   */
  private async readHelpText(client: AerialKitClient): Promise<void> {
    if (this.helpPassRunning) return;
    this.helpPassRunning = true;
    let failed = 0;
    try {
      for (const row of this.rows) {
        if (row.meta === null) continue;
        if (client.isClosed) return;
        try {
          const help = await client.paramHelp(row.index);
          this.replaceRow(row.index, (current) =>
            current.meta === null ? current : { ...current, meta: { ...current.meta, help } },
          );
        } catch (error) {
          failed++;
          const why = message(error);
          this.replaceRow(row.index, (current) =>
            current.meta === null
              ? current
              : { ...current, meta: { ...current.meta, help: null }, metaUnavailable: why },
          );
        }
      }
      if (failed > 0) {
        this.event('warn', `help text did not arrive for ${failed} parameter(s)`);
      }
    } finally {
      this.helpPassRunning = false;
    }
  }

  async reread(index: number): Promise<void> {
    const client = this.client;
    if (client === null) return;
    try {
      const item = await client.paramGet(index);
      if (item === null) {
        this.event('warn', `the board no longer has a parameter at index ${index}`);
        return;
      }
      this.replaceRow(index, (row) => ({
        ...row,
        boardValue: item.value,
        edited: null,
        changedFromBoot: false,
      }));
    } catch (error) {
      this.event('error', `re-reading ${index} failed: ${message(error)}`);
    }
  }

  private replaceRow(index: number, update: (row: ParameterRow) => ParameterRow): void {
    this.rows = this.rows.map((row) => (row.index === index ? update(row) : row));
    this.publish({ parameters: this.rows, counts: this.counts() });
  }

  // ---- writing ------------------------------------------------------------

  private permission(): Permission {
    if (this.client === null || this.client.isClosed) {
      return deny('the link is closed, so nothing can be sent');
    }
    if (this.state.phase !== 'ready' && this.state.phase !== 'reading') {
      return deny('the parameter table has not been read yet');
    }
    const { armed, stale, lastSeenMs } = this.state.live;
    if (lastSeenMs === null && armed === 'unknown') {
      return deny(
        'no frame carrying the armed state has arrived yet. A board that is ' +
          'armed and one that is not look identical until one does.',
      );
    }
    if (stale) {
      return deny(
        `the armed state is ${lastSeenMs ?? 0} ms old and this app stops trusting ` +
          `it at ${this.staleAfterMs} ms — the aircraft may have armed since.`,
      );
    }
    if (armed === 'armed') {
      return {
        allowed: false,
        reason:
          'the board says it is armed. This app does not write to an armed ' +
          'aircraft; disarm it and the write will be enabled.',
      };
    }
    if (armed === 'unknown') {
      return deny('the board reported a flight state this build does not recognise');
    }
    return {
      allowed: true,
      reason: 'the board reports disarmed, read within the last ' + this.staleAfterMs + ' ms',
    };
  }

  edit(index: number, value: string): void {
    this.replaceRow(index, (row) => ({ ...row, edited: value }));
  }

  revert(index: number): void {
    this.replaceRow(index, (row) => ({ ...row, edited: null }));
  }

  async write(index: number): Promise<void> {
    const row = this.rows.find((item) => item.index === index);
    if (row === undefined || row.edited === null) return;

    const permission = this.permission();
    const requested = row.edited;

    // The gate is checked here rather than in the view, so a keyboard shortcut,
    // a test and a button all pass through the same door.
    if (!permission.allowed) {
      this.recordRefusedLocally(index, requested, permission.reason);
      return;
    }

    await this.send(index, requested);
  }

  private recordRefusedLocally(index: number, requested: string, reason: string): void {
    this.event('warn', `refused locally: ${reason}`);
    this.replaceRow(index, (row) => ({
      ...row,
      write: {
        requested,
        echoed: false,
        applied: null,
        // The same status the *board* now answers with, used here for the same
        // refusal on the near side of the wire. It used to be a locally
        // invented `BOARD_REFUSED_WRITE` — a wire status this app made up to
        // describe something that never reached the wire, which meant a reader
        // could not tell a refusal that came back from the board from one this
        // app took it upon itself to make. Both are now the firmware's own
        // status 5, and `notAppliedBecause` is what says which side said it.
        status: SetStatus.REFUSED_ARMED,
        message: reason,
        atMs: this.now(),
        notAppliedBecause: 'it was never sent',
      },
    }));
  }

  private async send(index: number, requested: string): Promise<void> {
    const client = this.client;
    if (client === null) return;
    this.writesInFlight = true;
    try {
      const reply = await client.paramSet(index, requested);
      const echoed = reply.status === SetStatus.OK;

      // The parameter's own row, re-read rather than assumed. The board's
      // answer to `set` carries no value, so the only way to know what it now
      // holds is to ask — and for a float the board rounds and prints, so the
      // value that comes back may not be the text that went out.
      let boardValue: string | null = null;
      if (echoed) {
        // Its own try: the set has *happened* once the board said OK, and a
        // read-back that timed out does not undo it. Inside the outer try it
        // used to turn an accepted write into a recorded failure - "the
        // exchange did not complete" - for a value the board now holds, and
        // the unsaved count missed it.
        try {
          const item = await client.paramGet(index);
          boardValue = item?.value ?? null;
        } catch (error) {
          this.event('warn', `${this.rows[index]?.name ?? index}: written, but the read-back failed: ${message(error)}`);
        }
      }

      // Application is a *capability* here, not an inference from the reply
      // byte. The reply carries no application field on any revision — it is a
      // status and a sentence — so what this reads is the board's own statement
      // in HELLO about whether a successful set re-applies the configuration.
      // Three-valued and all three reachable:
      //
      //   true   echoed, and the board claims APPLIES_ON_WRITE
      //   false  the board refused it, so nothing was applied
      //   null   echoed, and the board cannot say — no word, or the bit clear
      //
      // `null` must never be spelled `true`. A board whose HELLO ended before
      // the capability word is not a board that re-applies, and a board that
      // reports the word without the bit is one whose own answer is "a set
      // moves the table and nothing else".
      const applies = has(this.state.identity?.features ?? null, Feature.APPLIES_ON_WRITE);
      const applied: boolean | null = !echoed ? false : applies ? true : null;

      const record: WriteRecord = {
        requested,
        // Set only here, and only from a status byte. This is the one line in
        // the app that decides whether a write may be called echoed.
        echoed,
        applied,
        status: reply.status,
        message: reply.message,
        atMs: this.now(),
        // Absent exactly when the board established it. `notAppliedBecause`
        // describes why this app is *not* calling it applied, so a write that
        // was applied has nothing to explain — and a write that was not needs
        // the sentence whether it is null or false. Spread rather than set to
        // `undefined`, so the property is absent rather than present-and-empty
        // and a caller reading `'notAppliedBecause' in record` is not misled.
        ...(applied === true
          ? {}
          : { notAppliedBecause: echoed ? NOT_APPLIED : 'the board refused it' }),
      };

      this.event(
        echoed ? 'info' : 'warn',
        echoed
          ? `${this.rows[index]?.name ?? index}: board now holds ${boardValue ?? '?'} (echoed; application not established)`
          : `${this.rows[index]?.name ?? index}: refused — ${setStatusName(reply.status)}` +
              (reply.message !== '' ? `: ${reply.message}` : ''),
      );

      this.replaceRow(index, (row) => ({
        ...row,
        boardValue: boardValue ?? row.boardValue,
        // Only the edit that was sent is cleared: one typed while the write
        // was in flight is a newer intention, and used to be thrown away.
        edited: echoed && row.edited === requested ? null : row.edited,
        write: record,
        // A write that landed is by definition a change the board has not been
        // told to keep.
        changedFromBoot: echoed ? true : row.changedFromBoot,
      }));

      if (echoed) {
        const unsaved = (this.state.unsaved ?? 0) + 1;
        this.publish({ unsaved });
      }
      this.publish({ permission: this.permission(), counts: this.counts() });
    } catch (error) {
      this.event('error', `writing ${index} failed: ${message(error)}`);
      this.replaceRow(index, (row) => ({
        ...row,
        write: {
          requested,
          echoed: false,
          applied: null,
          status: SetStatus.NO_SUCH_PARAMETER,
          message: message(error),
          atMs: this.now(),
          notAppliedBecause: 'the exchange did not complete',
        },
      }));
    } finally {
      this.writesInFlight = false;
    }
  }

  /**
   * Sends every staged value, and keeps going past a refusal.
   *
   * Parameters are independent — a bad rate gain is not a reason to leave a
   * bad receiver calibration unsent — so one refusal does not stop the rest.
   * What *does* stop it is the gate closing: a telemetry frame may arrive
   * mid-run saying the aircraft just armed, and that is a reason to stop
   * sending anything at all.
   */
  async writeAll(): Promise<{ written: number; refused: number; stopped: boolean }> {
    const staged = this.rows.filter((row) => row.edited !== null);
    let written = 0;
    let refused = 0;
    for (const row of staged) {
      // The status poll stands aside while writes are in flight - which in a
      // run of writes is nearly always - so the armed state aged past its
      // bound part-way through, the gate closed and the run stopped: 25 of 45
      // values of a backup restored on a 40 ms link. The run reads the armed
      // state itself when it is half-way to stale, between two writes.
      const last = this.lastFrameAt;
      if (last === null || this.now() - last > this.staleAfterMs / 2) {
        await this.refreshArmedState();
      }
      if (!this.permission().allowed) {
        this.event('warn', `stopped before ${row.name}: the write gate closed mid-run`);
        return { written, refused, stopped: true };
      }
      await this.send(row.index, row.edited!);
      const record = this.rows.find((item) => item.index === row.index)?.write;
      if (record?.echoed === true) written++;
      else refused++;
    }
    this.event('info', `${written} written, ${refused} refused`);
    return { written, refused, stopped: false };
  }

  async save(): Promise<void> {
    const client = this.client;
    if (client === null) return;
    try {
      const reply = await client.paramSave();
      if (reply.status === SetStatus.OK) {
        this.noPersistence = false;
        this.event('info', 'the board saved its parameters');
        this.publish({ unsaved: 0, limitations: this.limitations() });
        return;
      }
      if (reply.status === SetStatus.NOWHERE_TO_SAVE) {
        this.noPersistence = true;
        this.event('warn', 'the board has nowhere to save — this does not survive a power cycle');
        this.publish({ limitations: this.limitations() });
        return;
      }
      if (reply.status === SetStatus.REFUSED_ARMED) {
        // The board's own gate, not this app's. It arrives when the aircraft
        // armed since this app's last reading of its state — a race the
        // near-side gate narrows and cannot close, which is exactly why the
        // far side needs its own.
        this.event('warn', 'the board refused to save: the aircraft is armed');
        return;
      }
      this.event('warn', `the board refused to save: ${setStatusName(reply.status)}`);
    } catch (error) {
      this.event('error', `saving failed: ${message(error)}`);
    }
  }

  /**
   * Put parameters back to the values this build was compiled with.
   *
   * `index === null` resets the whole table. Both forms are refused by this
   * app's near-side gate while the aircraft is armed, and both are refused
   * again by the board — the request is a *write*, and it is the same
   * `writable` gate on the far side that answers a set.
   *
   * **This is the one action in the app that changes many parameters at once,
   * and it is why the reply is not thrown away.** After a successful reset the
   * rows are re-read rather than recomputed: the board's defaults are the
   * board's, and a client that filled the table in from its own idea of what
   * the defaults are would be a second authority for the same numbers.
   *
   * What is deliberately *not* here is a reset that then saves. A reset lands
   * in the running table and in the unsaved count like any other write; making
   * it survive a power cycle is a separate act with its own button, and the
   * two must not be one click.
   */
  async resetParameters(index: number | null): Promise<boolean> {
    const client = this.client;
    if (client === null) return false;

    const permission = this.permission();
    if (!permission.allowed) {
      this.event('warn', `refused locally: ${permission.reason}`);
      return false;
    }

    try {
      // Branched rather than passed through, because the client's two modes
      // are two different calls and not one call with a flag. A `number | null`
      // argument would not compile there, deliberately.
      const reply =
        index === null ? await client.paramDefault(null) : await client.paramDefault(index);
      if (reply.status !== SetStatus.OK) {
        this.event(
          'warn',
          `the board would not reset: ${setStatusName(reply.status)}` +
            (reply.message !== '' ? `: ${reply.message}` : ''),
        );
        return false;
      }
      this.event(
        'info',
        index === null
          ? 'the board put every parameter back to its build defaults'
          : `the board put parameter ${index} back to its build default`,
      );
      // Re-read rather than assume. `refresh` walks the table with `param get`
      // and publishes, so the rows, the unsaved count and the hash all come
      // from the board's own answer to "what do you hold now".
      await this.refresh();
      return true;
    } catch (error) {
      this.event('error', `resetting failed: ${message(error)}`);
      return false;
    }
  }

  // ---- streaming ----------------------------------------------------------

  async stream(hz: number): Promise<number> {
    const client = this.client;
    if (client === null) return 0;
    try {
      const agreed = await client.subscribe(hz);
      this.event(
        'info',
        agreed === 0
          ? `the board will not stream on this link (asked for ${hz} Hz)`
          : `the board agreed to ${agreed} Hz`,
      );
      this.set({
        telemetry: {
          agreedHz: agreed,
          received: this.state.telemetry.received,
          lastFrameMs: this.state.telemetry.lastFrameMs,
        },
      });

      // An agreement is not a stream. If none arrives inside the grace, say so
      // rather than leaving a person waiting on a link that will never carry
      // one — which is exactly what the host simulator does.
      if (this.streamGraceTimer !== null) clearTimeout(this.streamGraceTimer);
      this.streamStarved = false;
      if (agreed > 0) {
        this.streamGraceTimer = setTimeout(() => {
          this.streamGraceTimer = null;
          this.streamStarved = true;
          this.event(
            'warn',
            `agreed to ${agreed} Hz and no frame has arrived in ${this.streamGraceMs} ms — ` +
              'subscribed is not the same fact as receiving',
          );
          this.publishDerived();
        }, this.streamGraceMs);
      }
      this.publishDerived();
      return agreed;
    } catch (error) {
      this.event('error', `the telemetry request failed: ${message(error)}`);
      return 0;
    }
  }

  // ---- the receiver -------------------------------------------------------

  /**
   * Start or stop polling `rc channels`.
   *
   * The board is not asked for this until a view says it is looking, and that
   * is a decision about the link rather than about the tabs. Every rc poll is a
   * full round trip on a wire that also carries the parameter table and the
   * status poll; a page that polled it always would make a person's parameter
   * writes slower for a chart nobody has open.
   *
   * Asking immediately on `true` matters for the same reason the status poll
   * runs at connect: a tab that opened onto a blank chart for a tenth of a
   * second and then filled would look like a receiver fault.
   */
  watchRc(on: boolean): void {
    if (this.state.rc.watching === on) return;
    this.set({ rc: { ...this.state.rc, watching: on } });

    if (!on) {
      if (this.rcTimer !== null) clearInterval(this.rcTimer);
      this.rcTimer = null;
      this.publish({ rc: this.state.rc });
      return;
    }

    this.publish({ rc: this.state.rc });
    void this.refreshRc();
    if (this.rcTimer !== null) clearInterval(this.rcTimer);
    this.rcTimer = setInterval(() => {
      void this.refreshRc();
    }, this.rcPollMs);
  }

  /**
   * One `rc channels` exchange.
   *
   * **The failure sentence is kept beside the last reading rather than
   * replacing it, and that is the honest shape.** A board that answers nine
   * polls in ten has a receiver worth looking at; replacing its channels with
   * an error every time one times out would make a working link look broken,
   * and dropping the error would make a broken link look quiet. So the reading
   * keeps its own arrival time and the panel puts the age next to it, and the
   * error is a separate field the panel shows *above* it.
   *
   * A refusal is not retried differently from a success: unlike telemetry
   * there is no agreement to starve, and a board that stops answering is
   * exactly what the age is for.
   */
  async refreshRc(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    // The same rule the status poll follows: a write in flight is a person
    // waiting, and a rc poll queued ahead of it in the client's own queue would
    // only make the write look slower than it is.
    if (this.writesInFlight || this.rcBusy) return;
    this.rcBusy = true;
    try {
      const state = await client.rcChannels();
      this.set({
        rc: {
          ...this.state.rc,
          state,
          error: null,
          atMs: this.now(),
          polls: this.state.rc.polls + 1,
          failed: 0,
        },
      });
      // Published through the derived path, not with `publish({ rc })`: the rc
      // reading does not move the permission, but it is one more frame on the
      // link and the counters are what a person checks when the page feels
      // slow.
      this.publishDerived();
    } catch (error) {
      // Not an event per failure. At twenty polls a second an unreachable
      // board would fill the log in under a minute and bury whatever else went
      // wrong; the count and the sentence on the panel are where this belongs,
      // and one event is emitted when failures *start*, so the log still has
      // the moment it began.
      const first = this.state.rc.failed === 0;
      this.set({ rc: { ...this.state.rc, error: message(error), failed: this.state.rc.failed + 1 } });
      if (first) this.event('warn', `reading the receiver failed: ${message(error)}`);
      this.publishDerived();
    } finally {
      this.rcBusy = false;
    }
  }

  // ---- the motors ---------------------------------------------------------

  /**
   * Whether this board's capability word claims `motor telemetry`.
   *
   * **No board in this tree sets the bit**, because no board has a DShot
   * capture port — so on every board that exists today this returns false and
   * the panel says which opcode it would need. That is the honest reading of a
   * capability word, and the same one `answersSensors` makes: a board that sent
   * no word at all is `false` too, because "this app cannot tell" is not "yes".
   */
  private answersMotors(): boolean {
    const features = this.state.identity?.features;
    if (features === null || features === undefined) return false;
    return (features & Feature.MOTOR_TELEMETRY) !== 0;
  }

  /**
   * Start or stop polling `motor telemetry`. The same shape as `watchRc`, with
   * one difference that matters: **a board that does not claim the capability
   * is not asked at all.** The panel is unavailable with the reason on it, and
   * a poll that would earn five `0x7F` answers a second is five round trips
   * spent learning nothing. The check is the same reading the panel uses, so
   * the two cannot disagree about whether this board answers.
   */
  watchMotors(on: boolean): void {
    if (this.state.motors.watching === on) return;
    const watching = on && this.answersMotors();
    this.set({ motors: { ...this.state.motors, watching } });

    if (!watching) {
      if (this.motorTimer !== null) clearInterval(this.motorTimer);
      this.motorTimer = null;
      this.publish({ motors: this.state.motors });
      return;
    }

    this.publish({ motors: this.state.motors });
    void this.refreshMotors();
    if (this.motorTimer !== null) clearInterval(this.motorTimer);
    this.motorTimer = setInterval(() => {
      void this.refreshMotors();
    }, this.motorPollMs);
  }

  /**
   * One `motor telemetry` exchange.
   *
   * The failure rule is the receiver's: the last reading is kept beside the
   * error rather than replaced by it, and `atMs` is what says how old it is.
   *
   * **One rule here has no twin on the receiver, and it is the one that
   * matters: a zero is never smoothed over.** The reply carries the board's own
   * three answers apart, and this method does not collapse them — a `NONE` from
   * the board is stored as a `NONE`, a motor the board has not heard from keeps
   * its flag clear, and a motor that answered "not turning" is stored as a
   * measured zero. The panel is what draws the difference; nothing on the way
   * there is allowed to lose it.
   */
  async refreshMotors(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (this.writesInFlight || this.motorBusy) return;
    this.motorBusy = true;
    try {
      const state = await client.motorTelemetry();
      this.set({
        motors: {
          ...this.state.motors,
          state,
          error: null,
          atMs: this.now(),
          polls: this.state.motors.polls + 1,
          failed: 0,
        },
      });
      this.publishDerived();
    } catch (error) {
      // One event when failures start, never one per attempt — at five polls a
      // second an unreachable board would fill the log inside a minute.
      const first = this.state.motors.failed === 0;
      this.set({
        motors: {
          ...this.state.motors,
          error: message(error),
          failed: this.state.motors.failed + 1,
        },
      });
      if (first) this.event('warn', `reading the motors failed: ${message(error)}`);
      this.publishDerived();
    } finally {
      this.motorBusy = false;
    }
  }

  // ---- the sensors --------------------------------------------------------

  /**
   * Start or stop polling `sensor info`. The same shape as `watchRc`, and the
   * same two reasons: nothing is asked for on a tab nobody has open, and
   * turning it on asks immediately so the tab does not open onto emptiness.
   *
   * **A board whose capability word does not cover the opcode is not asked at
   * all.** The tab is unavailable with that reason written on it, and a poll
   * that would earn five `0x7F` answers a second is five round trips spent
   * learning nothing. The check is the same `features` reading the tab rail
   * uses, so the two cannot disagree about whether this board answers.
   */
  watchSensors(on: boolean): void {
    if (this.state.sensors.watching === on) return;
    const watching = on && this.answersSensors();
    this.set({ sensors: { ...this.state.sensors, watching } });

    if (!watching) {
      if (this.sensorTimer !== null) clearInterval(this.sensorTimer);
      this.sensorTimer = null;
      this.publish({ sensors: this.state.sensors });
      return;
    }

    this.publish({ sensors: this.state.sensors });
    void this.refreshSensors();
    if (this.sensorTimer !== null) clearInterval(this.sensorTimer);
    this.sensorTimer = setInterval(() => {
      void this.refreshSensors();
    }, this.sensorPollMs);
  }

  /** Whether this board's capability word claims `sensor info`. An old board —
   *  one that sent no word at all — does not, which is a fact about the bytes
   *  rather than an inference. */
  private answersSensors(): boolean {
    const features = this.state.identity?.features;
    if (features === null || features === undefined) return false;
    return (features & Feature.SENSOR_INFO) !== 0;
  }

  /**
   * One pass over every sensor topic.
   *
   * **A round is a round: the answers are swapped in together, or none of them
   * are.** Asking five topics one at a time and publishing each as it arrives
   * would draw a panel whose sections are a few hundred milliseconds apart,
   * which on a slow link is a visible stagger and reads as a fault. The set
   * goes in at once and carries one arrival time, so the age on the panel is
   * the age of the picture rather than of its oldest corner.
   *
   * The previous round is kept on failure, like the receiver's, and for the
   * same reason: a board that answers nine rounds in ten has sensors worth
   * looking at. `atMs` is what says the reading is old; the error sits above it.
   */
  async refreshSensors(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (this.writesInFlight || this.sensorBusy) return;
    this.sensorBusy = true;
    try {
      const answers: Record<number, SensorAnswer> = {};
      for (const { topic } of SENSOR_TOPICS_ORDERED) {
        answers[topic] = await client.sensorInfo(topic);
      }
      this.set({
        sensors: {
          ...this.state.sensors,
          answers,
          error: null,
          atMs: this.now(),
          rounds: this.state.sensors.rounds + 1,
          failed: 0,
        },
      });
      this.publishDerived();
    } catch (error) {
      // One event when failures start, never one per attempt: at a round a
      // second this would fill the log inside a minute on a board that has
      // gone away, burying whatever else went wrong.
      const first = this.state.sensors.failed === 0;
      this.set({
        sensors: { ...this.state.sensors, error: message(error), failed: this.state.sensors.failed + 1 },
      });
      if (first) this.event('warn', `reading the sensors failed: ${message(error)}`);
      this.publishDerived();
    } finally {
      this.sensorBusy = false;
    }
  }

  // ---- the outputs, and the one command that drives one -------------------

  /** Whether this board's capability word claims `output info` and
   *  `output test`. **Both bits, deliberately**: the read is useless without
   *  the verb beside it if a person came here to spin something, and the verb
   *  is dangerous without the read, because a panel that cannot say which pads
   *  exist has nothing to name. A board that claims only one of the two is a
   *  board this app does not drive. */
  private answersOutputs(): boolean {
    const features = this.state.identity?.features ?? null;
    return has(features, Feature.OUTPUT_INFO) && has(features, Feature.OUTPUT_TEST);
  }

  /** Why this board cannot be asked for its outputs, or `null` when it can.
   *  Names whichever of the two opcodes is missing, because a person reading
   *  the reason is going to go looking for that opcode in the firmware. */
  outputsRefusal(): string | null {
    const features = this.state.identity?.features ?? null;
    return (
      reasonFor(features, Feature.OUTPUT_INFO, 'output info') ??
      reasonFor(features, Feature.OUTPUT_TEST, 'output test')
    );
  }

  /**
   * Read the board's output descriptors.
   *
   * A read rather than a poll: this is the shape of the aircraft — how many
   * pads, which are servos, which are reversed — and it does not change while a
   * person watches it. There is no timer here on purpose, and the difference
   * from `watchSensors` is not inconsistency: a sensor reading is a value that
   * goes stale, a list of pads is not.
   *
   * A board whose capability word does not cover the opcodes is not asked. The
   * tab says why instead, which is the same rule the sensor poll follows.
   */
  async refreshOutputs(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (!this.answersOutputs()) return;
    if (this.writesInFlight) return;
    this.set({ outputs: { ...this.state.outputs, listing: true } });
    this.publishDerived();
    try {
      const list = await client.outputInfo();
      this.set({
        outputs: { ...this.state.outputs, list, error: null, atMs: this.now(), listing: false },
      });
      // A board that answers NONE or TOO_MANY is not a failure and gets no
      // event: both are the board describing itself, and a person reading the
      // panel has the sentence in front of them. An event here would put the
      // same words in the log with a warning colour on them.
      this.publishDerived();
    } catch (error) {
      const first = this.state.outputs.error === null;
      this.set({
        outputs: { ...this.state.outputs, error: message(error), listing: false },
      });
      if (first) this.event('warn', `reading the outputs failed: ${message(error)}`);
      this.publishDerived();
    }
  }

  /**
   * Hold one output, or stop.
   *
   * **This is the one place in this app that makes an aircraft do something**,
   * and every rule in it is a safety property rather than a style:
   *
   *  - Nothing is sent at all when the capability word does not cover the
   *    opcodes. A frame that spins a motor is the last thing to send to a build
   *    that would answer it with `0x7F` — and on an old board the answer would
   *    be indistinguishable from a refusal if the client did not check first.
   *  - A link failure is thrown. A hold whose answer never came is a hold this
   *    app does not know the state of, and the caller has to know that rather
   *    than see a stopped motor drawn as a success.
   *  - A *board* refusal is returned, not thrown: "the aircraft is armed" is a
   *    policy the board applied, and the panel shows that sentence. Throwing it
   *    would collapse it with "the cable fell out", which is a different
   *    afternoon's work and a different thing to do about it.
   *
   * `untilMs` is derived from the reply's own `remainingMs` against this
   * process's clock. A countdown drawn from the request would be counting the
   * number the app asked for rather than the number the board agreed to.
   */
  async outputTest(request: OutputTestRequest): Promise<OutputTestAnswer> {
    const client = this.client;
    if (client === null || client.isClosed) {
      throw new Error('the link is closed, so nothing was sent to the board');
    }
    if (!this.answersOutputs()) {
      throw new Error(
        'this board does not answer `output info` and `output test`, so nothing was sent',
      );
    }

    const isStop = request.op === OutputTestOp.STOP;
    this.set({ outputs: { ...this.state.outputs, testError: null } });

    let answer: OutputTestAnswer;
    try {
      answer = await client.outputTest(request);
    } catch (error) {
      // The hold is forgotten rather than kept: this app cannot say whether the
      // board is driving anything, and a panel left showing a hold it cannot
      // confirm is the one thing worse than showing nothing.
      this.set({
        outputs: {
          ...this.state.outputs,
          test: null,
          holding: null,
          untilMs: null,
          testError: message(error),
        },
      });
      this.event('warn', `sending an output test failed: ${message(error)}`);
      this.publishDerived();
      throw error;
    }

    const stopped = isStop || answer.status !== OutputTestStatus.OK;
    this.set({
      outputs: {
        ...this.state.outputs,
        test: answer,
        holding: stopped ? null : { kind: answer.kind, index: answer.index },
        untilMs: stopped ? null : this.now() + answer.remainingMs,
        testError: null,
      },
    });
    // One line per accepted hold, and none for a stop: a hold is a deliberate
    // act that moves a control surface and belongs in the log beside the
    // writes, while a stop is the thing a person does to make it safe.
    if (!stopped) {
      this.event(
        'info',
        `holding ${answer.kindName ?? `kind ${answer.kind}`} ${answer.index} at ` +
          `${answer.levelPct}% for up to ${answer.remainingMs} ms`,
      );
    }
    this.publishDerived();
    return answer;
  }

  /**
   * Stop whatever is held, unconditionally.
   *
   * Sent whether or not this app believes something is running, because the
   * client that has lost track of the state is exactly who a stop is for — the
   * board answers it before it checks anything else. It is not sent when the
   * board has no output test at all, since there is then nothing it could have
   * been driving.
   */
  async stopOutputs(): Promise<OutputTestAnswer> {
    return this.outputTest({
      op: OutputTestOp.STOP,
      kind: this.state.outputs.holding?.kind ?? OutputKind.MOTOR,
      index: this.state.outputs.holding?.index ?? 0,
      levelPct: 0,
    });
  }

  /** Forget the local record of a hold without sending anything. For a link
   *  that has closed, where the board's own timeout is what ends it and this
   *  app has no way to ask. */
  forgetOutputHold(): void {
    this.set({
      outputs: { ...this.state.outputs, holding: null, untilMs: null, test: null },
    });
    this.publishDerived();
  }

  /**
   * End a hold whose deadline has passed, because the board did.
   *
   * **This is not housekeeping — it is the difference between a panel that
   * reports and one that asserts.** The board stops driving an output
   * `AK_PROTO_OUTPUT_TEST_MAX_MS` after the last request that named it,
   * whether or not this app is still listening, and that is exactly what makes
   * a hold safe across a link that dies. So `untilMs` is the *board's*
   * deadline: the moment it passes, the output is at zero, and a row still
   * drawn as running is this app claiming a state the board has already left.
   *
   * It is reached in two ways, and only one of them is the ordinary one. A
   * screen holding a button renews inside the window, so this fires for a
   * release whose stop never made it out, or for a hold the *board* ended
   * without answering — `wire_test_outputs` re-reads the arm gate on every
   * frame it builds, so an aircraft that arms mid-hold stops the output with a
   * console line and no reply at all. This app cannot tell those apart from the
   * board's own timeout, and it does not pretend to: what it can say is that
   * the deadline it was given has passed.
   */
  private expireOutputHold(): void {
    const { holding, untilMs } = this.state.outputs;
    if (holding === null || untilMs === null) return;
    if (this.now() < untilMs) return;
    this.event(
      'info',
      `the hold on ${holding.kind === OutputKind.SERVO ? 'servo' : 'motor'} ` +
        `${holding.index + 1} lapsed: the board ends a hold it has not heard about again`,
    );
    this.forgetOutputHold();
  }

  // ---- the checklist ------------------------------------------------------

  /**
   * Walk the board's whole preflight checklist, once.
   *
   * The walk is index-then-offset and the two loops are in that order
   * deliberately. **Index zero first, always**, because that is the request the
   * firmware rebuilds the record on: a walk that started at index 3 would be
   * reading the *previous* walk's checklist, and one that interleaved the outer
   * index would be assembling a list out of two different readings. The count
   * that first answer carries is the denominator for everything after it.
   *
   * Each line is walked by offset until the sentence is whole. `sentenceLength`
   * is the sentence's own length and not the page's, which is what makes the
   * loop's termination condition a fact the board stated rather than a guess
   * about how much fits in a frame — a reader that compared a page against the
   * frame's capacity would stop one byte short of the end and show a fault
   * without its cause.
   *
   * **A short page is a real case and the loop is bounded anyway.** If the board
   * ever stopped advancing — a page of length zero below `sentenceLength` — the
   * loop would spin forever against a board that is answering, which is worse
   * than an error because there is nothing to time out. The `progress` check
   * turns that into a stated failure instead.
   *
   * Half a checklist with the error above it is more use than an empty panel, so
   * what was assembled before a failure stays in the snapshot. That is the same
   * rule the blackbox transcript follows and for the same reason: the board has
   * already given it.
   */
  async readPreflight(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (!this.answersPreflight()) return;
    if (this.state.preflight.reading) return;

    this.publish({ preflight: { ...this.state.preflight, reading: true, error: null } });

    const lines: PreflightLineView[] = [];
    let declared: number | null = null;

    try {
      for (let index = 0; index < PREFLIGHT_MAX_LINES; index++) {
        const first = await client.preflightPage(index, 0);

        // The board is telling us it has none. Only reachable on the first
        // page — the count comes back with every later answer — but handled
        // here rather than assumed away, because it is the one answer that
        // carries no count and so cannot be turned into a denominator.
        if (first.status === PreflightStatus.NONE) {
          declared = 0;
          break;
        }

        // Off the end. `first.count` is the board's own number, stated on the
        // refusal precisely so a reader that walked too far can see where the
        // end was instead of inferring it from how many pages it happened to
        // get.
        if (first.status === PreflightStatus.NO_INDEX) {
          declared = first.count;
          break;
        }

        // The first page fixes the count for the rest of the walk. A record
        // that changes size mid-walk is two records, and reporting the second
        // one's lines under the first one's count would be a number the board
        // never stated about the list being drawn.
        if (declared === null) declared = first.count;
        if (declared !== first.count) {
          throw new Error(
            `the board's checklist changed size mid-read: it said ${declared} lines and ` +
              `now says ${first.count}`,
          );
        }

        let detail = first.detail;
        let offset = detail.length;

        while (offset < first.sentenceLength) {
          const page = await client.preflightPage(index, offset);
          if (page.status !== PreflightStatus.OK || page.detail.length === 0) {
            throw new Error(
              `the board stopped answering mid-sentence at line ${index}, ${offset} of ` +
                `${first.sentenceLength} bytes`,
            );
          }
          detail += page.detail;
          offset += page.detail.length;
        }

        lines.push({
          index,
          name: first.name ?? '',
          verdict: first.verdict ?? PreflightVerdict.FACT,
          detail,
        });

        if (lines.length >= declared) break;
      }

      this.set({
        preflight: { lines, declared, error: null, atMs: this.now(), reading: false },
      });
      this.publishDerived();
    } catch (error) {
      this.set({
        preflight: {
          lines: lines.length > 0 ? lines : this.state.preflight.lines,
          declared: declared ?? this.state.preflight.declared,
          error: message(error),
          atMs: this.state.preflight.atMs,
          reading: false,
        },
      });
      this.event('warn', `reading the checklist failed: ${message(error)}`);
      this.publishDerived();
    }
  }

  /** Whether this board's capability word claims `preflight`. The same reading
   *  the tab rail uses, so the two cannot disagree about whether this board
   *  answers — and `null`, an old board that sent no word, is not a yes. */
  private answersPreflight(): boolean {
    const features = this.state.identity?.features;
    if (features === null || features === undefined) return false;
    return (features & Feature.PREFLIGHT) !== 0;
  }

  // ---- the mission --------------------------------------------------------

  /**
   * Ask one mission verb and keep the board's whole answer.
   *
   * **The shortest method here, because the wire does the assembling.** Every
   * `MISSION` reply is the same seventeen bytes whatever was asked, so there is
   * no walk, no paging and nothing to reconcile between two readings — one
   * request, one state, published whole.
   *
   * **The board's answer is the state after the verb, so a refusal is not an
   * error.** `START` on a board carrying no waypoints comes back with a status
   * saying so, `requested` set and `active` clear; that is a fact about the
   * aircraft and it belongs in `state` with no `error` over it. `error` is
   * reserved for an exchange that produced no answer at all.
   *
   * **And when that happens the previous reading stays.** A mission requested
   * before the cable was pulled is still requested, and this app has no way to
   * learn otherwise; clearing the panel would replace a stale truth with a
   * confident blank. `atMs` does not move on failure, so the panel's age keeps
   * counting from the last real answer.
   */
  async mission(verb: MissionVerb): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (!this.answersMission()) return;
    // STOP is always sent. Every other verb waits its turn behind one already
    // in flight, but a Stop pressed while a slow Start was still being answered
    // was dropped here with no word - and Stop has to be reachable whatever
    // else is happening. The client serialises the two on the wire; whichever
    // answer arrives last is the state that is kept.
    if (this.state.mission.reading && verb !== MissionVerb.STOP) return;

    this.publish({ mission: { ...this.state.mission, reading: true, error: null } });

    try {
      const state: MissionState = await client.mission(verb);
      this.set({ mission: { state, error: null, atMs: this.now(), reading: false } });
    } catch (error) {
      this.set({
        mission: {
          state: this.state.mission.state,
          error: message(error),
          atMs: this.state.mission.atMs,
          reading: false,
        },
      });
      this.event('warn', `the mission command failed: ${message(error)}`);
    }
    this.publishDerived();
  }

  /** Whether this board's capability word claims `mission`. `null` — an old
   *  board that sent no word — is not a yes, and the local refusal keeps a verb
   *  this build cannot parse off the wire rather than spending a frame on
   *  `0x7F`. */
  private answersMission(): boolean {
    const features = this.state.identity?.features;
    if (features === null || features === undefined) return false;
    return (features & Feature.MISSION) !== 0;
  }

  // ---- the calibration ----------------------------------------------------

  /**
   * Ask one calibration verb and keep the session's whole answer.
   *
   * **The wire does the assembling, and here that is what makes a wizard
   * possible.** Every `CALIBRATE` reply is the same thirty-seven bytes whatever
   * was asked, so `gyro` returns *with the session still running* — the flight
   * loop advances it a sample at a time rather than blocking — and the progress
   * comes from polling `status`, not from one long reply. So this method is the
   * same for starting a session, reading one and ending one; only the verb
   * differs.
   *
   * **A refusal is not an error.** `ARMED`, `BUSY`, `NO_SAMPLES`,
   * `IMPLAUSIBLE`, `NO_FACE` and `BAD_VALUE` all land in `state`, because the
   * reply carrying them is exactly what tells the wizard where the session got
   * to — an implausible six-face measurement has to be drawn as "that did not
   * take", with the faces it discarded, and a `catch` would leave nothing to
   * draw. `error` is reserved for an exchange that produced no answer at all.
   *
   * **And when that happens the previous reading stays**, the mission's rule: a
   * session that was sampling before the cable was pulled is still sampling as
   * far as this app can tell, and clearing the panel would replace a stale truth
   * with a confident blank.
   *
   * **The follow is started from the board's own answer, not from the button.**
   * A verb that came back with `active` set is a session to watch, and one that
   * came back refused is not — so the timer is armed by the reply rather than by
   * the caller, and a client cannot end up polling a session that never started.
   */
  async calibrate(verb: CalibrateVerb, face = 0, mv = 0): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (!this.answersCalibrate()) return;
    if (this.state.calibration.reading) return;

    this.publish({ calibration: { ...this.state.calibration, reading: true, error: null } });

    try {
      const state: CalibrationState = await client.calibrate(verb, face, mv);
      this.set({
        calibration: {
          state,
          error: null,
          atMs: this.now(),
          reading: false,
          watching: this.state.calibration.watching,
        },
      });
      this.followCalibration(state.active);
      this.publishDerived();
    } catch (error) {
      this.set({
        calibration: {
          state: this.state.calibration.state,
          error: message(error),
          atMs: this.state.calibration.atMs,
          reading: false,
          watching: this.state.calibration.watching,
        },
      });
      this.event('warn', `the calibration command failed: ${message(error)}`);
      this.publishDerived();
    }
  }

  /**
   * Start or stop following a running session.
   *
   * The tab calls this when it opens and closes, so a page nobody is looking at
   * costs the link nothing — the same rule `watchRc` follows. But the timer is
   * also stopped from *inside*, the moment an answer says the session is no
   * longer `active`: a session is a thing with an end, and continuing to poll
   * one that has finished would put four `status` frames a second on the wire
   * to learn nothing. That is why this reads `active` from the board rather than
   * trusting a client-side deadline.
   */
  watchCalibration(on: boolean): void {
    if (this.state.calibration.watching === on) return;
    this.set({ calibration: { ...this.state.calibration, watching: on } });

    if (!on) {
      if (this.calTimer !== null) clearInterval(this.calTimer);
      this.calTimer = null;
      this.publish({ calibration: this.state.calibration });
      return;
    }

    this.publish({ calibration: this.state.calibration });
    // Ask immediately, so a tab opened over a session already running fills in
    // rather than sitting blank for a poll period.
    void this.pollCalibration();
  }

  /**
   * One `status` exchange against the running session.
   *
   * A refusal is stored rather than thrown, for `calibrate`'s reason: `IDLE`
   * and `NO_SESSION` are the board's answers about itself, and the panel draws
   * them. A *link* failure is different — it is kept beside the last reading and
   * the timer keeps trying, the receiver's rule, because a board that answers
   * nine polls in ten has a session worth watching and replacing its state with
   * an error every time one times out would make a working link look broken.
   */
  private async pollCalibration(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    // The status poll's rule: a write in flight is a person waiting, and a poll
    // queued ahead of it would only make the write look slower than it is.
    if (this.writesInFlight || this.calBusy) return;
    this.calBusy = true;

    try {
      const state = await client.calibrate(CalibrateVerb.STATUS);
      this.set({
        calibration: {
          ...this.state.calibration,
          state,
          error: null,
          atMs: this.now(),
        },
      });
      this.followCalibration(state.active);
      this.publishDerived();
    } catch (error) {
      this.set({
        calibration: { ...this.state.calibration, error: message(error) },
      });
      this.publishDerived();
    } finally {
      this.calBusy = false;
    }
  }

  /**
   * Arm or disarm the follow timer for a session's `active` flag.
   *
   * One place both `calibrate` and `pollCalibration` go through, so "the board
   * says the session is running" and "a timer is running" cannot drift apart.
   * The `watching` flag is what the panel draws, and it is moved only here — a
   * session that ended sets it back to false, which is the fact a wizard's
   * "finished" state is read from.
   */
  private followCalibration(active: boolean): void {
    if (!active) {
      if (this.calTimer !== null) clearInterval(this.calTimer);
      this.calTimer = null;
      if (this.state.calibration.watching) {
        this.set({ calibration: { ...this.state.calibration, watching: false } });
      }
      return;
    }

    if (!this.state.calibration.watching) {
      this.set({ calibration: { ...this.state.calibration, watching: true } });
    }
    if (this.calTimer !== null) return;
    this.calTimer = setInterval(() => {
      void this.pollCalibration();
    }, this.calibrationPollMs);
  }

  /** Whether this board's capability word claims `calibrate`. The same reading
   *  the mission and the checklist make; `null` — an old board that sent no word
   *  — is not a yes. */
  private answersCalibrate(): boolean {
    const features = this.state.identity?.features;
    if (features === null || features === undefined) return false;
    return (features & Feature.CALIBRATE) !== 0;
  }

  // ---- the blackbox -------------------------------------------------------

  /**
   * Choose which of the board's logs the next read is about.
   *
   * **A refusal is returned, not thrown, and the difference is not stylistic.**
   * "This device has no flash log" is a fact about the hardware that the
   * firmware spends a status byte to distinguish from "the flash log is empty";
   * throwing would collapse both into one error and leave the panel unable to
   * say which board it is looking at. What *is* thrown is a link failure — the
   * board never answered, which is a different thing from the board answering
   * "no".
   *
   * **A source that changes invalidates the records already on screen.** They
   * belong to the previous log, they are indexed within it, and leaving them
   * under a new source's name would draw one ring's flight under another ring's
   * heading. Re-selecting the source already selected is not that: it is the
   * same log, so the transcript stays — a view that asked again before a read
   * would otherwise wipe what a person had just read.
   */
  async selectLog(source: LogSource): Promise<LogSourceReply> {
    const client = this.client;
    // A read in flight belongs to the log it started on: switching under it
    // filed the rest of a stream's frames - and its DONE - under the new
    // source's name, or mixed two logs in one record-by-record transcript.
    if (this.state.log.reading) this.stopLog();
    const previous = this.state.log.source;
    this.set({ log: { ...this.state.log, wanted: source } });

    if (client === null || client.isClosed) {
      const refused: LogSourceReply = { status: 1, source: null, count: null };
      this.set({ log: { ...this.state.log, wanted: source, source: null, count: null } });
      this.publish({ log: this.state.log });
      return refused;
    }

    try {
      const reply = await client.selectLog(source);
      this.set({
        log: {
          ...this.state.log,
          wanted: source,
          source: reply.source,
          count: reply.count,
          error:
            reply.status === 0
              ? null
              : `the board refused \`log source ${LOG_SOURCE_NAMES[source]}\` — status ${reply.status}`,
          atMs: reply.status === 0 ? this.now() : this.state.log.atMs,
          // Dropped together, and only when the selection actually *changes*.
          //
          // Two conditions, and each rules out a different way of losing the
          // transcript. A refusal leaves the previous log selected on the board,
          // so its records are still the records of the log named by `source`
          // and throwing them away would destroy a recording over a request that
          // did nothing. And re-selecting the log already selected — which is
          // what the view's refresh does — is the same log, so the records on
          // screen are still that log's records.
          ...(reply.status === 0 && reply.source !== previous
            ? { records: [], holes: [], done: 0, total: null, reading: false, mode: null }
            : {}),
        },
      });
      this.publishDerived();
      return reply;
    } catch (error) {
      this.set({ log: { ...this.state.log, error: message(error) } });
      this.publishDerived();
      throw error;
    }
  }

  /**
   * Read up to `count` records from the selected log, oldest first.
   *
   * **Bounded by the board's count, never by the caller's number.** `count` is
   * clamped to what the board said the log holds, so a view that offered a
   * number field cannot ask past the end, and a board that answered with a
   * smaller count than a previous one cannot be read off the end of its own
   * ring. Without a count from the board there is nothing to clamp against, so
   * the read does not start at all: a read with no denominator is exactly the
   * progress bar this app refuses to draw.
   *
   * A refusal inside the range is recorded in `holes` and the loop goes on. It
   * has to: `log get` answers a bad index with a status byte and no body, and a
   * reader that stopped at the first one would abandon a whole recording over
   * one lost record. A reader that *skipped* it silently would splice the
   * records either side together and draw a continuous curve through a gap —
   * which is why the indices are kept and not merely counted.
   */
  async readLog(count: number): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (this.state.log.reading) return;
    const available = this.state.log.count;
    if (available === null) return;

    const total = Math.max(0, Math.min(Math.floor(count), available));
    this.logAbort = false;
    this.logStream = null;
    this.set({
      log: {
        ...this.state.log,
        reading: true,
        records: [],
        holes: [],
        done: 0,
        total,
        mode: 'get',
        error: null,
      },
    });
    this.publish({ log: this.state.log });

    const records: LogRecord[] = [];
    const holes: number[] = [];
    let done = 0;
    let failure: string | null = null;

    try {
      for (let index = 0; index < total; index++) {
        if (this.logAbort || client.isClosed) break;
        const record = await client.logGet(index);
        if (record === null) holes.push(index);
        else records.push(record);
        done++;
        if (done % LOG_PROGRESS_EVERY === 0) {
          this.publish({ log: { ...this.state.log, records: [...records], holes: [...holes], done } });
        }
      }
    } catch (error) {
      // The whole read stops, because a link failure is not a per-record fact:
      // every later record would fail the same way, and a hundred identical
      // events would bury the one that says what happened.
      failure = message(error);
      this.event('error', `reading the blackbox stopped: ${failure}`);
    }

    // Published as a `set` first and a `publish` after, because `reading` must
    // be false in the state the panel renders from: a view that re-enabled its
    // Read button one publish later would flash a Stop button over a read that
    // had already finished.
    this.set({
      log: {
        ...this.state.log,
        reading: false,
        records,
        holes,
        done,
        total,
        error: failure ?? this.state.log.error,
        atMs: this.now(),
      },
    });
    this.publishDerived();
  }

  /**
   * Ask the board to push a range of the selected log.
   *
   * The same transcript as `readLog` and the same bounded range; only the
   * direction differs. Where `readLog` spends a round trip per record, this
   * asks once and lets the frames arrive — which is the only way the flash
   * ring's 5 040 records are readable in a sitting.
   *
   * **`hz === 0` is an answer, not a failure.** It is what a console link gives
   * (the firmware will not push frames into a wire somebody is typing at) and
   * what a range with nothing in it gives. Both are said plainly and the read
   * ends, because a panel that waited for frames that were never coming would
   * be showing a progress bar over nothing.
   */
  async streamLog(count: number): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (this.state.log.reading) return;
    const source = this.state.log.source;
    const available = this.state.log.count;
    if (source === null || available === null) return;

    const total = Math.max(0, Math.min(Math.floor(count), available));
    this.logAbort = false;
    this.logStream = {
      total,
      records: [],
      holes: [],
      done: 0,
      source,
      accepted: false,
      seen: new Set<number>(),
    };
    this.set({
      log: {
        ...this.state.log,
        reading: true,
        records: [],
        holes: [],
        done: 0,
        total,
        mode: 'stream',
        error: null,
      },
    });
    this.publish({ log: this.state.log });

    try {
      const reply = await client.startLogStream(source, 0, total, LOG_STREAM_HZ);
      if (reply.status !== 0) {
        this.finishStream(
          `the board refused \`log stream ${LOG_SOURCE_NAMES[source]}\` — status ${reply.status}`,
        );
        return;
      }
      if ((reply.hz ?? 0) === 0) {
        // The board accepted the request and will send nothing. Kept apart from
        // a refusal because it is a different fact: the range is real and the
        // link cannot carry it, which is a sentence about the cable.
        this.finishStream(
          'this link cannot push frames, so the range was not sent — a console is a wire ' +
            'somebody types at. Read it a record at a time instead',
        );
        return;
      }
      if (this.logStream !== null) {
        this.logStream.accepted = true;
        this.armLogWatchdog();
      }
      // The frames are coming; `onLogFrame` ends this. `total` is taken from
      // the board's own count rather than the reply's, because a range that was
      // clamped here and a range that was clamped there are the same range and
      // one denominator should be doing the arithmetic.
      this.set({
        log: {
          ...this.state.log,
          total: reply.count ?? total,
          error: null,
        },
      });
      this.publishDerived();
    } catch (error) {
      this.finishStream(message(error));
      this.event('error', `streaming the blackbox failed: ${message(error)}`);
    }
  }

  /**
   * One pushed frame, accumulated into the range the request opened.
   *
   * The index comes off the frame and is never counted here. A frame that
   * arrived out of order, or a page of them lost on the wire, would land in the
   * transcript against the wrong timestamps under a counter — and the chart
   * would draw a continuous curve through it.
   */
  private onLogFrame(frame: LogStreamFrame): void {
    const run = this.logStream;
    // A frame with no range open is not a client bug to report: it is what a
    // stream left running by an earlier request looks like after the app moved
    // on. Dropped, silently, and counted in the stats where it can be seen.
    if (run === null) return;
    // Not this range's: a stream an earlier request left running (before this
    // one was acknowledged), another log, an index outside the range, or one
    // already filed. Each used to be accepted - a stop and an immediate
    // restart ended with 102 records for a range of 100.
    if (!run.accepted || frame.source !== run.source) return;
    if (frame.status !== LogStreamStatus.DONE) {
      if (frame.index >= run.total || run.seen.has(frame.index)) return;
      run.seen.add(frame.index);
    }
    this.armLogWatchdog();

    if (frame.status === LogStreamStatus.DONE) {
      this.finishStream(null);
      return;
    }
    if (frame.status === LogStreamStatus.HOLE) {
      run.holes.push(frame.index);
    } else if (frame.record !== null) {
      run.records.push(frame.record);
    } else {
      // A `RECORD` frame whose bytes would not decode. Counted as a hole
      // rather than dropped: it is a record the board sent and this app could
      // not read, which is a gap in the transcript either way, and losing it
      // silently is the one thing the indices exist to prevent.
      run.holes.push(frame.index);
    }
    run.done++;
    if (run.done % LOG_PROGRESS_EVERY === 0) {
      this.publish({
        log: {
          ...this.state.log,
          records: [...run.records],
          holes: [...run.holes],
          done: run.done,
        },
      });
    }
  }

  /** Restarted by every frame; fires when the stream has gone quiet. */
  private armLogWatchdog(): void {
    this.disarmLogWatchdog();
    this.logStreamWatchdog = setTimeout(() => {
      this.logStreamWatchdog = null;
      if (this.logStream === null) return;
      // A lost DONE, a stalled board, a link that stopped carrying frames: the
      // panel used to sit on "reading" for ever, refusing every new read.
      this.finishStream(
        `the stream went quiet for ${LOG_STREAM_QUIET_MS / 1000} s before the board said it ` +
          'was done; the records that arrived are kept and the rest are counted as holes',
      );
    }, LOG_STREAM_QUIET_MS);
  }

  private disarmLogWatchdog(): void {
    if (this.logStreamWatchdog !== null) clearTimeout(this.logStreamWatchdog);
    this.logStreamWatchdog = null;
  }

  /** End a stream, whatever ended it, and say why if it was not the board. */
  private finishStream(problem: string | null): void {
    const run = this.logStream;
    this.logStream = null;
    this.disarmLogWatchdog();
    if (run === null) return;
    // Indices that never arrived as a record or a hole were lost on the wire;
    // they are holes too, or the transcript would be shorter than the range
    // with nothing saying where. Only once frames were flowing - a refused or
    // stopped request has no range to be short of.
    if (run.accepted && problem !== null) {
      for (let index = 0; index < run.total; index++) {
        if (!run.seen.has(index)) run.holes.push(index);
      }
    }
    this.set({
      log: {
        ...this.state.log,
        reading: false,
        records: run.records,
        holes: run.holes,
        done: run.done,
        total: run.total,
        error: problem ?? this.state.log.error,
        atMs: this.now(),
      },
    });
    this.publishDerived();
  }

  stopLog(): void {
    if (!this.state.log.reading) return;
    this.logAbort = true;
    // A read a record at a time notices between records. A stream has to be
    // *told*: nothing in this app is waiting on a promise it can break, so the
    // board would otherwise go on pushing into a transcript nobody is reading.
    // A zero rate is how the protocol says stop, and it is the same request.
    if (this.logStream !== null) {
      const source = this.state.log.source;
      if (source !== null && this.client !== null && !this.client.isClosed) {
        void this.client
          .startLogStream(source, 0, 0, 0)
          .catch(() => undefined); // the link may be gone; the read stops either way
      }
      this.finishStream(null);
    }
    this.event('info', 'the blackbox read was stopped, and the records already back were kept');
  }

  /**
   * Re-ask how many records the selected log holds.
   *
   * Refused outright when no source is confirmed, and that is the whole reason
   * this is a method rather than a line in the view: `log info`'s reply is two
   * bytes with no status, so a zero from it cannot be told from "this device has
   * no such log" — the answer `LOG_SOURCE` spends a status byte to give. Writing
   * that zero into `count` would replace a null that means "there is no such
   * log" with a zero that means "there is one and it is empty".
   */
  async refreshLogCount(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    if (this.state.log.source === null) return;

    try {
      const count = await client.logInfo();
      this.set({ log: { ...this.state.log, count, error: null, atMs: this.now() } });
    } catch (error) {
      this.set({ log: { ...this.state.log, error: message(error) } });
    }
    this.publishDerived();
  }

  // ---- polling ------------------------------------------------------------

  private startPolling(): void {
    if (this.pollTimer !== null) return;
    const period = this.attitudeWatchers > 0 ? this.attitudePollMs : this.pollMs;
    this.pollTimer = setInterval(() => {
      void this.pollOnce();
    }, period);
  }

  /**
   * A view is (or stops) drawing the attitude live. The status poll runs at
   * `attitudePollMs` while any view watches and falls back to `pollMs` when the
   * last one stops, so a page with no 3D view on screen costs the link what it
   * always did. Counted rather than a flag, because two views may watch at once.
   */
  watchAttitude(on: boolean): void {
    const before = this.attitudeWatchers > 0;
    this.attitudeWatchers = Math.max(0, this.attitudeWatchers + (on ? 1 : -1));
    const after = this.attitudeWatchers > 0;
    if (before === after || this.pollTimer === null) return;
    clearInterval(this.pollTimer);
    this.pollTimer = null;
    this.startPolling();
  }

  private stopTimers(): void {
    if (this.pollTimer !== null) clearInterval(this.pollTimer);
    this.pollTimer = null;
    if (this.rcTimer !== null) clearInterval(this.rcTimer);
    this.rcTimer = null;
    if (this.motorTimer !== null) clearInterval(this.motorTimer);
    this.motorTimer = null;
    if (this.sensorTimer !== null) clearInterval(this.sensorTimer);
    this.sensorTimer = null;
    if (this.calTimer !== null) clearInterval(this.calTimer);
    this.calTimer = null;
    if (this.streamGraceTimer !== null) clearTimeout(this.streamGraceTimer);
    this.streamGraceTimer = null;
  }

  /**
   * One STATUS exchange.
   *
   * Polling rather than trusting a stream, because an AerialKit console link
   * cannot stream and the host simulator does not. Skipped while a write is in
   * flight: the client serialises requests anyway, and a status frame queued
   * behind a write would only make the write look slower than it is.
   */
  /** One STATUS exchange for a caller that is itself writing - the poll's own
   *  guard would skip it. A failure leaves the state to age as it would. */
  private async refreshArmedState(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed) return;
    try {
      const status = await client.status();
      this.lastFrameAt = this.now();
      this.set({
        live: { ...this.state.live, status, armed: armedFrom(status), lastSeenMs: 0, stale: false },
      });
      this.publishDerived();
    } catch {
      // The gate decides on what it has; a missed refresh is a stale state.
    }
  }

  private async pollOnce(): Promise<void> {
    const client = this.client;
    if (client === null || client.isClosed || this.writesInFlight || this.pollBusy) return;
    this.pollBusy = true;
    try {
      const status = await client.status();
      this.lastFrameAt = this.now();
      this.set({
        live: { ...this.state.live, status, armed: armedFrom(status), lastSeenMs: 0, stale: false },
      });
      this.publishDerived();
    } catch (error) {
      // A poll that times out is not worth an error line every 500 ms; the
      // staleness clock is what reports it, once it matters.
      if (!(error instanceof TimeoutError)) {
        this.event('warn', `status poll failed: ${message(error)}`);
      }
    } finally {
      this.pollBusy = false;
    }
  }

  /**
   * Ages the armed state, and is called on a tick by the view.
   *
   * This is what makes `unknown` a real state rather than a missing one. A
   * board that armed a second ago and a board that did not are indistinguishable
   * until a frame says which, so past the bound the app stops claiming to know —
   * and a shut gate is the consequence, not a warning beside an open one.
   */
  age(): void {
    // Before the early return below, because a lapsed hold is not a matter of
    // how stale the link is: it is a deadline the board stated, and it has to
    // be noticed on a link that is answering perfectly well.
    this.expireOutputHold();

    const last = this.lastFrameAt;
    if (last === null) return;
    const age = this.now() - last;
    const stale = age > this.staleAfterMs;
    const shown = this.state.live.lastSeenMs ?? -1;
    // Republish on a change of state, and otherwise about four times a second
    // so the age on screen keeps moving. A tick that published every 500 ms
    // regardless would re-render the whole table for nothing.
    if (stale === this.state.live.stale && Math.abs(age - shown) < 250) return;
    this.set({
      live: {
        ...this.state.live,
        lastSeenMs: age,
        stale,
        armed: stale ? 'unknown' : this.state.live.armed,
      },
    });
    this.publishDerived();
  }

  /** When the last frame carrying armed state arrived. */
  private lastFrameAt: number | null = null;

  async close(): Promise<void> {
    this.stopTimers();
    this.client?.close();
    this.client = null;
    await this.transport.close();
    this.event('info', 'closed');
    const blank = this.blank();
    this.rows = [];
    this.state = { ...blank, transport: this.transport.info, events: this.events };
    for (const listener of this.listeners) listener();
  }
}

/**
 * The sentence attached to a write the board accepted but did **not** claim to
 * apply. It is a constant on purpose: this is the app's single most important
 * claim, and it should be identical everywhere it appears.
 *
 * **This is no longer attached to every accepted write, and that is milestone
 * 4's whole point.** It used to be, because there was no way to tell one
 * firmware revision from another: the reply carries a status and a sentence and
 * no application field on any revision, so the app said "not established" on
 * every connection and was right to. HELLO now carries a capability word, and
 * `AK_PROTO_FEATURE_APPLIES_ON_WRITE` is the board stating that a successful
 * set does re-apply. A board that claims it gets `applied: true` and no
 * sentence; a board that cannot say still gets this one.
 *
 * The sentence itself has not changed, because what it describes has not: it
 * used to say the opposite — that the config protocol "does not run the
 * console's post-change callback (F4)" — and that was false. The callback
 * exists (`ak_proto_io_t.on_change`), the protocol fires it on a successful
 * set, and `main.c` wires it to `parameters_changed`, which is the same call
 * the console's `set` makes.
 *
 * The wording is deliberately weaker than "the board applied it" and
 * deliberately stronger than "it did not": `parameters_changed()` re-applies
 * the whole configuration — airframe, navigation profile, output rate,
 * receiver protocol — not one narrow thing, and saying so is what makes the
 * sentence checkable against main.c.
 */
export const NOT_APPLIED =
  'the board put it in its parameter table, which is all this reply can confirm. ' +
  'AerialKit re-applies its configuration on a successful set — the protocol ' +
  'fires ak_proto_io_t.on_change, which main.c wires to parameters_changed() — but ' +
  'this board did not claim AK_PROTO_FEATURE_APPLIES_ON_WRITE, so its own answer ' +
  'is that it may not have. Nothing in the reply reports whether that ran, and a ' +
  'client cannot tell one firmware revision from another by its bytes. So the ' +
  'board may have re-applied it; that it did is not established here.';

function armedFrom(status: Status): ArmedState {
  // ak_flight.h: AK_FLIGHT_DISARMED is 0, AK_FLIGHT_ARMED is 1, and 2..5 are
  // failsafe, returning home, on autopilot and circling down. Anything in the
  // second group is not disarmed *and* is not simply armed — the aircraft is
  // flying itself, and a write is no more appropriate there.
  if (status.flightState === 0) return 'disarmed';
  if (status.flightState === 1) return 'armed';
  if (status.flightState >= 2 && status.flightState <= 5) return 'armed';
  return 'unknown';
}

function deny(reason: string): Permission {
  return { allowed: false, reason };
}

/**
 * The blackbox view before anything has been asked of the board.
 *
 * Every field here is a distinct "nothing has happened yet", not a zero that
 * could be read as a measurement: `count: null` is *no log has been selected*,
 * which is why the reader will refuse to start rather than draw a progress bar
 * against zero, and `source: null` is *the board has not confirmed one* — an
 * empty log and an absent one are different claims, and only the board can make
 * either.
 */
/**
 * The outputs view with nothing in it.
 *
 * `error` is a parameter rather than always null because the link-change path
 * needs the same blank shape *carrying the reason*, and building it twice is
 * how the two would drift.
 */
function blankOutputs(error: string | null = null): OutputView {
  return {
    list: null,
    error,
    atMs: null,
    listing: false,
    test: null,
    holding: null,
    untilMs: null,
    testError: null,
  };
}

function blankPreflight(error: string | null = null): PreflightView {
  return { lines: null, declared: null, error, atMs: null, reading: false };
}

/** Nothing read yet, and `state: null` is not "no mission" — it is "this app has
 *  not asked", which the panel says in those words rather than drawing an idle
 *  aircraft. */
function blankMission(): MissionView {
  return { state: null, error: null, atMs: null, reading: false };
}

/** Nothing asked yet, and `state: null` is not "no session" — it is "this app
 *  has not asked", which the wizard says in those words rather than drawing an
 *  idle board. The first `status` a tab sends is what turns the six zeros into
 *  a named reading. */
function blankCalibration(): CalibrationView {
  return { state: null, error: null, atMs: null, reading: false, watching: false };
}

function blankLog(): LogView {
  return {
    wanted: null,
    source: null,
    count: null,
    error: null,
    atMs: null,
    records: [],
    total: null,
    done: 0,
    reading: false,
    holes: [],
    mode: null,
  };
}

function message(error: unknown): string {
  if (error instanceof TimeoutError) return error.message;
  if (error instanceof LinkClosedError) return error.message;
  if (error instanceof CorrelationError) return error.message;
  if (error instanceof ProtocolError) return error.message;
  if (error instanceof Error) return error.message;
  return String(error);
}
