import type {
  CalibrateVerb,
  LogSource,
  MissionVerb,
  PreflightVerdict,
  SetStatus,
} from '../protocol/constants';
import type {
  BoardMeta,
  CalibrationState,
  LogRecord,
  LogSourceReply,
  MissionState,
  MotorTelemetryState,
  OutputList,
  OutputTestAnswer,
  OutputTestRequest,
  ParameterValue,
  RcState,
  SensorAnswer,
  Status,
  Telemetry,
} from '../protocol/messages';
import type { TransportInfo } from '../transport/types';

/**
 * The vocabulary the whole app is built on, and the reason it exists.
 *
 * A configurator's easiest lie is to treat "the board said ok" as "the aircraft
 * changed". They are four different facts and a person tuning a machine needs
 * to be able to tell them apart:
 *
 *   requested  — what the person typed. Theirs; nothing has happened yet.
 *   echoed     — the board accepted the value into its parameter table. The
 *                wire said so. This is the *only* one a write can establish
 *                on its own, and it is what a naive client would call "done".
 *   applied    — the running firmware has actually rebuilt whatever depends on
 *                the value. The firmware does do this: ak_proto.c fires
 *                ak_proto_io_t's on_change on a successful set, and main.c wires
 *                it to parameters_changed(), which is the same call the console's
 *                `set` makes. What the wire does *not* carry is any word saying
 *                so — the reply is a status byte and the table's own message, and
 *                a client cannot tell one firmware revision from another. So this
 *                app reports `applied: null`, meaning "not established", rather
 *                than reading it out of a byte that does not hold it. A board that
 *                can say so is what the capability word is for.
 *   persisted  — the value will survive losing power. Only `param save` can
 *                establish this, and a board with nowhere to save says so.
 *
 * The `Limitation` list is the same idea turned into something the interface
 * can show. Where the firmware cannot establish a safe or complete write, the
 * connection says so in a sentence naming the source file, rather than shipping
 * a write button and a shrug.
 */

export type ArmedState = 'armed' | 'disarmed' | 'unknown';

/**
 * Why a write is or is not permitted right now.
 *
 * `reason` is always populated, including when the answer is yes — a person
 * about to change a flight controller is owed the reason it was allowed, not
 * only the reason it was not.
 */
export interface Permission {
  readonly allowed: boolean;
  readonly reason: string;
}

export type LimitationId =
  | 'armed-state-gates-writes'
  | 'no-armed-guard-on-set'
  | 'no-application-confirmation'
  | 'no-persistence'
  | 'ranges-from-a-build-time-read'
  | 'stream-promised-not-delivered';

export interface Limitation {
  readonly id: LimitationId;
  readonly severity: 'blocks-writes' | 'qualifies-writes' | 'note';
  /** One line, for the strip at the top of the workspace. */
  readonly summary: string;
  /** The paragraph behind it, with the file and symbol that establish it. */
  readonly detail: string;
  /**
   * Where the claim comes from, as `<path>:<symbol>`.
   *
   * Structured rather than left inside the prose because the prose is what rots.
   * An entry here said the protocol had no `on_change` field long after the
   * field was added, and nothing failed — a paragraph cannot be checked. These
   * can: `tools/check-citations.py` resolves every one of them against the
   * firmware tree and fails when a symbol stops existing.
   *
   * A symbol, not a line number, for the same reason: the line moves on the next
   * edit, the name does not.
   */
  readonly citations: readonly string[];
}

export interface Identity {
  /** What the board calls itself. `aerialkit-f405` is hardware;
   *  `aerialkit-demo` is this page pretending, and the string says so. */
  readonly product: string;
  readonly protocolVersion: number;
  readonly parameterCount: number;
  /** How many parameters differ from what is in flash, the board's own count. */
  readonly changedSinceSaved: string;
  /** The `AK_PROTO_FEATURE_*` word the board reported, or **`null` when its
   *  `hello` ended before the field** — a board predating it. Null and zero are
   *  different claims and must not be collapsed: zero says "this firmware
   *  answers no optional commands", null says "this firmware cannot say". */
  readonly features: number | null;
  /** `ak_params_hash` of the board's live table, or null for a board that does
   *  not send it. This is what a saved configuration is filed under. */
  readonly configHash: number | null;
  readonly isDemo: boolean;
}

/**
 * Firmware-side metadata, **as the board served it**.
 *
 * This was `ParameterMeta`, and it came out of `src/firmware/parameter-table.json`
 * — a build-time snapshot of `ak_flight.c` that had gone stale by sixty rows and
 * was joined to the board's reply `by name`. That join is what made the staleness
 * survivable and therefore invisible: a name the file did not have produced a row
 * with no range, which reads exactly like a parameter that has none.
 *
 * It is `BoardMeta` now, it comes off the wire over `param info`, and there is no
 * fallback to a file. One source that is sometimes absent is honest; two that
 * both always answer is how the off-by-one shipped.
 */
export type { BoardMeta };

/** One write's whole story, kept so the interface can show what happened rather
 *  than only the latest state. */
export interface WriteRecord {
  readonly requested: string;
  /** True when the board answered status 0. The value is in its table. */
  readonly echoed: boolean;
  /**
   * Whether the running firmware rebuilt what depends on the value.
   *
   * Three-valued on purpose, and `null` is the honest one today: the firmware
   * does re-apply (ak_proto_io_t.on_change), but the reply carries no field
   * saying so and a client cannot tell which revision answered. A boolean here
   * would force this app to guess in one direction or the other, and both
   * guesses are wrong — `false` would deny a thing that happens, `true` would
   * claim a thing the wire never said.
   */
  readonly applied: boolean | null;
  readonly status: SetStatus;
  readonly message: string;
  readonly atMs: number;
  /** Why this app is not calling it applied, in a sentence. Required whenever
   *  `applied` is not `true` — which is what stops a write quietly reading as
   *  "done" — and absent when a board has established that it applied. */
  readonly notAppliedBecause?: string;
}

export interface ParameterRow {
  /** The board's own index, and the key everything joins on. Never the name:
   *  a row whose name this app cannot find is a row it has no metadata for,
   *  which is a different thing from a row pointing at its neighbour. */
  readonly index: number;
  /** What the board calls it, from the board's reply. */
  readonly name: string;
  /** What the board last said. `null` before the table has been read. */
  readonly boardValue: string | null;
  /** What the person has typed and not yet sent. `null` means "unchanged". */
  readonly edited: string | null;
  /** The board's description of this row, or **null when it did not give one** —
   *  a board whose firmware predates `param info`, or a row it said it could not
   *  fit. `unavailable` below then says which, in the board's terms. */
  readonly meta: BoardMeta | null;
  /**
   * Why part of this row's description is missing, in the board's terms.
   *
   * It covers both halves of the description, because the two fail for the same
   * kind of reason and a person wants the sentence either way: absent metadata
   * (`meta` is null — the board has no `param info`, or said this entry is too
   * large for one frame), and metadata whose help text did not arrive.
   *
   * `null` alongside a `null` meta means nothing has tried to read it yet. That
   * is not the same as the board having nothing to say, and the panel renders
   * the two differently.
   */
  readonly metaUnavailable: string | null;
  readonly write: WriteRecord | null;
  /** Set when the value on the board differs from what the board reported at
   *  connect. A person who has forgotten which box they changed needs this. */
  readonly changedFromBoot: boolean;
}

export interface LiveView {
  readonly status: Status | null;
  readonly telemetry: Telemetry | null;
  readonly armed: ArmedState;
  /** Milliseconds since the last frame that carried armed state, or null. */
  readonly lastSeenMs: number | null;
  /** True when `lastSeenMs` has passed the staleness bound: the aircraft may
   *  have armed since. Unknown is not disarmed. */
  readonly stale: boolean;
}

export interface TelemetryView {
  /** What the board agreed to when asked, or null if never asked. */
  readonly agreedHz: number | null;
  /** Frames actually received. Zero after a non-zero agreement is a fact worth
   *  showing — it is what the host simulator does. */
  readonly received: number;
  readonly lastFrameMs: number | null;
}

/**
 * The receiver, as of the last `rc channels` poll.
 *
 * This is a *polled* view and is stored as a series of one-off readings rather
 * than as a stream, because that is what the opcode is: the console link cannot
 * stream, and the receiver tab is the one a person wants while holding a
 * transmitter, so polling is what makes it work on the cable they already have.
 *
 * Two fields carry the honesty of it:
 *
 *  - `atMs` is when the last answer arrived, so a frozen bar chart can be read
 *    as frozen. A receiver view with no age on it is a picture claiming to be
 *    live, which is the same lie as an armed banner that never goes stale.
 *  - `watching` is whether this session is polling at all. Nothing is asked for
 *    on a tab nobody has open — the rc poll is one more exchange on a link that
 *    also carries the parameter table, and a page that quietly doubled its own
 *    traffic would make the parameter reads look slow for no visible reason.
 */
export interface RcView {
  /** The board's answer, or `null` before the first one. Cleared when the link
   *  closes: a channel list from a closed port is a reading of a receiver this
   *  app is no longer hearing. */
  readonly state: RcState | null;
  /** Why the last poll did not produce an answer, in the board's terms. */
  readonly error: string | null;
  /** When `state` arrived, or `null` if nothing ever has. */
  readonly atMs: number | null;
  readonly watching: boolean;
  /** Answers received on this connection. */
  readonly polls: number;
  /** Polls that failed since the last answer, so a link dropping every other
   *  exchange is visible rather than merely slow. */
  readonly failed: number;
}

/**
 * The board's sensors, as of the last `sensor info` round.
 *
 * **Held per topic rather than as one reading**, because that is what the opcode
 * is: one question per sensor, each with its own answer, and each answer one of
 * three things rather than a number. A topic with no entry here has not been
 * asked yet, which is *not* the same as an absent sensor and must not be drawn
 * as one — the same distinction `SensorStatus` carries on the wire, one level
 * up.
 *
 * Polled while a view is watching, and slower than the receiver: a driver name
 * and a set of thresholds do not change, and the numbers that do change are
 * pressures and voltages. Polling five topics at the receiver's ten a second
 * would put fifty extra round trips a second onto a link that also carries the
 * parameter table, to move numbers a person cannot read that fast.
 */
export interface SensorView {
  /** The last answer for each topic that has one, keyed by topic number. */
  readonly answers: Readonly<Record<number, SensorAnswer>>;
  /** Why the last round produced no answer, in the board's terms. */
  readonly error: string | null;
  /** When the answers last all arrived, or `null` if none ever has. */
  readonly atMs: number | null;
  readonly watching: boolean;
  /** Complete rounds that finished. One round is one question per topic. */
  readonly rounds: number;
  /** Rounds that failed since the last complete one. */
  readonly failed: number;
}

/**
 * What the board can hear from its ESCs, as of the last `motor telemetry` poll.
 *
 * Polled rather than streamed, like the receiver and for the same reason: this
 * is a number a person reads while standing at the aircraft, and the console
 * link cannot stream at all. Slower than the receiver because a motor's speed
 * changes on the scale of a throttle stick rather than a stick *input*, and
 * because the Motors tab is usually read with the aircraft disarmed.
 *
 * **`state` is null before the first answer, and that is not an empty list of
 * motors.** Nothing has been asked yet, or nothing has answered, and the
 * panel's job is to say which. A view that started with a zero-motor list would
 * draw an aircraft with no motors on it, which is a much stronger claim than
 * "this app has not heard back".
 */
export interface MotorView {
  /** The board's answer, or `null` before the first one. Cleared when the link
   *  closes: a speed from a closed port is a reading of motors this app is no
   *  longer hearing, and one a person might otherwise believe is still turning
   *  over. */
  readonly state: MotorTelemetryState | null;
  /** Why the last poll did not produce an answer, in the board's terms. */
  readonly error: string | null;
  /** When `state` arrived, or `null` if nothing ever has. */
  readonly atMs: number | null;
  readonly watching: boolean;
  /** Answers received on this connection. */
  readonly polls: number;
  /** Polls that failed since the last answer. */
  readonly failed: number;
}

/**
 * What the board drives, and what it is doing about it right now.
 *
 * **Two readings that must not be confused, and this type's whole job is to
 * keep them apart:**
 *
 *  - `list` is the *shape* of the aircraft — how many pads, which are motors,
 *    which servos are reversed and by how much. It is a read of the board's own
 *    output descriptors, asked for when the tab opens and when a person asks
 *    again. It does not change while a person watches.
 *  - `test` is *what happened to the last thing this app asked for*, and it is
 *    deliberately not a live reading of the surface. There is no opcode that
 *    reports "an output is being held" — the hold is a thing the board does in
 *    response to a repeated command, and a configurator that drew a spinning
 *    motor from its own request rather than from an answer would be the one
 *    screen in this app that shows something no board said.
 *
 * `holding` therefore means "the last hold this app sent was accepted and has
 * not yet expired or been stopped", and `remainingMs` is the *board's* number
 * from that reply, counted down against the clock. Nothing here survives the
 * link closing: a hold cannot outlive the socket that asked for it, because the
 * board's own timeout is shorter than any gap in the traffic.
 */
export interface OutputView {
  /** The board's descriptor list, or `null` before one has arrived. */
  readonly list: OutputList | null;
  /** Why the last listing failed, in the board's terms. */
  readonly error: string | null;
  readonly atMs: number | null;
  /** True while a listing is in flight. */
  readonly listing: boolean;
  /** The last test reply, or `null` when this app has not sent one. */
  readonly test: OutputTestAnswer | null;
  /** Which output the last hold named, or `null` when none was ever accepted.
   *  Kept beside the reply because the reply is returned to its caller and a
   *  panel that is redrawn needs to know what it is drawing. */
  readonly holding: { readonly kind: number; readonly index: number } | null;
  /** When the board said the hold would end, as a local clock reading derived
   *  from the reply's own `remainingMs`. `null` when nothing is held. */
  readonly untilMs: number | null;
  /** Why the last test failed to send at all — a closed link, a refused reply.
   *  **Not** the board's refusals, which are answers and live in `test` with
   *  their own sentence. */
  readonly testError: string | null;
}

/** One line of the board's checklist, as one walk assembled it. */
export interface PreflightLineView {
  /** The line's place in the checklist, which is also what a reader asked for
   *  it by. Kept because the count can change between walks and a line that
   *  moved should be visible as having moved rather than as a different line. */
  readonly index: number;
  readonly name: string;
  readonly verdict: PreflightVerdict;
  /** The board's sentence, whole, exactly as its console prints it — name and
   *  all. The app renders this and nothing else: recomposing it from `name` and
   *  a value the app picked would be a second author of the firmware's prose. */
  readonly detail: string;
}

/**
 * The board's preflight checklist, as of the last walk.
 *
 * **A read, not a watch.** A checklist is a reading of the state the board was
 * in when it built it, and the lines are sentences rather than numbers, so there
 * is nothing here a person would want redrawn ten times a second. The tab reads
 * it once when it opens and again when somebody asks.
 *
 * `declared` is the count the board stated on the first page of the walk, and it
 * is kept beside `lines` rather than replaced by it. The two can disagree — a
 * checklist is built afresh on the index-zero request and the board may have
 * fewer lines the second time — and a view that drew `lines.length` as "the
 * number of checks" would hide exactly the disagreement worth seeing.
 *
 * A read that ended early keeps what it got. Half a checklist with the error
 * above it is more use than an empty panel, and the alternative — clearing on
 * failure — would throw away the only copy of a reading the board has already
 * given.
 */
export interface PreflightView {
  readonly lines: readonly PreflightLineView[] | null;
  /** How many lines the board said it had, or `null` before any answer. */
  readonly declared: number | null;
  /** Why the last walk produced nothing, in the board's terms. */
  readonly error: string | null;
  readonly atMs: number | null;
  /** True while a walk is in flight. */
  readonly reading: boolean;
}

/**
 * The calibration session, as of the last frame.
 *
 * **One frame, one reading, and the reading is the session's whole state** —
 * `CALIBRATE`'s reply is the same thirty-seven bytes for all six verbs, so a
 * `gyro` and a `status` differ only in whether anything changed. There is no
 * walk and nothing to reconcile between two readings, which is what makes this
 * the one tab here that *does* poll while it is open: a session reports progress
 * in `samples`, `rejected` and `faces` that only move by being asked for, so a
 * wizard follows a running calibration by sending `status` on a timer.
 *
 * **`state` survives a failed exchange on purpose**, the mission's rule: a
 * session that was sampling before the cable was pulled is still sampling as far
 * as this app can tell, and clearing the panel would replace a stale truth with a
 * confident blank. `atMs` keeps that honest and the panel draws the age.
 *
 * `error` is reserved for an exchange that produced no answer at all. A refusal
 * — `ARMED`, `BUSY`, `NO_SAMPLES`, `IMPLAUSIBLE` — is a *reading* and lands in
 * `state`, because the reply carrying it is what tells the wizard where the
 * session got to.
 */
export interface CalibrationView {
  /** The board's last answer, or `null` before one. */
  readonly state: CalibrationState | null;
  /** Why the last exchange produced no answer, in the board's terms. */
  readonly error: string | null;
  /** When `state` arrived, or `null` when nothing ever has. */
  readonly atMs: number | null;
  /** True while a request is in flight. */
  readonly reading: boolean;
  /**
   * True while this app is following a running session with a timer.
   *
   * Kept apart from `reading`, which is about one frame: a poll and the frame it
   * is waiting for are two states a wizard draws differently — "waiting for the
   * board" versus "the board is sampling, {n} taken". Set by the tab's own
   * subscription and cleared the moment the session stops being `active`, so a
   * panel cannot keep saying it is following something that has ended.
   */
  readonly watching: boolean;
}

/**
 * The mission, as of the last verb.
 *
 * **One frame, one answer, and the answer is the aircraft's whole state.** Every
 * `MISSION` reply carries the same seventeen bytes whatever it was asked, so a
 * `start` and a `status` differ only in whether anything changed — there is no
 * list to assemble here and no walk to keep consistent, which is what makes this
 * the shortest view in the file.
 *
 * `state` **survives a failed exchange on purpose.** A mission that was requested
 * before the cable was pulled is still requested: the board has said so and this
 * app has no way to un-say it, so the last reading stays under the error rather
 * than being cleared — the rule the checklist and the blackbox transcript
 * follow. `atMs` is what keeps that honest, and the panel draws its age.
 *
 * Nothing here is polled. A mission changes when a person asks it to or when the
 * flight loop acts, and this app offers no subscription to the second; the state
 * is read when the tab opens and when one of its buttons is pressed.
 */
export interface MissionView {
  /** The board's last answer, or `null` before one. */
  readonly state: MissionState | null;
  /** Why the last exchange produced no answer, in the board's terms. */
  readonly error: string | null;
  /** When `state` arrived, or `null` when nothing ever has. */
  readonly atMs: number | null;
  /** True while a request is in flight. */
  readonly reading: boolean;
}

/**
 * The blackbox, as of the last read.
 *
 * **This is a transcript, not a reading, and that is why it survives the link
 * closing when the receiver's bars do not.** A bar chart is understood as *now*
 * — a frozen set of sticks says somebody is holding a transmitter — so it is
 * cleared the moment the port goes. A record pulled out of a log is understood
 * as *what happened*; the hundred records already read are still exactly as
 * true after the cable is pulled as they were before it, and throwing them away
 * would destroy the only copy the person has of something that already occurred.
 * What does change is `reading`: a read in flight stops, because the rest of it
 * is not coming.
 *
 * Three fields carry the honesty of the rest:
 *
 *  - `count` is **the board's** number, from its own reply, and it is the only
 *    denominator this view will draw against. A progress bar whose total the
 *    app guessed would show a percentage of a quantity nothing has stated.
 *  - `holes` is a list rather than a count of records dropped. `log get` answers
 *    a refusal with a status byte and no body, and a reader that skipped those
 *    would produce a chart with a silent gap in it — a curve that looks
 *    continuous and is not. The indices are kept so the gap can be drawn.
 *  - `source` is what the *board* confirmed, never what was asked for. A device
 *    without the requested ring refuses it, and "you are looking at the flash
 *    log" is a claim only the board can make.
 */
export interface LogView {
  /** What the person last asked for, whether or not the board agreed. */
  readonly wanted: LogSource | null;
  /** The source the board confirmed is selected, echoed in its own reply. */
  readonly source: LogSource | null;
  /** Records in the selected log, per the board. Null before an answer, or when
   *  the board refused the source — an absent log is not an empty one. */
  readonly count: number | null;
  /** Why the last selection or read failed, in the board's terms. */
  readonly error: string | null;
  /** When `count` arrived, or null if nothing ever has. */
  readonly atMs: number | null;
  /** The records read, oldest first, as the board gave them. */
  readonly records: readonly LogRecord[];
  /** How many records this read is for, or null when nothing is being read. */
  readonly total: number | null;
  /** How many of `total` have come back, refusals included. */
  readonly done: number;
  /** True while a read is in flight. */
  readonly reading: boolean;
  /** Indices in the requested range the board refused, in order. */
  readonly holes: readonly number[];
  /**
   * How the records on screen were asked for, or null when none have been.
   *
   * **Two readable facts, not a preference.** `'get'` is a round trip per
   * record: the app asked for each index and got an answer or a refusal, so a
   * missing record is a missing reply. `'stream'` is a range the board pushed:
   * the app asked once, and every frame after that carries its own index and
   * status, so a gap is something the *board* said rather than something the
   * app inferred from silence.
   *
   * A view that drew both the same way would be claiming the same knowledge
   * from two different kinds of evidence — and the difference is exactly what
   * a person reading a suspicious gap needs to know.
   */
  readonly mode: 'get' | 'stream' | null;
}

export interface SessionEvent {
  readonly atMs: number;
  readonly level: 'info' | 'warn' | 'error';
  readonly text: string;
}

export type Phase = 'closed' | 'opening' | 'identifying' | 'reading' | 'ready' | 'failed';

export interface SessionSnapshot {
  readonly phase: Phase;
  readonly failure: string | null;
  readonly openedAtMs: number | null;
  readonly transport: TransportInfo;
  readonly identity: Identity | null;
  readonly parameters: readonly ParameterRow[];
  readonly readError: string | null;
  readonly readProgress: { readonly done: number; readonly total: number } | null;
  readonly live: LiveView;
  readonly telemetry: TelemetryView;
  readonly rc: RcView;
  readonly motors: MotorView;
  readonly sensors: SensorView;
  readonly outputs: OutputView;
  readonly preflight: PreflightView;
  readonly calibration: CalibrationView;
  readonly mission: MissionView;
  readonly log: LogView;
  readonly unsaved: number | null;
  readonly permission: Permission;
  readonly limitations: readonly Limitation[];
  readonly events: readonly SessionEvent[];
  readonly counts: {
    readonly frames: number;
    readonly telemetry: number;
    readonly issues: number;
    readonly writes: number;
  };
}

/**
 * What the interface talks to. One implementation per firmware family; this is
 * the seam that lets a second family arrive without the views learning about
 * it.
 */
export interface Session {
  readonly snapshot: SessionSnapshot;
  subscribe(listener: () => void): () => void;
  /** Opens the transport and starts polling. For Web Serial this must be
   *  reached from a user gesture, so the caller opens from a click. */
  open(): Promise<void>;
  /** Ages the armed state against the clock. Driven by the view's tick, so that
   *  "stale" is a fact about time rather than about when a frame happened to
   *  arrive. */
  age(): void;
  /** Reads the identity, then the whole parameter table. */
  refresh(): Promise<void>;
  /** One parameter, re-read from the board. */
  reread(index: number): Promise<void>;
  /** Stages a value locally. Nothing is sent. */
  edit(index: number, value: string): void;
  /** Discards a staged value. */
  revert(index: number): void;
  /** Sends one staged value. Refused locally when the gate is shut. */
  write(index: number): Promise<void>;
  /** Sends every staged value. Keeps going past a refusal — parameters are
   *  independent — but stops if the write gate closes mid-run. */
  writeAll(): Promise<{ written: number; refused: number; stopped: boolean }>;
  /** Writes the parameter table to the board's storage. */
  save(): Promise<void>;
  /** Puts one parameter, or all of them, back to the value this build was
   *  compiled with — `null` for all. Lands in the running table only; saving is
   *  a separate act. Refused locally when the gate is shut. */
  resetParameters(index: number | null): Promise<boolean>;
  /** Asks for a telemetry stream; returns the rate the board agreed to. */
  stream(hz: number): Promise<number>;
  /**
   * Whether to poll `rc channels`. Idempotent, and the reason it takes a
   * boolean rather than being two methods is that a caller unmounting and a
   * caller never having started both mean "stop", and a view cannot always tell
   * which of the two it is.
   *
   * Turning it on asks immediately, so a tab opening onto a blank chart fills
   * on the first round trip rather than after a poll interval.
   */
  watchRc(on: boolean): void;
  /** One `rc channels` exchange, for a caller that wants one now — a person
   *  pressing "read it again", or a test that does not want to wait out a
   *  timer. */
  refreshRc(): Promise<void>;
  /**
   * Whether to poll `sensor info`. The same shape as `watchRc` and for the same
   * reasons: idempotent, asked immediately on `true`, and off on a tab nobody
   * has open.
   *
   * On a board whose capability word does not cover the opcode this does
   * nothing — there is nothing to ask, and the tab that turns it on is
   * unavailable with that reason on it.
   */
  /**
   * Whether to poll `motor telemetry`. The same shape as `watchRc`, and for a
   * third reason on top of its two: **almost no board in this tree answers it
   * at all** — no board sets the capability bit, so on real hardware this
   * normally does nothing and the Motors tab says why.
   *
   * Where the receiver's poll is the one a person wants while holding a
   * transmitter, this is the one they want with the props off and a hand on the
   * throttle, and the two are never wanted at once.
   */
  watchMotors(on: boolean): void;
  /** One `motor telemetry` exchange, for "read it again" or a test. */
  refreshMotors(): Promise<void>;
  watchSensors(on: boolean): void;
  /** Poll the status fast while a view draws the attitude live. */
  watchAttitude(on: boolean): void;
  /** One pass over every sensor topic, for "read them again" or a test. */
  refreshSensors(): Promise<void>;
  /**
   * Read the board's output descriptors — what it drives and how many pads
   * reach a header.
   *
   * A read rather than a watch: the list is the shape of the aircraft and does
   * not change while a person looks at it, so there is no timer here. The tab
   * asks once when it opens and again when somebody presses the button.
   */
  refreshOutputs(): Promise<void>;
  /**
   * Hold one output at a level, or stop.
   *
   * **The one method in this app that makes an aircraft do something**, which
   * is why it is shaped the way it is:
   *
   *  - It takes a *named* output. There is no "all motors" form on this wire
   *    and there is none here; the protocol's whole design is one pad at a
   *    time.
   *  - `levelPct` is a request. The board clamps it and the reply says what
   *    will actually be driven, so the returned answer is the only number worth
   *    drawing.
   *  - A hold expires on the board after its own timeout whatever this app
   *    does, and the reply's `remainingMs` is what a countdown counts from.
   *
   * The board refuses while the aircraft is armed, and that refusal comes back
   * as an answer rather than a thrown error — "the aircraft is armed" is a
   * policy the board applied, not a failure of the command.
   *
   * Refuses locally, without sending, when this board's capability word does
   * not cover the opcode: on a build that would answer `0x7F` the honest thing
   * is not to send a frame that spins a motor to a board that cannot spin it.
   */
  outputTest(request: OutputTestRequest): Promise<OutputTestAnswer>;
  /** Stop whatever is being held. Sends the stop whatever `holding` says — a
   *  client that has lost track of the state is exactly who this is for, and
   *  the board answers a stop before it checks anything else. */
  stopOutputs(): Promise<OutputTestAnswer>;
  /** Drop the local record of a hold without sending anything. For a link that
   *  has closed, where the board's own timeout is what ends it. */
  forgetOutputHold(): void;
  /**
   * Read the board's whole preflight checklist once.
   *
   * **One method, not a page getter, because the walk's rule belongs to the
   * protocol and not to a view.** The board rebuilds the checklist on the
   * index-zero request and serves that same record to every later index, so a
   * caller that fetched pages independently would be assembling a list from
   * what may be two different readings. This walks index zero first, always,
   * and holds the count it was given for the rest of the walk.
   *
   * A read rather than a watch: nothing here is a number that moves, and the
   * sentences are the firmware's own prose. Refuses locally, without sending,
   * on a board whose capability word does not cover the opcode — the tab is
   * unavailable with that reason written on it, and a walk would be two dozen
   * frames spent earning `0x7F`.
   */
  readPreflight(): Promise<void>;
  /**
   * Ask the board one mission verb, and take its whole state back.
   *
   * **The reply is the state after the verb ran, and it is the only thing this
   * method publishes** — not an acknowledgement. There is no "did it work"
   * question here and so no separate success flag: `START` on a board with no
   * waypoints comes back with `requested` set, `active` clear and a status
   * saying there is nothing to fly, which is the aircraft's actual position and
   * far more use than a boolean.
   *
   * A refusal is an answer, not a failure: `NO_WAYPOINTS` and `NO_FIX` land in
   * `state` with no `error`. `error` is for an exchange that produced no answer
   * at all, and even then the previous `state` is kept — a mission that was
   * requested before the cable was pulled is still requested.
   *
   * Refuses locally, without sending, on a board whose capability word does not
   * cover `MISSION`: a verb this build cannot parse is a frame that earns `0x7F`.
   * A verb this *protocol* does not define is refused by the client before it
   * reaches here.
   */
  mission(verb: MissionVerb): Promise<void>;
  /**
   * Ask the board one calibration verb, and take the session's whole state back.
   *
   * **The reply is a reading of the session, not an acknowledgement**, and this
   * is the one place in the app where that matters most: `status` is a verb, so
   * following a running calibration is `calibrate(STATUS)` on a timer and the
   * progress arrives in the same shape the starting frame did. The session does
   * not block the flight loop — the firmware advances it a sample at a time —
   * which is why `gyro` and `rc` return *with the session still running* and the
   * wizard polls it rather than waiting on one long reply.
   *
   * **A refusal is an answer, not a failure.** `ARMED`, `BUSY`, `NO_SAMPLES`,
   * `IMPLAUSIBLE`, `NO_FACE` and `BAD_VALUE` all land in `state` with no `error`,
   * because the reply carrying them is exactly what tells the wizard where the
   * session got to. `error` is for an exchange that produced no answer at all,
   * and even then the previous `state` is kept.
   *
   * Refuses locally, without sending, on a board whose capability word does not
   * cover `CALIBRATE` — a verb this build cannot parse is a frame that earns
   * `0x7F`. A verb this *protocol* does not define is refused by the client
   * before it reaches here.
   *
   * `face` is the accelerometer face for `ACCEL` and ignored otherwise; `mv` is
   * the pack voltage in millivolts for `VBAT` and is **the number a person read
   * off a multimeter**, which is why the panel says where it came from rather
   * than presenting the ratio as the board's own measurement of itself.
   */
  calibrate(verb: CalibrateVerb, face?: number, mv?: number): Promise<void>;
  /**
   * Whether to follow a running calibration with a timer, and the same contract
   * as `onWatchRc`: on the session rather than in the panel because only the tab
   * knows when it is on screen, and an interval the panel owned would keep
   * polling a session after a person had navigated away.
   *
   * **A subscription, not a `watch` of a value**: what it follows is a *session*
   * — a thing with a beginning and an end that reports its own progress — so it
   * stops itself the moment the board's answer says the session is no longer
   * `active`, rather than running until the tab unmounts.
   */
  watchCalibration(on: boolean): void;
  /**
   * Choose which of the board's logs the next read is about, and report what the
   * board said about it.
   *
   * **The reply is returned as well as stored**, because the two callers want
   * different things from it: the view wants the count that comes back with it,
   * and a test wants to assert on a refusal without reaching into the snapshot.
   * A refusal is a normal answer here, not a thrown error — "this device has no
   * flash log" is a fact about the hardware, and the firmware spends a status
   * byte keeping it apart from "the flash log is empty".
   */
  selectLog(source: LogSource): Promise<LogSourceReply>;
  /**
   * Ask the board how many records the selected log holds *now*.
   *
   * The ring goes on recording while a person reads it, so the count from the
   * selection is stale the moment it arrives. This re-asks without re-selecting
   * — `log info` is a read and `log source` is a write, and a refresh that
   * quietly re-selected would also throw away the transcript already on screen.
   *
   * **Does nothing when no source is confirmed.** `log info`'s reply has no
   * status byte, so on a board that refused the source a zero from here would
   * be indistinguishable from "this device has no such log" — and would replace
   * a null that means exactly that with a zero that does not.
   */
  refreshLogCount(): Promise<void>;
  /**
   * Read up to `count` records from the selected log, oldest first.
   *
   * Deliberately *not* a poll and not a stream. Every other live view in this
   * app asks on a timer because the thing it draws is changing; a log is a
   * recording that has already stopped changing, and the flash ring is 5 040
   * round trips. Reading it is something a person asks for once.
   *
   * Refuses to start if the board's count for the selected log is not known —
   * the read is bounded by the board's number, never by a number the app
   * supplied. Returns when the read finishes, is stopped, or the link closes.
   */
  readLog(count: number): Promise<void>;
  /**
   * Ask the board to *push* a range of the selected log, rather than reading it
   * a record at a time.
   *
   * The same range and the same transcript as `readLog`; the difference is the
   * direction. `readLog` costs one round trip per record, which is 5 040 of
   * them for the F405's flash ring and the reason this exists. The board is
   * asked once, and answers with the range and rate it will actually send —
   * `hz === 0` meaning nothing is coming, which is the console link's answer and
   * is not an error.
   *
   * The frames arrive on the client as they are pushed and end with one
   * carrying `DONE`; this promise resolves when the *request* has been answered,
   * not when the range has finished. A caller that awaited the whole range would
   * be waiting on a stream it has no way to abort.
   *
   * Refuses to start with no board count for the same reason `readLog` does: a
   * range with no denominator is not something to ask for.
   */
  streamLog(count: number): Promise<void>;
  /** Stop a read in flight, keeping the records already back. A no-op when
   *  nothing is being read. Stopping a stream also tells the board to stop. */
  stopLog(): void;
  close(): Promise<void>;
}

export type { ParameterValue, RcState, SensorAnswer, Status, Telemetry };